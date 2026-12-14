#include <linux/usb/tb132fu_charge_pd.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU fitted MT6360: Type-C sink observation, no charger/PD/source control. */
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/usb/pd.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/semaphore.h>
#include <linux/usb/tcpci.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/tb132fu-aee.h>

static atomic64_t fitted_epochs = ATOMIC64_INIT(0);

#define FITTED_NODE "/i2c5@11F00000/usb_type_c@4e"
struct fitted_source;
struct fitted_tcpc {
 u64 owner_epoch;
 struct i2c_client *client;
 struct tcpci_data data;
 struct tcpci *port;
 struct software_node connector;
 struct gpio_desc *alert_gpio;
 struct mutex lifetime, irq_serial;
 struct semaphore io_gate;
 struct work_struct fault_work;
 atomic_t first_error, irq_active;
 atomic64_t irq_count, reads, writes;
 atomic64_t irq_drained;
 wait_queue_head_t alert_wait;
 bool ready, stopping, suspended, connector_registered, irq_requested;
 bool wake_armed, retained_suspend;
 int irq;
 u16 did;
 u8 first_reg;
 const char *first_phase;
 struct fitted_source *source;
 struct fwnode_handle *native_connector;
 bool dp_port, source_status_created;
 bool terminal_started, terminal_quiesced, terminal_io_closed;
 bool terminal_handoff_attempted, terminal_done, terminal_parked, terminal_hw_quiet;
 int terminal_result;
};

static const u32 fitted_sink_pdos[] = {
 PDO_FIXED(5000, 3000, PDO_FIXED_USB_COMM),
 PDO_PPS_APDO(3300, 11000, 3000),
};
static const struct property_entry sink_properties[] = {
 PROPERTY_ENTRY_STRING("power-role", "sink"),
 PROPERTY_ENTRY_STRING("data-role", "device"),
 PROPERTY_ENTRY_STRING("typec-power-opmode", "default"),
 PROPERTY_ENTRY_U32_ARRAY("sink-pdos", fitted_sink_pdos),
 PROPERTY_ENTRY_U32("op-sink-microwatt", 2500000),
 { }
};

#include "tb132fu-source-client.inc"

static void fitted_connector_put(struct fitted_tcpc *m)
{
 if (m->native_connector) {
  fwnode_handle_put(m->native_connector);
  m->native_connector = NULL;
 }
 if (m->connector_registered) {
  software_node_unregister(&m->connector);
  m->connector_registered = false;
 }
}

static ssize_t source_status_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct fitted_tcpc *m = dev_get_drvdata(dev);
 struct fitted_source *s = m->source;
 unsigned long flags;
 u64 generation;
 bool wanted, closing;
 int n;
 if (!s) return sysfs_emit(buf, "version=1 supported=0 ready=0\n");
 /* Removal drains this kernfs callback before destroying s. No lifetime or
  * TCPM lock spans the source operation/PPS transaction being observed. */
 mutex_lock(&s->operation);
 spin_lock_irqsave(&s->request, flags);
 generation = s->generation; wanted = s->wanted; closing = s->closing;
 spin_unlock_irqrestore(&s->request, flags);
 n = sysfs_emit(buf, "version=1 supported=1 ready=%u epoch=%llu generation=%llu applied=%llu wanted=%u held=%u closing=%u error=%d first_error=%d\n",
  !closing, (unsigned long long)s->epoch, (unsigned long long)generation,
  (unsigned long long)s->applied, wanted, s->held, closing, s->error, s->first_error);
 mutex_unlock(&s->operation);
 return n;
}
static DEVICE_ATTR_RO(source_status);

static void poison(struct fitted_tcpc *m, int error, u8 reg, const char *phase)
{
 if (error >= 0)
  return;
 tb132fu_usb_attachment_revoke(m->owner_epoch, true);
 if (atomic_cmpxchg(&m->first_error, 0, error) == 0) {
  WRITE_ONCE(m->first_reg, reg);
  WRITE_ONCE(m->first_phase, phase);
  dev_err(&m->client->dev, "first I/O fault phase=%s reg=%02x error=%d\n", phase, reg, error);
 }
 if (atomic_xchg(&m->irq_active, 0))
  disable_irq_nosync(m->irq);
 if (READ_ONCE(m->ready) && !READ_ONCE(m->stopping))
  schedule_work(&m->fault_work);
}

static int fitted_read(void *context, const void *reg_buf, size_t reg_size,
                       void *val_buf, size_t val_size)
{
 struct fitted_tcpc *m = context;
 u8 reg;
 int ret;
 if (reg_size != 1 || !val_size || val_size > I2C_SMBUS_BLOCK_MAX)
  return -EINVAL;
 if (READ_ONCE(m->terminal_io_closed)) return -ESHUTDOWN;
 reg = *(const u8 *)reg_buf;
 down(&m->io_gate);
 if (READ_ONCE(m->terminal_io_closed)) { up(&m->io_gate); return -ESHUTDOWN; }
 ret = atomic_read(&m->first_error);
 if (!ret) {
  ret = tb132fu_charge_bus_begin(true);
  if (!ret) {
   ret = i2c_smbus_read_i2c_block_data(m->client, reg, val_size, val_buf);
   tb132fu_charge_bus_end(ret < 0 ? ret : (ret == val_size ? 0 : -EIO));
  }
  atomic64_inc(&m->reads);
  ret = ret < 0 ? ret : (ret == val_size ? 0 : -EIO);
 }
 if (ret < 0)
  poison(m, ret, reg, "read");
 up(&m->io_gate);
 return ret;
}

static int fitted_write(void *context, const void *buf, size_t count)
{
 struct fitted_tcpc *m = context;
 const u8 *b = buf;
 int ret;
 if (count < 2 || count > I2C_SMBUS_BLOCK_MAX + 1)
  return -EINVAL;
 if (READ_ONCE(m->terminal_io_closed)) return -ESHUTDOWN;
 down(&m->io_gate);
 if (READ_ONCE(m->terminal_io_closed)) { up(&m->io_gate); return -ESHUTDOWN; }
 ret = atomic_read(&m->first_error);
 if (!ret) {
  ret = tb132fu_charge_bus_begin(true);
  if (!ret) {
   ret = i2c_smbus_write_i2c_block_data(m->client, b[0], count - 1, b + 1);
   tb132fu_charge_bus_end(ret);
  }
  atomic64_inc(&m->writes);
 }
 if (ret < 0)
  poison(m, ret, b[0], "write");
 up(&m->io_gate);
 return ret;
}

static const struct regmap_bus fitted_bus = {
 .read = fitted_read, .write = fitted_write,
 .max_raw_read = I2C_SMBUS_BLOCK_MAX,
 .max_raw_write = I2C_SMBUS_BLOCK_MAX,
};
static const struct regmap_config fitted_regmap = {
 .reg_bits = 8, .val_bits = 8, .max_register = 0xff,
 .cache_type = REGCACHE_NONE,
};

/* Exact checked native MT6360 initialization follows; no PMU register map. */
#define MT6360_REG_PHYCTRL1	0x80
#define MT6360_REG_PHYCTRL3	0x82
#define MT6360_REG_PHYCTRL7	0x86
#define MT6360_REG_VCONNCTRL1	0x8C
#define MT6360_REG_MODECTRL2	0x8F
#define MT6360_REG_SWRESET	0xA0
#define MT6360_REG_DEBCTRL1	0xA1
#define MT6360_REG_DRPCTRL1	0xA2
#define MT6360_REG_DRPCTRL2	0xA3
#define MT6360_REG_I2CTORST	0xBF
#define MT6360_REG_PHYCTRL11	0xCA
#define MT6360_REG_RXCTRL1	0xCE
#define MT6360_REG_RXCTRL2	0xCF
#define MT6360_REG_CTDCTRL2	0xEC
#define MT6360_REG_INTMASK1	0x91
#define MT6360_REG_INT1		0x96
#define MT6360_REG_ST1		0x9B
#define MT6360_ALERT_VENDOR	BIT(15)
#define MT6360_AUX_ALERTS		(MT6360_ALERT_VENDOR | TCPC_ALERT_FAULT)

/* Fitted sink has no VCONN, source, water or vendor low-power owner. */
static const u8 fitted_vendor_valid[5] = { 0x3f, 0xdf, 0xff, 0xff, 0xff };

/* MT6360_REG_VCONNCTRL1 */
#define MT6360_VCONNCL_ENABLE	BIT(0)
/* MT6360_REG_RXCTRL2 */
#define MT6360_OPEN40M_ENABLE	BIT(7)
/* MT6360_REG_CTDCTRL2 */
#define MT6360_RPONESHOT_ENABLE	BIT(6)

static inline int mt6360_tcpc_write16(struct regmap *regmap,
				      unsigned int reg, u16 val)
{
	return regmap_raw_write(regmap, reg, &val, sizeof(u16));
}

/* One bounded cause cohort before the existing hard refusal, never a retry. */
static void fitted_alert_cause(struct fitted_tcpc *m, int pass, int level,
			       u64 started)
{
	u8 alert[2] = {}, mask[2] = {}, ints[5] = {}, masks[5] = {};
	u8 live[5] = {}, ext[2] = {}, extmask[2] = {};
	unsigned int fault = 0, faultmask = 0;
	int ae, me, ie, ime, le, fe, fme, ee, eme;
	struct regmap *r = m->data.regmap;

	ae = regmap_raw_read(r, TCPC_ALERT, alert, sizeof(alert));
	me = regmap_raw_read(r, TCPC_ALERT_MASK, mask, sizeof(mask));
	ie = regmap_raw_read(r, MT6360_REG_INT1, ints, sizeof(ints));
	ime = regmap_raw_read(r, MT6360_REG_INTMASK1, masks, sizeof(masks));
	le = regmap_raw_read(r, MT6360_REG_ST1, live, sizeof(live));
	fe = regmap_read(r, TCPC_FAULT_STATUS, &fault);
	fme = regmap_read(r, TCPC_FAULT_STATUS_MASK, &faultmask);
	ee = regmap_raw_read(r, TCPC_EXTENDED_STATUS, ext, sizeof(ext));
	eme = regmap_raw_read(r, TCPC_EXTENDED_STATUS_MASK, extmask,
			      sizeof(extmask));
	dev_err(&m->client->dev,
		"alert cause pass=%d gpio=%d elapsed_ns=%llu alert=%*ph mask=%*ph fault=%02x faultmask=%02x ext=%*ph extmask=%*ph errors=%d,%d,%d,%d,%d,%d\n",
		pass, level, ktime_get_boottime_ns() - started,
		2, alert, 2, mask, fault, faultmask, 2, ext, 2, extmask,
		ae, me, fe, fme, ee, eme);
	dev_err(&m->client->dev,
		"alert vendor ints=%*ph masks=%*ph live=%*ph errors=%d,%d,%d\n",
		5, ints, 5, masks, 5, live, ie, ime, le);
}

/* Explicitly mask unimplemented subordinate sources after every reset. */
static int fitted_aux_masks(struct fitted_tcpc *m)
{
	u8 zero[5] = {}, observed[5];
	struct regmap *r = m->data.regmap;
	int ret, i;

	ret = regmap_raw_write(r, TCPC_FAULT_STATUS_MASK, zero, 3);
	if (ret)
		return ret;
	ret = regmap_raw_read(r, TCPC_FAULT_STATUS_MASK, observed, 3);
	if (ret)
		return ret;
	for (i = 0; i < 3; i++)
		if (observed[i]) {
			poison(m, -EIO, TCPC_FAULT_STATUS_MASK + i,
			       "aux-mask-readback");
			return -EIO;
		}
	ret = regmap_raw_write(r, MT6360_REG_INTMASK1, zero, sizeof(zero));
	if (ret)
		return ret;
	ret = regmap_raw_read(r, MT6360_REG_INTMASK1, observed,
			      sizeof(observed));
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(observed); i++)
		if (observed[i]) {
			poison(m, -EIO, MT6360_REG_INTMASK1 + i,
			       "vendor-mask-readback");
			return -EIO;
		}
	return 0;
}

/* Common TCPCI ACKs summaries only after all subordinate checks succeed. */
static int fitted_aux_clear(struct fitted_tcpc *m, u16 alert, bool initializing)
{
	u8 masks[5], status[5], ack[5];
	unsigned int fault = 0, faultmask;
	struct regmap *r = m->data.regmap;
	int ret, i;

	/* Runtime reset/protection evidence must not be erased as stale init. */
	if (alert & TCPC_ALERT_FAULT) {
		ret = regmap_read(r, TCPC_FAULT_STATUS_MASK, &faultmask);
		if (ret)
			return ret;
		ret = regmap_read(r, TCPC_FAULT_STATUS, &fault);
		if (ret)
			return ret;
		if (faultmask)
			return -EPROTO;
		if (!initializing && fault)
			return -EHWPOISON;
	}
	if (alert & MT6360_ALERT_VENDOR) {
		ret = regmap_raw_read(r, MT6360_REG_INTMASK1, masks,
				      sizeof(masks));
		if (ret)
			return ret;
		ret = regmap_raw_read(r, MT6360_REG_INT1, status, sizeof(status));
		if (ret)
			return ret;
		for (i = 0; i < ARRAY_SIZE(status); i++) {
			/* Enabled vendor ownership and reserved bits are unsupported. */
			if (masks[i] || (status[i] & ~fitted_vendor_valid[i]))
				return -EPROTO;
			ack[i] = status[i] & fitted_vendor_valid[i];
		}
		/* Only benign masked CC/VBUS/wake notifications may retire here. */
		if (!initializing && ((status[0] & ~0x03) || status[1] ||
				      status[2] || status[3] || status[4]))
			return -EHWPOISON;
		ret = regmap_raw_write(r, MT6360_REG_INT1, ack, sizeof(ack));
		if (ret)
			return ret;
	}
	if (alert & TCPC_ALERT_FAULT) {
		ret = regmap_write(r, TCPC_FAULT_STATUS, fault);
		if (ret)
			return ret;
	}
	return 0;
}

static int fitted_handle_alerts(struct tcpci *port, struct tcpci_data *data,
				u16 status)
{
	struct fitted_tcpc *m = container_of(data, struct fitted_tcpc, data);
	int ret;

	if (!(status & MT6360_AUX_ALERTS))
		return 0;
	ret = fitted_aux_clear(m, status, false);
	if (ret && !atomic_read(&m->first_error))
		fitted_alert_cause(m, -1, -1, ktime_get_boottime_ns());
	return ret ? ret : 1;
}

static int mt6360_tcpc_init(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct fitted_tcpc *m = container_of(tdata, struct fitted_tcpc, data);
	struct regmap *regmap = tdata->regmap;
	int ret;

	ret = regmap_write(regmap, MT6360_REG_SWRESET, 0x01);
	if (ret)
		return ret;

	/* after reset command, wait 1~2ms to wait IC action */
	usleep_range(1000, 2000);

	/* write all alert to masked */
	ret = mt6360_tcpc_write16(regmap, TCPC_ALERT_MASK, 0);
	if (ret)
		return ret;

	/* config I2C timeout reset enable , and timeout to 200ms */
	ret = regmap_write(regmap, MT6360_REG_I2CTORST, 0x8F);
	if (ret)
		return ret;

	/* config CC Detect Debounce : 26.7*val us */
	ret = regmap_write(regmap, MT6360_REG_DEBCTRL1, 0x10);
	if (ret)
		return ret;

	/* DRP Toggle Cycle : 51.2 + 6.4*val ms */
	ret = regmap_write(regmap, MT6360_REG_DRPCTRL1, 4);
	if (ret)
		return ret;

	/* DRP Duyt Ctrl : dcSRC: /1024 */
	ret = mt6360_tcpc_write16(regmap, MT6360_REG_DRPCTRL2, 330);
	if (ret)
		return ret;

	/* Enable VCONN Current Limit function */
	ret = regmap_update_bits(regmap, MT6360_REG_VCONNCTRL1, MT6360_VCONNCL_ENABLE,
				 MT6360_VCONNCL_ENABLE);
	if (ret)
		return ret;

	/* Enable cc open 40ms when pmic send vsysuv signal */
	ret = regmap_update_bits(regmap, MT6360_REG_RXCTRL2, MT6360_OPEN40M_ENABLE,
				 MT6360_OPEN40M_ENABLE);
	if (ret)
		return ret;

	/* Enable Rpdet oneshot detection */
	ret = regmap_update_bits(regmap, MT6360_REG_CTDCTRL2, MT6360_RPONESHOT_ENABLE,
				 MT6360_RPONESHOT_ENABLE);
	if (ret)
		return ret;

	/* BMC PHY */
	ret = mt6360_tcpc_write16(regmap, MT6360_REG_PHYCTRL1, 0x3A70);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_PHYCTRL3,  0x82);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_PHYCTRL7, 0x36);
	if (ret)
		return ret;

	ret = mt6360_tcpc_write16(regmap, MT6360_REG_PHYCTRL11, 0x3C60);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_RXCTRL1, 0xE8);
	if (ret)
		return ret;

	/* Set shipping mode off, AUTOIDLE on */
	ret = regmap_write(regmap, MT6360_REG_MODECTRL2, 0x7A);
	if (ret)
		return ret;
	ret = fitted_aux_masks(m);
	if (ret)
		return ret;
	/* Common TCPCI init clears the other summaries after this callback. */
	return fitted_aux_clear(m, MT6360_AUX_ALERTS, true);
}

static void fitted_error(struct tcpci *port, struct tcpci_data *data, int error)
{
 struct fitted_tcpc *m = container_of(data, struct fitted_tcpc, data);
 /* Deliberately unpublished software transfers never reached the bus. All
  * actual regmap/I2C faults have already latched first_error in their owner. */
 if (READ_ONCE(m->terminal_io_closed) && !atomic_read(&m->first_error) &&
     (error == -ESHUTDOWN || error == -ECANCELED)) return;
 poison(m, error, 0xff, "core");
}
static int fitted_vbus(struct tcpci *port, struct tcpci_data *data, bool source, bool sink)
{
 struct fitted_tcpc *m = container_of(data, struct fitted_tcpc, data);
 if (source && !m->dp_port)
  return -EOPNOTSUPP;
 if (atomic_read(&m->first_error))
  return atomic_read(&m->first_error);
 if (m->dp_port) return fitted_source_request(m->source, source);
 /* Positive return bypasses TCPCI power commands. This is not charge enable. */
 return 1;
}
static int fitted_vconn(struct tcpci *port, struct tcpci_data *data, bool enable)
{
 struct fitted_tcpc *m = container_of(data, struct fitted_tcpc, data);
 return enable && !m->dp_port ? -EOPNOTSUPP : 0;
}

static void quiesce_irq(struct fitted_tcpc *m)
{
 if (!m->irq_requested)
  return;
 if (atomic_xchg(&m->irq_active, 0))
  disable_irq(m->irq);
 else
  synchronize_irq(m->irq);
}

/* Only a healthy stopped owner may issue this finite inverse transaction. */
/* Repeated after common initialization, including a live TCPC reset. */
static int fitted_alerts(struct tcpci *tcpci, struct tcpci_data *data,
                         unsigned int *mask)
{
 struct fitted_tcpc *m = container_of(data, struct fitted_tcpc, data);
 u16 enabled = TCPC_ALERT_CC_STATUS | TCPC_ALERT_POWER_STATUS |
  TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_FAILED | TCPC_ALERT_TX_DISCARDED |
  TCPC_ALERT_RX_STATUS | TCPC_ALERT_RX_HARD_RST;
 u8 requested[2] = { enabled & 0xff, enabled >> 8 }, observed[2];
 unsigned int value;
 int ret;
 /* TCPM owns RX enable while attached. Initialization starts with RX off. */
 ret = regmap_write(data->regmap, TCPC_RX_DETECT, 0);
 if (ret) return ret;
 ret = regmap_read(data->regmap, TCPC_RX_DETECT, &value);
 if (ret) return ret;
 if (value) { poison(m, -EIO, TCPC_RX_DETECT, "rx-initial-readback"); return -EIO; }
 ret = regmap_read(data->regmap, TCPC_POWER_STATUS_MASK, &value);
 if (ret) return ret;
 if (value != TCPC_POWER_STATUS_VBUS_PRES) {
  poison(m, -EIO, TCPC_POWER_STATUS_MASK, "power-mask-readback"); return -EIO;
 }
 ret = regmap_raw_write(data->regmap, TCPC_ALERT_MASK, requested, sizeof(requested));
 if (ret) return ret;
 ret = regmap_raw_read(data->regmap, TCPC_ALERT_MASK, observed, sizeof(observed));
 if (ret) return ret;
 if (observed[0] != requested[0] || observed[1] != requested[1]) {
  poison(m, -EIO, TCPC_ALERT_MASK, "alert-mask-readback"); return -EIO;
 }
 *mask = enabled;
 return 0;
}

static int quiet_hardware(struct fitted_tcpc *m)
{
 u8 zero[2] = { 0, 0 }, mask[2], reg = TCPC_ALERT_MASK;
 const char *phase = "stop-write";
 int ret, power;
 ret = tb132fu_charge_bus_begin(true);
 if (ret) { poison(m, ret, reg, "stop-bus-gate"); return ret; }
 ret = i2c_smbus_write_i2c_block_data(m->client, reg, 2, zero);
 if (ret < 0) goto fail;
 reg = TCPC_RX_DETECT;
 ret = i2c_smbus_write_byte_data(m->client, reg, 0);
 if (ret < 0) goto fail;
 reg = TCPC_POWER_CTRL; phase = "stop-read";
 power = i2c_smbus_read_byte_data(m->client, reg);
 if (power < 0) { ret = power; goto fail; }
 phase = "stop-write";
 ret = i2c_smbus_write_byte_data(m->client, reg, power & ~TCPC_POWER_CTRL_VCONN_ENABLE);
 if (ret < 0) goto fail;
 reg = TCPC_ROLE_CTRL;
 ret = i2c_smbus_write_byte_data(m->client, reg, 0x0a);
 if (ret < 0) goto fail;
 reg = TCPC_ALERT_MASK; phase = "stop-readback";
 ret = i2c_smbus_read_i2c_block_data(m->client, reg, 2, mask);
 if (ret != 2) { ret = ret < 0 ? ret : -EIO; goto fail; }
 if (mask[0] || mask[1]) { ret = -EIO; goto fail; }
 reg = TCPC_RX_DETECT;
 ret = i2c_smbus_read_byte_data(m->client, reg);
 if (ret != 0) { ret = ret < 0 ? ret : -EIO; goto fail; }
 reg = TCPC_POWER_CTRL;
 ret = i2c_smbus_read_byte_data(m->client, reg);
 if (ret < 0) goto fail;
 if (ret & TCPC_POWER_CTRL_VCONN_ENABLE) { ret = -EIO; goto fail; }
 reg = TCPC_ROLE_CTRL;
 ret = i2c_smbus_read_byte_data(m->client, reg);
 if (ret == 0x0a) { tb132fu_charge_bus_end(0); return 0; }
 ret = ret < 0 ? ret : -EIO;
fail:
 tb132fu_charge_bus_end(ret);
 poison(m, ret, reg, phase);
 return ret;
}

/* Retained terminal stop: close the native producers, then join the physical
 * IRQ and actual worker. Class, connector and source-provider references stay
 * alive until actual remove, including every failed incoming inverse. */
static int fitted_terminal_quiesce(struct fitted_tcpc *m)
{
 int ret = 0;

 lockdep_assert_held(&m->lifetime);
 if (m->terminal_quiesced) return 0;
 if (m->wake_armed) { disable_irq_wake(m->irq); m->wake_armed = false; }
 if (m->suspended) {
  /* A parked supplier must not receive a late hardware transfer. Open its
   * semaphore only after publishing deliberate software I/O withdrawal. */
  WRITE_ONCE(m->terminal_io_closed, true);
  WRITE_ONCE(m->stopping, true);
  m->terminal_parked = true;
  quiesce_irq(m);
  m->suspended = false;
  up(&m->io_gate);
 }
 if (m->port) {
  ret = tcpm_tb132fu_terminal_close(tcpci_get_tcpm_port(m->port));
  if (ret == -EXDEV) {
   ret = tcpm_tb132fu_terminal_begin(tcpci_get_tcpm_port(m->port));
   if (!ret) ret = tcpm_tb132fu_terminal_close(tcpci_get_tcpm_port(m->port));
  }
 }
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, true,
  dev_name(&m->client->dev), "tcpc:IRQ-join", (unsigned long)quiesce_irq);
 quiesce_irq(m);
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, false,
  dev_name(&m->client->dev), "tcpc:IRQ-join", (unsigned long)quiesce_irq);
 WRITE_ONCE(m->stopping, true);
 WRITE_ONCE(m->ready, false);
 WRITE_ONCE(m->terminal_io_closed, true);
 if (!ret && m->port)
  ret = tcpm_tb132fu_terminal_quiesce(tcpci_get_tcpm_port(m->port));
 if (!ret) m->terminal_quiesced = true;
 return ret;
}

/* lifetime held; bus gate must be released before joining TCPM's worker. */
static void stop_port(struct fitted_tcpc *m)
{
 if (m->terminal_started) { (void)fitted_terminal_quiesce(m); return; }
 tb132fu_usb_attachment_revoke(m->owner_epoch, true);
 WRITE_ONCE(m->stopping, true);
 if (m->wake_armed) { disable_irq_wake(m->irq); m->wake_armed = false; }
 quiesce_irq(m);
 if (m->suspended) {
  m->suspended = false;
  up(&m->io_gate);
 }
 if (m->port) {
  tcpci_unregister_port(m->port);
  m->port = NULL;
 }
 WRITE_ONCE(m->ready, false);
 if (!atomic_read(&m->first_error))
  quiet_hardware(m);
}
static void fault_work(struct work_struct *work)
{
 struct fitted_tcpc *m = container_of(work, struct fitted_tcpc, fault_work);
 (void)fitted_source_retire(m->source);
 mutex_lock(&m->lifetime);
 stop_port(m);
 mutex_unlock(&m->lifetime);
}
static irqreturn_t drain_alert(struct fitted_tcpc *m)
{
 irqreturn_t ret = IRQ_NONE;
 u64 started = ktime_get_boottime_ns();
 int level = 1, pass;
 mutex_lock(&m->irq_serial);
 for (pass = 0; pass < 4 && READ_ONCE(m->ready) &&
      !READ_ONCE(m->stopping) && !atomic_read(&m->first_error); pass++) {
  ret |= tcpci_irq(m->port);
  if (atomic_read(&m->first_error)) break;
  level = gpiod_get_value_cansleep(m->alert_gpio);
  if (level > 0) break;
  if (level < 0) { poison(m, level, 0xfd, "gpio-read"); break; }
 }
 if (!level && !atomic_read(&m->first_error)) {
  fitted_alert_cause(m, pass, level, started);
  poison(m, -ELOOP, TCPC_ALERT, "alert-line");
 }
 mutex_unlock(&m->irq_serial);
 return ret;
}

static irqreturn_t fitted_irq(int irq, void *context)
{
 struct fitted_tcpc *m = context;
 irqreturn_t result;
 atomic64_inc(&m->irq_count);
 if (READ_ONCE(m->suspended)) {
  pm_wakeup_event(&m->client->dev, 5000);
  return IRQ_HANDLED; /* I2C providers have not resumed. Drain on resume. */
 }
 result = drain_alert(m);
 /* Notification only. Never substitute an IRQ for a fresh contract check. */
 atomic64_inc(&m->irq_drained);
 wake_up_all(&m->alert_wait);
 return result;
}

static int initial_drain(struct fitted_tcpc *m)
{
 int level = gpiod_get_value_cansleep(m->alert_gpio);
 if (level < 0)
  poison(m, level, 0xfd, "gpio-read");
 else if (!level)
  drain_alert(m);
 return atomic_read(&m->first_error);
}

static int fitted_resources(struct fitted_tcpc *m)
{
 struct device_node *policy = NULL, *irq_np = NULL, *pins = NULL;
 struct platform_device *irq_dev = NULL, *pins_dev = NULL;
 struct of_phandle_args gpio_args = { }, irq_args = { };
 int gpio, ret;
 policy = of_find_node_by_path("/type_c_port0");
 irq_np = of_find_node_by_path("/tcpc_pd");
 pins = of_find_node_by_path("/pinctrl");
 if (!policy || !irq_np || !pins || !of_device_is_compatible(pins, "mediatek,mt6885-pinctrl")) {
  ret = -ENODEV;
  goto out;
 }
 pins_dev = of_find_device_by_node(pins);
 if (!pins_dev || !READ_ONCE(pins_dev->dev.driver)) {
  ret = -EPROBE_DEFER;
  goto out;
 }
 if (!device_link_add(&m->client->dev, &pins_dev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
  ret = -ENOMEM;
  goto out;
 }
 ret = of_parse_phandle_with_args(policy, "mt6360pd,intr_gpio", "#gpio-cells", 0, &gpio_args);
 if (ret)
  goto out;
 if (gpio_args.np != pins || gpio_args.args_count != 2 || gpio_args.args[0] != 25 || gpio_args.args[1]) {
  ret = -EINVAL;
  goto out;
 }
 ret = of_irq_parse_one(irq_np, 0, &irq_args);
 if (ret) {
  /* Only a successful parse transfers an owned node reference. */
  irq_args.np = NULL;
  goto out;
 }
 if (irq_args.np != pins || irq_args.args_count != 4 || irq_args.args[0] != 25 ||
     irq_args.args[1] != IRQ_TYPE_EDGE_FALLING || irq_args.args[2] != 25 || irq_args.args[3]) {
  ret = -EINVAL;
  goto out;
 }
 irq_dev = of_find_device_by_node(irq_np);
 /* This board has a metadata-only tcpc_pd node without compatible. */
 m->irq = irq_dev ? platform_get_irq(irq_dev, 0) : of_irq_get(irq_np, 0);
 if (m->irq < 0) {
  ret = m->irq;
  goto out;
 }
 gpio = of_get_named_gpio(policy, "mt6360pd,intr_gpio", 0);
 if (gpio < 0) {
  ret = gpio;
  goto out;
 }
 ret = devm_gpio_request_one(&m->client->dev, gpio, GPIOF_IN, "tb132fu-mt6360-alert");
 if (ret)
  goto out;
 m->alert_gpio = gpio_to_desc(gpio);
 ret = gpiod_to_irq(m->alert_gpio);
 if (ret < 0)
  goto out;
 if (ret != m->irq || irq_get_trigger_type(m->irq) != IRQ_TYPE_EDGE_FALLING) {
  ret = -EINVAL;
  goto out;
 }
 ret = 0;
out:
 if (pins_dev)
  put_device(&pins_dev->dev);
 if (irq_dev)
  put_device(&irq_dev->dev);
 of_node_put(gpio_args.np);
 of_node_put(irq_args.np);
 of_node_put(pins);
 of_node_put(irq_np);
 of_node_put(policy);
 return ret;
}

static ssize_t owner_status_show(struct device *dev, struct device_attribute *a, char *buf)
{
 struct fitted_tcpc *m = dev_get_drvdata(dev);
 return sysfs_emit(buf, "version=1 ready=%u stopping=%u suspended=%u fault=%d first_reg=0x%02x first_phase=%s did=0x%04x irq=%llu reads=%llu writes=%llu pd=1 source=0 charger_control=0\n",
  READ_ONCE(m->ready), READ_ONCE(m->stopping), READ_ONCE(m->suspended), atomic_read(&m->first_error),
  READ_ONCE(m->first_reg), READ_ONCE(m->first_phase), m->did, atomic64_read(&m->irq_count), atomic64_read(&m->reads), atomic64_read(&m->writes));
}
static DEVICE_ATTR_RO(owner_status);

static int fitted_usb_role_supplier(struct fitted_tcpc *m)
{
 struct device_node *usb, *requested;
 struct platform_device *supplier;
 struct device_link *link;
 int ret;

 usb = of_find_node_by_path("/usb0@11201000");
 if (!usb || !of_property_read_bool(usb,"lenovo,native-usb-host")) {
  of_node_put(usb); return 0;
 }
 requested = of_parse_phandle(m->client->dev.of_node,"usb-role-switch",0);
 ret = requested == usb ? 0 : -EXDEV;
 of_node_put(requested);
 if (ret) { of_node_put(usb); return ret; }
 supplier = of_find_device_by_node(usb);
 of_node_put(usb);
 if (!supplier) return -EPROBE_DEFER;
 /* TCPC withdraws its source/role callbacks before the actual USB supplier
  * is shut down. No graph surgery of the existing DP connector is needed. */
 link = device_link_add(&m->client->dev,&supplier->dev,DL_FLAG_AUTOREMOVE_CONSUMER);
 put_device(&supplier->dev);
 return link ? 0 : -EINVAL;
}

static int fitted_probe(struct i2c_client *client)
{
 struct device_node *canonical;
 struct fitted_tcpc *m;
 u8 ids[6];
 int ret, i;
 canonical = of_find_node_by_path(FITTED_NODE);
 ret = canonical && canonical == client->dev.of_node && client->adapter->dev.of_node == canonical->parent &&
       client->addr == 0x4e &&
       of_machine_is_compatible("lenovo,tb132fu") && of_machine_is_compatible("mediatek,MT6893") ? 0 : -ENODEV;
 of_node_put(canonical);
 if (ret)
  return ret;
 if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK | I2C_FUNC_SMBUS_BYTE_DATA))
  return -EOPNOTSUPP;
 m = devm_kzalloc(&client->dev, sizeof(*m), GFP_KERNEL);
 if (!m)
  return -ENOMEM;
 m->client = client;
 m->owner_epoch = atomic64_inc_return(&fitted_epochs);
 m->first_phase = "none";
 mutex_init(&m->lifetime);
 mutex_init(&m->irq_serial);
 init_waitqueue_head(&m->alert_wait);
 atomic64_set(&m->irq_drained, 0);
 sema_init(&m->io_gate, 1);
 INIT_WORK(&m->fault_work, fault_work);
 i2c_set_clientdata(client, m);
 for (i = 0; i < 3; i++) {
  ret = tb132fu_charge_bus_begin(true);
  if (!ret) {
   ret = i2c_smbus_read_i2c_block_data(client, i * 2, 2, ids + i * 2);
   tb132fu_charge_bus_end(ret < 0 ? ret : (ret == 2 ? 0 : -EIO));
  }
  if (ret != 2)
   return dev_err_probe(&client->dev, ret < 0 ? ret : -EIO, "identity register %02x\n", i * 2);
 }
 /* K52, Lenovo and Lyriq share TCPC initialization for MT6360 V2/V3.
  * Keep the vendor/product gate and refuse every other device revision. */
 if (ids[0] != 0xcf || ids[1] != 0x29 || ids[2] != 0x60 || ids[3] != 0x63 ||
     (ids[4] != 0x92 && ids[4] != 0x93) || ids[5] != 0x34)
  return dev_err_probe(&client->dev, -ENODEV,
   "unsupported TCPC VID=%02x%02x PID=%02x%02x DID=%02x%02x\n",
   ids[1], ids[0], ids[3], ids[2], ids[5], ids[4]);
 m->did = ids[4] | ids[5] << 8;
 ret = fitted_resources(m);
 if (ret)
  return dev_err_probe(&client->dev, ret, "fitted IRQ/GPIO supplier\n");
 m->data.regmap = devm_regmap_init(&client->dev, &fitted_bus, m, &fitted_regmap);
 if (IS_ERR(m->data.regmap))
  return PTR_ERR(m->data.regmap);
 m->dp_port = of_property_read_bool(client->dev.of_node, "lenovo,native-dp-port");
 ret = fitted_usb_role_supplier(m);
 if (ret) return dev_err_probe(&client->dev,ret,"USB role supplier\n");
 if (m->dp_port) {
  m->native_connector = device_get_named_child_node(&client->dev, "connector");
  if (!m->native_connector) return -ENODEV;
  ret = fitted_source_create(m);
  if (ret) { fitted_connector_put(m); return ret; }
  m->data.connector = m->native_connector;
 } else {
 m->connector.name = "tb132fu-mt6360-sink-connector";
 m->connector.properties = sink_properties;
 ret = software_node_register(&m->connector);
 if (ret)
  return ret;
 m->connector_registered = true;
 m->data.connector = software_node_fwnode(&m->connector);
 }
 m->data.init = mt6360_tcpc_init;
 m->data.init_alerts = fitted_alerts;
 m->data.handle_alerts = fitted_handle_alerts;
 m->data.recheck_sink_unattached = true;
 m->data.io_error = fitted_error;
 m->data.set_vbus = fitted_vbus;
 m->data.set_vconn = fitted_vconn;
 ret = devm_request_threaded_irq(&client->dev, m->irq, NULL, fitted_irq,
       IRQF_ONESHOT | IRQF_TRIGGER_FALLING | IRQF_NO_AUTOEN, "tb132fu-mt6360", m);
 if (ret)
  goto fail_node;
 m->irq_requested = true;
 mutex_lock(&m->lifetime);
 m->port = tcpci_register_port(&client->dev, &m->data);
 if (IS_ERR(m->port)) {
  ret = PTR_ERR(m->port);
  m->port = NULL;
  mutex_unlock(&m->lifetime);
  goto fail_node;
 }
 WRITE_ONCE(m->ready, true);
 ret = tcpm_tb132fu_attachment_owner(tcpci_get_tcpm_port(m->port), m->owner_epoch, true);
 if (ret) goto fail_port;
 ret = atomic_read(&m->first_error);
 if (ret)
  goto fail_port;
 ret = device_create_file(&client->dev, &dev_attr_owner_status);
 if (ret)
  goto fail_port;
 atomic_set(&m->irq_active, 1);
 enable_irq(m->irq);
 ret = initial_drain(m);
 if (ret) {
  device_remove_file(&client->dev, &dev_attr_owner_status);
  goto fail_port;
 }
 ret = device_init_wakeup(&client->dev, true);
 if (ret) { device_remove_file(&client->dev, &dev_attr_owner_status); goto fail_port; }
 if (m->dp_port) {
  int observed = device_create_file(&client->dev, &dev_attr_source_status);
  m->source_status_created = !observed;
  if (observed) dev_warn(&client->dev, "source observation unavailable: %d\n", observed);
 }
 mutex_unlock(&m->lifetime);
 return 0;
fail_port:
 /* Source PPS retirement may need lifetime/TCPM: release constructor's
  * exclusion before joining that work, then withdraw actual TCPM callbacks. */
 mutex_unlock(&m->lifetime);
 (void)fitted_source_retire(m->source);
 mutex_lock(&m->lifetime);
 stop_port(m);
 mutex_unlock(&m->lifetime);
 cancel_work_sync(&m->fault_work);
fail_node:
 (void)fitted_source_retire(m->source);
 fitted_source_destroy(xchg(&m->source, NULL));
 fitted_connector_put(m);
 return ret;
}

static void fitted_remove(struct i2c_client *client)
{
 struct fitted_tcpc *m = i2c_get_clientdata(client);
 device_remove_file(&client->dev, &dev_attr_owner_status);
 if (m->source_status_created) device_remove_file(&client->dev, &dev_attr_source_status);
 (void)fitted_source_retire(m->source);
 mutex_lock(&m->lifetime);
 stop_port(m);
 if (m->terminal_started && m->terminal_quiesced && m->port) {
  tcpci_unregister_port(m->port);
  m->port = NULL;
 }
 mutex_unlock(&m->lifetime);
 cancel_work_sync(&m->fault_work);
 fitted_source_destroy(xchg(&m->source, NULL));
 fitted_connector_put(m);
}

/* Healthy terminal handoff from the selected K52 MT6360 driver. Runtime,
 * remove and fault retirement keep quiet_hardware()'s fixed Rd state.
 * DRP/LOOK here never enables the source regulator, VCONN or a TCPM worker.
 */
static int fitted_shutdown_handoff(struct fitted_tcpc *m)
{
 static const struct { u8 reg, mask, value; } sequence[] = {
  { TCPC_ROLE_CTRL, 0xff, 0x4a }, /* DRP, default Rp, Rd/Rd */
  { 0x91, BIT(1), 0 },           /* VSAFE0V alert off */
  { 0xec, BIT(7), 0 },           /* automatic Rp connect */
  { 0xec, BIT(6), BIT(6) },      /* one-shot Rp detection */
  { 0x8f, BIT(3), 0 },           /* automatic idle off */
  { 0x91, BIT(1), 0 },
  { 0x90, 0xff, 0x9e },         /* K52 low-power + NORP source detection */
  { TCPC_COMMAND, 0xff, 0x99 },  /* LOOK_CONNECTION */
  { TCPC_ROLE_CTRL, 0xff, 0x0f }, /* CC_OPEN */
  { 0xec, BIT(7), BIT(7) },      /* automatic Rp connect off */
  { 0xec, BIT(6), BIT(6) },
 };
 static const struct { u8 reg, mask, value; } checks[] = {
  { TCPC_ROLE_CTRL, 0xff, 0x0f },
  { 0xec, BIT(7) | BIT(6), BIT(7) | BIT(6) },
  { 0x91, BIT(1), 0 },
  { 0x8f, BIT(3), 0 },
  { 0x90, 0xff, 0x9e },
 };
 int ret, value, raw_result = 0, observed = -1;
 unsigned int i;
 u8 reg = 0, wanted = 0, mask = 0;
 bool changed = false, final = false;
 const char *phase = "bus-gate";

 lockdep_assert_held(&m->lifetime);
 ret = atomic_read(&m->first_error);
 if (ret) return ret;
 if (!m->stopping || m->ready || !m->terminal_quiesced || !m->terminal_hw_quiet || m->terminal_parked ||
     atomic_read(&m->irq_active) || m->terminal_handoff_attempted)
  return -EBUSY;
 down(&m->io_gate);
 ret = tb132fu_charge_bus_begin(true);
 if (ret) goto unlock;
 for (i = 0; i < ARRAY_SIZE(sequence); i++) {
  reg = sequence[i].reg;
  value = sequence[i].value;
  wanted = value; mask = sequence[i].mask; observed = -1;
  if (sequence[i].mask != 0xff) {
   phase = "sequence-read";
   ret = raw_result = i2c_smbus_read_byte_data(m->client, reg);
   if (ret < 0) goto end;
   observed = ret;
   value |= ret & ~sequence[i].mask;
  }
  wanted = value; mask = 0xff;
  phase = "sequence-write";
  ret = raw_result = i2c_smbus_write_byte_data(m->client, reg, value);
  if (ret) { ret = ret < 0 ? ret : -EIO; goto end; }
  changed = true;
 }
 for (i = 0; i < ARRAY_SIZE(checks); i++) {
  reg = checks[i].reg;
  wanted = checks[i].value; mask = checks[i].mask;
  observed = -1;
  phase = "verify-read";
  ret = raw_result = i2c_smbus_read_byte_data(m->client, reg);
  if (ret < 0) goto end;
  observed = ret;
  if ((ret & checks[i].mask) != checks[i].value) {
   phase = "verify-mismatch";
   ret = -EIO;
   goto end;
  }
 }
 /* Last transaction: K52's chip-local I2C timeout (5 * 12.5 ms). No
  * follow-up read, retry or private device-reset action after this write.
  */
 reg = MT6360_REG_I2CTORST;
 wanted = 0x84; mask = 0xff;
 phase = "final-timeout-write";
 final = true;
 m->terminal_handoff_attempted = true;
 ret = raw_result = i2c_smbus_write_byte_data(m->client, reg, 0x84);
 if (ret > 0) ret = -EIO;
end:
 tb132fu_charge_bus_end(ret);
unlock:
 up(&m->io_gate);
 if (ret) {
  dev_err(&m->client->dev,
   "terminal hardware first failure phase=%s reg=%02x expected=%02x mask=%02x observed=%d raw_result=%d result=%d\n",
   phase, reg, wanted, mask, observed, raw_result, ret);
  poison(m, ret, reg, "shutdown-handoff");
 }
 /* A failed prefix must not leave new DRP intent behind. Re-admit the
  * existing quiet inverse through the same shared bus gate; a poisoned or
  * pump-owned bus still refuses it. Never access after attempting bf84.
  */
 if (ret && changed && !final)
  (void)quiet_hardware(m);
 return ret;
}

static void fitted_shutdown(struct i2c_client *client)
{
 struct fitted_tcpc *m = i2c_get_clientdata(client);
 int ret, incoming, quiesced;
 bool parked;

 mutex_lock(&m->lifetime);
 if (m->terminal_done) { mutex_unlock(&m->lifetime); return; }
 m->terminal_started = true;
 parked = m->suspended || m->terminal_parked;
 if (parked) m->terminal_parked = true;
 mutex_unlock(&m->lifetime);
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, true,
  dev_name(&client->dev), "tcpc:source", (unsigned long)fitted_source_retire);
 ret = parked ? -EBUSY : fitted_source_retire(m->source);
 if (!ret && m->source) {
  int enabled = regulator_is_enabled(m->source->vbus);
  ret = enabled < 0 ? enabled : enabled ? -EBUSY : 0;
 }
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, false,
  dev_name(&client->dev), "tcpc:source", (unsigned long)fitted_source_retire);
 incoming = tb132fu_primary_terminal_status();
 if (!ret) ret = incoming;
 mutex_lock(&m->lifetime);
 quiesced = fitted_terminal_quiesce(m);
 mutex_unlock(&m->lifetime);
 if (!ret) ret = quiesced;
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, true,
  dev_name(&client->dev), "tcpc:fault-join", (unsigned long)cancel_work_sync);
 cancel_work_sync(&m->fault_work);
 tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, false,
  dev_name(&client->dev), "tcpc:fault-join", (unsigned long)cancel_work_sync);
 mutex_lock(&m->lifetime);
 if (!ret && !m->terminal_parked) {
  /* Retained software objects do not quiet the actual controller. Restore
   * the previously selected checked hardware inverse only after all wire
   * owners/IRQ/work are joined, before the handoff takes its own bus gate. */
  tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, true,
   dev_name(&client->dev), "tcpc:hw-quiet", (unsigned long)quiet_hardware);
  ret = quiet_hardware(m);
  tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, false,
   dev_name(&client->dev), "tcpc:hw-quiet", (unsigned long)quiet_hardware);
  if (!ret) m->terminal_hw_quiet = true;
 }
 if (!ret) {
  tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, true,
   dev_name(&client->dev), "tcpc:handoff", (unsigned long)fitted_shutdown_handoff);
  ret = fitted_shutdown_handoff(m);
  tb132fu_aee_shutdown_progress(TB_SD_DRIVER_CALLBACK, false,
   dev_name(&client->dev), "tcpc:handoff", (unsigned long)fitted_shutdown_handoff);
 }
 m->terminal_result = ret;
 m->terminal_done = true;
 mutex_unlock(&m->lifetime);
 if (ret) dev_err(&client->dev, "terminal retained result=%d incoming=%d quiesced=%d; no object/provider release\n",
                  ret, incoming, quiesced);
 else dev_info(&client->dev, "terminal DRP/OPEN handoff complete; objects retained until remove\n");
}

static int fitted_suspend(struct device *dev)
{
 struct fitted_tcpc *m = dev_get_drvdata(dev);
 int ret;
 if (READ_ONCE(m->terminal_started)) return -EBUSY;
 if (m->source && (READ_ONCE(m->source->wanted) || READ_ONCE(m->source->held) ||
     READ_ONCE(m->source->error) || work_busy(&m->source->work))) return -EBUSY;
 mutex_lock(&m->lifetime);
 ret = atomic_read(&m->first_error);
 if (ret || m->stopping || !m->port) { ret = ret ?: -ESHUTDOWN; goto out; }
 m->retained_suspend = tb132fu_charge_bus_auto_active();
 if (m->retained_suspend) {
  ret = enable_irq_wake(m->irq);
  if (ret) goto out;
  m->wake_armed = true;
  /* Drain the thread before closing its I/O gate. Resume opens this gate
   * before joining any TCPM work which may be waiting for a transfer. */
  quiesce_irq(m);
  down(&m->io_gate);
  WRITE_ONCE(m->suspended, true);
  atomic_set(&m->irq_active, 1);
  enable_irq(m->irq);
 } else {
  ret = tcpm_tb132fu_attachment_owner(tcpci_get_tcpm_port(m->port), m->owner_epoch, false);
  if (ret) goto out;
  quiesce_irq(m);
  down(&m->io_gate);
  WRITE_ONCE(m->suspended, true);
 }
 ret = atomic_read(&m->first_error);
 if (ret) {
  WRITE_ONCE(m->suspended, false); up(&m->io_gate);
  if (m->wake_armed) { disable_irq_wake(m->irq); m->wake_armed = false; }
 }
out:
 mutex_unlock(&m->lifetime);
 return ret;
}
static int fitted_resume(struct device *dev)
{
 struct fitted_tcpc *m = dev_get_drvdata(dev);
 int ret;
 mutex_lock(&m->lifetime);
 if (m->wake_armed) { disable_irq_wake(m->irq); m->wake_armed = false; }
 if (m->suspended) {
  /* No IRQ thread may cross the transition with a stale no-I/O decision. */
  quiesce_irq(m);
  WRITE_ONCE(m->suspended, false);
  up(&m->io_gate);
 }
 if (m->terminal_io_closed) { mutex_unlock(&m->lifetime); return -ESHUTDOWN; }
 ret = atomic_read(&m->first_error);
 if (!ret && !m->stopping && m->port) {
  atomic_set(&m->irq_active, 1); enable_irq(m->irq);
  ret = initial_drain(m);
  if (!ret && !m->retained_suspend)
   ret = tcpm_tb132fu_attachment_owner(tcpci_get_tcpm_port(m->port), m->owner_epoch, true);
 }
 m->retained_suspend = false;
 mutex_unlock(&m->lifetime);
 return ret;
}
static DEFINE_SIMPLE_DEV_PM_OPS(fitted_pm, fitted_suspend, fitted_resume);
static const struct of_device_id fitted_match[] = {
 { .compatible = "mediatek,usb_type_c" }, { }
};
MODULE_DEVICE_TABLE(of, fitted_match);
static struct i2c_driver fitted_driver = {
 .driver = { .name = "tb132fu-mt6360-sink", .of_match_table = fitted_match,
             .suppress_bind_attrs = true,
             .pm = pm_sleep_ptr(&fitted_pm) },
 .probe = fitted_probe, .remove = fitted_remove, .shutdown = fitted_shutdown,
};
module_i2c_driver(fitted_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TB132FU fitted MT6360 Type-C sink owner; no charger control");

static int fitted_snapshot_readiness(struct fitted_tcpc *m)
{
 int error;
 lockdep_assert_held(&m->lifetime);
 error = atomic_read(&m->first_error);
 if (error) return error;
 if (m->stopping) return -ESHUTDOWN;
 if (m->suspended) return -EAGAIN;
 /* The PMU now publishes the source regulator before TCPM can probe.
  * Cold absence is availability, not a permanent electrical/device fault. */
 if (!m->ready) return -EPROBE_DEFER;
 if (!m->port) return -EUCLEAN;
 return 0;
}

int tb132fu_fitted_sink_snapshot(struct tb132fu_sink_snapshot *out)
{
 struct device_node *node = of_find_node_by_path(FITTED_NODE);
 struct i2c_client *client;
 struct fitted_tcpc *m;
 u64 irq;
 int ret = -ENODEV, level;
 if (!out) { of_node_put(node); return -EINVAL; }
 memset(out, 0, sizeof(*out));
 if (!node) return -ENODEV;
 client = of_find_i2c_device_by_node(node); of_node_put(node);
 if (!client) return -EPROBE_DEFER;
 if (!device_trylock(&client->dev)) {
  put_device(&client->dev); return -EAGAIN;
 }
 if (!client->dev.driver) { ret = -EPROBE_DEFER; goto done; }
 if (strcmp(client->dev.driver->name, "tb132fu-mt6360-sink")) { ret = -EXDEV; goto done; }
 m = i2c_get_clientdata(client); if (!m) { ret = -EPROBE_DEFER; goto done; }
 mutex_lock(&m->lifetime);
 ret = fitted_snapshot_readiness(m);
 if (ret) goto unlock;
 irq = atomic64_read(&m->irq_count);
 level = gpiod_get_value_cansleep(m->alert_gpio);
 if (level <= 0) { ret = level ?: -EAGAIN; goto unlock; }
 ret = tcpm_tb132fu_sink_snapshot(tcpci_get_tcpm_port(m->port), out);
 level = gpiod_get_value_cansleep(m->alert_gpio);
 if (!ret && (level <= 0 || irq != atomic64_read(&m->irq_count))) ret = level < 0 ? level : -ESTALE;
 if (!ret && atomic_read(&m->first_error)) ret = atomic_read(&m->first_error);
 if (!ret) out->owner_epoch = m->owner_epoch;
 if (ret) memset(out, 0, sizeof(*out));
unlock:
 mutex_unlock(&m->lifetime);
done:
 device_unlock(&client->dev); put_device(&client->dev); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_fitted_sink_snapshot);

/* The accepted entry may race the end of the threaded interrupt. Check
 * immediately, then wake on drain. A short timeout also covers TCPM work
 * completing after the IRQ. Never join the IRQ or hold irq_serial over TCPM.
 * Both observations remain inside the original 20 ms window. */
static int fitted_settle_pps_entry(struct fitted_tcpc *m,
 const struct tb132fu_pps_snapshot *accepted, int *level, int *transport_error)
{
 u64 start = ktime_get_boottime_ns(), deadline = start + 20 * NSEC_PER_MSEC;
 const char *stage = "deadline";
 u64 irq, drained, now;
 int ret;
 bool stable;

 while (ktime_get_boottime_ns() < deadline) {
  drained = atomic64_read(&m->irq_drained);
  stage = "readiness";
  ret = fitted_snapshot_readiness(m);
  if (ret) goto failed;
  irq = atomic64_read(&m->irq_count);
  stage = "gpio-before";
  *level = gpiod_get_value_cansleep(m->alert_gpio);
  if (*level < 0) { ret = *transport_error = *level; goto failed; }
  if (!*level) goto pending;
  stage = "irq-before";
  if (!mutex_trylock(&m->irq_serial)) goto pending;
  stable = irq == atomic64_read(&m->irq_count);
  mutex_unlock(&m->irq_serial);
  if (!stable) goto pending;
  ret = tcpm_tb132fu_confirm_accepted_pps(tcpci_get_tcpm_port(m->port),
                                         accepted, transport_error, &stage);
  if (ret == -EAGAIN && !*transport_error) goto pending;
  if (ret) goto failed;
  stage = "irq-after";
  if (!mutex_trylock(&m->irq_serial)) goto pending;
  *level = gpiod_get_value_cansleep(m->alert_gpio);
  stable = irq == atomic64_read(&m->irq_count);
  mutex_unlock(&m->irq_serial);
  if (*level < 0) {
   stage = "gpio-after";
   ret = *transport_error = *level;
   goto failed;
  }
  stage = "readiness-after";
  ret = fitted_snapshot_readiness(m);
  if (ret) goto failed;
  if (*level && stable && irq == atomic64_read(&m->irq_count)) {
   if (ktime_get_boottime_ns() < deadline) return 0;
   stage = "deadline";
   break;
  }
  stage = *level ? "irq-raced" : "gpio-after";
pending:
  now = ktime_get_boottime_ns();
  if (now >= deadline) break;
  wait_event_hrtimeout(m->alert_wait,
   atomic64_read(&m->irq_drained) != drained || atomic_read(&m->first_error),
   ns_to_ktime(min_t(u64, deadline - now, NSEC_PER_MSEC)));
 }
 ret = -ESTALE;
failed:
 dev_info_ratelimited(&m->client->dev,
  "PPS entry recheck failed stage=%s ret=%d wire=%llu alert=%d elapsed_ns=%llu\n",
  stage, ret, accepted->request_sequence, *level, ktime_get_boottime_ns() - start);
 return ret;
}

static int fitted_pps_transaction(const struct tb132fu_pps_snapshot *expected,
 enum tb132fu_pd_request mode, u32 mv, u32 ma, struct tb132fu_pps_snapshot *out,
 bool *current_limited)
{
 struct device_node *node;
 struct i2c_client *client;
 struct fitted_tcpc *m;
 u64 irq;
 int ret = -ENODEV, level, transport_error = 0;
 bool refresh = current_limited != NULL;
 bool request = expected && !refresh;
 bool idle = false;
 if (!out) return -EINVAL;
 memset(out, 0, sizeof(*out));
 node = of_find_node_by_path(FITTED_NODE);
 if (!node) return -ENODEV;
 client = of_find_i2c_device_by_node(node); of_node_put(node);
 if (!client) return -EPROBE_DEFER;
 /* Admission cannot wait for device_shutdown's TCPC device lock while
  * a caller owns the primary charger lock. Reject before any lifetime,
  * TCPM or hardware mutation; callers retain checked OFF/HZ and defer. */
 if (!device_trylock(&client->dev)) {
  put_device(&client->dev); return -EAGAIN;
 }
 if (!client->dev.driver) { ret = -EPROBE_DEFER; goto done; }
 if (strcmp(client->dev.driver->name, "tb132fu-mt6360-sink")) { ret = -EXDEV; goto done; }
 m = i2c_get_clientdata(client); if (!m) { ret = -EPROBE_DEFER; goto done; }
 mutex_lock(&m->lifetime);
 ret = fitted_snapshot_readiness(m);
 if (ret) goto unlock;
 irq = atomic64_read(&m->irq_count);
 level = gpiod_get_value_cansleep(m->alert_gpio);
 if (level < 0 || (!level && !refresh)) {
  ret = level ?: -EAGAIN;
  if (level < 0) transport_error = level;
  goto unlock;
 }
 if (refresh && level && mutex_trylock(&m->irq_serial)) {
  idle = irq == atomic64_read(&m->irq_count);
  mutex_unlock(&m->irq_serial);
 }
 /* A low alert or an IRQ still reading RX has not necessarily published
  * its first CC event yet. Only mode observation can wait for that IRQ.
  * Never return a cached snapshot or wait while holding the device. */
 if (refresh && !idle) {
  ret = -EINPROGRESS;
  goto unlock;
 }
 if (request)
  ret = tcpm_tb132fu_pd_request(tcpci_get_tcpm_port(m->port), expected, mode, mv, ma, out);
 else if (refresh)
  ret = tcpm_tb132fu_pps_mode_refresh(tcpci_get_tcpm_port(m->port),expected,out,current_limited);
 else ret = tcpm_tb132fu_pps_snapshot(tcpci_get_tcpm_port(m->port), out);
 transport_error = out->transport_error;
 level = gpiod_get_value_cansleep(m->alert_gpio);
 if (level < 0 && !transport_error) transport_error = level;
 if (!ret && refresh && level >= 0) {
  if (idle && level && mutex_trylock(&m->irq_serial)) {
   idle = irq == atomic64_read(&m->irq_count);
   mutex_unlock(&m->irq_serial);
  } else idle = false;
  if (!idle) ret = -EINPROGRESS;
 }
 if (!ret && !level && !transport_error && request && mode == TB132FU_PD_PPS &&
     !expected->pps_active && expected->voltage_mV == 5000 && ma == 1000 &&
     out->request_sequence && out->reply == TB132FU_PPS_REPLY_ACCEPTED) {
  ret = fitted_settle_pps_entry(m, out, &level, &transport_error);
  if (!ret)
   dev_info_ratelimited(&client->dev,"PPS entry verified after alert drain request=%llu\n",
                        out->request_sequence);
 }
 if (!ret && (level <= 0 || (!request && irq != atomic64_read(&m->irq_count)))) {
  dev_info_ratelimited(&client->dev,
   "PPS observer changed request=%u alert=%d irq=%llu->%llu epoch=%llu\n",
   request, level, irq, atomic64_read(&m->irq_count), m->owner_epoch);
  ret = level < 0 ? level : -ESTALE;
 }
 if (!ret && atomic_read(&m->first_error)) ret = atomic_read(&m->first_error);
 if (!ret && out->source.owner_epoch != m->owner_epoch) {
  dev_info_ratelimited(&client->dev,"PPS observer epoch stale request=%u epoch=%llu/%llu\n",
                       request,out->source.owner_epoch,m->owner_epoch);
  ret = -ESTALE;
 }
unlock:
 if (ret) {
  int first = atomic_read(&m->first_error);
  u64 completed_request = out->request_sequence;
  unsigned int reply = out->reply;
  if (first) transport_error = first;
  memset(out, 0, sizeof(*out));
  out->transport_error = transport_error;
  /* A response is historical wire evidence, never power authorization.
   * Retain it while discarding every failed voltage/source observation. */
  out->request_sequence = completed_request;
  out->reply = reply;
 }
 mutex_unlock(&m->lifetime);
done:
 device_unlock(&client->dev); put_device(&client->dev); return ret;
}
int tb132fu_fitted_pps_snapshot(struct tb132fu_pps_snapshot *out)
{ return fitted_pps_transaction(NULL, TB132FU_PD_RETURN5, 0, 0, out, NULL); }
int tb132fu_fitted_pps_mode_refresh(const struct tb132fu_pps_snapshot *expected,
 struct tb132fu_pps_snapshot *out, bool *current_limited)
{
 return fitted_pps_transaction(expected,TB132FU_PD_PPS,0,0,out,current_limited);
}
int tb132fu_fitted_pps_request(const struct tb132fu_pps_snapshot *expected,
 bool enable, u32 mv, u32 ma, struct tb132fu_pps_snapshot *out)
{
 if (!expected) return -EINVAL;
 return fitted_pps_transaction(expected, enable ? TB132FU_PD_PPS : TB132FU_PD_RETURN5,
                               mv, ma, out, NULL);
}
int tb132fu_fitted_fixed_request(const struct tb132fu_pps_snapshot *expected,
 bool enable, struct tb132fu_pps_snapshot *out)
{
 if (!expected) return -EINVAL;
 return fitted_pps_transaction(expected, enable ? TB132FU_PD_FIXED : TB132FU_PD_RETURN5,
                               enable ? expected->fixed_pd_mV : 5000,
                               enable ? expected->fixed_pd_mA : 0, out, NULL);
}

/* The blocking reboot coordinator calls this before device_shutdown holds
 * controller/provider device locks. No registry or regulator is removed. */
int tb132fu_fitted_terminal_begin(void)
{
 struct device_node *node;
 struct i2c_client *client;
 struct fitted_tcpc *m;
 int ret;

 node = of_find_node_by_path(FITTED_NODE);
 if (!node) return -ENODEV;
 client = of_find_i2c_device_by_node(node);
 of_node_put(node);
 if (!client) return -EPROBE_DEFER;
 /* Unlike ordinary admission, the pre-device-shutdown coordinator holds
  * no PMU/FLED/regulator/lifetime lock while joining this actual device. */
 device_lock(&client->dev);
 if (!client->dev.driver || strcmp(client->dev.driver->name, "tb132fu-mt6360-sink")) {
  ret = -EPROBE_DEFER;
  goto done;
 }
 m = i2c_get_clientdata(client);
 if (!m) { ret = -EPROBE_DEFER; goto done; }
 mutex_lock(&m->lifetime);
 m->terminal_started = true;
 if (m->suspended) ret = -EBUSY;
 else ret = m->port ? tcpm_tb132fu_terminal_begin(tcpci_get_tcpm_port(m->port)) : -ENODEV;
 mutex_unlock(&m->lifetime);
 if (!ret) ret = fitted_source_retire(m->source);
 if (!ret && m->source) {
  int enabled = regulator_is_enabled(m->source->vbus);
  ret = enabled < 0 ? enabled : enabled ? -EBUSY : 0;
 }
 if (!ret && atomic_read(&m->first_error)) ret = atomic_read(&m->first_error);
done:
 device_unlock(&client->dev);
 put_device(&client->dev);
 return ret;
}
