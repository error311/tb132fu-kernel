// SPDX-License-Identifier: GPL-2.0
/* TB132FU fitted NXP pen charger. No firmware downloads or device reset actor. */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/tb132fu-accessory.h>
#include <linux/input/tb132fu-pen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "tb132fu-ctn730-protocol.h"
#include "mtk_disp_notify.h"

#define CTN_NODE "/i2c7@11D03000/ctn730-wlc-charger@28"
#define CTN_TIMEOUT_MS 3000
#define CTN_INFO_TIMEOUT_MS 10000

enum ctn730_transport_stage { CTN_IO_NONE, CTN_IO_SEND, CTN_IO_HEADER, CTN_IO_PAYLOAD };

struct tb132fu_ctn730 {
	struct i2c_client *client;
	struct gpio_desc *ven, *reset, *interrupt;
	struct miscdevice misc;
	struct mutex control, lock;
	struct delayed_work command_work, deadline_work;
	wait_queue_head_t progress;
	struct ctn730_protocol protocol;
	atomic_t irq_disabled;
	bool enabled, retired, removing, controls_ready, misc_present, tx_retry;
	bool boost_held, wake_held, suspended, pm_transition, pm_idle, want_report;
	int irq, error, inverse_error, first_inverse_error, first_error, first_phase, first_pending;
	u64 generation, first_generation, deadline_ns, tx_packets;
	u64 app_generation, retry_ready_ns;
	u64 read_nacks;
	int io_stage, last_io_ret, first_io_stage, first_io_ret;
	u64 write_nacks, first_write_nack_ns, first_write_nack_generation;
	u8 rx[255], last_rx[16], last_tx[36], first_rx[16], first_tx[36];
	u8 last_tag, last_count, tx_count, first_tag, first_count, first_tx_count;
	/* Preserve the established private layout above. Device prepare/complete
	 * own PM; the display notifier queues ordinary asynchronous wire work. */
	struct notifier_block display_notifier;
	bool display_registered, pm_owned, pm_quiescing, pm_irq_pending, pm_drain;
	u64 pm_generation, pm_prepares, pm_restores;
	bool display_known, display_blank;
};

static BLOCKING_NOTIFIER_HEAD(ctn730_dock_notifiers);
static DEFINE_MUTEX(ctn730_dock_lock);
static unsigned long ctn730_dock_state = TB132FU_PEN_DOCK_UNKNOWN;

int tb132fu_pen_dock_register(struct notifier_block *nb)
{
	int ret;

	mutex_lock(&ctn730_dock_lock);
	ret = blocking_notifier_chain_register(&ctn730_dock_notifiers, nb);
	if (!ret)
		nb->notifier_call(nb, ctn730_dock_state, NULL);
	mutex_unlock(&ctn730_dock_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_pen_dock_register);

void tb132fu_pen_dock_unregister(struct notifier_block *nb)
{
	mutex_lock(&ctn730_dock_lock);
	blocking_notifier_chain_unregister(&ctn730_dock_notifiers, nb);
	mutex_unlock(&ctn730_dock_lock);
}
EXPORT_SYMBOL_GPL(tb132fu_pen_dock_unregister);

static const char *ctn730_charge_name(int value)
{
	static const char * const names[] = { "Unknown", "Charging", "Full", "Notcharging" };

	return value >= 0 && value < ARRAY_SIZE(names) ? names[value] : names[0];
}

static void ctn730_irq_mask(struct tb132fu_ctn730 *p, bool sync)
{
	if (atomic_cmpxchg(&p->irq_disabled, 0, 1) == 0)
		disable_irq_nosync(p->irq);
	if (sync)
		synchronize_irq(p->irq);
}

static void ctn730_irq_unmask(struct tb132fu_ctn730 *p)
{
	if (atomic_cmpxchg(&p->irq_disabled, 1, 0) == 1)
		enable_irq(p->irq);
}

static void ctn730_report_reply_retire(struct tb132fu_ctn730 *p, int old_pending)
{
	lockdep_assert_held(&p->lock);
	if (old_pending != 7 || p->protocol.pending >= 0 ||
	    p->protocol.phase != CTN_IDLE)
		return;
	/* ACK or a real detach completed this report operation. A deadline
	 * worker already waiting on this lock must see its ownership retired.
	 * command_work retains the wake hold until the ordinary handoff settles.
	 */
	p->deadline_ns = 0;
	p->retry_ready_ns = 0;
	p->tx_retry = false;
	cancel_delayed_work(&p->deadline_work);
}

static void ctn730_awake(struct tb132fu_ctn730 *p, bool hold)
{
	if (hold == p->wake_held)
		return;
	p->wake_held = hold;
	if (hold)
		pm_stay_awake(&p->client->dev);
	else
		pm_relax(&p->client->dev);
}

/* State lock held. The chip's fitted VEN low operation is the K52 power
 * inverse. Uncertain host DMA remains owned by the native I2C provider.
 */
static void ctn730_power_off(struct tb132fu_ctn730 *p)
{
	int ret;

	gpiod_set_value_cansleep(p->ven, 0);
	p->enabled = false;
	if (p->boost_held) {
		ret = tb132fu_accessory_pen_power(&p->client->dev, false);
		p->inverse_error = ret;
		if (!ret)
			p->boost_held = false;
		else if (!p->first_inverse_error)
			p->first_inverse_error = ret;
	}
}

static void ctn730_fault(struct tb132fu_ctn730 *p, int error)
{
	if (error >= 0 || p->error)
		return;
	p->error = error;
	if (!p->first_error) {
		p->first_error = error;
		p->first_io_stage = p->io_stage; p->first_io_ret = p->last_io_ret;
		p->first_phase = p->protocol.phase;
		p->first_pending = p->protocol.pending;
		p->first_generation = p->generation;
		p->first_tag = p->last_tag; p->first_count = p->last_count;
		p->first_tx_count = p->tx_count;
		memcpy(p->first_tx, p->last_tx, sizeof(p->first_tx));
		memcpy(p->first_rx, p->last_rx, sizeof(p->first_rx));
	}
	dev_err(&p->client->dev,
		"first pen operation failure=%d phase=%u pending=%d rx=%02x/%u status=%u generation=%llu; stopping this charger\n",
		error, p->protocol.phase, p->protocol.pending, p->last_tag,
		p->last_count, p->protocol.firmware_status,
		(unsigned long long)p->generation);
	ctn730_irq_mask(p, false);
	ctn730_power_off(p);
	p->protocol.phase = CTN_FAULT;
	p->protocol.firmware_ready = false;
	p->protocol.charge_state = 0;
	if (p->protocol.app_pending) {
		p->protocol.app_success = false;
		p->protocol.app_result = true;
		p->protocol.app_error = error;
	}
	p->deadline_ns = 0; p->tx_retry = false; p->retry_ready_ns = 0; p->io_stage = CTN_IO_NONE;
	p->pm_idle = false;
	/* A later explicit OFF joins both workers/IRQ before a new BEGIN. */
	p->retired = false;
	cancel_delayed_work(&p->command_work);
	cancel_delayed_work(&p->deadline_work);
	ctn730_awake(p, false);
}

/* K52 retransmits a rejected complete packet after100ms. Limit that policy
 * to the protocol implemented here; firmware download commands do not exist.
 * A retry never supplies an ACK, advances phase, or renews its deadline.
 */
static bool ctn730_retryable_packet(const struct tb132fu_ctn730 *p)
{
 const u8 *b=p->last_tx;
 if(p->protocol.pending!=b[0] || p->tx_count!=b[1]+2) return false;
 switch(b[0]) {
 case 0:
  return p->protocol.phase==CTN_WAIT_NORMAL && b[1]==1 && b[2]==0;
 case 0x10:
  return p->protocol.phase==CTN_ENABLE && b[1]==2 && b[2]==0xf4 && b[3]==1;
 case 0x11:
  return p->protocol.phase==CTN_DISABLE && !b[1];
 case 6:
  return (p->protocol.phase==CTN_RF_ON && b[1]==1 && b[2]==1) ||
   (p->protocol.phase==CTN_RF_OFF && b[1]==1 && b[2]==2) ||
   (p->protocol.phase==CTN_MAC && b[1]==3 && b[2]==9 && b[3]==0x10 && b[4]==1);
 case 7:
  return p->protocol.phase==CTN_REPORT && b[1]==2 && b[2]==0 && b[3]<=1;
 case 0x20:
  return p->protocol.phase==CTN_APP_ENABLE && !b[1];
 case 0x21:
  return p->protocol.phase==CTN_APP_DISABLE && !b[1];
 case 0x23:
  return p->protocol.phase==CTN_APP_SEND && b[1]>=2 && b[1]<=33 && b[2]==1;
 default:
  return false;
 }
}

static bool ctn730_report_target(const struct tb132fu_ctn730 *p)
{
	return p->want_report && !p->display_blank;
}

static unsigned int ctn730_command_timeout_ms(const struct tb132fu_ctn730 *p)
{
	/* Full-pen INFO traffic has shown repeated, explicitly retryable NACKs
	 * through the old3s limit even outside PM. Keep a finite awake deadline
	 * for this command; other commands and individual reads keep3s. */
	return p->protocol.phase == CTN_REPORT && p->protocol.pending == 7 ?
		CTN_INFO_TIMEOUT_MS : CTN_TIMEOUT_MS;
}

static void ctn730_drive(struct tb132fu_ctn730 *p)
{
	struct ctn730_command cmd;
	unsigned int delay;
	u64 now, remaining;
	int ret;
	bool retry;

	if (!p->enabled || p->error || p->removing || p->suspended ||
	    p->pm_drain || (p->pm_owned && !p->pm_quiescing))
		return;
	now = ktime_get_boottime_ns();
	/* An ACK can arrive after the controller returned a NACK. Consuming
	 * that owned reply retires the queued retry instead of duplicating it.
	 */
	if (p->tx_retry && p->protocol.pending != p->last_tx[0])
		p->tx_retry = false;
	retry = p->tx_retry;
	delay = 0;
	if (retry) {
		if (!p->deadline_ns || now >= p->deadline_ns) {
			ctn730_fault(p, -ETIMEDOUT); return;
		}
		if (now < p->retry_ready_ns) {
			delay = DIV_ROUND_UP_ULL(p->retry_ready_ns - now, NSEC_PER_MSEC);
			ret = 0;
		} else ret = 1;
	} else {
		ret = ctn730_protocol_next(&p->protocol, div_u64(now, NSEC_PER_MSEC),
			!p->pm_transition, &cmd, &delay);
	}
	if (ret < 0) { ctn730_fault(p, ret); return; }
	if (ret) {
		if (!retry) {
			p->last_tx[0] = cmd.opcode; p->last_tx[1] = cmd.count;
			memcpy(p->last_tx + 2, cmd.data, cmd.count);
			p->tx_count = cmd.count + 2;
			p->deadline_ns = now + (u64)ctn730_command_timeout_ms(p) * NSEC_PER_MSEC;
		}
		p->tx_packets++;
		/* Own wake before a potentially blocking transfer, not afterward. */
		ctn730_awake(p, true);
		p->io_stage = CTN_IO_SEND;
		ret = i2c_master_send(p->client, (const char *)p->last_tx, p->tx_count);
		p->last_io_ret = ret;
		if (ret != p->tx_count) {
			/* Preserve the complete K52 control transaction, including
			 * disable/RF/MAC/report/app phases. Only an actual negative
			 * NACK/controller rejection retries the still-owned packet.
			 * Provider DMA poison, short writes and other errors stop.
			 */
			if (ret == -ENXIO && ctn730_retryable_packet(p)) {
				p->write_nacks++;
				if (!p->first_write_nack_ns) {
					p->first_write_nack_ns = now;
					p->first_write_nack_generation = p->generation;
				}
				p->tx_retry = true; delay = 100;
				p->retry_ready_ns = now + 100ULL * NSEC_PER_MSEC;
			} else {
				ctn730_fault(p, ret < 0 ? ret : -EIO); return;
			}
		} else p->tx_retry = false;
		p->io_stage = CTN_IO_NONE;
	}
	if (delay)
		mod_delayed_work(system_wq, &p->command_work, msecs_to_jiffies(delay));
	if (ctn730_protocol_busy(&p->protocol)) {
		/* Ordinary asynchronous commands hold wake through the actual ACK.
		 * Device prepare never starts or waits for a new command. */
		if (!p->pm_quiescing)
			ctn730_awake(p, true);
		if (!p->deadline_ns)
			p->deadline_ns = now + (u64)ctn730_command_timeout_ms(p) * NSEC_PER_MSEC;
		now = ktime_get_boottime_ns();
		if (now >= p->deadline_ns) { ctn730_fault(p, -ETIMEDOUT); return; }
		remaining = DIV_ROUND_UP_ULL(p->deadline_ns - now, NSEC_PER_MSEC);
		mod_delayed_work(system_wq, &p->deadline_work, msecs_to_jiffies(remaining));
	} else {
		p->deadline_ns = 0;
		cancel_delayed_work(&p->deadline_work);
		ctn730_awake(p, false);
	}
	p->pm_idle = p->pm_transition && p->protocol.phase == CTN_IDLE &&
		p->protocol.pending < 0 &&
		ctn730_protocol_report_parked(&p->protocol);
}

static void ctn730_emit(struct tb132fu_ctn730 *p)
{
	unsigned long state = TB132FU_PEN_DOCK_UNKNOWN;

	/* Existing emitters are outside p->lock: the uevent takes it too.
	 * Serialize snapshot/publication to prevent stale concurrent replay.
	 */
	mutex_lock(&ctn730_dock_lock);
	mutex_lock(&p->lock);
	if (p->enabled && !p->removing && !p->error &&
	    p->protocol.firmware_ready)
		state = p->protocol.attached ? TB132FU_PEN_ATTACHED :
			TB132FU_PEN_DETACHED;
	mutex_unlock(&p->lock);
	if (state != ctn730_dock_state) {
		ctn730_dock_state = state;
		blocking_notifier_call_chain(&ctn730_dock_notifiers, state, NULL);
	}
	mutex_unlock(&ctn730_dock_lock);
	if (READ_ONCE(p->misc_present))
		kobject_uevent(&p->misc.this_device->kobj, KOBJ_CHANGE);
}

static void ctn730_pm_clear_drain(struct tb132fu_ctn730 *p)
{
	bool owned = p->pm_drain;

	p->pm_drain = false;
	p->pm_irq_pending = false;
	/* This deadline belongs to delivery, not to a protocol ACK. */
	if (owned && !ctn730_protocol_busy(&p->protocol)) {
		p->deadline_ns = 0;
		cancel_delayed_work(&p->deadline_work);
		ctn730_awake(p, false);
	}
}

static bool ctn730_pm_check_drain(struct tb132fu_ctn730 *p)
{
	int level;

	if (!p->pm_drain)
		return true;
	if (!p->enabled || p->error || p->removing || p->suspended)
		return false;
	level = gpiod_get_value_cansleep(p->interrupt);
	if (level < 0) {
		ctn730_fault(p, level);
		return false;
	}
	if (level)
		return false;
	ctn730_pm_clear_drain(p);
	return true;
}

static void ctn730_command_work(struct work_struct *work)
{
	struct tb132fu_ctn730 *p = container_of(to_delayed_work(work),
		struct tb132fu_ctn730, command_work);
	bool failed;

	mutex_lock(&p->lock);
	if (ctn730_pm_check_drain(p))
		ctn730_drive(p);
	failed = p->error != 0;
	mutex_unlock(&p->lock);
	wake_up_all(&p->progress);
	if (failed)
		ctn730_emit(p);
}

static void ctn730_deadline_work(struct work_struct *work)
{
	struct tb132fu_ctn730 *p = container_of(to_delayed_work(work),
		struct tb132fu_ctn730, deadline_work);
	u64 now, remaining;
	bool failed = false;

	mutex_lock(&p->lock);
	/* A high-at-POST/low-before-IRQ edge need not deliver another interrupt.
	 * Recheck once here before expiring the bounded delivery deadline. */
	if (p->pm_drain && ctn730_pm_check_drain(p))
		ctn730_drive(p);
	now = ktime_get_boottime_ns();
	if (p->enabled && p->deadline_ns && !p->removing) {
		if (now >= p->deadline_ns) {
			ctn730_fault(p, -ETIMEDOUT); failed = true;
		} else {
			remaining = DIV_ROUND_UP_ULL(p->deadline_ns - now, NSEC_PER_MSEC);
			mod_delayed_work(system_wq, &p->deadline_work, msecs_to_jiffies(remaining));
		}
	}
	mutex_unlock(&p->lock);
	wake_up_all(&p->progress);
	if (failed)
		ctn730_emit(p);
}

/* The K52 receiver defers an unacknowledged read by2ms. Only an explicit
 * pure NACK can retry: an unknown/partial transaction remains a real failure.
 * Header/data stay one owned packet under the state mutex. A deasserted IRQ
 * before a header means no packet, not a fabricated response. The original
 * command deadline still bounds a pending reply; unsolicited reads use3s.
 * OFF/PM already join this IRQ outside the state mutex.
 */
static int ctn730_receive(struct tb132fu_ctn730 *p, u8 *buffer, unsigned int count,
 bool header)
{
 u64 now = ktime_get_boottime_ns();
 u64 end = now + (u64)CTN_TIMEOUT_MS * NSEC_PER_MSEC;
 int ret, level;

 if (p->deadline_ns && p->deadline_ns < end) end = p->deadline_ns;
 for (;;) {
  if (header) {
   level = gpiod_get_value_cansleep(p->interrupt);
   if (level < 0) { p->last_io_ret = level; return level; }
   if (!level) return 0;
  }
  if (ktime_get_boottime_ns() >= end) return -ETIMEDOUT;
  ret = i2c_master_recv(p->client, (char *)buffer, count);
  p->last_io_ret = ret;
  if (ret == count) return ret;
  if (ret >= 0) return -EIO;
  if (ret != -ENXIO) return ret;
  p->read_nacks++;
  usleep_range(2000, 3000);
 }
}

static irqreturn_t ctn730_interrupt(int irq, void *data)
{
	struct tb132fu_ctn730 *p = data;
	u8 header[2];
	bool changed = false;
	int ret, level, old_pending;

	mutex_lock(&p->lock);
	if (!p->enabled || p->removing)
		goto unlock;
	if (p->suspended) {
		/* No adapter access until resume. A level IRQ must be masked once
		 * after recording the real wake, then drained after restoration. */
		p->pm_irq_pending = true;
		pm_wakeup_event(&p->client->dev, 0);
		ctn730_irq_mask(p, false);
		goto unlock;
	}
	level = gpiod_get_value_cansleep(p->interrupt);
	if (level < 0) { ctn730_fault(p, level); goto unlock; }
	if (!level) {
		/* POST may have sampled high before this thread saw the line
		 * retire. Quiet GPIO retires only the delivery latch, not an ACK. */
		if (p->pm_drain || p->pm_irq_pending) {
			ctn730_pm_clear_drain(p);
			mod_delayed_work(system_wq, &p->command_work, 0);
		}
		goto unlock;
	}
	p->io_stage = CTN_IO_HEADER;
	ret = ctn730_receive(p, header, sizeof(header), true);
	if (!ret) {
		p->io_stage = CTN_IO_NONE;
		if (p->pm_drain || p->pm_irq_pending) {
			ctn730_pm_clear_drain(p);
			mod_delayed_work(system_wq, &p->command_work, 0);
		}
		goto unlock;
	}
	if (ret != sizeof(header)) { ctn730_fault(p, ret < 0 ? ret : -EIO); goto unlock; }
	p->last_tag = header[0]; p->last_count = header[1];
	memset(p->last_rx, 0, sizeof(p->last_rx));
	if (header[1]) {
		p->io_stage = CTN_IO_PAYLOAD;
		ret = ctn730_receive(p, p->rx, header[1], false);
		if (ret != header[1]) { ctn730_fault(p, ret < 0 ? ret : -EIO); goto unlock; }
	}
	memset(p->last_rx, 0, sizeof(p->last_rx));
	memcpy(p->last_rx, p->rx, min_t(size_t, header[1], sizeof(p->last_rx)));
	p->io_stage = CTN_IO_NONE;
	old_pending = p->protocol.pending;
	ret = ctn730_protocol_receive(&p->protocol, header[0], p->rx, header[1], &changed);
	if (ret) { ctn730_fault(p, ret); goto unlock; }
	ctn730_report_reply_retire(p, old_pending);
	ctn730_pm_clear_drain(p);
	/* Device prepare admits no pending command. Any actual packet while PM
	 * owns the device remains a real wake, never an invented quiet state. */
	if (p->pm_owned && (!p->pm_quiescing || (header[0] & 0xc0) == 0x80))
		pm_wakeup_event(&p->client->dev, 0);
	/* K52 reads one complete frame per level-triggered interrupt, then
	 * waits 5ms. The line may still be high while the consumed frame
	 * retires; immediately reading it again caused the observed -121.
	 * Keep the state lock through turnaround, and let the existing worker
	 * send the next command only after this receiver has settled.
	 */
	usleep_range(5000, 6000);
	mod_delayed_work(system_wq, &p->command_work, 0);
unlock:
	changed |= p->error != 0;
	mutex_unlock(&p->lock);
	wake_up_all(&p->progress);
	if (changed)
		ctn730_emit(p);
	return IRQ_HANDLED;
}

/* Control lock serializes userspace, PM and removal. Join asynchronous users
 * outside the state lock; an IRQ or worker may be waiting for that lock.
 */
static int ctn730_retire(struct tb132fu_ctn730 *p, bool removing)
{
	int ret;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (p->pm_owned && !removing) {
		mutex_unlock(&p->lock);
		mutex_unlock(&p->control);
		return -EBUSY;
	}
	p->removing |= removing;
	if (p->retired) {
		mutex_unlock(&p->lock); mutex_unlock(&p->control);
		return 0;
	}
	p->pm_transition = true;
	ctn730_irq_mask(p, false);
	mutex_unlock(&p->lock);
	synchronize_irq(p->irq);
	cancel_delayed_work_sync(&p->command_work);
	cancel_delayed_work_sync(&p->deadline_work);
	mutex_lock(&p->lock);
	ctn730_power_off(p);
	p->protocol.phase = CTN_STOPPED; p->protocol.pending = -1;
	p->protocol.firmware_ready = false; p->protocol.charge_state = 0;
	p->protocol.attached = false; p->protocol.level = -1;
	p->deadline_ns = 0; p->pm_transition = false; p->pm_idle = false; p->tx_retry = false;
	p->pm_owned = false; p->pm_quiescing = false;
	p->pm_irq_pending = false; p->pm_drain = false;
	ret = p->boost_held ? (p->inverse_error ?: -EIO) : 0;
	p->error = ret; /* Actual OFF/inverse acknowledged; first failure stays immutable. */
	p->retired = !ret;
	ctn730_awake(p, false);
	mutex_unlock(&p->lock);
	mutex_unlock(&p->control);
	wake_up_all(&p->progress);
	return ret;
}

static int ctn730_start(struct tb132fu_ctn730 *p)
{
	int ret;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (p->removing || p->suspended || p->pm_transition ||
	    p->pm_owned || p->pm_drain) { ret = -EBUSY; goto out; }
	if (p->enabled) { ret = 0; goto out; }
	if (!p->retired || p->error) { ret = -EUCLEAN; goto out; }
	ret = tb132fu_accessory_pen_power(&p->client->dev, true);
	if (ret)
		goto out;
	p->boost_held = true; p->enabled = true; p->retired = false;
	p->generation++;
	p->io_stage = CTN_IO_NONE; p->last_io_ret = 0; p->tx_retry = false; p->tx_packets = 0; p->last_tag = 0; p->last_count = 0; p->tx_count = 0;
	memset(p->last_tx, 0, sizeof(p->last_tx));
	memset(p->last_rx, 0, sizeof(p->last_rx));
	ctn730_protocol_init(&p->protocol);
	p->protocol.report_target = ctn730_report_target(p);
	ctn730_awake(p, true);
	gpiod_set_value_cansleep(p->ven, 1);
	gpiod_set_value_cansleep(p->reset, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->reset, 1); /* Only the fitted NXP chip, as K52. */
	p->deadline_ns = ktime_get_boottime_ns() + (u64)CTN_TIMEOUT_MS * NSEC_PER_MSEC;
	mod_delayed_work(system_wq, &p->deadline_work, msecs_to_jiffies(CTN_TIMEOUT_MS));
out:
	mutex_unlock(&p->lock);
	if (!ret)
		ctn730_irq_unmask(p);
	mutex_unlock(&p->control);
	return ret;
}

static struct tb132fu_ctn730 *ctn730_from_misc(const struct device *dev)
{
	return container_of(dev_get_drvdata(dev), struct tb132fu_ctn730, misc);
}

static int ctn730_uevent(const struct device *dev, struct kobj_uevent_env *env)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	int attached, level, charge, ret;
	bool result, success;
	u64 generation;
	u8 mac[6];

	mutex_lock(&p->lock);
	attached = p->protocol.attached; level = p->protocol.level;
	charge = p->protocol.charge_state;
	memcpy(mac, p->protocol.mac, sizeof(mac));
	result = p->protocol.app_result; success = p->protocol.app_success;
	generation = p->app_generation;
	mutex_unlock(&p->lock);
#define CTN_ENV(...) do { ret = add_uevent_var(env, __VA_ARGS__); if (ret) return ret; } while (0)
	CTN_ENV("ATTACHED=%d", attached);
	CTN_ENV("CHARGING_STATE=%s", ctn730_charge_name(charge));
	if (level >= 0) CTN_ENV("LEVEL=%d", level);
	CTN_ENV("MAC=%02X:%02X:%02X:%02X:%02X:%02X", mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
	if (result) CTN_ENV("WRITEPENDATA=%d", success);
#undef CTN_ENV
	if (result) {
		mutex_lock(&p->lock);
		if (p->app_generation == generation)
			p->protocol.app_result = false;
		mutex_unlock(&p->lock);
	}
	return 0;
}

static const struct device_type ctn730_type = {
	.name = "nfc_charger",
	.uevent = ctn730_uevent,
};

#define CTN_INT_ATTR(_name, _value) \
static ssize_t _name##_show(struct device *dev, struct device_attribute *attr, char *buf) \
{ \
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev); \
	ssize_t ret; \
	mutex_lock(&p->lock); ret = sysfs_emit(buf, "%d\n", (int)(_value)); \
	mutex_unlock(&p->lock); return ret; \
}
CTN_INT_ATTR(enable, p->enabled)
CTN_INT_ATTR(level, p->protocol.level)
CTN_INT_ATTR(attached, p->protocol.attached)

static ssize_t charge_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "%s\n", ctn730_charge_name(p->protocol.charge_state));
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t mac_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	const u8 *m = p->protocol.mac;
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "%02X:%02X:%02X:%02X:%02X:%02X\n", m[5], m[4], m[3], m[2], m[1], m[0]);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "%02x%02x", p->protocol.firmware[0], p->protocol.firmware[1]);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	const char *name;
	ssize_t ret;

	mutex_lock(&p->lock);
	if (!p->enabled || !p->protocol.firmware_ready)
		name = "status_unkown";
	else if (p->protocol.phase == CTN_IDLE)
		name = p->protocol.attached ? "detected" : "detecting";
	else if (p->protocol.phase == CTN_ENABLE)
		name = "initialized";
	else if (p->protocol.phase == CTN_MAC)
		name = "rf_on";
	else if (p->protocol.phase == CTN_RF_OFF)
		name = "mac_getted";
	else
		name = "detecting";
	ret = sysfs_emit(buf, "%s\n", name);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t native_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf,
		"version=1 enabled=%u retired=%u firmware_ready=%u phase=%u pending=%d attached=%u normal_device=%u have_mac=%u level=%d charge_state=%d last_charge_event=%u report_active=%u report_known=%u suspended=%u pm_transition=%u error=%d inverse_error=%d first_inverse_error=%d first_error=%d first_phase=%d first_pending=%d generation=%llu first_generation=%llu tx_packets=%llu rx_packets=%llu ignored=%llu mac_error=%d app_error=%d deadline_ns=%llu tx_retry=%u write_nacks=%llu first_write_nack_ns=%llu first_write_nack_generation=%llu read_nacks=%llu io_stage=%d last_io_ret=%d first_io_stage=%d first_io_ret=%d pm_owned=%u pm_quiescing=%u pm_irq_pending=%u pm_drain=%u pm_generation=%llu pm_prepares=%llu pm_restores=%llu last_device_event=%u display_known=%u display_blank=%u\n",
		p->enabled, p->retired, p->protocol.firmware_ready, p->protocol.phase,
		p->protocol.pending, p->protocol.attached, p->protocol.normal_device,
		p->protocol.have_mac, p->protocol.level, p->protocol.charge_state,
		p->protocol.last_charge_event, p->protocol.report_active,
		p->protocol.report_known, p->suspended,
		p->pm_transition, p->error, p->inverse_error, p->first_inverse_error,
		p->first_error, p->first_phase, p->first_pending,
		(unsigned long long)p->generation, (unsigned long long)p->first_generation,
		(unsigned long long)p->tx_packets, (unsigned long long)p->protocol.messages,
		(unsigned long long)p->protocol.ignored, p->protocol.mac_error,
		p->protocol.app_error, (unsigned long long)p->deadline_ns,
		p->tx_retry, (unsigned long long)p->write_nacks,
		(unsigned long long)p->first_write_nack_ns,
		(unsigned long long)p->first_write_nack_generation,
		(unsigned long long)p->read_nacks, p->io_stage, p->last_io_ret,
		p->first_io_stage, p->first_io_ret, p->pm_owned, p->pm_quiescing,
		p->pm_irq_pending, p->pm_drain, (unsigned long long)p->pm_generation,
		(unsigned long long)p->pm_prepares, (unsigned long long)p->pm_restores,
		p->protocol.last_device_event, p->display_known, p->display_blank);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t native_trace_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "last_tx=%*ph\nlast_rx=%02x/%u:%*ph\nfirst_tx=%*ph\nfirst_rx=%02x/%u:%*ph\n",
		p->tx_count, p->last_tx, p->last_tag, p->last_count,
		(int)min_t(size_t, p->last_count, sizeof(p->last_rx)), p->last_rx,
		p->first_tx_count, p->first_tx, p->first_tag, p->first_count,
		(int)min_t(size_t, p->first_count, sizeof(p->first_rx)), p->first_rx);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!READ_ONCE(p->controls_ready) || READ_ONCE(p->removing))
		return -ENODEV;
	ret = enable ? ctn730_start(p) : ctn730_retire(p, false);
	if (!ret) ctn730_emit(p);
	return ret ? ret : count;
}

static ssize_t info_report_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	bool value;
	int ret = kstrtobool(buf, &value);

	if (ret) return ret;
	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (!p->controls_ready || p->removing) { ret = -ENODEV; goto out; }
	p->want_report = value;
	/* Keep the requested setting, with physical reporting quiescent while
	 * the primary display is blank; complete owns changes during device PM. */
	if (!p->suspended && !p->pm_transition && !p->pm_owned && !p->pm_drain) {
		p->protocol.report_target = ctn730_report_target(p);
		ctn730_drive(p);
	}
	ret = p->error;
out:
	mutex_unlock(&p->lock); mutex_unlock(&p->control);
	return ret ? ret : count;
}

static int ctn730_queue_param(struct tb132fu_ctn730 *p, const u8 *bytes, size_t count)
{
	int ret;

	if (!count || count > sizeof(p->protocol.param))
		return -E2BIG;
	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (!p->controls_ready || p->removing) { ret = -ENODEV; goto out; }
	if (!p->enabled || p->error || !p->protocol.have_mac || !p->protocol.attached) {
		ret = -EAGAIN; goto out;
	}
	if (p->suspended || p->pm_transition || p->pm_owned || p->pm_drain ||
	    ctn730_protocol_busy(&p->protocol) ||
	    p->protocol.app_pending) { ret = -EBUSY; goto out; }
	memcpy(p->protocol.param, bytes, count);
	p->protocol.param_len = count; p->protocol.app_pending = true;
	p->app_generation++;
	ctn730_drive(p);
	ret = p->error;
out:
	mutex_unlock(&p->lock); mutex_unlock(&p->control);
	return ret;
}

static ssize_t param_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	int ret = ctn730_queue_param(ctn730_from_misc(dev), (const u8 *)buf, count);

	return ret ? ret : count;
}

static ssize_t pen_cmd_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	static const u8 ping[] = { 0xaa, 0x55, 0xcc, 0x33 };
	int ret = ctn730_queue_param(ctn730_from_misc(dev), ping, sizeof(ping));

	return ret ? ret : count;
}

static ssize_t reget_mac_store(struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	bool value;
	int ret = kstrtobool(buf, &value);

	if (ret || !value) return ret ? ret : count;
	mutex_lock(&p->control); mutex_lock(&p->lock);
	if (!p->controls_ready || p->removing) { ret = -ENODEV; goto out; }
	if (!p->enabled || p->error || !p->protocol.normal_device || !p->protocol.attached) {
		ret = -EAGAIN; goto out;
	}
	if (p->suspended || p->pm_transition || p->pm_owned || p->pm_drain ||
	    ctn730_protocol_busy(&p->protocol)) {
		ret = -EBUSY; goto out;
	}
	p->protocol.have_mac = false; p->protocol.mac_attempted = false;
	memset(p->protocol.mac, 0, sizeof(p->protocol.mac));
	ctn730_drive(p); ret = p->error;
out:
	mutex_unlock(&p->lock); mutex_unlock(&p->control);
	return ret ? ret : count;
}

static ssize_t report_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "version=1 available=1 requested=%u target=%u applicable=%u parked=%u known=%u active=%u phase=%u pending=%d cancellations=%llu\n",
		p->want_report, p->protocol.report_target,
		ctn730_protocol_report_applicable(&p->protocol),
		ctn730_protocol_report_parked(&p->protocol),
		p->protocol.report_known, p->protocol.report_active,
		p->protocol.phase, p->protocol.pending,
		(unsigned long long)p->protocol.report_cancellations);
	mutex_unlock(&p->lock);
	return ret;
}
static DEVICE_ATTR_RO(report_state);

/* Init requests one cached uevent after its framework listener is registered.
 * Keep this separate from Lenovo's vendor-labelled legacy uevent node. No I2C,
 * controller command, work, deadline or wake source is acquired by this ABI.
 */
static ssize_t snapshot_event_store(struct device *dev,
 struct device_attribute *attr, const char *buf, size_t count)
{
 struct tb132fu_ctn730 *p = ctn730_from_misc(dev);
 int ret;

 if (!sysfs_streq(buf, "change")) return -EINVAL;
 mutex_lock(&p->control);
 mutex_lock(&p->lock);
 ret = p->removing || !p->misc_present ? -ENODEV : p->error ?:
  (!p->enabled || !p->protocol.firmware_ready ? -EAGAIN : 0);
 mutex_unlock(&p->lock);
 if (!ret) ret = kobject_uevent(&dev->kobj, KOBJ_CHANGE);
 mutex_unlock(&p->control);
 return ret ?: count;
}
static DEVICE_ATTR_WO(snapshot_event);

static DEVICE_ATTR_RW(enable);
static DEVICE_ATTR_RO(level);
static DEVICE_ATTR_RO(attached);
static DEVICE_ATTR_RO(charge_state);
static DEVICE_ATTR_RO(mac);
static DEVICE_ATTR_RO(version);
static DEVICE_ATTR_RO(status);
static DEVICE_ATTR_RO(native_state);
static DEVICE_ATTR_RO(native_trace);
static DEVICE_ATTR_WO(info_report);
static DEVICE_ATTR_WO(param);
static DEVICE_ATTR_WO(pen_cmd);
static DEVICE_ATTR_WO(reget_mac);
static struct attribute *ctn730_attrs[] = {
	&dev_attr_enable.attr, &dev_attr_level.attr, &dev_attr_attached.attr,
	&dev_attr_charge_state.attr, &dev_attr_mac.attr, &dev_attr_version.attr,
	&dev_attr_status.attr, &dev_attr_native_state.attr, &dev_attr_native_trace.attr,
	&dev_attr_report_state.attr, &dev_attr_snapshot_event.attr,
	&dev_attr_info_report.attr, &dev_attr_param.attr, &dev_attr_pen_cmd.attr,
	&dev_attr_reget_mac.attr, NULL,
};
ATTRIBUTE_GROUPS(ctn730);

/* Finish the acknowledged INFO transaction before the system owner starts
 * parking shared providers. No new bus transaction is started by ->suspend. */
static int ctn730_pm_prepare(struct tb132fu_ctn730 *p)
{
	int ret = 0;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (p->removing || p->error) { ret = p->error ?: -ENODEV; goto unlock; }
	if (p->pm_owned || p->suspended || p->pm_drain || p->wake_held ||
	    ctn730_protocol_busy(&p->protocol)) { ret = -EBUSY; goto unlock; }
	/* Slow wire preparation owns a normal wake hold BEFORE Android saves
	 * wakeup_count. Never start/wait for it inside SYSTEM10s/charger6s entry. */
	if (p->enabled &&
	    ((p->protocol.report_target &&
	      ctn730_protocol_report_applicable(&p->protocol)) ||
	     !ctn730_protocol_report_parked(&p->protocol))) {
		ret = -EBUSY;
		goto unlock;
	}
	p->pm_owned = true;
	p->pm_generation = p->generation;
	p->pm_transition = true;
	p->pm_quiescing = false;
	/* No pending wire operation. K52 skips INFO for a full/absent pen;
	 * that does not convert report_known=0 into an acknowledged OFF.
	 */
	p->pm_idle = true;
	p->pm_prepares++;
unlock:
	mutex_unlock(&p->lock);
	mutex_unlock(&p->control);
	return ret;
}

static int ctn730_suspend(struct device *dev)
{
	struct tb132fu_ctn730 *p = i2c_get_clientdata(to_i2c_client(dev));
	bool wake;
	int ret = 0;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (p->removing || p->error) { ret = p->error ?: -ENODEV; goto unlock; }
	if (!p->pm_owned || p->pm_generation != p->generation || !p->pm_idle ||
	    (p->enabled && (ctn730_protocol_busy(&p->protocol) ||
	     !ctn730_protocol_report_parked(&p->protocol)))) {
		ret = -EBUSY;
		goto unlock;
	}
	p->suspended = true;
	wake = p->enabled && device_may_wakeup(dev);
	mutex_unlock(&p->lock);
	if (wake)
		synchronize_irq(p->irq);
	else
		ctn730_irq_mask(p, true);
	cancel_delayed_work_sync(&p->command_work);
	cancel_delayed_work_sync(&p->deadline_work);
	mutex_lock(&p->lock);
	ret = p->error ?: (p->pm_irq_pending ? -EAGAIN : 0);
	/* POST owns rollback even if this callback fails and core skips resume. */
unlock:
	mutex_unlock(&p->lock);
	mutex_unlock(&p->control);
	return ret;
}

static int ctn730_resume(struct device *dev)
{
	struct tb132fu_ctn730 *p = i2c_get_clientdata(to_i2c_client(dev));
	bool enable_irq;
	int ret;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	p->suspended = false;
	enable_irq = p->enabled && !p->error && !p->removing;
	ret = p->error;
	mutex_unlock(&p->lock);
	if (enable_irq)
		ctn730_irq_unmask(p);
	mutex_unlock(&p->control);
	wake_up_all(&p->progress);
	return ret;
}

static void ctn730_pm_complete(struct tb132fu_ctn730 *p)
{
	bool receive = false;
	int level;

	mutex_lock(&p->control);
	mutex_lock(&p->lock);
	if (!p->pm_owned)
		goto unlock;
	/* All device/adapter resumes precede device complete. This also covers
	 * a failed own ->suspend, for which core never invoked ->resume. */
	p->suspended = false;
	p->pm_quiescing = false;
	if (p->pm_generation != p->generation && !p->error)
		ctn730_fault(p, -EUCLEAN);
	p->protocol.report_target = ctn730_report_target(p);
	if (p->enabled && !p->error && !p->removing) {
		level = gpiod_get_value_cansleep(p->interrupt);
		if (level < 0)
			ctn730_fault(p, level);
		else {
			p->pm_drain = level > 0;
			if (!p->pm_drain)
				p->pm_irq_pending = false;
			else {
				if (!p->deadline_ns)
					p->deadline_ns = ktime_get_boottime_ns() +
						(u64)CTN_TIMEOUT_MS * NSEC_PER_MSEC;
				ctn730_awake(p, true);
				mod_delayed_work(system_wq, &p->deadline_work,
					msecs_to_jiffies(CTN_TIMEOUT_MS));
				mod_delayed_work(system_wq, &p->command_work, 0);
			}
			receive = true;
		}
	}
	p->pm_owned = false;
	p->pm_transition = false;
	p->pm_idle = false;
	p->pm_restores++;
	mutex_unlock(&p->lock);
	if (receive) {
		ctn730_irq_unmask(p);
		mutex_lock(&p->lock);
		/* A real pending packet must be consumed before another command. */
		ctn730_drive(p);
		mutex_unlock(&p->lock);
	}
	mutex_unlock(&p->control);
	wake_up_all(&p->progress);
	return;
unlock:
	mutex_unlock(&p->lock);
	mutex_unlock(&p->control);
}

static void ctn730_display_sync(struct tb132fu_ctn730 *p)
{
	int state;
	bool blank;

	mutex_lock(&p->lock);
	/* Callbacks and probe synchronization read latest state under one client
	 * lock, so an older registration replay cannot overwrite a newer event. */
	state = mtk_disp_notifier_blank_state();
	if (state != MTK_DISP_BLANK_UNBLANK && state != MTK_DISP_BLANK_POWERDOWN)
		goto unlock;
	blank = state == MTK_DISP_BLANK_POWERDOWN;
	if (p->removing || (p->display_known && p->display_blank == blank))
		goto unlock;
	p->display_known = true;
	p->display_blank = blank;
	if (p->enabled && !p->error && !p->pm_owned && !p->suspended &&
	    !p->pm_transition) {
		p->protocol.report_target = ctn730_report_target(p);
		/* No transfer or firmware wait under a DRM/CRTC lock. The ordinary
		 * operation hold precedes queueing and lasts through the real ACK. */
		ctn730_awake(p, true);
		mod_delayed_work(system_wq, &p->command_work, 0);
	}
unlock:
	mutex_unlock(&p->lock);
}

static int ctn730_display_notify(struct notifier_block *nb,
		unsigned long event, void *data)
{
	struct tb132fu_ctn730 *p = container_of(nb, struct tb132fu_ctn730,
			display_notifier);

	if (!data || (event != MTK_DISP_EARLY_EVENT_BLANK &&
	    event != MTK_DISP_EVENT_BLANK))
		return NOTIFY_DONE;
	ctn730_display_sync(p);
	return NOTIFY_OK;
}

static void ctn730_display_unregister(void *data)
{
	struct tb132fu_ctn730 *p = data;

	/* Unregister joins callbacks before stop/free, outside both driver locks. */
	if (p->display_registered) {
		mtk_disp_notifier_unregister(&p->display_notifier);
		p->display_registered = false;
	}
}

static int ctn730_prepare(struct device *dev)
{
	int ret = ctn730_pm_prepare(i2c_get_clientdata(to_i2c_client(dev)));

	/* PM core retries -EAGAIN in-place. Refuse boundedly while retaining
	 * the native original error, rather than looping on a sticky failure. */
	return ret == -EAGAIN ? -EBUSY : ret;
}

static void ctn730_complete(struct device *dev)
{
	ctn730_pm_complete(i2c_get_clientdata(to_i2c_client(dev)));
}

static const struct dev_pm_ops ctn730_pm = {
	.prepare = ctn730_prepare,
	.complete = ctn730_complete,
	SYSTEM_SLEEP_PM_OPS(ctn730_suspend, ctn730_resume)
};

static int ctn730_auth(struct i2c_client *client)
{
	static const struct { const char *property; unsigned int pin; } pins[] = {
		{ "interrupt-gpios", 15 }, { "rst-gpios", 183 },
		{ "enable-gpios", 193 }, { "boost-5v-gpios", 185 },
	};
	struct device_node *node, *bus, *pio;
	struct of_phandle_args args;
	int ret = -EXDEV, i;

	if (!client->adapter || client->addr != 0x28 ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	node = of_find_node_by_path(CTN_NODE);
	bus = of_find_node_by_path("/i2c7@11D03000");
	pio = of_find_node_by_path("/pinctrl");
	if (!node || !bus || !pio || client->dev.of_node != node ||
	    node->parent != bus || client->adapter->dev.of_node != bus ||
	    !of_device_is_available(node) || !of_device_is_available(bus) ||
	    !of_device_is_compatible(node, "nxp,ctn730"))
		goto out;
	for (i = 0; i < ARRAY_SIZE(pins); i++) {
		ret = of_parse_phandle_with_args(node, pins[i].property, "#gpio-cells", 0, &args);
		if (ret)
			goto out;
		ret = args.np != pio || args.args_count != 2 ||
			args.args[0] != pins[i].pin || args.args[1] != 0 ? -EXDEV : 0;
		of_node_put(args.np);
		if (ret)
			goto out;
	}
out:
	of_node_put(pio); of_node_put(bus); of_node_put(node);
	return ret;
}

static void ctn730_wake_clear(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

static void ctn730_misc_remove(void *data)
{
	struct tb132fu_ctn730 *p = data;

	WRITE_ONCE(p->misc_present, false);
	/* No private lock held: kernfs drains in-progress attribute callbacks. */
	misc_deregister(&p->misc);
}

static void ctn730_stop_action(void *data)
{
	struct tb132fu_ctn730 *p = data;

	WRITE_ONCE(p->controls_ready, false);
	ctn730_retire(p, true);
	ctn730_emit(p);
}

/* The historical interface is sysfs/uevent. No arbitrary packet/flash ioctl. */
static const struct file_operations ctn730_fops = { .owner = THIS_MODULE };

static int ctn730_probe(struct i2c_client *client)
{
	struct tb132fu_ctn730 *p;
	int ret;

	ret = ctn730_auth(client);
	if (ret)
		return dev_err_probe(&client->dev, ret, "fitted pen charger route/pins unavailable\n");
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	p = devm_kzalloc(&client->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->client = client; p->want_report = true;
	mutex_init(&p->control); mutex_init(&p->lock);
	init_waitqueue_head(&p->progress);
	INIT_DELAYED_WORK(&p->command_work, ctn730_command_work);
	INIT_DELAYED_WORK(&p->deadline_work, ctn730_deadline_work);
	atomic_set(&p->irq_disabled, 1);
	i2c_set_clientdata(client, p);
	p->ven = devm_gpiod_get(&client->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(p->ven)) return dev_err_probe(&client->dev, PTR_ERR(p->ven), "VEN unavailable\n");
	p->reset = devm_gpiod_get(&client->dev, "rst", GPIOD_OUT_HIGH);
	if (IS_ERR(p->reset)) return dev_err_probe(&client->dev, PTR_ERR(p->reset), "reset unavailable\n");
	p->interrupt = devm_gpiod_get(&client->dev, "interrupt", GPIOD_IN);
	if (IS_ERR(p->interrupt)) return dev_err_probe(&client->dev, PTR_ERR(p->interrupt), "IRQ GPIO unavailable\n");
	p->irq = gpiod_to_irq(p->interrupt);
	if (p->irq < 0)
		return p->irq;
	client->irq = p->irq;
	ret = devm_request_threaded_irq(&client->dev, p->irq, NULL, ctn730_interrupt,
		IRQF_TRIGGER_HIGH | IRQF_ONESHOT | IRQF_NO_AUTOEN, "ctn730", p);
	if (ret)
		return ret;
	ret = device_init_wakeup(&client->dev, true);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(&client->dev, p->irq);
	if (ret) { device_init_wakeup(&client->dev, false); return ret; }
	ret = devm_add_action_or_reset(&client->dev, ctn730_wake_clear, &client->dev);
	if (ret)
		return ret;
	p->misc.minor = MISC_DYNAMIC_MINOR; p->misc.name = "ctn730";
	p->misc.nodename = "ctn730"; p->misc.mode = 0600;
	p->misc.fops = &ctn730_fops; p->misc.groups = ctn730_groups;
	/* parent=NULL preserves the deployed /devices/virtual/misc/ctn730 ABI. */
	ret = misc_register(&p->misc);
	if (ret)
		return ret;
	p->misc.this_device->type = &ctn730_type;
	WRITE_ONCE(p->misc_present, true);
	ret = devm_add_action_or_reset(&client->dev, ctn730_misc_remove, p);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&client->dev, ctn730_stop_action, p);
	if (ret)
		return ret;
	/* Explicit fitted OFF before checking/using its retired state. */
	ret = ctn730_retire(p, false);
	if (ret)
		return ret;
	ret = ctn730_start(p);
	if (ret)
		return ret;
	p->display_notifier.notifier_call = ctn730_display_notify;
	ret = mtk_disp_notifier_register("ctn730", &p->display_notifier);
	if (ret)
		return ret;
	p->display_registered = true;
	ret = devm_add_action_or_reset(&client->dev, ctn730_display_unregister, p);
	if (ret)
		return ret;
	ctn730_display_sync(p);
	WRITE_ONCE(p->controls_ready, true);
	dev_info(&client->dev, "pen charger admitted; actual firmware/charge readiness in native_state\n");
	return 0;
}

static void ctn730_remove(struct i2c_client *client)
{
	ctn730_display_unregister(i2c_get_clientdata(client));
	ctn730_stop_action(i2c_get_clientdata(client));
}

static void ctn730_shutdown(struct i2c_client *client)
{
	ctn730_display_unregister(i2c_get_clientdata(client));
	ctn730_stop_action(i2c_get_clientdata(client));
}

static const struct of_device_id ctn730_match[] = {
	{ .compatible = "nxp,ctn730" }, { }
};
MODULE_DEVICE_TABLE(of, ctn730_match);

static struct i2c_driver ctn730_driver = {
	.driver = {
		.name = "tb132fu-ctn730",
		.of_match_table = ctn730_match,
		.pm = pm_sleep_ptr(&ctn730_pm),
		.suppress_bind_attrs = true,
	},
	.probe = ctn730_probe,
	.remove = ctn730_remove,
	.shutdown = ctn730_shutdown,
};
module_i2c_driver(ctn730_driver);
MODULE_DESCRIPTION("TB132FU fitted NXP pen charging and notification interface");
MODULE_LICENSE("GPL");
