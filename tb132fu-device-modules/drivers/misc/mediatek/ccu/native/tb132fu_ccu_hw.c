// SPDX-License-Identifier: GPL-2.0
/* Single-node MT6893 CCU transaction from K52, using 6.12 lifetime APIs.
 * This layer has no userspace dispatch or platform-driver registration.
 * The native owner/provider integration must be complete before enabling it.
 */
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include "CCU_A_c_header.h"
#include "tb132fu_ccu_firmware.h"
#include "tb132fu_ccu_memory.h"
#include "tb132fu_ccu_hw.h"
#include "tb132fu_ccu_run_address.h"

#define CCU_REG(h, n) ((h)->regs + offsetof(struct CCU_A_REGS, n))
#define CCU_HW_RESET BIT(16)
#define CCU_H2X_MSB BIT(6)
#define CCU_RUN_REQ BIT(4)
#define CCU_HALT_OR_SLEEP (BIT(8) | BIT(12))
#define CCU_INIT1 0xffff0000U
#define CCU_INIT2 0xffff00a5U
#define CCU_MAILBOX_BYTES (8U + 8U * 24U)
#define CCU_LOG_BYTES 0x100000U
#define CCU_IPC_IN_BYTES 5120U
#define CCU_IPC_OUT_BYTES 2048U
#define CCU_IPC_BYTES 36U

struct tb132fu_ccu_hw {
	struct device *dev;
	const struct tb132fu_ccu_hw_ops *ops;
	void *cookie;
	void __iomem *regs, *pmem, *dmem;
	struct clk *clocks[4];
	unsigned int clocks_held;
	int irq;
	atomic_t irq_enabled;
	struct mutex lock;
	spinlock_t event_lock;
	wait_queue_head_t log_wait;
	u64 log_sequence;
	u32 log_index;
	u32 mailbox_receive, mailbox_send;
	u32 ipc_control, ipc_input, ipc_output, ipc_input_core, ipc_output_core;
	bool powered, sram_loaded, sram_attempted, running, mailboxes_ready, poisoned;
	bool log_stopped;
	struct tb132fu_ccu_firmware firmware;
};

static void tb132fu_ccu_irq_disable(struct tb132fu_ccu_hw *hw)
{
	if (atomic_cmpxchg(&hw->irq_enabled, 1, 0) == 1)
		disable_irq(hw->irq);
	/* A fault may have disabled the IRQ from its thread. Still drain it. */
	synchronize_irq(hw->irq);
}

static void tb132fu_ccu_irq_poison(struct tb132fu_ccu_hw *hw)
{
	WRITE_ONCE(hw->poisoned, true);
	if (atomic_cmpxchg(&hw->irq_enabled, 1, 0) == 1)
		disable_irq_nosync(hw->irq);
	wake_up_all(&hw->log_wait);
}

static irqreturn_t tb132fu_ccu_irq(int irq, void *cookie)
{
	struct tb132fu_ccu_hw *hw = cookie;
	unsigned int count;
	void __iomem *mb;
	u32 front, rear;

	(void)irq;
	if (!READ_ONCE(hw->powered))
		return IRQ_NONE;
	writel(0xff, CCU_REG(hw, EINTC_CLR));
	readl(CCU_REG(hw, EINTC_ST));
	if (!READ_ONCE(hw->mailboxes_ready))
		return IRQ_HANDLED;
	mb = hw->dmem + hw->mailbox_receive;
	for (count = 0; count < 8; count++) {
		u32 id, input;
		unsigned long flags;
		void __iomem *message;

		front = readl(mb); rear = readl(mb + 4);
		if (front >= 8 || rear >= 8) {
			tb132fu_ccu_irq_poison(hw);
			return IRQ_HANDLED;
		}
		if (front == rear)
			return IRQ_HANDLED;
		front = (front + 1) & 7;
		message = mb + 8 + front * 24;
		id = readl(message + 4); input = readl(message + 8);
		/* K52 notification IDs: flush0/assert1/warning2. Never follow
		 * firmware-supplied data pointers from an IRQ notification.
		 */
		if (id <= 2) {
			spin_lock_irqsave(&hw->event_lock, flags);
			hw->log_index = id == 0 ? input : id == 1 ? 0xffffffffU : 0xfffffffeU;
			hw->log_sequence++;
			spin_unlock_irqrestore(&hw->event_lock, flags);
			wake_up_interruptible_all(&hw->log_wait);
		}
		writel(front, mb);
	}
	/* Bound a firmware producer that keeps refilling this eight-entry ring. */
	if (readl(mb) != readl(mb + 4))
		tb132fu_ccu_irq_poison(hw);
	return IRQ_HANDLED;
}

struct tb132fu_ccu_hw *
tb132fu_ccu_hw_create(struct platform_device *pdev,
		     const struct tb132fu_ccu_hw_ops *ops, void *cookie)
{
	static const char * const names[] = {
		"CCU_CLK_TOP_MUX", "MDP_PWR", "CAM_PWR", "CCU_CLK_CAM_CCU",
	};
	struct tb132fu_ccu_hw *hw;
	struct device *dev;
	struct resource *resource;
	struct resource sram = { .flags = IORESOURCE_MEM };
	u32 interrupts[3];
	int i, ret;

	if (!pdev || !ops || !ops->ready)
		return ERR_PTR(-EINVAL);
	dev = &pdev->dev;
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!of_machine_is_compatible("lenovo,tb132fu") || !dev->of_node ||
	    dev->of_node->parent != of_root ||
	    !of_device_is_compatible(dev->of_node, "mediatek,ccu") ||
	    !of_device_is_available(dev->of_node) ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !resource || resource->start != 0x1a101000 || resource_size(resource) != 0x1000 ||
	    of_count_phandle_with_args(dev->of_node, "clocks", "#clock-cells") != 4 ||
	    of_property_read_u32_array(dev->of_node, "interrupts", interrupts, 3) ||
	    interrupts[0] != 0 || interrupts[1] != 329 || interrupts[2] != 4)
		return ERR_PTR(-EXDEV);
	hw = devm_kzalloc(dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return ERR_PTR(-ENOMEM);
	hw->dev = dev; hw->ops = ops; hw->cookie = cookie;
	mutex_init(&hw->lock);
	spin_lock_init(&hw->event_lock);
	init_waitqueue_head(&hw->log_wait);
	hw->log_stopped = true;
	atomic_set(&hw->irq_enabled, 0);
	hw->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hw->regs))
		return ERR_CAST(hw->regs);
	/* K52 single-node windows are source-defined, absent from legacy reg[].
	 * Claim the complete windows and fail on any conflicting owner.
	 */
	sram.start = 0x1a120000; sram.end = sram.start + TB132FU_CCU_SRAM_BYTES - 1;
	sram.name = "tb132fu-ccu-dmem";
	hw->dmem = devm_ioremap_resource(dev, &sram);
	if (IS_ERR(hw->dmem))
		return ERR_CAST(hw->dmem);
	sram.start = 0x1a140000; sram.end = sram.start + TB132FU_CCU_SRAM_BYTES - 1;
	sram.name = "tb132fu-ccu-pmem";
	hw->pmem = devm_ioremap_resource(dev, &sram);
	if (IS_ERR(hw->pmem))
		return ERR_CAST(hw->pmem);
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		hw->clocks[i] = devm_clk_get(dev, names[i]);
		if (IS_ERR(hw->clocks[i]))
			return ERR_CAST(hw->clocks[i]);
	}
	hw->irq = platform_get_irq(pdev, 0);
	if (hw->irq < 0)
		return ERR_PTR(hw->irq);
	ret = devm_request_threaded_irq(dev, hw->irq, NULL, tb132fu_ccu_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"tb132fu-ccu", hw);
	return ret ? ERR_PTR(ret) : hw;
}

int tb132fu_ccu_hw_load_ddr(struct tb132fu_ccu_hw *hw,
			   struct tb132fu_ccu_memory *memory)
{
	void *cpu;
	size_t bytes;
	int ret, end;

	mutex_lock(&hw->lock);
	ret = -EBUSY;
	if (hw->powered || hw->firmware.image || hw->poisoned)
		goto out;
	ret = hw->ops->ready(hw->cookie);
	if (ret)
		goto out;
	ret = tb132fu_ccu_memory_binary_begin(memory, &cpu, &bytes);
	if (ret)
		goto out;
	ret = tb132fu_ccu_firmware_get(hw->dev, bytes, &hw->firmware);
	if (!ret)
		ret = tb132fu_ccu_firmware_load_ddr(&hw->firmware, cpu, bytes);
	end = tb132fu_ccu_memory_binary_end(memory);
	if (!ret)
		ret = end;
	if (ret)
		tb132fu_ccu_firmware_put(&hw->firmware);
out:
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_power(struct tb132fu_ccu_hw *hw,
			struct tb132fu_ccu_memory *memory, u32 log0, u32 log1)
{
	int ret;

	mutex_lock(&hw->lock);
	ret = -EBUSY;
	if (hw->powered || hw->poisoned || !hw->firmware.image)
		goto out;
	ret = hw->ops->ready(hw->cookie);
	if (!ret)
		ret = tb132fu_ccu_memory_validate_log(memory, log0, CCU_LOG_BYTES);
	if (!ret)
		ret = tb132fu_ccu_memory_validate_log(memory, log1, CCU_LOG_BYTES);
	if (ret)
		goto out;
	while (hw->clocks_held < ARRAY_SIZE(hw->clocks)) {
		ret = clk_prepare_enable(hw->clocks[hw->clocks_held]);
		if (ret) {
			while (hw->clocks_held)
				clk_disable_unprepare(hw->clocks[--hw->clocks_held]);
			goto out;
		}
		hw->clocks_held++;
	}
	WRITE_ONCE(hw->powered, true);
	writel(0xff3ffcff, CCU_REG(hw, RESET));
	writel(CCU_HW_RESET, CCU_REG(hw, RESET));
	writel(readl(CCU_REG(hw, CTRL)) | CCU_H2X_MSB, CCU_REG(hw, CTRL));
	writel(log0, CCU_REG(hw, CCU_INFO02));
	writel(log1, CCU_REG(hw, CCU_INFO03));
out:
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_load_sram(struct tb132fu_ccu_hw *hw)
{
	u32 status;
	int ret;

	mutex_lock(&hw->lock);
	ret = -EPERM;
	if (!hw->powered || hw->running || hw->sram_loaded || hw->poisoned)
		goto out;
	ret = hw->ops->ready(hw->cookie);
	if (ret)
		goto out;
	/* Preserve K52/Lyriq DP reset pulses; bound the donor halt wait. */
	hw->sram_attempted = true;
	writel(0xff3ffcff, CCU_REG(hw, RESET));
	writel(CCU_HW_RESET, CCU_REG(hw, RESET));
	writel(0, CCU_REG(hw, RESET)); udelay(10);
	writel(CCU_HW_RESET, CCU_REG(hw, RESET)); udelay(10);
	writel(0, CCU_REG(hw, RESET)); udelay(10);
	ret = readl_poll_timeout(CCU_REG(hw, CCU_ST), status, status & BIT(8), 100, 4000);
	if (!ret)
		ret = tb132fu_ccu_firmware_load_sram(&hw->firmware, hw->pmem, hw->dmem);
	if (!ret)
		hw->sram_loaded = true;
out:
	mutex_unlock(&hw->lock);
	return ret;
}

static bool tb132fu_ccu_mailbox_valid(u32 offset)
{
	return !(offset & 3) && offset >= 24 &&
	       tb132fu_ccu_fw_range(offset, CCU_MAILBOX_BYTES, TB132FU_CCU_SRAM_BYTES);
}

static int tb132fu_ccu_ipc_init(struct tb132fu_ccu_hw *hw)
{
	u32 starts[5] = {
		readl(hw->dmem + 16), readl(hw->dmem + 8), readl(hw->dmem + 12),
		hw->mailbox_receive, hw->mailbox_send,
	};
	const u32 lengths[5] = {
		CCU_IPC_BYTES, CCU_IPC_IN_BYTES, CCU_IPC_OUT_BYTES,
		CCU_MAILBOX_BYTES, CCU_MAILBOX_BYTES,
	};
	unsigned int i, j;
	u32 in_core = readl(hw->dmem), out_core = readl(hw->dmem + 4);

	/* Each firmware-owned offset is bounded before any IPC buffer write. */
	for (i = 0; i < ARRAY_SIZE(starts); i++) {
		if ((starts[i] & 3) || starts[i] < 24 ||
		    !tb132fu_ccu_fw_range(starts[i], lengths[i], TB132FU_CCU_SRAM_BYTES))
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (starts[i] < starts[j] + lengths[j] &&
			    starts[j] < starts[i] + lengths[i])
				return -EINVAL;
	}
	if (in_core != TB132FU_CCU_DMEM_BASE + starts[1] ||
	    out_core != TB132FU_CCU_DMEM_BASE + starts[2])
		return -EXDEV;
	hw->ipc_control = starts[0]; hw->ipc_input = starts[1]; hw->ipc_output = starts[2];
	hw->ipc_input_core = in_core; hw->ipc_output_core = out_core;
	return 0;
}

int tb132fu_ccu_hw_run(struct tb132fu_ccu_hw *hw,
		      struct tb132fu_ccu_memory *memory,
		      const struct tb132fu_ccu_run *run)
{
	dma_addr_t full;
	u32 low, remap, reference, value, receive, send;
	int ret;

	mutex_lock(&hw->lock);
	ret = -EPERM;
	if (!run || !hw->powered || !hw->sram_loaded || hw->running || hw->poisoned)
		goto out;
	ret = hw->ops->ready(hw->cookie);
	if (!ret)
		ret = tb132fu_ccu_memory_validate_run(memory, run->control, run->cpu_ref,
						    run->cpu_ref_size_mb, run->backdata);
	if (!ret)
		ret = tb132fu_ccu_memory_binary_address(memory, &full, &low);
	if (ret)
		goto out;
	/* Memory helper proved domain3 and full 0x240000000..0x243ffffff.
	 * H2X_MSB explicitly supplies the high2 bank; AXI_REMAP consumes low32.
	 */
	ret = tb132fu_ccu_run_address(full, low, run->cpu_ref, run->cpu_ref_size_mb,
				     &remap, &reference);
	if (ret)
		goto out;
	if ((run->control & 3) || (run->backdata & 3) ||
	    !(readl(CCU_REG(hw, CTRL)) & CCU_H2X_MSB)) {
		ret = -EXDEV;
		goto out;
	}
	hw->ipc_control = 0;
	writel(remap, CCU_REG(hw, AXI_REMAP));
	writel(run->log_level, CCU_REG(hw, CCU_INFO04));
	writel(run->log_taglevel, CCU_REG(hw, CCU_INFO05));
	writel(reference, CCU_REG(hw, CCU_INFO06));
	writel(run->control, CCU_REG(hw, CCU_INFO21));
	writel(run->backdata, hw->dmem + 20);
	writel(readl(CCU_REG(hw, H2X_CFG)) | 0x33, CCU_REG(hw, H2X_CFG));
	ret = tb132fu_ccu_memory_mark_running(memory);
	if (ret)
		goto out;
	WRITE_ONCE(hw->running, true);
	writel(readl(CCU_REG(hw, CCU_CTL)) | CCU_RUN_REQ, CCU_REG(hw, CCU_CTL));
	ret = readl_poll_timeout(CCU_REG(hw, CCU_ST), value, value & CCU_RUN_REQ, 10, 100000);
	writel(readl(CCU_REG(hw, CCU_CTL)) & ~CCU_RUN_REQ, CCU_REG(hw, CCU_CTL));
	if (ret)
		goto out;
	ret = readl_poll_timeout(CCU_REG(hw, CCU_INFO08), value, value == CCU_INIT1, 50, 500000);
	if (ret)
		goto out;
	receive = readl(CCU_REG(hw, CCU_INFO00));
	send = readl(CCU_REG(hw, CCU_INFO01));
	if (!tb132fu_ccu_mailbox_valid(receive) || !tb132fu_ccu_mailbox_valid(send) ||
	    (receive < send + CCU_MAILBOX_BYTES && send < receive + CCU_MAILBOX_BYTES)) {
		ret = -EINVAL;
		goto out;
	}
	hw->mailbox_receive = receive; hw->mailbox_send = send;
	WRITE_ONCE(hw->mailboxes_ready, true);
	/* Interrupt delivery starts only after both SRAM rings are bounded. */
	atomic_set(&hw->irq_enabled, 1);
	enable_irq(hw->irq);
	writel(0, CCU_REG(hw, CCU_INFO08));
	ret = readl_poll_timeout(CCU_REG(hw, CCU_INFO08), value, value == CCU_INIT2, 100, 500000);
	if (!ret && READ_ONCE(hw->poisoned))
		ret = -EIO;
	if (!ret)
		ret = tb132fu_ccu_ipc_init(hw);
out:
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_stop(struct tb132fu_ccu_hw *hw)
{
	u32 status;
	int ret = 0;

	mutex_lock(&hw->lock);
	if (!hw->powered) {
		WRITE_ONCE(hw->log_stopped, true);
		wake_up_all(&hw->log_wait);
		goto out;
	}
	ret = hw->ops->ready(hw->cookie);
	if (ret)
		goto uncertain;
	if (hw->running) {
		writel(3, CCU_REG(hw, CCU_INFO09)); /* MSG_TO_CCU_SHUTDOWN */
		writel(readl(CCU_REG(hw, EXT2CCU_INT_CCU)) | 1, CCU_REG(hw, EXT2CCU_INT_CCU));
	}
	if (!hw->running && !hw->sram_attempted) {
		/* Power reset is held and no DP reset pulse or RUN was issued. */
		ret = readl(CCU_REG(hw, RESET)) & CCU_HW_RESET ? 0 : -ESTALE;
	} else {
		ret = readl_poll_timeout(CCU_REG(hw, CCU_ST), status,
					 status & CCU_HALT_OR_SLEEP, 100, 5000);
	}
	if (ret)
		goto uncertain;
	writel(readl(CCU_REG(hw, RESET)) | CCU_HW_RESET, CCU_REG(hw, RESET));
	readl(CCU_REG(hw, RESET));
	udelay(100); /* Donor stop-to-clock retirement ordering. */
	tb132fu_ccu_irq_disable(hw);
	WRITE_ONCE(hw->mailboxes_ready, false);
	WRITE_ONCE(hw->running, false);
	WRITE_ONCE(hw->powered, false);
	while (hw->clocks_held)
		clk_disable_unprepare(hw->clocks[--hw->clocks_held]);
	hw->sram_loaded = false;
	hw->sram_attempted = false;
	hw->ipc_control = 0;
	WRITE_ONCE(hw->log_stopped, true);
	wake_up_all(&hw->log_wait);
	goto out;
uncertain:
	/* No guessed reset, unmap, or power collapse after an uncertain stop. */
	WRITE_ONCE(hw->poisoned, true);
	tb132fu_ccu_irq_disable(hw);
	wake_up_all(&hw->log_wait);
out:
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_idle(struct tb132fu_ccu_hw *hw)
{
	return !READ_ONCE(hw->powered) && !READ_ONCE(hw->running) &&
	       !atomic_read(&hw->irq_enabled) && !READ_ONCE(hw->mailboxes_ready) ? 0 : -EBUSY;
}

/* Main's successful source-owned session inverse must have retired hardware,
 * clocks, firmware and IRQ/callback delivery before central counter disarm.
 * Trylock keeps the multi-provider coordinator from blocking on hardware work.
 */
int tb132fu_ccu_hw_retired(struct tb132fu_ccu_hw *hw)
{
 int ret;
 if (!hw)
  return -ENODEV;
 if (!mutex_trylock(&hw->lock))
  return -EBUSY;
 ret = (!hw->poisoned && !hw->powered && !hw->running &&
        !atomic_read(&hw->irq_enabled) && !hw->mailboxes_ready &&
        !hw->clocks_held && !hw->firmware.image) ? 0 : -EBUSY;
 mutex_unlock(&hw->lock);
 return ret;
}

int tb132fu_ccu_hw_begin_session(struct tb132fu_ccu_hw *hw)
{
	unsigned long flags;
	int ret;

	mutex_lock(&hw->lock);
	ret = tb132fu_ccu_hw_idle(hw);
	if (!ret && READ_ONCE(hw->poisoned))
		ret = -EIO;
	if (!ret)
		ret = hw->ops->ready(hw->cookie);
	if (!ret) {
		spin_lock_irqsave(&hw->event_lock, flags);
		hw->log_sequence = 0;
		hw->log_index = 1;
		spin_unlock_irqrestore(&hw->event_lock, flags);
		WRITE_ONCE(hw->log_stopped, false);
	}
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_destroy(struct tb132fu_ccu_hw *hw)
{
	int ret;

	mutex_lock(&hw->lock);
	ret = tb132fu_ccu_hw_idle(hw);
	if (!ret)
		tb132fu_ccu_firmware_put(&hw->firmware);
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_cancel_log(struct tb132fu_ccu_hw *hw)
{
	if (!hw)
		return -ENODEV;
	/* Lenovo FLUSH_LOG releases a userspace log worker before POWER_OFF.
	 * Keep this cancellation separate from firmware, clocks and DMA retirement.
	 * Main's driver lock binds it to the current owning file/session; a new
	 * session cannot clear log_stopped until all old file operations return.
	 */
	WRITE_ONCE(hw->log_stopped, true);
	wake_up_all(&hw->log_wait);
	return 0;
}

int tb132fu_ccu_hw_wait_log(struct tb132fu_ccu_hw *hw, u64 *sequence,
			   u32 *index, unsigned int timeout_ms)
{
	unsigned long flags;
	long ret;

	if (!sequence || !index)
		return -EINVAL;
	if (timeout_ms)
		ret = wait_event_interruptible_timeout(hw->log_wait,
			READ_ONCE(hw->log_sequence) != *sequence ||
			READ_ONCE(hw->poisoned) || READ_ONCE(hw->log_stopped),
			msecs_to_jiffies(timeout_ms));
	else
		ret = wait_event_interruptible(hw->log_wait,
			READ_ONCE(hw->log_sequence) != *sequence ||
			READ_ONCE(hw->poisoned) || READ_ONCE(hw->log_stopped));
	if (ret < 0)
		return ret;
	if (READ_ONCE(hw->poisoned))
		return -EIO;
	if (READ_ONCE(hw->log_stopped))
		return -ESHUTDOWN;
	if (timeout_ms && !ret)
		return -ETIMEDOUT;
	spin_lock_irqsave(&hw->event_lock, flags);
	*sequence = hw->log_sequence; *index = hw->log_index;
	spin_unlock_irqrestore(&hw->event_lock, flags);
	return 0;
}

int tb132fu_ccu_hw_control(struct tb132fu_ccu_hw *hw, u32 feature, u32 sensor,
			  u32 message, const void *input, size_t input_bytes,
			  void *output, size_t output_bytes)
{
	const u8 *in = input;
	u8 *out = output;
	void __iomem *ipc;
	u32 count, ack, offset;
	int ret;

	if (!feature || feature >= 6 || sensor >= 6 ||
	    input_bytes > CCU_IPC_IN_BYTES || output_bytes > CCU_IPC_OUT_BYTES ||
	    (input_bytes && !input) || (output_bytes && !output))
		return -EINVAL;
	mutex_lock(&hw->lock);
	ret = -EPERM;
	if (!hw->running || hw->poisoned || !hw->ipc_control)
		goto done;
	ret = hw->ops->ready(hw->cookie);
	if (ret)
		goto done;
	ipc = hw->dmem + hw->ipc_control;
	count = readl(ipc);
	if (count != readl(ipc + 4)) {
		ret = -EBUSY;
		goto done;
	}
	for (offset = 0; offset < input_bytes; offset += 4) {
		u32 value = 0;
		unsigned int j;

		for (j = 0; j < 4 && offset + j < input_bytes; j++)
			value |= (u32)in[offset + j] << (j * 8);
		writel(value, hw->dmem + hw->ipc_input + offset);
	}
	/* Source-compatible six-word command and notification, with a bounded
	 * wait instead of Lyriq's loop-count/100us timeout mismatch.
	 */
	writel(0x66669999, ipc + 32);
	writel(count + 1, ipc);
	writel(feature, ipc + 8); writel(message, ipc + 12);
	writel(hw->ipc_input_core, ipc + 16); writel(hw->ipc_output_core, ipc + 20);
	writel(0, ipc + 24); writel(sensor, ipc + 28);
	wmb();
	writel(readl(CCU_REG(hw, EXT2CCU_INT_CCU)) | 1, CCU_REG(hw, EXT2CCU_INT_CCU));
	ret = readl_poll_timeout(ipc + 32, ack, ack != 0x66669999, 10, 3000);
	if (ret) {
		/* Another command cannot overwrite memory while this IPC is live. */
		WRITE_ONCE(hw->poisoned, true);
		goto done;
	}
	for (offset = 0; offset < output_bytes; offset += 4) {
		u32 value = readl(hw->dmem + hw->ipc_output + offset);
		unsigned int j;

		for (j = 0; j < 4 && offset + j < output_bytes; j++)
			out[offset + j] = value >> (j * 8);
	}
done:
	mutex_unlock(&hw->lock);
	return ret;
}

int tb132fu_ccu_hw_read_sizes(struct tb132fu_ccu_hw *hw, u32 *sizes, u32 count)
{
	void __iomem *ptr;
	u32 address, offset;
	unsigned int i;
	int ret = 0;

	if (!sizes || !count || count > 6)
		return -EINVAL;
	mutex_lock(&hw->lock);
	if (!hw->running || hw->poisoned) {
		ret = -EPERM;
		goto done;
	}
	ret = hw->ops->ready(hw->cookie);
	if (ret)
		goto done;
	address = readl(CCU_REG(hw, CCU_INFO10));
	if (address < TB132FU_CCU_CACHE_BASE) {
		ptr = hw->pmem; offset = address;
	} else if (address >= TB132FU_CCU_DMEM_BASE) {
		ptr = hw->dmem; offset = address - TB132FU_CCU_DMEM_BASE;
	} else {
		/* INFO10 must identify the authenticated constant table. Only
		 * retained immutable metadata is read; live DDR remains DMA-owned.
		 */
		ret = tb132fu_ccu_fw_metadata_read(&hw->firmware.metadata,
						 hw->firmware.image != NULL,
						 address, sizes, count);
		goto done;
	}
	if ((offset & 3) || !tb132fu_ccu_fw_range(offset, count * 4, TB132FU_CCU_SRAM_BYTES)) {
		ret = -EINVAL;
		goto done;
	}
	for (i = 0; i < count; i++)
		sizes[i] = readl(ptr + offset + i * 4);
done:
	mutex_unlock(&hw->lock);
	return ret;
}
