/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_HW_H
#define TB132FU_CCU_HW_H
#include <linux/types.h>
struct platform_device;
struct tb132fu_ccu_memory;
struct tb132fu_ccu_hw;

/* The main per-file owner holds authenticated CAM/SMI/IOMMU suppliers before
 * ALLOC/IMPORT or any CCU register access. This callback rechecks that lease;
 * CCF refcounts and a successful probe alone cannot establish readiness.
 */
struct tb132fu_ccu_hw_ops {
	int (*ready)(void *cookie);
};

struct tb132fu_ccu_run {
	u32 log_level;
	u32 log_taglevel;
	u32 control;
	u32 cpu_ref;
	u32 cpu_ref_size_mb;
	u32 backdata;
};

struct tb132fu_ccu_hw *
tb132fu_ccu_hw_create(struct platform_device *pdev,
		     const struct tb132fu_ccu_hw_ops *ops, void *cookie);
/* Main holds the exclusive session lock; no previous file/waiter remains.
 * Reset only software log state, before publishing the new file to userspace.
 */
int tb132fu_ccu_hw_begin_session(struct tb132fu_ccu_hw *hw);
int tb132fu_ccu_hw_load_ddr(struct tb132fu_ccu_hw *hw,
			   struct tb132fu_ccu_memory *memory);
int tb132fu_ccu_hw_power(struct tb132fu_ccu_hw *hw,
			struct tb132fu_ccu_memory *memory, u32 log0, u32 log1);
int tb132fu_ccu_hw_load_sram(struct tb132fu_ccu_hw *hw);
int tb132fu_ccu_hw_run(struct tb132fu_ccu_hw *hw,
		      struct tb132fu_ccu_memory *memory,
		      const struct tb132fu_ccu_run *run);
int tb132fu_ccu_hw_stop(struct tb132fu_ccu_hw *hw);
/* Query only: safe as memory provider idle callback, no helper reentry. */
int tb132fu_ccu_hw_idle(struct tb132fu_ccu_hw *hw);
/* Main lock held; checked dormant/fully retired state including clocks/firmware. */
int tb132fu_ccu_hw_retired(struct tb132fu_ccu_hw *hw);
/* Refuses a powered/uncertain object. Main must prevent unbind in that state. */
int tb132fu_ccu_hw_destroy(struct tb132fu_ccu_hw *hw);
int tb132fu_ccu_hw_wait_log(struct tb132fu_ccu_hw *hw, u64 *sequence,
			   u32 *index, unsigned int timeout_ms);
/* Cancel the HAL's log waiter only. No hardware stop or DMA-drain claim. */
int tb132fu_ccu_hw_cancel_log(struct tb132fu_ccu_hw *hw);
/* Main copies native user buffers into bounded kernel buffers before this. */
int tb132fu_ccu_hw_control(struct tb132fu_ccu_hw *hw, u32 feature, u32 sensor,
			  u32 message, const void *input, size_t input_bytes,
			  void *output, size_t output_bytes);
int tb132fu_ccu_hw_read_sizes(struct tb132fu_ccu_hw *hw, u32 *sizes, u32 count);
#endif
