// SPDX-License-Identifier: GPL-2.0

/*
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Sagy Shih <sagy.shih@mediatek.com>
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/atomic.h>
#include <linux/tb132fu_screen_stage.h>
#include <linux/tb132fu_native_screen.h>

#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) && \
    (defined(MODULE) || !IS_BUILTIN(CONFIG_MTK_EMI_LEGACY) || !IS_BUILTIN(CONFIG_ARM64))
#error "TB132FU EMI owner requires the genuine builtin ARM64 legacy-v1 provider"
#endif
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/arm-smccc.h>
#include "../../../../../include/linux/soc/mediatek/mtk_sip_svc.h"
#include <linux/of_platform.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include "mt-plat/aee.h"
#include <soc/mediatek/emi.h>

#define EMI_MPUS_OFFSET	(0x1F0)
#define EMI_MPUT_OFFSET	(0x1F8)
#define EMI_MPUT_2ND_OFFSET	(0x1FC)

LIST_HEAD(mpucb_list);
static DEFINE_MUTEX(mpucb_mutex);

struct emimpu_dev_t {
	unsigned int region_cnt;
	unsigned int domain_cnt;
	unsigned int addr_align;
	unsigned long long dram_start;
	unsigned long long dram_end;
	unsigned int dump_cnt;
	unsigned int clear_reg_cnt;
	unsigned int clear_md_reg_cnt;
	unsigned int emi_cen_cnt;
	struct reg_info_t *dump_reg;
	struct reg_info_t *clear_reg;
	struct reg_info_t *clear_md_reg;
	void __iomem **emi_cen_base;
	void __iomem **emi_mpu_base;
	char *violation_msg;
	unsigned int in_msg_dump;
	unsigned int show_region;
	unsigned int ctrl_intf;
	struct emimpu_region_t *ap_rg_info;
	struct emimpu_dbg_cb *dbg_cb_list;
	bool boot_live;
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	atomic_t board_irq_count;
	atomic_t board_ack_failures;
	unsigned long board_ack_result[2];
#endif
};

struct emimpu_callbacks {
	struct list_head list;
	unsigned long owner;
	irqreturn_t (*debug_dump)(unsigned int emi_id, struct reg_info_t *dump, unsigned int len);
	bool handled;
};

static struct platform_device *emimpu_pdev;
static bool emimpu_owner_ready;
static unsigned int bypass;
static int emimpu_probe(struct platform_device *pdev);
static irqreturn_t (*pre_handling_cb)(
	unsigned int emi_id, struct reg_info_t *dump, unsigned int leng);
static void (*post_clear_cb)(unsigned int emi_id);
static void (*md_handling_cb)(const char *vio_msg);

static void set_regs(
	struct reg_info_t *reg_list, unsigned int reg_cnt,
	void __iomem *emi_cen_base)
{
	unsigned int i, j;

	for (i = 0; i < reg_cnt; i++)
		for (j = 0; j < reg_list[i].leng; j++)
			writel(reg_list[i].value, emi_cen_base +
				reg_list[i].offset + 4 * j);
}

int emimpu_ap_region_init(void)
{
	struct emimpu_dev_t *emimpu_dev_ptr;
	int ret;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return 0;

	pr_info("%s: enable AP region\n", __func__);

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);
	if (!(emimpu_dev_ptr->ap_rg_info))
		return 0;

	ret = mtk_emimpu_set_protection(emimpu_dev_ptr->ap_rg_info);
	if (ret)
		return ret;
	mtk_emimpu_free_region(emimpu_dev_ptr->ap_rg_info);

	kfree(emimpu_dev_ptr->ap_rg_info);
	emimpu_dev_ptr->ap_rg_info = NULL;
	return 0;
}

/*
 * mtk_emimpu_init_region - init rg_info's apc data with default forbidden
 * @rg_info:	the target region for init
 * @rg_num:	the region id for the rg_info
 *
 * Returns 0 for success and 1 for abort
 */
static int emimpu_init_region_for_owner(struct emimpu_dev_t *emimpu_dev_ptr,
		struct emimpu_region_t *rg_info, unsigned int rg_num)
{
	unsigned int size;
	unsigned int i;


	if (rg_num >= emimpu_dev_ptr->region_cnt) {
		pr_info("%s: fail, out-of-range region\n", __func__);
		return -1;
	}

	rg_info->start = 0;
	rg_info->end = 0;
	rg_info->rg_num = rg_num;
	rg_info->lock = false;

	size = sizeof(unsigned int) * emimpu_dev_ptr->domain_cnt;
	rg_info->apc = kmalloc(size, GFP_KERNEL);
	if (!(rg_info->apc))
		return -ENOMEM;
	for (i = 0; i < emimpu_dev_ptr->domain_cnt; i++)
		rg_info->apc[i] = MTK_EMIMPU_FORBIDDEN;

	return 0;
}

int mtk_emimpu_init_region(struct emimpu_region_t *rg_info, unsigned int rg_num)
{
	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;
	if (!emimpu_pdev)
		return -1;
	return emimpu_init_region_for_owner(platform_get_drvdata(emimpu_pdev),
		rg_info, rg_num);
}
EXPORT_SYMBOL(mtk_emimpu_init_region);

/*
 * mtk_emi_mpu_free_region - free the apc data in rg_info
 * @rg_info:	the target region for free
 *
 * Returns 0 for success
 */
int mtk_emimpu_free_region(struct emimpu_region_t *rg_info)
{
	kfree(rg_info->apc);
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_free_region);

/*
 * mtk_emimpu_set_addr - set the address space
 * @rg_info:	the target region for address setting
 * @start:	the start address
 * @end:	the end address
 *
 * Returns 0 for success
 */
int mtk_emimpu_set_addr(struct emimpu_region_t *rg_info,
	unsigned long long start, unsigned long long end)
{
	rg_info->start = start;
	rg_info->end = end;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_set_addr);

/*
 * mtk_emimpu_set_apc - set access permission for target domain
 * @rg_info:	the target region for apc setting
 * @d_num:	the target domain id
 * @apc:	the access permission setting
 *
 * Returns 0 for success
 */
int mtk_emimpu_set_apc(struct emimpu_region_t *rg_info,
	unsigned int d_num, unsigned int apc)
{
	struct emimpu_dev_t *emimpu_dev_ptr;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return -1;

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	if (d_num >= emimpu_dev_ptr->domain_cnt) {
		pr_info("%s: fail, out-of-range domain\n", __func__);
		return -1;
	}

	rg_info->apc[d_num] = apc & 0x7;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_set_apc);

/*
 * mtk_emimpu_lock_region - set lock for target region
 * @rg_info:	the target region for lock
 * @lock:	enable/disable lock
 *
 * Returns 0 for success
 */
int mtk_emimpu_lock_region(struct emimpu_region_t *rg_info, bool lock)
{
	rg_info->lock = lock;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_lock_region);

/*
 * mtk_emimpu_set_protection - set emimpu protect into device
 * @rg_info:	the target region information
 *
 * Return 0 for success, -1 for fail
 */
static int emimpu_set_protection_for_owner(struct emimpu_dev_t *emimpu_dev_ptr,
		struct emimpu_region_t *rg_info)
{
	unsigned int start, end;
	unsigned int group_apc;
	unsigned int d_group;
	unsigned int align_mask;
	struct arm_smccc_res smc_res;
	int i, j;

	d_group = emimpu_dev_ptr->domain_cnt / 8;

	if (!(rg_info->apc)) {
		pr_info("%s: fail, protect without init\n", __func__);
		return -1;
	}

	/**
	 * Check alignment of start & size.
	 *	Take 64KB align as example (start: 0x40010000, size: 0x00020000)
	 *		=> [start, end] = [0x40010000, 0x4002FFFF]
	 */
	pr_info("%s: rg(%u, [%#llx, %#llx]), align_bit(%u).\n", __func__, rg_info->rg_num,
		rg_info->start, rg_info->end, emimpu_dev_ptr->addr_align);
	align_mask = (0x1u << emimpu_dev_ptr->addr_align) - 1;
	if ((0x0 != (align_mask & rg_info->start)) ||
		(align_mask != (align_mask & rg_info->end))) {
		panic("%s: region(%u, [%#llx, %#llx]) is not align!",
			__func__, rg_info->rg_num, rg_info->start, rg_info->end);
		return -1;
	}

	start = (unsigned int)
		(rg_info->start >> (emimpu_dev_ptr->addr_align)) |
		(rg_info->rg_num << 24);

	for (i = d_group - 1; i >= 0; i--) {
		end = (unsigned int)
			(rg_info->end >> (emimpu_dev_ptr->addr_align)) |
			(i << 24);

		for (group_apc = 0, j = 0; j < 8; j++)
			group_apc |=
				((rg_info->apc[i * 8 + j]) & 0x7) << (3 * j);
		if ((i == 0) && rg_info->lock)
			group_apc |= 0x80000000;

		arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_SET,
			start, end, group_apc, 0, 0, 0, &smc_res);
		if (smc_res.a0) {
			pr_err_ratelimited("EMIMPU: SET region=%u group=%d status=%#lx start=%#x end=%#x apc=%#x\n",
				rg_info->rg_num, i, smc_res.a0, start, end, group_apc);
			return -EPERM;
		}
	}

	return 0;
}

int mtk_emimpu_set_protection(struct emimpu_region_t *rg_info)
{
	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;
	if (!emimpu_pdev)
		return -1;
	return emimpu_set_protection_for_owner(platform_get_drvdata(emimpu_pdev),
		rg_info);
}
EXPORT_SYMBOL(mtk_emimpu_set_protection);

/*
 * mtk_emimpu_clear_protection - clear emimpu protection
 * @rg_info:	the target region information
 *
 * Return 0 for success, -1 for fail
 */
int mtk_emimpu_clear_protection(struct emimpu_region_t *rg_info)
{
	struct emimpu_dev_t *emimpu_dev_ptr;
	struct arm_smccc_res smc_res;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return -1;

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	if (rg_info->rg_num > emimpu_dev_ptr->region_cnt) {
		pr_info("%s: region %u overflow\n", __func__, rg_info->rg_num);
		return -1;
	}

	arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_CLEAR,
		rg_info->rg_num, 0, 0, 0, 0, 0, &smc_res);

	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_clear_protection);

/*
 * mtk_emimpu_prehandle_register - register callback for irq prehandler
 * @bypass_func:	function point for prehandler
 *
 * Return 0 for success, -EINVAL for fail
 */
int mtk_emimpu_prehandle_register(
	irqreturn_t (*bypass_func)
	(unsigned int emi_id, struct reg_info_t *dump, unsigned int leng))
{
	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!bypass_func) {
		pr_info("%s: bypass_func is NULL\n", __func__);
		return -EINVAL;
	}

	pre_handling_cb = bypass_func;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_prehandle_register);

/*
 * mtk_emimpu_postclear_register - register callback for clear posthandler
 * @clear_func:	function point for posthandler
 *
 * Return 0 for success, -EINVAL for fail
 */
int mtk_emimpu_postclear_register(void (*clear_func)(unsigned int emi_id))
{
	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!clear_func) {
		pr_info("%s: clear_func is NULL\n", __func__);
		return -EINVAL;
	}

	post_clear_cb = clear_func;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_postclear_register);

/*
 * mtk_emimpu_debugdump_register - register callback for debug info dump
 * @debug_func:	function point for debug info dump
 *
 * Return 0 for success, -EINVAL for fail
 */
int mtk_emimpu_debugdump_register(void (*debug_func)(void))
{
	struct emimpu_dbg_cb *targ_dbg_cb;
	struct emimpu_dbg_cb *curr_dbg_cb;
	struct emimpu_dev_t *emimpu_dev_ptr;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return -EINVAL;

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	if (!debug_func) {
		pr_info("%s: debug_func is NULL\n", __func__);
		return -EINVAL;
	}

	targ_dbg_cb = kmalloc(sizeof(struct emimpu_dbg_cb), GFP_KERNEL);
	if (!targ_dbg_cb)
		return -ENOMEM;

	targ_dbg_cb->func = debug_func;
	targ_dbg_cb->next_dbg_cb = NULL;

	if (!(emimpu_dev_ptr->dbg_cb_list)) {
		emimpu_dev_ptr->dbg_cb_list = targ_dbg_cb;
		return 0;
	}

	for (curr_dbg_cb = emimpu_dev_ptr->dbg_cb_list; curr_dbg_cb;
		curr_dbg_cb = curr_dbg_cb->next_dbg_cb) {
		if (!(curr_dbg_cb->next_dbg_cb)) {
			curr_dbg_cb->next_dbg_cb = targ_dbg_cb;
			break;
		}
	}

	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_debugdump_register);

/*
 * mtk_emimpu_md_handling_register - register callback for md handling
 * @md_handling_func:	function point for md handling
 *
 * Return 0 for success, -EINVAL for fail
 */
int mtk_emimpu_md_handling_register(emimpu_md_handler md_handling_func)
{
	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!md_handling_func) {
		pr_info("%s: md_handling_func is NULL\n", __func__);
		return -EINVAL;
	}

	md_handling_cb = md_handling_func;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_md_handling_register);

/*
 * mtk_emimpu_register_callback - register callback for debug handling
 * @mpucb:   function point for debug handling
 *
 * Return 0 for success, -EINVAL or -ENOMEN for fail
 *
 * This function can only be called in a non-atomic context since it may sleep
 */
int mtk_emimpu_register_callback(
	irqreturn_t (*debug_dump)
	(unsigned int emi_id, struct reg_info_t *dump, unsigned int len))
{
	struct emimpu_callbacks *mpucb;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!debug_dump) {
		pr_info("%s: %p is NULL", __func__, __builtin_return_address(0));
		return -EINVAL;
	}

	mpucb = kmalloc(sizeof(struct emimpu_callbacks), GFP_KERNEL);
	if (!mpucb)
		return -ENOMEM;

	mpucb->owner = (unsigned long)__builtin_return_address(0);
	mpucb->debug_dump = debug_dump;
	mpucb->handled = false;

	INIT_LIST_HEAD(&mpucb->list);

	mutex_lock(&mpucb_mutex);
	list_add(&mpucb->list, &mpucb_list);
	mutex_unlock(&mpucb_mutex);

	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_register_callback);

/*
 * mtk_clear_md_violation - clear irq for md violation
 *
 * No return
 */
static void emimpu_clear_md_for_owner(struct emimpu_dev_t *emimpu_dev_ptr)
{
	void __iomem *emi_cen_base;
	unsigned int emi_id;

	for (emi_id = 0; emi_id < emimpu_dev_ptr->emi_cen_cnt; emi_id++) {
		emi_cen_base = emimpu_dev_ptr->emi_cen_base[emi_id];

		set_regs(emimpu_dev_ptr->clear_md_reg,
			emimpu_dev_ptr->clear_md_reg_cnt, emi_cen_base);
	}
}

void mtk_clear_md_violation(void)
{
	struct emimpu_dev_t *emimpu_dev_ptr;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		panic("EMIMPU: void clear requested before provider admission");

	if (!emimpu_pdev)
		return;

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	emimpu_clear_md_for_owner(emimpu_dev_ptr);
}
EXPORT_SYMBOL(mtk_clear_md_violation);

static unsigned int emimpu_read_protection(
	unsigned int reg_type, unsigned int region, unsigned int dgroup)
{
	struct arm_smccc_res smc_res;

	arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_READ,
		reg_type, region, dgroup, 0, 0, 0, &smc_res);
	return (unsigned int)smc_res.a0;
}

static ssize_t emimpu_ctrl_show(struct device_driver *driver, char *buf)
{
	struct emimpu_dev_t *emimpu_dev_ptr;
	ssize_t ret;
	unsigned int i;
	unsigned int region;
	unsigned int apc;
	unsigned long long start, end;
	static const char *permission[8] = {
		"No",
		"S_RW",
		"S_RW_NS_R",
		"S_RW_NS_W",
		"S_R_NS_R",
		"FORBIDDEN",
		"S_R_NS_RW",
		"NONE"
	};

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return strlen(buf);

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	for (ret = 0, region = emimpu_dev_ptr->show_region;
		region < emimpu_dev_ptr->region_cnt; region++) {
		start = (unsigned long long)emimpu_read_protection(
			MTK_EMIMPU_READ_SA, region, 0);
		start = (start << (emimpu_dev_ptr->addr_align)) +
			emimpu_dev_ptr->dram_start;

		end = (unsigned long long)emimpu_read_protection(
			MTK_EMIMPU_READ_EA, region, 0);
		end = (end << (emimpu_dev_ptr->addr_align)) +
			emimpu_dev_ptr->dram_start;

		ret += snprintf(buf + ret, PAGE_SIZE - ret,
			"R%u-> 0x%llx to 0x%llx\n",
			region, start, end + 0xFFFF);
		if (ret >= PAGE_SIZE)
			return strlen(buf);

		for (i = 0; i < (emimpu_dev_ptr->domain_cnt / 8); i++) {
			apc = emimpu_read_protection(
				MTK_EMIMPU_READ_APC, region, i);
			ret += snprintf(buf + ret, PAGE_SIZE - ret,
				"%s, %s, %s, %s\n%s, %s, %s, %s\n\n",
				permission[(apc >> 0) & 0x7],
				permission[(apc >> 3) & 0x7],
				permission[(apc >> 6) & 0x7],
				permission[(apc >> 9) & 0x7],
				permission[(apc >> 12) & 0x7],
				permission[(apc >> 15) & 0x7],
				permission[(apc >> 18) & 0x7],
				permission[(apc >> 21) & 0x7]);
			if (ret >= PAGE_SIZE)
				return strlen(buf);
		}
	}

	return strlen(buf);
}

static ssize_t emimpu_ctrl_store
	(struct device_driver *driver, const char *buf, size_t count)
{
	struct emimpu_dev_t *emimpu_dev_ptr;
	char *command;
	char *backup_command;
	char *ptr;
	char *token[MTK_EMI_MAX_TOKEN];
	static struct emimpu_region_t *rg_info;
	unsigned long long start, end;
	unsigned long region;
	unsigned long dgroup;
	unsigned long apc;
	int i, j, ret;

	if (IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER) &&
	    !smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;

	if (!emimpu_pdev)
		return count;

	emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	if (!(emimpu_dev_ptr->ctrl_intf))
		return count;

	if (!rg_info) {
		rg_info = kmalloc(sizeof(struct emimpu_region_t), GFP_KERNEL);
		if (!rg_info)
			return count;
		rg_info->apc = kmalloc_array(
			emimpu_dev_ptr->domain_cnt, sizeof(unsigned int),
			GFP_KERNEL);
		if (!(rg_info->apc)) {
			kfree(rg_info);
			rg_info = NULL;
			return count;
		}
		rg_info->lock = false;
	}

	if ((strlen(buf) + 1) > MTK_EMI_MAX_CMD_LEN) {
		pr_info("%s: store command overflow\n", __func__);
		return count;
	}

	pr_info("%s: store: %s\n", __func__, buf);

	command = kmalloc((size_t) MTK_EMI_MAX_CMD_LEN, GFP_KERNEL);
	if (!command)
		return count;
	backup_command = command;
	strscpy(command, buf, (size_t) MTK_EMI_MAX_CMD_LEN);

	for (i = 0; i < MTK_EMI_MAX_TOKEN; i++) {
		ptr = strsep(&command, " ");
		if (!ptr)
			break;
		token[i] = ptr;
	}

	if (!strncmp(buf, "SHOW", strlen("SHOW"))) {
		if (i < 2)
			goto emimpu_ctrl_store_end;

		pr_info("%s: %s %s\n", __func__, token[0], token[1]);

		ret = kstrtoul(token[1], 10, &region);
		if (ret != 0) {
			pr_info("%s: fail to parse region\n", __func__);
			goto emimpu_ctrl_store_end;
		}

		if (region < emimpu_dev_ptr->region_cnt) {
			emimpu_dev_ptr->show_region = (unsigned int) region;
			pr_info("%s: show_region to %u\n",
				__func__, emimpu_dev_ptr->show_region);
		}
	} else if (!strncmp(buf, "SET", strlen("SET"))) {
		if (i < 3)
			goto emimpu_ctrl_store_end;

		pr_info("%s: %s %s %s\n",
			__func__, token[0], token[1], token[2]);

		ret = kstrtoul(token[1], 10, &dgroup);
		if (ret != 0) {
			pr_info("%s: fail to parse dgroup\n", __func__);
			goto emimpu_ctrl_store_end;
		}
		ret = kstrtoul(token[2], 16, &apc);
		if (ret != 0) {
			pr_info("[MPU] fail to parse apc\n");
			goto emimpu_ctrl_store_end;
		}

		if (dgroup < (emimpu_dev_ptr->domain_cnt / 8)) {
			pr_info("%s: apc[%lu]: 0x%lx\n",
				__func__, dgroup, apc);

			for (j = 0; j < 8; j++)
				rg_info->apc[dgroup * 8 + j] =
					((unsigned int)apc >> (3 * j)) & 0x7;
		}
		if (dgroup == 0)
			rg_info->lock = apc & 0x80000000;
	} else if (!strncmp(buf, "ON", strlen("ON"))) {
		if (i < 4)
			goto emimpu_ctrl_store_end;

		pr_info("%s: %s %s %s %s\n",
			__func__, token[0], token[1], token[2], token[3]);

		ret = kstrtoull(token[1], 16, &start);
		if (ret != 0) {
			pr_info("%s: fail to parse start\n", __func__);
			goto emimpu_ctrl_store_end;
		}
		ret = kstrtoull(token[2], 16, &end);
		if (ret != 0) {
			pr_info("%s: fail to parse end\n", __func__);
			goto emimpu_ctrl_store_end;
		}
		ret = kstrtoul(token[3], 10, &region);
		if (ret != 0) {
			pr_info("%s: fail to parse region\n", __func__);
			goto emimpu_ctrl_store_end;
		}

		if (region < emimpu_dev_ptr->region_cnt) {
			rg_info->start = start;
			rg_info->end = end;
			rg_info->rg_num = (unsigned int)region;
			mtk_emimpu_set_protection(rg_info);
		}
	} else if (!strncmp(buf, "OFF", strlen("OFF"))) {
		if (i < 2)
			goto emimpu_ctrl_store_end;

		pr_info("%s: %s %s\n", __func__, token[0], token[1]);

		ret = kstrtoul(token[1], 10, &region);
		if (ret != 0) {
			pr_info("%s: fail to parse region\n", __func__);
			goto emimpu_ctrl_store_end;
		}

		if (region < emimpu_dev_ptr->region_cnt) {
			rg_info->rg_num = (unsigned int)region;
			mtk_emimpu_clear_protection(rg_info);
		}
	} else
		pr_info("%s: unknown store command\n", __func__);

emimpu_ctrl_store_end:
	kfree(backup_command);

	return count;
}
static DRIVER_ATTR_RW(emimpu_ctrl);

static void clear_violation(
	struct emimpu_dev_t *emimpu_dev_ptr, unsigned int emi_id)
{
	void __iomem *emi_cen_base;

	emi_cen_base = emimpu_dev_ptr->emi_cen_base[emi_id];

	set_regs(emimpu_dev_ptr->clear_reg,
		emimpu_dev_ptr->clear_reg_cnt, emi_cen_base);

	if (post_clear_cb)
		post_clear_cb(emi_id);
}

static void emimpu_dump_msg(struct work_struct *work)
{
	struct emimpu_dbg_cb *curr_dbg_cb;
	struct emimpu_dev_t *emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);

	for (curr_dbg_cb = emimpu_dev_ptr->dbg_cb_list; curr_dbg_cb;
		curr_dbg_cb = curr_dbg_cb->next_dbg_cb)
		curr_dbg_cb->func();

	pr_info("%s: call aee\n", __func__);
	aee_kernel_exception("EMIMPU", emimpu_dev_ptr->violation_msg);
	emimpu_dev_ptr->in_msg_dump = 0;
}
static DECLARE_WORK(emimpu_dump_msg_wq, emimpu_dump_msg);

#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
/* K52 devmpu_emi.c claims only the hyper-violation here. Do not import
 * Lyriq's unconditional GENIEZONE read-bypass branch. The generic EMI
 * message below retains the original bank/MPUS/MPUT/MPUT_2ND evidence.
 */
static irqreturn_t emimpu_board_devmpu_prehandle(unsigned int emi_id,
		struct reg_info_t *dump, unsigned int leng)
{
	unsigned int i, mput_2nd = 0;

	(void)emi_id;
	for (i = 0; i < leng; i++)
		if (dump[i].offset == EMI_MPUT_2ND_OFFSET)
			mput_2nd = dump[i].value;
	if ((mput_2nd >> 21) & 0x3)
		return IRQ_HANDLED;
	return IRQ_NONE;
}

static void emimpu_board_devmpu_clear(unsigned int emi_id)
{
	struct emimpu_dev_t *mpu = platform_get_drvdata(emimpu_pdev);
	struct arm_smccc_res smc_res;

	/* Exact K52/Lyriq IRQ-context acknowledgment ABI, not a policy write.
	 * Both callers iterate the two admitted CEN banks. Preserve the donor's
	 * nonzero-return behavior: report it, without retrying or changing flow.
	 */
	arm_smccc_smc(MTK_SIP_KERNEL_DEVMPU_VIO_CLR,
			emi_id, 0, 0, 0, 0, 0, 0, &smc_res);
	mpu->board_ack_result[emi_id] = smc_res.a0;
	if (smc_res.a0 && atomic_add_unless(&mpu->board_ack_failures, 1, 3)) {
		pr_err("TB132FU DevMPU ack failed bank=%u ret=%#lx\n",
			emi_id, smc_res.a0);
	}
}

/* At most three samples, never a polling loop or a register-value gate.
 * The three offsets are exactly those already read by the genuine ISR.
 */
static void emimpu_board_irq_observe(struct emimpu_dev_t *mpu, int irq,
		unsigned int sample)
{
	unsigned int bank;
	void __iomem *base;

	if (sample != 1 && sample != 2 && sample != 1024)
		return;
	for (bank = 0; bank < mpu->emi_cen_cnt; bank++) {
		base = mpu->emi_cen_base[bank];
		pr_info("TB132FU EMI after-ack irq=%d count=%u bank=%u ret=%#lx mpus=%#x mput=%#x mput2=%#x\n",
			irq, sample, bank, mpu->board_ack_result[bank],
			readl(base + EMI_MPUS_OFFSET),
			readl(base + EMI_MPUT_OFFSET),
			readl(base + EMI_MPUT_2ND_OFFSET));
	}
}
#endif

static int bypass_violation(unsigned int emi_id, struct reg_info_t *dump, unsigned int len)
{
	unsigned int i;
	unsigned int mpus = 0, mput = 0, mput_2nd = 0;
	unsigned int master_id;
	unsigned int port_id;
	unsigned int wr_vio, wr_oo_vio;

	for (i = 0; i < len; i++) {
		if (dump[i].offset == EMI_MPUS_OFFSET)
			mpus = dump[i].value;
		if (dump[i].offset == EMI_MPUT_OFFSET)
			mput = dump[i].value;
		if (dump[i].offset == EMI_MPUT_2ND_OFFSET)
			mput_2nd = dump[i].value;
	}
	if (!mput && !mput_2nd) {
		pr_err("%s:%d failed to get violation from emi\n", __func__,
			   __LINE__);
		return 0;
	}
	master_id = mpus & 0xFFFF;
	wr_vio = (mpus >> 29) & 0x3;
	wr_oo_vio = (mpus >> 27) & 0x3;
	port_id = master_id & 0x7;
	#if IS_ENABLED(CONFIG_MTK_ENABLE_GENIEZONE) \
	|| IS_ENABLED(CONFIG_MTK_SEC_VIDEO_PATH_SUPPORT)
	if ((wr_vio == 2) && (wr_oo_vio == 0) &&
		((port_id == 0) || (port_id == 1)))
		return 1;
	#endif
	return 0;
}

static irqreturn_t emimpu_violation_irq(int irq, void *dev_id)
{
	struct emimpu_dev_t *emimpu_dev_ptr =
		(struct emimpu_dev_t *)platform_get_drvdata(emimpu_pdev);
	struct reg_info_t *dump_reg = emimpu_dev_ptr->dump_reg;
	void __iomem *emi_cen_base;
	unsigned int emi_id;
	unsigned int i;
	bool violation, mpu_violation;
	char *aee_msg;
	ssize_t aee_msg_cnt;
	int ret_temp;
	struct emimpu_callbacks *mpucb;
	char md_str[MTK_EMI_MAX_CMD_LEN + 10] = {'\0'};

#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	unsigned int board_sample = 0;

	if (atomic_read(&emimpu_dev_ptr->board_irq_count) < 1024)
		board_sample = atomic_inc_return(&emimpu_dev_ptr->board_irq_count);
	if (board_sample == 1 || board_sample == 2 || board_sample == 1024)
		pr_info("TB132FU EMI irq-enter irq=%d count=%u ready=%u\n",
			irq, board_sample, smp_load_acquire(&emimpu_owner_ready));
#endif

	if (emimpu_dev_ptr->in_msg_dump)
		goto ignore_violation;

	aee_msg = emimpu_dev_ptr->violation_msg;
	ret_temp = snprintf(aee_msg, MTK_EMI_MAX_CMD_LEN, "violation\n");
	aee_msg_cnt = (ret_temp < 0) ? 0 : (ssize_t)ret_temp;

	mpu_violation = false;
	for (emi_id = 0; emi_id < emimpu_dev_ptr->emi_cen_cnt; emi_id++) {
		violation = false;
		emi_cen_base = emimpu_dev_ptr->emi_cen_base[emi_id];

		for (i = 0; i < emimpu_dev_ptr->dump_cnt; i++) {
			dump_reg[i].value = readl(
				emi_cen_base + dump_reg[i].offset);

			if (aee_msg_cnt < MTK_EMI_MAX_CMD_LEN) {
				ret_temp = snprintf(aee_msg + aee_msg_cnt,
					MTK_EMI_MAX_CMD_LEN - aee_msg_cnt,
					"%s(%d),%s(%x),%s(%x);\n",
					"emi", emi_id,
					"off", dump_reg[i].offset,
					"val", dump_reg[i].value);
				aee_msg_cnt += (ret_temp < 0) ? 0 : (ssize_t)ret_temp;
			}

			if (dump_reg[i].value)
				violation = true;
		}
		if ((bypass == 1) && bypass_violation(emi_id, dump_reg,
					emimpu_dev_ptr->dump_cnt) == 1){
			pr_info("[MPU] bypass flow\n");
			clear_violation(emimpu_dev_ptr, emi_id);
			emimpu_clear_md_for_owner(emimpu_dev_ptr);
			continue;
		}

		if (!violation)
			continue;

		if (pre_handling_cb)
			if (pre_handling_cb(emi_id,
				dump_reg, emimpu_dev_ptr->dump_cnt)
				== IRQ_HANDLED) {
				clear_violation(emimpu_dev_ptr, emi_id);
				emimpu_clear_md_for_owner(emimpu_dev_ptr);
				continue;
			}

		mpu_violation = true;

		list_for_each_entry_reverse(mpucb, &mpucb_list, list) {
			if (mpucb->debug_dump)
				if (mpucb->debug_dump(emi_id,
					dump_reg, emimpu_dev_ptr->dump_cnt)
					== IRQ_HANDLED) {
					mpucb->handled = true;
					mpu_violation = false;
					clear_violation(emimpu_dev_ptr, emi_id);
					emimpu_clear_md_for_owner(emimpu_dev_ptr);
					break;
				}
		}

		if (md_handling_cb) {
			strscpy(md_str, "emi-mpu.c", 10);
			strncat(md_str, aee_msg, sizeof(md_str) - strlen(md_str) - 1);
			md_handling_cb(md_str);
		}
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	if (board_sample == 1 || board_sample == 2 || board_sample == 1024)
#endif
	pr_info("%s: %s", __func__, aee_msg);
	if (mpu_violation) {
		emimpu_dev_ptr->in_msg_dump = 1;
		schedule_work(&emimpu_dump_msg_wq);
	}

ignore_violation:
	for (emi_id = 0; emi_id < emimpu_dev_ptr->emi_cen_cnt; emi_id++)
		clear_violation(emimpu_dev_ptr, emi_id);

#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	emimpu_board_irq_observe(emimpu_dev_ptr, irq, board_sample);
#endif

	return IRQ_HANDLED;
}

static void emimpu_remove(struct platform_device *dev)
{
}

static const struct of_device_id emimpu_of_ids[] = {
	{.compatible = "mediatek,common-emimpu",},
	{}
};

static struct platform_driver emimpu_drv = {
	.probe = emimpu_probe,
	.remove = emimpu_remove,
	.driver = {
		.name = "emimpu_driver",
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
		.suppress_bind_attrs = true,
#endif
		.owner = THIS_MODULE,
		.of_match_table = emimpu_of_ids,
	},
};

/* In the genuine legacy-v1 EMI owner, after emimpu_drv is defined. */
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
static atomic_t emimpu_board_claim = ATOMIC_INIT(0);
static bool emimpu_board_retry;
static DEFINE_MUTEX(emimpu_board_ap_lock);
static bool emimpu_board_ap_late;
static int emimpu_board_ap_error;
module_param_named(fitted_emimpu_ap_error, emimpu_board_ap_error, int, 0444);

/* Process-context checkpoints only. These raw, potentially concurrent samples
 * use the same three read-only CEN offsets as the K52 ISR. No value is a gate.
 * Short records fit the camera renderer's 80-character line limit.
 */
static void emimpu_screen_observe(struct emimpu_dev_t *mpu)
{
	unsigned int bank;

	for (bank = 0; bank < mpu->emi_cen_cnt; bank++) {
		void __iomem *base = mpu->emi_cen_base[bank];

		pr_info("TB132FU_EMI b%u p=%08x t=%08x\n", bank,
			readl(base + EMI_MPUS_OFFSET), readl(base + EMI_MPUT_OFFSET));
		pr_info("TB132FU_EMI b%u t2=%08x count=%u\n", bank,
			readl(base + EMI_MPUT_2ND_OFFSET),
			atomic_read(&mpu->board_irq_count));
		pr_info("TB132FU_EMI b%u ack=%lx\n", bank,
			READ_ONCE(mpu->board_ack_result[bank]));
	}
}

static void emimpu_screen_checkpoint(enum tb132fu_screen_phase phase)
{
	struct emimpu_dev_t *mpu = platform_get_drvdata(emimpu_pdev);
	int ret;

	pr_info("TB132FU_EMI checkpoint=%u\n", phase);
	emimpu_screen_observe(mpu);
	ret = tb132fu_screen_stage(phase);
	if (ret)
		pr_err_ratelimited("TB132FU EMI: diagnostic checkpoint %u refused (%d)\n",
			phase, ret);
}

/* Caller holds emimpu_board_ap_lock. Both late-init and a deferred probe
 * rendezvous here; a late initcall return alone does not retry a probe.
 */
static int emimpu_board_apply_pending_ap(void)
{
	int ret;

	if (!emimpu_board_ap_late)
		return 0;
	if (emimpu_board_ap_error)
		return emimpu_board_ap_error;
	if (!smp_load_acquire(&emimpu_owner_ready))
		return -EPROBE_DEFER;
	emimpu_screen_checkpoint(TB132FU_SCREEN_BEFORE_AP_POLICY);
	ret = emimpu_ap_region_init();
	if (ret) {
		/* Preserve the partially applied descriptor/provider. No retry,
		 * release or dependent native launch follows this real failure.
		 */
		emimpu_board_ap_error = ret;
		pr_err("EMIMPU: AP protection failed (%d); descriptor/provider retained\n", ret);
		return ret;
	}
	emimpu_screen_checkpoint(TB132FU_SCREEN_AP_POLICY_DONE);
	return 0;
}

static void emimpu_board_release_claim(void *data)
{
	/* Registered first: no new probe before every old devres is gone. */
	if (READ_ONCE(emimpu_board_retry))
		atomic_set(&emimpu_board_claim, 0);
}

static void emimpu_board_free_ap(void *data)
{
	struct emimpu_dev_t *mpu = data;

	if (mpu->ap_rg_info) {
		mtk_emimpu_free_region(mpu->ap_rg_info);
		kfree(mpu->ap_rg_info);
		mpu->ap_rg_info = NULL;
	}
}

static void emimpu_board_guard(void *data)
{
	struct emimpu_dev_t *mpu = data;

	if (READ_ONCE(mpu->boot_live))
		panic("EMIMPU: refusing teardown after protection/publication");
}

static int emimpu_board_u32(struct device_node *node, const char *name,
			    u32 expected, u32 *value)
{
	if (of_property_count_u32_elems(node, name) != 1 ||
	    of_property_read_u32(node, name, value) || *value != expected)
		return -EINVAL;
	return 0;
}

static int emimpu_board_words(struct device_node *node, const char *name,
			      const u32 *expected, unsigned int count,
			      u32 *values)
{
	unsigned int i;

	if (of_property_count_u32_elems(node, name) != count ||
	    of_property_read_u32_array(node, name, values, count))
		return -EINVAL;
	for (i = 0; i < count; i++)
		if (values[i] != expected[i])
			return -EINVAL;
	return 0;
}

static int emimpu_board_probe(struct platform_device *pdev)
{
	/* Admission compares actual DT values against the immutable K52 owner.
	 * These are not replacement/fallback values for absent DT properties.
	 */
	static const u32 ap_policy[16] = { 0, 5, 5, 5, 2, 0, 6, 5,
					 0, 0, 5, 0, 0, 0, 5, 5 };
	static const u32 dump_policy[3] = { 0x1f0, 0x1f8, 0x1fc };
	static const u32 clear_policy[9] = { 0x160, 0xffffffff, 16,
			0x200, 0x00000003, 16, 0x1f0, 0x80000000, 1 };
	static const u32 clear_md_policy[3] = { 0x1fc, 0x80000000, 1 };
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node, *cen = NULL;
	struct emimpu_dev_t *mpu;
	struct emimpu_region_t *region;
	struct resource cen_res, *mpu_res;
	u32 ap_values[16], dump_values[3], clear_values[9], clear_md_values[3];
	u32 ap_region, slverr, bypass_value;
	int i, ret, irq;

	if (!node || !of_machine_is_compatible("lenovo,tb132fu") ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_compatible(node, "mediatek,mt6885-emimpu") ||
	    !of_device_is_compatible(node, "mediatek,common-emimpu"))
		return -ENODEV;
	if (atomic_cmpxchg(&emimpu_board_claim, 0, 1))
		return -EBUSY;
	WRITE_ONCE(emimpu_board_retry, false);
	ret = devm_add_action_or_reset(dev, emimpu_board_release_claim, NULL);
	if (ret)
		return ret;
	if (of_property_count_u32_elems(node, "mediatek,emi-reg") != 1) {
		ret = -EINVAL;
		goto out_put;
	}
	cen = of_parse_phandle(node, "mediatek,emi-reg", 0);
	if (!cen || of_node_check_flag(cen, OF_DYNAMIC) || !of_device_is_available(cen) ||
	    !of_device_is_compatible(cen, "mediatek,mt6885-emicen") ||
	    !of_device_is_compatible(cen, "mediatek,common-emicen")) {
		ret = -ENODEV;
		goto out_put;
	}
	mpu = devm_kzalloc(dev, sizeof(*mpu), GFP_KERNEL);
	if (!mpu) {
		ret = -ENOMEM;
		goto out_put;
	}
	if (emimpu_board_u32(node, "region_cnt", 32, &mpu->region_cnt) ||
	    emimpu_board_u32(node, "domain_cnt", 16, &mpu->domain_cnt) ||
	    emimpu_board_u32(node, "addr_align", 16, &mpu->addr_align) ||
	    emimpu_board_u32(node, "ctrl_intf", 1, &mpu->ctrl_intf) ||
	    emimpu_board_u32(node, "ap_region", 31, &ap_region) ||
	    emimpu_board_u32(node, "slverr", 0, &slverr) ||
	    (of_find_property(node, "bypass", NULL) &&
	     emimpu_board_u32(node, "bypass", 0, &bypass_value))) {
		ret = -EINVAL;
		goto out_put;
	}
	/* Missing bootloader geometry is an error. Validate the real packed
	 * 24-bit address fields before touching hardware, never truncate them.
	 */
	if (of_property_count_u64_elems(node, "dram_start") != 1 ||
	    of_property_count_u64_elems(node, "dram_end") != 1 ||
	    of_property_read_u64(node, "dram_start", &mpu->dram_start) ||
	    of_property_read_u64(node, "dram_end", &mpu->dram_end) ||
	    mpu->dram_start > mpu->dram_end || (mpu->dram_start & 0xffff) ||
	    (mpu->dram_end & 0xffff) != 0xffff ||
	    (mpu->dram_start >> 16) > 0xffffff || (mpu->dram_end >> 16) > 0xffffff) {
		ret = -EINVAL;
		goto out_put;
	}
	if (emimpu_board_words(node, "ap_apc", ap_policy, 16, ap_values) ||
	    emimpu_board_words(node, "dump", dump_policy, 3, dump_values) ||
	    emimpu_board_words(node, "clear", clear_policy, 9, clear_values) ||
	    emimpu_board_words(node, "clear_md", clear_md_policy, 3, clear_md_values)) {
		ret = -EINVAL;
		goto out_put;
	}
	mpu->violation_msg = devm_kzalloc(dev, MTK_EMI_MAX_CMD_LEN, GFP_KERNEL);
	mpu->dump_reg = devm_kcalloc(dev, 3, sizeof(*mpu->dump_reg), GFP_KERNEL);
	mpu->clear_reg = devm_kcalloc(dev, 3, sizeof(*mpu->clear_reg), GFP_KERNEL);
	mpu->clear_md_reg = devm_kcalloc(dev, 1, sizeof(*mpu->clear_md_reg), GFP_KERNEL);
	mpu->emi_cen_base = devm_kcalloc(dev, 2, sizeof(*mpu->emi_cen_base), GFP_KERNEL);
	mpu->emi_mpu_base = devm_kcalloc(dev, 2, sizeof(*mpu->emi_mpu_base), GFP_KERNEL);
	if (!mpu->violation_msg || !mpu->dump_reg || !mpu->clear_reg ||
	    !mpu->clear_md_reg || !mpu->emi_cen_base || !mpu->emi_mpu_base) {
		ret = -ENOMEM;
		goto out_put;
	}
	mpu->dump_cnt = 3;
	mpu->clear_reg_cnt = 3;
	mpu->clear_md_reg_cnt = 1;
	mpu->emi_cen_cnt = 2;
	for (i = 0; i < 3; i++) {
		mpu->dump_reg[i].offset = dump_values[i];
		mpu->clear_reg[i].offset = clear_values[3 * i];
		mpu->clear_reg[i].value = clear_values[3 * i + 1];
		mpu->clear_reg[i].leng = clear_values[3 * i + 2];
	}
	mpu->clear_md_reg[0].offset = clear_md_values[0];
	mpu->clear_md_reg[0].value = clear_md_values[1];
	mpu->clear_md_reg[0].leng = clear_md_values[2];
	region = kzalloc(sizeof(*region), GFP_KERNEL);
	if (!region) {
		ret = -ENOMEM;
		goto out_put;
	}
	mpu->ap_rg_info = region;
	ret = devm_add_action_or_reset(dev, emimpu_board_free_ap, mpu);
	if (ret)
		goto out_put;
	ret = emimpu_init_region_for_owner(mpu, region, ap_region);
	if (ret)
		goto out_put;
	/* Same owner implementation/allocation as the exported initializer,
	 * but explicit private context avoids prematurely publishing globals.
	 */
	ret = mtk_emimpu_set_addr(region, mpu->dram_start, mpu->dram_end);
	if (ret)
		goto out_put;
	for (i = 0; i < 16; i++)
		region->apc[i] = ap_values[i];
	ret = mtk_emimpu_lock_region(region, MTK_EMIMPU_LOCK);
	if (ret)
		goto out_put;
	if (of_address_to_resource(cen, 2, &cen_res) == 0 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 2)) {
		ret = -EINVAL;
		goto out_put;
	}
	for (i = 0; i < 2; i++) {
		ret = of_address_to_resource(cen, i, &cen_res);
		mpu_res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (ret || (cen_res.flags & IORESOURCE_MEM_NONPOSTED) ||
		    resource_size(&cen_res) != 0x1000 ||
		    cen_res.start != (i ? 0x1021d000 : 0x10219000) ||
		    !mpu_res || resource_size(mpu_res) != 0x1000 ||
		    mpu_res->start != (i ? 0x10225000 : 0x10226000)) {
			ret = -EINVAL;
			goto out_put;
		}
		/* Preserve the genuine CEN shared-map semantics of of_iomap;
		 * add only real devres cleanup, not a new exclusive resource owner.
		 */
		mpu->emi_cen_base[i] = devm_ioremap(dev, cen_res.start, resource_size(&cen_res));
		if (!mpu->emi_cen_base[i]) {
			ret = -ENOMEM;
			goto out_put;
		}
		mpu->emi_mpu_base[i] = devm_ioremap_resource(dev, mpu_res);
		if (IS_ERR(mpu->emi_mpu_base[i])) {
			ret = PTR_ERR(mpu->emi_mpu_base[i]);
			goto out_put;
		}
	}
	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto out_put;
	}
	ret = devm_add_action_or_reset(dev, emimpu_board_guard, mpu);
	if (ret)
		goto out_put;
	/* K52 publishes the initialized provider/IRQ before its late AP policy.
	 * Retain the complete descriptor until that late initcall. Arm lifetime
	 * protection before publication: an IRQ can arrive as soon as requested.
	 */
	WRITE_ONCE(mpu->boot_live, true);
	platform_set_drvdata(pdev, mpu);
	WRITE_ONCE(emimpu_pdev, pdev);
	/* The board-local K52 callbacks need only the already-complete EMI
	 * state. Install before the IRQ can run, not through exported APIs
	 * that correctly wait for full provider readiness. No new DevMPU
	 * probe, permission query, firmware policy or generic bypass is used.
	 */
	atomic_set(&mpu->board_irq_count, 0);
	atomic_set(&mpu->board_ack_failures, 0);
	pre_handling_cb = emimpu_board_devmpu_prehandle;
	post_clear_cb = emimpu_board_devmpu_clear;
	/* Complete private state exists for the genuine ISR and its workqueue.
	 * Exported provider APIs still refuse until final ready publication.
	 */
	emimpu_screen_checkpoint(TB132FU_SCREEN_BEFORE_IRQ);
	ret = devm_request_irq(dev, irq, emimpu_violation_irq, IRQF_TRIGGER_NONE,
			       "emimpu", &emimpu_drv);
	if (ret)
		panic("EMIMPU: IRQ registration failed after publication (%d)", ret);
	/* An IRQ/work item may already reference this state. Keep the earlier
	 * guard until this final guard covers the IRQ devres as well.
	 */
	ret = devm_add_action_or_reset(dev, emimpu_board_guard, mpu);
	if (ret)
		panic("EMIMPU: final lifetime guard allocation failed (%d)", ret);
	ret = driver_create_file(&emimpu_drv.driver, &driver_attr_emimpu_ctrl);
	if (ret)
		panic("EMIMPU: interface creation failed after publication (%d)", ret);
	mutex_lock(&emimpu_board_ap_lock);
	smp_store_release(&emimpu_owner_ready, true);
	emimpu_screen_checkpoint(TB132FU_SCREEN_IRQ_READY);
	ret = emimpu_board_apply_pending_ap();
	mutex_unlock(&emimpu_board_ap_lock);
	if (ret)
		dev_err(dev, "controller registered; AP policy unavailable (%d)\n", ret);
	/* Binding retains the controller/IRQ. AP policy success is separate. */
	ret = 0;
out_put:
	of_node_put(cen);
	if (ret == -EPROBE_DEFER)
		WRITE_ONCE(emimpu_board_retry, true);
	return ret;
}
#endif

static int emimpu_probe(struct platform_device *pdev)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	return emimpu_board_probe(pdev);
#else
	struct device_node *emimpu_node = pdev->dev.of_node;
	struct device_node *emicen_node =
		of_parse_phandle(emimpu_node, "mediatek,emi-reg", 0);
	struct emimpu_dev_t *emimpu_dev_ptr;
	struct emimpu_region_t *rg_info;
	struct arm_smccc_res smc_res;
	struct resource *res;
	unsigned int *dump_list;
	unsigned int emimpu_irq;
	unsigned int i;
	unsigned int *ap_apc;
	unsigned int ap_region;
	unsigned int slverr;
	int size;
	int ret;

	pr_info("%s: module probe.\n", __func__);
	emimpu_dev_ptr = devm_kmalloc(&pdev->dev,
		sizeof(struct emimpu_dev_t), GFP_KERNEL);
	if (!emimpu_dev_ptr)
		return -ENOMEM;
	emimpu_dev_ptr->in_msg_dump = 0;
	emimpu_dev_ptr->show_region = 0;
	emimpu_dev_ptr->dbg_cb_list = NULL;

	emimpu_dev_ptr->violation_msg = devm_kmalloc(&pdev->dev,
		MTK_EMI_MAX_CMD_LEN, GFP_KERNEL);
	if (!(emimpu_dev_ptr->violation_msg))
		return -ENOMEM;

	ret = of_property_read_u32(emimpu_node,
		"region_cnt", &(emimpu_dev_ptr->region_cnt));
	if (ret) {
		pr_info("%s: get region_cnt fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u32(emimpu_node,
		"domain_cnt", &(emimpu_dev_ptr->domain_cnt));
	if (ret) {
		pr_info("%s: get domain_cnt fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u32(emimpu_node,
		"addr_align", &(emimpu_dev_ptr->addr_align));
	if (ret) {
		pr_info("%s: get addr_align fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u64(emimpu_node,
		"dram_start", &(emimpu_dev_ptr->dram_start));
	if (ret) {
		pr_info("%s: get dram_start fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u64(emimpu_node,
		"dram_start", &(emimpu_dev_ptr->dram_start));
	if (ret) {
		pr_info("%s: get dram_start fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u64(emimpu_node,
		"dram_end", &(emimpu_dev_ptr->dram_end));
	if (ret) {
		pr_info("%s: get dram_end fail\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u32(emimpu_node,
		"ctrl_intf", &(emimpu_dev_ptr->ctrl_intf));
	if (ret) {
		pr_info("%s: get ctrl_intf fail\n", __func__);
		return -EINVAL;
	}

	pr_info("%s: %s(%d),%s(%d),%s(%d),%s(%llx),%s(%llx),%s(%d)\n",
		__func__,
		"region_cnt", emimpu_dev_ptr->region_cnt,
		"domain_cnt", emimpu_dev_ptr->domain_cnt,
		"addr_align", emimpu_dev_ptr->addr_align,
		"dram_start", emimpu_dev_ptr->dram_start,
		"dram_end", emimpu_dev_ptr->dram_end,
		"ctrl_intf", emimpu_dev_ptr->ctrl_intf);

	/* get dump regs */
	size = of_property_count_elems_of_size(emimpu_node,
		"dump", sizeof(char));
	if (size <= 0) {
		pr_info("%s: get dump size fail\n", __func__);
		return -EINVAL;
	}
	dump_list = devm_kmalloc(&pdev->dev, size, GFP_KERNEL);
	if (!dump_list)
		return -ENOMEM;
	size >>= 2;
	emimpu_dev_ptr->dump_cnt = size;
	ret = of_property_read_u32_array(emimpu_node, "dump",
		dump_list, size);
	if (ret) {
		pr_info("%s: get dump fail\n", __func__);
		return -EINVAL;
	}
	size *= sizeof(struct reg_info_t);
	emimpu_dev_ptr->dump_reg = devm_kmalloc(&pdev->dev,
		size, GFP_KERNEL);
	if (!(emimpu_dev_ptr->dump_reg))
		return -ENOMEM;
	for (i = 0; i < emimpu_dev_ptr->dump_cnt; i++) {
		emimpu_dev_ptr->dump_reg[i].offset = dump_list[i];
		emimpu_dev_ptr->dump_reg[i].value = 0;
		emimpu_dev_ptr->dump_reg[i].leng = 0;
	}
	devm_kfree(&pdev->dev, dump_list);

	/* get clear regs */
	size = of_property_count_elems_of_size(emimpu_node,
		"clear", sizeof(char));
	if (size <= 0) {
		pr_info("%s: get clear fail\n", __func__);
		return -EINVAL;
	}
	emimpu_dev_ptr->clear_reg = devm_kmalloc(&pdev->dev,
		size, GFP_KERNEL);
	if (!(emimpu_dev_ptr->clear_reg))
		return -ENOMEM;
	emimpu_dev_ptr->clear_reg_cnt = size / sizeof(struct reg_info_t);
	size >>= 2;
	ret = of_property_read_u32_array(emimpu_node, "clear",
		(unsigned int *)(emimpu_dev_ptr->clear_reg), size);
	if (ret) {
		pr_info("%s: get clear fail\n", __func__);
		return -EINVAL;
	}

	/* get clear_md regs */
	size = of_property_count_elems_of_size(emimpu_node,
		"clear_md", sizeof(char));
	if (size <= 0) {
		pr_info("%s: get clear_md size fail\n", __func__);
		return -EINVAL;
	}
	emimpu_dev_ptr->clear_md_reg = devm_kmalloc(&pdev->dev,
		size, GFP_KERNEL);
	if (!(emimpu_dev_ptr->clear_md_reg))
		return -ENOMEM;
	emimpu_dev_ptr->clear_md_reg_cnt = size / sizeof(struct reg_info_t);
	size >>= 2;
	ret = of_property_read_u32_array(emimpu_node, "clear_md",
		(unsigned int *)(emimpu_dev_ptr->clear_md_reg), size);
	if (ret) {
		pr_info("%s: get clear_md fail\n", __func__);
		return -EINVAL;
	}

	/* get EMI base addr */
	ret = of_property_count_elems_of_size(
			emicen_node, "reg", sizeof(unsigned int) * 4);
	if (ret <= 0) {
		pr_info("%s: get emi_cen_cnt fail\n", __func__);
		return -EINVAL;
	}
	emimpu_dev_ptr->emi_cen_cnt = (unsigned int)ret;
	emimpu_dev_ptr->emi_cen_base = devm_kmalloc_array(&pdev->dev,
		emimpu_dev_ptr->emi_cen_cnt, sizeof(phys_addr_t), GFP_KERNEL);
	if (!(emimpu_dev_ptr->emi_cen_base))
		return -ENOMEM;
	emimpu_dev_ptr->emi_mpu_base = devm_kmalloc_array(&pdev->dev,
		emimpu_dev_ptr->emi_cen_cnt, sizeof(phys_addr_t), GFP_KERNEL);
	if (!(emimpu_dev_ptr->emi_mpu_base))
		return -ENOMEM;
	for (i = 0; i < emimpu_dev_ptr->emi_cen_cnt; i++) {
		emimpu_dev_ptr->emi_cen_base[i] = of_iomap(emicen_node, i);
		if (IS_ERR(emimpu_dev_ptr->emi_cen_base[i])) {
			pr_info("%s: unable to map EMI%d CEN base\n",
				__func__, i);
			return -EINVAL;
		}

		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		emimpu_dev_ptr->emi_mpu_base[i] =
			devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(emimpu_dev_ptr->emi_mpu_base[i])) {
			pr_info("%s: unable to map EMI%d MPU base\n",
				__func__, i);
			return -EINVAL;
		}
	}

	platform_set_drvdata(pdev, emimpu_dev_ptr);
	emimpu_pdev = pdev;

	/* enable AP region */
	ret = of_property_read_u32(emimpu_node, "ap_region", &ap_region);
	if (ret) {
		emimpu_dev_ptr->ap_rg_info = NULL;
		pr_info("%s: no ap_region\n", __func__);
	} else {
		size = sizeof(unsigned int) * emimpu_dev_ptr->domain_cnt;
		ap_apc = devm_kmalloc(&pdev->dev, size, GFP_KERNEL);
		if (!ap_apc)
			return -ENOMEM;
		ret = of_property_read_u32_array(emimpu_node, "ap_apc",
			(unsigned int *)ap_apc, emimpu_dev_ptr->domain_cnt);
		if (ret) {
			pr_info("%s: fail to get ap_apc\n", __func__);
			return -EINVAL;
		}

		emimpu_dev_ptr->ap_rg_info =
			kmalloc(sizeof(struct emimpu_region_t), GFP_KERNEL);
		if (!(emimpu_dev_ptr->ap_rg_info))
			return -ENOMEM;
		rg_info = emimpu_dev_ptr->ap_rg_info;
		mtk_emimpu_init_region(rg_info, ap_region);
		mtk_emimpu_set_addr(rg_info,
			emimpu_dev_ptr->dram_start, emimpu_dev_ptr->dram_end);
		for (i = 0; i < emimpu_dev_ptr->domain_cnt; i++)
			if (ap_apc[i] != MTK_EMIMPU_FORBIDDEN)
				mtk_emimpu_set_apc(rg_info, i, ap_apc[i]);
		mtk_emimpu_lock_region(rg_info, MTK_EMIMPU_LOCK);
		devm_kfree(&pdev->dev, ap_apc);
	}

	ret = of_property_read_u32(emimpu_node, "bypass", &bypass);
	if (ret)
		bypass = 0;
	pr_info("bypass == %d\n ", bypass);

	emimpu_irq = irq_of_parse_and_map(emimpu_node, 0);
	ret = request_irq(emimpu_irq, (irq_handler_t)emimpu_violation_irq,
		IRQF_TRIGGER_NONE, "emimpu", &emimpu_drv);
	if (ret) {
		pr_info("%s: fail to request irq\n", __func__);
		return -EINVAL;
	}

	ret = of_property_read_u32(emimpu_node, "slverr", &slverr);
	if (!ret && slverr)
		for (i = 0; i < emimpu_dev_ptr->domain_cnt; i++)
			arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_SLVERR,
				i, 0, 0, 0, 0, 0, &smc_res);


	ret = driver_create_file(&emimpu_drv.driver,
		&driver_attr_emimpu_ctrl);
	if (ret)
		pr_info("%s: fail to create emimpu_ctrl\n", __func__);

	return ret;
#endif
}

/* Included in the genuine legacy-v1 emimpu.c after its driver/probe owners.
 * Not a standalone driver, SMC implementation or invented provider.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
/* Return the referenced, locked physical provider; caller releases both. */
static struct platform_device *emimpu_sspm_supplier_get(struct device *consumer)
{
	struct device_node *node;
	struct platform_device *supplier;
	struct emimpu_dev_t *mpu;
	struct resource *res;
	int i, ret;

	if (!consumer || !consumer->of_node ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(consumer->of_node, "mediatek,sspm") ||
	    of_node_check_flag(consumer->of_node, OF_DYNAMIC))
		return ERR_PTR(-ENODEV);
	if (of_property_count_u32_elems(consumer->of_node, "lenovo,sspm-emi-mpu") != 1)
		return ERR_PTR(-EINVAL);
	node = of_parse_phandle(consumer->of_node, "lenovo,sspm-emi-mpu", 0);
	if (!node)
		return ERR_PTR(-EINVAL);
	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,mt6885-emimpu") ||
	    !of_device_is_compatible(node, "mediatek,common-emimpu")) {
		of_node_put(node);
		return ERR_PTR(-ENODEV);
	}
	supplier = of_find_device_by_node(node);
	of_node_put(node);
	if (!supplier)
		return ERR_PTR(-EPROBE_DEFER);
	if (&supplier->dev == consumer) {
		put_device(&supplier->dev);
		return ERR_PTR(-EINVAL);
	}
	device_lock(&supplier->dev);
	if (!device_is_bound(&supplier->dev) ||
	    supplier->dev.driver != &emimpu_drv.driver ||
	    READ_ONCE(emimpu_pdev) != supplier ||
	    !smp_load_acquire(&emimpu_owner_ready)) {
		ret = -EPROBE_DEFER;
		goto out_unlock;
	}
	mpu = platform_get_drvdata(supplier);
	if (!mpu || mpu->region_cnt != 32 || mpu->domain_cnt != 16 ||
	    mpu->addr_align != 16 || READ_ONCE(bypass)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	for (i = 0; i < 2; i++) {
		res = platform_get_resource(supplier, IORESOURCE_MEM, i);
		if (!res || res->start != (i ? 0x10225000 : 0x10226000) ||
		    resource_size(res) != 0x1000) {
			ret = -EINVAL;
			goto out_unlock;
		}
	}
	if (platform_get_resource(supplier, IORESOURCE_MEM, 2)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	if (!device_link_add(consumer, &supplier->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	return supplier;
out_unlock:
	device_unlock(&supplier->dev);
	put_device(&supplier->dev);
	return ERR_PTR(ret);
}

int mtk_emimpu_admit_sspm(struct device *consumer)
{
	struct platform_device *supplier = emimpu_sspm_supplier_get(consumer);

	if (IS_ERR(supplier))
		return PTR_ERR(supplier);
	device_unlock(&supplier->dev);
	put_device(&supplier->dev);
	return 0;
}

int mtk_emimpu_protect_sspm(struct device *consumer, phys_addr_t base,
			  phys_addr_t size,
			  int (*begin_write)(struct device *consumer))
{
	struct platform_device *supplier;
	struct emimpu_dev_t *mpu;
	struct emimpu_region_t region = { };
	int ret;

	if (!begin_write)
		return -EINVAL;
	ret = mt6893_sspm_check_reserved_range(base, size);
	if (ret)
		return ret;
	supplier = emimpu_sspm_supplier_get(consumer);
	if (IS_ERR(supplier))
		return PTR_ERR(supplier);
	mpu = platform_get_drvdata(supplier);
	if (base < mpu->dram_start || base > mpu->dram_end ||
	    size - 1 > mpu->dram_end - base) {
		ret = -EINVAL;
		goto out_unlock;
	}

	/* Retain actual K52 region5 policy: init forbids all16 domains, permit
	 * only AP/domain0 and SSPM/domain8. Deliberately retain lock=false.
	 */
	ret = mtk_emimpu_init_region(&region, 5);
	if (ret) {
		ret = -EIO;
		goto out_unlock;
	}
	ret = mtk_emimpu_set_addr(&region, base, base + size - 1);
	if (!ret)
		ret = mtk_emimpu_set_apc(&region, 0, MTK_EMIMPU_NO_PROTECTION);
	if (!ret)
		ret = mtk_emimpu_set_apc(&region, 8, MTK_EMIMPU_NO_PROTECTION);
	if (ret)
		goto out_free;
	/* All supplier admission and descriptor allocation are complete. The
	 * trusted selected consumer arms its installed lifetime guard before
	 * the first possibly irreversible region-5 write, not after it.
	 */
	ret = begin_write(consumer);
	if (ret)
		goto out_free;
	ret = mtk_emimpu_set_protection(&region);
	/* The descriptor is CPU-only; SMC consumes scalar values. Return the
	 * actual error without rollback/retry. SSPM's independent resource owner
	 * retains every firmware-visible supplier/map/IRQ on this path.
	 */
out_free:
	mtk_emimpu_free_region(&region);
out_unlock:
	device_unlock(&supplier->dev);
	put_device(&supplier->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_emimpu_protect_sspm);
#endif

static int __init emimpu_drv_init(void)
{
	int ret;

	/* Screen bookkeeping is not a physical EMI registration prerequisite. */
	if (!tb132fu_screen_stage_ready())
		pr_info("EMIMPU: display checkpoint unavailable; registering real provider\n");
	ret = platform_driver_register(&emimpu_drv);
	if (ret) {
		pr_info("%s: init fail, ret 0x%x\n", __func__, ret);
		return ret;
	}

	/* Registration success alone is not successful binding/probing. */
	if (!smp_load_acquire(&emimpu_owner_ready))
		pr_info("EMIMPU: registered; provider binding unavailable or pending\n");
#if !IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
	ret = emimpu_ap_region_init();
	/* Registration has published this driver's callbacks. Generic removal
	 * still cannot drain its IRQ/work ownership, so neither unregister nor
	 * an error return that frees module text is a safe unwind. Preserve
	 * registration success, not a claim of AP protection success. The
	 * failed AP descriptor remains owned for explicit later qualification.
	 */
	if (ret)
		pr_err("EMIMPU: registered driver, but AP protection failed (%d)\n", ret);
	ret = 0;
#endif

	return ret;
}

/* K52 defers the AP-wide policy until other builtin devices have initialized.
 * Lyriq likewise registers the provider and IRQ before applying that policy.
 * Keep K52 timing here; the domain permissions, firmware ABI and lock bit are
 * unchanged. SSPM's independent region-5 policy remains provider-owned.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_SSPM_OWNER)
static int __init emimpu_board_ap_region_init(void)
{
	int ret;

	mutex_lock(&emimpu_board_ap_lock);
	emimpu_board_ap_late = true;
	ret = emimpu_board_apply_pending_ap();
	mutex_unlock(&emimpu_board_ap_lock);
	if (ret)
		return ret;
	/* After real AP completion; never invoke native probes under the EMI lock. */
	ret = tb132fu_native_screen_launch();
	if (ret)
		pr_err("TB132FU native display handoff failed (%d); registered owners retained, dependent launch stopped\n",
			ret);
	/* The launcher stops before the next dependent registration on failure.
	 * Its already-published providers stay owned. Return the actual error;
	 * a startup wait deadline is not grounds for a whole-kernel panic.
	 */
	return ret;
}
late_initcall_sync(emimpu_board_ap_region_init);
#endif

static void __exit emimpu_drv_exit(void)
{
	platform_driver_unregister(&emimpu_drv);
}
#if IS_BUILTIN(CONFIG_MTK_EMI_LEGACY)
/* Diagnostic-only K52-like device registration, before unchanged AP7s. */
device_initcall_sync(emimpu_drv_init);
#else
module_init(emimpu_drv_init);
#endif
module_exit(emimpu_drv_exit);

MODULE_DESCRIPTION("MediaTek EMIMPU Driver v0.1");
MODULE_LICENSE("GPL");

