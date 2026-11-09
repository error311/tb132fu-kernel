// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/interrupt.h>
#include <linux/soc/mediatek/mtk-tb132fu-mcupm-owner.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sched/clock.h>
#include <linux/soc/mediatek/mtk-mbox.h>
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
#include <linux/soc/mediatek/mtk-mcupm-smem-stage.h>
#endif
#include <linux/of.h>
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
#include <soc/mediatek/mt6893_sspm_owner.h>
extern struct mtk_ipi_device sspm_ipidev;
extern struct mtk_mbox_device sspm_mboxdev;
#endif

static int mtk_mbox_sspm_error(struct mtk_mbox_device *mbdev)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	if (mbdev == &sspm_mboxdev)
		return mt6893_sspm_transport_error(&sspm_ipidev);
#endif
	return 0;
}

#define CREATE_TRACE_POINTS
#include <trace/events/mbox.h>

/*
 * memory copy to tiny
 * @param dest: dest address
 * @param src: src address
 * @param size: memory size
 */
void mtk_memcpy_to_tinysys(void __iomem *dest, const void *src, uint32_t size)
{
	int i;
	u32 __iomem *t = dest;
	const u32 *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		*t++ = *s++;
}

/*
 * memory copy from tiny
 * @param dest: dest address
 * @param src: src address
 * @param size: memory size
 */
void mtk_memcpy_from_tinysys(void *dest, const void __iomem *src, uint32_t size)
{
	int i;
	u32 *t = dest;
	const u32 __iomem *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		*t++ = *s++;
}

/*
 * write data to mbox with ipi msg header
 * function must in critical context
 */
int mtk_mbox_write_hd(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int slot, void *msg)
{
	unsigned int slot_ofs, size;
	struct mtk_mbox_info *minfo;
	struct mtk_ipi_msg *ipimsg;
	void __iomem *base;
	uint32_t len;
	unsigned long flags;

	if (!mbdev) {
		pr_notice("[MBOX]write header fail, dev null");
		return MBOX_PLT_ERR;
	}

	if (mbox >= mbdev->count || !msg) {
		pr_notice("[MBOX]write header config err");
		return MBOX_PARA_ERR;
	}

	minfo = &(mbdev->info_table[mbox]);
	base = minfo->base;
	slot_ofs = slot * MBOX_SLOT_SIZE;
	size = minfo->slot;
	ipimsg = (struct mtk_ipi_msg *)msg;
	len = ipimsg->ipihd.len;

	if ((slot_ofs + sizeof(struct mtk_ipi_msg_hd) + len)
		> size * MBOX_SLOT_SIZE)
		return MBOX_WRITE_SZ_ERR;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	/*ipi header and payload*/
	if (mbdev->memcpy_to_tiny) {
		mbdev->memcpy_to_tiny((void __iomem *)(base + slot_ofs),
			ipimsg, sizeof(struct mtk_ipi_msg_hd));
		mbdev->memcpy_to_tiny((void __iomem *)
			(base + slot_ofs + sizeof(struct mtk_ipi_msg_hd)),
			ipimsg->data, len);
	} else {
		mtk_memcpy_to_tinysys((void __iomem *)(base + slot_ofs),
			ipimsg, sizeof(struct mtk_ipi_msg_hd));
		mtk_memcpy_to_tinysys((void __iomem *)
		(base + slot_ofs + sizeof(struct mtk_ipi_msg_hd)),
			ipimsg->data, len);
	}

	minfo->record.write_count++;
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_write_hd);

/*
 * read data from mbox with ipi msg header
 * function must in critical context
 */
int mtk_mbox_read_hd(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int slot, void *dest)
{
	unsigned int slot_ofs, size;
	struct mtk_mbox_info *minfo;
	struct mtk_ipi_msg_hd *ipihd;
	void __iomem *base;
	unsigned long flags;

	if (!mbdev) {
		pr_notice("[MBOX]read header fail, dev null");
		return MBOX_PLT_ERR;
	}

	if (mbox >= mbdev->count || !dest) {
		pr_notice("[MBOX]read header config err");
		return MBOX_PARA_ERR;
	}

	minfo = &(mbdev->info_table[mbox]);
	base = minfo->base;
	slot_ofs = slot * MBOX_SLOT_SIZE;
	size = minfo->slot;
	ipihd = (struct mtk_ipi_msg_hd *)(base + slot_ofs);

	if ((slot_ofs + sizeof(struct mtk_ipi_msg_hd) + ipihd->len)
		> size * MBOX_SLOT_SIZE)
		return MBOX_READ_SZ_ERR;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	/*ipi header and payload*/
	if (mbdev->memcpy_from_tiny)
		mbdev->memcpy_from_tiny(dest, (void __iomem *)
			(base + slot_ofs + sizeof(struct mtk_ipi_msg_hd)),
			ipihd->len);
	else
		mtk_memcpy_from_tinysys(dest, (void __iomem *)
			(base + slot_ofs + sizeof(struct mtk_ipi_msg_hd)),
			ipihd->len);
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_read_hd);

/*
 * write data to mbox, function must in critical context
 */
int mtk_mbox_write(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int slot, void *data, unsigned int len)
{
	unsigned int slot_ofs, size;
	struct mtk_mbox_info *minfo;
	void __iomem *base;
	unsigned long flags;

	if (!mbdev) {
		pr_notice("[MBOX]write fail, dev or ptr null");
		return MBOX_PLT_ERR;
	}

	if (mbox >= mbdev->count || !data)
		return MBOX_PARA_ERR;

	minfo = &(mbdev->info_table[mbox]);
	base = minfo->base;
	slot_ofs = slot * MBOX_SLOT_SIZE;
	size = minfo->slot;

	if (slot > size)
		return MBOX_WRITE_SZ_ERR;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	if (mbdev->memcpy_to_tiny)
		mbdev->memcpy_to_tiny((void __iomem *)(base + slot_ofs),
			data, len);
	else
		mtk_memcpy_to_tinysys((void __iomem *)(base + slot_ofs),
			data, len);

	minfo->record.write_count++;
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_write);

/*
 * read data to user buffer, function must in critical context
 */
int mtk_mbox_read(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int slot, void *data, unsigned int len)
{
	unsigned int slot_ofs, size;
	struct mtk_mbox_info *minfo;
	void __iomem *base;
	unsigned long flags;

	if (!mbdev || !data) {
		pr_notice("[MBOX]read fail,dev or ptr null");
		return MBOX_PLT_ERR;
	}

	if (mbox >= mbdev->count)
		return MBOX_PARA_ERR;

	minfo = &(mbdev->info_table[mbox]);
	base = minfo->base;
	slot_ofs = slot * MBOX_SLOT_SIZE;
	size = minfo->slot;

	if (slot > size)
		return MBOX_READ_SZ_ERR;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	if (mbdev->memcpy_from_tiny)
		mbdev->memcpy_from_tiny(data,
			(void __iomem *)(base + slot_ofs), len);
	else
		mtk_memcpy_from_tinysys(data,
			(void __iomem *)(base + slot_ofs), len);
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_read);

/*
 * clear mbox irq,
 * with read/write function must in critical context
 */
int mtk_mbox_clr_irq(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int irq)
{
	struct mtk_mbox_info *minfo;

	if (!mbdev)
		return MBOX_PLT_ERR;

	if (mbox >= mbdev->count)
		return MBOX_IRQ_ERR;

	minfo = &(mbdev->info_table[mbox]);
	writel(irq, minfo->clr_irq_reg);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_clr_irq);

/*
 * trigger mbox irq,
 * with read/write function must in critical context
 */
int mtk_mbox_trigger_irq(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int irq)
{
	struct mtk_mbox_info *minfo;
	unsigned long flags;

	if (!mbdev)
		return MBOX_PLT_ERR;

	if (mbox >= mbdev->count)
		return MBOX_IRQ_ERR;

	minfo = &(mbdev->info_table[mbox]);
	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	writel(irq, minfo->set_irq_reg);
	minfo->record.trig_irq_count++;
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_trigger_irq);

/*
 * check mbox 32bits set irq reg status
 * with read/write function must in critical context
 * @return irq status 0: not triggered , other: irq triggered
 */
unsigned int mtk_mbox_check_send_irq(struct mtk_mbox_device *mbdev,
		unsigned int mbox, unsigned int pin_index)
{
	struct mtk_mbox_info *minfo;
	unsigned int reg, irq_state;
	unsigned long flags;

	if (!mbdev)
		return 0;

	if (mbox >= mbdev->count)
		return 0;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	irq_state = 0;
	minfo = &(mbdev->info_table[mbox]);
	if (minfo->send_status_reg)
		reg = readl(minfo->send_status_reg);
	else
		reg = readl(minfo->set_irq_reg);

	irq_state = (reg & (0x1 << pin_index));

	if (irq_state)
		minfo->record.busy_count++;

	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return irq_state;
}
EXPORT_SYMBOL_GPL(mtk_mbox_check_send_irq);

/*
 * check mbox 32bits clr irq reg status
 * with read/write function must in critical context
 * @return irq status 0: not triggered , other: irq triggered
 */
unsigned int mtk_mbox_read_recv_irq(struct mtk_mbox_device *mbdev,
		unsigned int mbox)
{
	struct mtk_mbox_info *minfo;
	unsigned int reg;

	if (!mbdev)
		return 0;

	if (mbox >= mbdev->count)
		return 0;

	minfo = &(mbdev->info_table[mbox]);

	if (minfo->recv_status_reg)
		reg = readl(minfo->recv_status_reg);
	else
		reg = readl(minfo->clr_irq_reg);

	return reg;
}
EXPORT_SYMBOL_GPL(mtk_mbox_read_recv_irq);

/*
 * set mbox base address to init register
 *
 */
int mtk_mbox_set_base_reg(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int addr)
{
	struct mtk_mbox_info *minfo;

	if (!mbdev)
		return MBOX_PLT_ERR;

	if (mbox >= mbdev->count)
		return MBOX_PARA_ERR;

	minfo = &(mbdev->info_table[mbox]);
	/* An optional init register must never turn into a NULL MMIO write. */
	if (!minfo->init_base_reg)
		return MBOX_CONFIG_ERR;
	writel(addr, minfo->init_base_reg);


	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_set_base_reg);

/*
 * set mbox base address, task context
 *
 */
int mtk_mbox_set_base_addr(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int addr)
{
	struct mtk_mbox_info *minfo;
	unsigned long flags;
	int ret;

	if (!mbdev)
		return MBOX_PLT_ERR;

	if (mbox >= mbdev->count)
		return MBOX_PARA_ERR;

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	ret = mtk_mbox_set_base_reg(mbdev, mbox, addr);

	if (ret != MBOX_DONE) {
		spin_unlock_irqrestore(
			&mbdev->info_table[mbox].mbox_lock, flags);
		return ret;
	}

	minfo = &(mbdev->info_table[mbox]);
	writel(addr, minfo->base);
	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_set_base_addr);

/*
 * mtk_mbox_cb_register, register callback function
 *
 */
int mtk_mbox_cb_register(struct mtk_mbox_device *mbdev, unsigned int pin_offset,
		mbox_pin_cb_t mbox_pin_cb, void *prdata)
{
	struct mtk_mbox_pin_recv *pin_recv;

	if (!mbdev)
		return MBOX_PLT_ERR;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	/* Board MCUPM callbacks belong exclusively to checked IPI registration. */
	if (mbdev == &mcupm_mboxdev)
		return -EBUSY;
#endif

	pin_recv = &(mbdev->pin_recv_table[pin_offset]);
	pin_recv->mbox_pin_cb = mbox_pin_cb;
	pin_recv->prdata = prdata;

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_cb_register);

/*
 * mbox polling, context is protected by mbox_lock
 */
int mtk_mbox_polling(struct mtk_mbox_device *mbdev, unsigned int mbox,
		void *data, struct mtk_mbox_pin_recv *pin_recv)
{
	struct mtk_mbox_info *minfo;
	unsigned long flags;
	unsigned int reg, irq_state;
	unsigned int recv_pin_index;
	int ret;

	if (!mbdev)
		return MBOX_PLT_ERR;

	if (mbox >= mbdev->count)
		return MBOX_PARA_ERR;

	recv_pin_index = pin_recv->pin_index;
	minfo = &(mbdev->info_table[mbox]);

	spin_lock_irqsave(&mbdev->info_table[mbox].mbox_lock, flags);
	/*check lock for */
	if (atomic_read(&pin_recv->polling_lock) == MBOX_PIN_BUSY) {
		spin_unlock_irqrestore(
			&mbdev->info_table[mbox].mbox_lock, flags);
		minfo->record.busy_count++;
		return MBOX_PIN_BUSY;
	}
	/*check bit*/
	reg = mtk_mbox_read_recv_irq(mbdev, mbox);
	irq_state = (reg & (0x1 << recv_pin_index));

	if (irq_state > 0) {
		trace_mtk_mbox_polling(mbdev->name, reg, recv_pin_index);
		/*clear bit*/
		ret = mtk_mbox_clr_irq(mbdev, mbox, irq_state);
	} else {
		spin_unlock_irqrestore(
			&mbdev->info_table[mbox].mbox_lock, flags);
		minfo->record.busy_count++;
		return MBOX_PIN_BUSY;
	}

	spin_unlock_irqrestore(&mbdev->info_table[mbox].mbox_lock, flags);
	/*copy data*/
	ret = mtk_mbox_read(mbdev, mbox, pin_recv->offset, data,
		pin_recv->msg_size * MBOX_SLOT_SIZE);

	if (ret != MBOX_DONE)
		return ret;

	pin_recv->recv_record.poll_count++;

	/*dump recv info*/
	if (mbdev->log_enable)
		mtk_mbox_dump_recv_pin(mbdev, pin_recv);

	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_polling);

/*
 * set lock status
 */
static void mtk_mbox_set_lock(struct mtk_mbox_device *mbdev, unsigned int mbox,
		unsigned int lock)
{
	struct mtk_mbox_pin_recv *pin_recv;
	int i;

	for (i = 0; i < mbdev->recv_count; i++) {
		pin_recv = &(mbdev->pin_recv_table[i]);
		if (pin_recv->mbox != mbox)
			continue;
		atomic_set(&pin_recv->polling_lock, lock);
	}
}

/*
 * mbox driver isr, in isr context
 */
static irqreturn_t mtk_mbox_isr(int irq, void *dev_id)
{
	unsigned int mbox, irq_status, irq_temp;
	struct mtk_mbox_pin_recv *pin_recv;
	struct mtk_mbox_info *minfo = (struct mtk_mbox_info *)dev_id;
	struct mtk_mbox_device *mbdev = minfo->mbdev;
	struct mtk_ipi_msg_hd *ipihead;
	mbox_ipi_cb_t notify_cb, timeout_cb;
	unsigned long flags;
	const uint64_t timeout_time = 5 * 1000 * 1000;
	uint64_t start_time = 0, end_time = 0, pre_cb_time = 0, post_cb_time = 0, cbtimediff = 0;
	uint64_t post_mbox_op_time = 0,  post_mbox_dump_time= 0;
	uint32_t execute_count = 0;
	//void *user_data;
	int ret, i;

	start_time = cpu_clock(0);
	mbox = minfo->id;
	ret = MBOX_DONE;

	spin_lock_irqsave(&minfo->mbox_lock, flags);
	/*lock pin*/
	mtk_mbox_set_lock(mbdev, mbox, MBOX_PIN_BUSY);
	/*get irq status*/
	irq_status = mtk_mbox_read_recv_irq(mbdev, mbox);
	if (!minfo->record.irq_record)
		minfo->record.irq_record = (uint32_t)irq_status;
	irq_temp = 0;
	spin_unlock_irqrestore(&minfo->mbox_lock, flags);

	trace_mtk_mbox_isr_entry(mbdev->name, irq_status);

	if (mbdev->pre_cb && mbdev->pre_cb(mbdev->prdata)) {
		ret = MBOX_PRE_CB_ERR;
		goto skip;
	}

	pre_cb_time = cpu_clock(0);

	/*execute all receive pin handler*/
	for (i = 0; i < mbdev->recv_count; i++) {
		if (mtk_mbox_sspm_error(mbdev)) {
			/* Clear the AP's pending receive bits below; no buffer copy,
			 * client callback or synthetic firmware ACK follows a fault.
			 */
			irq_temp = irq_status;
			break;
		}
		pin_recv = &(mbdev->pin_recv_table[i]);
		if (pin_recv->mbox != mbox)
			continue;
		/*recv irq trigger*/
		if (((0x1 << pin_recv->pin_index) & irq_status) > 0x0) {
			pin_recv->recv_record.recv_irq_count++;
			irq_temp = irq_temp | (0x1 << pin_recv->pin_index);
			/*check user buf*/
			if (!pin_recv->pin_buf) {
				pr_err("[MBOX Error]null ptr dev=%s ipi_id=%d",
					mbdev->name, pin_recv->chan_id);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
				if (mbdev == &sspm_mboxdev) {
					mt6893_sspm_fail(-ENXIO);
					continue;
				}
#endif
				BUG_ON(1);
			}
			if (minfo->opt == MBOX_OPT_QUEUE_DIR ||
			 minfo->opt == MBOX_OPT_QUEUE_SMEM) {
				/*queue mode*/
				ipihead = (struct mtk_ipi_msg_hd *)(minfo->base
					+ (pin_recv->offset * MBOX_SLOT_SIZE));
				ret = mtk_mbox_read_hd(mbdev, mbox,
					pin_recv->offset, pin_recv->pin_buf);

				if (pin_recv->recv_opt == MBOX_RECV_MESSAGE
					&& pin_recv->cb_ctx_opt
						== MBOX_CB_IN_ISR
					&& pin_recv->mbox_pin_cb
					&& ret == MBOX_DONE) {
					pin_recv->recv_record.pre_timestamp
						= cpu_clock(0);
					pin_recv->mbox_pin_cb(ipihead->id,
					pin_recv->prdata, pin_recv->pin_buf,
					(unsigned int)ipihead->len);
					pin_recv->recv_record.post_timestamp
						= cpu_clock(0);
					pin_recv->recv_record.cb_count++;
					execute_count++;
					cbtimediff = pin_recv->recv_record.post_timestamp
						- pin_recv->recv_record.pre_timestamp;
					if (cbtimediff > timeout_time) {
						pr_notice("[MBOX Error]dev=%s ipi_id=%d, timeout=%llu\n"
								, mbdev->name
								, pin_recv->chan_id
								, cbtimediff);
					}
				}
			} else {
				/*direct mode*/
				ret = mtk_mbox_read(mbdev, mbox,
					pin_recv->offset, pin_recv->pin_buf,
					pin_recv->msg_size * MBOX_SLOT_SIZE);

				if (pin_recv->recv_opt == MBOX_RECV_MESSAGE
					&& pin_recv->cb_ctx_opt
						== MBOX_CB_IN_ISR
					&& pin_recv->mbox_pin_cb
					&& ret == MBOX_DONE) {
					pin_recv->recv_record.pre_timestamp
						= cpu_clock(0);
					pin_recv->mbox_pin_cb(pin_recv->chan_id,
					pin_recv->prdata, pin_recv->pin_buf,
					pin_recv->msg_size * MBOX_SLOT_SIZE);
					pin_recv->recv_record.post_timestamp
						= cpu_clock(0);
					pin_recv->recv_record.cb_count++;
					execute_count++;
					cbtimediff = pin_recv->recv_record.post_timestamp
						- pin_recv->recv_record.pre_timestamp;
					if (cbtimediff > timeout_time) {
						pr_notice("[MBOX Error]dev=%s ipi_id=%d, timeout=%llu\n"
								, mbdev->name
								, pin_recv->chan_id
								, cbtimediff);
					}
				}
			}

			if (ret != MBOX_DONE)
				pr_err("[MBOX ISR]cp to buf fail,dev=%s chan=%d ret=%d",
				mbdev->name, pin_recv->chan_id, ret);

			/*dump recv info*/
			if (mbdev->log_enable)
				mtk_mbox_dump_recv(mbdev, i);
		}
	}

	if (mbdev->post_cb && mbdev->post_cb(mbdev->prdata))
		ret = MBOX_POST_CB_ERR;

	post_cb_time = cpu_clock(0);
skip:
	trace_mtk_mbox_isr_exit(mbdev->name, irq_status);

	if (ret == MBOX_PRE_CB_ERR)
		pr_notice("[MBOX ISR] pre_cb error, skip cb handle, dev=%s ret=%d",
			mbdev->name, ret);
	if (ret == MBOX_POST_CB_ERR)
		pr_notice("[MBOX ISR] post_cb error, dev=%s ret=%d",
			mbdev->name, ret);

	/*clear irq status*/
	spin_lock_irqsave(&minfo->mbox_lock, flags);
	mtk_mbox_clr_irq(mbdev, mbox, irq_temp);
	/*release pin*/
	mtk_mbox_set_lock(mbdev, mbox, MBOX_DONE);
	spin_unlock_irqrestore(&minfo->mbox_lock, flags);

	post_mbox_op_time = cpu_clock(0);
	if (mtk_mbox_sspm_error(mbdev))
		return IRQ_HANDLED;

	if (irq_temp == 0 && irq_status != 0) {
		pr_err("[MBOX ISR]dev=%s pin table err, status=%x",
			mbdev->name, irq_status);
		for (i = 0; i < mbdev->recv_count; i++) {
			pin_recv = &(mbdev->pin_recv_table[i]);
			mtk_mbox_dump_recv_pin(mbdev, pin_recv);
		}
	}

	post_mbox_dump_time = cpu_clock(0);

	/*notify all receive pin handler*/
	for (i = 0; i < mbdev->recv_count; i++) {
		pin_recv = &(mbdev->pin_recv_table[i]);
		if (pin_recv->mbox != mbox)
			continue;
		/*recv irq trigger*/
		if (((0x1 << pin_recv->pin_index) & irq_status) > 0x0) {
			/*notify task*/
			notify_cb = smp_load_acquire(&mbdev->ipi_cb);
			if (notify_cb) {
				notify_cb(pin_recv, READ_ONCE(mbdev->ipi_priv));
				pin_recv->recv_record.notify_count++;
			}
		}
	}
	end_time = cpu_clock(0);
	if (end_time - start_time > timeout_time) {
		pr_notice("[MBOX Error]dev=%s mbox=%u, start=%llu, pre_cb_time=%llu, cb_pre_time=%llu\n",
		mbdev->name, mbox, start_time, pre_cb_time, pin_recv->recv_record.pre_timestamp);
		pr_notice("[MBOX Error]cb_post_time=%llu, post_cb_time=%llu, post_mbox_op_time=%llu,post_mbox_dump_time =%llu,end=%llu\n",
		pin_recv->recv_record.post_timestamp, post_cb_time, post_mbox_op_time, post_mbox_dump_time, end_time);
		pr_notice("[MBOX Error]diff=%llu, count=%u\n", end_time - start_time, execute_count);

		/* debug: end_time - post_mbox_dump_time(ipi_cb) */
		for (i = 0; i < mbdev->recv_count; i++) {
			pin_recv = &(mbdev->pin_recv_table[i]);
			if (pin_recv->mbox != mbox)
				continue;
			if (((0x1 << pin_recv->pin_index) & irq_status) > 0x0) {
				timeout_cb = smp_load_acquire(&mbdev->ipi_timeout_cb);
				if (timeout_cb)
					timeout_cb(pin_recv, READ_ONCE(mbdev->ipi_priv));

				pr_notice("[MBOX Error] ipi_id=%d, noitfy_count=%d\n",
					pin_recv->chan_id, pin_recv->recv_record.notify_count);
			}
		}
	}
	return IRQ_HANDLED;
}

/*
 *  mtk_smem_init, initial share memory
 *
 */
int mtk_smem_init(struct platform_device *pdev, struct mtk_mbox_device *mbdev,
		unsigned int mbox, void __iomem *base,
		void __iomem *set_irq_reg, void __iomem *clr_irq_reg,
		void __iomem *send_status_reg, void __iomem *recv_status_reg)
{
	struct mtk_mbox_info *minfo;
	char name[32];
	int ret;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (mbdev == &mcupm_mboxdev)
		return -EBUSY;
#endif
	minfo = &(mbdev->info_table[mbox]);

	minfo->base = base;
	minfo->set_irq_reg = set_irq_reg;
	minfo->clr_irq_reg = clr_irq_reg;
	minfo->send_status_reg = send_status_reg;
	minfo->recv_status_reg = recv_status_reg;
	minfo->enable = true;
	minfo->id = mbox;
	minfo->mbdev = mbdev;
	minfo->is64d = 0;
	spin_lock_init(&minfo->mbox_lock);

	snprintf(name, sizeof(name), "mbox%d", mbox);
	minfo->irq_num = platform_get_irq_byname(pdev, name);
	if (minfo->irq_num < 0) {
		pr_err("MBOX %d can't find IRQ\n", mbox);
		goto smem_fail;
	}

	ret = request_irq(minfo->irq_num, mtk_mbox_isr,	IRQF_TRIGGER_NONE,
		mbdev->name, (void *) minfo);
	if (ret) {
		pr_err("MBOX %d request irq Failed\n", mbox);
		goto smem_fail;
	}

	return MBOX_DONE;

smem_fail:
	return MBOX_CONFIG_ERR;
}
EXPORT_SYMBOL_GPL(mtk_smem_init);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
/* Private builtin cross-object interface; never exported as a module API. */
struct mtk_mcupm_smem_stage {
	struct device *dev;
	struct mtk_mbox_device *mbdev;
	unsigned int bank;
	int irq;
	struct mutex lock;
	bool resident;
	bool enable_called;
};

static int mcupm_stage_geometry(struct mtk_mbox_device *mbdev)
{
	static const unsigned int send_words[5] = { 4, 4, 9, 3, 3 };
	static const unsigned int recv_words[5] = { 1, 4, 1, 1, 1 };
	unsigned int i;

	if (mbdev != &mcupm_mboxdev ||
	    mbdev->count != 5 || mbdev->send_count != 5 || mbdev->recv_count != 5 ||
	    !mbdev->info_table || !mbdev->pin_send_table || !mbdev->pin_recv_table ||
	    mbdev->pre_cb || mbdev->post_cb || mbdev->prdata ||
	    mbdev->memcpy_to_tiny || mbdev->memcpy_from_tiny)
		return -EINVAL;
	for (i = 0; i < 5; i++) {
		struct mtk_mbox_info *info = &mbdev->info_table[i];
		struct mtk_mbox_pin_send *s = &mbdev->pin_send_table[i];
		struct mtk_mbox_pin_recv *r = &mbdev->pin_recv_table[i];

		if (info->id != i || info->slot != 40 || info->opt != MBOX_OPT_SMEM ||
		    info->is64d || s->mbox != i || r->mbox != i ||
		    s->chan_id != i || r->chan_id != i ||
		    s->pin_index != i || r->pin_index != i ||
		    s->offset != 0 || r->offset != 20 ||
		    s->msg_size != send_words[i] || r->msg_size != recv_words[i] ||
		    s->send_opt != 1 || r->recv_opt != (i == 0 || i == 2) ||
		    r->cb_ctx_opt != MBOX_CB_IN_ISR ||
		    r->buf_full_opt != MBOX_BUF_FULL_ASSERT)
			return -EINVAL;
	}
	return 0;
}

static void mcupm_stage_clear(void *data)
{
	struct mtk_mcupm_smem_stage *stage = data;
	struct mtk_mbox_info *info = &stage->mbdev->info_table[stage->bank];

	/* Runs after the never-enabled IRQ has been freed/synchronized. */
	info->enable = false;
	info->mbdev = NULL;
	info->base = NULL;
	info->set_irq_reg = NULL;
	info->clr_irq_reg = NULL;
	info->send_status_reg = NULL;
	info->recv_status_reg = NULL;
	info->irq_num = -1;
}

static void mcupm_stage_release_guard(void *data)
{
	struct mtk_mcupm_smem_stage *stage = data;

	/* Added after IRQ devres: refusal occurs BEFORE free_irq or mappings.
	 * Successful channel publication has no qualified unregister/drain.
	 */
	if (READ_ONCE(stage->resident) || READ_ONCE(stage->mbdev->ipi_cb) ||
	    READ_ONCE(stage->mbdev->ipi_timeout_cb) || READ_ONCE(stage->mbdev->ipi_priv))
		panic("MCUPM: refusing release of a resident channel IRQ");
}

struct mtk_mcupm_smem_stage *mtk_mcupm_smem_stage_acquire(
		struct platform_device *pdev, struct mtk_mbox_device *mbdev,
		unsigned int bank, void __iomem *base, void __iomem *set,
		void __iomem *clr, void __iomem *send, void __iomem *recv)
{
	struct mtk_mcupm_smem_stage *stage;
	struct mtk_mbox_info *info;
	struct device *dev;
	void *group;
	char name[16];
	int irq, ret;

	if (!pdev || bank >= 5 || !pdev->dev.of_node ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(pdev->dev.of_node, "mediatek,mcupm") ||
	    of_node_check_flag(pdev->dev.of_node, OF_DYNAMIC) ||
	    !of_device_is_available(pdev->dev.of_node) ||
	    !of_property_read_bool(pdev->dev.of_node, "lenovo,static-mcupm-first-test") ||
	    IS_ERR_OR_NULL(base) || IS_ERR_OR_NULL(set) || IS_ERR_OR_NULL(clr) ||
	    IS_ERR_OR_NULL(send) || IS_ERR_OR_NULL(recv))
		return ERR_PTR(-EINVAL);
	ret = mcupm_stage_geometry(mbdev);
	if (ret)
		return ERR_PTR(ret);
	info = &mbdev->info_table[bank];
	if (info->mbdev || info->init_base_reg || READ_ONCE(mbdev->ipi_cb) ||
	    READ_ONCE(mbdev->ipi_timeout_cb) || READ_ONCE(mbdev->ipi_priv))
		return ERR_PTR(-EBUSY);
	dev = &pdev->dev;
	snprintf(name, sizeof(name), "mbox%u", bank);
	irq = platform_get_irq_byname(pdev, name);
	if (irq < 0)
		return ERR_PTR(irq);
	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group)
		return ERR_PTR(-ENOMEM);
	stage = devm_kzalloc(dev, sizeof(*stage), GFP_KERNEL);
	if (!stage) {
		ret = -ENOMEM;
		goto fail;
	}
	stage->dev = dev;
	stage->mbdev = mbdev;
	stage->bank = bank;
	stage->irq = irq;
	mutex_init(&stage->lock);
	info->base = base;
	info->set_irq_reg = set;
	info->clr_irq_reg = clr;
	info->send_status_reg = send;
	info->recv_status_reg = recv;
	info->mbdev = mbdev;
	info->irq_num = irq;
	info->enable = true;
	spin_lock_init(&info->mbox_lock);
	ret = devm_add_action_or_reset(dev, mcupm_stage_clear, stage);
	if (ret)
		goto fail;
	ret = devm_request_irq(dev, irq, mtk_mbox_isr,
			IRQF_TRIGGER_NONE | IRQF_NO_AUTOEN, mbdev->name, info);
	if (ret)
		goto fail;
	ret = devm_add_action_or_reset(dev, mcupm_stage_release_guard, stage);
	if (ret)
		goto fail;
	devres_remove_group(dev, group);
	return stage;
fail:
	devres_release_group(dev, group);
	return ERR_PTR(ret);
}

int mtk_mcupm_smem_stage_snapshot_locked(struct mtk_mcupm_smem_stage *stage,
		struct mtk_ipi_device *ipi, unsigned int bank, void __iomem *base,
		void __iomem **shared, bool resident)
{
	struct mtk_mbox_info *info;
	int ret;

	if (IS_ERR_OR_NULL(stage) || !ipi || bank >= 5 || !shared)
		return -EINVAL;
	lockdep_assert_held(&ipi->mutex_ipi_reg);
	if (!mutex_trylock(&stage->lock))
		return -EBUSY;
	ret = mcupm_stage_geometry(stage->mbdev);
	if (ret)
		goto out;
	info = &stage->mbdev->info_table[bank];
	if (stage->mbdev != ipi->mbdev || stage->bank != bank ||
	    stage->resident != resident || stage->enable_called != resident ||
	    !info->enable || info->irq_num != stage->irq ||
	    info->mbdev != stage->mbdev || info->base != base || !base ||
	    info->set_irq_reg != shared[0] || info->clr_irq_reg != shared[1] ||
	    info->send_status_reg != shared[2] || info->recv_status_reg != shared[3])
		ret = -ENODEV;
	/* Pending firmware IRQ bits belong to the permanent ISR; never ACK or
	 * clear them for system sleep. This retained owner powers nothing off. */
out:
	mutex_unlock(&stage->lock);
	return ret;
}

int mtk_mcupm_smem_stage_enable_locked(struct mtk_mcupm_smem_stage *stage,
		struct mtk_ipi_device *ipidev, unsigned int channel)
{
	struct mtk_mbox_info *info;
	int ret = 0;

	if (IS_ERR_OR_NULL(stage) || !ipidev || channel >= 5 ||
	    stage->bank != channel || stage->mbdev != ipidev->mbdev)
		return -EINVAL;
	lockdep_assert_held(&ipidev->mutex_ipi_reg);
	mutex_lock(&stage->lock);
	if (stage->resident || stage->enable_called ||
	    (ipidev->mcupm_resident_channels & BIT(channel))) {
		ret = -EBUSY;
		goto out;
	}
	ret = mcupm_stage_geometry(stage->mbdev);
	if (ret)
		goto out;
	info = &stage->mbdev->info_table[channel];
	if (info->mbdev != stage->mbdev || info->irq_num != stage->irq ||
	    !info->enable || IS_ERR_OR_NULL(info->base) ||
	    IS_ERR_OR_NULL(info->set_irq_reg) || IS_ERR_OR_NULL(info->clr_irq_reg) ||
	    IS_ERR_OR_NULL(info->send_status_reg) || IS_ERR_OR_NULL(info->recv_status_reg)) {
		ret = -EINVAL;
		goto out;
	}
	/* No fallible work after permanent registration latch. Real enable_irq
	 * has a void API. Its return is not firmware readiness or an IRQ test.
	 */
	ipidev->mcupm_resident_channels |= BIT(channel);
	WRITE_ONCE(stage->resident, true);
	/* Publish real registered host-side buffers before an immediate IRQ. */
	smp_wmb();
	enable_irq(stage->irq);
	stage->enable_called = true;
out:
	mutex_unlock(&stage->lock);
	return ret;
}
#endif

/*
 * mtk_mbox_probe , porbe and initial mbox
 *
 */
static void mtk_mbox_managed_disable(void *data)
{
	struct mtk_mbox_info *minfo = data;

	/* Registered before IRQ devres: IRQ is freed/synchronized first,
	 * while the earlier register mappings are still live.
	 */
	minfo->enable = false;
	minfo->mbdev = NULL;
}

static int mtk_mbox_probe_internal(struct platform_device *pdev,
		struct mtk_mbox_device *mbdev, unsigned int mbox, bool managed,
		struct device *resource_owner)
{
	struct mtk_mbox_info *minfo;
	char name[32];
	int ret = MBOX_CONFIG_ERR;
	struct device *dev;
	struct resource *res;
	unsigned int m_attri = 0xFFFFFFFF;
	unsigned long mbox_flag = IRQF_NO_SUSPEND | IRQF_TRIGGER_NONE;
	if (!pdev || !mbdev || !mbdev->info_table || mbox >= mbdev->count)
		return -EINVAL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (mbdev == &mcupm_mboxdev)
		return -EBUSY;
#endif
	/* Resource/IRQ/firmware lookups still use the real platform device.
	 * A retained owner may hold devres independently of failed binding.
	 */
	dev = resource_owner ? resource_owner : &pdev->dev;
	minfo = &mbdev->info_table[mbox];
	/* SSPM's static table already sets enable=1 before any probe. mbdev
	 * is its initially NULL runtime owner, not that configuration flag.
	 * The managed API is called under SSPM's single-probe claim.
	 */
	if (managed && minfo->mbdev)
		return -EBUSY;

	if (pdev) {
		snprintf(name, sizeof(name), "mbox%d_base", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		if (!res)
			return -EINVAL;
		minfo->base = devm_ioremap_resource(dev, res);

		if (IS_ERR(minfo->base))
			return PTR_ERR(minfo->base);

		minfo->slot = (unsigned int)resource_size(res)/MBOX_SLOT_SIZE;

		/* TB132FU SSPM has no mboxN_init resources, as in K52. A present
		 * resource that fails mapping is still an error.
		 */
		snprintf(name, sizeof(name), "mbox%d_init", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->init_base_reg = NULL;
		if (res) {
			minfo->init_base_reg = devm_ioremap_resource(dev, res);
			if (IS_ERR(minfo->init_base_reg))
				return PTR_ERR(minfo->init_base_reg);
		}
		/*set irq reg*/
		snprintf(name, sizeof(name), "mbox%d_set", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		if (!res)
			return -EINVAL;
		minfo->set_irq_reg = devm_ioremap_resource(dev, res);
		if (IS_ERR((void const *) minfo->set_irq_reg)) {
			ret = PTR_ERR(minfo->set_irq_reg);
			pr_err("MBOX %d can't find set reg\n", mbox);
			goto mtk_mbox_probe_fail;
		}
		/*clear reg*/
		snprintf(name, sizeof(name), "mbox%d_clr", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		if (!res)
			return -EINVAL;
		minfo->clr_irq_reg = devm_ioremap_resource(dev, res);
		if (IS_ERR((void const *) minfo->clr_irq_reg)) {
			ret = PTR_ERR(minfo->clr_irq_reg);
			pr_err("MBOX %d can't find clr reg\n", mbox);
			goto mtk_mbox_probe_fail;
		}
		/*send status reg*/
		snprintf(name, sizeof(name), "mbox%d_send", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->send_status_reg = res ? devm_ioremap_resource(dev, res) : NULL;
		if (IS_ERR((void const *) minfo->send_status_reg)) {
			if (managed)
				return PTR_ERR(minfo->send_status_reg);
			pr_notice("MBOX %d can't find send status reg\n", mbox);
			minfo->send_status_reg = NULL;
		}
		/*recv status reg*/
		snprintf(name, sizeof(name), "mbox%d_recv", mbox);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->recv_status_reg = res ? devm_ioremap_resource(dev, res) : NULL;
		if (IS_ERR((void const *) minfo->recv_status_reg)) {
			if (managed)
				return PTR_ERR(minfo->recv_status_reg);
			pr_notice("MBOX %d can't find recv status reg\n", mbox);
			minfo->recv_status_reg = NULL;
		}

		snprintf(name, sizeof(name), "mbox%d", mbox);
		minfo->irq_num = platform_get_irq_byname(pdev, name);
		if (minfo->irq_num < 0) {
			ret = minfo->irq_num;
			pr_err("MBOX %d can't find IRQ\n", mbox);
			goto mtk_mbox_probe_fail;
		}

		ret = of_property_read_u32_index(pdev->dev.of_node,
				"mbox-attr",
				mbox,
				&m_attri);
		if (ret == 0) {
			mbox_flag = (unsigned long)m_attri;
			pr_notice("MBOX %d mbox-attri: 0x%lx\n", mbox, mbox_flag);
		}

		if (managed) {
			ret = devm_add_action_or_reset(dev, mtk_mbox_managed_disable, minfo);
			if (ret)
				return ret;
		}
		minfo->enable = true;
		minfo->id = mbox;
		minfo->mbdev = mbdev;
		spin_lock_init(&minfo->mbox_lock);

		/* SSPM's managed variant releases/synchronizes this IRQ before
		 * its earlier devm register mappings on initial-probe failure.
		 * Other existing clients retain their manual IRQ ownership.
		 */
		if (managed)
			ret = devm_request_irq(dev, minfo->irq_num, mtk_mbox_isr,
				mbox_flag, mbdev->name, minfo);
		else
			ret = request_irq(minfo->irq_num, mtk_mbox_isr,
				mbox_flag, mbdev->name, minfo);
		if (ret) {
			pr_err("MBOX %d request irq Failed\n", mbox);
			goto mtk_mbox_probe_fail;
		}
	}

	return MBOX_DONE;

mtk_mbox_probe_fail:
	return managed ? ret : MBOX_CONFIG_ERR;
}

int mtk_mbox_probe(struct platform_device *pdev, struct mtk_mbox_device *mbdev,
		unsigned int mbox)
{
	return mtk_mbox_probe_internal(pdev, mbdev, mbox, false, NULL);
}

int mtk_mbox_probe_managed(struct platform_device *pdev,
		struct mtk_mbox_device *mbdev, unsigned int mbox)
{
	return mtk_mbox_probe_internal(pdev, mbdev, mbox, true, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mbox_probe_managed);

int mtk_mbox_probe_managed_owner(struct platform_device *pdev,
		struct mtk_mbox_device *mbdev, unsigned int mbox,
		struct device *resource_owner)
{
	if (!resource_owner)
		return -EINVAL;
	return mtk_mbox_probe_internal(pdev, mbdev, mbox, true, resource_owner);
}

EXPORT_SYMBOL_GPL(mtk_mbox_probe);

void mtk_mbox_clr_index_record(struct mtk_mbox_device *mbdev, unsigned int mbox)
{
	struct mtk_mbox_info *minfo;

	if (!mbdev)
		return;
	if (mbox >= mbdev->count)
		return;

	minfo = &(mbdev->info_table[mbox]);
	minfo->record.irq_record = 0;
}
EXPORT_SYMBOL_GPL(mtk_mbox_clr_index_record);

unsigned int mtk_mbox_get_index_record(struct mtk_mbox_device *mbdev, unsigned int mbox)
{
	struct mtk_mbox_info *minfo;

	if (!mbdev)
		return 0;
	if (mbox >= mbdev->count)
		return 0;

	minfo = &(mbdev->info_table[mbox]);
	return minfo->record.irq_record;
}
EXPORT_SYMBOL_GPL(mtk_mbox_get_index_record);

/*
 *mbox print receive pin function
 */
void mtk_mbox_print_recv(struct mtk_mbox_device *mbdev,
	struct mtk_mbox_pin_recv *pin_recv)
{
	pr_notice("[MBOX]dev=%s recv mbox=%u off=%u cv_opt=%u ctx_opt=%u mg_sz=%u p_idx=%u id=%u\n"
		, mbdev->name
		, pin_recv->mbox
		, pin_recv->offset
		, pin_recv->recv_opt
		, pin_recv->cb_ctx_opt
		, pin_recv->msg_size
		, pin_recv->pin_index
		, pin_recv->chan_id);

	pr_notice("[MBOX]dev=%s recv id=%u poll=%u cv_irq=%u noti=%u cb=%u pre=%lld po=%lld\n"
		, mbdev->name
		, pin_recv->chan_id
		, pin_recv->recv_record.poll_count
		, pin_recv->recv_record.recv_irq_count
		, pin_recv->recv_record.notify_count
		, pin_recv->recv_record.cb_count
		, pin_recv->recv_record.pre_timestamp
		, pin_recv->recv_record.post_timestamp);
}
EXPORT_SYMBOL_GPL(mtk_mbox_print_recv);

/*
 *mbox print send pin function
 */
void mtk_mbox_print_send(struct mtk_mbox_device *mbdev,
	struct mtk_mbox_pin_send *pin_send)
{
	pr_notice("[MBOX]dev=%s send mbox=%u off=%u s_opt=%u mg_sz=%u p_idx=%u id=%u\n"
		, mbdev->name
		, pin_send->mbox
		, pin_send->offset
		, pin_send->send_opt
		, pin_send->msg_size
		, pin_send->pin_index
		, pin_send->chan_id);
}
EXPORT_SYMBOL_GPL(mtk_mbox_print_send);

/*
 *mbox print mbox function
 */
void mtk_mbox_print_minfo(struct mtk_mbox_device *mbdev,
	struct mtk_mbox_info *minfo)
{
	pr_notice("[MBOX]dev=%s mbox id=%u slot=%u opt=%u base=%p set_reg=%p clr_reg=%p init_reg=%p s_sta=%p cv_sta=%p\n"
		, mbdev->name
		, minfo->id
		, minfo->slot
		, minfo->opt
		, minfo->base
		, minfo->set_irq_reg
		, minfo->clr_irq_reg
		, minfo->init_base_reg
		, minfo->send_status_reg
		, minfo->recv_status_reg);

	pr_notice("[MBOX]dev=%s write=%u busy=%u tri_irq=%u\n"
		, mbdev->name
		, minfo->record.write_count
		, minfo->record.busy_count
		, minfo->record.trig_irq_count);
}
EXPORT_SYMBOL_GPL(mtk_mbox_print_minfo);

/*
 *mbox information dump
 */
void mtk_mbox_dump_all(struct mtk_mbox_device *mbdev)
{
	struct mtk_mbox_pin_recv *pin_recv;
	struct mtk_mbox_pin_send *pin_send;
	struct mtk_mbox_info *minfo;
	int i;

	if (!mbdev)
		return;

	pr_notice("[MBOX]dev=%s recv count=%u send count=%u\n",
		mbdev->name, mbdev->recv_count, mbdev->send_count);

	for (i = 0; i < mbdev->recv_count; i++) {
		pin_recv = &(mbdev->pin_recv_table[i]);
		mtk_mbox_print_recv(mbdev, pin_recv);
	}

	for (i = 0; i < mbdev->send_count; i++) {
		pin_send = &(mbdev->pin_send_table[i]);
		mtk_mbox_print_send(mbdev, pin_send);
	}

	for (i = 0; i < mbdev->count; i++) {
		minfo = &(mbdev->info_table[i]);
		mtk_mbox_print_minfo(mbdev, minfo);
	}
}
EXPORT_SYMBOL_GPL(mtk_mbox_dump_all);

/*
 *mbox single receive pin information dump
 */
void mtk_mbox_dump_recv(struct mtk_mbox_device *mbdev, unsigned int pin)
{
	struct mtk_mbox_pin_recv *pin_recv;

	if (mbdev) {
		if (pin < mbdev->recv_count) {
			pin_recv = &(mbdev->pin_recv_table[pin]);
			mtk_mbox_print_recv(mbdev, pin_recv);
		}
	}
}
EXPORT_SYMBOL_GPL(mtk_mbox_dump_recv);

/*
 *mbox single receive pin information dump
 */
void mtk_mbox_dump_recv_pin(struct mtk_mbox_device *mbdev,
	struct mtk_mbox_pin_recv *pin_recv)
{
	unsigned int irq_reg;

	if (mbdev && pin_recv) {
		irq_reg = mtk_mbox_read_recv_irq(mbdev, pin_recv->mbox);
		pr_err("[MBOX]dev=%s mbox=%u recv irq status=%x\n",
			mbdev->name, pin_recv->mbox, irq_reg);
		mtk_mbox_print_recv(mbdev, pin_recv);
	}
}
EXPORT_SYMBOL_GPL(mtk_mbox_dump_recv_pin);

/*
 *mbox single send pin information dump
 */
void mtk_mbox_dump_send(struct mtk_mbox_device *mbdev, unsigned int pin)
{
	struct mtk_mbox_pin_send *pin_send;

	if (mbdev) {
		if (pin < mbdev->send_count) {
			pin_send = &(mbdev->pin_send_table[pin]);
			mtk_mbox_print_send(mbdev, pin_send);
		}
	}
}
EXPORT_SYMBOL_GPL(mtk_mbox_dump_send);

/*
 *mbox single mbox information dump
 */
void mtk_mbox_dump(struct mtk_mbox_device *mbdev, unsigned int mbox)
{
	struct mtk_mbox_info *minfo;

	if (mbdev) {
		if (mbox < mbdev->count) {
			minfo = &(mbdev->info_table[mbox]);
			mtk_mbox_print_minfo(mbdev, minfo);
		}
	}
}
EXPORT_SYMBOL_GPL(mtk_mbox_dump);

/*
 *mbox log enable function
 */
int mtk_mbox_log_enable(struct mtk_mbox_device *mbdev, bool enable)
{
	if (!mbdev)
		return MBOX_PLT_ERR;

	mbdev->log_enable = enable;
	return MBOX_DONE;
}
EXPORT_SYMBOL_GPL(mtk_mbox_log_enable);

/*
 *mbox reset record
 */
void mtk_mbox_reset_record(struct mtk_mbox_device *mbdev)
{
	struct mtk_mbox_pin_recv *pin_recv;
	struct mtk_mbox_info *minfo;
	int i;

	if (!mbdev)
		return;

	for (i = 0; i < mbdev->recv_count; i++) {
		pin_recv = &(mbdev->pin_recv_table[i]);
		pin_recv->recv_record.poll_count = 0;
		pin_recv->recv_record.recv_irq_count = 0;
		pin_recv->recv_record.notify_count = 0;
		pin_recv->recv_record.cb_count = 0;
		pin_recv->recv_record.pre_timestamp = 0;
		pin_recv->recv_record.post_timestamp = 0;
	}

	for (i = 0; i < mbdev->count; i++) {
		minfo = &(mbdev->info_table[i]);
		minfo->record.write_count = 0;
		minfo->record.busy_count = 0;
		minfo->record.trig_irq_count = 0;
	}

}
EXPORT_SYMBOL_GPL(mtk_mbox_reset_record);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MediaTek Tinysys Mbox driver");
