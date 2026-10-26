// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/slab.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/iommu.h>
#include <linux/pm_wakeup.h>
#include <linux/delay.h>
#include <linux/suspend.h>

#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_vdec_native.h"
#include "mtk_vcodec_dec_buffer.h"
#include "tb132fu_vdec_native.h"
#include "tb132fu_vdec_driver.h"
#include "tb132fu_vdec_io.h"
#include "tb132fu_vdec_gce_transport.h"
#include "tb132fu_vdec_gce_semantic.h"

/* Shared encoder/decoder composite declares the two debug parameters once
 * in the retained encoder driver. Only this decoder-specific parameter is new.
 */
module_param(mtk_vcodec_perf, bool, 0644);

static int mtk_vdec_retire_cpu_backing(struct mtk_vcodec_ctx *ctx)
{
	struct tb132fu_vdec_buffer_owner *owner;
	unsigned int count = 0;
	int ret;

	mutex_lock(&ctx->native_pm_lock);
	/* The real backend must retire the firmware epoch, DMA and completions
	 * before clearing native_fw_used. A DEINIT ACK alone is insufficient.
	 */
	ret = ctx->native_fw_used || ctx->native_ipi_readers ||
		ctx->native_fw_buffers || atomic_read(&ctx->native_packet_refs) ? -EBUSY : 0;
	mutex_unlock(&ctx->native_pm_lock);
	if (ret)
		return ret;
	/* Whole FW completion + inst_retire/IO unbind already succeeded. These
	 * are CPU inverses while IO and backend still exist, BEFORE owner counts. */
	/* QUERY-only/virgin file has no DEINIT_ACK to set the all-reader seal.
	 * No handle/FW-use/reader/HW ownership may exist; CPU seal proves no idle. */
	ret=tb132fu_vdec_ctx_seal_nohandle_close(ctx);
	if(ret)return ret;
	ret=tb132fu_vdec_driver_closed_retired(ctx);
	if(ret)return ret;
	ret=tb132fu_vdec_gce_forget_context(ctx);
	if(ret)return ret;
	ret=tb132fu_vdec_io_reap_closed(ctx);
	if(ret)return ret;
	ret=tb132fu_vdec_gce_semantic_close_after_retire(ctx);
	if(ret)return ret;
	while ((owner = tb132fu_vdec_buffer_first(ctx))) {
		if (++count > 2 * VB2_MAX_FRAME) {
			tb132fu_vdec_buffer_put(owner);
			ret = -EOVERFLOW;
			return ret;
		}
		if (owner->state == TB_VDEC_BUFFER_READY)
			ret = tb132fu_vdec_buffer_cancel_before_submit(owner);
		else
			ret = tb132fu_vdec_buffer_retire_after_epoch_end(owner,
				owner->generation, ctx->native_context_generation);
		tb132fu_vdec_buffer_put(owner);
		if (ret)
			return ret;
	}
	ret = tb132fu_vdec_buffers_empty(ctx);
	if (!ret)
		ret = tb132fu_vdec_ctx_retire_cpu(ctx);
	if (ret)
		return ret;
	return 0;
}

/* Both callers have completed checked firmware/native/FD/GCE and CPU-backing
 * retirement. Only VB2 storage remains owned here; no hardware proof is derived
 * from the legacy state below. Return consumed/off-ready buffers as well as
 * ready-list entries before the generic core releases their storage.
 */
static void mtk_vdec_return_retired_queues(struct mtk_vcodec_ctx *ctx)
{
 struct vb2_queue *q;
 struct vb2_buffer *vb;
 unsigned int i, plane, type;

 lockdep_assert_held(&ctx->native_ioctl_lock);
 /* The private flush sentinel is not a real VB2 slot. Unlink without a
  * completion here; the actual queue slots below are each returned once. */
 while (v4l2_m2m_src_buf_remove(ctx->m2m_ctx)) { }
 while (v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)) { }
 for (type = 0; type < 2; type++) {
  q = v4l2_m2m_get_vq(ctx->m2m_ctx, type ?
   V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
  for (i = 0; i < q->max_num_buffers; i++) {
   vb = vb2_get_buffer(q, i);
   if (!vb || vb->state != VB2_BUF_STATE_ACTIVE) continue;
   if (!V4L2_TYPE_IS_OUTPUT(q->type))
    for (plane = 0; plane < vb->num_planes; plane++)
     vb2_set_plane_payload(vb, plane, 0);
   vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
  }
 }
 ctx->dec_flush_buf->lastframe = NON_EOS;
 /* The old stop_streaming callbacks run during ctx_release. Firmware was
  * already deinitialized; FREE prevents a second, invalid DecodeFinal. */
 WRITE_ONCE(ctx->state, MTK_STATE_FREE);
}

static int fops_vcodec_open(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = NULL;
	struct mtk_video_dec_buf *mtk_buf = NULL;
	int ret = 0, inverse;
	int i = 0;
	struct vb2_queue *src_vq;
	bool controls = false;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	mtk_buf = kzalloc(sizeof(*mtk_buf), GFP_KERNEL);
	if (!mtk_buf) {
		kfree(ctx);
		return -ENOMEM;
	}

	mutex_init(&ctx->native_ioctl_lock);
	mutex_lock(&ctx->native_ioctl_lock);
	mutex_lock(&dev->dev_mutex);
	ctx->dec_flush_buf = mtk_buf;
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);
	mutex_init(&ctx->hw_status);
	ret = tb132fu_vdec_ctx_init(ctx, file, dev);
	if (ret)
		goto err_native_init;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh);
	INIT_LIST_HEAD(&ctx->list);
	ctx->dev = dev;
	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		init_waitqueue_head(&ctx->queue[i]);
	ctx->type = MTK_INST_DECODER;
	ret = mtk_vcodec_dec_ctrls_setup(ctx);
	controls = true; /* Setup initialized the handler even on partial failure. */
	if (ret) {
		mtk_v4l2_err("Failed to setup mt vcodec controls");
		goto err_ctrls_setup;
	}
	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev_dec, ctx,
		&mtk_vcodec_dec_queue_init);
	if (IS_ERR((__force void *)ctx->m2m_ctx)) {
		ret = PTR_ERR((__force void *)ctx->m2m_ctx);
		mtk_v4l2_err("Failed to v4l2_m2m_ctx_init() (%d)",
					 ret);
		goto err_m2m_ctx_init;
	}
	src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	ctx->dec_flush_buf->vb.vb2_buf.vb2_queue = src_vq;
	ret = tb132fu_vdec_ctx_bind_daemon(ctx);
	if (ret)
		goto err_load_fw;
	ret = mtk_vcodec_dec_set_default_params(ctx);
	if (ret)
		goto err_load_fw;

	if (v4l2_fh_is_singular(&ctx->fh)) {
		/*
		 * vcu_load_firmware checks if it was loaded already and
		 * does nothing in that case
		 */
		ret = vcu_load_firmware(dev->vcu_plat_dev);
		if (ret < 0) {
			/*
			 * Return 0 if downloading firmware successfully,
			 * otherwise it is failed
			 */
			mtk_v4l2_err("vcu_load_firmware failed!");
			goto err_load_fw;
		}

		if (vcu_compare_version(dev->vcu_plat_dev,
			MTK_VCU_FW_VERSION) != 0) {
			mtk_v4l2_err("Invalid vcu firmware, should be %s!",
						 MTK_VCU_FW_VERSION);
			ret = -EPERM;
			goto err_load_fw;
		}

		dev->dec_capability =
			vcu_get_vdec_hw_capa(dev->vcu_plat_dev);
		mtk_v4l2_debug(0, "decoder capability %x", dev->dec_capability);
	}

	dev->dec_cnt++;

	mutex_unlock(&dev->dev_mutex);
	mutex_unlock(&ctx->native_ioctl_lock);
	mtk_v4l2_debug(0, "%s decoder [%d]", dev_name(&dev->plat_dev->dev),
				   ctx->id);
	return ret;

	/* Deinit when failure occurred */
err_load_fw:
err_m2m_ctx_init:
err_ctrls_setup:
	/* An incomplete query/reader/owned resource keeps every backing object.
	 * No failed open may turn uncertain native retirement into a free.
	 */
	mutex_lock(&ctx->native_pm_lock);
	ctx->native_closing = true;
	mutex_unlock(&ctx->native_pm_lock);
	tb132fu_vdec_buffers_stop(ctx);
	inverse = mtk_vdec_retire_cpu_backing(ctx);
	if (inverse) {
		ctx->state = MTK_STATE_ABORT;
		dev_err(&dev->plat_dev->dev,
			"VDEC open error %d; retirement %d, context %d retained\n",
			ret, inverse, ctx->id);
		file->private_data = NULL;
		mutex_unlock(&dev->dev_mutex);
		mutex_unlock(&ctx->native_ioctl_lock);
		return ret;
	}
	if (!IS_ERR_OR_NULL(ctx->m2m_ctx)) {
		mtk_vdec_return_retired_queues(ctx);
		v4l2_m2m_ctx_release(ctx->m2m_ctx);
	}
	ctx->m2m_ctx = NULL;
	if (controls)
		v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	file->private_data = NULL;
	mutex_unlock(&dev->dev_mutex);
	mutex_unlock(&ctx->native_ioctl_lock);
	tb132fu_vdec_ctx_put(ctx);
	return ret;
err_native_init:
	kfree(mtk_buf);
	mutex_unlock(&dev->dev_mutex);
	mutex_unlock(&ctx->native_ioctl_lock);
	kfree(ctx);
	return ret;
}

static int fops_vcodec_release(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	int ret;

	tb132fu_vdec_driver_completion_stop(ctx); mtk_v4l2_debug(0, "[%d] decoder", ctx->id);
	/* The last file release owns the context's baseline reference. Core
	 * cancellation seals m2m scheduling with TRANS_ABORT; let the admitted
	 * START and its callbacks drain before closing their native authority.
	 * Do not hold dev_mutex across callback/provider-dependent waits.
	 */
	v4l2_m2m_cancel_job(ctx->m2m_ctx);
 /* Core job completion can precede the worker's buffer/owner-put tail.
  * Drain only after cancel has stopped rescheduling and active RPC work. */
 flush_work(&ctx->decode_work);
	mutex_lock(&ctx->native_ioctl_lock);
	mutex_lock(&ctx->native_pm_lock);
	WRITE_ONCE(ctx->native_closing, true);
	mutex_unlock(&ctx->native_pm_lock);
	tb132fu_vdec_buffers_stop(ctx);
	if (ctx->drv_handle) {
		ret = tb132fu_vdec_driver_file_retirement_begin(ctx, file);
		if (ret < 0)
			goto retained;
	}
	ret = mtk_vcodec_dec_release(ctx);
	/* The borrowed last-file token never survives this fops invocation.
	 * Firmware retirement remains mandatory before CPU backing is released. */
	tb132fu_vdec_driver_file_retirement_end(ctx, file);
	if (ret)
		goto retained;
	ret = mtk_vdec_retire_cpu_backing(ctx);
	if (ret)
		goto retained;
	mtk_vdec_return_retired_queues(ctx);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	ctx->m2m_ctx = NULL;

	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);

	file->private_data = NULL;
	mutex_lock(&dev->dev_mutex);
	if (dev->dec_cnt > 0)
		dev->dec_cnt--;
	mutex_unlock(&dev->dev_mutex);
	mutex_unlock(&ctx->native_ioctl_lock);
	tb132fu_vdec_ctx_put(ctx);
	return 0;
retained:
	tb132fu_vdec_driver_file_retirement_end(ctx, file);
	ctx->state = MTK_STATE_ABORT;
	dev_err(&dev->plat_dev->dev,
		"VDEC close error %d: context %d/queues/backing retained\n", ret, ctx->id);
	file->private_data = NULL;
	mutex_unlock(&ctx->native_ioctl_lock);
	return ret;
}

/* Core vdev/q_lock are NULL: this is the one ioctl serialization owner.
 * VB2 queue->lock is this same mutex, so blocking DQBUF's wait callbacks
 * release it for QBUF and reacquire it before returning. File lifetime pins
 * the context throughout native and compat ioctl dispatch.
 */
static long fops_vcodec_ioctl(struct file *file, unsigned int cmd,
 unsigned long arg)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
 long ret;
 /* Event dequeue has its own fh_lock and subscription lifetime. With no
  * vdev lock, blocking DQEVENT must not retain our queue/control mutex. */
 /* Compat/time32 forms have distinct sizes; video_ioctl2 performs their
  * actual translation/validation. All share this event-dequeue number. */
 if (_IOC_TYPE(cmd) == _IOC_TYPE(VIDIOC_DQEVENT) &&
     _IOC_NR(cmd) == _IOC_NR(VIDIOC_DQEVENT))
  return video_ioctl2(file, cmd, arg);
 if (mutex_lock_interruptible(&ctx->native_ioctl_lock)) return -ERESTARTSYS;
 ret = video_ioctl2(file, cmd, arg);
 mutex_unlock(&ctx->native_ioctl_lock);
 return ret;
}
static __poll_t fops_vcodec_poll(struct file *file, poll_table *wait)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
 __poll_t ret;
 mutex_lock(&ctx->native_ioctl_lock);
 ret = v4l2_m2m_fop_poll(file, wait);
 mutex_unlock(&ctx->native_ioctl_lock);
 return ret;
}

static const struct v4l2_file_operations mtk_vcodec_fops = {
	.owner          = THIS_MODULE,
	.open           = fops_vcodec_open,
	.release        = fops_vcodec_release,
	.poll           = fops_vcodec_poll,
	.unlocked_ioctl = fops_vcodec_ioctl,
	.mmap           = v4l2_m2m_fop_mmap,
};

static void tb132fu_vdec_video_release(struct video_device *video)
{
	struct mtk_vcodec_dev *dev = video_get_drvdata(video);

	video_device_release(video);
	tb132fu_vdec_device_put(dev);
}


/**
 * Suspend callbacks after user space processes are frozen
 * Since user space processes are frozen, there is no need and cannot hold same
 * mutex that protects lock owner while checking status.
 * If video codec hardware is still active now, must not to enter suspend.
 **/
static int mtk_vcodec_dec_suspend(struct device *pDev)
{
	int val, i;
	struct mtk_vcodec_dev *dev = dev_get_drvdata(pDev);

	for (i = 0; i < MTK_VDEC_HW_NUM; i++) {
		val = down_trylock(&dev->dec_sem[i]);
		if (val == 1) {
			mtk_v4l2_debug(0, "fail due to videocodec activity");
			return -EBUSY;
		}
		up(&dev->dec_sem[i]);
	}

	mtk_v4l2_debug(1, "done");
	return 0;
}

static int mtk_vcodec_dec_resume(struct device *pDev)
{
	mtk_v4l2_debug(1, "done");
	return 0;
}

static int mtk_vcodec_dec_suspend_notifier(struct notifier_block *nb,
					unsigned long action, void *data)
{
	int wait_cnt = 0;
	int val = 0;
	int i;
	struct mtk_vcodec_dev *dev =
		container_of(nb, struct mtk_vcodec_dev, pm_notifier);

	mtk_v4l2_debug(1, "action = %ld", action);
	switch (action) {
	case PM_SUSPEND_PREPARE:
		dev->is_codec_suspending = 1;
		for (i = 0; i < MTK_VDEC_HW_NUM; i++) {
			val = down_trylock(&dev->dec_sem[i]);
			while (val == 1) {
				usleep_range(10000, 20000);
				wait_cnt++;
				/* Current task is still not finished, don't
				 * care, will check again in real suspend
				 */
				if (wait_cnt > 5) {
					mtk_v4l2_err("waiting fail");
					return NOTIFY_DONE;
				}
				val = down_trylock(&dev->dec_sem[i]);
			}
			up(&dev->dec_sem[i]);
		}
		return NOTIFY_OK;
	case PM_POST_SUSPEND:
		dev->is_codec_suspending = 0;
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}

	return NOTIFY_DONE;
}

/* Match the fitted canonical pseudo clients. Their DMA/IOMMU/provider state
 * is checked by native_create, rather than inferred from node availability.
 * Only passive references/clock handles are acquired before publication.
 */
static int tb132fu_vdec_resources_init(struct mtk_vcodec_dev *dev)
{
	static const char * const paths[] = {
		"/pseudo_m4u-larb4", "/pseudo_m4u-larb5",
	};
	struct platform_device *pseudo[2] = { };
	struct tb132fu_vdec_native *native;
	struct device_node *node;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(paths); i++) {
		node = of_find_node_by_path(paths[i]);
		if (!node) { ret = -ENODEV; goto out; }
		if (!of_device_is_available(node) ||
		    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port")) {
			of_node_put(node);
			ret = -EINVAL;
			goto out;
		}
		pseudo[i] = of_find_device_by_node(node);
		of_node_put(node);
		if (!pseudo[i]) { ret = -EPROBE_DEFER; goto out; }
	}
	native = tb132fu_vdec_native_create(&dev->pm,
		&dev->vcu_plat_dev->dev, &pseudo[0]->dev, &pseudo[1]->dev,
		&tb132fu_vdec_driver_ops);
	if (IS_ERR(native)) ret = PTR_ERR(native);
	else dev->native_decoder_resources = native;
out:
	for (i = 0; i < ARRAY_SIZE(pseudo); i++)
		if (pseudo[i]) put_device(&pseudo[i]->dev);
	return ret;
}

static void tb132fu_vdec_resources_release(struct mtk_vcodec_dev *dev)
{
	int ret;

	if (!dev->native_decoder_resources) return;
	ret = tb132fu_vdec_native_destroy(dev->native_decoder_resources);
	/* Neither remove nor failed probe can permit subsequent devres teardown
	 * through unknown retained provider/PM ownership.
	 */
	if (ret) panic("TB132FU DEC resource teardown refused: %d", ret);
	dev->native_decoder_resources = NULL;
}

static int mtk_vcodec_dec_probe(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev;
	struct video_device *vfd_dec;
	struct resource *res;
	int i, ret;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	tb132fu_vdec_device_init(dev);

	INIT_LIST_HEAD(&dev->ctx_list);
	dev->plat_dev = pdev;

	dev->vcu_plat_dev = vcu_get_plat_device(dev->plat_dev);
	if (IS_ERR_OR_NULL(dev->vcu_plat_dev)) {
		mtk_v4l2_err("[VCU] vcu device in not ready");
		ret = dev->vcu_plat_dev ? PTR_ERR(dev->vcu_plat_dev) : -EPROBE_DEFER;
		goto err_device;
	}

	ret = mtk_vcodec_init_dec_pm(dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to get mt vcodec clock source");
		goto err_vcu;
	}

	for (i = VDEC_SYS; i < NUM_MAX_VDEC_REG_BASE; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (res == NULL) {
			dev_info(&pdev->dev, "get memory resource failed.");
			ret = -ENXIO;
			goto err_res;
		}
		dev->dec_reg_base[i] = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR((__force void *)dev->dec_reg_base[i])) {
			ret = PTR_ERR((__force void *)dev->dec_reg_base[i]);
			goto err_res;
		}
		mtk_v4l2_debug(2, "reg[%d] base=0x%px",
			i, dev->dec_reg_base[i]);
	}

	for (i = 0; i < MTK_VDEC_HW_NUM; i++) {
		sema_init(&dev->dec_sem[i], 1);
		spin_lock_init(&dev->dec_power_lock[i]);
		dev->dec_is_power_on[i] = false;
	}
	mutex_init(&dev->ctx_mutex);
	mutex_init(&dev->dev_mutex);
	mutex_init(&dev->dec_dvfs_mutex);
	spin_lock_init(&dev->irqlock);

	ret = mtk_vcodec_dec_irq_setup(pdev, dev);
	if (ret)
		goto err_res;


	snprintf(dev->v4l2_dev.name, sizeof(dev->v4l2_dev.name), "%s",
			 "[/MTK_V4L2_VDEC]");

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret) {
		mtk_v4l2_err("v4l2_device_register err=%d", ret);
		goto err_res;
	}

	init_waitqueue_head(&dev->queue);

	vfd_dec = video_device_alloc();
	if (!vfd_dec) {
		mtk_v4l2_err("Failed to allocate video device");
		ret = -ENOMEM;
		goto err_dec_alloc;
	}
	vfd_dec->fops           = &mtk_vcodec_fops;
	vfd_dec->ioctl_ops      = &mtk_vdec_ioctl_ops;
	vfd_dec->release        = tb132fu_vdec_video_release;
	vfd_dec->lock           = NULL; /* fops owns per-context serialization */
	vfd_dec->v4l2_dev       = &dev->v4l2_dev;
	vfd_dec->vfl_dir        = VFL_DIR_M2M;
	vfd_dec->device_caps    = V4L2_CAP_VIDEO_M2M_MPLANE |
							  V4L2_CAP_STREAMING;

	snprintf(vfd_dec->name, sizeof(vfd_dec->name), "%s",
			 MTK_VCODEC_DEC_NAME);
	video_set_drvdata(vfd_dec, dev);
	tb132fu_vdec_device_get(dev); /* Endpoint outlives remove/pending open. */
	dev->vfd_dec = vfd_dec;
	platform_set_drvdata(pdev, dev);

	dev->m2m_dev_dec = v4l2_m2m_init(&mtk_vdec_m2m_ops);
	if (IS_ERR((__force void *)dev->m2m_dev_dec)) {
		mtk_v4l2_err("Failed to init mem2mem dec device");
		ret = PTR_ERR((__force void *)dev->m2m_dev_dec);
		goto err_dec_mem_init;
	}

	dev->decode_workqueue =
		alloc_ordered_workqueue(MTK_VCODEC_DEC_NAME,
			WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!dev->decode_workqueue) {
		mtk_v4l2_err("Failed to create decode workqueue");
		ret = -EINVAL;
		goto err_event_workq;
	}


	/* Fitted MT6893 ports use 34-bit DMA. An unattached IOMMU must
	 * defer publication rather than expose a physical-address fallback. */
	dev->io_domain = iommu_get_domain_for_dev(&pdev->dev);
	if (!dev->io_domain) {
		ret = -EPROBE_DEFER;
		goto err_dec_reg;
	}
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(34));
	if (ret)
		goto err_dec_reg;
	ret = tb132fu_vdec_resources_init(dev);
	if (ret)
		goto err_dec_reg;
 ret=tb132fu_vdec_io_provider_ready(dev->vcu_plat_dev,&pdev->dev,
  &tb132fu_vdec_vcu_io_ops);
 if(ret) goto err_dec_reg;

	dev->pm_notifier.notifier_call = mtk_vcodec_dec_suspend_notifier;
	ret = register_pm_notifier(&dev->pm_notifier);
	if (ret)
		goto err_dec_reg;
	dev->is_codec_suspending = 0;
	dev->dec_cnt = 0;

	/* Finish every prerequisite before publishing the userspace endpoint.
	 * The fitted native resource/backend owner supplies actual QoS votes;
	 * legacy global prepare calls do not establish those resources. */
	ret = video_register_device(vfd_dec, VFL_TYPE_VIDEO, -1);
	if (ret) {
		unregister_pm_notifier(&dev->pm_notifier);
		goto err_dec_reg;
	}
	mtk_v4l2_debug(0, "decoder registered as /dev/video%d",
				   vfd_dec->num);

	return 0;

err_dec_reg:
	destroy_workqueue(dev->decode_workqueue);
err_event_workq:
	v4l2_m2m_release(dev->m2m_dev_dec);
err_dec_mem_init:
	tb132fu_vdec_video_release(vfd_dec);
err_dec_alloc:
	v4l2_device_unregister(&dev->v4l2_dev);
err_res:
	tb132fu_vdec_resources_release(dev);
	mtk_vcodec_release_dec_pm(dev);
err_vcu:
	platform_set_drvdata(pdev, NULL);
	vcu_put_plat_device(dev->vcu_plat_dev);
	dev->vcu_plat_dev = NULL;
err_device:
	tb132fu_vdec_device_put(dev);
	return ret;
}

static const struct of_device_id mtk_vcodec_match[] = {
	{.compatible = "mediatek,mt8173-vcodec-dec",},
	{.compatible = "mediatek,mt2712-vcodec-dec",},
	{.compatible = "mediatek,mt8167-vcodec-dec",},
	{.compatible = "mediatek,mt6771-vcodec-dec",},
	{.compatible = "mediatek,mt6885-vcodec-dec",},
	{.compatible = "mediatek,mt6873-vcodec-dec",},
	{.compatible = "mediatek,mt6853-vcodec-dec",},
	{.compatible = "mediatek,mt6779-vcodec-dec",},
	{.compatible = "mediatek,mt6833-vcodec-dec",},
	{.compatible = "mediatek,mt6877-vcodec-dec",},
	{.compatible = "mediatek,mt6781-vcodec-dec",},
	{.compatible = "mediatek,mt6768-vcodec-dec",},
	{.compatible = "mediatek,mt6785-vcodec-dec",},
	{.compatible = "mediatek,vdec_gcon",},
	{},
};

MODULE_DEVICE_TABLE(of, mtk_vcodec_match);

static void mtk_vcodec_dec_remove(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev = platform_get_drvdata(pdev);

	tb132fu_vdec_device_retiring(dev);
	tb132fu_vdec_resources_release(dev);
	unregister_pm_notifier(&dev->pm_notifier);
	flush_workqueue(dev->decode_workqueue);
	destroy_workqueue(dev->decode_workqueue);
	if (dev->m2m_dev_dec)
		v4l2_m2m_release(dev->m2m_dev_dec);

	if (dev->vfd_dec)
		video_unregister_device(dev->vfd_dec);

	v4l2_device_unregister(&dev->v4l2_dev);
	mtk_vcodec_release_dec_pm(dev);
	vcu_put_plat_device(dev->vcu_plat_dev);
	dev->vcu_plat_dev = NULL;
	platform_set_drvdata(pdev, NULL);
	tb132fu_vdec_device_put(dev);
}

static const struct dev_pm_ops mtk_vcodec_dec_pm_ops = {
	.suspend = mtk_vcodec_dec_suspend,
	.resume = mtk_vcodec_dec_resume,
};

static struct platform_driver mtk_vcodec_dec_driver = {
	.probe  = mtk_vcodec_dec_probe,
	.remove = mtk_vcodec_dec_remove,
	.driver = {
		.name   = MTK_VCODEC_DEC_NAME,
		.pm = &mtk_vcodec_dec_pm_ops,
		.of_match_table = mtk_vcodec_match,
	},
};

module_platform_driver(mtk_vcodec_dec_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Mediatek video codec V4L2 decoder driver");
