// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/slab.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/of.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/iommu.h>
#include <linux/delay.h>
#include <linux/suspend.h>
#include <linux/semaphore.h>

#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_enc.h"
#include "mtk_vcodec_enc_pm.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_gce.h"
#include "tb132fu_venc_native.h"

module_param(mtk_v4l2_dbg_level, int, S_IRUGO | S_IWUSR);
module_param(mtk_vcodec_dbg, bool, S_IRUGO | S_IWUSR);

static void tb132fu_venc_ctx_destroy(struct kref *ref)
{
 struct mtk_vcodec_ctx *ctx = container_of(ref, struct mtk_vcodec_ctx, native_refs);
 kfree(ctx->enc_flush_buf);
 kfree(ctx);
}
bool tb132fu_venc_ctx_get(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 return ctx && kref_get_unless_zero(&ctx->native_refs);
}
bool tb132fu_venc_ctx_publish_get(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 bool got = false;
 if (!ctx || ctx->type != MTK_INST_ENCODER) return false;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_closing && !ctx->native_queue_mutating && !ctx->native_ipi_draining) got = tb132fu_venc_ctx_get(ctx);
 mutex_unlock(&ctx->native_pm_lock);
 return got;
}
void tb132fu_venc_ctx_put(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 kref_put(&ctx->native_refs, tb132fu_venc_ctx_destroy);
}
bool tb132fu_venc_ctx_packet_get(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 bool got = false;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_closing && !ctx->native_queue_mutating &&
     atomic_read(&ctx->native_packet_refs) < INT_MAX &&
     tb132fu_venc_ctx_get(ctx)) {
  atomic_inc(&ctx->native_packet_refs); got = true;
 }
 mutex_unlock(&ctx->native_pm_lock);
 return got;
}
void tb132fu_venc_ctx_packet_put(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 atomic_dec(&ctx->native_packet_refs); tb132fu_venc_ctx_put(ctx);
}
bool tb132fu_venc_ctx_packet_busy(const void *context)
{
 const struct mtk_vcodec_ctx *ctx = context;
 return atomic_read(&ctx->native_packet_refs) != 0;
}
/* Never recycle a K52 signed wire instance ID, including after file close. */
static atomic64_t native_firmware_ids = ATOMIC64_INIT(0);
int tb132fu_venc_new_firmware_id(struct mtk_vcodec_ctx *ctx)
{
 s64 id;
 int ret = 0;
 mutex_lock(&ctx->native_pm_lock);
 if (ctx->native_closing || ctx->native_queue_mutating || ctx->native_ipi_readers ||
     ctx->native_fw_buffers || ctx->native_fw_used ||
     ctx->native_pm_lease[0] || ctx->native_pm_lease[1] ||
     atomic_read(&ctx->native_packet_refs)) { ret = -EBUSY; goto out; }
 do {
  id = atomic64_read(&native_firmware_ids);
  if (id < 0 || id >= INT_MAX) { ret = -EOVERFLOW; goto out; }
 } while (atomic64_cmpxchg(&native_firmware_ids, id, id + 1) != id);
 ctx->id = id + 1;
 ctx->native_ipi_draining = false;
out:
 mutex_unlock(&ctx->native_pm_lock);
 return ret;
}
bool tb132fu_venc_ipi_get(struct mtk_vcodec_ctx *ctx, bool retirement)
{
 bool got = false;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_queue_mutating && !ctx->native_ipi_draining &&
     (!ctx->native_closing || retirement) && ctx->native_ipi_readers < UINT_MAX &&
     tb132fu_venc_ctx_get(ctx)) { ctx->native_ipi_readers++; got = true; }
 mutex_unlock(&ctx->native_pm_lock);
 return got;
}
void tb132fu_venc_ipi_put(struct mtk_vcodec_ctx *ctx)
{
 mutex_lock(&ctx->native_pm_lock);
 ctx->native_ipi_readers--;
 wake_up_all(&ctx->native_ipi_wait);
 mutex_unlock(&ctx->native_pm_lock);
 tb132fu_venc_ctx_put(ctx);
}
int tb132fu_venc_firmware_drain(struct mtk_vcodec_ctx *ctx)
{
 return tb132fu_venc_firmware_finish(ctx);
}
static int fops_vcodec_open(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = NULL;
	struct mtk_video_enc_buf *mtk_buf = NULL;
	struct vb2_queue *src_vq;
	int ret = 0;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	mtk_buf = kzalloc(sizeof(*mtk_buf), GFP_KERNEL);
	if (!mtk_buf) {
		kfree(ctx);
		return -ENOMEM;
	}

	kref_init(&ctx->native_refs);
	atomic_set(&ctx->native_packet_refs, 0);
	spin_lock_init(&ctx->native_buffer_lock);
	init_waitqueue_head(&ctx->native_ipi_wait);
	mutex_init(&ctx->native_pm_lock);
	ret = tb132fu_venc_session_open(file, &ctx->native_session);
	if (ret) {
		kfree(mtk_buf);
		kfree(ctx);
		return ret;
	}
	ctx->native_context_generation = tb132fu_venc_session_generation(ctx->native_session);
	mutex_lock(&dev->dev_mutex);
	/*
	 * Use simple counter to uniquely identify this context. Only
	 * used for logging.
	 */
	ctx->enc_flush_buf = mtk_buf;
	ret = tb132fu_venc_new_firmware_id(ctx);
	if (ret) {
		mutex_unlock(&dev->dev_mutex);
		tb132fu_venc_session_close(ctx->native_session);
		ctx->native_session = NULL;
		tb132fu_venc_ctx_put(ctx);
		return ret;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh);
	INIT_LIST_HEAD(&ctx->list);
	ctx->dev = dev;
	init_waitqueue_head(&ctx->queue[0]);
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);

	ctx->type = MTK_INST_ENCODER;
	ret = mtk_vcodec_enc_ctrls_setup(ctx);
	if (ret) {
		mtk_v4l2_err("Failed to setup controls() (%d)",
					 ret);
		goto err_ctrls_setup;
	}
	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev_enc, ctx,
		&mtk_vcodec_enc_queue_init);
	if (IS_ERR((__force void *)ctx->m2m_ctx)) {
		ret = PTR_ERR((__force void *)ctx->m2m_ctx);
		mtk_v4l2_err("Failed to v4l2_m2m_ctx_init() (%d)",
					 ret);
		goto err_m2m_ctx_init;
	}
	src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	ctx->enc_flush_buf->vb.vb2_buf.vb2_queue = src_vq;
	ctx->enc_flush_buf->lastframe = NON_EOS;
	ctx->enc_flush_buf->vb.vb2_buf.planes[0].bytesused = 1;
	ret = mtk_vcodec_enc_set_default_params(ctx);
	if (ret)
		goto err_load_fw;
	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	if (ret) {
		mtk_v4l2_err("Failed to apply control defaults() (%d)", ret);
		goto err_load_fw;
	}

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

		dev->enc_capability =
			vcu_get_venc_hw_capa(dev->vcu_plat_dev);
		mtk_v4l2_debug(0, "encoder capability %x", dev->enc_capability);
	}

	mtk_v4l2_debug(2, "Create instance [%d]@%p m2m_ctx=%p ",
				   ctx->id, ctx, ctx->m2m_ctx);

	dev->enc_cnt++;

	mutex_unlock(&dev->dev_mutex);
	mtk_v4l2_debug(0, "%s encoder [%d]", dev_name(&dev->plat_dev->dev),
				   ctx->id);
	return ret;

	/* Deinit when failure occurred */
err_load_fw:
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
err_m2m_ctx_init:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_ctrls_setup:
	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	tb132fu_venc_session_close(ctx->native_session);
	ctx->native_session = NULL;
	tb132fu_venc_ctx_put(ctx);
	mutex_unlock(&dev->dev_mutex);

	return ret;
}

static int fops_vcodec_release(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	int ret;

	mtk_v4l2_debug(0, "[%d] encoder", ctx->id);
	mutex_lock(&dev->dev_mutex);
	mutex_lock(&ctx->native_pm_lock);
	ctx->native_closing = true;
	tb132fu_venc_session_close(ctx->native_session);
	ctx->native_session = NULL;
	mutex_unlock(&ctx->native_pm_lock);
	/* Closing rejects new work but explicitly admits deinit/return callbacks.
	 * Drain the worker before destroying the driver instance it dereferences. */
	mutex_lock(&ctx->worker_lock);
	ret = mtk_vcodec_enc_release(ctx);
	mutex_unlock(&ctx->worker_lock);
	mutex_lock(&ctx->native_pm_lock);
	if (ret || ctx->native_pm_lease[0] || ctx->native_pm_lease[1] ||
	    ctx->native_ipi_readers || ctx->native_fw_buffers ||
	    atomic_read(&ctx->native_packet_refs) || kref_read(&ctx->native_refs) != 1) {
		ctx->state = MTK_STATE_ABORT;
		mutex_unlock(&ctx->native_pm_lock);
		mutex_unlock(&dev->dev_mutex);
		return ret ? ret : -EBUSY; /* all unresolved backing remains owned */
	}
	mutex_unlock(&ctx->native_pm_lock);

	mtk_vcodec_enc_empty_queues(file, ctx);
	mutex_lock(&ctx->worker_lock);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	mutex_unlock(&ctx->worker_lock);
	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);

	tb132fu_venc_ctx_put(ctx);
	if (dev->enc_cnt > 0)
		dev->enc_cnt--;
	mutex_unlock(&dev->dev_mutex);
	return 0;
}

static const struct v4l2_file_operations mtk_vcodec_fops = {
	.owner          = THIS_MODULE,
	.open           = fops_vcodec_open,
	.release        = fops_vcodec_release,
	.poll           = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap           = v4l2_m2m_fop_mmap,
};

/**
 * Suspend callbacks after user space processes are frozen
 * Since user space processes are frozen, there is no need and cannot hold same
 * mutex that protects lock owner while checking status.
 * If video codec hardware is still active now, must not to enter suspend.
 **/
static int mtk_vcodec_enc_suspend(struct device *pDev)
{
	int val, i;
	struct mtk_vcodec_dev *dev = dev_get_drvdata(pDev);

	for (i = 0; i < MTK_VENC_HW_NUM; i++) {
		val = down_trylock(&dev->enc_sem[i]);
	if (val == 1) {
		mtk_v4l2_debug(0, "fail due to videocodec activity");
		return -EBUSY;
	}
		up(&dev->enc_sem[i]);
	}

	mtk_v4l2_debug(1, "done");
	return 0;
}

static int mtk_vcodec_enc_resume(struct device *pDev)
{
	mtk_v4l2_debug(1, "done");
	return 0;
}

static int mtk_vcodec_enc_suspend_notifier(struct notifier_block *nb,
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
		for (i = 0; i < MTK_VENC_HW_NUM; i++) {
			val = down_trylock(&dev->enc_sem[i]);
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
				val = down_trylock(&dev->enc_sem[i]);
			}
			up(&dev->enc_sem[i]);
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


static int mtk_vcodec_enc_probe(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev;
	struct video_device *vfd_enc;
	struct resource *res;
	int i, ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	INIT_LIST_HEAD(&dev->ctx_list);
	dev->plat_dev = pdev;

	dev->vcu_plat_dev = vcu_get_plat_device(dev->plat_dev);
	if (IS_ERR_OR_NULL(dev->vcu_plat_dev)) {
		mtk_v4l2_err("[VCU] vcu device in not ready");
		return dev->vcu_plat_dev ? PTR_ERR(dev->vcu_plat_dev) : -EPROBE_DEFER;
	}

	ret = mtk_vcodec_init_enc_pm(dev);
	if (ret < 0) {
		dev_info(&pdev->dev, "Failed to get mt vcodec clock source!");
		goto err_vcu;
	}

	for (i = VENC_SYS; i < NUM_MAX_VENC_REG_BASE; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (i == VENC_SYS && res == NULL) {
			dev_info(&pdev->dev,
				"get memory resource failed. idx:%d", i);
			ret = -ENXIO;
			goto err_res;
		} else if (res == NULL) {
			mtk_v4l2_debug(0, "try next resource. idx:%d", i);
			continue;
		}

		dev->enc_reg_base[i] =
			devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR((__force void *)dev->enc_reg_base[i])) {
			ret = PTR_ERR(
				(__force void *)dev->enc_reg_base[i]);
			goto err_res;
		}
		mtk_v4l2_debug(2, "reg[%d] base=0x%px",
			i, dev->enc_reg_base[i]);
	}

	ret = mtk_vcodec_enc_irq_setup(pdev, dev);
	if (ret)
		goto err_res;

	for (i = 0; i < MTK_VENC_HW_NUM; i++)
		sema_init(&dev->enc_sem[i], 1);

	mutex_init(&dev->ctx_mutex);
	mutex_init(&dev->dev_mutex);
	mutex_init(&dev->enc_dvfs_mutex);
	spin_lock_init(&dev->irqlock);

	snprintf(dev->v4l2_dev.name, sizeof(dev->v4l2_dev.name), "%s",
			 "[MTK_V4L2_VENC]");

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret) {
		mtk_v4l2_err("v4l2_device_register err=%d", ret);
		goto err_res;
	}

	init_waitqueue_head(&dev->queue);

	/* allocate video device for encoder and register it */
	vfd_enc = video_device_alloc();
	if (!vfd_enc) {
		mtk_v4l2_err("Failed to allocate video device");
		ret = -ENOMEM;
		goto err_enc_alloc;
	}
	vfd_enc->fops           = &mtk_vcodec_fops;
	vfd_enc->ioctl_ops      = &mtk_venc_ioctl_ops;
	vfd_enc->release        = video_device_release;
	vfd_enc->lock           = &dev->dev_mutex;
	vfd_enc->v4l2_dev       = &dev->v4l2_dev;
	vfd_enc->vfl_dir        = VFL_DIR_M2M;
	vfd_enc->device_caps    = V4L2_CAP_VIDEO_M2M_MPLANE |
							  V4L2_CAP_STREAMING;

	snprintf(vfd_enc->name, sizeof(vfd_enc->name), "%s",
			 MTK_VCODEC_ENC_NAME);
	video_set_drvdata(vfd_enc, dev);
	dev->vfd_enc = vfd_enc;
	platform_set_drvdata(pdev, dev);

	dev->m2m_dev_enc = v4l2_m2m_init(&mtk_venc_m2m_ops);
	if (IS_ERR((__force void *)dev->m2m_dev_enc)) {
		mtk_v4l2_err("Failed to init mem2mem enc device");
		ret = PTR_ERR((__force void *)dev->m2m_dev_enc);
		goto err_enc_mem_init;
	}

	dev->encode_workqueue =
		alloc_ordered_workqueue(MTK_VCODEC_ENC_NAME,
								WQ_MEM_RECLAIM |
								WQ_FREEZABLE);
	if (!dev->encode_workqueue) {
		mtk_v4l2_err("Failed to create encode workqueue");
		ret = -EINVAL;
		goto err_event_workq;
	}

#ifdef CONFIG_MTK_IOMMU_V2
	dev->io_domain = iommu_get_domain_for_dev(&pdev->dev);
	if (dev->io_domain == NULL) {
		mtk_v4l2_err("Failed to get io_domain\n");
		ret = -EPROBE_DEFER; goto err_enc_reg;
	}
	ret = dma_set_coherent_mask(&pdev->dev, U64_MAX);
	if (ret) {
		ret = dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(32));
		if (ret) {
			dev_info(&pdev->dev, "64-bit DMA enable failed\n");
			goto err_enc_reg;
		}
	}
#endif
	/* Native begin_job owns real QoS votes, after hardware admission. */
	dev->pm_notifier.notifier_call = mtk_vcodec_enc_suspend_notifier;
	ret = register_pm_notifier(&dev->pm_notifier);
	if (ret) goto err_enc_reg;
	dev->is_codec_suspending = 0;
	dev->enc_cnt = 0;

 ret = tb132fu_venc_native_init(dev);
 if (ret) {
  unregister_pm_notifier(&dev->pm_notifier);
  goto err_enc_reg;
 }
	ret = video_register_device(vfd_enc, VFL_TYPE_VIDEO, -1);
	if (ret) {
		mtk_v4l2_err("Failed to register video device");
  tb132fu_venc_native_destroy(dev);
		unregister_pm_notifier(&dev->pm_notifier);
		goto err_enc_reg;
	}

	mtk_v4l2_debug(0, "encoder registered as /dev/video%d",
				   vfd_enc->num);




	return 0;

err_enc_reg:
	destroy_workqueue(dev->encode_workqueue);
err_event_workq:
	v4l2_m2m_release(dev->m2m_dev_enc);
err_enc_mem_init:
	video_device_release(vfd_enc);
err_enc_alloc:
	v4l2_device_unregister(&dev->v4l2_dev);
err_res:
	mtk_vcodec_release_enc_pm(dev);
err_vcu:
	platform_set_drvdata(pdev, NULL);
	vcu_put_plat_device(dev->vcu_plat_dev);
	dev->vcu_plat_dev = NULL;
	return ret;
}

static const struct of_device_id mtk_vcodec_enc_match[] = {
	{.compatible = "mediatek,mt8173-vcodec-enc",},
	{.compatible = "mediatek,mt2712-vcodec-enc",},
	{.compatible = "mediatek,mt8167-vcodec-enc",},
	{.compatible = "mediatek,mt6771-vcodec-enc",},
	{.compatible = "mediatek,mt6885-vcodec-enc",},
	{.compatible = "mediatek,mt6873-vcodec-enc",},
	{.compatible = "mediatek,mt6853-vcodec-enc",},
	{.compatible = "mediatek,mt6779-vcodec-enc",},
	{.compatible = "mediatek,mt6833-vcodec-enc",},
	{.compatible = "mediatek,mt6877-vcodec-enc",},
	{.compatible = "mediatek,mt6781-vcodec-enc",},
	{.compatible = "mediatek,mt6768-vcodec-enc",},
	{.compatible = "mediatek,mt6785-vcodec-enc",},
	{.compatible = "mediatek,venc_gcon",},
	{},
};
MODULE_DEVICE_TABLE(of, mtk_vcodec_enc_match);

static void mtk_vcodec_enc_remove(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev = platform_get_drvdata(pdev);
 if (dev->enc_cnt || tb132fu_venc_native_destroy(dev)) {
  /* Builtin, non-hotplug hardware cannot free devres beneath an owned DMA
   * context. Block a forced removal locally; never reset the whole device. */
  DECLARE_COMPLETION_ONSTACK(retained);
  dev_err(&pdev->dev, "encoder removal blocked by retained native backing\n");
  wait_for_completion(&retained);
 }


	unregister_pm_notifier(&dev->pm_notifier);
	/* No probe-time QoS vote was acquired. */

	mtk_v4l2_debug_enter();
	flush_workqueue(dev->encode_workqueue);
	destroy_workqueue(dev->encode_workqueue);
	if (dev->m2m_dev_enc)
		v4l2_m2m_release(dev->m2m_dev_enc);

	if (dev->vfd_enc)
		video_unregister_device(dev->vfd_enc);

	v4l2_device_unregister(&dev->v4l2_dev);
	mtk_vcodec_release_enc_pm(dev);
	vcu_put_plat_device(dev->vcu_plat_dev);
	dev->vcu_plat_dev = NULL;
}

static const struct dev_pm_ops mtk_vcodec_enc_pm_ops = {
	.suspend = mtk_vcodec_enc_suspend,
	.resume = mtk_vcodec_enc_resume,
};

static struct platform_driver mtk_vcodec_enc_driver = {
	.probe  = mtk_vcodec_enc_probe,
	.remove = mtk_vcodec_enc_remove,
	.driver = {
		.name   = MTK_VCODEC_ENC_NAME,
		.suppress_bind_attrs = true,
		.pm = &mtk_vcodec_enc_pm_ops,
		.of_match_table = mtk_vcodec_enc_match,
	},
};

module_platform_driver(mtk_vcodec_enc_driver);


MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Mediatek video codec V4L2 encoder driver");
