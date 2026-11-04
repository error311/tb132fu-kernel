/* SPDX-License-Identifier: GPL-2.0-only */
/* Actual fitted CMDQ + MMIO adapter. Readiness is construction/availability,
 * never a claim of decoded output. Context cohort readiness is checked by
 * each actual CPU fault and GCE publication after its separate bind. */
static int tb_vdec_io_device_ready(struct platform_device *pdev,struct device *decoder)
{
 struct mtk_vcu *vcu;struct tb_mmio_provider *p;struct device_node *node;
 unsigned long flags;int ret=0;
 if(!pdev || !decoder)return -EINVAL;
 vcu=platform_get_drvdata(pdev);if(!vcu)return -EPROBE_DEFER;
 node=of_find_node_by_path("/vdec@16000000");
 if(!node || decoder->of_node!=node || !of_device_is_available(node) ||
    !of_device_is_compatible(node,"mediatek,mt6885-vcodec-dec"))ret=-EXDEV;
 of_node_put(node);if(ret)return ret;
 if(!READ_ONCE(vcu->native_ready) || READ_ONCE(vcu->native_closing) ||
    !READ_ONCE(vcu->native_dec_transport_initialized) ||
    !READ_ONCE(vcu->native_dec_cmdq_ready) || !vcu->clt_vdec[0])return -EPROBE_DEFER;
 p=READ_ONCE(vcu->native_dec_mmio);if(!p)return -EPROBE_DEFER;
 spin_lock_irqsave(&p->lock,flags);
 ret=p->first_error ?: (p->closing?-ESHUTDOWN:0);
 spin_unlock_irqrestore(&p->lock,flags);if(ret)return ret;
 return cmdq_mbox_vdec_client_check(vcu->clt_vdec[0],false);
}
static int tb_vdec_io_ready(struct mtk_vcodec_ctx *ctx)
{
 if(!ctx || !ctx->dev || !ctx->dev->plat_dev || !ctx->dev->vcu_plat_dev)return -EINVAL;
 return tb_vdec_io_device_ready(ctx->dev->vcu_plat_dev,&ctx->dev->plat_dev->dev);
}
static int tb_vdec_io_job_idle(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,bool *observation_busy)
{
 int ret;
 if(observation_busy)*observation_busy=false;
 ret=tb_vdec_gce_job_idle_observed(ctx,key,observation_busy);if(ret)return ret;
 return tb132fu_vcu_dec_mmio_job_idle(ctx,key,observation_busy);
}
static int tb_vdec_io_epoch_idle(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch,
 bool *observation_busy)
{
 int ret;
 if(observation_busy)*observation_busy=false;
 ret=tb132fu_vdec_gce_epoch_idle(ctx,context,epoch);if(ret)return ret;
 return tb132fu_vcu_dec_mmio_epoch_idle(ctx,context,epoch,observation_busy);
}
const struct tb132fu_vdec_io_hw_ops tb132fu_vdec_vcu_io_ops={
 .device_ready=tb_vdec_io_device_ready,.ready=tb_vdec_io_ready,
 .cmdq_drain=tb132fu_vdec_gce_drain,.mmio_revoke=tb132fu_vcu_dec_mmio_revoke,
 .job_idle=tb_vdec_io_job_idle,.epoch_idle=tb_vdec_io_epoch_idle,
};
