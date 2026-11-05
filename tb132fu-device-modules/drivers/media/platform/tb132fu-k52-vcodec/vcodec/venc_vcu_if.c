// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/interrupt.h>
#include <linux/delay.h>
#include <media/v4l2-mem2mem.h>
#include "tb132fu_k52_vcu_controls.h"
#include "mtk_vcu.h"
#include "venc_vcu_if.h"
#include "venc_drv_if.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_enc_pm.h"
#include "mtk_vcodec_enc.h"
#include "tb132fu_venc_native.h"
#include "vdec_vcu_if.h"

static int handle_enc_init_msg(struct venc_vcu_inst *vcu, void *data)
{
 struct venc_vcu_ipi_msg_init *msg = data;
 struct tb132fu_venc_native_session *daemon = NULL;
 void *pointer = NULL;
 int ret;
 if (!vcu || !msg->vcu_inst_addr || vcu->native_vsi_pin || vcu->vsi)
  return -EPROTO;
 if (msg->status != VENC_IPI_MSG_STATUS_OK) return -EIO;
 ret = tb132fu_vcu_decoder_session(vcu->dev, &daemon);
 if (ret) return ret;
 ret = tb132fu_vcu_pin_control(vcu->dev, daemon, msg->vcu_inst_addr,
  sizeof(struct venc_vsi), &vcu->native_vsi_pin, &pointer);
 tb132fu_venc_session_put(daemon);
 if (ret) return ret;
 vcu->inst_addr = msg->vcu_inst_addr;
 vcu->vsi = pointer;
 return 0;
}

static int handle_query_cap_ack_msg(struct venc_vcu_inst *vcu,
	struct venc_vcu_ipi_query_cap_ack *msg)
{
	void *destination;
	size_t size;
	if (!vcu || msg->id != vcu->pending_capability ||
	    msg->status != VENC_IPI_MSG_STATUS_OK)
		return -EPROTO;
	switch (msg->id) {
	case VENC_GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		destination = mtk_venc_formats;
		size = sizeof(struct mtk_video_fmt) * MTK_MAX_ENC_CODECS_SUPPORT;
		break;
	case VENC_GET_PARAM_CAPABILITY_FRAME_SIZES:
		destination = mtk_venc_framesizes;
		size = sizeof(struct mtk_codec_framesizes) * MTK_MAX_ENC_CODECS_SUPPORT;
		break;
	default:
		return -EINVAL;
	}
	/* Validate and copy the complete old wire array while its owned control
	 * extent is locked, rather than checking only its first byte. */
	return tb132fu_vcu_copy_control(vcu->dev, msg->vcu_data_addr,
					 destination, size);
}

static void handle_enc_waitisr_msg(struct venc_vcu_inst *vcu,
	void *data, uint32_t timeout)
{
	struct venc_vcu_ipi_msg_waitisr *msg = data;
	struct mtk_vcodec_ctx *ctx = vcu->ctx;

	msg->irq_status = ctx->irq_status;
	msg->timeout = timeout;
}

int vcu_enc_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_vcodec_dev *dev = (struct mtk_vcodec_dev *)priv;
	struct venc_vcu_ipi_msg_common *msg = data;
	int msg_ctx_id;
	struct venc_vcu_inst *vcu;
	struct venc_inst *inst = NULL;
	struct mtk_vcodec_ctx *ctx;
	int ret = 0;
	unsigned long flags;
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;
	int lock = -1;
	struct list_head *p, *q;
	struct mtk_vcodec_ctx *temp_ctx;
	int msg_valid = 0;

	if (!data || len < sizeof(*msg) || len > SHARE_BUF_SIZE)
		return -EMSGSIZE;

	BUILD_BUG_ON(sizeof(struct venc_ap_ipi_msg_init) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_ap_ipi_query_cap) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_ap_ipi_msg_set_param) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_ap_ipi_msg_enc) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_ap_ipi_msg_deinit) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(
		sizeof(struct venc_vcu_ipi_query_cap_ack) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_vcu_ipi_msg_common) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_vcu_ipi_msg_init) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(
		sizeof(struct venc_vcu_ipi_msg_set_param) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_vcu_ipi_msg_enc) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_vcu_ipi_msg_deinit) > SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct venc_vcu_ipi_msg_waitisr) > SHARE_BUF_SIZE);

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	if (msg == NULL || task == NULL ||
	   task->tgid != current->tgid ||
	   (struct venc_vcu_inst *)(unsigned long)msg->venc_inst == 0) {
		vcu_put_file_lock();
		ret = -EINVAL;
		return ret;
	}
	vcu_put_file_lock();
	if (msg->venc_inst > INT_MAX) return -EOVERFLOW;
	msg_ctx_id = (int)msg->venc_inst;

	/* Check IPI inst is valid */
	mutex_lock(&dev->ctx_mutex);
	msg_valid = 0;
	list_for_each_safe(p, q, &dev->ctx_list) {
		temp_ctx = list_entry(p, struct mtk_vcodec_ctx, list);
		inst = (struct venc_inst *)temp_ctx->drv_handle;
		if (inst != NULL && msg_ctx_id == temp_ctx->id) {
			if (tb132fu_venc_ipi_get(temp_ctx,
			    msg->msg_id == VCU_IPIMSG_ENC_DEINIT_DONE ||
			    msg->msg_id == VCU_IPIMSG_ENC_POWER_OFF ||
			    msg->msg_id == VCU_IPIMSG_ENC_PUT_BUFFER ||
			    msg->msg_id == VCU_IPIMSG_ENC_ENCODE_ACK)) {
				vcu = &inst->vcu_inst;
				ctx = temp_ctx;
				msg_valid = 1;
			}
			break;
		}
	}
	if (!msg_valid) {
		mtk_v4l2_err(" msg msg_id %X vcu not exist %d\n",
			msg->msg_id, msg_ctx_id);
		mutex_unlock(&dev->ctx_mutex);
		ret = -EINVAL;
		return ret;
	}
	mutex_unlock(&dev->ctx_mutex);

	if (vcu->daemon_pid != current->tgid) {
		pr_info("%s, vcu->daemon_pid:%d != current %d\n",
			__func__, vcu->daemon_pid, current->tgid);
		ret = -EACCES;
		goto callback_out;
	}

	mtk_vcodec_debug(vcu, "msg_id %x inst %p status %d",
					 msg->msg_id, vcu, msg->status);

	if (vcu->abort)
		{ ret = -EINVAL; goto callback_out; }

	if (ctx != vcu->ctx) { ret = -EPROTO; goto callback_out; }
	switch (msg->msg_id) {
	case VCU_IPIMSG_ENC_INIT_DONE:
  if (len < sizeof(struct venc_vcu_ipi_msg_init)) { ret = -EMSGSIZE; goto callback_out; }
  ret = handle_enc_init_msg(vcu, data);
		break;
	case VCU_IPIMSG_ENC_SET_PARAM_DONE:
		/* Prevent slowmotion with GCE mode on,
		 * user thread enter freezing while holding mutex (enc lock)
		 */
		current->flags |= PF_NOFREEZE;
		break;
	case VCU_IPIMSG_ENC_DEINIT_DONE:
		mutex_lock(&ctx->native_pm_lock);
		if (!vcu->deinit_pending || len < sizeof(struct venc_vcu_ipi_msg_deinit)) {
			ret = -EPROTO;
		} else {
			vcu->deinit_status = msg->status == VENC_IPI_MSG_STATUS_OK ? 0 : -EIO;
			vcu->deinit_acked = true;
			if (!vcu->deinit_status) ctx->native_ipi_draining = true;
		}
		mutex_unlock(&ctx->native_pm_lock);
		break;
	case VCU_IPIMSG_ENC_POWER_ON:
		vcu_get_gce_lock(vcu->dev, VCU_VENC);
		while (lock != 0) {
			lock = venc_lock(ctx, 0, true);
			if (lock != 0) {
				vcu_put_gce_lock(vcu->dev, VCU_VENC);
				usleep_range(1000, 2000);
				vcu_get_gce_lock(vcu->dev, VCU_VENC);
			}
		}
		ret = venc_encode_prepare(ctx, 0, &flags);
		if (ret) {
   /* A failed partial begin may retain a real resource lease. Only release
    * the encoder semaphore when the native slot is genuinely empty. */
   if (!ctx->native_pm_lease[0]) venc_unlock(ctx, 0);
			vcu_put_gce_lock(vcu->dev, VCU_VENC);
			goto callback_out;
		}
		vcu_put_gce_lock(vcu->dev, VCU_VENC);
		ret = 1;
		break;
	case VCU_IPIMSG_ENC_POWER_OFF:
		vcu_get_gce_lock(vcu->dev, VCU_VENC);
		ret = venc_encode_unprepare(ctx, 0, &flags,
			msg->status == VENC_IPI_MSG_STATUS_OK ? 0 : -EIO);
		if (ret) {
			vcu_put_gce_lock(vcu->dev, VCU_VENC);
			goto callback_out;
		}
		venc_unlock(ctx, 0);
		vcu_put_gce_lock(vcu->dev, VCU_VENC);
		ret = 1;
		break;
	case VCU_IPIMSG_ENC_QUERY_CAP_ACK:
		if (len < sizeof(struct venc_vcu_ipi_query_cap_ack))
			{ ret = -EMSGSIZE; goto callback_out; }
		ret = handle_query_cap_ack_msg(vcu, data);
		break;
	case VCU_IPIMSG_ENC_WAIT_ISR:
  if (len < sizeof(struct venc_vcu_ipi_msg_waitisr)) { ret = -EMSGSIZE; goto callback_out; }
		if (-1 == mtk_vcodec_wait_for_done_ctx(ctx, 0,
			MTK_INST_IRQ_RECEIVED,
			WAIT_INTR_TIMEOUT_MS)) {
			handle_enc_waitisr_msg(vcu, data, 1);
			mtk_vcodec_debug(vcu,
				"irq_status %x <-", ctx->irq_status);
		} else
			handle_enc_waitisr_msg(vcu, data, 0);
		ret = 1;
		break;
	case VCU_IPIMSG_ENC_PUT_BUFFER:
		ret = mtk_enc_put_buf(ctx);
		if (!ret) ret = 1;
		break;
	case VCU_IPIMSG_ENC_ENCODE_ACK:
		break;
	default:
		mtk_vcodec_err(vcu, "unknown msg id %x", msg->msg_id);
		break;
	}

	/* deinit done timeout case handling do not touch vdec_vcu_inst
	 * or memory used after freed
	 */
	if (msg->msg_id != VCU_IPIMSG_ENC_DEINIT_DONE) {
		vcu->signaled = 1;
		vcu->failure = ret < 0 ? ret :
			(msg->status != VENC_IPI_MSG_STATUS_OK ? -EIO : 0);
	}

	mtk_vcodec_debug_leave(vcu);
callback_out:
	tb132fu_venc_ipi_put(ctx);
	return ret;
}

static int vcu_enc_send_msg(struct venc_vcu_inst *vcu, void *msg,
							int len)
{
	int status;
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;

	mtk_vcodec_debug_enter(vcu);

	if (!vcu->dev) {
		mtk_vcodec_err(vcu, "inst dev is NULL");
		return -EINVAL;
	}

	if (vcu->abort)
		return -EIO;

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	if (task == NULL ||
		vcu->daemon_pid != task->tgid) {
		if (task)
			mtk_vcodec_err(vcu, "send fail pid: inst %d curr %d",
				vcu->daemon_pid, task->tgid);
		vcu_put_file_lock();
		vcu->abort = 1;
		return -EIO;
	}
	vcu_put_file_lock();

	status = vcu_ipi_send(vcu->dev, vcu->id, msg, len, vcu->ctx->dev);
	if (status) {
		mtk_vcodec_err(vcu, "vcu_ipi_send msg_id %x len %d fail %d",
					   *(uint32_t *)msg, len, status);
		if (status == -EIO)
			vcu->abort = 1;
		return status;
	}
	if (vcu->failure)
		return vcu->failure;

	mtk_vcodec_debug_leave(vcu);

	return 0;
}


void vcu_enc_set_pid(struct venc_vcu_inst *vcu)
{
	struct task_struct *task = NULL;
	struct files_struct *f = NULL;

	vcu_get_file_lock();
	vcu_get_task(&task, &f, 0);
	if (task != NULL)
		vcu->daemon_pid = task->tgid;
	else
		vcu->daemon_pid = -1;
	vcu_put_file_lock();
}

int vcu_enc_set_ctx(struct venc_vcu_inst *vcu,
	struct venc_frm_buf *frm_buf,
	struct mtk_vcodec_mem *bs_buf)
{
	int err = 0;
	struct vb2_buffer *src_vb = NULL;
	struct vb2_buffer *dst_vb = NULL;

	err = tb132fu_venc_firmware_publish(vcu->ctx, frm_buf, bs_buf,
		&src_vb, &dst_vb);
	if (err) return err;
	err = vcu_set_codec_ctx(vcu->dev,
		(void *)vcu->ctx,
		src_vb, dst_vb,
		VCU_VENC);

	return err;
}

int vcu_enc_clear_ctx(struct venc_vcu_inst *vcu)
{
	int err = 0;

	err = vcu_clear_codec_ctx(vcu->dev,
		(void *)vcu->ctx, VCU_VENC);

	return err;
}

int vcu_enc_init(struct venc_vcu_inst *vcu)
{
	int status;
	struct venc_ap_ipi_msg_init out;

	mtk_vcodec_debug_enter(vcu);

	if (sizeof(out) > SHARE_BUF_SIZE) {
		mtk_vcodec_err(vcu, "venc_ap_ipi_msg_init cannot be large than %d",
					   SHARE_BUF_SIZE);
		return -EINVAL;
	}

	init_waitqueue_head(&vcu->wq_hd);
	vcu->signaled = 0;
	vcu->failure = 0;
	vcu_get_ctx_ipi_binding_lock(vcu->dev, &vcu->ctx_ipi_binding, VCU_VENC);

	status = vcu_ipi_register(vcu->dev,
		vcu->id, vcu->handler, NULL, vcu->ctx->dev);
	if (status) {
		mtk_vcodec_err(vcu, "vcu_ipi_register fail %d", status);
		return -EINVAL;
	}

	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_INIT;
	out.venc_inst = (unsigned long)vcu->ctx->id;

	vcu_enc_set_pid(vcu);
	status = vcu_enc_send_msg(vcu, &out, sizeof(out));

	if (status) {
		mtk_vcodec_err(vcu, "AP_IPIMSG_ENC_INIT fail");
		return -EINVAL;
	}
	mtk_vcodec_debug_leave(vcu);

	return 0;
}

int vcu_enc_query_cap(struct venc_vcu_inst *vcu, unsigned int id, void *out)
{
	struct venc_ap_ipi_query_cap msg;
	int err = 0;

	if (sizeof(msg) > SHARE_BUF_SIZE) {
		mtk_vcodec_err(vcu, "venc_ap_ipi_query_cap cannot be large than %d",
					   SHARE_BUF_SIZE);
		return -EINVAL;
	}

	mtk_vcodec_debug(vcu, "+ id=%X", AP_IPIMSG_ENC_QUERY_CAP);
	vcu->dev = vcu_get_plat_device(vcu->ctx->dev->plat_dev);
	if (vcu->dev  == NULL) {
		mtk_vcodec_err(vcu, "vcu device in not ready");
		return -EPROBE_DEFER;
	}

	vcu->id = (vcu->id == IPI_VCU_INIT) ? IPI_VENC_COMMON : vcu->id;
	vcu->handler = vcu_enc_ipi_handler;

	err = vcu_ipi_register(vcu->dev,
		vcu->id, vcu->handler, NULL, vcu->ctx->dev);
	if (err != 0) {
		mtk_vcodec_err(vcu, "vcu_ipi_register fail status=%d", err);
		return err;
	}

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_ENC_QUERY_CAP;
	msg.id = id;
	vcu->pending_capability = id;
	msg.ap_inst_addr = (unsigned long)vcu->ctx->id;

	vcu_enc_set_pid(vcu);
	err = vcu_enc_send_msg(vcu, &msg, sizeof(msg));
	mtk_vcodec_debug(vcu, "- id=%X ret=%d", msg.msg_id, err);

	return err;
}

int vcu_enc_set_param(struct venc_vcu_inst *vcu,
					  enum venc_set_param_type id,
					  struct venc_enc_param *enc_param)
{
	struct venc_ap_ipi_msg_set_param out;

	mtk_vcodec_debug(vcu, "id %d ->", id);
	if (sizeof(out) > SHARE_BUF_SIZE) {
		mtk_vcodec_err(vcu, "venc_ap_ipi_msg_set_param cannot be large than %d",
					   SHARE_BUF_SIZE);
		return -EINVAL;
	}

	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_SET_PARAM;
	out.vcu_inst_addr = vcu->inst_addr;
	out.param_id = id;
	switch (id) {
	case VENC_SET_PARAM_ENC:
		out.data_item = 0;
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
		out.data_item = 0;
		break;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		out.data_item = 1;
		out.data[0] = enc_param->bitrate;
		break;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		out.data_item = 1;
		out.data[0] = enc_param->frm_rate;
		break;
	case VENC_SET_PARAM_GOP_SIZE:
		out.data_item = 1;
		out.data[0] = enc_param->gop_size;
		break;
	case VENC_SET_PARAM_INTRA_PERIOD:
		out.data_item = 1;
		out.data[0] = enc_param->intra_period;
		break;
	case VENC_SET_PARAM_SKIP_FRAME:
		out.data_item = 0;
		break;
	case VENC_SET_PARAM_PREPEND_HEADER:
		out.data_item = 0;
		break;
	case VENC_SET_PARAM_SCENARIO:
		out.data_item = 1;
		out.data[0] = enc_param->scenario;
		break;
	case VENC_SET_PARAM_NONREFP:
		out.data_item = 1;
		out.data[0] = enc_param->nonrefp;
		break;
	case VENC_SET_PARAM_NONREFPFREQ:
		out.data_item = 1;
		out.data[0] = enc_param->nonrefpfreq;
		break;
	case VENC_SET_PARAM_DETECTED_FRAMERATE:
		out.data_item = 1;
		out.data[0] = enc_param->detectframerate;
		break;
	case VENC_SET_PARAM_RFS_ON:
		out.data_item = 1;
		out.data[0] = enc_param->rfs;
		break;
	case VENC_SET_PARAM_PREPEND_SPSPPS_TO_IDR:
		out.data_item = 1;
		out.data[0] = enc_param->prependheader;
		break;
	case VENC_SET_PARAM_OPERATION_RATE:
		out.data_item = 1;
		out.data[0] = enc_param->operationrate;
		break;
	case VENC_SET_PARAM_BITRATE_MODE:
		out.data_item = 1;
		out.data[0] = enc_param->bitratemode;
		break;
	case VENC_SET_PARAM_ROI_ON:
		out.data_item = 1;
		out.data[0] = enc_param->roion;
		break;
	case VENC_SET_PARAM_HEIF_GRID_SIZE:
		out.data_item = 1;
		out.data[0] = enc_param->heif_grid_size;
		break;
	case VENC_SET_PARAM_COLOR_DESC:
		out.data_item = 0; // passed via vsi
		break;
	case VENC_SET_PARAM_SEC_MODE:
		out.data_item = 1;
		out.data[0] = enc_param->svp_mode;
		break;
	case VENC_SET_PARAM_TSVC:
		out.data_item = 1;
		out.data[0] = enc_param->tsvc;
		break;
	case VENC_SET_PARAM_ADJUST_MAX_QP:
		out.data_item = 1;
		out.data[0] = enc_param->max_qp;
		break;
	case VENC_SET_PARAM_ADJUST_MIN_QP:
		out.data_item = 1;
		out.data[0] = enc_param->min_qp;
		break;
	case VENC_SET_PARAM_ADJUST_I_P_QP_DELTA:
		out.data_item = 1;
		out.data[0] = enc_param->i_p_qp_delta;
		break;
	case VENC_SET_PARAM_ADJUST_FRAME_LEVEL_QP:
		out.data_item = 1;
		out.data[0] = enc_param->frame_level_qp;
		break;
	case VENC_SET_PARAM_MAX_REFP_NUM:
		out.data_item = 1;
		out.data[0] = enc_param->maxrefpnum;
		break;
	case VENC_SET_PARAM_REFP_DISTANCE:
		out.data_item = 1;
		out.data[0] = enc_param->refpdistance;
		break;
	case VENC_SET_PARAM_REFP_FRMNUM:
		out.data_item = 1;
		out.data[0] = enc_param->refpfrmnum;
		break;
	case VENC_SET_PARAM_ENABLE_DUMMY_NAL:
		out.data_item = 1;
		out.data[0] = enc_param->dummynal;
		break;
	default:
		mtk_vcodec_err(vcu, "id %d not supported", id);
		return -EINVAL;
	}

	if (vcu_enc_send_msg(vcu, &out, sizeof(out))) {
		mtk_vcodec_err(vcu,
			"AP_IPIMSG_ENC_SET_PARAM %d fail", id);
		return -EINVAL;
	}

	mtk_vcodec_debug(vcu, "id %d <-", id);

	return 0;
}

int vcu_enc_encode(struct venc_vcu_inst *vcu, unsigned int bs_mode,
				   struct venc_frm_buf *frm_buf,
				   struct mtk_vcodec_mem *bs_buf,
				   unsigned int *bs_size)
{

	struct venc_ap_ipi_msg_enc out;
	struct venc_vsi *vsi = (struct venc_vsi *)vcu->vsi;
	unsigned int i, ret;


	mtk_vcodec_debug(vcu, "bs_mode %d ->", bs_mode);

	if (sizeof(out) > SHARE_BUF_SIZE) {
		mtk_vcodec_err(vcu, "venc_ap_ipi_msg_enc cannot be large than %d",
					   SHARE_BUF_SIZE);
		return -EINVAL;
	}

 /* Opaque ROI/QP/metadata maps need their own complete mapped lifetime;
  * ordinary 8-bit camera encoding does not request those modes. */
 if (frm_buf && (frm_buf->has_meta || frm_buf->qpmap || frm_buf->roimap)) return -EOPNOTSUPP;
 ret = vcu->native_vsi_pin ? tb132fu_vcu_control_pin_live(vcu->native_vsi_pin) : -ESHUTDOWN;
 if (ret) return ret;
	ret = vcu_enc_set_ctx(vcu, frm_buf, bs_buf);
	if (ret) return ret;
	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_ENCODE;
	out.vcu_inst_addr = vcu->inst_addr;
	out.bs_mode = bs_mode;
	if (frm_buf) {
		out.fb_num_planes = frm_buf->num_planes;
		for (i = 0; i < frm_buf->num_planes; i++) {
			out.input_addr[i] =
				frm_buf->fb_addr[i].dma_addr;
			out.input_size[i] =
				frm_buf->fb_addr[i].size;
			out.input_fd[i] =
				tb132fu_venc_fd_number(vcu->ctx, frm_buf->fb_addr[i].dmabuf);
   if ((s32)out.input_fd[i] < 0) return (s32)out.input_fd[i];
			out.data_offset[i] =
				frm_buf->fb_addr[i].data_offset;
		}
		if (frm_buf->has_meta) {
			vsi->meta_fd =
				tb132fu_venc_fd_number(vcu->ctx, frm_buf->meta_dma);
   if ((s32)vsi->meta_fd < 0) return (s32)vsi->meta_fd;
			vsi->meta_size = sizeof(struct mtk_hdr_dynamic_info);
			vsi->meta_addr = frm_buf->meta_addr;
		} else {
			vsi->meta_fd = 0;
			vsi->meta_size = 0;
			vsi->meta_addr = 0;
		}

		if (frm_buf->qpmap != 0) {
			out.qpmap = frm_buf->qpmap;
		}

		mtk_vcodec_debug(vcu, " num_planes = %d input (dmabuf:%lx fd:%x), metafd %x metasize %d %llx",
			frm_buf->num_planes,
			(unsigned long)frm_buf->fb_addr[0].dmabuf,
			out.input_fd[0], vsi->meta_fd, vsi->meta_size,
			vsi->meta_addr);
	}

	if (bs_buf) {
		out.bs_addr = bs_buf->dma_addr;
		out.bs_size = bs_buf->size;
		out.bs_fd = tb132fu_venc_fd_number(vcu->ctx, bs_buf->dmabuf);
  if ((s32)out.bs_fd < 0) return (s32)out.bs_fd;
		mtk_vcodec_debug(vcu, " output (dma:%lx fd:%x)",
			(unsigned long)bs_buf->dmabuf,
			out.bs_fd);
	}

	mutex_lock(vcu->ctx_ipi_binding);
	ret = vcu_enc_send_msg(vcu, &out, sizeof(out));
	mutex_unlock(vcu->ctx_ipi_binding);

	if (ret)
		mtk_vcodec_err(vcu, "AP_IPIMSG_ENC_ENCODE %d fail %d", bs_mode, ret);

 /* Stable exports retire after checked DEINIT/native drain, not from a
  * successful transport return. Firmware and packet buffer pins are separate. */
 if (frm_buf && frm_buf->has_meta) dma_buf_put(frm_buf->meta_dma);

	mtk_vcodec_debug(vcu, "bs_mode %d size %d key_frm %d ret %d<-",
		bs_mode, vcu->bs_size, vcu->is_key_frm, ret);

	return ret;
}

int vcu_enc_deinit(struct venc_vcu_inst *vcu)
{
	struct venc_ap_ipi_msg_deinit out;
	int ret = 0;
	bool send_deinit;

	mtk_vcodec_debug_enter(vcu);

	if (sizeof(out) > SHARE_BUF_SIZE) {
		mtk_vcodec_err(vcu, "venc_ap_ipi_msg_deint cannot be large than %d",
					   SHARE_BUF_SIZE);
		return -EINVAL;
	}

	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_DEINIT;
	out.vcu_inst_addr = vcu->inst_addr;

	mutex_lock(vcu->ctx_ipi_binding);
	mutex_lock(&vcu->ctx->native_pm_lock);
	if (vcu->ctx->native_pm_lease[0] || vcu->ctx->native_pm_lease[1] ||
	    atomic_read(&vcu->ctx->native_packet_refs)) {
		mutex_unlock(&vcu->ctx->native_pm_lock);
		mutex_unlock(vcu->ctx_ipi_binding);
		return -EBUSY;
	}
	send_deinit = !vcu->deinit_acked || vcu->deinit_status;
	if (send_deinit) {
		vcu->deinit_pending = true;
		vcu->deinit_acked = false;
		vcu->deinit_status = -EINPROGRESS;
	}
	mutex_unlock(&vcu->ctx->native_pm_lock);
	if (send_deinit) ret = vcu_enc_send_msg(vcu, &out, sizeof(out));
	mutex_lock(&vcu->ctx->native_pm_lock);
	vcu->deinit_pending = false;
	if (!ret && (!vcu->deinit_acked || vcu->deinit_status))
		ret = vcu->deinit_acked ? vcu->deinit_status : -EPROTO;
	mutex_unlock(&vcu->ctx->native_pm_lock);
	if (!ret) ret = tb132fu_venc_firmware_drain(vcu->ctx);
	/* Without any encode publication, there is no curr_ctx/GCE slot to
	 * clear. Used firmware contexts require the real owner drain above. */
 if (!ret && vcu->ctx->native_fw_used) {
  ret = vcu_enc_clear_ctx(vcu);
  if (!ret) {
   mutex_lock(&vcu->ctx->native_pm_lock);
   vcu->ctx->native_fw_used = false;
   mutex_unlock(&vcu->ctx->native_pm_lock);
  }
 }
 if (!ret && vcu->native_vsi_pin) {
  ret = tb132fu_vcu_unpin_control_checked(&vcu->native_vsi_pin);
  if (!ret) vcu->vsi = NULL;
 }
	mutex_unlock(vcu->ctx_ipi_binding);
	current->flags &= ~PF_NOFREEZE;

	mtk_vcodec_debug_leave(vcu);

	return ret;
}

