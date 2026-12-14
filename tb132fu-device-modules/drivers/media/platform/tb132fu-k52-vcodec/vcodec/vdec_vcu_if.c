// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/fdtable.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <media/v4l2-mem2mem.h>
#include "tb132fu_k52_vcu_controls.h"
#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_buffer.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "vdec_ipi_msg.h"
#include "vdec_vcu_if.h"
#include "tb132fu_vdec_driver.h"
#include "tb132fu_vdec_io.h"
#include "vdec_drv_if.h"
#include "tb132fu_k52_vdec_fd.h"
#include "tb132fu_k52_vdec_native.h"
#include "tb132fu_k52_session.h"
#include <linux/timekeeping.h>
#include <linux/math64.h>

static int handle_init_ack_msg(struct vdec_vcu_inst *vcu, struct vdec_vcu_ipi_init_ack *msg)
{
 void *pointer = NULL;
 int ret;
 if (!vcu || !msg || !msg->vcu_inst_addr || vcu->native_vsi_pin || vcu->vsi)
  return -EPROTO;
 ret = tb132fu_vcu_pin_control(vcu->dev, vcu->native_daemon,
  msg->vcu_inst_addr, sizeof(struct vdec_vsi), &vcu->native_vsi_pin, &pointer);
 if (ret) return ret;
 vcu->vsi = pointer; vcu->inst_addr = msg->vcu_inst_addr;
 vcu->native_init_ack = true;
 return 0;
}

static int handle_query_cap_ack_msg(struct vdec_vcu_inst *vcu,
	struct vdec_vcu_ipi_query_cap_ack *msg)
{
	void *destination, *source = NULL;
 struct tb132fu_vcu_control_pin *pin = NULL;
 int ret;
	size_t length;

	if (!vcu || !vcu->capability_pending || msg->id != vcu->pending_capability ||
	    msg->status)
		return -EPROTO;
	switch (msg->id) {
	case GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		destination = mtk_vdec_formats;
		length = sizeof(struct mtk_video_fmt) * MTK_MAX_DEC_CODECS_SUPPORT;
		break;
	case GET_PARAM_CAPABILITY_FRAME_SIZES:
		destination = mtk_vdec_framesizes;
		length = sizeof(struct mtk_codec_framesizes) * MTK_MAX_DEC_CODECS_SUPPORT;
		break;
	default:
		return -EINVAL;
	}
	ret = tb132fu_vcu_pin_control(vcu->dev, vcu->native_daemon,
  msg->vcu_data_addr, length, &pin, &source);
 if (ret) return ret;
 ret = tb132fu_vcu_control_pin_live(pin);
 if (!ret) memcpy(destination, source, length);
 tb132fu_vcu_unpin_control(pin);
 return ret;
}

static void vdec_ipc_error(struct vdec_vcu_inst *vcu, int error)
{
 unsigned long flags;
 if (!error) return;
 if (error > 0) error = -EPROTO;
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 if (!vcu->native_first_error) vcu->native_first_error = error;
 if (vcu->native_pending && !vcu->native_pending_error) vcu->native_pending_error = error;
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
}

/* The deadline joins admitted CPU callbacks; it is not a renewed hardware
 * deadline. An uncertain join keeps the publication, sender and backing.
 */
#define VDEC_CALLBACK_DRAIN_MS 1000
static int vdec_callback_join_fail_locked(struct vdec_vcu_inst *vcu, int error)
{
 unsigned long flags;
 lockdep_assert_held(&vcu->native_callback_lock);
 if (error >= 0) error = -EUCLEAN;
 if (!vcu->native_callback_join_error)
  WRITE_ONCE(vcu->native_callback_join_error, error);
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 vcu->native_send_unknown = true;
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 vdec_ipc_error(vcu, error);
 wake_up_all(&vcu->native_callback_waitq);
 return vcu->native_callback_join_error;
}
static int vdec_callback_wait_begin_locked(struct vdec_vcu_inst *vcu)
{
 int ret;
 lockdep_assert_held(&vcu->native_callback_lock);
 if (vcu->native_callback_join_error)
  return vcu->native_callback_join_error;
 if (vcu->native_wait_callbacks == UINT_MAX)
  return vdec_callback_join_fail_locked(vcu, -EOVERFLOW);
 ret = tb132fu_vdec_wait_ipi_begin(vcu->ctx);
 if (ret) return vdec_callback_join_fail_locked(vcu, ret);
 WRITE_ONCE(vcu->native_wait_callbacks, vcu->native_wait_callbacks + 1);
 return 0;
}
static int vdec_callback_wait_end_locked(struct vdec_vcu_inst *vcu)
{
 lockdep_assert_held(&vcu->native_callback_lock);
 if (!vcu->native_wait_callbacks)
  return vdec_callback_join_fail_locked(vcu, -EUCLEAN);
 WRITE_ONCE(vcu->native_wait_callbacks, vcu->native_wait_callbacks - 1);
 wake_up_all(&vcu->native_callback_waitq);
 return 0;
}
/* Enter and return with the callback mutex held. Every sleep drops it so
 * sibling engine progress and the counted callback's final inverse can run.
 * One fixed deadline covers all wakeups; no stale count is fabricated away.
 */
static int vdec_callbacks_join_locked(struct vdec_vcu_inst *vcu, int first_error)
{
 unsigned long deadline = jiffies + msecs_to_jiffies(VDEC_CALLBACK_DRAIN_MS);
 unsigned long left;
 lockdep_assert_held(&vcu->native_callback_lock);
 for (;;) {
  if (vcu->native_callback_join_error)
   return vcu->native_callback_join_error;
  if (!vcu->native_wait_callbacks)
   return 0;
  if (time_after_eq(jiffies, deadline)) {
   if (first_error) vdec_ipc_error(vcu, first_error);
   return vdec_callback_join_fail_locked(vcu, -ETIMEDOUT);
  }
  left = deadline - jiffies;
  mutex_unlock(&vcu->native_callback_lock);
  wait_event_timeout(vcu->native_callback_waitq,
   !READ_ONCE(vcu->native_wait_callbacks) ||
   READ_ONCE(vcu->native_callback_join_error), left);
  mutex_lock(&vcu->native_callback_lock);
 }
}
static int vdec_forward_error(struct vdec_vcu_inst *vcu, u32 opcode)
{
 unsigned long flags;
 int ret;
 /* Actual inverse commands remain available after a failed forward job. */
 if (opcode == AP_IPIMSG_DEC_END || opcode == AP_IPIMSG_DEC_RESET ||
     opcode == AP_IPIMSG_DEC_DEINIT) return 0;
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 ret = vcu->native_first_error;
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 return ret;
}
static u32 vdec_expected_ack(u32 opcode)
{
 switch (opcode) {
 case AP_IPIMSG_DEC_INIT: return VCU_IPIMSG_DEC_INIT_ACK;
 case AP_IPIMSG_DEC_START: return VCU_IPIMSG_DEC_START_ACK;
 case AP_IPIMSG_DEC_END: return VCU_IPIMSG_DEC_END_ACK;
 case AP_IPIMSG_DEC_DEINIT: return VCU_IPIMSG_DEC_DEINIT_ACK;
 case AP_IPIMSG_DEC_RESET: return VCU_IPIMSG_DEC_RESET_ACK;
 case AP_IPIMSG_DEC_SET_PARAM: return VCU_IPIMSG_DEC_SET_PARAM_ACK;
 case AP_IPIMSG_DEC_QUERY_CAP: return VCU_IPIMSG_DEC_QUERY_CAP_ACK;
 default: return 0;
 }
}
static bool vdec_message_is_rpc(u32 message)
{
 return message >= VCU_IPIMSG_DEC_WAITISR && message <= VCU_IPIMSG_DEC_UNLOCK_LAT;
}
/* A clear VP9 MP4 can start with CodecPrivate alone. As for HEVC,
 * K52 consumes the prelude and waits for a sequence header. Accept only
 * the exact initial START result. A transport failure, an unsupported
 * stream or a mixed change mask must still fail. The negative codec
 * result stays attached to the submitted input until checked retirement.
 */
static bool vdec_need_sequence_result(struct vdec_vcu_inst *vcu, int status)
{
 struct vdec_vsi *vsi = vcu->vsi;

 if (status != -1 || vcu->ctx->state != MTK_STATE_INIT ||
     !vcu->native_vsi_pin || !vsi)
  return false;
 if (vcu->id != IPI_VDEC_H265 &&
     (vcu->id != IPI_VDEC_VP9 || vcu->ctx->dec_params.svp_mode))
  return false;

 return READ_ONCE(vsi->dec.vdec_changed_info) == VDEC_NEED_SEQ_HEADER;
}
static int vdec_pending_message(struct vdec_vcu_inst *vcu, u32 message)
{
 unsigned long flags;
 u32 opcode;
 bool pending, ack, completed;
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 pending = vcu->native_pending; opcode = vcu->native_pending_opcode;
 completed = vcu->native_ack_received;
 ack = message == vcu->native_expected_ack && !vcu->native_ack_received;
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 /* AP ACK completes the CPU message, not the asynchronous CORE/LAT job.
  * K52 hardware and the R409 trace both place CORE callbacks across START_ACK.
  * This callback already owns a referenced instance and IPI reader, so epoch
  * park cannot pass its real reader/barrier check while we wait or execute.
  * Permit only the engine RPCs to cross that ACK boundary. The unchanged
  * opcode policy below, live daemon/context/VSI checks, driver epoch/job
  * admission, deadline, IRQ and DMA retirement still authorize each operation.
  * An idle/foreign/poisoned engine is never admitted by this CPU classifier.
  */
 if ((!pending || completed) &&
     message != VCU_IPIMSG_DEC_WAITISR &&
     message != VCU_IPIMSG_DEC_LOCK_CORE &&
     message != VCU_IPIMSG_DEC_UNLOCK_CORE &&
     message != VCU_IPIMSG_DEC_LOCK_LAT &&
     message != VCU_IPIMSG_DEC_UNLOCK_LAT) return -ESTALE;
 if (ack) return 0;
 if (!vdec_message_is_rpc(message)) return -EPROTO;
 /* K52 user_lock_hw permits hardware requests during initialization and
  * parameter changes, before STREAMON. A CPU ACK grants none of those rights:
  * each authenticated LOCK still enters checked native resource admission.
  */
 if (opcode == AP_IPIMSG_DEC_INIT || opcode == AP_IPIMSG_DEC_SET_PARAM ||
     opcode == AP_IPIMSG_DEC_START || opcode == AP_IPIMSG_DEC_END ||
     opcode == AP_IPIMSG_DEC_RESET) return 0;
 if (opcode == AP_IPIMSG_DEC_DEINIT &&
     (message == VCU_IPIMSG_DEC_UNLOCK_CORE || message == VCU_IPIMSG_DEC_UNLOCK_LAT ||
      message == VCU_IPIMSG_DEC_PUT_FRAME_BUFFER)) return 0;
 return -EACCES;
}
static int vdec_callback_admission_locked(struct vdec_inst *inst,
 struct vdec_vcu_ipi_ack *msg, bool *authenticated)
{
 struct vdec_vcu_inst *vcu = &inst->vcu;
 int ret;
 lockdep_assert_held(&vcu->native_callback_lock);
 if (READ_ONCE(inst->native_sealed) ||
     vcu->native_context_generation != inst->ctx->native_context_generation)
  return -ESTALE;
 ret = tb132fu_venc_session_control(vcu->native_daemon);
 if (ret) return ret;
 *authenticated = true;
 return vdec_pending_message(vcu, msg->msg_id);
}

int tb132fu_vdec_buffer_fds_prepare(struct vdec_vcu_inst *vcu,
 struct mtk_vcodec_mem *bs, struct vdec_fb *fb)
{
 struct tb132fu_vdec_fd_lease **slot[VIDEO_MAX_PLANES + 2];
 struct dma_buf *buffer[VIDEO_MAX_PLANES + 2];
 struct tb132fu_vdec_buffer_owner *src = NULL, *dst = NULL;
 struct mtk_vcodec_ctx *ctx;
 unsigned int count = 0, i = 0, n;
 int number[VIDEO_MAX_PLANES + 2];
 bool replay_src = false;
 int ret = 0, inverse;
 if (!vcu || !vcu->ctx || (!bs && !fb)) return -EINVAL;
 ctx = vcu->ctx;
 /* Authenticate descriptor membership BEFORE dereferencing input fields. */
 if (bs) {
  src = tb132fu_vdec_buffer_by_descriptor(ctx, bs, NULL);
  if (IS_ERR(src)) return PTR_ERR(src);
  replay_src = tb132fu_vdec_buffer_replay_ready(src);
  if (!replay_src) {
   slot[count] = &src->native_bs_fd;
   buffer[count++] = src->bitstream.dmabuf;
  }
 }
 if (fb) {
  dst = tb132fu_vdec_buffer_by_descriptor(ctx, NULL, fb);
  if (IS_ERR(dst)) { ret = PTR_ERR(dst); dst = NULL; goto put; }
  for (i = 0; i < dst->planes; i++) {
   slot[count] = &dst->native_fb_fd[i];
   buffer[count++] = dst->frame.fb_base[i].dmabuf;
  }
  if (dst->general.buffer) {
   slot[count] = &dst->native_general_fd;
   buffer[count++] = dst->general.buffer;
  }
 }
 mutex_lock(&ctx->native_decoder_fd_lock);
 if (ctx->native_closing || ctx->native_decoder_cpu_retiring || !ctx->native_decoder_fds) {
  ret = -ESHUTDOWN; goto out;
 }
 if (src && replay_src) {
  /* This lease continues the same immutable packet. Never put it in the
   * new CAPTURE-install unwind array: a destination failure must preserve it. */
  ret = tb132fu_vdec_fd_number(ctx->native_decoder_fds, src->native_bs_fd);
  if (ret < 0) goto out;
  if (ret != src->bitstream.buf_fd || !tb132fu_vdec_buffer_replay_ready(src)) {
   ret = -ESTALE; goto out;
  }
  ret = 0;
 } else if (src) {
  ret = tb132fu_vdec_buffer_fd_attempt(src);
  if (ret) goto out;
 }
 if (dst) {
  ret = tb132fu_vdec_buffer_fd_attempt(dst);
  if (ret) goto out;
 }
 for (i = 0; i < count; i++)
  if (*slot[i]) {
   ret = -EBUSY;
   printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=fd_slot_live ret=%d ctx=%d slot=%u source=%u src_replay=%u src_state=%d dst_state=%d\n",ret,ctx->id,i,(unsigned int)(src && slot[i]==&src->native_bs_fd),(unsigned int)replay_src,src?(int)READ_ONCE(src->state):-1,dst?(int)READ_ONCE(dst->state):-1);
   goto out;
  }
 for (i = 0; i < count; i++) {
  ret = tb132fu_vdec_fd_install(ctx->native_decoder_fds, buffer[i], slot[i]);
  if (ret) goto unwind;
  number[i] = tb132fu_vdec_fd_number(ctx->native_decoder_fds, *slot[i]);
  if (number[i] < 0) { ret = number[i]; goto unwind; }
 }
 n = 0;
 if (src && !replay_src) src->bitstream.buf_fd = number[n++];
 if (dst) {
  for (i = 0; i < dst->planes; i++) dst->frame.fb_base[i].buf_fd = number[n++];
  dst->frame.general_buf_fd = dst->general.buffer ? number[n++] : -1;
 }
 goto out;
unwind:
 for (n = 0; n <= i; n++) {
  inverse = tb132fu_vdec_fd_retire(ctx->native_decoder_fds, slot[n]);
  if (inverse)
   dev_err(&ctx->dev->plat_dev->dev,
    "VDEC FD prepare error %d, inverse %d slot %u\n", ret, inverse, n);
 }
out:
 mutex_unlock(&ctx->native_decoder_fd_lock);
put:
 tb132fu_vdec_buffer_put(src);
 tb132fu_vdec_buffer_put(dst);
 return ret;
}





/*
 * This function runs in interrupt context and it means there's a IPI MSG
 * from VCU.
 */
int vcu_dec_ipi_handler(void *data, unsigned int len, void *priv)
{
 struct mtk_vcodec_dev *dev = priv;
 struct vdec_vcu_ipi_ack *msg = data;
 struct vdec_inst *inst = NULL, *candidate;
 struct vdec_vcu_inst *vcu;
 struct mtk_vcodec_ctx *temp_ctx;
 struct vdec_fb *pfb;
 struct vdec_vsi *vsi;
 u64 t_s, t_e;
 long timeout_jiff;
 unsigned long flags;
 int ret = 0, i;
 bool rpc, authenticated = false, callback_locked = false, ipi = false;
 bool engine_callback;
 bool engine_locked = false, wait_counted = false;
 unsigned int engine = 0;
 struct tb132fu_vdec_callback_ticket callback = {0};
 int inverse, callback_tail_error = 0;
 if (!dev || !data || len < sizeof(*msg) || len > SHARE_BUF_SIZE) return -EMSGSIZE;
 if (!msg->ap_inst_addr || msg->ap_inst_addr > INT_MAX) return -EOVERFLOW;
 if ((msg->msg_id == VCU_IPIMSG_DEC_INIT_ACK && len != sizeof(struct vdec_vcu_ipi_init_ack)) ||
     (msg->msg_id == VCU_IPIMSG_DEC_QUERY_CAP_ACK && len != sizeof(struct vdec_vcu_ipi_query_cap_ack)) ||
     (msg->msg_id != VCU_IPIMSG_DEC_INIT_ACK && msg->msg_id != VCU_IPIMSG_DEC_QUERY_CAP_ACK &&
      len != sizeof(*msg))) return -EMSGSIZE;
 /* Signed32 key is allocated once by native ctx_init. No pointer truncation,
  * PID-number auth, or raw instance borrowing after dropping ctx_mutex. */
 mutex_lock(&dev->ctx_mutex);
 list_for_each_entry(temp_ctx, &dev->ctx_list, list) {
  if (temp_ctx->id != (int)msg->ap_inst_addr || temp_ctx->native_decode_deinit_done) continue;
  candidate = (void *)temp_ctx->drv_handle;
  if (candidate && (candidate->ctx != temp_ctx || candidate->vcu.ctx != temp_ctx)) break;
  if (!candidate || !tb132fu_vdec_inst_get_locked(candidate)) break;
  inst = candidate; break;
 }
 mutex_unlock(&dev->ctx_mutex);
 if (!inst) return -ESTALE;
 vcu = &inst->vcu;
 rpc = vdec_message_is_rpc(msg->msg_id);
 engine_callback = (msg->msg_id == VCU_IPIMSG_DEC_WAITISR &&
   msg->status >= 0 && msg->status < MTK_VDEC_HW_NUM) ||
  (msg->status == 0 && (msg->msg_id == VCU_IPIMSG_DEC_LOCK_CORE ||
   msg->msg_id == VCU_IPIMSG_DEC_UNLOCK_CORE ||
   msg->msg_id == VCU_IPIMSG_DEC_LOCK_LAT ||
   msg->msg_id == VCU_IPIMSG_DEC_UNLOCK_LAT));
 if (engine_callback) {
  engine = msg->msg_id == VCU_IPIMSG_DEC_WAITISR ? msg->status :
   (msg->msg_id == VCU_IPIMSG_DEC_LOCK_LAT ||
    msg->msg_id == VCU_IPIMSG_DEC_UNLOCK_LAT ? MTK_VDEC_LAT : MTK_VDEC_CORE);
  /* Retain the instance under ctx_mutex, but own no IPI/callback mutex while
   * waiting for a park to finish. Only real LOCK can activate a clean epoch;
   * WAIT/UNLOCK must retain and recheck their original engine/job sequence. */
  ret = tb132fu_venc_session_control(vcu->native_daemon);
  if (ret) goto out;
  authenticated = true;
  ret = vdec_pending_message(vcu, msg->msg_id);
  if (ret) goto out;
  ret = tb132fu_vdec_driver_callback_enter(inst->ctx, inst, msg->msg_id,
   engine, &callback);
  if (ret) goto out;
  ipi = true; /* enter published the real IPI reader with its epoch ticket */
  /* Capture WAIT/UNLOCK's original job key BEFORE waiting for this mutex.
   * Otherwise an old queued request could silently bind to a successor IRQ.
   */
  mutex_lock(&vcu->native_engine_callback_lock[engine]);
  engine_locked = true;
 } else {
  if (!tb132fu_vdec_ipi_get(inst->ctx,
      msg->msg_id == VCU_IPIMSG_DEC_DEINIT_ACK ||
      msg->msg_id == VCU_IPIMSG_DEC_UNLOCK_CORE || msg->msg_id == VCU_IPIMSG_DEC_UNLOCK_LAT ||
      msg->msg_id == VCU_IPIMSG_DEC_START_ACK || msg->msg_id == VCU_IPIMSG_DEC_END_ACK ||
      msg->msg_id == VCU_IPIMSG_DEC_RESET_ACK || msg->msg_id == VCU_IPIMSG_DEC_PUT_FRAME_BUFFER)) {
   ret = -ESTALE; goto out;
  }
  ipi = true;
 }
 mutex_lock(&vcu->native_callback_lock); callback_locked = true;
 ret = vdec_callback_admission_locked(inst, msg, &authenticated);
 if (ret) goto out;
 if (msg->msg_id == VCU_IPIMSG_DEC_DEINIT_ACK) {
  /* ACK seals lookups before release_all. Its old mutex exclusion must
   * include waits whose IRQ sleep now permits sibling callback progress.
   */
  ret = vdec_callbacks_join_locked(vcu, 0);
  if (!ret)
   ret = vdec_callback_admission_locked(inst, msg, &authenticated);
  if (ret) goto out;
 }
 if (callback.active) {
  if (msg->msg_id != callback.message ||
      (msg->msg_id == VCU_IPIMSG_DEC_WAITISR && msg->status != callback.key.engine)) {
   ret = -ESTALE; goto out;
  }
  ret = tb132fu_vdec_driver_callback_check(&callback);
  if (ret) goto out;
 }
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 vcu->native_operation_reached = true; /* Exact authenticated protocol callback reached. */
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 if (READ_ONCE(inst->ctx->native_closing) && rpc &&
     msg->msg_id != VCU_IPIMSG_DEC_UNLOCK_CORE && msg->msg_id != VCU_IPIMSG_DEC_UNLOCK_LAT &&
     msg->msg_id != VCU_IPIMSG_DEC_PUT_FRAME_BUFFER) { ret = -ESHUTDOWN; goto out; }
 if (vcu->native_vsi_pin || msg->msg_id == VCU_IPIMSG_DEC_GET_FRAME_BUFFER ||
     msg->msg_id == VCU_IPIMSG_DEC_PUT_FRAME_BUFFER) {
  ret = tb132fu_vcu_control_pin_live(vcu->native_vsi_pin);
  if (ret) goto out;
 }
 if (msg->msg_id == VCU_IPIMSG_DEC_WAITISR &&
     (msg->status < 0 || msg->status >= MTK_VDEC_HW_NUM)) { ret = -EINVAL; goto out; }
	vsi = (struct vdec_vsi *)vcu->vsi;
	mtk_vcodec_debug(vcu, "+ id=%X status = %d\n",
		msg->msg_id, msg->status);

	if (vcu->abort) { ret = -ESHUTDOWN; goto out; }

	if (msg->msg_id == VCU_IPIMSG_DEC_WAITISR) {
  int completion_error;
  if (!callback.active || !engine_locked || callback.message != msg->msg_id ||
      callback.key.engine != engine || engine != msg->status) {
   ret = -ESTALE; goto out;
  }
  ret = vdec_callback_wait_begin_locked(vcu);
  if (ret) goto out;
  wait_counted = true;
  /* The engine mutex, exact job ticket, IPI/frontend and instance refs
   * survive this sleep. Only the shared CPU-callback mutex is released.
   * K52 permits the sibling engine and START_ACK to progress meanwhile.
   */
  mutex_unlock(&vcu->native_callback_lock);
		t_s = ktime_get_ns();
		ret = mtk_vcodec_wait_for_done_ctx(vcu->ctx,
			engine,
			MTK_INST_IRQ_RECEIVED,
			WAIT_INTR_TIMEOUT_MS);
		t_e = ktime_get_ns();
  mutex_lock(&vcu->native_callback_lock);
  /* This is completion of an admitted old job, not new forward admission.
   * Closing or a newer AP opcode alone cannot invalidate its real drain.
   */
  completion_error = READ_ONCE(inst->native_sealed) ||
   vcu->native_context_generation != inst->ctx->native_context_generation ?
   -ESTALE : tb132fu_venc_session_control(vcu->native_daemon);
  if (!completion_error)
   completion_error = tb132fu_vdec_driver_callback_check(&callback);
  if (!completion_error && vcu->native_vsi_pin)
   completion_error = tb132fu_vcu_control_pin_live(vcu->native_vsi_pin);
  if (!ret && completion_error) ret = completion_error;
		mtk_vcodec_perf_log("irq:%llu",
			div_u64(t_e - t_s, NSEC_PER_USEC));
		if (ret == -1 && engine == MTK_VDEC_CORE) {
			/* Legacy SMI dump provider is absent on this native route.
			 * Keep the real timeout; optional diagnostics cannot replace it.
			 */
			dev_err(&dev->plat_dev->dev, "VDEC CORE interrupt timeout\n");
		}
		msg->status = ret;
		ret = 1;
	} else if (msg->status == 0) {
		switch (msg->msg_id) {
		case VCU_IPIMSG_DEC_INIT_ACK:
			ret = handle_init_ack_msg(vcu, data);
   if (ret) { msg->status = ret; goto complete; }
			break;
		case VCU_IPIMSG_DEC_QUERY_CAP_ACK:
			ret = handle_query_cap_ack_msg(vcu, data);
			if (ret) {
				msg->status = ret;
								goto complete; /* Completed failing query, never a valid capability. */
			}
   vcu->native_query_complete = true;
			break;
		case VCU_IPIMSG_DEC_START_ACK:
		case VCU_IPIMSG_DEC_END_ACK:
		case VCU_IPIMSG_DEC_DEINIT_ACK:
		case VCU_IPIMSG_DEC_RESET_ACK:
		case VCU_IPIMSG_DEC_SET_PARAM_ACK:
			break;
		case VCU_IPIMSG_DEC_LOCK_LAT:
			msg->status = READ_ONCE(vcu->ctx->native_closing) ?
    tb132fu_vdec_driver_prepare_retirement(vcu->ctx, MTK_VDEC_LAT,
     (u64)WAIT_INTR_TIMEOUT_MS * NSEC_PER_MSEC, inst,
     READ_ONCE(vcu->native_pending_opcode)) :
    vdec_decode_prepare(vcu->ctx, MTK_VDEC_LAT);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_UNLOCK_LAT:
			msg->status = vdec_decode_unprepare(vcu->ctx, MTK_VDEC_LAT);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_LOCK_CORE:
			msg->status = READ_ONCE(vcu->ctx->native_closing) ?
    tb132fu_vdec_driver_prepare_retirement(vcu->ctx, MTK_VDEC_CORE,
     (u64)WAIT_INTR_TIMEOUT_MS * NSEC_PER_MSEC, inst,
     READ_ONCE(vcu->native_pending_opcode)) :
    vdec_decode_prepare(vcu->ctx, MTK_VDEC_CORE);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_UNLOCK_CORE:
			msg->status = vdec_decode_unprepare(vcu->ctx, MTK_VDEC_CORE);
			ret = 1;
			break;
		case VCU_IPIMSG_DEC_GET_FRAME_BUFFER:
			mtk_vcodec_debug(vcu, "+ try get fm form rdy q size=%d\n",
				v4l2_m2m_num_dst_bufs_ready(vcu->ctx->m2m_ctx));

			/* Keep an already-acquired frame's ordinary authenticated handoff.
			 * Once ABORT is observed, acquire no new frame for this START;
			 * reply through the existing NULL/index-0xff protocol below.
			 */
			pfb = READ_ONCE(vcu->ctx->state) == MTK_STATE_ABORT ?
				NULL : mtk_vcodec_get_fb(vcu->ctx);
			timeout_jiff = msecs_to_jiffies(1000);
			/* 1s timeout */
			while (pfb == NULL) {
				if (READ_ONCE(vcu->ctx->state) == MTK_STATE_ABORT)
					break;
				ret = wait_event_interruptible_timeout(
					vcu->ctx->fm_wq,
					 v4l2_m2m_num_dst_bufs_ready(
						 vcu->ctx->m2m_ctx) > 0 ||
					 READ_ONCE(vcu->ctx->state) == MTK_STATE_FLUSH ||
					 READ_ONCE(vcu->ctx->state) == MTK_STATE_ABORT,
					 timeout_jiff);
				if (ret < 0) { msg->status = ret; goto complete; }
				if (READ_ONCE(vcu->ctx->state) == MTK_STATE_ABORT)
					break;
				pfb = mtk_vcodec_get_fb(vcu->ctx);
				if (vcu->ctx->state == MTK_STATE_FLUSH)
					mtk_vcodec_debug(vcu, "get fm fail: state == FLUSH (pfb=0x%p)\n",
						pfb);
				else if (ret == 0)
					mtk_vcodec_debug(vcu, "get fm fail: timeout (pfb=0x%p)\n",
						pfb);
				else if (pfb == NULL)
					mtk_vcodec_debug(vcu, "get fm fail: unknown (ret = %d)\n",
						ret);

				if (vcu->ctx->state == MTK_STATE_FLUSH ||
					ret <= 0 || pfb == NULL)
					break;
			}
			mtk_vcodec_debug(vcu, "- wait get fm pfb=0x%p\n", pfb);

			ret = tb132fu_venc_session_control(vcu->native_daemon);
   if (!ret) ret = tb132fu_vcu_control_pin_live(vcu->native_vsi_pin);
   if (ret) { msg->status = ret; goto complete; }
   vsi->dec.vdec_fb_va = (u64)0;
			if (pfb != NULL) {
				ret = tb132fu_vdec_buffer_fds_prepare(vcu, NULL, pfb);
				if (!ret) ret = tb132fu_vdec_vcu_submit_frame(vcu->ctx, pfb);
				if (ret) {
					vcu->abort = true;
					vcu->ctx->state = MTK_STATE_ABORT;
					msg->status = ret;
					ret = 1; goto complete; /* Actual RPC error, preserve both refs. */
				}
				vsi->dec.vdec_fb_va = (u64)(pfb->index + 1);
				vsi->dec.index = pfb->index;
				for (i = 0; i < pfb->num_planes; i++) {
					vsi->dec.fb_dma[i] = pfb->fb_base[i].dma_addr;
					vsi->dec.fb_fd[i] = pfb->fb_base[i].buf_fd;
				}
				vsi->general_buf_dma = pfb->dma_general_buf ? pfb->dma_general_addr : 0;
				vsi->general_buf_fd = pfb->general_buf_fd;
				vsi->general_buf_size = pfb->dma_general_buf ? pfb->dma_general_buf->size : 0;
			} else {
				vsi->dec.index = 0xFF;
				mtk_vcodec_err(vcu, "Cannot get frame buffer from V4l2\n");
			}
			mtk_vcodec_debug(vcu, "+ FB y_fd=%llx c_fd=%llx BS fd=0x%llx index:%d vdec_fb_va:%llx,dma_addr(%llx,%llx)",
				vsi->dec.fb_fd[0], vsi->dec.fb_fd[1],
				vsi->dec.bs_fd, vsi->dec.index,
				vsi->dec.vdec_fb_va,
				vsi->dec.fb_dma[0], vsi->dec.fb_dma[1]);

			ret = 1;
			break;
		case VCU_IPIMSG_DEC_PUT_FRAME_BUFFER:
			mtk_vdec_put_fb(vcu->ctx, msg->msg_id);
			ret = 1;
			break;
		default:
			mtk_vcodec_err(vcu, "invalid msg=%X", msg->msg_id);
			ret = -EPROTO;
			break;
		}
	}

complete:
 if (ret < 0 && !msg->status) msg->status = ret;
 if (!rpc && msg->status > 0) msg->status = -EPROTO;
 if (msg->status < 0 && !(ret == 0 && !rpc &&
     msg->msg_id == VCU_IPIMSG_DEC_START_ACK &&
     vdec_need_sequence_result(vcu, msg->status)))
  vdec_ipc_error(vcu, msg->status);
 if (!rpc) {
  spin_lock_irqsave(&vcu->native_state_lock, flags);
  if (msg->msg_id == VCU_IPIMSG_DEC_DEINIT_ACK && vcu->native_pending_error)
   msg->status = vcu->native_pending_error;
  vcu->native_ack_received = true;
  vcu->native_operation_reached = true; /* Authenticated exact operation ACK. */
  vcu->failure = vcu->native_pending_error ?: msg->status;
  vcu->signaled = 1;
  spin_unlock_irqrestore(&vcu->native_state_lock, flags);
  if (msg->msg_id == VCU_IPIMSG_DEC_DEINIT_ACK && !msg->status) {
   mutex_lock(&dev->ctx_mutex);
   inst->native_sealed = true; vcu->native_deinit_ack = true;
   mutex_lock(&inst->ctx->native_pm_lock);
   inst->ctx->native_ipi_draining = true; /* Final all-reader seal, after this reader got. */
   mutex_unlock(&inst->ctx->native_pm_lock);
   mutex_unlock(&dev->ctx_mutex);
  }
  ret = 0; /* Transport ACK carries failure; never relabel as decode success. */
 } else ret = 1;
out:
 if (ret < 0 && authenticated) vdec_ipc_error(vcu, ret);
 if (callback_locked) mutex_unlock(&vcu->native_callback_lock);
 if (engine_locked) mutex_unlock(&vcu->native_engine_callback_lock[engine]);
 if (ipi) {
  if (wait_counted) {
   inverse = tb132fu_vdec_wait_ipi_put(inst->ctx);
   if (inverse) {
    callback_tail_error = inverse;
    if (authenticated) vdec_ipc_error(vcu, inverse);
    if (ret >= 0) {
     if (!msg->status) msg->status = inverse;
     ret = 1;
    }
   }
  } else tb132fu_vdec_ipi_put(inst->ctx);
 }
 if (callback.active) {
  inverse = tb132fu_vdec_driver_callback_leave(&callback);
  if (inverse) {
   if (!callback_tail_error) callback_tail_error = inverse;
   if (authenticated) vdec_ipc_error(vcu, inverse);
   if (ret >= 0) {
    if (!msg->status) msg->status = inverse;
    ret = 1; /* Real engine RPC failure, never fake retirement. */
   }
  }
 }
 if (wait_counted) {
  /* Publish any real callback-leave error before waking the sender/DEINIT
   * join. The instance reference remains alive until this final count put.
   */
  mutex_lock(&vcu->native_callback_lock);
  if (callback_tail_error)
   vdec_callback_join_fail_locked(vcu, callback_tail_error);
  inverse = vdec_callback_wait_end_locked(vcu);
  mutex_unlock(&vcu->native_callback_lock);
  if (inverse && ret >= 0) {
   if (!msg->status) msg->status = inverse;
   ret = 1;
  }
 }
 tb132fu_vdec_inst_put(inst);
 return ret;
}

/* Real START/DEINIT callers also hold the provider's shared VCU_VDEC
 * ctx_ipi_binding. Activation and final park MUST be outside that mutex:
 * it protects vcu_set_codec_ctx publication and belongs in the real barrier. */
static int vdec_epoch_enter(struct vdec_vcu_inst *vcu, u32 opcode,
 struct tb132fu_vdec_sender_ticket *ticket)
{
 struct vdec_inst *owner;
 if(!vcu || !vcu->ctx || !vdec_expected_ack(opcode)) return -EINVAL;
 if(opcode==AP_IPIMSG_DEC_QUERY_CAP) return 0;
 owner=container_of(vcu,struct vdec_inst,vcu); /* sender owns instance ref */
 return tb132fu_vdec_driver_sender_enter(vcu->ctx,owner,opcode,ticket);
}
static int vdec_epoch_leave(struct vdec_vcu_inst *vcu,u32 opcode,int first,
 struct tb132fu_vdec_sender_ticket *ticket)
{
 struct vdec_inst *owner=container_of(vcu,struct vdec_inst,vcu);
 bool retiring=READ_ONCE(vcu->ctx->native_closing) &&
  (opcode==AP_IPIMSG_DEC_DEINIT || opcode==AP_IPIMSG_DEC_END ||
   opcode==AP_IPIMSG_DEC_RESET);
 int park,end;
 if(opcode==AP_IPIMSG_DEC_QUERY_CAP) return first;
 /* A failed CPU join is not an idle/retired epoch. Its real sender and
  * publication retain the instance and backing; no speculative park/free.
  */
 if (READ_ONCE(vcu->native_callback_join_error))
  return first ?: READ_ONCE(vcu->native_callback_join_error);
 end=tb132fu_vdec_io_sender_end(ticket);
 if(end) return first?first:end; /* unknown ticket retains epoch; never park through it */
 park=retiring ? tb132fu_vdec_driver_retirement_end(vcu->ctx,owner,opcode) :
  tb132fu_vdec_driver_park(vcu->ctx);
 /* Busy is explicitly deferred, not completed idle. The bounded referenced
  * worker distinguishes real active/new work from no-progress reader drain. */
 if(!first && park && park!=-EAGAIN && park!=-EBUSY) first=park;
 return first;
}
bool tb132fu_vdec_query_unpublished_clean(struct vdec_vcu_inst *vcu)
{
 return vcu && vcu->native_temporary_query &&
  vcu->native_query_never_published && vcu->native_send_entered &&
  vcu->native_pending_opcode == AP_IPIMSG_DEC_QUERY_CAP &&
  vcu->native_expected_ack == VCU_IPIMSG_DEC_QUERY_CAP_ACK &&
  vcu->native_first_error < 0 && !vcu->native_pending &&
  !vcu->native_send_unknown && !vcu->native_ack_received &&
  !vcu->native_pending_error && !vcu->native_operation_reached &&
  !vcu->native_init_ack && !vcu->native_deinit_ack &&
  !vcu->native_query_complete && !vcu->native_vsi_pin &&
  !vcu->vsi && !vcu->inst_addr && !vcu->capability_pending;
}

static int vcodec_vcu_send_msg(struct vdec_vcu_inst *vcu, void *msg, int len,
 bool own_epoch,struct tb132fu_vdec_sender_ticket *outer_ticket,
 struct tb132fu_vdec_start_result *start_result)
{
 unsigned long flags;
 u32 opcode, expected;
 int err, first;
 bool hardware,bound=false,published=false,overlap_start=false;
 bool pristine_query = false;
 enum tb132fu_vcu_send_outcome outcome = TB132FU_VCU_SEND_UNKNOWN;
 int inverse;struct tb132fu_vdec_vcu_record *record=NULL;
 struct tb132fu_vdec_sender_ticket ticket={0};
 struct tb132fu_vdec_sender_ticket *selected_ticket=own_epoch?&ticket:outer_ticket;
 if (!vcu || !vcu->ctx || !msg || len < sizeof(u32) || len > SHARE_BUF_SIZE) return -EINVAL;
 opcode = *(u32 *)msg; expected = vdec_expected_ack(opcode);
 if (!expected) return -EINVAL;
 hardware = own_epoch && opcode != AP_IPIMSG_DEC_QUERY_CAP;
 if (hardware) {
  err = vdec_epoch_enter(vcu,opcode,&ticket);
  if (err) { vdec_ipc_error(vcu,err); return err; }
  err=tb132fu_vdec_vcu_prepare(vcu->ctx,NULL,NULL,&ticket,&record);
  if(err) return vdec_epoch_leave(vcu,opcode,err,&ticket);
  mutex_lock(vcu->ctx_ipi_binding);bound=true;
  err=tb132fu_vdec_vcu_publish(vcu->dev,record);
  if(err) goto outer_out;
  published=true;
 }
 mutex_lock(&vcu->native_ipc_lock);
 err = vdec_forward_error(vcu, opcode);
 if (err) goto out;
 if (READ_ONCE(vcu->ctx->native_closing) && opcode != AP_IPIMSG_DEC_DEINIT &&
     opcode != AP_IPIMSG_DEC_END && opcode != AP_IPIMSG_DEC_RESET) { err = -ESHUTDOWN; goto out; }
 if (vcu->abort || vcu->native_send_unknown || vcu->native_deinit_ack) { err = -ESHUTDOWN; goto out; }
 err = tb132fu_vcu_session_owner_control(vcu->native_daemon);
 if (err) goto out;
 if (vcu->native_context_generation != vcu->ctx->native_context_generation) { err = -ESTALE; goto out; }
 if (opcode != AP_IPIMSG_DEC_INIT && opcode != AP_IPIMSG_DEC_QUERY_CAP) {
  err = tb132fu_vcu_control_pin_live(vcu->native_vsi_pin);
  if (err) goto out;
 }
 if(opcode!=AP_IPIMSG_DEC_QUERY_CAP) {
  err=tb132fu_vdec_io_sender_check(selected_ticket);
  if(err) goto out;
 }
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 /* A late engine error may arrive after the earlier admission check.
  * Never erase it while publishing a new pending CPU transaction.
  * Actual inverse commands can drain a failed, otherwise known context.
  */
 if (vcu->native_send_unknown || vcu->native_deinit_ack || READ_ONCE(vcu->abort) ||
     (vcu->native_first_error && opcode != AP_IPIMSG_DEC_END &&
      opcode != AP_IPIMSG_DEC_RESET && opcode != AP_IPIMSG_DEC_DEINIT)) {
  err = vcu->native_first_error ?: -ESHUTDOWN;
  spin_unlock_irqrestore(&vcu->native_state_lock, flags);
  goto out;
 }
 if (vcu->native_pending) {
  spin_unlock_irqrestore(&vcu->native_state_lock, flags); err = -EBUSY;
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=IPC_pending ret=%d ctx=%d op=0x%x\n",err,vcu->ctx->id,opcode);
  goto out;
 }
 pristine_query = opcode == AP_IPIMSG_DEC_QUERY_CAP &&
  vcu->native_temporary_query && !vcu->native_send_entered &&
  !vcu->native_ack_received && !vcu->native_operation_reached &&
  !vcu->native_init_ack && !vcu->native_deinit_ack &&
  !vcu->native_query_complete && !vcu->native_first_error &&
  !vcu->native_pending_error && !vcu->native_vsi_pin &&
  !vcu->vsi && !vcu->inst_addr;
 vcu->native_query_never_published = false;
 vcu->native_pending = true; vcu->native_pending_opcode = opcode;
 vcu->native_expected_ack = expected; vcu->native_pending_error = 0;
 vcu->native_ack_received = false; vcu->native_operation_reached = false;
 vcu->failure = 0; vcu->signaled = 0;
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 mutex_lock(&vcu->ctx->native_pm_lock);
 pristine_query = pristine_query && !vcu->ctx->native_fw_used &&
  !vcu->ctx->native_ipi_readers && !vcu->ctx->native_fw_buffers &&
  !atomic_read(&vcu->ctx->native_packet_refs);
 vcu->ctx->native_fw_used = true; /* Possible firmware reference, not job permission. */
 mutex_unlock(&vcu->ctx->native_pm_lock);
 vcu->native_send_entered = true; /* Transport entered; publication may be ambiguous. */
 err = tb132fu_vcu_ipi_send(vcu->dev, vcu->id, msg, len,
  vcu->ctx->dev, &outcome);
 if (start_result) start_result->transport_error = err;
 /* The CPU START_ACK and an admitted CORE IRQ wait have different owners.
  * Exact AV1 success may publish CPU completion while the immutable job and
  * backing references continue. AP-record borrowers still drain in clear;
  * no FREE, rearm, FD or DMA retirement follows from this ACK alone.
  * Failed/header-retry and all non-START operations retain the joined path.
  */
 mutex_lock(&vcu->native_callback_lock);
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 overlap_start = opcode == AP_IPIMSG_DEC_START && start_result && !err &&
  vcu->ctx->q_data[MTK_Q_DATA_SRC].fmt &&
  vcu->ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_AV1 &&
  vcu->native_pending && vcu->native_pending_opcode == AP_IPIMSG_DEC_START &&
  vcu->native_expected_ack == VCU_IPIMSG_DEC_START_ACK &&
  vcu->native_ack_received && vcu->native_operation_reached &&
  !vcu->failure && !vcu->native_pending_error && !vcu->native_first_error &&
  !vcu->native_callback_join_error && !vcu->native_send_unknown &&
  !vcu->native_deinit_ack && !READ_ONCE(vcu->abort);
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 inverse = overlap_start ? 0 : vdec_callbacks_join_locked(vcu, err);
 if (inverse) {
  if (start_result && !start_result->tail_error)
   start_result->tail_error = inverse;
  if (!err) err = inverse;
  mutex_unlock(&vcu->native_callback_lock);
  goto out; /* pending/publication/sender stay retained, not completed */
 }
 spin_lock_irqsave(&vcu->native_state_lock, flags);
 first = vcu->native_pending_error;
 if (!first && opcode == AP_IPIMSG_DEC_START) first = vcu->native_first_error;
 if (!first && err) first = err;
 if (!first && !vcu->native_ack_received) first = -EPROTO;
 if (!first && vcu->failure) first = vcu->failure;
 vcu->native_query_never_published = pristine_query && err < 0 &&
  outcome == TB132FU_VCU_SEND_NOT_PUBLISHED &&
  !vcu->native_ack_received && !vcu->native_pending_error &&
  !vcu->native_operation_reached && !vcu->native_init_ack &&
  !vcu->native_deinit_ack && !vcu->native_query_complete &&
  !vcu->failure && !vcu->signaled && !vcu->native_vsi_pin &&
  !vcu->vsi && !vcu->inst_addr;
 vcu->native_pending = false;
 vcu->native_send_unknown = !vcu->native_query_never_published &&
  (err != 0 || !vcu->native_ack_received ||
  (first && (opcode == AP_IPIMSG_DEC_INIT || opcode == AP_IPIMSG_DEC_DEINIT ||
             opcode == AP_IPIMSG_DEC_QUERY_CAP)));
 if (start_result) {
  start_result->codec_status = vcu->failure;
  start_result->matched_ack = opcode == AP_IPIMSG_DEC_START &&
   vcu->native_expected_ack == VCU_IPIMSG_DEC_START_ACK &&
   vcu->native_ack_received && vcu->native_operation_reached &&
   !vcu->native_pending_error && !vcu->native_first_error &&
   !vcu->native_send_unknown && !err;
  start_result->known_need_sequence = start_result->matched_ack &&
   vdec_need_sequence_result(vcu, vcu->failure);
 }
 spin_unlock_irqrestore(&vcu->native_state_lock, flags);
 mutex_unlock(&vcu->native_callback_lock);
 err = first;
 if (!err || (start_result && start_result->known_need_sequence)) {
  int owner_error = tb132fu_vcu_session_owner_control(vcu->native_daemon);
  if (owner_error) {
   if (start_result) start_result->tail_error = owner_error;
   vdec_ipc_error(vcu, owner_error);
   if (!err) err = owner_error;
  }
 }
out:
 mutex_unlock(&vcu->native_ipc_lock);
outer_out:
 if(hardware) {
  if(published) {
   inverse=READ_ONCE(vcu->native_callback_join_error);
   if(!inverse) inverse=tb132fu_vdec_vcu_clear(vcu->dev,vcu->ctx);
   if(!err) err=inverse;
  }
  if(bound) mutex_unlock(vcu->ctx_ipi_binding);
  tb132fu_vdec_vcu_record_put(record);
 }
 if (err && !(start_result && start_result->matched_ack &&
     start_result->known_need_sequence && !start_result->transport_error &&
     !start_result->tail_error)) vdec_ipc_error(vcu, err);
 /* Record clear + shared binding/callback/pending all end before ticket and park. */
 if(hardware) err=vdec_epoch_leave(vcu,opcode,err,&ticket);
 return err;
}

static int vcodec_send_ap_ipi(struct vdec_vcu_inst *vcu, unsigned int msg_id,
 bool own_epoch,struct tb132fu_vdec_sender_ticket *outer_ticket)
{
	struct vdec_ap_ipi_cmd msg;
	int err = 0;

	mtk_vcodec_debug(vcu, "+ id=%X", msg_id);

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = msg_id;
	msg.vcu_inst_addr = vcu->inst_addr;

	err = vcodec_vcu_send_msg(vcu, &msg, sizeof(msg), own_epoch,outer_ticket,NULL);
	mtk_vcodec_debug(vcu, "- id=%X ret=%d", msg_id, err);
	return err;
}

void vcu_dec_set_pid(struct vdec_vcu_inst *vcu)
{
 /* Compatibility diagnostic only; immutable native_daemon is authoritative. */
 if (vcu) vcu->daemon_pid = -1;
}

int vcu_dec_set_ctx(struct vdec_vcu_inst *vcu,
 struct mtk_vcodec_mem *bs, struct vdec_fb *fb)
{
 struct tb132fu_vdec_buffer_owner *src = NULL, *dst = NULL;
 int ret = 0;
 if (!vcu || !vcu->ctx) return -EINVAL;
 if (bs) {
  src = tb132fu_vdec_buffer_by_descriptor(vcu->ctx, bs, NULL);
  if (IS_ERR(src)) return PTR_ERR(src);
 }
 if (fb) {
  dst = tb132fu_vdec_buffer_by_descriptor(vcu->ctx, NULL, fb);
  if (IS_ERR(dst)) { ret = PTR_ERR(dst); dst = NULL; goto out; }
 }
 ret = vcu_set_codec_ctx(vcu->dev, vcu->ctx, src ? src->vb : NULL,
  dst ? dst->vb : NULL, VCU_VDEC);
out:
 tb132fu_vdec_buffer_put(dst);
 tb132fu_vdec_buffer_put(src);
 return ret;
}

int vcu_dec_clear_ctx(struct vdec_vcu_inst *vcu)
{
	int err = 0;

	err = vcu_clear_codec_ctx(vcu->dev,
		(void *)vcu->ctx, VCU_VDEC);

	return err;
}

int vcu_dec_init(struct vdec_vcu_inst *vcu)
{
	struct vdec_ap_ipi_init msg;
	struct vdec_inst *inst = container_of(vcu, struct vdec_inst, vcu);
	int err;

	mtk_vcodec_debug_enter(vcu);

	init_waitqueue_head(&vcu->wq);
	vcu->signaled = 0;
	vcu->failure = 0;
	vcu_get_ctx_ipi_binding_lock(vcu->dev, &vcu->ctx_ipi_binding, VCU_VDEC);

	err = vcu_ipi_register(vcu->dev,
		vcu->id, vcu->handler, NULL, vcu->ctx->dev);
	if (err != 0) {
		mtk_vcodec_err(vcu, "vcu_ipi_register fail status=%d", err);
		return err;
	}

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_INIT;
	msg.ap_inst_addr = (unsigned long)vcu->ctx->id;

	if (vcu->ctx->dec_params.svp_mode)
		msg.reserved = vcu->ctx->dec_params.svp_mode;

	mtk_vcodec_debug(vcu, "vdec_inst=%p svp_mode=%d", vcu, msg.reserved);

	vcu_dec_set_pid(vcu);

 err=tb132fu_vdec_io_bind_instance(vcu->ctx,
  container_of(vcu,struct vdec_inst,vcu));
 if(err) return err;

 inst->native_advisory_profile = TB132FU_VDEC_HINT_NONE;
 if (!msg.reserved) {
  if (vcu->id == IPI_VDEC_VP9)
   inst->native_advisory_profile = TB132FU_VDEC_HINT_VP9;
  else if (vcu->id == IPI_VDEC_AV1)
   inst->native_advisory_profile = TB132FU_VDEC_HINT_AV1;
 }
	err = vcodec_vcu_send_msg(vcu, (void *)&msg, sizeof(msg), true,NULL,NULL);

	mtk_vcodec_debug(vcu, "- ret=%d", err);
	return err;
}

int vcu_dec_start(struct vdec_vcu_inst *vcu,
	unsigned int *data, unsigned int len,
	struct mtk_vcodec_mem *bs, struct vdec_fb *fb,
 struct tb132fu_vdec_start_result *result)
{
	struct vdec_ap_ipi_dec_start msg;
	int i;
 int err = 0,inverse,tail;
 bool published=false;
 struct tb132fu_vdec_sender_ticket ticket={0};
 struct tb132fu_vdec_vcu_record *record=NULL;
 if (!vcu || !result || (len && !data) || len > ARRAY_SIZE(msg.data)) return -EINVAL;
 memset(result, 0, sizeof(*result));

 mtk_vcodec_debug_enter(vcu);

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_START;
	msg.vcu_inst_addr = vcu->inst_addr;

	for (i = 0; i < len; i++)
		msg.data[i] = data[i];

 err=vdec_epoch_enter(vcu,AP_IPIMSG_DEC_START,&ticket);
 if(err) return err;
 result->serial = ticket.serial;
 result->epoch = ticket.epoch;
 err=tb132fu_vdec_buffers_bind_start(vcu->ctx,bs,fb,ticket.serial,ticket.epoch);
 if(err) return vdec_epoch_leave(vcu,AP_IPIMSG_DEC_START,err,&ticket);
 err=tb132fu_vdec_vcu_prepare(vcu->ctx,bs,fb,&ticket,&record);
 if(err) return vdec_epoch_leave(vcu,AP_IPIMSG_DEC_START,err,&ticket);
	mutex_lock(vcu->ctx_ipi_binding);
 err=tb132fu_vdec_vcu_publish(vcu->dev,record);
 published=!err;
 if(!err) err=vcodec_vcu_send_msg(vcu,(void *)&msg,sizeof(msg),false,&ticket,result);
 if(published) {
  inverse=READ_ONCE(vcu->native_callback_join_error);
  if(!inverse) inverse=tb132fu_vdec_vcu_clear(vcu->dev,vcu->ctx);
 }
 else inverse=0; /* failed publish never removes another retained record */
 if (inverse && !result->tail_error) result->tail_error = inverse;
 if(!err && inverse) err=inverse;
	mutex_unlock(vcu->ctx_ipi_binding);
 tb132fu_vdec_vcu_record_put(record);
 /* Keep the original codec result and the inverse independently. Passing
  * codec -1 as 'first' would hide a failed sender/park behind that result. */
 tail=vdec_epoch_leave(vcu,AP_IPIMSG_DEC_START,0,&ticket);
 if (tail && !result->tail_error) result->tail_error = tail;
 if (!err) err=tail;
 if (result->matched_ack && !result->transport_error && !result->tail_error &&
     (!result->codec_status || result->known_need_sequence)) {
  inverse=tb132fu_vdec_buffers_complete_start(vcu->ctx,result->serial,
   result->epoch,result->codec_status);
  if (inverse) {
   result->tail_error=inverse;
   if (!err) err=inverse;
  }
 }
 if (result->tail_error) vdec_ipc_error(vcu, result->tail_error);
	mtk_vcodec_debug(vcu, "- ret=%d", err);
	return err;
}

int vcu_dec_end(struct vdec_vcu_inst *vcu)
{
	return vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_END, true,NULL);
}

int vcu_dec_deinit(struct vdec_vcu_inst *vcu)
{
 int err,inverse;bool published=false;
 struct tb132fu_vdec_sender_ticket ticket={0};
 struct tb132fu_vdec_vcu_record *record=NULL;
 if(!vcu || !vcu->ctx_ipi_binding) return -EINVAL;
 err=vdec_epoch_enter(vcu,AP_IPIMSG_DEC_DEINIT,&ticket);if(err) return err;
 err=tb132fu_vdec_vcu_prepare(vcu->ctx,NULL,NULL,&ticket,&record);
 if(err) return vdec_epoch_leave(vcu,AP_IPIMSG_DEC_DEINIT,err,&ticket);
 mutex_lock(vcu->ctx_ipi_binding);
 err=tb132fu_vdec_vcu_publish(vcu->dev,record);published=!err;
 if(!err) err=vcodec_send_ap_ipi(vcu,AP_IPIMSG_DEC_DEINIT,false,&ticket);
 if(published) {
  inverse=READ_ONCE(vcu->native_callback_join_error);
  if(!inverse) inverse=tb132fu_vdec_vcu_clear(vcu->dev,vcu->ctx);
  if(!err) err=inverse;
 }
 mutex_unlock(vcu->ctx_ipi_binding);
 tb132fu_vdec_vcu_record_put(record);
 return vdec_epoch_leave(vcu,AP_IPIMSG_DEC_DEINIT,err,&ticket);
}

int vcu_dec_reset(struct vdec_vcu_inst *vcu)
{
	return vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_RESET, true,NULL);
}

int vcu_dec_query_cap(struct vdec_vcu_inst *vcu, unsigned int id, void *out)
{
	struct vdec_ap_ipi_query_cap msg;
	int err = 0;

	mtk_vcodec_debug(vcu, "+ id=%X", AP_IPIMSG_DEC_QUERY_CAP);
	/* The bound builtin decoder consumer owns this provider reference.
	 * Do not leak a new counted supplier ref for every capability query.
	 */
	vcu->dev = vcu->ctx->dev->vcu_plat_dev;
	if (IS_ERR_OR_NULL(vcu->dev)) {
		mtk_vcodec_err(vcu, "vcu device in not ready");
		return -EPROBE_DEFER;
	}

	vcu->id = (vcu->id == IPI_VCU_INIT) ? IPI_VDEC_COMMON : vcu->id;
	vcu->handler = vcu_dec_ipi_handler;

	err = vcu_ipi_register(vcu->dev,
		vcu->id, vcu->handler, NULL, vcu->ctx->dev);
	if (err != 0) {
		mtk_vcodec_err(vcu, "vcu_ipi_register fail status=%d", err);
		return err;
	}

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_QUERY_CAP;
	msg.id = id;
	msg.ap_inst_addr = (unsigned long)vcu->ctx->id;

	vcu_dec_set_pid(vcu);
	vcu->pending_capability = id;
	vcu->capability_pending = true;
	err = vcodec_vcu_send_msg(vcu, &msg, sizeof(msg), true,NULL,NULL);
	vcu->capability_pending = false;
	mtk_vcodec_debug(vcu, "- id=%X ret=%d", msg.msg_id, err);
	return err;
}

int vcu_dec_set_param(struct vdec_vcu_inst *vcu, unsigned int id, void *param,
					  unsigned int size)
{
	struct vdec_ap_ipi_set_param msg;
	unsigned long *param_ptr = (unsigned long *)param;
	int err = 0;
	int i = 0;

	if (!vcu || (size && !param) || size > ARRAY_SIZE(msg.data)) return -EINVAL;
 mtk_vcodec_debug(vcu, "+ id=%X", AP_IPIMSG_DEC_SET_PARAM);

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_SET_PARAM;
	msg.id = id;
	msg.vcu_inst_addr = vcu->inst_addr;
	for (i = 0; i < size; i++) {
		msg.data[i] = (__u32)(*(param_ptr + i));
		mtk_vcodec_debug(vcu, "msg.id = 0x%X, msg.data[%d]=%d",
			msg.id, i, msg.data[i]);
	}

	err = vcodec_vcu_send_msg(vcu, &msg, sizeof(msg), true,NULL,NULL);
	mtk_vcodec_debug(vcu, "- id=%X ret=%d", AP_IPIMSG_DEC_SET_PARAM, err);

	return err;
}

