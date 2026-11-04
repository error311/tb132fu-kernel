// SPDX-License-Identifier: GPL-2.0-only
/* Shared VCU control and typed native encoder hardware operations.
 * CPU discovery grants no hardware permission or retirement proof. */
#include <linux/cred.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_frontend.h>
#include "tb132fu_k52_session.h"
#include "tb132fu_venc_auth.h"
#include "tb132fu_venc_native.h"

static int tb132fu_venc_allow_control(
 const struct tb132fu_venc_session_identity *identity)
{
 enum tb132fu_venc_native_role role;
 int ret;

 if (!identity || !identity->credentials)
  return -EINVAL;
 if (uid_eq(identity->credentials->uid, KUIDT_INIT(1013)))
  role = TB132FU_VENC_ROLE_VPUD;
 else if (uid_eq(identity->credentials->uid, KUIDT_INIT(1046)))
  role = TB132FU_VENC_ROLE_CODEC2;
 else
  return -EACCES;
 ret = tb132fu_venc_authenticate_role(identity, role);
 /* Normal codec discovery precedes camera HAL startup. Identity permits CPU
  * firmware/control traffic only; every hardware operation still requires
  * its separate typed resource/job lease below, including outside capture.
  */
 return ret;
}

static int tb132fu_vdec_allow_control(
 const struct tb132fu_venc_session_identity *identity)
{
 return tb132fu_venc_authenticate_role(identity, TB132FU_VENC_ROLE_CODEC2);
}

static int tb132fu_vcu_allow_transport(
 const struct tb132fu_venc_session_identity *identity)
{
 enum tb132fu_venc_native_role role;

 if (!identity || !identity->credentials)
  return -EINVAL;
 if (uid_eq(identity->credentials->uid, KUIDT_INIT(1013)))
  role = TB132FU_VENC_ROLE_VPUD;
 else if (uid_eq(identity->credentials->uid, KUIDT_INIT(1046)))
  role = TB132FU_VENC_ROLE_CODEC2;
 else
  return -EACCES;
 return tb132fu_venc_authenticate_role(identity, role);
}

static int tb132fu_venc_control_begin_hw(
 const struct tb132fu_venc_session_identity *identity,
 enum tb132fu_venc_operation operation, void **lease)
{
 if (!lease)
  return -EINVAL;
 *lease = NULL;
 /* CPU control/capability discovery cannot authorize any hardware operation. */
 return -EAGAIN;
}
static int tb132fu_venc_control_begin_delegated(
 const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_frame_request *request, void **lease)
{
 int ret = tb132fu_venc_authenticate_role(caller, TB132FU_VENC_ROLE_VPUD);
 if (!ret) ret = tb132fu_venc_authenticate_role(encoder, TB132FU_VENC_ROLE_CODEC2);
 if (ret) return ret;
 return tb132fu_venc_native_begin(caller, encoder, request, lease);
}
static int tb132fu_venc_control_begin_packet(
 const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_packet_request *request, void **lease)
{
 int ret = tb132fu_venc_authenticate_role(caller, TB132FU_VENC_ROLE_VPUD);
 if (!ret) ret = tb132fu_venc_authenticate_role(encoder, TB132FU_VENC_ROLE_CODEC2);
 if (ret) return ret;
 return tb132fu_venc_native_packet_begin(caller, encoder, request, lease);
}
static int tb132fu_venc_control_retire(void *lease, int real_status)
{ return tb132fu_venc_native_retire(lease, real_status); }
static int tb132fu_venc_control_retire_packet(void *lease, struct cmdq_pkt *packet,
 bool dispatched, int real_status)
{ return tb132fu_venc_native_packet_retire(lease, packet, dispatched, real_status); }
static void tb132fu_venc_control_closing(
 const struct tb132fu_venc_session_identity *identity)
{
 /* Session layer closes CPU admission and owns its references. This backend
  * creates no hardware lease or per-session provider backing to release.
  */
}
static const struct tb132fu_venc_native_backend tb132fu_venc_control_backend = {
 .allow_control = tb132fu_venc_allow_control,
 .begin_hw = tb132fu_venc_control_begin_hw,
 .retire_hw = tb132fu_venc_control_retire,
 .closing = tb132fu_venc_control_closing,
 .begin_delegated_job = tb132fu_venc_control_begin_delegated,
 .begin_packet = tb132fu_venc_control_begin_packet,
 .retire_packet = tb132fu_venc_control_retire_packet,
 .allow_decoder_control = tb132fu_vdec_allow_control,
 .allow_transport_control = tb132fu_vcu_allow_transport,
 .closing_decoder = tb132fu_venc_control_closing,
 .closing_transport = tb132fu_venc_control_closing,
};
static int __init tb132fu_venc_control_bind(void)
{
 int ret = tb132fu_venc_native_bind_backend(&tb132fu_venc_control_backend);

 if (ret)
  pr_err("TB132FU VCU composite control backend bind refused: %d\n", ret);
 return ret;
}
late_initcall(tb132fu_venc_control_bind);
