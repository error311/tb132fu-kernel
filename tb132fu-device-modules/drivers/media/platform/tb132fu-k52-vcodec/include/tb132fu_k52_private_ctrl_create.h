/* SPDX-License-Identifier: GPL-2.0 */
/* Driver-local legacy control metadata; IDs and caller ranges remain K52 ABI. */
#ifndef TB132FU_K52_PRIVATE_CTRL_CREATE_H
#define TB132FU_K52_PRIVATE_CTRL_CREATE_H
#include <media/v4l2-ctrls.h>
#include "tb132fu_k52_v4l2_controls.h"
static inline struct v4l2_ctrl *tb132fu_k52_ctrl_new_private(
 struct v4l2_ctrl_handler *hdl,const struct v4l2_ctrl_ops *ops,
 u32 id,s64 min,s64 max,u64 step,s64 def)
{
 struct v4l2_ctrl_config cfg={.ops=ops,.id=id,.type=V4L2_CTRL_TYPE_INTEGER,
  .min=min,.max=max,.step=step,.def=def};
 switch(id) {
 case V4L2_CID_MPEG_MTK_FRAME_INTERVAL:
  cfg.name="Video frame interval";cfg.flags=V4L2_CTRL_FLAG_READ_ONLY;break;
 case V4L2_CID_MPEG_MTK_ASPECT_RATIO:
  cfg.name="Video aspect ratio";cfg.flags=V4L2_CTRL_FLAG_READ_ONLY;break;
 case V4L2_CID_MPEG_MTK_FIX_BUFFERS:
  cfg.name="Video fix buffers";cfg.flags=V4L2_CTRL_FLAG_READ_ONLY;break;
 case V4L2_CID_MPEG_MTK_FIX_BUFFERS_SVP:
  cfg.name="Video fix buffers for svp";cfg.flags=V4L2_CTRL_FLAG_READ_ONLY;break;
 case V4L2_CID_MPEG_MTK_DECODE_MODE:
  cfg.name="Video decode mode";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_SEC_DECODE:
  cfg.name="Video Sec Decode path";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_FRAME_SIZE:
  cfg.name="Video frame size";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_FIXED_MAX_FRAME_BUFFER:
  cfg.name="Video fixed maximum frame size";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_CRC_PATH:
  cfg.name="Video crc path";cfg.type=V4L2_CTRL_TYPE_STRING;cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_GOLDEN_PATH:
  cfg.name="Video golden path";cfg.type=V4L2_CTRL_TYPE_STRING;cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_SET_WAIT_KEY_FRAME:
  cfg.name="Wait key frame";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_OPERATING_RATE:
  cfg.name="Vdec Operating Rate";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_QUEUED_FRAMEBUF_COUNT:
  cfg.name="Video queued frame buf count";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_LOG:
  cfg.name="Video Log";cfg.type=V4L2_CTRL_TYPE_STRING;cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_SEC_ENCODE:
  cfg.name="Video Sec Encode path";cfg.flags=V4L2_CTRL_FLAG_WRITE_ONLY;break;
 case V4L2_CID_MPEG_MTK_ENCODE_RC_I_FRAME_QP:
  cfg.name="I-Frame QP Value";break;
 case V4L2_CID_MPEG_MTK_ENCODE_RC_P_FRAME_QP:
  cfg.name="P-Frame QP Value";break;
 case V4L2_CID_MPEG_MTK_ENCODE_RC_B_FRAME_QP:
  cfg.name="B-Frame QP Value";break;
 default:return v4l2_ctrl_new_std(hdl,ops,id,min,max,step,def);
 }
 return v4l2_ctrl_new_custom(hdl,&cfg,NULL);
}
#endif
