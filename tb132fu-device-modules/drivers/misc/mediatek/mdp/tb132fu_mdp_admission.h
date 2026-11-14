/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _TB132FU_MDP_ADMISSION_H
#define _TB132FU_MDP_ADMISSION_H
/* Include after cmdq_record.h and mdp_common.h: both dispatch layers must
 * admit the same exact native-DIP lease backed packet before controller use. */
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
#include "mdp_engine_mt6893.h"
#endif
/* Captured pure ISP A/B routes. The retained native DIP lease owns both banks. */
static inline bool cmdq_mdp_camera_front_supported(struct cmdqRecStruct *handle)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
 return handle->scenario == CMDQ_SCENARIO_USER_MDP &&
        (handle->engineFlag ==
          (BIT_ULL(CMDQ_ENG_ISP_IMGI) | BIT_ULL(CMDQ_ENG_ISP_IMG2O)) ||
         handle->engineFlag ==
          (BIT_ULL(CMDQ_ENG_ISP_IMGI2) | BIT_ULL(CMDQ_ENG_ISP_IMG2O2)));
#else
 return false;
#endif
}

static inline bool cmdq_mdp_camera_mixed_supported(struct cmdqRecStruct *handle)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
 /* Captured P2 A/B routes, exact masks in the selected MT6893 engine enum. */
 return handle->scenario == CMDQ_SCENARIO_USER_MDP &&
        (handle->engineFlag ==
         (BIT_ULL(CMDQ_ENG_ISP_IMGI) | BIT_ULL(CMDQ_ENG_MDP_CAMIN) |
          BIT_ULL(CMDQ_ENG_MDP_PQ0_SOUT) | BIT_ULL(CMDQ_ENG_MDP_COLOR0) |
          BIT_ULL(CMDQ_ENG_MDP_RSZ0) | BIT_ULL(CMDQ_ENG_MDP_TDSHP0) |
          BIT_ULL(CMDQ_ENG_MDP_TCC0) | BIT_ULL(CMDQ_ENG_MDP_WROT0)) ||
         handle->engineFlag ==
         (BIT_ULL(CMDQ_ENG_ISP_IMGI2) | BIT_ULL(CMDQ_ENG_MDP_CAMIN3) |
          BIT_ULL(CMDQ_ENG_MDP_PQ1_SOUT) | BIT_ULL(CMDQ_ENG_MDP_COLOR1) |
          BIT_ULL(CMDQ_ENG_MDP_RSZ1) | BIT_ULL(CMDQ_ENG_MDP_TDSHP1) |
          BIT_ULL(CMDQ_ENG_MDP_TCC1) | BIT_ULL(CMDQ_ENG_MDP_WROT1)));
#else
 return false;
#endif
}

static inline bool cmdq_mdp_camera_jpeg_main_supported(struct cmdqRecStruct *handle)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
 /* Recorded full-YUV -> JPEG MDP route. PQ0_SOUT is a routing selector,
  * not a license to add it to arbitrary MDP masks or the generic group.
  */
 return handle->scenario == CMDQ_SCENARIO_USER_MDP &&
        handle->engineFlag ==
         (BIT_ULL(CMDQ_ENG_MDP_RDMA0) | BIT_ULL(CMDQ_ENG_MDP_FG0) |
          BIT_ULL(CMDQ_ENG_MDP_PQ0_SOUT) | BIT_ULL(CMDQ_ENG_MDP_COLOR0) |
          BIT_ULL(CMDQ_ENG_MDP_RSZ0) | BIT_ULL(CMDQ_ENG_MDP_TDSHP0) |
          BIT_ULL(CMDQ_ENG_MDP_TCC0) | BIT_ULL(CMDQ_ENG_MDP_WROT0));
#else
 return false;
#endif
}

static inline bool cmdq_mdp_camera_video_main_supported(struct cmdqRecStruct *handle)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
 /* Recorded VIDEO P2/MSF route, exactly 0x55554440110. Existing DIP,
  * LARB2 and checked MDP clocks own the transaction and its inverse.
  * Do not add its ISP/PQ selectors to the generic MDP engine group.
  */
 return handle->scenario == CMDQ_SCENARIO_USER_MDP &&
        handle->engineFlag ==
         (BIT_ULL(CMDQ_ENG_ISP_IMGI) | BIT_ULL(CMDQ_ENG_MDP_CAMIN) |
          BIT_ULL(CMDQ_ENG_MDP_PQ0_SOUT) | BIT_ULL(CMDQ_ENG_MDP_COLOR0) |
          BIT_ULL(CMDQ_ENG_MDP_AAL2) | BIT_ULL(CMDQ_ENG_MDP_RSZ0) |
          BIT_ULL(CMDQ_ENG_MDP_RSZ2) | BIT_ULL(CMDQ_ENG_MDP_TDSHP0) |
          BIT_ULL(CMDQ_ENG_MDP_TDSHP2) | BIT_ULL(CMDQ_ENG_MDP_TCC0) |
          BIT_ULL(CMDQ_ENG_MDP_TCC2) | BIT_ULL(CMDQ_ENG_MDP_WROT0) |
          BIT_ULL(CMDQ_ENG_MDP_WROT2));
#else
 return false;
#endif
}

/* Captured rear OV13B10 1080p30 stabilization stream, 0x44444000201.
 * WPE-A has its own lazy supplier within the retained native DIP file.
 * Neither a general WPE mask nor the unused WPE-B route is admitted.
 */
static inline bool cmdq_mdp_camera_wpe_main_supported(struct cmdqRecStruct *handle)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_MDP_MT6893)
 return handle->scenario == CMDQ_SCENARIO_USER_MDP &&
        handle->engineFlag ==
         (BIT_ULL(CMDQ_ENG_WPEI) | BIT_ULL(CMDQ_ENG_MDP_CAMIN2) |
          BIT_ULL(CMDQ_ENG_MDP_AAL2) | BIT_ULL(CMDQ_ENG_MDP_RSZ2) |
          BIT_ULL(CMDQ_ENG_MDP_TDSHP2) | BIT_ULL(CMDQ_ENG_MDP_TCC2) |
          BIT_ULL(CMDQ_ENG_MDP_WROT2));
#else
 return false;
#endif
}

static inline bool cmdq_mdp_camera_packet_supported(struct cmdqRecStruct *handle)
{
 return handle->camera_mdp_path && !handle->secData.is_secure &&
        !handle->pkt->loop && !handle->pkt->self_loop && !handle->pkt_rb &&
        (!(handle->engineFlag &
           ~cmdq_mdp_get_func()->getEngineGroupBits(cmdq_mdp_get_func()->getGroupMdp())) ||
         cmdq_mdp_camera_mixed_supported(handle) ||
         cmdq_mdp_camera_jpeg_main_supported(handle) ||
         cmdq_mdp_camera_video_main_supported(handle) ||
         cmdq_mdp_camera_wpe_main_supported(handle) ||
         cmdq_mdp_camera_front_supported(handle));
}
#endif
