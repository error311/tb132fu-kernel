/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _TB132FU_MDP_LIFETIME_H
#define _TB132FU_MDP_LIFETIME_H
#include <linux/types.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
struct pid;
struct tb132fu_mdp_lifetime;
enum tb132fu_mdp_fault_site {
 TB132FU_MDP_FAULT_UNKNOWN = 0,
 TB132FU_MDP_FAULT_RESOURCE_AVAILABLE = 66056,
 TB132FU_MDP_FAULT_RESOURCE_RELEASE_CALLBACK = 66139,
 TB132FU_MDP_FAULT_COMMON_ENABLE = 66301,
 TB132FU_MDP_FAULT_MBOX_ENABLE = 66309,
 TB132FU_MDP_FAULT_ENGINE_OFF = 66398,
 TB132FU_MDP_FAULT_MBOX_DISABLE = 66475,
 TB132FU_MDP_FAULT_COMMON_DISABLE = 66495,
 TB132FU_MDP_FAULT_SUPPLIER_RELEASE = 66502,
 TB132FU_MDP_FAULT_UNPUBLISHED_HANDLE = 67604,
 TB132FU_MDP_FAULT_DIP_BIND_REFUSAL = 67616,
 TB132FU_MDP_FAULT_RESOURCE_LOCK = 67630,
 TB132FU_MDP_FAULT_ENGINE_PROOF = 134457,
 TB132FU_MDP_FAULT_CONTROLLER_CALLBACK = 135425,
 TB132FU_MDP_FAULT_WAIT_OR_FENCE = 135594,
 TB132FU_MDP_FAULT_CONTROLLER_RELEASE = 135598,
 TB132FU_MDP_FAULT_AUTO_WORK = 135667,
 TB132FU_MDP_FAULT_AUTO_DESTROY_WORK = 135690,
 TB132FU_MDP_FAULT_AUTO_UNQUEUED = 135744,
 TB132FU_MDP_FAULT_CONTROLLER_UNPUBLISHED = 135797,
 TB132FU_MDP_FAULT_LOCK_HANDLE = 135800,
 TB132FU_MDP_FAULT_SEND_PACKET = 135876,
 TB132FU_MDP_FAULT_CONTROLLER_NOT_SENT = 135896,
 TB132FU_MDP_FAULT_RESET_HANDLE = 197769,
 TB132FU_MDP_FAULT_DESTROY_CHILDREN_HELD = 199064,
 TB132FU_MDP_FAULT_DESTROY_HANDLE = 199090,
 TB132FU_MDP_FAULT_WAIT_ERROR = 262145,
 TB132FU_MDP_FAULT_PRIOR_ERROR = 262146,
 TB132FU_MDP_FAULT_FENCE_ERROR = 262147,
 TB132FU_MDP_FAULT_WPE_RETIRE = 262148,
};
enum tb132fu_mdp_hold {
	TB132FU_MDP_HANDLE,       /* submission through final buffer destruction */
	TB132FU_MDP_CONTROLLER,   /* PREPARED, mailbox, callback and controller exit */
	TB132FU_MDP_AUTO_RELEASE, /* queued worker through callback/final cleanup */
	TB132FU_MDP_SUPPLIER,     /* exact clocks/larbs enabled through checked put */
	TB132FU_MDP_RESOURCE,     /* shared resource through availableCB return */
	TB132FU_MDP_HOLD_COUNT,
};
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
/* Sleepable; takes the first HANDLE hold before any hardware-capable work. */
int tb132fu_mdp_lifetime_open(struct pid *origin,
		struct tb132fu_mdp_lifetime **out);
int tb132fu_mdp_lifetime_bind_dip(struct tb132fu_mdp_lifetime *life,
 struct pid *origin);
int tb132fu_mdp_lifetime_bind_wpe(struct tb132fu_mdp_lifetime *life,
 struct pid *origin);
int tb132fu_mdp_lifetime_check_wpe(struct tb132fu_mdp_lifetime *life);
int tb132fu_mdp_lifetime_wpe_prepare(struct tb132fu_mdp_lifetime *life);
bool tb132fu_mdp_lifetime_wpe_prepared(struct tb132fu_mdp_lifetime *life);
int tb132fu_mdp_lifetime_wpe_address(struct tb132fu_mdp_lifetime *life,
 u32 address, size_t length);
int tb132fu_mdp_lifetime_wpe_validate(struct tb132fu_mdp_lifetime *life);
int tb132fu_mdp_lifetime_wpe_dispatch(struct tb132fu_mdp_lifetime *life);
int tb132fu_mdp_lifetime_wpe_retire(struct tb132fu_mdp_lifetime *life,
 int status, bool unpublished);
/* Caller already owns a hold. Acquire BEFORE publishing each child/obligation.
 * Allowed during QUIESCING for existing work; conveys NO submission grant.
 * On error do not publish the child. NULL is the authenticated noncamera path.
 */
int tb132fu_mdp_lifetime_hold(struct tb132fu_mdp_lifetime *life,
		enum tb132fu_mdp_hold kind);
/* status=0 requires actual source-owned proof for this hold. A timeout, file
 * close, empty software list, or void callback return is never that proof.
 * Failure permanently retains this hold and the guardian ticket for reset.
 * Caller relinquishes its pointer on success; never access it after last put.
 */
void tb132fu_mdp_lifetime_put(struct tb132fu_mdp_lifetime *life,
		enum tb132fu_mdp_hold kind, int status);
void tb132fu_mdp_lifetime_put_at(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind, int status, u32 site);
/* Caller owns HANDLE and SUPPLIER; validates the retained native DIP lease. */
int tb132fu_mdp_lifetime_check_dip(struct tb132fu_mdp_lifetime *life);
int tb132fu_mdp_lifetime_status(struct tb132fu_mdp_lifetime *life);
bool tb132fu_mdp_lifetime_can_destroy(struct tb132fu_mdp_lifetime *life);
bool tb132fu_mdp_lifetime_can_reset(struct tb132fu_mdp_lifetime *life);
#else
static inline int tb132fu_mdp_lifetime_wpe_prepare(struct tb132fu_mdp_lifetime *life)
 { return -EOPNOTSUPP; }
static inline bool tb132fu_mdp_lifetime_wpe_prepared(struct tb132fu_mdp_lifetime *life)
 { return false; }
static inline int tb132fu_mdp_lifetime_wpe_address(struct tb132fu_mdp_lifetime *life,
 u32 address, size_t length) { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_wpe_validate(struct tb132fu_mdp_lifetime *life)
 { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_wpe_dispatch(struct tb132fu_mdp_lifetime *life)
 { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_wpe_retire(struct tb132fu_mdp_lifetime *life,
 int status, bool unpublished) { return 0; }
static inline int tb132fu_mdp_lifetime_open(struct pid *origin,
 struct tb132fu_mdp_lifetime **out) { *out = NULL; return 0; }
static inline int tb132fu_mdp_lifetime_bind_dip(struct tb132fu_mdp_lifetime *life,
 struct pid *origin) { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_hold(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind) { return 0; }
static inline void tb132fu_mdp_lifetime_put(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind, int status) {}
static inline void tb132fu_mdp_lifetime_put_at(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind, int status, u32 site) {}
static inline int tb132fu_mdp_lifetime_bind_wpe(struct tb132fu_mdp_lifetime *life,
 struct pid *origin) { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_check_wpe(struct tb132fu_mdp_lifetime *life)
 { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_check_dip(struct tb132fu_mdp_lifetime *life)
 { return -EOPNOTSUPP; }
static inline int tb132fu_mdp_lifetime_status(struct tb132fu_mdp_lifetime *life)
 { return 0; }
static inline bool tb132fu_mdp_lifetime_can_destroy(struct tb132fu_mdp_lifetime *life)
 { return true; }
static inline bool tb132fu_mdp_lifetime_can_reset(struct tb132fu_mdp_lifetime *life)
 { return true; }
#endif
#endif
