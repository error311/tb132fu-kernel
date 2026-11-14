// SPDX-License-Identifier: GPL-2.0-only
/* Count actual camera task, controller, callback and supplier ownership. */
#include <linux/errno.h>
#include <linux/file.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dip_mdp.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include "tb132fu_mdp_lifetime.h"

struct tb132fu_mdp_lifetime {
	spinlock_t lock;
	struct tb132fu_camera_guard_ticket *ticket;
	struct file *dip_file;
 bool wpe_file;
	unsigned int holds[TB132FU_MDP_HOLD_COUNT];
	unsigned int total;
	int error;
	struct list_head quarantine;
};
static LIST_HEAD(tb132fu_mdp_quarantine);
static DEFINE_SPINLOCK(tb132fu_mdp_quarantine_lock);

/* Called with life->lock held. The fail hook MUST be nonblocking. */
static void tb132fu_mdp_lifetime_fail(struct tb132fu_mdp_lifetime *life, int rc,
 u32 site, u32 kind)
{
 struct tb132fu_camera_fault_detail detail = {
  .site = site, .kind = kind, .total = life->total,
 };
 unsigned int i;
 BUILD_BUG_ON(TB132FU_MDP_HOLD_COUNT != 5);
 for (i = 0; i < TB132FU_MDP_HOLD_COUNT; i++)
  detail.holds[i] = life->holds[i];
	if (life->error)
		return;
	life->error = rc < 0 ? rc : -EUCLEAN;
	spin_lock(&tb132fu_mdp_quarantine_lock);
	list_add_tail(&life->quarantine, &tb132fu_mdp_quarantine);
	spin_unlock(&tb132fu_mdp_quarantine_lock);
	tb132fu_camera_guard_ticket_fail_at(life->ticket, life->error, &detail);
}

int tb132fu_mdp_lifetime_open(struct pid *origin,
		struct tb132fu_mdp_lifetime **out)
{
	struct tb132fu_mdp_lifetime *life;
	struct tb132fu_camera_guard_ticket *ticket = NULL;
	int rc;

	if (!out || !origin)
		return -EINVAL;
	*out = NULL;
	rc = tb132fu_camera_guard_mdp_get(origin, &ticket);
	if (rc || !ticket)
		return rc;
	life = kzalloc(sizeof(*life), GFP_KERNEL);
	if (!life) {
		/* Counted but wholly unpublished: no provider or child was acquired. */
		tb132fu_camera_guard_ticket_put(ticket);
		return -ENOMEM;
	}
	life->ticket = ticket;
	spin_lock_init(&life->lock);
	INIT_LIST_HEAD(&life->quarantine);
	life->holds[TB132FU_MDP_HANDLE] = 1;
	life->total = 1;
	*out = life;
	return 0;
}

/* The concrete file lease belongs to this opaque HANDLE lifetime. */
static int tb132fu_mdp_lifetime_bind_file(struct tb132fu_mdp_lifetime *life,
 struct pid *origin, bool wpe)
{
 struct file *file = NULL;
 unsigned long flags;
 int ret;

 if (!life)
  return -EINVAL;
 ret = wpe ? tb132fu_camera_dip_mdp_wpe_get(origin, &file) :
             tb132fu_camera_dip_mdp_get(origin, &file);
 if (ret)
  return ret;
 if (!file)
  return -EUCLEAN;
 spin_lock_irqsave(&life->lock, flags);
 if (life->error || life->dip_file || !life->holds[TB132FU_MDP_HANDLE])
  ret = life->error ?: -EUCLEAN;
 else {
  life->dip_file = file;
  life->wpe_file = wpe;
  file = NULL;
 }
 spin_unlock_irqrestore(&life->lock, flags);
 if (file)
  fput(file);
 return ret;
}

int tb132fu_mdp_lifetime_bind_dip(struct tb132fu_mdp_lifetime *life,
 struct pid *origin)
{
 return tb132fu_mdp_lifetime_bind_file(life, origin, false);
}

int tb132fu_mdp_lifetime_bind_wpe(struct tb132fu_mdp_lifetime *life,
 struct pid *origin)
{
 return tb132fu_mdp_lifetime_bind_file(life, origin, true);
}

/* A native DIP session owns pure-ISP clocks/maps through final task tails.
 * The supplier caller retains both holds while this snapshot is checked.
 */
int tb132fu_mdp_lifetime_check_dip(struct tb132fu_mdp_lifetime *life)
{
 unsigned long flags;
 int ret;

 if (!life)
  return -EACCES;
 spin_lock_irqsave(&life->lock, flags);
 ret = life->error;
 if (!ret && (!life->ticket || !life->dip_file || !life->total ||
              !life->holds[TB132FU_MDP_HANDLE] ||
              !life->holds[TB132FU_MDP_SUPPLIER]))
  ret = -EACCES;
 spin_unlock_irqrestore(&life->lock, flags);
 return ret;
}

int tb132fu_mdp_lifetime_check_wpe(struct tb132fu_mdp_lifetime *life)
{
 int ret = tb132fu_mdp_lifetime_check_dip(life);

 if (ret)
  return ret;
 return READ_ONCE(life->wpe_file) ? 0 : -EACCES;
}

int tb132fu_mdp_lifetime_hold(struct tb132fu_mdp_lifetime *life,
		enum tb132fu_mdp_hold kind)
{
	unsigned long flags;
	int rc = 0;

	if (!life)
		return 0;
	spin_lock_irqsave(&life->lock, flags);
	if (life->error) {
		rc = life->error;
	} else if ((unsigned int)kind >= TB132FU_MDP_HOLD_COUNT ||
		   !life->total || life->total == ~0U) {
		rc = -EUCLEAN;
		tb132fu_mdp_lifetime_fail(life, rc, TB132FU_MDP_FAULT_UNKNOWN, kind);
	} else {
		life->holds[kind]++;
		life->total++;
	}
	spin_unlock_irqrestore(&life->lock, flags);
	return rc;
}

void tb132fu_mdp_lifetime_put_at(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind, int status, u32 site)
{
	unsigned long flags;
	bool retired = false;
	struct file *dip_file = NULL;

	if (!life)
		return;
	spin_lock_irqsave(&life->lock, flags);
	if (life->error)
		goto out;
	if (status || (unsigned int)kind >= TB132FU_MDP_HOLD_COUNT ||
	    !life->total || !life->holds[kind]) {
		tb132fu_mdp_lifetime_fail(life, status ?: -EUCLEAN, site, kind);
		goto out;
	}
 if (kind == TB132FU_MDP_HANDLE &&
     (life->holds[TB132FU_MDP_CONTROLLER] ||
      life->holds[TB132FU_MDP_SUPPLIER])) {
  tb132fu_mdp_lifetime_fail(life, -EUCLEAN, site, kind);
  goto out;
 }
 /* HANDLE success follows actual old-packet/property destruction. Callback
  * and delayed-resource tails may still own this same concrete native file.
  * Only the final successful hold can retire it; poison retains it for reset.
  */
	life->holds[kind]--;
	retired = --life->total == 0;
 if (retired) {
  dip_file = life->dip_file;
  life->dip_file = NULL;
 }
out:
	spin_unlock_irqrestore(&life->lock, flags);
	/* fput can enter native DIP release; no lifetime spinlock is held.
	 * Keep the counted guardian ticket until this real file put completes. */
	if (dip_file)
		fput(dip_file);
	if (retired) {
		tb132fu_camera_guard_ticket_put(life->ticket);
		kfree(life);
	}
}

void tb132fu_mdp_lifetime_put(struct tb132fu_mdp_lifetime *life,
 enum tb132fu_mdp_hold kind, int status)
{
 tb132fu_mdp_lifetime_put_at(life, kind, status, TB132FU_MDP_FAULT_UNKNOWN);
}

int tb132fu_mdp_lifetime_status(struct tb132fu_mdp_lifetime *life)
{
 unsigned long flags;
 int error;
 if (!life)
  return 0;
 spin_lock_irqsave(&life->lock, flags);
 error = life->error;
 spin_unlock_irqrestore(&life->lock, flags);
 return error;
}

static bool tb132fu_mdp_lifetime_can_free(struct tb132fu_mdp_lifetime *life,
                                        bool reset)
{
 unsigned long flags;
 bool safe;
 if (!life)
  return true;
 spin_lock_irqsave(&life->lock, flags);
 safe = !life->error && !life->holds[TB132FU_MDP_CONTROLLER] &&
        !life->holds[TB132FU_MDP_SUPPLIER] &&
        (!reset || !life->holds[TB132FU_MDP_AUTO_RELEASE]);
 spin_unlock_irqrestore(&life->lock, flags);
 return safe;
}

bool tb132fu_mdp_lifetime_can_destroy(struct tb132fu_mdp_lifetime *life)
{
 return tb132fu_mdp_lifetime_can_free(life, false);
}

bool tb132fu_mdp_lifetime_can_reset(struct tb132fu_mdp_lifetime *life)
{
 return tb132fu_mdp_lifetime_can_free(life, true);
}
