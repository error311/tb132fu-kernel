// SPDX-License-Identifier: GPL-2.0-only
/* Count actual camera task, controller, callback and supplier ownership. */
#include <linux/errno.h>
#include <linux/file.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dip_mdp.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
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
	bool wpe_prepared, wpe_validated, wpe_dispatched;
	unsigned int wpe_count;
	struct list_head wpe_buffers;
	unsigned int holds[TB132FU_MDP_HOLD_COUNT];
	unsigned int total;
	int error;
	struct list_head quarantine;
};
struct tb132fu_mdp_wpe_buffer {
	struct list_head link;
	struct tb132fu_camera_dma_lease *lease;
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
	INIT_LIST_HEAD(&life->wpe_buffers);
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
 int ret;

 /* Prepared WPE metadata owns the original DIP file before any raw lookup. */
 if (life && READ_ONCE(life->wpe_prepared)) {
  ret = tb132fu_camera_dip_mdp_wpe_enable(life->dip_file);
  if (!ret)
   WRITE_ONCE(life->wpe_file, true);
  return ret;
 }
 return tb132fu_mdp_lifetime_bind_file(life, origin, true);
}

/* The submitter owns HANDLE exclusively until dispatch. All slow CAM/DIP
 * operations below run in that sleepable context, outside lifetime locks.
 * No mapping_job or userspace FD table is used as backing ownership.
 */
bool tb132fu_mdp_lifetime_wpe_prepared(struct tb132fu_mdp_lifetime *life)
{
	unsigned long flags;
	bool prepared;

	if (!life)
		return false;
	spin_lock_irqsave(&life->lock, flags);
	prepared = !life->error && life->wpe_prepared && !life->wpe_dispatched &&
		life->dip_file && life->total == 1 &&
		life->holds[TB132FU_MDP_HANDLE] == 1;
	spin_unlock_irqrestore(&life->lock, flags);
	return prepared;
}

int tb132fu_mdp_lifetime_wpe_prepare(struct tb132fu_mdp_lifetime *life)
{
	unsigned long flags;
	int ret = 0;

	if (!life)
		return -EACCES;
	spin_lock_irqsave(&life->lock, flags);
	if (life->error || !life->dip_file || life->wpe_prepared ||
	    life->wpe_dispatched || life->total != 1 ||
	    life->holds[TB132FU_MDP_HANDLE] != 1)
		ret = life->error ?: -EACCES;
	else
		life->wpe_prepared = true;
	spin_unlock_irqrestore(&life->lock, flags);
	return ret;
}

static bool tb132fu_mdp_wpe_contains(struct tb132fu_camera_dma_lease *lease,
				   u32 address, size_t length)
{
	dma_addr_t base = tb132fu_camera_dma_lease_iova(lease);
	dma_addr_t actual = 0x200000000ULL | address;
	size_t bytes = tb132fu_camera_dma_lease_length(lease);

	return base >= 0x200000000ULL && base <= 0x2ffffffffULL &&
		bytes && length && actual >= base && actual - base < bytes &&
		length <= bytes - (actual - base);
}

int tb132fu_mdp_lifetime_wpe_address(struct tb132fu_mdp_lifetime *life,
				   u32 address, size_t length)
{
	struct tb132fu_mdp_wpe_buffer *buffer;
	int ret;

	if (!address || !length || in_atomic() || in_interrupt() || irqs_disabled())
		return -EINVAL;
	if (!tb132fu_mdp_lifetime_wpe_prepared(life))
		return -EACCES;
	/* Descriptor TDRI lives in DIP; image/vector allocations live in CAM.
	 * A broken native map is not a reason to try another backing class. */
	ret = tb132fu_camera_dip_mdp_span(life->dip_file, address, length);
	if (ret != -ENOENT)
		return ret;
	list_for_each_entry(buffer, &life->wpe_buffers, link) {
		if (tb132fu_mdp_wpe_contains(buffer->lease, address, 1))
			return tb132fu_mdp_wpe_contains(buffer->lease, address, length) ?
				0 : -ERANGE;
	}
	if (life->wpe_count >= 128)
		return -ENOSPC;
	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;
	ret = tb132fu_camera_dip_mdp_wpe_borrow(life->dip_file, address,
					    &buffer->lease);
	if (ret) {
		kfree(buffer);
		return ret;
	}
	/* Store even a refused range in its real unpublished inverse owner. */
	list_add_tail(&buffer->link, &life->wpe_buffers);
	life->wpe_count++;
	if (!tb132fu_mdp_wpe_contains(buffer->lease, address, length))
		return -ERANGE;
	pr_info_once("TB132FU WPE borrows native CAM port416 allocation iova=%#llx bytes=%zu\n",
		     (u64)tb132fu_camera_dma_lease_iova(buffer->lease),
		     tb132fu_camera_dma_lease_length(buffer->lease));
	return 0;
}

int tb132fu_mdp_lifetime_wpe_validate(struct tb132fu_mdp_lifetime *life)
{
	if (!tb132fu_mdp_lifetime_wpe_prepared(life) || !life->wpe_count)
		return -EACCES;
	life->wpe_validated = true;
	return 0;
}

int tb132fu_mdp_lifetime_wpe_dispatch(struct tb132fu_mdp_lifetime *life)
{
	if (!tb132fu_mdp_lifetime_wpe_prepared(life) ||
	    !life->wpe_validated || !life->wpe_file)
		return -EACCES;
	life->wpe_dispatched = true;
	life->wpe_prepared = false;
	return 0;
}

/* Only the ioctl's never-submitted inverse or its normal WAIT may call this.
 * WAIT's caller additionally proves actual packet/fence/engine retirement;
 * a cancellation or auto-release worker cannot manufacture that proof.
 */
int tb132fu_mdp_lifetime_wpe_retire(struct tb132fu_mdp_lifetime *life,
				  int status, bool unpublished)
{
	struct tb132fu_mdp_wpe_buffer *buffer, *next;
	unsigned long flags;
	int ret = status;

	if (!life || (!life->wpe_prepared && !life->wpe_dispatched))
		return 0;
	spin_lock_irqsave(&life->lock, flags);
	if (!ret)
		ret = life->error;
	if (!ret && (life->total != 1 || life->holds[TB132FU_MDP_HANDLE] != 1 ||
	    (unpublished ? !life->wpe_prepared || life->wpe_dispatched :
	     !life->wpe_dispatched || !life->wpe_validated || !life->wpe_file)))
		ret = -EBUSY;
	if (ret)
		tb132fu_mdp_lifetime_fail(life, ret, TB132FU_MDP_FAULT_WPE_RETIRE,
					 TB132FU_MDP_HANDLE);
	spin_unlock_irqrestore(&life->lock, flags);
	if (ret)
		return ret;
	list_for_each_entry_safe(buffer, next, &life->wpe_buffers, link) {
		ret = tb132fu_camera_dma_lease_put(&buffer->lease, true);
		if (ret) {
			spin_lock_irqsave(&life->lock, flags);
			tb132fu_mdp_lifetime_fail(life, ret, TB132FU_MDP_FAULT_WPE_RETIRE,
						 TB132FU_MDP_HANDLE);
			spin_unlock_irqrestore(&life->lock, flags);
			return ret;
		}
		list_del(&buffer->link);
		life->wpe_count--;
		kfree(buffer);
	}
	life->wpe_prepared = false;
	life->wpe_dispatched = false;
	return 0;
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
      life->holds[TB132FU_MDP_SUPPLIER] ||
      !list_empty(&life->wpe_buffers))) {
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
 safe = !life->error && list_empty(&life->wpe_buffers) &&
        !life->holds[TB132FU_MDP_CONTROLLER] &&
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
