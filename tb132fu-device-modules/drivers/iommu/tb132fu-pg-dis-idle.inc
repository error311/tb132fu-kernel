/* SPDX-License-Identifier: GPL-2.0-only */
/* Ordinary idle uses the SAME paired MM0/MM1 context, IRQ, firmware and SMI
 * inverse as fitted system PM. They share the published translation table.
 * Default qualification keeps MM1/MDP powered. Explicit, disabled-only opt-in
 * uses the existing complete MM1 supplier/power inverse as well.
 * Do not run this from a CCF callback: SMI retirement drains queued CCF work.
 * The permanent provider/table storage and all DMA backing remain allocated.
 */
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>

enum tb_pg_phase { TB_PG_LIVE, TB_PG_ENTERING, TB_PG_PARKED,
	TB_PG_LEAVING, TB_PG_FAILED };
static DEFINE_MUTEX(tb_pg_lock);
static atomic_t tb_pg_activity = ATOMIC_INIT(0);
static atomic_t tb_pg_clients[TB132FU_MM_CLIENTS];
static atomic_t tb_pg_error = ATOMIC_INIT(0);
/* Eligibility is published only after actual paired power retirement. It is
 * not a new register owner or a substitute for runtime PM's demand barrier.
 */
static atomic64_t tb_pg_parked_generation = ATOMIC64_INIT(0);
static struct {
	struct device *dev[2];
	struct tb132fu_iommu_k52_resource_stage *stage[2];
	struct task_struct *scope_owner;
	struct mtk_tb132fu_mm_peak *failed_peak;
	enum tb_pg_phase phase;
	unsigned int displays;
	bool enabled, ready, notifier;
	int blocked, inverse;
	u64 entries, returns;
	u64 off_ns, last_off_ns;
	bool mdp_power_off;
} tb_pg;
static DEFINE_MUTEX(tb_pg_policy_lock);
static DEFINE_MUTEX(tb_pg_dump_lock);
static bool tb_pg_dump_transition, tb_pg_dump_system;
static struct task_struct *tb_pg_dump_owner;
static unsigned int tb_pg_dump_depth;

static void tb_pg_dump_block(bool blocked)
{
	/* A dump never takes tb_pg_lock. Park owns tb_pg_lock before this lock,
	 * and waits for the last already-admitted bounded register dump. */
	mutex_lock(&tb_pg_dump_lock);
	tb_pg_dump_transition = blocked;
	mutex_unlock(&tb_pg_dump_lock);
}

bool mtk_tb132fu_mdp_dump_begin(void)
{
	if (in_atomic() || irqs_disabled())
		return false;
	/* Platform dumps call smaller platform dump callbacks. The outer frame
	 * owns admission until the last same-task nested frame returns. */
	if (READ_ONCE(tb_pg_dump_owner) == current) {
		if (tb_pg_dump_depth == UINT_MAX)
			return false;
		tb_pg_dump_depth++;
		return true;
	}
	if (!mutex_trylock(&tb_pg_dump_lock))
		return false;
	if (tb_pg_dump_transition || tb_pg_dump_system ||
	    READ_ONCE(tb_pg.mdp_power_off))
		goto refuse;
	if (smp_load_acquire(&tb_pg.ready) &&
	    (!READ_ONCE(tb_pg.stage[0]->power.active) ||
	     !READ_ONCE(tb_pg.stage[1]->power.active) ||
	     tb132fu6893_mdp_power_error()))
		goto refuse;
	tb_pg_dump_depth = 1;
	WRITE_ONCE(tb_pg_dump_owner, current);
	return true;
refuse:
	mutex_unlock(&tb_pg_dump_lock);
	return false;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_mdp_dump_begin);

void mtk_tb132fu_mdp_dump_end(void)
{
	if (in_atomic() || irqs_disabled() ||
	    READ_ONCE(tb_pg_dump_owner) != current || !tb_pg_dump_depth) {
		/* Never unlock another task's observation or force a reset. */
		atomic_cmpxchg(&tb_pg_error, 0, -EUCLEAN);
		return;
	}
	if (--tb_pg_dump_depth)
		return;
	WRITE_ONCE(tb_pg_dump_owner, NULL);
	mutex_unlock(&tb_pg_dump_lock);
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_mdp_dump_end);

bool mtk_tb132fu_pg_idle_mdp_selected(void)
{
	return READ_ONCE(tb_pg.mdp_power_off);
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_mdp_selected);

u64 mtk_tb132fu_pg_idle_parked_generation(void)
{
 u64 generation = atomic64_read_acquire(&tb_pg_parked_generation);
 if (!generation || !smp_load_acquire(&tb_pg.ready) ||
     !READ_ONCE(tb_pg.enabled) || !READ_ONCE(tb_pg.mdp_power_off) ||
     READ_ONCE(tb_pg.phase) != TB_PG_PARKED || atomic_read(&tb_pg_error))
  return 0;
 return generation;
}

bool mtk_tb132fu_pg_idle_mdp_off_scope(struct device *dev)
{
	return mtk_tb132fu_pg_idle_scope(dev) &&
		READ_ONCE(tb_pg.mdp_power_off);
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_mdp_off_scope);

static void tb_pg_idle_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(tb_pg_work, tb_pg_idle_work);

int mtk_tb132fu_pg_idle_error(void)
{
	return atomic_read(&tb_pg_error);
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_error);

bool mtk_tb132fu_pg_idle_scope(struct device *dev)
{
	return READ_ONCE(tb_pg.scope_owner) == current &&
		READ_ONCE(tb_pg.enabled) &&
		(dev == READ_ONCE(tb_pg.dev[0]) || dev == READ_ONCE(tb_pg.dev[1]));
}

bool mtk_tb132fu_pg_idle_retire_ready(struct device *dev, struct clk *power)
{
	struct tb132fu_iommu_k52_resource_stage *a, *b;
	bool mdp_ready;

	if (!mtk_tb132fu_pg_idle_scope(dev) || dev != tb_pg.dev[0] ||
	    tb_pg.phase != TB_PG_ENTERING)
		return false;
	lockdep_assert_held(&tb_pg_lock);
	a = tb_pg.stage[0]; b = tb_pg.stage[1];
	if (!a || !b || !a->pm || !b->pm)
		return false;
	if (tb_pg.mdp_power_off)
		mdp_ready = !b->power.active && !b->power.uncertain_hold &&
			!b->power.ordinary_held && b->pm->clocks_off &&
			b->pm->phase == TB132FU_MM_PM_OFF && !b->pm->error &&
			!tb132fu6893_mdp_power_status(b->power.power, false);
	else
		mdp_ready = b->power.active && !b->pm->clocks_off;
	return mdp_ready && power == a->power.power && a->power.active &&
		a->pm->valid && a->pm->fw_valid && a->pm->irq_stopped &&
		a->pm->member_off && b->pm->valid && b->pm->fw_valid &&
		b->pm->irq_stopped && b->pm->member_off &&
		!a->irq.poisoned && !b->irq.poisoned;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_retire_ready);

static int tb_pg_fault(int forward, int inverse)
{
	atomic64_set_release(&tb_pg_parked_generation, 0);
	atomic_cmpxchg(&tb_pg_error, 0, forward ?: inverse ?: -EIO);
	if (inverse && !tb_pg.inverse)
		tb_pg.inverse = inverse;
	tb_pg.phase = TB_PG_FAILED;
	return atomic_read(&tb_pg_error);
}

/* Capture permanent, already-published providers, not a guessed clock handle.
 * No lookup or mapping is permitted after a failed/closing provider. */
static int tb_pg_bind(void)
{
	struct tb132fu_iommu_provider *p;
	struct device *dev[2] = { };
	struct tb132fu_iommu_k52_resource_stage *stage[2] = { };
	unsigned int id;
	int ret = 0;

	lockdep_assert_held(&tb_pg_lock);
	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(p, &tb132fu_iommu_providers, list) {
		if (!tb132fu_mm_pm_fitted(p->data))
			continue;
		id = p->data->plat_data == &tb132fu_k52_data_iommu1;
		if (dev[id] || p->closing || !p->probe_complete || !p->k52_stage ||
		    p->pm_preparing || p->pm_blocked) {
			ret = -EBUSY; break;
		}
		stage[id] = p->k52_stage;
		dev[id] = p->data->dev;
	}
	if (!ret && (!dev[0] || !dev[1]))
		ret = -EPROBE_DEFER;
	if (!ret && (stage[0]->table != stage[1]->table ||
	    !stage[0]->power.initialized || !stage[1]->power.initialized))
		ret = -EXDEV;
	if (!ret && tb_pg.ready) {
		for (id = 0; id < 2; id++)
			if (tb_pg.dev[id] != dev[id] || tb_pg.stage[id] != stage[id])
				ret = -ESTALE;
		goto done;
	}
	if (!ret) {
		for (id = 0; id < 2; id++) {
			tb_pg.dev[id] = get_device(dev[id]);
			tb_pg.stage[id] = stage[id];
		}
		smp_store_release(&tb_pg.ready, true);
	}
done:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

/* Completion must publish the native provider admission as well as restore
 * the saved registers. A void complete callback is not a success receipt. */
static int tb_pg_live_ready(void)
{
	unsigned int id;

	for (id = 0; id < 2; id++) {
		struct tb132fu_iommu_k52_resource_stage *s = tb_pg.stage[id];
		struct tb132fu_iommu_pm *pm = s->pm;
		if (!s->power.active || !__clk_is_enabled(s->power.power) ||
		    s->irq.poisoned || !s->irq.ready ||
		    (pm && (pm->error || pm->phase != TB132FU_MM_PM_IDLE ||
		     pm->irq_stopped || pm->member_off || pm->clocks_off)))
			return pm && pm->error ? pm->error : -EIO;
	}
	return tb_pg_bind();
}

/* The inverse is deliberately complete before either provider admits DMA.
 * Source helpers preserve the first error and retain uncertain clocks/maps. */
static int tb_pg_restore_pair(void)
{
	unsigned int id;
	int ret;

	for (id = 0; id < 2; id++) {
		ret = tb132fu_mm_pm_resume_early(tb_pg.dev[id]);
		if (ret) return ret; /* MM1 cannot recover behind a failed MM0 prerequisite. */
	}
	for (id = 0; id < 2; id++)
		tb132fu_mm_pm_complete(tb_pg.dev[id]);
	return tb_pg_live_ready();
}

static int tb_pg_wake(void)
{
	struct mtk_tb132fu_mm_peak *peak = NULL;
	int ret, inverse;

	lockdep_assert_held(&tb_pg_lock);
	if (atomic_read(&tb_pg_error)) return atomic_read(&tb_pg_error);
	if (tb_pg.phase == TB_PG_LIVE) return 0;
	if (tb_pg.phase != TB_PG_PARKED) return -EUCLEAN;
	/* Revoke before waiting on the DDR owner's native HIGH inverse. Never
	 * acquire tb_pg_lock from that owner's runtime callback (opposite order).
	 */
	atomic64_set_release(&tb_pg_parked_generation, 0);
	/* DISPLAY is an internal access reservation, not a media activity count.
 * This raises the existing rail/clock owner before any translator MMIO. */
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
	if (ret) return tb_pg_fault(ret, 0);
	tb_pg.phase = TB_PG_LEAVING;
	if (tb_pg.last_off_ns) {
		tb_pg.off_ns += ktime_get_boottime_ns() - tb_pg.last_off_ns;
		tb_pg.last_off_ns = 0;
	}
	WRITE_ONCE(tb_pg.scope_owner, current);
	ret = tb_pg_restore_pair();
	WRITE_ONCE(tb_pg.scope_owner, NULL);
	if (ret) {
		tb_pg.failed_peak = peak; /* Keep 750mV/clocks after uncertain restore. */
		return tb_pg_fault(ret, 0);
	}
	inverse = mtk_tb132fu_mm_peak_put(&peak);
	if (inverse) { tb_pg.failed_peak = peak; return tb_pg_fault(0, inverse); }
	tb_pg.phase = TB_PG_LIVE;
	tb_pg.returns++;
	tb_pg_dump_block(false);
	return 0;
}

static int tb_pg_park(void)
{
	struct mtk_tb132fu_mm_peak *peak = NULL;
	unsigned int id, prepared = 0;
	int ret, undo = 0, release;

	lockdep_assert_held(&tb_pg_lock);
	if (!tb_pg.enabled || tb_pg.phase == TB_PG_PARKED) return 0;
	if (atomic_read(&tb_pg_error)) return atomic_read(&tb_pg_error);
	if (tb_pg.displays || atomic_read(&tb_pg_activity)) {
		tb_pg.blocked = -EBUSY; return 0;
	}
	if (tb_pg.phase != TB_PG_LIVE) return tb_pg_fault(-EUCLEAN, 0);
	tb_pg_dump_block(true);
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
	if (ret) return tb_pg_fault(ret, 0);
	tb_pg.phase = TB_PG_ENTERING;
	atomic64_set_release(&tb_pg_parked_generation, 0);
	WRITE_ONCE(tb_pg.scope_owner, current);
	for (id = 0; id < 2; id++) {
		ret = tb132fu_mm0_first_panel_pm_prepare(tb_pg.dev[id]);
		if (ret) goto unwind;
		prepared++;
	}
	/* Existing fitted supplier order: MM1 before MM0/PG_DIS. */
	ret = tb132fu_mm_pm_suspend_late(tb_pg.dev[1]);
	if (!ret) ret = tb132fu_mm_pm_suspend_late(tb_pg.dev[0]);
	if (ret) goto unwind;
	if (__clk_is_enabled(tb_pg.stage[0]->power.power)) {
		ret = -EBUSY; goto unwind;
	}
	if (tb_pg.mdp_power_off) {
		ret = tb132fu6893_mdp_power_status(tb_pg.stage[1]->power.power, false);
		if (ret) goto unwind;
	}
	tb_pg.phase = TB_PG_PARKED;
	tb_pg.last_off_ns = ktime_get_boottime_ns();
	tb_pg.blocked = 0;
	tb_pg.entries++;
	if (tb_pg.mdp_power_off)
		atomic64_set_release(&tb_pg_parked_generation, tb_pg.entries);
	goto finish;
unwind:
	if (prepared == 2)
		undo = tb_pg_restore_pair();
	else
		while (prepared) {
			id = --prepared;
			tb132fu_mm_pm_complete(tb_pg.dev[id]);
			if (tb_pg.stage[id]->pm && tb_pg.stage[id]->pm->error)
				undo = tb_pg.stage[id]->pm->error;
		}
	if (!undo)
		undo = tb_pg_live_ready();
	if (!undo && (ret == -EBUSY || ret == -EAGAIN ||
	    ret == -ENOMEM || ret == -EPROBE_DEFER)) {
		/* A checked refusal/inverse keeps the domain active. It is not
		 * domain-OFF, nor an excuse to reset or discard backing. */
		tb_pg.phase = TB_PG_LIVE;
		tb_pg.blocked = ret;
		ret = 0;
	} else {
		ret = tb_pg_fault(ret, undo);
	}
finish:
	WRITE_ONCE(tb_pg.scope_owner, NULL);
	if (ret || undo) {
		tb_pg.failed_peak = peak; /* A failed inverse never drops its prerequisite. */
		return ret ?: tb_pg_fault(0, undo);
	}
	release = mtk_tb132fu_mm_peak_put(&peak);
	if (release) { tb_pg.failed_peak = peak; return tb_pg_fault(ret, release); }
	if (tb_pg.phase == TB_PG_LIVE)
		tb_pg_dump_block(false);
	return ret;
}

/* First qualification excludes SYSTEM PM while the ordinary transaction is
 * enabled. Veto before EEM/CPU notifier quiescence, with no reset or unpoison.
 * Production coexistence remains a separate required qualification. */
static int tb_pg_system_notify(struct notifier_block *nb, unsigned long event,
	void *unused)
{
	int ret = NOTIFY_DONE;

	if (event == PM_SUSPEND_PREPARE || event == PM_POST_SUSPEND) {
		mutex_lock(&tb_pg_dump_lock);
		if (event == PM_SUSPEND_PREPARE && READ_ONCE(tb_pg.enabled))
			ret = notifier_from_errno(-EBUSY);
		else
			tb_pg_dump_system = event == PM_SUSPEND_PREPARE;
		mutex_unlock(&tb_pg_dump_lock);
	}
	return ret;
}
static struct notifier_block tb_pg_notifier = {
	.notifier_call = tb_pg_system_notify, .priority = 2,
};

static int __init tb_pg_register_system_guard(void)
{
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return 0;
	/* Runtime registration can miss PREPARE and invert notifier/PG locks.
	 * Install before userspace can initiate any SYSTEM transaction. */
	ret = register_pm_notifier(&tb_pg_notifier);
	if (!ret)
		smp_store_release(&tb_pg.notifier, true);
	return ret;
}
late_initcall(tb_pg_register_system_guard);

int mtk_tb132fu_pg_idle_arm(unsigned int active_displays)
{
	int ret;

	if (active_displays != 1 || pm_suspend_target_state != PM_SUSPEND_ON)
		return -EOPNOTSUPP;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb_pg_lock);
	if (!smp_load_acquire(&tb_pg.notifier)) { ret = -EPROBE_DEFER; goto out; }
	ret = atomic_read(&tb_pg_error) ?: tb_pg_bind();
	if (ret) goto out;
	if (tb_pg.enabled) { ret = 0; goto out; }
	/* Arm only publishes policy. Existing producer leases keep the pair
	 * live; tb_pg_park checks their count under this same lock before any
	 * context, IRQ or clock mutation. Busy frames need no polling window. */
	if (!tb_pg.stage[0]->power.active || !tb_pg.stage[1]->power.active ||
	    !tb_pg.stage[0]->irq.ready || !tb_pg.stage[1]->irq.ready ||
	    tb_pg.stage[0]->irq.poisoned || tb_pg.stage[1]->irq.poisoned ||
	    (tb_pg.stage[0]->pm && tb_pg.stage[0]->pm->error) ||
	    (tb_pg.stage[1]->pm && tb_pg.stage[1]->pm->error)) {
		ret = -EHOSTDOWN; goto out;
	}
	mutex_lock(&tb_pg_dump_lock);
	if (tb_pg_dump_system)
		ret = -EBUSY;
	else {
		tb_pg.displays = active_displays;
		tb_pg.phase = TB_PG_LIVE;
		WRITE_ONCE(tb_pg.enabled, true);
	}
	mutex_unlock(&tb_pg_dump_lock);
out:
	mutex_unlock(&tb_pg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_arm);

int mtk_tb132fu_pg_idle_disarm(void)
{
	int ret = 0;

	if (!READ_ONCE(tb_pg.enabled)) return 0;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	cancel_delayed_work_sync(&tb_pg_work); /* Never wait under this worker's lock. */
	mutex_lock(&tb_pg_lock);
	if (tb_pg.enabled) {
		ret = tb_pg_wake();
		if (!ret) {
			mutex_lock(&tb_pg_dump_lock);
			WRITE_ONCE(tb_pg.enabled, false);
			mutex_unlock(&tb_pg_dump_lock);
			tb_pg.displays = 0;
		}
	}
	mutex_unlock(&tb_pg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_idle_disarm);

int mtk_tb132fu_pg_display_get(bool *claimed)
{
	int ret = 0;

	if (!claimed || *claimed) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb_pg_lock);
	if (tb_pg.enabled) {
		ret = tb_pg_wake();
		if (!ret && tb_pg.displays == UINT_MAX) ret = -EOVERFLOW;
		if (!ret) { tb_pg.displays++; *claimed = true; }
	}
	mutex_unlock(&tb_pg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_display_get);

int mtk_tb132fu_pg_display_put(void)
{
	int ret = 0;

	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb_pg_lock);
	if (tb_pg.enabled) {
		if (!tb_pg.displays) ret = tb_pg_fault(-EUCLEAN, 0);
		else { tb_pg.displays--; ret = tb_pg_park(); }
	}
	mutex_unlock(&tb_pg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_display_put);

int mtk_tb132fu_pg_activity_get(enum mtk_tb132fu_mm_client client)
{
	int ret = 0;

	if ((unsigned int)client >= TB132FU_MM_CLIENTS ||
	    client == TB132FU_MM_DISPLAY || client == TB132FU_MM_SCP)
		return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb_pg_lock);
	ret = atomic_read(&tb_pg_error);
	if (!ret && tb_pg.enabled) ret = tb_pg_wake();
	if (!ret && atomic_read(&tb_pg_activity) == INT_MAX) ret = -EOVERFLOW;
	if (!ret) {
		atomic_inc(&tb_pg_activity);
		atomic_inc(&tb_pg_clients[client]);
	}
	mutex_unlock(&tb_pg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_activity_get);

void mtk_tb132fu_pg_activity_put(enum mtk_tb132fu_mm_client client)
{
	if ((unsigned int)client >= TB132FU_MM_CLIENTS ||
	    client == TB132FU_MM_DISPLAY || client == TB132FU_MM_SCP ||
	    atomic_dec_if_positive(&tb_pg_clients[client]) < 0) {
		atomic_cmpxchg(&tb_pg_error, 0, -EUCLEAN);
		return; /* Keep the aggregate reservation on an invalid retirement. */
	}
	if (atomic_dec_if_positive(&tb_pg_activity) < 0) {
		atomic_cmpxchg(&tb_pg_error, 0, -EUCLEAN);
		return;
	}
	/* Coalesce a producer's final put with the display commit that follows
	 * GPU rendering. The existing command-idle inactivity interval is50ms. */
	if (READ_ONCE(tb_pg.enabled))
		mod_delayed_work(system_wq, &tb_pg_work, msecs_to_jiffies(50));
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_pg_activity_put);

static void tb_pg_idle_work(struct work_struct *work)
{
	mutex_lock(&tb_pg_lock);
	if (tb_pg.enabled && !tb_pg.displays && !atomic_read(&tb_pg_activity))
		tb_pg_park();
	mutex_unlock(&tb_pg_lock);
}

static int tb_pg_status(char *buf, const struct kernel_param *unused)
{
	int n;
	u64 off;
	mutex_lock(&tb_pg_lock);
	off = tb_pg.off_ns + (tb_pg.last_off_ns ?
		ktime_get_boottime_ns() - tb_pg.last_off_ns : 0);
	n = scnprintf(buf, PAGE_SIZE,
		"version=1 ready=%u enabled=%u phase=%u displays=%u activity=%d error=%d inverse_error=%d blocked=%d entries=%llu returns=%llu off_ns=%llu pg_on=%d mdp_on=%d\n",
		tb_pg.ready, tb_pg.enabled, tb_pg.phase, tb_pg.displays,
		atomic_read(&tb_pg_activity), atomic_read(&tb_pg_error),
		tb_pg.inverse, tb_pg.blocked, tb_pg.entries, tb_pg.returns, off,
		tb_pg.ready ? __clk_is_enabled(tb_pg.stage[0]->power.power) : -1,
		tb_pg.ready ? __clk_is_enabled(tb_pg.stage[1]->power.power) : -1);
	n += scnprintf(buf + n, PAGE_SIZE - n,
		"gpu=%d mdp=%d camera=%d vdec=%d venc=%d dp=%d retained_peak=%u\n",
		atomic_read(&tb_pg_clients[TB132FU_MM_GPU]),
		atomic_read(&tb_pg_clients[TB132FU_MM_MDP]),
		atomic_read(&tb_pg_clients[TB132FU_MM_CAMERA]),
		atomic_read(&tb_pg_clients[TB132FU_MM_VDEC]),
		atomic_read(&tb_pg_clients[TB132FU_MM_VENC]),
		atomic_read(&tb_pg_clients[TB132FU_MM_DP]), !!tb_pg.failed_peak);
	mutex_unlock(&tb_pg_lock);
	return n;
}
static const struct kernel_param_ops tb_pg_status_ops = { .get = tb_pg_status };
module_param_cb(fitted_pg_dis_idle, &tb_pg_status_ops, NULL, 0400);

static int tb_pg_mdp_get(char *buf, const struct kernel_param *unused)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", READ_ONCE(tb_pg.mdp_power_off));
}

static int tb_pg_mdp_set(const char *value, const struct kernel_param *unused)
{
	bool selected, old;
	int ret = kstrtobool(value, &selected);

	if (ret) return ret;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb_pg_policy_lock);
	old = READ_ONCE(tb_pg.mdp_power_off);
	if (selected == old) { ret = 0; goto out; }
	/* Claim before taking tb_pg_lock: WROT registration may take CMDQ
	 * locks, and must never nest beneath a PG lock held by a callback. */
	if (selected) {
		ret = mtk_tb132fu_share_sram_claim(true);
		if (ret) goto out;
	}
	mutex_lock(&tb_pg_lock);
	/* Normal startup selects policy before the first display idle frame.
	 * Reuse the same authenticated permanent-provider binding as arm();
	 * no idle state, hardware power result or admission is fabricated.
	 */
	if (tb_pg.enabled || tb_pg.phase != TB_PG_LIVE ||
	    atomic_read(&tb_pg_error) || tb_pg.failed_peak ||
	    pm_suspend_target_state != PM_SUSPEND_ON)
		ret = -EBUSY;
	else {
		ret = tb_pg.ready ? 0 : tb_pg_bind();
		if (!ret)
			ret = tb_pg.ready ? tb_pg_live_ready() : -EBUSY;
	}
	if (!ret)
		ret = tb132fu6893_mdp_power_status(tb_pg.stage[1]->power.power, true);
	if (!ret) {
		mutex_lock(&tb_pg_dump_lock);
		if (tb_pg_dump_system)
			ret = -EBUSY;
		else
			WRITE_ONCE(tb_pg.mdp_power_off, selected);
		mutex_unlock(&tb_pg_dump_lock);
	}
	mutex_unlock(&tb_pg_lock);
	if ((selected && ret) || (!selected && !ret))
		mtk_tb132fu_share_sram_claim(false);
out:
	mutex_unlock(&tb_pg_policy_lock);
	return ret;
}
static const struct kernel_param_ops tb_pg_mdp_ops = {
	.get = tb_pg_mdp_get, .set = tb_pg_mdp_set,
};
module_param_cb(fitted_mdp_power_idle, &tb_pg_mdp_ops, NULL, 0600);
