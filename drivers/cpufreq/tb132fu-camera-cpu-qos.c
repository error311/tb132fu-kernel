// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU platform: owned MAX requests at verified MT6893 stock ceilings.
 * CREATE runs with policy->rwsem held, before governor initialization. Do not
 * take that rwsem, call policy update, or flush the queued QoS update work here.
 * REMOVE runs after core QoS notifiers and update work have been retired.
 * Notifier errors cannot veto CPUFreq creation: sticky failure and all three
 * owned requests are mandatory host admission evidence before any wake/input.
 */
#include <linux/cpufreq.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/pm_qos.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_cpu.h>

#define GUARD_POLICIES 3
#define GUARD_OPPS 16

struct guard_slot {
	unsigned int cpu;
	unsigned int mask;
	unsigned int cap;
	struct cpufreq_policy *policy;
	struct freq_qos_request request;
	unsigned int creates;
	unsigned int removes;
};

static struct guard_slot guard_slots[GUARD_POLICIES] = {
	{ .cpu = 0, .mask = 0x0f, .cap = 2000000 },
	{ .cpu = 4, .mask = 0x70, .cap = 2600000 },
	{ .cpu = 7, .mask = 0x80, .cap = 2600000 },
};

/* Exact qualified mt-cpufreq policy tables, in the driver's descending order. */
static const unsigned int guard_opps[GUARD_POLICIES][GUARD_OPPS] = {
	{ 2000000, 1800000, 1725000, 1625000, 1525000, 1450000, 1350000,
	  1250000, 1075000, 1000000, 925000, 850000, 750000, 675000,
	  600000, 500000 },
	{ 2600000, 2507000, 2354000, 2200000, 1985000, 1855000, 1740000,
	  1624000, 1537000, 1451000, 1335000, 1162000, 1046000, 902000,
	  700000, 437000 },
	{ 2600000, 2529000, 2410000, 2292000, 2127000, 2032000, 1938000,
	  1820000, 1745000, 1632000, 1482000, 1370000, 1258000, 1108000,
	  921000, 659000 },
};

static DEFINE_MUTEX(guard_lock);
static bool guard_registered;
static int guard_error;
static unsigned int guard_error_cpu;
static const char *guard_reason = "none";
/* The watchdog never takes guard_lock. A removal/error cannot be undone by
 * a later policy creation in the same boot, even if the cached caps recover.
 */
static atomic_t guard_terminal_error = ATOMIC_INIT(0);

/* Additional capture-cohort requests. They never replace the permanent stock
 * requests, and PowerHAL's separate request cannot raise their aggregate MAX.
 * Policy references and this owner survive an uncertain inverse. guard_lock
 * serializes the records; the camera coordinator serializes get/put callers.
 */
static const unsigned int capture_caps[GUARD_POLICIES] = {
	1350000, 1335000, 1108000,
};
enum guard_cpu_profile {
	CPU_PROFILE_NONE, CPU_PROFILE_CAPTURE, CPU_PROFILE_DECODE,
};
static enum guard_cpu_profile capture_profile;

/* The imaging startup restriction is not a decoder requirement. Decode keeps
 * the same owned request/ref/inverse contract at the fitted stock ceilings;
 * thermal cooling and other legitimate MAX requests may still lower them.
 */
static unsigned int capture_cap(unsigned int i)
{
	return capture_profile == CPU_PROFILE_DECODE ?
		guard_slots[i].cap : capture_caps[i];
}
static struct cpufreq_policy *capture_policies[GUARD_POLICIES];
static struct freq_qos_request capture_requests[GUARD_POLICIES];
static struct pid *capture_owner;
static u64 capture_generation;
static bool capture_active, capture_settled;
static int capture_inverse_error;
static bool guard_owned(struct guard_slot *slot);

static bool capture_owned(unsigned int i)
{
	struct freq_qos_request *r = &capture_requests[i];

	return capture_policies[i] && freq_qos_request_active(r) &&
		r->qos == &capture_policies[i]->constraints &&
		r->type == FREQ_QOS_MAX && r->pnode.prio == capture_cap(i);
}

/* guard_lock held, or early init before callbacks. First failure is sticky. */
static int guard_fail(unsigned int cpu, const char *reason, int error)
{
	atomic_cmpxchg(&guard_terminal_error, 0, error);
	if (!guard_error) {
		guard_error = error;
		guard_error_cpu = cpu;
		guard_reason = reason;
	}
	pr_err("tb132fu_cpu_qos_guard: cpu=%u reason=%s error=%d\n",
	       cpu, reason, error);
	return error;
}

/* Called under guard_lock. Read cached CPUFreq observations, without taking
 * policy->rwsem or synchronously refreshing/flushing its update work. CREATE
 * holds that semaphore before taking this mutex, so the reverse order is bad.
 */
static int capture_check_locked(bool settled)
{
	unsigned int i;

	for (i = 0; i < GUARD_POLICIES; i++) {
		struct cpufreq_policy *p = capture_policies[i];
		int maximum;

		if (!capture_owned(i) || p != guard_slots[i].policy)
			return guard_fail(guard_slots[i].cpu, "capture_ownership", -EIO);
		maximum = freq_qos_read_value(&p->constraints, FREQ_QOS_MAX);
		if (maximum <= 0 || maximum > capture_cap(i))
			return guard_fail(guard_slots[i].cpu, "capture_aggregate", -ERANGE);
		if (settled && (!READ_ONCE(p->max) || p->max > capture_cap(i) ||
				!READ_ONCE(p->cur) || p->cur > capture_cap(i)))
			return -EAGAIN;
	}
	return 0;
}

/* Remove only authenticated requests. Returned policy refs and PID are put
 * after guard_lock is released. An unproved request/ref remains in the record.
 */
static int capture_remove_locked(struct cpufreq_policy **put, struct pid **owner)
{
	int i, first = 0, ret;

	capture_settled = false;
	capture_active = false;
	for (i = GUARD_POLICIES - 1; i >= 0; i--) {
		struct cpufreq_policy *p = capture_policies[i];

		if (!p)
			continue;
		if (freq_qos_request_active(&capture_requests[i])) {
			if (!capture_owned(i)) {
				first = first ?: -EIO;
				continue;
			}
			ret = freq_qos_remove_request(&capture_requests[i]);
			if (ret < 0 || freq_qos_request_active(&capture_requests[i])) {
				first = first ?: (ret < 0 ? ret : -EUCLEAN);
				continue;
			}
		}
		put[i] = p;
		capture_policies[i] = NULL;
	}
	for (i = 0; i < GUARD_POLICIES; i++)
		if (capture_policies[i])
			return first ?: -EUCLEAN;
	*owner = capture_owner;
	capture_owner = NULL;
	capture_generation = 0;
	capture_profile = CPU_PROFILE_NONE;
	return first;
}

static int guard_cpu_profile_get(struct pid *owner, u64 generation,
				enum guard_cpu_profile profile)
{
	struct cpufreq_policy *refs[GUARD_POLICIES] = { NULL };
	struct cpufreq_policy *put[GUARD_POLICIES] = { NULL };
	struct pid *put_owner = NULL;
	u64 deadline;
	unsigned int i;
	int ret = 0, inverse;

	if (!owner || !generation || in_atomic() || irqs_disabled() ||
	    (profile != CPU_PROFILE_CAPTURE && profile != CPU_PROFILE_DECODE))
		return -EINVAL;
	if (!READ_ONCE(guard_registered))
		return -EAGAIN;
	/* Obtain references before guard_lock; policy creation/removal has its
	 * own semaphore/driver-lock order. Never call cpu_get under guard_lock. */
	for (i = 0; i < GUARD_POLICIES; i++) {
		refs[i] = cpufreq_cpu_get(guard_slots[i].cpu);
		if (!refs[i]) {
			ret = -ENODEV;
			goto release_refs;
		}
	}
	mutex_lock(&guard_lock);
	if (guard_error || atomic_read(&guard_terminal_error)) {
		ret = guard_error ?: atomic_read(&guard_terminal_error);
		goto unlock;
	}
	if (capture_owner) {
		ret = capture_owner == owner && capture_generation == generation &&
			capture_profile == profile &&
			capture_active && capture_settled ? capture_check_locked(true) : -ESTALE;
		goto unlock;
	}
	for (i = 0; i < GUARD_POLICIES; i++) {
		if (refs[i] != guard_slots[i].policy || !guard_owned(&guard_slots[i]) ||
		    freq_qos_request_active(&capture_requests[i])) {
			ret = guard_fail(guard_slots[i].cpu, "capture_admission", -EIO);
			goto unlock;
		}
	}
	capture_owner = get_pid(owner);
	capture_generation = generation;
	capture_profile = profile;
	for (i = 0; i < GUARD_POLICIES; i++) {
		capture_policies[i] = refs[i];
		refs[i] = NULL;
	}
	for (i = 0; i < GUARD_POLICIES; i++) {
		ret = freq_qos_add_request(&capture_policies[i]->constraints,
				&capture_requests[i], FREQ_QOS_MAX, capture_cap(i));
		if (ret < 0)
			goto unwind;
	}
	capture_active = true;
	deadline = ktime_get_boottime_ns() + 250 * NSEC_PER_MSEC;
	for (;;) {
		ret = capture_check_locked(true);
		if (!ret) {
			capture_settled = true;
			break;
		}
		if (ret != -EAGAIN || ktime_get_boottime_ns() >= deadline) {
			ret = ret == -EAGAIN ? -ETIMEDOUT : ret;
			goto unwind;
		}
		mutex_unlock(&guard_lock);
		usleep_range(1000, 2000);
		mutex_lock(&guard_lock);
		if (guard_error || capture_owner != owner ||
		    capture_generation != generation || capture_profile != profile ||
		    !capture_active) {
			ret = guard_error ?: -ESTALE;
			goto unwind;
		}
	}
	goto unlock;
unwind:
	/* Retain the original error even if its checked inverse also fails. */
	inverse = capture_remove_locked(put, &put_owner);
	if (inverse && !capture_inverse_error)
		capture_inverse_error = inverse;
	guard_fail(0, inverse ? "capture_inverse" : "capture_acquire", ret);
unlock:
	mutex_unlock(&guard_lock);
	for (i = 0; i < GUARD_POLICIES; i++)
		if (put[i])
			cpufreq_cpu_put(put[i]);
	put_pid(put_owner);
release_refs:
	for (i = 0; i < GUARD_POLICIES; i++)
		if (refs[i])
			cpufreq_cpu_put(refs[i]);
	return ret;
}

static int guard_cpu_profile_put(struct pid *owner, u64 generation,
				enum guard_cpu_profile profile)
{
	struct cpufreq_policy *put[GUARD_POLICIES] = { NULL };
	struct pid *put_owner = NULL;
	unsigned int i;
	int ret;

	mutex_lock(&guard_lock);
	if (!capture_owner || capture_owner != owner || capture_generation != generation ||
	    capture_profile != profile) {
		ret = -ESTALE;
		goto out;
	}
	ret = capture_remove_locked(put, &put_owner);
	if (ret) {
		if (!capture_inverse_error)
			capture_inverse_error = ret;
		guard_fail(0, "capture_release", ret);
	}
out:
	mutex_unlock(&guard_lock);
	for (i = 0; i < GUARD_POLICIES; i++)
		if (put[i])
			cpufreq_cpu_put(put[i]);
	put_pid(put_owner);
	return ret;
}

int tb132fu_camera_cpu_capture_get(struct pid *owner, u64 generation)
{
	return guard_cpu_profile_get(owner, generation, CPU_PROFILE_CAPTURE);
}

int tb132fu_camera_cpu_capture_put(struct pid *owner, u64 generation)
{
	return guard_cpu_profile_put(owner, generation, CPU_PROFILE_CAPTURE);
}

int tb132fu_camera_cpu_decode_get(struct pid *owner, u64 generation)
{
	return guard_cpu_profile_get(owner, generation, CPU_PROFILE_DECODE);
}

int tb132fu_camera_cpu_decode_put(struct pid *owner, u64 generation)
{
	return guard_cpu_profile_put(owner, generation, CPU_PROFILE_DECODE);
}

static int guard_index(unsigned int cpu)
{
	unsigned int i;

	for (i = 0; i < GUARD_POLICIES; i++)
		if (cpu == guard_slots[i].cpu)
			return i;
	return -EINVAL;
}

static bool guard_owned(struct guard_slot *slot)
{
	return slot->policy && freq_qos_request_active(&slot->request) &&
		slot->request.qos == &slot->policy->constraints &&
		slot->request.type == FREQ_QOS_MAX &&
		slot->request.pnode.prio == slot->cap;
}

int tb132fu_camera_cpu_guard_failure(void)
{
	return atomic_read(&guard_terminal_error);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_cpu_guard_failure);

/* CPUFreq owns policy destruction; REMOVE serializes with this mutex before
 * dropping our request/policy pointer. Do not acquire policy->rwsem here:
 * policy CREATE itself runs with that semaphore held in the opposite order.
 * This reports owned QoS and cached policy limits, never instantaneous PLLs.
 */
int tb132fu_camera_cpu_guard_snapshot(struct tb132fu_camera_cpu_snapshot *out)
{
	unsigned int i;
	int ret;
	bool limits_ready = true;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	mutex_lock(&guard_lock);
	if (capture_active) {
		ret = capture_check_locked(capture_settled);
		if (ret)
			guard_fail(0, "capture_sample", ret);
	}
	out->registered = guard_registered;
	for (i = 0; i < GUARD_POLICIES; i++) {
		struct guard_slot *slot = &guard_slots[i];
		struct tb132fu_camera_cpu_policy *sample = &out->policy[i];
		bool owned = guard_owned(slot);

		sample->cpu = slot->cpu;
		sample->mask = slot->mask;
		sample->cap_khz = slot->cap;
		sample->owned = owned;
		if (slot->policy && !owned)
			guard_fail(slot->cpu, "native_snapshot_ownership", -EIO);
		if (!owned) {
			limits_ready = false;
			continue;
		}
		out->active++;
		sample->request_khz = slot->request.pnode.prio;
		sample->qos_max_khz = freq_qos_read_value(&slot->policy->constraints,
						      FREQ_QOS_MAX);
		sample->policy_max_khz = READ_ONCE(slot->policy->max);
		if (sample->qos_max_khz <= 0 ||
		    sample->qos_max_khz > slot->cap ||
		    !sample->policy_max_khz || sample->policy_max_khz > slot->cap)
			limits_ready = false;
	}
	out->error = guard_error ?: atomic_read(&guard_terminal_error);
	out->sampled_boottime_ns = ktime_get_boottime_ns();
	out->ready = out->registered && out->active == GUARD_POLICIES &&
		!out->error && limits_ready;
	ret = out->error ?: (out->ready ? 0 : -EAGAIN);
	mutex_unlock(&guard_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_cpu_guard_snapshot);

static int guard_validate(struct cpufreq_policy *policy, unsigned int index)
{
	struct guard_slot *slot = &guard_slots[index];
	const char *driver = cpufreq_get_current_driver();
	unsigned int cpu, i;
	bool supported = false;

	if (!driver || strcmp(driver, "mt-cpufreq"))
		return guard_fail(policy->cpu, "driver", -ENODEV);
	if (num_possible_cpus() != 8 || policy->cpu != slot->cpu ||
	    cpumask_weight(policy->related_cpus) != hweight32(slot->mask))
		return guard_fail(policy->cpu, "topology", -EINVAL);
	for (cpu = 0; cpu < 8; cpu++)
		if (!cpu_possible(cpu))
			return guard_fail(policy->cpu, "possible_cpus", -EINVAL);
	for_each_possible_cpu(cpu) {
		bool expected = cpu < 8 && !!(slot->mask & BIT(cpu));

		if (cpumask_test_cpu(cpu, policy->related_cpus) != expected)
			return guard_fail(policy->cpu, "topology", -EINVAL);
	}
	if (!cpumask_subset(policy->cpus, policy->related_cpus) ||
	    !cpumask_test_cpu(policy->cpu, policy->cpus))
		return guard_fail(policy->cpu, "affected_cpus", -EINVAL);
	if (!policy->freq_table)
		return guard_fail(policy->cpu, "missing_opps", -EINVAL);
	for (i = 0; i < GUARD_OPPS; i++) {
		/* Stop at the sentinel: never inspect past a shorter table. */
		if (policy->freq_table[i].frequency == CPUFREQ_TABLE_END)
			return guard_fail(policy->cpu, "opp_count", -EINVAL);
		if (policy->freq_table[i].frequency != guard_opps[index][i] ||
		    policy->freq_table[i].flags & CPUFREQ_BOOST_FREQ)
			return guard_fail(policy->cpu, "opps", -EINVAL);
		if (policy->freq_table[i].frequency == slot->cap)
			supported = true;
	}
	if (policy->freq_table[GUARD_OPPS].frequency != CPUFREQ_TABLE_END)
		return guard_fail(policy->cpu, "opp_count", -EINVAL);
	if (!supported || slot->cap < policy->cpuinfo.min_freq ||
	    slot->cap > policy->cpuinfo.max_freq)
		return guard_fail(policy->cpu, "unsupported_cap", -ERANGE);
	return 0;
}

static int guard_attach(struct cpufreq_policy *policy)
{
	struct guard_slot *slot;
	int index, ret;

	index = guard_index(policy->cpu);
	if (index < 0)
		return guard_fail(policy->cpu, "unexpected_policy", index);
	slot = &guard_slots[index];
	if (slot->policy || freq_qos_request_active(&slot->request))
		return guard_fail(policy->cpu, "duplicate_create", -EEXIST);
	ret = guard_validate(policy, index);
	if (ret)
		return ret;
	slot->creates++;
	ret = freq_qos_add_request(&policy->constraints, &slot->request,
				 FREQ_QOS_MAX, slot->cap);
	if (ret < 0)
		return guard_fail(policy->cpu, "add_request", ret);
	slot->policy = policy;
	if (!guard_owned(slot))
		return guard_fail(policy->cpu, "request_ownership", -EIO);
	pr_info("tb132fu_cpu_qos_guard: attached policy%u cap_khz=%u mask=%02x\n",
		slot->cpu, slot->cap, slot->mask);
	return 0;
}

static int guard_detach(struct cpufreq_policy *policy)
{
	struct guard_slot *slot;
	unsigned int i;
	int ret;

	/* Match the actual policy pointer: policy->cpu may change on hotplug. */
	for (i = 0; i < GUARD_POLICIES; i++) {
		slot = &guard_slots[i];
		if (slot->policy != policy)
			continue;
		/* An altered value is a failure, but still remove our own request. */
		if (!freq_qos_request_active(&slot->request) ||
		    slot->request.qos != &policy->constraints ||
		    slot->request.type != FREQ_QOS_MAX) {
			slot->policy = NULL;
			return guard_fail(slot->cpu, "remove_ownership", -EIO);
		}
		if (slot->request.pnode.prio != slot->cap)
			guard_fail(slot->cpu, "remove_value", -EIO);
		ret = freq_qos_remove_request(&slot->request);
		slot->policy = NULL;
		if (ret < 0)
			return guard_fail(slot->cpu, "remove_request", ret);
		slot->removes++;
		return 0;
	}
	/* A failed CREATE has no request to remove. Sticky error survives. */
	return 0;
}

static int guard_policy_event(struct notifier_block *nb,
			      unsigned long event, void *data)
{
	struct cpufreq_policy *policy = data;
	struct cpufreq_policy *put = NULL;
	unsigned int i;
	int ret;

	if (event != CPUFREQ_CREATE_POLICY && event != CPUFREQ_REMOVE_POLICY)
		return NOTIFY_DONE;
	/* Publish before taking a potentially contended policy-owner mutex. */
	if (event == CPUFREQ_REMOVE_POLICY)
		atomic_cmpxchg(&guard_terminal_error, 0, -ENODEV);
	mutex_lock(&guard_lock);
	if (!policy)
		guard_fail(0, "null_policy", -EINVAL);
	else if (event == CPUFREQ_CREATE_POLICY)
		guard_attach(policy);
	else {
		/* Retire our capture request before CPUFreq destroys the policy.
		 * The base failure was published before this mutex was taken. */
		for (i = 0; i < GUARD_POLICIES; i++) {
			if (capture_policies[i] != policy)
				continue;
			capture_active = capture_settled = false;
			if (capture_owned(i)) {
				ret = freq_qos_remove_request(&capture_requests[i]);
				if (ret >= 0 && !freq_qos_request_active(&capture_requests[i])) {
					put = capture_policies[i];
					capture_policies[i] = NULL;
				}
			}
			guard_fail(guard_slots[i].cpu, "capture_policy_removed", -ENODEV);
		}
		guard_detach(policy);
	}
	mutex_unlock(&guard_lock);
	if (put)
		cpufreq_cpu_put(put);
	/* Core ignores the result: do not stop unrelated downstream observers. */
	return NOTIFY_OK;
}

static struct notifier_block guard_notifier = {
	.notifier_call = guard_policy_event,
};

static int guard_status_show(struct seq_file *m, void *unused)
{
	unsigned int i, active = 0;

	mutex_lock(&guard_lock);
	for (i = 0; i < GUARD_POLICIES; i++) {
		struct guard_slot *slot = &guard_slots[i];
		bool owned = guard_owned(slot);

		if (slot->policy && !owned)
			guard_fail(slot->cpu, "snapshot_ownership", -EIO);
		active += owned;
	}
	seq_printf(m, "version=1 registered=%u active=%u required=3 ready=%u error=%d error_cpu=%u reason=%s\n",
		guard_registered, active,
		guard_registered && active == GUARD_POLICIES && !guard_error,
		guard_error, guard_error_cpu, guard_reason);
	seq_puts(m, "frequency_evidence=policy_driver_cached_no_instantaneous_pll_claim\n");
	for (i = 0; i < GUARD_POLICIES; i++) {
		struct guard_slot *slot = &guard_slots[i];
		bool owned = guard_owned(slot);

		seq_printf(m, "policy=%u mask=%02x cap_khz=%u owned=%u request_khz=%d qos_max_khz=%d creates=%u removes=%u\n",
			slot->cpu, slot->mask, slot->cap, owned,
			owned ? slot->request.pnode.prio : -1,
			owned ? freq_qos_read_value(&slot->policy->constraints,
						 FREQ_QOS_MAX) : -1,
			slot->creates, slot->removes);
	}
	mutex_unlock(&guard_lock);
	return 0;
}

static int capture_status_show(struct seq_file *m, void *unused)
{
	unsigned int i, retained = 0, owned = 0, base = 0;

	mutex_lock(&guard_lock);
	for (i = 0; i < GUARD_POLICIES; i++) {
		retained += !!capture_policies[i];
		owned += capture_owned(i);
		base += guard_owned(&guard_slots[i]);
	}
	seq_printf(m, "version=1 ready=%u active=%u settled=%u error=%d inverse_error=%d owner=%d generation=%llu retained=%u owned=%u\n",
		guard_registered && base == GUARD_POLICIES && !guard_error &&
		!atomic_read(&guard_terminal_error),
		capture_active, capture_settled, guard_error ?: atomic_read(&guard_terminal_error), capture_inverse_error,
		capture_owner ? pid_nr(capture_owner) : 0, capture_generation,
		retained, owned);
	seq_puts(m, "frequency_evidence=policy_and_cur_cached_no_instantaneous_pll_claim\n");
	seq_printf(m, "profile=%s\n", capture_profile == CPU_PROFILE_DECODE ?
		"decode" : capture_profile == CPU_PROFILE_CAPTURE ? "capture" : "none");
	for (i = 0; i < GUARD_POLICIES; i++) {
		struct cpufreq_policy *p = capture_policies[i];

		seq_printf(m, "policy=%u cap_khz=%u owned=%u aggregate_khz=%d policy_max_khz=%u current_khz=%u\n",
			guard_slots[i].cpu, capture_cap(i), capture_owned(i),
			p ? freq_qos_read_value(&p->constraints, FREQ_QOS_MAX) : -1,
			p ? READ_ONCE(p->max) : 0, p ? READ_ONCE(p->cur) : 0);
	}
	mutex_unlock(&guard_lock);
	return 0;
}

static int __init guard_init(void)
{
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return guard_fail(0, "machine", -ENODEV);
	if (!proc_create_single("tb132fu_cpu_qos_guard", 0400, NULL,
				guard_status_show))
		return guard_fail(0, "status_create", -ENOMEM);
	if (!proc_create_single("tb132fu_camera_cpu_budget", 0400, NULL,
				capture_status_show))
		pr_warn("tb132fu camera CPU budget observation unavailable\n");
	/* Registration is deliberately before the driver's late initcall. */
	if (cpufreq_get_current_driver())
		return guard_fail(0, "late_registration", -EBUSY);
	ret = cpufreq_register_notifier(&guard_notifier, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return guard_fail(0, "register_notifier", ret);
	guard_registered = true;
	pr_info("tb132fu_cpu_qos_guard: registered immutable diagnostic caps\n");
	return 0;
}
subsys_initcall(guard_init);

MODULE_DESCRIPTION("TB132FU diagnostic camera CPUFreq maximum QoS guard");
MODULE_LICENSE("GPL");
