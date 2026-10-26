/* SPDX-License-Identifier: GPL-2.0-only */
/* Separate, source-owned requests cannot be replaced by legacy PBM or PowerHAL.
 * All references remain reachable on partial acquisition or inverse failure.
 */
#define TB132FU_FLASH_CPU_POLICIES 3
struct tb132fu_flash_cpu_budget {
 struct cpufreq_policy *policy;
 struct freq_qos_request qos;
 const struct em_perf_domain *em;
 unsigned int frequency, power_mw;
 bool requested;
};
struct tb132fu_flash_budget {
 struct device *owner;
 struct tb132fu_flash_cpu_budget cpu[TB132FU_FLASH_CPU_POLICIES];
 struct tb132fu_flash_gpu_handle gpu;
 unsigned int count;
 u64 generation;
 u32 model_cpu_mw, gpu_mw, total_mw;
 bool poisoned, module_held;
};
static struct tb132fu_flash_budget *tb132fu_flash_budget_owner;
static u64 tb132fu_flash_budget_generation;

/* Same mutex serializes real legacy PBM provider removal. */
static struct tb132fu_flash_budget *tb132fu_flash_budget_find(
 const struct tb132fu_flash_budget_handle *h)
{
 struct tb132fu_flash_budget *b = tb132fu_flash_budget_owner;
 lockdep_assert_held(&pbm_mutex);
 return h && b && h->lease == b && h->generation == b->generation ? b : NULL;
}

static int tb132fu_flash_cpu_plan(struct tb132fu_flash_cpu_budget *c,
 u32 per_policy_mw)
{
 const struct em_perf_domain *em = em_cpu_get(c->policy->cpu);
 struct em_perf_state *table;
 u64 watts, cost;
 unsigned int i, cpus = cpumask_weight(c->policy->related_cpus), frequency = 0;
 int ret = -ENODEV;
 /* OPP registration in the selected6.12 uses physical micro-Watts. Artificial
  * or unscaled tables cannot acquire a milli-Watt budget by reinterpretation.
  */
 if (!em || !cpus || em_is_artificial(em) ||
     !(em->flags & EM_PERF_DOMAIN_MICROWATTS) ||
     em->nr_perf_states <= 0 || em->nr_perf_states > 128)
  return -ENODATA;
 rcu_read_lock();
 table = em_perf_state_from_pd((struct em_perf_domain *)em);
 if (!table) goto out;
 for (i = 0; i < em->nr_perf_states; i++) {
  if (!table[i].frequency || !table[i].power ||
      table[i].frequency > INT_MAX ||
      (i && (table[i].frequency <= table[i - 1].frequency ||
             table[i].power < table[i - 1].power))) { ret = -ERANGE; goto out; }
  if (check_mul_overflow((u64)table[i].power, (u64)cpus, &watts)) {
   ret = -ERANGE; goto out;
  }
  cost = DIV_ROUND_UP_ULL(watts, 1000);
  if (cost <= per_policy_mw && table[i].frequency <= c->policy->max) {
   frequency = table[i].frequency;
   c->power_mw = cost;
  }
 }
 if (!frequency) { ret = -ENOSPC; goto out; }
 c->em = em; c->frequency = frequency; ret = 0;
out:
 rcu_read_unlock();
 return ret;
}

static int tb132fu_flash_budget_ready_locked(struct tb132fu_flash_budget *b)
{
 unsigned int i;
 int ret;
 lockdep_assert_held(&pbm_mutex);
 if (b->poisoned || b->count != 3)
  return -EIO;
 for (i = 0; i < b->count; i++) {
  struct tb132fu_flash_cpu_budget *c = &b->cpu[i];
  unsigned int current_frequency = cpufreq_quick_get(c->policy->cpu);
  if (!c->requested || !freq_qos_request_active(&c->qos) ||
      c->qos.pnode.prio != c->frequency ||
      em_cpu_get(c->policy->cpu) != c->em ||
      freq_qos_read_value(&c->policy->constraints, FREQ_QOS_MAX) > c->frequency)
   return -ESTALE;
  /* qos update is asynchronous; actual policy/frequency must settle before
   * firing, rather than converting a positive qos return into readiness.
   */
  if (!current_frequency ||
      READ_ONCE(c->policy->max) > c->frequency ||
      current_frequency > c->frequency)
   return -EAGAIN;
 }
 ret = tb132fu_flash_gpu_ready(&b->gpu);
 return ret;
}

int tb132fu_flash_budget_acquire(struct device *owner, u32 voltage_mv,
 u32 imax_ma, u32 flash_mw, struct tb132fu_flash_budget_handle *out)
{
 struct tb132fu_flash_budget *b;
 struct cpufreq_policy *p;
 cpumask_t covered;
 u64 total, available, start;
 u32 minimum_gpu, per_policy;
 unsigned int cpu, i;
 int ret;
 if (!owner || !out || out->lease || out->generation ||
     voltage_mv < 3100 || voltage_mv > 4500 || !imax_ma ||
     imax_ma > 10000 || flash_mw != MAX_FLASH_POWER)
  return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 b = kzalloc(sizeof(*b), GFP_KERNEL);
 if (!b) return -ENOMEM;
 mutex_lock(&pbm_mutex);
 ret = -EBUSY;
 if (tb132fu_flash_budget_owner) goto fail_empty;
 ret = -ENODEV;
 /* Native owned CPU policies, physical EM tables, QoS requests and GPU lease
  * below establish readiness independently of the unused legacy PBM probe. */
 ret = -EOVERFLOW;
 if (tb132fu_flash_budget_generation == U64_MAX) goto fail_empty;
 total = div_u64((u64)voltage_mv * imax_ma, 1000);
 /* Conservative K52 modem reservation stays even if no modem load reported.
  * Flash never clamps an insufficient total upward to minimum CPU/GPU power.
  */
 ret = tb132fu_flash_gpu_min_mw(&minimum_gpu);
 if (ret) goto fail_empty;
 ret = -ENOSPC;
 if (!minimum_gpu || total > INT_MAX ||
     total <= (u64)MAX_MD1_POWER + flash_mw + minimum_gpu) goto fail_empty;
 available = total - MAX_MD1_POWER - flash_mw - minimum_gpu;
 per_policy = div_u64(available, TB132FU_FLASH_CPU_POLICIES);
 cpumask_clear(&covered);
 for_each_possible_cpu(cpu) {
  if (cpumask_test_cpu(cpu, &covered)) continue;
  p = cpufreq_cpu_get(cpu);
  if (!p) { ret = -ENODEV; goto fail_empty; }
  if (b->count == TB132FU_FLASH_CPU_POLICIES ||
      !cpumask_subset(p->related_cpus, cpu_possible_mask) ||
      cpumask_intersects(&covered, p->related_cpus)) {
   cpufreq_cpu_put(p); ret = -EXDEV; goto fail_empty;
  }
  cpumask_or(&covered, &covered, p->related_cpus);
  b->cpu[b->count].policy = p; b->count++;
 }
 if (b->count != TB132FU_FLASH_CPU_POLICIES ||
     !cpumask_equal(&covered, cpu_possible_mask)) { ret = -EXDEV; goto fail_empty; }
 for (i = 0; i < b->count; i++) {
  ret = tb132fu_flash_cpu_plan(&b->cpu[i], per_policy);
  if (ret) goto fail_empty;
  b->model_cpu_mw += b->cpu[i].power_mw;
 }
 b->total_mw = total;
 b->gpu_mw = total - MAX_MD1_POWER - flash_mw - b->model_cpu_mw;
 if (b->gpu_mw < minimum_gpu) { ret = -ENOSPC; goto fail_empty; }
 if (!try_module_get(THIS_MODULE)) { ret = -ENODEV; goto fail_empty; }
 b->module_held = true; b->owner = get_device(owner);
 b->generation = ++tb132fu_flash_budget_generation;
 tb132fu_flash_budget_owner = b;
 out->lease = b; out->generation = b->generation;
 /* From this publication on, any failure preserves a live cleanup handle. */
 for (i = 0; i < b->count; i++) {
  ret = freq_qos_add_request(&b->cpu[i].policy->constraints,
   &b->cpu[i].qos, FREQ_QOS_MAX, b->cpu[i].frequency);
  if (ret < 0) goto fail_owned;
  b->cpu[i].requested = true;
 }
 ret = tb132fu_flash_gpu_acquire(b->gpu_mw, &b->gpu);
 if (ret) goto fail_owned;
 start = ktime_get_ns();
 do {
  ret = tb132fu_flash_budget_ready_locked(b);
  if (ret != -EAGAIN) break;
  if (ktime_get_ns() - start >= 100 * NSEC_PER_MSEC) {
   ret = -ETIMEDOUT; break;
  }
  usleep_range(1000, 2000);
 } while (true);
 if (ret) goto fail_owned;
 mutex_unlock(&pbm_mutex);
 return 0;
fail_owned:
 b->poisoned = true;
 mutex_unlock(&pbm_mutex);
 return ret;
fail_empty:
 for (i = 0; i < b->count; i++) cpufreq_cpu_put(b->cpu[i].policy);
 mutex_unlock(&pbm_mutex); kfree(b); return ret;
}

int tb132fu_flash_budget_ready(const struct tb132fu_flash_budget_handle *h)
{
 struct tb132fu_flash_budget *b;
 int ret = -ESTALE;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 mutex_lock(&pbm_mutex);
 b = tb132fu_flash_budget_find(h);
 if (b) ret = tb132fu_flash_budget_ready_locked(b);
 mutex_unlock(&pbm_mutex);
 return ret;
}

int tb132fu_flash_budget_release(struct tb132fu_flash_budget_handle *h)
{
 struct tb132fu_flash_budget *b;
 unsigned int i;
 int ret = -ESTALE;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 mutex_lock(&pbm_mutex);
 b = tb132fu_flash_budget_find(h);
 if (!b) goto out;
 /* Caller has already proved physical OFF/drain. Remove only actual owned
  * requests, and retain the complete registry on the first inverse failure.
  */
 if (b->gpu.generation) {
  ret = tb132fu_flash_gpu_release(&b->gpu);
  if (ret) goto failed;
 }
 for (i = 0; i < b->count; i++) {
  if (!b->cpu[i].requested) continue;
  ret = freq_qos_remove_request(&b->cpu[i].qos);
  if (ret < 0) goto failed;
  b->cpu[i].requested = false;
 }
 for (i = 0; i < b->count; i++) cpufreq_cpu_put(b->cpu[i].policy);
 put_device(b->owner);
 tb132fu_flash_budget_owner = NULL;
 h->lease = NULL; h->generation = 0;
 if (b->module_held) module_put(THIS_MODULE);
 kfree(b); ret = 0; goto out;
failed:
 b->poisoned = true;
out:
 mutex_unlock(&pbm_mutex);
 return ret;
}
