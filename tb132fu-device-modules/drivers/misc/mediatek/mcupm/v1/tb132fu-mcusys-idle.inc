#include <linux/suspend.h>
/* Fitted K52 firmware ABI. SET/SUBMIT a0 is opaque, never an ACK. */
#include <linux/arm-smccc.h>
#include <linux/of_address.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
struct mcusys_wake_desc { const char *path, *target; u32 preserve, index, irq, type, category, source; };
static const struct mcusys_wake_desc mcusys_wakes[] = {
 { "/mtk_lpm/irq-remain-list/edge_keypad", "/kp@10010000", 1, 0, 106, 1, 0, 4 },
 { "/mtk_lpm/irq-remain-list/edge_mdwdt", "/mddriver", 1, 0, 110, 1, 2147483648, 33554432 },
 { "/mtk_lpm/irq-remain-list/level_vpu_core0", "/vpu_core0@19030000", 0, 0, 451, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_vpu_core1", "/vpu_core1@19031000", 0, 0, 452, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_vpu_core2", "/vpu_core2@19032000", 0, 0, 453, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mtk_mdla0", "/mdla@19036000", 0, 0, 445, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mtk_mdla1", "/mdla@19036000", 0, 1, 446, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_edma0", "/edma0@19027000", 0, 0, 447, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_edma1", "/edma1@19028000", 0, 0, 448, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mali0", "/mali@13000000", 0, 0, 394, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mali1", "/mali@13000000", 0, 1, 395, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mali2", "/mali@13000000", 0, 2, 396, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mali3", "/mali@13000000", 0, 3, 397, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_mali4", "/mali@13000000", 0, 4, 398, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_i2c0", "/i2c0@11015000", 0, 0, 144, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_btif_tx", "/btif@1100c000", 0, 1, 184, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_btif_rx", "/btif@1100c000", 0, 2, 185, 4, 0, 0 },
 { "/mtk_lpm/irq-remain-list/level_bt", "/bt@18000000", 0, 0, 408, 4, 0, 0 },
};
static const char * const mcusys_resources[] = {
 "/mtk_lpm/resource-ctrl-list/bus26m", "/mtk_lpm/resource-ctrl-list/infra",
 "/mtk_lpm/resource-ctrl-list/syspll", "/mtk_lpm/resource-ctrl-list/dram_s0",
 "/mtk_lpm/resource-ctrl-list/dram_s1" };
static const char * const mcusys_constraints[] = {
 "/mtk_lpm/constraint-list/rc_bus26m", "/mtk_lpm/constraint-list/rc_syspll",
 "/mtk_lpm/constraint-list/rc_dram" };
static unsigned long mcusys_smc(unsigned int user, unsigned int id,
 unsigned long action, unsigned long a, unsigned long b)
{
 struct arm_smccc_res r;
 arm_smccc_smc(0xc2000507, 0xda000000 | (user << 16) | id,
  action, a, b, 0, 0, 0, &r);
 return r.a0;
}

#define TB132FU_SPM_PHYS		0x10006000
#define TB132FU_SPM_SIZE		0x1000
#define TB132FU_PCM_CON1		0x01c
#define TB132FU_PCM_TIMER_VAL		0x030
#define TB132FU_PCM_WDT_VAL		0x034
#define TB132FU_PCM_TIMER_EN		BIT(5)
#define TB132FU_PCM_WDT_EN		BIT(8)
#define TB132FU_PCM_WDT_WAKE_MODE	BIT(9)
#define TB132FU_DRAM_TIMER		0x00028000U
#define TB132FU_DRAM_PCM_WDT		0x00118000U
#define TB132FU_DRAM_CON1_MUTABLE	(TB132FU_PCM_TIMER_EN | \
					 TB132FU_PCM_WDT_EN | \
					 TB132FU_PCM_WDT_WAKE_MODE)

/* This is a read-only observation mapping of the already owned SPM range.
 * Do not request the region: /spmtwam@10006000 remains a separate owner. */
static int tb132fu_mcupm_system_dram_map(struct mcupm_board_owner *o)
{
 struct device_node *n, *canonical, *twam;
 struct resource res, twam_res;
 int ret = -EXDEV;

 n=of_find_node_by_path("/sleep@10006000");
 canonical=n ? of_find_node_by_path("/sleep@10006000") : NULL;
 twam=of_find_node_by_path("/spmtwam@10006000");
 if(!n || !canonical || n!=canonical || !of_device_is_available(n) ||
    of_node_check_flag(n,OF_DYNAMIC) ||
    !of_device_is_compatible(n,"mediatek,sleep") ||
    of_address_to_resource(n,0,&res) || res.start!=TB132FU_SPM_PHYS ||
    resource_size(&res)!=TB132FU_SPM_SIZE)
  goto out;
 /* The second fitted node proves this mapping is shared observation, not a
  * claim over the display/TWAM owner. No platform-device lookup or write. */
 if(!twam || twam==n || !of_device_is_available(twam) ||
    of_node_check_flag(twam,OF_DYNAMIC) ||
    of_address_to_resource(twam,0,&twam_res) ||
    twam_res.start!=res.start || resource_size(&twam_res)!=resource_size(&res))
  goto out;
 o->system_dram_spm=devm_ioremap(&o->pdev->dev,res.start,resource_size(&res));
 ret=o->system_dram_spm ? 0 : -ENOMEM;
out:
 of_node_put(twam);of_node_put(canonical);of_node_put(n);return ret;
}

/* Cached existing readpoints only. Bits 0..3 mean context9/CON1/TIMER/WDT.
 * Fields in a stage are not an atomic hardware snapshot. In particular CLR's
 * existing inverse never reads WDT, so its restore bit remains unavailable. */
struct tb132fu_pcm_diag_stage { u32 mask, word[4]; int context_get_error; bool started; };
struct tb132fu_pcm_diag {
 u64 owner_state, owner_generation, system_generation, episode;
 struct tb132fu_pcm_diag_stage stage[3];
};
static struct tb132fu_pcm_diag tb132fu_pcm_diag;
/* The caller holds the permanent owner's idle_lock; value is an existing read. */
static u32 system_dram_diag_reg(bool capture, unsigned int stage,
 unsigned int field, u32 value)
{
 if (capture) {
  tb132fu_pcm_diag.stage[stage].word[field] = value;
  tb132fu_pcm_diag.stage[stage].mask |= BIT(field);
 }
 return value;
}
static void system_dram_diag_context(unsigned int stage, int ret, u32 value)
{
 tb132fu_pcm_diag.stage[stage].context_get_error = ret;
 if (!ret) system_dram_diag_reg(true, stage, 0, value);
}
static int mcupm_system_pcm_diag_get(char *buffer, const struct kernel_param *kp)
{
 struct mcupm_board_owner *o = READ_ONCE(mcupm_board_owner);
 struct tb132fu_pcm_diag s = {};
 static const char * const names[] = { "saved", "armed", "restored" };
 int ret = 0, n; unsigned int i;
 if (!o || !smp_load_acquire(&mcupm_idle_owner_permanent)) ret = -ENODEV;
 else if (!mutex_trylock(&o->idle_lock)) ret = -EBUSY;
 else { s = tb132fu_pcm_diag; mutex_unlock(&o->idle_lock); }
 n = scnprintf(buffer, PAGE_SIZE, "version=1 ready=%u owner_state=%llu owner_generation=%llu system_generation=%llu episode=%llu snapshot_ret=%d cached_only=1\n",
  !!(s.stage[0].mask | s.stage[1].mask | s.stage[2].mask), s.owner_state,
  s.owner_generation, s.system_generation, s.episode, ret);
 for (i = 0; i < ARRAY_SIZE(s.stage); i++) {
  struct tb132fu_pcm_diag_stage *v = &s.stage[i];
  n += scnprintf(buffer+n, PAGE_SIZE-n, "stage=%s mask=%u context9=%u con1=%u timer=%u wdt=%u context_get_error=%d\n",
   names[i], v->mask, v->word[0], v->word[1], v->word[2], v->word[3], v->context_get_error);
 }
 return n;
}
static const struct kernel_param_ops mcupm_system_pcm_diag_ops = {
 .get = mcupm_system_pcm_diag_get,
};
module_param_cb(fitted_system_pcm_snapshot, &mcupm_system_pcm_diag_ops, NULL, 0400);

/* Complete selected K52 mt6885_get_wakeup_status() raw field set, plus
 * the already authenticated PCM deadline registers. No acknowledgement or
 * clear-on-read registers: these are K52's normal read-only logger accesses.
 * Each stage is a sequential observation, not an atomic hardware epoch. */
struct tb132fu_spm_diag_field { const char *name; u32 offset; };
static const struct tb132fu_spm_diag_field tb132fu_spm_diag_fields[] = {
 { "con1", 0x01c },
 { "timer", 0x030 },
 { "wdt", 0x034 },
 { "r12", 0x634 },
 { "r12_ext", 0x138 },
 { "raw_sta", 0x138 },
 { "raw_ext_sta", 0x13c },
 { "md32pcm_wakeup_sta", 0x130 },
 { "md32pcm_event_sta", 0x134 },
 { "src_req", 0x0b8 },
 { "wake_misc", 0x63c },
 { "timer_out", 0x640 },
 { "r13", 0x110 },
 { "idle_sta", 0x160 },
 { "req_sta0", 0x114 },
 { "req_sta1", 0x118 },
 { "req_sta2", 0x11c },
 { "req_sta3", 0x168 },
 { "req_sta4", 0x12c },
 { "cg_check_sta", 0x1f4 },
 { "debug_flag", 0x84c },
 { "debug_flag1", 0x850 },
 { "b_sw_flag0", 0x62c },
 { "b_sw_flag1", 0x630 },
 { "isr", 0x128 },
 { "sw_flag0", 0x600 },
 { "sw_flag1", 0x608 },
 { "clk_settle", 0x010 },
};
struct tb132fu_spm_return_stage {
 bool captured, available;
 int result, read_error;
 u64 fast_ns;
 u32 task, word[ARRAY_SIZE(tb132fu_spm_diag_fields)];
};
struct tb132fu_spm_return_diag {
 u64 owner_generation, system_generation, episode;
 struct tb132fu_spm_return_stage stage[3];
};
static struct tb132fu_spm_return_diag tb132fu_spm_return_diag;
/* Existing permanent owner idle_lock is held. Mapping and ownership survive
 * the private inverse; capture it before any later devres lifetime ends. */
static void system_dram_return_diag_locked(struct mcupm_board_owner *o,
 unsigned int stage, int result)
{
 struct tb132fu_spm_return_diag *s = &tb132fu_spm_return_diag;
 struct tb132fu_spm_return_stage *v;
 unsigned int i;
 if (stage >= ARRAY_SIZE(s->stage) || !o->system_dram_generation ||
     s->owner_generation != o->system_dram_generation ||
     s->system_generation != o->system_dram_system_generation ||
     s->episode != o->system_dram_episode) return;
 v = &s->stage[stage];
 if (v->captured) return;
 v->captured = true; v->result = result;
 v->fast_ns = ktime_get_mono_fast_ns();
 v->available = o->system_dram_spm && READ_ONCE(o->mcusys_ready) &&
  smp_load_acquire(&mcupm_idle_owner_permanent);
 if (!v->available) { v->read_error = -ENODEV; return; }
 v->task = mcupm_idle_read(o, MCUPM_IDLE_TASK);
 for (i = 0; i < ARRAY_SIZE(tb132fu_spm_diag_fields); i++)
  v->word[i] = readl(o->system_dram_spm + tb132fu_spm_diag_fields[i].offset);
}
/* Diagnostic misses never wait for idle_lock or affect the caller's result.
 * This coordinator hook is after CPU/tick drain, before TASK wait, not the
 * first architectural CPU return or proof TASK had not already changed. */
static void system_dram_return_diag_capture(struct mcupm_board_owner *o,
 unsigned int stage, int result)
{
 if (!o || !smp_load_acquire(&mcupm_idle_owner_permanent) ||
     in_atomic() || in_interrupt() || irqs_disabled() ||
     !mutex_trylock(&o->idle_lock)) return;
 if (o->system_dram_active)
  system_dram_return_diag_locked(o, stage, result);
 mutex_unlock(&o->idle_lock);
}
static int mcupm_system_spm_return_get(char *buffer, const struct kernel_param *kp)
{
 struct mcupm_board_owner *o = READ_ONCE(mcupm_board_owner);
 struct tb132fu_spm_return_diag s = {};
 static const char * const names[] = { "native_return_before_task_wait", "after_task_ready", "post_inverse" };
 unsigned int i, f; int ret = 0, n;
 if (!o || !smp_load_acquire(&mcupm_idle_owner_permanent)) ret = -ENODEV;
 else if (!mutex_trylock(&o->idle_lock)) ret = -EBUSY;
 else { s = tb132fu_spm_return_diag; mutex_unlock(&o->idle_lock); }
 n = scnprintf(buffer, PAGE_SIZE, "version=1 ready=%u owner_generation=%llu system_generation=%llu episode=%llu snapshot_ret=%d cached_only=1 sequential_reads=1\n",
  s.stage[0].captured || s.stage[1].captured || s.stage[2].captured,
  s.owner_generation, s.system_generation, s.episode, ret);
 for (i = 0; i < ARRAY_SIZE(s.stage); i++) {
  struct tb132fu_spm_return_stage *v = &s.stage[i];
  n += scnprintf(buffer+n, PAGE_SIZE-n, "stage=%s captured=%u available=%u result=%d read_error=%d fast_ns=%llu task=%u",
   names[i], v->captured, v->available, v->result, v->read_error, v->fast_ns, v->task);
  for (f = 0; f < ARRAY_SIZE(tb132fu_spm_diag_fields); f++)
   n += scnprintf(buffer+n, PAGE_SIZE-n, " %s=%u", tb132fu_spm_diag_fields[f].name, v->word[f]);
  n += scnprintf(buffer+n, PAGE_SIZE-n, " is_abort=%u\n",
   (v->word[20] & 0x2400U) | (v->word[21] & 0x1f800080U));
 }
 return n;
}
static const struct kernel_param_ops mcupm_system_spm_return_ops = {
 .get = mcupm_system_spm_return_get,
};
module_param_cb(fitted_system_spm_return_snapshot, &mcupm_system_spm_return_ops, NULL, 0400);

static int system_dram_budget(u64 deadline_ns)
{
 return !deadline_ns || ktime_get_boottime_ns() >= deadline_ns ? -ETIME : 0;
}

static int system_dram_context_get(u32 *value)
{
 unsigned long result;
 if(!value)return -EINVAL;
 result=mcusys_smc(1,2,4,9,0);
 if(result>U32_MAX)return -EOVERFLOW;
 *value=result;return 0;
}

/* K52's fitted RC_CNT route: SUSPEND user1, uid6, GET4, rc-id2.  This is
 * diagnostic only.  Unsupported/error observations never alter PM safety. */
static int system_dram_rc_get(u32 *value)
{
 unsigned long result;
 if(!value)return -EINVAL;
 result=mcusys_smc(1,6,4,2,0);
 if(result>U32_MAX)return -EOVERFLOW;
 /* Some fitted firmware paths return a zero-extended W0 error sentinel.
  * It is not a valid counter observation even though it fits in u32. */
 if((u32)result==U32_MAX)return -EOPNOTSUPP;
 *value=result;return 0;
}

static void system_dram_rc_finish_locked(struct mcupm_board_owner *o)
{
 u32 after=0,delta=0;
 int ret;
 if(!o->system_dram_rc_current)return;
 ret=system_dram_rc_get(&after);
 o->system_dram_rc_observed_cycles++;
 if(!o->system_dram_rc_first_system_generation)
  o->system_dram_rc_first_system_generation=o->system_dram_system_generation;
 if(o->system_dram_rc_last_system_generation &&
    o->system_dram_system_generation!=o->system_dram_rc_last_system_generation+1)
  o->system_dram_rc_sequence_errors++;
 o->system_dram_rc_last_system_generation=o->system_dram_system_generation;
 o->system_dram_rc_after=after;
 o->system_dram_rc_last_error=ret ?: o->system_dram_rc_before_error;
 o->system_dram_rc_last_available=false;
 if(!ret&&o->system_dram_rc_before_available) {
  delta=after-o->system_dram_rc_before;
  o->system_dram_rc_delta=delta;
  /* Retain small unsigned wrap. An implausibly large jump is an unavailable
   * optional observation, not progress for this bounded transaction. */
  if(delta<=1000000U) {
   o->system_dram_rc_last_available=true;
   if(delta)o->system_dram_rc_positive_cycles++;
  } else {
   o->system_dram_rc_last_error=-ERANGE;
   o->system_dram_rc_unavailable_cycles++;
  }
 } else {
  o->system_dram_rc_delta=0;
  o->system_dram_rc_unavailable_cycles++;
 }
 o->system_dram_rc_current=false;
 o->system_dram_rc_before_available=false;
}

#include "../../../../../../drivers/cpuidle/tb132fu-standby-profile.h"

static int system_dram_armed_locked(struct mcupm_board_owner *o)
{
 u32 con1; bool capture;
 if (!o->system_dram_dwell_seconds)
  return o->system_dram_active && o->system_dram_generation ? 0 : -ESTALE;
 if(!o->system_dram_spm || !o->system_dram_context_attempted ||
    !o->system_dram_pcm_attempted || !o->system_dram_active)
  return -ESTALE;
 capture=!tb132fu_pcm_diag.stage[1].started;
 tb132fu_pcm_diag.stage[1].started=true;
 con1=system_dram_diag_reg(capture,1,1,readl(o->system_dram_spm+TB132FU_PCM_CON1));
 if(system_dram_diag_reg(capture,1,2,readl(o->system_dram_spm+TB132FU_PCM_TIMER_VAL))!=o->system_dram_timer_request ||
    system_dram_diag_reg(capture,1,3,readl(o->system_dram_spm+TB132FU_PCM_WDT_VAL))!=o->system_dram_timer_request+30U*32768U ||
    !(con1&TB132FU_PCM_WDT_EN) || (con1&TB132FU_PCM_WDT_WAKE_MODE) ||
    ((con1^o->system_dram_pcm_con1)&~TB132FU_DRAM_CON1_MUTABLE)) {
  return -EIO;
 }
 return 0;
}

/* owner->idle_lock is held. Always try both inverse halves and preserve the
 * first error. Context is restored before CLR, matching the fitted firmware. */
static int system_dram_retire_locked(struct mcupm_board_owner *o, bool release_owner)
{
 u32 value, con1;
 int ret=0,check;
 if(o->system_dram_context_attempted) {
  (void)mcusys_smc(1,2,1,9,o->system_dram_context9);
  check=system_dram_context_get(&value);
  system_dram_diag_context(2,check,check ? 0 : value);
  if(!check && value!=o->system_dram_context9)check=-EIO;
  if(check&&!ret)ret=check;
 }
 if(o->system_dram_pcm_attempted) {
  /* The final argument is the saved hardware timer. Passing zero would make
   * the fitted CLR path write zero to address 0x10006030 instead of restoring
   * this transaction. */
  (void)mcusys_smc(2,1,2,0,o->system_dram_pcm_timer);
  con1=system_dram_diag_reg(true,2,1,readl(o->system_dram_spm+TB132FU_PCM_CON1));
  if((con1&(TB132FU_PCM_WDT_EN|TB132FU_PCM_WDT_WAKE_MODE)) ||
     system_dram_diag_reg(true,2,2,readl(o->system_dram_spm+TB132FU_PCM_TIMER_VAL))!=o->system_dram_pcm_timer ||
     ((con1^o->system_dram_pcm_con1)&~TB132FU_DRAM_CON1_MUTABLE)) {
   if(!ret)ret=-EIO;
  }
 }
 if (tb132fu_spm_return_diag.stage[0].captured || tb132fu_spm_return_diag.stage[1].captured)
  system_dram_return_diag_locked(o, 2, ret);
 if(ret) {
  if(!o->system_dram_error)o->system_dram_error=ret;
  o->system_dram_active=false;
  return ret;
 }
 o->system_dram_context_attempted=false;
 o->system_dram_pcm_attempted=false;
 o->system_dram_active=false;
 if (release_owner) o->system_dram_generation=0;
 return 0;
}
static int system_dram_restore_locked(struct mcupm_board_owner *o)
{
 return system_dram_retire_locked(o, true);
}

int tb132fu_mcupm_system_dram_prepare(u64 owner_state,u64 owner_generation,
 u64 system_generation,u64 deadline_ns,u64 episode,u32 timer_ticks)
{
 struct mcupm_board_owner *o;
 u32 value;
 int cleanup,rc_ret,ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;
 if(!owner_state || !owner_generation || !system_generation || !deadline_ns ||
    in_atomic() || in_interrupt() || irqs_disabled())
  return -EINVAL;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->system_dram_error){ret=o->system_dram_error;goto out;}
 if(o->system_dram_generation || o->system_dram_active || o->system_dram_context_attempted ||
    o->system_dram_pcm_attempted){ret=-EBUSY;goto out;}
 if(!READ_ONCE(o->mcusys_ready) || !tb132fu_mcupm_idle_ready_atomic()) {
  ret=-EUCLEAN;goto out;
 }
 ret=system_dram_budget(deadline_ns);if(ret)goto out;
 tb132fu_pcm_diag=(struct tb132fu_pcm_diag) { .owner_state=owner_state,
  .owner_generation=owner_generation, .system_generation=system_generation, .episode=episode };
 tb132fu_spm_return_diag=(struct tb132fu_spm_return_diag) {
  .owner_generation=owner_generation, .system_generation=system_generation, .episode=episode };
 /* Effective PCM bound may belong to the separate one-shot ordinary guard;
  * the policy remains dwell0 while the guarded coordinator owns bounded retry. */
 /* Ordinary software-owned PM does not issue the reset-backed PCM SET. */
 if (!tb132fu_system_pm_counterless()) { ret=-EOPNOTSUPP; goto out; }
 o->system_dram_dwell_seconds=0;
 o->system_dram_timer_request=0;
 if (episode && (!timer_ticks ||
     timer_ticks > TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS * 32768U)) {
  ret=-EINVAL; goto out;
 }

 o->system_dram_episode=episode;o->system_dram_episode_returned=0;
 /* Unguarded native standby does not borrow context/PCM fields. */
 if (!o->system_dram_dwell_seconds) goto owner;
 /* Every read-only snapshot precedes the first mutation. */
 ret=system_dram_context_get(&value);
 system_dram_diag_context(0,ret,ret ? 0 : value);if(ret)goto out;
 o->system_dram_context9=value;
 o->system_dram_pcm_timer=system_dram_diag_reg(true,0,2,readl(o->system_dram_spm+TB132FU_PCM_TIMER_VAL));
 o->system_dram_pcm_wdt=system_dram_diag_reg(true,0,3,readl(o->system_dram_spm+TB132FU_PCM_WDT_VAL));
 o->system_dram_pcm_con1=system_dram_diag_reg(true,0,1,readl(o->system_dram_spm+TB132FU_PCM_CON1));
 /* SET clears wake-only bit9 and CLR is only proven to clear bit8.  Refuse
  * a prior bit9 state that this transaction cannot faithfully restore. */
 if(o->system_dram_pcm_con1 &
    (TB132FU_PCM_WDT_EN | TB132FU_PCM_WDT_WAKE_MODE)) {
  ret=-EBUSY;goto out;
 }
 /* The initial context GET may itself consume the AP10 window.  Do not
  * publish mutation ownership or issue SET after that read-only snapshot
  * unless the absolute owner deadline is still live. */
 ret=system_dram_budget(deadline_ns);if(ret)goto out;
owner:
 o->system_dram_generation=owner_generation;
 o->system_dram_system_generation=system_generation;
 o->system_dram_rc_owner_state=owner_state;
 o->system_dram_rc_owner_generation=owner_generation;
 o->system_dram_rc_current=true;
 o->system_dram_rc_before_available=false;
 o->system_dram_rc_last_available=false;
 o->system_dram_rc_before_error=0;
 o->system_dram_rc_last_error=0;
 rc_ret=system_dram_rc_get(&o->system_dram_rc_before);
 if(rc_ret)o->system_dram_rc_before_error=rc_ret;
 else o->system_dram_rc_before_available=true;
 /* The optional GET may consume time.  It never gates by its result, but the
  * absolute owner deadline must still be live before the first mutation. */
 ret=system_dram_budget(deadline_ns);if(ret)goto rc_clear;
 /* Attempt ownership is visible before either SMC, because a returned a0 is
  * opaque and timeout after the call cannot prove that firmware did nothing. */
 if (!o->system_dram_dwell_seconds) { o->system_dram_active=true; goto out; }
 o->system_dram_context_attempted=true;
 (void)mcusys_smc(1,2,1,9,o->system_dram_timer_request);
 ret=system_dram_budget(deadline_ns);
 if(!ret) { ret=system_dram_context_get(&value);
  system_dram_diag_context(1,ret,ret ? 0 : value); }
 if(!ret && value!=o->system_dram_timer_request)ret=-EIO;
 if(ret)goto inverse;
 o->system_dram_pcm_attempted=true;
 (void)mcusys_smc(2,1,1,0,o->system_dram_timer_request);
 ret=system_dram_budget(deadline_ns);
 o->system_dram_active=true;
 if(!ret)ret=system_dram_armed_locked(o);
 if(!ret)goto out;
inverse:
 cleanup=system_dram_restore_locked(o);
 /* Preserve the forward failure as the operation's first cause. A failed
  * inverse is independently sticky in system_dram_error and will fail-stop
  * the coordinator's later checked retirement. */
 (void)cleanup;
rc_clear:
 o->system_dram_rc_current=false;
 o->system_dram_rc_before_available=false;
out:
 mutex_unlock(&o->idle_lock);return ret;
}


int tb132fu_mcupm_system_dram_episode_return(u64 generation,u64 system_generation,u64 episode,u64 deadline)
{
 struct mcupm_board_owner *o;u32 context,con1;int ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;
 if(!generation || !system_generation || !episode ||
    in_atomic() || in_interrupt() || irqs_disabled())return -EINVAL;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->system_dram_error)ret=o->system_dram_error;
 else if(o->system_dram_generation!=generation ||
    o->system_dram_system_generation!=system_generation ||
    o->system_dram_episode!=episode)ret=-ESTALE;
 else if(o->system_dram_episode_returned==episode)ret=-EALREADY;
 else if (!o->system_dram_dwell_seconds) {
  if (!o->system_dram_active || o->system_dram_context_attempted ||
      o->system_dram_pcm_attempted) ret=-ESTALE;
  else {
   ret=system_dram_budget(deadline);
   if (!ret) ret=system_dram_retire_locked(o, false);
   if (!ret) o->system_dram_episode_returned=episode;
  }
 }
 else if(!o->system_dram_active || !o->system_dram_context_attempted ||
    !o->system_dram_pcm_attempted || !o->system_dram_spm)ret=-ESTALE;
 else {
  ret=system_dram_budget(deadline);
  if(!ret)ret=system_dram_context_get(&context);
  if(!ret && context!=o->system_dram_timer_request)ret=-EIO;
  con1=readl(o->system_dram_spm+TB132FU_PCM_CON1);
  /* Local architectural return need not have entered common firmware. Both
   * native-disarmed and exactly-owned still-armed outcomes retire explicitly.
   * Diagnostic counters/debug values never decide this hardware contract. */
  if(!ret && (con1&TB132FU_PCM_WDT_EN))ret=system_dram_armed_locked(o);
  else if(!ret && ((con1&TB132FU_PCM_WDT_WAKE_MODE) ||
    readl(o->system_dram_spm+TB132FU_PCM_TIMER_VAL)!=o->system_dram_timer_request ||
    ((con1^o->system_dram_pcm_con1)&~TB132FU_DRAM_CON1_MUTABLE)))ret=-EIO;
  if(!ret)ret=system_dram_budget(deadline);
  if(!ret)ret=system_dram_retire_locked(o, false);
  if(!ret)ret=system_dram_budget(deadline);
  if(!ret)o->system_dram_episode_returned=episode;
 }
 if(ret && !o->system_dram_error)o->system_dram_error=ret;
 mutex_unlock(&o->idle_lock);return ret;
}
int tb132fu_mcupm_system_dram_rearm(u64 generation,u64 system_generation,
 u64 previous,u64 episode,u32 timer_ticks,u64 deadline)
{
 struct mcupm_board_owner *o;u32 context;int ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;
 if(!generation || !system_generation || !previous || episode<=previous || !timer_ticks ||
    timer_ticks>TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS*32768U ||
    in_atomic() || in_interrupt() || irqs_disabled())return -EINVAL;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->system_dram_error){ret=o->system_dram_error;goto out;}
 if (!o->system_dram_dwell_seconds) {
  if (!tb132fu_system_pm_counterless() || o->system_dram_active ||
      o->system_dram_context_attempted || o->system_dram_pcm_attempted ||
      o->system_dram_generation!=generation ||
      o->system_dram_system_generation!=system_generation ||
      o->system_dram_episode!=previous ||
      o->system_dram_episode_returned!=previous) { ret=-ESTALE; goto fail; }
  ret=system_dram_budget(deadline); if (ret) goto fail;
  o->system_dram_episode=episode; o->system_dram_timer_request=0;
  tb132fu_pcm_diag.episode=episode;
  tb132fu_pcm_diag.stage[1]=(struct tb132fu_pcm_diag_stage) {};
  tb132fu_spm_return_diag=(struct tb132fu_spm_return_diag) {
   .owner_generation=generation, .system_generation=system_generation, .episode=episode };
  o->system_dram_active=true;
  goto out;
 }
 if((o->system_dram_dwell_seconds!=60 &&
     o->system_dram_dwell_seconds!=TB132FU_STANDBY_PCM_MAX_SECONDS &&
     o->system_dram_dwell_seconds!=TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS) ||
    timer_ticks>o->system_dram_dwell_seconds*32768U){ret=-EINVAL;goto out;}
 if(o->system_dram_active || o->system_dram_context_attempted || o->system_dram_pcm_attempted ||
    !o->system_dram_spm ||
    o->system_dram_generation!=generation || o->system_dram_system_generation!=system_generation ||
    o->system_dram_episode!=previous || o->system_dram_episode_returned!=previous){ret=-ESTALE;goto fail;}
 ret=system_dram_budget(deadline);if(ret)goto fail;
 /* Reauthenticate the retired epoch before publishing either new mutation.
  * WDT_VAL is not restored by CLR and is not a retired-state predicate. */
 ret=system_dram_context_get(&context);
 if(!ret && context!=o->system_dram_context9)ret=-EIO;
 if(!ret) {
  u32 con1=readl(o->system_dram_spm+TB132FU_PCM_CON1);
  if((con1&(TB132FU_PCM_WDT_EN|TB132FU_PCM_WDT_WAKE_MODE)) ||
     readl(o->system_dram_spm+TB132FU_PCM_TIMER_VAL)!=o->system_dram_pcm_timer ||
     ((con1^o->system_dram_pcm_con1)&~TB132FU_DRAM_CON1_MUTABLE))ret=-EIO;
 }
 if(!ret)ret=system_dram_budget(deadline);
 if(ret)goto fail;
 /* Both original snapshots remain immutable across every attempted rearm. */
 o->system_dram_episode=episode;o->system_dram_timer_request=timer_ticks;
 tb132fu_pcm_diag.episode=episode;tb132fu_pcm_diag.stage[1]=(struct tb132fu_pcm_diag_stage) {};
 tb132fu_spm_return_diag=(struct tb132fu_spm_return_diag) {
  .owner_generation=generation, .system_generation=system_generation, .episode=episode };
 o->system_dram_context_attempted=true;
 (void)mcusys_smc(1,2,1,9,timer_ticks);
 ret=system_dram_budget(deadline);
 if(!ret) { ret=system_dram_context_get(&context);
  system_dram_diag_context(1,ret,ret ? 0 : context); }
 if(!ret && context!=timer_ticks)ret=-EIO;
 if(!ret)ret=system_dram_budget(deadline);
 if(ret)goto fail;
 o->system_dram_pcm_attempted=true;
 (void)mcusys_smc(2,1,1,0,timer_ticks);
 o->system_dram_active=true;
 ret=system_dram_budget(deadline);
 if(!ret)ret=system_dram_armed_locked(o);
 if(!ret)goto out;
fail:
 if(!o->system_dram_error)o->system_dram_error=ret;
out:
 mutex_unlock(&o->idle_lock);return ret;
}

int tb132fu_mcupm_system_dram_validate(u64 generation)
{
 struct mcupm_board_owner *o;
 u32 context;
 int ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;
 if(!generation || in_atomic() || in_interrupt() || irqs_disabled())return -EINVAL;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->system_dram_error)ret=o->system_dram_error;
 else if(o->system_dram_generation!=generation)ret=-ESTALE;
 else {
  ret=o->system_dram_dwell_seconds ? system_dram_context_get(&context) : 0;
  if(!ret && o->system_dram_dwell_seconds && context!=o->system_dram_timer_request)ret=-EIO;
  if(!ret)ret=system_dram_armed_locked(o);
 }
 mutex_unlock(&o->idle_lock);return ret;
}

int tb132fu_mcupm_system_dram_restore(u64 generation)
{
 struct mcupm_board_owner *o;
 int inverse;
 int ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;
 if(!generation || in_atomic() || in_interrupt() || irqs_disabled())return -EINVAL;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->system_dram_generation && o->system_dram_generation!=generation)
  ret=-ESTALE;
 else if(!o->system_dram_active && !o->system_dram_context_attempted && !o->system_dram_pcm_attempted) {
  ret=o->system_dram_error;
  /* A successfully retired epoch still owns the outer lease. Final release
   * is idempotent and never reissues firmware writes for that epoch. */
  if(!ret && o->system_dram_generation) {
   if(o->system_dram_episode_returned!=o->system_dram_episode)ret=-ESTALE;
   else {system_dram_rc_finish_locked(o);o->system_dram_generation=0;}
  }
 }
 else {
  /* All CPUs have drained and the caller has authenticated awake AP hardware.
   * Capture the optional GET before either owned inverse half, then always
   * execute the inverse even when the observation is unavailable. */
  system_dram_rc_finish_locked(o);
  inverse=system_dram_restore_locked(o);
  ret=inverse ?: o->system_dram_error;
 }
 mutex_unlock(&o->idle_lock);return ret;
}
/* Called by the owning guardian at its final nonblocking publication fence. */
void tb132fu_mcupm_mcusys_arming_expired(void)
{
 struct mcupm_board_owner *o=READ_ONCE(mcupm_board_owner);
 if (!o || !READ_ONCE(o->mcusys_mutated)) return;
 WRITE_ONCE(o->mcusys_error, -ETIME);
 WRITE_ONCE(o->mcusys_ready, false);
}
/* A nonreturning provider/SMC remains bounded only by the real watchdog.
 * Never feed ARMING. Expiry after firmware mutation is sticky, even if a
 * previous provider result would otherwise be a clean busy refusal. */
static int mcusys_budget(struct mcupm_board_owner *o, u64 deadline_ns)
{
 if (!deadline_ns || ktime_get_boottime_ns() < deadline_ns) return 0;
 if (!o->mcusys_mutated) return -EAGAIN;
 o->mcusys_error = -ETIME;
 WRITE_ONCE(o->mcusys_ready, false);
 return -ETIME;
}
static int mcusys_controls_auth(struct device_node *parent, const char *prop,
 const char * const *paths, unsigned int count, unsigned int value)
{
 struct device_node *n, *canonical; u32 id, v; unsigned int i; int ret;
 if (of_count_phandle_with_args(parent, prop, NULL) != count) return -EXDEV;
 for (i=0; i<count; i++) {
  n=of_parse_phandle(parent,prop,i);canonical=of_find_node_by_path(paths[i]);
  ret=n && canonical && n==canonical && of_device_is_available(n) &&
   !of_node_check_flag(n,OF_DYNAMIC) &&
   !of_property_read_u32(n,"id",&id) && id==i &&
   !of_property_read_u32(n,"value",&v) && v==value ? 0 : -EXDEV;
  of_node_put(canonical);of_node_put(n);if(ret)return ret;
 }
 return 0;
}
static int mcusys_dt_auth(struct mcupm_board_owner *o, u64 deadline_ns)
{
 struct device_node *parent, *gic, *n=NULL, *canonical=NULL, *target=NULL, *tn=NULL;
 struct irq_data *data; struct resource res, gr; u32 v[4]; unsigned int i; int irq,ret=-EXDEV;
 parent=of_find_node_by_path("/mtk_lpm");gic=of_find_node_by_path("/interrupt-controller");
 if(!parent || !gic || !of_device_is_available(parent) ||
  !of_device_is_compatible(gic,"arm,gic-v3") || !of_device_is_available(gic) ||
  of_address_to_resource(gic,0,&gr) || gr.start!=0xc000000 || resource_size(&gr)!=0x40000 ||
  of_address_to_resource(gic,1,&gr) || gr.start!=0xc040000 || resource_size(&gr)!=0x200000 ||
  of_node_check_flag(parent,OF_DYNAMIC) ||
  of_node_check_flag(gic,OF_DYNAMIC) ||
  of_count_phandle_with_args(parent,"irq-remain",NULL)!=ARRAY_SIZE(mcusys_wakes))goto out;
 ret=mcusys_controls_auth(parent,"resource-ctrl",mcusys_resources,ARRAY_SIZE(mcusys_resources),0);
 if(ret)goto out;
 ret=mcusys_controls_auth(parent,"constraints",mcusys_constraints,ARRAY_SIZE(mcusys_constraints),1);
 if(ret)goto out;
 ret=mcusys_budget(o,deadline_ns);if(ret)goto out;
 for(i=0;i<ARRAY_SIZE(mcusys_wakes);i++) {
  const struct mcusys_wake_desc *d=&mcusys_wakes[i];ret=-EXDEV;
  n=of_parse_phandle(parent,"irq-remain",i);canonical=of_find_node_by_path(d->path);
  if(!n || !canonical || n!=canonical || !of_device_is_available(n) ||
   of_node_check_flag(n,OF_DYNAMIC) || of_property_count_u32_elems(n,"value")!=4 ||
   of_property_read_u32_array(n,"value",v,4) || v[0]!=d->preserve || v[1]!=d->index ||
   v[2]!=d->category || v[3]!=d->source ||
   of_count_phandle_with_args(n,"target",NULL)!=1)goto out;
  target=of_parse_phandle(n,"target",0);tn=of_find_node_by_path(d->target);
  if(!target || !tn || target!=tn || !of_device_is_available(target) ||
   of_node_check_flag(target,OF_DYNAMIC))goto out;
  irq=of_irq_get(target,d->index);ret=mcusys_budget(o,deadline_ns);if(ret)goto out;
  if(irq<0){ret=irq;goto out;}ret=-EXDEV;
  data=irq_get_irq_data(irq);
  if(!data || !data->domain || data->domain->fwnode!=of_node_to_fwnode(gic) ||
   data->hwirq!=d->irq || irq_get_trigger_type(irq)!=d->type)goto out;
  of_node_put(tn);tn=NULL;of_node_put(target);target=NULL;
  of_node_put(canonical);canonical=NULL;of_node_put(n);n=NULL;
 }
 n=of_find_node_by_path("/cpupm-sysram@0011b000");ret=-EXDEV;
 if(!n || !of_device_is_compatible(n,"mediatek,cpupm-sysram") ||
  !of_device_is_available(n) || of_node_check_flag(n,OF_DYNAMIC) ||
  of_address_to_resource(n,0,&res) || res.start!=0x11b000 || resource_size(&res)!=0x500)goto out;
 if(!o->mcusys_counter) {
  void __iomem *base=devm_ioremap_resource(&o->pdev->dev,&res);
  if(IS_ERR(base)){ret=PTR_ERR(base);goto out;}
  o->mcusys_counter=base;
 }
 ret=mcusys_budget(o,deadline_ns);
out:
 of_node_put(tn);of_node_put(target);of_node_put(canonical);of_node_put(n);
 of_node_put(gic);of_node_put(parent);return ret;
}
/* K52/Lyriq initialize the AP-owned information area before publishing
 * MCUPM controls. This permanent owner does so once, while firmware remains
 * INIT and AP_READY is zero. Never clear a previously published idle boot. */
static int mcusys_sysram_init(struct mcupm_board_owner *o, u64 deadline_ns)
{
 unsigned int offset;int ret;
 if(o->mcusys_sysram_initialized)return 0;
 ret=mcusys_budget(o,deadline_ns);if(ret)return ret;
 if(!o->mcusys_counter || o->mcusys_configured || o->idle_mutated ||
  atomic_read(&o->idle_state)!=MCUPM_IDLE_OWNED ||
  mcupm_idle_read(o,MCUPM_IDLE_TASK)!=MCUPM_IDLE_TASK_INIT ||
  mcupm_idle_read(o,MCUPM_IDLE_AP_READY)!=0)return -ESTALE;
 /* Preserve the first eight bytes; no inverse may restore live SRAM. */
 o->mcusys_mutated=true;
 memset_io(o->mcusys_counter+8,0,0x500-8);
 wmb();
 ret=mcusys_budget(o,deadline_ns);if(ret)return ret;
 for(offset=8;offset<0x500;offset+=sizeof(u32)) {
  if(readl(o->mcusys_counter+offset)) {ret=-EIO;goto poison;}
 }
 if(mcupm_idle_read(o,MCUPM_IDLE_TASK)!=MCUPM_IDLE_TASK_INIT ||
  mcupm_idle_read(o,MCUPM_IDLE_AP_READY)!=0) {ret=-ESTALE;goto poison;}
 ret=mcusys_budget(o,deadline_ns);if(ret)return ret;
 o->mcusys_sysram_initialized=true;return 0;
poison:
 o->mcusys_error=ret;WRITE_ONCE(o->mcusys_ready,false);return ret;
}
/* Qualified GET contracts: RES_NUM/RES_USAGE and RC_SWITCH SW bits.
 * Firmware request changes are clean busy admission, not provider poison. */
static int mcusys_health(struct mcupm_board_owner *o, bool admission, u64 deadline_ns)
{
 unsigned long v; unsigned int i; int ret;
 v=mcusys_smc(1,11,4,0,0);ret=mcusys_budget(o,deadline_ns);if(ret)return ret;if(v!=6)return -EUCLEAN;
 v=mcusys_smc(1,13,4,-1UL,0);ret=mcusys_budget(o,deadline_ns);if(ret)return ret;if(v & ~0x3fUL)return -EUCLEAN;
 o->mcusys_resources=v;
 for(i=0;i<3;i++) {
  v=mcusys_smc(1,5,4,i,0);ret=mcusys_budget(o,deadline_ns);if(ret)return ret;if(v>U32_MAX || (v & BIT(31)) || !(v&1))return -EUCLEAN;
  o->mcusys_rc[i]=v;
 }
 /* K52 displays this FW bit as a diagnostic; its fitted idle path uses
  * the separate MCUPM/AP_READY handshake. Working K52 reports FW=0.
  * Keep unsupported/error-value rejection; never call raw1 FW-ready. */
 v=mcusys_smc(1,5,4,2,-1UL);ret=mcusys_budget(o,deadline_ns);if(ret)return ret;if(v>U32_MAX || (v & BIT(31)))return -EUCLEAN;
 return admission && o->mcusys_resources ? -EBUSY : 0;
}
static int mcusys_submit(struct mcupm_board_owner *o, u64 deadline_ns,
 unsigned int user, unsigned int id, unsigned long action, unsigned long a, unsigned long b)
{
 int ret=mcusys_budget(o,deadline_ns);if(ret)return ret;
 o->mcusys_mutated=true;
 o->mcusys_last=mcusys_smc(user,id,action,a,b);
 return mcusys_budget(o,deadline_ns); /* a0 remains opaque */
}
static int mcusys_configure(struct mcupm_board_owner *o, u64 deadline_ns)
{
 unsigned int i;const struct mcusys_wake_desc *d;int ret;
#define MCUSYS_SUBMIT(user,id,action,a,b) do { \
 ret=mcusys_submit(o,deadline_ns,user,id,action,a,b);if(ret)return ret; \
} while (0)
 MCUSYS_SUBMIT(0,2,ARRAY_SIZE(mcusys_wakes),0,0);
 MCUSYS_SUBMIT(3,1,1,ARRAY_SIZE(mcusys_wakes),0);
 for(i=0;i<ARRAY_SIZE(mcusys_wakes);i++) {
  d=&mcusys_wakes[i];
  MCUSYS_SUBMIT(0,3,d->irq,d->category,d->source);
  MCUSYS_SUBMIT(3,3,1,d->irq,0);
  MCUSYS_SUBMIT(3,4,1,d->category,0);
  MCUSYS_SUBMIT(3,5,1,d->source,0);
  MCUSYS_SUBMIT(3,2,8,0,0);
 }
 MCUSYS_SUBMIT(0,4,0,0,0);
 MCUSYS_SUBMIT(3,2,32,0,0);
 for(i=0;i<5;i++)MCUSYS_SUBMIT(1,17,1,i,0);
 for(i=0;i<3;i++)MCUSYS_SUBMIT(1,18,1,i,0);
#undef MCUSYS_SUBMIT
 o->mcusys_configured=true;return 0;
}
int tb132fu_mcupm_mcusys_prepare(u64 deadline_ns)
{
 struct mcupm_board_owner *o; unsigned long mask; int budget,ret;
 if(!deadline_ns)return -EINVAL;
 ret=tb132fu_mcupm_idle_owner_get();if(ret)return ret;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 if(o->mcusys_error){ret=o->mcusys_error;goto unlock;}
 ret=mcusys_budget(o,deadline_ns);if(ret)goto unlock;
 if(!o->mcusys_configured) {
  /* Never mutate the firmware list after another lease published AP_READY. */
  if(atomic_read(&o->idle_state)!=MCUPM_IDLE_OWNED){ret=-EBUSY;goto unlock;}
  if(ktime_get_boottime_seconds()<60){ret=-EAGAIN;goto unlock;}
  ret=mcusys_dt_auth(o,deadline_ns);budget=mcusys_budget(o,deadline_ns);
  if(budget)ret=budget;if(ret)goto unlock;
  mask=mcusys_smc(1,11,4,0,0);ret=mcusys_budget(o,deadline_ns);if(ret)goto unlock;
  if(mask!=6){ret=-EOPNOTSUPP;goto unlock;}
  mask=mcusys_smc(1,13,4,-1UL,0);ret=mcusys_budget(o,deadline_ns);if(ret)goto unlock;
  if(mask & ~0x3fUL){ret=-EOPNOTSUPP;goto unlock;}
  o->mcusys_resources=mask;
  if(o->mcusys_resources){ret=-EBUSY;goto unlock;}
  ret=mcusys_sysram_init(o,deadline_ns);if(ret)goto unlock;
  ret=mcusys_configure(o,deadline_ns);if(ret)goto unlock;
 }
 ret=mcusys_health(o,true,deadline_ns);
 if(ret && ret!=-EBUSY && ret!=-EAGAIN){o->mcusys_error=ret;WRITE_ONCE(o->mcusys_ready,false);}
unlock:
 mutex_unlock(&o->idle_lock);if(ret)return ret;
 ret=tb132fu_mcupm_idle_prepare();
 mutex_lock(&o->idle_lock);
 budget=mcusys_budget(o,deadline_ns);if(budget)ret=budget;
 if(ret && ret!=-EAGAIN)o->mcusys_error=ret;
 if(!ret)WRITE_ONCE(o->mcusys_ready,true);
 mutex_unlock(&o->idle_lock);return ret;
}
bool tb132fu_mcupm_mcusys_ready_atomic(void)
{
 struct mcupm_board_owner *o=READ_ONCE(mcupm_board_owner);
 return o && READ_ONCE(o->mcusys_sysram_initialized) &&
  READ_ONCE(o->mcusys_ready) && tb132fu_mcupm_idle_ready_atomic();
}
int tb132fu_mcupm_mcusys_check(bool admission)
{
 struct mcupm_board_owner *o;int ret=tb132fu_mcupm_idle_owner_get();
 if(ret)return ret;o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 ret=o->mcusys_error ?: (o->mcusys_configured ? mcusys_health(o,admission,0) : -ENODEV);
 if(ret && ret!=-EBUSY){o->mcusys_error=ret;WRITE_ONCE(o->mcusys_ready,false);}
 mutex_unlock(&o->idle_lock);return ret;
}
int tb132fu_mcupm_mcusys_snapshot(struct tb132fu_mcusys_snapshot *s)
{
 struct mcupm_board_owner *o;int ret;
 if(!s)return -EINVAL;memset(s,0,sizeof(*s));ret=tb132fu_mcupm_idle_owner_get();if(ret)return ret;
 o=READ_ONCE(mcupm_board_owner);mutex_lock(&o->idle_lock);
 s->ready=READ_ONCE(o->mcusys_ready);s->mutated=o->mcusys_mutated;s->error=o->mcusys_error;
 s->wake_irqs=o->mcusys_configured ? ARRAY_SIZE(mcusys_wakes) : 0;
 s->resources=o->mcusys_resources;memcpy(s->rc,o->mcusys_rc,sizeof(s->rc));s->last_opaque=o->mcusys_last;
 /* K52's complete signal includes its aggregate and firmware counter.
  * This owner never runs the destructive periodic dump/reset producer. */
 s->counter_available=o->mcusys_sysram_initialized && !!o->mcusys_counter;
 if(s->counter_available)s->physical_count=readl(o->mcusys_counter+0x1ec)+
  readl(o->mcusys_counter+0x1f4);
 mutex_unlock(&o->idle_lock);return 0;
}
