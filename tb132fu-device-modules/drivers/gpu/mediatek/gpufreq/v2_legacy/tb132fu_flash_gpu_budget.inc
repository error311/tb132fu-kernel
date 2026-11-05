/* SPDX-License-Identifier: GPL-2.0-only */
/* Private selected MT6893 AP owner of the real PBM limiter row. All limits,
 * including higher priority boost/debug rows, are clamped during this lease.
 * No raw frequency/voltage programming or artificial power provider.
 */
static struct {
 struct gpuppm_limit_info before, owned;
 u64 generation;
 int index;
 u32 power_mw;
 bool active, poisoned, physical;
} tb132fu_flash_gpu;
static u64 tb132fu_flash_gpu_generation;
static void tb132fu_flash_gpu_clamp(enum gpufreq_target target)
{
 if (target == TARGET_GPU && tb132fu_flash_gpu.active) {
  g_gpu.ceiling = max(g_gpu.ceiling, tb132fu_flash_gpu.index);
  g_gpu.floor = max(g_gpu.floor, g_gpu.ceiling);
 }
}


static int tb132fu_flash_gpu_available(void)
{
 if (g_gpueb_support || g_gpu.opp_num <= 0 ||
     g_gpu.opp_num != __gpufreq_get_opp_num_gpu()) return -ENODEV;
 return 0;
}

int tb132fu_flash_gpu_min_mw(u32 *power)
{
 int ret;
 if (!power) return -EINVAL;
 *power = 0;
 mutex_lock(&gpuppm_lock);
 ret = tb132fu_flash_gpu_available();
 if (!ret) {
  *power = __gpufreq_get_min_pgpu();
  if (!*power || *power > INT_MAX) { *power = 0; ret = -ERANGE; }
 }
 mutex_unlock(&gpuppm_lock);
 return ret;
}

static int tb132fu_flash_gpu_ready_locked(void)
{
 int ret = tb132fu_flash_gpu_available();
 unsigned int current_power;
 if (ret) return ret;
 if (!tb132fu_flash_gpu.active || tb132fu_flash_gpu.poisoned) return -EIO;
 if (!tb132fu_flash_gpu.physical) return -ESTALE;
 ret = tb132fu_flash_gpu_physical_ready(tb132fu_flash_gpu.generation);
 if (ret) return ret;
 if (!g_gpu_limit_table[LIMIT_PBM].c_enable ||
     g_gpu_limit_table[LIMIT_PBM].ceiling != tb132fu_flash_gpu.index ||
     g_gpu.ceiling < tb132fu_flash_gpu.index) return -ESTALE;
 current_power = __gpufreq_get_cur_pgpu();
 if (!current_power || __gpufreq_get_cur_idx_gpu() < tb132fu_flash_gpu.index ||
     current_power > tb132fu_flash_gpu.power_mw) return -EAGAIN;
 return 0;
}

int tb132fu_flash_gpu_acquire(u32 power_mw, struct tb132fu_flash_gpu_handle *out)
{
 int ret, index;
 if (!out || out->generation || !power_mw || power_mw > INT_MAX) return -EINVAL;
 mutex_lock(&gpuppm_lock);
 ret = -EBUSY;
 if (tb132fu_flash_gpu.active) goto done;
 ret = tb132fu_flash_gpu_available();
 if (ret) goto done;
 if (tb132fu_flash_gpu_generation == U64_MAX) { ret = -EOVERFLOW; goto done; }
 if (power_mw < __gpufreq_get_min_pgpu()) { ret = -ENOSPC; goto done; }
 index = __gpufreq_get_idx_by_pgpu(power_mw);
 if (index < 0 || index >= g_gpu.opp_num) { ret = -ERANGE; goto done; }
 /* Preserve an already stricter real PBM cap instead of relaxing it. */
 if (g_gpu_limit_table[LIMIT_PBM].c_enable &&
     g_gpu_limit_table[LIMIT_PBM].ceiling > index)
  index = g_gpu_limit_table[LIMIT_PBM].ceiling;
 if (index < 0 || index >= g_gpu.opp_num) { ret = -ERANGE; goto done; }
 tb132fu_flash_gpu.before = g_gpu_limit_table[LIMIT_PBM];
 tb132fu_flash_gpu.index = index;
 tb132fu_flash_gpu.power_mw = power_mw;
 tb132fu_flash_gpu.generation = ++tb132fu_flash_gpu_generation;
 tb132fu_flash_gpu.active = true; tb132fu_flash_gpu.poisoned = false;
 tb132fu_flash_gpu.physical = false;
 out->generation = tb132fu_flash_gpu.generation;
 g_gpu_limit_table[LIMIT_PBM].ceiling = index;
 g_gpu_limit_table[LIMIT_PBM].c_enable = LIMIT_ENABLE;
 tb132fu_flash_gpu.owned = g_gpu_limit_table[LIMIT_PBM];
 __gpuppm_sort_limit(TARGET_GPU);
 ret = tb132fu_flash_gpu_physical_acquire(tb132fu_flash_gpu.generation, index, power_mw);
 /* A published physical operation can retain backing on error; the GPU
  * owner reports that through its exact generation, never a fake inverse. */
 tb132fu_flash_gpu.physical = tb132fu_flash_gpu_physical_owned(tb132fu_flash_gpu.generation);
 if (!ret) ret = __gpuppm_limit_effective(TARGET_GPU);
 if (!ret) ret = tb132fu_flash_gpu_ready_locked();
 if (ret) tb132fu_flash_gpu.poisoned = true;
done:
 mutex_unlock(&gpuppm_lock);
 return ret;
}

int tb132fu_flash_gpu_ready(const struct tb132fu_flash_gpu_handle *h)
{
 int ret = -ESTALE;
 mutex_lock(&gpuppm_lock);
 if (h && h->generation && h->generation == tb132fu_flash_gpu.generation &&
     tb132fu_flash_gpu.active) ret = tb132fu_flash_gpu_ready_locked();
 mutex_unlock(&gpuppm_lock);
 return ret;
}

int tb132fu_flash_gpu_release(struct tb132fu_flash_gpu_handle *h)
{
 int ret = -ESTALE;
 mutex_lock(&gpuppm_lock);
 if (!h || !h->generation || h->generation != tb132fu_flash_gpu.generation ||
     !tb132fu_flash_gpu.active) goto done;
 if (memcmp(&g_gpu_limit_table[LIMIT_PBM], &tb132fu_flash_gpu.owned,
            sizeof(tb132fu_flash_gpu.owned))) { ret = -ESTALE; goto failed; }
 if (tb132fu_flash_gpu.physical) {
  ret = tb132fu_flash_gpu_physical_release(tb132fu_flash_gpu.generation);
  if (ret) goto failed;
  tb132fu_flash_gpu.physical = false;
 }
 g_gpu_limit_table[LIMIT_PBM] = tb132fu_flash_gpu.before;
 tb132fu_flash_gpu.active = false;
 __gpuppm_sort_limit(TARGET_GPU);
 ret = __gpuppm_limit_effective(TARGET_GPU);
 if (ret) {
  tb132fu_flash_gpu.active = true;
  g_gpu_limit_table[LIMIT_PBM] = tb132fu_flash_gpu.owned;
  __gpuppm_sort_limit(TARGET_GPU);
  goto failed;
 }
 h->generation = 0;
 goto done;
failed:
 tb132fu_flash_gpu.poisoned = true;
done:
 mutex_unlock(&gpuppm_lock);
 return ret;
}
