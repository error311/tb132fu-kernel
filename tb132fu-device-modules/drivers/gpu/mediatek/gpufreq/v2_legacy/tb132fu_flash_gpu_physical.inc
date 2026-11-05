/* SPDX-License-Identifier: GPL-2.0-only */
/* GPU-PPM is an admission row; the actual fitted hardware owner enforces this
 * cap after stress target replacement and excludes arbitrary custom commits.
 */
int tb132fu_flash_gpu_physical_acquire(u64 generation, int index, u32 power_mw)
{
 int ret;
 if (!generation || !power_mw) return -EINVAL;
 mutex_lock(&gpufreq_lock_gpu);
 if (tb132fu_flash_gpu_hw_generation) { ret = -EBUSY; goto out; }
 ret = tb132fu_gpufreq_power_error();
 if (ret || mt_gpufreq_not_ready()) { ret = ret ?: -EPROBE_DEFER; goto out; }
 if (!g_pmic || IS_ERR_OR_NULL(g_pmic->reg_vgpu)) { ret = -ENODEV; goto out; }
 if (!g_gpu.working_table || index < 0 || index >= g_gpu.opp_num ||
     !g_gpu.working_table[index].power ||
     g_gpu.working_table[index].power > power_mw) { ret = -ERANGE; goto out; }
 if (g_dvfs_state & ~DVFS_POWEROFF) { ret = -EBUSY; goto out; }
 tb132fu_flash_gpu_hw_generation = generation;
 tb132fu_flash_gpu_hw_index = index;
 tb132fu_flash_gpu_hw_power = power_mw;
 tb132fu_flash_gpu_hw_poisoned = false;
 /* Mark before the real possibly-applied operation. Error is uncertain and
  * retains the reference/owner; never claim a no-op inverse on an error.
  */
 tb132fu_flash_gpu_hw_power_ref = true;
 mutex_unlock(&gpufreq_lock_gpu);
 ret = __gpufreq_power_control(GPU_PWR_ON);
 if (ret >= 0) ret = __gpufreq_generic_commit_gpu(index, DVFS_FREE);
 if (ret >= 0) {
  mutex_lock(&gpufreq_lock_gpu);
  /* Pin the actual consumer's voltage maximum too, including the same-voltage
   * commit case. This retained MAX vote refuses a contradictory shared vote.
   */
  ret = regulator_set_voltage(g_pmic->reg_vgpu, g_gpu.cur_volt * 10,
    g_gpu.working_table[index].volt * 10);
  mutex_unlock(&gpufreq_lock_gpu);
 }
 if (!ret) return tb132fu_flash_gpu_physical_ready(generation);
 mutex_lock(&gpufreq_lock_gpu);
 tb132fu_flash_gpu_hw_poisoned = true;
out:
 mutex_unlock(&gpufreq_lock_gpu);
 return ret;
}

int tb132fu_flash_gpu_physical_ready(u64 generation)
{
 int ret = -ESTALE, enabled, voltage_uV;
 mutex_lock(&gpufreq_lock_gpu);
 if (!generation || generation != tb132fu_flash_gpu_hw_generation) goto out;
 ret = tb132fu_gpufreq_power_error();
 if (ret || mt_gpufreq_not_ready()) { ret = ret ?: -EHOSTDOWN; goto out; }
 if (tb132fu_flash_gpu_hw_poisoned) { ret = -EIO; goto out; }
 if (!g_pmic || IS_ERR_OR_NULL(g_pmic->reg_vgpu)) { ret = -ENODEV; goto out; }
 enabled = regulator_is_enabled(g_pmic->reg_vgpu);
 if (enabled < 0) { ret = enabled; goto out; }
 if (!enabled) { ret = -EHOSTDOWN; goto out; }
 voltage_uV = regulator_get_voltage(g_pmic->reg_vgpu);
 if (voltage_uV < 0) { ret = voltage_uV; goto out; }
 if (!voltage_uV) { ret = -ENODATA; goto out; }
 if (!tb132fu_flash_gpu_hw_power_ref || g_gpu.power_count <= 0 ||
     !g_gpu.working_table || g_gpu.cur_oppidx < tb132fu_flash_gpu_hw_index ||
     g_gpu.cur_oppidx >= g_gpu.opp_num ||
     g_gpu.working_table[g_gpu.cur_oppidx].power > tb132fu_flash_gpu_hw_power ||
     g_gpu.cur_freq > g_gpu.working_table[tb132fu_flash_gpu_hw_index].freq ||
     g_gpu.cur_volt > g_gpu.working_table[tb132fu_flash_gpu_hw_index].volt ||
     (u64)voltage_uV > (u64)g_gpu.working_table[tb132fu_flash_gpu_hw_index].volt * 10 ||
     !g_gpu.cur_freq || g_gpu.cur_freq != __gpufreq_get_real_fgpu()) {
  ret = -EAGAIN; goto out;
 }
 ret = 0;
out:
 mutex_unlock(&gpufreq_lock_gpu);
 return ret;
}

int tb132fu_flash_gpu_physical_release(u64 generation)
{
 int ret;
 mutex_lock(&gpufreq_lock_gpu);
 if (!generation || generation != tb132fu_flash_gpu_hw_generation) {
  mutex_unlock(&gpufreq_lock_gpu); return -ESTALE;
 }
 ret = tb132fu_gpufreq_power_error();
 if (ret || mt_gpufreq_not_ready()) {
  tb132fu_flash_gpu_hw_poisoned = true;
  mutex_unlock(&gpufreq_lock_gpu); return ret ?: -EHOSTDOWN;
 }
 if (tb132fu_flash_gpu_hw_poisoned) {
  mutex_unlock(&gpufreq_lock_gpu); return -EIO;
 }
 if (!tb132fu_flash_gpu_hw_power_ref) {
  mutex_unlock(&gpufreq_lock_gpu); return -ESTALE;
 }
 ret = regulator_set_voltage(g_pmic->reg_vgpu, g_gpu.cur_volt * 10,
   VGPU_MAX_VOLT * 10 + 125);
 if (ret) {
  tb132fu_flash_gpu_hw_poisoned = true;
  mutex_unlock(&gpufreq_lock_gpu); return ret;
 }
 mutex_unlock(&gpufreq_lock_gpu);
 ret = __gpufreq_power_control(GPU_PWR_OFF);
 mutex_lock(&gpufreq_lock_gpu);
 if (ret < 0) tb132fu_flash_gpu_hw_poisoned = true;
 else {
  tb132fu_flash_gpu_hw_power_ref = false;
  tb132fu_flash_gpu_hw_generation = 0;
 }
 mutex_unlock(&gpufreq_lock_gpu);
 return ret < 0 ? ret : 0;
}

int tb132fu_flash_gpu_physical_owned(u64 generation)
{
 int owned;
 mutex_lock(&gpufreq_lock_gpu);
 owned = generation && generation == tb132fu_flash_gpu_hw_generation;
 mutex_unlock(&gpufreq_lock_gpu);
 return owned;
}
