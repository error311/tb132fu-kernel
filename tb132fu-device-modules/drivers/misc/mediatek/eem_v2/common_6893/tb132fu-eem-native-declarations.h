/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
struct eem_det;
struct eem_ctrl;
static int eem_native_voltage_worker(void *data);
static int eem_native_worker_start(struct eem_ctrl *ctrl);
static void eem_native_enqueue(struct eem_det *det, unsigned int what);
static int eem_native_get_temperature(struct eem_det *det);
static int eem_native_monitor_coefficients(struct eem_det *det);
#endif
