// SPDX-License-Identifier: GPL-2.0
/* Intended genuine source location: drivers/thermal/mediatek/.
 * No Kbuild/config/probe/PM route is supplied or activated by this proposal.
 */
#include <linux/build_bug.h>
#include <linux/compiler.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/preempt.h>
#include <linux/interrupt.h>
#include "../../../include/linux/soc/mediatek/mtk_tinysys_ipi.h"
#include "../../misc/mediatek/sspm/v2/sspm_ipi_id.h"
#include "../../misc/mediatek/sspm/v2/sspm_mbox_pin.h"
#include "mt6893_thermal_sspm.h"

#if defined(MODULE) || !IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_SUPPORT) || \
	!IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_V2) || \
	!IS_BUILTIN(CONFIG_MTK_IPI) || !IS_BUILTIN(CONFIG_MTK_MBOX) || \
	IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V0) || IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_LEGACY) || \
	IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V1) || IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V3)
#error "K52 thermal service requires one built-in SSPM-v2/IPI/mailbox owner"
#endif
#ifdef EARLY_PORTING
#error "An early-porting success path is not a thermal transport"
#endif
#if IS_ENABLED(CONFIG_MTK_LEGACY_THERMAL) || IS_ENABLED(CONFIG_MTK_THERMAL_IPI)
#error "Select one thermal-channel owner, not a parallel legacy client"
#endif

struct mt6893_thermal_sspm_packet {
	u32 command;
	s32 arguments[3];
};

static_assert(sizeof(struct mt6893_thermal_sspm_packet) == 16);
static_assert(IPIS_C_THERMAL == 4);
static_assert(IPIS_C_THERMAL_OUT_SIZE == 4);
static_assert(IPIS_C_THERMAL_IN_SIZE == 1);

static DEFINE_MUTEX(mt6893_thermal_sspm_lock);
/* The transport retains this address. It must not be a request stack buffer. */
static s32 mt6893_thermal_sspm_ack;
static bool mt6893_thermal_sspm_registered;
static bool mt6893_thermal_sspm_poisoned;

static int mt6893_thermal_transport_errno(int status)
{
	switch (status) {
	case IPI_ACTION_DONE:
		return 0;
	case IPI_DEV_ILLEGAL:
		return -EPROBE_DEFER;
	case IPI_DUPLEX:
	case IPI_PIN_BUSY:
		return -EBUSY;
	case IPI_UNAVAILABLE:
		return -ENODEV;
	case IPI_COMPL_TIMEOUT:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

int mt6893_thermal_sspm_exchange(enum mt6893_thermal_sspm_command command,
	s32 argument, struct mt6893_thermal_sspm_result *result)
{
	struct mt6893_thermal_sspm_packet packet = {
		.command = command,
		.arguments = { argument, 0, 0 },
	};
	int status, ret;

	if (!result)
		return -EINVAL;
	*result = (struct mt6893_thermal_sspm_result) { 0 };
	if (command != MT6893_THERMAL_LVTS_INIT &&
	    command != MT6893_THERMAL_THROTTLE_STATE &&
	    command != MT6893_THERMAL_SUSPEND_RESUME)
		return -EOPNOTSUPP;
	if (command == MT6893_THERMAL_LVTS_INIT && (argument <= 0 || argument > 255))
		return -EINVAL;
	if (command == MT6893_THERMAL_SUSPEND_RESUME && argument != 0 && argument != 1)
		return -EINVAL;
	/* Command 22 retains the caller's exact signed K52 state; no default or
	 * interpretation as a new enable/disable policy is introduced here.
	 */
	if (in_atomic() || in_interrupt() || irqs_disabled())
		return -EWOULDBLOCK;

	mutex_lock(&mt6893_thermal_sspm_lock);
	if (mt6893_thermal_sspm_poisoned) {
		ret = -EIO;
		goto out;
	}
	if (!mt6893_thermal_sspm_registered) {
		status = mtk_ipi_register(&sspm_ipidev, IPIS_C_THERMAL,
			NULL, NULL, &mt6893_thermal_sspm_ack);
		result->transport_status = status;
		ret = mt6893_thermal_transport_errno(status);
		if (ret)
			goto out;
		mt6893_thermal_sspm_registered = true;
	}

	/* Reset before this request; only read the ACK after successful transport.
	 * No retries after uncertain sends: the wire protocol has no request ID
	 * with which to distinguish a late old reply from a new request's reply.
	 */
	WRITE_ONCE(mt6893_thermal_sspm_ack, S32_MIN);
	result->send_called = true;
	status = mtk_ipi_send_compl(&sspm_ipidev, IPIS_C_THERMAL,
		IPI_SEND_POLLING, &packet, 4, 2000);
	result->transport_status = status;
	ret = mt6893_thermal_transport_errno(status);
	if (ret) {
		mt6893_thermal_sspm_poisoned = true;
		goto out;
	}
	result->firmware_ack = READ_ONCE(mt6893_thermal_sspm_ack);
	if (result->firmware_ack == S32_MIN) {
		mt6893_thermal_sspm_poisoned = true;
		ret = -EIO;
		goto out;
	}
	result->ack_valid = true;
	if (result->firmware_ack != 0) {
		mt6893_thermal_sspm_poisoned = true;
		ret = -EIO;
	}
out:
	mutex_unlock(&mt6893_thermal_sspm_lock);
	return ret;
}
