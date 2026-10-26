/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_TB132FU_CLOCK_TEST_LOG_H
#define _LINUX_TB132FU_CLOCK_TEST_LOG_H

#include <linux/crc32.h>
#include <linux/printk.h>
#include <linux/types.h>

/*
 * Values are part of the source-only first-test observation contract.
 * State payloads use enum mt6893_dis_owner_state: HANDOFF_ON is 2 (inherited
 * boot state) and ON is 3 (a kernel transition); readers must not conflate
 * them.  BOARD_INITIAL_RAW is the cached initial SPM observation, not a
 * later/final hardware observation.
 */
enum tb132fu_clock_test_stage {
	TB132FU_CLK_TEST_CLOCK_BEGIN = 1,
	TB132FU_CLK_TEST_CLOCK_PLL_REGISTERED,
	TB132FU_CLK_TEST_CLOCK_TOP_REGISTERED,
	TB132FU_CLK_TEST_CLOCK_IFRAO_REGISTERED,
	TB132FU_CLK_TEST_CLOCK_READY,
	TB132FU_CLK_TEST_BOARD_INITIAL,
	TB132FU_CLK_TEST_BOARD_INITIAL_RAW,
	TB132FU_CLK_TEST_BOARD_READY,
};

static inline void tb132fu_clock_test_log(u32 stage, u32 a, u32 b, u32 c)
{
	char body[96];
	int length;
	u32 checksum;

	length = scnprintf(body, sizeof(body),
			   "stage=%u a=%08x b=%08x c=%08x", stage, a, b, c);
	checksum = crc32_le(~0U, body, length) ^ ~0U;
	pr_info("TB132FU_CLK_TEST_V1 %s crc=%08x\n", body, checksum);
}

#endif
