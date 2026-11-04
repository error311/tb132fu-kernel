/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB132FU_CONSOLE_SCREEN_H
#define _LINUX_TB132FU_CONSOLE_SCREEN_H
#include <linux/types.h>

/* Private built-in diagnostic. No module, userspace or physical-memory API. */
#define TB132FU_SCREEN_ROWS 20
#define TB132FU_SCREEN_COLS 81
struct tb132fu_console_screen {
	int status;
	u32 signature, start, bytes, capacity, crc;
	bool fresh_marker;
	char attempt[33];
	char lines[TB132FU_SCREEN_ROWS][TB132FU_SCREEN_COLS];
};

int tb132fu_console_screen_snapshot(struct tb132fu_console_screen *result);
#endif
