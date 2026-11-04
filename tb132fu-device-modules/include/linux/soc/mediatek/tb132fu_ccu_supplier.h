/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_SUPPLIER_H
#define TB132FU_CCU_SUPPLIER_H
#include <linux/types.h>
struct device;
struct file;
struct pid;
struct tb132fu_camera_ccu_lease;
/* One native CCU file joins the same TGID's already committed ISP supplier
 * transaction. Dup/fd passing retain that file; release uses its saved owner.
 * On partial failure *out is retained when supplier retirement is uncertain.
 */
int tb132fu_camera_ccu_get(struct device *ccu, struct file *file,
		struct pid *owner, u64 generation,
		struct tb132fu_camera_ccu_lease **out);
int tb132fu_camera_ccu_ready(struct tb132fu_camera_ccu_lease *lease);
/* Main must prove hardware halted and IRQ/workers drained first. This proves
 * zero outstanding physical L13 CCUI/CCUO requests with the supplier held.
 */
int tb132fu_camera_ccu_idle(struct tb132fu_camera_ccu_lease *lease);
int tb132fu_camera_ccu_put(struct tb132fu_camera_ccu_lease **lease, bool stopped);
#endif
