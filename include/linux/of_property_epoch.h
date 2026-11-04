/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_OF_PROPERTY_EPOCH_H
#define _LINUX_OF_PROPERTY_EPOCH_H

#include <linux/types.h>

/* Even values identify a stable property set; odd means a mutation is active.
 * Node lifetime and attachment are separate: users must exclude dynamic OF. */
u64 of_property_epoch(void);

#endif
