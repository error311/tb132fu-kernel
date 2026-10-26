/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_ION_COHORT_INTERNAL_H
#define TB132FU_VDEC_ION_COHORT_INTERNAL_H
#include <linux/types.h>
struct ion_client;struct ion_handle;struct device;
/* Called with NO ION client/buffer/dev lock; actual ioctl retains its handle. */
int tb132fu_ion_vdec_capture_iova(struct ion_client *,struct ion_handle *,
 u64 address,size_t length,int operation_error);
/* Native owner holds n->lock. This function takes only the registry spinlock. */
int tb132fu_vdec_ion_cohort_admission(struct device *,u64 daemon_generation);
#endif
