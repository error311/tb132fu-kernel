// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <asm/page.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include "ion_priv.h"
#include <linux/slab.h>
#include <linux/mutex.h>
//#include <mmprofile.h>
//#include <mmprofile_function.h>
#include <linux/kthread.h>
#include <linux/sched/task.h>
#include <uapi/linux/sched/types.h>
#include "ion_profile.h"
#include "ion_drv_priv.h"
#include "mtk/ion_drv.h"
#include "mtk/mtk_ion.h"

//wait_queue_head_t ion_comm_wq;
DECLARE_WAIT_QUEUE_HEAD(ion_comm_wq);
atomic_t ion_comm_event = ATOMIC_INIT(0);
atomic_t ion_comm_cache_event = ATOMIC_INIT(0);

static int ion_comm_cache_pool(void *data)
{
	struct ion_device *dev = data;
	unsigned int req_cache_size = 0;
	unsigned int cached_size = 0;
	int cache_buffer = 0;
	int ret = 0;
	unsigned int gfp_flags = __GFP_HIGHMEM;
	struct ion_buffer *buffer = NULL;
	struct ion_heap *ion_cam_heap;

	ion_cam_heap = ion_drv_get_heap(dev,
					ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA,
					1);
	if (!ion_cam_heap) {
		IONMSG("%s: camera heap is unavailable\n", __func__);
		return -ENODEV;
	}

	while (1) {
		if (kthread_should_stop()) {
			IONMSG("stop ion history thread\n");
			break;
		}

		ret = wait_event_interruptible(ion_comm_wq,
					       kthread_should_stop() ||
					       atomic_read(&ion_comm_event));
		if (kthread_should_stop())
			break;
		if (ret) {
			IONMSG("%s wait event error:%d\n", __func__, ret);
			continue;
		}
		req_cache_size = atomic_read(&ion_comm_event);
		cache_buffer = atomic_read(&ion_comm_cache_event);
		atomic_set(&ion_comm_event, 0);
		if (req_cache_size >= (1024 * 1024 * 1024)) {
			IONMSG("%s, invalid buffer size %u\n",
			       __func__, req_cache_size);
			continue;
		}

		cached_size = ion_mm_heap_pool_size(ion_cam_heap,
						    gfp_flags,
						    cache_buffer);

		buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
		if (!buffer || cached_size >= req_cache_size) {
			kfree(buffer);
			buffer = NULL;
			atomic_set(&ion_comm_event, 0);
			IONMSG("%s err alloc buffer: size %u, cached %u\n",
			       __func__, req_cache_size, cached_size);
			continue;
		}

		IONMSG("%s alloc start, req %u, cached %u\n", __func__,
		       req_cache_size, cached_size);

		buffer->heap = ion_cam_heap;
		buffer->flags = 3;
		if (cache_buffer == 0)
			buffer->flags = 0;
		buffer->size = req_cache_size;
		ion_mm_heap_cache_allocate(ion_cam_heap,
					   buffer,
					   buffer->size,
					   0,
					   0);
		IONMSG("%s push buffer to cam_pool\n", __func__);
		ion_mm_heap_cache_free(buffer);
		kfree(buffer);
		buffer = NULL;

		IONMSG("%s alloc done\n", __func__);
	}

	return 0;
}

int ion_comm_init(struct ion_device *dev)
{
	struct sched_param param = { .sched_priority = 0 };
	struct task_struct *task;
	int ret;

	/* Called once, before any device or heap is published. */
	task = kthread_create(ion_comm_cache_pool, dev, "%s", "ion_comm_pool");
	if (IS_ERR(task))
		return PTR_ERR(task);
	/* The function can return early when no camera heap was constructed. */
	get_task_struct(task);
	ret = sched_setscheduler(task, SCHED_IDLE, &param);
	if (ret) {
		kthread_stop_put(task);
		return ret;
	}
	dev->cache_task = task;
	return 0;
}

void ion_comm_start(struct ion_device *dev)
{
	/* No allocation here: creation errors were handled before publication. */
	wake_up_process(dev->cache_task);
}

void ion_comm_stop(struct ion_device *dev)
{
	struct task_struct *task = dev->cache_task;

	/* Device lifecycle owner serializes start/stop and clears this once. */
	dev->cache_task = NULL;
	if (task)
		kthread_stop_put(task);
}

void ion_comm_event_notify(bool cache, size_t len)
{
	unsigned int req_cache_size = (unsigned int)len;

	IONMSG("%s event %d, new len %zu\n", __func__,
	       atomic_read(&ion_comm_event), len);
	atomic_set(&ion_comm_event, req_cache_size);
	if (cache)
		atomic_set(&ion_comm_cache_event, 1);
	else
		atomic_set(&ion_comm_cache_event, 0);
	wake_up_interruptible(&ion_comm_wq);
}
