/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * Permanent, private legacy IOMMU allocation trace ring.
 * No provider, device, MMIO, power, firmware, DT or endpoint ownership.
 */
#include <linux/math64.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>

#include "../../../../tb132fu-legacy/iommu/mtk_iommu_ext.h"

#define MT6893_IOMMU_TRACE_RECORDS 1024

struct mt6893_iommu_trace_event {
	unsigned int event_id;
	unsigned int time_low;
	unsigned int time_high;
	unsigned long data1;
	unsigned long data2;
	unsigned long data3;
};

struct mt6893_iommu_trace_event_desc {
	const char *name;
	unsigned int dump_trace;
};

static const struct mt6893_iommu_trace_event_desc
	mt6893_iommu_trace_events[IOMMU_EVENT_MAX] = {
	[IOMMU_ALLOC] = { "alloc", 1 },
	[IOMMU_DEALLOC] = { "dealloc", 1 },
	[IOMMU_MAP] = { "map", 0 },
	[IOMMU_UNMAP] = { "unmap", 0 },
};

struct mt6893_iommu_trace_ring {
	unsigned int next_index;
	struct mt6893_iommu_trace_event record[MT6893_IOMMU_TRACE_RECORDS];
};

static struct mt6893_iommu_trace_ring mt6893_iommu_trace_ring;
static DEFINE_SPINLOCK(mt6893_iommu_trace_lock);

static void mt6893_iommu_trace_system_time(unsigned int *low,
					   unsigned int *high)
{
	unsigned long long temp;

	temp = sched_clock();
	do_div(temp, 1000);
	*low = do_div(temp, 1000000);
	*high = (unsigned int)temp;
}

static void mt6893_iommu_trace_rec_write(int event, unsigned long data1,
					 unsigned long data2, unsigned long data3)
{
	struct mt6893_iommu_trace_event *record;
	unsigned long flags;
	unsigned int index;

	if (event < 0 || event >= IOMMU_EVENT_MAX)
		return;
	if (!mt6893_iommu_trace_events[event].dump_trace)
		return;

	spin_lock_irqsave(&mt6893_iommu_trace_lock, flags);
	index = mt6893_iommu_trace_ring.next_index++;
	if (mt6893_iommu_trace_ring.next_index == MT6893_IOMMU_TRACE_RECORDS)
		mt6893_iommu_trace_ring.next_index = 0;
	record = &mt6893_iommu_trace_ring.record[index];
	mt6893_iommu_trace_system_time(&record->time_low, &record->time_high);
	record->event_id = event;
	record->data1 = data1;
	record->data2 = data2;
	record->data3 = data3;
	spin_unlock_irqrestore(&mt6893_iommu_trace_lock, flags);
}

void mtk_iommu_trace_log(int event, unsigned long data1,
			 unsigned long data2, unsigned long data3)
{
	if (event < 0 || event >= IOMMU_EVENT_MAX)
		return;
	if (!mt6893_iommu_trace_events[event].name)
		return;

	mt6893_iommu_trace_rec_write(event, data1, data2, data3);
}

void mtk_iommu_log_dump(void *seq_file)
{
	struct seq_file *s = seq_file;
	unsigned int i;

	if (!s)
		return;

	seq_puts(s, "---------------------------------------------------\n");
	seq_puts(s, "Time  | Action |iova_start | size  | port |iova_end\n");
	for (i = 0; i < MT6893_IOMMU_TRACE_RECORDS; i++) {
		struct mt6893_iommu_trace_event record;
		unsigned long flags;
		unsigned long end_iova = 0;
		int event_id;

		spin_lock_irqsave(&mt6893_iommu_trace_lock, flags);
		record = mt6893_iommu_trace_ring.record[i];
		spin_unlock_irqrestore(&mt6893_iommu_trace_lock, flags);
		if (record.time_low == 0 && record.time_high == 0)
			break;
		event_id = record.event_id;
		if (event_id < 0 || event_id >= IOMMU_EVENT_MAX)
			continue;
		if (event_id <= IOMMU_UNMAP)
			end_iova = record.data1 + record.data2 - 1;
		seq_printf(s, "%d.%-7d |%10s |0x%-8lx |%9lu |0x%-8lx |0x%-8lx\n",
			   record.time_high, record.time_low,
			   mt6893_iommu_trace_events[event_id].name,
			   record.data1, record.data2, record.data3, end_iova);
	}
}
