// SPDX-License-Identifier: GPL-2.0
/* TB132FU MSS-only owning frontend. Exact captured five-level profile only.
 * Driver-owned immutable CQ/TDRI; authenticated image allocation pins; real
 * GCE EOF/W1C callback and full IMG retirement. No shared reset writes.
 */
#include <linux/cdev.h>
#include <linux/completion.h>
#include <linux/jiffies.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/irq.h>
#include <linux/sysfs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/pid.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/soc/mediatek/mtk-cmdq-ext.h>
#include <linux/mailbox/mtk-cmdq-mailbox-ext.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_frontend.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#include "tb132fu_mss_native.h"
#include "tb132fu_mss_private_storage.h"
#include "tb132fu_mss_profile.h"

#define MSS_PHYS 0x15012000ULL
#define MSS_REG_BYTES 0x1000
#define MSS_EOF BIT(0)
#define MSS_WAIT_MAX_MS 40000

struct mss_job {
	struct tb132fu_mss_config config;
	struct mss_profile profile;
	struct tb132fu_camera_dma_lease *lease[26];
	struct tb132fu_mss_private_owner *storage;
	size_t offset[20];
	u8 *cq, *tdri;
	dma_addr_t cq_iova;
	struct cmdq_pkt *packet;
	struct completion callback;
	spinlock_t callback_lock;
	int callback_error;
	u64 submission_id;
	bool callback_seen, admitted, quarantined;
};
struct mss_device {
	struct device *dev;
	struct mss_job *job, *results[4];
	wait_queue_head_t job_wait;
	u64 submitted_total, completed_total, failed_total;
	u32 callback_errors, result_count, notify_count;
	struct mutex lock;
	struct resource resource;
	void __iomem *base;
	struct mtk_smi_tb132fu_mss_handle *supplier;
	struct clk *clock;
	struct cmdq_client *client;
	struct pid *owner;
	struct tb132fu_mss_config *request;
	struct tb132fu_camera_dma_lease *cq_held;
	u8 *cq_copy;
	size_t cq_bytes;
	dma_addr_t cq_iova;
	u64 cq_generation;
	pid_t cq_owner_tgid;
	int cq_error;
	bool cq_attempted;
	struct tb132fu_camera_dma_lease *tdri_held[5];
	u8 *tdri_copy;
	size_t tdri_bytes;
	dma_addr_t tdri_iova[5];
	u64 tdri_generation;
	pid_t tdri_owner_tgid;
	unsigned int tdri_copied;
	int tdri_error;
	bool tdri_attempted;
	u32 request_count;
	s32 request_exec;
	unsigned int users;
	u64 generation;
	int irq;
	bool powered, clock_on, irq_on, mailbox_on, poisoned, published;
	bool request_logged, unsupported_logged, rejected_profile_logged;
	dev_t number;
	struct cdev cdev;
	struct class *class;
};
static struct mss_device *mss_guard_device;

struct mss_session {
	struct mss_device *dev;
	struct pid *owner;
	u64 generation;
};

static void mss_job_free(struct mss_job *j);
static unsigned int mss_job_maps(const struct mss_job *j);
static int mss_packet_drained(struct mss_device *d);

/* A failed teardown keeps owner, supplier and clock references until reset. */
static void mss_poison(struct mss_device *d, int error)
{
	d->poisoned = true;
	/* Late release may lack native admission: retain MSS without writing CAM. */
	if (tb132fu_camera_sensor_owned())
		tb132fu_camera_sensor_fail(error);
	dev_err(d->dev, "MSS uncertain lifecycle ret=%d; references retained\n", error);
}
/* The installed HAL copies 4096 bytes into each stage slot. This is stored
 * diagnostic data, not a certified hardware fetch span or immutable handoff.
 */
static unsigned int mss_tdri_lease_count(const struct mss_device *d)
{
	unsigned int i, n = 0;
	for (i = 0; i < 5; i++)
		n += !!d->tdri_held[i];
	return n;
}

static int mss_tdri_profile(const u8 *cq, size_t bytes, u32 cq_address, u32 addresses[5])
{
	static const u16 offsets[51] = {
		0x400, 0x404, 0x408, 0x240, 0x244, 0x250, 0x254, 0x280,
		0x284, 0x288, 0x28c, 0x290, 0x300, 0x304, 0x308, 0x30c,
		0x310, 0x340, 0x344, 0x360, 0x364, 0x3c0, 0x3c8, 0x900,
		0x908, 0x90c, 0x940, 0x948, 0x94c, 0xa00, 0xa08, 0xa0c,
		0xa10, 0xa14, 0xa40, 0xa48, 0xa4c, 0xa50, 0xa54, 0x838,
		0x810, 0x814, 0x910, 0x914, 0x950, 0x954, 0x990, 0x994,
		0x9d0, 0x9d4, 0x804,
	};
	unsigned int i, j;
	u64 end;

	if (!cq || bytes != TB132FU_CAMERA_CQ_COPY_MAX)
		return -EINVAL;
	for (i = 0; i < 5; i++) {
		const u8 *stage = cq + i * 53 * 8;
		u32 control = i < 3 ? 0x34 : 0x80000033;

		for (j = 0; j < ARRAY_SIZE(offsets); j++)
			if (get_unaligned_le32(stage + j * 8 + 4) !=
			    0xfb012000 + offsets[j])
				return -EOPNOTSUPP;
		if (get_unaligned_le32(stage) != 7 ||
		    get_unaligned_le32(stage + 8) != 15 ||
		    get_unaligned_le32(stage + 16) != 0x33c3 ||
		    get_unaligned_le32(stage + 52 * 8) != 0x5a5a5a5a ||
		    get_unaligned_le32(stage + 52 * 8 + 4) != 0xa5a5a5a5)
			return -EOPNOTSUPP;
		if (get_unaligned_le32(stage + 51 * 8) != (i == 4 ? 0 : control) ||
		    get_unaligned_le32(stage + 51 * 8 + 4) != (i == 4 ? 0 : 0xfb012600))
			return -EOPNOTSUPP;
		addresses[i] = get_unaligned_le32(stage + 50 * 8);
		end = (u64)addresses[i] + SZ_4K;
		if (!addresses[i] || end > BIT_ULL(32) ||
		    (i && (u64)addresses[i] != (u64)addresses[0] + i * SZ_4K))
			return -ERANGE;
	}
	/* Exclude the authenticated CQ and every image register line envelope.
	 * No image data is copied; allocation typing is not inferred from IOVA.
	 */
	for (i = 0; i < 5; i++) {
		static const unsigned int bases[] = { 23, 26, 29, 34 };
		u64 start = addresses[i], stop = start + SZ_4K;
		unsigned int stage, role;

		if (start < (u64)cq_address + bytes && cq_address < stop)
			return -EXDEV;
		for (stage = 0; stage < 5; stage++) {
			const u8 *data = cq + stage * 53 * 8;
			for (role = 0; role < ARRAY_SIZE(bases); role++) {
				u32 k = bases[role];
				u64 base = get_unaligned_le32(data + k * 8);
				u32 size = get_unaligned_le32(data + (k + 1) * 8);
				u32 stride = get_unaligned_le32(data + (k + 2) * 8);
				u64 image_end = base + (u64)((size >> 16) + 1) * stride;

				if (!base || !stride || stride > U16_MAX ||
				    (size & 0xffff) + 1 > stride || image_end > BIT_ULL(32))
					return -ERANGE;
				if (start < image_end && base < stop)
					return -EXDEV;
			}
		}
	}
	if (memchr_inv(cq + 265 * 8, 0, bytes - 265 * 8))
		return -EOPNOTSUPP;
	return 0;
}

/* Storage-only extraction of the already observed five 53-pair stage layout.
 * Format-dependent values at 0x400/0x404/0x408 are not admission predicates.
 * Every descriptor address, link/marker, stored-slot bound and image/CQ
 * exclusion remains checked. The functional parser above is unchanged.
 */
static int mss_tdri_observation(const u8 *cq, size_t bytes, u32 cq_address, u32 addresses[5])
{
	static const u16 offsets[51] = {
		0x400, 0x404, 0x408, 0x240, 0x244, 0x250, 0x254, 0x280,
		0x284, 0x288, 0x28c, 0x290, 0x300, 0x304, 0x308, 0x30c,
		0x310, 0x340, 0x344, 0x360, 0x364, 0x3c0, 0x3c8, 0x900,
		0x908, 0x90c, 0x940, 0x948, 0x94c, 0xa00, 0xa08, 0xa0c,
		0xa10, 0xa14, 0xa40, 0xa48, 0xa4c, 0xa50, 0xa54, 0x838,
		0x810, 0x814, 0x910, 0x914, 0x950, 0x954, 0x990, 0x994,
		0x9d0, 0x9d4, 0x804,
	};
	unsigned int i, j;
	u64 end;

	if (!cq || bytes != TB132FU_CAMERA_CQ_COPY_MAX)
		return -EINVAL;
	for (i = 0; i < 5; i++) {
		const u8 *stage = cq + i * 53 * 8;
		u32 control = i < 3 ? 0x34 : 0x80000033;

		for (j = 0; j < ARRAY_SIZE(offsets); j++)
			if (get_unaligned_le32(stage + j * 8 + 4) !=
			    0xfb012000 + offsets[j])
				return -EOPNOTSUPP;
		if (get_unaligned_le32(stage + 52 * 8) != 0x5a5a5a5a ||
		    get_unaligned_le32(stage + 52 * 8 + 4) != 0xa5a5a5a5)
			return -EOPNOTSUPP;
		if (get_unaligned_le32(stage + 51 * 8) != (i == 4 ? 0 : control) ||
		    get_unaligned_le32(stage + 51 * 8 + 4) != (i == 4 ? 0 : 0xfb012600))
			return -EOPNOTSUPP;
		addresses[i] = get_unaligned_le32(stage + 50 * 8);
		end = (u64)addresses[i] + SZ_4K;
		if (!addresses[i] || end > BIT_ULL(32) ||
		    (i && (u64)addresses[i] != (u64)addresses[0] + i * SZ_4K))
			return -ERANGE;
	}
	/* Exclude the authenticated CQ and every image register line envelope.
	 * No image data is copied; allocation typing is not inferred from IOVA.
	 */
	for (i = 0; i < 5; i++) {
		static const unsigned int bases[] = { 23, 26, 29, 34 };
		u64 start = addresses[i], stop = start + SZ_4K;
		unsigned int stage, role;

		if (start < (u64)cq_address + bytes && cq_address < stop)
			return -EXDEV;
		for (stage = 0; stage < 5; stage++) {
			const u8 *data = cq + stage * 53 * 8;
			for (role = 0; role < ARRAY_SIZE(bases); role++) {
				u32 k = bases[role];
				u64 base = get_unaligned_le32(data + k * 8);
				u32 size = get_unaligned_le32(data + (k + 1) * 8);
				u32 stride = get_unaligned_le32(data + (k + 2) * 8);
				u64 image_end = base + (u64)((size >> 16) + 1) * stride;

				if (!base || !stride || stride > U16_MAX ||
				    (size & 0xffff) + 1 > stride || image_end > BIT_ULL(32))
					return -ERANGE;
				if (start < image_end && base < stop)
					return -EXDEV;
			}
		}
	}
	if (memchr_inv(cq + 265 * 8, 0, bytes - 265 * 8))
		return -EOPNOTSUPP;
	return 0;
}


/* Exact CPU-storage layout observed in the rejected PMSS request. This
 * parser grants no register execution. Four stored slots are referenced;
 * the fifth diagnostic lease slot is reserved for allocation exclusions.
 */
static int mss_pmss_tdri_observation(const u8 *cq, size_t bytes,
		u32 cq_address, u32 addresses[5], u32 references[20])
{
	static const u16 first[74] = {
		0x400,0x404,0x408,0x100,0x100,0x108,0x10c,0x114,
		0x118,0x11c,0x120,0x124,0x18c,0x194,0x198,0x1a0,
		0x100,0x200,0x204,0x208,0x20c,0x210,0x280,0x284,
		0x288,0x28c,0x290,0x2c0,0x2c4,0x2c8,0x2cc,0x2d0,
		0x300,0x304,0x308,0x30c,0x310,0x340,0x344,0x360,
		0x364,0x380,0x384,0x3a0,0x3a4,0x3c0,0x3c8,0x3d0,
		0x3d8,0x900,0x908,0x90c,0x940,0x948,0x94c,0x980,
		0x988,0x98c,0x9c0,0x9c8,0x9cc,0x838,0x810,0x814,
		0x910,0x914,0x950,0x954,0x990,0x994,0x9d0,0x9d4,
		0x100,0x804,
	};
	static const u16 later[56] = {
		0x400,0x404,0x408,0x240,0x244,0x250,0x254,0x280,
		0x284,0x288,0x28c,0x290,0x2c0,0x2c4,0x2c8,0x2cc,
		0x2d0,0x300,0x304,0x308,0x30c,0x310,0x340,0x344,
		0x360,0x364,0x3c0,0x3c8,0x900,0x908,0x90c,0x940,
		0x948,0x94c,0xa00,0xa08,0xa0c,0xa10,0xa14,0xa40,
		0xa48,0xa4c,0xa50,0xa54,0x838,0x810,0x814,0x910,
		0x914,0x950,0x954,0x990,0x994,0x9d0,0x9d4,0x804,
	};
	static const u16 starts[4] = { 0, 76, 134, 192 };
	static const u16 first_bases[4] = { 49, 52, 55, 58 };
	static const u16 later_bases[4] = { 28, 31, 34, 39 };
	unsigned int i, j, role, n = 1;
	u64 end;

	if (!cq || bytes != TB132FU_CAMERA_CQ_COPY_MAX || !cq_address)
		return -EINVAL;
	references[0] = cq_address;
	addresses[4] = 0;
	for (i = 0; i < 4; i++) {
		const u8 *stage = cq + starts[i] * 8;
		const u16 *offsets = i ? later : first;
		const u16 *bases = i ? later_bases : first_bases;
		unsigned int writes = i ? 56 : 74;
		u32 control = i < 2 ? 0x39 : i == 2 ? 0x80000038 : 0;

		for (j = 0; j < writes; j++)
			if (get_unaligned_le32(stage + j * 8 + 4) !=
			    0xfb012000 + offsets[j])
				return -EOPNOTSUPP;
		if (get_unaligned_le32(stage) != (i ? 0x17 : 0x13) ||
		    get_unaligned_le32(stage + 8) != (i ? 0xf : 0x3c) ||
		    get_unaligned_le32(stage + 16) != (i ? 0x33c7 : 0xff2f) ||
		    get_unaligned_le32(stage + writes * 8) != control ||
		    get_unaligned_le32(stage + writes * 8 + 4) !=
			(i == 3 ? 0 : 0xfb012600) ||
		    get_unaligned_le32(stage + (writes + 1) * 8) != 0x5a5a5a5a ||
		    get_unaligned_le32(stage + (writes + 1) * 8 + 4) != 0xa5a5a5a5)
			return -EOPNOTSUPP;
		addresses[i] = get_unaligned_le32(stage + (writes - 1) * 8);
		end = (u64)addresses[i] + SZ_4K;
		if (!addresses[i] || end > BIT_ULL(32) ||
		    (i && (u64)addresses[i] != (u64)addresses[0] + i * SZ_4K))
			return -ERANGE;
		for (role = 0; role < 4; role++) {
			u32 k = bases[role];
			u32 base = get_unaligned_le32(stage + k * 8);
			u32 size = get_unaligned_le32(stage + (k + 1) * 8);
			u32 stride = get_unaligned_le32(stage + (k + 2) * 8);
			u64 image_end = (u64)base + (u64)((size >> 16) + 1) * stride;

			if (!base || !stride || stride > U16_MAX ||
			    (size & 0xffff) + 1 > stride || image_end > BIT_ULL(32))
				return -ERANGE;
			references[n++] = base;
		}
	}
	/* MV and reference planes have no established fetch envelope here.
	 * Retained allocation identity is checked without inventing one.
	 */
	references[n++] = get_unaligned_le32(cq + 10 * 8);
	references[n++] = get_unaligned_le32(cq + 12 * 8);
	references[n++] = get_unaligned_le32(cq + 14 * 8);
	if (n != 20)
		return -EINVAL;
	for (i = 0; i < n; i++)
		if (!references[i])
			return -ERANGE;
	for (i = 0; i < 4; i++) {
		u64 start = addresses[i], stop = start + SZ_4K;

		if (start < (u64)cq_address + bytes && cq_address < stop)
			return -EXDEV;
		for (j = 0; j < 4; j++) {
			const u8 *stage = cq + starts[j] * 8;
			const u16 *bases = j ? later_bases : first_bases;

			for (role = 0; role < 4; role++) {
				u32 k = bases[role];
				u64 base = get_unaligned_le32(stage + k * 8);
				u32 size = get_unaligned_le32(stage + (k + 1) * 8);
				u32 stride = get_unaligned_le32(stage + (k + 2) * 8);
				u64 image_end = base + (u64)((size >> 16) + 1) * stride;

				if (start < image_end && base < stop)
					return -EXDEV;
			}
		}
	}
	if (memchr_inv(cq + 250 * 8, 0, bytes - 250 * 8))
		return -EOPNOTSUPP;
	return 4;
}

/* Slot four is unused by PMSS storage. Use that tracked slot for each
 * exclusion lease so an uncertain put remains visible and pinned.
 */
static int mss_pmss_allocation_exclusions(struct mss_device *d,
		struct device *client, const u32 references[20])
{
	unsigned int i;
	int ret, release;

	for (i = 0; i < 20; i++) {
		ret = tb132fu_camera_dma_lease_address(client, TB132FU_DMA_BROKER_MSS,
				references[i], 1, &d->tdri_held[4]);
		if (ret)
			return ret;
		d->tdri_iova[4] = tb132fu_camera_dma_lease_iova(d->tdri_held[4]);
		ret = tb132fu_camera_dma_lease_same_allocation(d->tdri_held[0],
				d->tdri_held[4]) ? -EXDEV : 0;
		release = tb132fu_camera_dma_lease_put(&d->tdri_held[4], true);
		if (release) {
			mss_poison(d, release);
			return release;
		}
		d->tdri_iova[4] = 0;
		if (ret)
			return ret;
	}
	return 0;
}

static void mss_tdri_capture(struct mss_session *s, bool observation)
{
	struct mss_device *d = s->dev;
	struct device *client = NULL;
	u32 addresses[5], references[20];
	unsigned int i, slots = 5;
	bool pmss = false;
	int ret, release;

	lockdep_assert_held(&d->lock);
	if (d->tdri_attempted)
		return;
	d->tdri_attempted = true;
	d->tdri_generation = s->generation;
	d->tdri_owner_tgid = pid_nr(s->owner);
	ret = d->cq_error;
	if (ret)
		goto out;
	ret = observation ?
		mss_tdri_observation(d->cq_copy, d->cq_bytes, (u32)d->cq_iova, addresses) :
		mss_tdri_profile(d->cq_copy, d->cq_bytes, (u32)d->cq_iova, addresses);
	if (observation && ret == -EOPNOTSUPP) {
		ret = mss_pmss_tdri_observation(d->cq_copy, d->cq_bytes,
				(u32)d->cq_iova, addresses, references);
		if (ret == 4) {
			slots = 4;
			pmss = true;
			ret = 0;
		}
	}
	if (ret)
		goto out;
	ret = mtk_smi_tb132fu_mss_dma_client(d->dev, d->supplier, &client);
	if (ret)
		goto out;
	for (i = 0; i < slots; i++) {
		ret = tb132fu_camera_dma_lease_address(client, TB132FU_DMA_BROKER_MSS,
				addresses[i], SZ_4K, &d->tdri_held[i]);
		if (ret)
			break;
		d->tdri_iova[i] = tb132fu_camera_dma_lease_iova(d->tdri_held[i]);
		/* HAL stores these adjacent slots in one retained TDRI pool. */
		if (i && !tb132fu_camera_dma_lease_same_allocation(d->tdri_held[0],
							       d->tdri_held[i])) {
			ret = -EXDEV;
			break;
		}
	}
	if (!ret && pmss)
		ret = mss_pmss_allocation_exclusions(d, client, references);
	put_device(client);
	/* Never retry or discard an uncertain exclusion lease. */
	if (d->poisoned)
		goto out;
	if (ret)
		goto release;
	d->tdri_copy = kzalloc(5 * SZ_4K, GFP_KERNEL);
	if (!d->tdri_copy) {
		ret = -ENOMEM;
		goto release;
	}
	for (i = 0; i < slots; i++) {
		ret = tb132fu_camera_dma_lease_copy_cpu(d->tdri_held[i],
				d->tdri_copy + i * SZ_4K, SZ_4K);
		if (ret)
			break;
		d->tdri_copied++;
	}
release:
	/* These diagnostic leases never execute. Keep uncertain pins through reset. */
	for (i = 0; i < 5; i++) {
		if (!d->tdri_held[i])
			continue;
		release = tb132fu_camera_dma_lease_put(&d->tdri_held[i], true);
		if (release) {
			ret = release;
			mss_poison(d, release);
		}
	}
	if (!ret)
		ret = mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
out:
	d->tdri_error = ret;
	if (!ret) {
		d->tdri_bytes = slots * SZ_4K;
	} else if (d->tdri_copy) {
		memzero_explicit(d->tdri_copy, 5 * SZ_4K);
		kfree(d->tdri_copy);
		d->tdri_copy = NULL;
	}
	dev_info(d->dev, "MSS TDRI stored-slot diagnostic owner=%d generation=%llu bytes=%zu copied=%u error=%d held=%u; observation only\n",
		d->tdri_owner_tgid, d->tdri_generation, d->tdri_bytes,
		d->tdri_copied, d->tdri_error, mss_tdri_lease_count(d));
}

static irqreturn_t mss_irq(int irq, void *context)
{
	struct mss_device *d = context;
	if (!READ_ONCE(d->powered))
		return IRQ_NONE;
	/* Exact K52/Lyriq CMDQ-mode ISR is a no-op. IRQ349 remains owned but
	 * NO_AUTOEN; the GCE packet waits for EOF56 and owns its W1C acknowledgment.
	 */
	return IRQ_HANDLED;
}
static int mss_start(struct mss_device *d)
{
	int ret, cleanup;
	ret = mtk_smi_tb132fu_mss_hold(d->dev, &d->supplier);
	if (ret)
		goto uncertain;
	ret = mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
	if (ret)
		goto supplier;
	ret = clk_prepare_enable(d->clock); /* MSF supplier's exact MSS gate5 only. */
	if (ret)
		goto supplier;
	d->clock_on = true;
	ret = cmdq_mbox_camera_enable(d->client->chan);
	if (ret) {
		/* A partial controller/clock inverse is not a proven nonadmission.
		 * Retain concrete native suppliers until the guarded whole-SoC reset.
		 */
		mss_poison(d, ret);
		return ret;
	}
	d->mailbox_on = true;
	WRITE_ONCE(d->powered, true);
	/* CMDQ donor path owns EOF/W1C. Native IRQ remains registered NO_AUTOEN. */
	return 0;
supplier:
	cleanup = mtk_smi_tb132fu_mss_put(d->dev, &d->supplier);
	if (cleanup)
		mss_poison(d, cleanup);
uncertain:
	if (d->supplier)
		mss_poison(d, ret);
	return ret;
}
static int mss_stop(struct mss_device *d)
{
	unsigned int i;
	int ret;
	/* d->job clears only after per-job EOF/W1C, callback exit barrier, full
	 * IMG idle and successful DMA/private release, or proven never admitted.
	 * Results retain only CPU metadata. Shared DIP may be active again now.
	 */
	if (d->job || d->cq_held || mss_tdri_lease_count(d)) { ret = -EUCLEAN; goto uncertain; }
	for (i = 0; i < d->result_count; i++)
		if (d->results[i]->packet || d->results[i]->storage || mss_job_maps(d->results[i])) {
			ret = -EUCLEAN; goto uncertain;
		}
	ret = mss_packet_drained(d);
	if (!ret) ret = mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
	if (ret) goto uncertain;
	while (d->result_count) mss_job_free(d->results[--d->result_count]);
	d->notify_count = 0;
	if (d->irq_on) {
		disable_irq(d->irq);
		d->irq_on = false;
	}
	if (d->mailbox_on) {
		ret = cmdq_mbox_camera_disable(d->client->chan);
		if (ret)
			goto uncertain;
		d->mailbox_on = false;
	}
	WRITE_ONCE(d->powered, false);
	if (d->clock_on) {
		clk_disable_unprepare(d->clock);
		d->clock_on = false;
	}
	ret = mtk_smi_tb132fu_mss_put(d->dev, &d->supplier);
	if (!ret)
		return 0;
uncertain:
	mss_poison(d, ret);
	return ret;
}
static int mss_open(struct inode *inode, struct file *file)
{
	struct mss_device *d = container_of(inode->i_cdev, struct mss_device, cdev);
	struct mss_session *s;
	int ret;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->owner = get_pid(task_tgid(current));
	s->dev = d;
	ret = tb132fu_camera_sensor_lock(s->owner, true);
	if (ret)
		goto free;
	mutex_lock(&d->lock);
	if (!d->published || d->poisoned || d->users == UINT_MAX)
		ret = -EHOSTDOWN;
	else if (d->users && d->owner != s->owner)
		ret = -EACCES;
	else if (!d->users) {
		if (d->owner || d->generation == U64_MAX) {
			ret = -EUCLEAN;
		} else {
			ret = mss_start(d);
			if (!ret) {
				d->owner = get_pid(s->owner);
				d->generation++;
			}
		}
	} else {
		ret = mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
	}
	if (!ret) {
		s->generation = d->generation;
		d->users++;
		file->private_data = s;
	}
	mutex_unlock(&d->lock);
	tb132fu_camera_sensor_unlock();
free:
	if (ret) {
		put_pid(s->owner);
		kfree(s);
	}
	return ret;
}
static int mss_session_ready(struct mss_session *s)
{
	struct mss_device *d = s->dev;
	if (d->poisoned || !d->published || !d->powered || !d->clock_on ||
	    !d->client || !d->client->chan || !d->users || d->owner != s->owner ||
	    d->generation != s->generation)
		return -EHOSTDOWN;
	return mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
}
static int mss_request_get(unsigned long arg, bool compat,
		struct tb132fu_mss_request *r)
{
#ifdef CONFIG_COMPAT
	if (compat) {
		struct tb132fu_mss_request32 r32;
		if (copy_from_user(&r32, compat_ptr(arg), sizeof(r32)))
			return -EFAULT;
		r->count = r32.count;
		r->configs = compat_ptr(r32.configs);
		r->exec = r32.exec;
		return 0;
	}
#endif
	return copy_from_user(r, (void __user *)arg, sizeof(*r)) ? -EFAULT : 0;
}
static int mss_request_put(unsigned long arg, bool compat,
		const struct tb132fu_mss_request *r)
{
#ifdef CONFIG_COMPAT
	if (compat) {
		struct tb132fu_mss_request32 r32 = {
			.count = r->count, .configs = ptr_to_compat(r->configs), .exec = r->exec,
		};
		return copy_to_user(compat_ptr(arg), &r32, sizeof(r32)) ? -EFAULT : 0;
	}
#endif
	return copy_to_user((void __user *)arg, r, sizeof(*r)) ? -EFAULT : 0;
}
/* One copied vendor CQ slot, bound to the first retained request, per boot.
 * The 9600-byte storage size comes from installed HAL pool construction; it
 * is not inferred from CMD_NUM and does not certify a hardware fetch span.
 */
static bool mss_cq_profile(const struct tb132fu_mss_request *r,
		const struct tb132fu_mss_config *c)
{
	u32 i;

	if (r->count != 1 || r->exec || c->tpipe_used != 1 ||
	    c->MSSCQLP_ENG_EN != 1 || !c->MSSCMDQ_BASE[0] ||
	    c->MSSCMDQ_ENABLE[0] != 0x80080001 || c->MSSCQLP_CMD_NUM[0] != 0x33)
		return false;
	for (i = 0; i < TB132FU_MSS_TPIPES; i++) {
		if (c->MSSDMT_TDRI_BASE[i] || c->update_dma_en[i] ||
		    c->dmas[i].MSSDMT_IY_BASE || c->dmas[i].MSSDMT_IC_BASE ||
		    c->dmas[i].MSSDMT_OY_BASE || c->dmas[i].MSSDMT_OC_BASE ||
		    (i && (c->MSSCMDQ_BASE[i] || c->MSSCMDQ_ENABLE[i] ||
			   c->MSSCQLP_CMD_NUM[i])))
			return false;
	}
	return true;
}

/* Separate known PMSS outer contract. Functional command/tile validation is
 * mandatory later; observation predicates never grant job admission.
 */
static bool mss_cq_pmss_profile(const struct tb132fu_mss_request *r,
		const struct tb132fu_mss_config *c)
{
	u32 i;
	if (r->count != 1 || r->exec || c->tpipe_used != 1 ||
	    c->MSSCQLP_ENG_EN != 1 || !c->MSSCMDQ_BASE[0] ||
	    c->MSSCMDQ_ENABLE[0] != 0x80080001 || c->MSSCQLP_CMD_NUM[0] != 0x4a) return false;
	for (i = 0; i < TB132FU_MSS_TPIPES; i++)
		if (c->MSSDMT_TDRI_BASE[i] || c->update_dma_en[i] ||
		    c->dmas[i].MSSDMT_IY_BASE || c->dmas[i].MSSDMT_IC_BASE ||
		    c->dmas[i].MSSDMT_OY_BASE || c->dmas[i].MSSDMT_OC_BASE ||
		    (i && (c->MSSCMDQ_BASE[i] || c->MSSCMDQ_ENABLE[i] || c->MSSCQLP_CMD_NUM[i]))) return false;
	return true;
}

/* The copied 9600-byte pool slot is authenticated independently of unknown
 * command enable/count values. This predicate is never used for execution.
 */
static bool mss_cq_observation(const struct tb132fu_mss_request *r,
		const struct tb132fu_mss_config *c)
{
	u32 i;

	if (r->count != 1 || r->exec || c->tpipe_used != 1 ||
	    c->MSSCQLP_ENG_EN != 1 || !c->MSSCMDQ_BASE[0])
		return false;
	for (i = 0; i < TB132FU_MSS_TPIPES; i++) {
		if (c->MSSDMT_TDRI_BASE[i] || c->update_dma_en[i] ||
		    c->dmas[i].MSSDMT_IY_BASE || c->dmas[i].MSSDMT_IC_BASE ||
		    c->dmas[i].MSSDMT_OY_BASE || c->dmas[i].MSSDMT_OC_BASE ||
		    (i && (c->MSSCMDQ_BASE[i] || c->MSSCMDQ_ENABLE[i] ||
			   c->MSSCQLP_CMD_NUM[i])))
			return false;
	}
	return true;
}

static void mss_cq_capture(struct mss_session *s,
		const struct tb132fu_mss_request *r,
		const struct tb132fu_mss_config *c, bool observation)
{
	struct mss_device *d = s->dev;
	struct device *client = NULL;
	int ret, release;

	lockdep_assert_held(&d->lock);
	if (d->cq_attempted)
		return;
	d->cq_attempted = true;
	d->cq_generation = s->generation;
	d->cq_owner_tgid = pid_nr(s->owner);
	ret = -EOPNOTSUPP;
	if (!(observation ? mss_cq_observation(r, c) : mss_cq_profile(r, c)))
		goto out;
	ret = mtk_smi_tb132fu_mss_dma_client(d->dev, d->supplier, &client);
	if (ret)
		goto out;
	ret = tb132fu_camera_dma_lease_address(client, TB132FU_DMA_BROKER_MSS,
		c->MSSCMDQ_BASE[0], TB132FU_CAMERA_CQ_COPY_MAX, &d->cq_held);
	put_device(client);
	if (ret)
		goto out;
	d->cq_iova = tb132fu_camera_dma_lease_iova(d->cq_held);
	d->cq_copy = kzalloc(TB132FU_CAMERA_CQ_COPY_MAX, GFP_KERNEL);
	if (!d->cq_copy) {
		ret = -ENOMEM;
		goto release;
	}
	ret = tb132fu_camera_dma_lease_copy_cpu(d->cq_held, d->cq_copy,
					     TB132FU_CAMERA_CQ_COPY_MAX);
release:
	/* This diagnostic lease never executes, even after a prior completed job. */
	release = tb132fu_camera_dma_lease_put(&d->cq_held, true);
	if (release) {
		ret = release;
		mss_poison(d, release); /* Failed lease remains referenced in d. */
	}
	if (!ret)
		ret = mtk_smi_tb132fu_mss_ready(d->dev, d->supplier);
out:
	d->cq_error = ret;
	if (!ret) {
		d->cq_bytes = TB132FU_CAMERA_CQ_COPY_MAX;
	} else {
		if (d->cq_copy) {
			memzero_explicit(d->cq_copy, TB132FU_CAMERA_CQ_COPY_MAX);
			kfree(d->cq_copy);
			d->cq_copy = NULL;
		}
		d->cq_bytes = 0;
	}
	mss_tdri_capture(s, observation);
	dev_info(d->dev, "MSS CQ diagnostic owner=%d generation=%llu bytes=%zu error=%d held=%u; observation only\n",
		d->cq_owner_tgid, d->cq_generation, d->cq_bytes, d->cq_error, !!d->cq_held);
}

#include "tb132fu_mss_job.h"

/* One replacement of CPU-only observations, after a clean pre-admission
 * refusal. Admitted failures, poison, existing diagnostic errors and every
 * retained pin remain untouched. No functional profile or result changes.
 */
static void mss_rejected_capture(struct mss_session *s,
		const struct tb132fu_mss_request *r,
		struct tb132fu_mss_config *configs, int result,
		u64 submitted_before, bool compat)
{
	struct mss_device *d = s->dev;
	unsigned int i;

	lockdep_assert_held(&d->lock);
	if (result >= 0 || d->rejected_profile_logged ||
	    d->submitted_total != submitted_before || d->failed_total ||
	    d->callback_errors || d->job || d->poisoned || d->cq_held ||
	    mss_tdri_lease_count(d) || d->cq_error || d->tdri_error ||
	    r->count != 1 || r->exec || !mss_cq_observation(r, configs) ||
	    mss_session_ready(s))
		return;
	d->rejected_profile_logged = true;
	/* The mutex excludes readers; no current diagnostic or job DMA pin exists. */
	if (d->cq_copy) {
		memzero_explicit(d->cq_copy, TB132FU_CAMERA_CQ_COPY_MAX);
		kfree(d->cq_copy);
		d->cq_copy = NULL;
	}
	if (d->tdri_copy) {
		memzero_explicit(d->tdri_copy, 5 * SZ_4K);
		kfree(d->tdri_copy);
		d->tdri_copy = NULL;
	}
	d->cq_attempted = d->tdri_attempted = false;
	d->cq_bytes = d->tdri_bytes = 0;
	d->cq_iova = 0;
	d->cq_error = d->tdri_error = 0;
	d->tdri_copied = 0;
	for (i = 0; i < 5; i++) d->tdri_iova[i] = 0;
	if (d->request && d->request != configs) {
		memzero_explicit(d->request, d->request_count * sizeof(*configs));
		kvfree(d->request);
	}
	d->request_logged = true;
	d->request = configs;
	d->request_count = r->count;
	d->request_exec = r->exec;
	mss_cq_capture(s, r, configs, true);
	dev_info(d->dev, "MSS rejected request owner=%d generation=%llu result=%d submitted=%llu count=%u exec=%d config_bytes=%zu compat=%u; origin=pre-admission-rejection observation only\n",
		pid_nr(s->owner), s->generation, result, submitted_before,
		r->count, r->exec, sizeof(*configs), compat);
	print_hex_dump(KERN_INFO, "[MSS][REJECTED_REQ] ", DUMP_PREFIX_OFFSET, 32, 4,
		configs, sizeof(*configs), false);
}

static int mss_enqueue(struct mss_session *s, unsigned long arg, bool compat)
{
	struct mss_device *d = s->dev;
	struct tb132fu_mss_request r;
	struct tb132fu_mss_config *configs;
	u32 f;
	u64 submitted_before;
	size_t bytes;
	int ret;
	ret = mss_request_get(arg, compat, &r);
	if (ret)
		return ret;
	if (!r.count || r.count > TB132FU_MSS_MAX_FRAMES || !r.configs ||
	    (r.exec != 0 && r.exec != 1))
		return -EINVAL;
	bytes = r.count * sizeof(*configs); /* 1..32 exact2320B configs. */
	configs = kvmalloc(bytes, GFP_KERNEL);
	if (!configs)
		return -ENOMEM;
	if (copy_from_user(configs, r.configs, bytes)) {
		kvfree(configs);
		return -EFAULT;
	}
	if (!d->request_logged) {
		d->request_logged = true;
		d->request = configs;
		d->request_count = r.count;
		d->request_exec = r.exec;
		mss_cq_capture(s, &r, configs, false);
		dev_info(d->dev, "MSS request owner=%d count=%u exec=%d config_bytes=%zu compat=%u; snapshot before admission\n",
			pid_nr(s->owner), r.count, r.exec, bytes, compat);
		for (f = 0; f < r.count; f++)
			dev_info(d->dev, "MSS frame=%u tpipes=%u engine=%#x qos=%llu\n",
				f, configs[f].tpipe_used, configs[f].MSSCQLP_ENG_EN, configs[f].qos);
		/* Complete bounded metadata, including unused/zero roles. CQ copy
		 * is separate; image allocations are never read.
		 */
		print_hex_dump(KERN_INFO, "[MSS][REQ] ", DUMP_PREFIX_OFFSET, 32, 4,
			configs, bytes, false);
	}
	submitted_before = d->submitted_total;
	ret = d->poisoned ? -EHOSTDOWN : mss_job_run(d, &r, configs);
	mss_rejected_capture(s, &r, configs, ret, submitted_before, compat);
	if (d->request != configs) kvfree(configs);
	return ret;
}
static long mss_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mss_session *s = file->private_data;
	struct mss_device *d;
	bool compat = in_compat_syscall();
	long ret;
	if (!s || s->owner != task_tgid(current))
		return -EACCES;
	d = s->dev;
	if (compat)
		arg = (unsigned long)compat_ptr(arg);
	if (cmd == TB132FU_MSS_WAIT) return mss_job_wait_ioctl(s, arg);
	ret = tb132fu_camera_sensor_lock(s->owner, true);
	if (ret)
		return ret;
	mutex_lock(&d->lock);
	ret = mss_session_ready(s);
	if (ret)
		goto out;
	if ((!compat && cmd == TB132FU_MSS_ENQUEUE) ||
	    (compat && cmd == TB132FU_MSS_ENQUEUE32)) {
		ret = mss_enqueue(s, arg, compat);
	} else if ((!compat && cmd == TB132FU_MSS_DEQUEUE) ||
		   (compat && cmd == TB132FU_MSS_DEQUEUE32)) {
		ret = mss_job_dequeue(d, arg, compat);
	} else if (cmd == TB132FU_MSS_CLEAR) {
		struct tb132fu_mss_clear c;
		ret = copy_from_user(&c, (void __user *)arg, sizeof(c)) ? -EFAULT : 0;
		if (!ret && (c.type || c.user_key < 0 || c.user_key >= 31 || c.status != MSS_EOF))
			ret = -EINVAL;
	} else {
		if (!d->unsupported_logged) {
			d->unsupported_logged = true;
			dev_info(d->dev, "MSS unsupported owner=%d command=%#x dir=%u type=%u nr=%u bytes=%u compat=%u\n",
				pid_nr(s->owner), cmd, _IOC_DIR(cmd), _IOC_TYPE(cmd),
				_IOC_NR(cmd), _IOC_SIZE(cmd), compat);
		}
		ret = -EOPNOTSUPP; /* No MSF, reset, raw register, MAP or mmap. */
	}
out:
	mutex_unlock(&d->lock);
	tb132fu_camera_sensor_unlock();
	return ret;
}
static int mss_release(struct inode *inode, struct file *file)
{
	struct mss_session *s = file->private_data;
	struct mss_device *d;
	int admission, ret = 0;
	if (!s)
		return 0;
	d = s->dev;
	admission = tb132fu_camera_sensor_lock(s->owner, false);
	mutex_lock(&d->lock);
	if (admission || !d->users || d->owner != s->owner ||
	    d->generation != s->generation) {
		ret = admission ? admission : -EUCLEAN;
		mss_poison(d, ret);
		if (d->users && d->owner == s->owner && d->generation == s->generation)
			d->users--; /* Balance this file, retain poisoned owner/supplier. */
	} else {
		d->users--;
		if (!d->users && !d->poisoned) {
			ret = mss_stop(d);
			if (!ret) {
				put_pid(d->owner);
				d->owner = NULL;
			}
		}
	}
	mutex_unlock(&d->lock);
	if (!admission)
		tb132fu_camera_sensor_unlock();
	file->private_data = NULL;
	put_pid(s->owner);
	kfree(s);
	return ret;
}
static const struct file_operations mss_fops = {
	.owner = THIS_MODULE, .open = mss_open, .release = mss_release,
	.unlocked_ioctl = mss_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = mss_ioctl,
#endif
	.llseek = NULL, /* Linux6.12 vfs_llseek: absent callback returns -ESPIPE. */
};
static ssize_t native_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mss_device *d = dev_get_drvdata(dev);
	ssize_t n;
	mutex_lock(&d->lock);
	n = sysfs_emit(buf, "users=%u owner_ref=%u owner_tgid=%d clock=%u irq=%u mailbox=%u supplier_lease=%u poisoned=%u published=%u admitted_jobs=%u maps=%u ready=%u quarantined=%u request_count=%u request_exec=%d cq_attempted=%u cq_error=%d cq_bytes=%zu cq_iova=%#llx cq_generation=%llu cq_owner_tgid=%d cq_held=%u submitted_total=%llu completed_total=%llu failed_total=%llu callback_errors=%u private_blocks=%u\n",
		d->users, !!d->owner, d->owner ? pid_nr(d->owner) : 0, d->clock_on,
		d->irq_on, d->mailbox_on, !!d->supplier, d->poisoned, d->published,
		!!(d->job && d->job->admitted), mss_job_maps(d->job) + !!d->cq_held + mss_tdri_lease_count(d),
		d->result_count, !!(d->job && d->job->quarantined), d->request_count, d->request_exec, d->cq_attempted, d->cq_error,
		d->cq_bytes, (unsigned long long)d->cq_iova, d->cq_generation,
		d->cq_owner_tgid, !!d->cq_held, d->submitted_total, d->completed_total,
		d->failed_total, d->callback_errors, mss_job_blocks(d->job));
	mutex_unlock(&d->lock);
	return n;
}
static DEVICE_ATTR(native_state, 0400, native_state_show, NULL);
static ssize_t native_request_read(struct file *file, struct kobject *kobj,
		struct bin_attribute *attr, char *buf, loff_t pos, size_t count)
{
	struct mss_device *d = dev_get_drvdata(kobj_to_dev(kobj));
	ssize_t n;
	mutex_lock(&d->lock);
	n = memory_read_from_buffer(buf, count, &pos, d->request,
			(size_t)d->request_count * sizeof(*d->request));
	mutex_unlock(&d->lock);
	return n;
}
static struct bin_attribute bin_attr_native_request = {
	.attr = { .name = "native_request", .mode = 0400 },
	.size = TB132FU_MSS_MAX_FRAMES * sizeof(struct tb132fu_mss_config),
	.read = native_request_read,
};
static ssize_t native_cq_read(struct file *file, struct kobject *kobj,
		struct bin_attribute *attr, char *buf, loff_t pos, size_t count)
{
	struct mss_device *d = dev_get_drvdata(kobj_to_dev(kobj));
	ssize_t n;

	mutex_lock(&d->lock);
	/* Root-only frozen CPU copy. Reading never touches a live DMA buffer. */
	if (!d->cq_attempted)
		n = -ENODATA;
	else if (d->cq_error)
		n = d->cq_error;
	else
		n = memory_read_from_buffer(buf, count, &pos, d->cq_copy, d->cq_bytes);
	mutex_unlock(&d->lock);
	return n;
}
static struct bin_attribute bin_attr_native_cq = {
	.attr = { .name = "native_cq", .mode = 0400 },
	.size = TB132FU_CAMERA_CQ_COPY_MAX,
	.read = native_cq_read,
};

static ssize_t native_tdri_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mss_device *d = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&d->lock);
	n = sysfs_emit(buf, "attempted=%u error=%d bytes=%zu slots=5 slot_bytes=4096 copied=%u owner_tgid=%d generation=%llu held=%u iova0=%#llx iova1=%#llx iova2=%#llx iova3=%#llx iova4=%#llx storage_only=1\n",
		d->tdri_attempted, d->tdri_error, d->tdri_bytes, d->tdri_copied,
		d->tdri_owner_tgid, d->tdri_generation, mss_tdri_lease_count(d),
		(unsigned long long)d->tdri_iova[0], (unsigned long long)d->tdri_iova[1],
		(unsigned long long)d->tdri_iova[2], (unsigned long long)d->tdri_iova[3],
		(unsigned long long)d->tdri_iova[4]);
	mutex_unlock(&d->lock);
	return n;
}
static struct device_attribute dev_attr_native_tdri_state =
	__ATTR(native_tdri_state, 0400, native_tdri_state_show, NULL);

static ssize_t native_tdri_read(struct file *file, struct kobject *kobj,
		struct bin_attribute *attr, char *buf, loff_t pos, size_t count)
{
	struct mss_device *d = dev_get_drvdata(kobj_to_dev(kobj));
	ssize_t n;

	mutex_lock(&d->lock);
	if (!d->tdri_attempted)
		n = -ENODATA;
	else if (d->tdri_error)
		n = d->tdri_error;
	else
		n = memory_read_from_buffer(buf, count, &pos, d->tdri_copy, d->tdri_bytes);
	mutex_unlock(&d->lock);
	return n;
}
static struct bin_attribute bin_attr_native_tdri = {
	.attr = { .name = "native_tdri", .mode = 0400 },
	.size = 5 * SZ_4K,
	.read = native_tdri_read,
};

static int mss_clock_get(struct mss_device *d)
{
	struct device_node *msf, *clock_node;
	struct of_phandle_args spec;
	struct resource resource;
	int ret;
	msf = of_find_compatible_node(NULL, NULL, "mediatek,msf");
	if (!msf)
		return -ENODEV;
	ret = of_address_to_resource(msf, 0, &resource);
	if (ret || resource.start != 0x15010000ULL || resource_size(&resource) != 0x1000) {
		ret = ret ? ret : -EXDEV;
		goto msf;
	}
	ret = of_property_match_string(msf, "clock-names", "MFB_CG_IMG1_MSS");
	if (ret != 1) { ret = -EXDEV; goto msf; }
	ret = of_parse_phandle_with_args(msf, "clocks", "#clock-cells", 1, &spec);
	if (ret)
		goto msf;
	clock_node = spec.np;
	ret = of_address_to_resource(clock_node, 0, &resource);
	if (ret || spec.args_count != 1 || spec.args[0] != 5 ||
	    !of_device_is_compatible(clock_node, "mediatek,mt6893-imgsys1") ||
	    resource.start != 0x15020000ULL || resource_size(&resource) != 0x1000)
		ret = ret ? ret : -EXDEV;
	of_node_put(clock_node);
	if (!ret) {
		d->clock = of_clk_get(msf, 1);
		if (IS_ERR(d->clock))
			ret = PTR_ERR(d->clock);
	}
msf:
	of_node_put(msf);
	return ret;
}
static int mss_probe(struct platform_device *pdev)
{
	struct resource *resource;
	struct resource gce;
	struct mss_device *d;
	struct device *node;
	u32 irq_spec[3];
	u16 done, token;
	struct of_phandle_args mailbox;
	int ret;
	static_assert(sizeof(struct tb132fu_mss_config) == 2320);
	static_assert(sizeof(struct tb132fu_mss_request) == 24);
	static_assert(sizeof(struct tb132fu_mss_request32) == 12);
	static_assert(offsetof(struct tb132fu_mss_request, configs) == 8);
	static_assert(offsetof(struct tb132fu_mss_request, exec) == 16);
	static_assert(offsetof(struct tb132fu_mss_config, MSSCQLP_ENG_EN) == 768);
	static_assert(offsetof(struct tb132fu_mss_config, MSSDMT_TDRI_BASE) == 772);
	static_assert(offsetof(struct tb132fu_mss_config, dmas) == 1028);
	static_assert(offsetof(struct tb132fu_mss_config, update_dma_en) == 2052);
	static_assert(offsetof(struct tb132fu_mss_config, tpipe_used) == 2308);
	static_assert(offsetof(struct tb132fu_mss_config, qos) == 2312);
	static_assert(TB132FU_MSS_WAIT == 0x401c6d0a);
	static_assert(TB132FU_MSS_CLEAR == 0x400c6d0c);
	static_assert(TB132FU_MSS_ENQUEUE == 0xc0186d0e);
	static_assert(TB132FU_MSS_DEQUEUE == 0xc0186d10);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!resource || resource->start != MSS_PHYS || resource_size(resource) != MSS_REG_BYTES)
		return -EXDEV;
	ret = of_property_read_u32_array(pdev->dev.of_node, "interrupts", irq_spec, 3);
	if (ret || irq_spec[0] != 0 || irq_spec[1] != 349 || irq_spec[2] != IRQ_TYPE_LEVEL_HIGH)
		return ret ? ret : -EXDEV;
	ret = of_parse_phandle_with_args(pdev->dev.of_node, "mboxes", "#mbox-cells", 0, &mailbox);
	if (ret)
		return ret;
	ret = of_address_to_resource(mailbox.np, 0, &gce);
	if (ret || mailbox.args_count != 3 || mailbox.args[0] != 19 ||
	    mailbox.args[1] != 0 || mailbox.args[2] != 1 ||
	    !of_device_is_compatible(mailbox.np, "mediatek,mailbox-gce") ||
	    gce.start != 0x10318000ULL || resource_size(&gce) != 0x4000)
		ret = ret ? ret : -EXDEV;
	of_node_put(mailbox.np);
	if (ret)
		return ret;
	ret = of_property_read_u16(pdev->dev.of_node, "mss_frame_done", &done);
	if (!ret)
		ret = of_property_read_u16(pdev->dev.of_node, "mss_token", &token);
	if (ret || done != 56 || token != 665)
		return ret ? ret : -EXDEV;
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = &pdev->dev;
	d->resource = *resource;
	mutex_init(&d->lock);
	init_waitqueue_head(&d->job_wait);
	ret = mss_clock_get(d);
	if (ret) goto free;
	d->irq = platform_get_irq(pdev, 0);
	if (d->irq < 0) { ret = d->irq; goto clock; }
	if (!request_mem_region(resource->start, resource_size(resource), dev_name(d->dev))) {
		ret = -EBUSY; goto clock;
	}
	d->base = ioremap(resource->start, resource_size(resource));
	if (!d->base) { ret = -ENOMEM; goto region; }
	d->client = cmdq_mbox_create(d->dev, 0);
	if (IS_ERR_OR_NULL(d->client)) {
		ret = d->client ? PTR_ERR(d->client) : -EPROBE_DEFER;
		goto map;
	}
	if (!d->client->chan) { ret = -ENODEV; goto mailbox; }
	ret = request_irq(d->irq, mss_irq, IRQF_NO_AUTOEN, "tb132fu-mss-native", d);
	if (ret) goto mailbox;
	platform_set_drvdata(pdev, d);
	ret = device_create_file(d->dev, &dev_attr_native_state);
	if (ret) goto irq;
	ret = device_create_bin_file(d->dev, &bin_attr_native_request);
	if (ret) goto attribute;
	ret = device_create_bin_file(d->dev, &bin_attr_native_cq);
	if (ret) goto request;
	ret = device_create_file(d->dev, &dev_attr_native_tdri_state);
	if (ret) goto cq;
	ret = device_create_bin_file(d->dev, &bin_attr_native_tdri);
	if (ret) goto tdri_state;
	ret = alloc_chrdev_region(&d->number, 0, 1, "camera-mfb");
	if (ret) goto tdri;
	cdev_init(&d->cdev, &mss_fops);
	ret = cdev_add(&d->cdev, d->number, 1);
	if (ret) goto number;
	d->class = class_create("tb132fu-mss-native");
	if (IS_ERR(d->class)) { ret = PTR_ERR(d->class); goto cdev; }
	d->published = true;
	node = device_create(d->class, NULL, d->number, NULL, "camera-mfb");
	if (IS_ERR(node)) {
		ret = PTR_ERR(node); d->published = false; goto class;
	}
	/* Successful built-in/no-unbind probe remains counted for barrier access. */
	get_device(&pdev->dev);
	smp_store_release(&mss_guard_device, d);
	return 0;
class: class_destroy(d->class);
cdev: cdev_del(&d->cdev);
number: unregister_chrdev_region(d->number, 1);
tdri: device_remove_bin_file(d->dev, &bin_attr_native_tdri);
tdri_state: device_remove_file(d->dev, &dev_attr_native_tdri_state);
cq: device_remove_bin_file(d->dev, &bin_attr_native_cq);
request: device_remove_bin_file(d->dev, &bin_attr_native_request);
attribute: device_remove_file(d->dev, &dev_attr_native_state);
irq: platform_set_drvdata(pdev, NULL); free_irq(d->irq, d);
mailbox: cmdq_mbox_destroy(d->client);
map: iounmap(d->base);
region: release_mem_region(resource->start, resource_size(resource));
clock: clk_put(d->clock);
free: kfree(d); return ret;
}
int tb132fu_mss_guard_lock_empty(void)
{
 struct mss_device *d = smp_load_acquire(&mss_guard_device);
 if (!d)
  return -EPROBE_DEFER;
 if (!mutex_trylock(&d->lock))
  return -EBUSY;
 if (!d->published || d->poisoned || d->users || d->owner || d->job ||
     d->result_count || d->cq_held || mss_tdri_lease_count(d) ||
     d->supplier || d->powered || d->clock_on || d->irq_on || d->mailbox_on) {
  mutex_unlock(&d->lock);
  return -EBUSY;
 }
 /* Last checked stop drained the real channel and all callbacks before
  * publishing these absent supplier/packet states. No new polling/teardown.
  */
 return 0;
}

void tb132fu_mss_guard_unlock(void)
{
 struct mss_device *d = smp_load_acquire(&mss_guard_device);
 lockdep_assert_held(&d->lock);
 mutex_unlock(&d->lock);
}

/* Built-in only: no hot-unbind path can discard a poisoned supplier lease. */
static const struct of_device_id mss_match[] = {
	{ .compatible = "mediatek,mss" }, { }
};
MODULE_DEVICE_TABLE(of, mss_match);
static struct platform_driver mss_driver = {
	.probe = mss_probe,
	.driver = { .name = "tb132fu-mss-native", .of_match_table = mss_match,
		.suppress_bind_attrs = true },
};
module_platform_driver(mss_driver);
MODULE_LICENSE("GPL");
