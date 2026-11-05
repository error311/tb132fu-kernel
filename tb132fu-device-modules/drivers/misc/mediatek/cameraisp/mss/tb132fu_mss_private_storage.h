/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_MSS_PRIVATE_STORAGE_H
#define TB132FU_MSS_PRIVATE_STORAGE_H

/* Private future MSS-driver helper. No exported symbol, userspace mapping,
 * hardware access or submission. The frontend serializes every call with its
 * native mutex and retains its authenticated CAM owner/session. Borrowing is
 * permitted only with no other MSS job in flight. The frontend MUST retain
 * its exclusive supplier handle while this owner exists, including poison;
 * neither this helper nor timeout/close may put that supplier on its behalf. Validated input bytes must
 * be a driver-owned, stable snapshot, never the original writable allocation.
 */
#ifndef TB132FU_MSS_STORAGE_HOST_TEST
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/irqflags.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/pid.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#endif

/* Allocation policy bounds, not a CQ/TDRI hardware-access certificate. */
#define TB132FU_MSS_PRIVATE_BLOCKS 8U
#define TB132FU_MSS_PRIVATE_BYTES SZ_64K
#define TB132FU_MSS_PRIVATE_START 0x200000000ULL
#define TB132FU_MSS_PRIVATE_END   0x2ffffffffULL

struct tb132fu_mss_private_block {
	const void *cpu;
	dma_addr_t iova;
	size_t bytes, allocation_bytes;
	struct sg_table backing;
	bool backing_valid;
};

struct tb132fu_mss_private_owner {
	struct device *mss, *client;
	struct mtk_smi_tb132fu_mss_handle *supplier;
	struct iommu_domain *domain;
	struct pid *owner;
	struct tb132fu_mss_private_block *block[TB132FU_MSS_PRIVATE_BLOCKS];
	unsigned int blocks;
	size_t allocated_bytes;
	bool possible_submit, quarantined;
};

static int tb132fu_mss_private_ready(struct tb132fu_mss_private_owner *o)
{
	int ret;
	if (!o || !o->mss || !o->client || !o->supplier || !o->domain)
		return -EINVAL;
	ret = mtk_smi_tb132fu_mss_ready(o->mss, o->supplier);
	if (ret)
		return ret;
	if (iommu_get_domain_for_dev(o->client) != o->domain ||
	    o->domain->type != IOMMU_DOMAIN_DMA ||
	    !o->domain->geometry.force_aperture ||
	    o->domain->geometry.aperture_start != TB132FU_MSS_PRIVATE_START ||
	    o->domain->geometry.aperture_end != TB132FU_MSS_PRIVATE_END ||
	    PAGE_SIZE != 4096 || !(o->domain->pgsize_bitmap & PAGE_SIZE) ||
	    !o->client->dma_mask || *o->client->dma_mask != DMA_BIT_MASK(35) ||
	    o->client->coherent_dma_mask != DMA_BIT_MASK(35))
		return -EXDEV;
	return 0;
}

/* Borrow the caller-retained exclusive supplier lifetime. No handle transfer
 * or supplier put occurs here. dma_client returns a counted device reference;
 * that reference and the MSS reference stay until successful private put.
 */
static int tb132fu_mss_private_borrow(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *supplier,
		struct tb132fu_mss_private_owner **out)
{
	struct tb132fu_mss_private_owner *o;
	int ret;
	if (!mss || !supplier || !out || *out)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	o = kzalloc(sizeof(*o), GFP_KERNEL);
	if (!o)
		return -ENOMEM;
	o->mss = get_device(mss);
	if (!o->mss) { ret = -ENODEV; goto fail; }
	o->supplier = supplier;
	ret = mtk_smi_tb132fu_mss_dma_client(mss, supplier, &o->client);
	if (ret || !o->client || IS_ERR(o->client)) {
		if (!ret) ret = o->client ? PTR_ERR(o->client) : -ENODEV;
		if (IS_ERR(o->client)) o->client = NULL;
		goto fail;
	}
	o->domain = iommu_get_domain_for_dev(o->client);
	ret = tb132fu_mss_private_ready(o);
	if (ret) goto fail;
	o->owner = get_pid(task_tgid(current));
	if (!o->owner) { ret = -ESRCH; goto fail; }
	*out = o;
	return 0;
fail:
	if (o->client) put_device(o->client);
	if (o->mss) put_device(o->mss);
	kfree(o);
	return ret;
}

/* SG is the allocator's own page inventory, not another DMA mapping. Do not
 * pass coherent pages through dma_map_sg, dma_buf export or streaming sync.
 */
static int tb132fu_mss_private_translation(
		struct tb132fu_mss_private_owner *o,
		const struct tb132fu_mss_private_block *b)
{
	struct scatterlist *sg;
	u64 end;
	size_t done = 0, off;
	unsigned int i;
	if (!b->backing_valid || !b->backing.sgl ||
	    !b->backing.orig_nents ||
	    b->backing.orig_nents > b->allocation_bytes / PAGE_SIZE ||
	    b->backing.nents != b->backing.orig_nents ||
	    !b->allocation_bytes || !IS_ALIGNED(b->allocation_bytes, PAGE_SIZE) ||
	    !IS_ALIGNED(b->iova, PAGE_SIZE) ||
	    check_add_overflow((u64)b->iova, (u64)b->allocation_bytes - 1, &end) ||
	    b->iova < TB132FU_MSS_PRIVATE_START || end > TB132FU_MSS_PRIVATE_END)
		return -ERANGE;
	for_each_sg(b->backing.sgl, sg, b->backing.orig_nents, i) {
		phys_addr_t base;
		if (!sg_page(sg) || sg->offset || !sg->length ||
		    !IS_ALIGNED(sg->length, PAGE_SIZE) ||
		    sg->length > b->allocation_bytes - done)
			return -EOPNOTSUPP;
		base = sg_phys(sg);
		for (off = 0; off < sg->length; off += PAGE_SIZE) {
			phys_addr_t phys, last;
			if (check_add_overflow(base, (phys_addr_t)off, &phys) ||
			    check_add_overflow(phys, (phys_addr_t)PAGE_SIZE - 1, &last) ||
			    !phys ||
			    iommu_iova_to_phys(o->domain, b->iova + done + off) != phys ||
			    iommu_iova_to_phys(o->domain,
				b->iova + done + off + PAGE_SIZE - 1) != last)
				return -EFAULT;
		}
		done += sg->length;
	}
	return done == b->allocation_bytes ? 0 : -EOPNOTSUPP;
}

static void tb132fu_mss_private_free_block(
		struct tb132fu_mss_private_owner *o,
		struct tb132fu_mss_private_block *b)
{
	if (b->backing_valid) sg_free_table(&b->backing);
	dma_free_coherent(o->client, b->allocation_bytes, (void *)b->cpu, b->iova);
	kfree(b);
}

static int tb132fu_mss_private_check(struct tb132fu_mss_private_owner *o)
{
	unsigned int i;
	int ret;
	if (!o) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	if (o->quarantined) return -EUCLEAN;
	ret = tb132fu_mss_private_ready(o);
	for (i = 0; !ret && i < o->blocks; i++)
		ret = tb132fu_mss_private_translation(o, o->block[i]);
	if (!ret) ret = tb132fu_mss_private_ready(o);
	if (ret) o->quarantined = true;
	return ret;
}

/* Return only the authenticated full address and exact copied length. */
static int tb132fu_mss_private_view(struct tb132fu_mss_private_owner *o,
		const struct tb132fu_mss_private_block *b,
		dma_addr_t *iova, size_t *bytes)
{
	unsigned int i;
	int ret;
	if (!o || !b || !iova || !bytes) return -EINVAL;
	for (i = 0; i < o->blocks && o->block[i] != b; i++) { }
	if (i == o->blocks) return -EXDEV;
	ret = tb132fu_mss_private_check(o);
	if (ret) return ret;
	*iova = b->iova;
	*bytes = b->bytes;
	return 0;
}

/* Every successful block is sealed: copy exact validated bytes, zero page
 * padding, order writes with dma_wmb, then expose its const descriptor.
 * A supplier/domain failure after allocation retains the block internally.
 */
static int tb132fu_mss_private_alloc_copy(struct tb132fu_mss_private_owner *o,
		const void *validated_snapshot, size_t bytes,
		const struct tb132fu_mss_private_block **out)
{
	struct tb132fu_mss_private_block *b;
	size_t allocation_bytes;
	int ret, stable;
	if (!o || !validated_snapshot || !out || *out || !bytes ||
	    bytes > TB132FU_MSS_PRIVATE_BYTES)
		return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	if (o->quarantined) return -EUCLEAN;
	if (o->possible_submit || o->owner != task_tgid(current)) return -EACCES;
	allocation_bytes = PAGE_ALIGN(bytes);
	if (o->blocks >= TB132FU_MSS_PRIVATE_BLOCKS ||
	    allocation_bytes > TB132FU_MSS_PRIVATE_BYTES - o->allocated_bytes)
		return -E2BIG;
	ret = tb132fu_mss_private_ready(o);
	if (ret) return ret;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b) return -ENOMEM;
	b->bytes = bytes;
	b->allocation_bytes = allocation_bytes;
	b->cpu = dma_alloc_coherent(o->client, allocation_bytes, &b->iova, GFP_KERNEL);
	if (!b->cpu) { kfree(b); return -ENOMEM; }
	/* Custody is established before any later validation may fail. */
	o->block[o->blocks++] = b;
	o->allocated_bytes += allocation_bytes;
	ret = tb132fu_mss_private_ready(o);
	if (ret) { o->quarantined = true; return ret; }
	ret = dma_get_sgtable(o->client, &b->backing, (void *)b->cpu,
		b->iova, allocation_bytes);
	if (!ret) {
		b->backing_valid = true;
		ret = tb132fu_mss_private_translation(o, b);
	}
	if (!ret) {
		memcpy((void *)b->cpu, validated_snapshot, bytes);
		memset((u8 *)b->cpu + bytes, 0, allocation_bytes - bytes);
		dma_wmb();
	}
	stable = tb132fu_mss_private_ready(o);
	if (stable) { o->quarantined = true; return stable; }
	if (ret) {
		o->block[--o->blocks] = NULL;
		o->allocated_bytes -= allocation_bytes;
		tb132fu_mss_private_free_block(o, b);
		return ret;
	}
	*out = b;
	return 0;
}

/* Call BEFORE any packet submission or START that might admit hardware. An
 * admitted-error result may never be relabeled "never submitted" afterward.
 */
static int tb132fu_mss_private_mark_possible_submit(
		struct tb132fu_mss_private_owner *o)
{
	int ret;
	if (!o || !o->blocks || o->possible_submit || o->quarantined)
		return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	if (o->owner != task_tgid(current)) return -EACCES;
	ret = tb132fu_mss_private_check(o);
	if (ret) return ret;
	dma_wmb();
	o->possible_submit = true;
	return 0;
}

/* retired=true is an internal caller proof of completed CMDQ callback/drain,
 * owned native hardware/IRQ idle and SMI retirement, never a user flag, host
 * timeout or cmdq_mbox_stop return. Supplier ready is NOT an SMI-idle proof.
 * The frontend may release its borrowed supplier only after this function
 * succeeds and its other engine/clock/IRQ lifetime is genuinely idle.
 * An uncertain context is retained until the
 * qualified reset; this helper cannot rescue it or assert completion.
 */
static int tb132fu_mss_private_put(struct tb132fu_mss_private_owner **held,
		bool retired)
{
	struct tb132fu_mss_private_owner *o;
	unsigned int i;
	int ret;
	if (!held || !*held) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	o = *held;
	if (o->quarantined) return -EUCLEAN;
	if (o->possible_submit && !retired) {
		o->quarantined = true;
		return -EBUSY;
	}
	ret = tb132fu_mss_private_ready(o);
	if (ret) { o->quarantined = true; return ret; }
	for (i = 0; i < o->blocks; i++)
		tb132fu_mss_private_free_block(o, o->block[i]);
	o->blocks = 0;
	o->allocated_bytes = 0;
	put_pid(o->owner);
	put_device(o->client);
	put_device(o->mss);
	kfree(o);
	*held = NULL;
	return 0;
}
#endif
