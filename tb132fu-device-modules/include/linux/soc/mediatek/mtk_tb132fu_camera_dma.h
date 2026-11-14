/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_DMA_H
#define _MTK_TB132FU_CAMERA_DMA_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct dma_buf;
struct dma_buf_attachment;
struct ion_buffer;
struct ion_client;
struct ion_handle;
struct sg_table;
struct mtk_smi_tb132fu_camera_handle;
struct mtk_smi_tb132fu_img_handle;
struct mtk_smi_tb132fu_rsc_handle;

/* Allocation-memory lifetime only: exact attached CAM domain2/table clients.
 * This handle retains no producer, SMI clock or wake permission. The caller
 * proves real SMI ownership separately before map/replay/unmap/absence checks.
 */
struct tb132fu_camera_iommu_handle {
 void *lease;
 u64 generation;
};
int mtk_iommu_tb132fu_camera_memory_get(struct device *const clients[5],
 struct tb132fu_camera_iommu_handle *handle);
int mtk_iommu_tb132fu_camera_memory_ready(
 const struct tb132fu_camera_iommu_handle *handle);
int mtk_iommu_tb132fu_camera_memory_put(
 struct tb132fu_camera_iommu_handle *handle);
int mtk_smi_tb132fu_camera_memory_get(struct device *camsys,
 struct mtk_smi_tb132fu_camera_handle *supplier,
 struct tb132fu_camera_iommu_handle *handle);

/* Exact K52 CAM_MRAWI_MDP and RAW-A IMGO requests, without encoded aliases. */
#define TB132FU_CAMERA_IOVA_PORT 416U
#define TB132FU_CAMERA_RAWA_IOVA_PORT 512U

static inline bool tb132fu_camera_iova_port_allowed(u32 port)
{
	return port == TB132FU_CAMERA_IOVA_PORT ||
	       port == TB132FU_CAMERA_RAWA_IOVA_PORT;
}

static inline bool tb132fu_camera_dma_port(u32 port)
{
	u32 larb = (port >> 5) & 0x3f;

	return larb == 13 || larb == 14 || larb == 16 || larb == 17 || larb == 18;
}

/* Separate IMG ownership; never widens the RAW416/512 permission above. */
#define TB132FU_DIP_A_IOVA_PORT 288U

static inline bool tb132fu_dip_iova_port_allowed(u32 port)
{
	return port == TB132FU_DIP_A_IOVA_PORT;
}

/* Classify all IMG aliases into the private branch, then check exact 288. */
static inline bool tb132fu_dip_dma_port(u32 port)
{
	u32 larb = (port >> 5) & 0x3f;

	return larb == 9 || larb == 11;
}

/* RSC publishes the exact legacy larb20 port0 route. Other aliases remain
 * inside the private branch so they cannot fall through to legacy mapping.
 */
#define TB132FU_RSC_IOVA_PORT 640U

static inline bool tb132fu_rsc_iova_port_allowed(u32 port)
{
	return port == TB132FU_RSC_IOVA_PORT;
}

static inline bool tb132fu_rsc_dma_port(u32 port)
{
	return ((port >> 5) & 0x3f) == 20U;
}

static inline bool tb132fu_native_dma_port(u32 port)
{
	return tb132fu_camera_dma_port(port) || tb132fu_dip_dma_port(port)
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
		|| tb132fu_rsc_dma_port(port)
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
		|| ((port >> 5) == 22U || (port >> 5) == 23U)
#endif
		;
}

#define TB132FU_DMA_BROKER_CAM 1U
#define TB132FU_DMA_BROKER_DIP 2U
#define TB132FU_DMA_BROKER_CCU 3U
#define TB132FU_DMA_BROKER_RSC 4U

/* Real allocation ownership excludes CAM's tagged private mapping exports.
 * Snapshot under native_lock -> buffer.lock -> allocator export-list lock.
 * Notifications only queue the global idle reaper; no buffer pointer escapes
 * an allocator lock and no native/supplier lock is acquired in the callback.
 */
struct dma_buf *tb132fu_ion_camera_share_dma_buf(struct ion_client *client,
		struct ion_handle *handle);
bool tb132fu_ion_camera_buffer_external(struct ion_buffer *buffer);
void tb132fu_camera_dma_external_changed(void);

/* Exclusive producer broker; counted consumers borrow that exact mapping. */
int tb132fu_camera_dma_claim(struct ion_buffer *buffer, u32 broker);
int tb132fu_camera_dma_unclaim(struct ion_buffer *buffer, u32 broker);

/* Allocation/translation pin only. Before submitting a hardware job the caller
 * must separately prove producer completion, cache ordering and every accessed
 * byte. Retain the authenticated consumer supplier through final lease release.
 * No additional mapping or relaxation of the producer's exclusive claim occurs.
 */
struct tb132fu_camera_dma_lease;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MSS_NATIVE)
struct mtk_smi_tb132fu_mss_handle;
/* The frontend owns MSS clocks, MMIO, IRQ and CMDQ. This lease pins the already
 * committed IMG/larb9/domain2 supplier; it does not activate a second pipeline.
 */
int mtk_smi_tb132fu_mss_hold(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle **out);
int mtk_smi_tb132fu_mss_ready(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *handle);
/* Conservative whole IMG cohort idle, with existing ownership/fault checks.
 * Caller must separately retire its actual MSS/GCE transaction.
 */
int mtk_smi_tb132fu_mss_idle(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *handle);
/* Before submission only: bounded wait for captured external STAT-only
 * traffic. Three fully idle samples are still required. This cannot certify
 * retirement or replace mtk_smi_tb132fu_mss_idle after an admitted job.
 */
int mtk_smi_tb132fu_mss_admission_idle(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *handle);
int mtk_smi_tb132fu_mss_dma_client(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *handle, struct device **client);
/* Caller must prove MSS IRQ/CMDQ/hardware idle before dropping this lease. */
int mtk_smi_tb132fu_mss_put(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle **handle);
#endif
#define TB132FU_DMA_BROKER_MSS 5U

#define TB132FU_DMA_BROKER_WPE 6U
/* Exact WPE ordinary-MDP context: CAM-only port416 allocation borrow.
 * Caller owns the authenticated native IMG consumer supplier. Existing CAM
 * checks bind the current guarded owner, READY map, actual same DMA domain,
 * full translations and counted producer borrower before releasing CAM lock.
 * No new mapping, file reference, cache operation or shutdown ordering.
 * Returns a full-allocation lease (<=native CAM64MiB); MSS stays<=16MiB.
 * Raw address containment is NOT a hardware fetch-span/completion proof.
 * Caller must retain this in opaque MDP ownership until verified normal-WAIT
 * retirement and lease_put(true); cancellation/failure retains/quarantines it.
 * Generic lease_fd/address calls reject broker6; only this entry admits it.
 */
int tb132fu_camera_dma_wpe_address(struct device *consumer, u32 address,
 struct tb132fu_camera_dma_lease **out);
int tb132fu_camera_dma_lease_fd(struct device *consumer, u32 broker,
		u32 fd, u32 address, size_t offset, size_t length,
		struct tb132fu_camera_dma_lease **out);
int tb132fu_camera_dma_lease_address(struct device *consumer, u32 broker,
		u32 address, size_t length, struct tb132fu_camera_dma_lease **out);
/* MSS-only atomic borrow of the canonical allocation containing the exact
 * requested slice. Returns one counted full lease and its authenticated slice
 * offset; no cache operation or producer completion is implied.
 */
int tb132fu_camera_dma_lease_allocation_address(struct device *consumer,
		u32 address, size_t length, size_t *slice_offset,
		struct tb132fu_camera_dma_lease **out);
dma_addr_t tb132fu_camera_dma_lease_iova(const struct tb132fu_camera_dma_lease *lease);
size_t tb132fu_camera_dma_lease_length(const struct tb132fu_camera_dma_lease *lease);
/* Held-owner metadata only; reacquire the whole allocation to authenticate
 * live producer/domain/translations before admitting any accessed range.
 */
int tb132fu_camera_dma_lease_allocation(
		const struct tb132fu_camera_dma_lease *lease,
		size_t *offset, size_t *bytes);
/* Work/process context only. hardware_retired=true requires a genuine owned
 * completion or proof that the consumer never submitted. False retains all
 * references and quarantines the producer. No IRQ-context or guessed teardown.
 */
int tb132fu_camera_dma_lease_put(struct tb132fu_camera_dma_lease **lease,
		bool hardware_retired);


enum tb132fu_camera_cache_op {
	TB132FU_CAMERA_CACHE_CLEAN,
	TB132FU_CAMERA_CACHE_INVALIDATE,
	TB132FU_CAMERA_CACHE_FLUSH,
	TB132FU_CAMERA_CACHE_UNSUPPORTED,
};

/* Sync only the exact retained allocation range. A successful cache operation
 * does not certify producer completion or consumer retirement. The caller
 * must order it after the real legacy ownership transfer / owned completion.
 */
int tb132fu_camera_dma_lease_cache(struct tb132fu_camera_dma_lease *lease,
		enum tb132fu_camera_cache_op op);
/* Private MSS diagnostic: copy at most one vendor CQ slot from the exact
 * retained allocation range. Never maps a raw IOVA or grants DMA execution.
 * Caller owns the existing camera transaction; capture is observational.
 */
#define TB132FU_CAMERA_CQ_COPY_MAX 9600U
int tb132fu_camera_dma_lease_copy_cpu(struct tb132fu_camera_dma_lease *lease,
		void *destination, size_t length);
/* Compare retained allocation identity, never a second lookup of a mutable FD. */
bool tb132fu_camera_dma_lease_same_allocation(
		const struct tb132fu_camera_dma_lease *a,
		const struct tb132fu_camera_dma_lease *b);


/* Caller owns the committed ISP transaction and must put the returned dev. */
int mtk_smi_tb132fu_camera_dma_client(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle, u32 port,
		struct device **client);

/* Caller owns the committed IMG transaction and must put the returned dev. */
int mtk_smi_tb132fu_img_dma_client(struct device *img,
		struct mtk_smi_tb132fu_img_handle *handle, u32 port,
		struct device **client);
/* Same committed IMG/larb9 transaction, for WPE ports15..17 only. */
int mtk_smi_tb132fu_wpe_dma_client(struct device *img,
		struct mtk_smi_tb132fu_img_handle *handle, struct device **client);

/* Private built-in transaction: exact ION buffer/export and active ISP TGID. */
int tb132fu_camera_owned_iova(struct ion_buffer *buffer, struct dma_buf *dmabuf,
			    u32 port, dma_addr_t *iova, size_t *length);
/* Authorizes only the exact attachment registered by the transaction above. */
bool tb132fu_camera_dma_attachment_owned(struct dma_buf_attachment *attachment);
bool tb132fu_camera_dma_attachment_syncable(struct dma_buf_attachment *attachment);
bool tb132fu_camera_dma_attachment_retiring(struct dma_buf_attachment *attachment);
/* Real exporter unmap while a cached attachment and its table stay retained. */
int tb132fu_ion_camera_attachment_unmap(struct dma_buf_attachment *attachment,
				      struct sg_table *table);
/* Authenticate a user mapping of this exact exporter object, without reads. */
int tb132fu_ion_camera_buffer_range(struct ion_buffer *buffer,
		unsigned long address, size_t length, size_t *offset);
/* handled=false leaves an unrelated buffer on its existing cache path. */
int tb132fu_camera_dma_cache(struct ion_buffer *buffer,
			    enum tb132fu_camera_cache_op op, bool whole,
			    unsigned long user_address, size_t requested_length,
			    bool from_kernel,
			    bool *handled);

#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
int tb132fu_dip_owned_iova(struct ion_buffer *buffer, struct dma_buf *dmabuf,
			 u32 port, dma_addr_t *iova, size_t *length);
bool tb132fu_dip_dma_attachment_owned(struct dma_buf_attachment *attachment);
bool tb132fu_dip_dma_attachment_syncable(struct dma_buf_attachment *attachment);
bool tb132fu_dip_dma_attachment_retiring(struct dma_buf_attachment *attachment);
int tb132fu_dip_dma_cache(struct ion_buffer *buffer,
			enum tb132fu_camera_cache_op op, bool whole,
			unsigned long user_address, size_t requested_length,
			bool from_kernel, bool *handled);
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
static inline bool tb132fu_ccu_iova_port_allowed(u32 port)
{
	return port == 704U;
}
int tb132fu_ccu_owned_iova(struct ion_buffer *buffer,
		struct dma_buf *dmabuf, u32 port, u32 coherent,
		u32 reserve_start, u32 reserve_end, dma_addr_t *iova,
		size_t *length);
int tb132fu_ccu_dma_cache(struct ion_buffer *buffer,
		enum tb132fu_camera_cache_op op, bool whole,
		unsigned long user_address, size_t requested_length,
		bool from_kernel, bool *handled);
bool tb132fu_ccu_dma_attachment_owned(struct dma_buf_attachment *attachment);
bool tb132fu_ccu_dma_attachment_syncable(struct dma_buf_attachment *attachment);
bool tb132fu_ccu_dma_attachment_retiring(struct dma_buf_attachment *attachment);
/* Exact selected ION dma_buf_ops identity; caller holds the dma-buf ref. */
int tb132fu_ion_multimedia_export(struct dma_buf *dmabuf,
		struct ion_buffer **buffer);
#endif

#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
int mtk_smi_tb132fu_rsc_hold(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle **handle);
int mtk_smi_tb132fu_rsc_ready(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *handle);
int mtk_smi_tb132fu_rsc_idle(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *handle);
int mtk_smi_tb132fu_rsc_put(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle **handle);
int mtk_smi_tb132fu_rsc_dma_client(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *handle, u32 port,
		struct device **client);
int tb132fu_rsc_owned_iova(struct ion_buffer *buffer, struct dma_buf *dmabuf,
		u32 port, dma_addr_t *iova, size_t *length);
bool tb132fu_rsc_dma_attachment_owned(struct dma_buf_attachment *attachment);
bool tb132fu_rsc_dma_attachment_syncable(struct dma_buf_attachment *attachment);
bool tb132fu_rsc_dma_attachment_retiring(struct dma_buf_attachment *attachment);
int tb132fu_rsc_dma_cache(struct ion_buffer *buffer,
		enum tb132fu_camera_cache_op op, bool whole,
		unsigned long user_address, size_t requested_length,
		bool from_kernel, bool *handled);
#endif

static inline bool tb132fu_ion_dma_attachment_owned(struct dma_buf_attachment *a)
{
	if (tb132fu_camera_dma_attachment_owned(a))
		return true;
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
	if (tb132fu_dip_dma_attachment_owned(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
	if (tb132fu_rsc_dma_attachment_owned(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	return tb132fu_ccu_dma_attachment_owned(a);
#else
	return false;
#endif
}

static inline bool tb132fu_ion_dma_attachment_syncable(struct dma_buf_attachment *a)
{
	if (tb132fu_camera_dma_attachment_syncable(a))
		return true;
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
	if (tb132fu_dip_dma_attachment_syncable(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
	if (tb132fu_rsc_dma_attachment_syncable(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	return tb132fu_ccu_dma_attachment_syncable(a);
#else
	return false;
#endif
}

static inline bool tb132fu_ion_dma_attachment_retiring(struct dma_buf_attachment *a)
{
	if (tb132fu_camera_dma_attachment_retiring(a))
		return true;
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
	if (tb132fu_dip_dma_attachment_retiring(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
	if (tb132fu_rsc_dma_attachment_retiring(a))
		return true;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	return tb132fu_ccu_dma_attachment_retiring(a);
#else
	return false;
#endif
}

#endif
