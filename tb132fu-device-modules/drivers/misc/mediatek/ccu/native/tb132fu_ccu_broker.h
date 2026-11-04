/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_BROKER_H
#define TB132FU_CCU_BROKER_H

#include <linux/dma-buf.h>
#include <linux/pid.h>
#include <linux/types.h>

struct ion_buffer;
struct tb132fu_ccu_routes;
struct tb132fu_ccu_broker;
struct tb132fu_ccu_dma_ops;

/* The caller supplies its live per-file generation and final-fput owner
 * check. The callback must not reenter this broker.
 */
int tb132fu_ccu_broker_create(struct device *owner,
		struct tb132fu_ccu_routes *routes, struct pid *tgid,
		u64 generation,
		bool (*session_live)(void *cookie, struct pid *tgid, u64 generation),
		int (*idle)(void *cookie), void *cookie,
		struct tb132fu_ccu_broker **out);

/* Caller retains broker and routes on any nonzero result. A zero result
 * releases this object; stopped and idle must cover CCU and L13 DMA/IRQ/jobs.
 */
int tb132fu_ccu_broker_destroy(struct tb132fu_ccu_broker *broker,
		bool stopped);

/* Exact 704 user ION GET_IOVA path. The exporter-authenticated dma-buf and
 * ION handle refer to the same allocation. Repeated exports reuse one IOVA.
 */
int tb132fu_ccu_owned_iova(struct ion_buffer *buffer,
		struct dma_buf *dmabuf, u32 port, u32 coherent,
		u32 reserve_start, u32 reserve_end, dma_addr_t *iova,
		size_t *length);

enum tb132fu_camera_cache_op;
int tb132fu_ccu_dma_cache(struct ion_buffer *buffer,
		enum tb132fu_camera_cache_op op, bool whole,
		unsigned long user_address, size_t requested_length,
		bool from_kernel, bool *handled);

bool tb132fu_ccu_dma_attachment_owned(struct dma_buf_attachment *attachment);
bool tb132fu_ccu_dma_attachment_syncable(struct dma_buf_attachment *attachment);
bool tb132fu_ccu_dma_attachment_retiring(struct dma_buf_attachment *attachment);

/* Cookie for these ops is the broker. IMPORT27 reuses held user port704
 * mappings; ALLOC33 maps a new binary on port736.
 */
const struct tb132fu_ccu_dma_ops *tb132fu_ccu_broker_dma_ops(void);

#endif
