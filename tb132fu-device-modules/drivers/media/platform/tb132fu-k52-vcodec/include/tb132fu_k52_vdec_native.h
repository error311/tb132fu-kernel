/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_K52_VDEC_NATIVE_H
#define TB132FU_K52_VDEC_NATIVE_H
#include <linux/types.h>
struct file;
struct mtk_vcodec_ctx;
struct mtk_vcodec_dev;

/* The video endpoint and each retained context pin provider storage; device
 * references alone do not preserve devm driver data after unbind.
 */
void tb132fu_vdec_device_init(struct mtk_vcodec_dev *dev);
void tb132fu_vdec_device_get(struct mtk_vcodec_dev *dev);
void tb132fu_vdec_device_put(struct mtk_vcodec_dev *dev);
void tb132fu_vdec_device_retiring(struct mtk_vcodec_dev *dev);

/* These take a referenced kernel context, never a firmware/user pointer.
 * The file, queue owner, or callback lookup must already pin that storage.
 */
bool tb132fu_vdec_ctx_get(const void *context);
bool tb132fu_vdec_ctx_publish_get(const void *context);
void tb132fu_vdec_ctx_put(const void *context);
bool tb132fu_vdec_ipi_get(struct mtk_vcodec_ctx *ctx, bool retirement);
void tb132fu_vdec_ipi_put(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_wait_ipi_begin(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_wait_ipi_put(struct mtk_vcodec_ctx *ctx);
/* CPU identities only. No clock, MMIO, firmware job or DMA admission. */
int tb132fu_vdec_ctx_init(struct mtk_vcodec_ctx *ctx, struct file *file,
 struct mtk_vcodec_dev *dev);
int tb132fu_vdec_ctx_control(struct mtk_vcodec_ctx *ctx);
/* New signed32 key for each firmware instance, including capability instances.
 * Caller has not published its handle; old callback/read/DMA owners must drain.
 */
int tb132fu_vdec_new_firmware_id(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_ctx_bind_daemon(struct mtk_vcodec_ctx *ctx);
/* Caller has removed context lookup and retired all queues/buffer owners.
 * This additionally refuses live firmware/readers/jobs/resource stages; it
 * destroys only empty CPU FD bookkeeping and referenced session identities.
 * No return value from here proves hardware, DMA or firmware retirement.
 */
int tb132fu_vdec_ctx_retire_cpu(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_ctx_seal_nohandle_close(struct mtk_vcodec_ctx *);
#endif
