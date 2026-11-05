// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include "mtk_vcodec_mem.h"
#include "tb132fu_vcu_dec_memory.h"

/*
 * #undef pr_debug
 * #define pr_debug pr_info
 */

static atomic64_t mtk_vcu_va_cnt = ATOMIC64_INIT(0);

struct mtk_vcu_queue *mtk_vcu_mem_init(struct device *dev,
	struct cmdq_client *cmdq_client)
{
	struct mtk_vcu_queue *vcu_queue;

	pr_debug("Allocate new vcu queue !\n");
	vcu_queue = vzalloc(sizeof(struct mtk_vcu_queue));
	if (vcu_queue == NULL) {
		pr_info("Allocate new vcu queue fail!\n");
		return NULL;
	}
	INIT_LIST_HEAD(&vcu_queue->pa_pages.list);
	INIT_LIST_HEAD(&vcu_queue->decoder_memory);
	vcu_queue->mem_ops = &vb2_dma_contig_memops;
	vcu_queue->dev = dev;
	vcu_queue->cmdq_client = cmdq_client;
	atomic_set(&vcu_queue->control_commits, 0);
	atomic_set(&vcu_queue->packet_refs, 0);
	vcu_queue->alloc_queue.dma_dir = DMA_BIDIRECTIONAL;
	vcu_queue->alloc_queue.mem_ops = &vb2_dma_contig_memops;
	vcu_queue->num_buffers = 0;
	vcu_queue->map_buf_pa = 0;
	mutex_init(&vcu_queue->mmap_lock);

	return vcu_queue;
}

int mtk_vcu_mem_release(struct mtk_vcu_queue *vcu_queue)
{
	struct mtk_vcu_mem *vcu_buffer;
	unsigned int buffer;
	struct vcu_pa_pages *tmp;
	struct list_head *p, *q;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	int native_ret;

	native_ret = tb132fu_vcu_dec_memory_release(vcu_queue);
	if (native_ret)
		return native_ret;
#endif

	mutex_lock(&vcu_queue->mmap_lock);
	pr_debug("Release vcu queue !\n");
	vcu_queue->closing = true;
	if (atomic_read(&vcu_queue->packet_refs)) {
		mutex_unlock(&vcu_queue->mmap_lock);
		return -EBUSY;
	}
	/* VMA/GCE references are real owners. Keep the complete queue on
	 * uncertainty; close is not evidence of DMA or callback retirement. */
	for (buffer = 0; buffer < vcu_queue->num_buffers; buffer++)
		if (atomic_read(&vcu_queue->bufs[buffer].ref_cnt) != 1) {
			mutex_unlock(&vcu_queue->mmap_lock);
			return -EBUSY;
		}
	list_for_each_entry(tmp, &vcu_queue->pa_pages.list, list)
		if (atomic_read(&tmp->ref_cnt) != 1) {
			mutex_unlock(&vcu_queue->mmap_lock);
			return -EBUSY;
		}
	if (vcu_queue->num_buffers != 0) {
		for (buffer = 0; buffer < vcu_queue->num_buffers; buffer++) {
			vcu_buffer = &vcu_queue->bufs[buffer];
			if (vcu_buffer->dbuf == NULL) {
				vcu_queue->mem_ops->put(vcu_buffer->mem_priv);
				kfree(vcu_buffer->vb);
			} else
				dma_buf_put(vcu_buffer->dbuf);

			pr_debug("Free %d dbuf = %p size = %d mem_priv = %lx ref_cnt = %d\n",
				 buffer, vcu_buffer->dbuf,
				 (unsigned int)vcu_buffer->size,
				 (unsigned long)vcu_buffer->mem_priv,
				 atomic_read(&vcu_buffer->ref_cnt));
		}
	}

	list_for_each_safe(p, q, &vcu_queue->pa_pages.list) {
		tmp = list_entry(p, struct vcu_pa_pages, list);
		cmdq_mbox_buf_free(
			vcu_queue->cmdq_client,
			(void *)(unsigned long)tmp->kva,
			(dma_addr_t)tmp->pa);
		pr_info("Free cmdq pa %llx ref_cnt = %d\n", tmp->pa,
			atomic_read(&tmp->ref_cnt));
		list_del(p);
		kfree(tmp);
	}
	mutex_unlock(&vcu_queue->mmap_lock);
	vfree(vcu_queue);
	return 0;
}

void *mtk_vcu_set_buffer(struct mtk_vcu_queue *vcu_queue,
	struct mem_obj *mem_buff_data, struct vb2_buffer *src_vb,
	struct vb2_buffer *dst_vb)
{
	struct mtk_vcu_mem *vcu_buffer;
	unsigned int num_buffers, plane;
	unsigned int buffer;
	dma_addr_t *dma_addr = NULL;
	struct dma_buf *dbuf = NULL;

	mutex_lock(&vcu_queue->mmap_lock);
	pr_debug("[%s] %d iova = %llx src_vb = %p dst_vb = %p\n",
		__func__, vcu_queue->num_buffers, mem_buff_data->iova,
		src_vb, dst_vb);

	num_buffers = vcu_queue->num_buffers;
	if (vcu_queue->closing ||
	    mem_buff_data->len > CODEC_ALLOCATE_MAX_BUFFER_SIZE ||
		mem_buff_data->len == 0U || num_buffers >= CODEC_MAX_BUFFER) {
		pr_info("Set buffer fail: buffer len = %u num_buffers = %d !!\n",
			   mem_buff_data->len, num_buffers);
		mutex_unlock(&vcu_queue->mmap_lock);
		return ERR_PTR(-EINVAL);
	}

	for (buffer = 0; buffer < num_buffers; buffer++) {
		vcu_buffer = &vcu_queue->bufs[buffer];
		if (mem_buff_data->iova == (u64)vcu_buffer->iova &&
		    mem_buff_data->len <= vcu_buffer->size) {
			/* Table owns one reference; the future admitted mmap calls
			 * vm_open for every initial/fork/split VMA separately. */
			mutex_unlock(&vcu_queue->mmap_lock);
			return vcu_buffer->mem_priv;
		}
	}

	vcu_buffer = &vcu_queue->bufs[num_buffers];
	if (dbuf == NULL && src_vb != NULL)
		for (plane = 0; plane < src_vb->num_planes; plane++) {
			dma_addr = src_vb->vb2_queue->mem_ops->cookie(
				src_vb, src_vb->planes[plane].mem_priv);
			if (dma_addr && *dma_addr == mem_buff_data->iova &&
			    mem_buff_data->len <= src_vb->planes[plane].length) {
				dbuf = src_vb->planes[plane].dbuf;
				vcu_buffer->size = src_vb->planes[plane].length;
				vcu_buffer->mem_priv = src_vb->planes[plane].mem_priv;
				pr_debug("src size = %d mem_buff_data len = %d\n",
					(unsigned int)vcu_buffer->size,
					(unsigned int)mem_buff_data->len);
			}
		}
	if (dbuf == NULL && dst_vb != NULL)
		for (plane = 0; plane < dst_vb->num_planes; plane++) {
			dma_addr = dst_vb->vb2_queue->mem_ops->cookie(
				dst_vb, dst_vb->planes[plane].mem_priv);
			if (dma_addr && *dma_addr == mem_buff_data->iova &&
			    mem_buff_data->len <= dst_vb->planes[plane].length) {
				dbuf = dst_vb->planes[plane].dbuf;
				vcu_buffer->size = dst_vb->planes[plane].length;
				vcu_buffer->mem_priv = dst_vb->planes[plane].mem_priv;
				pr_debug("dst size = %d mem_buff_data len = %d\n",
					(unsigned int)vcu_buffer->size,
					(unsigned int)mem_buff_data->len);
			}
		}

	if (dbuf == NULL) {
		mutex_unlock(&vcu_queue->mmap_lock);
		pr_debug("Set buffer not found: buffer len = %u iova = %llx !!\n",
			   mem_buff_data->len, mem_buff_data->iova);
		return ERR_PTR(-ENOMEM);
	}
	vcu_buffer->dbuf = dbuf;
	vcu_buffer->iova = *dma_addr;
	get_dma_buf(dbuf);
	vcu_queue->num_buffers++;
	atomic_set(&vcu_buffer->ref_cnt, 1);
	mutex_unlock(&vcu_queue->mmap_lock);

	pr_debug("[%s] Num_buffers = %d iova = %llx dbuf = %p size = %d mem_priv = %lx\n",
		__func__, vcu_queue->num_buffers, mem_buff_data->iova,
		vcu_buffer->dbuf, (unsigned int)vcu_buffer->size,
		(unsigned long)vcu_buffer->mem_priv);

	return vcu_buffer->mem_priv;
}

void *mtk_vcu_get_buffer(struct mtk_vcu_queue *vcu_queue,
						 struct mem_obj *mem_buff_data)
{
	void *cook, *dma_addr;
	struct mtk_vcu_mem *vcu_buffer;
	unsigned int buffers;

	mutex_lock(&vcu_queue->mmap_lock);
	buffers = vcu_queue->num_buffers;
	if (vcu_queue->closing ||
	    mem_buff_data->len > CODEC_ALLOCATE_MAX_BUFFER_SIZE ||
		mem_buff_data->len == 0U || buffers >= CODEC_MAX_BUFFER) {
		pr_info("Get buffer fail: buffer len = %u num_buffers = %d !!\n",
			   mem_buff_data->len, buffers);
		mutex_unlock(&vcu_queue->mmap_lock);
		return ERR_PTR(-EINVAL);
	}

	vcu_buffer = &vcu_queue->bufs[buffers];
	vcu_buffer->vb = kzalloc(sizeof(*vcu_buffer->vb), GFP_KERNEL);
	if (!vcu_buffer->vb) {
		mutex_unlock(&vcu_queue->mmap_lock);
		return ERR_PTR(-ENOMEM);
	}
	vcu_buffer->vb->vb2_queue = &vcu_queue->alloc_queue;
	vcu_buffer->mem_priv = vcu_queue->mem_ops->alloc(vcu_buffer->vb,
		vcu_queue->dev, mem_buff_data->len);
	vcu_buffer->size = mem_buff_data->len;
	vcu_buffer->dbuf = NULL;
	if (IS_ERR_OR_NULL(vcu_buffer->mem_priv)) {
		int err = vcu_buffer->mem_priv ? PTR_ERR(vcu_buffer->mem_priv) : -ENOMEM;
		kfree(vcu_buffer->vb);
		vcu_buffer->vb = NULL;
		mutex_unlock(&vcu_queue->mmap_lock);
		return ERR_PTR(err);
	}

	cook = vcu_queue->mem_ops->vaddr(vcu_buffer->vb, vcu_buffer->mem_priv);
	dma_addr = vcu_queue->mem_ops->cookie(vcu_buffer->vb, vcu_buffer->mem_priv);

	mem_buff_data->iova = *(dma_addr_t *)dma_addr;
	vcu_buffer->iova = *(dma_addr_t *)dma_addr;
	vcu_buffer->va_id = atomic64_inc_return(&mtk_vcu_va_cnt);
	if (!vcu_buffer->va_id)
		vcu_buffer->va_id = atomic64_inc_return(&mtk_vcu_va_cnt);
	mem_buff_data->va = vcu_buffer->va_id;
	mem_buff_data->pa = 0;
	atomic_set(&vcu_buffer->ref_cnt, 1);
	vcu_queue->num_buffers++;
	mutex_unlock(&vcu_queue->mmap_lock);

	pr_debug("[%s] Num_buffers = %d iova = %llx va = %p va_id = %lld size = %d mem_priv = %lx\n",
		__func__, vcu_queue->num_buffers, mem_buff_data->iova,
		cook, vcu_buffer->va_id, (unsigned int)vcu_buffer->size,
		(unsigned long)vcu_buffer->mem_priv);

	return vcu_buffer->mem_priv;
}

void *mtk_vcu_get_page(struct mtk_vcu_queue *vcu_queue,
						 struct mem_obj *mem_buff_data)
{
	dma_addr_t temp_pa = 0;
	void *mem_priv;
	struct vcu_pa_pages *tmp;

	if (vcu_queue->closing || !vcu_queue->cmdq_client)
		return ERR_PTR(-EAGAIN);
	mem_priv = cmdq_mbox_buf_alloc(vcu_queue->cmdq_client, &temp_pa);
	if (IS_ERR_OR_NULL(mem_priv))
		return mem_priv ? mem_priv : ERR_PTR(-ENOMEM);
	tmp = kmalloc(sizeof(struct vcu_pa_pages), GFP_KERNEL);
	if (!tmp) {
		cmdq_mbox_buf_free(vcu_queue->cmdq_client, mem_priv, temp_pa);
		return ERR_PTR(-ENOMEM);
	}

	mutex_lock(&vcu_queue->mmap_lock);
	tmp->pa = temp_pa;
	mem_buff_data->pa = temp_pa;
	tmp->kva = (unsigned long)mem_priv;
	mem_buff_data->va = CODEC_MSK((unsigned long)mem_priv);
	mem_buff_data->iova = 0;
	atomic_set(&tmp->ref_cnt, 1);
	list_add_tail(&tmp->list, &vcu_queue->pa_pages.list);
	mutex_unlock(&vcu_queue->mmap_lock);

	return mem_priv;
}

int mtk_vcu_free_buffer(struct mtk_vcu_queue *vcu_queue,
						struct mem_obj *mem_buff_data)
{
	struct mtk_vcu_mem *vcu_buffer;
	void *cook, *dma_addr;
	unsigned int buffer, num_buffers, last_buffer;
	int ret = -EINVAL;

	mutex_lock(&vcu_queue->mmap_lock);
	num_buffers = vcu_queue->num_buffers;
	if (num_buffers != 0U) {
		for (buffer = 0; buffer < num_buffers; buffer++) {
			vcu_buffer = &vcu_queue->bufs[buffer];
			if (vcu_buffer->dbuf != NULL)
				continue;
			cook = vcu_queue->mem_ops->vaddr(vcu_buffer->vb, vcu_buffer->mem_priv);
			dma_addr =
				vcu_queue->mem_ops->cookie(
				    vcu_buffer->vb, vcu_buffer->mem_priv);

			if (mem_buff_data->va == vcu_buffer->va_id &&
			    mem_buff_data->iova == *(dma_addr_t *)dma_addr &&
			    mem_buff_data->len == vcu_buffer->size &&
			    atomic_read(&vcu_buffer->ref_cnt) == 1) {
				pr_debug("Free buff = %d iova = %llx va = %p va_id = %llx, queue_num = %d\n",
						buffer, mem_buff_data->iova,
						cook, mem_buff_data->va,
						num_buffers);
				vcu_queue->mem_ops->put(vcu_buffer->mem_priv);
				kfree(vcu_buffer->vb);
				vcu_buffer->vb = NULL;
				atomic_dec(&vcu_buffer->ref_cnt);

				last_buffer = num_buffers - 1U;
				if (last_buffer != buffer)
					vcu_queue->bufs[buffer] =
						vcu_queue->bufs[last_buffer];
				vcu_queue->bufs[last_buffer].mem_priv = NULL;
				vcu_queue->bufs[last_buffer].size = 0;
				vcu_queue->bufs[last_buffer].dbuf = NULL;
				vcu_queue->num_buffers--;
				ret = 0;
				break;
			}
		}
	}
	mutex_unlock(&vcu_queue->mmap_lock);

	if (ret != 0)
		pr_info("Can not free memory va %llx iova %llx len %u!\n",
			   mem_buff_data->va, mem_buff_data->iova,
			   mem_buff_data->len);

	return ret;
}

int mtk_vcu_free_page(struct mtk_vcu_queue *vcu_queue,
						struct mem_obj *mem_buff_data)
{
	int ret = -EINVAL;
	struct vcu_pa_pages *tmp;
	struct list_head *p, *q;

	mutex_lock(&vcu_queue->mmap_lock);
	list_for_each_safe(p, q, &vcu_queue->pa_pages.list) {
		tmp = list_entry(p, struct vcu_pa_pages, list);
		if (tmp->pa == mem_buff_data->pa &&
			CODEC_MSK(tmp->kva) == mem_buff_data->va &&
			atomic_read(&tmp->ref_cnt) == 1) {
			ret = 0;
			cmdq_mbox_buf_free(
				vcu_queue->cmdq_client,
				(void *)(unsigned long)
				tmp->kva,
				(dma_addr_t)mem_buff_data->pa);
			atomic_dec(&tmp->ref_cnt);
			list_del(p);
			kfree(tmp);
			break;
		}
	}
	mutex_unlock(&vcu_queue->mmap_lock);

	if (ret != 0)
		pr_info("Can not free memory va %llx pa %llx len %u!\n",
			   mem_buff_data->va, mem_buff_data->pa,
			   mem_buff_data->len);

	return ret;
}

void mtk_vcu_buffer_ref_inc(struct mtk_vcu_queue *queue, void *memory)
{
	unsigned int i;
	mutex_lock(&queue->mmap_lock);
	for (i = 0; i < queue->num_buffers; i++)
		if (queue->bufs[i].mem_priv == memory) {
			atomic_inc(&queue->bufs[i].ref_cnt);
			break;
		}
	mutex_unlock(&queue->mmap_lock);
}

void mtk_vcu_buffer_ref_dec(struct mtk_vcu_queue *vcu_queue,
	void *mem_priv)
{
	struct mtk_vcu_mem *vcu_buffer;
	unsigned int buffer, num_buffers;

	mutex_lock(&vcu_queue->mmap_lock);
	num_buffers = vcu_queue->num_buffers;
	for (buffer = 0; buffer < num_buffers; buffer++) {
		vcu_buffer = &vcu_queue->bufs[buffer];
		if (vcu_buffer->mem_priv == mem_priv) {
			/* Never consume the table's base ownership reference. */
			if (atomic_read(&vcu_buffer->ref_cnt) > 1)
				atomic_dec(&vcu_buffer->ref_cnt);
			else
				pr_info("[VCU][Error] %s fail\n", __func__);
		}
	}
	mutex_unlock(&vcu_queue->mmap_lock);
}

/* Imported DMA-buf cache access requires the VMA/CPU-access phase and
 * actual attachment/route lease. An isolated begin/end call is not a cache
 * ioctl replacement and may unbalance exporter ownership. Keep it closed
 * until that lifecycle is integrated, returning the real refusal. */
static int vcu_io_buffer_cache_sync(struct dma_buf *dbuf, int op)
{
	if (!dbuf || IS_ERR(dbuf) ||
	    (op != DMA_TO_DEVICE && op != DMA_FROM_DEVICE))
		return -EINVAL;
	return -EAGAIN;
}

static int vcu_mem_cache_sync(struct mtk_vcu_queue *queue,
		struct mtk_vcu_mem *buffer, int op)
{
	if (buffer->dbuf)
		return vcu_io_buffer_cache_sync(buffer->dbuf, op);
	if (!buffer->mem_priv)
		return -ESTALE;
	if (op == DMA_TO_DEVICE)
		queue->mem_ops->prepare(buffer->mem_priv);
	else if (op == DMA_FROM_DEVICE)
		queue->mem_ops->finish(buffer->mem_priv);
	else
		return -EINVAL;
	return 0;
}

int vcu_buffer_flush_all(struct device *dev, struct mtk_vcu_queue *queue)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&queue->mmap_lock);
	if (queue->closing) {
		ret = -ESHUTDOWN;
		goto out;
	}
	for (i = 0; i < queue->num_buffers; i++) {
		ret = vcu_mem_cache_sync(queue, &queue->bufs[i], DMA_TO_DEVICE);
		if (ret)
			break;
	}
 out:
	mutex_unlock(&queue->mmap_lock);
	return ret;
}

int vcu_buffer_cache_sync(struct device *dev, struct mtk_vcu_queue *queue,
		dma_addr_t address, size_t size, int op)
{
	unsigned int i;
	int ret = -ENOENT;

	if (!size || (op != DMA_TO_DEVICE && op != DMA_FROM_DEVICE))
		return -EINVAL;
	mutex_lock(&queue->mmap_lock);
	if (queue->closing) {
		ret = -ESHUTDOWN;
		goto out;
	}
	for (i = 0; i < queue->num_buffers; i++) {
		struct mtk_vcu_mem *buffer = &queue->bufs[i];
		/* Subtraction preserves all64 address bits and cannot wrap. */
		if (address < buffer->iova || size > buffer->size ||
		    address - buffer->iova > buffer->size - size)
			continue;
		/* vb2/exporters sync the complete owned allocation. */
		ret = vcu_mem_cache_sync(queue, buffer, op);
		break;
	}
 out:
	mutex_unlock(&queue->mmap_lock);
	return ret;
}
