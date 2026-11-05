/* SPDX-License-Identifier: GPL-2.0 */
/* Same firmware query/wire ABI, with full-span checks and explicit ownership. */
static struct tee_shm_pool *soter_config_shm_memremap(void **mapped)
{
	struct tee_shm_pool_mem_info priv, dmabuf;
	struct tee_shm_pool *pool;
	phys_addr_t paddr;
	size_t size;
	void *va;
	int ret = -EINVAL;

#ifdef TEEI_DTS_RESERVED_MEM
	if (!reserved_mem)
		return ERR_PTR(-EINVAL);
	paddr = reserved_mem->base;
	size = reserved_mem->size;
#else
	if (reserved_mem)
		return ERR_PTR(-EBUSY);
	size = teei_get_reserved_mem_size();
	paddr = teei_get_reserved_mem_paddr();
	if (!paddr || !teei_k52_span32(paddr, size))
		return ERR_PTR(-ERANGE);
	reserved_mem = kzalloc(sizeof(*reserved_mem), GFP_KERNEL);
	if (!reserved_mem)
		return ERR_PTR(-ENOMEM);
	reserved_mem->base = paddr;
	reserved_mem->size = size;
#endif
	if (!teei_k52_span32(paddr, size) || (paddr & (PAGE_SIZE - 1)) ||
	    (size & (PAGE_SIZE - 1)) || size < 2 * SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE)
		goto free_reservation;
	va = ioremap_cache(paddr, size);
	if (!va) {
		ret = -ENOMEM;
		goto free_reservation;
	}
	priv.vaddr = (unsigned long)va;
	priv.paddr = paddr;
	priv.size = SOTER_SHM_NUM_PRIV_PAGES * PAGE_SIZE;
	dmabuf.vaddr = priv.vaddr + priv.size;
	dmabuf.paddr = paddr + priv.size;
	dmabuf.size = size - priv.size;
	pool = isee_shm_pool_alloc_res_mem(&priv, &dmabuf);
	if (IS_ERR(pool)) {
		ret = PTR_ERR(pool);
		iounmap(va);
		goto free_reservation;
	}
	*mapped = va;
	return pool;
free_reservation:
#ifndef TEEI_DTS_RESERVED_MEM
	kfree(reserved_mem);
	reserved_mem = NULL;
#endif
	return ERR_PTR(ret);
}

static void soter_remove(struct soter_priv *soter)
{
	if (!IS_ERR_OR_NULL(soter->teedev))
		isee_device_unregister(soter->teedev);
	if (!IS_ERR_OR_NULL(soter->pool))
		isee_shm_pool_free(soter->pool);
	if (soter->memremaped_shm)
		iounmap(soter->memremaped_shm);
	mutex_destroy(&soter->call_queue.mutex);
#ifndef TEEI_DTS_RESERVED_MEM
	kfree(reserved_mem);
	reserved_mem = NULL;
#endif
	kfree(soter);
}

int soter_driver_init(void)
{
	struct tee_shm_pool *pool;
	struct tee_device *teedev;
	void *mapped = NULL;
	int ret;

	if (soter_priv)
		return -EBUSY;
	soter_priv = kzalloc(sizeof(*soter_priv), GFP_KERNEL);
	if (!soter_priv)
		return -ENOMEM;
	mutex_init(&soter_priv->call_queue.mutex);
	INIT_LIST_HEAD(&soter_priv->call_queue.waiters);
	pool = soter_config_shm_memremap(&mapped);
	if (IS_ERR(pool)) {
		ret = PTR_ERR(pool);
		goto fail;
	}
	soter_priv->pool = pool;
	soter_priv->memremaped_shm = mapped;
	teedev = isee_device_alloc(&soter_desc, NULL, pool, soter_priv);
	if (IS_ERR(teedev)) {
		ret = PTR_ERR(teedev);
		goto fail;
	}
	soter_priv->teedev = teedev;
	ret = isee_device_register(teedev);
	if (ret)
		goto fail;
	return 0;
fail:
	soter_remove(soter_priv);
	soter_priv = NULL;
	return ret;
}
EXPORT_SYMBOL_GPL(soter_driver_init);

void soter_driver_exit(void)
{
	if (soter_priv)
		soter_remove(soter_priv);
	soter_priv = NULL;
}
EXPORT_SYMBOL_GPL(soter_driver_exit);
