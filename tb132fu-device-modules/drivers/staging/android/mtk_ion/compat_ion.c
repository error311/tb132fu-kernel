// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/mtk_ion/compat_ion.c
 *
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/uaccess.h>

#include "ion.h"
#include "compat_ion.h"
#include "mtk/ion_drv.h"
#include "mtk/ion_drv_priv.h"

/* See drivers/staging/android/uapi/ion.h for the definition of these structs */
struct compat_ion_allocation_data {
	compat_size_t len;
	compat_size_t align;
	compat_uint_t heap_id_mask;
	compat_uint_t flags;
	compat_int_t handle;
};

struct compat_ion_custom_data {
	compat_uint_t cmd;
	compat_ulong_t arg;
};

struct compat_ion_handle_data {
	compat_int_t handle;
};

struct compat_ion_sys_cache_sync_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uptr_t va;
	compat_size_t size;
	compat_uint_t sync_type;
	compat_u64 iova;
};

struct compat_ion_sys_get_phys_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t phy_addr;
	compat_size_t len;
};

struct compat_ion_dma_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uptr_t va;
	compat_size_t size;
	compat_uint_t dma_type;
	compat_uint_t dma_dir;
};

struct compat_ion_sys_client_name {
	char name[ION_MM_DBG_NAME_LEN];
};

struct compat_ion_sys_get_client_param {
	compat_uint_t client;
};

struct compat_ion_sys_data {
	compat_uint_t sys_cmd;
	union {
		struct compat_ion_sys_cache_sync_param cache_sync_param;
		struct compat_ion_sys_get_phys_param  get_phys_param;
		struct compat_ion_sys_get_client_param get_client_param;
		struct compat_ion_sys_client_name client_name_param;
		struct compat_ion_dma_param dma_param;
	};
};

struct compat_ion_mm_config_buf_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t module_id;
	compat_uint_t security;
	compat_uint_t coherent;
	compat_uint_t reserve_iova_start;
	compat_uint_t reserve_iova_end;
};

struct compat_ion_mm_buf_debug_info {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	char dbg_name[ION_MM_DBG_NAME_LEN];
	compat_uint_t value1;
	compat_uint_t value2;
	compat_uint_t value3;
	compat_uint_t value4;
};

struct compat_ion_mm_pool_info {
	compat_size_t len;
	compat_size_t align;
	compat_uint_t heap_id_mask;
	compat_uint_t flags;
	compat_int_t ret;
};

struct compat_ion_mm_sf_buf_info {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	unsigned int info[ION_MM_SF_BUF_INFO_LEN];
};

struct compat_ion_mm_get_iova_param {
	union {
		compat_int_t handle;
		compat_uptr_t kernel_handle;
	};
	compat_uint_t module_id;
	compat_uint_t security;
	compat_uint_t coherent;
	compat_uint_t reserve_iova_start;
	compat_uint_t reserve_iova_end;
	compat_u64 phy_addr;
	compat_size_t len;
};

struct compat_ion_mm_data {
	compat_uint_t mm_cmd;
	union {
		struct compat_ion_mm_config_buf_param config_buffer_param;
		struct compat_ion_mm_buf_debug_info  buf_debug_info_param;
		struct compat_ion_mm_pool_info  pool_info_param;
		struct compat_ion_mm_get_iova_param get_phys_param;
	};
};

#define COMPAT_ION_IOC_ALLOC	_IOWR(ION_IOC_MAGIC, 0, \
				      struct compat_ion_allocation_data)
#define COMPAT_ION_IOC_FREE	_IOWR(ION_IOC_MAGIC, 1, \
				      struct compat_ion_handle_data)
#define COMPAT_ION_IOC_CUSTOM	_IOWR(ION_IOC_MAGIC, 6, \
				      struct compat_ion_custom_data)

static int
compat_get_ion_allocation_data
	(struct compat_ion_allocation_data __user *data32,
	 struct ion_allocation_data *data)
{
	compat_size_t s = 0;
	compat_uint_t u = 0;
	compat_int_t i = 0;
	int err = 0;

	err = get_user(s, &data32->len);
	data->len = s;
	err |= get_user(s, &data32->align);
	data->align = s;
	err |= get_user(u, &data32->heap_id_mask);
	data->heap_id_mask = u;
	err |= get_user(u, &data32->flags);
	data->flags = u;
	err |= get_user(i, &data32->handle);
	data->handle = i;

	return err;
}

static int
compat_put_ion_allocation_data(struct
	compat_ion_allocation_data __user *data32,
	struct ion_allocation_data *data)
{
	compat_size_t s = 0;
	compat_uint_t u = 0;
	compat_int_t i = 0;
	int err = 0;

	s = data->len;
	err |= put_user(s, &data32->len);
	s = data->align;
	err |= put_user(s, &data32->align);
	u = data->heap_id_mask;
	err |= put_user(u, &data32->heap_id_mask);
	u = data->flags;
	err |= put_user(u, &data32->flags);
	i = data->handle;
	err |= put_user(i, &data32->handle);

	return err;
}

static int
compat_get_ion_mm_config_buffer_param(struct
	compat_ion_mm_config_buf_param __user *data32,
	struct ion_mm_config_buffer_param *data)
{
	compat_ulong_t handle = 0;
	compat_uint_t module_id = 0;
	compat_uint_t security = 0;
	compat_uint_t coherent = 0;
	compat_uint_t iova_start = 0;
	compat_uint_t iova_end = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	err |= get_user(module_id, &data32->module_id);
	data->module_id = module_id;
	err |= get_user(security, &data32->security);
	data->security = security;
	err |= get_user(coherent, &data32->coherent);
	data->coherent = coherent;
	err |= get_user(iova_start, &data32->reserve_iova_start);
	data->reserve_iova_start = iova_start;
	err |= get_user(iova_end, &data32->reserve_iova_end);
	data->reserve_iova_end = iova_end;

	return err;
}

static int
compat_get_ion_iova_param(struct
	compat_ion_mm_get_iova_param __user *data32,
	struct ion_mm_get_iova_param *data)
{
	compat_int_t handle = 0;
	compat_uint_t module_id = 0;
	compat_uint_t security = 0;
	compat_uint_t coherent = 0;
	compat_uint_t iova_start = 0;
	compat_uint_t iova_end = 0;
	compat_u64 phy_addr = 0;
	compat_size_t len = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	err |= get_user(module_id, &data32->module_id);
	data->module_id = module_id;
	err |= get_user(security, &data32->security);
	data->security = security;
	err |= get_user(coherent, &data32->coherent);
	data->coherent = coherent;
	err |= get_user(iova_start, &data32->reserve_iova_start);
	data->reserve_iova_start = iova_start;
	err |= get_user(iova_end, &data32->reserve_iova_end);
	data->reserve_iova_end = iova_end;
	err |= get_user(phy_addr, &data32->phy_addr);
	data->phy_addr = phy_addr;
	err |= get_user(len, &data32->len);
	data->len = len;

	return err;
}

static int compat_put_ion_iova_param(struct
	compat_ion_mm_get_iova_param __user *data32,
	struct ion_mm_get_iova_param *data)
{
	compat_int_t handle = 0;
	compat_uint_t module_id = 0;
	compat_uint_t security = 0;
	compat_uint_t coherent = 0;
	compat_uint_t iova_start = 0;
	compat_uint_t iova_end = 0;
	compat_u64 phy_addr = 0;
	compat_size_t len = 0;

	int err = 0;

	handle = data->handle;
	err |= put_user(handle, &data32->handle);
	module_id = data->module_id;
	err |= put_user(module_id, &data32->module_id);
	security = data->security;
	err |= put_user(security, &data32->security);
	coherent = data->coherent;
	err |= put_user(coherent, &data32->coherent);
	iova_start = data->reserve_iova_start;
	err |= put_user(iova_start, &data32->reserve_iova_start);
	iova_end = data->reserve_iova_end;
	err |= put_user(iova_end, &data32->reserve_iova_end);
	phy_addr = data->phy_addr;
	err |= put_user(phy_addr, &data32->phy_addr);
	len = data->len;
	err |= put_user(len, &data32->len);

	return err;
}

static int
compat_get_ion_mm_buf_debug_info_set(struct
	compat_ion_mm_buf_debug_info __user *data32,
	struct ion_mm_buf_debug_info *data)
{
	compat_ulong_t handle = 0;
	char dbg_name = 0;
	compat_uint_t value1 = 0;
	compat_uint_t value2 = 0;
	compat_uint_t value3 = 0;
	compat_uint_t value4 = 0;

	int i, err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	for (i = 0; i < ION_MM_DBG_NAME_LEN; i++) {
		err |= get_user(dbg_name, &data32->dbg_name[i]);
		data->dbg_name[i] = dbg_name;
	}
	err |= get_user(value1, &data32->value1);
	data->value1 = value1;
	err |= get_user(value2, &data32->value2);
	data->value2 = value2;
	err |= get_user(value3, &data32->value3);
	data->value3 = value3;
	err |= get_user(value4, &data32->value4);
	data->value4 = value4;

	return err;
}

static int
compat_get_ion_mm_buf_debug_info(struct
	compat_ion_mm_buf_debug_info __user *data32,
	struct ion_mm_buf_debug_info *data)
{
	compat_ulong_t handle = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;

	return err;
}

static int
compat_get_ion_mm_pool_info(struct
	compat_ion_mm_pool_info __user *data32,
	struct ion_mm_pool_info *data)
{
	compat_size_t s = 0;
	compat_uint_t u = 0;
	compat_int_t i = 0;
	int err = 0;

	err = get_user(s, &data32->len);
	data->len = s;
	err |= get_user(s, &data32->align);
	data->align = s;
	err |= get_user(u, &data32->heap_id_mask);
	data->heap_id_mask = u;
	err |= get_user(u, &data32->flags);
	data->flags = u;
	err |= get_user(i, &data32->ret);
	data->ret = i;

	return err;
}

static int
compat_put_ion_mm_pool_info(struct
	compat_ion_mm_pool_info __user *data32,
	struct ion_mm_pool_info *data)
{
	compat_size_t s = 0;
	compat_uint_t u = 0;
	compat_int_t i = 0;
	int err = 0;

	s = data->len;
	err |= put_user(s, &data32->len);
	s = data->align;
	err |= put_user(s, &data32->align);
	u = data->heap_id_mask;
	err |= put_user(u, &data32->heap_id_mask);
	u = data->flags;
	err |= put_user(u, &data32->flags);
	i = data->ret;
	err |= put_user(i, &data32->ret);

	return err;
}

static int
compat_put_ion_mm_buf_debug_info(struct
	compat_ion_mm_buf_debug_info __user *data32,
	struct ion_mm_buf_debug_info *data)
{
	compat_ulong_t handle = 0;
	char dbg_name = 0;
	compat_uint_t value1 = 0;
	compat_uint_t value2 = 0;
	compat_uint_t value3 = 0;
	compat_uint_t value4 = 0;

	int i, err = 0;

	handle = data->handle;
	err |= put_user(handle, &data32->handle);
	for (i = 0; i < ION_MM_DBG_NAME_LEN; i++) {
		dbg_name = data->dbg_name[i];
		err |= put_user(dbg_name, &data32->dbg_name[i]);
	}
	value1 = data->value1;
	err |= put_user(value1, &data32->value1);
	value2 = data->value2;
	err |= put_user(value2, &data32->value2);
	value3 = data->value3;
	err |= put_user(value3, &data32->value3);
	value4 = data->value4;
	err |= put_user(value4, &data32->value4);

	return err;
}

static int
compat_get_ion_mm_data(struct
	compat_ion_mm_data * data32,
	struct ion_mm_data *data)
{
	compat_uint_t mm_cmd = 0;

	int err = 0;

	err = get_user(mm_cmd, &data32->mm_cmd);
	data->mm_cmd = mm_cmd;

	switch (mm_cmd) {
	case ION_MM_CONFIG_BUFFER:
	case ION_MM_CONFIG_BUFFER_EXT:
	{
		struct compat_ion_mm_config_buf_param *p_config32 = NULL;

		p_config32 = &data32->config_buffer_param;
		err |= compat_get_ion_mm_config_buffer_param(p_config32,
			&data->config_buffer_param);
		break;
	}
	case ION_MM_GET_IOVA:
	case ION_MM_GET_IOVA_EXT:
	{
		err |= compat_get_ion_iova_param(&data32->get_phys_param,
			&data->get_phys_param);
		break;
	}
	case ION_MM_SET_DEBUG_INFO:
	{
		struct compat_ion_mm_buf_debug_info *p_set_info32 = NULL;

		p_set_info32 = &data32->buf_debug_info_param;
		err |= compat_get_ion_mm_buf_debug_info_set(p_set_info32,
			&data->buf_debug_info_param);
		break;
	}
	case ION_MM_GET_DEBUG_INFO:
	{
		struct compat_ion_mm_buf_debug_info *p_get_info32 = NULL;

		p_get_info32 = &data32->buf_debug_info_param;
		err |= compat_get_ion_mm_buf_debug_info(p_get_info32,
			&data->buf_debug_info_param);
		break;
	}
	case ION_MM_ACQ_CACHE_POOL:
	case ION_MM_QRY_CACHE_POOL:
	{
		err |= compat_get_ion_mm_pool_info(&data32->pool_info_param,
						   &data->pool_info_param);
		break;
	}
	}

	return err;
}

static int compat_put_ion_mm_data(struct compat_ion_mm_data *data32,
				  struct ion_mm_data *data)
{
	compat_uint_t mm_cmd = 0;

	int err = 0;

	mm_cmd = data->mm_cmd;
	err |= put_user(mm_cmd, &data32->mm_cmd);

	switch (mm_cmd) {
	case ION_MM_GET_DEBUG_INFO:
	{
		struct compat_ion_mm_buf_debug_info *p_get_info32 = NULL;

		p_get_info32 = &data32->buf_debug_info_param;
		err |= compat_put_ion_mm_buf_debug_info(p_get_info32,
			&data->buf_debug_info_param);
		break;
	}
	case ION_MM_GET_IOVA:
	case ION_MM_GET_IOVA_EXT:
	{
		struct compat_ion_mm_get_iova_param *p_phys32 = NULL;
		struct ion_mm_get_iova_param *p_phys = NULL;

		p_phys32 = &data32->get_phys_param;
		p_phys = &data->get_phys_param;
		err |= compat_put_ion_iova_param(p_phys32, p_phys);
		break;
	}
	case ION_MM_ACQ_CACHE_POOL:
	case ION_MM_QRY_CACHE_POOL:
	{
		err |= compat_put_ion_mm_pool_info(&data32->pool_info_param,
						   &data->pool_info_param);
		break;
	}
	default:
		err = 0;
	}

	return err;
}

static int
compat_get_ion_sys_cache_sync_param(struct
	compat_ion_sys_cache_sync_param __user *data32,
	struct ion_sys_cache_sync_param *data)
{
	compat_int_t handle = 0;
	compat_uptr_t va = 0;
	compat_u64 iova = 0;
	compat_size_t size = 0;
	compat_uint_t sync_type = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	err |= get_user(va, &data32->va);
	data->va = compat_ptr(va);
	err |= get_user(iova, &data32->iova);
	data->iova = iova;
	err |= get_user(size, &data32->size);
	data->size = size;
	err |= get_user(sync_type, &data32->sync_type);
	data->sync_type = sync_type;

	return err;
}

static int
compat_get_ion_sys_dma_op_param(struct
	compat_ion_dma_param __user *data32,
	struct ion_dma_param *data)
{
	compat_int_t handle = 0;
	compat_uptr_t va = 0;
	compat_size_t size = 0;
	compat_uint_t dma_type = 0;
	compat_uint_t dma_dir = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	err |= get_user(va, &data32->va);
	data->va = compat_ptr(va);
	err |= get_user(size, &data32->size);
	data->size = size;
	err |= get_user(dma_type, &data32->dma_type);
	data->dma_type = dma_type;
	err |= get_user(dma_dir, &data32->dma_dir);
	data->dma_dir = dma_dir;

	return err;
}

static int
compat_get_ion_sys_get_phys_param(struct
	compat_ion_sys_get_phys_param __user *data32,
	struct ion_sys_get_phys_param *data)
{
	compat_int_t handle = 0;
	compat_uint_t phy_addr = 0;
	compat_size_t len = 0;

	int err = 0;

	err = get_user(handle, &data32->handle);
	data->handle = handle;
	err |= get_user(phy_addr, &data32->phy_addr);
	data->phy_addr = phy_addr;
	err |= get_user(len, &data32->len);
	data->len = len;

	return err;
}

static int
compat_put_ion_sys_get_phys_param(struct
	compat_ion_sys_get_phys_param __user *data32,
	struct ion_sys_get_phys_param *data)
{
	compat_int_t handle = 0;
	compat_uint_t phy_addr = 0;
	compat_size_t len = 0;

	int err = 0;

	handle = data->handle;
	err |= put_user(handle, &data32->handle);
	phy_addr = data->phy_addr;
	err |= put_user(phy_addr, &data32->phy_addr);
	len = data->len;
	err |= put_user(len, &data32->len);

	return err;
}

static int compat_get_ion_sys_client_name(struct
	compat_ion_sys_client_name __user *data32,
	struct ion_sys_client_name *data)
{
	char name = 0;

	int i, err = 0;

	for (i = 0; i < ION_MM_DBG_NAME_LEN; i++) {
		err |= get_user(name, &data32->name[i]);
		data->name[i] = name;
	}

	return err;
}

static int
compat_get_ion_sys_data(struct
	compat_ion_sys_data __user *data32,
	struct ion_sys_data *data)
{
	compat_uint_t sys_cmd = 0;

	int err = 0;

	err = get_user(sys_cmd, &data32->sys_cmd);
	data->sys_cmd = sys_cmd;
	if (err)
		return err;
	switch (sys_cmd) {
	case ION_SYS_CACHE_SYNC:
	{
		struct compat_ion_sys_cache_sync_param *p_sync32 = NULL;
		struct ion_sys_cache_sync_param *p_sync = NULL;

		p_sync32 = &data32->cache_sync_param;
		p_sync = &data->cache_sync_param;
		err |= compat_get_ion_sys_cache_sync_param(p_sync32, p_sync);
		break;
	}
	case ION_SYS_GET_PHYS:
	{
		struct compat_ion_sys_get_phys_param *get_phys32 = NULL;
		struct ion_sys_get_phys_param *get_phys = NULL;

		get_phys32 = &data32->get_phys_param;
		get_phys = &data->get_phys_param;
		err |= compat_get_ion_sys_get_phys_param(get_phys32, get_phys);
		break;
	}
	case ION_SYS_SET_CLIENT_NAME:
	{
		struct compat_ion_sys_client_name *clt_name32 = NULL;
		struct ion_sys_client_name *clt_name = NULL;

		clt_name32 = &data32->client_name_param;
		clt_name = &data->client_name_param;
		err |= compat_get_ion_sys_client_name(clt_name32, clt_name);
		break;
	}
	case ION_SYS_DMA_OP:
	{
		err |= compat_get_ion_sys_dma_op_param(&data32->dma_param,
			&data->dma_param);
		break;
	}
	}

	return err;
}

static int
compat_put_ion_sys_data(struct
	compat_ion_sys_data __user *data32,
	struct ion_sys_data *data)
{
	compat_uint_t sys_cmd = 0;

	int err = 0;

	sys_cmd = data->sys_cmd;
	err |= put_user(sys_cmd, &data32->sys_cmd);
	if (err)
		return err;
	switch (sys_cmd) {
	case ION_SYS_GET_PHYS:
	{
		struct compat_ion_sys_get_phys_param *get_phys32 = NULL;
		struct ion_sys_get_phys_param *get_phys = NULL;

		get_phys32 = &data32->get_phys_param;
		get_phys = &data->get_phys_param;
		err |= compat_put_ion_sys_get_phys_param(get_phys32, get_phys);
		break;
	}
	default:
		err = 0;
	}

	return err;
}

/* Kernel-resident translation is not kernel-caller authority. The backend
 * must resolve user handle IDs and validate user cache addresses as before.
 */
static long compat_ion_custom_request(struct ion_client *client,
		struct compat_ion_custom_data __user *data32)
{
	union {
		struct ion_sys_data sys;
		struct ion_mm_data mm;
	} data = { };
	compat_uint_t cmd = 0;
	compat_ulong_t arg = 0;
	void __user *param32;
	unsigned long param = 0;
	int err;
	long ret;

	err = get_user(cmd, &data32->cmd);
	if (cmd == ION_CMD_SYSTEM || cmd == ION_CMD_MULTIMEDIA) {
		err |= get_user(arg, &data32->arg);
		if (err)
			return -EFAULT;
		param32 = compat_ptr(arg);
		if (cmd == ION_CMD_SYSTEM) {
			err |= compat_get_ion_sys_data(param32, &data.sys);
			param = (unsigned long)&data.sys;
		} else {
			err |= compat_get_ion_mm_data(param32, &data.mm);
			param = (unsigned long)&data.mm;
		}
	}
	if (err)
		return err;

	ret = ion_compat_custom_ioctl(client, cmd, param);
	err = put_user(cmd, &data32->cmd);
	/* K52 rereads this pointer for copyout. Keep that user-copy ordering. */
	if (cmd == ION_CMD_SYSTEM || cmd == ION_CMD_MULTIMEDIA) {
		err |= get_user(arg, &data32->arg);
		param32 = compat_ptr(arg);
		if (cmd == ION_CMD_SYSTEM)
			err |= compat_put_ion_sys_data(param32, &data.sys);
		else
			err |= compat_put_ion_mm_data(param32, &data.mm);
	} else {
		/* The qualified unknown-custom path ignored this copyout error. */
		err = 0;
	}
	return ret ? ret : err;
}

long compat_ion_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	long ret;

	if (!filp->f_op || !filp->f_op->unlocked_ioctl) {
		IONMSG("%s has no f_op or no unlocked_ioctl\n", __func__);
		return -ENOTTY;
	}

	switch (cmd) {
	case COMPAT_ION_IOC_ALLOC:
	{
		struct compat_ion_allocation_data __user *data32 = compat_ptr(arg);
		struct ion_allocation_data data = { };
		struct ion_handle *cleanup_handle = NULL;
		int err;

		err = compat_get_ion_allocation_data(data32, &data);
		if (err)
			return err;
		ret = ion_alloc_user_request(filp->private_data, &data,
					     &cleanup_handle);
		/* Preserve K52 compat ownership: native temporary copyout completed
		 * before the final 32-bit copyout. On final copyout fault, the user
		 * reference remains until FREE/client close. A separate reviewed
		 * hardening patch is required to change that legacy behavior.
		 */
		if (cleanup_handle)
			ion_handle_put(cleanup_handle);
		err = compat_put_ion_allocation_data(data32, &data);
		return ret ? ret : err;
	}
	case COMPAT_ION_IOC_FREE:
		/* Both ABIs encode one signed 32-bit handle with identical ioctl. */
		return ion_ioctl(filp, ION_IOC_FREE,
				 (unsigned long)compat_ptr(arg));
	case COMPAT_ION_IOC_CUSTOM:
		return compat_ion_custom_request(filp->private_data, compat_ptr(arg));
	case ION_IOC_SHARE:
	case ION_IOC_MAP:
	case ION_IOC_IMPORT:
	case ION_IOC_SYNC:
	case ION_IOC_HEAP_QUERY:
		return filp->f_op->unlocked_ioctl(filp, cmd,
						(unsigned long)compat_ptr(arg));
	default: {
		IONMSG("%s: No such command!! 0x%x\n", __func__, cmd);
		return -ENOIOCTLCMD;
	}
	}
}
