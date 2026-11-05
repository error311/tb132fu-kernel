// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc. */
/* TB132FU legacy K52 message ABI; provider/runtime qualification is separate. */
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/lockdep.h>
#include <linux/mm.h>
#include <linux/string.h>
#include "pseudo_m4u_gz_sec.h"

#define M4U_GZ_SHM_SIZE PAGE_ALIGN(sizeof(struct gz_m4u_msg))

static_assert(M4U_PORT_NR == 257);
static_assert(TZ_M4U_MAX_MEM_CHUNK_NR == 2);
static_assert(CMD_M4UTY_INIT == 0x77880017);
static_assert(sizeof(struct m4u_sec_mem_param) == 56);
static_assert(sizeof(struct m4u_init_param) == 80);
static_assert(offsetof(struct m4u_init_param, chunk_nr) == 72);
static_assert(offsetof(struct m4u_init_param, reinit) == 76);
static_assert(offsetof(struct gz_m4u_msg, init_param) == 24);
static_assert(sizeof(struct gz_m4u_msg) == 288);

static struct m4u_sec_ty_context m4u_ty_ctx = {
	.ctx_lock = __MUTEX_INITIALIZER(m4u_ty_ctx.ctx_lock),
};

static struct m4u_gz_sec_context m4u_gz_ta_ctx = {
	.name = "m4u_ha",
	.imp = &m4u_ty_ctx,
};

/*
 * A failed transport/teardown can leave remote ownership uncertain. Preserve
 * this one context's pages and handles and reject further use until reboot.
 * Never free or reuse pages merely because an unregister/close was attempted.
 */
static int m4u_gz_quarantine_locked(const char *operation, TZ_RESULT status)
{
	lockdep_assert_held(&m4u_ty_ctx.ctx_lock);
	m4u_ty_ctx.init = 0;
	m4u_ty_ctx.failed = true;
	pr_err("TB132FU M4U GZ: %s failed (0x%x); context retained\n",
	       operation, (unsigned int)status);
	return -EIO;
}

static int m4u_gz_release_locked(void)
{
	struct m4u_sec_ty_context *state = &m4u_ty_ctx;
	TZ_RESULT status;

	lockdep_assert_held(&state->ctx_lock);
	state->init = 0;
	if (state->failed)
		return -EIO;
	if (state->m4u_open) {
		status = KREE_CloseSession(state->m4u_sn);
		if (status != TZ_RESULT_SUCCESS)
			return m4u_gz_quarantine_locked("close M4U", status);
		state->m4u_open = false;
		state->m4u_sn = KREE_SESSION_HANDLE_NULL;
	}
	if (state->registered) {
		status = KREE_UnregisterSharedmem(state->mem_sn, state->mem_hd);
		if (status != TZ_RESULT_SUCCESS)
			return m4u_gz_quarantine_locked("unregister", status);
		state->registered = false;
		state->mem_hd = 0;
	}
	if (state->mem_open) {
		status = KREE_CloseSession(state->mem_sn);
		if (status != TZ_RESULT_SUCCESS)
			return m4u_gz_quarantine_locked("close memory", status);
		state->mem_open = false;
		state->mem_sn = KREE_SESSION_HANDLE_NULL;
	}
	if (state->pages) {
		free_pages(state->pages, state->page_order);
		state->pages = 0;
	}
	state->page_order = 0;
	memset(&state->shm_param, 0, sizeof(state->shm_param));
	m4u_gz_ta_ctx.gz_m4u_msg = NULL;
	return 0;
}

int m4u_gz_sec_context_init(void)
{
	struct m4u_sec_ty_context *state = &m4u_ty_ctx;
	TZ_RESULT status;
	int ret = 0;

	mutex_lock(&state->ctx_lock);
	if (state->failed) {
		ret = -EIO;
		goto out;
	}
	if (state->init)
		goto out;
	state->page_order = get_order(M4U_GZ_SHM_SIZE);
	state->pages = __get_free_pages(GFP_KERNEL | __GFP_ZERO, state->page_order);
	if (!state->pages) {
		ret = -ENOMEM;
		goto out;
	}
	memset(&state->shm_param, 0, sizeof(state->shm_param));
	state->shm_param.buffer = (void *)virt_to_phys((void *)state->pages);
	state->shm_param.size = M4U_GZ_SHM_SIZE;
	state->shm_param.region_id = 0;
	state->shm_param.mapAry = NULL;

	status = KREE_CreateSession("com.mediatek.geniezone.srv.mem", &state->mem_sn);
	if (status != TZ_RESULT_SUCCESS) {
		ret = -EIO;
		goto release;
	}
	state->mem_open = true;
	status = KREE_RegisterSharedmem(state->mem_sn, &state->mem_hd, &state->shm_param);
	if (status != TZ_RESULT_SUCCESS) {
		/* Registration is multi-message; a failed attempt is not proof
		 * that firmware never received the physical page addresses. */
		ret = m4u_gz_quarantine_locked("register", status);
		goto out;
	}
	state->registered = true;
	status = KREE_CreateSession("com.mediatek.geniezone.srv.m4u_sec_ha", &state->m4u_sn);
	if (status != TZ_RESULT_SUCCESS) {
		ret = -EIO;
		goto release;
	}
	state->m4u_open = true;
	m4u_gz_ta_ctx.gz_m4u_msg = (struct gz_m4u_msg *)state->pages;
	state->init = 1;
	goto out;

release:
	/* Keep the acquisition error even if cleanup itself succeeds. */
	if (m4u_gz_release_locked())
		pr_err("TB132FU M4U GZ: incomplete initialization cleanup\n");
out:
	mutex_unlock(&state->ctx_lock);
	return ret;
}

int m4u_gz_sec_context_deinit(void)
{
	int ret;

	mutex_lock(&m4u_ty_ctx.ctx_lock);
	ret = m4u_gz_release_locked();
	mutex_unlock(&m4u_ty_ctx.ctx_lock);
	return ret;
}

void m4u_gz_sec_set_context(void)
{
	mutex_lock(&m4u_ty_ctx.ctx_lock);
	m4u_gz_ta_ctx.name = "m4u_ha";
	m4u_gz_ta_ctx.imp = &m4u_ty_ctx;
	mutex_unlock(&m4u_ty_ctx.ctx_lock);
}

struct m4u_gz_sec_context *m4u_gz_sec_ctx_get(void)
{
	mutex_lock(&m4u_ty_ctx.ctx_lock);
	if (!m4u_ty_ctx.init || m4u_ty_ctx.failed || !m4u_gz_ta_ctx.gz_m4u_msg) {
		mutex_unlock(&m4u_ty_ctx.ctx_lock);
		return NULL;
	}
	/* The selected caller constructs one fresh request while holding this
	 * lock; preserve its synchronous reply until the matching put. */
	memset(m4u_gz_ta_ctx.gz_m4u_msg, 0, sizeof(*m4u_gz_ta_ctx.gz_m4u_msg));
	return &m4u_gz_ta_ctx;
}

int m4u_gz_sec_ctx_put(struct m4u_gz_sec_context *ctx)
{
	if (ctx != &m4u_gz_ta_ctx)
		return -EINVAL;
	lockdep_assert_held(&m4u_ty_ctx.ctx_lock);
	mutex_unlock(&m4u_ty_ctx.ctx_lock);
	return 0;
}

int m4u_gz_exec_cmd(struct m4u_gz_sec_context *ctx)
{
	union MTEEC_PARAM param[4] = {};
	uint32_t param_types;
	TZ_RESULT status;

	if (ctx != &m4u_gz_ta_ctx)
		return -EINVAL;
	lockdep_assert_held(&m4u_ty_ctx.ctx_lock);
	if (!m4u_ty_ctx.init || m4u_ty_ctx.failed || !ctx->gz_m4u_msg)
		return -EIO;
	param[0].value.a = m4u_ty_ctx.mem_hd;
	param[1].value.a = M4U_GZ_SHM_SIZE / PAGE_SIZE;
	param[1].value.b = M4U_GZ_SHM_SIZE;
	param_types = TZ_ParamTypes3(TZPT_VALUE_INPUT, TZPT_VALUE_INPUT,
				    TZPT_VALUE_OUTPUT);
	status = KREE_TeeServiceCall(m4u_ty_ctx.m4u_sn, ctx->gz_m4u_msg->cmd,
				   param_types, param);
	if (status != TZ_RESULT_SUCCESS)
		return m4u_gz_quarantine_locked("command", status);
	return 0;
}
