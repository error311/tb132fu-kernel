// SPDX-License-Identifier: GPL-2.0-only
/* Referenced CPU file handoff; this unit grants no DMA/hardware permission.
 * The retained kernel slot and outer decoder-context mutex serialize its users.
 * Pointer comparison cannot detect userspace close/dup of the SAME file back
 * into the SAME descriptor number: that vendor ownership contract stays open.
 */
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/file.h>
#include <linux/fdtable.h>
#include <linux/list.h>
#include <linux/limits.h>
#include <linux/string.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_vcodec_fd.h>
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vdec_fd.h"

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
struct tb132fu_vdec_fd_lease {
	struct list_head link;
	struct file *file; /* Mapping-owned pin, separate from the FD-owned ref. */
	struct tb132fu_vdec_fd_lease **slot; /* Retained kernel context address. */
	int fd;
	int close_error;
	bool published;
	bool retiring;
	bool close_attempted; /* Detached FD ref consumed even on close failure. */
};

struct tb132fu_vdec_fd_table {
	struct mutex lock;
	struct list_head leases;
	struct tb132fu_venc_native_session *decoder;
	struct tb132fu_venc_native_session *daemon;
	struct files_struct *files;
	unsigned int limit;
	unsigned int releasing;
	int error; /* First ownership/inverse error closes subsequent admission. */
	bool stopping;
	bool destroying;
	unsigned int lookup_readers; /* Includes queries and file puts outside lock. */
	bool encoder;
};

static void fd_poison_locked(struct tb132fu_vdec_fd_table *table, int error)
{
	if (!table->error)
		table->error = error < 0 ? error : -EIO;
}

static struct tb132fu_vdec_fd_lease *fd_find_slot_locked(
	struct tb132fu_vdec_fd_table *table, struct tb132fu_vdec_fd_lease **slot)
{
	struct tb132fu_vdec_fd_lease *lease;

	list_for_each_entry(lease, &table->leases, link)
		if (lease->slot == slot)
			return lease;
	return NULL;
}

static int fd_owners_live_locked(struct tb132fu_vdec_fd_table *table)
{
	int ret;

	ret = table->encoder ? tb132fu_venc_session_owner_control(table->decoder) :
		tb132fu_vdec_session_owner_control(table->decoder);
	if (!ret)
		ret = tb132fu_vcu_session_files_live(table->daemon, table->files);
	return ret > 0 ? -EIO : ret;
}

/* Called with table->lock held; returns with that lock held. The owned list
 * and retiring/releasing state prevent recursive close callbacks from freeing
 * the table or consuming a mapping twice while the mutex is dropped.
 */
static int fd_retire_locked(struct tb132fu_vdec_fd_table *table,
		struct tb132fu_vdec_fd_lease *lease)
{
	struct file *detached;
	int ret = 0;

	if (lease->retiring)
		return -EINPROGRESS;
	if (lease->close_error)
		return lease->close_error;
	if (lease->close_attempted)
		return -EIO; /* Never detach/close the old numeric FD again. */
	if (READ_ONCE(*lease->slot) != (lease->published ? lease : NULL)) {
		fd_poison_locked(table, -ESTALE);
		return -ESTALE;
	}
	/* Retirement intentionally has no live-daemon/current-owner prerequisite. */
	detached = tb132fu_vdec_files_detach(table->files, lease->fd, lease->file);
	if (IS_ERR(detached)) {
		ret = PTR_ERR(detached);
		fd_poison_locked(table, ret);
		if (ret != -EBADF && ret != -ESTALE)
			return ret; /* Unknown inverse: retain list, slot and CPU pin. */
	} else if (!detached) {
		fd_poison_locked(table, -EIO);
		return -EIO;
	} else {
		lease->retiring = true;
		lease->close_attempted = true;
		mutex_unlock(&table->lock);
		ret = filp_close(detached, table->files);
		mutex_lock(&table->lock);
		lease->retiring = false;
		if (ret) {
			/* filp_close consumed the FD ref even if flush failed. Keep
			 * the mapping's own pin quarantined; never close that ref twice.
			 */
			lease->close_error = ret < 0 ? ret : -EIO;
			fd_poison_locked(table, lease->close_error);
			return lease->close_error;
		}
	}
	if (READ_ONCE(*lease->slot) != (lease->published ? lease : NULL)) {
		lease->close_error = -ESTALE;
		fd_poison_locked(table, -ESTALE);
		return -ESTALE;
	}
	list_del(&lease->link);
	if (lease->published)
		WRITE_ONCE(*lease->slot, NULL);
	table->releasing++;
	mutex_unlock(&table->lock);
	/* For EBADF/ESTALE no FD ref was returned: drop ONLY our own pin. */
	fput(lease->file);
	kfree(lease);
	mutex_lock(&table->lock);
	table->releasing--;
	return ret;
}

static struct tb132fu_vdec_fd_table *vcodec_fd_table_create(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon, bool encoder)
{
	struct tb132fu_vdec_fd_table *table;
	int ret;

	if (IS_ERR_OR_NULL(decoder) || IS_ERR_OR_NULL(daemon) || decoder == daemon)
		return ERR_PTR(-EINVAL);
	table = kzalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return ERR_PTR(-ENOMEM);
	mutex_init(&table->lock);
	INIT_LIST_HEAD(&table->leases);
	table->encoder = encoder;
	ret = tb132fu_venc_session_get(decoder);
	if (ret)
		goto free_table;
	table->decoder = decoder;
	ret = tb132fu_venc_session_get(daemon);
	if (ret)
		goto put_decoder;
	table->daemon = daemon;
	ret = encoder ? tb132fu_venc_session_owner_control(decoder) :
		tb132fu_vdec_session_owner_control(decoder);
	if (ret)
		goto put_daemon;
	ret = tb132fu_vcu_session_pin_files(daemon, &table->files, &table->limit);
	if (ret)
		goto put_daemon;
	ret = fd_owners_live_locked(table); /* Not published; no table lock needed. */
	if (!ret)
		return table;
	put_files_struct(table->files);
put_daemon:
	tb132fu_venc_session_put(daemon);
put_decoder:
	tb132fu_venc_session_put(decoder);
free_table:
	kfree(table);
	return ERR_PTR(ret < 0 ? ret : -EIO);
}

struct tb132fu_vdec_fd_table *tb132fu_vdec_fd_table_create(
 struct tb132fu_venc_native_session *decoder,
 struct tb132fu_venc_native_session *daemon)
{ return vcodec_fd_table_create(decoder, daemon, false); }

struct tb132fu_vdec_fd_table *tb132fu_venc_fd_table_create(
 struct tb132fu_venc_native_session *encoder,
 struct tb132fu_venc_native_session *daemon)
{ return vcodec_fd_table_create(encoder, daemon, true); }

void tb132fu_vdec_fd_stop(struct tb132fu_vdec_fd_table *table)
{
	if (IS_ERR_OR_NULL(table))
		return;
	mutex_lock(&table->lock);
	table->stopping = true;
	mutex_unlock(&table->lock);
}

/* Budget limits queried DMA-BUF candidates, not just matching allocations.
 * One no-reference lookahead distinguishes exact-budget EOF from truncation.
 */
#define TB132FU_VDEC_ION_QUERY_BUDGET 512U

static int fd_lookup_admit_locked(struct tb132fu_vdec_fd_table *table)
{
	if (table->stopping || table->destroying)
		return -ESHUTDOWN;
	if (table->error)
		return table->error;
	return fd_owners_live_locked(table);
}

/* Capture only one existing DMA-BUF file under the actual original table's
 * file_lock. No ION, session or file-release callback executes under it.
 * out=NULL is a bounded lookahead without transferring an unreferenced pointer.
 */
static bool fd_lookup_next(struct tb132fu_vdec_fd_table *table,
		unsigned int *cursor, unsigned int *selected_fd, struct file **out)
{
	struct fdtable *fdt;
	struct file *file;
	unsigned int fd, end;
	bool found = false;

	spin_lock(&table->files->file_lock);
	fdt = files_fdtable(table->files);
	end = table->limit < fdt->max_fds ? table->limit : fdt->max_fds;
	for (fd = *cursor; fd < end; fd++) {
		*cursor = fd + 1;
		file = files_lookup_fd_locked(table->files, fd);
		if (!file || !is_dma_buf_file(file))
			continue;
		*selected_fd = fd;
		if (out)
			*out = get_file(file);
		found = true;
		break;
	}
	if (!found)
		*cursor = end;
	spin_unlock(&table->files->file_lock);
	return found;
}

static bool fd_lookup_original_file(struct tb132fu_vdec_fd_table *table,
		unsigned int fd, struct file *expected)
{
	bool same;

	spin_lock(&table->files->file_lock);
	same = fd < table->limit &&
		files_lookup_fd_locked(table->files, fd) == expected;
	spin_unlock(&table->files->file_lock);
	return same;
}

int tb132fu_vdec_fd_lookup_ion(struct tb132fu_vdec_fd_table *table,
		u64 address, size_t length, struct dma_buf **buffer,
		struct tb132fu_vdec_ion_mapping *mapping)
{
	struct tb132fu_vdec_ion_mapping candidate, selected = { };
	struct file *file = NULL, *match = NULL;
	struct dma_buf *dmabuf;
	unsigned int cursor = 0, fd = 0, match_fd = 0, queried = 0;
	int ret, post;

	if (!buffer || *buffer || !mapping)
		return -EINVAL;
	memset(mapping, 0, sizeof(*mapping));
	if (IS_ERR_OR_NULL(table) || !length)
		return -EINVAL;
	mutex_lock(&table->lock);
	ret = fd_lookup_admit_locked(table);
	if (!ret && table->lookup_readers == UINT_MAX)
		ret = -EOVERFLOW;
	if (!ret)
		table->lookup_readers++;
	mutex_unlock(&table->lock);
	if (ret)
		return ret;

	for (;;) {
		if (READ_ONCE(table->stopping)) {
			ret = -ESHUTDOWN;
			break;
		}
		if (queried == TB132FU_VDEC_ION_QUERY_BUDGET) {
			ret = fd_lookup_next(table, &cursor, &fd, NULL) ?
				-E2BIG : (match ? 0 : -ENOENT);
			break;
		}
		if (!fd_lookup_next(table, &cursor, &fd, &file)) {
			ret = match ? 0 : -ENOENT;
			break;
		}
		queried++;
		dmabuf = file->private_data;
		if (!dmabuf || dmabuf->file != file) {
			ret = -EUCLEAN;
			break;
		}
		ret = tb132fu_ion_vdec_cached_mapping(dmabuf, address, length,
						   &candidate);
		if (!ret) {
			if (match && selected.allocation != candidate.allocation) {
				ret = -ENOTUNIQ;
				break;
			}
			if (match && (selected.pages != candidate.pages ||
			    selected.address != candidate.address ||
			    selected.length != candidate.length ||
			    selected.port != candidate.port ||
			    selected.domain != candidate.domain)) {
				ret = -ESTALE;
				break;
			}
			if (!match) {
				match = file;
				match_fd = fd;
				selected = candidate;
				file = NULL; /* Keep this captured original file reference. */
			}
		} else if (ret != -EXDEV && ret != -EACCES && ret != -ENOENT &&
			   ret != -ERANGE) {
			break;
		}
		if (file) {
			fput(file);
			file = NULL;
		}
	}
	if (file)
		fput(file);
	mutex_lock(&table->lock);
	post = fd_lookup_admit_locked(table); /* Includes original files identity. */
	if ((!ret || ret == -ENOENT) && post)
		ret = post;
	if (!ret && !fd_lookup_original_file(table, match_fd, match))
		ret = -ESTALE;
	if (!ret) {
		*buffer = match->private_data;
		*mapping = selected;
		match = NULL; /* get_file is the caller's one DMA-BUF file reference. */
	}
	mutex_unlock(&table->lock);
	if (match)
		fput(match);
	mutex_lock(&table->lock);
	table->lookup_readers--;
	mutex_unlock(&table->lock);
	return ret;
}


int tb132fu_vdec_fd_install(struct tb132fu_vdec_fd_table *table,
	struct dma_buf *buffer, struct tb132fu_vdec_fd_lease **slot)
{
	struct tb132fu_vdec_fd_lease *lease;
	int ret, inverse;

	if (IS_ERR_OR_NULL(table) || IS_ERR_OR_NULL(buffer) || !slot ||
	    IS_ERR_OR_NULL(buffer->file))
		return -EINVAL;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	lease->file = get_file(buffer->file);
	lease->slot = slot;
	lease->fd = -1;
	mutex_lock(&table->lock);
	if (table->stopping || table->destroying) {
		ret = -ESHUTDOWN;
		goto uninstalled;
	}
	if (table->error) {
		ret = table->error;
		goto uninstalled;
	}
	/* Even unpublished failed inverses reserve this context slot address. */
	if (READ_ONCE(*slot) || fd_find_slot_locked(table, slot)) {
		ret = -EBUSY;
		goto uninstalled;
	}
	ret = fd_owners_live_locked(table);
	if (ret)
		goto uninstalled;
	ret = tb132fu_vdec_files_install(table->files, lease->file, table->limit);
	if (ret < 0)
		goto uninstalled;
	lease->fd = ret; /* FD0 is successful. */
	list_add_tail(&lease->link, &table->leases);
	ret = fd_owners_live_locked(table);
	if (ret) {
		fd_poison_locked(table, ret);
		/* Never submitted to firmware. Unknown cleanup errors keep an
		 * unpublished list record keyed by slot ADDRESS; retire(table,slot)
		 * remains valid even though *slot is NULL. Caller retains context.
		 */
		inverse = fd_retire_locked(table, lease);
		mutex_unlock(&table->lock);
		if (inverse)
			pr_err_ratelimited("tb132fu vdec FD install refused=%d inverse=%d\n",
					   ret, inverse);
		return ret;
	}
	lease->published = true;
	WRITE_ONCE(*slot, lease);
	mutex_unlock(&table->lock);
	return 0; /* Slot publication status; fd_number returns the actual FD. */
uninstalled:
	/* No FD or list publication occurred. File release can recurse. */
	table->releasing++;
	mutex_unlock(&table->lock);
	fput(lease->file);
	kfree(lease);
	mutex_lock(&table->lock);
	table->releasing--;
	mutex_unlock(&table->lock);
	return ret;
}

int tb132fu_vdec_fd_number(struct tb132fu_vdec_fd_table *table,
	struct tb132fu_vdec_fd_lease *lease)
{
	struct tb132fu_vdec_fd_lease *owned;
	int ret = -ESTALE;

	if (IS_ERR_OR_NULL(table) || !lease)
		return -EINVAL;
	mutex_lock(&table->lock);
	/* Compare pointers against owned records BEFORE dereferencing lease. */
	list_for_each_entry(owned, &table->leases, link) {
		if (owned != lease)
			continue;
		if (table->stopping || table->destroying)
			ret = -ESHUTDOWN;
		else if (table->error)
			ret = table->error;
		else if (!owned->published || owned->retiring || owned->close_error ||
			 READ_ONCE(*owned->slot) != owned)
			ret = -EAGAIN;
		else {
			ret = fd_owners_live_locked(table);
			if (!ret)
				ret = owned->fd;
		}
		break;
	}
	mutex_unlock(&table->lock);
	return ret;
}

int tb132fu_vdec_fd_retire(struct tb132fu_vdec_fd_table *table,
	struct tb132fu_vdec_fd_lease **slot)
{
	struct tb132fu_vdec_fd_lease *lease;
	int ret;

	if (IS_ERR_OR_NULL(table))
		return -EINVAL;
	if (!slot)
		return 0; /* Empty CPU cleanup only; never hardware-idle proof. */
	mutex_lock(&table->lock);
	lease = fd_find_slot_locked(table, slot);
	if (!lease) {
		/* Idempotent only when no owned record AND the slot is empty. */
		ret = READ_ONCE(*slot) ? -ESTALE : 0;
		if (ret)
			fd_poison_locked(table, ret);
	} else {
		ret = fd_retire_locked(table, lease);
	}
	mutex_unlock(&table->lock);
	return ret;
}

int tb132fu_vdec_fd_table_destroy(struct tb132fu_vdec_fd_table *table)
{
	struct tb132fu_venc_native_session *decoder, *daemon;
	struct files_struct *files;

	if (IS_ERR_OR_NULL(table))
		return -EINVAL;
	mutex_lock(&table->lock);
	table->stopping = true;
	if (!list_empty(&table->leases) || table->releasing || table->lookup_readers) {
		mutex_unlock(&table->lock);
		return -EBUSY;
	}
	if (table->destroying) {
		mutex_unlock(&table->lock);
		return -ESHUTDOWN;
	}
	table->destroying = true;
	decoder = table->decoder;
	daemon = table->daemon;
	files = table->files;
	mutex_unlock(&table->lock);
	/* A final files put can close /dev/vcu and reenter its closing callback. */
	put_files_struct(files);
	tb132fu_venc_session_put(daemon);
	tb132fu_venc_session_put(decoder);
	kfree(table);
	return 0;
}
#endif
