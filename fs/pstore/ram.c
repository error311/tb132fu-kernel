// SPDX-License-Identifier: GPL-2.0-only
/*
 * RAM Oops/Panic logger
 *
 * Copyright (C) 2010 Marco Stornelli <marco.stornelli@gmail.com>
 * Copyright (C) 2011 Kees Cook <keescook@chromium.org>
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/tb132fu_pm_record.h>
#include <linux/random.h>
#include <linux/capability.h>
#include <linux/crc32.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/version.h>
#include <linux/pstore.h>
#include <linux/soc/mediatek/tb132fu-aee.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/compiler.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/mm.h>
#include <linux/workqueue.h>
#include <linux/timekeeping.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

#include "internal.h"
#include "ram_internal.h"

#define RAMOOPS_KERNMSG_HDR "===="
#define MIN_MEM_SIZE 4096UL

static ulong record_size = MIN_MEM_SIZE;
module_param(record_size, ulong, 0400);
MODULE_PARM_DESC(record_size,
		"size of each dump done on oops/panic");

static ulong ramoops_console_size = MIN_MEM_SIZE;
module_param_named(console_size, ramoops_console_size, ulong, 0400);
MODULE_PARM_DESC(console_size, "size of kernel console log");

static ulong ramoops_ftrace_size = MIN_MEM_SIZE;
module_param_named(ftrace_size, ramoops_ftrace_size, ulong, 0400);
MODULE_PARM_DESC(ftrace_size, "size of ftrace log");

static ulong ramoops_pmsg_size = MIN_MEM_SIZE;
module_param_named(pmsg_size, ramoops_pmsg_size, ulong, 0400);
MODULE_PARM_DESC(pmsg_size, "size of user space message log");

static unsigned long long mem_address;
module_param_hw(mem_address, ullong, other, 0400);
MODULE_PARM_DESC(mem_address,
		"start of reserved RAM used to store oops/panic logs");

static char *mem_name;
module_param_named(mem_name, mem_name, charp, 0400);
MODULE_PARM_DESC(mem_name, "name of kernel param that holds addr");

static ulong mem_size;
module_param(mem_size, ulong, 0400);
MODULE_PARM_DESC(mem_size,
		"size of reserved RAM used to store oops/panic logs");

static unsigned int mem_type;
module_param(mem_type, uint, 0400);
MODULE_PARM_DESC(mem_type,
		"memory type: 0=write-combined (default), 1=unbuffered, 2=cached");

static int ramoops_max_reason = -1;
module_param_named(max_reason, ramoops_max_reason, int, 0400);
MODULE_PARM_DESC(max_reason,
		 "maximum reason for kmsg dump (default 2: Oops and Panic) ");

static int ramoops_ecc;
module_param_named(ecc, ramoops_ecc, int, 0400);
MODULE_PARM_DESC(ramoops_ecc,
		"if non-zero, the option enables ECC support and specifies "
		"ECC buffer size in bytes (1 is a special value, means 16 "
		"bytes ECC)");

static int ramoops_dump_oops = -1;
module_param_named(dump_oops, ramoops_dump_oops, int, 0400);
MODULE_PARM_DESC(dump_oops,
		 "(deprecated: use max_reason instead) set to 1 to dump oopses & panics, 0 to only dump panics");

struct ramoops_context {
	struct persistent_ram_zone **dprzs;	/* Oops dump zones */
	struct persistent_ram_zone *cprz;	/* Console zone */
	struct persistent_ram_zone **fprzs;	/* Ftrace zones */
	struct persistent_ram_zone *mprz;	/* PMSG zone */
	phys_addr_t phys_addr;
	unsigned long size;
	unsigned int memtype;
	size_t record_size;
	size_t console_size;
	size_t ftrace_size;
	size_t pmsg_size;
	u32 flags;
	struct persistent_ram_ecc_info ecc_info;
	unsigned int max_dump_cnt;
	unsigned int dump_write_cnt;
	/* _read_cnt need clear on ramoops_pstore_open */
	unsigned int dump_read_cnt;
	unsigned int console_read_cnt;
	unsigned int max_ftrace_cnt;
	unsigned int ftrace_read_cnt;
	unsigned int pmsg_read_cnt;
	bool tb132fu_diag_exclusive;
	struct pstore_info pstore;
};

static struct platform_device *dummy;

static int ramoops_pstore_open(struct pstore_info *psi)
{
	struct ramoops_context *cxt = psi->data;

	cxt->dump_read_cnt = 0;
	cxt->console_read_cnt = 0;
	cxt->ftrace_read_cnt = 0;
	cxt->pmsg_read_cnt = 0;
	return 0;
}

static struct persistent_ram_zone *
ramoops_get_next_prz(struct persistent_ram_zone *przs[], int id,
		     struct pstore_record *record)
{
	struct persistent_ram_zone *prz;

	/* Give up if we never existed or have hit the end. */
	if (!przs)
		return NULL;

	prz = przs[id];
	if (!prz)
		return NULL;

	/* Update old/shadowed buffer. */
	if (prz->type == PSTORE_TYPE_DMESG)
		persistent_ram_save_old(prz);

	if (!persistent_ram_old_size(prz))
		return NULL;

	record->type = prz->type;
	record->id = id;

	return prz;
}

static int ramoops_read_kmsg_hdr(char *buffer, struct timespec64 *time,
				  bool *compressed)
{
	char data_type;
	int header_length = 0;

	if (sscanf(buffer, RAMOOPS_KERNMSG_HDR "%lld.%lu-%c\n%n",
		   (time64_t *)&time->tv_sec, &time->tv_nsec, &data_type,
		   &header_length) == 3) {
		time->tv_nsec *= 1000;
		if (data_type == 'C')
			*compressed = true;
		else
			*compressed = false;
	} else if (sscanf(buffer, RAMOOPS_KERNMSG_HDR "%lld.%lu\n%n",
			  (time64_t *)&time->tv_sec, &time->tv_nsec,
			  &header_length) == 2) {
		time->tv_nsec *= 1000;
		*compressed = false;
	} else {
		time->tv_sec = 0;
		time->tv_nsec = 0;
		*compressed = false;
	}
	return header_length;
}

static bool prz_ok(struct persistent_ram_zone *prz)
{
	return !!prz && !!(persistent_ram_old_size(prz) +
			   persistent_ram_ecc_string(prz, NULL, 0));
}

static ssize_t ramoops_pstore_read(struct pstore_record *record)
{
	ssize_t size = 0;
	struct ramoops_context *cxt = record->psi->data;
	struct persistent_ram_zone *prz = NULL;
	int header_length = 0;
	bool free_prz = false;
	const char *previous_aee = NULL;
	size_t previous_aee_size = 0;

	/*
	 * Ramoops headers provide time stamps for PSTORE_TYPE_DMESG, but
	 * PSTORE_TYPE_CONSOLE and PSTORE_TYPE_FTRACE don't currently have
	 * valid time stamps, so it is initialized to zero.
	 */
	record->time.tv_sec = 0;
	record->time.tv_nsec = 0;
	record->compressed = false;

	/* Find the next valid persistent_ram_zone for DMESG */
	while (cxt->dump_read_cnt < cxt->max_dump_cnt && !prz) {
		prz = ramoops_get_next_prz(cxt->dprzs, cxt->dump_read_cnt++,
					   record);
		if (!prz_ok(prz))
			continue;
		header_length = ramoops_read_kmsg_hdr(persistent_ram_old(prz),
						      &record->time,
						      &record->compressed);
		/* Clear and skip this DMESG record if it has no valid header */
		if (!header_length) {
			persistent_ram_free_old(prz);
			persistent_ram_zap(prz);
			prz = NULL;
		}
	}

	if (!prz_ok(prz) && !cxt->console_read_cnt++) {
		prz = ramoops_get_next_prz(&cxt->cprz, 0 /* single */, record);
		if (cxt->phys_addr == 0x48090000 && cxt->size == 0xe0000)
			previous_aee = tb132fu_aee_previous_report(&previous_aee_size);
		/* Append cached evidence to the standard Android bugreport path.
		 * This changes only the allocated read result, never retained RAM,
		 * ECC, or crash policy. A missing console does not hide the report.
		 */
		if (!prz_ok(prz) && previous_aee_size) {
			record->type = PSTORE_TYPE_CONSOLE;
			record->id = 0;
			goto allocate_record;
		}
	}

	if (!prz_ok(prz) && !cxt->pmsg_read_cnt++ &&
	    !cxt->tb132fu_diag_exclusive)
		prz = ramoops_get_next_prz(&cxt->mprz, 0 /* single */, record);

	/* ftrace is last since it may want to dynamically allocate memory. */
	if (!prz_ok(prz)) {
		if (!(cxt->flags & RAMOOPS_FLAG_FTRACE_PER_CPU) &&
		    !cxt->ftrace_read_cnt++) {
			prz = ramoops_get_next_prz(cxt->fprzs, 0 /* single */,
						   record);
		} else {
			/*
			 * Build a new dummy record which combines all the
			 * per-cpu records including metadata and ecc info.
			 */
			struct persistent_ram_zone *tmp_prz, *prz_next;

			tmp_prz = kzalloc(sizeof(struct persistent_ram_zone),
					  GFP_KERNEL);
			if (!tmp_prz)
				return -ENOMEM;
			prz = tmp_prz;
			free_prz = true;

			while (cxt->ftrace_read_cnt < cxt->max_ftrace_cnt) {
				prz_next = ramoops_get_next_prz(cxt->fprzs,
						cxt->ftrace_read_cnt++, record);

				if (!prz_ok(prz_next))
					continue;

				tmp_prz->ecc_info = prz_next->ecc_info;
				tmp_prz->corrected_bytes +=
						prz_next->corrected_bytes;
				tmp_prz->bad_blocks += prz_next->bad_blocks;

				size = pstore_ftrace_combine_log(
						&tmp_prz->old_log,
						&tmp_prz->old_log_size,
						prz_next->old_log,
						prz_next->old_log_size);
				if (size)
					goto out;
			}
			record->id = 0;
		}
	}

	if (!prz_ok(prz)) {
		size = 0;
		goto out;
	}

	size = persistent_ram_old_size(prz) - header_length;

allocate_record:
	/* ECC correction notice */
	record->ecc_notice_size = prz_ok(prz) ? persistent_ram_ecc_string(prz, NULL, 0) : 0;

	record->buf = kvzalloc(size + previous_aee_size + record->ecc_notice_size + 1, GFP_KERNEL);
	if (record->buf == NULL) {
		size = -ENOMEM;
		goto out;
	}

	if (size)
		memcpy(record->buf, (char *)persistent_ram_old(prz) + header_length, size);
	if (previous_aee_size) {
		memcpy(record->buf + size, previous_aee, previous_aee_size);
		size += previous_aee_size;
	}

	if (record->ecc_notice_size)
		persistent_ram_ecc_string(prz, record->buf + size, record->ecc_notice_size + 1);

out:
	if (free_prz) {
		kvfree(prz->old_log);
		kfree(prz);
	}

	return size;
}

static size_t ramoops_write_kmsg_hdr(struct persistent_ram_zone *prz,
				     struct pstore_record *record)
{
	char hdr[36]; /* "===="(4), %lld(20), "."(1), %06lu(6), "-%c\n"(3) */
	size_t len;

	len = scnprintf(hdr, sizeof(hdr),
		RAMOOPS_KERNMSG_HDR "%lld.%06lu-%c\n",
		(time64_t)record->time.tv_sec,
		record->time.tv_nsec / 1000,
		record->compressed ? 'C' : 'D');
	persistent_ram_write(prz, hdr, len);

	return len;
}

/* Lifetime is serialized separately from pstore's blocking dump path. The
 * terminal path only trylocks. Detach before any zone free; no new mapping,
 * reserved-memory region, permissions, or persistence consumer is introduced.
 */
static DEFINE_RAW_SPINLOCK(tb132fu_camera_record_lock);
static struct persistent_ram_zone *tb132fu_camera_record_zone;
static char tb132fu_camera_record_attempt[33];
static bool tb132fu_camera_attempt_ready;
/* 0 empty, 1 writer owns the immutable slot, 2 completely published. No
 * progress record or secondary generic reset record can replace this fault.
 * The slot does not borrow persistent-zone memory or depend on its lock.
 */
static atomic_t tb132fu_camera_first_state = ATOMIC_INIT(0);
static struct tb132fu_camera_reset_record tb132fu_camera_first_fault;
static atomic_t tb132fu_camera_first_attempts = ATOMIC_INIT(0);
static atomic_t tb132fu_camera_first_appended = ATOMIC_INIT(0);
static struct proc_dir_entry *tb132fu_camera_first_proc;

static bool tb132fu_camera_record_fatal(const struct tb132fu_camera_reset_record *r)
{
	return r->error || (r->reason >= TB132FU_CAMREC_SMC_CLAIM &&
			   r->reason <= TB132FU_CAMREC_SMC_TERMINAL);
}

static int tb132fu_camera_first_show(struct seq_file *m, void *unused)
{
	const struct tb132fu_camera_reset_record *r = &tb132fu_camera_first_fault;
	bool present = atomic_read_acquire(&tb132fu_camera_first_state) == 2;

	seq_printf(m, "version=3 present=%u zone_online=%u attempt=%s ",
		present, READ_ONCE(tb132fu_camera_record_zone) != NULL,
		smp_load_acquire(&tb132fu_camera_attempt_ready) ?
			tb132fu_camera_record_attempt : "unbound");
	if (!present) {
		seq_puts(m, "append_attempts=0 append_success=0 durability_proven=0\n");
		return 0;
	}
	seq_printf(m, "reason=%u error=%d first_error_reason=%u first_error_ns=%llu "
		"generation=%llu now=%llu deadline=%llu cpu=%llu thermal=%llu "
		"completed=%llu progress=%llu provider=%llu health=%d max_mC=%d "
		"phase=%u tickets=%u owner=%u flags=%u append_attempts=%d "
		"append_success=%d detail=%u site=%u kind=%u total=%u "
  "h0=%u h1=%u h2=%u h3=%u h4=%u ticket_generation=%llu "
  "ticket_owner=%u durability_proven=0\n",
		r->reason, r->error, r->first_error_reason, r->first_error_ns,
		r->generation, r->now_ns, r->deadline_ns, r->cpu_ns,
		r->thermal_ns, r->completed_ns, r->progress_ns, r->provider_state,
		r->health_error, r->max_mC, r->phase, r->tickets, r->owner, r->flags,
		atomic_read(&tb132fu_camera_first_attempts),
		atomic_read(&tb132fu_camera_first_appended),
  r->detail.present, r->detail.site, r->detail.kind, r->detail.total,
  r->detail.holds[0], r->detail.holds[1], r->detail.holds[2],
  r->detail.holds[3], r->detail.holds[4], r->detail.ticket_generation,
  r->detail.ticket_owner);
	return 0;
}

static void tb132fu_camera_record_online(struct ramoops_context *cxt)
{
	static const char key[] = "tb132fu_diag.attempt=";
	const char *p = saved_command_line, *selected = NULL;
	unsigned long flags;
	unsigned int found = 0, i;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return;
	if (!tb132fu_camera_first_proc)
		tb132fu_camera_first_proc = proc_create_single(
			"tb132fu_camera_first_fault", 0400, NULL,
			tb132fu_camera_first_show);
	if (cxt->phys_addr != 0x48090000 || cxt->size != 0xe0000 ||
	    cxt->console_size != 0x40000 || !cxt->cprz ||
	    cxt->cprz->ecc_info.ecc_size ||
	    (cxt->cprz->flags & PRZ_FLAG_NO_LOCK))
		return;
	while ((p = strstr(p, key))) {
		if (p == saved_command_line || p[-1] == ' ') {
			selected = p + sizeof(key) - 1;
			found++;
		}
		p += sizeof(key) - 1;
	}
	if (found != 1 || !selected || strnlen(selected, 33) < 32 ||
	    (selected[32] && selected[32] != ' '))
		return;
	for (i = 0; i < 32; i++)
		if (!((selected[i] >= '0' && selected[i] <= '9') ||
		      (selected[i] >= 'a' && selected[i] <= 'f')))
			return;
	raw_spin_lock_irqsave(&tb132fu_camera_record_lock, flags);
	if (!tb132fu_camera_record_zone) {
		memcpy(tb132fu_camera_record_attempt, selected, 32);
		tb132fu_camera_record_attempt[32] = '\0';
		smp_store_release(&tb132fu_camera_attempt_ready, true);
		tb132fu_camera_record_zone = cxt->cprz;
	}
	raw_spin_unlock_irqrestore(&tb132fu_camera_record_lock, flags);
}

static void tb132fu_camera_record_offline(struct ramoops_context *cxt)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&tb132fu_camera_record_lock, flags);
	if (tb132fu_camera_record_zone == cxt->cprz)
		tb132fu_camera_record_zone = NULL;
	raw_spin_unlock_irqrestore(&tb132fu_camera_record_lock, flags);
	proc_remove(tb132fu_camera_first_proc);
	tb132fu_camera_first_proc = NULL;
}

bool tb132fu_camera_reset_record_try(
	const struct tb132fu_camera_reset_record *r)
{
	char line[1024];
	unsigned long flags;
	unsigned int length;
	u32 crc;
	bool written = false;
	bool first = false;
	u32 trigger;

	if (!r || !r->generation || !r->now_ns)
		return false;
	trigger = r->reason;
	if (tb132fu_camera_record_fatal(r)) {
		if (atomic_cmpxchg(&tb132fu_camera_first_state, 0, 1) == 0) {
			tb132fu_camera_first_fault = *r;
			atomic_set_release(&tb132fu_camera_first_state, 2);
		}
		if (atomic_read_acquire(&tb132fu_camera_first_state) != 2)
			return false; /* Never wait for an interrupted primary writer. */
		r = &tb132fu_camera_first_fault;
		first = true;
		atomic_inc(&tb132fu_camera_first_attempts);
	}
	length = scnprintf(line, sizeof(line),
		"\nTB132FU_CAMRESET_V3 attempt=%s reason=%u generation=%llu "
		"now=%llu deadline=%llu cpu=%llu thermal=%llu completed=%llu "
		"progress=%llu provider=%llu error=%d health=%d max_mC=%d "
		"phase=%u tickets=%u owner=%u first_error_reason=%u "
		"first_error_ns=%llu flags=%u trigger=%u primary=%u "
  "detail=%u site=%u kind=%u total=%u h0=%u h1=%u h2=%u h3=%u h4=%u "
  "ticket_generation=%llu ticket_owner=%u",
		smp_load_acquire(&tb132fu_camera_attempt_ready) ?
			tb132fu_camera_record_attempt : "unbound", r->reason, r->generation,
		r->now_ns, r->deadline_ns, r->cpu_ns, r->thermal_ns,
		r->completed_ns, r->progress_ns, r->provider_state,
		r->error, r->health_error, r->max_mC, r->phase,
		r->tickets, r->owner, r->first_error_reason, r->first_error_ns,
		r->flags, trigger, first,
  r->detail.present, r->detail.site, r->detail.kind, r->detail.total,
  r->detail.holds[0], r->detail.holds[1], r->detail.holds[2],
  r->detail.holds[3], r->detail.holds[4], r->detail.ticket_generation,
  r->detail.ticket_owner);
	if (length > sizeof(line) - 32)
		return false;
	crc = crc32_le(~0U, line, length) ^ ~0U;
	length += scnprintf(line + length, sizeof(line) - length,
		" crc=%08x END\n", crc);
	if (raw_spin_trylock_irqsave(&tb132fu_camera_record_lock, flags)) {
		if (tb132fu_camera_record_zone)
			written = persistent_ram_try_write(tb132fu_camera_record_zone,
						  line, length);
		raw_spin_unlock_irqrestore(&tb132fu_camera_record_lock, flags);
	}
	if (first && written)
		atomic_set(&tb132fu_camera_first_appended, 1);
	/* Ring insertion only: never wait for a console, host or userspace ACK.
	 * CRC-valid bytes after reboot, not this return value, prove persistence.
	 */
	printk_deferred(KERN_EMERG "%s append_success=%u durability_proven=0\n",
			line, written);
	return written;
}

static int notrace ramoops_pstore_write(struct pstore_record *record)
{
	struct ramoops_context *cxt = record->psi->data;
	struct persistent_ram_zone *prz;
	size_t size, hlen;

	if (record->type == PSTORE_TYPE_CONSOLE) {
		if (!cxt->cprz)
			return -ENOMEM;
		persistent_ram_write(cxt->cprz, record->buf, record->size);
		return 0;
	} else if (record->type == PSTORE_TYPE_FTRACE) {
		int zonenum;

		if (!cxt->fprzs)
			return -ENOMEM;
		/*
		 * Choose zone by if we're using per-cpu buffers.
		 */
		if (cxt->flags & RAMOOPS_FLAG_FTRACE_PER_CPU)
			zonenum = smp_processor_id();
		else
			zonenum = 0;

		persistent_ram_write(cxt->fprzs[zonenum], record->buf,
				     record->size);
		return 0;
	} else if (record->type == PSTORE_TYPE_PMSG) {
		pr_warn_ratelimited("PMSG shouldn't call %s\n", __func__);
		return -EINVAL;
	}

	if (record->type != PSTORE_TYPE_DMESG)
		return -EINVAL;

	/*
	 * We could filter on record->reason here if we wanted to (which
	 * would duplicate what happened before the "max_reason" setting
	 * was added), but that would defeat the purpose of a system
	 * changing printk.always_kmsg_dump, so instead log everything that
	 * the kmsg dumper sends us, since it should be doing the filtering
	 * based on the combination of printk.always_kmsg_dump and our
	 * requested "max_reason".
	 */

	/*
	 * Explicitly only take the first part of any new crash.
	 * If our buffer is larger than kmsg_bytes, this can never happen,
	 * and if our buffer is smaller than kmsg_bytes, we don't want the
	 * report split across multiple records.
	 */
	if (record->part != 1)
		return -ENOSPC;

	if (!cxt->dprzs)
		return -ENOSPC;

	prz = cxt->dprzs[cxt->dump_write_cnt];

	/*
	 * Since this is a new crash dump, we need to reset the buffer in
	 * case it still has an old dump present. Without this, the new dump
	 * will get appended, which would seriously confuse anything trying
	 * to check dump file contents. Specifically, ramoops_read_kmsg_hdr()
	 * expects to find a dump header in the beginning of buffer data, so
	 * we must to reset the buffer values, in order to ensure that the
	 * header will be written to the beginning of the buffer.
	 */
	persistent_ram_zap(prz);

	/* Build header and append record contents. */
	hlen = ramoops_write_kmsg_hdr(prz, record);
	if (!hlen)
		return -ENOMEM;

	size = record->size;
	if (size + hlen > prz->buffer_size)
		size = prz->buffer_size - hlen;
	persistent_ram_write(prz, record->buf, size);

	cxt->dump_write_cnt = (cxt->dump_write_cnt + 1) % cxt->max_dump_cnt;

	return 0;
}

static int notrace ramoops_pstore_write_user(struct pstore_record *record,
					     const char __user *buf)
{
	if (record->type == PSTORE_TYPE_PMSG) {
		struct ramoops_context *cxt = record->psi->data;

		if (!cxt->mprz)
			return -ENOMEM;
		return persistent_ram_write_user(cxt->mprz, buf, record->size);
	}

	return -EINVAL;
}

static int ramoops_pstore_erase(struct pstore_record *record)
{
	struct ramoops_context *cxt = record->psi->data;
	struct persistent_ram_zone *prz;

	switch (record->type) {
	case PSTORE_TYPE_DMESG:
		if (record->id >= cxt->max_dump_cnt)
			return -EINVAL;
		prz = cxt->dprzs[record->id];
		break;
	case PSTORE_TYPE_CONSOLE:
		prz = cxt->cprz;
		break;
	case PSTORE_TYPE_FTRACE:
		if (record->id >= cxt->max_ftrace_cnt)
			return -EINVAL;
		prz = cxt->fprzs[record->id];
		break;
	case PSTORE_TYPE_PMSG:
		prz = cxt->mprz;
		break;
	default:
		return -EINVAL;
	}

	persistent_ram_free_old(prz);
	persistent_ram_zap(prz);

	return 0;
}

static struct ramoops_context oops_cxt = {
	.pstore = {
		.owner	= THIS_MODULE,
		.name	= "ramoops",
		.open	= ramoops_pstore_open,
		.read	= ramoops_pstore_read,
		.write	= ramoops_pstore_write,
		.write_user	= ramoops_pstore_write_user,
		.erase	= ramoops_pstore_erase,
	},
};

static void ramoops_free_przs(struct ramoops_context *cxt)
{
	int i;

	/* Free pmsg PRZ */
	persistent_ram_free(&cxt->mprz);

	/* Free console PRZ */
	persistent_ram_free(&cxt->cprz);

	/* Free dump PRZs */
	if (cxt->dprzs) {
		for (i = 0; i < cxt->max_dump_cnt; i++)
			persistent_ram_free(&cxt->dprzs[i]);

		kfree(cxt->dprzs);
		cxt->dprzs = NULL;
		cxt->max_dump_cnt = 0;
	}

	/* Free ftrace PRZs */
	if (cxt->fprzs) {
		for (i = 0; i < cxt->max_ftrace_cnt; i++)
			persistent_ram_free(&cxt->fprzs[i]);
		kfree(cxt->fprzs);
		cxt->fprzs = NULL;
		cxt->max_ftrace_cnt = 0;
	}
}

static int ramoops_init_przs(const char *name,
			     struct device *dev, struct ramoops_context *cxt,
			     struct persistent_ram_zone ***przs,
			     phys_addr_t *paddr, size_t mem_sz,
			     ssize_t record_size,
			     unsigned int *cnt, u32 sig, u32 flags)
{
	int err = -ENOMEM;
	int i;
	size_t zone_sz;
	struct persistent_ram_zone **prz_ar;

	/* Allocate nothing for 0 mem_sz or 0 record_size. */
	if (mem_sz == 0 || record_size == 0) {
		*cnt = 0;
		return 0;
	}

	/*
	 * If we have a negative record size, calculate it based on
	 * mem_sz / *cnt. If we have a positive record size, calculate
	 * cnt from mem_sz / record_size.
	 */
	if (record_size < 0) {
		if (*cnt == 0)
			return 0;
		record_size = mem_sz / *cnt;
		if (record_size == 0) {
			dev_err(dev, "%s record size == 0 (%zu / %u)\n",
				name, mem_sz, *cnt);
			goto fail;
		}
	} else {
		*cnt = mem_sz / record_size;
		if (*cnt == 0) {
			dev_err(dev, "%s record count == 0 (%zu / %zu)\n",
				name, mem_sz, record_size);
			goto fail;
		}
	}

	if (*paddr + mem_sz - cxt->phys_addr > cxt->size) {
		dev_err(dev, "no room for %s mem region (0x%zx@0x%llx) in (0x%lx@0x%llx)\n",
			name,
			mem_sz, (unsigned long long)*paddr,
			cxt->size, (unsigned long long)cxt->phys_addr);
		goto fail;
	}

	zone_sz = mem_sz / *cnt;
	zone_sz = ALIGN_DOWN(zone_sz, 2);
	if (!zone_sz) {
		dev_err(dev, "%s zone size == 0\n", name);
		goto fail;
	}

	prz_ar = kcalloc(*cnt, sizeof(**przs), GFP_KERNEL);
	if (!prz_ar)
		goto fail;

	for (i = 0; i < *cnt; i++) {
		char *label;

		if (*cnt == 1)
			label = kasprintf(GFP_KERNEL, "ramoops:%s", name);
		else
			label = kasprintf(GFP_KERNEL, "ramoops:%s(%d/%d)",
					  name, i, *cnt - 1);
		prz_ar[i] = persistent_ram_new(*paddr, zone_sz, sig,
					       &cxt->ecc_info,
					       cxt->memtype, flags, label);
		kfree(label);
		if (IS_ERR(prz_ar[i])) {
			err = PTR_ERR(prz_ar[i]);
			dev_err(dev, "failed to request %s mem region (0x%zx@0x%llx): %d\n",
				name, record_size,
				(unsigned long long)*paddr, err);

			while (i > 0) {
				i--;
				persistent_ram_free(&prz_ar[i]);
			}
			kfree(prz_ar);
			prz_ar = NULL;
			goto fail;
		}
		*paddr += zone_sz;
		prz_ar[i]->type = pstore_name_to_type(name);
	}

	*przs = prz_ar;
	return 0;

fail:
	*cnt = 0;
	return err;
}

static int ramoops_init_prz(const char *name,
			    struct device *dev, struct ramoops_context *cxt,
			    struct persistent_ram_zone **prz,
			    phys_addr_t *paddr, size_t sz, u32 sig)
{
	char *label;

	if (!sz)
		return 0;

	if (*paddr + sz - cxt->phys_addr > cxt->size) {
		dev_err(dev, "no room for %s mem region (0x%zx@0x%llx) in (0x%lx@0x%llx)\n",
			name, sz, (unsigned long long)*paddr,
			cxt->size, (unsigned long long)cxt->phys_addr);
		return -ENOMEM;
	}

	label = kasprintf(GFP_KERNEL, "ramoops:%s", name);
	*prz = persistent_ram_new(*paddr, sz, sig, &cxt->ecc_info,
				  cxt->memtype, PRZ_FLAG_ZAP_OLD, label);
	kfree(label);
	if (IS_ERR(*prz)) {
		int err = PTR_ERR(*prz);

		*prz = NULL;
		dev_err(dev, "failed to request %s mem region (0x%zx@0x%llx): %d\n",
			name, sz, (unsigned long long)*paddr, err);
		return err;
	}

	*paddr += sz;
	(*prz)->type = pstore_name_to_type(name);

	return 0;
}

/* Read a u32 from a dt property and make sure it's safe for an int. */
static int ramoops_parse_dt_u32(struct platform_device *pdev,
				const char *propname,
				u32 default_value, u32 *value)
{
	u32 val32 = 0;
	int ret;

	ret = of_property_read_u32(pdev->dev.of_node, propname, &val32);
	if (ret == -EINVAL) {
		/* field is missing, use default value. */
		val32 = default_value;
	} else if (ret < 0) {
		dev_err(&pdev->dev, "failed to parse property %s: %d\n",
			propname, ret);
		return ret;
	}

	/* Sanity check our results. */
	if (val32 > INT_MAX) {
		dev_err(&pdev->dev, "%s %u > INT_MAX\n", propname, val32);
		return -EOVERFLOW;
	}

	*value = val32;
	return 0;
}

static int ramoops_parse_dt(struct platform_device *pdev,
			    struct ramoops_platform_data *pdata)
{
	struct device_node *of_node = pdev->dev.of_node;
	struct device_node *parent_node;
	struct resource *res;
	u32 value;
	int ret;

	dev_dbg(&pdev->dev, "using Device Tree\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(&pdev->dev,
			"failed to locate DT /reserved-memory resource\n");
		return -EINVAL;
	}

	pdata->mem_size = resource_size(res);
	pdata->mem_address = res->start;
	/*
	 * Setting "unbuffered" is deprecated and will be ignored if
	 * "mem_type" is also specified.
	 */
	pdata->mem_type = of_property_read_bool(of_node, "unbuffered");
	/*
	 * Setting "no-dump-oops" is deprecated and will be ignored if
	 * "max_reason" is also specified.
	 */
	if (of_property_read_bool(of_node, "no-dump-oops"))
		pdata->max_reason = KMSG_DUMP_PANIC;
	else
		pdata->max_reason = KMSG_DUMP_OOPS;

#define parse_u32(name, field, default_value) {				\
		ret = ramoops_parse_dt_u32(pdev, name, default_value,	\
					    &value);			\
		if (ret < 0)						\
			return ret;					\
		field = value;						\
	}

	parse_u32("mem-type", pdata->mem_type, pdata->mem_type);
	parse_u32("record-size", pdata->record_size, 0);
	parse_u32("console-size", pdata->console_size, 0);
	parse_u32("ftrace-size", pdata->ftrace_size, 0);
	parse_u32("pmsg-size", pdata->pmsg_size, 0);
	parse_u32("ecc-size", pdata->ecc_info.ecc_size, 0);
	parse_u32("flags", pdata->flags, 0);
	parse_u32("max-reason", pdata->max_reason, pdata->max_reason);

#undef parse_u32

	/*
	 * Some old Chromebooks relied on the kernel setting the
	 * console_size and pmsg_size to the record size since that's
	 * what the downstream kernel did.  These same Chromebooks had
	 * "ramoops" straight under the root node which isn't
	 * according to the current upstream bindings (though it was
	 * arguably acceptable under a prior version of the bindings).
	 * Let's make those old Chromebooks work by detecting that
	 * we're not a child of "reserved-memory" and mimicking the
	 * expected behavior.
	 */
	parent_node = of_get_parent(of_node);
	if (!of_node_name_eq(parent_node, "reserved-memory") &&
	    !pdata->console_size && !pdata->ftrace_size &&
	    !pdata->pmsg_size && !pdata->ecc_info.ecc_size) {
		pdata->console_size = pdata->record_size;
		pdata->pmsg_size = pdata->record_size;
	}
	of_node_put(parent_node);

	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Synchronous screen observer; existing ramoops owns the only RAM mapping. */
#include <linux/console.h>
#include <linux/crc32.h>
#include <linux/reboot.h>
#include <linux/tb132fu_console_screen.h>

static DEFINE_MUTEX(tb132fu_screen_owner_lock);
static struct ramoops_context *tb132fu_screen_owner;

#define TB132FU_DIAG_EVENT_SLOTS 64
#define TB132FU_DIAG_TEXT_BYTES 8192
#define TB132FU_DIAG_PERIOD_MS 1000
#define TB132FU_DIAG_CAPTURE_MS 120000

struct tb132fu_diag_record {
	u64 sequence;
	u64 boot_ns;
	u64 arg0;
	u64 arg1;
	u32 event;
	u32 cpu;
};

static DEFINE_SPINLOCK(tb132fu_diag_lock);
static struct tb132fu_diag_record
	tb132fu_diag_events[TB132FU_DIAG_EVENT_SLOTS];
static struct tb132fu_diag_record
	tb132fu_diag_snapshot[TB132FU_DIAG_EVENT_SLOTS];
static char tb132fu_diag_text[TB132FU_DIAG_TEXT_BYTES];
static u64 tb132fu_diag_sequence;
static u64 tb132fu_diag_generation;
static u64 tb132fu_diag_milestones;
static bool tb132fu_diag_ready;

static bool tb132fu_diag_requested(void)
{
	static const char key[] = "tb132fu_diag.events=v49";
	const char *p = saved_command_line;
	unsigned int found = 0;
	size_t length = sizeof(key) - 1;

	while ((p = strstr(p, key))) {
		if ((p == saved_command_line || p[-1] == ' ') &&
		    (p[length] == '\0' || p[length] == ' '))
			found++;
		p += length;
	}
	return found == 1;
}

static bool tb132fu_diag_stable_requested(void)
{
	static const char key[] = "tb132fu_diag.capture=stable";
	const char *p = saved_command_line;
	unsigned int found = 0;
	size_t length = sizeof(key) - 1;

	while ((p = strstr(p, key))) {
		if ((p == saved_command_line || p[-1] == ' ') &&
		    (p[length] == '\0' || p[length] == ' '))
			found++;
		p += length;
	}
	return found == 1;
}

void tb132fu_diag_event(u32 event, u64 arg0, u64 arg1)
{
	struct tb132fu_diag_record *record;
	unsigned long flags;
	u64 sequence;

	if (!READ_ONCE(tb132fu_diag_ready))
		return;

	spin_lock_irqsave(&tb132fu_diag_lock, flags);
	sequence = ++tb132fu_diag_sequence;
	record = &tb132fu_diag_events[(sequence - 1) %
					TB132FU_DIAG_EVENT_SLOTS];
	record->sequence = sequence;
	record->boot_ns = ktime_get_boottime_ns();
	record->arg0 = arg0;
	record->arg1 = arg1;
	record->event = event;
	record->cpu = raw_smp_processor_id();
	switch (event) {
	case TB132FU_DIAG_WHITE_ENTER:
	case TB132FU_DIAG_WHITE_CFG_FLUSH:
	case TB132FU_DIAG_WHITE_DIRTY:
	case TB132FU_DIAG_WHITE_DONE:
		tb132fu_diag_milestones |=
			BIT_ULL(event - TB132FU_DIAG_WHITE_ENTER);
		break;
	case TB132FU_DIAG_CRTC_DISABLE:
		tb132fu_diag_milestones |= BIT_ULL(4);
		break;
	case TB132FU_DIAG_ADDON_SKIP:
		tb132fu_diag_milestones |= BIT_ULL(5);
		break;
	case TB132FU_DIAG_WHITE_RETIRE_QUEUED:
		tb132fu_diag_milestones |= BIT_ULL(6);
		break;
	case TB132FU_DIAG_WHITE_RETIRE_DONE:
		tb132fu_diag_milestones |= BIT_ULL(7);
		break;
	case TB132FU_DIAG_EMPTY_PLANE_CONSTANT:
		tb132fu_diag_milestones |= BIT_ULL(42);
		break;
	case TB132FU_DIAG_CONSTANT_CALLBACK:
		tb132fu_diag_milestones |= BIT_ULL(43);
		break;
	case TB132FU_DIAG_CONSTANT_LEFT_CORE:
	case TB132FU_DIAG_CONSTANT_LEFT_GEOMETRY:
	case TB132FU_DIAG_CONSTANT_LEFT_COLOR:
		tb132fu_diag_milestones |= BIT_ULL(44);
		break;
	case TB132FU_DIAG_CONSTANT_RIGHT_CORE:
	case TB132FU_DIAG_CONSTANT_RIGHT_GEOMETRY:
	case TB132FU_DIAG_CONSTANT_RIGHT_COLOR:
		tb132fu_diag_milestones |= BIT_ULL(45);
		break;
	case TB132FU_DIAG_REPAINT_REQUEST:
		tb132fu_diag_milestones |= BIT_ULL(46);
		break;
	case TB132FU_DIAG_REPAINT_QUEUED:
		tb132fu_diag_milestones |= BIT_ULL(47);
		break;
	case TB132FU_DIAG_REPAINT_DEQUEUED:
		tb132fu_diag_milestones |= BIT_ULL(48);
		break;
	case TB132FU_DIAG_NEXT_PLANE_SUBMIT:
		tb132fu_diag_milestones |= BIT_ULL(49);
		break;
	case TB132FU_DIAG_NEXT_PLANE_RETURN:
		tb132fu_diag_milestones |= BIT_ULL(50);
		break;
	case TB132FU_DIAG_NEXT_PLANE_CALLBACK:
		tb132fu_diag_milestones |= BIT_ULL(51);
		break;
	case TB132FU_DIAG_CRTC_RESUME_ENTER:
		tb132fu_diag_milestones |= BIT_ULL(52);
		break;
	case TB132FU_DIAG_CRTC_RESUME_DONE:
		tb132fu_diag_milestones |= BIT_ULL(53);
		break;
	case TB132FU_DIAG_ROLLBACK_ARMED:
		tb132fu_diag_milestones |= BIT_ULL(54);
		break;
	case TB132FU_DIAG_ROLLBACK_CONSUMED:
		tb132fu_diag_milestones |= BIT_ULL(55);
		break;
	case TB132FU_DIAG_GPU_PLAN:
		tb132fu_diag_milestones |= BIT_ULL(56);
		break;
	case TB132FU_DIAG_ROLLBACK_CLEARED:
		tb132fu_diag_milestones |= BIT_ULL(57);
		break;
	case TB132FU_DIAG_POST_REPAINT_PLANE:
		tb132fu_diag_milestones |= BIT_ULL(58);
		break;
	case TB132FU_DIAG_LAYERING_ENTRY:
		tb132fu_diag_milestones |= BIT_ULL(59);
		break;
	case TB132FU_DIAG_CAPTURE_PANIC:
		tb132fu_diag_milestones |= BIT_ULL(40);
		break;
	case TB132FU_DIAG_ATOMIC_ENTER ... TB132FU_DIAG_ATOMIC_VBLANK_DONE:
		tb132fu_diag_milestones |=
			BIT_ULL(8 + event - TB132FU_DIAG_ATOMIC_ENTER);
		break;
	case TB132FU_DIAG_GEM_READY ... TB132FU_DIAG_GEM_SG_READY:
		tb132fu_diag_milestones |=
			BIT_ULL(16 + event - TB132FU_DIAG_GEM_READY);
		break;
	case TB132FU_DIAG_ION_P38_ENTER ... TB132FU_DIAG_ION_P38_VALIDATE:
		tb132fu_diag_milestones |=
			BIT_ULL(24 + event - TB132FU_DIAG_ION_P38_ENTER);
		break;
	default:
		if (event >= TB132FU_DIAG_PLANE_SUBMIT_BASE &&
		    event < TB132FU_DIAG_PLANE_SUBMIT_BASE + 0x20)
			tb132fu_diag_milestones |= BIT_ULL(32);
		else if (event >= TB132FU_DIAG_PLANE_RETURN_BASE &&
			 event < TB132FU_DIAG_PLANE_RETURN_BASE + 0x20)
			tb132fu_diag_milestones |= BIT_ULL(33);
		break;
	}
	spin_unlock_irqrestore(&tb132fu_diag_lock, flags);
}
EXPORT_SYMBOL_GPL(tb132fu_diag_event);

static bool tb132fu_screen_admitted(struct ramoops_context *cxt)
{
	const char *first, *second;
	struct persistent_ram_zone *prz;

	if (!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN) ||
	    !IS_BUILTIN(CONFIG_PSTORE_RAM) || !IS_ENABLED(CONFIG_PSTORE_CONSOLE) ||
	    !of_root || of_property_count_strings(of_root, "compatible") != 2 ||
	    of_property_read_string_index(of_root, "compatible", 0, &first) ||
	    of_property_read_string_index(of_root, "compatible", 1, &second) ||
	    strcmp(first, "lenovo,tb132fu") || strcmp(second, "mediatek,MT6893"))
		return false;
	if (cxt != &oops_cxt || cxt->pstore.data != cxt ||
	    !(cxt->pstore.flags & PSTORE_FLAGS_CONSOLE) ||
	    cxt->phys_addr != 0x48090000 || cxt->size != 0xe0000 ||
	    cxt->memtype != 0 || cxt->record_size != 0x1000 ||
	    cxt->console_size != 0x40000 || cxt->pmsg_size != 0x10000 ||
	    cxt->ftrace_size != 0x1000 || cxt->ecc_info.ecc_size)
		return false;
	prz = cxt->cprz;
	return prz && prz->paddr == 0x4811f000 && prz->size == 0x40000 &&
		prz->buffer_size == 0x3fff4 && prz->type == PSTORE_TYPE_CONSOLE &&
		prz->flags == PRZ_FLAG_ZAP_OLD && !prz->ecc_info.ecc_size;
}

static bool tb132fu_diag_admitted(struct ramoops_context *cxt)
{
	return tb132fu_diag_requested() && tb132fu_screen_admitted(cxt) &&
		cxt->mprz && cxt->mprz->paddr == 0x48160000 &&
		cxt->mprz->size == 0x10000 &&
		cxt->mprz->buffer_size == 0xfff4 &&
		cxt->mprz->type == PSTORE_TYPE_PMSG &&
		cxt->mprz->flags == PRZ_FLAG_ZAP_OLD &&
		!cxt->mprz->ecc_info.ecc_size;
}

/* Pure bounded parsing is also compiled by the actual-source host fixture. */
/* TB132FU_SCREEN_PARSE_BEGIN */
static bool tb132fu_screen_contains(const char *data, size_t bytes,
				     const char *needle)
{
	size_t i, length = strlen(needle);

	if (!length || length > bytes)
		return false;
	for (i = 0; i <= bytes - length; i++)
		if (!memcmp(data + i, needle, length))
			return true;
	return false;
}

static bool tb132fu_screen_attempt(const char *cmdline, char attempt[33])
{
	static const char key[] = "tb132fu_diag.attempt=";
	const char *p = cmdline;
	bool found = false;
	size_t i, length;

	attempt[0] = '\0';
	while ((p = strstr(p, key))) {
		if (p != cmdline && p[-1] != ' ') {
			p += sizeof(key) - 1;
			continue;
		}
		p += sizeof(key) - 1;
		length = strcspn(p, " ");
		if (found || length != 32)
			return false;
		for (i = 0; i < 32; i++)
			if (!((p[i] >= '0' && p[i] <= '9') ||
			      (p[i] >= 'a' && p[i] <= 'f')))
				return false;
		memcpy(attempt, p, 32);
		attempt[32] = '\0';
		found = true;
	}
	return found;
}

static void tb132fu_screen_extract(struct tb132fu_console_screen *out,
				   const char *data, size_t bytes)
{
	static const char * const keywords[] = {
		"TB132FU_", "ramoops", "pstore", "EMIMPU", "rcu:", "Call trace:"
	};
	size_t at = 0, end, i, count;
	unsigned int k;
	bool selected;

	while (at < bytes) {
		for (end = at; end < bytes && data[end] != '\n'; end++)
			;
		selected = false;
		for (k = 0; k < ARRAY_SIZE(keywords); k++)
			selected |= tb132fu_screen_contains(data + at, end - at, keywords[k]);
		/* Do not display the whole boot command line / device identifiers. */
		if (tb132fu_screen_contains(data + at, end - at, "Kernel command line:"))
			selected = false;
		if (selected) {
			/* Respect each row's FORTIFY field boundary, not just the
			 * enclosing array allocation. Ascending order preserves FIFO.
			 */
			for (i = 10; i < 19; i++)
				memcpy(out->lines[i], out->lines[i + 1], TB132FU_SCREEN_COLS);
			memset(out->lines[19], 0, TB132FU_SCREEN_COLS);
			count = min_t(size_t, end - at, TB132FU_SCREEN_COLS - 1);
			for (i = 0; i < count; i++) {
				unsigned char c = data[at + i];
				out->lines[19][i] = c >= 32 && c <= 126 ? c : '?';
			}
		}
		at = end < bytes ? end + 1 : end;
	}
}
/* TB132FU_SCREEN_PARSE_END */

int tb132fu_console_screen_snapshot(struct tb132fu_console_screen *out)
{
	struct tb132fu_live_console_header first = {}, second = {};
	struct ramoops_context *cxt;
	char marker[80];
	void *a = NULL, *b = NULL;
	int status = -ENODEV;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (!tb132fu_screen_attempt(saved_command_line, out->attempt)) {
		out->attempt[0] = '\0';
		status = -EINVAL;
		goto done;
	}
	scnprintf(marker, sizeof(marker), "TB132FU_CONSOLE_SCREEN_V1 %s", out->attempt);
	/* Ordinary printk only; no direct persistent RAM writes by this observer. */
	pr_info("%s\n", marker);
	a = kvzalloc(0x3fff4, GFP_KERNEL);
	b = kvzalloc(0x3fff4, GFP_KERNEL);
	if (!a || !b) {
		status = -ENOMEM;
		goto done;
	}
	status = -EBUSY;
	if (!mutex_trylock(&tb132fu_screen_owner_lock))
		goto done;
	cxt = tb132fu_screen_owner;
	status = -ENODEV;
	/* The proven board caller runs during initcalls, before SYSTEM_RUNNING.
	 * Unlike the old delayed sample, this is valid in SYSTEM_SCHEDULING too.
	 */
	if (!cxt || !tb132fu_screen_admitted(cxt) ||
	    (system_state != SYSTEM_SCHEDULING && system_state != SYSTEM_RUNNING) ||
	    oops_in_progress)
		goto owner_out;
	status = -EBUSY;
	if (!mutex_trylock(&cxt->pstore.read_mutex))
		goto owner_out;
	if (!console_trylock()) {
		mutex_unlock(&cxt->pstore.read_mutex);
		goto owner_out;
	}
	/* Existing reviewed exclusion: no printk/allocation/retry while held. */
	status = persistent_ram_tb132fu_copy_console(cxt->cprz, a, 0x3fff4, &first);
	if (!status)
		status = persistent_ram_tb132fu_copy_console(cxt->cprz, b, 0x3fff4, &second);
	console_unlock();
	mutex_unlock(&cxt->pstore.read_mutex);
owner_out:
	mutex_unlock(&tb132fu_screen_owner_lock);
	if (!status && (memcmp(&first, &second, sizeof(first)) ||
			memcmp(a, b, first.size)))
		status = -EBADMSG;
	if (!status) {
		out->signature = first.signature;
		out->start = first.start;
		out->bytes = first.size;
		out->capacity = first.capacity;
		out->crc = crc32_le(~0U, a, first.size) ^ ~0U;
		out->fresh_marker = tb132fu_screen_contains(a, first.size, marker);
		tb132fu_screen_extract(out, a, first.size);
	}
done:
	kvfree(a);
	kvfree(b);
	out->status = status;
	return status;
}

/* Optional binary PM breadcrumbs. Console WC append is NOT durability proof. */
#define TB_PMREC_CAPACITY 0x3fff4
static DEFINE_MUTEX(tb_pmrec_owner_lock);
static DEFINE_RAW_SPINLOCK(tb_pmrec_lock);
static struct ramoops_context *tb_pmrec_owner;
static struct persistent_ram_zone *tb_pmrec_zone;
static void *tb_pmrec_old;
static size_t tb_pmrec_old_size;
static int tb_pmrec_old_status = -ENODATA;
static char tb_pmrec_attempt[33], tb_pmrec_job[32];
static u64 tb_pmrec_epoch, tb_pmrec_deadline, tb_pmrec_sequence;
static bool tb_pmrec_armed;
static u64 tb_pmrec_cookie;
static atomic_t tb_pmrec_drops = ATOMIC_INIT(0);
static atomic_t tb_pmrec_appends = ATOMIC_INIT(0);
static struct proc_dir_entry *tb_pmrec_proc[4];

bool tb132fu_pm_record_enabled(void)
{
 return READ_ONCE(tb_pmrec_armed) &&
  ktime_get_mono_fast_ns() < READ_ONCE(tb_pmrec_deadline);
}

u64 tb132fu_pm_record_cookie(void)
{
 return tb132fu_pm_record_enabled() ? READ_ONCE(tb_pmrec_cookie) : 0;
}

/* No allocation, wait, printk, retry, wake or health-policy input. */
static bool tb_pmrec_append(u64 cookie, u32 kind, u32 stage, u32 mode, u64 generation,
 s32 result, const char *seed)
{
 struct tb132fu_pm_record_v1 r = {};
 unsigned long flags; bool ok = false;
 static_assert(sizeof(r) == 128);
 if (!seed && !tb132fu_pm_record_enabled()) return false;
 if (!raw_spin_trylock_irqsave(&tb_pmrec_lock, flags)) goto drop;
 if (!tb_pmrec_zone || (seed && tb_pmrec_armed) ||
     (!seed && (!tb132fu_pm_record_enabled() || !cookie || cookie != tb_pmrec_cookie))) goto out;
 r.magic = cpu_to_le32(0x33354d50); r.version = cpu_to_le16(1);
 r.bytes = cpu_to_le16(sizeof(r)); memcpy(r.attempt, tb_pmrec_attempt, 32);
 memcpy(r.job, seed ?: tb_pmrec_job, 32);
 r.epoch = cpu_to_le64(tb_pmrec_epoch); r.generation = cpu_to_le64(generation);
 r.sequence = cpu_to_le64(++tb_pmrec_sequence);
 r.fast_ns = cpu_to_le64(ktime_get_mono_fast_ns());
 r.cpu = cpu_to_le32(raw_smp_processor_id()); r.kind = cpu_to_le32(kind);
 r.stage = cpu_to_le32(stage); r.mode = cpu_to_le32(mode);
 r.result = cpu_to_le32((u32)result);
 r.crc = cpu_to_le32(crc32_le(~0U, (u8 *)&r, offsetof(struct tb132fu_pm_record_v1, crc)) ^ ~0U);
 ok = persistent_ram_try_write(tb_pmrec_zone, &r, sizeof(r));
 if (ok) atomic_inc(&tb_pmrec_appends);
out:
 raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags);
drop:
 if (!ok) atomic_inc(&tb_pmrec_drops);
 return ok;
}
void tb132fu_pm_record_try(u64 cookie, u32 kind, u32 stage, u32 mode, u64 generation, s32 result)
{
 if (stage < TB132FU_PMREC_ADMITTED || stage > TB132FU_PMREC_CHECKED ||
     kind < 1 || kind > 2 || !generation) return;
 (void)tb_pmrec_append(cookie, kind, stage, mode, generation, result, NULL);
}

struct tb_pmrec_read { void *bytes; size_t length; };
static int tb_pmrec_raw_open(struct inode *inode, struct file *file)
{
 struct tb_pmrec_read *r; struct ramoops_context *c;
 unsigned long flags; int ret = 0; bool previous = pde_data(inode) != NULL;
 r = kzalloc(sizeof(*r), GFP_KERNEL); if (!r) return -ENOMEM;
 r->bytes = kvzalloc(TB_PMREC_CAPACITY, GFP_KERNEL);
 if (!r->bytes) { kfree(r); return -ENOMEM; }
 mutex_lock(&tb_pmrec_owner_lock); c = tb_pmrec_owner;
 if (!c) { ret = -ENODEV; goto out; }
 if (previous) {
  if (tb_pmrec_old_status) { ret = tb_pmrec_old_status; goto out; }
  /* Captured from persistent_ram_save_old's actual old_log before register. */
  r->length = tb_pmrec_old_size;
  if (r->length) memcpy(r->bytes, tb_pmrec_old, r->length);
  goto out;
 }
 if (!mutex_trylock(&c->pstore.read_mutex)) { ret = -EBUSY; goto out; }
 if (!console_trylock()) { ret = -EBUSY; goto read_out; }
 if (!raw_spin_trylock_irqsave(&tb_pmrec_lock, flags)) { ret = -EBUSY; goto console_out; }
 if (tb_pmrec_armed) {
  raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags); ret = -EBUSY; goto console_out;
 }
 /* Disarmed plus owner mutex prevents any arm/seed/control change while
  * copying. PM trywriters are quiescent; do not hold IRQ-off lock for WC read. */
 raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags);
 ret = persistent_ram_tb132fu_copy_ring(tb_pmrec_zone, r->bytes,
  TB_PMREC_CAPACITY, &r->length);
console_out:
 console_unlock();
read_out:
 mutex_unlock(&c->pstore.read_mutex);
out:
 mutex_unlock(&tb_pmrec_owner_lock);
 if (ret) { kvfree(r->bytes); kfree(r); return ret; }
 file->private_data = r; return 0;
}
static ssize_t tb_pmrec_raw_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
 struct tb_pmrec_read *r = file->private_data;
 return simple_read_from_buffer(buf, count, pos, r->bytes, r->length);
}
static int tb_pmrec_raw_release(struct inode *inode, struct file *file)
{
 struct tb_pmrec_read *r = file->private_data;
 kvfree(r->bytes); kfree(r); return 0;
}
static const struct proc_ops tb_pmrec_raw_ops = {
 .proc_open = tb_pmrec_raw_open, .proc_read = tb_pmrec_raw_read,
 .proc_lseek = default_llseek, .proc_release = tb_pmrec_raw_release,
};
static int tb_pmrec_status_show(struct seq_file *m, void *unused)
{
 mutex_lock(&tb_pmrec_owner_lock);
 seq_printf(m, "version=1 online=%u attempt=%s epoch=%llu armed=%u active=%u cookie=%llu deadline_ns=%llu job=%.*s append=%d drop=%d old_bytes=%zu old_status=%d old_source=persistent_ram_save_old durability_proven=0\n",
  tb_pmrec_owner != NULL, tb_pmrec_attempt, tb_pmrec_epoch,
  READ_ONCE(tb_pmrec_armed), tb132fu_pm_record_enabled(), READ_ONCE(tb_pmrec_cookie),
  READ_ONCE(tb_pmrec_deadline), 32, tb_pmrec_armed ? tb_pmrec_job : "none", atomic_read(&tb_pmrec_appends),
  atomic_read(&tb_pmrec_drops), tb_pmrec_old_size, tb_pmrec_old_status);
 mutex_unlock(&tb_pmrec_owner_lock); return 0;
}
static ssize_t tb_pmrec_control_locked(struct file *file, const char __user *buf,
 size_t count, loff_t *pos)
{
 char command[72], *job; unsigned long flags; unsigned int i;
 bool seed, ok;
 if (!capable(CAP_SYS_ADMIN)) return -EPERM;
 if (!count || count >= sizeof(command)) return -EINVAL;
 if (copy_from_user(command, buf, count)) return -EFAULT;
 command[count] = 0;
 if (sysfs_streq(command, "off")) {
  raw_spin_lock_irqsave(&tb_pmrec_lock, flags); tb_pmrec_armed = false; tb_pmrec_cookie++;
  raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags); return count;
 }
 seed = !strncmp(command, "seed ", 5);
 if (!seed && strncmp(command, "arm ", 4)) return -EINVAL;
 job = command + (seed ? 5 : 4);
 if (strlen(job) == 33 && job[32] == '\n') job[32] = 0;
 if (strlen(job) != 32) return -EINVAL;
 for (i = 0; i < 32; i++) if (!((job[i] >= '0' && job[i] <= '9') ||
     (job[i] >= 'a' && job[i] <= 'f'))) return -EINVAL;
 if (seed) {
  ok = tb_pmrec_append(0, 0, TB132FU_PMREC_SEED, 0, 0, 0, job);
  if (ok) return count;
  return -EAGAIN;
 }
 raw_spin_lock_irqsave(&tb_pmrec_lock, flags);
 if (!tb_pmrec_zone || tb_pmrec_armed) {
  raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags); return -EBUSY;
 }
 memcpy(tb_pmrec_job, job, 32); tb_pmrec_deadline = ktime_get_mono_fast_ns() + 30ULL * NSEC_PER_SEC;
 if (!++tb_pmrec_cookie) tb_pmrec_cookie++;
 tb_pmrec_armed = true;
 raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags); return count;
}
static ssize_t tb_pmrec_control_write(struct file *file, const char __user *buf,
 size_t count, loff_t *pos)
{
 ssize_t ret;
 mutex_lock(&tb_pmrec_owner_lock);
 ret = tb_pmrec_control_locked(file, buf, count, pos);
 mutex_unlock(&tb_pmrec_owner_lock); return ret;
}
static const struct proc_ops tb_pmrec_control_ops = { .proc_write = tb_pmrec_control_write };
/* Before pstore_register exposes old_log to erase/free. Not a volatile writer echo. */
static void tb_pmrec_prepare_old(struct ramoops_context *cxt)
{
 size_t size;
 if (!tb132fu_screen_admitted(cxt) || !tb132fu_screen_attempt(saved_command_line, tb_pmrec_attempt)) return;
 size = persistent_ram_old_size(cxt->cprz);
 if (size > TB_PMREC_CAPACITY) { tb_pmrec_old_status = -EBADMSG; return; }
 if (size) {
  tb_pmrec_old = kvmalloc(size, GFP_KERNEL);
  if (!tb_pmrec_old) { tb_pmrec_old_status = -ENOMEM; return; }
  memcpy(tb_pmrec_old, persistent_ram_old(cxt->cprz), size);
 }
 tb_pmrec_old_size = size; tb_pmrec_old_status = 0;
}
static void tb_pmrec_online(struct ramoops_context *cxt)
{
 unsigned long flags;
 if (!tb132fu_screen_admitted(cxt) || !tb_pmrec_attempt[0]) return;
 mutex_lock(&tb_pmrec_owner_lock);
 tb_pmrec_epoch = get_random_u64(); if (!tb_pmrec_epoch) tb_pmrec_epoch = 1;
 raw_spin_lock_irqsave(&tb_pmrec_lock, flags);
 tb_pmrec_owner = cxt; tb_pmrec_zone = cxt->cprz; tb_pmrec_armed = false;
 raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags);
 mutex_unlock(&tb_pmrec_owner_lock);
 tb_pmrec_proc[0] = proc_create("tb132fu_pm_record_control", 0600, NULL, &tb_pmrec_control_ops);
 tb_pmrec_proc[1] = proc_create("tb132fu_pm_record_current", 0400, NULL, &tb_pmrec_raw_ops);
 tb_pmrec_proc[2] = proc_create_data("tb132fu_pm_record_previous", 0400, NULL, &tb_pmrec_raw_ops, (void *)1UL);
 tb_pmrec_proc[3] = proc_create_single("tb132fu_pm_record_status", 0400, NULL, tb_pmrec_status_show);
}
static void tb_pmrec_offline(struct ramoops_context *cxt)
{
 unsigned long flags; unsigned int i;
 mutex_lock(&tb_pmrec_owner_lock);
 raw_spin_lock_irqsave(&tb_pmrec_lock, flags);
 tb_pmrec_zone = NULL; tb_pmrec_owner = NULL; tb_pmrec_armed = false;
 raw_spin_unlock_irqrestore(&tb_pmrec_lock, flags);
 kvfree(tb_pmrec_old); tb_pmrec_old = NULL; tb_pmrec_old_size = 0;
 mutex_unlock(&tb_pmrec_owner_lock);
 for (i = 0; i < ARRAY_SIZE(tb_pmrec_proc); i++) { proc_remove(tb_pmrec_proc[i]); tb_pmrec_proc[i] = NULL; }
}

static void tb132fu_diag_workfn(struct work_struct *work);
static void tb132fu_diag_capture_workfn(struct work_struct *work);
static DECLARE_DELAYED_WORK(tb132fu_diag_work, tb132fu_diag_workfn);
static DECLARE_DELAYED_WORK(tb132fu_diag_capture_work,
                            tb132fu_diag_capture_workfn);

static void tb132fu_diag_workfn(struct work_struct *work)
{
	struct ramoops_context *cxt;
	unsigned long flags;
	char attempt[33];
	u64 sequence, first, generation, milestones;
	size_t length = 0;
	unsigned int count, i;
	u32 checksum;
	bool repeat = false;

	(void)work;

	mutex_lock(&tb132fu_screen_owner_lock);
	cxt = tb132fu_screen_owner;
	if (!cxt || !READ_ONCE(tb132fu_diag_ready) ||
	    !cxt->tb132fu_diag_exclusive || !tb132fu_diag_admitted(cxt))
		goto unlock;

	spin_lock_irqsave(&tb132fu_diag_lock, flags);
	sequence = tb132fu_diag_sequence;
	milestones = tb132fu_diag_milestones;
	count = min_t(u64, sequence, TB132FU_DIAG_EVENT_SLOTS);
	first = sequence - count + 1;
	for (i = 0; i < count; i++)
		tb132fu_diag_snapshot[i] =
			tb132fu_diag_events[(first + i - 1) %
					    TB132FU_DIAG_EVENT_SLOTS];
	spin_unlock_irqrestore(&tb132fu_diag_lock, flags);

	if (!tb132fu_screen_attempt(saved_command_line, attempt))
		strscpy(attempt, "INVALID_ATTEMPT_TOKEN", sizeof(attempt));
	generation = ++tb132fu_diag_generation;
	length += scnprintf(tb132fu_diag_text + length,
			    sizeof(tb132fu_diag_text) - length,
			    "\nTB132FU_V49_SNAPSHOT attempt=%s generation=%llu sequence=%llu milestones=%016llx events=%u\n",
			    attempt, generation, sequence, milestones, count);
	for (i = 0; i < count && length < sizeof(tb132fu_diag_text); i++) {
		const struct tb132fu_diag_record *record =
			&tb132fu_diag_snapshot[i];

		length += scnprintf(tb132fu_diag_text + length,
				    sizeof(tb132fu_diag_text) - length,
				    "V49E seq=%llu ns=%llu id=%03x cpu=%u a=%016llx b=%016llx\n",
				    record->sequence, record->boot_ns,
				    record->event, record->cpu,
				    record->arg0, record->arg1);
	}
	checksum = crc32_le(~0U, tb132fu_diag_text, length) ^ ~0U;
	length += scnprintf(tb132fu_diag_text + length,
			    sizeof(tb132fu_diag_text) - length,
			    "TB132FU_V49_END generation=%llu bytes=%zu crc=%08x\n",
			    generation, length, checksum);
	persistent_ram_write(cxt->mprz, tb132fu_diag_text, length);
	repeat = true;

unlock:
	mutex_unlock(&tb132fu_screen_owner_lock);
	if (repeat)
		schedule_delayed_work(&tb132fu_diag_work,
				      msecs_to_jiffies(TB132FU_DIAG_PERIOD_MS));
}

static void tb132fu_diag_capture_workfn(struct work_struct *work)
{
	char attempt[33];
	u64 sequence, milestones;
	unsigned long flags;
	bool stable;

	(void)work;
	if (!tb132fu_diag_requested())
		return;
	if (!tb132fu_screen_attempt(saved_command_line, attempt))
		strscpy(attempt, "INVALID_ATTEMPT_TOKEN", sizeof(attempt));
	stable = tb132fu_diag_stable_requested();

	tb132fu_diag_event(stable ? TB132FU_DIAG_CAPTURE_STABLE :
			    TB132FU_DIAG_CAPTURE_PANIC,
			    TB132FU_DIAG_CAPTURE_MS, 0);
	mod_delayed_work(system_wq, &tb132fu_diag_work, 0);
	flush_delayed_work(&tb132fu_diag_work);
	if (!stable)
		cancel_delayed_work_sync(&tb132fu_diag_work);

	spin_lock_irqsave(&tb132fu_diag_lock, flags);
	sequence = tb132fu_diag_sequence;
	milestones = tb132fu_diag_milestones;
	spin_unlock_irqrestore(&tb132fu_diag_lock, flags);
	if (stable) {
		pr_info("TB132FU_V57_STABLE attempt=%s sequence=%llu milestones=%016llx\n",
			attempt, sequence, milestones);
		return;
	}
	pr_emerg("TB132FU_V49_CAPTURE attempt=%s sequence=%llu milestones=%016llx\n",
		 attempt, sequence, milestones);
	panic("TB132FU V49 controlled persistent capture");
}

static void tb132fu_live_online(struct ramoops_context *cxt)
{
	bool online = false;

	mutex_lock(&tb132fu_screen_owner_lock);
	if (!tb132fu_screen_owner && cxt->tb132fu_diag_exclusive &&
	    tb132fu_diag_admitted(cxt)) {
		tb132fu_screen_owner = cxt;
		online = true;
	}
	mutex_unlock(&tb132fu_screen_owner_lock);
	if (online)
		schedule_delayed_work(&tb132fu_diag_work, 0);
}

static void tb132fu_live_offline(struct ramoops_context *cxt)
{
	mutex_lock(&tb132fu_screen_owner_lock);
	if (tb132fu_screen_owner == cxt)
		tb132fu_screen_owner = NULL;
	mutex_unlock(&tb132fu_screen_owner_lock);
	cancel_delayed_work_sync(&tb132fu_diag_work);
	cancel_delayed_work_sync(&tb132fu_diag_capture_work);
}

static int ramoops_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ramoops_platform_data *pdata = dev->platform_data;
	struct ramoops_platform_data pdata_local;
	struct ramoops_context *cxt = &oops_cxt;
	size_t dump_mem_sz;
	phys_addr_t paddr;
	int err = -EINVAL;

	/*
	 * Only a single ramoops area allowed at a time, so fail extra
	 * probes.
	 */
	if (cxt->max_dump_cnt) {
		pr_err("already initialized\n");
		goto fail_out;
	}

	if (dev_of_node(dev) && !pdata) {
		pdata = &pdata_local;
		memset(pdata, 0, sizeof(*pdata));

		err = ramoops_parse_dt(pdev, pdata);
		if (err < 0)
			goto fail_out;
	}

	/* Make sure we didn't get bogus platform data pointer. */
	if (!pdata) {
		pr_err("NULL platform data\n");
		err = -EINVAL;
		goto fail_out;
	}

	if (!pdata->mem_size || (!pdata->record_size && !pdata->console_size &&
			!pdata->ftrace_size && !pdata->pmsg_size)) {
		pr_err("The memory size and the record/console size must be "
			"non-zero\n");
		err = -EINVAL;
		goto fail_out;
	}

	if (pdata->record_size && !is_power_of_2(pdata->record_size))
		pdata->record_size = rounddown_pow_of_two(pdata->record_size);
	if (pdata->console_size && !is_power_of_2(pdata->console_size))
		pdata->console_size = rounddown_pow_of_two(pdata->console_size);
	if (pdata->ftrace_size && !is_power_of_2(pdata->ftrace_size))
		pdata->ftrace_size = rounddown_pow_of_two(pdata->ftrace_size);
	if (pdata->pmsg_size && !is_power_of_2(pdata->pmsg_size))
		pdata->pmsg_size = rounddown_pow_of_two(pdata->pmsg_size);

	cxt->size = pdata->mem_size;
	cxt->phys_addr = pdata->mem_address;
	cxt->memtype = pdata->mem_type;
	cxt->record_size = pdata->record_size;
	cxt->console_size = pdata->console_size;
	cxt->ftrace_size = pdata->ftrace_size;
	cxt->pmsg_size = pdata->pmsg_size;
	cxt->flags = pdata->flags;
	cxt->ecc_info = pdata->ecc_info;

	paddr = cxt->phys_addr;

	dump_mem_sz = cxt->size - cxt->console_size - cxt->ftrace_size
			- cxt->pmsg_size;
	err = ramoops_init_przs("dmesg", dev, cxt, &cxt->dprzs, &paddr,
				dump_mem_sz, cxt->record_size,
				&cxt->max_dump_cnt, 0, 0);
	if (err)
		goto fail_init;

	err = ramoops_init_prz("console", dev, cxt, &cxt->cprz, &paddr,
			       cxt->console_size, 0);
	if (err)
		goto fail_init;

	/* Keep the persistent subregion order compatible with the K52 reader. */
	cxt->max_ftrace_cnt = (cxt->flags & RAMOOPS_FLAG_FTRACE_PER_CPU)
				? nr_cpu_ids
				: 1;
	err = ramoops_init_przs("ftrace", dev, cxt, &cxt->fprzs, &paddr,
				cxt->ftrace_size, -1,
				&cxt->max_ftrace_cnt, LINUX_VERSION_CODE,
				(cxt->flags & RAMOOPS_FLAG_FTRACE_PER_CPU)
					? PRZ_FLAG_NO_LOCK : 0);
	if (err)
		goto fail_init;

	err = ramoops_init_prz("pmsg", dev, cxt, &cxt->mprz, &paddr,
				cxt->pmsg_size, 0);
	if (err)
		goto fail_init;

	cxt->pstore.data = cxt;
	/*
	 * Prepare frontend flags based on which areas are initialized.
	 * For ramoops_init_przs() cases, the "max count" variable tells
	 * if there are regions present. For ramoops_init_prz() cases,
	 * the single region size is how to check.
	 */
	cxt->pstore.flags = 0;
	if (cxt->max_dump_cnt) {
		cxt->pstore.flags |= PSTORE_FLAGS_DMESG;
		cxt->pstore.max_reason = pdata->max_reason;
	}
	if (cxt->console_size)
		cxt->pstore.flags |= PSTORE_FLAGS_CONSOLE;
	if (cxt->max_ftrace_cnt)
		cxt->pstore.flags |= PSTORE_FLAGS_FTRACE;
	cxt->tb132fu_diag_exclusive = tb132fu_diag_admitted(cxt);
	if (cxt->pmsg_size && !cxt->tb132fu_diag_exclusive)
		cxt->pstore.flags |= PSTORE_FLAGS_PMSG;

	/*
	 * Since bufsize is only used for dmesg crash dumps, it
	 * must match the size of the dprz record (after PRZ header
	 * and ECC bytes have been accounted for).
	 */
	if (cxt->pstore.flags & PSTORE_FLAGS_DMESG) {
		cxt->pstore.bufsize = cxt->dprzs[0]->buffer_size;
		cxt->pstore.buf = kvzalloc(cxt->pstore.bufsize, GFP_KERNEL);
		if (!cxt->pstore.buf) {
			pr_err("cannot allocate pstore crash dump buffer\n");
			err = -ENOMEM;
			goto fail_clear;
		}
	}

	tb_pmrec_prepare_old(cxt);
	err = pstore_register(&cxt->pstore);
	if (err) {
		pr_err("registering with pstore failed\n");
		goto fail_buf;
	}

	/*
	 * Update the module parameter variables as well so they are visible
	 * through /sys/module/ramoops/parameters/
	 */
	mem_size = pdata->mem_size;
	mem_address = pdata->mem_address;
	record_size = pdata->record_size;
	ramoops_max_reason = pdata->max_reason;
	ramoops_console_size = pdata->console_size;
	ramoops_pmsg_size = pdata->pmsg_size;
	ramoops_ftrace_size = pdata->ftrace_size;

	pr_info("using 0x%lx@0x%llx, ecc: %d\n",
		cxt->size, (unsigned long long)cxt->phys_addr,
		cxt->ecc_info.ecc_size);

	WRITE_ONCE(tb132fu_diag_ready, cxt->tb132fu_diag_exclusive);
	tb132fu_camera_record_online(cxt);
	tb_pmrec_online(cxt);
	tb132fu_live_online(cxt);
	if (cxt->tb132fu_diag_exclusive) {
		pr_info("TB132FU_V49_RECORDER online; controlled capture in %u ms\n",
			TB132FU_DIAG_CAPTURE_MS);
		schedule_delayed_work(&tb132fu_diag_capture_work,
				      msecs_to_jiffies(TB132FU_DIAG_CAPTURE_MS));
	}
	return 0;

fail_buf:
	kvfree(cxt->pstore.buf);
fail_clear:
	cxt->pstore.bufsize = 0;
fail_init:
	cxt->tb132fu_diag_exclusive = false;
	tb_pmrec_offline(cxt);
	tb132fu_camera_record_offline(cxt);
	ramoops_free_przs(cxt);
fail_out:
	return err;
}

static void ramoops_remove(struct platform_device *pdev)
{
	struct ramoops_context *cxt = &oops_cxt;

	tb_pmrec_offline(cxt);
	tb132fu_camera_record_offline(cxt);
	WRITE_ONCE(tb132fu_diag_ready, false);
	tb132fu_live_offline(cxt);
	cxt->tb132fu_diag_exclusive = false;
	pstore_unregister(&cxt->pstore);

	kvfree(cxt->pstore.buf);
	cxt->pstore.bufsize = 0;

	ramoops_free_przs(cxt);
}

static const struct of_device_id dt_match[] = {
	{ .compatible = "ramoops" },
	{}
};
MODULE_DEVICE_TABLE(of, dt_match);

static struct platform_driver ramoops_driver = {
	.probe		= ramoops_probe,
	.remove_new	= ramoops_remove,
	.driver		= {
		.name		= "ramoops",
		.of_match_table	= dt_match,
	},
};

static inline void ramoops_unregister_dummy(void)
{
	platform_device_unregister(dummy);
	dummy = NULL;
}

static void __init ramoops_register_dummy(void)
{
	struct ramoops_platform_data pdata;

	if (mem_name) {
		phys_addr_t start;
		phys_addr_t size;

		if (reserve_mem_find_by_name(mem_name, &start, &size)) {
			mem_address = start;
			mem_size = size;
		}
	}

	/*
	 * Prepare a dummy platform data structure to carry the module
	 * parameters. If mem_size isn't set, then there are no module
	 * parameters, and we can skip this.
	 */
	if (!mem_size)
		return;

	pr_info("using module parameters\n");

	memset(&pdata, 0, sizeof(pdata));
	pdata.mem_size = mem_size;
	pdata.mem_address = mem_address;
	pdata.mem_type = mem_type;
	pdata.record_size = record_size;
	pdata.console_size = ramoops_console_size;
	pdata.ftrace_size = ramoops_ftrace_size;
	pdata.pmsg_size = ramoops_pmsg_size;
	/* If "max_reason" is set, its value has priority over "dump_oops". */
	if (ramoops_max_reason >= 0)
		pdata.max_reason = ramoops_max_reason;
	/* Otherwise, if "dump_oops" is set, parse it into "max_reason". */
	else if (ramoops_dump_oops != -1)
		pdata.max_reason = ramoops_dump_oops ? KMSG_DUMP_OOPS
						     : KMSG_DUMP_PANIC;
	/* And if neither are explicitly set, use the default. */
	else
		pdata.max_reason = KMSG_DUMP_OOPS;
	pdata.flags = RAMOOPS_FLAG_FTRACE_PER_CPU;

	/*
	 * For backwards compatibility ramoops.ecc=1 means 16 bytes ECC
	 * (using 1 byte for ECC isn't much of use anyway).
	 */
	pdata.ecc_info.ecc_size = ramoops_ecc == 1 ? 16 : ramoops_ecc;

	dummy = platform_device_register_data(NULL, "ramoops", -1,
			&pdata, sizeof(pdata));
	if (IS_ERR(dummy)) {
		pr_info("could not create platform device: %ld\n",
			PTR_ERR(dummy));
		dummy = NULL;
	}
}

static int __init ramoops_init(void)
{
	int ret;

	ramoops_register_dummy();
	ret = platform_driver_register(&ramoops_driver);
	if (ret != 0)
		ramoops_unregister_dummy();

	return ret;
}
postcore_initcall(ramoops_init);

static void __exit ramoops_exit(void)
{
	platform_driver_unregister(&ramoops_driver);
	ramoops_unregister_dummy();
}
module_exit(ramoops_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Marco Stornelli <marco.stornelli@gmail.com>");
MODULE_DESCRIPTION("RAM Oops/Panic logger/driver");
