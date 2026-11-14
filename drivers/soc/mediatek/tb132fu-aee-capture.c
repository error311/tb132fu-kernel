// SPDX-License-Identifier: GPL-2.0-only
/* Lenovo MRDUMP11 capture using native 6.12 fault/trace interfaces.
 * Recording never calls panic(), BUG(), restart or a firmware reset service.
 */
#include <linux/atomic.h>
#include <linux/buildid.h>
#include <linux/crc32.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kdebug.h>
#include <linux/kobject.h>
#include <linux/kmsg_dump.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/panic_notifier.h>
#include <linux/reboot.h>
#include <linux/random.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/stacktrace.h>
#include <linux/soc/mediatek/tb132fu-aee.h>
#include <linux/sysfs.h>
#include <trace/events/notifier.h>
#include <linux/unaligned.h>
#include <linux/utsname.h>
#include <generated/utsrelease.h>
#include <asm/cacheflush.h>
#include <asm/kexec.h>
#include <asm/memory.h>
#include <asm/pgtable.h>
#include <asm/sections.h>
#include <asm/sysreg.h>
#include <trace/events/initcall.h>
#include <trace/events/power.h>
#include "tb132fu-aee-abi.h"
#include "tb132fu-aee-record.h"
#include "tb132fu-aee-fault.h"
#include "tb132fu-shutdown-codec.h"

static_assert(TB58_RECORD_BYTES == 3 * sizeof(struct tb_aee_trace_event));
static_assert(TB_AEE_TRACE_OFFSET + offsetof(struct tb_aee_trace, event) +
	TB_AEE_SHUTDOWN_SLOT_A * sizeof(struct tb_aee_trace_event) == TB58_SLOT_A_MINI_OFFSET);
static_assert(TB_AEE_TRACE_OFFSET + offsetof(struct tb_aee_trace, event) +
	TB_AEE_SHUTDOWN_SLOT_B * sizeof(struct tb_aee_trace_event) == TB58_SLOT_B_MINI_OFFSET);

#define TB_SRAM_PA 0x11d000
#define TB_SRAM_SIZE 0x1000
#define TB_DEBUG_PA 0x1000d000
#define TB_DEBUG_SIZE 0x1000
#define TB_DEBUG_KEY 0x22000000
#define TB_PSTORE_PA 0x48090000
#define TB_PSTORE_SIZE 0xe0000

static void __iomem *sram, *control;
static void *mini_mapping;
static struct tb_aee_mini11 *mini;
static struct tb_aee_trace *trace;
static void *staging_mini;
static struct tb_aee_cblock11 image;
static struct pt_regs fault_regs;
static void *previous_mini, *previous_control, *previous_sram;
static struct resource *sram_claim, *control_claim, *mini_claim;
static struct kobject *aee_kobj;
static bool record_prepared, capture_ready, trace_init_registered;
static bool trace_pm_registered, fault_registered, die_registered, reboot_registered;
static u32 linux_offset, retention_before, retention_after;
static int first_error, cleanup_error;
static bool retention_owned, hardware_quarantined;
static char *previous_report;
static size_t previous_report_bytes;
static atomic_t fault_claimed = ATOMIC_INIT(0);
static atomic64_t sequence = ATOMIC64_INIT(0);
static DEFINE_RAW_SPINLOCK(trace_lock);
static DEFINE_RAW_SPINLOCK(shutdown_lock);
static struct task_struct *shutdown_task;
static bool shutdown_notifier_window, trace_notifier_registered;
static u64 shutdown_sequence;
static struct tb_aee_trace_event last_usb_progress;

/* The WDT's verified CURRENT-stage handoff reuses this early initialized
 * Linux record instead of claiming/clearing an independently owned mapping.
 */
bool tb132fu_aee_linux_record_ready(u32 *offset, u32 *bytes)
{
	if (!smp_load_acquire(&record_prepared))
		return false;
	*offset = linux_offset;
	*bytes = 0x800 - linux_offset;
	return true;
}

static void flush_record(void *address, size_t bytes)
{
	dcache_clean_poc((unsigned long)address, (unsigned long)address + bytes);
}

static const u32 shutdown_stages[] = {
	TB_SD_REBOOT_NOTIFIERS, TB_SD_USERMODE_HELPERS, TB_SD_DEVICE_SHUTDOWN,
	TB_SD_WAIT_PROBES, TB_SD_CPUFREQ, TB_SD_DEVICE_LOCKS,
	TB_SD_RUNTIME_BARRIER, TB_SD_CLASS_CALLBACK, TB_SD_BUS_CALLBACK,
	TB_SD_DRIVER_CALLBACK, TB_SD_DEVICE_RELEASE, TB_SD_RESTART_PREPARE,
	TB_SD_MIGRATE_CPU, TB_SD_SYSCORE, TB_SD_SYSCORE_CALLBACK,
	TB_SD_RESTART_MESSAGE, TB_SD_KMSG_DUMP, TB_SD_MACHINE_RESTART,
	TB_SD_PSCI_RESET, TB_SD_NOTIFIER_CALLBACK,
};

/* Software-only observation of the actual reboot task. No allocation,
 * resource admission, return-value change, hardware read or reset occurs.
 * Each copy carries its own identity and correction/checksum envelope, so
 * partial damage to the surrounding firmware/trace header is independent.
 */
void tb132fu_aee_shutdown_progress(enum tb132fu_aee_shutdown_stage stage,
		bool begin, const char *device, const char *driver,
		unsigned long callback)
{
	struct tb58_fields fields = {};
	u8 encoded[TB58_RECORD_BYTES], *target;
	unsigned long flags;
	u64 seq;
	u32 slot;

	if (!smp_load_acquire(&capture_ready))
		return;
	if (stage == TB_SD_REBOOT_NOTIFIERS && begin)
		WRITE_ONCE(shutdown_task, current);
	if (READ_ONCE(shutdown_task) != current)
		return;
	if (stage == TB_SD_REBOOT_NOTIFIERS || stage == TB_SD_RESTART_PREPARE)
		WRITE_ONCE(shutdown_notifier_window, begin);
	if (!raw_spin_trylock_irqsave(&shutdown_lock, flags))
		return;
	if (shutdown_sequence == U64_MAX)
		goto out;
	seq = ++shutdown_sequence;
	memcpy(fields.nonce, trace->header.attempt, sizeof(fields.nonce));
	memcpy(fields.build_id, trace->header.build_id, sizeof(fields.build_id));
	fields.stage = stage;
	fields.epoch = trace->header.capture_epoch;
	fields.sequence = seq;
	fields.time_ns = ktime_get_mono_fast_ns();
	fields.callback = callback;
	fields.pid = current->pid;
	fields.cpu = raw_smp_processor_id();
	fields.begin = begin;
	strscpy((char *)fields.device_name, device ?: "", sizeof(fields.device_name));
	strscpy((char *)fields.driver_name, driver ?: "", sizeof(fields.driver_name));
	if (tb58_encode(encoded, &fields, shutdown_stages, ARRAY_SIZE(shutdown_stages)))
		goto out;
	slot = seq & 1 ? TB_AEE_SHUTDOWN_SLOT_A : TB_AEE_SHUTDOWN_SLOT_B;
	target = (u8 *)&trace->event[slot];
	/* Leave the other committed copy intact through every update. */
	memset(target + TB58_COMMIT_OFFSET, 0, 8);
	flush_record(target + TB58_COMMIT_OFFSET, 8);
	memcpy(target, encoded, TB58_COMMIT_OFFSET);
	flush_record(target, TB58_COMMIT_OFFSET);
	memcpy(target + TB58_COMMIT_OFFSET, encoded + TB58_COMMIT_OFFSET, 8);
	flush_record(target + TB58_COMMIT_OFFSET, 8);
out:
	raw_spin_unlock_irqrestore(&shutdown_lock, flags);
}

static void shutdown_notifier_trace(void *unused, void *callback)
{
	if (in_task() && READ_ONCE(shutdown_notifier_window) &&
	    READ_ONCE(shutdown_task) == current)
		tb132fu_aee_shutdown_progress(TB_SD_NOTIFIER_CALLBACK, true,
				"reboot-notifier", "", (unsigned long)callback);
}

static bool record_event(u32 event, u64 argument, s32 result, bool begin,
			const char *name, bool fatal)
{
	struct tb_aee_trace_event value = {}, *slot;
	unsigned long flags = 0;
	u64 seq;

	if (!smp_load_acquire(&capture_ready))
		return false;
	if (!fatal && !raw_spin_trylock_irqsave(&trace_lock, flags))
		return false;
	seq = atomic64_inc_return(&sequence);
	value.sequence = seq;
	value.time_ns = ktime_get_mono_fast_ns();
	value.argument = argument;
	value.event = event;
	value.cpu = raw_smp_processor_id();
	value.result = result;
	value.begin = begin;
	if (name)
		strscpy(value.name, name, sizeof(value.name));
	/* Bind fault registers to this event, not merely to a valid old SRAM
	 * signature: firmware can restore buffers from different attempts.
	 */
	value.control_crc = fatal ? crc32_le(0, (u8 *)&image, sizeof(image)) : 0;
	value.crc = crc32_le(0, (u8 *)&value, sizeof(value));
	/* Last slot belongs exclusively to the first genuine fault. A stopped
 * CPU holding the ordinary trace lock cannot prevent fault publication.
 */
	slot = &trace->event[fatal ? TB_AEE_TRACE_SLOTS - 1 :
			    (seq - 1) % TB_AEE_ORDINARY_SLOTS];
	WRITE_ONCE(slot->sequence, 0);
	memcpy((u8 *)slot + 8, (u8 *)&value + 8, sizeof(value) - 8);
	flush_record(slot, sizeof(*slot));
	WRITE_ONCE(slot->sequence, seq);
	flush_record(&slot->sequence, sizeof(slot->sequence));
	if (event == TB_AEE_USB_PROGRESS)
		last_usb_progress = value;
	if (!fatal)
		raw_spin_unlock_irqrestore(&trace_lock, flags);
	return true;
}

void tb132fu_aee_usb_progress(enum tb132fu_aee_usb_stage stage, bool begin,
			      int result)
{
	static const char * const names[] = {
		NULL, "usb-cold", "usb-add-main", "usb-add-shared", "usb-device",
		"usb-bound", "usb-hc-suspend", "usb-hc-resume", "usb-hc-runtime",
		"usb-hc-stop", "usb-hc-remove", "usb-hc-shut", "usb-p-suspend",
		"usb-p-resume", "usb-hc-start",
		"usb-role-req", "usb-host-prep", "usb-host-new", "usb-host-probe",
		"usb-host-retire", "usb-role-device", "usb-host-ready",
		"usb-dev-ready", "usb-role-fail",
		"usb-shut-join", "usb-shut-retire", "usb-shut-dev",
	};

	if ((unsigned int)stage == 0 || (unsigned int)stage >= ARRAY_SIZE(names))
		return;
	(void)record_event(TB_AEE_USB_PROGRESS, stage, result, begin,
			   names[stage], false);
}

static void init_start(void *ignored, initcall_t fn)
{
	record_event(TB_AEE_INIT_START, (unsigned long)fn, 0, true, NULL, false);
}

static void init_finish(void *ignored, initcall_t fn, int result)
{
	record_event(TB_AEE_INIT_FINISH, (unsigned long)fn, result, false, NULL, false);
}

static void system_pm(void *ignored, const char *action, int value, bool begin)
{
	record_event(TB_AEE_SYSTEM_PM, value, 0, begin, action, false);
}

static void fill_note(struct elf_note *note, u32 name_bytes, u32 kind, u32 size)
{
	note->n_namesz = name_bytes;
	note->n_type = kind;
	note->n_descsz = size;
}

static void add_misc(struct tb_aee_mini11 *target, unsigned int index, const char *name, u64 vaddr,
		     u64 paddr, u64 size)
{
	struct tb_aee_misc11 *note = &target->misc[index];
	strscpy(note->name, name, sizeof(note->name));
	fill_note(&note->note, sizeof(note->name), TB_AEE_NT_MISC,
		  sizeof(note->data));
	note->data.vaddr = vaddr;
	note->data.paddr = paddr;
	note->data.size = size;
}

static int validate_fitted_tree(void)
{
	struct device_node *node;
	struct reserved_mem *reserved;
	struct resource debug;
	const void *descriptor;
	u32 words[2];
	const char *version;
	int length, ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") ||
	    nr_cpu_ids > TB_AEE_FITTED_CPUS)
		return -ENODEV;
	node = of_find_node_by_path("/chosen");
	if (!node)
		return -ENODEV;
	ret = of_property_read_string(node, "mrdump,lk", &version);
	if (!ret && strcmp(version, "MRDUMP11"))
		ret = -EXDEV;
	if (!ret) {
		ret = of_property_read_string(node, "mrdump,ddr_rsv", &version);
		if (!ret && strcmp(version, "yes"))
			ret = -EXDEV;
	}
	if (!ret)
		ret = of_property_read_u32_array(node, "mrdump,cblock", words, 2);
	if (!ret && (words[0] != TB_AEE_CB_PA || words[1] != TB_AEE_CB_SIZE))
		ret = -EXDEV;
	descriptor = of_get_property(node, "ram_console", &length);
	if (!ret && (!descriptor || length != 16 ||
		get_unaligned_le32(descriptor) != TB_SRAM_PA ||
		get_unaligned_le32(descriptor + 4) != 0x800 ||
		get_unaligned_le32(descriptor + 8) != 1 ||
		get_unaligned_le32(descriptor + 12) != 0xec0))
		ret = -EXDEV;
	of_node_put(node);
	if (ret)
		return ret;
	node = of_find_compatible_node(NULL, NULL, "mediatek,minirdump");
	if (!node)
		return -ENODEV;
	reserved = of_reserved_mem_lookup(node);
	ret = reserved && reserved->base == TB_AEE_MINI_PA &&
		reserved->size == TB_AEE_MINI_SIZE &&
		of_property_read_bool(node, "no-map") ? 0 : -EXDEV;
	of_node_put(node);
	if (ret)
		return ret;
	node = of_find_compatible_node(NULL, NULL, "mediatek,pstore");
	if (!node)
		return -ENODEV;
	reserved = of_reserved_mem_lookup(node);
	ret = reserved && reserved->base == TB_PSTORE_PA &&
		reserved->size == TB_PSTORE_SIZE &&
		of_property_read_bool(node, "no-map") ? 0 : -EXDEV;
	of_node_put(node);
	if (ret)
		return ret;
	node = of_find_compatible_node(NULL, NULL, "mediatek,dbgtop");
	if (!node)
		return -ENODEV;
	ret = of_address_to_resource(node, 0, &debug);
	of_node_put(node);
	if (!ret && (debug.start != TB_DEBUG_PA || resource_size(&debug) != TB_DEBUG_SIZE))
		ret = -EXDEV;
	return ret;
}

static int prepare_sram(void)
{
	u32 header[16], end;
	unsigned int i;

	sram_claim = request_mem_region(TB_SRAM_PA, TB_SRAM_SIZE, "tb132fu-aee-sram");
	if (!sram_claim)
		return -EBUSY;
	sram = ioremap_wc(TB_SRAM_PA, TB_SRAM_SIZE);
	if (!sram)
		return -ENOMEM;
	memcpy_fromio(header, sram, sizeof(header));
	if (header[0] != 0x43474244 || !header[3] || !header[6] ||
	    header[3] > 0x800 || header[6] > 0x800 ||
	    header[1] < sizeof(header) || header[1] > 0x800 - header[3] ||
	    header[2] < header[1] + header[3] || header[2] > 0x800 - header[3] ||
	    header[4] < header[2] + header[3] || header[4] > 0x800 - header[6] ||
	    header[5] < header[4] + header[6] || header[5] > 0x800 - header[6] ||
	    ((header[1] | header[2] | header[4] | header[5]) & 3) ||
	    (header[5] & 63) || (header[10] && header[10] != 0x800))
		return -EUCLEAN;
	linux_offset = header[5] + ALIGN(header[6], 64);
	if (linux_offset > 0x800 - 8 ||
	    (header[11] && header[11] != linux_offset))
		return -EUCLEAN;
	previous_sram = kmalloc(TB_SRAM_SIZE, GFP_KERNEL);
	if (!previous_sram)
		return -ENOMEM;
	memcpy_fromio(previous_sram, sram, TB_SRAM_SIZE);
	end = 0x800 - linux_offset;
	memset_io(sram + linux_offset, 0, end);
	writel(0x800, sram + 0x28);
	writel(linux_offset, sram + 0x2c);
	wmb();
	for (i = 0; i < end; i += 4)
		if (readl(sram + linux_offset + i))
			return -EIO;
	if (readl(sram + 0x28) != 0x800 || readl(sram + 0x2c) != linux_offset)
		return -EIO;
	smp_store_release(&record_prepared, true);
	return 0;
}

static int enable_retention(void)
{
	struct resource *claim;
	void __iomem *base;
	u32 before, after;
	int ret;

	claim = request_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE, "tb132fu-aee-retention");
	if (!claim)
		return -EBUSY;
	base = ioremap(TB_DEBUG_PA, TB_DEBUG_SIZE);
	if (!base) {
		release_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE);
		return -ENOMEM;
	}
	before = readl(base) & GENMASK(23, 0);
	writel(before | BIT(0) | TB_DEBUG_KEY, base);
	after = readl(base) & GENMASK(23, 0);
	retention_before = before;
	retention_after = after;
	ret = after == (before | BIT(0)) ? 0 : -EIO;
	retention_owned = !ret && !(before & BIT(0));
	if (ret) {
		writel(before | TB_DEBUG_KEY, base);
		if ((readl(base) & GENMASK(23, 0)) != before)
			cleanup_error = -EUCLEAN;
	}
	iounmap(base);
	release_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE);
	return ret;
}

static int restore_retention(void)
{
	struct resource *claim;
	void __iomem *base;
	u32 now, target, observed;

	if (!retention_owned)
		return 0;
	claim = request_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE, "tb132fu-aee-inverse");
	if (!claim)
		return -EBUSY;
	base = ioremap(TB_DEBUG_PA, TB_DEBUG_SIZE);
	if (!base) {
		release_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE);
		return -ENOMEM;
	}
	now = readl(base) & GENMASK(23, 0);
	target = (now & ~BIT(0)) | (retention_before & BIT(0));
	writel(target | TB_DEBUG_KEY, base);
	observed = readl(base) & GENMASK(23, 0);
	iounmap(base);
	release_mem_region(TB_DEBUG_PA, TB_DEBUG_SIZE);
	if (observed != target)
		return -EIO;
	retention_after = observed;
	retention_owned = false;
	return 0;
}

static void fill_machine(void)
{
	struct tb_aee_machdesc11 *m = &image.machine;

	memset(&image, 0, sizeof(image));
	memcpy(image.signature, "MRDUMP11", 8);
	m->nr_cpus = nr_cpu_ids;
	m->page_offset = PAGE_OFFSET;
	m->high_memory = (unsigned long)high_memory;
	m->kimage_vaddr = KIMAGE_VADDR;
	m->dram_start = memblock_start_of_DRAM();
	m->dram_end = memblock_end_of_DRAM();
	m->kimage_stext = (unsigned long)_text;
	m->kimage_etext = (unsigned long)_etext;
	m->kimage_stext_real = (unsigned long)_stext;
	m->kimage_voffset = kimage_voffset;
	m->kimage_sdata = (unsigned long)_sdata;
	m->kimage_edata = (unsigned long)_edata;
	m->vmalloc_start = VMALLOC_START;
	m->vmalloc_end = VMALLOC_END;
	m->modules_start = MODULES_VADDR;
	m->modules_end = MODULES_END;
	m->phys_offset = PHYS_OFFSET;
	m->master_page_table = __pa_symbol(swapper_pg_dir);
	m->memmap = (unsigned long)vmemmap;
	m->pageflags = BIT_ULL(PG_uptodate) | BIT_ULL(PG_dirty) |
		BIT_ULL(PG_lru) | BIT_ULL(PG_writeback);
	m->struct_page_size = sizeof(struct page);
	/* MRDUMP11's absolute-kallsyms wire ABI cannot represent the 6.12
 * relative table. A zero tag explicitly reports it unavailable, as K52
 * does when BASE_RELATIVE is enabled. Host symbolization uses the ELF ID.
 */
	image.machine_crc = crc32_le(0, (u8 *)m, sizeof(*m));
	image.enabled = TB_AEE_ENABLE_COOKIE;
}

static int fill_mini(void)
{
	unsigned int i;
	struct tb_aee_trace_header *header;
	struct elf64_hdr *elf;
	struct tb_aee_mini11 *target = staging_mini;
	struct tb_aee_trace *staged_trace = staging_mini + TB_AEE_TRACE_OFFSET;
	const char *word = strstr(saved_command_line, "tb132fu_diag.attempt=");

	if (!word || (word != saved_command_line && word[-1] != ' '))
		return -EINVAL;
	word += strlen("tb132fu_diag.attempt=");
	if (strlen(word) < 32 || (word[32] && word[32] != ' '))
		return -EINVAL;
	for (i = 0; i < 32; i++)
		if (!((word[i] >= '0' && word[i] <= '9') ||
		      (word[i] >= 'a' && word[i] <= 'f')))
			return -EINVAL;

	memset(staging_mini, 0, TB_AEE_MINI_SIZE);
	elf = &target->header;
	memcpy(elf->e_ident, ELFMAG, SELFMAG);
	elf->e_ident[EI_CLASS] = ELFCLASS64;
	elf->e_ident[EI_DATA] = ELFDATA2LSB;
	elf->e_ident[EI_VERSION] = EV_CURRENT;
	elf->e_type = ET_CORE;
	elf->e_machine = EM_AARCH64;
	elf->e_version = EV_CURRENT;
	elf->e_ehsize = sizeof(*elf);
	elf->e_phoff = offsetof(struct tb_aee_mini11, phdr);
	elf->e_phentsize = sizeof(struct elf64_phdr);
	elf->e_phnum = TB_AEE_PHDRS;
	fill_note(&target->psinfo.note, 12, NT_PRPSINFO, sizeof(target->psinfo.data));
	strscpy(target->psinfo.name, "vmlinux", 12);
	strscpy(target->psinfo.data.pr_fname, "vmlinux", 16);
	strscpy(target->psinfo.data.pr_psargs, UTS_RELEASE, ELF_PRARGSZ);
	for (i = 0; i < TB_AEE_NOTE_CPUS; i++) {
		fill_note(&target->status[i].note, 12, NT_PRSTATUS, sizeof(target->status[i].data));
		strscpy(target->status[i].name, "NA", 12);
	}
	for (i = 0; i < TB_AEE_MISC_NOTES; i++) {
		fill_note(&target->misc[i].note, 20, 0, sizeof(target->misc[i].data));
		strscpy(target->misc[i].name, "NA", 20);
	}
	target->phdr[0].p_type = PT_NOTE;
	target->phdr[0].p_offset = offsetof(struct tb_aee_mini11, psinfo);
	target->phdr[0].p_filesz = sizeof(target->psinfo) + sizeof(target->status);
	target->phdr[1].p_type = PT_NOTE;
	target->phdr[1].p_offset = offsetof(struct tb_aee_mini11, misc);
	target->phdr[1].p_filesz = sizeof(target->misc);
	add_misc(target, 0, "load", (unsigned long)control, TB_AEE_CB_PA, TB_AEE_CB_SIZE);
	add_misc(target, 1, "SYS_PSTORE_RAW", 0, TB_PSTORE_PA, TB_PSTORE_SIZE);
	add_misc(target, 2, "TB132FU_AEE_TRACE", (unsigned long)(mini_mapping + TB_AEE_TRACE_OFFSET),
		 TB_AEE_MINI_PA + TB_AEE_TRACE_OFFSET, sizeof(*trace));
	add_misc(target, 3, "TB132FU_AEE_FAULT", (unsigned long)(mini_mapping + TB_AEE_FAULT_OFFSET),
		 TB_AEE_MINI_PA + TB_AEE_FAULT_OFFSET, TB_AEE_FAULT_BYTES);
	header = &staged_trace->header;
	memcpy(header->magic, "TB132AEE", 8);
	header->version = TB_AEE_TRACE_VERSION;
	header->total_size = sizeof(*trace);
	header->slot_size = sizeof(struct tb_aee_trace_event);
	header->slot_count = TB_AEE_TRACE_SLOTS;
	header->started_ns = ktime_get_mono_fast_ns();
	strscpy(header->release, UTS_RELEASE, sizeof(header->release));
	memcpy(header->build_id, vmlinux_build_id, sizeof(header->build_id));
	memcpy(header->attempt, word, 32);
	header->capture_epoch = get_random_u64();
	header->crc = crc32_le(0, (u8 *)header, sizeof(*header));
	return 0;
}

/* Cached evidence only. No reader touches retained hardware. A normal Android
 * bugreport already includes the ramoops console; its backend appends this
 * separately labeled snapshot without altering persistent_ram's old bytes.
 */
const char *tb132fu_aee_previous_report(size_t *bytes)
{
	*bytes = smp_load_acquire(&previous_report_bytes);
	return *bytes ? previous_report : NULL;
}

static bool fault_detail_exportable(const struct tb_aee_fault_detail *detail,
			       const struct tb_aee_trace_header *trace_header)
{
	struct tb_aee_fault_header header;
	u32 expected, actual;

	memcpy(&header, &detail->header, sizeof(header));
	if (memcmp(header.magic, "TB132FLT", 8) ||
	    (header.version != 1 && header.version != 2) ||
	    header.total_size != sizeof(*detail) || header.cpu >= TB_AEE_FITTED_CPUS ||
	    (header.mode != 1 && header.mode != 2) ||
	    header.nr_frames > TB_AEE_FAULT_FRAMES ||
	    header.log_bytes > sizeof(detail->log) ||
	    header.control_bytes != sizeof(struct tb_aee_cblock11) ||
	    header.capture_epoch != trace_header->capture_epoch ||
	    memcmp(header.attempt, trace_header->attempt, sizeof(header.attempt)) ||
	    memcmp(header.build_id, trace_header->build_id, sizeof(header.build_id)))
		return false;
	if (header.version == 2) {
		/* Export raw bytes when the identity/checksum header is intact.
		 * The host independently rejects damaged controls, frames and log
		 * chunks; exportability is not a complete-record validity claim.
		 */
		expected = header.header_crc;
		header.crc = 0;
		header.header_crc = 0;
		return crc32_le(0, (u8 *)&header, sizeof(header)) == expected;
	}
	expected = header.crc;
	header.crc = 0;
	actual = crc32_le(0, (u8 *)&header, sizeof(header));
	actual = crc32_le(actual, (const u8 *)detail + sizeof(header),
			  sizeof(*detail) - sizeof(header));
	return actual == expected;
}

static int prepare_previous_report(void)
{
	struct tb_aee_trace_header header;
	struct tb_aee_cblock11 *old = previous_control;
	const struct tb_aee_trace *old_trace = previous_mini + TB_AEE_TRACE_OFFSET;
	const struct tb_aee_fault_detail *old_fault = previous_mini + TB_AEE_FAULT_OFFSET;
	const u8 *raw;
	size_t used, i, capacity = SZ_32K;
	u32 expected;
	bool valid, fault_exportable;

	memcpy(&header, &old_trace->header, sizeof(header));
	expected = header.crc;
	header.crc = 0;
	valid = !memcmp(header.magic, "TB132AEE", 8) &&
		(header.version == 1 || header.version == TB_AEE_TRACE_VERSION) &&
		header.total_size == TB_AEE_TRACE_BYTES &&
		header.slot_size == sizeof(struct tb_aee_trace_event) &&
		header.slot_count == TB_AEE_TRACE_SLOTS &&
		crc32_le(0, (u8 *)&header, sizeof(header)) == expected;
	fault_exportable = valid && fault_detail_exportable(old_fault, &header);
	if (fault_exportable)
		capacity = SZ_128K;
	previous_report = kzalloc(capacity, GFP_KERNEL);
	if (!previous_report)
		return -ENOMEM;
	used = scnprintf(previous_report, capacity,
		"\n--- TB132FU AEE PREVIOUS V1 (cached pre-initialization bytes) ---\n"
		"trace_header_valid=%u hardware_retention_proven=0 "
		"fault_cause_requires_attempt_and_ELF_match=1\n", valid);
	/* Raw independent records remain exportable even when the outer trace
	 * header is damaged. A host decoder must check their own ECC/CRC and
	 * the independently known nonce, ELF and boot epoch before using them. */
	used += scnprintf(previous_report + used, capacity - used, "shutdown_hex=");
	raw = (const u8 *)&old_trace->event[TB_AEE_SHUTDOWN_SLOT_A];
	for (i = 0; i < 2 * TB58_RECORD_BYTES; i++)
		used += scnprintf(previous_report + used, capacity - used, "%02x", raw[i]);
	used += scnprintf(previous_report + used, capacity - used, "\n");
	if (!valid)
		goto done;
	/* Bound every textual field; old firmware bytes are untrusted input. */
	used += scnprintf(previous_report + used, capacity - used,
		"attempt=%.*s build_id=%20phN capture_epoch=%016llx\ntrace_hex=",
		32, header.attempt, header.build_id, header.capture_epoch);
	raw = (const u8 *)old_trace;
	for (i = 0; i < sizeof(*old_trace); i++)
		used += scnprintf(previous_report + used, capacity - used, "%02x", raw[i]);
	valid = !memcmp(old->signature, "MRDUMP11", 8) &&
		old->machine.nr_cpus && old->machine.nr_cpus <= TB_AEE_FITTED_CPUS &&
		crc32_le(0, (u8 *)&old->machine, sizeof(old->machine)) == old->machine_crc;
	used += scnprintf(previous_report + used, capacity - used,
		"\ncontrol_valid=%u\n", valid);
	if (valid) {
		used += scnprintf(previous_report + used, capacity - used, "control_hex=");
		raw = (const u8 *)old;
		for (i = 0; i < sizeof(*old); i++)
			used += scnprintf(previous_report + used, capacity - used, "%02x", raw[i]);
		used += scnprintf(previous_report + used, capacity - used, "\n");
	}
	if (fault_exportable) {
		used += scnprintf(previous_report + used, capacity - used, "fault_hex=");
		raw = (const u8 *)old_fault;
		for (i = 0; i < sizeof(*old_fault); i++)
			used += scnprintf(previous_report + used, capacity - used, "%02x", raw[i]);
		used += scnprintf(previous_report + used, capacity - used, "\n");
	}
done:
	used += scnprintf(previous_report + used, capacity - used,
		"--- END TB132FU AEE PREVIOUS V1 ---\n");
	smp_store_release(&previous_report_bytes, used);
	return 0;
}

static void capture_fault_detail(struct pt_regs *regs, int mode, const char *message)
{
	struct tb_aee_fault_detail *detail = mini_mapping + TB_AEE_FAULT_OFFSET;
	struct tb_aee_fault_header *header = &detail->header;
	struct kmsg_dump_iter iter;
	size_t bytes = 0;
	u32 checksum;
	unsigned int i;

	/* Only the already claimed genuine fault enters here. No allocation, MMIO
	 * read, new owner, reset, task kill or printk is needed in this path.
	 */
	memset(detail, 0, sizeof(*detail));
	header->version = 2;
	header->total_size = sizeof(*detail);
	header->capture_epoch = trace->header.capture_epoch;
	header->time_ns = ktime_get_mono_fast_ns();
	header->text_base = (unsigned long)_text;
	memcpy(header->attempt, trace->header.attempt, sizeof(header->attempt));
	memcpy(header->build_id, trace->header.build_id, sizeof(header->build_id));
	header->mode = mode;
	header->cpu = raw_smp_processor_id();
	header->pid = current->pid;
	header->tgid = current->tgid;
	memcpy(header->comm, current->comm, sizeof(header->comm));
	strscpy(header->message, message ?: "kernel fault", sizeof(header->message));
	header->control_bytes = sizeof(image);
	memcpy(detail->control, &image, sizeof(image));
	if (regs)
		header->nr_frames = stack_trace_save_regs(regs, (unsigned long *)detail->frames,
						TB_AEE_FAULT_FRAMES, 0);
	else
		header->nr_frames = stack_trace_save((unsigned long *)detail->frames,
					   TB_AEE_FAULT_FRAMES, 0);
	kmsg_dump_rewind(&iter);
	if (kmsg_dump_get_buffer(&iter, true, (char *)detail->log, sizeof(detail->log), &bytes))
		header->log_bytes = bytes;
	header->control_crc = crc32_le(0, detail->control,
				     sizeof(detail->control));
	header->frames_crc = crc32_le(0, (const u8 *)detail->frames,
				    header->nr_frames * sizeof(detail->frames[0]));
	for (i = 0; i * TB_AEE_FAULT_LOG_CHUNK_BYTES < header->log_bytes; i++) {
		size_t offset = i * TB_AEE_FAULT_LOG_CHUNK_BYTES;
		size_t count = min_t(size_t, header->log_bytes - offset,
				     TB_AEE_FAULT_LOG_CHUNK_BYTES);

		header->log_crc[i] = crc32_le(0, detail->log + offset, count);
	}
	/* Header CRC binds the independent checksums to the exact fault. Its
	 * own field and the later whole-record CRC are still zero here.
	 */
	checksum = crc32_le(0, (const u8 *)"TB132FLT", 8);
	header->header_crc = crc32_le(checksum, (const u8 *)header + 8,
				    sizeof(*header) - 8);
	/* CRC the eventual magic without publishing it. A physical reset during
	 * any earlier write leaves an invalid record, never a fabricated cause.
	 */
	checksum = crc32_le(0, (const u8 *)"TB132FLT", 8);
	header->crc = crc32_le(checksum, (const u8 *)detail + 8, sizeof(*detail) - 8);
	flush_record(detail, sizeof(*detail));
	memcpy(header->magic, "TB132FLT", 8);
	flush_record(header->magic, sizeof(header->magic));
}

static void capture_fault(struct pt_regs *regs, int mode, const char *message)
{
	struct tb_aee_cpu11 *cpu_record;
	struct tb_aee_crash11 *crash = &image.crash;
	unsigned int cpu;
	u64 *ctrl;

	if (!smp_load_acquire(&capture_ready) || atomic_cmpxchg(&fault_claimed, 0, 1))
		return;
	cpu = raw_smp_processor_id();
	if (cpu >= TB_AEE_FITTED_CPUS)
		return;
	crash_setup_regs(&fault_regs, regs);
	cpu_record = &crash->cpu[cpu];
	memcpy(cpu_record->regs, fault_regs.regs, sizeof(fault_regs.regs));
	cpu_record->regs[31] = fault_regs.sp;
	cpu_record->regs[32] = fault_regs.pc;
	cpu_record->regs[33] = fault_regs.pstate;
	ctrl = cpu_record->control;
	ctrl[0] = read_sysreg(sctlr_el1);
	ctrl[3] = read_sysreg(tcr_el1);
	ctrl[6] = read_sysreg(ttbr0_el1);
	ctrl[9] = read_sysreg(ttbr1_el1);
	ctrl[10] = read_sysreg(sp_el0);
	ctrl[11] = fault_regs.sp;
	crash->fault_cpu = cpu;
	strscpy(crash->message, message ?: "kernel fault", sizeof(crash->message));
	crash->reboot_mode = mode;
	memcpy_toio(control + offsetof(struct tb_aee_cblock11, crash), crash, sizeof(*crash));
	/* Actual Linux fault classification, matching K52's SRAM ABI. */
	writel(0xaeedead2, sram + linux_offset + 4);
	mini->status[cpu].data.common.pr_pid = current->pid;
	memcpy(mini->status[cpu].data.pr_reg, cpu_record->regs, sizeof(cpu_record->regs));
	strscpy(mini->status[cpu].name, "CORE", 12);
	flush_record(&mini->status[cpu], sizeof(mini->status[cpu]));
	wmb();
	record_event(mode == 2 ? TB_AEE_REAL_PANIC : TB_AEE_REAL_OOPS,
		     fault_regs.pc, mode, false, current->comm, true);
	/* Preserve the minimal first-fault record before optional stack/log walking. */
	capture_fault_detail(regs, mode, message);
}

static int panic_capture(struct notifier_block *block, unsigned long event, void *message)
{
	capture_fault(NULL, 2, message);
	return NOTIFY_DONE;
}

static int oops_capture(struct notifier_block *block, unsigned long event, void *data)
{
	struct die_args *args = data;
	if (event == DIE_OOPS && args && args->regs && !user_mode(args->regs))
		capture_fault(args->regs, 1, "Kernel Oops");
	return NOTIFY_DONE;
}

static int orderly_shutdown(struct notifier_block *block, unsigned long event, void *data)
{
	record_event(TB_AEE_ORDERLY_SHUTDOWN, event, 0, false, data, false);
	return NOTIFY_DONE;
}

static struct notifier_block panic_block = { .notifier_call = panic_capture };
static struct notifier_block die_block = { .notifier_call = oops_capture };
static struct notifier_block reboot_block = { .notifier_call = orderly_shutdown };

static ssize_t status_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	bool ready = smp_load_acquire(&capture_ready);

	return sysfs_emit(buf, "version=1 ready=%u first_error=%d cleanup_error=%d record_prepared=%u "
		"retention_before=0x%x retention_after=0x%x sequence=%lld "
		"fault_recorded=%d capture_epoch=%016llx reset_policy=native_no_private_reset\n",
		ready, first_error, cleanup_error,
		smp_load_acquire(&record_prepared), retention_before, retention_after,
		atomic64_read(&sequence), atomic_read(&fault_claimed),
		ready ? trace->header.capture_epoch : 0);
}
static struct kobj_attribute status_attr = __ATTR_RO(status);

static ssize_t snapshot_store(struct kobject *k, struct kobj_attribute *a,
			      const char *buf, size_t count)
{
	if (!sysfs_streq(buf, "snapshot"))
		return -EINVAL;
	/* A genuine, explicitly labeled manual progress record. It neither
 * marks a fault nor touches the firmware's crash classification.
 */
	return record_event(TB_AEE_MANUAL_SNAPSHOT, 0, 0, false, "manual", false) ?
		count : -EAGAIN;
}
static struct kobj_attribute snapshot_attr = __ATTR_WO(snapshot);

static ssize_t previous_mini_read(struct file *f, struct kobject *k,
	struct bin_attribute *a, char *buf, loff_t off, size_t count)
{
	if (!previous_mini)
		return -ENODATA;
	return memory_read_from_buffer(buf, count, &off, previous_mini, TB_AEE_MINI_SIZE);
}
static ssize_t previous_control_read(struct file *f, struct kobject *k,
	struct bin_attribute *a, char *buf, loff_t off, size_t count)
{
	if (!previous_control)
		return -ENODATA;
	return memory_read_from_buffer(buf, count, &off, previous_control, TB_AEE_CB_SIZE);
}
static struct bin_attribute previous_mini_attr = {
	.attr = { .name = "previous_mini", .mode = 0400 },
	.size = TB_AEE_MINI_SIZE, .read = previous_mini_read,
};
static struct bin_attribute previous_control_attr = {
	.attr = { .name = "previous_control", .mode = 0400 },
	.size = TB_AEE_CB_SIZE, .read = previous_control_read,
};

static ssize_t current_trace_read(struct file *f, struct kobject *k,
	struct bin_attribute *a, char *buf, loff_t off, size_t count)
{
	if (!smp_load_acquire(&capture_ready))
		return -ENODATA;
	/* Concurrent records have a sequence-last commit and per-record CRC.
 * Readers must reject an interrupted/torn record, never call it a fault.
 */
	return memory_read_from_buffer(buf, count, &off, trace, sizeof(*trace));
}
static struct bin_attribute current_trace_attr = {
	.attr = { .name = "current_trace", .mode = 0400 },
	.size = TB_AEE_TRACE_BYTES, .read = current_trace_read,
};

static int __init tb_aee_capture_init(void)
{
	int ret, inverse;
	unsigned int i;

	ret = validate_fitted_tree();
	if (ret)
		goto fail;
	ret = prepare_sram();
	if (ret)
		goto fail;
	control_claim = request_mem_region(TB_AEE_CB_PA, TB_AEE_CB_SIZE, "tb132fu-aee-control");
	mini_claim = request_mem_region(TB_AEE_MINI_PA, TB_AEE_MINI_SIZE, "tb132fu-aee-mini");
	if (!control_claim || !mini_claim) { ret = -EBUSY; goto fail; }
	control = ioremap_wc(TB_AEE_CB_PA, TB_AEE_CB_SIZE);
	mini_mapping = memremap(TB_AEE_MINI_PA, TB_AEE_MINI_SIZE, MEMREMAP_WB);
	if (!control || !mini_mapping) { ret = -ENOMEM; goto fail; }
	previous_control = kmalloc(TB_AEE_CB_SIZE, GFP_KERNEL);
	previous_mini = kvmalloc(TB_AEE_MINI_SIZE, GFP_KERNEL);
	staging_mini = kvzalloc(TB_AEE_MINI_SIZE, GFP_KERNEL);
	if (!previous_control || !previous_mini || !staging_mini) { ret = -ENOMEM; goto fail; }
	memcpy_fromio(previous_control, control, TB_AEE_CB_SIZE);
	memcpy(previous_mini, mini_mapping, TB_AEE_MINI_SIZE);
	ret = prepare_previous_report();
	if (ret) goto fail;
	fill_machine();
	ret = fill_mini();
	if (ret) goto fail;
	aee_kobj = kobject_create_and_add("tb132fu_aee", kernel_kobj);
	if (!aee_kobj) { ret = -ENOMEM; goto fail; }
	ret = sysfs_create_file(aee_kobj, &status_attr.attr);
	if (ret) goto fail;
	ret = sysfs_create_file(aee_kobj, &snapshot_attr.attr);
	if (ret) goto fail;
	ret = sysfs_create_bin_file(aee_kobj, &previous_mini_attr);
	if (ret) goto fail;
	ret = sysfs_create_bin_file(aee_kobj, &previous_control_attr);
	if (ret) goto fail;
	ret = sysfs_create_bin_file(aee_kobj, &current_trace_attr);
	if (ret) goto fail;
	ret = register_trace_initcall_start(init_start, NULL);
	if (ret) goto fail;
	trace_init_registered = true;
	ret = register_trace_initcall_finish(init_finish, NULL);
	if (ret) goto fail;
	ret = register_trace_suspend_resume(system_pm, NULL);
	if (ret) goto fail;
	trace_pm_registered = true;
	ret = register_trace_notifier_run(shutdown_notifier_trace, NULL);
	if (ret) goto fail;
	trace_notifier_registered = true;
	ret = atomic_notifier_chain_register(&panic_notifier_list, &panic_block);
	if (ret) goto fail;
	fault_registered = true;
	ret = register_die_notifier(&die_block);
	if (ret) goto fail;
	die_registered = true;
	ret = register_reboot_notifier(&reboot_block);
	if (ret) goto fail;
	reboot_registered = true;
	ret = enable_retention();
	if (ret) goto fail;
	/* Publish the signature last, only after every dependency is admitted. */
	memset_io(control, 0, TB_AEE_CB_SIZE);
	memset(mini_mapping, 0, 4);
	memcpy(mini_mapping + 4, staging_mini + 4, TB_AEE_MINI_SIZE - 4);
	flush_record(mini_mapping, TB_AEE_MINI_SIZE);
	memcpy(mini_mapping, staging_mini, 4);
	flush_record(mini_mapping, 4);
	memcpy_toio(control + 8, (u8 *)&image + 8, sizeof(image) - 8);
	wmb();
	memcpy_toio(control, image.signature, 8);
	wmb();
	for (i = 0; i < sizeof(image); i += 4) {
		if (readl(control + i) == get_unaligned_le32((u8 *)&image + i))
			continue;
		/* Do not release possibly published firmware backing as healthy.
 * Zero complete signatures, not LK's 0ELF/81ELF 'already dumped' tags.
 */
		memset_io(control, 0, 8);
		memset(mini_mapping, 0, 4);
		flush_record(mini_mapping, 4);
		wmb();
		hardware_quarantined = readl(control) || readl(control + 4) ||
			READ_ONCE(*(u32 *)mini_mapping);
		ret = -EIO;
		goto fail;
	}
	mini = mini_mapping;
	trace = mini_mapping + TB_AEE_TRACE_OFFSET;
	kvfree(staging_mini); staging_mini = NULL;
	smp_store_release(&capture_ready, true);
	record_event(TB_AEE_BOOT, 0, 0, false, "capture-ready", false);
	return 0;
fail:
	first_error = first_error ?: ret;
	if (reboot_registered) unregister_reboot_notifier(&reboot_block);
	if (die_registered) unregister_die_notifier(&die_block);
	if (fault_registered) atomic_notifier_chain_unregister(&panic_notifier_list, &panic_block);
	if (trace_pm_registered) unregister_trace_suspend_resume(system_pm, NULL);
	if (trace_notifier_registered)
		unregister_trace_notifier_run(shutdown_notifier_trace, NULL);
	if (trace_init_registered) {
		unregister_trace_initcall_start(init_start, NULL);
		unregister_trace_initcall_finish(init_finish, NULL);
		trace_init_registered = false;
	}
	tracepoint_synchronize_unregister();
	if (aee_kobj) {
		sysfs_remove_bin_file(aee_kobj, &current_trace_attr);
		sysfs_remove_bin_file(aee_kobj, &previous_control_attr);
		sysfs_remove_bin_file(aee_kobj, &previous_mini_attr);
		sysfs_remove_file(aee_kobj, &status_attr.attr);
		sysfs_remove_file(aee_kobj, &snapshot_attr.attr);
		kobject_put(aee_kobj);
	}
	kvfree(staging_mini); staging_mini = NULL;
	kvfree(previous_mini); previous_mini = NULL;
	kfree(previous_control); previous_control = NULL;
	if (!hardware_quarantined) {
		if (mini_mapping) memunmap(mini_mapping);
		if (control) iounmap(control);
		if (mini_claim) release_mem_region(TB_AEE_MINI_PA, TB_AEE_MINI_SIZE);
		if (control_claim) release_mem_region(TB_AEE_CB_PA, TB_AEE_CB_SIZE);
	}
	inverse = hardware_quarantined ? 0 : restore_retention();
	if (inverse)
		cleanup_error = cleanup_error ?: inverse;
	/* Preserve the prepared record owner for the existing WDT handoff. */
	if (!record_prepared) {
		if (sram) iounmap(sram);
		if (sram_claim) release_mem_region(TB_SRAM_PA, TB_SRAM_SIZE);
	}
	kfree(previous_sram); previous_sram = NULL;
	pr_err("tb132fu-aee: capture unavailable: first=%d cleanup=%d quarantined=%u\n",
		first_error, cleanup_error, hardware_quarantined);
	return ret;
}
/* kernel_kobj is created by core_initcall. Run after it, but before ramoops'
 * postcore_initcall consumes the cached previous console and before WDT probes.
 */
core_initcall_sync(tb_aee_capture_init);

static int __init tb_aee_kernel_init_finished(void)
{
	struct tb_aee_trace_event last = {};
	unsigned long flags;

	if (trace_init_registered) {
		unregister_trace_initcall_start(init_start, NULL);
		unregister_trace_initcall_finish(init_finish, NULL);
		tracepoint_synchronize_unregister();
		trace_init_registered = false;
	}
	record_event(TB_AEE_KERNEL_INIT_FINISHED, 0, 0, false, "kernel-init-done", false);
	/* Initcall traffic may have overwritten early USB milestones. Re-emit
	 * a separately labelled summary, with its original sequence as argument.
	 * It is not a second execution or a genuine fault, and never blocks boot. */
	if (raw_spin_trylock_irqsave(&trace_lock, flags)) {
		last = last_usb_progress;
		raw_spin_unlock_irqrestore(&trace_lock, flags);
	}
	if (last.sequence)
		record_event(TB_AEE_USB_PROGRESS_SUMMARY, last.sequence, last.result,
			     last.begin, last.name, false);
	return 0;
}
late_initcall(tb_aee_kernel_init_finished);
