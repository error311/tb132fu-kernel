/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted Lenovo MRDUMP11 wire structures, derived from MediaTek K52 headers.
 * Copyright (C) 2016 MediaTek Inc.
 * Keep this firmware ABI separate from current Linux implementation types.
 */
#ifndef __TB132FU_AEE_ABI_H
#define __TB132FU_AEE_ABI_H

#include <linux/build_bug.h>
#include <linux/elf.h>
#include <linux/elfcore.h>
#include <linux/stddef.h>
#include <linux/types.h>

#define TB_AEE_CB_PA 0x11e000
#define TB_AEE_CB_SIZE 0x2000
#define TB_AEE_MINI_PA 0x48170000
#define TB_AEE_MINI_SIZE 0x10000
#define TB_AEE_FITTED_CPUS 8
#define TB_AEE_NOTE_CPUS 16
#define TB_AEE_PHDRS 60
#define TB_AEE_MISC_NOTES 40
#define TB_AEE_MINI_HEADER_SIZE 0x4000
#define TB_AEE_NT_MISC 4095
#define TB_AEE_ENABLE_COOKIE 0x590d2ba3

struct tb_aee_ksyms11 {
	u8 tag[4];
	u32 flag, crc;
	u64 start_addr;
	u32 size, addresses_off, num_syms_off, names_off;
	u32 markers_off, token_table_off, token_index_off;
} __packed;

struct tb_aee_machdesc11 {
	u32 nr_cpus;
	u64 page_offset, high_memory;
	u64 kimage_vaddr, dram_start, dram_end;
	u64 kimage_stext, kimage_etext, kimage_stext_real, kimage_voffset;
	u64 kimage_sdata, kimage_edata;
	u64 vmalloc_start, vmalloc_end, modules_start, modules_end;
	u64 phys_offset, master_page_table, memmap, pageflags;
	u32 struct_page_size;
	u64 dfdmem_pa;
	struct tb_aee_ksyms11 kallsyms;
};

struct tb_aee_cpu11 {
	u64 regs[34];
	u64 control[14];
};

struct tb_aee_crash11 {
	s32 reboot_mode;
	u8 message[128];
	u32 fault_cpu;
	struct tb_aee_cpu11 cpu[TB_AEE_FITTED_CPUS];
};

struct tb_aee_cblock11 {
	u8 signature[8];
	struct tb_aee_machdesc11 machine;
	u32 machine_crc, enabled, output_fs_lba;
	struct tb_aee_crash11 crash;
};

struct tb_aee_psinfo11 {
	struct elf_note note;
	u8 name[12];
	struct elf_prpsinfo data;
};

struct tb_aee_prstatus11 {
	struct elf_note note;
	u8 name[12];
	struct elf_prstatus data;
};

struct tb_aee_misc_data11 { u64 vaddr, paddr, start, size; };
struct tb_aee_misc11 {
	struct elf_note note;
	u8 name[20];
	struct tb_aee_misc_data11 data;
};

struct tb_aee_mini11 {
	struct elf64_hdr header;
	struct elf64_phdr phdr[TB_AEE_PHDRS];
	struct tb_aee_psinfo11 psinfo;
	struct tb_aee_prstatus11 status[TB_AEE_NOTE_CPUS];
	struct tb_aee_misc11 misc[TB_AEE_MISC_NOTES];
};

/* Exact K52/AArch64 field placement. LK's observed first misc read is at
 * 0x48172800, independently agreeing with the 0x2800 misc offset here.
 */
static_assert(sizeof(struct tb_aee_ksyms11) == 0x30);
static_assert(sizeof(struct tb_aee_machdesc11) == 0xe0);
static_assert(offsetof(struct tb_aee_cblock11, machine_crc) == 0xe8);
static_assert(offsetof(struct tb_aee_cblock11, crash) == 0xf8);
static_assert(offsetof(struct tb_aee_cblock11, crash.cpu) == 0x180);
static_assert(sizeof(struct tb_aee_cpu11) == 0x180);
static_assert(sizeof(struct tb_aee_cblock11) == 0xd80);
static_assert(sizeof(struct tb_aee_psinfo11) == 0xa0);
static_assert(sizeof(struct tb_aee_prstatus11) == 0x1a0);
static_assert(sizeof(struct tb_aee_misc11) == 0x40);
static_assert(offsetof(struct tb_aee_mini11, psinfo) == 0xd60);
static_assert(offsetof(struct tb_aee_mini11, status) == 0xe00);
static_assert(offsetof(struct tb_aee_mini11, misc) == 0x2800);
static_assert(sizeof(struct tb_aee_mini11) == 0x3200);
static_assert(sizeof(struct tb_aee_mini11) <= TB_AEE_MINI_HEADER_SIZE);

#endif
