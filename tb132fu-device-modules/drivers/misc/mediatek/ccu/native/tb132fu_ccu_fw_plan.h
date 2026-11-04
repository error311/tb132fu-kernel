/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_FW_PLAN_H
#define TB132FU_CCU_FW_PLAN_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint32_t u32;
#endif

/* K52 mt6893 and Lyriq isp6s use the same ARC32 firmware address spaces. */
#define TB132FU_CCU_CERT_BYTES 0x110U
#define TB132FU_CCU_MAX_SEGMENTS 32U
#define TB132FU_CCU_SRAM_BYTES 0x20000U
#define TB132FU_CCU_CACHE_BASE 0x10000000U
#define TB132FU_CCU_DMEM_BASE 0x80000000U

enum tb132fu_ccu_fw_target {
	TB132FU_CCU_FW_PMEM,
	TB132FU_CCU_FW_DMEM,
	TB132FU_CCU_FW_DDR,
};

struct tb132fu_ccu_fw_segment {
	u32 target;
	u32 target_offset;
	u32 file_offset;
	u32 file_bytes;
	u32 memory_bytes;
};

struct tb132fu_ccu_fw_plan {
	u32 signed_bytes;
	u32 certificate_offset;
	u32 segment_count;
	struct tb132fu_ccu_fw_segment segments[TB132FU_CCU_MAX_SEGMENTS];
};

static inline u32 tb132fu_ccu_fw_u32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) |
	       ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline unsigned int tb132fu_ccu_fw_u16(const u8 *p)
{
	return (unsigned int)p[0] | ((unsigned int)p[1] << 8);
}

/* Subtraction bounds remain valid for adversarial offsets and lengths. */
static inline int tb132fu_ccu_fw_range(size_t offset, size_t bytes, size_t limit)
{
	return offset <= limit && bytes <= limit - offset;
}

/* No writes until the whole signed image has a valid, nonoverlapping plan.
 * This parser checks structure, not authenticity. The kernel caller MUST
 * validate the donor RSA certificate before consuming any planned bytes.
 */
static inline int tb132fu_ccu_fw_plan(const u8 *data, size_t bytes,
				    size_t ddr_bytes,
				    struct tb132fu_ccu_fw_plan *plan)
{
	u32 signed_bytes, phoff, certoff;
	unsigned int phnum, i, j;
	struct tb132fu_ccu_fw_segment seg;

	if (!data || !plan || bytes < 52 + TB132FU_CCU_CERT_BYTES ||
	    bytes > (size_t)0xffffffffU || !ddr_bytes)
		return -EINVAL;
	/* ELF32, little endian, version1, executable ARC Compact2, native phdr. */
	if (data[0] != 0x7f || data[1] != 'E' || data[2] != 'L' ||
	    data[3] != 'F' || data[4] != 1 || data[5] != 1 || data[6] != 1 ||
	    tb132fu_ccu_fw_u16(data + 16) != 2 ||
	    tb132fu_ccu_fw_u16(data + 18) != 195 ||
	    tb132fu_ccu_fw_u32(data + 20) != 1 ||
	    tb132fu_ccu_fw_u16(data + 40) != 52 ||
	    tb132fu_ccu_fw_u16(data + 42) != 32)
		return -EINVAL;
	certoff = bytes - TB132FU_CCU_CERT_BYTES;
	signed_bytes = tb132fu_ccu_fw_u32(data + certoff);
	if (signed_bytes < 52 || signed_bytes > certoff ||
	    certoff - signed_bytes > 15)
		return -EINVAL;
	for (i = signed_bytes; i < certoff; i++)
		if (data[i])
			return -EINVAL;
	phoff = tb132fu_ccu_fw_u32(data + 28);
	phnum = tb132fu_ccu_fw_u16(data + 44);
	if (!phnum || phnum > TB132FU_CCU_MAX_SEGMENTS ||
	    !tb132fu_ccu_fw_range(phoff, (size_t)phnum * 32, signed_bytes))
		return -EINVAL;
	plan->segment_count = 0;
	plan->signed_bytes = signed_bytes;
	plan->certificate_offset = certoff;
	for (i = 0; i < phnum; i++) {
		const u8 *p = data + phoff + (size_t)i * 32;
		u32 da = tb132fu_ccu_fw_u32(p + 12);
		size_t target_bytes;

		if (tb132fu_ccu_fw_u32(p) != 1)
			continue;
		seg.file_offset = tb132fu_ccu_fw_u32(p + 4);
		seg.file_bytes = tb132fu_ccu_fw_u32(p + 16);
		seg.memory_bytes = tb132fu_ccu_fw_u32(p + 20);
		if (!seg.memory_bytes)
			continue;
		if (seg.file_bytes > seg.memory_bytes ||
		    !tb132fu_ccu_fw_range(seg.file_offset, seg.file_bytes,
					 signed_bytes) ||
		    ((da | seg.file_offset | seg.file_bytes | seg.memory_bytes) & 3))
			return -EINVAL;
		if (da < TB132FU_CCU_CACHE_BASE) {
			seg.target = TB132FU_CCU_FW_PMEM;
			seg.target_offset = da;
			target_bytes = TB132FU_CCU_SRAM_BYTES;
		} else if (da >= TB132FU_CCU_DMEM_BASE) {
			seg.target = TB132FU_CCU_FW_DMEM;
			seg.target_offset = da - TB132FU_CCU_DMEM_BASE;
			target_bytes = TB132FU_CCU_SRAM_BYTES;
		} else {
			seg.target = TB132FU_CCU_FW_DDR;
			seg.target_offset = da - TB132FU_CCU_CACHE_BASE;
			target_bytes = ddr_bytes;
		}
		if (!tb132fu_ccu_fw_range(seg.target_offset, seg.memory_bytes,
					 target_bytes))
			return -EINVAL;
		for (j = 0; j < plan->segment_count; j++) {
			const struct tb132fu_ccu_fw_segment *old = &plan->segments[j];

			if (old->target == seg.target &&
			    (size_t)seg.target_offset < (size_t)old->target_offset + old->memory_bytes &&
			    (size_t)old->target_offset < (size_t)seg.target_offset + seg.memory_bytes)
				return -EINVAL;
		}
		plan->segments[plan->segment_count++] = seg;
	}
	return plan->segment_count ? 0 : -EINVAL;
}
#endif
