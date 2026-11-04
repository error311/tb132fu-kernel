/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_FW_METADATA_H
#define TB132FU_CCU_FW_METADATA_H
#include "tb132fu_ccu_fw_plan.h"

#define TB132FU_CCU_METADATA_COUNT 6U
#define TB132FU_CCU_METADATA_SECTIONS 128U
#define TB132FU_CCU_METADATA_SYMBOLS 8192U

struct tb132fu_ccu_fw_metadata {
	u32 valid;
	u32 address;
	u32 sizes[TB132FU_CCU_METADATA_COUNT];
};

static inline int tb132fu_ccu_metadata_name(const u8 *data, u32 offset,
					   u32 bytes, u32 index, const char *name)
{
	size_t i = 0;

	if (index >= bytes)
		return 0;
	do {
		if (i >= bytes - index || data[(size_t)offset + index + i] != (u8)name[i])
			return 0;
	} while (name[i++]);
	return 1;
}

/* Structure alone does not prove constness: this firmware marks .rodata WA.
 * The sole allowlisted signed-payload digest below has an independently
 * verified DWARF const-u32[6] _struct_size_map. The caller MUST first verify
 * the existing K52 RSA certificate, then pass the hash of those signed bytes.
 * Unknown firmware simply has no DDR metadata; normal loading stays valid.
 */
static inline int tb132fu_ccu_fw_metadata_extract(const u8 *data, size_t bytes,
		const struct tb132fu_ccu_fw_plan *plan, const u8 digest[32],
		struct tb132fu_ccu_fw_metadata *metadata)
{
	static const u8 qualified_digest[32] = {
		0x79, 0x47, 0x81, 0x7a, 0x09, 0xc4, 0xbe, 0x5b,
		0x5c, 0x70, 0xec, 0xe2, 0x36, 0x93, 0x9f, 0x39,
		0xfe, 0xcc, 0xc4, 0x6c, 0xee, 0xb5, 0x7f, 0x60,
		0xb1, 0xb1, 0x0b, 0xa8, 0x43, 0x57, 0x72, 0xda,
	};
	struct tb132fu_ccu_fw_metadata found = { 0 };
	u32 shoff, names_offset, names_bytes, scanned = 0;
	unsigned int sections, names_index, i, j, matches = 0;
	const u8 *names;

	if (!metadata)
		return -EINVAL;
	*metadata = found;
	if (!data || !plan || !digest || bytes < 52 ||
	    plan->signed_bytes != 2660408U || plan->signed_bytes > bytes ||
	    !plan->segment_count || plan->segment_count > TB132FU_CCU_MAX_SEGMENTS)
		return -EOPNOTSUPP;
	for (i = 0; i < 32; i++)
		if (digest[i] != qualified_digest[i])
			return -EOPNOTSUPP;
	if (data[0] != 0x7f || data[1] != 'E' || data[2] != 'L' || data[3] != 'F' ||
	    data[4] != 1 || data[5] != 1 || data[6] != 1 ||
	    tb132fu_ccu_fw_u16(data + 16) != 2 ||
	    tb132fu_ccu_fw_u16(data + 18) != 195 ||
	    tb132fu_ccu_fw_u32(data + 20) != 1 ||
	    tb132fu_ccu_fw_u16(data + 40) != 52 ||
	    tb132fu_ccu_fw_u16(data + 46) != 40)
		return -EOPNOTSUPP;
	shoff = tb132fu_ccu_fw_u32(data + 32);
	sections = tb132fu_ccu_fw_u16(data + 48);
	names_index = tb132fu_ccu_fw_u16(data + 50);
	if ((shoff & 3) || !sections || sections > TB132FU_CCU_METADATA_SECTIONS ||
	    !names_index || names_index >= sections ||
	    !tb132fu_ccu_fw_range(shoff, (size_t)sections * 40, plan->signed_bytes))
		return -EOPNOTSUPP;
	names = data + shoff + (size_t)names_index * 40;
	names_offset = tb132fu_ccu_fw_u32(names + 16);
	names_bytes = tb132fu_ccu_fw_u32(names + 20);
	if (tb132fu_ccu_fw_u32(names + 4) != 3 || !names_bytes ||
	    !tb132fu_ccu_fw_range(names_offset, names_bytes, plan->signed_bytes))
		return -EOPNOTSUPP;
	for (i = 1; i < sections; i++) {
		const u8 *symtab = data + shoff + (size_t)i * 40;
		const u8 *strings;
		u32 offset, length, link, string_offset, string_bytes;

		if (tb132fu_ccu_fw_u32(symtab + 4) != 2)
			continue;
		offset = tb132fu_ccu_fw_u32(symtab + 16);
		length = tb132fu_ccu_fw_u32(symtab + 20);
		link = tb132fu_ccu_fw_u32(symtab + 24);
		if ((offset & 3) || !length || length % 16 ||
		    tb132fu_ccu_fw_u32(symtab + 36) != 16 || !link || link >= sections ||
		    !tb132fu_ccu_fw_range(offset, length, plan->signed_bytes) ||
		    length / 16 > TB132FU_CCU_METADATA_SYMBOLS - scanned)
			return -EOPNOTSUPP;
		scanned += length / 16;
		strings = data + shoff + (size_t)link * 40;
		string_offset = tb132fu_ccu_fw_u32(strings + 16);
		string_bytes = tb132fu_ccu_fw_u32(strings + 20);
		if (tb132fu_ccu_fw_u32(strings + 4) != 3 || !string_bytes ||
		    !tb132fu_ccu_fw_range(string_offset, string_bytes, plan->signed_bytes))
			return -EOPNOTSUPP;
		for (j = 0; j < length / 16; j++) {
			const u8 *symbol = data + offset + (size_t)j * 16;
			const u8 *section;
			u32 address, section_address, section_offset, section_bytes, delta;
			size_t file_offset;
			unsigned int section_index, k, load_matches = 0;

			if (!tb132fu_ccu_metadata_name(data, string_offset, string_bytes,
					 tb132fu_ccu_fw_u32(symbol), "_struct_size_map"))
				continue;
			section_index = tb132fu_ccu_fw_u16(symbol + 14);
			address = tb132fu_ccu_fw_u32(symbol + 4);
			if (++matches != 1 || (symbol[12] & 15) != 1 || symbol[13] ||
			    tb132fu_ccu_fw_u32(symbol + 8) != TB132FU_CCU_METADATA_COUNT * 4 ||
			    !section_index || section_index >= sections || (address & 3) ||
			    address < TB132FU_CCU_CACHE_BASE || address >= TB132FU_CCU_DMEM_BASE)
				return -EOPNOTSUPP;
			section = data + shoff + (size_t)section_index * 40;
			section_address = tb132fu_ccu_fw_u32(section + 12);
			section_offset = tb132fu_ccu_fw_u32(section + 16);
			section_bytes = tb132fu_ccu_fw_u32(section + 20);
			if (tb132fu_ccu_fw_u32(section + 4) != 1 ||
			    tb132fu_ccu_fw_u32(section + 8) != 3 ||
			    !tb132fu_ccu_metadata_name(data, names_offset, names_bytes,
					 tb132fu_ccu_fw_u32(section), ".rodata") ||
			    (section_address | section_offset) & 3 || address < section_address ||
			    !tb132fu_ccu_fw_range(section_offset, section_bytes, plan->signed_bytes))
				return -EOPNOTSUPP;
			delta = address - section_address;
			if (!tb132fu_ccu_fw_range(delta, TB132FU_CCU_METADATA_COUNT * 4, section_bytes))
				return -EOPNOTSUPP;
			file_offset = (size_t)section_offset + delta;
			for (k = 0; k < plan->segment_count; k++) {
				const struct tb132fu_ccu_fw_segment *seg = &plan->segments[k];
				u32 relative = address - TB132FU_CCU_CACHE_BASE;

				if (seg->target != TB132FU_CCU_FW_DDR || relative < seg->target_offset)
					continue;
				relative -= seg->target_offset;
				if (tb132fu_ccu_fw_range(relative, TB132FU_CCU_METADATA_COUNT * 4, seg->file_bytes) &&
				    tb132fu_ccu_fw_range(relative, TB132FU_CCU_METADATA_COUNT * 4, seg->memory_bytes) &&
				    tb132fu_ccu_fw_range(seg->file_offset, seg->file_bytes, plan->signed_bytes) &&
				    (size_t)seg->file_offset + relative == file_offset)
					load_matches++;
			}
			if (load_matches != 1)
				return -EOPNOTSUPP;
			found.address = address;
			for (k = 0; k < TB132FU_CCU_METADATA_COUNT; k++)
				found.sizes[k] = tb132fu_ccu_fw_u32(data + file_offset + (size_t)k * 4);
		}
	}
	if (matches != 1)
		return -EOPNOTSUPP;
	found.valid = 1;
	*metadata = found;
	return 0;
}

/* The hardware caller retains its mutex/running/poison/supplier checks. */
static inline int tb132fu_ccu_fw_metadata_read(const struct tb132fu_ccu_fw_metadata *metadata,
		int image_live, u32 address, u32 *sizes, u32 count)
{
	unsigned int i;

	if (!sizes || !count || count > TB132FU_CCU_METADATA_COUNT)
		return -EINVAL;
	if (!metadata || !image_live || metadata->valid != 1 || address != metadata->address)
		return -EOPNOTSUPP;
	for (i = 0; i < count; i++)
		sizes[i] = metadata->sizes[i];
	return 0;
}
#endif
