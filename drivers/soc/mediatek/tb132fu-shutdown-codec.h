/* SPDX-License-Identifier: GPL-2.0-only */
/* Independent latest-shutdown record codec; no allocation, locks or MMIO. */
#ifndef TB132FU_SHUTDOWN_CODEC_H
#define TB132FU_SHUTDOWN_CODEC_H

#ifdef __KERNEL__
#include <linux/crc32.h>
#include <linux/string.h>
#include <linux/types.h>
typedef u8 tb58_u8;
typedef u32 tb58_u32;
typedef u64 tb58_u64;
#else
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t tb58_u8;
typedef uint32_t tb58_u32;
typedef uint64_t tb58_u64;
#endif

#define TB58_RECORD_BYTES 192U
#define TB58_PAYLOAD_BYTES 160U
#define TB58_WORDS 20U
#define TB58_CRC_OFFSET 152U
#define TB58_PARITY_OFFSET 160U
#define TB58_RESERVED_OFFSET 180U
#define TB58_COMMIT_OFFSET 184U
#define TB58_VERSION 1U
#define TB58_CPUS 8U
#define TB58_TRACE_VERSION 2U
#define TB58_ORDINARY_TRACE_SLOTS 53U
#define TB58_SLOT_A_MINI_OFFSET 0xfe40U
#define TB58_SLOT_B_MINI_OFFSET 0xff00U

#if TB58_WORDS * 8U != TB58_PAYLOAD_BYTES || \
    TB58_PARITY_OFFSET + TB58_WORDS != TB58_RESERVED_OFFSET || \
    TB58_COMMIT_OFFSET + 8U != TB58_RECORD_BYTES || \
    TB58_SLOT_A_MINI_OFFSET + TB58_RECORD_BYTES != TB58_SLOT_B_MINI_OFFSET || \
    TB58_SLOT_B_MINI_OFFSET + TB58_RECORD_BYTES != 0xffc0U
#error "shutdown proposal wire layout does not fit its reserved slots"
#endif

enum tb58_result {
    TB58_OK = 0,
    TB58_BAD_ARGUMENT = -1,
    TB58_BAD_COMMIT = -2,
    TB58_UNCORRECTABLE = -3,
    TB58_BAD_CRC = -4,
    TB58_BAD_FIELDS = -5,
    TB58_WRONG_IDENTITY = -6,
};

/* Logical fields, NOT a wire struct: serialize explicitly as little endian. */
struct tb58_fields {
    tb58_u8 nonce[32];
    tb58_u8 build_id[20];
    tb58_u32 stage;
    tb58_u64 epoch, sequence, time_ns, callback;
    tb58_u32 pid, cpu, begin;
    tb58_u8 device_name[24], driver_name[16];
    tb58_u32 flags; /* Version 1 currently defines no flags: must be zero. */
};

struct tb58_expected {
    const tb58_u8 *nonce; /* Exactly 32 lower-case hexadecimal ASCII bytes. */
    const tb58_u8 *build_id; /* Exactly 20 bytes; supplied by trusted caller. */
    tb58_u64 epoch;
    const tb58_u32 *stages; /* Explicit valid hook-stage allowlist. */
    size_t nr_stages;
};

struct tb58_corrections {
    unsigned int data_bits, parity_bits, words;
};

static inline tb58_u32 tb58_get32(const tb58_u8 *p)
{
    return (tb58_u32)p[0] | ((tb58_u32)p[1] << 8) |
           ((tb58_u32)p[2] << 16) | ((tb58_u32)p[3] << 24);
}

static inline tb58_u64 tb58_get64(const tb58_u8 *p)
{
    return (tb58_u64)tb58_get32(p) | ((tb58_u64)tb58_get32(p + 4) << 32);
}

static inline void tb58_put32(tb58_u8 *p, tb58_u32 v)
{
    unsigned int i;
    for (i = 0; i < 4; ++i) p[i] = (tb58_u8)(v >> (8U * i));
}

static inline void tb58_put64(tb58_u8 *p, tb58_u64 v)
{
    tb58_put32(p, (tb58_u32)v);
    tb58_put32(p + 4, (tb58_u32)(v >> 32));
}

static inline unsigned int tb58_parity64(tb58_u64 v)
{
    v ^= v >> 32;
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return (unsigned int)v & 1U;
}

/* Code positions 1..71: parity at 1,2,4,8,16,32,64; data LSB first.
 * Stored parity bits 0..6 correspond to those positions. Bit 7 is overall
 * even parity of all 72 code bits, including the seven position parities.
 */
static inline tb58_u8 tb58_ecc_encode(tb58_u64 data)
{
    unsigned int position, bit = 0, positions = 0;
    for (position = 1; position <= 71; ++position) {
        if (!(position & (position - 1U))) continue;
        if ((data >> bit) & 1U) positions ^= position;
        ++bit;
    }
    return (tb58_u8)(positions | ((tb58_parity64(data) ^
                    tb58_parity64(positions)) << 7));
}

/* Correct at most one bit in ONE 72-bit word. Never alters the input record.
 * All two-bit errors in a word are detected. Three or more errors can be
 * misclassified by SECDED: the independent payload CRC must still validate.
 */
static inline int tb58_ecc_decode(tb58_u64 *data, tb58_u8 parity,
                                  struct tb58_corrections *counts)
{
    unsigned int syndrome = (tb58_ecc_encode(*data) ^ parity) & 0x7fU;
    unsigned int odd = tb58_parity64(*data) ^ tb58_parity64(parity);
    unsigned int position, bit;

    if (!syndrome && !odd) return TB58_OK;
    if (!odd || syndrome > 71U) return TB58_UNCORRECTABLE;
    if (!syndrome) {
        parity ^= 0x80U;
        ++counts->parity_bits;
    } else if (!(syndrome & (syndrome - 1U))) {
        for (bit = 0; (1U << bit) != syndrome; ++bit) { }
        parity ^= (tb58_u8)(1U << bit);
        ++counts->parity_bits;
    } else {
        bit = 0;
        for (position = 1; position <= 71; ++position) {
            if (!(position & (position - 1U))) continue;
            if (position == syndrome) break;
            ++bit;
        }
        if (position > 71 || bit >= 64) return TB58_UNCORRECTABLE;
        *data ^= (tb58_u64)1 << bit;
        ++counts->data_bits;
    }
    ++counts->words;
    return tb58_ecc_encode(*data) == parity ? TB58_OK : TB58_UNCORRECTABLE;
}

/* Identical convention to Linux crc32_le(0, bytes, length). */
static inline tb58_u32 tb58_crc(const tb58_u8 *p, size_t length)
{
#ifdef __KERNEL__
    return crc32_le(0, p, length);
#else
    tb58_u32 crc = 0;
    size_t i;
    unsigned int bit;
    for (i = 0; i < length; ++i) {
        crc ^= p[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
    }
    return crc;
#endif
}

static inline int tb58_nonce_valid(const tb58_u8 *nonce)
{
    unsigned int i;
    if (!nonce) return 0;
    for (i = 0; i < 32; ++i)
        if (!((nonce[i] >= '0' && nonce[i] <= '9') ||
              (nonce[i] >= 'a' && nonce[i] <= 'f'))) return 0;
    return 1;
}

static inline int tb58_stage_valid(tb58_u32 stage, const tb58_u32 *stages, size_t n)
{
    size_t i;
    if (!stage || !stages || !n) return 0;
    for (i = 0; i < n; ++i) if (stage == stages[i]) return 1;
    return 0;
}

/* Builds a COMPLETE STAGING image, including its eventual magic.
 * The caller must invalidate/flush the destination commit, publish/flush bytes
 * 0..183, then publish/flush the eight magic bytes LAST. This function performs
 * no persistent store or cache operation. out and fields must not overlap.
 */
static inline int tb58_encode(tb58_u8 out[TB58_RECORD_BYTES],
                               const struct tb58_fields *fields,
                               const tb58_u32 *stages, size_t nr_stages)
{
    unsigned int i;
    if (!out || !fields || !tb58_nonce_valid(fields->nonce) ||
        !tb58_stage_valid(fields->stage, stages, nr_stages) ||
        fields->cpu >= TB58_CPUS || fields->begin > 1 ||
        !fields->sequence || fields->flags) return TB58_BAD_ARGUMENT;
    memset(out, 0, TB58_RECORD_BYTES);
    tb58_put32(out, TB58_VERSION);
    tb58_put32(out + 4, TB58_RECORD_BYTES);
    memcpy(out + 8, fields->nonce, 32);
    memcpy(out + 40, fields->build_id, 20);
    tb58_put32(out + 60, fields->stage);
    tb58_put64(out + 64, fields->epoch);
    tb58_put64(out + 72, fields->sequence);
    tb58_put64(out + 80, fields->time_ns);
    tb58_put64(out + 88, fields->callback);
    tb58_put32(out + 96, fields->pid);
    tb58_put32(out + 100, fields->cpu);
    tb58_put32(out + 104, fields->begin);
    memcpy(out + 112, fields->device_name, 24);
    memcpy(out + 136, fields->driver_name, 16);
    tb58_put32(out + 156, fields->flags);
    tb58_put32(out + TB58_CRC_OFFSET, tb58_crc(out, TB58_PAYLOAD_BYTES));
    for (i = 0; i < TB58_WORDS; ++i)
        out[TB58_PARITY_OFFSET + i] = tb58_ecc_encode(tb58_get64(out + i * 8U));
    memcpy(out + TB58_COMMIT_OFFSET, "TB13SHDN", 8);
    return TB58_OK;
}

/* Fields are returned ONLY after correction, CRC, bounds and exact identity.
 * counts may report corrections before a later rejection. fields/counts must
 * not alias raw. No original bytes are overwritten, and no field from a
 * rejected record is trusted.
 */
static inline int tb58_decode(const tb58_u8 raw[TB58_RECORD_BYTES],
                               const struct tb58_expected *expected,
                               struct tb58_fields *fields,
                               struct tb58_corrections *counts)
{
    tb58_u8 payload[TB58_PAYLOAD_BYTES], checked[TB58_PAYLOAD_BYTES];
    struct tb58_corrections local = {0, 0, 0};
    tb58_u64 word;
    unsigned int i;
    int result;

    if (counts) *counts = local;
    if (!raw || !expected || !fields || !tb58_nonce_valid(expected->nonce) ||
        !expected->build_id || !expected->stages || !expected->nr_stages)
        return TB58_BAD_ARGUMENT;
    if (memcmp(raw + TB58_COMMIT_OFFSET, "TB13SHDN", 8)) return TB58_BAD_COMMIT;
    if (tb58_get32(raw + TB58_RESERVED_OFFSET)) return TB58_BAD_FIELDS;
    memcpy(payload, raw, sizeof(payload));
    for (i = 0; i < TB58_WORDS; ++i) {
        word = tb58_get64(payload + i * 8U);
        result = tb58_ecc_decode(&word, raw[TB58_PARITY_OFFSET + i], &local);
        if (counts) *counts = local;
        if (result) return result;
        tb58_put64(payload + i * 8U, word);
    }
    memcpy(checked, payload, sizeof(checked));
    tb58_put32(checked + TB58_CRC_OFFSET, 0);
    if (tb58_crc(checked, sizeof(checked)) != tb58_get32(payload + TB58_CRC_OFFSET))
        return TB58_BAD_CRC;
    if (tb58_get32(payload) != TB58_VERSION ||
        tb58_get32(payload + 4) != TB58_RECORD_BYTES ||
        !tb58_nonce_valid(payload + 8) ||
        !tb58_stage_valid(tb58_get32(payload + 60), expected->stages,
                          expected->nr_stages) ||
        tb58_get32(payload + 100) >= TB58_CPUS ||
        tb58_get32(payload + 104) > 1 || tb58_get32(payload + 108) ||
        !tb58_get64(payload + 72) || tb58_get32(payload + 156))
        return TB58_BAD_FIELDS;
    if (memcmp(payload + 8, expected->nonce, 32) ||
        memcmp(payload + 40, expected->build_id, 20) ||
        tb58_get64(payload + 64) != expected->epoch) return TB58_WRONG_IDENTITY;
    memset(fields, 0, sizeof(*fields));
    memcpy(fields->nonce, payload + 8, 32);
    memcpy(fields->build_id, payload + 40, 20);
    fields->stage = tb58_get32(payload + 60);
    fields->epoch = tb58_get64(payload + 64);
    fields->sequence = tb58_get64(payload + 72);
    fields->time_ns = tb58_get64(payload + 80);
    fields->callback = tb58_get64(payload + 88);
    fields->pid = tb58_get32(payload + 96);
    fields->cpu = tb58_get32(payload + 100);
    fields->begin = tb58_get32(payload + 104);
    memcpy(fields->device_name, payload + 112, 24);
    memcpy(fields->driver_name, payload + 136, 16);
    fields->flags = tb58_get32(payload + 156);
    return TB58_OK;
}

#endif /* TB132FU_SHUTDOWN_CODEC_H */
