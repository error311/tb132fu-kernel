/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB132FU_NATIVE_SCREEN_H
#define _LINUX_TB132FU_NATIVE_SCREEN_H

#include <linux/init.h>
#include <linux/kconfig.h>
#include <linux/types.h>

/* Private built-in diagnostic composition, not a general DRM coexistence API.
 * Its eight native registrars have no initcalls: only the retired renderer's
 * one-shot coordinator can admit them. Source and linked-initcall gates must
 * verify that complete set before this header is admitted to an image.
 */
#define TB132FU_NATIVE_SCREEN_HANDOFF 1

enum tb132fu_native_registration {
	TB132FU_NATIVE_IOMMU,
	TB132FU_NATIVE_IOMMU_UTIL,
	TB132FU_NATIVE_IOMMU_SECURE,
	TB132FU_NATIVE_SMI_DEBUG,
	TB132FU_NATIVE_DRM,
	TB132FU_NATIVE_PANEL,
	TB132FU_NATIVE_SMI,
	TB132FU_NATIVE_CMDQ,
	TB132FU_NATIVE_COUNT,
};

/* Stable startup phase identifiers. These are bookkeeping markers, never
 * watchdog durations or permission to reset the device.
 */
enum tb132fu_native_boot_stage {
	TB132FU_NATIVE_BOOT_LAUNCH_ENTRY = 30,
	TB132FU_NATIVE_BOOT_RENDERER_RETIRED = 29,
	TB132FU_NATIVE_BOOT_BEFORE_IOMMU = 28,
	TB132FU_NATIVE_BOOT_BEFORE_IOMMU_UTIL = 27,
	TB132FU_NATIVE_BOOT_BEFORE_IOMMU_SECURE = 26,
	TB132FU_NATIVE_BOOT_BEFORE_SMI_DEBUG = 25,
	TB132FU_NATIVE_BOOT_BEFORE_SMI = 24,
	TB132FU_NATIVE_BOOT_BEFORE_PANEL = 23,
	TB132FU_NATIVE_BOOT_BEFORE_CMDQ = 22,
	TB132FU_NATIVE_BOOT_BEFORE_DRM = 21,
	TB132FU_NATIVE_BOOT_DRM_REGISTRATION = 20,
	TB132FU_NATIVE_BOOT_DRM_PROBE_DONE = 18,
	TB132FU_NATIVE_BOOT_DRM_DRIVERS_DONE = 16,
	TB132FU_NATIVE_BOOT_DRM_BIND_ENTRY = 14,
	TB132FU_NATIVE_BOOT_DRM_KMS_ENTRY = 12,
	TB132FU_NATIVE_BOOT_FIRST_ENABLE_ENTRY = 10,
	TB132FU_NATIVE_BOOT_FIRST_ENABLE_DONE = 6,
};

bool tb132fu_native_screen_registration_allowed(enum tb132fu_native_registration owner);
bool tb132fu_native_inherited_panel_ready(void);
int tb132fu_native_boot_phase(enum tb132fu_native_boot_stage stage);
int tb132fu_native_boot_complete(void);
int __init tb132fu_native_register_iommu(void);
int __init tb132fu_native_register_iommu_util(void);
int __init tb132fu_native_register_iommu_secure(void);
int __init tb132fu_native_register_smi_debug(void);
int __init tb132fu_native_register_drm(void);
int __init tb132fu_native_register_panel(void);
int __init tb132fu_native_register_smi(void);
int __init tb132fu_native_register_cmdq(void);
int __init tb132fu_native_screen_launch(void);


/* V122 private historical metadata, never permission to reopen an MMIO window.
 * Built-in permanent storage; getter copies memory only and takes no owner lock.
 * ARM64 little-endian diagnostic ABI. All fields are fixed-size values; there are no pointers.
 */
#define TB132FU_BOOTFB_VERSION 1
#define TB132FU_BOOTFB_ENDPOINTS 4
#define TB132FU_BOOTFB_WIDTH 2560
#define TB132FU_BOOTFB_HEIGHT 1536
#define TB132FU_BOOTFB_STRIDE (TB132FU_BOOTFB_WIDTH * 4)
#define TB132FU_BOOTFB_IMAGE_BYTES (TB132FU_BOOTFB_STRIDE * TB132FU_BOOTFB_HEIGHT)
#define TB132FU_BOOTFB_PREVIEW_WIDTH 160
#define TB132FU_BOOTFB_PREVIEW_HEIGHT 96
#define TB132FU_BOOTFB_PREVIEW_BYTES (160 * 96 * 4)
#define TB132FU_BOOTFB_PREVIEW_MAGIC 0x31464254U /* bytes "TBF1" */
#define TB132FU_BOOTFB_PREVIEW_RGBA 0x41424752U /* bytes "RGBA" */

enum tb132fu_bootfb_word {
	TB132FU_BOOTFB_EN, TB132FU_BOOTFB_ROI, TB132FU_BOOTFB_DATAPATH,
	TB132FU_BOOTFB_BGCLR, TB132FU_BOOTFB_SRC, TB132FU_BOOTFB_CON,
	TB132FU_BOOTFB_SIZE, TB132FU_BOOTFB_OFFSET, TB132FU_BOOTFB_PITCH_MSB,
	TB132FU_BOOTFB_PITCH, TB132FU_BOOTFB_CLIP, TB132FU_BOOTFB_RDMA,
	TB132FU_BOOTFB_CLRFMT, TB132FU_BOOTFB_WCG_EN, TB132FU_BOOTFB_WCG_SEL,
	TB132FU_BOOTFB_EXT, TB132FU_BOOTFB_SYSRAM, TB132FU_BOOTFB_BUF0,
	TB132FU_BOOTFB_BUF1, TB132FU_BOOTFB_ADDR, TB132FU_BOOTFB_SECURE,
	TB132FU_BOOTFB_DOMAIN, TB132FU_BOOTFB_WORDS,
};

struct tb132fu_bootfb_endpoint {
	u32 item;       /* original observer ID: 0,1,3,4 in this order */
	u32 layer;      /* downstream L1, upstream L0, downstream L1, upstream L0 */
	u64 base;       /* admitted component resource identity, not a mapping */
	u32 word[TB132FU_BOOTFB_WORDS];
};

struct tb132fu_bootfb_snapshot {
	u32 version;
	s32 status;     /* 0 complete/stable; negative errno means rejected */
	u32 reason;
	u32 failed_item;
	u32 failed_offset;
	u32 rounds;     /* two actual complete hardware rounds on success */
	u64 fb_base;    /* derived from matched videolfb tag/reserved-memory resource */
	u64 fb_bytes;
	struct tb132fu_bootfb_endpoint endpoint[TB132FU_BOOTFB_ENDPOINTS];
};

/* The fixed debugfs blob is published only after complete CPU copy and DMA
 * handback. It contains no pointers and cannot expose arbitrary memory offsets.
 * source_fourcc describes the admitted BGRA byte interpretation; source alpha
 * use remains explicit because selector 2 alone cannot distinguish X/ARGB.
 * image_crc32 uses crc32_le(~0, full source bytes) ^ ~0.
 */
struct tb132fu_bootfb_preview {
	u32 magic;
	u32 version;
	u32 header_bytes; /* offsetof(rgba) */
	u32 blob_bytes;
	u32 source_fourcc;
	u32 width;
	u32 height;
	u32 stride;
	u32 source_pixel_alpha;
	u32 preview_width;
	u32 preview_height;
	u32 preview_order;
	u32 image_crc32;
	u32 preview_crc32; /* crc32_le(~0, copied rgba) ^ ~0 */
	u64 source_offset;
	u64 source_bytes;
	u64 rgb_under_zero_alpha;
	u64 rgb_under_partial_alpha;
	u32 alpha_histogram[256];
	struct tb132fu_bootfb_snapshot snapshot;
	u8 rgba[TB132FU_BOOTFB_PREVIEW_BYTES];
};

struct device_node;
/* Validated bootloader allocation only; does not establish a DMA lease. */
int tb132fu_native_bootfb_range(phys_addr_t *base, size_t *bytes,
			       struct device_node **owner);

int tb132fu_native_bootfb_snapshot(struct tb132fu_bootfb_snapshot *out);

#endif
