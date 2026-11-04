/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_PG_IDLE_H
#define _MTK_TB132FU_PG_IDLE_H

#include <linux/kconfig.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
struct device;
struct clk;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
/* Process context. No CCF callback or DDR-owner lock may enclose these calls.
 * Activity reservations precede peripheral power/clock/DMA admission. */
int mtk_tb132fu_pg_activity_get(enum mtk_tb132fu_mm_client client);
/* Logical reservation retirement only; safe under the DDR-owner lock.
 * Hardware retirement runs later in the owned work item. */
void mtk_tb132fu_pg_activity_put(enum mtk_tb132fu_mm_client client);
int mtk_tb132fu_pg_idle_arm(unsigned int active_displays);
int mtk_tb132fu_pg_idle_disarm(void);
int mtk_tb132fu_pg_display_get(bool *claimed);
int mtk_tb132fu_pg_display_put(void);
int mtk_tb132fu_pg_idle_error(void);
/* Private callback authentication for the already-drained paired MM path. */
bool mtk_tb132fu_pg_idle_scope(struct device *dev);
bool mtk_tb132fu_pg_idle_retire_ready(struct device *dev, struct clk *power);
bool mtk_tb132fu_pg_idle_mdp_off_scope(struct device *dev);
bool mtk_tb132fu_pg_idle_mdp_selected(void);
/* Nonblocking, acquire-published physical paired-PG/MM1-off observation.
 * Zero is ineligible. Wake revokes before its synchronous MM peak get; native
 * runtime PM completes the old suspend and HIGH inverse before hardware use.
 * No PG/provider lock is acquired, so the DDR-owner callback may read it.
 */
u64 mtk_tb132fu_pg_idle_parked_generation(void);
/* An optional dump never powers an island. A successful begin owns the
 * observation lock until end; refusal must skip the register reads. */
bool mtk_tb132fu_mdp_dump_begin(void);
void mtk_tb132fu_mdp_dump_end(void);
/* First MM1-off qualification excludes any prior/shared WROT SRAM use. */
int mtk_tb132fu_share_sram_claim(bool blocked);
#else
static inline int mtk_tb132fu_pg_activity_get(enum mtk_tb132fu_mm_client c) { return 0; }
static inline void mtk_tb132fu_pg_activity_put(enum mtk_tb132fu_mm_client c) { }
static inline int mtk_tb132fu_pg_idle_error(void) { return 0; }
static inline int mtk_tb132fu_pg_idle_arm(unsigned int n) { return -EOPNOTSUPP; }
static inline int mtk_tb132fu_pg_idle_disarm(void) { return 0; }
static inline int mtk_tb132fu_pg_display_get(bool *claimed)
{ if (claimed) *claimed = false; return 0; }
static inline int mtk_tb132fu_pg_display_put(void) { return 0; }
static inline bool mtk_tb132fu_pg_idle_scope(struct device *dev) { return false; }
static inline bool mtk_tb132fu_pg_idle_retire_ready(struct device *dev,
	struct clk *power) { return false; }
static inline bool mtk_tb132fu_pg_idle_mdp_off_scope(struct device *d) { return false; }
static inline bool mtk_tb132fu_pg_idle_mdp_selected(void) { return false; }
static inline u64 mtk_tb132fu_pg_idle_parked_generation(void) { return 0; }
static inline bool mtk_tb132fu_mdp_dump_begin(void) { return true; }
static inline void mtk_tb132fu_mdp_dump_end(void) { }
static inline int mtk_tb132fu_share_sram_claim(bool blocked) { return 0; }
#endif
#endif
