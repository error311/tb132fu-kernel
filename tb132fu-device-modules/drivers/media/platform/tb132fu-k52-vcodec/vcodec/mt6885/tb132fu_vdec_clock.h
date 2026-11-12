/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_CLOCK_H
#define TB132FU_VDEC_CLOCK_H
#include <linux/types.h>
struct device;
struct tb132fu_vdec_clock;
/* REQUIRED real provider integrations, not implemented by this helper.
 * Builtin callbacks and cookie backing outlive create/destroy and quarantine.
 * floor_get must require committed bootstrap (not its old read-only arm).
 * floor_put releases this reference ONLY, never the permanent rail/DDR floor.
 * A failure with a non-NULL cookie retains ownership; success clears it.
 * Caller holds native owner lock before our lock; callbacks must not reverse
 * that order or reacquire that same native lock. retired authenticates the
 * actual generation's stopped DMA/IRQ/firmware state; it is not a user bool.
 */
struct tb132fu_vdec_clock_ops {
 int (*floor_get)(struct device *dev, void **cookie);
 int (*floor_check)(void *cookie);
 int (*floor_put)(void **cookie);
 /* First acquisition/reparent requires the entire decoder cohort idle. */
 int (*idle)(struct device *dev, bool *observation_busy);
 int (*retired)(struct device *dev, unsigned int engine, u64 generation,
  bool *observation_busy);
 /* Optional narrower normal-floor identity admission for a producer that
  * already pins an admitted job. Live electrical/policy checks stay real. */
 int (*floor_check_held)(void *cookie);
};
struct tb132fu_vdec_clock *tb132fu_vdec_clock_create(struct device *dev,
 const struct tb132fu_vdec_clock_ops *ops);
int tb132fu_vdec_clock_get(struct tb132fu_vdec_clock *clock,
 unsigned int engine, u64 generation);
/* Reports only idle-observation contention before floor/clock acquisition.
 * All physical/provider and partially mutated failures remain unclassified.
 */
int tb132fu_vdec_clock_get_observed(struct tb132fu_vdec_clock *clock,
 unsigned int engine, u64 generation, bool *preacquisition_busy);
/* Sleepable pre-submission readback, outside CCF/SMI callbacks. Authenticates
 * retained engine generations, real floor and selector/topology/rate. */
int tb132fu_vdec_clock_ready(struct tb132fu_vdec_clock *clock,
 u32 engines, u64 generation);
int tb132fu_vdec_clock_ready_held(struct tb132fu_vdec_clock *clock,
 u32 engines, u64 generation);
int tb132fu_vdec_clock_put(struct tb132fu_vdec_clock *clock,
 unsigned int engine, u64 generation);
/* Retry authority covers only callback lock refusal before any inverse. */
int tb132fu_vdec_clock_put_observed(struct tb132fu_vdec_clock *clock,
 unsigned int engine, u64 generation, bool *preinverse_busy);
/* Destroy refuses poisoned/retained/active state; caller retains backing. */
int tb132fu_vdec_clock_destroy(struct tb132fu_vdec_clock *clock);
#endif
