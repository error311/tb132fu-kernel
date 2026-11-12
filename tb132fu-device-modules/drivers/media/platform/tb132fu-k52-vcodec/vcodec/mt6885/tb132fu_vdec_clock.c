// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include "tb132fu_vdec_clock.h"

#define VDEC_FLOOR_HZ 546000000UL
/* Actual selected native descriptors: CLK_TOP_VDEC_SEL245, MAINPLL_D4=9;
 * vdec_parents[13]=mainpll_d4, CLK_CFG_14 offset0xf0 bits3:0.
 */
#define VDEC_MUX_REG 0x00f0
#define VDEC_MUX_MASK GENMASK(3, 0)
#define VDEC_546_INDEX 13
struct tb132fu_vdec_clock {
 struct device *dev, *provider;
 struct device_link *link;
 struct regmap *top;
 struct clk *sel, *target, *saved_parent, *expected_parent;
 struct tb132fu_vdec_clock_ops ops;
 struct mutex lock;
 void *floor;
 u64 generation[2];
 u32 active, saved_index, expected_index;
 unsigned long saved_rate, expected_rate;
 bool sel_exclusive, saved_exclusive, target_exclusive, prepared;
 bool changed, poisoned;
 int first_error;
};

static int poison(struct tb132fu_vdec_clock *c, int ret)
{
 if (!c->first_error)
  c->first_error = ret;
 c->poisoned = true;
 return ret;
}

static int binding(struct device *dev, unsigned int index, const char *name,
 struct device_node *top, unsigned int spec)
{
 struct of_phandle_args a;
 int ret;
 bool exact;
 ret = of_property_match_string(dev->of_node, "clock-names", name);
 if (ret < 0)
  return ret;
 if ((unsigned int)ret != index)
  return -EXDEV;
 ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", index, &a);
 if (ret)
  return ret;
 exact = a.np == top && a.args_count == 1 && a.args[0] == spec;
 of_node_put(a.np);
 return exact ? 0 : -EXDEV;
}

/* Physical selector is read independently of CCF's cached topology. Reported
 * rate remains CCF Hz, not a frequency-meter measurement or firmware lock.
 */
static int matching(struct tb132fu_vdec_clock *c, struct clk *parent,
 u32 index, unsigned long rate)
{
 u32 raw;
 int ret;
 ret = regmap_read(c->top, VDEC_MUX_REG, &raw);
 if (ret)
  return ret;
 if ((raw & VDEC_MUX_MASK) != index ||
     clk_hw_get_parent_index(__clk_get_hw(c->sel)) != index ||
     !clk_is_match(clk_get_parent(c->sel), parent) ||
     clk_get_rate(c->sel) != rate || clk_get_rate(parent) != rate)
  return -ESTALE;
 return 0;
}

/* No error-capable operation follows floor release. Its provider contract
 * retains the independent permanent bootstrap floor on success and failure.
 */
static int drop_epoch(struct tb132fu_vdec_clock *c)
{
 int ret;
 if (c->floor) {
  ret = c->ops.floor_put(&c->floor);
  if (ret || c->floor)
   return poison(c, ret ? ret : -EPROTO);
 }
 if (c->prepared) {
  clk_disable_unprepare(c->sel);
  c->prepared = false;
 }
 if (c->sel_exclusive) {
  clk_rate_exclusive_put(c->sel);
  c->sel_exclusive = false;
 }
 if (c->target_exclusive) {
  clk_rate_exclusive_put(c->target);
  c->target_exclusive = false;
 }
 if (c->saved_exclusive) {
  clk_rate_exclusive_put(c->saved_parent);
  c->saved_exclusive = false;
 }
 if (c->saved_parent) {
  clk_put(c->saved_parent);
  c->saved_parent = NULL;
 }
 c->expected_parent = NULL;
 c->changed = false;
 return 0;
}

struct tb132fu_vdec_clock *tb132fu_vdec_clock_create(struct device *dev,
 const struct tb132fu_vdec_clock_ops *ops)
{
 struct tb132fu_vdec_clock *c;
 struct device_node *top, *node;
 struct platform_device *provider;
 struct resource res;
 int ret = -EXDEV;
 bool exact;
 if (!dev || dev->bus != &platform_bus_type || !ops ||
     !ops->floor_get || !ops->floor_check ||
     !ops->floor_put || !ops->idle || !ops->retired)
  return ERR_PTR(-EINVAL);
 node = of_find_node_by_path("/vdec@16000000");
 exact = node && dev->of_node == node && node->parent == of_root &&
  !of_node_check_flag(node, OF_DYNAMIC) && of_device_is_available(node) &&
  of_device_is_compatible(node, "mediatek,mt6885-vcodec-dec");
 of_node_put(node);
 if (!exact)
  return ERR_PTR(-EXDEV);
 top = of_find_node_by_path("/syscon@10000000");
 if (!top)
  return ERR_PTR(-ENODEV);
 if (top->parent != of_root || of_node_check_flag(top, OF_DYNAMIC) ||
     !of_device_is_available(top) ||
     !of_device_is_compatible(top, "mediatek,mt6893-topckgen") ||
     of_address_to_resource(top, 0, &res) || res.start != 0x10000000 ||
     resource_size(&res) != 0x1000)
  goto put_node;
 ret = binding(dev, 3, "TB132FU_VDEC_RATE", top, 245);
 if (ret)
  goto put_node;
 ret = binding(dev, 4, "TB132FU_VDEC_546_PARENT", top, 9);
 if (ret)
  goto put_node;
 provider = of_find_device_by_node(top);
 if (!provider) { ret = -EPROBE_DEFER; goto put_node; }
 if (!device_is_bound(&provider->dev)) {
  ret = -EPROBE_DEFER;
  goto put_provider;
 }
 c = kzalloc(sizeof(*c), GFP_KERNEL);
 if (!c) { ret = -ENOMEM; goto put_provider; }
 c->top = syscon_node_to_regmap(top);
 if (IS_ERR(c->top)) { ret = PTR_ERR(c->top); goto free; }
 c->sel = clk_get(dev, "TB132FU_VDEC_RATE");
 if (IS_ERR_OR_NULL(c->sel)) {
  ret = c->sel ? PTR_ERR(c->sel) : -EPROBE_DEFER;
  goto free;
 }
 c->target = clk_get(dev, "TB132FU_VDEC_546_PARENT");
 if (IS_ERR_OR_NULL(c->target)) {
  ret = c->target ? PTR_ERR(c->target) : -EPROBE_DEFER;
  goto put_sel;
 }
 if (__clk_get_hw(c->target) !=
     clk_hw_get_parent_by_index(__clk_get_hw(c->sel), VDEC_546_INDEX)) {
  ret = -EXDEV;
  goto put_target;
 }
 c->link = device_link_add(dev, &provider->dev, DL_FLAG_STATELESS);
 if (!c->link) { ret = -ENOMEM; goto put_target; }
 get_device(dev);
 c->dev = dev;
 c->provider = &provider->dev;
 c->ops = *ops;
 mutex_init(&c->lock);
 of_node_put(top);
 return c;
put_target:
 clk_put(c->target);
put_sel:
 clk_put(c->sel);
free:
 kfree(c);
put_provider:
 put_device(&provider->dev);
put_node:
 of_node_put(top);
 return ERR_PTR(ret);
}

int tb132fu_vdec_clock_get_observed(struct tb132fu_vdec_clock *c,
 unsigned int engine, u64 generation, bool *preacquisition_busy)
{
 struct clk *parent;
 int ret, inverse, index;
 bool observation_busy = false;
 if (preacquisition_busy) *preacquisition_busy = false;
 if (!c || engine >= 2 || !generation)
  return -EINVAL;
 mutex_lock(&c->lock);
 if (c->poisoned || (c->active & BIT(engine))) {
  ret = c->poisoned ? -EUCLEAN : -EBUSY;
  goto out;
 }
 if (c->active) {
  ret = c->ops.floor_check(c->floor);
  if (!ret)
   ret = matching(c, c->expected_parent, c->expected_index, c->expected_rate);
  if (ret) { poison(c, ret); goto out; }
  goto admit;
 }
 ret = c->ops.idle(c->dev, &observation_busy);
 if (ret) {
  if (ret == -EBUSY && observation_busy && preacquisition_busy)
   *preacquisition_busy = true;
  goto out;
 }
 ret = c->ops.floor_get(c->dev, &c->floor);
 if (ret) {
  if (c->floor)
   poison(c, ret);
  goto out;
 }
 if (IS_ERR_OR_NULL(c->floor)) { ret = poison(c, -EPROTO); goto out; }
 ret = c->ops.floor_check(c->floor);
 if (ret)
  goto clean;
 ret = clk_rate_exclusive_get(c->sel);
 if (ret)
  goto clean;
 c->sel_exclusive = true;
 parent = clk_get_parent(c->sel);
 if (IS_ERR_OR_NULL(parent)) { ret = -ENODEV; goto clean; }
 c->saved_parent = clk_hw_get_clk(__clk_get_hw(parent), "tb132fu-vdec-saved-parent");
 if (IS_ERR_OR_NULL(c->saved_parent)) {
  ret = c->saved_parent ? PTR_ERR(c->saved_parent) : -ENODEV;
  c->saved_parent = NULL;
  goto clean;
 }
 ret = clk_rate_exclusive_get(c->saved_parent);
 if (ret)
  goto clean;
 c->saved_exclusive = true;
 index = clk_hw_get_parent_index(__clk_get_hw(c->sel));
 if (index < 0) { ret = index; goto clean; }
 c->saved_index = index;
 c->saved_rate = clk_get_rate(c->sel);
 if (!c->saved_rate) { ret = -ENODATA; goto clean; }
 ret = matching(c, c->saved_parent, c->saved_index, c->saved_rate);
 if (ret) { poison(c, ret); goto out; }
 c->expected_parent = c->saved_parent;
 c->expected_index = c->saved_index;
 c->expected_rate = c->saved_rate;
 if (c->saved_rate < VDEC_FLOOR_HZ) {
  ret = clk_rate_exclusive_get(c->target);
  if (ret)
   goto clean;
  c->target_exclusive = true;
  if (clk_get_rate(c->target) != VDEC_FLOOR_HZ) { ret = -ERANGE; goto clean; }
 }
 ret = clk_prepare_enable(c->sel);
 if (ret)
  goto clean;
 c->prepared = true;
 if (c->saved_rate < VDEC_FLOOR_HZ) {
  ret = clk_set_parent(c->sel, c->target);
  if (ret) {
   /* A failed provider may have partially changed hardware. Only an
    * independently unchanged selector/topology/rate permits clean inverse.
    */
   if (matching(c, c->saved_parent, c->saved_index, c->saved_rate)) {
    poison(c, ret);
    goto out;
   }
   goto clean;
  }
  c->changed = true;
  c->expected_parent = c->target;
  c->expected_index = VDEC_546_INDEX;
  c->expected_rate = VDEC_FLOOR_HZ;
 }
 ret = matching(c, c->expected_parent, c->expected_index, c->expected_rate);
 if (!ret)
  ret = c->ops.floor_check(c->floor);
 if (ret) { poison(c, ret); goto out; }
admit:
 c->generation[engine] = generation;
 c->active |= BIT(engine); /* one shared epoch, at most CORE+LAT references */
 ret = 0;
 goto out;
clean:
 if (!c->first_error)
  c->first_error = ret;
 inverse = drop_epoch(c);
 if (inverse)
  ret = inverse;
out:
 mutex_unlock(&c->lock);
 return ret;
}

int tb132fu_vdec_clock_get(struct tb132fu_vdec_clock *c,
 unsigned int engine, u64 generation)
{
 return tb132fu_vdec_clock_get_observed(c, engine, generation, NULL);
}

static int clock_ready(struct tb132fu_vdec_clock *c,
 u32 engines, u64 generation, bool held)
{
 unsigned int engine;
 int ret = 0;
 if (!c || !engines || (engines & ~3U) || !generation) return -EINVAL;
 mutex_lock(&c->lock);
 if (c->poisoned) { ret = -EUCLEAN; goto out; }
 if ((c->active & engines) != engines) { ret = -ESTALE; goto out; }
 for (engine = 0; engine < 2; engine++)
  if ((engines & BIT(engine)) && c->generation[engine] != generation) {
   ret = -ESTALE; goto out;
  }
 if (held && (!c->prepared || !c->sel_exclusive || !c->saved_exclusive ||
     !c->floor || !c->saved_parent || !c->expected_parent ||
     (c->changed && !c->target_exclusive))) {
  ret = -EUCLEAN; poison(c, ret); goto out;
 }
 ret = held && c->ops.floor_check_held ?
  c->ops.floor_check_held(c->floor) : c->ops.floor_check(c->floor);
 if (!ret) ret = matching(c, c->expected_parent, c->expected_index, c->expected_rate);
 if (ret) poison(c, ret);
out:
 mutex_unlock(&c->lock);
 return ret;
}
int tb132fu_vdec_clock_ready(struct tb132fu_vdec_clock *c,
 u32 engines, u64 generation)
{
 return clock_ready(c, engines, generation, false);
}
int tb132fu_vdec_clock_ready_held(struct tb132fu_vdec_clock *c,
 u32 engines, u64 generation)
{
 return clock_ready(c, engines, generation, true);
}

int tb132fu_vdec_clock_put_observed(struct tb132fu_vdec_clock *c,
 unsigned int engine, u64 generation, bool *preinverse_busy)
{
 int ret;
 bool callback_busy = false;
 if (preinverse_busy) *preinverse_busy = false;
 if (!c || engine >= 2 || !generation)
  return -EINVAL;
 mutex_lock(&c->lock);
 if (!(c->active & BIT(engine)) || c->generation[engine] != generation) {
  ret = -ESTALE;
  goto out;
 }
 ret = c->ops.retired(c->dev, engine, generation,
                      preinverse_busy ? &callback_busy : NULL);
 if (ret) {
  if (ret == -EBUSY && callback_busy && preinverse_busy && !c->poisoned)
   *preinverse_busy = true;
  goto out; /* This engine/context reference remains owned. */
 }
 if (c->poisoned) { ret = -EUCLEAN; goto out; }
 ret = c->ops.floor_check(c->floor);
 if (!ret)
  ret = matching(c, c->expected_parent, c->expected_index, c->expected_rate);
 if (ret) { poison(c, ret); goto out; }
 if (c->active != BIT(engine))
  goto retired;
 /* Both engines now authenticated retired; no parent switch on first put. */
 if (c->changed) {
  ret = clk_set_parent(c->sel, c->saved_parent);
  if (ret) { poison(c, ret); goto out; }
  ret = matching(c, c->saved_parent, c->saved_index, c->saved_rate);
  if (ret) { poison(c, ret); goto out; }
 }
 ret = c->ops.floor_check(c->floor);
 if (ret) { poison(c, ret); goto out; }
 ret = drop_epoch(c);
 if (ret)
  goto out;
retired:
 c->active &= ~BIT(engine);
 c->generation[engine] = 0;
 ret = 0;
out:
 mutex_unlock(&c->lock);
 return ret;
}
int tb132fu_vdec_clock_put(struct tb132fu_vdec_clock *c,
 unsigned int engine, u64 generation)
{
 return tb132fu_vdec_clock_put_observed(c, engine, generation, NULL);
}

int tb132fu_vdec_clock_destroy(struct tb132fu_vdec_clock *c)
{
 if (!c)
  return -EINVAL;
 mutex_lock(&c->lock);
 if (c->poisoned || c->active || c->floor || c->sel_exclusive ||
     c->saved_exclusive || c->target_exclusive || c->prepared || c->saved_parent) {
  mutex_unlock(&c->lock);
  return -EBUSY;
 }
 device_link_del(c->link);
 clk_put(c->target);
 clk_put(c->sel);
 put_device(c->provider);
 put_device(c->dev);
 mutex_unlock(&c->lock);
 kfree(c);
 return 0;
}
