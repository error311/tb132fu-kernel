/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _TB132FU_MT6360_PRIVATE_H
#define _TB132FU_MT6360_PRIVATE_H
#include <linux/kconfig.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/power_supply.h>
struct i2c_client;
struct regmap;
struct tb132fu_fled;
struct tb132fu_charge_presence;
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
int tb132fu_mt6360_fled_probe(struct i2c_client *, struct regmap *, struct tb132fu_fled **);
void tb132fu_mt6360_fled_remove(struct tb132fu_fled *);
void tb132fu_mt6360_fled_shutdown(struct tb132fu_fled *);
int tb132fu_mt6360_fled_suspend(struct tb132fu_fled *);
int tb132fu_mt6360_fled_resume(struct tb132fu_fled *);
int tb132fu_mt6360_charge_control(struct tb132fu_fled *, unsigned int);
int tb132fu_mt6360_dcp_control(struct tb132fu_fled *, unsigned int);
int tb132fu_mt6360_auto_control(struct tb132fu_fled *, unsigned int);
ssize_t tb132fu_mt6360_auto_show(struct tb132fu_fled *, char *);
int tb132fu_mt6360_pps_limit(struct tb132fu_fled *, unsigned int);
ssize_t tb132fu_mt6360_pps_show(struct tb132fu_fled *, char *);
int tb132fu_mt6360_charge_property(struct tb132fu_fled *, enum power_supply_property, union power_supply_propval *);
int tb132fu_mt6360_presence(struct tb132fu_fled *, struct tb132fu_charge_presence *);
int tb132fu_mt6360_presence_recheck(struct tb132fu_fled *, const struct tb132fu_charge_presence *);
ssize_t tb132fu_mt6360_source_show(struct tb132fu_fled *, char *);
int tb132fu_mt6360_charge_limit(struct tb132fu_fled *, unsigned int);
ssize_t tb132fu_mt6360_charge_show(struct tb132fu_fled *, char *);
#else
static inline int tb132fu_mt6360_fled_probe(struct i2c_client *c, struct regmap *r,
 struct tb132fu_fled **f) { *f = NULL; return -EOPNOTSUPP; }
static inline void tb132fu_mt6360_fled_remove(struct tb132fu_fled *f) { }
static inline void tb132fu_mt6360_fled_shutdown(struct tb132fu_fled *f) { }
static inline int tb132fu_mt6360_fled_suspend(struct tb132fu_fled *f) { return 0; }
static inline int tb132fu_mt6360_fled_resume(struct tb132fu_fled *f) { return 0; }
static inline ssize_t tb132fu_mt6360_source_show(struct tb132fu_fled *f, char *b) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_auto_control(struct tb132fu_fled *f, unsigned int n) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_charge_property(struct tb132fu_fled *f, enum power_supply_property p, union power_supply_propval *v) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_presence(struct tb132fu_fled *f, struct tb132fu_charge_presence *v) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_presence_recheck(struct tb132fu_fled *f, const struct tb132fu_charge_presence *v) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_pps_limit(struct tb132fu_fled *f, unsigned int n) { return -EOPNOTSUPP; }
static inline ssize_t tb132fu_mt6360_pps_show(struct tb132fu_fled *f, char *b) { return -EOPNOTSUPP; }
static inline ssize_t tb132fu_mt6360_auto_show(struct tb132fu_fled *f, char *b) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_dcp_control(struct tb132fu_fled *f, unsigned int n) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_charge_control(struct tb132fu_fled *f, unsigned int n) { return -EOPNOTSUPP; }
static inline int tb132fu_mt6360_charge_limit(struct tb132fu_fled *f, unsigned int n) { return -EOPNOTSUPP; }
static inline ssize_t tb132fu_mt6360_charge_show(struct tb132fu_fled *f, char *b) { return -EOPNOTSUPP; }
#endif
#endif

int tb132fu_mt6360_charge_qualify(struct tb132fu_fled *);

int tb132fu_mt6360_charge_watchdog_stop(struct tb132fu_fled *);
