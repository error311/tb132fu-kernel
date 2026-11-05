// SPDX-License-Identifier: GPL-2.0
/* Fitted K52 eight-bit display LED bridge. The EDO panel owns DCS scaling. */
#include <linux/err.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

extern int mtkfb_set_backlight_level(unsigned int level,
		unsigned int panel_ext_param, unsigned int cfg_flag);
extern int mtk_drm_get_conn_obj_id_from_idx(unsigned int index, int flag);

static int tb132fu_display_brightness_set(struct led_classdev *led,
					 enum led_brightness level)
{
	if (level > 255)
		return -ERANGE;
	/* SET_BACKLIGHT_LEVEL is enum value zero in the selected V1 ABI. */
	return mtkfb_set_backlight_level(level, 0, BIT(0));
}

static int tb132fu_display_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node, *child;
	struct led_classdev *led;
	const char *label, *state;
	u32 maximum, bits;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return -ENODEV;
	node = of_find_node_by_path("/disp_leds");
	child = of_find_node_by_path("/disp_leds/backlight");
	if (!node || !child || node != dev->of_node ||
	    of_get_available_child_count(node) != 1 || child->parent != node ||
	    !of_device_is_available(child)) {
		ret = -ENODEV;
		goto put;
	}
	ret = of_property_read_string(child, "label", &label);
	if (ret || strcmp(label, "lcd-backlight") ||
	    of_property_read_u32(child, "max-brightness", &maximum) || maximum != 255 ||
	    of_property_read_u32(child, "led-bits", &bits) || bits != 8 ||
	    of_property_read_string(child, "default-state", &state) || strcmp(state, "on")) {
		ret = -EINVAL;
		goto put;
	}
	/* Provider discovery only: probe must not send a panel command. */
	if (mtk_drm_get_conn_obj_id_from_idx(0, 0) <= 0) {
		ret = -EPROBE_DEFER;
		goto put;
	}
	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led) {
		ret = -ENOMEM;
		goto put;
	}
	led->name = "lcd-backlight";
	led->max_brightness = 255;
	led->brightness = 255;
	/* Neither suspend nor unregister may blank the inherited/AOD panel. */
	led->flags = LED_RETAIN_AT_SHUTDOWN;
	led->brightness_set_blocking = tb132fu_display_brightness_set;
	ret = devm_led_classdev_register(dev, led);
put:
	of_node_put(child);
	of_node_put(node);
	return ret;
}

static const struct of_device_id tb132fu_display_led_match[] = {
	{ .compatible = "mediatek,disp-leds" }, { }
};
MODULE_DEVICE_TABLE(of, tb132fu_display_led_match);
static struct platform_driver tb132fu_display_led_driver = {
	.probe = tb132fu_display_led_probe,
	.driver = {
		.name = "tb132fu-display-led",
		.of_match_table = tb132fu_display_led_match,
	},
};
module_platform_driver(tb132fu_display_led_driver);
MODULE_LICENSE("GPL");
