// SPDX-License-Identifier: GPL-2.0-only
/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2016 KYOCERA Corporation
 *
 * Sanyo (ON Semiconductor) LV5216: LCD backlight, keypad, RGB and camera LEDs.
 * The registers are write-only, so the driver keeps a copy of what it wrote.
 *
 * Register use and the brightness table come from Kyocera's leds-lv5216kc.c (KYF31,
 * Android 5.1, GPL): 0x00 powers the LED supply, 0x03 and 0x01 set the main
 * backlight current and its channels, 0x14 the ambient light sensor (kept off here).
 * The keypad backlight is switched by a GPIO while the supply is on.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/led-class-multicolor.h>
#include <linux/leds.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>

#define LV5216_REGS		0x28
#define LV5216_REG_POWER	0x00
#define LV5216_REG_MLED_CH	0x01
#define LV5216_REG_LED_EN	0x02
#define LV5216_REG_MLED_CUR	0x03
#define LV5216_REG_RGB_CUR	0x06
#define LV5216_REG_RGB_FADE	0x0c
#define LV5216_REG_RGB_CYCLE	0x0d
#define LV5216_REG_RGB_TIME	0x0e
#define LV5216_REG_SENSOR	0x14
#define LV5216_POWER_ON		0x81
#define LV5216_POWER_RGB	0x01
#define LV5216_MLED_CH_MASK	0x1f
#define LV5216_RGB_MASK		0x07
#define LV5216_CLED_MASK	0x80

enum {
	LV5216_USER_BACKLIGHT,
	LV5216_USER_KEYPAD,
	LV5216_USER_TORCH,
	LV5216_USER_RGB,
};

/* Power-on values written at probe (the stock driver's lv5216_reg_info_save) */
static const u8 lv5216_defaults[LV5216_REGS] = {
	0x00, 0x00, 0x08, 0x48, 0x00, 0x00, 0x0a, 0x08,
	0x0a, 0x1f, 0x02, 0x80, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x07, 0x07,
	0x07, 0x07, 0x1f, 0x1f, 0x1f, 0x1f, 0x1f, 0x37,
	0x47, 0x47, 0x67, 0x67, 0x67, 0x67, 0xaa, 0xb8,
};

/* Brightness 0..255 -> { reg 0x03, reg 0x01 }, the stock mled_reg03_reg01_manual */
static const u8 lv5216_mled[256][2] = {
	{ 0x00, 0x00 }, { 0x20, 0x1d }, { 0x20, 0x1d }, { 0x20, 0x1d }, { 0x20, 0x1f }, { 0x20, 0x1f }, { 0x20, 0x1f }, { 0x40, 0x1f },
	{ 0x40, 0x1f }, { 0x40, 0x1f }, { 0x60, 0x1f }, { 0x60, 0x1f }, { 0x60, 0x1f }, { 0x21, 0x1f }, { 0x21, 0x1f }, { 0x21, 0x1f },
	{ 0x41, 0x1f }, { 0x41, 0x1f }, { 0x41, 0x1f }, { 0x61, 0x1f }, { 0x61, 0x1f }, { 0x61, 0x1f }, { 0x22, 0x1f }, { 0x22, 0x1f },
	{ 0x22, 0x1f }, { 0x42, 0x1f }, { 0x42, 0x1f }, { 0x42, 0x1f }, { 0x62, 0x1f }, { 0x62, 0x1f }, { 0x62, 0x1f }, { 0x23, 0x1f },
	{ 0x23, 0x1f }, { 0x23, 0x1f }, { 0x43, 0x1f }, { 0x43, 0x1f }, { 0x43, 0x1f }, { 0x63, 0x1f }, { 0x63, 0x1f }, { 0x63, 0x1f },
	{ 0x24, 0x1f }, { 0x24, 0x1f }, { 0x24, 0x1f }, { 0x44, 0x1f }, { 0x44, 0x1f }, { 0x44, 0x1f }, { 0x64, 0x1f }, { 0x64, 0x1f },
	{ 0x64, 0x1f }, { 0x25, 0x1f }, { 0x25, 0x1f }, { 0x25, 0x1f }, { 0x45, 0x1f }, { 0x45, 0x1f }, { 0x45, 0x1f }, { 0x65, 0x1f },
	{ 0x65, 0x1f }, { 0x65, 0x1f }, { 0x26, 0x1f }, { 0x26, 0x1f }, { 0x26, 0x1f }, { 0x46, 0x1f }, { 0x46, 0x1f }, { 0x46, 0x1f },
	{ 0x66, 0x1f }, { 0x66, 0x1f }, { 0x66, 0x1f }, { 0x27, 0x1f }, { 0x27, 0x1f }, { 0x27, 0x1f }, { 0x47, 0x1f }, { 0x47, 0x1f },
	{ 0x47, 0x1f }, { 0x67, 0x1f }, { 0x67, 0x1f }, { 0x67, 0x1f }, { 0x28, 0x1f }, { 0x28, 0x1f }, { 0x28, 0x1f }, { 0x48, 0x1f },
	{ 0x48, 0x1f }, { 0x48, 0x1f }, { 0x68, 0x1f }, { 0x68, 0x1f }, { 0x68, 0x1f }, { 0x29, 0x1f }, { 0x29, 0x1f }, { 0x29, 0x1f },
	{ 0x49, 0x1f }, { 0x49, 0x1f }, { 0x49, 0x1f }, { 0x69, 0x1f }, { 0x69, 0x1f }, { 0x69, 0x1f }, { 0x2a, 0x1f }, { 0x2a, 0x1f },
	{ 0x2a, 0x1f }, { 0x4a, 0x1f }, { 0x4a, 0x1f }, { 0x4a, 0x1f }, { 0x6a, 0x1f }, { 0x6a, 0x1f }, { 0x6a, 0x1f }, { 0x2b, 0x1f },
	{ 0x2b, 0x1f }, { 0x2b, 0x1f }, { 0x4b, 0x1f }, { 0x4b, 0x1f }, { 0x4b, 0x1f }, { 0x6b, 0x1f }, { 0x6b, 0x1f }, { 0x6b, 0x1f },
	{ 0x2c, 0x1f }, { 0x2c, 0x1f }, { 0x2c, 0x1f }, { 0x4c, 0x1f }, { 0x4c, 0x1f }, { 0x4c, 0x1f }, { 0x6c, 0x1f }, { 0x6c, 0x1f },
	{ 0x6c, 0x1f }, { 0x2d, 0x1f }, { 0x2d, 0x1f }, { 0x2d, 0x1f }, { 0x4d, 0x1f }, { 0x4d, 0x1f }, { 0x4d, 0x1f }, { 0x6d, 0x1f },
	{ 0x6d, 0x1f }, { 0x6d, 0x1f }, { 0x2e, 0x1f }, { 0x2e, 0x1f }, { 0x2e, 0x1f }, { 0x4e, 0x1f }, { 0x4e, 0x1f }, { 0x4e, 0x1f },
	{ 0x6e, 0x1f }, { 0x6e, 0x1f }, { 0x6e, 0x1f }, { 0x2f, 0x1f }, { 0x2f, 0x1f }, { 0x2f, 0x1f }, { 0x4f, 0x1f }, { 0x4f, 0x1f },
	{ 0x4f, 0x1f }, { 0x6f, 0x1f }, { 0x6f, 0x1f }, { 0x6f, 0x1f }, { 0x30, 0x1f }, { 0x30, 0x1f }, { 0x30, 0x1f }, { 0x50, 0x1f },
	{ 0x50, 0x1f }, { 0x50, 0x1f }, { 0x70, 0x1f }, { 0x70, 0x1f }, { 0x70, 0x1f }, { 0x31, 0x1f }, { 0x31, 0x1f }, { 0x31, 0x1f },
	{ 0x51, 0x1f }, { 0x51, 0x1f }, { 0x51, 0x1f }, { 0x71, 0x1f }, { 0x71, 0x1f }, { 0x71, 0x1f }, { 0x32, 0x1f }, { 0x32, 0x1f },
	{ 0x32, 0x1f }, { 0x52, 0x1f }, { 0x52, 0x1f }, { 0x52, 0x1f }, { 0x72, 0x1f }, { 0x72, 0x1f }, { 0x72, 0x1f }, { 0x33, 0x1f },
	{ 0x33, 0x1f }, { 0x33, 0x1f }, { 0x53, 0x1f }, { 0x53, 0x1f }, { 0x53, 0x1f }, { 0x73, 0x1f }, { 0x73, 0x1f }, { 0x73, 0x1f },
	{ 0x34, 0x1f }, { 0x34, 0x1f }, { 0x34, 0x1f }, { 0x54, 0x1f }, { 0x54, 0x1f }, { 0x74, 0x1f }, { 0x74, 0x1f }, { 0x35, 0x1f },
	{ 0x35, 0x1f }, { 0x55, 0x1f }, { 0x55, 0x1f }, { 0x75, 0x1f }, { 0x75, 0x1f }, { 0x36, 0x1f }, { 0x36, 0x1f }, { 0x56, 0x1f },
	{ 0x56, 0x1f }, { 0x76, 0x1f }, { 0x76, 0x1f }, { 0x37, 0x1f }, { 0x37, 0x1f }, { 0x57, 0x1f }, { 0x57, 0x1f }, { 0x77, 0x1f },
	{ 0x77, 0x1f }, { 0x38, 0x1f }, { 0x38, 0x1f }, { 0x58, 0x1f }, { 0x58, 0x1f }, { 0x78, 0x1f }, { 0x78, 0x1f }, { 0x39, 0x1f },
	{ 0x39, 0x1f }, { 0x59, 0x1f }, { 0x59, 0x1f }, { 0x79, 0x1f }, { 0x79, 0x1f }, { 0x3a, 0x1f }, { 0x3a, 0x1f }, { 0x5a, 0x1f },
	{ 0x5a, 0x1f }, { 0x7a, 0x1f }, { 0x7a, 0x1f }, { 0x3b, 0x1f }, { 0x3b, 0x1f }, { 0x5b, 0x1f }, { 0x5b, 0x1f }, { 0x7b, 0x1f },
	{ 0x7b, 0x1f }, { 0x3c, 0x1f }, { 0x3c, 0x1f }, { 0x5c, 0x1f }, { 0x5c, 0x1f }, { 0x7c, 0x1f }, { 0x7c, 0x1f }, { 0x3d, 0x1f },
	{ 0x3d, 0x1f }, { 0x5d, 0x1f }, { 0x5d, 0x1f }, { 0x7d, 0x1f }, { 0x7d, 0x1f }, { 0x3e, 0x1f }, { 0x3e, 0x1f }, { 0x5e, 0x1f },
	{ 0x5e, 0x1f }, { 0x7e, 0x1f }, { 0x7e, 0x1f }, { 0x3f, 0x1f }, { 0x3f, 0x1f }, { 0x5f, 0x1f }, { 0x5f, 0x1f }, { 0x7f, 0x1f },
};

struct lv5216 {
	struct i2c_client *client;
	struct gpio_desc *keyled_gpio;
	struct led_classdev keyled;
	struct led_classdev torch;
	struct led_classdev_mc rgb;
	struct mc_subled rgb_subleds[3];
	u8 rgb_cycle;
	u8 rgb_duty;			/* Zero for steady light */
	struct mutex lock;
	unsigned long users;		/* LV5216_USER_* holding the LED supply on */
	bool rgb_on_vled;		/* RGB LED fed by the VLED boost supply */
	u8 regs[LV5216_REGS];
};

static int lv5216_write(struct lv5216 *lv, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(lv->client, reg, val);

	if (ret)
		dev_err(&lv->client->dev, "write 0x%02x to 0x%02x: %d\n", val, reg, ret);
	else
		lv->regs[reg] = val;
	return ret;
}

static int lv5216_update(struct lv5216 *lv, u8 reg, u8 mask, u8 val)
{
	return lv5216_write(lv, reg, (lv->regs[reg] & ~mask) | (val & mask));
}

/* Caller holds lock. RGB alone needs the VLED boost supply only if wired to it. */
static int lv5216_power(struct lv5216 *lv, int user, bool on)
{
	unsigned long users = lv->users;
	u8 power;
	int ret;

	if (on)
		__set_bit(user, &users);
	else
		__clear_bit(user, &users);

	if (users == BIT(LV5216_USER_RGB) && !lv->rgb_on_vled)
		power = LV5216_POWER_RGB;
	else
		power = users ? LV5216_POWER_ON : 0;

	if (power != lv->regs[LV5216_REG_POWER]) {
		ret = lv5216_write(lv, LV5216_REG_POWER, power);
		if (ret)
			return ret;
		if (power == LV5216_POWER_ON)
			usleep_range(2000, 2500);
	}
	lv->users = users;

	return 0;
}

static int lv5216_bl_update_status(struct backlight_device *bl)
{
	struct lv5216 *lv = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	int ret;

	mutex_lock(&lv->lock);
	if (level) {
		ret = lv5216_power(lv, LV5216_USER_BACKLIGHT, true);
		if (ret)
			goto out;
		ret = lv5216_write(lv, LV5216_REG_MLED_CUR, lv5216_mled[level][0]);
		if (ret)
			goto out;
		ret = lv5216_update(lv, LV5216_REG_MLED_CH, LV5216_MLED_CH_MASK,
				    lv5216_mled[level][1]);
	} else {
		ret = lv5216_update(lv, LV5216_REG_MLED_CH, LV5216_MLED_CH_MASK, 0);
		if (!ret)
			ret = lv5216_power(lv, LV5216_USER_BACKLIGHT, false);
	}
out:
	mutex_unlock(&lv->lock);

	return ret;
}

static const struct backlight_ops lv5216_bl_ops = {
	.options	= BL_CORE_SUSPENDRESUME,
	.update_status	= lv5216_bl_update_status,
};

static int lv5216_keyled_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct lv5216 *lv = container_of(cdev, struct lv5216, keyled);
	int ret;

	mutex_lock(&lv->lock);
	if (value) {
		ret = lv5216_power(lv, LV5216_USER_KEYPAD, true);
		if (ret)
			goto out;
		gpiod_set_value_cansleep(lv->keyled_gpio, 1);
	} else {
		gpiod_set_value_cansleep(lv->keyled_gpio, 0);
		ret = lv5216_power(lv, LV5216_USER_KEYPAD, false);
	}
out:
	mutex_unlock(&lv->lock);

	return ret;
}

static int lv5216_torch_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct lv5216 *lv = container_of(cdev, struct lv5216, torch);
	int ret;

	mutex_lock(&lv->lock);
	if (value) {
		ret = lv5216_power(lv, LV5216_USER_TORCH, true);
		if (ret)
			goto out;
	}

	/* Stock CLED is binary; leave the 0x09/0x0a defaults unchanged. */
	ret = lv5216_update(lv, LV5216_REG_LED_EN, LV5216_CLED_MASK,
			    value ? LV5216_CLED_MASK : 0);
	if (!ret && !value)
		ret = lv5216_power(lv, LV5216_USER_TORCH, false);
out:
	mutex_unlock(&lv->lock);

	return ret;
}

/* Keep backlight/torch usable when the optional multicolor class is absent. */
#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
/* Stock rgb_current_setting, indexed by the R/G/B enable bits. */
static const u8 lv5216_rgb_current[8][3] = {
	{ 0x00, 0x00, 0x00 },
	{ 0x05, 0x00, 0x00 },
	{ 0x00, 0x02, 0x00 },
	{ 0x03, 0x01, 0x00 },
	{ 0x00, 0x00, 0x0a },
	{ 0x03, 0x00, 0x04 },
	{ 0x00, 0x01, 0x04 },
	{ 0x02, 0x01, 0x03 },
};

/* Caller holds lock. A zero duty selects steady light, otherwise HW blink. */
static int lv5216_rgb_apply(struct lv5216 *lv, enum led_brightness brightness,
			    u8 cycle, u8 duty)
{
	u8 enabled = 0;
	int i, ret;

	led_mc_calc_color_components(&lv->rgb, brightness);
	for (i = 0; i < ARRAY_SIZE(lv->rgb_subleds); i++)
		if (lv->rgb_subleds[i].brightness)
			enabled |= BIT(i);

	if (enabled) {
		ret = lv5216_power(lv, LV5216_USER_RGB, true);
		if (ret)
			return ret;
	}

	/* Stop both steady output and the sequencer before changing its program. */
	ret = lv5216_update(lv, LV5216_REG_LED_EN, LV5216_RGB_MASK, 0);
	if (ret)
		return ret;
	ret = lv5216_write(lv, LV5216_REG_RGB_CYCLE, 0);
	if (ret)
		return ret;
	ret = lv5216_write(lv, LV5216_REG_RGB_FADE, 0);
	if (ret)
		return ret;

	if (!enabled)
		return lv5216_power(lv, LV5216_USER_RGB, false);

	for (i = 0; i < ARRAY_SIZE(lv->rgb_subleds); i++) {
		u8 cur = DIV_ROUND_CLOSEST(lv5216_rgb_current[enabled][i] *
					 lv->rgb_subleds[i].brightness, LED_FULL);

		/* Scale raw codes, never exceeding the stock setting for this mix. */
		ret = lv5216_write(lv, LV5216_REG_RGB_CUR + i, cur);
		if (ret)
			return ret;
		if (duty) {
			ret = lv5216_write(lv, LV5216_REG_RGB_TIME + 2 * i,
					   enabled & BIT(i) ? duty : 0);
			if (ret)
				return ret;
			ret = lv5216_write(lv, LV5216_REG_RGB_TIME + 2 * i + 1, 0);
			if (ret)
				return ret;
		}
	}

	if (duty)
		return lv5216_write(lv, LV5216_REG_RGB_CYCLE, 0x08 | cycle);

	return lv5216_update(lv, LV5216_REG_LED_EN, LV5216_RGB_MASK, enabled);
}

static int lv5216_rgb_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct lv5216 *lv = container_of(lcdev_to_mccdev(cdev), struct lv5216, rgb);
	int ret;

	mutex_lock(&lv->lock);
	if (!value)
		lv->rgb_duty = 0;
	ret = lv5216_rgb_apply(lv, value, lv->rgb_cycle, lv->rgb_duty);
	mutex_unlock(&lv->lock);

	return ret;
}

static int lv5216_rgb_blink_set(struct led_classdev *cdev,
			       unsigned long *delay_on, unsigned long *delay_off)
{
	static const unsigned int periods[] = { 250, 500, 1000, 2000, 4000, 8000 };
	struct lv5216 *lv = container_of(lcdev_to_mccdev(cdev), struct lv5216, rgb);
	unsigned long on = *delay_on, off = *delay_off;
	unsigned int total, duty, cycle, brightness;
	int ret;

	if (!on && !off)
		on = off = 500;

	/* Stock uses software below 1 s. Bound each input before summing on ARM32. */
	if (!on || !off || on > 8000 || off > 8000)
		goto software;
	total = on + off;
	if (total < 1000 || total > 8000)
		goto software;

	for (cycle = ARRAY_SIZE(periods) - 1; cycle > 0; cycle--)
		if (total >= periods[cycle])
			break;
	duty = clamp_val(DIV_ROUND_UP(64 * on, total), 1, 63);
	brightness = cdev->brightness ? cdev->brightness : cdev->max_brightness;

	mutex_lock(&lv->lock);
	ret = lv5216_rgb_apply(lv, brightness, cycle, duty);
	if (!ret) {
		lv->rgb_cycle = cycle;
		lv->rgb_duty = duty;
	}
	mutex_unlock(&lv->lock);
	if (ret)
		return ret;

	cdev->brightness = brightness;
	*delay_on = periods[cycle] * duty / 64;
	*delay_off = periods[cycle] - *delay_on;

	return 0;

software:
	/* The LED core will apply a steady value or toggle it in software. */
	mutex_lock(&lv->lock);
	lv->rgb_duty = 0;
	mutex_unlock(&lv->lock);
	return -EINVAL;
}
#endif

static int lv5216_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = 255,
		.brightness = 128,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct gpio_desc *reset;
	struct lv5216 *lv;
	int i, ret;

	lv = devm_kzalloc(dev, sizeof(*lv), GFP_KERNEL);
	if (!lv)
		return -ENOMEM;
	lv->client = client;
	lv->rgb_on_vled = device_property_read_bool(dev, "sanyo,rgb-led-on-vled");
	ret = devm_mutex_init(dev, &lv->lock);
	if (ret)
		return ret;

	/* The bootloader may have the backlight on: release reset without pulsing it */
	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset GPIO\n");
	usleep_range(30, 100);

	lv->keyled_gpio = devm_gpiod_get_optional(dev, "keypad-led", GPIOD_OUT_LOW);
	if (IS_ERR(lv->keyled_gpio))
		return dev_err_probe(dev, PTR_ERR(lv->keyled_gpio), "keypad LED GPIO\n");

	/* Everything but the supply to its power-on value, as the stock driver does */
	for (i = 1; i < LV5216_REGS; i++) {
		if (i == 0x04 || i == 0x05 || i == 0x15)
			continue;	/* not written by the stock driver */
		ret = lv5216_write(lv, i, lv5216_defaults[i]);
		if (ret)
			return dev_err_probe(dev, ret, "cannot initialise\n");
	}

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, lv, &lv5216_bl_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);
	ret = backlight_update_status(bl);
	if (ret)
		return ret;

	if (lv->keyled_gpio) {
		lv->keyled.name = "kyf31::kbd_backlight";
		lv->keyled.max_brightness = 1;
		lv->keyled.brightness_set_blocking = lv5216_keyled_set;
		ret = devm_led_classdev_register(dev, &lv->keyled);
		if (ret)
			return ret;
	}

	lv->torch.name = "white:" LED_FUNCTION_TORCH;
	lv->torch.color = LED_COLOR_ID_WHITE;
	lv->torch.max_brightness = 1;
	lv->torch.flags = LED_CORE_SUSPENDRESUME;
	lv->torch.brightness_set_blocking = lv5216_torch_set;
	ret = devm_led_classdev_register(dev, &lv->torch);
	if (ret)
		return ret;

#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
	lv->rgb_subleds[0].color_index = LED_COLOR_ID_RED;
	lv->rgb_subleds[1].color_index = LED_COLOR_ID_GREEN;
	lv->rgb_subleds[2].color_index = LED_COLOR_ID_BLUE;
	for (i = 0; i < ARRAY_SIZE(lv->rgb_subleds); i++)
		lv->rgb_subleds[i].intensity = LED_FULL;
	lv->rgb.num_colors = ARRAY_SIZE(lv->rgb_subleds);
	lv->rgb.subled_info = lv->rgb_subleds;
	lv->rgb.led_cdev.name = "rgb:" LED_FUNCTION_INDICATOR;
	lv->rgb.led_cdev.color = LED_COLOR_ID_RGB;
	lv->rgb.led_cdev.max_brightness = LED_FULL;
	lv->rgb.led_cdev.brightness_set_blocking = lv5216_rgb_set;
	lv->rgb.led_cdev.blink_set = lv5216_rgb_blink_set;
	ret = devm_led_classdev_multicolor_register(dev, &lv->rgb);
	if (ret)
		return ret;
#endif

	return 0;
}

static const struct of_device_id lv5216_of_match[] = {
	{ .compatible = "sanyo,lv5216" },
	{ }
};
MODULE_DEVICE_TABLE(of, lv5216_of_match);

static struct i2c_driver lv5216_driver = {
	.driver = {
		.name = "lv5216",
		.of_match_table = lv5216_of_match,
	},
	.probe = lv5216_probe,
};
module_i2c_driver(lv5216_driver);

MODULE_DESCRIPTION("Sanyo LV5216 backlight and LED driver");
MODULE_LICENSE("GPL");
