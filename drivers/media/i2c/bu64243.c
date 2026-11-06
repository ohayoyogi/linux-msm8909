// SPDX-License-Identifier: GPL-2.0
/*
 * ROHM BU64243GWZ voice coil motor (lens focus) driver.
 *
 * Register layout from ROHM's public data sheet (TSZ02201-0H2H0B600620-1-2 Rev.001).
 * Every write is a 16-bit word, most significant byte first: PS (operate), EN (drive the
 * output), three register address bits, M (the chip's own ringing control) and ten data
 * bits. Register 0 is the output current, 0 to 130 mA, which moves the lens.
 *
 * The chip's ringing control (ISRC) has to be told the resonance and the starting currents
 * of the actuator, which nobody publishes for this module. It is left off (M = 0), and the
 * driver moves the lens so that it does not ring, whatever the resonance: see
 * bu64243_move().
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>

#define BU64243_MAX_FOCUS_POS	1023
#define BU64243_PS		BIT(15)
#define BU64243_EN		BIT(14)
/* The data sheet asks for 15 us from power to the first word; the rest is for the supply. */
#define BU64243_POWER_DELAY_US	2000

/*
 * A move is two averages in a row, over 20 ms and 13 ms, of the jump that it replaces. An
 * average over a time T takes out a resonance at 1/T and its multiples and weakens the rest
 * to 1 / (pi * f * T) or less. The data sheet gives 50 to 150 Hz for the actuators that the
 * chip is for. By calculation, at most 4 % of the ringing of a jump is left at any of them
 * after these two, 12 % with steps of whole codes that come up to 0.4 ms late.
 */
#define BU64243_LONG_MS		20
#define BU64243_SHORT_MS	13
#define BU64243_MOVE_MS		(BU64243_LONG_MS + BU64243_SHORT_MS - 1)
/* Too short a way to ring visibly */
#define BU64243_JUMP		4

struct bu64243 {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct regulator_bulk_data supplies[2];
	struct v4l2_ctrl *focus;
	u16 pos;	/* where the lens is */
};

static inline struct bu64243 *sd_to_bu64243(struct v4l2_subdev *sd)
{
	return container_of(sd, struct bu64243, sd);
}

static int bu64243_set_position(struct bu64243 *bu, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&bu->sd);
	u16 word = BU64243_PS | BU64243_EN | pos;
	u8 buf[2] = { word >> 8, word & 0xff };
	int ret = i2c_master_send(client, buf, sizeof(buf));

	if (ret != sizeof(buf))
		return ret < 0 ? ret : -EIO;
	bu->pos = pos;
	return 0;
}

/* Take the lens to pos without making it ring; returns when it is there. */
static int bu64243_move(struct bu64243 *bu, u16 pos)
{
	int from = bu->pos, way = pos - from, done = 0, ms, ret;
	ktime_t start = ktime_get();

	if (abs(way) <= BU64243_JUMP)
		return bu64243_set_position(bu, pos);

	for (ms = 1; ms <= BU64243_MOVE_MS; ms++) {
		s64 early = ms * USEC_PER_MSEC - ktime_us_delta(ktime_get(), start);

		if (early > 0)
			usleep_range(early, early + 100);
		/* the speed: up during the short average, level, and down again */
		done += min3(ms, BU64243_SHORT_MS, BU64243_MOVE_MS + 1 - ms);
		ret = bu64243_set_position(bu, from + way * done /
					       (BU64243_LONG_MS * BU64243_SHORT_MS));
		if (ret)
			return ret;
	}
	return 0;
}

static int bu64243_power_up(struct bu64243 *bu)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(bu->supplies), bu->supplies);
	if (ret)
		return ret;
	usleep_range(BU64243_POWER_DELAY_US, BU64243_POWER_DELAY_US + 100);

	/* At rest, where the lens is without power; also shows that the chip answers. */
	ret = bu64243_set_position(bu, 0);
	if (ret)
		regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
	return ret;
}

static int bu64243_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bu64243 *bu = container_of(ctrl->handler, struct bu64243, ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	/* Only touch the hardware while it is powered */
	if (!pm_runtime_get_if_in_use(bu->sd.dev))
		return 0;
	ret = bu64243_move(bu, ctrl->val);
	pm_runtime_put(bu->sd.dev);

	return ret;
}

static const struct v4l2_ctrl_ops bu64243_ctrl_ops = {
	.s_ctrl = bu64243_set_ctrl,
};

static int bu64243_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int bu64243_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops bu64243_int_ops = {
	.open = bu64243_open,
	.close = bu64243_close,
};

static const struct v4l2_subdev_core_ops bu64243_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops bu64243_ops = {
	.core = &bu64243_core_ops,
};

static int bu64243_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct bu64243 *bu = sd_to_bu64243(sd);

	/* Park the lens at infinity before letting go of it */
	bu64243_move(bu, 0);
	return regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
}

static int bu64243_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct bu64243 *bu = sd_to_bu64243(sd);
	int ret;

	ret = bu64243_power_up(bu);
	if (ret)
		return ret;

	return bu64243_move(bu, bu->focus->val);
}

static int bu64243_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bu64243 *bu;
	int ret;

	bu = devm_kzalloc(dev, sizeof(*bu), GFP_KERNEL);
	if (!bu)
		return -ENOMEM;

	/* vcc: the motor; vio: the I2C level (and bus pull-ups) */
	bu->supplies[0].supply = "vcc";
	bu->supplies[1].supply = "vio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(bu->supplies), bu->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	v4l2_i2c_subdev_init(&bu->sd, client, &bu64243_ops);
	bu->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	bu->sd.internal_ops = &bu64243_int_ops;

	v4l2_ctrl_handler_init(&bu->ctrls, 1);
	bu->focus = v4l2_ctrl_new_std(&bu->ctrls, &bu64243_ctrl_ops, V4L2_CID_FOCUS_ABSOLUTE,
				      0, BU64243_MAX_FOCUS_POS, 1, 0);
	if (bu->ctrls.error) {
		ret = bu->ctrls.error;
		goto err_ctrls;
	}
	bu->sd.ctrl_handler = &bu->ctrls;

	ret = media_entity_pads_init(&bu->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;
	bu->sd.entity.function = MEDIA_ENT_F_LENS;

	/* Check that it is there */
	ret = bu64243_power_up(bu);
	if (ret) {
		dev_err_probe(dev, ret, "not responding\n");
		goto err_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&bu->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
err_entity:
	media_entity_cleanup(&bu->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&bu->ctrls);
	return ret;
}

static void bu64243_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu64243 *bu = sd_to_bu64243(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		bu64243_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	v4l2_ctrl_handler_free(&bu->ctrls);
	media_entity_cleanup(&bu->sd.entity);
}

static const struct of_device_id bu64243_of_match[] = {
	{ .compatible = "rohm,bu64243gwz" },
	{ }
};
MODULE_DEVICE_TABLE(of, bu64243_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(bu64243_pm_ops, bu64243_suspend, bu64243_resume, NULL);

static struct i2c_driver bu64243_driver = {
	.driver = {
		.name = "bu64243",
		.pm = pm_ptr(&bu64243_pm_ops),
		.of_match_table = bu64243_of_match,
	},
	.probe = bu64243_probe,
	.remove = bu64243_remove,
};
module_i2c_driver(bu64243_driver);

MODULE_DESCRIPTION("ROHM BU64243GWZ VCM driver");
MODULE_LICENSE("GPL");
