// SPDX-License-Identifier: GPL-2.0-only
/*
 * PixArt PCT1332QN capacitive touch controller, as used for the touch-sensitive keypad of
 * the Kyocera KYF31. The firmware is in the chip's flash; this driver powers it up, waits
 * for it to boot and reports the touches.
 *
 * Protocol from Kyocera's pct13xx_ts.c (KYF31, Android 5.1, GPL): registers are banked
 * (0x7f selects the bank); bank 6 has the status (0x53) and boot state (0x54) and gives
 * access to the "user" registers through 0x51/0x52 while bank 0's handshake register
 * (0x7c) is held at 0x5a; bank 5 has the touch reports.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#define PCT_REG_BANK		0x7f
#define PCT_REG_HANDSHAKE	0x7c	/* bank 0 */
#define PCT_HANDSHAKE_ON	0x5a
#define PCT_HANDSHAKE_READY	0xa5
#define PCT_REG_USER_ADDR	0x51	/* bank 6 */
#define PCT_REG_USER_DATA	0x52
#define PCT_REG_STATUS		0x53
#define PCT_STATUS_MOTION	BIT(4)
#define PCT_STATUS_WATCHDOG	BIT(7)
#define PCT_REG_BOOT		0x54
#define PCT_BOOT_READY		BIT(0)
#define PCT_REG_OBJ_NUM		0x7c	/* bank 5 */
#define PCT_REG_POINT(i)	(0x80 | (0x01 + (i) * 0x10))	/* 0x80: sequential read */

#define PCT_USER_PID		0x00
#define PCT_PID			0x8b
#define PCT_USER_HEIGHT		0x10	/* hi, lo: the x range */
#define PCT_USER_WIDTH		0x12	/* hi, lo: the y range */

#define PCT_MAX_POINTS		5
#define PCT_SLOTS		8

struct pct1332qn {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *vddio;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	u16 max_x, max_y;
};

static int pct_write(struct pct1332qn *pct, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(pct->client, reg, val);
}

static int pct_read(struct pct1332qn *pct, u8 reg, u8 *buf, int len)
{
	int ret = i2c_smbus_read_i2c_block_data(pct->client, reg, len, buf);

	return ret == len ? 0 : (ret < 0 ? ret : -EIO);
}

static int pct_bank(struct pct1332qn *pct, u8 bank)
{
	return pct_write(pct, PCT_REG_BANK, bank);
}

static int pct_handshake(struct pct1332qn *pct, bool on)
{
	int i, ret;
	u8 val;

	ret = pct_bank(pct, 0) ?: pct_write(pct, PCT_REG_HANDSHAKE, on ? PCT_HANDSHAKE_ON : 0);
	if (ret || !on)
		return ret;

	for (i = 0; i < 50; i++) {
		ret = pct_read(pct, PCT_REG_HANDSHAKE, &val, 1);
		if (!ret && val == PCT_HANDSHAKE_READY)
			return 0;
		if (!ret && val != PCT_HANDSHAKE_ON)
			pct_write(pct, PCT_REG_HANDSHAKE, PCT_HANDSHAKE_ON);
		msleep(10);
	}
	return -ETIMEDOUT;
}

/* Call with the handshake on */
static int pct_user_read(struct pct1332qn *pct, u8 reg, u8 *val)
{
	int ret = pct_bank(pct, 6) ?: pct_write(pct, PCT_REG_USER_ADDR, reg);

	if (ret)
		return ret;
	udelay(400);
	ret = pct_read(pct, PCT_REG_USER_DATA, val, 1);
	udelay(400);
	return ret;
}

static int pct_wait_boot(struct pct1332qn *pct)
{
	int i, ret;
	u8 val;

	for (i = 0; i < 40; i++) {
		ret = pct_bank(pct, 6) ?: pct_read(pct, PCT_REG_BOOT, &val, 1);
		if (!ret && (val & PCT_BOOT_READY))
			return 0;
		msleep(20);
	}
	return -ETIMEDOUT;
}

static int pct_identify(struct pct1332qn *pct)
{
	struct device *dev = &pct->client->dev;
	u8 pid, h[2], w[2];
	int ret;

	ret = pct_handshake(pct, true);
	if (ret)
		return dev_err_probe(dev, ret, "no handshake\n");

	ret = pct_wait_boot(pct) ?:
	      pct_user_read(pct, PCT_USER_PID, &pid) ?:
	      pct_user_read(pct, PCT_USER_HEIGHT, &h[0]) ?:
	      pct_user_read(pct, PCT_USER_HEIGHT + 1, &h[1]) ?:
	      pct_user_read(pct, PCT_USER_WIDTH, &w[0]) ?:
	      pct_user_read(pct, PCT_USER_WIDTH + 1, &w[1]);
	pct_handshake(pct, false);
	if (ret)
		return dev_err_probe(dev, ret, "not booted\n");
	if (pid != PCT_PID)
		return dev_err_probe(dev, -ENODEV, "unknown product 0x%02x\n", pid);

	pct->max_x = h[0] << 8 | h[1];
	pct->max_y = w[0] << 8 | w[1];
	dev_info(dev, "PCT1332QN, %ux%u\n", pct->max_x, pct->max_y);
	return 0;
}

static void pct_report(struct pct1332qn *pct)
{
	struct input_dev *input = pct->input;
	u8 num, p[10];
	int i;

	if (pct_bank(pct, 5) || pct_read(pct, PCT_REG_OBJ_NUM, &num, 1))
		return;

	for (i = 0; i < min_t(int, num, PCT_MAX_POINTS); i++) {
		if (pct_read(pct, PCT_REG_POINT(i), p, sizeof(p)))
			break;
		input_mt_slot(input, p[0] & 0x07);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_POSITION_X, p[2] << 8 | p[1]);
		input_report_abs(input, ABS_MT_POSITION_Y, p[4] << 8 | p[3]);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, (p[6] & 0x03) << 8 | p[5]);
		input_report_abs(input, ABS_MT_PRESSURE, p[8] << 8 | p[7]);
	}
	input_mt_sync_frame(input);	/* releases the slots not reported */
	input_sync(input);
}

static irqreturn_t pct_irq(int irq, void *data)
{
	struct pct1332qn *pct = data;
	u8 status;

	if (pct_bank(pct, 6) || pct_read(pct, PCT_REG_STATUS, &status, 1))
		return IRQ_HANDLED;

	if (status & PCT_STATUS_WATCHDOG) {
		dev_warn(&pct->client->dev, "controller restarted\n");
		input_mt_sync_frame(pct->input);
		input_sync(pct->input);
	} else if (status & PCT_STATUS_MOTION) {
		pct_report(pct);
	}

	if (!pct_bank(pct, 6))
		pct_write(pct, PCT_REG_STATUS, 0);
	return IRQ_HANDLED;
}

static void pct_power_off(void *data)
{
	struct pct1332qn *pct = data;

	gpiod_set_value_cansleep(pct->reset, 1);
	gpiod_set_value_cansleep(pct->enable, 0);
	regulator_disable(pct->vddio);
}

static int pct_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pct1332qn *pct;
	int ret;

	pct = devm_kzalloc(dev, sizeof(*pct), GFP_KERNEL);
	if (!pct)
		return -ENOMEM;
	pct->client = client;

	pct->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(pct->vddio))
		return PTR_ERR(pct->vddio);
	pct->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(pct->enable))
		return dev_err_probe(dev, PTR_ERR(pct->enable), "enable GPIO\n");
	pct->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pct->reset))
		return dev_err_probe(dev, PTR_ERR(pct->reset), "reset GPIO\n");

	ret = regulator_enable(pct->vddio);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(pct->enable, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(pct->reset, 0);
	msleep(20);
	ret = devm_add_action_or_reset(dev, pct_power_off, pct);
	if (ret)
		return ret;

	ret = pct_identify(pct);
	if (ret)
		return ret;

	pct->input = devm_input_allocate_device(dev);
	if (!pct->input)
		return -ENOMEM;
	pct->input->name = "pct1332qn";
	pct->input->id.bustype = BUS_I2C;
	input_set_abs_params(pct->input, ABS_MT_POSITION_X, 0, pct->max_x, 0, 0);
	input_set_abs_params(pct->input, ABS_MT_POSITION_Y, 0, pct->max_y, 0, 0);
	input_set_abs_params(pct->input, ABS_MT_TOUCH_MAJOR, 0, 1023, 0, 0);
	input_set_abs_params(pct->input, ABS_MT_PRESSURE, 0, 65535, 0, 0);
	ret = input_mt_init_slots(pct->input, PCT_SLOTS, INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(pct->input);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, client->irq, NULL, pct_irq, IRQF_ONESHOT,
					 "pct1332qn", pct);
}

static const struct of_device_id pct_of_match[] = {
	{ .compatible = "pixart,pct1332qn" },
	{ }
};
MODULE_DEVICE_TABLE(of, pct_of_match);

static struct i2c_driver pct_driver = {
	.driver = {
		.name = "pct1332qn",
		.of_match_table = pct_of_match,
	},
	.probe = pct_probe,
};
module_i2c_driver(pct_driver);

MODULE_DESCRIPTION("PixArt PCT1332QN touch controller");
MODULE_LICENSE("GPL");
