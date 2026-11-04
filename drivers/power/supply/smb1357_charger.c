// SPDX-License-Identifier: GPL-2.0-only
/*
 * Status of a Qualcomm/Summit SMB1357 battery charger.
 *
 * Read-only: the charger charges on its own with the settings it powers up with (or that
 * the bootloader left), and this driver only reports what it is doing, so that the
 * battery gauge and userspace know whether a supply is present and the battery charging.
 * Register meanings from Kyocera's smb135x-charger.c (KYF31, Android 5.1, GPL).
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define SMB1357_STATUS_4	0x4a
#define SMB1357_CHG_TYPE	GENMASK(2, 1)
#define SMB1357_CHG_TYPE_PRE	1
#define SMB1357_CHG_TYPE_FAST	2
#define SMB1357_CHG_TYPE_TAPER	3
#define SMB1357_STATUS_5	0x4b	/* detected USB port type */
#define SMB1357_CDP		BIT(7)
#define SMB1357_DCP		BIT(6)
#define SMB1357_SDP		BIT(4)
/* IRQ status registers: the even bits are the real-time state */
#define SMB1357_IRQ_C		0x52
#define SMB1357_IRQ_C_TERM	BIT(0)
#define SMB1357_IRQ_F		0x55
#define SMB1357_IRQ_F_POWER_OK	BIT(0)

#define SMB1357_POLL		(5 * HZ)

struct smb1357 {
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work poll;
	int last_status;
};

static int smb1357_read(struct smb1357 *chg, unsigned int reg, unsigned int *val)
{
	return regmap_read(chg->regmap, reg, val);
}

static int smb1357_status(struct smb1357 *chg, int *online, int *status, int *type)
{
	unsigned int f, c, s4;
	int ret;

	ret = smb1357_read(chg, SMB1357_IRQ_F, &f) ?:
	      smb1357_read(chg, SMB1357_IRQ_C, &c) ?:
	      smb1357_read(chg, SMB1357_STATUS_4, &s4);
	if (ret)
		return ret;

	*online = !!(f & SMB1357_IRQ_F_POWER_OK);
	switch (FIELD_GET(SMB1357_CHG_TYPE, s4)) {
	case SMB1357_CHG_TYPE_PRE:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case SMB1357_CHG_TYPE_FAST:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case SMB1357_CHG_TYPE_TAPER:
		*type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	if (!*online)
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (c & SMB1357_IRQ_C_TERM)
		*status = POWER_SUPPLY_STATUS_FULL;
	else if (*type != POWER_SUPPLY_CHARGE_TYPE_NONE)
		*status = POWER_SUPPLY_STATUS_CHARGING;
	else
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	return 0;
}

static int smb1357_get_property(struct power_supply *psy, enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct smb1357 *chg = power_supply_get_drvdata(psy);
	int online, status, type, ret;
	unsigned int s5;

	ret = smb1357_status(chg, &online, &status, &type);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = status;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = type;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		ret = smb1357_read(chg, SMB1357_STATUS_5, &s5);
		if (ret)
			return ret;
		if (!online)
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		else if (s5 & SMB1357_CDP)
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
		else if (s5 & SMB1357_DCP)
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
		else if (s5 & SMB1357_SDP)
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		else
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* The status pin is not wired up here: look every few seconds and report changes */
static void smb1357_poll(struct work_struct *work)
{
	struct smb1357 *chg = container_of(work, struct smb1357, poll.work);
	int online, status, type;

	if (!smb1357_status(chg, &online, &status, &type) && status != chg->last_status) {
		chg->last_status = status;
		power_supply_changed(chg->psy);
	}
	schedule_delayed_work(&chg->poll, SMB1357_POLL);
}

static const enum power_supply_property smb1357_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc smb1357_desc = {
	.name = "smb1357",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) | BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) | BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb1357_props,
	.num_properties = ARRAY_SIZE(smb1357_props),
	.get_property = smb1357_get_property,
};

static const struct regmap_config smb1357_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x56,
};

static void smb1357_stop(void *data)
{
	struct smb1357 *chg = data;

	cancel_delayed_work_sync(&chg->poll);
}

static int smb1357_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { .fwnode = dev_fwnode(dev) };
	struct smb1357 *chg;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->last_status = -1;

	chg->regmap = devm_regmap_init_i2c(client, &smb1357_regmap);
	if (IS_ERR(chg->regmap))
		return PTR_ERR(chg->regmap);

	cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &smb1357_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "cannot register\n");

	INIT_DELAYED_WORK(&chg->poll, smb1357_poll);
	ret = devm_add_action_or_reset(dev, smb1357_stop, chg);
	if (ret)
		return ret;
	schedule_delayed_work(&chg->poll, 0);
	return 0;
}

static const struct of_device_id smb1357_of_match[] = {
	{ .compatible = "qcom,smb1357" },
	{ }
};
MODULE_DEVICE_TABLE(of, smb1357_of_match);

static struct i2c_driver smb1357_driver = {
	.driver = {
		.name = "smb1357",
		.of_match_table = smb1357_of_match,
	},
	.probe = smb1357_probe,
};
module_i2c_driver(smb1357_driver);

MODULE_DESCRIPTION("Qualcomm SMB1357 charger status");
MODULE_LICENSE("GPL");
