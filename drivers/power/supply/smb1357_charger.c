// SPDX-License-Identifier: GPL-2.0-only
/* KYF31 SMB1357 control; register encodings and thermistor table from
 * Kyocera's GPL smb135x-charger.c and qpnp-adc-common.c.
 * Preserve hard JEITA defaults; fail closed on ADC or register errors.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/extcon-provider.h>
#include <linux/iio/consumer.h>
#include <linux/mutex.h>
#include <linux/thermal.h>
#include <linux/module.h>
#include <linux/pm.h>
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
#define SMB1357_IRQ_E		0x54
#define SMB1357_USB_UV_OV	(BIT(0) | BIT(2))

static bool readonly = true;
module_param(readonly, bool, 0444);
MODULE_PARM_DESC(readonly, "Observe only; set smb1357_charger.readonly=0 on a later supervised boot");

#define SMB1357_POLL		(5 * HZ)

struct smb1357 {
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work poll;
	struct extcon_dev *extcon;
	struct iio_channel *therm;
	struct mutex lock;
	unsigned long cooling;
	int input_ua;
	int negotiated_ua;
	int input_ceiling;
	int temp;
	bool temp_valid;
	bool stopping;
	bool usb100_broken;
	bool ready;
	int applied;
};

static const unsigned int smb1357_cables[] = {
	EXTCON_USB, EXTCON_USB_HOST, EXTCON_NONE,
};

/* Stock ratiometric channel 0x30, mV at -40 C .. 125 C in 5 C steps. */
static const int smb1357_therm_mv[] = {
	1751, 1732, 1706, 1672, 1630, 1577, 1514, 1440,
	1356, 1264, 1165, 1064, 963, 865, 773, 688, 612,
	545, 486, 435, 392, 355, 324, 298, 276, 258, 242,
	229, 218, 209, 201, 194, 189, 184,
};

static int smb1357_temperature(struct smb1357 *chg, int *temp)
{
	int mv, i, ret;

	ret = iio_read_channel_processed(chg->therm, &mv);
	if (ret < 0)
		return ret;
	/* VADC ratiometric SCALE_DEFAULT uses a 1800 mV calibration graph. */
	if (mv >= smb1357_therm_mv[0] ||
	    mv <= smb1357_therm_mv[ARRAY_SIZE(smb1357_therm_mv) - 1])
		return -ERANGE;
	for (i = 1; i < ARRAY_SIZE(smb1357_therm_mv); i++) {
		if (mv >= smb1357_therm_mv[i]) {
			*temp = -400 + (i - 1) * 50 +
				50 * (smb1357_therm_mv[i - 1] - mv) /
				(smb1357_therm_mv[i - 1] - smb1357_therm_mv[i]);
			return 0;
		}
	}
	return -ERANGE;
}

/* DCP uses the stock OEM cap; all data ports stay at USB2 500 mA. */
static int smb1357_input_budget(bool online, unsigned int port, int usb_ua,
				bool stopping)
{
	if (!online || stopping)
		return 100000;
	if (port == SMB1357_DCP)
		return 1200000;
	return usb_ua >= 500000 ? 500000 : 100000;
}

/* Must be called with lock held. Disable before changing any limits. */
static int smb1357_disable(struct smb1357 *chg)
{
	int ret;

	if (readonly)
		return 0;
	chg->applied = -1;
	ret = regmap_update_bits(chg->regmap, 0x40, BIT(6), BIT(6)) ?:
	      regmap_update_bits(chg->regmap, 0x42, BIT(1) | BIT(0), 0) ?:
	      regmap_update_bits(chg->regmap, 0x14, BIT(7) | BIT(6), 0) ?:
	      regmap_update_bits(chg->regmap, 0x41, 0x07, BIT(2) | 2);
	return ret;
}

static int smb1357_control(struct smb1357 *chg)
{
	static const int fcc_code[] = { 17, 9, 0, 0 }; /* 960, 540, 180, off */
	unsigned int a, b, d, permission;
	int ret, code, voltage, config;

	chg->temp_valid = false;
	ret = smb1357_temperature(chg, &chg->temp);
	if (ret)
		goto fail;
	chg->temp_valid = true;
	if (readonly)
		return 0;
	ret = regmap_read(chg->regmap, 0x50, &a) ?:
	      regmap_read(chg->regmap, 0x51, &b) ?:
	      regmap_read(chg->regmap, 0x53, &d) ?:
	      regmap_read(chg->regmap, 0x40, &permission);
	if (ret)
		goto fail;
	if (chg->stopping || chg->cooling == 3 ||
	    (chg->usb100_broken && chg->input_ua == 100000) || chg->temp <= 0 ||
	    chg->temp >= 500 || (a & (BIT(6) | BIT(4))) ||
	    (b & (BIT(6) | BIT(4) | BIT(0))) ||
	    (d & (BIT(6) | BIT(2) | BIT(0))))
		return smb1357_disable(chg);
	code = fcc_code[chg->cooling];
	voltage = 40; /* 4300 mV */
	if (chg->temp < 100 || chg->temp >= 450) {
		if (chg->cooling < 2)
			code = 8; /* 420 mA */
		voltage = 35; /* 4200 mV */
	}
	config = code | (voltage << 8) | ((chg->input_ua / 100000) << 16);
	/* A power-on reset clears volatile write permission and invalidates limits. */
	if (!(permission & BIT(6)))
		chg->applied = -1;
	if (chg->applied == config)
		return 0;
	ret = smb1357_disable(chg);
	if (ret)
		return ret;
	ret = regmap_update_bits(chg->regmap, 0x1c, 0x1f, code) ?:
	      regmap_write(chg->regmap, 0x1e, voltage) ?:
	      regmap_update_bits(chg->regmap, 0x03, 0x38, 0x10) ?:
	      regmap_update_bits(chg->regmap, 0x14, 0xed, 0) ?:
	      regmap_update_bits(chg->regmap, 0x0e, BIT(4) | BIT(3) | BIT(2) | BIT(1), BIT(2)) ?:
	      regmap_update_bits(chg->regmap, 0x05, BIT(5), 0) ?:
	      /* Preserve hard JEITA bit 5: no independent datasheet available. */
	      regmap_update_bits(chg->regmap, 0x1a, 0x0f, 0) ?:
	      regmap_write(chg->regmap, 0x1b, 0xb3) ?:
	      /* Stock 768 minute safety timer, bit 5 clear enables it. */
	      regmap_update_bits(chg->regmap, 0x16, 0x2c, 0x08) ?:
	      /* Also bound APSD-controlled current on USB100 erratum silicon. */
	      regmap_update_bits(chg->regmap, 0x0c, 0x1f,
				 chg->input_ua == 1200000 ? 25 : 4) ?:
	      regmap_update_bits(chg->regmap, 0x41, 0x07,
		(chg->usb100_broken ? 0 : BIT(2)) |
		(chg->input_ua == 100000 ? 2 :
		 chg->input_ua == 1200000 ? 1 : 0)) ?:
	      regmap_update_bits(chg->regmap, 0x42, BIT(1), BIT(1));
	if (ret)
		goto fail;
	chg->applied = config;
	return 0;
fail:
	smb1357_disable(chg);
	return ret;
}

static int smb1357_cooling_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = 3;
	return 0;
}

static int smb1357_cooling_get(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct smb1357 *chg = cdev->devdata;

	mutex_lock(&chg->lock);
	*state = chg->cooling;
	mutex_unlock(&chg->lock);
	return 0;
}

static int smb1357_cooling_set(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct smb1357 *chg = cdev->devdata;
	int ret;

	if (!READ_ONCE(chg->ready) || readonly)
		return -EACCES;
	if (state > 3)
		return -EINVAL;
	mutex_lock(&chg->lock);
	chg->cooling = state;
	ret = smb1357_control(chg);
	mutex_unlock(&chg->lock);
	power_supply_changed(chg->psy);
	return ret;
}

static const struct thermal_cooling_device_ops smb1357_cooling_ops = {
	.get_max_state = smb1357_cooling_max,
	.get_cur_state = smb1357_cooling_get,
	.set_cur_state = smb1357_cooling_set,
};

static int smb1357_read(struct smb1357 *chg, unsigned int reg, unsigned int *val)
{
	return regmap_read(chg->regmap, reg, val);
}

static int smb1357_status(struct smb1357 *chg, int *online, int *status, int *type)
{
	unsigned int f, c, s4;
	int ret;

	ret = smb1357_read(chg, SMB1357_IRQ_E, &f) ?:
	      smb1357_read(chg, SMB1357_IRQ_C, &c) ?:
	      smb1357_read(chg, SMB1357_STATUS_4, &s4);
	if (ret)
		return ret;

	*online = !(f & SMB1357_USB_UV_OV);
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
	else if (s4 & BIT(3)) /* Stock CHG_HOLD_OFF */
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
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
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = smb1357_read(chg, 0x1c, &s5);
		if (ret)
			return ret;
		{
			static const int fcc[] = { 180, 240, 270, 285, 300, 330, 360, 390,
				420, 540, 570, 600, 660, 720, 840, 1620, 900, 960,
				1080, 1110, 1128, 1146, 1680, 1170, 1182, 1200,
				1230, 1260, 1380, 1440, 1560, 1800 };

			val->intval = fcc[s5 & 0x1f] * 1000;
		}
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = smb1357_read(chg, 0x1e, &s5);
		if (ret)
			return ret;
		if (s5 < 5 || s5 > 40)
			return -ERANGE;
		val->intval = (3600 + (s5 - 5) * 20) * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = smb1357_read(chg, 0x03, &s5);
		if (ret)
			return ret;
		{
			static const int term[] = { 300, 50, 100, 150, 200, 250, 500, 600 };

			val->intval = term[(s5 >> 3) & 7] * 1000;
		}
		break;
	case POWER_SUPPLY_PROP_TEMP:
		mutex_lock(&chg->lock);
		ret = chg->temp_valid ? 0 : -ENODATA;
		val->intval = chg->temp;
		mutex_unlock(&chg->lock);
		return ret;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = READ_ONCE(chg->input_ua);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* Stock OEM AICL result table, capped by our USB mode. */
		ret = smb1357_read(chg, 0x46, &s5);
		if (ret)
			return ret;
		{
			static const int aicl[] = { 390, 390, 390, 420, 540, 570, 600, 660,
				720, 900, 900, 960, 1080, 1200 };

			val->intval = min(READ_ONCE(chg->input_ua),
				 aicl[min_t(unsigned int, s5 & 0x3f, 13)] * 1000);
		}
		break;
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

/* Poll USBIN and battery temperature; no IRQ configuration writes are needed. */
static void smb1357_poll(struct work_struct *work)
{
	struct smb1357 *chg = container_of(work, struct smb1357, poll.work);
	int online, status, type, budget = 0;
	unsigned int port = 0;
	union power_supply_propval val;

	mutex_lock(&chg->lock);
	if (!readonly) {
		/* Failed status/budget reads revoke permission to raise the input. */
		online = 0;
		if (smb1357_status(chg, &online, &status, &type) ||
		    regmap_read(chg->regmap, SMB1357_STATUS_5, &port))
			online = 0;
		if (!power_supply_get_property_from_supplier(chg->psy,
						POWER_SUPPLY_PROP_CURRENT_MAX, &val))
			budget = val.intval;
		chg->negotiated_ua = smb1357_input_budget(online, port, budget,
							  chg->stopping);
		chg->input_ua = min(chg->negotiated_ua, chg->input_ceiling);
	}
	if (smb1357_control(chg))
		dev_warn_ratelimited(chg->psy->dev.parent, "charge control failed; charging disabled if I2C reachable\n");
	mutex_unlock(&chg->lock);
	if (!smb1357_status(chg, &online, &status, &type))
		extcon_set_state_sync(chg->extcon, EXTCON_USB, online);
	power_supply_changed(chg->psy);

	if (READ_ONCE(chg->ready) && !READ_ONCE(chg->stopping))
		schedule_delayed_work(&chg->poll, SMB1357_POLL);
}

static int smb1357_set_property(struct power_supply *psy,
		enum power_supply_property psp, const union power_supply_propval *val)
{
	struct smb1357 *chg = power_supply_get_drvdata(psy);
	int ret;

	if (!READ_ONCE(chg->ready) || readonly)
		return -EACCES;
	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	    (val->intval != 100000 && val->intval != 500000))
		return -EINVAL;
	mutex_lock(&chg->lock);
	chg->input_ceiling = val->intval;
	chg->input_ua = min(chg->negotiated_ua, chg->input_ceiling);
	ret = smb1357_control(chg);
	mutex_unlock(&chg->lock);
	power_supply_changed(psy);
	return ret;
}

static int smb1357_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	return !readonly && psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const enum power_supply_property smb1357_props[] = {
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static void smb1357_external_power_changed(struct power_supply *psy)
{
	struct smb1357 *chg = power_supply_get_drvdata(psy);

	mutex_lock(&chg->lock);
	if (chg->ready && !chg->stopping)
		mod_delayed_work(system_wq, &chg->poll, 0);
	mutex_unlock(&chg->lock);
}

static const struct power_supply_desc smb1357_desc = {
	.name = "smb1357",
	.external_power_changed = smb1357_external_power_changed,
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) | BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) | BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb1357_props,
	.num_properties = ARRAY_SIZE(smb1357_props),
	.get_property = smb1357_get_property,
	.set_property = smb1357_set_property,
	.property_is_writeable = smb1357_writeable,
};

static const struct regmap_config smb1357_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x56,
};

static void smb1357_stop(void *data)
{
	struct smb1357 *chg = data;

	mutex_lock(&chg->lock);
	chg->stopping = true;
	WRITE_ONCE(chg->ready, false);
	mutex_unlock(&chg->lock);
	cancel_delayed_work_sync(&chg->poll);
	mutex_lock(&chg->lock);
	smb1357_disable(chg);
	mutex_unlock(&chg->lock);
}

/* IRQ reads acknowledge latched events; even bits remain real-time status. */
static ssize_t registers_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct smb1357 *chg = dev_get_drvdata(dev);
	unsigned int reg, value;
	int ret, len = 0;

	mutex_lock(&chg->lock);
	for (reg = 0; reg <= 0x56; reg++) {
		ret = regmap_read(chg->regmap, reg, &value);
		if (ret) {
			mutex_unlock(&chg->lock);
			return ret;
		}
		len += sysfs_emit_at(buf, len, "%02x: %02x\n", reg, value);
	}
	mutex_unlock(&chg->lock);
	return len;
}
static DEVICE_ATTR_RO(registers);

static struct attribute *smb1357_attrs[] = {
	&dev_attr_registers.attr,
	NULL,
};
ATTRIBUTE_GROUPS(smb1357);

static int smb1357_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { .fwnode = dev_fwnode(dev) };
	struct smb1357 *chg;
	struct thermal_cooling_device *cdev;
	unsigned int trim, version, revision;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	mutex_init(&chg->lock);
	chg->input_ua = 100000;
	chg->negotiated_ua = 100000;
	chg->input_ceiling = 1200000;
	chg->applied = -1;
	chg->therm = devm_iio_channel_get(dev, "batt-therm");
	if (IS_ERR(chg->therm))
		return dev_err_probe(dev, PTR_ERR(chg->therm), "battery ADC unavailable\n");
	chg->extcon = devm_extcon_dev_allocate(dev, smb1357_cables);
	if (IS_ERR(chg->extcon))
		return PTR_ERR(chg->extcon);

	chg->regmap = devm_regmap_init_i2c(client, &smb1357_regmap);
	if (IS_ERR(chg->regmap))
		return PTR_ERR(chg->regmap);

	i2c_set_clientdata(client, chg);
	INIT_DELAYED_WORK(&chg->poll, smb1357_poll);
	/*
	 * Stock STATUS_9 revision and VERSION3 bit 7 identify SMB1356.
	 * The OEM FCC table used here is qualified only for that variant.
	 */
	ret = regmap_read(chg->regmap, 0x34, &version) ?:
	      regmap_read(chg->regmap, 0x4f, &revision);
	if (ret)
		return dev_err_probe(dev, ret, "cannot identify chip; no writes\n");
	revision &= 0x0f;
	dev_info(dev, "VERSION3=%02x revision=%u readonly=%u\n",
		 version, revision, readonly);
	if (!(version & BIT(7)) ||
	    (revision != 1 && revision != 2 && revision != 3 && revision != 5))
		return dev_err_probe(dev, -ENODEV, "unqualified chip/revision; no writes\n");
	ret = smb1357_disable(chg);
	if (ret)
		return dev_err_probe(dev, ret, "cannot disable charging\n");
	ret = regmap_read(chg->regmap, 0x23, &trim);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read USB100 trim\n");
	chg->usb100_broken = !!(trim & BIT(1));
	if (chg->usb100_broken)
		dev_warn(dev, "USB100 erratum: charging off until 500 mA explicitly selected\n");
	cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &smb1357_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "cannot register\n");

	cdev = devm_thermal_of_cooling_device_register(dev, 0,
						     "smb1357", chg, &smb1357_cooling_ops);
	if (IS_ERR(cdev))
		return PTR_ERR(cdev);
	ret = devm_device_add_group(dev, smb1357_groups[0]);
	if (ret)
		return ret;
	ret = devm_extcon_dev_register(dev, chg->extcon);
	if (ret)
		return ret;
	/* Last devres entry: stop work before unregistering any public object. */
	ret = devm_add_action_or_reset(dev, smb1357_stop, chg);
	if (ret)
		return ret;
	WRITE_ONCE(chg->ready, true);
	schedule_delayed_work(&chg->poll, 0);
	return 0;
}

static int smb1357_suspend(struct device *dev)
{
	struct smb1357 *chg = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&chg->lock);
	chg->stopping = true;
	mutex_unlock(&chg->lock);
	cancel_delayed_work_sync(&chg->poll);
	mutex_lock(&chg->lock);
	chg->input_ua = 100000;
	ret = smb1357_disable(chg);
	if (ret) {
		chg->stopping = false;
		schedule_delayed_work(&chg->poll, 0);
	}
	mutex_unlock(&chg->lock);
	return ret;
}

static int smb1357_resume(struct device *dev)
{
	struct smb1357 *chg = dev_get_drvdata(dev);

	mutex_lock(&chg->lock);
	chg->stopping = false;
	mutex_unlock(&chg->lock);
	schedule_delayed_work(&chg->poll, 0);
	return 0;
}

static void smb1357_shutdown(struct i2c_client *client)
{
	smb1357_stop(i2c_get_clientdata(client));
}

static DEFINE_SIMPLE_DEV_PM_OPS(smb1357_pm, smb1357_suspend, smb1357_resume);

static const struct of_device_id smb1357_of_match[] = {
	{ .compatible = "qcom,smb1357" },
	{ }
};
MODULE_DEVICE_TABLE(of, smb1357_of_match);

static struct i2c_driver smb1357_driver = {
	.driver = {
		.name = "smb1357",
		.of_match_table = smb1357_of_match,
		.pm = pm_sleep_ptr(&smb1357_pm),
	},
	.probe = smb1357_probe,
	.shutdown = smb1357_shutdown,
};
module_i2c_driver(smb1357_driver);

MODULE_DESCRIPTION("Qualcomm SMB1357 KYF31 charger");
MODULE_LICENSE("GPL");
