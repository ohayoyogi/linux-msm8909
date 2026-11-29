// SPDX-License-Identifier: GPL-2.0-only
/* KYF31 SMB1357 control; register encodings and thermistor table from
 * Kyocera's GPL smb135x-charger.c and qpnp-adc-common.c.
 * Preserve hard JEITA defaults; fail closed on ADC or register errors.
 */

#include <linux/bitfield.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/extcon-provider.h>
#include <linux/iio/consumer.h>
#include <linux/mutex.h>
#include <linux/thermal.h>
#include <linux/usb/role.h>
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
#define SMB1357_IRQ_A		0x50
#define SMB1357_IRQ_G		0x56
/* CMD_INPUT_LIMIT bit 6: USB input suspended (system runs from the battery) */
#define SMB1357_USB_SHUTDOWN	BIT(6)

/*
 * Stock STAT pin setup: interrupt only, active low, for battery hot/cold, OTG
 * over-current, die temperature, USBIN OV/UV, AICL done, safety timer, charge
 * error, phase change, battery missing, low VBAT, source detect and RID.
 */
#define SMB1357_CFG_17		0x17
#define SMB1357_STAT_IRQ_ONLY	BIT(4)
#define SMB1357_STAT_MASK	(BIT(4) | BIT(1) | BIT(0))
#define SMB1357_IRQ_CFG1	0xdf
#define SMB1357_IRQ_CFG2	0xd3
#define SMB1357_IRQ_CFG3	0x17

/* Stock oem-hkadc_usb_tm: the comparator must hold for two 100 ms checks. */
#define SMB1357_HOT_CHECK	msecs_to_jiffies(100)
#define SMB1357_HOT_COUNT	2

static bool readonly;
module_param(readonly, bool, 0444);
MODULE_PARM_DESC(readonly, "Observe only: never write the charger");

static unsigned int stat_storms;
module_param(stat_storms, uint, 0444);
MODULE_PARM_DESC(stat_storms, "STAT interrupt storms (each pauses STAT for 2 s)");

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
	bool suspended;
	int applied;
	int irq;
	struct gpio_desc *hot_gpio;
	struct delayed_work hot_work;
	int hot_irq;
	int hot_count;
	bool usb_hot;
	bool usb_cut;
	bool irq_parked;
	bool irq_storm;
	struct delayed_work irq_work;
	unsigned long irq_window;
	unsigned int irq_burst;
	int role_online;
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

/* Must be called with lock held; needs volatile write permission (0x40 bit 6). */
static int smb1357_irq_setup(struct smb1357 *chg)
{
	if (readonly || chg->irq <= 0)
		return 0;
	return regmap_update_bits(chg->regmap, 0x40, BIT(6), BIT(6)) ?:
	       regmap_update_bits(chg->regmap, SMB1357_CFG_17, SMB1357_STAT_MASK,
				  SMB1357_STAT_IRQ_ONLY) ?:
	       regmap_write(chg->regmap, 0x07, SMB1357_IRQ_CFG1) ?:
	       regmap_write(chg->regmap, 0x08, SMB1357_IRQ_CFG2) ?:
	       regmap_write(chg->regmap, 0x09, SMB1357_IRQ_CFG3);
}

/* Must be called with lock held. Cuts the USB input while the connector is hot. */
static int smb1357_usb_shutdown(struct smb1357 *chg, bool off)
{
	if (readonly)
		return 0;
	return regmap_update_bits(chg->regmap, 0x41, SMB1357_USB_SHUTDOWN,
				  off ? SMB1357_USB_SHUTDOWN : 0);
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
	/* A power-on reset clears volatile write permission and the IRQ setup. */
	if (!(permission & BIT(6))) {
		chg->applied = -1;
		ret = smb1357_irq_setup(chg);
		if (ret)
			goto fail;
	}
	if (chg->usb_hot) {
		ret = smb1357_disable(chg) ?: smb1357_usb_shutdown(chg, true);
		if (!ret)
			chg->usb_cut = true;
		return ret;
	}
	if (chg->usb_cut) {
		ret = smb1357_usb_shutdown(chg, false);
		if (ret)
			goto fail;
		chg->usb_cut = false;
	}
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
	      regmap_update_bits(chg->regmap, 0x41, SMB1357_USB_SHUTDOWN | 0x07,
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
	case POWER_SUPPLY_PROP_HEALTH:
		mutex_lock(&chg->lock);
		if (chg->usb_hot || (chg->temp_valid && chg->temp >= 500))
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (chg->temp_valid && chg->temp <= 0)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else if (!chg->temp_valid)
			val->intval = POWER_SUPPLY_HEALTH_UNKNOWN;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		mutex_unlock(&chg->lock);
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

/*
 * VBUS reaches only USBIN here, so the USB controller cannot see a cable.
 * Unplugged, it stayed "suspended" with the pull-up on as if the host had only
 * suspended the bus. Tell its role switch ("usb-role-switch" phandle) instead:
 * device with VBUS, none without. Optional, so USB keeps working without this
 * driver: if the switch is not registered yet, retry on the next poll. Only
 * called from the poll work, which owns role_online.
 */
static void smb1357_update_role(struct smb1357 *chg, int online)
{
	struct device *dev = chg->psy->dev.parent;
	struct usb_role_switch *sw;
	int ret;

	online = !!online;
	if (online == chg->role_online)
		return;
	sw = usb_role_switch_get(dev);
	if (IS_ERR_OR_NULL(sw))
		return;
	ret = usb_role_switch_set_role(sw, online ? USB_ROLE_DEVICE : USB_ROLE_NONE);
	usb_role_switch_put(sw);
	if (ret) {
		dev_warn_ratelimited(dev, "cannot set USB role: %d\n", ret);
		return;
	}
	chg->role_online = online;
}

/* Poll USBIN and battery temperature; STAT only makes the next poll come sooner. */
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
	if (!smb1357_status(chg, &online, &status, &type)) {
		extcon_set_state_sync(chg->extcon, EXTCON_USB, online);
		smb1357_update_role(chg, online);
	}
	power_supply_changed(chg->psy);

	if (READ_ONCE(chg->ready) && !READ_ONCE(chg->stopping) &&
	    !READ_ONCE(chg->suspended))
		schedule_delayed_work(&chg->poll, SMB1357_POLL);
}

/* Must be called with lock held. Reading the IRQ status registers acknowledges them. */
static void smb1357_irq_ack(struct smb1357 *chg)
{
	unsigned int reg, val;

	for (reg = SMB1357_IRQ_A; reg <= SMB1357_IRQ_G; reg++)
		regmap_read(chg->regmap, reg, &val);
}

/* Must be called with lock held. Ends a storm pause: acknowledge, then unmask. */
static void smb1357_irq_unpause(struct smb1357 *chg)
{
	if (!chg->irq_storm)
		return;
	smb1357_irq_ack(chg);
	chg->irq_storm = false;
	chg->irq_burst = 0;
	chg->irq_window = jiffies + HZ;
	enable_irq(chg->irq);
}

/*
 * A storm only pauses STAT. A paused STAT is never acknowledged, so it would
 * stay asserted and, still armed for wakeup, end every suspend at once.
 */
static void smb1357_irq_resume_work(struct work_struct *work)
{
	struct smb1357 *chg = container_of(work, struct smb1357, irq_work.work);

	mutex_lock(&chg->lock);
	if (!chg->stopping && !chg->suspended)
		smb1357_irq_unpause(chg);
	mutex_unlock(&chg->lock);
}

/* STAT: reading the IRQ status registers acknowledges the latched events. */
static irqreturn_t smb1357_stat_irq(int irq, void *data)
{
	struct smb1357 *chg = data;
	struct device *dev = chg->psy->dev.parent;

	pm_wakeup_dev_event(dev, 1000, false);
	mutex_lock(&chg->lock);
	if (chg->suspended) {
		/* I2C may still be suspended: acknowledge after resume instead. */
		disable_irq_nosync(irq);
		chg->irq_parked = true;
		mutex_unlock(&chg->lock);
		return IRQ_HANDLED;
	}
	smb1357_irq_ack(chg);
	if (time_after(jiffies, chg->irq_window)) {
		chg->irq_window = jiffies + HZ;
		chg->irq_burst = 0;
	}
	if (++chg->irq_burst > 50) {
		/* Never storm: poll only for a while. */
		dev_warn_ratelimited(dev, "STAT interrupt storm; paused\n");
		disable_irq_nosync(irq);
		chg->irq_storm = true;
		stat_storms++;
		if (!chg->stopping)
			schedule_delayed_work(&chg->irq_work, 2 * HZ);
	}
	if (chg->ready && !chg->stopping && !chg->suspended)
		mod_delayed_work(system_percpu_wq, &chg->poll, 0);
	mutex_unlock(&chg->lock);
	return IRQ_HANDLED;
}

static irqreturn_t smb1357_hot_irq(int irq, void *data)
{
	struct smb1357 *chg = data;

	mod_delayed_work(system_percpu_wq, &chg->hot_work, SMB1357_HOT_CHECK);
	pm_wakeup_dev_event(chg->psy->dev.parent, 1000, false);
	return IRQ_HANDLED;
}

static void smb1357_hot_check(struct work_struct *work)
{
	struct smb1357 *chg = container_of(work, struct smb1357, hot_work.work);
	struct device *dev = chg->psy->dev.parent;
	int hot = gpiod_get_value_cansleep(chg->hot_gpio);
	bool changed = false;

	if (hot < 0)
		return;
	mutex_lock(&chg->lock);
	if (hot == chg->usb_hot) {
		chg->hot_count = 0;
	} else if (++chg->hot_count >= SMB1357_HOT_COUNT) {
		chg->hot_count = 0;
		chg->usb_hot = hot;
		changed = true;
		if (hot)
			dev_crit(dev, "USB connector overheated: USB input cut off\n");
		else
			dev_warn(dev, "USB connector temperature normal again\n");
		if (smb1357_control(chg))
			dev_warn(dev, "charge control failed\n");
	} else {
		schedule_delayed_work(&chg->hot_work, SMB1357_HOT_CHECK);
	}
	mutex_unlock(&chg->lock);
	if (changed)
		power_supply_changed(chg->psy);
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
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static void smb1357_external_power_changed(struct power_supply *psy)
{
	struct smb1357 *chg = power_supply_get_drvdata(psy);

	mutex_lock(&chg->lock);
	if (chg->ready && !chg->stopping && !chg->suspended)
		mod_delayed_work(system_percpu_wq, &chg->poll, 0);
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
	cancel_delayed_work_sync(&chg->irq_work);
	if (chg->hot_gpio)
		cancel_delayed_work_sync(&chg->hot_work);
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
	chg->role_online = -1;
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

	INIT_DELAYED_WORK(&chg->hot_work, smb1357_hot_check);
	INIT_DELAYED_WORK(&chg->irq_work, smb1357_irq_resume_work);
	chg->hot_gpio = devm_gpiod_get_optional(dev, "usb-overheat", GPIOD_IN);
	if (IS_ERR(chg->hot_gpio))
		return dev_err_probe(dev, PTR_ERR(chg->hot_gpio), "USB overheat GPIO\n");
	device_init_wakeup(dev, true);
	if (chg->hot_gpio) {
		ret = gpiod_get_value_cansleep(chg->hot_gpio);
		if (ret < 0)
			return ret;
		chg->usb_hot = ret;
		if (chg->usb_hot)
			dev_crit(dev, "USB connector overheated at probe\n");
		chg->hot_irq = gpiod_to_irq(chg->hot_gpio);
		if (chg->hot_irq < 0)
			return chg->hot_irq;
		ret = devm_request_irq(dev, chg->hot_irq, smb1357_hot_irq,
				       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				       "smb1357-usb-overheat", chg);
		if (ret)
			return ret;
	}
	if (client->irq > 0 && !readonly) {
		mutex_lock(&chg->lock);
		chg->irq = client->irq;
		ret = smb1357_irq_setup(chg);
		mutex_unlock(&chg->lock);
		if (ret)
			return dev_err_probe(dev, ret, "cannot configure STAT\n");
		ret = devm_request_threaded_irq(dev, client->irq, NULL, smb1357_stat_irq,
						IRQF_ONESHOT, "smb1357-stat", chg);
		if (ret)
			return ret;
	}
	/* Last devres entry: stop work before unregistering any public object. */
	ret = devm_add_action_or_reset(dev, smb1357_stop, chg);
	if (ret)
		return ret;
	WRITE_ONCE(chg->ready, true);
	schedule_delayed_work(&chg->poll, 0);
	return 0;
}

/*
 * Keep charging through suspend, as the stock driver did: the chip keeps its
 * hard JEITA limits and safety timer, and STAT and the USB overheat comparator
 * wake the system, so the limits are re-evaluated on every event.
 */
static int smb1357_suspend(struct device *dev)
{
	struct smb1357 *chg = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&chg->lock);
	chg->suspended = true;
	mutex_unlock(&chg->lock);
	cancel_delayed_work_sync(&chg->poll);
	cancel_delayed_work_sync(&chg->irq_work);
	mutex_lock(&chg->lock);
	/* Re-check temperature and limits once more before sleeping. */
	ret = smb1357_control(chg);
	/* Sleep with STAT released and unmasked, so only new events wake. */
	if (chg->irq > 0) {
		smb1357_irq_ack(chg);
		smb1357_irq_unpause(chg);
	}
	mutex_unlock(&chg->lock);
	if (ret)
		dev_warn(dev, "charge control failed before suspend\n");
	if (device_may_wakeup(dev)) {
		if (chg->irq > 0)
			enable_irq_wake(chg->irq);
		if (chg->hot_gpio)
			enable_irq_wake(chg->hot_irq);
	}
	return 0;
}

static int smb1357_resume(struct device *dev)
{
	struct smb1357 *chg = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		if (chg->irq > 0)
			disable_irq_wake(chg->irq);
		if (chg->hot_gpio)
			disable_irq_wake(chg->hot_irq);
	}
	mutex_lock(&chg->lock);
	chg->suspended = false;
	if (chg->irq_parked) {
		smb1357_irq_ack(chg);
		chg->irq_parked = false;
		enable_irq(chg->irq);
	}
	mutex_unlock(&chg->lock);
	schedule_delayed_work(&chg->poll, 0);
	if (chg->hot_gpio)
		mod_delayed_work(system_percpu_wq, &chg->hot_work, 0);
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
