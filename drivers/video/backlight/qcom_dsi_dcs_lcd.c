// SPDX-License-Identifier: GPL-2.0-only
/*
 * Panel power for a DSI panel driven by a Qualcomm DSI 6G host that the bootloader set
 * up and left running (the display itself being a simple-framebuffer), e.g. on MSM8909,
 * whose MDP3 has no DRM driver.
 *
 * It only sends the standard DCS commands through the host's command DMA: display off
 * and sleep in to switch the panel off, sleep out and display on to switch it back on.
 * The panel keeps its configuration while asleep. As an LCD class device it follows the
 * blanking of the framebuffer it is given, and it takes the backlight along.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/lcd.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <video/mipi_display.h>

/* DSI 6G registers (the DSI register map shifted by the 6G version register) */
#define DSI_CTRL		0x004
#define DSI_CTRL_VID_MODE_EN	BIT(1)
#define DSI_CTRL_CMD_MODE_EN	BIT(2)
#define DSI_STATUS0		0x008
#define DSI_STATUS0_VIDEO_BUSY	BIT(3)
#define DSI_CMD_DMA_CTRL	0x03c
#define DSI_CMD_DMA_FROM_FB	BIT(28)
#define DSI_CMD_DMA_LOW_POWER	BIT(26)
#define DSI_DMA_BASE		0x048
#define DSI_DMA_LEN		0x04c
#define DSI_TRIG_DMA		0x090
#define DSI_INTR_CTRL		0x110
#define DSI_IRQ_CMD_DMA_DONE	BIT(0)
#define DSI_IRQ_VIDEO_DONE	BIT(16)

struct dsi_dcs_lcd {
	struct device *dev;
	void __iomem *base;
	u8 *buf;
	dma_addr_t buf_dma;
	struct backlight_device *backlight;
	struct device_node *display;
	struct mutex lock;
	int power;
	bool unblank_seen;
	bool dma_failed;
};

/* Send a DCS command without parameters; low_power: LP rather than HS transmission */
static int dsi_dcs_send(struct dsi_dcs_lcd *p, u8 cmd, bool low_power)
{
	u32 ctrl, dma_ctrl, dma_base, dma_len, val;
	int ret;

	/* A timed-out DMA may still own the buffer. Never submit it again. */
	if (p->dma_failed)
		return -EIO;

	/* MSM command format in memory: data0, data1, data type, flags (last packet) */
	p->buf[0] = cmd;
	p->buf[1] = 0;
	p->buf[2] = MIPI_DSI_DCS_SHORT_WRITE;
	p->buf[3] = BIT(7);
	dma_wmb();

	ctrl = readl(p->base + DSI_CTRL);
	dma_ctrl = readl(p->base + DSI_CMD_DMA_CTRL);
	dma_base = readl(p->base + DSI_DMA_BASE);
	dma_len = readl(p->base + DSI_DMA_LEN);
	writel(ctrl | DSI_CTRL_CMD_MODE_EN, p->base + DSI_CTRL);
	writel(DSI_CMD_DMA_FROM_FB | (low_power ? DSI_CMD_DMA_LOW_POWER : 0),
	       p->base + DSI_CMD_DMA_CTRL);

	/* With video running, send in the blanking after a frame */
	if ((ctrl & DSI_CTRL_VID_MODE_EN) &&
	    (readl(p->base + DSI_STATUS0) & DSI_STATUS0_VIDEO_BUSY)) {
		writel(DSI_IRQ_VIDEO_DONE, p->base + DSI_INTR_CTRL);
		ret = readl_poll_timeout(p->base + DSI_INTR_CTRL, val,
				 val & DSI_IRQ_VIDEO_DONE, 100, 50000);
		if (ret)
			goto restore;
	}

	/* Do not trigger into an active video transfer, even after VIDEO_DONE. */
	ret = readl_poll_timeout(p->base + DSI_STATUS0, val,
			 !(val & DSI_STATUS0_VIDEO_BUSY), 10, 50000);
	if (ret)
		goto restore;

	writel(DSI_IRQ_CMD_DMA_DONE, p->base + DSI_INTR_CTRL);
	writel(p->buf_dma, p->base + DSI_DMA_BASE);
	writel(4, p->base + DSI_DMA_LEN);
	wmb();
	writel(1, p->base + DSI_TRIG_DMA);
	ret = readl_poll_timeout(p->base + DSI_INTR_CTRL, val, val & DSI_IRQ_CMD_DMA_DONE,
				 100, 200000);
	writel(DSI_IRQ_CMD_DMA_DONE, p->base + DSI_INTR_CTRL);

	if (ret)
		p->dma_failed = true;
restore:
	/* Restore the bootloader command configuration on every exit path. */
	writel(dma_base, p->base + DSI_DMA_BASE);
	writel(dma_len, p->base + DSI_DMA_LEN);
	writel(dma_ctrl, p->base + DSI_CMD_DMA_CTRL);
	writel(ctrl, p->base + DSI_CTRL);
	if (ret)
		dev_err(p->dev, "DCS 0x%02x not sent\n", cmd);
	return ret;
}

static void dsi_dcs_backlight(struct dsi_dcs_lcd *p, bool on)
{
	if (!p->backlight)
		return;
	p->backlight->props.power = on ? BACKLIGHT_POWER_ON : BACKLIGHT_POWER_OFF;
	backlight_update_status(p->backlight);
}

/* Backlight off, then display off and sleep in; the caller holds the lock. */
static int dsi_dcs_panel_off(struct dsi_dcs_lcd *p)
{
	int ret;

	dsi_dcs_backlight(p, false);
	ret = dsi_dcs_send(p, MIPI_DCS_SET_DISPLAY_OFF, false);
	msleep(20);
	ret = ret ?: dsi_dcs_send(p, MIPI_DCS_ENTER_SLEEP_MODE, false);
	msleep(100);
	return ret;
}

static int dsi_dcs_set_power(struct lcd_device *lcd, int power)
{
	struct dsi_dcs_lcd *p = lcd_get_data(lcd);
	bool on = power == LCD_POWER_ON, was;
	int ret = 0;

	mutex_lock(&p->lock);
	/* Preserve continuous splash until an owner explicitly unblanks us. */
	if (on)
		p->unblank_seen = true;
	else if (!p->unblank_seen)
		goto unlock;
	was = p->power == LCD_POWER_ON;
	if (on && !was) {
		ret = dsi_dcs_send(p, MIPI_DCS_EXIT_SLEEP_MODE, true);
		msleep(120);
		ret = ret ?: dsi_dcs_send(p, MIPI_DCS_SET_DISPLAY_ON, true);
		if (!ret)
			dsi_dcs_backlight(p, true);
	} else if (!on && was) {
		ret = dsi_dcs_panel_off(p);
		/* The panel may still be showing the image: don't leave it unlit */
		if (ret)
			dsi_dcs_backlight(p, true);
	}
	if (!ret)
		p->power = on ? LCD_POWER_ON : LCD_POWER_OFF;
unlock:
	mutex_unlock(&p->lock);

	return ret;
}

static int dsi_dcs_get_power(struct lcd_device *lcd)
{
	struct dsi_dcs_lcd *p = lcd_get_data(lcd);

	return p->power;
}

static bool dsi_dcs_controls_device(struct lcd_device *lcd, struct device *display)
{
	struct dsi_dcs_lcd *p = lcd_get_data(lcd);

	/* Only the display we sit behind, not every framebuffer */
	return !display || !p->display || display->of_node == p->display;
}

static const struct lcd_ops dsi_dcs_lcd_ops = {
	.get_power = dsi_dcs_get_power,
	.set_power = dsi_dcs_set_power,
	.controls_device = dsi_dcs_controls_device,
};

static void dsi_dcs_put_node(void *np)
{
	of_node_put(np);
}

static int dsi_dcs_lcd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lcd_device *lcd;
	struct dsi_dcs_lcd *p;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->power = LCD_POWER_ON;	/* the bootloader left it on */
	ret = devm_mutex_init(dev, &p->lock);
	if (ret)
		return ret;

	p->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(p->base))
		return PTR_ERR(p->base);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	p->buf = dmam_alloc_coherent(dev, 16, &p->buf_dma, GFP_KERNEL);
	if (!p->buf)
		return -ENOMEM;

	p->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(p->backlight))
		return dev_err_probe(dev, PTR_ERR(p->backlight), "backlight\n");

	p->display = of_parse_phandle(dev->of_node, "display", 0);
	if (p->display) {
		ret = devm_add_action_or_reset(dev, dsi_dcs_put_node, p->display);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, p);
	lcd = devm_lcd_device_register(dev, "panel", dev, p, &dsi_dcs_lcd_ops);
	return PTR_ERR_OR_ZERO(lcd);
}

/*
 * Put the panel to sleep before a reboot or power off, so that the next
 * bootloader finds it switched off, as after a stock shutdown, rather than
 * cut off in the middle of video. This applies even while continuous splash
 * is still preserved.
 */
static void dsi_dcs_lcd_shutdown(struct platform_device *pdev)
{
	struct dsi_dcs_lcd *p = platform_get_drvdata(pdev);

	if (!p)
		return;
	mutex_lock(&p->lock);
	if (p->power == LCD_POWER_ON && !dsi_dcs_panel_off(p))
		p->power = LCD_POWER_OFF;
	mutex_unlock(&p->lock);
}

static const struct of_device_id dsi_dcs_lcd_of_match[] = {
	{ .compatible = "qcom,dsi-dcs-lcd-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, dsi_dcs_lcd_of_match);

static struct platform_driver dsi_dcs_lcd_driver = {
	.driver = {
		.name = "qcom-dsi-dcs-lcd",
		.of_match_table = dsi_dcs_lcd_of_match,
	},
	.probe = dsi_dcs_lcd_probe,
	.shutdown = dsi_dcs_lcd_shutdown,
};
module_platform_driver(dsi_dcs_lcd_driver);

MODULE_DESCRIPTION("DCS panel power through a running Qualcomm DSI host");
MODULE_LICENSE("GPL");
