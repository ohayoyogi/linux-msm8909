// SPDX-License-Identifier: GPL-2.0-only
/* Experimental MSM8909 bootloader video-pipeline handover. No cold modeset. */
#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_plane_helper.h>
#include <drm/drm_encoder.h>
#include <drm/drm_vblank.h>

#define IRQ_EN 0x20
#define IRQ_STATUS 0x24
#define IRQ_CLEAR 0x28
#define SOF BIT(15)
#define UNDERFLOW BIT(16)
#define DMA_CFG 0x00
#define DMA_ADDR 0x08
#define DMA_STRIDE 0x0c
#define VIDEO_EN 0x00
#define MDP_DISPLAY_STATUS 0x38
#define DMA_BUSY (BIT(6) | BIT(11))
/* Clocks in DT order: ahb, axi, mdp, vsync, byte0, esc0, pclk0 */
#define NUM_CLKS 7
static const int gated_clks[] = { 2, 3, 4, 6 };	/* mdp, vsync, byte0, pclk0 */

static int pack_pattern = -1;
module_param(pack_pattern, int, 0444);
MODULE_PARM_DESC(pack_pattern, "DMA pack pattern: -1 preserves lk2nd, 0..63 overrides");

struct mdp3_pipe {
	struct drm_crtc crtc;
	struct drm_plane plane;
	struct drm_encoder encoder;
};

struct mdp3_lite {
	struct drm_device drm;
	bool degraded;
	struct mdp3_pipe pipe;
	struct drm_connector connector;
	void __iomem *mdp, *dma, *video, *dsi;
	struct backlight_device *bl;
	struct clk_bulk_data *clks;
	int nclks;
	struct regulator_bulk_data supplies[4];
	spinlock_t lock;
	struct completion flipped;
	u32 addr, stride, cfg;
	unsigned int pending;
	bool asleep, sof_warned;
	/*
	 * Blanked: the video engine is stopped and its clocks are off. No register
	 * of the MDP or the DSI host may be touched then (an access hangs the bus),
	 * so a flip only records the buffer for enable() to program.
	 */
	bool gated, can_gate, dma_dirty;
	u32 base_cfg;
	int irq;
	struct drm_framebuffer *held_fb;
	/*
	 * System sleep: from PM_SUSPEND_PREPARE to PM_POST_SUSPEND the hardware stays
	 * blanked; relight says whether the display is to be lit again afterwards.
	 */
	struct notifier_block pm_nb;
	bool sleeping, relight;
	u8 *cmd;
	dma_addr_t cmd_dma;
};
#define to_mdp3(d) container_of(d, struct mdp3_lite, drm)
static const struct drm_display_mode fixed_mode = {
	DRM_MODE("480x854", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		 31104, 480, 544, 548, 600, 0, 854, 860, 861, 864, 0, 0),
};

static int dcs(struct mdp3_lite *m, u8 cmd, bool lp)
{
	u32 ctrl = readl(m->dsi + 4), dma = readl(m->dsi + 0x3c), v;
	int ret;

	m->cmd[0] = cmd; m->cmd[1] = 0;
	m->cmd[2] = 0x05; m->cmd[3] = BIT(7);
	dma_wmb();
	writel(ctrl | BIT(2), m->dsi + 4);
	writel(BIT(28) | (lp ? BIT(26) : 0), m->dsi + 0x3c);
	/* Preserve interrupt enables: status and enable bits share this register. */
	v = readl(m->dsi + 0x110) & (BIT(1) | BIT(9) | BIT(17) | BIT(21) | BIT(25));
	writel(v | BIT(16), m->dsi + 0x110);
	ret = readl_poll_timeout(m->dsi + 0x110, v, v & BIT(16), 100, 50000);
	if (ret)
		goto restore;
	v &= (BIT(1) | BIT(9) | BIT(17) | BIT(21) | BIT(25));
	writel(v | BIT(0), m->dsi + 0x110);
	writel(m->cmd_dma, m->dsi + 0x48);
	writel(4, m->dsi + 0x4c);
	/* Order command address and length before starting the DMA engine. */
	wmb();
	writel(1, m->dsi + 0x90);
	ret = readl_poll_timeout(m->dsi + 0x110, v, v & BIT(0), 100, 200000);
	writel((v & (BIT(1) | BIT(9) | BIT(17) | BIT(21) | BIT(25))) | BIT(0), m->dsi + 0x110);
restore:
	writel(dma, m->dsi + 0x3c);
	writel(ctrl, m->dsi + 4);
	return ret;
}

static void panel_power(struct mdp3_lite *m, bool on)
{
	int ret;

	if (m->asleep == !on)
		return;
	if (on) {
		ret = dcs(m, 0x11, true);
		msleep(120);
		ret = ret ?: dcs(m, 0x29, true);
	} else {
		backlight_disable(m->bl);
		ret = dcs(m, 0x28, false);
		msleep(20);
		ret = ret ?: dcs(m, 0x10, false);
		msleep(100);
	}
	if (ret) {
		dev_err(m->drm.dev, "DCS power transition failed: %d\n", ret);
		return;
	}
	m->asleep = !on;
	if (on)
		backlight_enable(m->bl);
}

static irqreturn_t mdp3_irq(int irq, void *data)
{
	struct mdp3_lite *m = data;
	u32 status;
	bool done = false;
	unsigned long flags;

	/* Serialize raw-status polling against a late hardware IRQ. */
	spin_lock_irqsave(&m->lock, flags);
	status = readl(m->mdp + IRQ_STATUS) & (SOF | UNDERFLOW);
	if (!status) {
		spin_unlock_irqrestore(&m->lock, flags);
		return IRQ_NONE;
	}
	writel(status, m->mdp + IRQ_CLEAR);
	if (status & UNDERFLOW)
		dev_warn_ratelimited(m->drm.dev, "scanout underflow\n");
	if (status & SOF) {
		if (m->pending == 2) {
			if (readl(m->dma + DMA_CFG) != m->cfg)
				writel(m->cfg, m->dma + DMA_CFG);
			if (readl(m->dma + DMA_STRIDE) != m->stride)
				writel(m->stride, m->dma + DMA_STRIDE);
			dma_wmb();
			writel(m->addr, m->dma + DMA_ADDR);
			readl(m->dma + DMA_ADDR);
			m->pending = 1;
		} else if (m->pending == 1) {
			m->pending = 0;
			done = true;
		}
		drm_crtc_handle_vblank(&m->pipe.crtc);
	}
	if (done)
		complete(&m->flipped);
	spin_unlock_irqrestore(&m->lock, flags);
	return IRQ_HANDLED;
}

static enum drm_mode_status mode_valid(struct drm_crtc *crtc,
				       const struct drm_display_mode *mode)
{
	return drm_mode_equal(mode, &fixed_mode) ? MODE_OK : MODE_BAD;
}

static int plane_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *p = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *c = p->crtc ? drm_atomic_get_new_crtc_state(state, p->crtc) : NULL;
	int ret;

	ret = drm_atomic_helper_check_plane_state(p, c, DRM_PLANE_NO_SCALING,
						DRM_PLANE_NO_SCALING, false, false);
	if (ret || !p->visible)
		return ret;
	if (p->fb->pitches[0] > 0xffff || p->fb->pitches[0] & 3)
		return -EINVAL;
	return 0;
}

/* Preserve output selection, dither, alignment and component depth (as lk2nd set them). */
static u32 dma_cfg(struct mdp3_lite *m, struct drm_framebuffer *fb)
{
	u32 cfg = m->base_cfg;

	if (pack_pattern >= 0)
		cfg = (cfg & ~GENMASK(13, 8)) | (pack_pattern << 8);
	return cfg | (fb->format->format == DRM_FORMAT_XRGB8888 ? 2 << 25 : 0);
}

/* Write the CPU cache back before the MDP reads the buffer (see gem_create). */
static void sync_fb(struct drm_device *drm, struct drm_framebuffer *fb)
{
	struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, 0);

	if (obj && obj->map_noncoherent)
		dma_sync_single_for_device(drm_dev_dma_dev(drm), obj->dma_addr,
					   obj->base.size, DMA_TO_DEVICE);
}

static void update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct mdp3_lite *m = to_mdp3(plane->dev);
	struct mdp3_pipe *pipe = &m->pipe;
	struct drm_plane_state *p = pipe->plane.state;
	struct drm_framebuffer *fb = p->fb;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	if (fb)
		sync_fb(plane->dev, fb);
	if (fb && m->gated) {
		drm_framebuffer_get(fb);
		spin_lock_irqsave(&m->lock, flags);
		m->addr = drm_fb_dma_get_gem_addr(fb, p, 0);
		m->stride = fb->pitches[0];
		m->cfg = dma_cfg(m, fb);
		m->dma_dirty = true;
		spin_unlock_irqrestore(&m->lock, flags);
		/* Nothing scans out while blanked: the old buffer can go now. */
		if (m->held_fb)
			drm_framebuffer_put(m->held_fb);
		m->held_fb = fb;
		goto send_event;
	}
	if (fb) {
		drm_framebuffer_get(fb);
		reinit_completion(&m->flipped);
		spin_lock_irqsave(&m->lock, flags);
		m->addr = drm_fb_dma_get_gem_addr(fb, p, 0);
		m->stride = fb->pitches[0];
		m->cfg = dma_cfg(m, fb);
		m->pending = 2;
		spin_unlock_irqrestore(&m->lock, flags);
		if (!wait_for_completion_timeout(&m->flipped, msecs_to_jiffies(50))) {
			unsigned int tries;
			bool applied;

			if (!m->sof_warned) {
				dev_warn(m->drm.dev, "SOF IRQ missing; polling/timer fallback, video stays on\n");
				m->sof_warned = true;
			}
			/* Raw status can still expose SOF when the GIC IRQ is missing. */
			for (tries = 0; tries < 500; tries++) {
				mdp3_irq(0, m);
				if (try_wait_for_completion(&m->flipped))
					break;
				usleep_range(100, 200);
			}
			spin_lock_irqsave(&m->lock, flags);
			applied = m->pending != 2;
			if (m->pending == 2 &&
			    readl(m->dma + DMA_CFG) == m->cfg &&
			    readl(m->dma + DMA_STRIDE) == m->stride) {
				/* Address-only flips may tear without an observed SOF. */
				dma_wmb();
				writel(m->addr, m->dma + DMA_ADDR);
				readl(m->dma + DMA_ADDR);
				applied = true;
			}
			m->pending = 0;
			spin_unlock_irqrestore(&m->lock, flags);
			/* Retain old and new buffers for two complete 60 Hz frames. */
			msleep(34);
			drm_crtc_handle_vblank(&pipe->crtc);
			if (!applied) {
				/* Never change format/stride without a real (possibly polled) SOF. */
				dev_warn_ratelimited(m->drm.dev, "no SOF for source change; retaining previous scanout\n");
				drm_framebuffer_put(fb);
				goto send_event;
			}
		}
		if (m->held_fb)
			drm_framebuffer_put(m->held_fb);
		m->held_fb = fb;
	}
send_event:
	spin_lock_irqsave(&m->drm.event_lock, flags);
	event = pipe->crtc.state->event;
	pipe->crtc.state->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(&pipe->crtc, event);
	spin_unlock_irqrestore(&m->drm.event_lock, flags);
}

/*
 * Blank: with the panel asleep, stop the video engine (no more scanout reads from
 * memory) and switch off the clocks that only it and the DSI link use. The bus
 * clocks (ahb, axi) and esc0 stay on. Checked on the KYF31: the engine restarts
 * at the same timing once the clocks are back, and the panel shows the picture.
 */
static void video_off(struct mdp3_lite *m)
{
	u32 v;
	int i;

	if (m->gated || !m->can_gate)
		return;
	writel(0, m->video + VIDEO_EN);
	if (readl_poll_timeout(m->mdp + MDP_DISPLAY_STATUS, v, !(v & DMA_BUSY), 100, 100000)) {
		dev_warn(m->drm.dev, "DMA still busy after video off; keeping clocks on\n");
		writel(1, m->video + VIDEO_EN);
		return;
	}
	disable_irq(m->irq);
	for (i = 0; i < ARRAY_SIZE(gated_clks); i++)
		clk_disable_unprepare(m->clks[gated_clks[i]].clk);
	m->gated = true;
}

static void video_on(struct mdp3_lite *m)
{
	unsigned long flags;
	u32 v;
	int i;

	if (!m->gated)
		return;
	for (i = ARRAY_SIZE(gated_clks) - 1; i >= 0; i--)
		WARN_ON(clk_prepare_enable(m->clks[gated_clks[i]].clk));
	m->gated = false;
	spin_lock_irqsave(&m->lock, flags);
	/* Stopped engine: a new buffer can be programmed directly. */
	if (m->dma_dirty) {
		writel(m->cfg, m->dma + DMA_CFG);
		writel(m->stride, m->dma + DMA_STRIDE);
		dma_wmb();
		writel(m->addr, m->dma + DMA_ADDR);
		m->dma_dirty = false;
	}
	m->pending = 0;
	writel(SOF | UNDERFLOW, m->mdp + IRQ_CLEAR);
	spin_unlock_irqrestore(&m->lock, flags);
	writel(1, m->video + VIDEO_EN);
	if (readl_poll_timeout(m->mdp + IRQ_STATUS, v, v & SOF, 1000, 100000))
		dev_err(m->drm.dev, "no SOF after video on: dsi_status=%08x\n", readl(m->dsi + 8));
	enable_irq(m->irq);
}

static void enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct mdp3_lite *m = to_mdp3(crtc->dev);
	const struct drm_vblank_crtc_config config = { .offdelay_ms = 0 };

	if (m->sleeping) {
		/* Lit after system sleep, by the PM notifier. */
		m->relight = true;
		drm_crtc_vblank_on_config(crtc, &config);
		return;
	}
	video_on(m);
	/* Software counting must stay active because SOF is never hardware-masked. */
	drm_crtc_vblank_on_config(crtc, &config);
	panel_power(m, true);
}

static void disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct mdp3_lite *m = to_mdp3(crtc->dev);

	if (m->sleeping)
		m->relight = false;
	panel_power(m, false);
	drm_crtc_vblank_off(crtc);
	/* Only with the panel really asleep: an awake panel would show garbage. */
	if (m->asleep)
		video_off(m);
}

static int crtc_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *c = drm_atomic_get_new_crtc_state(state, crtc);

	if (c->enable) {
		int ret = drm_atomic_helper_check_crtc_primary_plane(c);

		if (ret)
			return ret;
	}
	return drm_atomic_add_affected_planes(state, crtc);
}

/* SOF stays enabled while the inherited video engine runs, including DPMS off. */
static int enable_vblank(struct drm_crtc *crtc)
{
	return 0;
}

static void disable_vblank(struct drm_crtc *crtc)
{
}

static const struct drm_plane_funcs plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const struct drm_plane_helper_funcs plane_helpers = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = plane_check,
	.atomic_update = update,
	.atomic_disable = update,
};

static const struct drm_crtc_funcs crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = enable_vblank,
	.disable_vblank = disable_vblank,
};

static const struct drm_crtc_helper_funcs crtc_helpers = {
	.mode_valid = mode_valid,
	.atomic_check = crtc_check,
	.atomic_enable = enable,
	.atomic_disable = disable,
};

static const struct drm_encoder_funcs encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int get_modes(struct drm_connector *connector)
{
	struct drm_display_mode *mode = drm_mode_duplicate(connector->dev, &fixed_mode);

	if (!mode)
		return -ENOMEM;
	drm_mode_probed_add(connector, mode);
	return 1;
}
static const struct drm_connector_helper_funcs connector_helpers = { .get_modes = get_modes };
static const struct drm_connector_funcs connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes, .destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};
static const struct drm_mode_config_funcs mode_funcs = {
	.fb_create = drm_gem_fb_create, .atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};
/*
 * Dumb buffers get a cached CPU mapping. A pixman compositor (phoc) blends into
 * the buffer in place, and every read of a write-combined buffer goes to DRAM:
 * a key press cost phoc about 25 ms per frame. update() cleans the cache instead.
 */
static struct drm_gem_object *mdp3_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_dma_object *obj = kzalloc_obj(*obj);

	if (!obj)
		return ERR_PTR(-ENOMEM);
	obj->map_noncoherent = true;
	return &obj->base;
}
DEFINE_DRM_GEM_DMA_FOPS(mdp3_fops);
static const struct drm_driver mdp3_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &mdp3_fops, DRM_GEM_DMA_DRIVER_OPS,
	.gem_create_object = mdp3_gem_create_object,
	.name = "msm-mdp3-lite", .desc = "MSM8909 splash handover", .major = 1,
};
static void stop_irq(void *data)
{
	struct mdp3_lite *m = data;

	writel(0, m->mdp + IRQ_EN);
}
static int adopt(struct platform_device *pdev, struct mdp3_lite *m)
{
	struct device *dev = &pdev->dev;
	static const u32 formats[] = { DRM_FORMAT_XRGB8888, DRM_FORMAT_RGB888 };
	int ret, irq, i;
	struct device_node *np;
	struct resource splash;
	u32 addr, stride, v;

	/*
	 * Deliberate lifetime holds, including probe failure and partial enable.
	 * Bulk enable rollback/devres disable could extinguish lk2nd's scanout.
	 * Non-devm handles and successful votes stay owned until reboot; no
	 * cleanup may disable a rail/gate inherited from the bootloader.
	 */
	for (i = 0; i < ARRAY_SIZE(m->supplies); i++) {
		ret = regulator_enable(m->supplies[i].consumer);
		if (ret)
			return dev_err_probe(dev, ret, "holding supply %d\n", i);
	}
	for (i = 0; i < m->nclks; i++) {
		ret = clk_prepare_enable(m->clks[i].clk);
		if (ret)
			return dev_err_probe(dev, ret, "holding clock %d\n", i);
	}
	if (!(readl(m->video + VIDEO_EN) & 1) ||
	    (readl(m->dma + DMA_CFG) & GENMASK(20, 19)) != (3 << 19) ||
	    readl(m->dma + 4) != (854 << 16 | 480) ||
	    !(readl(m->dsi + 4) & BIT(1)))
		return dev_err_probe(dev, -ENODEV, "480x854 bootloader video required\n");
	/*
	 * On some boots the bootloader leaves the pipeline configured but stalled
	 * (dark panel, DSI video engine stuck busy, no VIDEO_DONE). Require a
	 * start of frame before taking over, so that such a boot stays degraded
	 * instead of waiting on vblanks that never come.
	 */
	writel(SOF, m->mdp + IRQ_CLEAR);
	if (readl_poll_timeout(m->mdp + IRQ_STATUS, v, v & SOF, 1000, 100000)) {
		dev_err(dev, "inherited video stalled: status=%08x display=%08x dsi_status=%08x dma_cfg=%08x\n",
			readl(m->mdp + IRQ_STATUS), readl(m->mdp + 0x38),
			readl(m->dsi + 8), readl(m->dma + DMA_CFG));
		return -EIO;
	}
	/* A disabled simplefb cannot reserve memory without lk2nd's handoff. */
	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	ret = np ? of_address_to_resource(np, 0, &splash) : -EINVAL;
	of_node_put(np);
	if (ret)
		return dev_err_probe(dev, ret, "reserved splash required\n");
	addr = readl(m->dma + DMA_ADDR);
	stride = readl(m->dma + DMA_STRIDE);
	if (addr < splash.start || !stride ||
	    (u64)addr + (u64)stride * 854 > (u64)splash.end + 1)
		return dev_err_probe(dev, -EINVAL, "splash outside reserved memory\n");
	m->cmd = dmam_alloc_coherent(dev, 16, &m->cmd_dma, GFP_KERNEL);
	if (!m->cmd)
		return -ENOMEM;
	ret = drmm_mode_config_init(&m->drm);
	if (ret)
		return ret;
	m->drm.mode_config.funcs = &mode_funcs;
	m->drm.mode_config.min_width = m->drm.mode_config.max_width = 480;
	m->drm.mode_config.min_height = m->drm.mode_config.max_height = 854;
	ret = drm_connector_init(&m->drm, &m->connector, &connector_funcs, DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&m->connector, &connector_helpers);
	ret = drm_universal_plane_init(&m->drm, &m->pipe.plane, 1, &plane_funcs,
			formats, ARRAY_SIZE(formats), NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&m->pipe.plane, &plane_helpers);
	ret = drm_crtc_init_with_planes(&m->drm, &m->pipe.crtc, &m->pipe.plane,
					NULL, &crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&m->pipe.crtc, &crtc_helpers);
	ret = drm_encoder_init(&m->drm, &m->pipe.encoder, &encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	m->pipe.encoder.possible_crtcs = 1;
	ret = drm_connector_attach_encoder(&m->connector, &m->pipe.encoder);
	if (ret)
		return ret;
	ret = drm_vblank_init(&m->drm, 1);
	if (ret)
		return ret;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	writel(0, m->mdp + IRQ_EN);
	writel(SOF | UNDERFLOW, m->mdp + IRQ_CLEAR);
	m->irq = irq;
	m->base_cfg = readl(m->dma + DMA_CFG) & ~GENMASK(26, 25);
	m->can_gate = m->nclks == NUM_CLKS;
	if (!m->can_gate)
		dev_warn(dev, "%d clocks, expected %d: no clock gating while blanked\n",
			 m->nclks, NUM_CLKS);
	ret = devm_request_irq(dev, irq, mdp3_irq, 0, dev_name(dev), m);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, stop_irq, m);
	if (ret)
		return ret;
	writel(SOF | UNDERFLOW, m->mdp + IRQ_EN);
	drm_mode_config_reset(&m->drm);
	/* No fbdev client: keep the splash untouched until the first userspace commit. */
	dev_info(dev, "adopting splash addr=%08x stride=%u config=%08x\n",
		 addr, stride, readl(m->dma + DMA_CFG));
	return drm_dev_register(&m->drm, 0);
}
/*
 * The PM core skips this device (see probe()), so nothing stops a lit display for
 * system sleep, and the video engine would keep reading memory while the CPU
 * cluster and L2 power down. On the KYF31 that leaves suspend-to-idle hung for
 * good (no CPU wakes again). Blank the hardware as the shell does before it asks
 * for sleep, below the DRM state, and light it again afterwards unless userspace
 * switched the display off meanwhile.
 */
static int mdp3_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct mdp3_lite *m = container_of(nb, struct mdp3_lite, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		if (!m->can_gate)
			break;
		drm_modeset_lock_all(&m->drm);
		m->relight = !m->gated;
		if (m->relight) {
			panel_power(m, false);
			if (m->asleep)
				video_off(m);
		}
		/* Until PM_POST_SUSPEND, enable() only records that it is wanted. */
		m->sleeping = true;
		drm_modeset_unlock_all(&m->drm);
		break;
	case PM_POST_SUSPEND:
		if (!m->sleeping)
			break;
		drm_modeset_lock_all(&m->drm);
		m->sleeping = false;
		if (m->relight) {
			video_on(m);
			panel_power(m, true);
		}
		drm_modeset_unlock_all(&m->drm);
		break;
	}
	return NOTIFY_DONE;
}

static void mdp3_pm_unregister(void *data)
{
	struct mdp3_lite *m = data;

	unregister_pm_notifier(&m->pm_nb);
}

static int probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mdp3_lite *m;
	int ret;

	if (pack_pattern < -1 || pack_pattern > 63)
		return -EINVAL;
	m = devm_drm_dev_alloc(dev, &mdp3_driver, struct mdp3_lite, drm);
	if (IS_ERR(m))
		return PTR_ERR(m);
	platform_set_drvdata(pdev, m);
	spin_lock_init(&m->lock);
	init_completion(&m->flipped);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	m->mdp = devm_platform_ioremap_resource(pdev, 0);
	m->dma = devm_platform_ioremap_resource(pdev, 1);
	m->video = devm_platform_ioremap_resource(pdev, 2);
	m->dsi = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(m->mdp) || IS_ERR(m->dma) || IS_ERR(m->video) || IS_ERR(m->dsi))
		return -ENODEV;
	m->bl = devm_of_find_backlight(dev);
	if (IS_ERR(m->bl))
		return dev_err_probe(dev, PTR_ERR(m->bl), "backlight\n");
	m->supplies[0].supply = "vdda";
	m->supplies[1].supply = "vdd";
	m->supplies[2].supply = "vddio";
	m->supplies[3].supply = "vddio-pll";
	ret = regulator_bulk_get(dev, 4, m->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");
	m->nclks = clk_bulk_get_all(dev, &m->clks);
	if (m->nclks < 0)
		return m->nclks;
	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		pm_runtime_disable(dev);
		return ret;
	}
	/*
	 * Neither the panel nor the DSI PLL can be brought back from cold, so the
	 * MDSS GDSC must stay on across system sleep: genpd would power it off once
	 * this, its only device, is suspended. Keep the PM core away from us; the
	 * engine and its clocks are already off while the display is blanked.
	 */
	dev_pm_syscore_device(dev, true);
	/*
	 * From here on lk2nd's scanout depends on our votes. Failing probe would
	 * detach the device from its power domain (PD_FLAG_DETACH_POWER_OFF) and let
	 * the MDSS GDSC collapse, so a failure only leaves us bound without DRM.
	 */
	ret = adopt(pdev, m);
	if (ret) {
		dev_err(dev, "adoption failed (%d); keeping the splash, no DRM device\n", ret);
		m->degraded = true;
		return 0;
	}
	m->pm_nb.notifier_call = mdp3_pm_notify;
	ret = register_pm_notifier(&m->pm_nb);
	if (!ret)
		ret = devm_add_action_or_reset(dev, mdp3_pm_unregister, m);
	if (ret)
		dev_warn(dev, "no PM notifier (%d): a lit display may hang system sleep\n", ret);
	return 0;
}
static void remove_driver(struct platform_device *pdev)
{
	struct mdp3_lite *m = platform_get_drvdata(pdev);
	u32 v;

	if (m->degraded)
		return;
	drm_dev_unplug(&m->drm);
	drm_atomic_helper_shutdown(&m->drm);
	/* Registers are only reachable with the clocks on; the engine restarts. */
	video_on(m);
	/* DMA must not outlive GEM buffers on unbind. */
	writel(0, m->video + VIDEO_EN);
	if (readl_poll_timeout(m->mdp + 0x38, v, !(v & (BIT(6) | BIT(11))), 100, 100000)) {
		dev_err(m->drm.dev, "DMA still busy; retaining scanout references\n");
		return;
	}
	if (m->held_fb) {
		drm_framebuffer_put(m->held_fb);
		m->held_fb = NULL;
	}
}
/* Leave the panel asleep for the next bootloader, as after a stock shutdown. */
static void shutdown_driver(struct platform_device *pdev)
{
	struct mdp3_lite *m = platform_get_drvdata(pdev);

	if (!m || m->degraded)
		return;
	drm_atomic_helper_shutdown(&m->drm);
	/*
	 * Hand the next bootloader what it has always found: the video engine running,
	 * its clocks on, the panel asleep.
	 */
	video_on(m);
	/* Before the first userspace commit the CRTC state is off but the panel is on. */
	panel_power(m, false);
}
static const struct of_device_id mdp3_match[] = {
	{ .compatible = "qcom,msm8909-mdp3-lite" }, { }
};
MODULE_DEVICE_TABLE(of, mdp3_match);
static struct platform_driver mdp3_platform = {
	.probe = probe, .remove = remove_driver, .shutdown = shutdown_driver,
	.driver = { .name = "msm-mdp3-lite", .of_match_table = mdp3_match,
		    .suppress_bind_attrs = true },
};
module_platform_driver(mdp3_platform);
MODULE_DESCRIPTION("Experimental MSM8909 bootloader pipeline DRM handover");
MODULE_LICENSE("GPL");
