// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the LDT LD7032 driving a 128x36 monochrome OLED over I2C: the outer
 * display of the Kyocera KYF31 flip phone.
 *
 * Sequences and image format from Kyocera's disp_ext_sub_*.c and the stock device tree
 * (KYF31, Android 5.1, GPL). A sequence is a list of entries { kind, length, payload }:
 * kind 0x01 writes the payload to the controller, 0x10 waits the payload in microseconds
 * (big endian) and 0x20 sets a signal (payload: which, level) where 0 is the VH supply
 * switch and 1 the reset line (raw levels). The image is 1 bit per pixel, most
 * significant bit first, written after register 0x08.
 */

#include <linux/bitrev.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_modes.h>
#include <drm/drm_probe_helper.h>

#define LD7032_WIDTH		128
#define LD7032_HEIGHT		36
#define LD7032_PITCH		(LD7032_WIDTH / 8)
#define LD7032_REG_RAM		0x08

#define LD7032_CMD		0x01
#define LD7032_WAIT		0x10
#define LD7032_SIG		0x20
#define LD7032_SIG_VH		0
#define LD7032_SIG_RESET	1

static const u8 ld7032_pwron[] = {
	0x20, 0x02, 0x01, 0x01,
	0x10, 0x02, 0x04, 0x4c,
};

static const u8 ld7032_on[] = {
	0x20, 0x02, 0x00, 0x01,
	0x10, 0x02, 0x27, 0x10,
	0x20, 0x02, 0x01, 0x00,
	0x10, 0x02, 0x00, 0x32,
	0x20, 0x02, 0x01, 0x01,
	0x10, 0x02, 0x04, 0x4c,
	0x01, 0x02, 0x02, 0x00,
	0x01, 0x02, 0x14, 0x01,
	0x01, 0x02, 0x1a, 0x05,
	0x01, 0x02, 0x1d, 0x00,
	0x01, 0x02, 0x09, 0x00,
	0x01, 0x03, 0x30, 0x00, 0x7f,
	0x01, 0x03, 0x32, 0x00, 0x23,
	0x01, 0x02, 0x38, 0x00,
	0x01, 0x02, 0x39, 0x00,
	0x01, 0x02, 0x34, 0x00,
	0x01, 0x02, 0x35, 0x0f,
	0x01, 0x02, 0x36, 0x00,
	0x01, 0x02, 0x37, 0x23,
	0x01, 0x02, 0x10, 0x04,
	0x01, 0x02, 0x16, 0x00,
	0x01, 0x02, 0x12, 0x56,
	0x01, 0x02, 0x18, 0x0e,
	0x01, 0x02, 0x44, 0x02,
	0x01, 0x02, 0x48, 0x03,
	0x01, 0x02, 0x17, 0x00,
	0x01, 0x02, 0x13, 0x00,
	0x01, 0x02, 0x1c, 0x00,
	0x01, 0x02, 0x3f, 0x11,
	0x01, 0x02, 0x3d, 0x01,
	0x01, 0x02, 0xc0, 0x00,
	0x01, 0x02, 0xc2, 0x00,
	0x01, 0x02, 0xc3, 0x00,
	0x01, 0x02, 0xc4, 0x00,
	0x01, 0x02, 0xcc, 0x00,
	0x01, 0x02, 0xcd, 0x00,
	0x01, 0x02, 0xce, 0x02,
	0x01, 0x02, 0x14, 0x00,
};

static const u8 ld7032_post_on[] = {
	0x01, 0x02, 0x02, 0x01,
};

static const u8 ld7032_off[] = {
	0x01, 0x02, 0x02, 0x00,
	0x01, 0x02, 0x14, 0x01,
	0x20, 0x02, 0x01, 0x00,
	0x10, 0x02, 0x00, 0x32,
	0x20, 0x02, 0x01, 0x01,
	0x10, 0x02, 0x04, 0x4c,
	0x20, 0x02, 0x00, 0x00,
	0x10, 0x02, 0xc3, 0x50,
};

static const u8 ld7032_ram_wr[] = {
	0x01, 0x02, 0x38, 0x00,
	0x01, 0x02, 0x39, 0x00,
	0x01, 0x02, 0x34, 0x00,
	0x01, 0x02, 0x35, 0x0f,
	0x01, 0x02, 0x36, 0x00,
	0x01, 0x02, 0x37, 0x23,
};
struct ld7032 {
	struct drm_device drm;
	struct i2c_client *client;
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *vh;
	struct gpio_desc *reset;
	bool first_frame;

	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	u8 tx[1 + LD7032_PITCH * LD7032_HEIGHT];
};

static struct ld7032 *to_ld7032(struct drm_device *drm)
{
	return container_of(drm, struct ld7032, drm);
}

static int ld7032_run(struct ld7032 *ld, const u8 *seq, size_t len)
{
	size_t i = 0;
	int ret;

	while (i + 2 <= len) {
		u8 kind = seq[i], n = seq[i + 1];
		const u8 *p = &seq[i + 2];
		u32 us = 0;
		int k;

		if (i + 2 + n > len)
			return -EINVAL;
		switch (kind) {
		case LD7032_CMD:
			ret = i2c_master_send(ld->client, p, n);
			if (ret != n)
				return ret < 0 ? ret : -EIO;
			break;
		case LD7032_WAIT:
			for (k = 0; k < n; k++)
				us = us << 8 | p[k];
			fsleep(us);
			break;
		case LD7032_SIG:
			if (n == 2 && p[0] == LD7032_SIG_VH)
				gpiod_set_raw_value_cansleep(ld->vh, p[1]);
			else if (n == 2 && p[0] == LD7032_SIG_RESET)
				gpiod_set_raw_value_cansleep(ld->reset, p[1]);
			break;
		}
		i += 2 + n;
	}
	return 0;
}

#define LD7032_RUN(ld, name) ld7032_run(ld, ld7032_##name, sizeof(ld7032_##name))

static int ld7032_write_ram(struct ld7032 *ld)
{
	int ret = LD7032_RUN(ld, ram_wr);

	if (ret)
		return ret;
	ret = i2c_master_send(ld->client, ld->tx, sizeof(ld->tx));
	return ret == sizeof(ld->tx) ? 0 : (ret < 0 ? ret : -EIO);
}

static void ld7032_send(struct ld7032 *ld, struct drm_framebuffer *fb,
			const struct iosys_map *vmap, struct drm_format_conv_state *fmtcnv_state)
{
	struct drm_rect clip = DRM_RECT_INIT(0, 0, LD7032_WIDTH, LD7032_HEIGHT);
	unsigned int pitch = LD7032_PITCH;
	struct iosys_map dst;
	int i, ret;

	if (drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE))
		return;
	iosys_map_set_vaddr(&dst, &ld->tx[1]);
	drm_fb_xrgb8888_to_mono(&dst, &pitch, vmap, fb, &clip, fmtcnv_state);
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);

	/* DRM packs the leftmost pixel in bit 0, the panel wants it in bit 7 */
	for (i = 1; i < sizeof(ld->tx); i++)
		ld->tx[i] = bitrev8(ld->tx[i]);
	ld->tx[0] = LD7032_REG_RAM;

	ret = ld7032_write_ram(ld);
	if (ret) {
		/* As the stock driver does: switch the controller on again and retry once */
		LD7032_RUN(ld, on);
		msleep(20);
		ld->first_frame = true;
		ret = ld7032_write_ram(ld);
	}
	if (ret) {
		drm_err_ratelimited(&ld->drm, "cannot write the image: %d\n", ret);
		return;
	}
	if (ld->first_frame) {
		LD7032_RUN(ld, post_on);	/* light it up once it has a picture */
		ld->first_frame = false;
	}
}

static void ld7032_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *old_state = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(plane_state);
	struct ld7032 *ld = to_ld7032(plane->dev);
	struct drm_rect rect;

	if (!plane_state->fb || !plane_state->crtc || !plane_state->crtc->state->active)
		return;
	/* The image always goes out whole: 577 bytes */
	if (drm_atomic_helper_damage_merged(old_state, plane_state, &rect) || ld->first_frame)
		ld7032_send(ld, plane_state->fb, &shadow->data[0], &shadow->fmtcnv_state);
}

static int ld7032_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;

	if (plane_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, plane_state->crtc);
	return drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						   DRM_PLANE_NO_SCALING, DRM_PLANE_NO_SCALING,
						   false, false);
}

static const struct drm_plane_helper_funcs ld7032_plane_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = ld7032_plane_atomic_check,
	.atomic_update = ld7032_plane_atomic_update,
};

static const struct drm_plane_funcs ld7032_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static void ld7032_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct ld7032 *ld = to_ld7032(crtc->dev);

	if (regulator_bulk_enable(ARRAY_SIZE(ld->supplies), ld->supplies)) {
		drm_err(&ld->drm, "cannot enable the supplies\n");
		return;
	}
	if (LD7032_RUN(ld, pwron) || LD7032_RUN(ld, on))
		drm_err(&ld->drm, "cannot switch the panel on\n");
	msleep(20);	/* it does not take the image straight away */
	ld->first_frame = true;
}

static void ld7032_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct ld7032 *ld = to_ld7032(crtc->dev);

	LD7032_RUN(ld, off);
	regulator_bulk_disable(ARRAY_SIZE(ld->supplies), ld->supplies);
}

static int ld7032_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	if (!crtc_state->enable)
		return 0;
	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static const struct drm_display_mode ld7032_mode = {
	DRM_SIMPLE_MODE(LD7032_WIDTH, LD7032_HEIGHT, 26, 7),
};

static enum drm_mode_status ld7032_crtc_mode_valid(struct drm_crtc *crtc,
						   const struct drm_display_mode *mode)
{
	return drm_crtc_helper_mode_valid_fixed(crtc, mode, &ld7032_mode);
}

static const struct drm_crtc_helper_funcs ld7032_crtc_helper_funcs = {
	.mode_valid = ld7032_crtc_mode_valid,
	.atomic_check = ld7032_crtc_atomic_check,
	.atomic_enable = ld7032_crtc_atomic_enable,
	.atomic_disable = ld7032_crtc_atomic_disable,
};

static const struct drm_crtc_funcs ld7032_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs ld7032_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int ld7032_connector_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ld7032_mode);
}

static const struct drm_connector_helper_funcs ld7032_connector_helper_funcs = {
	.get_modes = ld7032_connector_get_modes,
};

static const struct drm_connector_funcs ld7032_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/*
 * The controller and the I2C pull-ups are only powered while the CRTC is on: enable it
 * before the planes are updated, not after as the default commit order does.
 */
static const struct drm_mode_config_helper_funcs ld7032_mode_config_helper_funcs = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static const struct drm_mode_config_funcs ld7032_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_FOPS(ld7032_fops);

static const struct drm_driver ld7032_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &ld7032_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
	.name = "ld7032",
	.desc = "LDT LD7032 OLED",
	.major = 1,
	.minor = 0,
};

static const u32 ld7032_formats[] = { DRM_FORMAT_XRGB8888 };

static int ld7032_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct drm_device *drm;
	struct ld7032 *ld;
	int ret;

	ld = devm_drm_dev_alloc(dev, &ld7032_drm_driver, struct ld7032, drm);
	if (IS_ERR(ld))
		return PTR_ERR(ld);
	ld->client = client;
	drm = &ld->drm;
	i2c_set_clientdata(client, ld);

	ld->supplies[0].supply = "vdd";
	ld->supplies[1].supply = "vio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ld->supplies), ld->supplies);
	if (ret)
		return ret;
	/* Raw levels throughout, as the stock sequences give them */
	ld->vh = devm_gpiod_get(dev, "vh", GPIOD_ASIS);
	if (IS_ERR(ld->vh))
		return dev_err_probe(dev, PTR_ERR(ld->vh), "VH GPIO\n");
	ld->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ld->reset))
		return dev_err_probe(dev, PTR_ERR(ld->reset), "reset GPIO\n");
	gpiod_direction_output_raw(ld->vh, 0);
	gpiod_direction_output_raw(ld->reset, 0);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.funcs = &ld7032_mode_config_funcs;
	drm->mode_config.helper_private = &ld7032_mode_config_helper_funcs;
	drm->mode_config.min_width = drm->mode_config.max_width = LD7032_WIDTH;
	drm->mode_config.min_height = drm->mode_config.max_height = LD7032_HEIGHT;

	drm_plane_helper_add(&ld->plane, &ld7032_plane_helper_funcs);
	ret = drm_universal_plane_init(drm, &ld->plane, 0, &ld7032_plane_funcs,
				       ld7032_formats, ARRAY_SIZE(ld7032_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_enable_fb_damage_clips(&ld->plane);

	drm_crtc_helper_add(&ld->crtc, &ld7032_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &ld->crtc, &ld->plane, NULL, &ld7032_crtc_funcs, NULL);
	if (ret)
		return ret;

	ld->encoder.possible_crtcs = drm_crtc_mask(&ld->crtc);
	ret = drm_encoder_init(drm, &ld->encoder, &ld7032_encoder_funcs, DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ret;

	drm_connector_helper_add(&ld->connector, &ld7032_connector_helper_funcs);
	ret = drm_connector_init(drm, &ld->connector, &ld7032_connector_funcs,
				 DRM_MODE_CONNECTOR_Unknown);
	if (ret)
		return ret;
	ret = drm_connector_attach_encoder(&ld->connector, &ld->encoder);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	drm_client_setup(drm, NULL);
	return 0;
}

static void ld7032_remove(struct i2c_client *client)
{
	struct ld7032 *ld = i2c_get_clientdata(client);

	drm_dev_unplug(&ld->drm);
	drm_atomic_helper_shutdown(&ld->drm);
}

static void ld7032_shutdown(struct i2c_client *client)
{
	struct ld7032 *ld = i2c_get_clientdata(client);

	drm_atomic_helper_shutdown(&ld->drm);
}

static const struct of_device_id ld7032_of_match[] = {
	{ .compatible = "ldt,ld7032" },
	{ }
};
MODULE_DEVICE_TABLE(of, ld7032_of_match);

static struct i2c_driver ld7032_i2c_driver = {
	.driver = {
		.name = "ld7032",
		.of_match_table = ld7032_of_match,
	},
	.probe = ld7032_probe,
	.remove = ld7032_remove,
	.shutdown = ld7032_shutdown,
};
module_i2c_driver(ld7032_i2c_driver);

MODULE_DESCRIPTION("LDT LD7032 OLED driver");
MODULE_LICENSE("GPL");
