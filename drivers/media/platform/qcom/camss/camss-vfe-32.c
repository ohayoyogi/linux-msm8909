// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-32.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v3.2 (VFE32), as found
 * in MSM8909 and MSM8x10: the RDI (raw dump) paths and a Bayer pixel path, which
 * demosaics the sensor's data and writes NV12/NV21 through the encoder output.
 *
 * Register usage from msm_isp32.c in Qualcomm's camera_v2 driver:
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-gen1.h"

#define VFE_0_HW_VERSION		0x000

#define VFE_0_GLOBAL_RESET_CMD		0x004
#define VFE_0_GLOBAL_RESET_CMD_ALL	0x3ff

#define VFE_0_CGC_OVERRIDE		0x00c
#define VFE_0_CGC_OVERRIDE_ALL		0x07ffffff

#define VFE_0_MODULE_CFG		0x010
#define VFE_0_MODULE_CFG_DEMUX		BIT(2)
#define VFE_0_MODULE_CFG_DEMOSAIC	BIT(4)
#define VFE_0_MODULE_CFG_CROP		BIT(10)
#define VFE_0_MODULE_CFG_MAIN_SCALER	BIT(11)
#define VFE_0_MODULE_CFG_WB		BIT(12)
#define VFE_0_MODULE_CFG_CCM		BIT(14)
#define VFE_0_MODULE_CFG_RGB_LUT	BIT(15)
#define VFE_0_MODULE_CFG_COLOR_CONV	BIT(18)
#define VFE_0_MODULE_CFG_CHROMA_SUBS	BIT(23)

#define VFE_0_CORE_CFG			0x014

#define VFE_0_IRQ_CMD			0x018
#define VFE_0_IRQ_CMD_GLOBAL_CLEAR	BIT(0)

#define VFE_0_IRQ_MASK_0		0x01c
#define VFE_0_IRQ_MASK_0_CAMIF_SOF			BIT(0)
#define VFE_0_IRQ_MASK_0_PIX_REG_UPDATE			BIT(5)
#define VFE_0_IRQ_MASK_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 21)
#define VFE_0_IRQ_MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 6)
#define VFE_0_IRQ_MASK_1		0x020
#define VFE_0_IRQ_MASK_1_CAMIF_ERROR			BIT(0)
#define VFE_0_IRQ_MASK_1_VIOLATION			BIT(7)
#define VFE_0_IRQ_MASK_1_IMAGE_MASTER_OVERFLOW		GENMASK(14, 8)
#define VFE_0_IRQ_MASK_1_RESET_ACK			BIT(23)
#define VFE_0_IRQ_MASK_1_HALT_ACK			BIT(24)
#define VFE_0_IRQ_MASK_1_RDIn_SOF(n)			BIT((n) + 26)

#define VFE_0_IRQ_CLEAR_0		0x024
#define VFE_0_IRQ_CLEAR_1		0x028

#define VFE_0_IRQ_STATUS_0		0x02c
#define VFE_0_IRQ_STATUS_0_CAMIF_SOF			BIT(0)
#define VFE_0_IRQ_STATUS_0_PIX_REG_UPDATE		BIT(5)
#define VFE_0_IRQ_STATUS_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 21)
#define VFE_0_IRQ_STATUS_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 6)
#define VFE_0_IRQ_STATUS_1		0x030
#define VFE_0_IRQ_STATUS_1_CAMIF_ERROR			BIT(0)
#define VFE_0_IRQ_STATUS_1_VIOLATION			BIT(7)
#define VFE_0_IRQ_STATUS_1_IMAGE_MASTER_OVERFLOW	GENMASK(14, 8)
#define VFE_0_IRQ_STATUS_1_RESET_ACK			BIT(23)
#define VFE_0_IRQ_STATUS_1_HALT_ACK			BIT(24)
/* RDI start of frame, which is also when its register update takes effect */
#define VFE_0_IRQ_STATUS_1_RDIn_SOF(n)			BIT((n) + 26)

#define VFE_0_IRQ_COMPOSITE_MASK_0	0x034

#define VFE_0_BUS_CMD			0x038
#define VFE_0_BUS_CMD_Mx_RLD_CMD(x)	BIT(x)

#define VFE_0_BUS_CFG			0x03c
#define VFE_0_BUS_CFG_EN		0x9

#define VFE_0_BUS_XBAR_CFG_x(x)		(0x40 + 0x4 * ((x) / 4))
#define VFE_0_BUS_XBAR_CFG_x_SHIFT(x)	(((x) % 4) * 8)
#define VFE_0_BUS_XBAR_CFG_RDIn(n)	(0xa0 + 0x20 * (n))
/* Encoder output: Y, and the interleaved chroma pair (swapped for NV12) */
#define VFE_0_BUS_XBAR_CFG_ENC_Y	0x00
#define VFE_0_BUS_XBAR_CFG_ENC_CBCR	0x1a
#define VFE_0_BUS_XBAR_CFG_ENC_CRCB	0x02

#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(n)		(0x04c + 0x18 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH		BIT(0)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED	BIT(1)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_PING_ADDR(n)	(0x050 + 0x18 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_PONG_ADDR(n)	(0x054 + 0x18 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG(n)		(0x058 + 0x18 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_IMAGE_SIZE(n)	(0x05c + 0x18 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(n)	(0x060 + 0x18 * (n))

#define VFE_0_BUS_PING_PONG_STATUS	0x180

#define VFE_0_AXI_HALT_CMD		0x1d8
#define VFE_0_AXI_HALT_STATUS		0x1dc

#define VFE_0_CAMIF_CMD			0x1e0
#define VFE_0_CAMIF_CMD_STOP_FRAME_BOUNDARY	0x0
#define VFE_0_CAMIF_CMD_START		0x1
#define VFE_0_CAMIF_CMD_CLEAR		0x4
#define VFE_0_CAMIF_CFG			0x1e4
#define VFE_0_CAMIF_CFG_VFE_OUTPUT_EN	BIT(6)
#define VFE_0_CAMIF_CFG_BUS_OUTPUT_EN	BIT(7)
#define VFE_0_CAMIF_FRAME_CFG		0x1ec
#define VFE_0_CAMIF_WINDOW_WIDTH_CFG	0x1f0
#define VFE_0_CAMIF_WINDOW_HEIGHT_CFG	0x1f4
#define VFE_0_CAMIF_EPOCH_IRQ		0x200
#define VFE_0_CAMIF_STATUS		0x204

#define VFE_0_REG_UPDATE		0x260
#define VFE_0_REG_UPDATE_PIX		BIT(0)
#define VFE_0_REG_UPDATE_RDIn(n)	BIT(1 + (n))
#define VFE_0_REG_UPDATE_LINE(n)	((n) == VFE_LINE_PIX ? VFE_0_REG_UPDATE_PIX : \
					 VFE_0_REG_UPDATE_RDIn(n))

/* Pixel path processing blocks, as programmed by the stock ISP32 library */
#define VFE_0_DEMUX_CFG			0x284
#define VFE_0_DEMUX_GAIN_0		0x288
#define VFE_0_DEMUX_GAIN_1		0x28c
#define VFE_0_DEMUX_EVEN_CFG		0x290
#define VFE_0_DEMUX_ODD_CFG		0x294
#define VFE_0_DEMOSAIC_CFG		0x298
/* the demosaic's own bits, and the BPC, BCC and ABF enables, of the shared word */
#define VFE_0_DEMOSAIC_CFG_CLEAR	(0xc0010110 | BIT(0) | BIT(1) | BIT(3))
#define VFE_0_DEMOSAIC_WB_GAIN_0	0x61c
#define VFE_0_DEMOSAIC_WB_GAIN_1	0x620
#define VFE_0_DEMOSAIC_INTERP_n(n)	(0x624 + 4 * (n))
#define VFE_0_DEMOSAIC_BLEND_0		0x66c
#define VFE_0_DEMOSAIC_BLEND_1		0x670
#define VFE_0_CHROMA_UPSAMPLE_CFG	0x35c
#define VFE_0_CROP_WIDTH_CFG		0x360
#define VFE_0_CROP_HEIGHT_CFG		0x364
#define VFE_0_SCALE_CFG			0x368
#define VFE_0_SCALE_H_IMAGE_SIZE	0x36c
#define VFE_0_SCALE_H_PHASE		0x370
#define VFE_0_SCALE_H_STRIPE		0x374
#define VFE_0_SCALE_V_IMAGE_SIZE	0x378
#define VFE_0_SCALE_V_PHASE		0x37c
#define VFE_0_SCALE_V_STRIPE		0x380
#define VFE_0_WB_CFG			0x384
#define VFE_0_CCM_COEFF_n(n)		(0x388 + 4 * (n))
#define VFE_0_CCM_OFFSET_n(n)		(0x3ac + 4 * (n))
#define VFE_0_CCM_Q			0x3b8
#define VFE_0_RGB_LUT_BANK_SEL		0x3bc
#define VFE_0_COLOR_CONV_n(n)		(0x3c4 + 4 * (n))
#define VFE_0_CHROMA_SUBS_CFG		0x4f8
#define VFE_0_CHROMA_SUBS_H_CROP	0x4fc
#define VFE_0_CHROMA_SUBS_V_CROP	0x500
#define VFE_0_ENC_Y_FRAMEDROP_PERIOD	0x504
#define VFE_0_ENC_C_FRAMEDROP_PERIOD	0x508
#define VFE_0_ENC_Y_FRAMEDROP_PATTERN	0x50c
#define VFE_0_ENC_C_FRAMEDROP_PATTERN	0x510
#define VFE_0_CLAMP_ENC_MAX		0x524
#define VFE_0_CLAMP_ENC_MIN		0x528
#define VFE_0_REALIGN_BUF_CFG		0x52c
#define VFE_0_STATS_CFG			0x530

#define VFE_0_DMI_CFG			0x598
#define VFE_0_DMI_CFG_DEFAULT		0x100
#define VFE_0_DMI_ADDR			0x59c
#define VFE_0_DMI_DATA_LO		0x5a4
/* RGB LUT RAMs, bank 0, for channels 0..2 */
#define VFE_0_DMI_RGB_LUT_CHn_BANK0(n)	(8 + 2 * (n))
#define VFE_0_RGB_LUT_ENTRIES		64

#define VFE_0_IO_FORMAT_CFG		0x6f8
#define VFE_0_IO_FORMAT_CFG_PIX_BPP_MASK	GENMASK(13, 12)
#define VFE_0_IO_FORMAT_CFG_PIX_BPP_10	(1 << 12)

#define VFE_0_BUS_QOS			0x600
#define VFE_0_BUS_QOS_CFG		0x9aaaaaaa

/* RDI0's register also holds the CAMIF input select and the frame based bits */
#define VFE_0_RDI_CFG_x(x)		((x) ? 0x734 + 0x4 * ((x) - 1) : 0x6fc)
#define VFE_0_RDI_CFG_x_RDI_STREAM_SEL_SHIFT	28
#define VFE_0_RDI_CFG_x_RDI_STREAM_SEL_MASK	(0xf << 28)
#define VFE_0_RDI_CFG_x_RDI_M0_SEL_SHIFT	4
#define VFE_0_RDI_CFG_x_RDI_M0_SEL_MASK		(0xf << 4)
#define VFE_0_RDI_CFG_x_RDI_EN_BIT		BIT(2)
#define VFE_0_RDI_CFG_x_MIPI_EN_BITS		0x3
#define VFE_0_RDI_CFG_x_RDI_Mr_FRAME_BASED_EN(r)	BIT(16 + (r))

#define VFE_0_VIOLATION_STATUS		0x7b4

/* VBIF, the VFE's bus interface: the stock driver forces its clock on (vbif-settings) */
#define VBIF_CLKON			0x004
#define VBIF_CLKON_FORCE_ON		BIT(0)

static void __iomem *vfe32_vbif;

/* QoS and "DS" settings of the stock MSM8909 device tree (qos-regs, ds-regs) */
static const struct { u32 reg, val; } vfe32_qos[] = {
	{ 0x7bc, 0xaaa5aaa5 }, { 0x7c0, 0xaaa5aaa5 }, { 0x7c4, 0xaaa5aaa5 },
	{ 0x7c8, 0xaaa5aaa5 }, { 0x7cc, 0xaaa5aaa5 }, { 0x7d0, 0xaaa5aaa5 },
	{ 0x7d4, 0xaaa5aaa5 }, { 0x798, 0x00010000 },
	{ 0x7d8, 0xcccc1111 }, { 0x7dc, 0xcccc1111 }, { 0x7e0, 0xcccc1111 },
	{ 0x7e4, 0xcccc1111 }, { 0x7e8, 0xcccc1111 }, { 0x7ec, 0xcccc1111 },
	{ 0x7f0, 0xcccc1111 }, { 0x7f4, 0xcccc1111 }, { 0x7f8, 0xcccc1111 },
	{ 0x7fc, 0xcccc1111 }, { 0x800, 0xcccc1111 }, { 0x804, 0xcccc1111 },
	{ 0x808, 0xcccc1111 }, { 0x80c, 0xcccc1111 }, { 0x810, 0x00000103 },
};

/* 792 words of UB shared by the write masters; three RDIs get a third each */
#define VFE32_UB_SIZE			792
#define VFE32_UB_SIZE_RDI		(VFE32_UB_SIZE / 3 - 1)
/* The pixel path runs alone and splits it by plane size, as the stock driver does */
#define VFE32_UB_SIZE_PIX_Y		506
#define VFE32_UB_SIZE_PIX_C		(VFE32_UB_SIZE - VFE32_UB_SIZE_PIX_Y - 1)

/*
 * Rendering of the pixel path. White balance, black level and saturation are controls
 * of the PIX subdev; the transfer curve and the colour matrix (Q7, row-major RGB, as
 * from a tuning file) are module parameters, applied when the stream starts.
 */
static unsigned int pix_gamma = 1;
module_param(pix_gamma, uint, 0644);
MODULE_PARM_DESC(pix_gamma, "VFE32 pixel path transfer curve (0 linear, 1 sRGB)");
static int pix_ccm[9] = { 128, 0, 0, 0, 128, 0, 0, 0, 128 };
module_param_array(pix_ccm, int, NULL, 0644);
MODULE_PARM_DESC(pix_ccm, "VFE32 pixel path colour matrix, Q7, row-major R,G,B");
/* The colour matrix works on 12 bits: RAW10 << 2 */
static int pix_off_shift = -2;
module_param(pix_off_shift, int, 0644);
MODULE_PARM_DESC(pix_off_shift, "VFE32 colour matrix offsets: RAW10 >> this");

static u16 vfe_get_ub_size(u8 vfe_id)
{
	if (vfe_id == 0)
		return VFE32_UB_SIZE_RDI;

	return 0;
}

static inline void vfe_reg_clr(struct vfe_device *vfe, u32 reg, u32 clr_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits & ~clr_bits, vfe->base + reg);
}

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	writel_relaxed(VFE_0_GLOBAL_RESET_CMD_ALL, vfe->base + VFE_0_GLOBAL_RESET_CMD);
}

static void vfe_halt_request(struct vfe_device *vfe)
{
	writel_relaxed(1, vfe->base + VFE_0_AXI_HALT_CMD);
}

static void vfe_halt_clear(struct vfe_device *vfe)
{
	writel_relaxed(0, vfe->base + VFE_0_AXI_HALT_CMD);
}

/*
 * The gen1 helpers stop the writes with an all-drop pattern when they run out of buffers,
 * and resume them with a non-zero one. VFE32's RDI write masters have no frame drop, so
 * gate the write path instead: it is on only while the write master is enabled and not
 * dropping. The pattern changes at the end of a frame (or while the output is idle), so
 * it takes effect before the next one. A write master left writing without buffers keeps
 * going, and reloading its addresses then, once a buffer comes back, hangs the bus.
 */
static struct {
	bool enabled;
	bool dropping;
} vfe32_wm_state[MSM_VFE_IMAGE_MASTERS_NUM];

static void vfe_wm_update_write_path(struct vfe_device *vfe, u8 wm)
{
	if (vfe32_wm_state[wm].enabled && !vfe32_wm_state[wm].dropping)
		vfe_reg_set(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH);
	else
		vfe_reg_clr(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH);
}

static void vfe_wm_enable(struct vfe_device *vfe, u8 wm, u8 enable)
{
	vfe32_wm_state[wm].enabled = enable;
	vfe_wm_update_write_path(vfe, wm);
}

static void vfe_wm_frame_based(struct vfe_device *vfe, u8 wm, u8 enable)
{
	if (enable)
		vfe_reg_set(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED);
	else
		vfe_reg_clr(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED);
}

static void vfe_wm_line_based(struct vfe_device *vfe, u32 wm,
			      struct v4l2_pix_format_mplane *pix,
			      u8 plane, u32 enable)
{
	u32 reg;

	if (enable) {
		u16 width = pix->width, height = pix->height;
		u16 bytesperline = pix->plane_fmt[0].bytesperline, wpl;

		/* the chroma plane of NV12/NV21 has the same line length and half the lines */
		if (plane)
			height /= 2;

		vfe_wm_frame_based(vfe, wm, 0);

		wpl = vfe_word_per_line(pix->pixelformat, width);

		reg = height - 1;
		reg |= ((wpl + 1) / 2 - 1) << 16;
		writel_relaxed(reg, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_IMAGE_SIZE(wm));

		wpl = vfe_word_per_line(pix->pixelformat, bytesperline);

		reg = 0x3;	/* burst length */
		reg |= (height - 1) << 4;
		reg |= wpl << 16;
		writel_relaxed(reg, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(wm));
	} else {
		writel_relaxed(0, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_IMAGE_SIZE(wm));
		writel_relaxed(0, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(wm));
	}
}

static bool vfe_wm_is_pix(struct vfe_device *vfe, u8 wm)
{
	return vfe->wm_output_map[wm] == VFE_LINE_PIX;
}

/* VFE32 drops frames per output stream, not per write master: see the pattern */
static void vfe_wm_set_framedrop_period(struct vfe_device *vfe, u8 wm, u8 per)
{
}

/*
 * The encoder output has a frame drop for its Y and chroma streams. The gen1 helpers'
 * patterns only matter here for being zero (out of buffers) or not, so either keep
 * every frame or drop them all. The RDI write masters have none: see vfe32_wm_state.
 */
static void vfe_wm_set_framedrop_pattern(struct vfe_device *vfe, u8 wm, u32 pattern)
{
	if (vfe_wm_is_pix(vfe, wm)) {
		pattern = pattern ? 1 : 0;
		writel_relaxed(0, vfe->base + VFE_0_ENC_Y_FRAMEDROP_PERIOD);
		writel_relaxed(0, vfe->base + VFE_0_ENC_C_FRAMEDROP_PERIOD);
		writel_relaxed(pattern, vfe->base + VFE_0_ENC_Y_FRAMEDROP_PATTERN);
		writel_relaxed(pattern, vfe->base + VFE_0_ENC_C_FRAMEDROP_PATTERN);
		vfe32_wm_state[wm].dropping = false;
	} else {
		vfe32_wm_state[wm].dropping = !pattern;
	}
	vfe_wm_update_write_path(vfe, wm);
}

static void vfe_wm_set_subsample(struct vfe_device *vfe, u8 wm)
{
}

static void vfe_wm_set_ub_cfg(struct vfe_device *vfe, u8 wm, u16 offset, u16 depth)
{
	if (vfe_wm_is_pix(vfe, wm)) {
		if (wm == vfe->line[VFE_LINE_PIX].output.wm_idx[0]) {
			offset = 0;
			depth = VFE32_UB_SIZE_PIX_Y - 1;
		} else {
			offset = VFE32_UB_SIZE_PIX_Y;
			depth = VFE32_UB_SIZE_PIX_C - 1;
		}
	}

	writel_relaxed(offset << 16 | depth,
		       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG(wm));
}

static void vfe_bus_reload_wm(struct vfe_device *vfe, u8 wm)
{
	wmb();
	writel_relaxed(VFE_0_BUS_CMD_Mx_RLD_CMD(wm), vfe->base + VFE_0_BUS_CMD);
	wmb();
}

/*
 * The gen1 helpers pass address 0 when they are out of buffers and have asked for frames to be
 * dropped. A frame that has already begun seems to be written all the same; writing to 0, where
 * the MSM8909 has no memory, is the likely cause of an SoC reset. Leave the previous buffer's
 * address; for MMAP buffers, the memory stays allocated for as long as the stream runs.
 */
static void vfe_wm_set_ping_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
	if (addr)
		writel_relaxed(addr, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_PING_ADDR(wm));
}

static void vfe_wm_set_pong_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
	if (addr)
		writel_relaxed(addr, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_PONG_ADDR(wm));
}

static int vfe_wm_get_ping_pong_status(struct vfe_device *vfe, u8 wm)
{
	u32 reg = readl_relaxed(vfe->base + VFE_0_BUS_PING_PONG_STATUS);

	return (reg >> wm) & 0x1;
}

static void vfe_bus_enable_wr_if(struct vfe_device *vfe, u8 enable)
{
	writel_relaxed(enable ? VFE_0_BUS_CFG_EN : 0, vfe->base + VFE_0_BUS_CFG);
}

static void vfe_bus_connect_wm_to_rdi(struct vfe_device *vfe, u8 wm, enum vfe_line_id id)
{
	u32 reg;

	reg = VFE_0_RDI_CFG_x_MIPI_EN_BITS;
	reg |= VFE_0_RDI_CFG_x_RDI_Mr_FRAME_BASED_EN(id);
	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(0), reg);

	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_STREAM_SEL_MASK);
	reg = VFE_0_RDI_CFG_x_RDI_EN_BIT;
	reg |= ((3 * id) << VFE_0_RDI_CFG_x_RDI_STREAM_SEL_SHIFT) &
		VFE_0_RDI_CFG_x_RDI_STREAM_SEL_MASK;
	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(id), reg);

	vfe_reg_clr(vfe, VFE_0_BUS_XBAR_CFG_x(wm), 0xff << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
	vfe_reg_set(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
		    VFE_0_BUS_XBAR_CFG_RDIn(id) << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));

	/*
	 * Unlike VFE4, a frame based write master here needs the frame's size, or it
	 * writes as much as comes in: 64-bit words per line, lines, burst length (as the
	 * stock driver does for frame based streams). RDI only carries raw data, which
	 * vfe_word_per_line() does not know about (it returns 0 for it, leaving the
	 * write length undefined), so count the words from the line length.
	 */
	{
		const struct v4l2_pix_format_mplane *pix =
			&vfe->line[id].video_out.active_fmt.fmt.pix_mp;
		u16 wpl = DIV_ROUND_UP(pix->plane_fmt[0].bytesperline, 8);

		writel_relaxed(0, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_IMAGE_SIZE(wm));
		writel_relaxed(wpl << 16 | (pix->height - 1) << 4 | 0x3,
			       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(wm));
	}
}

static void vfe_bus_disconnect_wm_from_rdi(struct vfe_device *vfe, u8 wm, enum vfe_line_id id)
{
	writel_relaxed(0, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(wm));
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(0), VFE_0_RDI_CFG_x_RDI_Mr_FRAME_BASED_EN(id));
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_EN_BIT);
	vfe_reg_clr(vfe, VFE_0_BUS_XBAR_CFG_x(wm), 0xff << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
}

static void vfe_set_rdi_cid(struct vfe_device *vfe, enum vfe_line_id id, u8 cid)
{
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_M0_SEL_MASK);
	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(id), cid << VFE_0_RDI_CFG_x_RDI_M0_SEL_SHIFT);
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update |= VFE_0_REG_UPDATE_LINE(line_id);
	wmb();
	writel_relaxed(vfe->reg_update, vfe->base + VFE_0_REG_UPDATE);
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update &= ~VFE_0_REG_UPDATE_LINE(line_id);
}

static void vfe_enable_irq_wm_line(struct vfe_device *vfe, u8 wm,
				   enum vfe_line_id line_id, u8 enable)
{
	u32 irq_en0 = VFE_0_IRQ_MASK_0_IMAGE_MASTER_n_PING_PONG(wm);
	u32 irq_en1 = VFE_0_IRQ_MASK_1_RDIn_SOF(line_id);

	if (enable) {
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_1, irq_en1);
	} else {
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_1, irq_en1);
	}
}

static void vfe_enable_irq_pix_line(struct vfe_device *vfe, u8 comp,
				    enum vfe_line_id line_id, u8 enable)
{
	struct vfe_output *output = &vfe->line[line_id].output;
	u32 irq_en0 = VFE_0_IRQ_MASK_0_CAMIF_SOF | VFE_0_IRQ_MASK_0_PIX_REG_UPDATE |
		      VFE_0_IRQ_MASK_0_IMAGE_COMPOSITE_DONE_n(comp);
	u32 comp_mask = 0;
	unsigned int i;

	for (i = 0; i < output->wm_num; i++)
		comp_mask |= BIT(output->wm_idx[i]);

	vfe_reg_clr(vfe, VFE_0_IRQ_COMPOSITE_MASK_0, 0x7f << (8 * comp));
	if (enable) {
		vfe_reg_set(vfe, VFE_0_IRQ_COMPOSITE_MASK_0, comp_mask << (8 * comp));
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_1, VFE_0_IRQ_MASK_1_CAMIF_ERROR);
	} else {
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_1, VFE_0_IRQ_MASK_1_CAMIF_ERROR);
	}
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_0_IRQ_MASK_1, VFE_0_IRQ_MASK_1_RESET_ACK |
		    VFE_0_IRQ_MASK_1_HALT_ACK | VFE_0_IRQ_MASK_1_VIOLATION |
		    VFE_0_IRQ_MASK_1_IMAGE_MASTER_OVERFLOW);
}

static void vfe_set_qos(struct vfe_device *vfe)
{
	unsigned int i;

	writel_relaxed(VFE_0_CGC_OVERRIDE_ALL, vfe->base + VFE_0_CGC_OVERRIDE);
	for (i = 0; i < ARRAY_SIZE(vfe32_qos); i++)
		writel_relaxed(vfe32_qos[i].val, vfe->base + vfe32_qos[i].reg);
	writel_relaxed(VFE_0_BUS_QOS_CFG, vfe->base + VFE_0_BUS_QOS);
	if (vfe32_vbif)
		writel_relaxed(VBIF_CLKON_FORCE_ON, vfe32_vbif + VBIF_CLKON);
}

static void vfe_set_ds(struct vfe_device *vfe) { }
/* vfe_set_qos() overrides the clock gating of every block */
static void vfe_set_cgc_override(struct vfe_device *vfe, u8 wm, u8 enable) { }
/* The realignment buffer is only for YUV input */
static void vfe_set_realign_cfg(struct vfe_device *vfe, struct vfe_line *line, u8 enable) { }

static void vfe_set_xbar_cfg(struct vfe_device *vfe, struct vfe_output *output, u8 enable)
{
	struct vfe_line *line = container_of(output, struct vfe_line, output);
	u32 pixelformat = line->video_out.active_fmt.fmt.pix_mp.pixelformat;
	unsigned int i;

	for (i = 0; i < output->wm_num; i++) {
		u8 wm = output->wm_idx[i];
		u32 sel = VFE_0_BUS_XBAR_CFG_ENC_Y;

		if (i == 1)
			sel = pixelformat == V4L2_PIX_FMT_NV21 ? VFE_0_BUS_XBAR_CFG_ENC_CRCB :
								 VFE_0_BUS_XBAR_CFG_ENC_CBCR;

		vfe_reg_clr(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
			    0xff << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
		if (enable)
			vfe_reg_set(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
				    sel << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
	}
}

/* Bayer order of the sink format: the core's pixel pattern, and the demux's line selectors */
static const struct {
	u32 code;
	u8 pattern;
	u16 even, odd;
} vfe32_bayer[] = {
	{ MEDIA_BUS_FMT_SRGGB10_1X10, 0, 0xc9, 0xac },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, 1, 0x9c, 0xca },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, 2, 0xca, 0x9c },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, 3, 0xac, 0xc9 },
};

static unsigned int vfe32_bayer_idx(struct vfe_line *line)
{
	u32 code = line->fmt[MSM_VFE_PAD_SINK].code;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe32_bayer); i++)
		if (vfe32_bayer[i].code == code)
			return i;

	return 2;
}

static void vfe_set_demux_cfg(struct vfe_device *vfe, struct vfe_line *line)
{
	unsigned int b = vfe32_bayer_idx(line);

	writel_relaxed(0x1, vfe->base + VFE_0_DEMUX_CFG);	/* period */
	/* unity gains (Q7) */
	writel_relaxed(0x00800080, vfe->base + VFE_0_DEMUX_GAIN_0);
	writel_relaxed(0x00800080, vfe->base + VFE_0_DEMUX_GAIN_1);
	writel_relaxed(vfe32_bayer[b].even, vfe->base + VFE_0_DEMUX_EVEN_CFG);
	writel_relaxed(vfe32_bayer[b].odd, vfe->base + VFE_0_DEMUX_ODD_CFG);
}

/*
 * Main scaler at 1:1 on the cropped frame: interpolation resolution 3, phase step 1 << 16
 */
static void vfe_set_scale_cfg(struct vfe_device *vfe, struct vfe_line *line)
{
	u32 w = line->crop.width;
	u32 h = line->crop.height;

	writel_relaxed(0x3, vfe->base + VFE_0_SCALE_CFG);
	writel_relaxed(w << 16 | w, vfe->base + VFE_0_SCALE_H_IMAGE_SIZE);
	writel_relaxed(3 << 20 | 1 << 16, vfe->base + VFE_0_SCALE_H_PHASE);
	writel_relaxed(0, vfe->base + VFE_0_SCALE_H_STRIPE);
	writel_relaxed(h << 16 | h, vfe->base + VFE_0_SCALE_V_IMAGE_SIZE);
	writel_relaxed(3 << 20 | 1 << 16, vfe->base + VFE_0_SCALE_V_PHASE);
	writel_relaxed(0, vfe->base + VFE_0_SCALE_V_STRIPE);
}

/*
 * The FOV crop, ahead of the main scaler, as inclusive first << 16 | last: the source
 * pad's crop rectangle. The write masters take whole 16-pixel columns, so a sink width
 * that is not a multiple of 16 (the OV8856's 1640) is cropped in the middle.
 */
static void vfe_set_crop_cfg(struct vfe_device *vfe, struct vfe_line *line)
{
	const struct v4l2_rect *c = &line->crop;

	writel_relaxed(c->left << 16 | (c->left + c->width - 1),
		       vfe->base + VFE_0_CROP_WIDTH_CFG);
	writel_relaxed(c->top << 16 | (c->top + c->height - 1),
		       vfe->base + VFE_0_CROP_HEIGHT_CFG);
}

static void vfe_set_clamp_cfg(struct vfe_device *vfe)
{
	writel_relaxed(0x00ffffff, vfe->base + VFE_0_CLAMP_ENC_MAX);
	writel_relaxed(0, vfe->base + VFE_0_CLAMP_ENC_MIN);
}

static void vfe_set_camif_cfg(struct vfe_device *vfe, struct vfe_line *line)
{
	u32 w = line->fmt[MSM_VFE_PAD_SINK].width;
	u32 h = line->fmt[MSM_VFE_PAD_SINK].height;
	u32 reg;

	/* input from CAMIF (not the fetch engine), pixel pattern */
	writel_relaxed(vfe32_bayer[vfe32_bayer_idx(line)].pattern,
		       vfe->base + VFE_0_CORE_CFG);

	/* sizes in samples, windows as inclusive first << 16 | last */
	writel_relaxed(h << 16 | w, vfe->base + VFE_0_CAMIF_FRAME_CFG);
	writel_relaxed(w - 1, vfe->base + VFE_0_CAMIF_WINDOW_WIDTH_CFG);
	writel_relaxed(h - 1, vfe->base + VFE_0_CAMIF_WINDOW_HEIGHT_CFG);

	reg = readl_relaxed(vfe->base + VFE_0_IO_FORMAT_CFG);
	reg &= ~VFE_0_IO_FORMAT_CFG_PIX_BPP_MASK;
	reg |= VFE_0_IO_FORMAT_CFG_PIX_BPP_10;
	writel_relaxed(reg, vfe->base + VFE_0_IO_FORMAT_CFG);

	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(0), VFE_0_RDI_CFG_x_MIPI_EN_BITS);
}

static void vfe_set_camif_cmd(struct vfe_device *vfe, u8 enable)
{
	u32 reg;

	if (!enable) {
		wmb();
		writel_relaxed(VFE_0_CAMIF_CMD_STOP_FRAME_BOUNDARY, vfe->base + VFE_0_CAMIF_CMD);
		wmb();
		return;
	}

	writel_relaxed(0xa, vfe->base + VFE_0_CAMIF_EPOCH_IRQ);
	reg = readl_relaxed(vfe->base + VFE_0_CAMIF_CFG);
	reg &= ~VFE_0_CAMIF_CFG_BUS_OUTPUT_EN;
	reg |= VFE_0_CAMIF_CFG_VFE_OUTPUT_EN;
	writel_relaxed(reg, vfe->base + VFE_0_CAMIF_CFG);
	wmb();
	writel_relaxed(VFE_0_CAMIF_CMD_CLEAR, vfe->base + VFE_0_CAMIF_CMD);
	wmb();
	writel_relaxed(VFE_0_CAMIF_CMD_START, vfe->base + VFE_0_CAMIF_CMD);
	wmb();
}

/*
 * What the demosaic's 18 classifier words do is not documented. They pack a weight
 * (Q10, bits 9:0), a signed threshold (21:12), an index (28:24) and a flag (31). All
 * zero is the neutral choice: no weight, no bias, the same for every class.
 *
 * The blend goes from full to none between two levels (Q8). The widest ramp, 0..255,
 * has the slope 32 (32 / (1 - 2 * 0)); the blend's strength is half of its Q6 range.
 */
#define VFE32_DEMOSAIC_BLEND_LOW	0
#define VFE32_DEMOSAIC_BLEND_HIGH	255
#define VFE32_DEMOSAIC_BLEND_SLOPE	32
#define VFE32_DEMOSAIC_BLEND_STRENGTH	32

static void vfe_set_demosaic_cfg(struct vfe_device *vfe)
{
	unsigned int i;

	vfe_reg_clr(vfe, VFE_0_DEMOSAIC_CFG, VFE_0_DEMOSAIC_CFG_CLEAR);
	/* unity white balance ratios, for the interpolation's colour difference */
	writel_relaxed(0x00400080, vfe->base + VFE_0_DEMOSAIC_WB_GAIN_0);
	writel_relaxed(0x00400080, vfe->base + VFE_0_DEMOSAIC_WB_GAIN_1);
	for (i = 0; i < 18; i++)
		writel_relaxed(0, vfe->base + VFE_0_DEMOSAIC_INTERP_n(i));
	writel_relaxed(VFE32_DEMOSAIC_BLEND_HIGH << 8 | VFE32_DEMOSAIC_BLEND_LOW,
		       vfe->base + VFE_0_DEMOSAIC_BLEND_0);
	writel_relaxed(VFE32_DEMOSAIC_BLEND_STRENGTH << 12 | VFE32_DEMOSAIC_BLEND_SLOPE,
		       vfe->base + VFE_0_DEMOSAIC_BLEND_1);
}

/* sRGB transfer function, 1024 * f(i / 128) */
static const u16 vfe32_srgb[129] = {
	0, 87, 135, 170, 199, 223, 246, 266, 284, 301, 317, 332,
	347, 360, 373, 386, 398, 410, 421, 432, 442, 452, 462, 472,
	481, 491, 500, 509, 517, 526, 534, 542, 550, 558, 565, 573,
	580, 588, 595, 602, 609, 616, 623, 629, 636, 643, 649, 655,
	662, 668, 674, 680, 686, 692, 698, 703, 709, 715, 720, 726,
	732, 737, 742, 748, 753, 758, 763, 769, 774, 779, 784, 789,
	794, 799, 803, 808, 813, 818, 823, 827, 832, 836, 841, 846,
	850, 855, 859, 863, 868, 872, 877, 881, 885, 889, 894, 898,
	902, 906, 910, 914, 918, 922, 926, 930, 934, 938, 942, 946,
	950, 954, 958, 962, 966, 969, 973, 977, 981, 984, 988, 992,
	995, 999, 1003, 1006, 1010, 1013, 1017, 1020, 1024,
};

/* The LUT's output (0..256) for an input x of 0..256 */
static u32 vfe32_lut_value(u32 x)
{
	u32 i, f, v;

	if (!pix_gamma || x >= 256)
		return x;

	i = x >> 1;
	f = x & 1;
	v = vfe32_srgb[i] * (2 - f) + vfe32_srgb[i + 1] * f;
	return DIV_ROUND_CLOSEST(v, 8);
}

/*
 * The RGB LUT has 64 entries for each channel, each the base value of its segment
 * in bits 7:0 and the step to the next segment's base in bits 15:8, filled through
 * the DMI port one 16-bit entry at a time.
 */
static void vfe_set_rgb_lut_cfg(struct vfe_device *vfe)
{
	unsigned int ch, i;

	for (ch = 0; ch < 3; ch++) {
		writel_relaxed(VFE_0_DMI_CFG_DEFAULT | VFE_0_DMI_RGB_LUT_CHn_BANK0(ch),
			       vfe->base + VFE_0_DMI_CFG);
		writel_relaxed(0, vfe->base + VFE_0_DMI_ADDR);
		for (i = 0; i < VFE_0_RGB_LUT_ENTRIES; i++) {
			u32 base = vfe32_lut_value(4 * i), next = vfe32_lut_value(4 * (i + 1));

			writel_relaxed(min(base, 255u) | min(next - base, 255u) << 8,
				       vfe->base + VFE_0_DMI_DATA_LO);
		}
		writel_relaxed(VFE_0_DMI_CFG_DEFAULT, vfe->base + VFE_0_DMI_CFG);
		writel_relaxed(0, vfe->base + VFE_0_DMI_ADDR);
	}

	writel_relaxed(0, vfe->base + VFE_0_RGB_LUT_BANK_SEL);
}

/*
 * Full range BT.601 RGB to YCbCr in Q8. With Kr = 0.299 and Kb = 0.114:
 *   Y  = Kr * R + (1 - Kr - Kb) * G + Kb * B
 *   Cb = 128 + a * ((B - G) + b * (R - G)), a = 1/2, b = -Kr / (1 - Kb) = -0.3375
 *   Cr = 128 + c * ((R - G) + d * (B - G)), c = 1/2, d = -Kb / (1 - Kr) = -0.1626
 * a to d are there twice, for the two signs of their input.
 */
#define VFE32_CONV_BOTH(v)		(((v) & 0xfff) << 16 | ((v) & 0xfff))
static const u32 vfe32_color_conv[] = {
	77, 150, 29, 0,
	VFE32_CONV_BOTH(128), VFE32_CONV_BOTH(-86),
	VFE32_CONV_BOTH(128), VFE32_CONV_BOTH(-42),
	128 << 16 | 128,
};

static struct {
	u32 r_gain, b_gain;	/* Q7 */
	u32 black;		/* RAW10 */
	u32 saturation;		/* Q7 */
} vfe32_colour = { 128, 128, 16, 128 };

/*
 * The processing runs in G, B, R order: white balance gains, then the colour matrix,
 * whose offsets take the black level off (scaled by the gains and the matrix row),
 * then the LUT, then RGB to YCbCr with the chroma scaled for saturation.
 */
static void vfe32_apply_colour(struct vfe_device *vfe)
{
	/* hardware order G, B, R as indexes of RGB */
	static const u8 hw[3] = { 1, 2, 0 };
	u32 gain[3] = { vfe32_colour.r_gain, 128, vfe32_colour.b_gain };
	unsigned int i, j, n = 0;
	u32 c;

	writel_relaxed(min(gain[1], 511u) | min(gain[2], 511u) << 9 | min(gain[0], 511u) << 18,
		       vfe->base + VFE_0_WB_CFG);

	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			writel_relaxed(clamp(pix_ccm[3 * hw[i] + hw[j]], -2048, 2047) & 0xfff,
				       vfe->base + VFE_0_CCM_COEFF_n(n++));
	for (i = 0; i < 3; i++) {
		s64 sum = 0;
		s32 off;

		for (j = 0; j < 3; j++)
			sum += (s64)pix_ccm[3 * hw[i] + j] * gain[j];
		/* -black * sum / 128 / 128, in the matrix's input scale */
		off = -div_s64(sum * vfe32_colour.black, 128 * 128);
		off = pix_off_shift >= 0 ? off >> pix_off_shift : off << -pix_off_shift;
		writel_relaxed(clamp(off, -1024, 1023) & 0x7ff, vfe->base + VFE_0_CCM_OFFSET_n(i));
	}
	writel_relaxed(0, vfe->base + VFE_0_CCM_Q);

	for (i = 0; i < ARRAY_SIZE(vfe32_color_conv); i++) {
		c = vfe32_color_conv[i];
		/* a and c scale Cb and Cr as a whole: two signed 12-bit values each */
		if (i == 4 || i == 6) {
			s32 lo = sign_extend32(c, 11), hi = sign_extend32(c >> 16, 11);

			lo = clamp(lo * (s32)vfe32_colour.saturation / 128, -2048, 2047);
			hi = clamp(hi * (s32)vfe32_colour.saturation / 128, -2048, 2047);
			c = (lo & 0xfff) | (hi & 0xfff) << 16;
		}
		writel_relaxed(c, vfe->base + VFE_0_COLOR_CONV_n(i));
	}
}

static void vfe_set_module_cfg(struct vfe_device *vfe, u8 enable)
{
	u32 val = VFE_0_MODULE_CFG_DEMUX | VFE_0_MODULE_CFG_DEMOSAIC |
		  VFE_0_MODULE_CFG_CROP | VFE_0_MODULE_CFG_MAIN_SCALER |
		  VFE_0_MODULE_CFG_WB | VFE_0_MODULE_CFG_CCM | VFE_0_MODULE_CFG_RGB_LUT |
		  VFE_0_MODULE_CFG_COLOR_CONV | VFE_0_MODULE_CFG_CHROMA_SUBS;

	if (!enable) {
		writel_relaxed(0, vfe->base + VFE_0_MODULE_CFG);
		return;
	}

	vfe_set_demosaic_cfg(vfe);
	vfe_set_rgb_lut_cfg(vfe);
	vfe32_apply_colour(vfe);
	/* 4:2:0, no cositing, no crop */
	writel_relaxed(0x30, vfe->base + VFE_0_CHROMA_SUBS_CFG);
	writel_relaxed(0, vfe->base + VFE_0_CHROMA_SUBS_H_CROP);
	writel_relaxed(0, vfe->base + VFE_0_CHROMA_SUBS_V_CROP);
	writel_relaxed(0, vfe->base + VFE_0_REALIGN_BUF_CFG);
	writel_relaxed(0, vfe->base + VFE_0_CHROMA_UPSAMPLE_CFG);
	writel_relaxed(0, vfe->base + VFE_0_STATS_CFG);
	wmb();
	writel_relaxed(val, vfe->base + VFE_0_MODULE_CFG);
}

static int vfe_camif_wait_for_stop(struct vfe_device *vfe, struct device *dev)
{
	return 0;
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *value0, u32 *value1)
{
	*value0 = readl_relaxed(vfe->base + VFE_0_IRQ_STATUS_0);
	*value1 = readl_relaxed(vfe->base + VFE_0_IRQ_STATUS_1);

	writel_relaxed(*value0, vfe->base + VFE_0_IRQ_CLEAR_0);
	writel_relaxed(*value1, vfe->base + VFE_0_IRQ_CLEAR_1);

	wmb();
	writel_relaxed(VFE_0_IRQ_CMD_GLOBAL_CLEAR, vfe->base + VFE_0_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation;

	/*
	 * The status stays set until the VFE's reset, and so does the interrupt: left on,
	 * it takes all of a CPU's time. Report it once for each stream.
	 */
	if (!(readl_relaxed(vfe->base + VFE_0_IRQ_MASK_1) & VFE_0_IRQ_MASK_1_VIOLATION))
		return;
	vfe_reg_clr(vfe, VFE_0_IRQ_MASK_1, VFE_0_IRQ_MASK_1_VIOLATION);

	violation = readl_relaxed(vfe->base + VFE_0_VIOLATION_STATUS);
	pr_err_ratelimited("VFE: violation = 0x%08x\n", violation);
}

static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 value0, value1;
	int i;

	vfe->res->hw_ops->isr_read(vfe, &value0, &value1);

	dev_dbg(vfe->camss->dev, "VFE: status0 = 0x%08x, status1 = 0x%08x\n",
		value0, value1);

	if (value1 & VFE_0_IRQ_STATUS_1_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (value1 & VFE_0_IRQ_STATUS_1_VIOLATION)
		vfe->res->hw_ops->violation_read(vfe);

	if (value1 & VFE_0_IRQ_STATUS_1_IMAGE_MASTER_OVERFLOW)
		dev_err_ratelimited(vfe->camss->dev, "VFE: bus overflow, status1 0x%08x\n",
				    value1);

	if (value1 & VFE_0_IRQ_STATUS_1_HALT_ACK)
		vfe->isr_ops.halt_ack(vfe);

	if (value1 & VFE_0_IRQ_STATUS_1_CAMIF_ERROR)
		dev_err_ratelimited(vfe->camss->dev, "VFE: CAMIF error, status 0x%08x\n",
				    readl_relaxed(vfe->base + VFE_0_CAMIF_STATUS));

	for (i = VFE_LINE_RDI0; i <= VFE_LINE_RDI2; i++)
		if (value1 & VFE_0_IRQ_STATUS_1_RDIn_SOF(i)) {
			vfe->isr_ops.reg_update(vfe, i);
			vfe->isr_ops.sof(vfe, i);
		}

	if (vfe->res->line_num > VFE_LINE_PIX) {
		if (value0 & VFE_0_IRQ_STATUS_0_PIX_REG_UPDATE)
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);

		if (value0 & VFE_0_IRQ_STATUS_0_CAMIF_SOF)
			vfe->isr_ops.sof(vfe, VFE_LINE_PIX);

		if (value0 & VFE_0_IRQ_STATUS_0_IMAGE_COMPOSITE_DONE_n(0))
			vfe->isr_ops.comp_done(vfe, 0);
	}

	/* the pixel path's write masters complete through their composite */
	for (i = 0; i < MSM_VFE_IMAGE_MASTERS_NUM; i++)
		if (value0 & VFE_0_IRQ_STATUS_0_IMAGE_MASTER_n_PING_PONG(i) &&
		    !vfe_wm_is_pix(vfe, i))
			vfe->isr_ops.wm_done(vfe, i);

	return IRQ_HANDLED;
}

static int vfe32_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vfe_line *line = container_of(ctrl->handler, struct vfe_line, ctrls);
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);

	switch (ctrl->id) {
	case V4L2_CID_RED_BALANCE:
		vfe32_colour.r_gain = ctrl->val;
		break;
	case V4L2_CID_BLUE_BALANCE:
		vfe32_colour.b_gain = ctrl->val;
		break;
	case V4L2_CID_BLACK_LEVEL:
		vfe32_colour.black = ctrl->val;
		break;
	case V4L2_CID_SATURATION:
		vfe32_colour.saturation = ctrl->val;
		break;
	}

	/* while streaming, from the next frame on */
	if (line->output.state > VFE_OUTPUT_RESERVED) {
		vfe32_apply_colour(vfe);
		vfe_reg_update(vfe, VFE_LINE_PIX);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;
}

static const struct v4l2_ctrl_ops vfe32_ctrl_ops = {
	.s_ctrl = vfe32_s_ctrl,
};

static int vfe_32_init_pix_ctrls(struct vfe_line *line)
{
	struct v4l2_ctrl_handler *hdl = &line->ctrls;

	v4l2_ctrl_handler_init(hdl, 4);
	v4l2_ctrl_new_std(hdl, &vfe32_ctrl_ops, V4L2_CID_RED_BALANCE, 0, 511, 1, 128);
	v4l2_ctrl_new_std(hdl, &vfe32_ctrl_ops, V4L2_CID_BLUE_BALANCE, 0, 511, 1, 128);
	v4l2_ctrl_new_std(hdl, &vfe32_ctrl_ops, V4L2_CID_BLACK_LEVEL, 0, 255, 1, 16);
	v4l2_ctrl_new_std(hdl, &vfe32_ctrl_ops, V4L2_CID_SATURATION, 0, 255, 1, 128);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	return 0;
}

/*
 * The pixel path and the RDIs share CAMIF, the UB and the bus: run the pixel path
 * only on its own.
 */
static int vfe_32_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	bool busy;

	mutex_lock(&vfe->stream_lock);
	if (line->id == VFE_LINE_PIX)
		busy = vfe->stream_count;
	else
		busy = vfe->res->line_num > VFE_LINE_PIX &&
		       vfe->line[VFE_LINE_PIX].output.state != VFE_OUTPUT_OFF;
	mutex_unlock(&vfe->stream_lock);

	if (busy) {
		dev_err(vfe->camss->dev, "VFE: the pixel path and the RDIs are exclusive\n");
		return -EBUSY;
	}

	return vfe_gen1_enable(line);
}

static void vfe_32_pm_domain_off(struct vfe_device *vfe)
{
	if (!vfe->res->has_pd)
		return;

	vfe_pm_domain_off(vfe);
}

static int vfe_32_pm_domain_on(struct vfe_device *vfe)
{
	if (!vfe->res->has_pd)
		return 0;

	return vfe_pm_domain_on(vfe);
}

static const struct vfe_hw_ops_gen1 vfe_ops_gen1_32 = {
	.bus_connect_wm_to_rdi = vfe_bus_connect_wm_to_rdi,
	.bus_disconnect_wm_from_rdi = vfe_bus_disconnect_wm_from_rdi,
	.bus_enable_wr_if = vfe_bus_enable_wr_if,
	.bus_reload_wm = vfe_bus_reload_wm,
	.camif_wait_for_stop = vfe_camif_wait_for_stop,
	.enable_irq_common = vfe_enable_irq_common,
	.enable_irq_pix_line = vfe_enable_irq_pix_line,
	.enable_irq_wm_line = vfe_enable_irq_wm_line,
	.get_ub_size = vfe_get_ub_size,
	.halt_clear = vfe_halt_clear,
	.halt_request = vfe_halt_request,
	.set_camif_cfg = vfe_set_camif_cfg,
	.set_camif_cmd = vfe_set_camif_cmd,
	.set_cgc_override = vfe_set_cgc_override,
	.set_clamp_cfg = vfe_set_clamp_cfg,
	.set_crop_cfg = vfe_set_crop_cfg,
	.set_demux_cfg = vfe_set_demux_cfg,
	.set_ds = vfe_set_ds,
	.set_module_cfg = vfe_set_module_cfg,
	.set_qos = vfe_set_qos,
	.set_rdi_cid = vfe_set_rdi_cid,
	.set_realign_cfg = vfe_set_realign_cfg,
	.set_scale_cfg = vfe_set_scale_cfg,
	.set_xbar_cfg = vfe_set_xbar_cfg,
	.wm_enable = vfe_wm_enable,
	.wm_frame_based = vfe_wm_frame_based,
	.wm_get_ping_pong_status = vfe_wm_get_ping_pong_status,
	.wm_line_based = vfe_wm_line_based,
	.wm_set_framedrop_pattern = vfe_wm_set_framedrop_pattern,
	.wm_set_framedrop_period = vfe_wm_set_framedrop_period,
	.wm_set_ping_addr = vfe_wm_set_ping_addr,
	.wm_set_pong_addr = vfe_wm_set_pong_addr,
	.wm_set_subsample = vfe_wm_set_subsample,
	.wm_set_ub_cfg = vfe_wm_set_ub_cfg,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	void __iomem *vbif;

	vbif = devm_platform_ioremap_resource_byname(to_platform_device(dev), "vfe0_vbif");
	if (IS_ERR(vbif))
		dev_warn(dev, "no VBIF registers, its clock is left to gate\n");
	else
		vfe32_vbif = vbif;

	vfe->isr_ops = vfe_isr_ops_gen1;
	vfe->ops_gen1 = &vfe_ops_gen1_32;
	vfe->video_ops = vfe_video_ops_gen1;
}

const struct vfe_hw_ops vfe_ops_32 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.init_pix_ctrls = vfe_32_init_pix_ctrls,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_32_pm_domain_off,
	.pm_domain_on = vfe_32_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_gen1_disable,
	.vfe_enable = vfe_32_enable,
	.vfe_halt = vfe_gen1_halt,
	.violation_read = vfe_violation_read,
};
