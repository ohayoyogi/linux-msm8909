// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-32.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v3.2 (VFE32), as found
 * in MSM8909 and MSM8x10. Only the RDI (raw dump) paths are supported.
 *
 * Register usage from msm_isp32.c in Qualcomm's camera_v2 driver:
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-gen1.h"

#define VFE_0_HW_VERSION		0x000

#define VFE_0_GLOBAL_RESET_CMD		0x004
#define VFE_0_GLOBAL_RESET_CMD_ALL	0x3ff

#define VFE_0_CGC_OVERRIDE		0x00c
#define VFE_0_CGC_OVERRIDE_ALL		0x07ffffff

#define VFE_0_IRQ_CMD			0x018
#define VFE_0_IRQ_CMD_GLOBAL_CLEAR	BIT(0)

#define VFE_0_IRQ_MASK_0		0x01c
#define VFE_0_IRQ_MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 6)
#define VFE_0_IRQ_MASK_1		0x020
#define VFE_0_IRQ_MASK_1_VIOLATION			BIT(7)
#define VFE_0_IRQ_MASK_1_IMAGE_MASTER_OVERFLOW		GENMASK(14, 8)
#define VFE_0_IRQ_MASK_1_RESET_ACK			BIT(23)
#define VFE_0_IRQ_MASK_1_HALT_ACK			BIT(24)
#define VFE_0_IRQ_MASK_1_RDIn_SOF(n)			BIT((n) + 26)

#define VFE_0_IRQ_CLEAR_0		0x024
#define VFE_0_IRQ_CLEAR_1		0x028

#define VFE_0_IRQ_STATUS_0		0x02c
#define VFE_0_IRQ_STATUS_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 6)
#define VFE_0_IRQ_STATUS_1		0x030
#define VFE_0_IRQ_STATUS_1_VIOLATION			BIT(7)
#define VFE_0_IRQ_STATUS_1_IMAGE_MASTER_OVERFLOW	GENMASK(14, 8)
#define VFE_0_IRQ_STATUS_1_RESET_ACK			BIT(23)
#define VFE_0_IRQ_STATUS_1_HALT_ACK			BIT(24)
/* RDI start of frame, which is also when its register update takes effect */
#define VFE_0_IRQ_STATUS_1_RDIn_SOF(n)			BIT((n) + 26)

#define VFE_0_BUS_CMD			0x038
#define VFE_0_BUS_CMD_Mx_RLD_CMD(x)	BIT(x)

#define VFE_0_BUS_CFG			0x03c
#define VFE_0_BUS_CFG_EN		0x9

#define VFE_0_BUS_XBAR_CFG_x(x)		(0x40 + 0x4 * ((x) / 4))
#define VFE_0_BUS_XBAR_CFG_x_SHIFT(x)	(((x) % 4) * 8)
#define VFE_0_BUS_XBAR_CFG_RDIn(n)	(0xa0 + 0x20 * (n))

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

#define VFE_0_REG_UPDATE		0x260
#define VFE_0_REG_UPDATE_RDIn(n)	BIT(1 + (n))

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

/* VFE32 drops frames per output stream, not per write master: nothing to do here */
static void vfe_wm_set_framedrop_period(struct vfe_device *vfe, u8 wm, u8 per)
{
}

/* See vfe32_wm_state */
static void vfe_wm_set_framedrop_pattern(struct vfe_device *vfe, u8 wm, u32 pattern)
{
	vfe32_wm_state[wm].dropping = !pattern;
	vfe_wm_update_write_path(vfe, wm);
}

static void vfe_wm_set_subsample(struct vfe_device *vfe, u8 wm)
{
}

static void vfe_wm_set_ub_cfg(struct vfe_device *vfe, u8 wm, u16 offset, u16 depth)
{
	writel_relaxed(offset << 16 | depth,
		       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG(wm));
}

static void vfe_bus_reload_wm(struct vfe_device *vfe, u8 wm)
{
	wmb();
	writel_relaxed(VFE_0_BUS_CMD_Mx_RLD_CMD(wm), vfe->base + VFE_0_BUS_CMD);
	wmb();
}

static void vfe_wm_set_ping_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
	writel_relaxed(addr, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_PING_ADDR(wm));
}

static void vfe_wm_set_pong_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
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
	vfe->reg_update |= VFE_0_REG_UPDATE_RDIn(line_id);
	wmb();
	writel_relaxed(vfe->reg_update, vfe->base + VFE_0_REG_UPDATE);
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update &= ~VFE_0_REG_UPDATE_RDIn(line_id);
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

/* The pixel path is not supported: these are only here for the gen1 helpers */
static void vfe_set_ds(struct vfe_device *vfe) { }
static void vfe_set_cgc_override(struct vfe_device *vfe, u8 wm, u8 enable) { }
static void vfe_set_xbar_cfg(struct vfe_device *vfe, struct vfe_output *output, u8 enable) { }
static void vfe_set_realign_cfg(struct vfe_device *vfe, struct vfe_line *line, u8 enable) { }
static void vfe_set_demux_cfg(struct vfe_device *vfe, struct vfe_line *line) { }
static void vfe_set_scale_cfg(struct vfe_device *vfe, struct vfe_line *line) { }
static void vfe_set_crop_cfg(struct vfe_device *vfe, struct vfe_line *line) { }
static void vfe_set_clamp_cfg(struct vfe_device *vfe) { }
static void vfe_set_camif_cfg(struct vfe_device *vfe, struct vfe_line *line) { }
static void vfe_set_camif_cmd(struct vfe_device *vfe, u8 enable) { }
static void vfe_set_module_cfg(struct vfe_device *vfe, u8 enable) { }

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
	u32 violation = readl_relaxed(vfe->base + VFE_0_VIOLATION_STATUS);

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

	for (i = VFE_LINE_RDI0; i <= VFE_LINE_RDI2; i++)
		if (value1 & VFE_0_IRQ_STATUS_1_RDIn_SOF(i)) {
			vfe->isr_ops.reg_update(vfe, i);
			vfe->isr_ops.sof(vfe, i);
		}

	for (i = 0; i < MSM_VFE_IMAGE_MASTERS_NUM; i++)
		if (value0 & VFE_0_IRQ_STATUS_0_IMAGE_MASTER_n_PING_PONG(i))
			vfe->isr_ops.wm_done(vfe, i);

	return IRQ_HANDLED;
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
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_32_pm_domain_off,
	.pm_domain_on = vfe_32_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_gen1_disable,
	.vfe_enable = vfe_gen1_enable,
	.vfe_halt = vfe_gen1_halt,
	.violation_read = vfe_violation_read,
};
