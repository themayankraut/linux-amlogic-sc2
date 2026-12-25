// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/component.h>
#include <linux/kernel.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#include <drm/bridge/dw_hdmi.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_device.h>
#include <drm/drm_edid.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_print.h>

#include <linux/videodev2.h>

#include "meson_drv.h"
#include "meson_dw_hdmi.h"
#include "meson_registers.h"

#define DRIVER_NAME "meson-dw-hdmi"
#define DRIVER_DESC "Amlogic Meson HDMI-TX DRM driver"

/**
 * DOC: HDMI Output
 *
 * HDMI Output is composed of :
 *
 * - A Synopsys DesignWare HDMI Controller IP
 * - A TOP control block controlling the Clocks and PHY
 * - A custom HDMI PHY in order convert video to TMDS signal
 *
 * .. code::
 *
 *    ___________________________________
 *   |            HDMI TOP               |<= HPD
 *   |___________________________________|
 *   |                  |                |
 *   |  Synopsys HDMI   |   HDMI PHY     |=> TMDS
 *   |    Controller    |________________|
 *   |___________________________________|<=> DDC
 *
 *
 * The HDMI TOP block only supports HPD sensing.
 * The Synopsys HDMI Controller interrupt is routed
 * through the TOP Block interrupt.
 * Communication to the TOP Block and the Synopsys
 * HDMI Controller is done a pair of addr+read/write
 * registers.
 * The HDMI PHY is configured by registers in the
 * HHI register block.
 *
 * Pixel data arrives in 4:4:4 format from the VENC
 * block and the VPU HDMI mux selects either the ENCI
 * encoder for the 576i or 480i formats or the ENCP
 * encoder for all the other formats including
 * interlaced HD formats.
 * The VENC uses a DVI encoder on top of the ENCI
 * or ENCP encoders to generate DVI timings for the
 * HDMI controller.
 *
 * GXBB, GXL and GXM embeds the Synopsys DesignWare
 * HDMI TX IP version 2.01a with HDCP and I2C & S/PDIF
 * audio source interfaces.
 *
 * We handle the following features :
 *
 * - HPD Rise & Fall interrupt
 * - HDMI Controller Interrupt
 * - HDMI PHY Init for 480i to 1080p60
 * - VENC & HDMI Clock setup for 480i to 1080p60
 * - VENC Mode setup for 480i to 1080p60
 *
 * What is missing :
 *
 * - PHY, Clock and Mode setup for 2k && 4k modes
 * - SDDC Scrambling mode for HDMI 2.0a
 * - HDCP Setup
 * - CEC Management
 */

/* TOP Block Communication Channel */
#define HDMITX_TOP_ADDR_REG	0x0
#define HDMITX_TOP_DATA_REG	0x4
#define HDMITX_TOP_CTRL_REG	0x8
#define HDMITX_TOP_G12A_OFFSET	0x8000

/* Controller Communication Channel */
#define HDMITX_DWC_ADDR_REG	0x10
#define HDMITX_DWC_DATA_REG	0x14
#define HDMITX_DWC_CTRL_REG	0x18

/* HHI Registers */
#define HHI_MEM_PD_REG0		0x100 /* 0x40 */
#define HHI_HDMI_CLK_CNTL	0x1cc /* 0x73 */
#define HHI_HDMI_PHY_CNTL0	0x3a0 /* 0xe8 */
#define HHI_HDMI_PHY_CNTL1	0x3a4 /* 0xe9 */
#define  PHY_CNTL1_INIT		0x03900000
#define  PHY_INVERT		BIT(17)
#define HHI_HDMI_PHY_CNTL2	0x3a8 /* 0xea */
#define HHI_HDMI_PHY_CNTL3	0x3ac /* 0xeb */
#define HHI_HDMI_PHY_CNTL4	0x3b0 /* 0xec */
#define HHI_HDMI_PHY_CNTL5	0x3b4 /* 0xed */

/* HDMI PHY control registers, relative to the first one (HHI_HDMI_PHY_CNTL0) */
#define HDMI_PHY_CNTL0		0x00
#define HDMI_PHY_CNTL1		0x04
#define HDMI_PHY_CNTL2		0x08
#define HDMI_PHY_CNTL3		0x0c
#define HDMI_PHY_CNTL4		0x10
#define HDMI_PHY_CNTL5		0x14

/* Synopsys controller registers, see bridge/synopsys/dw-hdmi.h */
#define DWC_VP_PR_CD			0x0801
#define DWC_FC_INVIDCONF		0x1000
#define  DWC_FC_INVIDCONF_HDMI		BIT(3)
#define DWC_FC_AVICONF0			0x1019
#define DWC_FC_AVIVID			0x101c
#define DWC_FC_SCRAMBLER_CTRL		0x10e1
#define DWC_MC_CLKDIS			0x4001
#define  DWC_MC_CLKDIS_PIXELCLK		BIT(0)
#define  DWC_MC_CLKDIS_TMDSCLK		BIT(1)
#define  DWC_MC_CLKDIS_CSCCLK		BIT(4)
#define DWC_MC_SWRSTZ			0x4002
#define  DWC_MC_SWRSTZ_TMDSSWRST	BIT(1)

static DEFINE_SPINLOCK(reg_lock);

enum meson_venc_source {
	MESON_VENC_SOURCE_NONE = 0,
	MESON_VENC_SOURCE_ENCI = 1,
	MESON_VENC_SOURCE_ENCP = 2,
};

struct meson_dw_hdmi;

struct meson_dw_hdmi_data {
	unsigned int	(*top_read)(struct meson_dw_hdmi *dw_hdmi,
				    unsigned int addr);
	void		(*top_write)(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr, unsigned int data);
	unsigned int	(*dwc_read)(struct meson_dw_hdmi *dw_hdmi,
				    unsigned int addr);
	void		(*dwc_write)(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr, unsigned int data);
	u32 cntl0_init;
	u32 cntl1_init;
};

struct meson_dw_hdmi {
	struct dw_hdmi_plat_data dw_plat_data;
	struct meson_drm *priv;
	struct device *dev;
	void __iomem *hdmitx;
	const struct meson_dw_hdmi_data *data;
	struct reset_control *hdmitx_apb;
	struct reset_control *hdmitx_ctrl;
	struct reset_control *hdmitx_phy;
	struct regmap *phy;
	unsigned int phy_base;
	struct meson_sm_firmware *sm;
	u32 irq_stat;
	struct dw_hdmi *hdmi;
	struct drm_bridge *bridge;
	struct delayed_work hpd_work;

	/*
	 * boot_link: the bootloader left the controller and the PHY running,
	 * until the first PHY init. keep_window: that PHY init kept the link,
	 * until the end of the controller setup (see meson_dw_hdmi_reg_write).
	 */
	bool boot_link;
	bool keep_window;
};

/*
 * HPD must be stable this long before the connector is probed. HDMI switches
 * and TVs leaving standby toggle HPD many times, and the EDID is often not
 * readable yet between the edges: a probe then falls back to 1024x768 modes,
 * and the fbdev console keeps that size for good.
 */
#define MESON_DW_HDMI_HPD_DEBOUNCE_MS	500

static inline int dw_hdmi_is_compatible(struct meson_dw_hdmi *dw_hdmi,
					const char *compat)
{
	return of_device_is_compatible(dw_hdmi->dev->of_node, compat);
}

static void meson_dw_hdmi_phy_write(struct meson_dw_hdmi *dw_hdmi,
				    unsigned int reg, unsigned int val)
{
	regmap_write(dw_hdmi->phy, dw_hdmi->phy_base + reg, val);
}

static void meson_dw_hdmi_phy_update_bits(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int reg, unsigned int mask,
					  unsigned int val)
{
	regmap_update_bits(dw_hdmi->phy, dw_hdmi->phy_base + reg, mask, val);
}

/* PHY (via TOP bridge) and Controller dedicated register interface */

static unsigned int dw_hdmi_top_read(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr)
{
	unsigned long flags;
	unsigned int data;

	spin_lock_irqsave(&reg_lock, flags);

	/* ADDR must be written twice */
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_TOP_ADDR_REG);
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_TOP_ADDR_REG);

	/* Read needs a second DATA read */
	data = readl(dw_hdmi->hdmitx + HDMITX_TOP_DATA_REG);
	data = readl(dw_hdmi->hdmitx + HDMITX_TOP_DATA_REG);

	spin_unlock_irqrestore(&reg_lock, flags);

	return data;
}

static unsigned int dw_hdmi_g12a_top_read(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int addr)
{
	return readl(dw_hdmi->hdmitx + HDMITX_TOP_G12A_OFFSET + (addr << 2));
}

static inline void dw_hdmi_top_write(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr, unsigned int data)
{
	unsigned long flags;

	spin_lock_irqsave(&reg_lock, flags);

	/* ADDR must be written twice */
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_TOP_ADDR_REG);
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_TOP_ADDR_REG);

	/* Write needs single DATA write */
	writel(data, dw_hdmi->hdmitx + HDMITX_TOP_DATA_REG);

	spin_unlock_irqrestore(&reg_lock, flags);
}

static inline void dw_hdmi_g12a_top_write(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int addr, unsigned int data)
{
	writel(data, dw_hdmi->hdmitx + HDMITX_TOP_G12A_OFFSET + (addr << 2));
}

/* Helper to change specific bits in PHY registers */
static inline void dw_hdmi_top_write_bits(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int addr,
					  unsigned int mask,
					  unsigned int val)
{
	unsigned int data = dw_hdmi->data->top_read(dw_hdmi, addr);

	data &= ~mask;
	data |= val;

	dw_hdmi->data->top_write(dw_hdmi, addr, data);
}

static unsigned int dw_hdmi_dwc_read(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr)
{
	unsigned long flags;
	unsigned int data;

	spin_lock_irqsave(&reg_lock, flags);

	/* ADDR must be written twice */
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_DWC_ADDR_REG);
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_DWC_ADDR_REG);

	/* Read needs a second DATA read */
	data = readl(dw_hdmi->hdmitx + HDMITX_DWC_DATA_REG);
	data = readl(dw_hdmi->hdmitx + HDMITX_DWC_DATA_REG);

	spin_unlock_irqrestore(&reg_lock, flags);

	return data;
}

static unsigned int dw_hdmi_g12a_dwc_read(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int addr)
{
	return readb(dw_hdmi->hdmitx + addr);
}

static inline void dw_hdmi_dwc_write(struct meson_dw_hdmi *dw_hdmi,
				     unsigned int addr, unsigned int data)
{
	unsigned long flags;

	spin_lock_irqsave(&reg_lock, flags);

	/* ADDR must be written twice */
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_DWC_ADDR_REG);
	writel(addr & 0xffff, dw_hdmi->hdmitx + HDMITX_DWC_ADDR_REG);

	/* Write needs single DATA write */
	writel(data, dw_hdmi->hdmitx + HDMITX_DWC_DATA_REG);

	spin_unlock_irqrestore(&reg_lock, flags);
}

static inline void dw_hdmi_g12a_dwc_write(struct meson_dw_hdmi *dw_hdmi,
					  unsigned int addr, unsigned int data)
{
	writeb(data, dw_hdmi->hdmitx + addr);
}

/* Bridge */

/* SC2 PHY settings for the TMDS character rate (in kHz): CNTL0, CNTL3, CNTL5 */
static void meson_hdmi_sc2_phy_settings(unsigned int tmds_rate, u32 cntl[3])
{
	if (tmds_rate >= 371250) {
		/* 5.94Gbps, 3.7125Gbps */
		cntl[0] = 0x37eb65c4;
		cntl[2] = 0x0000080b;
	} else if (tmds_rate >= 297000) {
		/* 2.97Gbps */
		cntl[0] = 0x33eb42a2;
		cntl[2] = 0x00000003;
	} else {
		/* 1.485Gbps, and below */
		cntl[0] = 0x33eb4252;
		cntl[2] = 0x00000003;
	}
	cntl[1] = 0x2ab0ff3b;
}

/* Setup PHY bandwidth modes for the TMDS character rate (in kHz) */
static void meson_hdmi_phy_setup_mode(struct meson_dw_hdmi *dw_hdmi,
				      unsigned int tmds_rate)
{
	/*
	 * The TMDS rate is the pixel clock for 8-bit 4:4:4, half of it for
	 * 8-bit 4:2:0 and 1.25 times higher for 10-bit: 3840x2160 at 30 Hz
	 * in 10-bit needs the 3.7125 Gbps settings like 5.94 Gbps.
	 */
	if (dw_hdmi_is_compatible(dw_hdmi, "amlogic,meson-gxl-dw-hdmi") ||
	    dw_hdmi_is_compatible(dw_hdmi, "amlogic,meson-gxm-dw-hdmi")) {
		if (tmds_rate >= 371250) {
			/* 5.94Gbps, 3.7125Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x333d3282);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2136315b);
		} else if (tmds_rate >= 297000) {
			/* 2.97Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33303382);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2036315b);
		} else if (tmds_rate >= 148500) {
			/* 1.485Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33303362);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2016315b);
		} else {
			/* 742.5Mbps, and below */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33604142);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x0016315b);
		}
	} else if (dw_hdmi_is_compatible(dw_hdmi,
					 "amlogic,meson-gxbb-dw-hdmi")) {
		if (tmds_rate >= 371250) {
			/* 5.94Gbps, 3.7125Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33353245);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2100115b);
		} else if (tmds_rate >= 297000) {
			/* 2.97Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33634283);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0xb000115b);
		} else {
			/* 1.485Gbps, and below */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33632122);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2000115b);
		}
	} else if (dw_hdmi_is_compatible(dw_hdmi,
					 "amlogic,meson-g12a-dw-hdmi")) {
		if (tmds_rate >= 371250) {
			/* 5.94Gbps, 3.7125Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x37eb65c4);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2ab0ff3b);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL5, 0x0000080b);
		} else if (tmds_rate >= 297000) {
			/* 2.97Gbps */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33eb6262);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2ab0ff3b);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL5, 0x00000003);
		} else {
			/* 1.485Gbps, and below */
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, 0x33eb4242);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, 0x2ab0ff3b);
			meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL5, 0x00000003);
		}
	} else if (dw_hdmi_is_compatible(dw_hdmi,
					 "amlogic,meson-sc2-dw-hdmi")) {
		u32 cntl[3];

		meson_hdmi_sc2_phy_settings(tmds_rate, cntl);
		meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL5, cntl[2]);
		meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, cntl[0]);
		meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL3, cntl[1]);
	}
}

static inline void meson_dw_hdmi_phy_reset(struct meson_dw_hdmi *dw_hdmi)
{
	/* Enable and software reset */
	meson_dw_hdmi_phy_update_bits(dw_hdmi, HDMI_PHY_CNTL1, 0xf, 0xf);

	mdelay(2);

	/* Enable and unreset */
	meson_dw_hdmi_phy_update_bits(dw_hdmi, HDMI_PHY_CNTL1, 0xf, 0xe);

	mdelay(2);
}

/*
 * First PHY init after a boot with the boot logo: when the encoder kept the
 * boot mode and the PHY already runs with the settings and TMDS clock
 * pattern this mode needs, keep the link instead of resetting the PHY and
 * restarting the encoder, which makes the sink resynchronize for seconds.
 */
static bool meson_dw_hdmi_keep_link(struct meson_dw_hdmi *dw_hdmi,
				    unsigned int tmds_rate)
{
	static const unsigned int regs[] = {
		HDMI_PHY_CNTL0, HDMI_PHY_CNTL3, HDMI_PHY_CNTL5,
	};
	u32 expected[ARRAY_SIZE(regs)];
	unsigned int val;
	int i;

	dw_hdmi->keep_window = false;
	if (!dw_hdmi->boot_link)
		return false;
	dw_hdmi->boot_link = false;

	if (!dw_hdmi->priv->venc.boot_kept || tmds_rate > 340000)
		return false;

	if (dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_01) != 0x001f001f ||
	    dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_23) != 0x001f001f) {
		dev_info(dw_hdmi->dev, "Boot TMDS clock pattern differs, PHY reset\n");
		return false;
	}

	/* Compare with the settings for the mode, the PHY is not written */
	meson_hdmi_sc2_phy_settings(tmds_rate, expected);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regmap_read(dw_hdmi->phy, dw_hdmi->phy_base + regs[i], &val))
			return false;
		if (val != expected[i]) {
			dev_info(dw_hdmi->dev,
				 "Boot PHY setting %#x: %08x instead of %08x, PHY reset\n",
				 regs[i], val, expected[i]);
			return false;
		}
	}

	dw_hdmi->keep_window = true;

	return true;
}

/*
 * First controller setup after a boot with the boot logo: when the encoder
 * kept the boot mode, the PHY can be kept too (see meson_dw_hdmi_keep_link())
 * and the controller already sends this mode the way the setup would
 * program it, let dw-hdmi adopt the running link without programming its
 * video path, InfoFrames and audio, like the vendor kernel does. This is
 * limited to what the bootloader is known to send: 1920x1080 at 60 or
 * 59.94 Hz (VIC 16) in 10-bit YCbCr 4:4:4, without scrambling.
 */
static bool meson_dw_hdmi_adopt_boot(struct dw_hdmi *hdmi, void *data,
				     u8 vic, u32 format)
{
	struct meson_dw_hdmi *dw_hdmi = data;
	unsigned int avi, depth, clkdis;

	if (!dw_hdmi->boot_link || !dw_hdmi->priv->venc.boot_kept)
		return false;

	avi = dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_AVICONF0);
	depth = dw_hdmi->data->dwc_read(dw_hdmi, DWC_VP_PR_CD) >> 4;
	clkdis = dw_hdmi->data->dwc_read(dw_hdmi, DWC_MC_CLKDIS);

	if (vic != 16 || format != MEDIA_BUS_FMT_YUV10_1X30 ||
	    dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_AVIVID) != vic ||
	    depth != 5 || (avi & 0x3) != 2 ||
	    !(dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_INVIDCONF) & DWC_FC_INVIDCONF_HDMI) ||
	    (dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_SCRAMBLER_CTRL) & BIT(0)) ||
	    (clkdis & (DWC_MC_CLKDIS_PIXELCLK | DWC_MC_CLKDIS_TMDSCLK)))
		return false;

	if (!meson_dw_hdmi_keep_link(dw_hdmi, dw_hdmi_get_tmds_char_rate(hdmi) / 1000))
		return false;

	/* Nothing is reset or gated: no filter window */
	dw_hdmi->keep_window = false;
	dev_info(dw_hdmi->dev, "Adopting the HDMI link of the bootloader\n");

	return true;
}

static int dw_hdmi_phy_init(struct dw_hdmi *hdmi, void *data,
			    const struct drm_display_info *display,
			    const struct drm_display_mode *mode)
{
	struct meson_dw_hdmi *dw_hdmi = (struct meson_dw_hdmi *)data;
	struct meson_drm *priv = dw_hdmi->priv;
	unsigned int wr_clk =
		readl_relaxed(priv->io_base + _REG(VPU_HDMI_SETTING));
	/* Follows the output bus format: colour depth and YCbCr 4:2:0 */
	unsigned int tmds_rate = dw_hdmi_get_tmds_char_rate(hdmi) / 1000;

	DRM_DEBUG_DRIVER("\"%s\" tmds %u kHz div%d\n", mode->name, tmds_rate,
			 tmds_rate > 340000 ? 40 : 10);

	if (meson_dw_hdmi_keep_link(dw_hdmi, tmds_rate)) {
		dw_hdmi_set_high_tmds_clock_ratio(hdmi, display);
		dev_info(dw_hdmi->dev, "Keeping the HDMI link of the bootloader\n");
		return 0;
	}

	/* TMDS pattern setup */
	if (tmds_rate > 340000) {
		dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_01,
				  0);
		dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_23,
				  0x03ff03ff);
	} else {
		dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_01,
				  0x001f001f);
		dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_23,
				  0x001f001f);
	}

	/* Load TMDS pattern */
	dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_CNTL, 0x1);
	msleep(20);
	dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_TMDS_CLK_PTTN_CNTL, 0x2);

	/* Setup PHY parameters */
	meson_hdmi_phy_setup_mode(dw_hdmi, tmds_rate);

	/* Disable clock, fifo, fifo_wr */
	meson_dw_hdmi_phy_update_bits(dw_hdmi, HDMI_PHY_CNTL1, 0xf, 0);

	dw_hdmi_set_high_tmds_clock_ratio(hdmi, display);

	msleep(100);

	/* Reset PHY 3 times in a row */
	meson_dw_hdmi_phy_reset(dw_hdmi);
	meson_dw_hdmi_phy_reset(dw_hdmi);
	meson_dw_hdmi_phy_reset(dw_hdmi);

	/* Temporary Disable VENC video stream */
	if (priv->venc.hdmi_use_enci)
		writel_relaxed(0, priv->io_base + _REG(ENCI_VIDEO_EN));
	else
		writel_relaxed(0, priv->io_base + _REG(ENCP_VIDEO_EN));

	/* Temporary Disable HDMI video stream to HDMI-TX */
	writel_bits_relaxed(0x3, 0,
			    priv->io_base + _REG(VPU_HDMI_SETTING));
	writel_bits_relaxed(0xf << 8, 0,
			    priv->io_base + _REG(VPU_HDMI_SETTING));

	/* Re-Enable VENC video stream */
	if (priv->venc.hdmi_use_enci)
		writel_relaxed(1, priv->io_base + _REG(ENCI_VIDEO_EN));
	else
		writel_relaxed(1, priv->io_base + _REG(ENCP_VIDEO_EN));

	/* Push back HDMI clock settings */
	writel_bits_relaxed(0xf << 8, wr_clk & (0xf << 8),
			    priv->io_base + _REG(VPU_HDMI_SETTING));

	/* Enable and Select HDMI video source for HDMI-TX */
	if (priv->venc.hdmi_use_enci)
		writel_bits_relaxed(0x3, MESON_VENC_SOURCE_ENCI,
				    priv->io_base + _REG(VPU_HDMI_SETTING));
	else
		writel_bits_relaxed(0x3, MESON_VENC_SOURCE_ENCP,
				    priv->io_base + _REG(VPU_HDMI_SETTING));

	return 0;
}

static void dw_hdmi_phy_disable(struct dw_hdmi *hdmi,
				void *data)
{
	struct meson_dw_hdmi *dw_hdmi = (struct meson_dw_hdmi *)data;

	DRM_DEBUG_DRIVER("\n");

	dw_hdmi->boot_link = false;
	dw_hdmi->keep_window = false;
	/* The boot link is gone: stop offering its mode first */
	dw_hdmi->priv->venc.boot_kept = false;

	/* Fallback to init mode */
	meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL1, dw_hdmi->data->cntl1_init);
	meson_dw_hdmi_phy_write(dw_hdmi, HDMI_PHY_CNTL0, dw_hdmi->data->cntl0_init);
}

static enum drm_connector_status dw_hdmi_read_hpd(struct dw_hdmi *hdmi,
			     void *data)
{
	struct meson_dw_hdmi *dw_hdmi = (struct meson_dw_hdmi *)data;

	return !!dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_STAT0) ?
		connector_status_connected : connector_status_disconnected;
}

static void dw_hdmi_setup_hpd(struct dw_hdmi *hdmi,
			      void *data)
{
	struct meson_dw_hdmi *dw_hdmi = (struct meson_dw_hdmi *)data;

	/* Setup HPD Filter */
	dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_HPD_FILTER,
			  (0xa << 12) | 0xa0);

	/* Clear interrupts */
	dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_INTR_STAT_CLR,
			  HDMITX_TOP_INTR_HPD_RISE | HDMITX_TOP_INTR_HPD_FALL);

	/* Unmask interrupts */
	dw_hdmi_top_write_bits(dw_hdmi, HDMITX_TOP_INTR_MASKN,
			HDMITX_TOP_INTR_HPD_RISE | HDMITX_TOP_INTR_HPD_FALL,
			HDMITX_TOP_INTR_HPD_RISE | HDMITX_TOP_INTR_HPD_FALL);
}

static const struct dw_hdmi_phy_ops meson_dw_hdmi_phy_ops = {
	.adopt_boot = meson_dw_hdmi_adopt_boot,
	.init = dw_hdmi_phy_init,
	.disable = dw_hdmi_phy_disable,
	.read_hpd = dw_hdmi_read_hpd,
	.setup_hpd = dw_hdmi_setup_hpd,
};

static irqreturn_t dw_hdmi_top_irq(int irq, void *dev_id)
{
	struct meson_dw_hdmi *dw_hdmi = dev_id;
	u32 stat;

	stat = dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_INTR_STAT);
	dw_hdmi->data->top_write(dw_hdmi, HDMITX_TOP_INTR_STAT_CLR, stat);

	/* HPD Events, handle in the threaded interrupt handler */
	if (stat & (HDMITX_TOP_INTR_HPD_RISE | HDMITX_TOP_INTR_HPD_FALL)) {
		dw_hdmi->irq_stat = stat;
		return IRQ_WAKE_THREAD;
	}

	/* HDMI Controller Interrupt */
	if (stat & 1)
		return IRQ_NONE;

	/* TOFIX Handle HDCP Interrupts */

	return IRQ_HANDLED;
}

/* Threaded interrupt handler to manage HPD events */
static irqreturn_t dw_hdmi_top_thread_irq(int irq, void *dev_id)
{
	struct meson_dw_hdmi *dw_hdmi = dev_id;
	u32 stat = dw_hdmi->irq_stat;

	/*
	 * The interrupt is requested before the DesignWare bridge exists, and
	 * a sink connected at that time raises an HPD event right away. The
	 * connector state is read once the bridge is up, so drop the event.
	 */
	if (!dw_hdmi->hdmi || !dw_hdmi->bridge)
		return IRQ_HANDLED;

	/* HPD Events: act once HPD has been stable for the debounce time */
	if (stat & (HDMITX_TOP_INTR_HPD_RISE | HDMITX_TOP_INTR_HPD_FALL))
		mod_delayed_work(system_wq, &dw_hdmi->hpd_work,
				 msecs_to_jiffies(MESON_DW_HDMI_HPD_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static void meson_dw_hdmi_hpd_work(struct work_struct *work)
{
	struct meson_dw_hdmi *dw_hdmi = container_of(to_delayed_work(work),
						     struct meson_dw_hdmi,
						     hpd_work);
	bool hpd_connected;

	if (!dw_hdmi->hdmi || !dw_hdmi->bridge)
		return;

	hpd_connected = !!dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_STAT0);

	dw_hdmi_setup_rx_sense(dw_hdmi->hdmi, hpd_connected, hpd_connected);

	drm_helper_hpd_irq_event(dw_hdmi->bridge->dev);
	drm_bridge_hpd_notify(dw_hdmi->bridge,
			      hpd_connected ? connector_status_connected
					    : connector_status_disconnected);
}

/* DW HDMI Regmap */

static int meson_dw_hdmi_reg_read(void *context, unsigned int reg,
				  unsigned int *result)
{
	struct meson_dw_hdmi *dw_hdmi = context;

	*result = dw_hdmi->data->dwc_read(dw_hdmi, reg);

	return 0;

}

/*
 * While the controller setup of a kept boot link runs, from the encoder
 * keeping the boot mode until the overflow workaround at the end of the
 * setup, do not gate the video clocks of the controller and do not reset
 * its TMDS encoder: both briefly stop the TMDS data, which is enough for
 * some sinks to drop the link. The scrambler, whose settings need such a
 * reset, is known to stay off (see meson_dw_hdmi_boot_link_running()).
 */
static unsigned int meson_dw_hdmi_keep_filter(struct meson_dw_hdmi *dw_hdmi,
					      unsigned int reg,
					      unsigned int val)
{
	if (!dw_hdmi->keep_window &&
	    !(dw_hdmi->boot_link && dw_hdmi->priv->venc.boot_kept))
		return val;

	switch (reg) {
	case DWC_MC_CLKDIS:
		return val & ~(DWC_MC_CLKDIS_PIXELCLK | DWC_MC_CLKDIS_TMDSCLK |
			       DWC_MC_CLKDIS_CSCCLK);
	case DWC_MC_SWRSTZ:
		/* The last TMDS reset of the setup ends the window */
		if (!(val & DWC_MC_SWRSTZ_TMDSSWRST) && dw_hdmi->keep_window)
			dw_hdmi->keep_window = false;
		return val | DWC_MC_SWRSTZ_TMDSSWRST;
	default:
		return val;
	}
}

static int meson_dw_hdmi_reg_write(void *context, unsigned int reg,
				   unsigned int val)
{
	struct meson_dw_hdmi *dw_hdmi = context;

	val = meson_dw_hdmi_keep_filter(dw_hdmi, reg, val);
	dw_hdmi->data->dwc_write(dw_hdmi, reg, val);

	return 0;
}

static const struct regmap_config meson_dw_hdmi_regmap_config = {
	.reg_bits = 32,
	.val_bits = 8,
	.reg_read = meson_dw_hdmi_reg_read,
	.reg_write = meson_dw_hdmi_reg_write,
	.max_register = 0x10000,
	.fast_io = true,
};

static const struct meson_dw_hdmi_data meson_dw_hdmi_gxbb_data = {
	.top_read = dw_hdmi_top_read,
	.top_write = dw_hdmi_top_write,
	.dwc_read = dw_hdmi_dwc_read,
	.dwc_write = dw_hdmi_dwc_write,
	.cntl0_init = 0x0,
	.cntl1_init = PHY_CNTL1_INIT | PHY_INVERT,
};

static const struct meson_dw_hdmi_data meson_dw_hdmi_gxl_data = {
	.top_read = dw_hdmi_top_read,
	.top_write = dw_hdmi_top_write,
	.dwc_read = dw_hdmi_dwc_read,
	.dwc_write = dw_hdmi_dwc_write,
	.cntl0_init = 0x0,
	.cntl1_init = PHY_CNTL1_INIT,
};

static const struct meson_dw_hdmi_data meson_dw_hdmi_g12a_data = {
	.top_read = dw_hdmi_g12a_top_read,
	.top_write = dw_hdmi_g12a_top_write,
	.dwc_read = dw_hdmi_g12a_dwc_read,
	.dwc_write = dw_hdmi_g12a_dwc_write,
	.cntl0_init = 0x000b4242, /* Bandgap */
	.cntl1_init = PHY_CNTL1_INIT,
};

/*
 * On SC2 the clock gating and HDCP registers of the controller are reserved
 * for the secure world and are accessed through the secure monitor.
 */
#define HDMITX_DWC_SEC_ADDR(addr)	((addr) | BIT(24) | BIT(28))

static bool dw_hdmi_sc2_dwc_is_secure(unsigned int addr)
{
	switch (addr) {
	case 0x4001:	/* MC_CLKDIS */
	case 0x5000:	/* A_HDCPCFG0 */
	case 0x5001:	/* A_HDCPCFG1 */
	case 0x7904:	/* HDCP22REG_CTRL */
		return true;
	default:
		/* HDCPREG_SEED0/1, HDCPREG_DPK0..6 */
		return addr >= 0x7810 && addr <= 0x7818;
	}
}

static unsigned int dw_hdmi_sc2_dwc_read(struct meson_dw_hdmi *dw_hdmi,
					 unsigned int addr)
{
	s32 val;

	if (!dw_hdmi_sc2_dwc_is_secure(addr))
		return dw_hdmi_g12a_dwc_read(dw_hdmi, addr);

	if (meson_sm_call(dw_hdmi->sm, SM_HDMI_TX_READ, &val,
			  HDMITX_DWC_SEC_ADDR(addr), 0, 0, 0, 0))
		return 0;

	return val & 0xff;
}

static void dw_hdmi_sc2_dwc_write(struct meson_dw_hdmi *dw_hdmi,
				  unsigned int addr, unsigned int data)
{
	if (!dw_hdmi_sc2_dwc_is_secure(addr)) {
		dw_hdmi_g12a_dwc_write(dw_hdmi, addr, data);
		return;
	}

	meson_sm_call(dw_hdmi->sm, SM_HDMI_TX_WRITE, NULL,
		      HDMITX_DWC_SEC_ADDR(addr), data, 0, 0, 0);
}

static const struct meson_dw_hdmi_data meson_dw_hdmi_sc2_data = {
	.top_read = dw_hdmi_g12a_top_read,
	.top_write = dw_hdmi_g12a_top_write,
	.dwc_read = dw_hdmi_sc2_dwc_read,
	.dwc_write = dw_hdmi_sc2_dwc_write,
	.cntl0_init = 0x0,
	.cntl1_init = PHY_CNTL1_INIT,
};

static const struct regmap_config meson_dw_hdmi_phy_regmap_config = {
	.name = "phy",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = HDMI_PHY_CNTL5,
};

/*
 * The SC2 bootloader leaves ENCP, the controller and the PHY running with
 * its boot logo. Only hand the link over when the PHY is configured,
 * enabled and out of reset as dw_hdmi_phy_init() leaves it, the controller
 * is out of reset, does not scramble and sends 8 or 10 bits per component.
 */
static bool meson_dw_hdmi_boot_link_running(struct meson_dw_hdmi *dw_hdmi)
{
	unsigned int cntl0, cntl1, sw_reset, scrambler, avi, depth, bpc;

	if (!dw_hdmi->priv->venc.boot_active ||
	    !dw_hdmi_is_compatible(dw_hdmi, "amlogic,meson-sc2-dw-hdmi"))
		return false;

	regmap_read(dw_hdmi->phy, dw_hdmi->phy_base + HDMI_PHY_CNTL0, &cntl0);
	regmap_read(dw_hdmi->phy, dw_hdmi->phy_base + HDMI_PHY_CNTL1, &cntl1);
	sw_reset = dw_hdmi->data->top_read(dw_hdmi, HDMITX_TOP_SW_RESET);
	scrambler = dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_SCRAMBLER_CTRL);
	avi = dw_hdmi->data->dwc_read(dw_hdmi, DWC_FC_AVICONF0);
	depth = dw_hdmi->data->dwc_read(dw_hdmi, DWC_VP_PR_CD) >> 4;

	dev_info(dw_hdmi->dev,
		 "Boot link: PHY %08x %08x, reset %#x, scrambler %#x, AVI %#x (%s), depth %u (%s)\n",
		 cntl0, cntl1, sw_reset, scrambler, avi,
		 (avi & 0x3) == 0 ? "RGB" : (avi & 0x3) == 1 ? "YCbCr 4:2:2" :
		 (avi & 0x3) == 2 ? "YCbCr 4:4:4" : "YCbCr 4:2:0",
		 depth, depth == 0 || depth == 4 ? "8-bit" :
		 depth == 5 ? "10-bit" : depth == 6 ? "12-bit" : "other");

	bpc = depth == 0 || depth == 4 ? 8 : depth == 5 ? 10 : 0;
	if (cntl0 == dw_hdmi->data->cntl0_init || (cntl1 & 0xf) != 0xe ||
	    sw_reset || (scrambler & BIT(0)))
		bpc = 0;

	/* The encoder adopts the colour depth of the boot link */
	dw_hdmi->priv->venc.boot_bpc = bpc;

	return bpc;
}

static void meson_dw_hdmi_init(struct meson_dw_hdmi *meson_dw_hdmi)
{
	struct meson_drm *priv = meson_dw_hdmi->priv;

	/*
	 * Without HHI block, the system clock is the "isfr" clock and the
	 * memories are handled by the power domain.
	 */
	if (priv->hhi) {
		/* Enable clocks */
		regmap_update_bits(priv->hhi, HHI_HDMI_CLK_CNTL, 0xffff, 0x100);

		/* Bring HDMITX MEM output of power down */
		regmap_update_bits(priv->hhi, HHI_MEM_PD_REG0, 0xff << 8, 0);
	}

	/* Keep the controller and the PHY of the boot logo running */
	if (meson_dw_hdmi->boot_link) {
		meson_dw_hdmi->data->top_write(meson_dw_hdmi, HDMITX_TOP_CLK_CNTL,
			meson_dw_hdmi->data->top_read(meson_dw_hdmi,
						      HDMITX_TOP_CLK_CNTL) | 0xff);
		goto enable_irq;
	}

	/* Reset HDMITX APB & TX & PHY */
	reset_control_reset(meson_dw_hdmi->hdmitx_apb);
	reset_control_reset(meson_dw_hdmi->hdmitx_ctrl);
	reset_control_reset(meson_dw_hdmi->hdmitx_phy);

	/* Enable APB3 fail on error */
	if (!meson_vpu_is_g12a_gen(priv)) {
		writel_bits_relaxed(BIT(15), BIT(15),
				    meson_dw_hdmi->hdmitx + HDMITX_TOP_CTRL_REG);
		writel_bits_relaxed(BIT(15), BIT(15),
				    meson_dw_hdmi->hdmitx + HDMITX_DWC_CTRL_REG);
	}

	/* Bring out of reset */
	meson_dw_hdmi->data->top_write(meson_dw_hdmi,
				       HDMITX_TOP_SW_RESET,  0);

	msleep(20);

	meson_dw_hdmi->data->top_write(meson_dw_hdmi,
				       HDMITX_TOP_CLK_CNTL, 0xff);

	/* Enable normal output to PHY */
	meson_dw_hdmi->data->top_write(meson_dw_hdmi, HDMITX_TOP_BIST_CNTL, BIT(12));

	/* Setup PHY */
	meson_dw_hdmi_phy_write(meson_dw_hdmi, HDMI_PHY_CNTL1,
				meson_dw_hdmi->data->cntl1_init);
	meson_dw_hdmi_phy_write(meson_dw_hdmi, HDMI_PHY_CNTL0,
				meson_dw_hdmi->data->cntl0_init);

enable_irq:
	/* Enable HDMI-TX Interrupt */
	meson_dw_hdmi->data->top_write(meson_dw_hdmi, HDMITX_TOP_INTR_STAT_CLR,
				       HDMITX_TOP_INTR_CORE);

	meson_dw_hdmi->data->top_write(meson_dw_hdmi, HDMITX_TOP_INTR_MASKN,
				       HDMITX_TOP_INTR_CORE);

}

static void meson_disable_clk(void *data)
{
	clk_disable_unprepare(data);
}

static int meson_enable_clk(struct device *dev, char *name)
{
	struct clk *clk;
	int ret;

	clk = devm_clk_get(dev, name);
	if (IS_ERR(clk)) {
		dev_err(dev, "Unable to get %s pclk\n", name);
		return PTR_ERR(clk);
	}

	ret = clk_prepare_enable(clk);
	if (!ret)
		ret = devm_add_action_or_reset(dev, meson_disable_clk, clk);

	return ret;
}

static void meson_dw_hdmi_set_spd_infoframe(void *hdmi_tx,
					    const struct hdmi_spd_infoframe *frame)
{
	struct meson_dw_hdmi *meson_dw_hdmi = hdmi_tx;

	dw_hdmi_set_spd_infoframe(meson_dw_hdmi->hdmi, frame);
}

static int meson_dw_hdmi_bind(struct device *dev, struct device *master,
				void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	const struct meson_dw_hdmi_data *match;
	struct meson_dw_hdmi *meson_dw_hdmi;
	struct drm_device *drm = data;
	struct meson_drm *priv = drm->dev_private;
	struct dw_hdmi_plat_data *dw_plat_data;
	int irq;
	int ret;

	DRM_DEBUG_DRIVER("\n");

	match = of_device_get_match_data(&pdev->dev);
	if (!match) {
		dev_err(&pdev->dev, "failed to get match data\n");
		return -ENODEV;
	}

	meson_dw_hdmi = devm_kzalloc(dev, sizeof(*meson_dw_hdmi),
				     GFP_KERNEL);
	if (!meson_dw_hdmi)
		return -ENOMEM;

	meson_dw_hdmi->priv = priv;
	meson_dw_hdmi->dev = dev;
	meson_dw_hdmi->data = match;
	meson_dw_hdmi->phy = priv->hhi;
	meson_dw_hdmi->phy_base = HHI_HDMI_PHY_CNTL0;

	if (dw_hdmi_is_compatible(meson_dw_hdmi, "amlogic,meson-sc2-dw-hdmi")) {
		struct device_node *sm_np;
		struct resource *res;
		void __iomem *base;

		sm_np = of_parse_phandle(dev->of_node, "amlogic,secure-monitor", 0);
		if (!sm_np)
			return dev_err_probe(dev, -ENODEV, "No secure monitor\n");
		meson_dw_hdmi->sm = meson_sm_get(sm_np);
		of_node_put(sm_np);
		if (!meson_dw_hdmi->sm)
			return -EPROBE_DEFER;

		/* PHY registers in the analog controller, next to its PLLs */
		res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
		if (!res)
			return -EINVAL;

		base = devm_ioremap(dev, res->start, resource_size(res));
		if (!base)
			return -ENOMEM;

		meson_dw_hdmi->phy = devm_regmap_init_mmio(dev, base,
							   &meson_dw_hdmi_phy_regmap_config);
		if (IS_ERR(meson_dw_hdmi->phy))
			return PTR_ERR(meson_dw_hdmi->phy);
		meson_dw_hdmi->phy_base = 0;
	}
	dw_plat_data = &meson_dw_hdmi->dw_plat_data;

	ret = devm_regulator_get_enable_optional(dev, "hdmi");
	if (ret < 0 && ret != -ENODEV)
		return ret;

	meson_dw_hdmi->hdmitx_apb = devm_reset_control_get_exclusive(dev,
						"hdmitx_apb");
	if (IS_ERR(meson_dw_hdmi->hdmitx_apb)) {
		dev_err(dev, "Failed to get hdmitx_apb reset\n");
		return PTR_ERR(meson_dw_hdmi->hdmitx_apb);
	}

	meson_dw_hdmi->hdmitx_ctrl = devm_reset_control_get_exclusive(dev,
						"hdmitx");
	if (IS_ERR(meson_dw_hdmi->hdmitx_ctrl)) {
		dev_err(dev, "Failed to get hdmitx reset\n");
		return PTR_ERR(meson_dw_hdmi->hdmitx_ctrl);
	}

	meson_dw_hdmi->hdmitx_phy = devm_reset_control_get_exclusive(dev,
						"hdmitx_phy");
	if (IS_ERR(meson_dw_hdmi->hdmitx_phy)) {
		dev_err(dev, "Failed to get hdmitx_phy reset\n");
		return PTR_ERR(meson_dw_hdmi->hdmitx_phy);
	}

	meson_dw_hdmi->hdmitx = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(meson_dw_hdmi->hdmitx))
		return PTR_ERR(meson_dw_hdmi->hdmitx);

	ret = meson_enable_clk(dev, "isfr");
	if (ret)
		return ret;

	ret = meson_enable_clk(dev, "iahb");
	if (ret)
		return ret;

	ret = meson_enable_clk(dev, "venci");
	if (ret)
		return ret;

	dw_plat_data->regm = devm_regmap_init(dev, NULL, meson_dw_hdmi,
					      &meson_dw_hdmi_regmap_config);
	if (IS_ERR(dw_plat_data->regm))
		return PTR_ERR(dw_plat_data->regm);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	INIT_DELAYED_WORK(&meson_dw_hdmi->hpd_work, meson_dw_hdmi_hpd_work);

	ret = devm_request_threaded_irq(dev, irq, dw_hdmi_top_irq,
					dw_hdmi_top_thread_irq, IRQF_SHARED,
					"dw_hdmi_top_irq", meson_dw_hdmi);
	if (ret) {
		dev_err(dev, "Failed to request hdmi top irq\n");
		return ret;
	}

	meson_dw_hdmi->boot_link = meson_dw_hdmi_boot_link_running(meson_dw_hdmi);
	meson_dw_hdmi_init(meson_dw_hdmi);

	/* Bridge / Connector */

	dw_plat_data->priv_data = meson_dw_hdmi;
	dw_plat_data->phy_ops = &meson_dw_hdmi_phy_ops;
	dw_plat_data->phy_name = "meson_dw_hdmi_phy";
	dw_plat_data->phy_data = meson_dw_hdmi;
	dw_plat_data->input_bus_encoding = V4L2_YCBCR_ENC_709;
	dw_plat_data->ycbcr_420_allowed = true;
	dw_plat_data->disable_cec = true;
	dw_plat_data->output_port = 1;
	dw_plat_data->boot_link = meson_dw_hdmi->boot_link;

	if (dw_hdmi_is_compatible(meson_dw_hdmi, "amlogic,meson-gxl-dw-hdmi") ||
	    dw_hdmi_is_compatible(meson_dw_hdmi, "amlogic,meson-gxm-dw-hdmi") ||
	    dw_hdmi_is_compatible(meson_dw_hdmi, "amlogic,meson-g12a-dw-hdmi") ||
	    dw_hdmi_is_compatible(meson_dw_hdmi, "amlogic,meson-sc2-dw-hdmi"))
		dw_plat_data->use_drm_infoframe = true;

	platform_set_drvdata(pdev, meson_dw_hdmi);

	meson_dw_hdmi->hdmi = dw_hdmi_probe(pdev, &meson_dw_hdmi->dw_plat_data);
	if (IS_ERR(meson_dw_hdmi->hdmi))
		return PTR_ERR(meson_dw_hdmi->hdmi);

	meson_dw_hdmi->bridge = of_drm_find_and_get_bridge(pdev->dev.of_node);

	priv->hdmi_tx = meson_dw_hdmi;
	priv->hdmi_tx_set_spd_infoframe = meson_dw_hdmi_set_spd_infoframe;

	DRM_DEBUG_DRIVER("HDMI controller initialized\n");

	return 0;
}

static void meson_dw_hdmi_unbind(struct device *dev, struct device *master,
				   void *data)
{
	struct meson_dw_hdmi *meson_dw_hdmi = dev_get_drvdata(dev);
	struct platform_device *pdev = to_platform_device(dev);
	int irq = platform_get_irq(pdev, 0);

	meson_dw_hdmi->priv->hdmi_tx_set_spd_infoframe = NULL;
	meson_dw_hdmi->priv->hdmi_tx = NULL;

	devm_free_irq(dev, irq, meson_dw_hdmi);
	cancel_delayed_work_sync(&meson_dw_hdmi->hpd_work);
	dw_hdmi_unbind(meson_dw_hdmi->hdmi);
	drm_bridge_put(meson_dw_hdmi->bridge);
}

static const struct component_ops meson_dw_hdmi_ops = {
	.bind	= meson_dw_hdmi_bind,
	.unbind	= meson_dw_hdmi_unbind,
};

static int __maybe_unused meson_dw_hdmi_pm_suspend(struct device *dev)
{
	struct meson_dw_hdmi *meson_dw_hdmi = dev_get_drvdata(dev);

	if (!meson_dw_hdmi)
		return 0;

	cancel_delayed_work_sync(&meson_dw_hdmi->hpd_work);

	/* Reset TOP */
	meson_dw_hdmi->data->top_write(meson_dw_hdmi,
				       HDMITX_TOP_SW_RESET, 0);

	return 0;
}

static int __maybe_unused meson_dw_hdmi_pm_resume(struct device *dev)
{
	struct meson_dw_hdmi *meson_dw_hdmi = dev_get_drvdata(dev);

	if (!meson_dw_hdmi)
		return 0;

	/* The boot logo link does not survive a suspend */
	meson_dw_hdmi->boot_link = false;
	meson_dw_hdmi_init(meson_dw_hdmi);

	dw_hdmi_resume(meson_dw_hdmi->hdmi);

	return 0;
}

static int meson_dw_hdmi_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &meson_dw_hdmi_ops);
}

static void meson_dw_hdmi_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &meson_dw_hdmi_ops);
}

static const struct dev_pm_ops meson_dw_hdmi_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(meson_dw_hdmi_pm_suspend,
				meson_dw_hdmi_pm_resume)
};

static const struct of_device_id meson_dw_hdmi_of_table[] = {
	{ .compatible = "amlogic,meson-gxbb-dw-hdmi",
	  .data = &meson_dw_hdmi_gxbb_data },
	{ .compatible = "amlogic,meson-gxl-dw-hdmi",
	  .data = &meson_dw_hdmi_gxl_data },
	{ .compatible = "amlogic,meson-gxm-dw-hdmi",
	  .data = &meson_dw_hdmi_gxl_data },
	{ .compatible = "amlogic,meson-g12a-dw-hdmi",
	  .data = &meson_dw_hdmi_g12a_data },
	{ .compatible = "amlogic,meson-sc2-dw-hdmi",
	  .data = &meson_dw_hdmi_sc2_data },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_dw_hdmi_of_table);

static struct platform_driver meson_dw_hdmi_platform_driver = {
	.probe		= meson_dw_hdmi_probe,
	.remove		= meson_dw_hdmi_remove,
	.driver		= {
		.name		= DRIVER_NAME,
		.of_match_table	= meson_dw_hdmi_of_table,
		.pm = &meson_dw_hdmi_pm_ops,
	},
};
module_platform_driver(meson_dw_hdmi_platform_driver);

MODULE_AUTHOR("Neil Armstrong <narmstrong@baylibre.com>");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
