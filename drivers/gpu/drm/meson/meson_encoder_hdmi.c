// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/hdmi.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#include <media/cec-notifier.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include <linux/media-bus-format.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>

#include "meson_drv.h"
#include "meson_registers.h"
#include "meson_vclk.h"
#include "meson_venc.h"
#include "meson_encoder_hdmi.h"

struct meson_encoder_hdmi {
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_connector *connector;
	struct meson_drm *priv;
	unsigned long output_bus_fmt;
	struct cec_notifier *cec_notifier;
	struct drm_connector_funcs connector_funcs;
	enum drm_connector_status (*connector_detect)(struct drm_connector *connector,
						      bool force);
	struct drm_connector_state *
		(*connector_create_state)(struct drm_connector *connector);
	struct drm_connector_helper_funcs connector_helper_funcs;
	int (*connector_atomic_check)(struct drm_connector *connector,
				      struct drm_atomic_commit *state);
	struct delayed_work edid_retry_work;
	unsigned int edid_retries;
	/* Waiting for the EDID of a sink with HPD high: see the detect hook */
	struct delayed_work detect_retry_work;
	unsigned int detect_retries;
	unsigned int bad_edid_reads;
	bool sink_ready;
	bool sink_no_edid;
	bool sink_had_modes;
	bool sink_hide_once;
	bool sink_hidden_again;
	/* max bpc of a new connector state: 8, or the boot link's 10 */
	unsigned int default_bpc;
	/* FreeSync refresh range of the sink in Hz, 0 when it has none */
	unsigned int vrr_min_vfreq;
	unsigned int vrr_max_vfreq;
	/* Last FreeSync InfoFrame state sent: PB6 flags, PB7, PB8 */
	u8 freesync_flags;
	u8 freesync_min_hz;
	u8 freesync_max_hz;
};

/* Video clocks for a mode: see meson_vclk_setup() */
struct meson_encoder_hdmi_freqs {
	unsigned long long phy;
	unsigned long long vclk;
	unsigned long long venc;
	unsigned long long hdmi;
};

static bool meson_encoder_hdmi_bus_fmt_is_420(u32 bus_fmt)
{
	return bus_fmt == MEDIA_BUS_FMT_UYYVYY8_0_5X24 ||
	       bus_fmt == MEDIA_BUS_FMT_UYYVYY10_0_5X30;
}

/*
 * Colour depth that sets the TMDS rate for a bus format: 10-bit RGB, 4:4:4
 * and 4:2:0 run 1.25 times faster than 8-bit, YCbCr 4:2:2 is always sent in
 * a 12-bit container at the 8-bit rate.
 */
static unsigned int meson_encoder_hdmi_bus_fmt_bpc(u32 bus_fmt)
{
	switch (bus_fmt) {
	case MEDIA_BUS_FMT_RGB101010_1X30:
	case MEDIA_BUS_FMT_YUV10_1X30:
	case MEDIA_BUS_FMT_UYYVYY10_0_5X30:
		return 10;
	default:
		return 8;
	}
}

static void meson_encoder_hdmi_get_freqs(const struct drm_display_mode *mode,
					 int vic, bool yuv420, unsigned int bpc,
					 struct meson_encoder_hdmi_freqs *freqs)
{
	freqs->vclk = mode->clock * 1000ULL;

	/* For 420, pixel clock is half unlike venc clock */
	if (yuv420)
		freqs->vclk /= 2;

	/* TMDS clock is pixel_clock * 10, 1.25 times more for 10-bit */
	freqs->phy = freqs->vclk * 10 * bpc / 8;

	if (!vic) {
		freqs->venc = freqs->vclk;
		freqs->hdmi = freqs->vclk;
		return;
	}

	/* 480i/576i needs global pixel doubling */
	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		freqs->vclk *= 2;

	freqs->venc = freqs->vclk;
	freqs->hdmi = freqs->vclk;

	/* VENC double pixels for 1080i, 720p and YUV420 modes */
	if (meson_venc_hdmi_venc_repeat(vic) || yuv420)
		freqs->venc *= 2;

	freqs->vclk = max(freqs->venc, freqs->hdmi);

	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		freqs->venc /= 2;
}

static enum drm_mode_status
meson_encoder_hdmi_check_freqs(struct meson_drm *priv,
			       const struct drm_display_mode *mode, int vic,
			       bool yuv420, unsigned int bpc)
{
	struct meson_encoder_hdmi_freqs freqs;

	meson_encoder_hdmi_get_freqs(mode, vic, yuv420, bpc, &freqs);

	dev_dbg(priv->dev, "%s: phy=%lluHz vclk=%lluHz venc=%lluHz hdmi=%lluHz\n",
		__func__, freqs.phy, freqs.vclk, freqs.venc, freqs.hdmi);

	/* The DMT check takes the TMDS rate (the pixel clock for 8-bit) */
	if (!vic)
		return meson_vclk_dmt_supported_freq(priv, freqs.phy / 10);

	return meson_vclk_vic_supported_freq(priv, freqs.phy, freqs.vclk, bpc);
}

/*
 * Without an explicit request, keep 8 bits per component, as before deep
 * colour was supported: amdgpu does the same. A client that wants deep
 * colour, typically for HDR, raises the max bpc property. When the
 * bootloader drives the sink in 10-bit, start at 10 so that the first
 * modeset can keep its link (see meson_encoder_hdmi_keep_boot_mode()).
 */
static struct drm_connector_state *
meson_encoder_hdmi_connector_create_state(struct drm_connector *connector)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(connector->funcs, struct meson_encoder_hdmi,
			     connector_funcs);
	struct drm_connector_state *state;

	state = encoder_hdmi->connector_create_state(connector);
	if (!IS_ERR(state))
		state->max_requested_bpc = encoder_hdmi->default_bpc ?: 8;

	return state;
}

/* FreeSync over HDMI: an SPD InfoFrame with the AMD OUI, version 1 layout */
#define MESON_FREESYNC_SUPPORTED	BIT(0)
#define MESON_FREESYNC_ENABLED		BIT(1)
#define MESON_FREESYNC_ACTIVE		BIT(2)

/* The ENCP line counter has 13 bits */
#define MESON_VRR_MAX_VTOTAL		8192

/*
 * The colorimetries that the AVI InfoFrame can carry without the additional
 * colorimetry extension (DCI-P3 needs it)
 */
#define MESON_HDMI_COLORSPACES	(BIT(DRM_MODE_COLORIMETRY_SMPTE_170M_YCC) | \
				 BIT(DRM_MODE_COLORIMETRY_BT709_YCC) | \
				 BIT(DRM_MODE_COLORIMETRY_XVYCC_601) | \
				 BIT(DRM_MODE_COLORIMETRY_XVYCC_709) | \
				 BIT(DRM_MODE_COLORIMETRY_SYCC_601) | \
				 BIT(DRM_MODE_COLORIMETRY_OPYCC_601) | \
				 BIT(DRM_MODE_COLORIMETRY_OPRGB) | \
				 BIT(DRM_MODE_COLORIMETRY_BT2020_CYCC) | \
				 BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) | \
				 BIT(DRM_MODE_COLORIMETRY_BT2020_YCC))

/*
 * HPD alone does not show that a sink can be used. HDMI switches and
 * monitors with several inputs keep HPD high while another input is
 * selected, and do not answer on DDC then; TVs leave standby slowly. A
 * sink reported connected at that time has no modes, and Wayland
 * compositors only read the modes of a connector when it goes from
 * disconnected to connected (wlroots): once the EDID could be read,
 * nothing would bring the output up any more.
 *
 * So report a sink with HPD high as connected only once a valid EDID has
 * been read since HPD went high, and until then read it again, every
 * second at first, then every three seconds; the change to connected then
 * sends a hotplug event. Once reported connected, the sink stays connected
 * while HPD stays high, so that a DDC error never takes a lit output away.
 * An override or firmware EDID and a video= mode for the connector skip
 * the wait. A sink that answers on DDC but never sends a valid EDID is
 * reported connected after ten reads, with the no-EDID fallback modes. A
 * sink that does not answer on DDC at all needs one of the three.
 */
#define MESON_HDMI_DETECT_RETRY_FAST_MS	1000
#define MESON_HDMI_DETECT_RETRY_SLOW_MS	3000
#define MESON_HDMI_DETECT_FAST_RETRIES	10
#define MESON_HDMI_BAD_EDID_READS	10

/*
 * Connected without an EDID after all (the EDID read of the probe failed
 * right after the one of detect): report no modes rather than the 1024x768
 * no-EDID fallback modes, which the fbdev console would keep, and probe
 * again: every second at first, then every ten seconds.
 */
#define MESON_HDMI_EDID_RETRY_FAST_MS	1000
#define MESON_HDMI_EDID_RETRY_SLOW_MS	10000
#define MESON_HDMI_EDID_FAST_RETRIES	10

static void meson_encoder_hdmi_edid_retry_work(struct work_struct *work)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(to_delayed_work(work), struct meson_encoder_hdmi,
			     edid_retry_work);

	drm_kms_helper_hotplug_event(encoder_hdmi->priv->drm);
}

/* Detect again; a change of the connector status sends a hotplug event */
static void meson_encoder_hdmi_detect_retry_work(struct work_struct *work)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(to_delayed_work(work), struct meson_encoder_hdmi,
			     detect_retry_work);

	drm_helper_hpd_irq_event(encoder_hdmi->priv->drm);
}

static void meson_encoder_hdmi_sink_reset(struct meson_encoder_hdmi *encoder_hdmi)
{
	encoder_hdmi->detect_retries = 0;
	encoder_hdmi->bad_edid_reads = 0;
	encoder_hdmi->sink_ready = false;
	encoder_hdmi->sink_no_edid = false;
	encoder_hdmi->sink_had_modes = false;
	encoder_hdmi->sink_hide_once = false;
	encoder_hdmi->sink_hidden_again = false;
}

/* Called with the mode_config mutex held, like the probe helpers */
static enum drm_connector_status
meson_encoder_hdmi_connector_detect(struct drm_connector *connector, bool force)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(connector->funcs, struct meson_encoder_hdmi,
			     connector_funcs);
	struct device *dev = encoder_hdmi->priv->dev;
	const struct drm_edid *drm_edid;
	enum drm_connector_status status;
	bool valid;

	status = encoder_hdmi->connector_detect(connector, force);
	if (status != connector_status_connected) {
		meson_encoder_hdmi_sink_reset(encoder_hdmi);
		return status;
	}

	if (encoder_hdmi->sink_hide_once) {
		encoder_hdmi->sink_hide_once = false;
		encoder_hdmi->sink_ready = false;
		goto wait;
	}

	if (encoder_hdmi->sink_ready || !connector->ddc ||
	    connector->cmdline_mode.specified)
		return status;

	/* Returns the override or firmware EDID if there is one */
	drm_edid = drm_edid_read_ddc(connector, connector->ddc);
	valid = drm_edid_valid(drm_edid);
	drm_edid_free(drm_edid);

	if (!valid) {
		if (drm_probe_ddc(connector->ddc))
			encoder_hdmi->bad_edid_reads++;
		else
			encoder_hdmi->bad_edid_reads = 0;

		if (encoder_hdmi->bad_edid_reads >= MESON_HDMI_BAD_EDID_READS) {
			dev_info(dev, "HDMI sink without a valid EDID, using the default modes\n");
			encoder_hdmi->sink_no_edid = true;
			valid = true;
		}
	}

	if (valid) {
		if (encoder_hdmi->detect_retries)
			dev_info(dev, "HDMI sink ready after %u EDID retries\n",
				 encoder_hdmi->detect_retries);
		encoder_hdmi->detect_retries = 0;
		encoder_hdmi->sink_ready = true;
		return status;
	}

wait:
	if (!encoder_hdmi->detect_retries)
		dev_info(dev, "HDMI sink without a readable EDID, waiting for it\n");
	encoder_hdmi->detect_retries++;
	schedule_delayed_work(&encoder_hdmi->detect_retry_work,
			      msecs_to_jiffies(encoder_hdmi->detect_retries <=
					       MESON_HDMI_DETECT_FAST_RETRIES ?
					       MESON_HDMI_DETECT_RETRY_FAST_MS :
					       MESON_HDMI_DETECT_RETRY_SLOW_MS));

	return connector_status_disconnected;
}

/*
 * Variable refresh needs a FreeSync over HDMI sink: HDMI 2.1 VRR is
 * signalled with EMPs, which this HDMI TX cannot send. Like amdgpu, ignore
 * ranges of 10 Hz or less.
 */
static void meson_encoder_hdmi_update_vrr_capable(struct meson_encoder_hdmi *encoder_hdmi,
						  struct drm_connector *connector)
{
	const struct drm_display_info *info = &connector->display_info;
	unsigned int min_vfreq = 0, max_vfreq = 0;

	if (connector->status == connector_status_connected && info->is_hdmi &&
	    info->amd_vsdb.freesync_max_vfreq >
	    info->amd_vsdb.freesync_min_vfreq + 10) {
		min_vfreq = info->amd_vsdb.freesync_min_vfreq;
		max_vfreq = info->amd_vsdb.freesync_max_vfreq;
	}

	if (max_vfreq != encoder_hdmi->vrr_max_vfreq ||
	    min_vfreq != encoder_hdmi->vrr_min_vfreq)
		dev_dbg(encoder_hdmi->priv->dev, "FreeSync range %u-%u Hz\n",
			min_vfreq, max_vfreq);

	/* Read by commits without the mode_config lock */
	WRITE_ONCE(encoder_hdmi->vrr_min_vfreq, min_vfreq);
	WRITE_ONCE(encoder_hdmi->vrr_max_vfreq, max_vfreq);

	drm_connector_set_vrr_capable_property(connector, max_vfreq != 0);
}

/*
 * Until the first modeset, offer the mode the bootloader runs first, as
 * the preferred mode, so that the fbdev console (and a client that takes
 * the preferred mode) sets it and the link can be kept. The bootloader may
 * run the 1000/1001 rate of a CEA mode (frac_rate_policy) that the EDID
 * only lists at the integer rate: add that variant then, if valid.
 *
 * Keep offering it while the first modeset kept the boot link: a client
 * that probes the connector again, like the fbdev client on a hotplug
 * event, would otherwise take the EDID's preferred mode and replace the
 * running boot mode with a full modeset.
 */
static void meson_encoder_hdmi_prefer_boot_mode(struct meson_encoder_hdmi *encoder_hdmi,
						struct drm_connector *connector)
{
	struct meson_drm *priv = encoder_hdmi->priv;
	unsigned int clock = priv->venc.boot_clock;
	struct drm_display_mode *mode, *boot = NULL, *alt = NULL;

	if (!(priv->venc.boot_active || priv->venc.boot_kept) || !clock ||
	    connector->cmdline_mode.specified)
		return;

	list_for_each_entry(mode, &connector->modes, head) {
		if (!meson_venc_hdmi_boot_timing_matches(priv, mode))
			continue;
		if (abs(mode->clock - (int)clock) <= clock / 2000) {
			boot = mode;
			break;
		}
		if (!alt && drm_match_cea_mode(mode) &&
		    abs(DIV_ROUND_CLOSEST(mode->clock * 1000, 1001) - (int)clock) <=
		    clock / 2000)
			alt = mode;
	}

	if (!boot && alt) {
		boot = drm_mode_duplicate(connector->dev, alt);
		if (!boot)
			return;
		boot->clock = DIV_ROUND_CLOSEST(alt->clock * 1000, 1001);
		boot->type &= ~DRM_MODE_TYPE_PREFERRED;
		if (drm_bridge_chain_mode_valid(&encoder_hdmi->bridge,
						&connector->display_info,
						boot) != MODE_OK) {
			drm_mode_destroy(connector->dev, boot);
			return;
		}
		list_add(&boot->head, &connector->modes);
	}

	if (!boot)
		return;

	list_for_each_entry(mode, &connector->modes, head)
		mode->type &= ~DRM_MODE_TYPE_PREFERRED;
	boot->type |= DRM_MODE_TYPE_PREFERRED;
	list_move(&boot->head, &connector->modes);

	if (priv->venc.boot_active)
		dev_info(priv->dev, "Preferring the boot mode " DRM_MODE_FMT "\n",
			 DRM_MODE_ARG(boot));
}

static int meson_encoder_hdmi_fill_modes(struct drm_connector *connector,
					 u32 max_x, u32 max_y)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(connector->funcs, struct meson_encoder_hdmi,
			     connector_funcs);
	struct drm_display_mode *mode, *tmp;
	int count;

	count = drm_helper_probe_single_connector_modes(connector, max_x, max_y);

	meson_encoder_hdmi_update_vrr_capable(encoder_hdmi, connector);

	if (connector->status == connector_status_connected &&
	    connector->edid_blob_ptr) {
		meson_encoder_hdmi_prefer_boot_mode(encoder_hdmi, connector);
		encoder_hdmi->sink_had_modes = true;
	}

	if (connector->status != connector_status_connected ||
	    connector->edid_blob_ptr) {
		encoder_hdmi->edid_retries = 0;
		return count;
	}

	/* Keep user-forced modes (video=) for sinks without an EDID */
	if (connector->cmdline_mode.specified)
		return count;

	/* Answers on DDC but has no valid EDID: keep the fallback modes */
	if (encoder_hdmi->sink_no_edid)
		return count;

	list_for_each_entry_safe(mode, tmp, &connector->modes, head) {
		list_del(&mode->head);
		drm_mode_destroy(connector->dev, mode);
	}

	/*
	 * The EDID could be read by detect a moment ago. If no client got
	 * modes from this sink yet, report it disconnected once more, then
	 * connected again when the EDID can be read: a client that got no
	 * modes sees it as a new sink. Only once while HPD stays high, so
	 * that a sink that keeps failing cannot make it flap.
	 */
	if (connector->ddc && !connector->force &&
	    !encoder_hdmi->sink_had_modes && !encoder_hdmi->sink_hidden_again) {
		encoder_hdmi->sink_hide_once = true;
		encoder_hdmi->sink_hidden_again = true;
		schedule_delayed_work(&encoder_hdmi->detect_retry_work,
				      msecs_to_jiffies(MESON_HDMI_DETECT_RETRY_FAST_MS));
		return 0;
	}

	if (encoder_hdmi->edid_retries < MESON_HDMI_EDID_FAST_RETRIES)
		encoder_hdmi->edid_retries++;
	schedule_delayed_work(&encoder_hdmi->edid_retry_work,
			      msecs_to_jiffies(encoder_hdmi->edid_retries <
					       MESON_HDMI_EDID_FAST_RETRIES ?
					       MESON_HDMI_EDID_RETRY_FAST_MS :
					       MESON_HDMI_EDID_RETRY_SLOW_MS));

	return 0;
}

/*
 * The InfoFrames are only sent on a modeset, and nothing asks for one when
 * only the HDR metadata or the Colorspace changes: the bridge atomic_check
 * hooks run only for a modeset. Ask for it from the connector check like dw-hdmi does for its
 * own connector.
 */
static int meson_encoder_hdmi_connector_atomic_check(struct drm_connector *connector,
						     struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi =
		container_of(connector->helper_private, struct meson_encoder_hdmi,
			     connector_helper_funcs);
	struct drm_connector_state *old_state =
		drm_atomic_get_old_connector_state(state, connector);
	struct drm_connector_state *new_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (encoder_hdmi->connector_atomic_check) {
		ret = encoder_hdmi->connector_atomic_check(connector, state);
		if (ret)
			return ret;
	}

	if (!new_state->crtc)
		return 0;

	if (drm_connector_atomic_hdr_metadata_equal(old_state, new_state) &&
	    old_state->colorspace == new_state->colorspace)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	crtc_state->mode_changed = true;

	return 0;
}

#define bridge_to_meson_encoder_hdmi(x) \
	container_of(x, struct meson_encoder_hdmi, bridge)

static int meson_encoder_hdmi_attach(struct drm_bridge *bridge,
				     struct drm_encoder *encoder,
				     enum drm_bridge_attach_flags flags)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	return drm_bridge_attach(encoder, encoder_hdmi->bridge.next_bridge,
				 &encoder_hdmi->bridge, flags);
}

static void meson_encoder_hdmi_detach(struct drm_bridge *bridge)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	cec_notifier_conn_unregister(encoder_hdmi->cec_notifier);
	encoder_hdmi->cec_notifier = NULL;
}

static void meson_encoder_hdmi_set_vclk(struct meson_encoder_hdmi *encoder_hdmi,
					const struct drm_display_mode *mode,
					unsigned int bpc)
{
	struct meson_drm *priv = encoder_hdmi->priv;
	int vic = drm_match_cea_mode(mode);
	bool yuv420 = meson_encoder_hdmi_bus_fmt_is_420(encoder_hdmi->output_bus_fmt);
	struct meson_encoder_hdmi_freqs freqs;

	meson_encoder_hdmi_get_freqs(mode, vic, yuv420, bpc, &freqs);

	if (!vic) {
		meson_vclk_setup(priv, MESON_VCLK_TARGET_DMT, freqs.phy,
				 freqs.vclk, freqs.vclk, freqs.vclk, false, bpc);
		return;
	}

	dev_dbg(priv->dev,
		"phy:%lluHz vclk=%lluHz venc=%lluHz hdmi=%lluHz enci=%d bpc=%u\n",
		freqs.phy, freqs.vclk, freqs.venc, freqs.hdmi,
		priv->venc.hdmi_use_enci, bpc);

	meson_vclk_setup(priv, MESON_VCLK_TARGET_HDMI, freqs.phy, freqs.vclk,
			 freqs.venc, freqs.hdmi, priv->venc.hdmi_use_enci, bpc);
}

/*
 * A kept boot link may run its clocks a little off the mode's exact rates
 * (the bootloader's 1000/1001 PLL setting): 500 ppm, well below the 1000
 * ppm between a CEA rate and its 1000/1001 variant.
 */
#define MESON_HDMI_KEEP_CLK_PPM		500

static bool meson_encoder_hdmi_clk_at(struct clk *clk, unsigned long long rate)
{
	u64 cur = clk_get_rate(clk);

	return abs_diff(cur, (u64)rate) * 1000000 <=
	       (u64)rate * MESON_HDMI_KEEP_CLK_PPM;
}

/*
 * The first modeset can keep the HDMI link of the boot logo running when it
 * sets the mode the bootloader runs, in its colour depth (8 or 10 bits):
 * - 4:4:4 at that depth into and out of dw-hdmi (RGB or YCbCr out: the
 *   TMDS rate is the same), no 4:2:2 or 4:2:0,
 * - no VRR, HDR metadata or other colorimetry,
 * - a CEA mode without pixel repetition or scrambling,
 * - the video clocks already run at the mode's rates, so that nothing has
 *   to be set (the bootloader may use other dividers or a 1000/1001 PLL
 *   setting that the clock framework would round differently).
 * Every other case takes the full modeset.
 */
static bool meson_encoder_hdmi_keep_boot_mode(struct meson_encoder_hdmi *encoder_hdmi,
					      const struct drm_crtc_state *crtc_state,
					      const struct drm_connector_state *conn_state,
					      u32 tmds_fmt, int vic)
{
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct meson_drm *priv = encoder_hdmi->priv;
	unsigned int bpc = priv->venc.boot_bpc;
	struct meson_encoder_hdmi_freqs freqs;
	bool fmt_ok;

	if (!priv->venc.boot_active)
		return false;

	if (bpc == 10)
		fmt_ok = encoder_hdmi->output_bus_fmt == MEDIA_BUS_FMT_YUV10_1X30 &&
			 (tmds_fmt == MEDIA_BUS_FMT_YUV10_1X30 ||
			  tmds_fmt == MEDIA_BUS_FMT_RGB101010_1X30);
	else
		fmt_ok = bpc == 8 &&
			 encoder_hdmi->output_bus_fmt == MEDIA_BUS_FMT_YUV8_1X24 &&
			 (tmds_fmt == MEDIA_BUS_FMT_YUV8_1X24 ||
			  tmds_fmt == MEDIA_BUS_FMT_RGB888_1X24);

	if (!fmt_ok || crtc_state->vrr_enabled ||
	    conn_state->hdr_output_metadata ||
	    conn_state->colorspace != DRM_MODE_COLORIMETRY_DEFAULT) {
		dev_info(priv->dev,
			 "Boot mode not kept: boot %u-bit, format %#lx -> %#x, vrr %d, hdr %d, colorspace %u\n",
			 bpc, encoder_hdmi->output_bus_fmt, tmds_fmt,
			 crtc_state->vrr_enabled, !!conn_state->hdr_output_metadata,
			 conn_state->colorspace);
		return false;
	}

	if (!vic || meson_venc_hdmi_venc_repeat(vic) || mode->clock > 340000 ||
	    !meson_venc_hdmi_boot_mode_matches(priv, mode, bpc))
		return false;

	meson_encoder_hdmi_get_freqs(mode, vic, false, bpc, &freqs);

	/*
	 * Only the clocks the link depends on: the PHY (TMDS), the encoder
	 * and the HDMI TX pixel clock. The bootloader may divide the PLL
	 * differently in between (10-bit: PLL / 2 / 6.25 into the video
	 * clock, where the driver plans PLL / 6.25 and a later / 2).
	 */
	if (!meson_encoder_hdmi_clk_at(priv->tmds_clk, freqs.phy) ||
	    !meson_encoder_hdmi_clk_at(priv->venc_clk, freqs.venc) ||
	    !meson_encoder_hdmi_clk_at(priv->hdmi_tx_clk, freqs.hdmi)) {
		dev_info(priv->dev,
			 "Boot video clocks tmds/venc/hdmi_tx %lu/%lu/%lu Hz (vid_pll_div %lu) differ from %llu/%llu/%llu by more than %u ppm, full modeset\n",
			 clk_get_rate(priv->tmds_clk),
			 clk_get_rate(priv->venc_clk),
			 clk_get_rate(priv->hdmi_tx_clk),
			 priv->vid_pll_div_clk ?
			 clk_get_rate(priv->vid_pll_div_clk) : 0,
			 freqs.phy, freqs.venc, freqs.hdmi,
			 MESON_HDMI_KEEP_CLK_PPM);
		return false;
	}

	dev_info(priv->dev,
		 "Boot video clocks tmds/venc/hdmi_tx %lu/%lu/%lu Hz (vid_pll_div %lu) kept as they are\n",
		 clk_get_rate(priv->tmds_clk), clk_get_rate(priv->venc_clk),
		 clk_get_rate(priv->hdmi_tx_clk),
		 priv->vid_pll_div_clk ? clk_get_rate(priv->vid_pll_div_clk) : 0);

	return true;
}

static enum drm_mode_status meson_encoder_hdmi_mode_valid(struct drm_bridge *bridge,
					const struct drm_display_info *display_info,
					const struct drm_display_mode *mode)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	struct meson_drm *priv = encoder_hdmi->priv;
	bool is_hdmi2_sink = display_info->hdmi.scdc.supported ||
			     (display_info->color_formats &
			      BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR420));
	int vic = drm_match_cea_mode(mode);
	bool yuv420_only, yuv420_also;
	enum drm_mode_status status;

	dev_dbg(priv->dev, "Modeline " DRM_MODE_FMT "\n", DRM_MODE_ARG(mode));

	/* If sink does not support 540MHz, reject the non-420 HDMI2 modes */
	if (display_info->max_tmds_clock &&
	    mode->clock > display_info->max_tmds_clock &&
	    !drm_mode_is_420_only(display_info, mode) &&
	    !drm_mode_is_420_also(display_info, mode))
		return MODE_BAD;

	/* The SC2 clock plan does not cover the ENCI (480i/576i) path yet */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_SC2) &&
	    (mode->flags & DRM_MODE_FLAG_DBLCLK))
		return MODE_BAD;

	/* Check against non-VIC supported modes */
	if (!vic) {
		status = meson_venc_hdmi_supported_mode(mode);
		if (status != MODE_OK)
			return status;

		return meson_encoder_hdmi_check_freqs(priv, mode, 0, false, 8);
	/* Check against supported VIC modes */
	} else if (!meson_venc_hdmi_supported_vic(vic))
		return MODE_BAD;

	yuv420_only = drm_mode_is_420_only(display_info, mode);
	yuv420_also = is_hdmi2_sink && drm_mode_is_420_also(display_info, mode);

	/*
	 * Check the format dw-hdmi selects: RGB or YCbCr 4:4:4 when the sink
	 * takes the TMDS rate, YCbCr 4:2:0 for a 4:2:0-only mode or when the
	 * full rate does not fit (in the sink or in the clocks).
	 */
	if (!yuv420_only) {
		status = MODE_CLOCK_HIGH;
		if (!display_info->max_tmds_clock ||
		    mode->clock <= display_info->max_tmds_clock)
			status = meson_encoder_hdmi_check_freqs(priv, mode, vic,
								false, 8);
		if (status == MODE_OK || !yuv420_also)
			return status;
	}

	return meson_encoder_hdmi_check_freqs(priv, mode, vic, true, 8);
}

/* GXM and later have the HDMI dither block (VPU_HDMI_DITH_CNTL) */
static bool meson_encoder_hdmi_has_dith(struct meson_drm *priv)
{
	return meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM) ||
	       meson_vpu_is_g12a_gen(priv);
}

static void meson_encoder_hdmi_atomic_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	unsigned int ycrcb_map = VPU_HDMI_OUTPUT_CBYCR;
	struct meson_drm *priv = encoder_hdmi->priv;
	struct drm_connector_state *conn_state;
	const struct drm_display_mode *mode;
	struct drm_bridge_state *next_state;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;
	bool yuv420_mode = false;
	unsigned int tmds_bpc = 8;
	u32 tmds_fmt = 0;
	u32 fmt_ctrl;
	bool keep;
	int vic;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (WARN_ON(!conn_state))
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (WARN_ON(!crtc_state))
		return;

	mode = &crtc_state->adjusted_mode;

	vic = drm_match_cea_mode(mode);

	dev_dbg(priv->dev, "\"%s\" vic %d\n", mode->name, vic);

	if (meson_encoder_hdmi_bus_fmt_is_420(encoder_hdmi->output_bus_fmt)) {
		ycrcb_map = VPU_HDMI_OUTPUT_CRYCB;
		yuv420_mode = true;
	} else if (encoder_hdmi->output_bus_fmt == MEDIA_BUS_FMT_UYVY8_1X16) {
		ycrcb_map = VPU_HDMI_OUTPUT_CRYCB;
	}

	/*
	 * The TMDS rate follows what dw-hdmi sends, which can differ from its
	 * input: 10-bit YCbCr 4:4:4 in, 4:2:2 out runs at the 8-bit rate.
	 */
	next_state = drm_atomic_get_new_bridge_state(state, bridge->next_bridge);
	if (next_state) {
		tmds_fmt = next_state->output_bus_cfg.format;
		tmds_bpc = meson_encoder_hdmi_bus_fmt_bpc(tmds_fmt);
	}

	/* VENC + VENC-DVI Mode setup, or keep the running boot mode */
	keep = meson_encoder_hdmi_keep_boot_mode(encoder_hdmi, crtc_state,
						 conn_state, tmds_fmt, vic);
	if (keep)
		meson_venc_hdmi_keep_boot_mode(priv, ycrcb_map);
	else
		meson_venc_hdmi_mode_set(priv, vic, ycrcb_map, yuv420_mode,
					 mode);
	priv->venc.boot_active = false;
	priv->venc.boot_kept = keep;

	/*
	 * VCLK Set clock: the kept boot link already runs at the mode's
	 * rates, only protect them from other users like a modeset does,
	 * without setting them (a retune of the PLL can drop the link).
	 * Otherwise, first move the HDMI PLL to the DCO the driver
	 * uses if the bootloader's setting was kept until now.
	 */
	if (keep) {
		meson_vclk_keep_rates(priv);
	} else {
		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_SC2) &&
		    !priv->hdmi_pll_default)
			meson_vclk_hdmi_pll_default(priv);
		meson_encoder_hdmi_set_vclk(encoder_hdmi, mode, tmds_bpc);
	}

	if (yuv420_mode)
		/* Setup YUV420 to HDMI-TX, no 10bit diphering */
		fmt_ctrl = 2 | (2 << 2);
	else if (encoder_hdmi->output_bus_fmt == MEDIA_BUS_FMT_UYVY8_1X16)
		/* Setup YUV422 to HDMI-TX, no 10bit diphering */
		fmt_ctrl = 1 | (2 << 2);
	else
		/* Setup YUV444 to HDMI-TX, no 10bit diphering */
		fmt_ctrl = 0;

	if (meson_encoder_hdmi_has_dith(priv)) {
		u32 hdmi_setting = readl_relaxed(priv->io_base +
						 _REG(VPU_HDMI_SETTING));
		/*
		 * The inversion meson_venc_hdmi_mode_set() puts in
		 * VPU_HDMI_SETTING, from the mode: a kept boot link has its
		 * syncs in the dither block already for 10-bit.
		 */
		u32 sync_inv = (mode->flags & DRM_MODE_FLAG_PHSYNC ?
				VPU_HDMI_INV_HSYNC : 0) |
			       (mode->flags & DRM_MODE_FLAG_PVSYNC ?
				VPU_HDMI_INV_VSYNC : 0);

		/*
		 * Program the dither block fully, whatever the bootloader left
		 * there, like Amlogic does on GXM and later. 8-bit: 12 to 10-bit
		 * rounding and 10 to 8-bit dithering on, the sync polarity in
		 * VPU_HDMI_SETTING only. 10-bit: no rounding nor dithering, and
		 * the sync polarity in the dither block only, never in both
		 * places (that inverts it twice).
		 */
		if (meson_encoder_hdmi_bus_fmt_bpc(encoder_hdmi->output_bus_fmt) == 10) {
			void __iomem *fmt = priv->io_base + _REG(VPU_HDMI_FMT_CTRL);
			void __iomem *dith = priv->io_base + _REG(VPU_HDMI_DITH_CNTL);
			u32 dith_mask = VPU_HDMI_DITH_SYNC_INV | VPU_HDMI_DITH_10_TO_8;

			/*
			 * A kept link: keep the chroma downsampling of the
			 * bootloader (bits 3:2, unused in 4:4:4) and only write
			 * the registers that differ.
			 */
			if (keep)
				fmt_ctrl |= readl_relaxed(fmt) & (0x3 << 2);
			if (!keep || readl_relaxed(fmt) != fmt_ctrl)
				writel_relaxed(fmt_ctrl, fmt);
			if (!keep || (hdmi_setting & sync_inv))
				writel_relaxed(hdmi_setting & ~sync_inv,
					       priv->io_base + _REG(VPU_HDMI_SETTING));
			if (!keep || (readl_relaxed(dith) & dith_mask) != sync_inv)
				writel_bits_relaxed(dith_mask, sync_inv, dith);
		} else {
			writel_relaxed(fmt_ctrl | VPU_HDMI_FMT_ROUND_12_TO_10,
				       priv->io_base + _REG(VPU_HDMI_FMT_CTRL));
			writel_bits_relaxed(VPU_HDMI_DITH_SYNC_INV |
					    VPU_HDMI_DITH_10_TO_8,
					    VPU_HDMI_DITH_10_TO_8,
					    priv->io_base + _REG(VPU_HDMI_DITH_CNTL));
		}
	} else {
		/* No 12 to 10-bit rounding (bit 10) nor dithering (bit 4) */
		writel_relaxed(fmt_ctrl, priv->io_base + _REG(VPU_HDMI_FMT_CTRL));
	}

	dev_dbg(priv->dev, "%s\n", priv->venc.hdmi_use_enci ? "VENCI" : "VENCP");

	if (keep)
		dev_info(priv->dev, "Keeping the boot mode " DRM_MODE_FMT "\n",
			 DRM_MODE_ARG(mode));
	else if (priv->venc.hdmi_use_enci)
		writel_relaxed(1, priv->io_base + _REG(ENCI_VIDEO_EN));
	else
		writel_relaxed(1, priv->io_base + _REG(ENCP_VIDEO_EN));
}

static void meson_encoder_hdmi_atomic_disable(struct drm_bridge *bridge,
					      struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	struct meson_drm *priv = encoder_hdmi->priv;

	meson_venc_vrr_disable(priv);

	writel_bits_relaxed(0x3, 0,
			    priv->io_base + _REG(VPU_HDMI_SETTING));

	writel_relaxed(0, priv->io_base + _REG(ENCI_VIDEO_EN));
	writel_relaxed(0, priv->io_base + _REG(ENCP_VIDEO_EN));

	priv->venc.boot_active = false;
	priv->venc.boot_kept = false;
}

static const u32 meson_encoder_hdmi_out_bus_fmts[] = {
	MEDIA_BUS_FMT_YUV8_1X24,
	MEDIA_BUS_FMT_UYVY8_1X16,
	MEDIA_BUS_FMT_UYYVYY8_0_5X24,
	/* SC2 only */
	MEDIA_BUS_FMT_YUV10_1X30,
	MEDIA_BUS_FMT_UYYVYY10_0_5X30,
};

static u32 *
meson_encoder_hdmi_get_inp_bus_fmts(struct drm_bridge *bridge,
					struct drm_bridge_state *bridge_state,
					struct drm_crtc_state *crtc_state,
					struct drm_connector_state *conn_state,
					u32 output_fmt,
					unsigned int *num_input_fmts)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	const struct drm_display_mode *mode = &crtc_state->mode;
	unsigned int bpc = meson_encoder_hdmi_bus_fmt_bpc(output_fmt);
	struct meson_drm *priv = encoder_hdmi->priv;
	u32 *input_fmts = NULL;
	int i;

	*num_input_fmts = 0;

	/*
	 * 10-bit output is only supported on SC2, and only where the video
	 * clocks can be set up for it: 3840x2160 at 50/60 Hz only as 4:2:0.
	 * For 8-bit, only refuse a format the clocks cannot do when 4:2:0
	 * can be used instead, as mode_valid() expects.
	 */
	if (bpc != 8 && !meson_vpu_is_compatible(priv, VPU_COMPATIBLE_SC2))
		return NULL;

	if (meson_encoder_hdmi_check_freqs(priv, mode, drm_match_cea_mode(mode),
					   meson_encoder_hdmi_bus_fmt_is_420(output_fmt),
					   bpc) != MODE_OK &&
	    (bpc != 8 ||
	     (!meson_encoder_hdmi_bus_fmt_is_420(output_fmt) &&
	      drm_mode_is_420(&conn_state->connector->display_info, mode))))
		return NULL;

	for (i = 0 ; i < ARRAY_SIZE(meson_encoder_hdmi_out_bus_fmts) ; ++i) {
		if (output_fmt == meson_encoder_hdmi_out_bus_fmts[i]) {
			*num_input_fmts = 1;
			input_fmts = kcalloc(*num_input_fmts,
					     sizeof(*input_fmts),
					     GFP_KERNEL);
			if (!input_fmts)
				return NULL;

			input_fmts[0] = output_fmt;

			break;
		}
	}

	return input_fmts;
}

static int meson_encoder_hdmi_atomic_check(struct drm_bridge *bridge,
					struct drm_bridge_state *bridge_state,
					struct drm_crtc_state *crtc_state,
					struct drm_connector_state *conn_state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	const struct drm_display_mode *mode = &crtc_state->mode;
	struct meson_drm *priv = encoder_hdmi->priv;
	struct drm_bridge_state *next_state;
	unsigned int bpc;
	bool yuv420;

	encoder_hdmi->output_bus_fmt = bridge_state->output_bus_cfg.format;

	dev_dbg(priv->dev, "output_bus_fmt %lx\n", encoder_hdmi->output_bus_fmt);

	/*
	 * With deep colour, dw-hdmi may send another format than it gets
	 * (10-bit RGB from 4:4:4, 4:2:2 from 4:4:4): the video clocks must
	 * also work for the TMDS rate of the format it sends.
	 */
	next_state = drm_atomic_get_new_bridge_state(crtc_state->state,
						     bridge->next_bridge);
	if (!next_state)
		return 0;

	bpc = meson_encoder_hdmi_bus_fmt_bpc(next_state->output_bus_cfg.format);
	if (bpc == 8 &&
	    meson_encoder_hdmi_bus_fmt_bpc(encoder_hdmi->output_bus_fmt) == 8)
		return 0;

	yuv420 = meson_encoder_hdmi_bus_fmt_is_420(encoder_hdmi->output_bus_fmt);
	if (meson_encoder_hdmi_check_freqs(priv, mode, drm_match_cea_mode(mode),
					   yuv420, bpc) != MODE_OK)
		return -EINVAL;

	return 0;
}

static void meson_encoder_hdmi_hpd_notify(struct drm_bridge *bridge,
					  struct drm_connector *connector,
					  enum drm_connector_status status)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	if (!encoder_hdmi->cec_notifier)
		return;

	if (status == connector_status_connected) {
		const struct drm_edid *drm_edid;
		const struct edid *edid;

		drm_edid = drm_bridge_edid_read(encoder_hdmi->bridge.next_bridge,
						encoder_hdmi->connector);
		if (!drm_edid)
			return;

		/*
		 * FIXME: The CEC physical address should be set using
		 * cec_notifier_set_phys_addr(encoder_hdmi->cec_notifier,
		 * connector->display_info.source_physical_address) from a path
		 * that has read the EDID and called
		 * drm_edid_connector_update().
		 */
		edid = drm_edid_raw(drm_edid);

		cec_notifier_set_phys_addr_from_edid(encoder_hdmi->cec_notifier, edid);

		drm_edid_free(drm_edid);
	} else
		cec_notifier_phys_addr_invalidate(encoder_hdmi->cec_notifier);
}

static const struct drm_bridge_funcs meson_encoder_hdmi_bridge_funcs = {
	.attach = meson_encoder_hdmi_attach,
	.detach = meson_encoder_hdmi_detach,
	.mode_valid = meson_encoder_hdmi_mode_valid,
	.hpd_notify = meson_encoder_hdmi_hpd_notify,
	.atomic_enable = meson_encoder_hdmi_atomic_enable,
	.atomic_disable = meson_encoder_hdmi_atomic_disable,
	.atomic_get_input_bus_fmts = meson_encoder_hdmi_get_inp_bus_fmts,
	.atomic_check = meson_encoder_hdmi_atomic_check,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

/*
 * Returns the frame length in lines at the lowest refresh rate the sink and
 * the VENC can do for @mode, or 0 if the refresh rate of @mode cannot vary.
 * Only the modes programmed from their timings can be stretched: the CEA
 * table modes place the HDMI vsync differently.
 */
static unsigned int meson_encoder_hdmi_vrr_window(struct meson_encoder_hdmi *encoder_hdmi,
						  const struct drm_display_mode *mode,
						  unsigned int *min_hz,
						  unsigned int *max_hz)
{
	unsigned int min_vfreq = READ_ONCE(encoder_hdmi->vrr_min_vfreq);
	unsigned int max_vfreq = READ_ONCE(encoder_hdmi->vrr_max_vfreq);
	unsigned int refresh = drm_mode_vrefresh(mode);
	unsigned int vtotal_max;
	u64 frame;

	if (!encoder_hdmi->connector->vrr_capable_property ||
	    !min_vfreq || max_vfreq <= min_vfreq)
		return 0;

	if (drm_match_cea_mode(mode) ||
	    mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLCLK) ||
	    !mode->htotal || !mode->vtotal)
		return 0;

	if (refresh < min_vfreq || refresh > max_vfreq)
		return 0;

	/*
	 * Rounded down, so the longest frame runs at min_vfreq or a little
	 * above, which is what the sink is told. Only when the line counter
	 * limits the frame is the lowest rate higher; then round it up.
	 */
	frame = div_u64(mode->clock * 1000ULL, mode->htotal * min_vfreq);
	if (frame > MESON_VRR_MAX_VTOTAL) {
		vtotal_max = MESON_VRR_MAX_VTOTAL;
		*min_hz = DIV_ROUND_UP_ULL(mode->clock * 1000ULL,
					   mode->htotal * vtotal_max);
	} else {
		vtotal_max = frame;
		*min_hz = min_vfreq;
	}
	if (vtotal_max <= mode->vtotal)
		return 0;

	*max_hz = refresh;

	return vtotal_max;
}

static void meson_encoder_hdmi_send_freesync(struct meson_encoder_hdmi *encoder_hdmi,
					     u8 flags, u8 min_hz, u8 max_hz)
{
	struct meson_drm *priv = encoder_hdmi->priv;
	struct hdmi_spd_infoframe frame;

	if (flags == encoder_hdmi->freesync_flags &&
	    min_hz == encoder_hdmi->freesync_min_hz &&
	    max_hz == encoder_hdmi->freesync_max_hz)
		return;

	encoder_hdmi->freesync_flags = flags;
	encoder_hdmi->freesync_min_hz = min_hz;
	encoder_hdmi->freesync_max_hz = max_hz;

	if (!priv->hdmi_tx_set_spd_infoframe)
		return;

	if (!flags) {
		priv->hdmi_tx_set_spd_infoframe(priv->hdmi_tx, NULL);
		return;
	}

	/* PB1-PB3 AMD OUI, PB6 flags, PB7 minimum and PB8 maximum rate */
	hdmi_spd_infoframe_init(&frame, "", "");
	frame.vendor[0] = 0x1a;
	frame.vendor[5] = flags;
	frame.vendor[6] = min_hz;
	frame.vendor[7] = max_hz;

	dev_dbg(priv->dev, "FreeSync InfoFrame flags %#x range %u-%u Hz\n",
		flags, min_hz, max_hz);

	priv->hdmi_tx_set_spd_infoframe(priv->hdmi_tx, &frame);
}

/**
 * meson_encoder_hdmi_update_vrr() - Follow the variable refresh state
 * @priv: the meson DRM device
 * @crtc_state: new state of the CRTC
 *
 * Called on every commit of the CRTC. Announces FreeSync to the sink when
 * the mode can vary and marks it active when userspace enabled VRR.
 *
 * Returns: the longest frame in lines while VRR is active, otherwise 0.
 */
unsigned int meson_encoder_hdmi_update_vrr(struct meson_drm *priv,
					   const struct drm_crtc_state *crtc_state)
{
	struct meson_encoder_hdmi *encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
	unsigned int min_hz = 0, max_hz = 0, vtotal_max = 0;
	u8 flags = 0;

	if (!encoder_hdmi)
		return 0;

	if (crtc_state->encoder_mask & drm_encoder_mask(&encoder_hdmi->encoder))
		vtotal_max = meson_encoder_hdmi_vrr_window(encoder_hdmi,
							   &crtc_state->adjusted_mode,
							   &min_hz, &max_hz);

	if (vtotal_max) {
		flags = MESON_FREESYNC_SUPPORTED | MESON_FREESYNC_ENABLED;
		if (crtc_state->vrr_enabled)
			flags |= MESON_FREESYNC_ACTIVE;
	}

	/* Like amdgpu: the full range while active, else the fixed rate */
	meson_encoder_hdmi_send_freesync(encoder_hdmi, flags,
					 flags & MESON_FREESYNC_ACTIVE ?
					 min_hz : max_hz, max_hz);

	return flags & MESON_FREESYNC_ACTIVE ? vtotal_max : 0;
}

int meson_encoder_hdmi_probe(struct meson_drm *priv)
{
	struct meson_encoder_hdmi *meson_encoder_hdmi;
	struct platform_device *pdev;
	struct device_node *remote;
	int ret;

	meson_encoder_hdmi = devm_drm_bridge_alloc(priv->dev,
						   struct meson_encoder_hdmi,
						   bridge,
						   &meson_encoder_hdmi_bridge_funcs);
	if (IS_ERR(meson_encoder_hdmi))
		return PTR_ERR(meson_encoder_hdmi);

	/* HDMI Transceiver Bridge */
	remote = of_graph_get_remote_node(priv->dev->of_node, 1, 0);
	if (!remote) {
		dev_err(priv->dev, "HDMI transceiver device is disabled");
		return 0;
	}

	meson_encoder_hdmi->bridge.next_bridge = of_drm_find_and_get_bridge(remote);
	if (!meson_encoder_hdmi->bridge.next_bridge) {
		ret = dev_err_probe(priv->dev, -EPROBE_DEFER,
				    "Failed to find HDMI transceiver bridge\n");
		goto err_put_node;
	}

	/* HDMI Encoder Bridge */
	meson_encoder_hdmi->bridge.of_node = priv->dev->of_node;
	meson_encoder_hdmi->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	meson_encoder_hdmi->bridge.interlace_allowed = true;

	drm_bridge_add(&meson_encoder_hdmi->bridge);

	meson_encoder_hdmi->priv = priv;

	/* Encoder */
	ret = drm_simple_encoder_init(priv->drm, &meson_encoder_hdmi->encoder,
				      DRM_MODE_ENCODER_TMDS);
	if (ret) {
		dev_err_probe(priv->dev, ret, "Failed to init HDMI encoder\n");
		goto err_put_node;
	}

	meson_encoder_hdmi->encoder.possible_crtcs = BIT(0);

	/* Attach HDMI Encoder Bridge to Encoder */
	ret = drm_bridge_attach(&meson_encoder_hdmi->encoder, &meson_encoder_hdmi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret) {
		dev_err_probe(priv->dev, ret, "Failed to attach bridge\n");
		goto err_put_node;
	}

	/* Initialize & attach Bridge Connector */
	meson_encoder_hdmi->connector = drm_bridge_connector_init(priv->drm,
							&meson_encoder_hdmi->encoder);
	if (IS_ERR(meson_encoder_hdmi->connector)) {
		ret = dev_err_probe(priv->dev,
				    PTR_ERR(meson_encoder_hdmi->connector),
				    "Unable to create HDMI bridge connector\n");
		goto err_put_node;
	}

	/* Same connector, waiting for the EDID before using fallback modes */
	INIT_DELAYED_WORK(&meson_encoder_hdmi->edid_retry_work,
			  meson_encoder_hdmi_edid_retry_work);
	INIT_DELAYED_WORK(&meson_encoder_hdmi->detect_retry_work,
			  meson_encoder_hdmi_detect_retry_work);
	meson_encoder_hdmi->connector_funcs = *meson_encoder_hdmi->connector->funcs;
	meson_encoder_hdmi->connector_detect =
		meson_encoder_hdmi->connector_funcs.detect;
	if (meson_encoder_hdmi->connector_detect)
		meson_encoder_hdmi->connector_funcs.detect =
			meson_encoder_hdmi_connector_detect;
	meson_encoder_hdmi->connector_funcs.fill_modes = meson_encoder_hdmi_fill_modes;
	meson_encoder_hdmi->connector_create_state =
		meson_encoder_hdmi->connector_funcs.atomic_create_state;
	meson_encoder_hdmi->connector_funcs.atomic_create_state =
		meson_encoder_hdmi_connector_create_state;
	meson_encoder_hdmi->connector->funcs = &meson_encoder_hdmi->connector_funcs;

	/* Same connector, with a modeset when the InfoFrame contents change */
	meson_encoder_hdmi->connector_helper_funcs =
		*meson_encoder_hdmi->connector->helper_private;
	meson_encoder_hdmi->connector_atomic_check =
		meson_encoder_hdmi->connector_helper_funcs.atomic_check;
	meson_encoder_hdmi->connector_helper_funcs.atomic_check =
		meson_encoder_hdmi_connector_atomic_check;
	drm_connector_helper_add(meson_encoder_hdmi->connector,
				 &meson_encoder_hdmi->connector_helper_funcs);

	/*
	 * We should have now in place:
	 * encoder->[hdmi encoder bridge]->[dw-hdmi bridge]->[display connector bridge]->[display connector]
	 */

	/*
	 * drm_connector_attach_max_bpc_property() requires the
	 * connector to have a state.
	 */
	drm_atomic_helper_connector_reset(meson_encoder_hdmi->connector);

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXL) ||
	    meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM) ||
	    meson_vpu_is_g12a_gen(priv)) {
		drm_connector_attach_hdr_output_metadata_property(meson_encoder_hdmi->connector);

		/* BT.2020 for HDR, sent in the AVI InfoFrame by dw-hdmi */
		if (!drm_mode_create_hdmi_colorspace_property(meson_encoder_hdmi->connector,
							      MESON_HDMI_COLORSPACES))
			drm_connector_attach_colorspace_property(meson_encoder_hdmi->connector);
	}

	/*
	 * SC2 can send 10-bit, 8-bit stays the default unless the boot logo
	 * link is 10-bit (see create_state)
	 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_SC2)) {
		drm_connector_attach_max_bpc_property(meson_encoder_hdmi->connector,
						      8, 10);
		meson_encoder_hdmi->default_bpc =
			priv->venc.boot_active && priv->venc.boot_bpc == 10 ? 10 : 8;
		meson_encoder_hdmi->connector->state->max_requested_bpc =
			meson_encoder_hdmi->default_bpc;
	} else {
		drm_connector_attach_max_bpc_property(meson_encoder_hdmi->connector,
						      8, 8);
	}

	/* Variable refresh has only been tested on SC2 */
	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_SC2))
		drm_connector_attach_vrr_capable_property(meson_encoder_hdmi->connector);

	/* Handle this here until handled by drm_bridge_connector_init() */
	meson_encoder_hdmi->connector->ycbcr_420_allowed = true;

	pdev = of_find_device_by_node(remote);
	of_node_put(remote);
	if (pdev) {
		struct cec_connector_info conn_info;
		struct cec_notifier *notifier;

		cec_fill_conn_info_from_drm(&conn_info, meson_encoder_hdmi->connector);

		notifier = cec_notifier_conn_register(&pdev->dev, NULL, &conn_info);
		if (!notifier) {
			put_device(&pdev->dev);
			return -ENOMEM;
		}

		meson_encoder_hdmi->cec_notifier = notifier;
	}

	priv->encoders[MESON_ENC_HDMI] = meson_encoder_hdmi;

	dev_dbg(priv->dev, "HDMI encoder initialized\n");

	return 0;

err_put_node:
	of_node_put(remote);
	return ret;
}

void meson_encoder_hdmi_remove(struct meson_drm *priv)
{
	struct meson_encoder_hdmi *meson_encoder_hdmi;

	if (priv->encoders[MESON_ENC_HDMI]) {
		meson_encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
		cancel_delayed_work_sync(&meson_encoder_hdmi->detect_retry_work);
		cancel_delayed_work_sync(&meson_encoder_hdmi->edid_retry_work);
		drm_bridge_remove(&meson_encoder_hdmi->bridge);
	}
}
