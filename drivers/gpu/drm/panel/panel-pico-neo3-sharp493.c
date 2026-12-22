// SPDX-License-Identifier: GPL-2.0-only
/*
 * The PICO Neo 3's display: one Sharp 4.93" LCD of 1920x3664 fed by the SM8250's two DSI links, 960
 * columns each, bonded as one output with DSC (four 480x16 slices per line, two on each link, 8 bits
 * per component and per pixel), as the stock kernel drives it in its "sharp 493 120" mode.
 *
 * The panel's command sequences come from the device tree (pico,on-command and pico,off-command),
 * copied from the stock board overlay in the downstream format: per command its data type, a "last"
 * flag, the virtual channel, an acknowledge flag, the delay after it in ms, the payload length (big
 * endian) and the payload. Every command goes to both links. The power-on sequence carries the
 * panel's DSC picture parameter set in a vendor command (0xe6); probe compares it with the
 * configuration given to the DSI host.
 */

#include <linux/array_size.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/pwm.h>
#include <linux/debugfs.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <video/mipi_display.h>
#include <linux/unaligned.h>

#include <drm/drm_crtc.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define PANEL_WIDTH	1920
#define PANEL_HEIGHT	3664
#define PPS_COMMAND	0xe6

/* The stock timings of one link at 120 Hz; the bonded mode puts two side by side. */
#define LINK_WIDTH	(PANEL_WIDTH / 2)
#define HFP		56
#define HSYNC		12
#define HBP		44
#define VFP		14
#define VSYNC		1
#define VBP		7

static const struct drm_display_mode panel_mode = {
	.clock = ((LINK_WIDTH + HFP + HSYNC + HBP) * 2) * (PANEL_HEIGHT + VFP + VSYNC + VBP) * 120 / 1000,
	.hdisplay = PANEL_WIDTH,
	.hsync_start = PANEL_WIDTH + HFP * 2,
	.hsync_end = PANEL_WIDTH + (HFP + HSYNC) * 2,
	.htotal = PANEL_WIDTH + (HFP + HSYNC + HBP) * 2,
	.vdisplay = PANEL_HEIGHT,
	.vsync_start = PANEL_HEIGHT + VFP,
	.vsync_end = PANEL_HEIGHT + VFP + VSYNC,
	.vtotal = PANEL_HEIGHT + VFP + VSYNC + VBP,
	.width_mm = 63,
	.height_mm = 120,
};

static int nc_clk;
module_param(nc_clk, int, 0444);
MODULE_PARM_DESC(nc_clk, "test: non-continuous clock lane");

static int first_light = 1;
module_param(first_light, int, 0444);
MODULE_PARM_DESC(first_light, "resend the on commands over running video at enable");

static int cmd_links = 2;
module_param(cmd_links, int, 0444);
MODULE_PARM_DESC(cmd_links, "DSI links that get the on commands (stock: the master only)");

static int nodsc;
module_param(nodsc, int, 0444);
MODULE_PARM_DESC(nodsc, "test: 1 no DSC at 60 Hz, 2 DSC at 60 Hz, 3 no DSC at 40 Hz, 4 DSC at 180 Hz");

static int bl_level = 5;
module_param(bl_level, int, 0444);
MODULE_PARM_DESC(bl_level, "backlight level 1..7 on the three level lines (stock levels)");

static int pwm_max = 1000000;
module_param(pwm_max, int, 0444);
MODULE_PARM_DESC(pwm_max, "test: cap on the backlight pwm duty, in ppm");

static int resend = 1;
module_param(resend, int, 0444);
MODULE_PARM_DESC(resend, "first light resends the on commands over the running video (0: only the backlight)");

static int nochahei;
module_param(nochahei, int, 0444);
MODULE_PARM_DESC(nochahei, "test: leave the backlight supply off");

static int wake;
module_param(wake, int, 0444);
MODULE_PARM_DESC(wake, "test: send sleep out and display on again after the on commands, read back");

static int diag;
module_param(diag, int, 0444);
MODULE_PARM_DESC(diag, "test: read the panel's status registers after the on commands");

static int twice;
module_param(twice, int, 0444);
MODULE_PARM_DESC(twice, "test: send the on commands again this many times before the video starts");

static int twice_ms = 300;
module_param(twice_ms, int, 0444);

static int allon;
module_param(allon, int, 0444);
MODULE_PARM_DESC(allon, "test: DCS all pixels on after the on commands");

static int eot;
module_param(eot, int, 0444);
MODULE_PARM_DESC(eot, "test: let the DSI host append EoT packets (the stock tree does not)");
static int noavdd;
module_param(noavdd, int, 0444);
MODULE_PARM_DESC(noavdd, "test: leave the 5.5 V analog supply off (the stock sharp panel does not list it)");

static int rate72;
module_param(rate72, int, 0644);
MODULE_PARM_DESC(rate72, "also offer 72 Hz (panel timing and backlight pulse sent as the stock 72 Hz commands)");
static int nob9;
module_param(nob9, int, 0444);
MODULE_PARM_DESC(nob9, "test: do not send the B9 strobe command");

static int noleds = 1;
module_param(noleds, int, 0444);
MODULE_PARM_DESC(noleds, "test: keep mode leaves the whole backlight chain as the bootloader set it");

static int no14x;
module_param(no14x, int, 0444);
MODULE_PARM_DESC(no14x, "test: leave backlight GPIOs 144 and 140 alone");

static int hsresend;
module_param(hsresend, int, 0444);
MODULE_PARM_DESC(hsresend, "test: send the on commands again with the clock lane forced to HS, then read back (1: all, 2: sleep out only)");

static int novid;
module_param(novid, int, 0444);
MODULE_PARM_DESC(novid, "test: never start the video engine (debugfs experiments)");

static int pcycle;
module_param(pcycle, int, 0444);
MODULE_PARM_DESC(pcycle, "test: power the panel I/O rail off for this many ms before the power-up");

static int postread;
module_param(postread, int, 0444);
MODULE_PARM_DESC(postread, "test: after first light let the clock lane go back to LP and read the power mode");

static int keepcmd;
module_param(keepcmd, int, 0444);
MODULE_PARM_DESC(keepcmd, "test: keep mode sends the on commands again this many ms after the video restarted");
static int nodiag = 1;
module_param(nodiag, int, 0444);
MODULE_PARM_DESC(nodiag, "test: keep mode sends no DCS reads at the first commit");
static int keep = 1;
module_param(keep, int, 0444);
MODULE_PARM_DESC(keep, "test: leave the panel as the bootloader left it, no reset and no commands");

static const char * const supply_names[] = { "vddio", "avdd" };

struct neo3_panel {
	struct drm_panel panel;
	struct device *dev;
	struct mipi_dsi_device *dsi[2];
	struct drm_dsc_config dsc;
	struct regulator_bulk_data supplies[ARRAY_SIZE(supply_names)];
	struct gpio_desc *reset, *vio;
	struct gpio_descs *leds;
	struct pwm_device *pwm;
	struct regulator *chahei;
	const u8 *on_cmds, *off_cmds;
	int on_len, off_len;
	u8 *on72;
	bool is72;
	struct drm_connector *conn;
};

static struct neo3_panel *to_neo3_panel(struct drm_panel *panel)
{
	return container_of(panel, struct neo3_panel, panel);
}

/* Each command with its exact data type, on both links, then its delay. */
static int neo3_send(struct neo3_panel *ctx, const u8 *seq, int len, bool lpm)
{
	int pos = 0, i;

	while (pos + 7 <= len) {
		u16 size = get_unaligned_be16(&seq[pos + 5]);
		struct mipi_dsi_msg msg = {
			.type = seq[pos],
			.flags = lpm ? MIPI_DSI_MSG_USE_LPM : 0,
			.tx_len = size,
			.tx_buf = &seq[pos + 7],
		};

		static const u8 dsc_off[] = { 0x03, 0x00 };

		if (pos + 7 + size > len)
			return -EINVAL;
		/* nodsc: the panel's DSC decoder goes off too (DCS 0x03 set_DSC) */
		if ((nodsc == 1 || nodsc == 3) && size == 2 && seq[pos + 7] == 0x03)
			msg.tx_buf = dsc_off;
		for (i = 0; i < cmd_links; i++) {
			ssize_t ret = ctx->dsi[i]->host->ops->transfer(ctx->dsi[i]->host, &msg);

			if (ret < 0) {
				dev_err(ctx->dev, "command %02x %02x on link %d: %zd\n",
					seq[pos], seq[pos + 7], i, ret);
				return ret;
			}
		}
		if (seq[pos + 4])
			msleep(seq[pos + 4]);
		pos += 7 + size;
	}
	return pos == len ? 0 : -EINVAL;
}

/* The PMIC PWM steps the light's charge pump up before the enable line (the stock soft start). */
static void neo3_pwm(struct neo3_panel *ctx, int duty_ppm)
{
	struct pwm_state state;

	if (!ctx->pwm)
		return;
	pwm_init_state(ctx->pwm, &state);
	state.period = 2000000;
	state.duty_cycle = (u64)state.period * duty_ppm / 1000000;
	state.enabled = duty_ppm;
	pwm_apply_might_sleep(ctx->pwm, &state);
}

/* The stock 72 Hz panel setup differs from the 120 Hz one in the B9 pulse widths and the C0 timing command. */
static const u8 b9_72[] = { 0xb9, 0x15, 0xd6, 0x01, 0xeb, 0, 0, 0, 0, 0x05, 0x51, 0x01, 0xeb, 0, 0, 0, 0 };
static const u8 c0_72[] = { 0xc0, 0x46, 0x86, 0x1a, 0x00, 0x0e, 0x50, 0x00, 0x08 };

static bool neo3_mode_is72(struct neo3_panel *ctx)
{
	struct drm_connector *conn = ctx->conn;

	if (!rate72 || !conn || !conn->state || !conn->state->crtc || !conn->state->crtc->state)
		return false;
	return drm_mode_vrefresh(&conn->state->crtc->state->adjusted_mode) < 110;
}

/* The stock backlight pulse command (B9) for 120 Hz: the panel's own strobe widths, full level. */
static void neo3_b9(struct neo3_panel *ctx)
{
	static const u8 payload120[] = { 0xb9, 0x0c, 0xf4, 0x01, 0x26, 0, 0, 0, 0, 0x05, 0xb4, 0x01, 0x26, 0, 0, 0, 0 };
	const u8 *payload = ctx->is72 ? b9_72 : payload120;
	struct mipi_dsi_msg msg = {
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.flags = MIPI_DSI_MSG_USE_LPM,
		.tx_len = sizeof(payload120),
		.tx_buf = payload,
	};
	int i;

	if (nob9)
		return;
	for (i = 0; i < cmd_links; i++)
		ctx->dsi[i]->host->ops->transfer(ctx->dsi[i]->host, &msg);
}

/* The stock order: the brightness and enable lines, the PWM ramp, then the main enable (29). */
static void neo3_leds(struct neo3_panel *ctx, int value)
{
	static const int ramp[][2] = { { 350000, 100 }, { 395000, 130 }, { 410000, 170 },
				       { 420000, 50 }, { 425000, 50 }, { 1000000, 0 } };
	int i, n = ctx->leds->ndescs;

	if (!value) {
		if (regulator_is_enabled(ctx->chahei) > 0)
			regulator_disable(ctx->chahei);
		gpiod_direction_output(ctx->leds->desc[5], 0);
		neo3_pwm(ctx, 0);
	}
	for (i = 0; i < n; i++) {
		static const u8 mask[] = { 0, 0, 1, 2, 4, 5, 6, 7 };
		int v = value;

		/* 119, 120 and 121 carry the stock level */
		if (value && i >= 2 && i <= 4)
			v = mask[clamp(bl_level, 1, 7)] >> (i - 2) & 1;
		if (no14x && i < 2)
			continue;
		if (i != 5)
			gpiod_direction_output(ctx->leds->desc[i], v);
	}
	if (!value)
		return;
	for (i = 0; i < ARRAY_SIZE(ramp); i++) {
		neo3_pwm(ctx, min(ramp[i][0], pwm_max));
		if (ramp[i][1])
			msleep(ramp[i][1]);
	}
	gpiod_direction_output(ctx->leds->desc[5], 1);
	if (!nochahei && regulator_enable(ctx->chahei))
		dev_warn(ctx->dev, "backlight supply\n");
	neo3_b9(ctx);
}

void msm_dsi_host_force_clk_hs(struct mipi_dsi_host *host);
int msm_dsi_host_video_go(struct mipi_dsi_host *host);
void msm_dsi_host_unforce_clk_hs(struct mipi_dsi_host *host);
int msm_dsi_host_disable(struct mipi_dsi_host *host);

static void neo3_supplies_off(struct neo3_panel *ctx)
{
	int i;

	for (i = ARRAY_SIZE(ctx->supplies) - 1; i >= 0; i--)
		if (!(noavdd && i == 1))
			regulator_disable(ctx->supplies[i].consumer);
}

static int neo3_prepare(struct drm_panel *panel)
{
	struct neo3_panel *ctx = to_neo3_panel(panel);
	int ret, i;

	if (pcycle) {
		gpiod_direction_output(ctx->reset, 1);
		regulator_enable(ctx->supplies[0].consumer);
		regulator_disable(ctx->supplies[0].consumer);
		msleep(pcycle);
	}

	/* One after the other in the stock order: the I/O rail, then the 5.5 V analog one. */
	for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++) {
		/* noavdd=2: no supply votes at all, the bootloader's rails stay as they are */
		if (noavdd == 2 || (noavdd && i == 1))
			continue;
		ret = regulator_enable(ctx->supplies[i].consumer);
		if (ret) {
			while (--i >= 0)
				if (!(noavdd && i == 1))
					regulator_disable(ctx->supplies[i].consumer);
			return ret;
		}
		/* the stock supply table: 20 ms after vddio */
		if (!i)
			msleep(20);
	}

	if (keep) {
		static const u8 kregs[] = { 0x05, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x03 };
		u8 val[ARRAY_SIZE(kregs)] = { };
		int j;

		/* the panel as the bootloader left it: what does it report? */
		for (j = 0; !nodiag && j < ARRAY_SIZE(kregs); j++)
			mipi_dsi_dcs_read(ctx->dsi[0], kregs[j], &val[j], 1);
		if (!nodiag)
			dev_info(ctx->dev, "keep diag link 0: %*ph\n", (int)ARRAY_SIZE(val), val);
		if (!nodiag) {
			u8 b9[17] = { };
			int n = mipi_dsi_dcs_read(ctx->dsi[0], 0xb9, b9, sizeof(b9));

			dev_info(ctx->dev, "keep b9 (%d): %*ph\n", n, (int)sizeof(b9), b9);
		}
		for (i = 0; !novid && i < 2; i++)
			msm_dsi_host_video_go(ctx->dsi[i]->host);
		return 0;
	}

	/* The stock reset sequence: released 20 ms, held 20 ms, released 20 ms. */
	gpiod_direction_output(ctx->reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(20);

	ctx->is72 = neo3_mode_is72(ctx);
	ret = neo3_send(ctx, ctx->is72 && ctx->on72 ? ctx->on72 : ctx->on_cmds, ctx->on_len, true);
	for (i = 0; !ret && i < 2; i++) {
		u8 mode = 0;
		int err = mipi_dsi_dcs_get_power_mode(ctx->dsi[i], &mode);

		dev_info(ctx->dev, "link %d power mode %#04x (%d)\n", i, mode, err);
	}
	for (i = 0; !ret && diag && i < 2; i++) {
		static const u8 regs[] = { 0x05, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x03, 0xda, 0xdb, 0xdc };
		u8 val[ARRAY_SIZE(regs)] = { };
		int j;

		for (j = 0; j < ARRAY_SIZE(regs); j++)
			mipi_dsi_dcs_read(ctx->dsi[i], regs[j], &val[j], 1);
		dev_info(ctx->dev, "diag link %d: %*ph\n", i, (int)ARRAY_SIZE(val), val);
	}
	if (!ret && hsresend) {
		static const u8 slp[] = { 0x05, 0x01, 0x00, 0x00, 0x78, 0x00, 0x01, 0x11 };
		u8 mode = 0;
		int err;

		for (i = 0; i < 2; i++)
			msm_dsi_host_force_clk_hs(ctx->dsi[i]->host);
		msleep(50);
		ret = hsresend == 1 ? neo3_send(ctx, ctx->on_cmds, ctx->on_len, true) :
				      neo3_send(ctx, slp, sizeof(slp), true);
		msleep(120);
		for (i = 0; i < 2; i++)
			msm_dsi_host_unforce_clk_hs(ctx->dsi[i]->host);
		msleep(150);
		err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
		dev_info(ctx->dev, "hs resend %d: send %d power mode %#04x (%d)\n", hsresend, ret, mode, err);
	}
	if (!ret && allon) {
		static const u8 white[] = { 0x05, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x23 };

		/* DCS all pixels on: white whatever the video, if the panel is awake */
		ret = neo3_send(ctx, white, sizeof(white), true);
		dev_info(ctx->dev, "all pixels on: %d\n", ret);
	}
	for (i = 0; !ret && i < twice; i++) {
		u8 mode = 0;
		int err;

		msleep(twice_ms);
		ret = neo3_send(ctx, ctx->on_cmds, ctx->on_len, true);
		err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
		dev_info(ctx->dev, "twice %d: send %d power mode %#04x (%d)\n", i, ret, mode, err);
	}
	for (i = 0; !ret && wake && i < wake; i++) {
		u8 mode = 0;
		int err;

		mipi_dsi_dcs_exit_sleep_mode(ctx->dsi[0]);
		msleep(120);
		mipi_dsi_dcs_set_display_on(ctx->dsi[0]);
		msleep(20);
		err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
		dev_info(ctx->dev, "wake %d: power mode %#04x (%d)\n", i, mode, err);
	}
	if (ret) {
		gpiod_set_value_cansleep(ctx->reset, 1);
		neo3_supplies_off(ctx);
		return ret;
	}
	/* with msm.defer_vid the video engine starts now, after the on commands as in the stock kernel */
	for (i = 0; !novid && i < 2; i++)
		msm_dsi_host_video_go(ctx->dsi[i]->host);
	return 0;
}

static int neo3_enable(struct drm_panel *panel)
{
	struct neo3_panel *ctx = to_neo3_panel(panel);
	int i;

	for (i = 0; i < 2; i++)
		msm_dsi_host_force_clk_hs(ctx->dsi[i]->host);

	if (keep) {
		/* keepcmd: the video stream just restarted under the panel, send the on commands again */
		if (keepcmd) {
			u8 mode = 0;
			int ret, err;

			msleep(keepcmd);
			ret = neo3_send(ctx, ctx->on_cmds, ctx->on_len, true);
			err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
			dev_info(ctx->dev, "keep resend: send %d power mode %#04x (%d)\n", ret, mode, err);
		}
		if (!noleds)
			neo3_leds(ctx, 1);
		return 0;
	}
	if (!first_light)
		return 0;

	if (!resend) {
		neo3_leds(ctx, 1);
		return 0;
	}

	/* First light, as on the PICO 4: the on commands go out again over the running video, light off. */
	neo3_leds(ctx, 0);
	msleep(300);
	for (i = 0; i < 2; i++) {
		u8 mode = 0;
		int ret = neo3_send(ctx, ctx->on_cmds, ctx->on_len, true);
		int err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);

		dev_info(ctx->dev, "first light try %d: send %d power mode %#04x (%d)\n", i, ret, mode, err);
		if (mode & 0x10)
			break;
	}
	if (postread) {
		u8 mode = 0;
		int err;

		for (i = 0; i < 2; i++)
			msm_dsi_host_unforce_clk_hs(ctx->dsi[i]->host);
		msleep(150);
		err = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
		dev_info(ctx->dev, "after first light, clock lane back to LP: power mode %#04x (%d)\n", mode, err);
	}
	neo3_leds(ctx, 1);
	return 0;
}

static int neo3_disable(struct drm_panel *panel)
{
	neo3_leds(to_neo3_panel(panel), 0);
	return 0;
}

static int neo3_unprepare(struct drm_panel *panel)
{
	struct neo3_panel *ctx = to_neo3_panel(panel);

	/* The stock power-off commands go in high-speed mode. */
	neo3_send(ctx, ctx->off_cmds, ctx->off_len, false);
	gpiod_set_value_cansleep(ctx->reset, 1);
	neo3_supplies_off(ctx);
	return 0;
}

/* the lenses show the framebuffer turned a quarter turn clockwise: its left edge is up */
static enum drm_panel_orientation neo3_get_orientation(struct drm_panel *panel)
{
	return DRM_MODE_PANEL_ORIENTATION_LEFT_UP;
}

static int neo3_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct neo3_panel *ctx = to_neo3_panel(panel);
	/* slower rates stretch the front porch only, as the stock timings do */
	static const int rates[] = { 120, 72 };
	int n = rate72 ? ARRAY_SIZE(rates) : 1;
	int i;

	ctx->conn = connector;

	for (i = 0; i < n; i++) {
		struct drm_display_mode *mode = drm_mode_duplicate(connector->dev, &panel_mode);
		int vtotal;

		if (!mode)
			return i ? i : -ENOMEM;
		if (nodsc == 3)
			mode->clock /= 3;
		else if (nodsc == 4)
			mode->clock = mode->clock * 3 / 2;
		else if (nodsc)
			mode->clock /= 2;
		vtotal = DIV_ROUND_CLOSEST(mode->clock * 1000, mode->htotal * rates[i]);
		mode->vtotal = vtotal;
		mode->vsync_end = vtotal - VBP;
		mode->vsync_start = mode->vsync_end - VSYNC;
		mode->type = DRM_MODE_TYPE_DRIVER | (i == 0 ? DRM_MODE_TYPE_PREFERRED : 0);
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	/* an HMD panel: SteamVR's compositor only takes direct-mode displays flagged non-desktop */
	connector->display_info.non_desktop = true;
	drm_object_property_set_value(&connector->base,
				      connector->dev->mode_config.non_desktop_property,
				      connector->display_info.non_desktop);
	connector->display_info.width_mm = panel_mode.width_mm;
	connector->display_info.height_mm = panel_mode.height_mm;
	return n;
}

static const struct drm_panel_funcs neo3_panel_funcs = {
	.prepare = neo3_prepare,
	.enable = neo3_enable,
	.disable = neo3_disable,
	.unprepare = neo3_unprepare,
	.get_modes = neo3_get_modes,
	.get_orientation = neo3_get_orientation,
};

static int neo3_dsc_init(struct neo3_panel *ctx)
{
	struct drm_dsc_config *dsc = &ctx->dsc;
	int ret;

	*dsc = (struct drm_dsc_config) {
		.dsc_version_major = 1,
		.dsc_version_minor = 1,
		.slice_height = 16,
		.slice_width = 480,
		/* per link: the host sizes a line from this, each of the two links carries half the 1920 */
		.slice_count = 2,
		.bits_per_component = 8,
		.bits_per_pixel = 8 << 4,
		.block_pred_enable = true,
		.convert_rgb = true,
		.pic_width = PANEL_WIDTH,
		.pic_height = PANEL_HEIGHT,
	};
	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;
	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);
	dsc->line_buf_depth = dsc->bits_per_component + 1;
	return drm_dsc_compute_rc_parameters(dsc);
}

/* The panel decodes with the parameter set of the stock sequence; the host must encode alike. */
static void neo3_dsc_check(struct neo3_panel *ctx)
{
	struct drm_dsc_picture_parameter_set pps;
	int pos = 0;

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	while (pos + 7 <= ctx->on_len) {
		u16 size = get_unaligned_be16(&ctx->on_cmds[pos + 5]);
		const u8 *payload = &ctx->on_cmds[pos + 7];

		if (size > 1 && payload[0] == PPS_COMMAND) {
			/* the stock command stops before the parameter set's zero padding */
			int n = min_t(int, size - 1, sizeof(pps));

			if (memcmp(&payload[1], &pps, n)) {
				dev_warn(ctx->dev, "the DSC configuration differs from the panel's parameter set\n");
				print_hex_dump(KERN_WARNING, "stock pps: ", DUMP_PREFIX_OFFSET, 16, 1,
					       &payload[1], n, false);
				print_hex_dump(KERN_WARNING, "host pps:  ", DUMP_PREFIX_OFFSET, 16, 1,
					       &pps, n, false);
			} else {
				dev_info(ctx->dev, "DSC configuration matches the panel's parameter set\n");
			}
			return;
		}
		pos += 7 + size;
	}
	dev_warn(ctx->dev, "no DSC parameter set in the power-on sequence\n");
}

/*
 * debugfs neo3_dcs: "w L b0 b1 ..." sends a DCS command in LP (W: HS) on link L (hex bytes), "r L reg" reads a
 * register back (cat the file), "o" resends the stock on commands.
 */
static struct neo3_panel *dbg_ctx;
static char dbg_out[600];

static ssize_t neo3_dbg_write(struct file *f, const char __user *ubuf, size_t n, loff_t *pos)
{
	struct neo3_panel *ctx = dbg_ctx;
	char buf[160], *p = buf, *tok;
	u8 data[64];
	int cnt = 0, link = 0;

	if (n >= sizeof(buf))
		return -E2BIG;
	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = 0;
	tok = strsep(&p, " \n");
	if (!tok || !*tok)
		return -EINVAL;
	if (*tok == 'U' || *tok == 'F') {
		int k;

		for (k = 0; k < 2; k++) {
			if (*tok == 'U')
				msm_dsi_host_unforce_clk_hs(ctx->dsi[k]->host);
			else
				msm_dsi_host_force_clk_hs(ctx->dsi[k]->host);
		}
		snprintf(dbg_out, sizeof(dbg_out), "clock %s\n", *tok == 'U' ? "LP" : "HS");
		return n;
	}
	if (*tok == 'E') {
		int l = 0;

		if (p && *p)
			kstrtoint(strsep(&p, " \n"), 10, &l);
		l = clamp(l, 0, 1);
		msm_dsi_host_disable(ctx->dsi[l]->host);
		msm_dsi_host_video_go(ctx->dsi[l]->host);
		snprintf(dbg_out, sizeof(dbg_out), "video engine %d restarted\n", l);
		return n;
	}
	if (*tok == 'X') {
		msm_dsi_host_disable(ctx->dsi[0]->host);
		msm_dsi_host_disable(ctx->dsi[1]->host);
		snprintf(dbg_out, sizeof(dbg_out), "video engines off\n");
		return n;
	}
	if (*tok == 'B') {
		int on = 0;

		if (p && *p)
			kstrtoint(strsep(&p, " \n"), 10, &on);
		neo3_leds(ctx, on);
		snprintf(dbg_out, sizeof(dbg_out), "B %d\n", on);
		return n;
	}
	if (*tok == 'V' || *tok == 'S') {
		int on = 0, k;

		if (p && *p)
			kstrtoint(strsep(&p, " \n"), 10, &on);
		if (*tok == 'V' && ctx->vio) {
			gpiod_direction_output(ctx->vio, on);
		} else if (*tok == 'S') {
			for (k = 0; k < ARRAY_SIZE(ctx->supplies); k++) {
				int i = on ? k : ARRAY_SIZE(ctx->supplies) - 1 - k;

				if (noavdd && i == 1)
					continue;
				if (on) {
					regulator_enable(ctx->supplies[i].consumer);
					if (!i)
						msleep(20);
				} else {
					regulator_disable(ctx->supplies[i].consumer);
				}
			}
		}
		snprintf(dbg_out, sizeof(dbg_out), "%c %d\n", *tok, on);
		return n;
	}
	if (*tok == 'R') {
		int ms = 20;

		if (p && *p)
			kstrtoint(strsep(&p, " \n"), 10, &ms);
		gpiod_direction_output(ctx->reset, 0);
		msleep(20);
		gpiod_set_value_cansleep(ctx->reset, 1);
		msleep(20);
		gpiod_set_value_cansleep(ctx->reset, 0);
		msleep(ms);
		snprintf(dbg_out, sizeof(dbg_out), "reset, waited %d ms\n", ms);
		return n;
	}
	if (*tok == 'o') {
		int ret = neo3_send(ctx, ctx->on_cmds, ctx->on_len, true);

		snprintf(dbg_out, sizeof(dbg_out), "on: %d\n", ret);
		return ret ? ret : n;
	}
	if (!p || kstrtoint(strsep(&p, " \n"), 10, &link) || link < 0 || link > 1)
		return -EINVAL;
	while (p && (tok = strsep(&p, " \n"))) {
		if (!*tok)
			continue;
		if (cnt >= sizeof(data) || kstrtou8(tok, 16, &data[cnt++]))
			return -EINVAL;
	}
	if (!cnt)
		return -EINVAL;
	if (buf[0] == 'q' && cnt >= 2) {
		u8 big[128] = { };
		ssize_t r = mipi_dsi_dcs_read(ctx->dsi[link], data[0], big, min_t(int, data[1], 64));
		int len = snprintf(dbg_out, sizeof(dbg_out), "link %d reg %02x (%zd): ", link, data[0], r);

		len += snprintf(dbg_out + len, sizeof(dbg_out) - len, "%*phN\n", (int)min_t(int, data[1], 64), big);
	} else if (buf[0] == 'r') {
		u8 val = 0xee;
		ssize_t r = mipi_dsi_dcs_read(ctx->dsi[link], data[0], &val, 1);

		snprintf(dbg_out, sizeof(dbg_out), "link %d reg %02x = %02x (%zd)\n", link, data[0], val, r);
	} else {
		struct mipi_dsi_msg msg = {
			.type = cnt == 1 ? MIPI_DSI_DCS_SHORT_WRITE : cnt == 2 ? MIPI_DSI_DCS_SHORT_WRITE_PARAM :
				MIPI_DSI_DCS_LONG_WRITE,
			.flags = buf[0] == 'w' ? MIPI_DSI_MSG_USE_LPM : 0,
			.tx_len = cnt,
			.tx_buf = data,
		};
		ssize_t r = ctx->dsi[link]->host->ops->transfer(ctx->dsi[link]->host, &msg);

		snprintf(dbg_out, sizeof(dbg_out), "link %d wrote %d: %zd\n", link, cnt, r);
	}
	return n;
}

static ssize_t neo3_dbg_read(struct file *f, char __user *ubuf, size_t n, loff_t *pos)
{
	return simple_read_from_buffer(ubuf, n, pos, dbg_out, strlen(dbg_out));
}

static const struct file_operations neo3_dbg_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = neo3_dbg_write,
	.read = neo3_dbg_read,
};

static int neo3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct mipi_dsi_device_info info = { .type = "neo3-sharp493", .channel = 0 };
	struct mipi_dsi_host *host1;
	struct device_node *dsi1;
	struct neo3_panel *ctx;
	int ret, i;

	ctx = devm_drm_panel_alloc(dev, struct neo3_panel, panel, &neo3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dev = dev;
	/* The DSI links reach LP-11 before the panel is reset (the stock lp11-init). */
	ctx->panel.prepare_prev_first = true;

	ctx->on_cmds = of_get_property(dev->of_node, "pico,on-command", &ctx->on_len);
	ctx->off_cmds = of_get_property(dev->of_node, "pico,off-command", &ctx->off_len);
	if (!ctx->on_cmds || !ctx->off_cmds)
		return dev_err_probe(dev, -EINVAL, "missing the panel's command sequences\n");

	ctx->on72 = devm_kmemdup(dev, ctx->on_cmds, ctx->on_len, GFP_KERNEL);
	if (ctx->on72) {
		int pos = 0;

		while (pos + 7 <= ctx->on_len) {
			u16 size = get_unaligned_be16(&ctx->on72[pos + 5]);
			u8 *pl = &ctx->on72[pos + 7];

			if (pos + 7 + size > ctx->on_len)
				break;
			if (size == sizeof(b9_72) && pl[0] == 0xb9)
				memcpy(pl, b9_72, size);
			else if (size == sizeof(c0_72) && pl[0] == 0xc0)
				memcpy(pl, c0_72, size);
			pos += 7 + size;
		}
	}

	for (i = 0; i < ARRAY_SIZE(supply_names); i++)
		ctx->supplies[i].supply = supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	/* As the bootloader left them: its splash runs until the first modeset. */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "reset gpio\n");
	ctx->vio = devm_gpiod_get_optional(dev, "vio", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vio))
		return dev_err_probe(dev, PTR_ERR(ctx->vio), "vio gpio\n");
	ctx->chahei = devm_regulator_get(dev, "chahei");
	if (IS_ERR(ctx->chahei))
		return dev_err_probe(dev, PTR_ERR(ctx->chahei), "chahei supply\n");
	ctx->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(ctx->pwm)) {
		if (PTR_ERR(ctx->pwm) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "no backlight pwm: %pe\n", ctx->pwm);
		ctx->pwm = NULL;
	}
	ctx->leds = devm_gpiod_get_array(dev, "backlight", GPIOD_ASIS);
	if (IS_ERR(ctx->leds))
		return dev_err_probe(dev, PTR_ERR(ctx->leds), "backlight gpios\n");

	dsi1 = of_graph_get_remote_node(dev->of_node, 1, -1);
	if (!dsi1)
		return dev_err_probe(dev, -ENODEV, "no second DSI link\n");
	host1 = of_find_mipi_dsi_host_by_node(dsi1);
	of_node_put(dsi1);
	if (!host1)
		return dev_err_probe(dev, -EPROBE_DEFER, "second DSI host\n");
	ctx->dsi[0] = dsi;
	ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, host1, &info);
	if (IS_ERR(ctx->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(ctx->dsi[1]), "second DSI device\n");

	ret = neo3_dsc_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "DSC configuration\n");
	neo3_dsc_check(ctx);

	mipi_dsi_set_drvdata(dsi, ctx);
	drm_panel_add(&ctx->panel);
	dbg_ctx = ctx;
	debugfs_create_file("neo3_dcs", 0600, NULL, NULL, &neo3_dbg_fops);

	for (i = 0; i < 2; i++) {
		struct mipi_dsi_device *link = ctx->dsi[i];

		link->lanes = 4;
		link->format = MIPI_DSI_FMT_RGB888;
		/* Non-burst with sync events, as the stock tree sets. */
		link->mode_flags = MIPI_DSI_MODE_VIDEO | (nc_clk ? MIPI_DSI_CLOCK_NON_CONTINUOUS : 0) |
				   (eot ? 0 : MIPI_DSI_MODE_NO_EOT_PACKET);
		link->dsc = (nodsc == 1 || nodsc == 3) ? NULL : &ctx->dsc;
		link->dsc_slice_per_pkt = 2;
		ret = devm_mipi_dsi_attach(dev, link);
		if (ret) {
			drm_panel_remove(&ctx->panel);
			return dev_err_probe(dev, ret, "attaching DSI link %d\n", i);
		}
	}
	return 0;
}

static void neo3_remove(struct mipi_dsi_device *dsi)
{
	struct neo3_panel *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id neo3_of_match[] = {
	{ .compatible = "pico,falconcv3-sharp493" },
	{ }
};
MODULE_DEVICE_TABLE(of, neo3_of_match);

static struct mipi_dsi_driver neo3_panel_driver = {
	.driver = {
		.name = "panel-pico-neo3-sharp493",
		.of_match_table = neo3_of_match,
	},
	.probe = neo3_probe,
	.remove = neo3_remove,
};
module_mipi_dsi_driver(neo3_panel_driver);

MODULE_DESCRIPTION("PICO Neo 3 display: one Sharp 493 panel on bonded DSI");
MODULE_LICENSE("GPL");
