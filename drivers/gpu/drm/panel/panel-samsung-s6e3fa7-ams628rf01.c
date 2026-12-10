// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS628RF01 (S6E3FA7 DDI) 6.28" FHD+ command-mode AMOLED panel,
 * as used in the Samsung Galaxy A9 (2018) (a9y18qlte).
 *
 * Init sequence, timings and power sequence taken from the stock Samsung
 * kernel (dsi_panel_S6E3FA7_AMS628RF01_fhd_octa_cmd.dtsi and the board's
 * dsi_panel_pwr_supply_samsung node).
 *
 * Brightness follows the stock driver: 256-step AOR (B1h) and IRC (B8h)
 * tables, ELVSS (B5h) per candela step and a gamma (CAh) per candela step
 * computed from the panel's MTP offsets (Samsung smart dimming, rev C data).
 */

#include <linux/backlight.h>
#include <linux/math64.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static const struct regulator_bulk_data ams628rf01_supplies[] = {
	{ .supply = "vddr" },	/* 1.8 V */
	{ .supply = "vci" },	/* 3.0 V */
};

#define AMS628RF01_GAMMA_LEN	33

struct ams628rf01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	u8 level;
	bool doze;
	bool otp_read;
	u8 elvss_otp;
	u8 irc_otp[2];
	u8 (*gamma)[AMS628RF01_GAMMA_LEN];
};

#include "panel-samsung-s6e3fa7-ams628rf01-tables.h"

static inline struct ams628rf01 *to_ams628rf01(struct drm_panel *panel)
{
	return container_of(panel, struct ams628rf01, panel);
}

static void ams628rf01_reset(struct ams628rf01 *ctx)
{
	/* stock qcom,mdss-dsi-reset-sequence = <1 5>, <0 5>, <1 10> */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

#define ams628rf01_test_key_on(ctx)  mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define ams628rf01_test_key_off(ctx) mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)

/* Smart dimming, after ss_dsi_smart_dimming_S6E3FA7_AMS628RF01.c */
enum { VT, V1, V7, V11, V23, V35, V51, V87, V151, V203, V255, V_MAX };

#define VREG		27262976	/* 6.5 V << 22 */
#define MAX_GAMMA_STEP	(ARRAY_SIZE(ams628rf01_levels) - 1)

static const u8 ams628rf01_tp[V_MAX] = { 0, 1, 7, 11, 23, 35, 51, 87, 151, 203, 255 };

static const u8 ams628rf01_vt_coeff[16] = {
	0, 12, 24, 36, 48, 60, 72, 84, 96, 108, 138, 148, 158, 168, 178, 186,
};

/* numerator, denominator */
static const u16 ams628rf01_frac[V_MAX][2] = {
	{ 0, 860 }, { 0, 256 }, { 64, 320 }, { 64, 320 }, { 64, 320 }, { 64, 320 },
	{ 64, 320 }, { 64, 320 }, { 64, 320 }, { 64, 320 }, { 129, 860 },
};

struct ams628rf01_sd {
	int mtp[V_MAX][3];
	int out[V_MAX][3];
	int gray[256][3];
};

static int ams628rf01_sm(u8 v)
{
	return v & 0x80 ? -(v & 0x7f) : v;
}

static void ams628rf01_parse_mtp(struct ams628rf01_sd *sd, const u8 *m)
{
	int i, j, k = 5;

	for (j = 0; j < 3; j++)
		sd->mtp[V255][j] = m[0] & BIT(2 - j) ? -m[2 + j] : m[2 + j];
	for (i = V203; i > VT; i--)
		for (j = 0; j < 3; j++)
			sd->mtp[i][j] = ams628rf01_sm(m[k++]);
	sd->mtp[VT][0] = m[0] >> 4;
	sd->mtp[VT][1] = m[1] >> 4;
	sd->mtp[VT][2] = m[1] & 0xf;
}

/* top - (top - next) * num / den */
static int ams628rf01_tp_volt(int top, int next, int num, int den)
{
	u64 r = div_u64((u64)num << 22, den);

	return top - (int)(((u64)(top - next) * r) >> 22);
}

/* (top - v) * den / (top - next) - num */
static int ams628rf01_tp_code(int top, int v, int next, const u16 *f)
{
	return div64_s64((s64)(top - v) * f[1], top - next) - f[0];
}

static void ams628rf01_gray_scale(struct ams628rf01_sd *sd)
{
	int i, j, k;

	for (j = 0; j < 3; j++) {
		sd->out[VT][j] = ams628rf01_tp_volt(VREG, 0, ams628rf01_vt_coeff[sd->mtp[VT][j] & 0xf],
						    ams628rf01_frac[VT][1]);
		sd->out[V255][j] = ams628rf01_tp_volt(VREG, 0, ams628rf01_frac[V255][0] +
						      sd->mtp[V255][j] + 0x100, ams628rf01_frac[V255][1]);
		for (i = V203; i >= V1; i--)
			sd->out[i][j] = ams628rf01_tp_volt(i >= V11 ? sd->out[VT][j] : VREG,
							   sd->out[i + 1][j],
							   ams628rf01_frac[i][0] + sd->mtp[i][j] + 0x80,
							   ams628rf01_frac[i][1]);

		sd->gray[0][j] = VREG;
		for (i = V1; i < V_MAX; i++) {
			int lo = ams628rf01_tp[i - 1], hi = ams628rf01_tp[i];
			int up = i == V1 ? VREG : sd->out[i - 1][j];

			sd->gray[hi][j] = sd->out[i][j];
			for (k = lo + 1; k < hi; k++)
				sd->gray[k][j] = sd->out[i][j] +
					(int)(div_u64((u64)(up - sd->out[i][j]) * (hi - k) << 22, hi - lo) >> 22);
		}
	}
}

static int ams628rf01_search(s64 l)
{
	int i;

	for (i = 0; i < 255; i++) {
		s64 d1 = l - ams628rf01_curve_2p2[i];
		s64 d2 = l - ams628rf01_curve_2p2[i + 1];

		if (d2 < 0)
			return d1 + d2 <= 0 ? i : i + 1;
		if (!d1)
			return i;
		if (!d2)
			return i + 1;
	}

	return 255;
}

static void ams628rf01_step_gamma(const struct ams628rf01_sd *sd, int step, u8 *res)
{
	const struct ams628rf01_level *l = &ams628rf01_levels[step];
	int mg[V_MAX], s[35] = { 0 };
	int i, j, k = 0;

	mg[VT] = 0;
	mg[V1] = 1;
	for (i = V7; i < V_MAX; i++)
		mg[i] = clamp(ams628rf01_search((s64)ams628rf01_coeff_2p15[ams628rf01_tp[i]] * l->base) +
			      l->grad[V255 - i], 0, 255);

	for (j = 0; j < 3; j++) {
		int v = div_u64((u64)(VREG - sd->gray[mg[V255]][j]) * ams628rf01_frac[V255][1], VREG) -
			ams628rf01_frac[V255][0];

		/* as stock: colour shift and MTP offset each truncate to 16 bits */
		v = (v >> 8 & 0xff) << 8 | (v & 0xff);
		v += l->rgb[j];
		v = ((v / 256) & 0xff) << 8 | (v & 0xff);
		v -= sd->mtp[V255][j];
		s[k++] = (v / 256) & 0xff;
		s[k++] = v & 0xff;
	}
	for (i = V203; i >= V1; i--)
		for (j = 0; j < 3; j++, k++) {
			int v = ams628rf01_tp_code(i >= V11 ? sd->out[VT][j] : VREG,
						   sd->gray[mg[i]][j], sd->gray[mg[i + 1]][j],
						   ams628rf01_frac[i]);

			if (i > V1)
				v += l->rgb[k - 3];
			s[k] = clamp(v - sd->mtp[i][j], 0, 255);
		}

	/* FA7 layout: VT and the V255 MSBs packed into the first two bytes */
	res[0] = (s[0] & 0xf) << 2 | (s[2] & 0xf) << 1 | (s[4] & 0xf);
	res[1] = 0;
	res[2] = s[1];
	res[3] = s[3];
	res[4] = 0;
	res[5] = s[5];
	for (k = 6; k < AMS628RF01_GAMMA_LEN; k++)
		res[k] = s[k];
}

static int ams628rf01_build_gamma(struct ams628rf01 *ctx, const u8 *mtp)
{
	struct device *dev = &ctx->dsi->dev;
	struct ams628rf01_sd *sd;
	int i;

	if (!ctx->gamma) {
		ctx->gamma = devm_kcalloc(dev, ARRAY_SIZE(ams628rf01_levels),
					  AMS628RF01_GAMMA_LEN, GFP_KERNEL);
		if (!ctx->gamma)
			return -ENOMEM;
	}

	sd = kzalloc(sizeof(*sd), GFP_KERNEL);
	if (!sd)
		return -ENOMEM;

	ams628rf01_parse_mtp(sd, mtp);
	ams628rf01_gray_scale(sd);
	for (i = 0; i < MAX_GAMMA_STEP; i++)
		ams628rf01_step_gamma(sd, i, ctx->gamma[i]);
	kfree(sd);

	/* the top step is the panel's calibrated maximum gamma */
	memset(ctx->gamma[MAX_GAMMA_STEP], 0x80, AMS628RF01_GAMMA_LEN);
	memset(ctx->gamma[MAX_GAMMA_STEP], 0, 6);
	ctx->gamma[MAX_GAMMA_STEP][0] = 0x07;

	dev_dbg(dev, "gamma 2cd: %*ph\n", AMS628RF01_GAMMA_LEN, ctx->gamma[0]);

	return 0;
}

/* Read len bytes of reg from offset off; the DDI returns at most 10 per read. */
static int ams628rf01_read(struct ams628rf01 *ctx, u8 reg, u8 off, u8 *buf, int len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int pos, n, ret;

	for (pos = 0; pos < len; pos += n) {
		n = min(len - pos, 10);
		ret = mipi_dsi_dcs_write(dsi, 0xb0, (u8[]){ off + pos }, 1);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_set_maximum_return_packet_size(dsi, n);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_read(dsi, reg, buf + pos, n);
		if (ret < 0)
			return ret;
		if (ret != n)
			return -EIO;
	}

	return 0;
}

static void ams628rf01_read_otp(struct ams628rf01 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 mtp[32];
	int ret;

	ams628rf01_test_key_on(&dsi_ctx);
	ret = dsi_ctx.accum_err;
	if (!ret)
		ret = ams628rf01_read(ctx, 0xc8, 0, mtp, sizeof(mtp));
	if (!ret)
		ret = ams628rf01_read(ctx, 0xb5, 22, &ctx->elvss_otp, 1);
	if (!ret)
		ret = ams628rf01_read(ctx, 0xb8, 0, ctx->irc_otp, 2);
	ams628rf01_test_key_off(&dsi_ctx);
	if (ret) {
		dev_warn(dev, "failed to read OTP, using fixed gamma: %d\n", ret);
		return;
	}

	dev_dbg(dev, "mtp %*ph elvss %02x irc %02x %02x\n", (int)sizeof(mtp), mtp,
		ctx->elvss_otp, ctx->irc_otp[0], ctx->irc_otp[1]);
	if (!ams628rf01_build_gamma(ctx, mtp))
		ctx->otp_read = true;
}

static int ams628rf01_step(u8 level)
{
	int i;

	for (i = 0; i < MAX_GAMMA_STEP; i++)
		if (level <= ams628rf01_levels[i].bl_max)
			break;

	return i;
}

/* AOR, ELVSS, IRC and gamma for a level; caller holds the test key. */
static void ams628rf01_write_level(struct ams628rf01 *ctx,
				   struct mipi_dsi_multi_context *dsi_ctx, u8 level)
{
	const struct ams628rf01_level *l = &ams628rf01_levels[ams628rf01_step(level)];
	u8 aor[3] = { 0xb1, ams628rf01_aor[level] >> 8, ams628rf01_aor[level] & 0xff };
	u8 elvss[24] = { 0xb5, 0x19, l->elvss[0], l->elvss[1] };
	u8 irc[34] = { 0xb8 };
	u8 gamma[1 + AMS628RF01_GAMMA_LEN] = { 0xca, 0x07 };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, aor, sizeof(aor));

	memcpy(elvss + 4, ams628rf01_elvss_fixed, sizeof(ams628rf01_elvss_fixed));
	elvss[23] = ctx->elvss_otp;
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, elvss, sizeof(elvss));

	irc[1] = ctx->irc_otp[0];
	irc[2] = ctx->irc_otp[1];
	memcpy(irc + 3, ams628rf01_irc_fixed, sizeof(ams628rf01_irc_fixed));
	memcpy(irc + 25, ams628rf01_irc[level], sizeof(ams628rf01_irc[level]));
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, irc, sizeof(irc));

	if (ctx->otp_read)
		memcpy(gamma + 1, ctx->gamma[ams628rf01_step(level)], AMS628RF01_GAMMA_LEN);
	else
		memset(gamma + 7, 0x80, AMS628RF01_GAMMA_LEN - 6);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, gamma, sizeof(gamma));
}

static int ams628rf01_on(struct ams628rf01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	/* PCD setting */
	ams628rf01_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc, 0x5c);
	ams628rf01_test_key_off(&dsi_ctx);

	/* ERR_FG setting */
	ams628rf01_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x44);
	ams628rf01_test_key_off(&dsi_ctx);

	/* AVC 2.0 setting */
	ams628rf01_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4,
				     0xbb, 0x23, 0x19, 0x3a, 0x9f, 0x0f, 0x09,
				     0xc0, 0x00, 0xb4, 0x37, 0x70, 0x79, 0x69);
	ams628rf01_test_key_off(&dsi_ctx);

	/* FFC setting for 997 Mbps */
	ams628rf01_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5,
				     0x09, 0x10, 0xc8, 0x21, 0x80, 0x11, 0x26, 0xd4);
	ams628rf01_test_key_off(&dsi_ctx);

	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;
	if (!ctx->otp_read)
		ams628rf01_read_otp(ctx);

	ams628rf01_test_key_on(&dsi_ctx);
	ams628rf01_write_level(ctx, &dsi_ctx, ctx->level);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);	/* gamma/AID update */
	ams628rf01_test_key_off(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);

	/* memory access */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_MEMORY_START);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_MEMORY_CONTINUE);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static int ams628rf01_prepare(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ams628rf01_supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}
	usleep_range(10000, 11000);	/* vci post-on sleep */

	ams628rf01_reset(ctx);

	ret = ams628rf01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ams628rf01_supplies), ctx->supplies);
		return ret;
	}

	return 0;
}

static int ams628rf01_enable(struct drm_panel *panel)
{
	return 0;
}

static int ams628rf01_display_on(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ams628rf01_disable(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->doze = false;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int ams628rf01_unprepare(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);

	ctx->doze = false;
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ams628rf01_supplies), ctx->supplies);

	return 0;
}

static int ams628rf01_set_doze(struct drm_panel *panel, bool doze)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->doze == doze)
		return 0;

	ctx->doze = doze;
	if (!ctx->panel.prepared || !ctx->panel.enabled)
		return 0;

	ams628rf01_test_key_on(&dsi_ctx);
	if (doze) {
		/* S6E3FA7 HLPM 2nit on sequence from stock 4.19 dtsi */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x08, 0x97);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
		mipi_dsi_msleep(&dsi_ctx, 17);
		if (ctx->level <= 5) {
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x15, 0x8c, 0x08, 0x10, 0x7d);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x03);
		} else {
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x15, 0x0c, 0x08, 0x10, 0x7d);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x02);
		}
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
		mipi_dsi_msleep(&dsi_ctx, 1);
	} else {
		/* S6E3FA7 HLPM off sequence + restore normal brightness */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x15, 0x8c, 0x88, 0x7d);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
		mipi_dsi_msleep(&dsi_ctx, 34);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x00);
		ams628rf01_write_level(ctx, &dsi_ctx, ctx->level);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	}
	ams628rf01_test_key_off(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ams628rf01_bl_update_status(struct backlight_device *bl)
{
	struct ams628rf01 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->level = backlight_get_brightness(bl);

	if (!ctx->panel.prepared || !ctx->panel.enabled)
		return 0;

	if (ctx->doze) {
		ams628rf01_test_key_on(&dsi_ctx);
		if (ctx->level <= 5) {
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x15, 0x8c, 0x08, 0x10, 0x7d);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x03);
		} else {
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x15, 0x0c, 0x08, 0x10, 0x7d);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x02);
		}
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
		ams628rf01_test_key_off(&dsi_ctx);
		return dsi_ctx.accum_err;
	}

	ams628rf01_test_key_on(&dsi_ctx);
	ams628rf01_write_level(ctx, &dsi_ctx, ctx->level);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x03);
	ams628rf01_test_key_off(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static const struct backlight_ops ams628rf01_bl_ops = {
	.update_status = ams628rf01_bl_update_status,
};

static const struct drm_display_mode ams628rf01_mode = {
	.clock = (1080 + 100 + 24 + 36) * (2220 + 16 + 2 + 2) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 100,
	.hsync_end = 1080 + 100 + 24,
	.htotal = 1080 + 100 + 24 + 36,
	.vdisplay = 2220,
	.vsync_start = 2220 + 16,
	.vsync_end = 2220 + 16 + 2,
	.vtotal = 2220 + 16 + 2 + 2,
	.width_mm = 67,
	.height_mm = 138,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int ams628rf01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ams628rf01_mode);
}

static const struct drm_panel_funcs ams628rf01_panel_funcs = {
	.prepare = ams628rf01_prepare,
	.enable = ams628rf01_enable,
	.disable = ams628rf01_disable,
	.unprepare = ams628rf01_unprepare,
	.get_modes = ams628rf01_get_modes,
	.set_doze = ams628rf01_set_doze,
	.display_on = ams628rf01_display_on,
};

static int ams628rf01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ams628rf01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ams628rf01, panel,
				   &ams628rf01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(ams628rf01_supplies),
					    ams628rf01_supplies, &ctx->supplies);
	if (ret < 0)
		return ret;

	/* Keep the panel out of reset: the bootloader left it running. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ctx->level = 255;
	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev,
							      ctx, &ams628rf01_bl_ops,
							      &(const struct backlight_properties) {
								.type = BACKLIGHT_RAW,
								.brightness = 255,
								.max_brightness = 255,
							      });
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err_probe(dev, ret, "failed to attach to DSI host\n");
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void ams628rf01_remove(struct mipi_dsi_device *dsi)
{
	struct ams628rf01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ams628rf01_of_match[] = {
	{ .compatible = "samsung,s6e3fa7-ams628rf01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ams628rf01_of_match);

static struct mipi_dsi_driver ams628rf01_driver = {
	.probe = ams628rf01_probe,
	.remove = ams628rf01_remove,
	.driver = {
		.name = "panel-samsung-s6e3fa7-ams628rf01",
		.of_match_table = ams628rf01_of_match,
	},
};
module_mipi_dsi_driver(ams628rf01_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung AMS628RF01 (S6E3FA7) AMOLED panel");
MODULE_LICENSE("GPL");
