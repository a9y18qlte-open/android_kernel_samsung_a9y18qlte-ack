// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS628RF01 (S6E3FA7 DDI) 6.28" FHD+ command-mode AMOLED panel,
 * as used in the Samsung Galaxy A9 (2018) (a9y18qlte).
 *
 * Init sequence, timings and power sequence taken from the stock Samsung
 * kernel (dsi_panel_S6E3FA7_AMS628RF01_fhd_octa_cmd.dtsi and the board's
 * dsi_panel_pwr_supply_samsung node).
 *
 * Brightness is set through the AOR (B1h) only, with the 256-step AID table
 * of the stock driver (samsung,aid_subdivision_tx_cmds_revA) and the fixed
 * maximum gamma. The stock driver also changes gamma and ELVSS per level
 * (smart dimming from the panel's MTP); that is not ported.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static const struct regulator_bulk_data ams628rf01_supplies[] = {
	{ .supply = "vddr" },	/* 1.8 V */
	{ .supply = "vci" },	/* 3.0 V */
};

struct ams628rf01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	u8 level;
};

static const u16 ams628rf01_aor[256] = {
	0x89f, 0x89d, 0x89b, 0x899, 0x892, 0x890, 0x88e, 0x88c,
	0x88a, 0x888, 0x886, 0x87e, 0x87c, 0x87a, 0x878, 0x876,
	0x874, 0x872, 0x86c, 0x86a, 0x868, 0x866, 0x864, 0x862,
	0x860, 0x85a, 0x858, 0x856, 0x854, 0x852, 0x850, 0x84e,
	0x846, 0x844, 0x842, 0x835, 0x828, 0x81e, 0x814, 0x80b,
	0x802, 0x7f5, 0x7e7, 0x7de, 0x7d4, 0x7c5, 0x7b6, 0x7a7,
	0x798, 0x78e, 0x784, 0x77b, 0x772, 0x765, 0x758, 0x745,
	0x733, 0x71a, 0x70f, 0x705, 0x6fc, 0x6f4, 0x6dd, 0x6c5,
	0x6bc, 0x6b3, 0x69c, 0x685, 0x66e, 0x658, 0x644, 0x62d,
	0x616, 0x609, 0x5fc, 0x5da, 0x5b8, 0x5a5, 0x593, 0x57c,
	0x565, 0x545, 0x525, 0x505, 0x4e5, 0x4c3, 0x4a2, 0x47e,
	0x45a, 0x438, 0x416, 0x3e7, 0x3b8, 0x389, 0x35a, 0x382,
	0x359, 0x37f, 0x359, 0x386, 0x359, 0x383, 0x359, 0x381,
	0x359, 0x386, 0x359, 0x37c, 0x359, 0x387, 0x359, 0x37e,
	0x359, 0x387, 0x359, 0x37f, 0x359, 0x382, 0x359, 0x385,
	0x359, 0x382, 0x359, 0x384, 0x359, 0x381, 0x359, 0x371,
	0x347, 0x337, 0x328, 0x318, 0x309, 0x2f9, 0x2e9, 0x2da,
	0x2cb, 0x2bd, 0x2ae, 0x29f, 0x290, 0x282, 0x273, 0x262,
	0x251, 0x240, 0x230, 0x21f, 0x20e, 0x1fd, 0x1f0, 0x1e2,
	0x1d5, 0x1c8, 0x1bb, 0x1ad, 0x1a0, 0x193, 0x15c, 0x14d,
	0x13e, 0x12f, 0x120, 0x111, 0x102, 0x0f3, 0x15e, 0x151,
	0x143, 0x136, 0x129, 0x11b, 0x10e, 0x100, 0x0f3, 0x15e,
	0x151, 0x143, 0x136, 0x129, 0x11b, 0x10e, 0x100, 0x0f3,
	0x15f, 0x153, 0x147, 0x13b, 0x12f, 0x123, 0x117, 0x10b,
	0x0ff, 0x0f3, 0x14b, 0x13f, 0x132, 0x126, 0x119, 0x10c,
	0x100, 0x0f3, 0x14e, 0x142, 0x137, 0x12c, 0x120, 0x115,
	0x10a, 0x0fe, 0x0f3, 0x149, 0x13e, 0x134, 0x129, 0x11e,
	0x113, 0x109, 0x0fe, 0x0f3, 0x110, 0x107, 0x0fd, 0x0f3,
	0x113, 0x108, 0x0fd, 0x0f2, 0x0e1, 0x0d0, 0x0bf, 0x0af,
	0x09f, 0x090, 0x080, 0x079, 0x072, 0x06c, 0x065, 0x05b,
	0x052, 0x048, 0x03e, 0x031, 0x026, 0x01b, 0x010, 0x034,
	0x028, 0x01c, 0x010, 0x030, 0x025, 0x01b, 0x010, 0x010,
};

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

static void ams628rf01_write_aor(struct mipi_dsi_multi_context *dsi_ctx, u8 level)
{
	u8 buf[3] = { 0xb1, ams628rf01_aor[level] >> 8, ams628rf01_aor[level] & 0xff };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, buf, sizeof(buf));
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

	/* Gamma 2.2 (MTP default offsets), AOR 0%, ELVSS */
	ams628rf01_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca,
				     0x07, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80);
	ams628rf01_write_aor(&dsi_ctx, ctx->level);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5,
				     0x19, 0xdc, 0x0a, 0x01, 0x34, 0x67, 0x9a, 0xcd,
				     0x01, 0x22, 0x33, 0x44, 0xc0, 0x00, 0x09, 0x99,
				     0x33, 0x13, 0x01, 0x11, 0x10, 0x00, 0x00);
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
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ams628rf01_disable(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int ams628rf01_unprepare(struct drm_panel *panel)
{
	struct ams628rf01 *ctx = to_ams628rf01(panel);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ams628rf01_supplies), ctx->supplies);

	return 0;
}

static int ams628rf01_bl_update_status(struct backlight_device *bl)
{
	struct ams628rf01 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->level = backlight_get_brightness(bl);

	if (!ctx->panel.prepared)
		return 0;

	ams628rf01_test_key_on(&dsi_ctx);
	ams628rf01_write_aor(&dsi_ctx, ctx->level);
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
