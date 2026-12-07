// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS628RF01 (S6E3FA7 DDI) 6.28" FHD+ command-mode AMOLED panel,
 * as used in the Samsung Galaxy A9 (2018) (a9y18qlte).
 *
 * Init sequence, timings and power sequence taken from the stock Samsung
 * kernel (dsi_panel_S6E3FA7_AMS628RF01_fhd_octa_cmd.dtsi and the board's
 * dsi_panel_pwr_supply_samsung node).
 *
 * Brightness is fixed: the stock driver dims through gamma/AID/ELVSS tables
 * computed from the panel's MTP (smart dimming); that is not ported yet.
 */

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
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00, 0x10);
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
