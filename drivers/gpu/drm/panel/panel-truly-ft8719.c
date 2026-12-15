// SPDX-License-Identifier: GPL-2.0-only
/*
 * Truly (Xinli) FocalTech FT8719 MIPI-DSI LCD panel driver
 *
 * Derived from the MediaTek/Xiaomi merlin downstream LCM driver
 * (ft8719_fhdp_dsi_vdo_xinli.c):
 * Copyright (C) 2015 MediaTek Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 * Copyright (C) 2026 Dracen W <dracen1111@gmail.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

struct truly_ft8719 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;

	struct regulator *vddio;
	struct regulator *vddpos;
	struct regulator *vddneg;
	struct gpio_desc *reset_gpio;

	enum drm_panel_orientation orientation;
};

static inline struct truly_ft8719 *to_truly_ft8719(struct drm_panel *panel)
{
	return container_of(panel, struct truly_ft8719, panel);
}

static int truly_ft8719_power_on(struct truly_ft8719 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret) {
		dev_err(dev, "Failed to enable vddio supply: %d\n", ret);
		return ret;
	}
	fsleep(1000);

	ret = regulator_enable(ctx->vddpos);
	if (ret) {
		dev_err(dev, "Failed to enable vddpos supply: %d\n", ret);
		goto err_vddpos;
	}
	fsleep(5000);

	ret = regulator_enable(ctx->vddneg);
	if (ret) {
		dev_err(dev, "Failed to enable vddneg supply: %d\n", ret);
		goto err_vddneg;
	}
	fsleep(5000);

	return 0;

err_vddneg:
	regulator_disable(ctx->vddpos);
err_vddpos:
	regulator_disable(ctx->vddio);
	return ret;
}

static void truly_ft8719_power_off(struct truly_ft8719 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	fsleep(1000);

	regulator_disable(ctx->vddneg);
	fsleep(2000);

	regulator_disable(ctx->vddpos);
	fsleep(1000);

	regulator_disable(ctx->vddio);
}

static void truly_ft8719_reset(struct truly_ft8719 *ctx)
{
	/*
	 * Reset sequence per downstream ft8719_fhdp_dsi_vdo_xinli.c:
	 * physical HIGH (>=5 ms) -> LOW (>=1 ms) -> HIGH (>=15 ms).
	 * With GPIO_ACTIVE_LOW, 0 deasserts (HIGH) and 1 asserts (LOW).
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	fsleep(2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(20000);
}

static int truly_ft8719_prepare(struct drm_panel *panel)
{
	struct truly_ft8719 *ctx = to_truly_ft8719(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	ret = truly_ft8719_power_on(ctx);
	if (ret)
		return ret;

	truly_ft8719_reset(ctx);

	/* Unlock FT8719 CMD2 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x87, 0x19, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x87, 0x19);

	/* Truly panel-specific trim registers */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x89);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x96);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x0d);

	/* Lock CMD2 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x00, 0x00);

	/* Standard display setup */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	if (dsi_ctx.accum_err) {
		truly_ft8719_power_off(ctx);
		return dsi_ctx.accum_err;
	}

	return 0;
}

static int truly_ft8719_unprepare(struct drm_panel *panel)
{
	struct truly_ft8719 *ctx = to_truly_ft8719(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	/* Enter FT8719 deep standby mode before cutting bias rails */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x5a, 0xa5, 0x95, 0x27);

	truly_ft8719_power_off(ctx);

	return dsi_ctx.accum_err;
}

static const struct drm_display_mode truly_ft8719_mode = {
	.clock = (1080 + 40 + 4 + 20) * (2340 + 120 + 4 + 28) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 40,
	.hsync_end = 1080 + 40 + 4,
	.htotal = 1080 + 40 + 4 + 20,
	.vdisplay = 2340,
	.vsync_start = 2340 + 120,
	.vsync_end = 2340 + 120 + 4,
	.vtotal = 2340 + 120 + 4 + 28,
	.width_mm = 69,
	.height_mm = 151,
};

static int truly_ft8719_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &truly_ft8719_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static enum drm_panel_orientation
truly_ft8719_get_orientation(struct drm_panel *panel)
{
	struct truly_ft8719 *ctx = to_truly_ft8719(panel);

	return ctx->orientation;
}

static const struct drm_panel_funcs truly_ft8719_panel_funcs = {
	.prepare = truly_ft8719_prepare,
	.unprepare = truly_ft8719_unprepare,
	.get_modes = truly_ft8719_get_modes,
	.get_orientation = truly_ft8719_get_orientation,
};

static int truly_ft8719_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct truly_ft8719 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct truly_ft8719, panel,
				   &truly_ft8719_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio supply\n");

	ctx->vddpos = devm_regulator_get(dev, "vddpos");
	if (IS_ERR(ctx->vddpos))
		return dev_err_probe(dev, PTR_ERR(ctx->vddpos),
				     "Failed to get vddpos supply\n");

	ctx->vddneg = devm_regulator_get(dev, "vddneg");
	if (IS_ERR(ctx->vddneg))
		return dev_err_probe(dev, PTR_ERR(ctx->vddneg),
				     "Failed to get vddneg supply\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset GPIO\n");

	ret = drm_of_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get panel orientation\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id truly_ft8719_of_match[] = {
	{ .compatible = "truly,ft8719-fhdp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, truly_ft8719_of_match);

static struct mipi_dsi_driver truly_ft8719_driver = {
	.probe = truly_ft8719_probe,
	.driver = {
		.name = "panel-truly-ft8719",
		.of_match_table = truly_ft8719_of_match,
	},
};
module_mipi_dsi_driver(truly_ft8719_driver);

MODULE_AUTHOR("Dracen W <dracen1111@gmail.com>");
MODULE_DESCRIPTION("DRM driver for Truly FT8719 FHD+ MIPI-DSI panel");
MODULE_LICENSE("GPL");
