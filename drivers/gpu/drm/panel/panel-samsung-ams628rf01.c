// SPDX-License-Identifier: GPL-2.0-only
/*
 * MIPI-DSI command-mode AMOLED panel driver for Samsung S6E3FA7 AMS628RF01
 * as used on Samsung Galaxy A9 (2018) (SM-A920F / a9y18qlte).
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

struct ams628rf01_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset_gpio;
	bool prepared;
};

static inline struct ams628rf01_panel *to_ams628rf01(struct drm_panel *panel)
{
	return container_of(panel, struct ams628rf01_panel, panel);
}

static void ams628rf01_reset(struct ams628rf01_panel *ctx)
{
	/* Stock pulse on RSTB: high 5ms -> low 5ms -> high 10ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int ams628rf01_set_aid_brightness(struct mipi_dsi_device *dsi,
					 u16 brightness)
{
	/*
	 * Map brightness [0..365] to Samsung S6E3FA7 AID command 0xB1:
	 * dimmest = 0x089F (at 1), brightest = 0x0010 (at 365).
	 */
	u32 val;
	u8 hi, lo;

	if (brightness == 0) {
		hi = 0x08;
		lo = 0x9f;
	} else {
		if (brightness > 365)
			brightness = 365;
		val = 0x089f - ((u32)(brightness - 1) * (0x089f - 0x0010)) / 364;
		hi = (val >> 8) & 0xff;
		lo = val & 0xff;
	}

	{
		const u8 aid_param[2] = { hi, lo };
		ssize_t ret;

		mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
		ret = mipi_dsi_dcs_write(dsi, 0xb1, aid_param, sizeof(aid_param));
		if (ret < 0)
			return ret;
		mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x03);
		mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);
	}

	return 0;
}

static int ams628rf01_on(struct ams628rf01_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	int ret;

	ret = mipi_dsi_dcs_exit_sleep_mode(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to exit sleep mode: %d\n", ret);
		return ret;
	}
	msleep(20);

	ret = mipi_dsi_dcs_set_tear_on(dsi, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	if (ret < 0) {
		dev_err(dev, "Failed to enable TE: %d\n", ret);
		return ret;
	}

	/* POC setting */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xcc, 0x5c);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	/* FD setting */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xed, 0x44);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	/* F4 panel init */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xf4,
			       0xbb, 0x23, 0x19, 0x3a, 0x9f, 0x0f, 0x09, 0xc0,
			       0x00, 0xb4, 0x37, 0x70, 0x79, 0x69);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	/* TSP Vsync sync setting */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xc5,
			       0x09, 0x10, 0xc8, 0x21, 0x80, 0x11, 0x26, 0xd4);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	/* Gamma / AID / ELVSS default before display on */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xca,
			       0x07, 0x00, 0x00, 0x00, 0x00, 0x00,
			       0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
			       0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
			       0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
			       0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
			       0x80, 0x80, 0x80);
	mipi_dsi_dcs_write_seq(dsi, 0xb1, 0x00, 0x10);
	mipi_dsi_dcs_write_seq(dsi, 0xb5,
			       0x19, 0xdc, 0x0a, 0x01, 0x34, 0x67, 0x9a, 0xcd,
			       0x01, 0x22, 0x33, 0x44, 0xc0, 0x00, 0x09, 0x99,
			       0x33, 0x13, 0x01, 0x11, 0x10, 0x00, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x03);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	msleep(100);

	ret = mipi_dsi_dcs_set_display_on(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to set display on: %d\n", ret);
		return ret;
	}

	dev_info(dev, "AMS628RF01 prepared and display ON (ret=%d)\n", ret);
	return 0;
}

static int ams628rf01_prepare(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	if (ctx->prepared)
		return 0;

	/* Ensure VCI (3.0V-3.3V) and VDDR (1.8V) are within spec before enable */
	ret = regulator_set_voltage(ctx->supplies[1].consumer, 3000000, 3300000);
	if (ret < 0)
		dev_warn(dev, "Failed to set panel VCI voltage: %d\n", ret);

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable panel supplies: %d\n", ret);
		return ret;
	}

	ams628rf01_reset(ctx);

	ret = ams628rf01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize AMS628RF01 panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		return ret;
	}

	ctx->prepared = true;

	if (ctx->panel.backlight)
		ams628rf01_set_aid_brightness(ctx->dsi,
					      ctx->panel.backlight->props.brightness);

	return 0;
}

static int ams628rf01_disable(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	int ret;

	ret = mipi_dsi_dcs_set_display_off(dsi);
	if (ret < 0)
		dev_warn(dev, "Failed to set display off: %d\n", ret);

	msleep(36);

	ret = mipi_dsi_dcs_enter_sleep_mode(dsi);
	if (ret < 0)
		dev_warn(dev, "Failed to enter sleep mode: %d\n", ret);

	msleep(120);

	return 0;
}

static int ams628rf01_unprepare(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);

	if (!ctx->prepared)
		return 0;

	ctx->prepared = false;
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);

	return 0;
}

static const struct drm_display_mode ams628rf01_mode = {
	/* 1080 + hfp(100) + hsync(24) + hbp(36) = 1240; 2220 + vfp(16) + vsync(2) + vbp(2) = 2240 */
	.clock = 1240 * 2240 * 60 / 1000,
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
};

static int ams628rf01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ams628rf01_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs ams628rf01_funcs = {
	.prepare = ams628rf01_prepare,
	.unprepare = ams628rf01_unprepare,
	.disable = ams628rf01_disable,
	.get_modes = ams628rf01_get_modes,
};

static int ams628rf01_bl_update_status(struct backlight_device *bl)
{
	struct ams628rf01_panel *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);

	if (!ctx->prepared)
		return 0;

	return ams628rf01_set_aid_brightness(ctx->dsi, brightness);
}

static const struct backlight_ops ams628rf01_bl_ops = {
	.update_status = ams628rf01_bl_update_status,
};

static struct backlight_device *
ams628rf01_create_backlight(struct ams628rf01_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 365,
	};

	return devm_backlight_device_register(dev, "panel0-backlight", dev, ctx,
					      &ams628rf01_bl_ops, &props);
}

static int ams628rf01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ams628rf01_panel *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->supplies[0].supply = "vddr";
	ctx->supplies[1].supply = "vci";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "Failed to get panel regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	drm_panel_init(&ctx->panel, dev, &ams628rf01_funcs,
		       DRM_MODE_CONNECTOR_DSI);
	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = ams628rf01_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	dev_info(dev, "Samsung AMS628RF01 command-mode panel attached\n");
	return 0;
}

static void ams628rf01_remove(struct mipi_dsi_device *dsi)
{
	struct ams628rf01_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ams628rf01_of_match[] = {
	{ .compatible = "samsung,s6e3fa7-ams628rf01" },
	{ }
};
MODULE_DEVICE_TABLE(of, ams628rf01_of_match);

static struct mipi_dsi_driver ams628rf01_driver = {
	.driver = {
		.name = "panel-samsung-ams628rf01",
		.of_match_table = ams628rf01_of_match,
	},
	.probe = ams628rf01_probe,
	.remove = ams628rf01_remove,
};
module_mipi_dsi_driver(ams628rf01_driver);

MODULE_DESCRIPTION("Samsung S6E3FA7 AMS628RF01 Command-Mode Panel Driver");
MODULE_LICENSE("GPL v2");
