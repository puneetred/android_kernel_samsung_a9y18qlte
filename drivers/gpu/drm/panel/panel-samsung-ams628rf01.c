// SPDX-License-Identifier: GPL-2.0-only
/*
 * MIPI-DSI command-mode AMOLED panel driver for Samsung S6E3FA7 AMS628RF01
 * as used on Samsung Galaxy A9 (2018) (SM-A920F / a9y18qlte).
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include "panel-samsung-ams628rf01-smartdim.h"

struct ams628rf01_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset_gpio;
	struct mutex lock;
	struct ams628rf01_smartdim_state smartdim;
	u8 mtp_c8[AMS628RF01_MTP_READ_LEN];
	u8 hbm_b3[AMS628RF01_HBM_READ_LEN];
	u8 panel_id[3];
	u8 elvss_otp[2];
	u8 irc_otp[2];
	bool prepared;
	bool enabled;
	bool otp_loaded;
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

static int ams628rf01_dcs_write(struct mipi_dsi_device *dsi,
				const void *data, size_t len)
{
	ssize_t ret;

	ret = mipi_dsi_dcs_write_buffer(dsi, data, len);
	return ret < 0 ? (int)ret : 0;
}

static int ams628rf01_nv_read(struct ams628rf01_panel *ctx, u8 reg,
			      u8 start_offset, u8 *buf, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	size_t pos = 0;

	while (pos < len) {
		u8 chunk = min_t(size_t, len - pos, 10);
		/*
		 * msm_dsi_host handles short_response (<= 2B) or a single
		 * 16B FIFO long read (10B payload). Avoid 3..9B reads.
		 */
		u8 read_len = (chunk > 2 && chunk < 10) ? 10 : chunk;
		u8 tmp[10];
		u8 pos_cmd[2] = { 0xb0, (u8)(start_offset + pos) };
		ssize_t ret;

		ret = mipi_dsi_dcs_write_buffer(dsi, pos_cmd, sizeof(pos_cmd));
		if (ret < 0)
			return (int)ret;

		ret = mipi_dsi_dcs_read(dsi, reg, tmp, read_len);
		if (ret < 0)
			return (int)ret;
		if ((size_t)ret < chunk)
			return -EIO;

		memcpy(buf + pos, tmp, chunk);
		pos += chunk;
	}

	return 0;
}

static const u8 ams628rf01_key_l1_on[3] = { 0xf0, 0x5a, 0x5a };
static const u8 ams628rf01_key_l1_off[3] = { 0xf0, 0xa5, 0xa5 };

static void ams628rf01_read_otp(struct ams628rf01_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	u8 mdnie_pre[4] = { 0 };
	int ret;

	if (ctx->otp_loaded)
		return;

	mipi_dsi_dcs_read(dsi, 0xda, &ctx->panel_id[0], 1);
	mipi_dsi_dcs_read(dsi, 0xdb, &ctx->panel_id[1], 1);
	mipi_dsi_dcs_read(dsi, 0xdc, &ctx->panel_id[2], 1);

	ret = ams628rf01_dcs_write(dsi, ams628rf01_key_l1_on, sizeof(ams628rf01_key_l1_on));
	if (ret < 0) {
		dev_err(dev, "Failed to unlock L1 key for OTP read (%d)\n", ret);
		goto err_zero_fallback;
	}

	ams628rf01_nv_read(ctx, 0xdd, 0x00, mdnie_pre, sizeof(mdnie_pre));

	ret = ams628rf01_nv_read(ctx, 0xc8, 0x00, ctx->mtp_c8, sizeof(ctx->mtp_c8));
	if (ret < 0) {
		dev_err(dev, "Failed to read 0xC8 MTP (%d), using zero fallback\n", ret);
		goto err_zero_fallback;
	}

	ret = ams628rf01_nv_read(ctx, 0xb3, 0x02, ctx->hbm_b3, sizeof(ctx->hbm_b3));
	if (ret < 0) {
		dev_err(dev, "Failed to read 0xB3 HBM (%d), using zero fallback\n", ret);
		goto err_zero_fallback;
	}

	ret = ams628rf01_nv_read(ctx, 0xb5, 0x16, ctx->elvss_otp, sizeof(ctx->elvss_otp));
	if (ret < 0) {
		dev_err(dev, "Failed to read 0xB5 ELVSS OTP (%d)\n", ret);
		ctx->elvss_otp[0] = 0;
		ctx->elvss_otp[1] = 0;
	}

	ret = ams628rf01_nv_read(ctx, 0xb8, 0x00, ctx->irc_otp, sizeof(ctx->irc_otp));
	if (ret < 0) {
		dev_err(dev, "Failed to read 0xB8 IRC OTP (%d)\n", ret);
		ctx->irc_otp[0] = 0;
		ctx->irc_otp[1] = 0;
	}

	ams628rf01_dcs_write(dsi, ams628rf01_key_l1_off, sizeof(ams628rf01_key_l1_off));

	ams628rf01_compute_gamma_tables(&ctx->smartdim, ctx->mtp_c8, ctx->hbm_b3);
	ctx->otp_loaded = true;

	dev_info(dev,
		 "AMS628RF01 ID=%02x%02x%02x preDD=%*ph elvss=%02x,%02x irc=%02x,%02x c8[0..7]=%*ph ca14=%*ph ca127=%*ph\n",
		 ctx->panel_id[0], ctx->panel_id[1], ctx->panel_id[2],
		 4, mdnie_pre,
		 ctx->elvss_otp[0], ctx->elvss_otp[1],
		 ctx->irc_otp[0], ctx->irc_otp[1],
		 8, ctx->mtp_c8,
		 6, ctx->smartdim.gamma_lut[2],
		 6, ctx->smartdim.gamma_lut[53]);
	return;

err_zero_fallback:
	ams628rf01_dcs_write(dsi, ams628rf01_key_l1_off, sizeof(ams628rf01_key_l1_off));
	memset(ctx->mtp_c8, 0, sizeof(ctx->mtp_c8));
	memset(ctx->hbm_b3, 0, sizeof(ctx->hbm_b3));
	ams628rf01_compute_gamma_tables(&ctx->smartdim, ctx->mtp_c8, ctx->hbm_b3);
}

static int ams628rf01_write_mdnie_bypass(struct ams628rf01_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	ret = ams628rf01_dcs_write(dsi, ams628rf01_key_l1_on, sizeof(ams628rf01_key_l1_on));
	if (ret < 0)
		return ret;

	ret = ams628rf01_dcs_write(dsi, ams628rf01_mdnie_bypass_1,
				   sizeof(ams628rf01_mdnie_bypass_1));
	if (ret < 0)
		goto out_lock;

	ret = ams628rf01_dcs_write(dsi, ams628rf01_mdnie_bypass_2,
				   sizeof(ams628rf01_mdnie_bypass_2));
	if (ret < 0)
		goto out_lock;

	ret = ams628rf01_dcs_write(dsi, ams628rf01_mdnie_bypass_3,
				   sizeof(ams628rf01_mdnie_bypass_3));

out_lock:
	ams628rf01_dcs_write(dsi, ams628rf01_key_l1_off, sizeof(ams628rf01_key_l1_off));
	return ret;
}

static u16 ams628rf01_lookup_normal_cd_idx(u16 bl)
{
	u16 i;

	for (i = 0; i < AMS628RF01_LUMINANCE_MAX; i++) {
		if (bl >= ams628rf01_candela_map[i].from &&
		    bl <= ams628rf01_candela_map[i].end)
			return i;
	}

	return AMS628RF01_LUMINANCE_MAX - 1;
}

static u16 ams628rf01_lookup_hbm_idx(u16 bl)
{
	u16 i;

	for (i = 0; i < AMS628RF01_HBM_STEPS; i++) {
		if (bl >= ams628rf01_hbm_candela_map[i].from &&
		    bl <= ams628rf01_hbm_candela_map[i].end)
			return i;
	}

	return AMS628RF01_HBM_STEPS - 1;
}

static int ams628rf01_apply_brightness(struct ams628rf01_panel *ctx,
				       u16 brightness)
{
	static const u8 acl_off_55[2] = { 0x55, 0x00 };
	static const u8 vint_bb[2] = { 0xf4, 0xbb };
	static const u8 f7_update[2] = { 0xf7, 0x03 };
	struct mipi_dsi_device *dsi = ctx->dsi;
	bool use_hs = ctx->enabled;
	u8 elvss_cmd[24];
	u8 irc_cmd[34];
	u8 gamma_cmd[34];
	u8 aid_cmd[3];
	int ret;

	if (brightness > AMS628RF01_MAX_BL)
		brightness = AMS628RF01_MAX_BL;

	if (use_hs)
		dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	else
		dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	ret = ams628rf01_dcs_write(dsi, ams628rf01_key_l1_on, sizeof(ams628rf01_key_l1_on));
	if (ret < 0) {
		dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		return ret;
	}

	if (brightness >= AMS628RF01_HBM_MIN_BL) {
		u16 hbm_idx = ams628rf01_lookup_hbm_idx(brightness);

		/* 1. HBM IRC (0xB8) */
		memcpy(irc_cmd, ams628rf01_irc_prefix, sizeof(ams628rf01_irc_prefix));
		irc_cmd[1] = ctx->irc_otp[0];
		irc_cmd[2] = ctx->irc_otp[1];
		memcpy(&irc_cmd[25], ams628rf01_hbm_irc_revC_tail[hbm_idx], 9);
		ret = ams628rf01_dcs_write(dsi, irc_cmd, sizeof(irc_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 2. HBM Gamma (0xCA) */
		gamma_cmd[0] = 0xca;
		memcpy(&gamma_cmd[1], ctx->smartdim.hbm_gamma_lut[hbm_idx],
		       AMS628RF01_GAMMA_CMD_LEN);
		ret = ams628rf01_dcs_write(dsi, gamma_cmd, sizeof(gamma_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 3. HBM AID (0xB1 00 10 = AOR 0%) */
		aid_cmd[0] = 0xb1;
		aid_cmd[1] = 0x00;
		aid_cmd[2] = 0x10;
		ret = ams628rf01_dcs_write(dsi, aid_cmd, sizeof(aid_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 4. HBM ELVSS (0xB5, T=20C) */
		elvss_cmd[0] = 0xb5;
		elvss_cmd[1] = 0x14;
		elvss_cmd[2] = 0xdc;
		elvss_cmd[3] = ams628rf01_hbm_elvss_offset[hbm_idx];
		memcpy(&elvss_cmd[4], ams628rf01_elvss_tail, sizeof(ams628rf01_elvss_tail));
		elvss_cmd[23] = ctx->elvss_otp[1];
		ret = ams628rf01_dcs_write(dsi, elvss_cmd, sizeof(elvss_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 5. VINT (0xF4) + HBM ACL OFF (0xB4, 0x55) */
		ret = ams628rf01_dcs_write(dsi, vint_bb, sizeof(vint_bb));
		if (ret < 0)
			goto out_unlock_key;
		ret = ams628rf01_dcs_write(dsi, ams628rf01_hbm_acl_off_b4,
					   sizeof(ams628rf01_hbm_acl_off_b4));
		if (ret < 0)
			goto out_unlock_key;
		ret = ams628rf01_dcs_write(dsi, acl_off_55, sizeof(acl_off_55));
		if (ret < 0)
			goto out_unlock_key;
	} else {
		u16 norm_bl = min_t(u16, brightness, AMS628RF01_NORMAL_MAX_BL);
		u16 cd_idx = ams628rf01_lookup_normal_cd_idx(norm_bl);
		u8 elvss_idx = ams628rf01_elvss_map[cd_idx];

		/* 1. AID subdivision (0xB1) */
		aid_cmd[0] = 0xb1;
		aid_cmd[1] = ams628rf01_aid_revC[norm_bl][0];
		aid_cmd[2] = ams628rf01_aid_revC[norm_bl][1];
		ret = ams628rf01_dcs_write(dsi, aid_cmd, sizeof(aid_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 2. ACL OFF (0xB4, 0x55) */
		ret = ams628rf01_dcs_write(dsi, ams628rf01_acl_off_b4,
					   sizeof(ams628rf01_acl_off_b4));
		if (ret < 0)
			goto out_unlock_key;
		ret = ams628rf01_dcs_write(dsi, acl_off_55, sizeof(acl_off_55));
		if (ret < 0)
			goto out_unlock_key;

		/* 3. ELVSS (0xB5, T=20C, factory OTP byte 23) */
		elvss_cmd[0] = 0xb5;
		elvss_cmd[1] = 0x14;
		elvss_cmd[2] = ams628rf01_elvss_mid_pair[elvss_idx][0];
		elvss_cmd[3] = ams628rf01_elvss_mid_pair[elvss_idx][1];
		memcpy(&elvss_cmd[4], ams628rf01_elvss_tail, sizeof(ams628rf01_elvss_tail));
		elvss_cmd[23] = ctx->elvss_otp[0];
		ret = ams628rf01_dcs_write(dsi, elvss_cmd, sizeof(elvss_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 4. VINT (0xF4) */
		ret = ams628rf01_dcs_write(dsi, vint_bb, sizeof(vint_bb));
		if (ret < 0)
			goto out_unlock_key;

		/* 5. IRC subdivision (0xB8, factory OTP bytes 1..2) */
		memcpy(irc_cmd, ams628rf01_irc_prefix, sizeof(ams628rf01_irc_prefix));
		irc_cmd[1] = ctx->irc_otp[0];
		irc_cmd[2] = ctx->irc_otp[1];
		memcpy(&irc_cmd[25], ams628rf01_irc_revC_tail[norm_bl], 9);
		ret = ams628rf01_dcs_write(dsi, irc_cmd, sizeof(irc_cmd));
		if (ret < 0)
			goto out_unlock_key;

		/* 6. Smart Dimming Gamma (0xCA) */
		gamma_cmd[0] = 0xca;
		memcpy(&gamma_cmd[1], ctx->smartdim.gamma_lut[cd_idx],
		       AMS628RF01_GAMMA_CMD_LEN);
		ret = ams628rf01_dcs_write(dsi, gamma_cmd, sizeof(gamma_cmd));
		if (ret < 0)
			goto out_unlock_key;
	}

	ret = ams628rf01_dcs_write(dsi, f7_update, sizeof(f7_update));

out_unlock_key:
	ams628rf01_dcs_write(dsi, ams628rf01_key_l1_off, sizeof(ams628rf01_key_l1_off));
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	return ret;
}

static int ams628rf01_on(struct ams628rf01_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	int ret;

	u16 init_bl;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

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

	/* Read factory MTP/OTP once after Sleep Out, then apply initial brightness + mDNIe bypass before 0x29 */
	ams628rf01_read_otp(ctx);

	init_bl = ctx->panel.backlight ? ctx->panel.backlight->props.brightness : 127;
	ret = ams628rf01_apply_brightness(ctx, init_bl);
	if (ret < 0)
		dev_warn(dev, "Failed to apply initial brightness (%u): %d\n",
			 init_bl, ret);

	ret = ams628rf01_write_mdnie_bypass(ctx);
	if (ret < 0)
		dev_warn(dev, "Failed to set mDNIe bypass: %d\n", ret);

	msleep(100);

	dev_info(dev, "AMS628RF01 prepared (bl=%u)\n", init_bl);
	return 0;
}

static int ams628rf01_prepare(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	/* Ensure VCI (3.0V-3.3V) and VDDR (1.8V) are within spec before enable */
	ret = regulator_set_voltage(ctx->supplies[1].consumer, 3000000, 3300000);
	if (ret < 0)
		dev_warn(dev, "Failed to set panel VCI voltage: %d\n", ret);

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable panel supplies: %d\n", ret);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	ams628rf01_reset(ctx);

	ret = ams628rf01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize AMS628RF01 panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	ctx->prepared = true;
	mutex_unlock(&ctx->lock);

	return 0;
}

static int ams628rf01_enable(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->enabled) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_on(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to set display on: %d\n", ret);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	ctx->enabled = true;
	if (ctx->panel.backlight)
		ams628rf01_apply_brightness(ctx,
					    backlight_get_brightness(ctx->panel.backlight));
	mutex_unlock(&ctx->lock);

	dev_info(dev, "AMS628RF01 display ON\n");
	return 0;
}

static int ams628rf01_disable(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	int ret;

	mutex_lock(&ctx->lock);
	ctx->enabled = false;
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_off(dsi);
	if (ret < 0)
		dev_warn(dev, "Failed to set display off: %d\n", ret);

	msleep(36);

	ret = mipi_dsi_dcs_enter_sleep_mode(dsi);
	if (ret < 0)
		dev_warn(dev, "Failed to enter sleep mode: %d\n", ret);

	msleep(120);
	mutex_unlock(&ctx->lock);

	return 0;
}

static int ams628rf01_unprepare(struct drm_panel *panel)
{
	struct ams628rf01_panel *ctx = to_ams628rf01(panel);

	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	ctx->enabled = false;
	ctx->prepared = false;
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	mutex_unlock(&ctx->lock);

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
	.enable = ams628rf01_enable,
	.disable = ams628rf01_disable,
	.unprepare = ams628rf01_unprepare,
	.get_modes = ams628rf01_get_modes,
};

static int ams628rf01_bl_update_status(struct backlight_device *bl)
{
	struct ams628rf01_panel *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (ctx->prepared)
		ret = ams628rf01_apply_brightness(ctx, brightness);
	mutex_unlock(&ctx->lock);

	return ret;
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
		.brightness = 127,
		.max_brightness = AMS628RF01_MAX_BL,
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

	mutex_init(&ctx->lock);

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
