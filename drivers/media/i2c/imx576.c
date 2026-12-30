// SPDX-License-Identifier: GPL-2.0
/*
 * V4L2 driver for Sony IMX576 CMOS image sensor
 * Configured for Samsung Galaxy A9 (2018) rear main and front cameras.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#include "imx576_tables.h"

#define IMX576_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX576_CHIP_ID			0x0576

#define IMX576_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX576_MODE_STANDBY		0x00
#define IMX576_MODE_STREAMING		0x01

#define IMX576_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX576_REG_GROUP_HOLD		CCI_REG8(0x0104)

#define IMX576_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX576_EXPOSURE_MIN		1
#define IMX576_EXPOSURE_STEP		1
#define IMX576_EXPOSURE_DEFAULT		2000
#define IMX576_EXPOSURE_OFFSET		22

#define IMX576_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX576_ANA_GAIN_MIN		0
#define IMX576_ANA_GAIN_MAX		960
#define IMX576_ANA_GAIN_STEP		1
#define IMX576_ANA_GAIN_DEFAULT		0

#define IMX576_REG_DIGITAL_GAIN		CCI_REG16(0x020e)
#define IMX576_DGTL_GAIN_MIN		0x0100
#define IMX576_DGTL_GAIN_MAX		0x0fff
#define IMX576_DGTL_GAIN_DEFAULT	0x0100

#define IMX576_REG_FLL			CCI_REG16(0x0340)
#define IMX576_FLL_MAX			0xffff
#define IMX576_VBLANK_MIN		40

#define IMX576_XCLK_FREQ		24000000
#define IMX576_LINK_FREQ		996000000ULL

#define IMX576_NATIVE_WIDTH		5760U
#define IMX576_NATIVE_HEIGHT		4312U
#define IMX576_PIXEL_ARRAY_LEFT		48U
#define IMX576_PIXEL_ARRAY_TOP		32U
#define IMX576_PIXEL_ARRAY_WIDTH	5664U
#define IMX576_PIXEL_ARRAY_HEIGHT	4248U

struct imx576_mode {
	unsigned int width;
	unsigned int height;
	unsigned int llp;
	unsigned int fll_def;
	u64 pclk;
	struct v4l2_rect crop;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx576_sensor_info {
	const char *name;
	const struct imx576_mode *modes;
	unsigned int num_modes;
	u32 vaf_mv;
};

static const s64 imx576_link_freq_menu[] = {
	IMX576_LINK_FREQ,
};

static const u32 imx576_mbus_formats[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const struct imx576_mode imx576_back_modes[] = {
	{
		.width = 2832,
		.height = 2124,
		.llp = 6320,
		.fll_def = 2177,
		.pclk = 412800000ULL,
		.crop = { 48, 32, 5664, 4248 },
		.regs = imx576_mode_2832x2124_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_2832x2124_regs),
	},
	{
		.width = 2832,
		.height = 1592,
		.llp = 6320,
		.fll_def = 2177,
		.pclk = 412800000ULL,
		.crop = { 48, 564, 5664, 3184 },
		.regs = imx576_mode_2832x1592_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_2832x1592_regs),
	},
	{
		.width = 1920,
		.height = 1080,
		.llp = 3160,
		.fll_def = 2177,
		.pclk = 825600000ULL,
		.crop = { 960, 1076, 3840, 2160 },
		.regs = imx576_mode_1920x1080_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_1920x1080_regs),
	},
	{
		.width = 5664,
		.height = 4248,
		.llp = 6144,
		.fll_def = 4322,
		.pclk = 796800000ULL,
		.crop = { 48, 32, 5664, 4248 },
		.regs = imx576_mode_5664x4248_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_5664x4248_regs),
	},
};

static const struct imx576_mode imx576_front_modes[] = {
	{
		.width = 2832,
		.height = 2124,
		.llp = 6320,
		.fll_def = 2177,
		.pclk = 412800000ULL,
		.crop = { 48, 32, 5664, 4248 },
		.regs = imx576_mode_2832x2124_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_2832x2124_regs),
	},
	{
		.width = 2832,
		.height = 1592,
		.llp = 6320,
		.fll_def = 2177,
		.pclk = 412800000ULL,
		.crop = { 48, 564, 5664, 3184 },
		.regs = imx576_mode_2832x1592_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_2832x1592_regs),
	},
	{
		.width = 1280,
		.height = 720,
		.llp = 3160,
		.fll_def = 2215,
		.pclk = 840000000ULL,
		.crop = { 1600, 1436, 2560, 1440 },
		.regs = imx576_front_mode_1280x720_regs,
		.num_regs = ARRAY_SIZE(imx576_front_mode_1280x720_regs),
	},
	{
		.width = 5664,
		.height = 4248,
		.llp = 6144,
		.fll_def = 4322,
		.pclk = 796800000ULL,
		.crop = { 48, 32, 5664, 4248 },
		.regs = imx576_mode_5664x4248_regs,
		.num_regs = ARRAY_SIZE(imx576_mode_5664x4248_regs),
	},
};

static const struct imx576_sensor_info imx576_back_info = {
	.name = "imx576",
	.modes = imx576_back_modes,
	.num_modes = ARRAY_SIZE(imx576_back_modes),
	.vaf_mv = 2800000,
};

static const struct imx576_sensor_info imx576_front_info = {
	.name = "imx576_front",
	.modes = imx576_front_modes,
	.num_modes = ARRAY_SIZE(imx576_front_modes),
	.vaf_mv = 0,
};

struct imx576 {
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;

	struct regulator *vana;
	struct regulator *vdig;
	struct regulator *vio;
	struct regulator *vaf;

	const struct imx576_sensor_info *info;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct imx576 *to_imx576(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx576, sd);
}

static u32 imx576_get_format_code(struct imx576 *imx576)
{
	unsigned int idx = 0;

	if (imx576->hflip && imx576->hflip->val)
		idx ^= 1;
	if (imx576->vflip && imx576->vflip->val)
		idx ^= 2;

	return imx576_mbus_formats[idx];
}

static int imx576_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx576 *imx576 =
		container_of(ctrl->handler, struct imx576, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&imx576->sd);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *format;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&imx576->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exposure_max, exposure_def;

		exposure_max = format->height + ctrl->val -
			       IMX576_EXPOSURE_OFFSET;
		exposure_def = min(exposure_max, IMX576_EXPOSURE_DEFAULT);
		__v4l2_ctrl_modify_range(imx576->exposure,
					 imx576->exposure->minimum,
					 exposure_max,
					 imx576->exposure->step,
					 exposure_def);
	}

	if (pm_runtime_get_if_in_use(&client->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx576->regmap, IMX576_REG_ANALOG_GAIN,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(imx576->regmap, IMX576_REG_EXPOSURE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(imx576->regmap, IMX576_REG_DIGITAL_GAIN,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(imx576->regmap, IMX576_REG_ORIENTATION,
			  imx576->hflip->val | (imx576->vflip->val << 1),
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx576->regmap, IMX576_REG_FLL,
			  format->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx576_ctrl_ops = {
	.s_ctrl = imx576_set_ctrl,
};

static int imx576_init_controls(struct imx576 *imx576)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx576->sd);
	const struct imx576_mode *mode = &imx576->info->modes[0];
	struct v4l2_ctrl_handler *ctrl_hdlr = &imx576->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int exposure_max, exposure_def, hblank;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 10);
	if (ret)
		return ret;

	imx576->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       mode->pclk, mode->pclk, 1,
					       mode->pclk);
	if (imx576->pixel_rate)
		imx576->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx576->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx576_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(imx576_link_freq_menu) - 1,
				       0, imx576_link_freq_menu);
	if (imx576->link_freq)
		imx576->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx576->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					   V4L2_CID_VBLANK, IMX576_VBLANK_MIN,
					   IMX576_FLL_MAX - mode->height, 1,
					   mode->fll_def - mode->height);

	hblank = mode->llp - mode->width;
	imx576->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank,
					   1, hblank);
	if (imx576->hblank)
		imx576->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exposure_max = mode->fll_def - IMX576_EXPOSURE_OFFSET;
	exposure_def = min(exposure_max, IMX576_EXPOSURE_DEFAULT);
	imx576->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX576_EXPOSURE_MIN, exposure_max,
					     IMX576_EXPOSURE_STEP,
					     exposure_def);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX576_ANA_GAIN_MIN, IMX576_ANA_GAIN_MAX,
			  IMX576_ANA_GAIN_STEP, IMX576_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX576_DGTL_GAIN_MIN, IMX576_DGTL_GAIN_MAX, 1,
			  IMX576_DGTL_GAIN_DEFAULT);

	imx576->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx576->hflip)
		imx576->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx576->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx576_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx576->vflip)
		imx576->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error;
	}

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx576_ctrl_ops,
					      &props);
	if (ret)
		goto error;

	imx576->sd.ctrl_handler = ctrl_hdlr;
	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int imx576_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx576 *imx576 = to_imx576(sd);

	if (code->index >= 1)
		return -EINVAL;

	code->code = imx576_get_format_code(imx576);
	return 0;
}

static int imx576_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx576 *imx576 = to_imx576(sd);

	if (fse->index >= imx576->info->num_modes)
		return -EINVAL;

	if (fse->code != imx576_get_format_code(imx576))
		return -EINVAL;

	fse->min_width = imx576->info->modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx576->info->modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int imx576_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx576 *imx576 = to_imx576(sd);
	const struct imx576_mode *mode;
	struct v4l2_mbus_framefmt *format;
	struct v4l2_rect *crop;

	mode = v4l2_find_nearest_size(imx576->info->modes,
				      imx576->info->num_modes,
				      width, height,
				      fmt->format.width, fmt->format.height);

	fmt->format.code = imx576_get_format_code(imx576);
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	format = v4l2_subdev_state_get_format(state, 0);
	*format = fmt->format;

	crop = v4l2_subdev_state_get_crop(state, 0);
	*crop = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		int exposure_max = mode->fll_def - IMX576_EXPOSURE_OFFSET;
		int exposure_def = min(exposure_max, IMX576_EXPOSURE_DEFAULT);
		int hblank = mode->llp - mode->width;

		__v4l2_ctrl_modify_range(imx576->pixel_rate, mode->pclk,
					 mode->pclk, 1, mode->pclk);
		__v4l2_ctrl_s_ctrl_int64(imx576->pixel_rate, mode->pclk);

		__v4l2_ctrl_modify_range(imx576->vblank, IMX576_VBLANK_MIN,
					 IMX576_FLL_MAX - mode->height, 1,
					 mode->fll_def - mode->height);
		__v4l2_ctrl_s_ctrl(imx576->vblank,
				   mode->fll_def - mode->height);

		__v4l2_ctrl_modify_range(imx576->exposure,
					 imx576->exposure->minimum,
					 exposure_max, imx576->exposure->step,
					 exposure_def);

		__v4l2_ctrl_modify_range(imx576->hblank, hblank, hblank, 1,
					 hblank);
	}

	return 0;
}

static int imx576_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = IMX576_NATIVE_WIDTH;
		sel->r.height = IMX576_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = IMX576_PIXEL_ARRAY_LEFT;
		sel->r.top = IMX576_PIXEL_ARRAY_TOP;
		sel->r.width = IMX576_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX576_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx576_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx576 *imx576 = to_imx576(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = imx576_mbus_formats[0],
			.width = imx576->info->modes[0].width,
			.height = imx576->info->modes[0].height,
		},
	};

	return imx576_set_pad_format(sd, state, &fmt);
}

static int imx576_start_streaming(struct imx576 *imx576,
				  struct v4l2_subdev_state *state)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx576->sd);
	const struct v4l2_mbus_framefmt *format;
	const struct imx576_mode *mode;
	int ret;

	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(imx576->regmap, imx576_init_regs,
				  ARRAY_SIZE(imx576_init_regs), NULL);
	if (ret) {
		dev_err(&client->dev, "failed to write init regs: %d\n", ret);
		goto err_rpm_put;
	}

	format = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(imx576->info->modes,
				      imx576->info->num_modes,
				      width, height,
				      format->width, format->height);

	ret = cci_multi_reg_write(imx576->regmap, mode->regs,
				  mode->num_regs, NULL);
	if (ret) {
		dev_err(&client->dev, "failed to write mode regs: %d\n", ret);
		goto err_rpm_put;
	}

	ret = __v4l2_ctrl_handler_setup(imx576->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(imx576->regmap, IMX576_REG_MODE_SELECT,
			IMX576_MODE_STREAMING, NULL);
	if (ret)
		goto err_rpm_put;

	__v4l2_ctrl_grab(imx576->hflip, true);
	__v4l2_ctrl_grab(imx576->vflip, true);

	return 0;

err_rpm_put:
	pm_runtime_put(&client->dev);
	return ret;
}

static void imx576_stop_streaming(struct imx576 *imx576)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx576->sd);
	int ret;

	ret = cci_write(imx576->regmap, IMX576_REG_MODE_SELECT,
			IMX576_MODE_STANDBY, NULL);
	if (ret)
		dev_err(&client->dev, "failed to stop stream: %d\n", ret);

	__v4l2_ctrl_grab(imx576->hflip, false);
	__v4l2_ctrl_grab(imx576->vflip, false);

	pm_runtime_put(&client->dev);
}

static int imx576_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx576 *imx576 = to_imx576(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable)
		ret = imx576_start_streaming(imx576, state);
	else
		imx576_stop_streaming(imx576);

	v4l2_subdev_unlock_state(state);
	return ret;
}

static const struct v4l2_subdev_core_ops imx576_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops imx576_video_ops = {
	.s_stream = imx576_set_stream,
};

static const struct v4l2_subdev_pad_ops imx576_pad_ops = {
	.enum_mbus_code = imx576_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx576_set_pad_format,
	.get_selection = imx576_get_selection,
	.enum_frame_size = imx576_enum_frame_size,
};

static const struct v4l2_subdev_ops imx576_subdev_ops = {
	.core = &imx576_core_ops,
	.video = &imx576_video_ops,
	.pad = &imx576_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx576_internal_ops = {
	.init_state = imx576_init_state,
};

static int imx576_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx576 *imx576 = to_imx576(sd);
	int ret;

	ret = regulator_enable(imx576->vana);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	if (imx576->vdig) {
		ret = regulator_enable(imx576->vdig);
		if (ret)
			goto err_vana;
		usleep_range(1000, 1500);
	}

	regulator_set_voltage(imx576->vio, 1800000, 1800000);
	ret = regulator_enable(imx576->vio);
	if (ret)
		goto err_vdig;
	usleep_range(1000, 1500);

	if (imx576->vaf) {
		if (imx576->info->vaf_mv)
			regulator_set_voltage(imx576->vaf,
					      imx576->info->vaf_mv,
					      imx576->info->vaf_mv);
		ret = regulator_enable(imx576->vaf);
		if (ret)
			goto err_vio;
		usleep_range(500, 1000);
	}

	ret = clk_prepare_enable(imx576->xclk);
	if (ret) {
		dev_err(dev, "failed to enable xclk: %d\n", ret);
		goto err_vaf;
	}
	usleep_range(1000, 1500);

	gpiod_set_value_cansleep(imx576->reset_gpio, 0);
	usleep_range(10000, 12000);

	return 0;

err_vaf:
	if (imx576->vaf)
		regulator_disable(imx576->vaf);
err_vio:
	regulator_disable(imx576->vio);
err_vdig:
	if (imx576->vdig)
		regulator_disable(imx576->vdig);
err_vana:
	regulator_disable(imx576->vana);
	return ret;
}

static int imx576_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx576 *imx576 = to_imx576(sd);

	gpiod_set_value_cansleep(imx576->reset_gpio, 1);
	usleep_range(500, 1000);
	clk_disable_unprepare(imx576->xclk);

	if (imx576->vaf)
		regulator_disable(imx576->vaf);
	regulator_disable(imx576->vio);
	if (imx576->vdig)
		regulator_disable(imx576->vdig);
	regulator_disable(imx576->vana);

	return 0;
}

static int imx576_identify_module(struct imx576 *imx576)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx576->sd);
	u64 val = 0;
	int ret;

	ret = cci_read(imx576->regmap, IMX576_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to read chip id\n");

	if (val != IMX576_CHIP_ID)
		return dev_err_probe(&client->dev, -EIO,
				     "chip id mismatch: expected 0x%x got 0x%llx\n",
				     IMX576_CHIP_ID, val);

	dev_info(&client->dev, "identified Sony IMX576 (%s) id=0x%04llx\n",
		 imx576->info->name, val);
	return 0;
}

static int imx576_check_hwcfg(struct device *dev)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long link_freq_bitmap = 0;
	int ret = -EINVAL;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "endpoint node not found\n");

	if (v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg)) {
		dev_err_probe(dev, -EINVAL, "could not parse endpoint\n");
		goto err_out;
	}

	if (ep_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err_probe(dev, -EINVAL,
			      "only 4 CSI-2 lanes are supported\n");
		goto err_out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, ep_cfg.link_frequencies,
				       ep_cfg.nr_of_link_frequencies,
				       imx576_link_freq_menu,
				       ARRAY_SIZE(imx576_link_freq_menu),
				       &link_freq_bitmap);
	if (ret || !(link_freq_bitmap & BIT(0))) {
		ret = -EINVAL;
		dev_err_probe(dev, -EINVAL, "unsupported link frequency\n");
	}

err_out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	fwnode_handle_put(endpoint);
	return ret;
}

static int imx576_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx576 *imx576;
	u32 xclk_freq;
	int ret;

	imx576 = devm_kzalloc(dev, sizeof(*imx576), GFP_KERNEL);
	if (!imx576)
		return -ENOMEM;

	imx576->info = device_get_match_data(dev);
	if (!imx576->info)
		imx576->info = &imx576_back_info;

	v4l2_i2c_subdev_init(&imx576->sd, client, &imx576_subdev_ops);
	imx576->sd.internal_ops = &imx576_internal_ops;
	v4l2_i2c_subdev_set_name(&imx576->sd, client, imx576->info->name, NULL);

	ret = imx576_check_hwcfg(dev);
	if (ret)
		return ret;

	imx576->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx576->regmap))
		return dev_err_probe(dev, PTR_ERR(imx576->regmap),
				     "failed to initialize CCI\n");

	imx576->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx576->xclk))
		return dev_err_probe(dev, PTR_ERR(imx576->xclk),
				     "failed to get xclk\n");

	if (of_property_read_u32(dev->of_node, "clock-frequency", &xclk_freq))
		xclk_freq = IMX576_XCLK_FREQ;

	ret = clk_set_rate(imx576->xclk, xclk_freq);
	if (ret)
		dev_warn(dev, "clk_set_rate(%u) returned %d\n", xclk_freq, ret);

	imx576->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(imx576->vana))
		return dev_err_probe(dev, PTR_ERR(imx576->vana),
				     "failed to get vana\n");

	imx576->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(imx576->vio))
		return dev_err_probe(dev, PTR_ERR(imx576->vio),
				     "failed to get vio\n");

	imx576->vdig = devm_regulator_get_optional(dev, "vdig");
	if (IS_ERR(imx576->vdig)) {
		if (PTR_ERR(imx576->vdig) == -ENODEV)
			imx576->vdig = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(imx576->vdig),
					     "failed to get vdig\n");
	}

	imx576->vaf = devm_regulator_get_optional(dev, "vaf");
	if (IS_ERR(imx576->vaf)) {
		if (PTR_ERR(imx576->vaf) == -ENODEV)
			imx576->vaf = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(imx576->vaf),
					     "failed to get vaf\n");
	}

	imx576->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx576->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx576->reset_gpio),
				     "failed to get reset gpio\n");

	ret = imx576_power_on(dev);
	if (ret)
		return ret;

	ret = imx576_identify_module(imx576);
	if (ret)
		goto error_power_off;

	ret = imx576_init_controls(imx576);
	if (ret)
		goto error_power_off;

	imx576->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	imx576->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx576->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx576->sd.entity, 1, &imx576->pad);
	if (ret)
		goto error_handler_free;

	imx576->sd.state_lock = imx576->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx576->sd);
	if (ret < 0)
		goto error_media_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx576->sd);
	if (ret < 0)
		goto error_subdev_cleanup;

	pm_runtime_idle(dev);
	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&imx576->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
error_media_entity:
	media_entity_cleanup(&imx576->sd.entity);
error_handler_free:
	v4l2_ctrl_handler_free(imx576->sd.ctrl_handler);
error_power_off:
	imx576_power_off(dev);
	return ret;
}

static void imx576_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		imx576_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static const struct dev_pm_ops imx576_pm_ops = {
	SET_RUNTIME_PM_OPS(imx576_power_off, imx576_power_on, NULL)
};

static const struct of_device_id imx576_of_match[] = {
	{ .compatible = "samsung,a9y18qlte-imx576", .data = &imx576_back_info },
	{ .compatible = "samsung,a9y18qlte-imx576-front", .data = &imx576_front_info },
	{ .compatible = "sony,imx576", .data = &imx576_back_info },
	{ }
};
MODULE_DEVICE_TABLE(of, imx576_of_match);

static struct i2c_driver imx576_driver = {
	.probe = imx576_probe,
	.remove = imx576_remove,
	.driver = {
		.name = "imx576",
		.pm = &imx576_pm_ops,
		.of_match_table = imx576_of_match,
	},
};

module_i2c_driver(imx576_driver);

MODULE_DESCRIPTION("Sony IMX576 sensor driver");
MODULE_LICENSE("GPL");
