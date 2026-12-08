// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regulator-backed vibrator LED driver for Samsung Galaxy A9 (2018).
 * Exposes standard Android /sys/class/leds/vibrator/{duration,activate,state}
 * backed by s2dos03-ldo4.
 */

#include <linux/hrtimer.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

struct a9_vibrator {
	struct led_classdev cdev;
	struct regulator *vdd;
	struct hrtimer timer;
	struct work_struct work;
	struct mutex lock;
	unsigned int duration_ms;
	u32 motor_uv;
	bool want_on;
	bool is_on;
};

static void a9_vibrator_work(struct work_struct *work)
{
	struct a9_vibrator *vib = container_of(work, struct a9_vibrator, work);
	int ret;

	mutex_lock(&vib->lock);
	if (vib->want_on && !vib->is_on) {
		if (vib->motor_uv)
			regulator_set_voltage(vib->vdd, vib->motor_uv,
					      vib->motor_uv);
		ret = regulator_enable(vib->vdd);
		if (!ret)
			vib->is_on = true;
	} else if (!vib->want_on && vib->is_on) {
		regulator_disable(vib->vdd);
		vib->is_on = false;
	}
	mutex_unlock(&vib->lock);
}

static enum hrtimer_restart a9_vibrator_timer(struct hrtimer *timer)
{
	struct a9_vibrator *vib = container_of(timer, struct a9_vibrator, timer);

	vib->want_on = false;
	schedule_work(&vib->work);
	return HRTIMER_NORESTART;
}

static void a9_vibrator_trigger(struct a9_vibrator *vib, bool enable)
{
	hrtimer_cancel(&vib->timer);

	if (enable) {
		vib->want_on = true;
		schedule_work(&vib->work);
		/* 10s hardware safety limit; exact durations come from ledtrig-transient */
		hrtimer_start(&vib->timer, ms_to_ktime(10000), HRTIMER_MODE_REL);
	} else {
		vib->want_on = false;
		schedule_work(&vib->work);
	}
}

static void a9_vibrator_brightness_set(struct led_classdev *cdev,
				       enum led_brightness val)
{
	struct a9_vibrator *vib = container_of(cdev, struct a9_vibrator, cdev);

	a9_vibrator_trigger(vib, val > 0);
}

static int a9_vibrator_probe(struct platform_device *pdev)
{
	struct a9_vibrator *vib;
	int ret;

	vib = devm_kzalloc(&pdev->dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->vdd = devm_regulator_get(&pdev->dev, "vdd");
	if (IS_ERR(vib->vdd))
		return dev_err_probe(&pdev->dev, PTR_ERR(vib->vdd),
				     "failed to get vibrator vdd regulator\n");

	vib->motor_uv = 3300000;
	of_property_read_u32(pdev->dev.of_node, "motor-uv", &vib->motor_uv);

	mutex_init(&vib->lock);
	INIT_WORK(&vib->work, a9_vibrator_work);
	hrtimer_init(&vib->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	vib->timer.function = a9_vibrator_timer;
	vib->duration_ms = 20;

	vib->cdev.name = "vibrator";
	vib->cdev.max_brightness = 1;
	vib->cdev.brightness_set = a9_vibrator_brightness_set;
	/* Do not register custom activate/duration/state here: init.rc sets trigger "transient" */

	platform_set_drvdata(pdev, vib);
	ret = devm_led_classdev_register(&pdev->dev, &vib->cdev);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register vibrator LED class\n");

	return 0;
}

static void a9_vibrator_remove(struct platform_device *pdev)
{
	struct a9_vibrator *vib = platform_get_drvdata(pdev);

	hrtimer_cancel(&vib->timer);
	vib->want_on = false;
	flush_work(&vib->work);
}

static const struct of_device_id a9_vibrator_of_match[] = {
	{ .compatible = "samsung,a9y18-vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_vibrator_of_match);

static struct platform_driver a9_vibrator_driver = {
	.driver = {
		.name = "a9-vibrator",
		.of_match_table = a9_vibrator_of_match,
	},
	.probe = a9_vibrator_probe,
	.remove_new = a9_vibrator_remove,
};
module_platform_driver(a9_vibrator_driver);

MODULE_DESCRIPTION("Samsung A9 (2018) Regulator Vibrator LED Driver");
MODULE_LICENSE("GPL v2");
