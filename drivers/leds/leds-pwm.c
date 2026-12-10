/*
 * linux/drivers/leds-pwm.c
 *
 * simple PWM based LED control
 *
 * Copyright 2009 Luotao Fu @ Pengutronix (l.fu@pengutronix.de)
 *
 * based on leds-gpio.c by Raphael Assenat <raph@8d.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */
#include <linux/device.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/fb.h>
#include <linux/leds.h>
#include <linux/err.h>
#include <linux/pwm.h>
#include <linux/leds_pwm.h>
#include <linux/slab.h>
#include <video/mcde_display.h> /* for ste platform lcd backlight control */
#include <linux/earlysuspend.h>/* Enable Backlight earlysuspend function */
#include <video/disp_log_prefix_overwrite.h>
#include <linux/delay.h>

struct led_pwm_data {
	struct led_classdev	cdev;
	struct pwm_device	*pwm;
	unsigned int 		active_low;
	unsigned int		lth_brightness;
	unsigned int		frequency_hz;
#ifdef CONFIG_HAS_EARLYSUSPEND
       struct early_suspend early_suspend;
#ifdef CONFIG_HTC_ONMODE_CHARGING
       struct early_suspend onchg_suspend;
#endif
#endif
	unsigned char (*shrink_pwm)(struct led_classdev *, int);

};

u8 led_value = 86;
bool led_saved= false;
static bool is_late_resume = true;

#define BRI_SETTING_MIN                 30
#define BRI_SETTING_DEF                 142
#define BRI_SETTING_MAX                 255
#define BRI_SETTING_ONCHG             120

/* HTC_DISP_START chris_lu modify brightness level for power consumption */
#define AUO_PWM_MIN                     7	/* 2.7% of max pwm  */
#define AUO_PWM_DEFAULT                 103	/* 40% of max pwm  */
#define AUO_PWM_MAX                     255	/* 100% of max pwm  */
/* HTC_DISP_END chris_lu modify brightness level for power consumption */

/*
 *Adjust AUO panel power duty by Power team table
 * */
static unsigned char pyd_td_auo_shrink_pwm(struct led_classdev *led_cdev, int br)
{
	unsigned char shrink_br;

	if (br <= 0) {
		shrink_br = 0;
	} else if (br > 0 && br <= BRI_SETTING_MIN) {
		shrink_br = AUO_PWM_MIN;
	} else if (br > BRI_SETTING_MIN && br <= BRI_SETTING_DEF) {
		shrink_br = (AUO_PWM_MIN + (br - BRI_SETTING_MIN) *
				(AUO_PWM_DEFAULT - AUO_PWM_MIN) /
				(BRI_SETTING_DEF - BRI_SETTING_MIN));
	} else if (br > BRI_SETTING_DEF && br <= BRI_SETTING_MAX) {
		shrink_br = (AUO_PWM_DEFAULT + (br - BRI_SETTING_DEF) *
				(AUO_PWM_MAX - AUO_PWM_DEFAULT) /
				(BRI_SETTING_MAX - BRI_SETTING_DEF));
	} else if (br > BRI_SETTING_MAX)
		shrink_br = AUO_PWM_MAX;
	dev_dbg(led_cdev->dev, "[DISP]brightness orig=%d, transformed=%d\n", br, shrink_br);

	return shrink_br;
}


static unsigned char pootd_lg4573c_shrink_pwm(struct led_classdev *led_cdev, int br)
{
	unsigned char shrink_br;
	unsigned int pwm_min, pwm_default, pwm_max;

	extern enum {
		LG_4573C,
		SHARP_ORISE,
	} lcm_vendor;

	if (lcm_vendor == LG_4573C) {
		pwm_min = 11;
		pwm_default = 166;
		pwm_max = 242;
	} else if (lcm_vendor == SHARP_ORISE) {
		pwm_min = 9;
		pwm_default = 175;
		pwm_max = 255;
	}

	if (br <= 0) {
		shrink_br = 0;
	} else if (br > 0 && br <= BRI_SETTING_MIN) {
		shrink_br = pwm_min;
	} else if (br > BRI_SETTING_MIN && br <= BRI_SETTING_DEF) {
		shrink_br = (pwm_min + (br - BRI_SETTING_MIN) *
				(pwm_default - pwm_min) /
				(BRI_SETTING_DEF - BRI_SETTING_MIN));
	} else if (br > BRI_SETTING_DEF && br <= BRI_SETTING_MAX) {
		shrink_br = (pwm_default + (br - BRI_SETTING_DEF) *
				(pwm_max - pwm_default) /
				(BRI_SETTING_MAX - BRI_SETTING_DEF));
	} else if (br > BRI_SETTING_MAX)
		shrink_br = pwm_max;
	dev_dbg(led_cdev->dev, "[DISP]brightness orig=%d, transformed=%d\n", br, shrink_br);

	return shrink_br;
}

#define SLEEP_DURING_UPDATE_MIN_US (10 * 1000)
#define SLEEP_DURING_UPDATE_MAX_US (12 * 1000)

static void led_pwm_set(struct led_classdev *led_cdev,
	enum led_brightness brightness)
{
	struct led_pwm_data *led_dat =
		container_of(led_cdev, struct led_pwm_data, cdev);

	struct mcde_display_device *mdp = get_mcde_display_device();
	u8 value = (led_dat->shrink_pwm(led_cdev, brightness)) & 0xFF;
	bool did_write = false;

	if ((brightness == BRI_SETTING_ONCHG) && (onchg_enabled == true))
		value = led_value;

	/* STE platform lcd backlight control */
	mutex_lock(&mdp->display_lock);
	if (mdp->enabled) {
		/* HTC_DISP_START chris_lu enable panel dimming except suspend and resume */
		if (!value) {
			/* Disable dimming before suspend */
			u8 led_ctl_val = 0x24;
			mcde_dsi_dcs_write(mdp->chnl_state, DCS_CMD_SET_LED_CTRL, &led_ctl_val, 1);
		}
		/* HTC_DISP_END chris_lu enable panel dimming except suspend and resume */
		did_write = true;
		mcde_dsi_dcs_write(mdp->chnl_state, DCS_CMD_SET_BRI, &value, 1);
		printk("[DISP] led_pwm_set: set brightness to %d\n", value);
	}
	mutex_unlock(&mdp->display_lock);

	if (did_write) {
		/* wait (without holding the lock) for approx one update */
		usleep_range(SLEEP_DURING_UPDATE_MIN_US,
						SLEEP_DURING_UPDATE_MAX_US);
	}

	if (value) led_value = value;
	led_saved = true;
}

#ifdef CONFIG_HAS_EARLYSUSPEND
static void backlight_early_suspend(struct early_suspend *handler)
{
	struct mcde_display_device *dis_dev = NULL;
	u8 wrbuf = 0;

	is_late_resume = false;

	dis_dev = get_mcde_display_device();

	wrbuf = 0;

	mcde_dsi_dcs_write(dis_dev->chnl_state,
			 DCS_CMD_SET_BRI, &wrbuf, 1);

	led_saved= false;
}
static void backlight_late_resume(struct early_suspend *handler)
{
	struct mcde_display_device *mdp = get_mcde_display_device();
	u8 value = led_value;

	if (led_saved) {
		mcde_dsi_dcs_write(mdp->chnl_state, DCS_CMD_SET_BRI, &value, 1);
		printk("[DISP] backlight_late_resume: write back backlight %d\n", led_value);
	}

	is_late_resume = true;
}
#ifdef CONFIG_HTC_ONMODE_CHARGING
static void backlight_onchg_suspend(struct early_suspend *handler)
{
	struct mcde_display_device *mdp = get_mcde_display_device();
	dev_dbg(&mdp->dev, "[BLT] onchg_suspend%s\n", __func__);
	is_late_resume = false;
}
static void backlight_onchg_resume(struct early_suspend *handler)
{
	struct mcde_display_device *mdp = get_mcde_display_device();
	u8 value = led_value;

	if (led_saved) {
		mcde_dsi_dcs_write(mdp->chnl_state, DCS_CMD_SET_BRI, &value, 1);
		printk("[DISP] backlight_onchg_resume: write back backlight %d\n", led_value);
	}

	is_late_resume = true;
	dev_dbg(&mdp->dev, "[BLT] onchg_resume\n");
}
#endif
#endif

static int led_pwm_probe(struct platform_device *pdev)
{
	struct led_pwm_platform_data *pdata = pdev->dev.platform_data;
	struct led_pwm *cur_led;
	struct led_pwm_data *leds_data, *led_dat;
	struct mcde_display_device *dis_dev = NULL;

	int i, ret = 0;

	if (!pdata)
		return -EBUSY;

	dis_dev = get_mcde_display_device();
	led_value = 0xFF;

	leds_data = kzalloc(sizeof(struct led_pwm_data) * pdata->num_leds,
				GFP_KERNEL);
	if (!leds_data)
		return -ENOMEM;

	for (i = 0; i < pdata->num_leds; i++) {
		cur_led = &pdata->leds[i];
		led_dat = &leds_data[i];

		led_dat->pwm = pwm_request(cur_led->pwm_id,
				cur_led->name);
		if (IS_ERR(led_dat->pwm)) {
			dev_err(&pdev->dev, "unable to request PWM %d\n",
					cur_led->pwm_id);
			goto err;
		}

		led_dat->cdev.name = cur_led->name;
		led_dat->cdev.default_trigger = cur_led->default_trigger;
		led_dat->active_low = cur_led->active_low;
		//led_dat->frequency_hz = cur_led->pwm_frequency_hz;

		led_dat->cdev.brightness_set = led_pwm_set;
		led_dat->cdev.brightness = LED_OFF;
		led_dat->cdev.max_brightness = cur_led->max_brightness;
		led_dat->cdev.flags |= LED_CORE_SUSPENDRESUME;

		ret = led_classdev_register(&pdev->dev, &led_dat->cdev);
		if (ret < 0) {
			pwm_free(led_dat->pwm);
			goto err;
		}
#if defined(CONFIG_MACH_PROTOTD)
		led_dat->shrink_pwm = pootd_lg4573c_shrink_pwm;
#else
		led_dat->shrink_pwm = pyd_td_auo_shrink_pwm;
#endif

#ifdef CONFIG_HAS_EARLYSUSPEND
		led_dat->early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN;
		led_dat->early_suspend.suspend =  backlight_early_suspend;
		led_dat->early_suspend.resume = backlight_late_resume;
		register_early_suspend(&led_dat->early_suspend);
#ifdef CONFIG_HTC_ONMODE_CHARGING
		led_dat->onchg_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN;
		led_dat->onchg_suspend.suspend =  backlight_onchg_suspend;
		led_dat->onchg_suspend.resume = backlight_onchg_resume;
		register_onchg_suspend(&led_dat->onchg_suspend);
#endif
#endif
	}

	platform_set_drvdata(pdev, leds_data);

	pr_info("[BLT] %s OK \n", __func__);

	return 0;

err:
	if (i > 0) {
		for (i = i - 1; i >= 0; i--) {
			led_classdev_unregister(&leds_data[i].cdev);
			pwm_free(leds_data[i].pwm);
		}
	}

	kfree(leds_data);

	return ret;
}

static int __devexit led_pwm_remove(struct platform_device *pdev)
{
	int i;
	struct led_pwm_platform_data *pdata = pdev->dev.platform_data;
	struct led_pwm_data *leds_data;

	leds_data = platform_get_drvdata(pdev);

	for (i = 0; i < pdata->num_leds; i++) {
		led_classdev_unregister(&leds_data[i].cdev);
		pwm_free(leds_data[i].pwm);
	}

	kfree(leds_data);

	return 0;
}

static struct platform_driver led_pwm_driver = {
	.probe		= led_pwm_probe,
	.remove		= __devexit_p(led_pwm_remove),
	.driver		= {
		.name	= "leds_pwm",
		.owner	= THIS_MODULE,
	},
};

static int __init led_pwm_init(void)
{
	return platform_driver_register(&led_pwm_driver);
}

static void __exit led_pwm_exit(void)
{
	platform_driver_unregister(&led_pwm_driver);
}

module_init(led_pwm_init);
module_exit(led_pwm_exit);

MODULE_AUTHOR("Luotao Fu <l.fu@pengutronix.de>");
MODULE_DESCRIPTION("PWM LED driver for PXA");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:leds-pwm");
