/*
 * Bluetooth rfkill power control
 *
 * Copyright (C) 2009 Google, Inc.
 * Copyright (C) 2010 HTC Corporation.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/gpio.h>
#include <linux/rfkill.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
/* GPIO mode change headers*/
#include <plat/pincfg.h>
#include "pins-db8500.h"
#include <plat/gpio-nomadik.h>

#include "board-cp2dcg.h"

/* TODO: should we move GPIO defines to board-cp2dcg.h ?  */
/* BT */
#define CP2DCG_GPIO_BT_UART0_RX         (4)
#define CP2DCG_GPIO_BT_UART0_TX         (5)
#define CP2DCG_GPIO_BT_UART0_CTS        (6)
#define CP2DCG_GPIO_BT_UART0_RTS        (7)
#define CP2DCG_GPIO_BT_RESET            (82)
#define CP2DCG_GPIO_BT_EN               (92)
#define CP2DCG_GPIO_BT_WAKE             (151)
#define CP2DCG_GPIO_BT_HOST_WAKE        (201)

static struct rfkill *bt_rfk;
static const char bt_name[] = "bcm4330";

/* BCM4330 control pins */
static pin_cfg_t cp2dcg_bt_chip_init_pins[] = {
	GPIO82_GPIO    | PIN_OUTPUT_LOW,  /* BT_RESET */
	GPIO92_GPIO    | PIN_OUTPUT_LOW,  /* BT_EN */
	GPIO151_GPIO   | PIN_OUTPUT_LOW,  /* BT_WAKE */
	GPIO201_GPIO   | PIN_INPUT_PULLUP,/* BT_HOST_WAKE */
};

#if 0
/* BT On Uart1 settings */
static pin_cfg_t cp2dcg_bt_on_pins[] = {
	GPIO4_U1_RXD   | PIN_INPUT_PULLUP,
	GPIO5_U1_TXD   | PIN_OUTPUT_HIGH,
	GPIO6_U1_CTSn  | PIN_INPUT_PULLUP,
	GPIO7_U1_RTSn  | PIN_OUTPUT_HIGH,
};

/* BT Off Uart1 settings */
static pin_cfg_t cp2dcg_bt_off_pins[] = {
	GPIO4_GPIO   | PIN_INPUT_PULLUP,
	GPIO5_GPIO   | PIN_OUTPUT_HIGH,
	GPIO6_GPIO   | PIN_INPUT_PULLUP,
	GPIO7_GPIO   | PIN_OUTPUT_HIGH,
};
#endif

static void cp2dcg_config_bt_on(void)
{
	int ret;
	printk(KERN_INFO "[BT]-- PWR ON --\n");

/*
	Don't config UART pin in rfkill driver
	This will make UART tx/rx abnormal
	All pins should config in UART driver
*/
#if 0
	/* Config UART1 pins*/
	nmk_gpio_clocks_enable();
	ret = nmk_config_pins(cp2dcg_bt_on_pins,
			ARRAY_SIZE(cp2dcg_bt_on_pins));
	nmk_gpio_clocks_disable();
	if (ret < 0)
		printk(KERN_ERR "[BT]uart pins_enable failed\n");

	mdelay(10);
#endif
	/* Power up BCM4330 */
	gpio_set_value(CP2DCG_GPIO_BT_EN, 0);
	gpio_set_value(CP2DCG_GPIO_BT_RESET, 0);
	mdelay(10);
	gpio_set_value(CP2DCG_GPIO_BT_EN, 1);
	gpio_set_value(CP2DCG_GPIO_BT_RESET, 1);

	mdelay(2);
}

static void cp2dcg_config_bt_off(void)
{
	int ret;
	printk(KERN_INFO "[BT]-- PWR OFF --\n");

	/* Power off BCM4330 */
	gpio_set_value(CP2DCG_GPIO_BT_EN, 0);
	gpio_set_value(CP2DCG_GPIO_BT_RESET, 0);
	gpio_set_value(CP2DCG_GPIO_BT_WAKE, 1);

#if 0
	mdelay(2);

	/* Config UART1 pins*/
	nmk_gpio_clocks_enable();
	ret = nmk_config_pins(cp2dcg_bt_off_pins,
			ARRAY_SIZE(cp2dcg_bt_off_pins));
	nmk_gpio_clocks_disable();
	if (ret < 0)
		printk(KERN_ERR "[BT]uart pins config failed\n");
#endif
}

static int bluetooth_set_power(void *data, bool state)
{
	if (!state)
		cp2dcg_config_bt_on();
	else
		cp2dcg_config_bt_off();

	return 0;
}

static struct rfkill_ops cp2dcg_rfkill_ops = {
	.set_block = bluetooth_set_power,
};

static int cp2dcg_rfkill_probe(struct platform_device *pdev)
{
	int rc = 0;
	int ret;
	bool default_state = true;  /* off */

    printk(KERN_INFO "[BT]-- cp2dcg_rfkill_probe --\n");

#if 0
	struct wl127x_rfkill_platform_data *pdata = pdev->dev.platform_data;
	rc = gpio_request(pdata->nshutdown_gpio, "wl127x_nshutdown_gpio");
	if (unlikely(rc))
		return rc;

	rc = gpio_direction_output(pdata->nshutdown_gpio, 0);
	if (unlikely(rc))
		return rc;
#endif
	/* Init BT pins */
	nmk_gpio_clocks_enable();
	ret = nmk_config_pins(cp2dcg_bt_chip_init_pins,
			ARRAY_SIZE(cp2dcg_bt_chip_init_pins));
	nmk_gpio_clocks_disable();
	if (ret < 0)
		printk(KERN_ERR "[BT]BT pins config failed\n");

	bt_rfk = rfkill_alloc(bt_name, &pdev->dev, RFKILL_TYPE_BLUETOOTH,
						 &cp2dcg_rfkill_ops, NULL);
	if (!bt_rfk)
		return -ENOMEM;

	rfkill_set_states(bt_rfk, default_state, false);

	/* userspace cannot take exclusive control */
	rc = rfkill_register(bt_rfk);

	if (rc) {
		rfkill_destroy(bt_rfk);
		return rc;
	}
	return 0;
}

static int cp2dcg_rfkill_remove(struct platform_device *pdev)
{
	rfkill_unregister(bt_rfk);
	rfkill_destroy(bt_rfk);
	return 0;
}

static struct platform_driver cp2dcg_rfkill_platform_driver = {
	.probe = cp2dcg_rfkill_probe,
	.remove = cp2dcg_rfkill_remove,
	.driver = {
		   .name = "cp2dcg_rfkill",
		   .owner = THIS_MODULE,
		   },
};

static int __init cp2dcg_rfkill_init(void)
{
	return platform_driver_register(&cp2dcg_rfkill_platform_driver);
}

static void __exit cp2dcg_rfkill_exit(void)
{
	platform_driver_unregister(&cp2dcg_rfkill_platform_driver);
}

module_init(cp2dcg_rfkill_init);
module_exit(cp2dcg_rfkill_exit);

MODULE_ALIAS("platform:cp2dcg");
MODULE_DESCRIPTION("cp2dcg_rfkill");
MODULE_AUTHOR("Htc");
MODULE_LICENSE("GPL");
