/* include/linux/i2c/i2c_debug.h
 *
 * Copyright (C) 2007-2008 HTC Corporation.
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

#ifndef I2C_DEBUG_H
#define I2C_DEBUG_H

#include <linux/types.h>
#include <linux/platform_device.h>
#include <linux/i2c.h>

#if defined(CONFIG_I2C_DEBUG)
#include <plat/pincfg.h>
#include <mach/../../pins-db8500.h>
#endif

struct i2c_debug_platform_data {
	uint8_t allocDone;
	int gpio_clk;
	int gpio_data;
	pin_cfg_t *operatingSetting;
	pin_cfg_t *recoverSetting;
	int iLastGoodSR;
	int iLastGoodMCR;
	int iLastGoodRFR;
	int iLastGoodTFR;
};

#endif /* I2C_DEBUG_H */

