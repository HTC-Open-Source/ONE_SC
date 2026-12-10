/*
 * Copyright (C) ST-Ericsson SA 2011
 *
 * License terms:  GNU General Public License (GPL), version 2
 *
 * U8500 board specific charger and battery initialization parameters.
 *
 * Author: Johan Palsson <johan.palsson@stericsson.com> for ST-Ericsson.
 * Author: Johan Gardsmark <johan.gardsmark@stericsson.com> for ST-Ericsson.
 *
 */

#ifndef __BOARD_CP2DCG_BM_H
#define __BOARD_CP2DCG_BM_H

#include <linux/mfd/abx500/ab8500-bm.h>
#include <linux/ab8500_battery.h> /* HTC_KER_ADD ken, porting form FIT#U */

extern struct ab8500_charger_platform_data ab8500_charger_plat_data;
extern struct ab8500_charger_platform_data ab9540_charger_plat_data;
extern struct ab8500_btemp_platform_data ab8500_btemp_plat_data;
extern struct ab8500_fg_platform_data ab8500_fg_plat_data;
extern struct ab8500_chargalg_platform_data ab8500_chargalg_plat_data;
extern struct ab8500_bm_data ab8500_bm_data;
extern struct ab8500_pwmled_platform_data ab8500_pwmled_plat_data;
extern struct pm2xxx_charger_platform_data pm2xxx_charger_plat_data;
extern struct pm2xxx_bm_data pm2xxx_bm_data;
extern ab8500_func_platform_data ab8500_func_plat_data; /* HTC_KER_ADD ken, porting form FIT#U */

#endif
