/* arch/arm/mach-ux500/include/mach/BOARD_HTC.h
 * Copyright (C) 2007-2009 HTC Corporation.
 * Author: Thomas Tsai <thomas_tsai@htc.com>
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */
#ifndef __ASM_ARCH_UX500_BOARD_HTC_H
#define __ASM_ARCH_UX500_BOARD_HTC_H

#include <asm/setup.h> /*KER_ADD Jacky Lin*/
enum {
	KERNEL_FLAG_WATCHDOG_ENABLE = BIT(0),
	KERNEL_FLAG_SERIAL_HSL_ENABLE = BIT(1),
	KERNEL_FLAG_KEEP_CHARG_ON = BIT(2),
	KERNEL_FLAG_APPSBARK = BIT(3),
	KERNEL_FLAG_KMEMLEAK = BIT(4),
	KERNEL_FLAG_LASTIO = BIT(5),
	KERNEL_FLAG_MDM_CHARM_DEBUG = BIT(6),
	KERNEL_FLAG_MSM_SMD_DEBUG = BIT(7),
#ifdef CONFIG_ARCH_MSM8960
	KERNEL_FLAG_PVS_SLOW_CPU = BIT(8),
	KERNEL_FLAG_PVS_NOM_CPU = BIT(9),
	KERNEL_FLAG_PVS_FAST_CPU = BIT(10),
#else
	KERNEL_FLAG_KMEMLEAK_DEBUG = BIT(8),
	KERNEL_FLAG_PRCMU_WD_ST = BIT(9),
	KERNEL_FLAG_RESERVED_10 = BIT(10),
#endif
	KERNEL_FLAG_ENABLE_SSR_MODEM = BIT(11),
	KERNEL_FLAG_ENABLE_SSR_WCNSS = BIT(12),
	KERNEL_FLAG_DISABLE_WAKELOCK = BIT(13),
	KERNEL_FLAG_PA_RECHARG_TEST = BIT(14),
	KERNEL_FLAG_TEST_PWR_SUPPLY = BIT(15),
	KERNEL_FLAG_RIL_DBG_DMUX = BIT(16),
	KERNEL_FLAG_RIL_DBG_RMNET = BIT(17),
	KERNEL_FLAG_RIL_DBG_CMUX = BIT(18),
	KERNEL_FLAG_RIL_DBG_DATA_LPM = BIT(19),
	KERNEL_FLAG_RIL_DBG_CTL = BIT(20),
	KERNEL_FLAG_RIL_DBG_ALDEBUG_LAWDATA = BIT(21),
	KERNEL_FLAG_RIL_DBG_MEMCPY = BIT(22),
	KERNEL_FLAG_RIL_DBG_RPC = BIT(23),
	KERNEL_FLAG_RESERVED_24 = BIT(24),
	KERNEL_FLAG_PM_MONITOR = BIT(25),
	KERNEL_FLAG_ENABLE_FAST_CHARGE = BIT(26),
	KERNEL_FLAG_WAKELOCK_DBG = BIT(27),
	KERNEL_FLAG_COREDUMP = BIT(28),
	KERNEL_FLAG_ENABLE_BMS_CHARGER_LOG = BIT(29),
	KERNEL_FLAG_RPM_DISABLE_WATCHDOG = BIT(30),
	KERNEL_FLAG_GPIO_DUMP = BIT(31),
};

/* common init routines for use by arch/arm/mach-ux500/board-*.c */

/* int __init board_mfg_mode(void); */  /* HTC_KER_MARK, Winster @Conflict definition than in board.h */
int __init parse_tag_smi(const struct tag *tags);
int __init parse_tag_hwid(const struct tag * tags);
int __init parse_tag_skuid(const struct tag * tags);
int parse_tag_engineerid(const struct tag * tags);
void board_get_sku_color_tag(char **);

char *board_serialno(void);
unsigned long get_kernel_flag(void);
unsigned int get_radio_flag(void);

int board_emmc_boot(void);
int modem_own_sd_card(void);
int board_mfg_modem_mode(void);
unsigned htc_get_config(unsigned id);
int ramdump_is_on(void);
void prcmu_panic_system_reset(void);/*KER_ADD Jacky Lin*/
unsigned char * get_htc_smem(void); /* KER_ADD jet xue */

/* HTC_KER_START, footprint debug info */
#if defined(CONFIG_MACH_CP2DCG)
void cp2dcg_debug_info_init(void);
#elif defined(CONFIG_MACH_CP2DTG)
void cp2dtg_debug_info_init(void);
#elif defined(CONFIG_MACH_CP2DUG)
void cp2dug_debug_info_init(void);
#elif defined(CONFIG_MACH_PROTOTD)
void prototd_debug_info_init(void);
#else /* CP2 Common, Should not be here!! */
void cp2_debug_info_init(void);
#endif
/* HTC_KER_END */
extern int cp2_is_evt_xa(void);	/* HTC_KER_ADD, Winster @API for checking PCB ID. */
extern int cp2_is_evt_xb(void);	/* HTC_KER_ADD, Winster @API for checking PCB ID. */

/* HTC_KER_ADD_START, Winster @Get board revision by skuid & pcbid. */
#include <mach/board_revision.h>
extern int cp2_get_board_revision(void);
/* HTC_KER_ADD_END, Winster @Get board revision by skuid & pcbid. */
extern unsigned htc_get_skuid(void);

#endif
