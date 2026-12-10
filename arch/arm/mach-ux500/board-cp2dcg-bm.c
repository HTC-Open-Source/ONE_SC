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

#include <linux/power_supply.h>
#include <linux/interrupt.h>
#include <linux/pm2301_charger.h>
#include <linux/mfd/abx500/ab8500-bm.h>
#include <linux/mfd/abx500/ab8500-pwmleds.h>
#include "board-cp2dcg-bm.h"
#include <linux/ab8500_battery.h> /* HTC_KER_ADD ken, porting form FIT#U */

/* HTC_KER_START PoChien : battery log macros */
#include <linux/rtc.h>

#define BATT_LOG(x...) do { \
	struct timespec ts; \
	struct rtc_time tm; \
	getnstimeofday(&ts); \
	rtc_time_to_tm(ts.tv_sec, &tm); \
	printk(KERN_INFO "[BATT] " x); \
	printk(" at %lld (%d-%02d-%02d %02d:%02d:%02d.%09lu UTC)\n", \
	ktime_to_ns(ktime_get()), tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, \
	tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec); \
} while (0)

#define BATT_ERR(x...) do { \
	struct timespec ts; \
	struct rtc_time tm; \
	getnstimeofday(&ts); \
	rtc_time_to_tm(ts.tv_sec, &tm); \
	printk(KERN_ERR "[BATT] err:" x); \
	printk(" at %lld (%d-%02d-%02d %02d:%02d:%02d.%09lu UTC)\n", \
	ktime_to_ns(ktime_get()), tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, \
	tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec); \
} while (0)
/* HTC_KER_END PoChien : battery log macros */

/* HTC_KER_START ken, porting form FIT#U */
static const char *chg_states[] = {
	"DETECT",
	"LOW_STOP",
	"NORMAL",
	"SLOW",
	"LIMITED",
	"HIGH_STOP",
};

static void cp2dcg_poweralg_config_init(struct poweralg_config_type *config)
{
	BATT_LOG("%s() is used", __func__);
#if 0
	config->full_charging_mv = 4110;
	config->full_charging_ma = 100;
	config->full_pending_ma = 0;		/* disabled*/
	config->full_charging_timeout_sec = 60 * 60;
	config->voltage_recharge_mv = 4150;
	config->capacity_recharge_p = 99;
	config->voltage_exit_full_mv = 4000;
	config->min_taper_current_mv = 0;	/* disabled */
	config->min_taper_current_ma = 0;	/* disabled */
	config->wait_votlage_statble_sec = 1 * 60;
	config->predict_timeout_sec = 10;
	config->polling_time_normal_sec = 30;
	config->polling_time_extension1_sec = 45;
	config->polling_time_extension2_sec = 60 * 60;

	config->enable_full_calibration = TRUE;
	config->enable_weight_percentage = TRUE;
	config->software_charger_timeout_sec = 57600; /* 16hr */
	config->superchg_software_charger_timeout_sec = 0;	/* disabled */
#endif
	config->charger_hw_safety_timer_watchdog_sec =  0;	/* disabled */
/*	config->charger_re_enable_timer_sec =  300; */  /* for strange TPS65200 issue*/

	config->debug_disable_shutdown = FALSE;
	config->debug_disable_temp_protect = FALSE;
	config->debug_disable_hw_timer = FALSE;
	config->debug_always_predict = FALSE;
	config->debug_always_charger_on = FALSE;
#if 0
	config->full_level = 0;
#endif
}

static int cp2dcg_update_charging_protect_flag(int ibat_ma, int vbat_mv, int temp_01c, BOOL *chg_allowed, BOOL *hchg_allowed, BOOL *temp_fault)
{
	static int pState = 0;
	int old_pState = pState;
	/* pStates:
		0: initial (temp detection)
		1: temp <= 0 degree c
		2: 0 < temp <= 58 degree c
		3: 45 < temp <= 48 degree c	(not used)
		4: 48 < temp <= 60 degree c	(not used)
		5: 58 < temp
	*/
	enum {
		PSTAT_DETECT = 0,
		PSTAT_LOW_STOP,
		PSTAT_NORMAL,
		PSTAT_SLOW,
		PSTAT_LIMITED,
		PSTAT_HIGH_STOP
	};
	/* generally we assumed that pState implies last temp.
		it won't hold if temp changes faster than sample rate */

	/* step 1. check if change state condition is hit */
	pr_debug("[BATT] %s(i=%d, v=%d, t=%d, %d, %d)\n", __func__, ibat_ma, vbat_mv, temp_01c, *chg_allowed, *hchg_allowed);
	switch (pState) {
	default:
		BATT_ERR("unexpected pState");
	case PSTAT_DETECT:
		if (temp_01c <= 0)
			pState = PSTAT_LOW_STOP;
		if ((0 < temp_01c) && (temp_01c <= 480))
			pState = PSTAT_NORMAL;
		if ((480 < temp_01c) && (temp_01c <= 580))
			pState = PSTAT_SLOW;
#if 0
		if ((480 < temp_01c) && (temp_01c <= 600))
			pState = PSTAT_LIMITED;
#endif
		if (580 < temp_01c)
			pState = PSTAT_HIGH_STOP;
		break;
	case PSTAT_LOW_STOP:
		if (0 < temp_01c)
			pState = PSTAT_NORMAL;
		/* suppose never jump to LIMITED/HIGH_STOP from here */
		break;
	case PSTAT_NORMAL:
		if (temp_01c <= 0)
			pState = PSTAT_LOW_STOP;
		else if (580 < temp_01c)
			pState = PSTAT_HIGH_STOP;
		else if (480 < temp_01c) /* also implies t <= 550 */
			pState = PSTAT_SLOW;
#if 0
		else if (450 < temp_01c)
			pState = PSTAT_SLOW;
#endif
		break;
	case PSTAT_SLOW:
		if (temp_01c < 0)
			pState = PSTAT_LOW_STOP;
		else if (580 < temp_01c)
			pState = PSTAT_HIGH_STOP;
#if 0
		else if (480 < temp_01c)
			pState = PSTAT_LIMITED;
#endif
		else if (temp_01c <= 450)
			pState = PSTAT_NORMAL;
		break;
	case PSTAT_LIMITED:
		if (temp_01c < 0)
			pState = PSTAT_LOW_STOP;
		else if (600 < temp_01c)
			pState = PSTAT_HIGH_STOP;
		else if (temp_01c < 420)
			pState = PSTAT_NORMAL;
		else if (temp_01c < 470)
			pState = PSTAT_SLOW;
		break;
	case PSTAT_HIGH_STOP:
		if (temp_01c <= 550)
			pState = PSTAT_NORMAL;
#if 0
		else if (temp_01c < 470)
			pState = PSTAT_SLOW;
		else if ((temp_01c <= 570) && (vbat_mv <= 3800))
			pState = PSTAT_LIMITED;
#endif
		/* suppose never jump to LOW_STOP from here */
		break;
	}
	if (old_pState != pState)
		BATT_LOG("Protect pState changed from %s to %s", chg_states[old_pState], chg_states[pState]);

	/* step 2. check state protect condition */
	/* chg_allowed = TRUE:only means it's allowed no matter it has charger.
		same as hchg_allowed. */
	switch (pState) {
	default:
	case PSTAT_DETECT:
		BATT_ERR("unexpected pState");
		break;
	case PSTAT_LOW_STOP:
		*chg_allowed = FALSE;
		*hchg_allowed = FALSE;
		break;
	case PSTAT_NORMAL:
		*chg_allowed = TRUE;
		*hchg_allowed = TRUE;
		break;
	case PSTAT_SLOW:	/* 4.2V Charge Full, 4.15V recharge */
		if (4200 < vbat_mv)
			*chg_allowed = FALSE;
		else if (vbat_mv <= 4150)
			*chg_allowed = TRUE;
		*hchg_allowed = FALSE;
		break;
	case PSTAT_LIMITED:	/* 4.1V Charge Full, 3.8V recharge */
		if (PSTAT_LIMITED != old_pState)
			*chg_allowed = TRUE;
		if (4100 < vbat_mv)
			*chg_allowed = FALSE;
		else if (vbat_mv <= 3800)
			*chg_allowed = TRUE;
		*hchg_allowed = FALSE;
		break;
	case PSTAT_HIGH_STOP:
		*chg_allowed = FALSE;
		*hchg_allowed = FALSE;
		break;
	}

	/* update temp_fault */
	if (PSTAT_NORMAL == pState)
		*temp_fault = FALSE;
	else
		*temp_fault = TRUE;

	return pState;
}
/* HTC_KER_END ken, porting form FIT#U */

#ifdef CONFIG_AB8500_BATTERY_THERM_ON_BATCTRL
/*
 * These are the defined batteries that uses a NTC and ID resistor placed
 * inside of the battery pack.
 * Note that the res_to_temp table must be strictly sorted by falling resistance
 * values to work.
 */
static struct res_to_temp temp_tbl_A[] = {
	{-5, 53407},
	{ 0, 48594},
	{ 5, 43804},
	{10, 39188},
	{15, 34870},
	{20, 30933},
	{25, 27422},
	{30, 24347},
	{35, 21694},
	{40, 19431},
	{45, 17517},
	{50, 15908},
	{55, 14561},
	{60, 13437},
	{65, 12500},
};
static struct res_to_temp temp_tbl_B[] = {
	{-5, 165418},
	{ 0, 159024},
	{ 5, 151921},
	{10, 144300},
	{15, 136424},
	{20, 128565},
	{25, 120978},
	{30, 113875},
	{35, 107397},
	{40, 101629},
	{45,  96592},
	{50,  92253},
	{55,  88569},
	{60,  85461},
	{65,  82869},
};
/* Discharge curve for 10mA load for Lowe batteries */
static struct v_to_cap cap_tbl_A[] = {
	{4179,	100},
	{4117,	 95},
	{4073,	 90},
	{4028,	 85},
	{3988,	 80},
	{3956,	 75},
	{3925,	 70},
	{3897,	 65},
	{3869,	 60},
	{3827,	 55},
	{3806,	 50},
	{3791,	 45},
	{3780,	 40},
	{3773,	 35},
	{3766,	 30},
	{3754,	 25},
	{3734,	 20},
	{3695,	 15},
	{3677,	 10},
	{3637,	  5},
	{3251,	  0},
};
static struct v_to_cap cap_tbl_B[] = {
	{4161,	100},
	{4124,	 98},
	{4044,	 90},
	{4003,	 85},
	{3966,	 80},
	{3933,	 75},
	{3888,	 67},
	{3849,	 60},
	{3813,	 55},
	{3787,	 47},
	{3772,	 30},
	{3751,	 25},
	{3718,	 20},
	{3681,	 16},
	{3660,	 14},
	{3589,	 10},
	{3546,	  7},
	{3495,	  4},
	{3404,	  2},
	{3250,	  0},
};
#endif

static struct v_to_cap cap_tbl[] = {
	{4186,	100},
	{4163,	 99},
	{4114,	 95},
	{4068,	 90},
	{3990,	 80},
	{3926,	 70},
	{3898,	 65},
	{3866,	 60},
	{3833,	 55},
	{3812,	 50},
	{3787,	 40},
	{3768,	 30},
	{3747,	 25},
	{3730,	 20},
	{3705,	 15},
	{3699,	 14},
	{3684,	 12},
	{3672,	  9},
	{3657,	  7},
	{3638,	  6},
	{3556,	  4},
	{3424,	  2},
	{3317,	  1},
	{3094,	  0},
};
/* HTC_KER_START, ken, add for cp2 */
static struct v_to_cap cap_tbl_unknown[] = {
	{4169,	100},
	{4062,	 90},
	{3967,	 80},
	{3877,	 70},
	{3805,	 60},
	{3760,	 50},
	{3728,	 40},
	{3698,	 30},
	{3624,	 20},
	{3502,	 10},
	{3130,	  0},
};
static struct v_to_cap cap_tbl_formosa[] = {
	{4280,	100},
	{4203,	 90},
	{4094,	 80},
	{3991,	 70},
	{3900,	 60},
	{3831,	 50},
	{3786,	 40},
	{3759,	 30},
	{3726,	 20},
	{3651,	 10},
	{3224,	  0},
};
static struct v_to_cap cap_tbl_wte[] = {
	{4280,	100},
	{4214,	 90},
	{4100,	 80},
	{4000,	 70},
	{3904,	 60},
	{3839,	 50},
	{3792,	 40},
	{3756,	 30},
	{3695,	 20},
	{3639,	 10},
	{3219,	  0},
};
/* HTC_KER_END */

/*
 * Note that the res_to_temp table must be strictly sorted by falling
 * resistance values to work.
 */
static struct res_to_temp temp_tbl[] = {
	/* HTC_KER_START PoChien : update resistance-to-temperature table by HW's spec */
	/* temp = 1 / (0.003354016 + (ln (resist / 100000) / 4360)) - 273.15 */
	{-20, 1345675},
	{-15, 963975},
	{-10, 699354},
	{-5,  513483},
	{ 0,  381300},
	{ 5,  286190},
	{10,  216992},
	{15,  166113},
	{20,  128328},
	{25,  100000},
	{30,  78569},
	{35,  62216},
	{40,  49635},
	{45,  39881},
	{50,  32261},
	{55,  26266},
	{60,  21517},
	{65,  17732},
	{70,  14694},
	/* HTC_KER_END PoChien : update resistance-to-temperature table by HW's spec */
};

#ifdef CONFIG_AB8500_BATTERY_THERM_ON_BATCTRL
/*
 * Note that the batres_vs_temp table must be strictly sorted by falling
 * temperature values to work.
 */
static struct batres_vs_temp temp_to_batres_tbl[] = {
	{ 40, 120},
	{ 30, 135},
	{ 20, 165},
	{ 10, 230},
	{ 00, 325},
	{-10, 445},
	{-20, 595},
};
#else
/*
 * Note that the batres_vs_temp table must be strictly sorted by falling
 * temperature values to work.
 */
static struct batres_vs_temp temp_to_batres_tbl[] = {
	{ 60, 300},
	{ 30, 300},
	{ 20, 300},
	{ 10, 300},
	{ 00, 300},
	{-10, 300},
	{-20, 300},
};
#endif

/* HTC_KER_START, ken battery algorithm */
static struct batres_vs_temp temp_to_batres_tbl_formosa[] = {
	{ 40, 1285},
	{ 30, 1058},
	{ 20, 818},
	{ 10, 580},
	{ 00, 231},
	{-10, 204},
	{-20, 155},
};
static struct batres_vs_temp temp_to_batres_tbl_wte[] = {
	{ 40, 1065},
	{ 30, 1006},
	{ 20, 862},
	{ 10, 671},
	{ 00, 489},
	{-10, 302},
	{-20, 312},
};
/* HTC_KER_END */

static const struct battery_type bat_type[] = {
	[BATTERY_UNKNOWN] = {
		/* First element always represent the UNKNOWN battery */
		.name = POWER_SUPPLY_TECHNOLOGY_UNKNOWN,
		.resis_high = 0,
		.resis_low = 0,
	#if 0
		.charge_full_design = 612,
	#else /* HTC_KER_START ken, porting form FIT#U */
		.charge_full_design = 1500, 
	#endif /* HTC_KER_END ken, porting form FIT#U */
		.nominal_voltage = 3700,
		.termination_vol = 4050,
		.termination_curr = 200,
		.recharge_cap = 95,
	#if 0
		.normal_cur_lvl = 400,
		.normal_vol_lvl = 4100,
	#else /* HTC_KER_START ken, porting form FIT#U */
		.normal_cur_lvl = 700,
		.normal_vol_lvl = 4200,
	#endif /* HTC_KER_END ken, porting form FIT#U */
		.maint_a_cur_lvl = 400,
		.maint_a_vol_lvl = 4050,
		.maint_a_chg_timer_h = 60,
		.maint_b_cur_lvl = 400,
		.maint_b_vol_lvl = 4000,
		.maint_b_chg_timer_h = 200,
		.low_high_cur_lvl = 300,
		.low_high_vol_lvl = 4000,
		.n_temp_tbl_elements = ARRAY_SIZE(temp_tbl),
		.r_to_t_tbl = temp_tbl,
	#if 0
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl),
		.v_to_cap_tbl = cap_tbl,
	#else /* HTC_KER_START, ken, add for cp2 */
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl_unknown),
		.v_to_cap_tbl = cap_tbl_unknown,
	#endif /* HTC_KER_END */
		.n_batres_tbl_elements = ARRAY_SIZE(temp_to_batres_tbl),
		.batres_tbl = temp_to_batres_tbl,
	},

#ifdef CONFIG_AB8500_BATTERY_THERM_ON_BATCTRL
	{
		.name = POWER_SUPPLY_TECHNOLOGY_LIPO,
		.resis_high = 53407,
		.resis_low = 12500,
		.charge_full_design = 900,
		.nominal_voltage = 3600,
		.termination_vol = 4150,
		.termination_curr = 80,
		.recharge_cap = 95,
		.normal_cur_lvl = 700,
		.normal_vol_lvl = 4200,
		.maint_a_cur_lvl = 600,
		.maint_a_vol_lvl = 4150,
		.maint_a_chg_timer_h = 60,
		.maint_b_cur_lvl = 600,
		.maint_b_vol_lvl = 4100,
		.maint_b_chg_timer_h = 200,
		.low_high_cur_lvl = 300,
		.low_high_vol_lvl = 4000,
		.n_temp_tbl_elements = ARRAY_SIZE(temp_tbl_A),
		.r_to_t_tbl = temp_tbl_A,
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl_A),
		.v_to_cap_tbl = cap_tbl_A,
		.n_batres_tbl_elements = ARRAY_SIZE(temp_to_batres_tbl),
		.batres_tbl = temp_to_batres_tbl,

	},
	{
		.name = POWER_SUPPLY_TECHNOLOGY_LIPO,
		.resis_high = 165418,
		.resis_low = 82869,
		.charge_full_design = 900,
		.nominal_voltage = 3600,
		.termination_vol = 4150,
		.termination_curr = 80,
		.recharge_cap = 95,
		.normal_cur_lvl = 700,
		.normal_vol_lvl = 4200,
		.maint_a_cur_lvl = 600,
		.maint_a_vol_lvl = 4150,
		.maint_a_chg_timer_h = 60,
		.maint_b_cur_lvl = 600,
		.maint_b_vol_lvl = 4100,
		.maint_b_chg_timer_h = 200,
		.low_high_cur_lvl = 300,
		.low_high_vol_lvl = 4000,
		.n_temp_tbl_elements = ARRAY_SIZE(temp_tbl_B),
		.r_to_t_tbl = temp_tbl_B,
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl_B),
		.v_to_cap_tbl = cap_tbl_B,
		.n_batres_tbl_elements = ARRAY_SIZE(temp_to_batres_tbl),
		.batres_tbl = temp_to_batres_tbl,
	},
#else
/*
 * These are the batteries that doesn't have an internal NTC resistor to measure
 * its temperature. The temperature in this case is measure with a NTC placed
 * near the battery but on the PCB.
 */
	{ /* Formosa + Sanyo 1800mAh battery (MBAT_ID av Voltage range 0.21 ~ 0.4V, R=22Kohm) */
		.name = POWER_SUPPLY_TECHNOLOGY_LION,
		.resis_high = 400, /* id_volt_high */
		.resis_low = 210, /* id_volt_low */
		.charge_full_design = 1800,
		.nominal_voltage = 3800,
		.termination_vol = 4250,
		.termination_curr = 50,
		.recharge_cap = 99,
		.normal_cur_lvl = 1000,
		.normal_vol_lvl = 4340,
		.maint_a_cur_lvl = 600,
		.maint_a_vol_lvl = 4150,
		.maint_a_chg_timer_h = 60,
		.maint_b_cur_lvl = 600,
		.maint_b_vol_lvl = 4100,
		.maint_b_chg_timer_h = 200,
		.low_high_cur_lvl = 1000,
		.low_high_vol_lvl = 4200,
		.n_temp_tbl_elements = ARRAY_SIZE(temp_tbl),
		.r_to_t_tbl = temp_tbl,
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl_formosa),
		.v_to_cap_tbl = cap_tbl_formosa,
		.n_batres_tbl_elements = ARRAY_SIZE(temp_to_batres_tbl_formosa),
		.batres_tbl = temp_to_batres_tbl_formosa,
	},
	{ /* WTE + Maxell 1800mAh battery (MBAT_ID av Voltage range 0 ~ 0.21V, R=10Kohm) */
		.name = POWER_SUPPLY_TECHNOLOGY_LION,
		.resis_high = 210, /* id_volt_high */
		.resis_low = 0, /* id_volt_low */
		.charge_full_design = 1800,
		.nominal_voltage = 3800,
		.termination_vol = 4250,
		.termination_curr = 50,
		.recharge_cap = 99,
		.normal_cur_lvl = 1000,
		.normal_vol_lvl = 4340,
		.maint_a_cur_lvl = 600,
		.maint_a_vol_lvl = 4150,
		.maint_a_chg_timer_h = 60,
		.maint_b_cur_lvl = 600,
		.maint_b_vol_lvl = 4100,
		.maint_b_chg_timer_h = 200,
		.low_high_cur_lvl = 1000,
		.low_high_vol_lvl = 4200,
		.n_temp_tbl_elements = ARRAY_SIZE(temp_tbl),
		.r_to_t_tbl = temp_tbl,
		.n_v_cap_tbl_elements = ARRAY_SIZE(cap_tbl_wte),
		.v_to_cap_tbl = cap_tbl_wte,
		.n_batres_tbl_elements = ARRAY_SIZE(temp_to_batres_tbl_wte),
		.batres_tbl = temp_to_batres_tbl_wte,
	},
#endif
};

static char *ab8500_charger_supplied_to[] = {
	"ab8500_chargalg",
	"ab8500_fg",
	"ab8500_btemp",
};

static char *pm2xxx_charger_supplied_to[] = {
	"ab8500_chargalg",
	"ab8500_fg",
	"ab8500_btemp",
};

static char *ab8500_btemp_supplied_to[] = {
	"ab8500_chargalg",
	"ab8500_fg",
};

static char *ab8500_fg_supplied_to[] = {
	"ab8500_chargalg",
	"ab8500_usb",
};

static char *ab8500_chargalg_supplied_to[] = {
	"ab8500_fg",
};

struct ab8500_charger_platform_data ab8500_charger_plat_data = {
	.supplied_to = ab8500_charger_supplied_to,
	.num_supplicants = ARRAY_SIZE(ab8500_charger_supplied_to),
	.autopower_cfg		= false,
	.ac_enabled		= true,
	.usb_enabled		= true,
};

struct ab8500_charger_platform_data ab9540_charger_plat_data = {
	.supplied_to = ab8500_charger_supplied_to,
	.num_supplicants = ARRAY_SIZE(ab8500_charger_supplied_to),
	.autopower_cfg		= false,
	.ac_enabled		= false,
	.usb_enabled		= true,
};

struct pm2xxx_charger_platform_data pm2xxx_charger_plat_data = {
	.supplied_to = pm2xxx_charger_supplied_to,
	.num_supplicants = ARRAY_SIZE(pm2xxx_charger_supplied_to),
	.label		= "pm2301",
	.irq_number	= NOMADIK_GPIO_TO_IRQ(171),
	.irq_type	= IRQF_SHARED | IRQF_NO_SUSPEND,
};

struct ab8500_btemp_platform_data ab8500_btemp_plat_data = {
	.supplied_to = ab8500_btemp_supplied_to,
	.num_supplicants = ARRAY_SIZE(ab8500_btemp_supplied_to),
};

struct ab8500_fg_platform_data ab8500_fg_plat_data = {
	.supplied_to = ab8500_fg_supplied_to,
	.num_supplicants = ARRAY_SIZE(ab8500_fg_supplied_to),
};

struct ab8500_chargalg_platform_data ab8500_chargalg_plat_data = {
	.supplied_to = ab8500_chargalg_supplied_to,
	.num_supplicants = ARRAY_SIZE(ab8500_chargalg_supplied_to),
};

/* HTC_KER_START ken, porting form FIT#U */
ab8500_func_platform_data ab8500_func_plat_data = {
/*	.func_get_thermal_id = get_thermal_id, */
/*	.func_get_battery_id = NULL, */ /* get_battery_id */
	.func_poweralg_config_init = cp2dcg_poweralg_config_init,
	.func_update_charging_protect_flag = cp2dcg_update_charging_protect_flag,
/*	.r2_kohm = 470, */
/*	.batt_param = &pydtd_battery_parameter, */
};
/* HTC_KER_END ken, porting form FIT#U */

static struct ab8500_led_pwm leds_pwm_data[] = {
	[0] = {
		.pwm_id = 1,
		.blink_en = 1,
	},
	[1] = {
		.pwm_id = 2,
		.blink_en = 0,
	},
	[2] = {
		.pwm_id = 3,
		.blink_en = 0,
	},
};

struct ab8500_pwmled_platform_data ab8500_pwmled_plat_data = {
	.num_pwm = 3,
	.leds = leds_pwm_data,
};

static const struct ab8500_bm_capacity_levels cap_levels = {
	.critical	= 2,
	.low		= 10,
	.normal		= 70,
	.high		= 95,
	.full		= 100,
};

static const struct ab8500_fg_parameters fg = {
#ifndef CONFIG_BATT_FAST_UPDATE_ADC_IN_BATTVIEW
	.recovery_sleep_timer = 10,
#else /* HTC_KER_START, ken */
	.recovery_sleep_timer = 2,
#endif /* HTC_KER_END */
	.recovery_total_time = 100,
	.init_timer = 1,
	.init_discard_time = 5,
	.init_total_time = 40,
	.high_curr_time = 60,
#ifndef CONFIG_BATT_FAST_UPDATE_ADC_IN_BATTVIEW
	.accu_charging = 60, //30,
	.accu_high_curr = 60, //30,
#else /* HTC_KER_START, ken */
	.accu_charging = 2,
	.accu_high_curr = 2,
#endif /* HTC_KER_END */
	.high_curr_threshold = 50,
#if 0
	.lowbat_threshold = 3100,
	.battok_falling_th_sel0 = 2860,
	.battok_raising_th_sel1 = 2860,
#else /* HTC_KER_START, ken, for CP2 */
	.lowbat_threshold = 2910, /* HTC_KER_MOD, ken, for CP2 */
	.battok_falling_th_sel0 = 2360, /* if reach it, HW will shutdown device */
	.battok_raising_th_sel1 = 2360, /* if reach it, HW will shutdown device */
#endif /* HTC_KER_END */
	.maint_thres = 95,
	.user_cap_limit = 15,
	.dis_wkup_cc_inttime = CC_INT_TIME_62P5, /* HTC_KER_ADD, ken ste ste patch (62.5 ms) */
	.default_cc_inttime = CC_INT_TIME_250, /* HTC_KER_ADD, ken ste ste patch (62.5 ms) */
};

static const struct ab8500_maxim_parameters maxi_params = {
	.ena_maxi = true,
#ifdef CONFIG_CHARGER_PM2301
	.chg_curr = 3000,
	.wait_cycles = 10,
	.charger_curr_step = 200,
#else
	.chg_curr = 910,
	.wait_cycles = 10,
	.charger_curr_step = 100,
#endif
};

static const struct ab8500_bm_charger_parameters chg = {
	.usb_volt_max		= 5500,
	.usb_curr_max		= 1500,
	.ac_volt_max		= 7500,
	.ac_curr_max		= 1500,
};

struct ab8500_bm_data ab8500_bm_data = {
#if 0
	.temp_under		= 3,
	.temp_low		= 8,
	.temp_high		= 43,
	.temp_over		= 48,
	.main_safety_tmr_h	= 4,
	.temp_interval_chg	= 20,
	.temp_interval_nochg	= 120,
	.usb_safety_tmr_h	= 4,
	.bkup_bat_v		= BUP_VCH_SEL_2P6V,
	.bkup_bat_i		= BUP_ICH_SEL_150UA,
#else /* HTC_KER_START ken, porting form FIT#U */
	.temp_under		= 0,
	.temp_low		= 0,
	.temp_high		= 48,
	.temp_over		= 58,
	.main_safety_tmr_h	= 16,
#ifndef CONFIG_BATT_FAST_UPDATE_ADC_IN_BATTVIEW
	.temp_interval_chg	= 60,
	.temp_interval_nochg	= 60,
#else /* HTC_KER_START, ken */
	.temp_interval_chg	= 2,
	.temp_interval_nochg	= 2,
#endif /* HTC_KER_END */
	.usb_safety_tmr_h	= 16,
	.bkup_bat_v		= BUP_VCH_SEL_2P8V,
	.bkup_bat_i		= BUP_ICH_SEL_50UA,
#endif /* HTC_KER_END ken, porting form FIT#U */
#if 0
	.no_maintenance		= false,
#else /* HTC_KER_START, ken enable recharging state */
	.no_maintenance		= true,
#endif /* HTC_KER_END */
	.capacity_scaling	= false,
#ifdef CONFIG_AB8500_BATTERY_THERM_ON_BATCTRL
	.adc_therm		= ADC_THERM_BATCTRL,
#else
	.adc_therm		= ADC_THERM_BATTEMP,
#endif
#if 0
	.chg_unknown_bat	= false,
#else /* HTC_KER_START ken, porting form FIT#U */
	.chg_unknown_bat	= true,
#endif /* HTC_KER_END ken, porting form FIT#U */
	.enable_overshoot	= false,
	.fg_res			= 100,
	.cap_levels		= &cap_levels,
	.bat_type		= bat_type,
	.n_btypes		= ARRAY_SIZE(bat_type),
	.batt_id		= 0,
#if 0
	.interval_charging	= 5,
        .interval_not_charging  = 120,
#else /* HTC_KER_START ken, modify to fit CP2 */
#ifndef CONFIG_BATT_FAST_UPDATE_ADC_IN_BATTVIEW
	.interval_charging	= 60,
	.interval_not_charging	= 60,
#else /* HTC_KER_START, ken */
	.interval_charging	= 2,
	.interval_not_charging	= 2,
#endif /* HTC_KER_END */
#endif /* HTC_KER_END ken */
	.temp_hysteresis	= 3,
#ifdef CONFIG_CHARGER_PM2301
	.gnd_lift_resistance	= 0,
#else
	.gnd_lift_resistance	= 34,
#endif
	.maxi			= &maxi_params,
	.chg_params		= &chg,
	.fg_params		= &fg,
};

static const struct pm2xxx_bm_charger_parameters pm2xxx_chg = {
	.ac_volt_max		= 7500,
	.ac_curr_max		= 3000,
};

struct pm2xxx_bm_data pm2xxx_bm_data = {
	.enable_overshoot	= false,
	.chg_params		= &pm2xxx_chg,
};
