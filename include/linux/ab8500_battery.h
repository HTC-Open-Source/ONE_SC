/*
 * Copyright (C) 2007 HTC Incorporated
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
#ifndef _AB8500_BATTERY_H_
#define _AB8500_BATTERY_H_
#include <linux/wrapper_types.h>

#define ADC_VOLTAGE	0x01
#define ADC_CURRENT	0x02
#define ADC_ID		0x04
#define ADC_TEMP	0x08
#define FG_PARAM	0X10 /* HTC_KER_ADD, ken */

/* +++ copy from ds2746_param.h */
/* battery status and charging information*/

struct battery_data{

		BOOL is_prediction;

		INT32 voltage_mV;
		INT32 current_mA;
		INT32 discharge_mA;
		INT32 charge_counter_mAh;
		INT32 temp_01c;
		INT32 last_temp_01c;
		INT32 id_ohm;
		INT32 vref_mv;

		INT32 voltage_adc;
		INT32 current_adc;
		INT32 discharge_adc;
		INT32 charge_counter_adc;
		INT32 temp_adc;
		INT32 last_temp_adc;
		INT32 id_adc;
		INT32 vref_adc;

		INT32 id_index;
		INT32 charge_full_design_mAh;
		INT32 charge_full_real_mAh;
		INT32 dead_voltage_mV;

		INT32 temp_index;
		INT32 temp_check_index;

		INT32 KADC_01p;
		INT32 RP_KADC;
		INT32 RARC_01p;
		INT32 pd_m;
		INT32 MBI; /* HTC_KER_ADD, ken, monitor MBI (capacity) */

		INT32 fst_V;
		INT32 fst_I;
		INT32 fst_T;
		INT32 fst_P;

		INT32 software_charge_counter_mAms;
		INT32 thermal_id;

		INT32 id_volt;
		INT32 temp_volt;
		INT32 temp_ohm;
/*			volt		curr		id		temp
		adc	voltage_adc	current_adc	id_adc		temp_adc
		volt	X		X		id_volt		temp_volt
		ohm	X		X		id_ohm		temp_ohm
		value	voltage_mV	current_mA	id_index	temp_index
*/

		INT32 vbus_ac; /* HTC_KER_ADD, ken, monitor VBUS */
		INT32 vbus_usb; /* HTC_KER_ADD, ken, monitor VBUS */
};

struct protect_flags_type{
		BOOL is_charging_enable_available;
		BOOL is_charging_high_current_avaialble;
		BOOL is_charging_indicator_available;
#if 0
		BOOL is_charging_reverse_protect; /* trigger by CHG_INT */
		BOOL is_battery_dead;
#endif
		BOOL is_temperature_fault;
		BOOL is_disable_temp_protect;
		int (*func_update_charging_protect_flag)(int, int, int, BOOL*, BOOL*, BOOL*);
};
/* --- copy from ds2746_param.h */

/* +++ copy from ds2746_battery.h */
/* power algorithm data structure and config data structure*/

typedef struct _ab8500_func_platform_data ab8500_func_platform_data;

struct poweralg_type {
	int batt_state; /* 0: initial, 1: can get valid battery info, 2: predict */
	int charge_state;
	int capacity_01p;
/*	int last_capacity_01p; */
/*	int fst_discharge_capacity_01p; */
/*	int fst_discharge_acr_mAh; */
	int charging_source;
	int charging_enable;
/*	BOOL is_need_calibrate_at_49p; */
/*	BOOL is_need_calibrate_at_14p; */
/*	BOOL is_charge_over_load; */
	struct battery_data battery;
	struct protect_flags_type protect_flags;
	BOOL is_china_ac_in;
	BOOL is_super_ac;
	BOOL is_cable_in;
#if 0
	BOOL is_voltage_stable;
	BOOL is_software_charger_timeout;
	BOOL is_superchg_software_charger_timeout;
	/*UINT32 state_start_time_ms;*/
	ktime_t start_ktime;
	/*UINT32 last_charger_enable_toggled_time_ms;*/
	BOOL is_need_toggle_charger;
#endif /* 0 */
	ab8500_func_platform_data *pdata;
};

struct poweralg_config_type {
#if 0
	INT32 full_charging_mv;
	INT32 full_charging_ma;
	INT32 full_pending_ma;			/* 0 to disable*/
	INT32 full_charging_timeout_sec;	 /* 0 to disable*/
	INT32 voltage_recharge_mv;  		 /* 0 to disable*/
	INT32 capacity_recharge_p;  		 /* 0 to disable*/
	INT32 voltage_exit_full_mv; 		 /* 0 to disable*/
	INT32 min_taper_current_mv;		 /* 0 to disable*/
	INT32 min_taper_current_ma; 		 /* 0 to disable*/
	INT32 wait_votlage_statble_sec;
	INT32 predict_timeout_sec;
	INT32 polling_time_normal_sec;
	INT32 polling_time_extension1_sec;
	INT32 polling_time_extension2_sec;

	BOOL enable_full_calibration;
	BOOL enable_weight_percentage;
	INT32 software_charger_timeout_sec;  /* 0 to disable*/ /* for china AC */
	INT32 superchg_software_charger_timeout_sec;  /* 0 to disable*/ /* for superchg */
#endif /* 0 */
	INT32 charger_hw_safety_timer_watchdog_sec;  /* 0 to disable*/
/*	INT32 charger_re_enable_timer_sec; */  /* 0 to disable*/ /* for strange TPS65200 issue*/

	BOOL debug_disable_shutdown;
	BOOL debug_disable_temp_protect;
	BOOL debug_disable_hw_timer;
	BOOL debug_always_predict;
	BOOL debug_always_charger_on;
	BOOL debug_enable_fake_percentage; /* Set Fake percentage by writeconfig 6 8000 */
	INT32 full_level;                  /* 0 to disable*/
};

struct _ab8500_func_platform_data {
/*	struct battery_parameter* batt_param; */
/*	int (*func_get_thermal_id)(void); */
/*	int (*func_get_battery_id)(void); */
	void (*func_poweralg_config_init)(struct poweralg_config_type *);
	int (*func_update_charging_protect_flag)(int, int, int, BOOL*, BOOL*, BOOL*);
/*	int r2_kohm; */
};
/* --- copy from ds2746_battery.h */

/* +++ copy from ds2746_param_config.h */
/*========================================================================================

battery parameter defines (depend on board design)

========================================================================================*/

/*========================================================================================

battery formula coef definition, can be re-programable

========================================================================================*/

/* over temperature algorithm*/
#if 0
static INT32 over_high_temp_lock_01c = 600;
static INT32 over_high_temp_release_01c = 570;
static INT32 over_low_temp_lock_01c; /*over_low_temp_lock_01c = 0*/
static INT32 over_low_temp_release_01c = 30;
#endif

/* --- copy from ds2746_param_config.h */

/* +++ copy from ds2746_battery_config.h */
/* #define HTC_BATT_BOARD_NAME "ACE" */

#if 0
static void poweralg_config_init(struct poweralg_config_type *config)
{
#if 0
	config->full_charging_mv = 4110;
	config->full_charging_ma = 50;
	config->full_pending_ma = 0;	/* disabled*/
	config->full_charging_timeout_sec = 60 * 60;
	config->voltage_recharge_mv = 4150;
	config->capacity_recharge_p = 0;
	config->voltage_exit_full_mv = 4100;
	config->min_taper_current_mv = 0; /* disabled */
	config->min_taper_current_ma = 0; /* disabled */
	config->wait_votlage_statble_sec = 1 * 60;
	config->predict_timeout_sec = 10;
	config->polling_time_normal_sec = 30;
	config->polling_time_extension1_sec = 10 * 60;

	config->enable_full_calibration = TRUE;
	config->enable_weight_percentage = TRUE;
	config->software_charger_timeout_sec = 0;	/* disabled*/
	config->superchg_software_charger_timeout_sec = 0;	/* disabled */
#endif
	config->charger_hw_safety_timer_watchdog_sec =  0;	/* disabled */

	config->debug_disable_shutdown = FALSE;
	config->debug_disable_temp_protect = FALSE;
	config->debug_disable_hw_timer = FALSE;
	config->debug_always_predict = FALSE;
#if 0
	config->full_level = 0;
#endif
}

#endif

/* --- copy from ds2746_battery_config.h */

/* +++ copy from htc_battery.h */
struct battery_info_reply {
	u32 batt_id;		/* Battery ID from ADC */
	u32 batt_vol;		/* Battery voltage from ADC */
	s32 batt_temp;		/* Battery Temperature (C) from formula and ADC */
	s32 batt_current;	/* Battery current from ADC */
	u32 level;		/* formula */
	u32 charging_source;	/* 0: no cable, 1:usb, 2:AC */
	u32 charging_enabled;	/* 0: Disable, 1: Enable */
	u32 full_bat;		/* Full capacity of battery (mAh) */
	u32 full_level;		/* Full Level */
	u32 over_vchg;		/* 0:normal, 1:over voltage charger */
	s32 eval_current;	/* System loading current from ADC */
	u32 temp_fault;		/* Battery temperature fault */
	s32 batt_state;		/* 0: initial, 1: can get valid battery info, 2: predict */
	u32 capacity;		/*added for BATT_LEVEL_PATH*/
};
/* --- copy from htc_battery.h */

int ab8500_chargalg_is_disable_temp_protect(void);
extern unsigned htc_get_config(unsigned id);

#endif
