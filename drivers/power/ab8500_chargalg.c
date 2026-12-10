/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * Charging algorithm driver for AB8500
 *
 * License Terms: GNU General Public License v2
 * Author: Johan Palsson <johan.palsson@stericsson.com>
 * Author: Karl Komierowski <karl.komierowski@stericsson.com>
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/completion.h>
#include <linux/workqueue.h>
#include <linux/kobject.h>
#include <linux/mfd/ab8500.h>
#include <linux/mfd/abx500/ux500_chargalg.h>
#include <linux/mfd/abx500/ab8500-bm.h>
#include <linux/mfd/abx500/ab8500-gpadc.h>
/* HTC_KER_START ken, porting from FIT#U */
#include <linux/time.h>
#include <linux/rtc.h>
/* HTC_KER_END ken, porting from FIT#U */

/* HTC_KER_START : battery alarm */
#include <linux/android_alarm.h>
#ifdef CONFIG_HAS_EARLYSUSPEND
#include <linux/earlysuspend.h>
#endif
#include <linux/wakelock.h>
/* HTC_KER_END : battery alarm */

/* Watchdog kick interval */
#define CHG_WD_INTERVAL			(60 * HZ)

/* End-of-charge criteria counter */
#define EOC_COND_CNT			10

#define USB_CH_IN_CUR_MAX_LVL_PHONE_CALL	200 /* HTC_KER_ADD, ken, phone_call */

#define to_ab8500_chargalg_device_info(x) container_of((x), \
	struct ab8500_chargalg, chargalg_psy);

#define DRIVER_ZONE			"[BATT]" /* HTC_KER_ADD ken, porting from FIT#U */
#define BATT_40DC_800MA

enum ab8500_chargers {
	NO_CHG,
	AC_CHG,
	USB_CHG,
};

#define CP2_GPIO_MBAT_IN	(96) /* TODO: define MBAT_IN GPIO from config */ /* HTC_KER_ADD, ken */

struct ab8500_chargalg_charger_info {
	enum ab8500_chargers conn_chg;
	enum ab8500_chargers prev_conn_chg;
	enum ab8500_chargers online_chg;
	enum ab8500_chargers prev_online_chg;
	enum ab8500_chargers charger_type;
	bool usb_chg_ok;
	bool ac_chg_ok;
	int usb_volt;
	int usb_curr;
	int ac_volt;
	int ac_curr;
	int usb_vset;
	int usb_iset;
	int ac_vset;
	int ac_iset;
};

struct ab8500_chargalg_suspension_status {
	bool suspended_change;
	bool ac_suspended;
	bool usb_suspended;
};

struct ab8500_chargalg_battery_data {
	int temp;
	int volt;
	int avg_curr;
	int inst_curr;
	int percent;
};

enum ab8500_chargalg_states {
	STATE_HANDHELD_INIT,
	STATE_HANDHELD,
	STATE_CHG_NOT_OK_INIT,
	STATE_CHG_NOT_OK,
	STATE_HW_TEMP_PROTECT_INIT,
	STATE_HW_TEMP_PROTECT,
	STATE_NORMAL_INIT,
	STATE_NORMAL,
	STATE_WAIT_FOR_RECHARGE_INIT,
	STATE_WAIT_FOR_RECHARGE,
	STATE_MAINTENANCE_A_INIT,
	STATE_MAINTENANCE_A,
	STATE_MAINTENANCE_B_INIT,
	STATE_MAINTENANCE_B,
	STATE_TEMP_UNDEROVER_INIT,
	STATE_TEMP_UNDEROVER,
	STATE_TEMP_LOWHIGH_INIT,
	STATE_TEMP_LOWHIGH,
#ifdef BATT_40DC_800MA
	STATE_TEMP_800MA_INIT,
	STATE_TEMP_800MA,
#endif
	STATE_SUSPENDED_INIT,
	STATE_SUSPENDED,
	STATE_OVV_PROTECT_INIT,
	STATE_OVV_PROTECT,
	STATE_SAFETY_TIMER_EXPIRED_INIT,
	STATE_SAFETY_TIMER_EXPIRED,
	STATE_BATT_REMOVED_INIT,
	STATE_BATT_REMOVED,
	STATE_WD_EXPIRED_INIT,
	STATE_WD_EXPIRED,
};

static const char *states[] = {
	"HANDHELD_INIT",
	"HANDHELD",
	"CHG_NOT_OK_INIT",
	"CHG_NOT_OK",
	"HW_TEMP_PROTECT_INIT",
	"HW_TEMP_PROTECT",
	"NORMAL_INIT",
	"NORMAL",
	"WAIT_FOR_RECHARGE_INIT",
	"WAIT_FOR_RECHARGE",
	"MAINTENANCE_A_INIT",
	"MAINTENANCE_A",
	"MAINTENANCE_B_INIT",
	"MAINTENANCE_B",
	"TEMP_UNDEROVER_INIT",
	"TEMP_UNDEROVER",
	"TEMP_LOWHIGH_INIT",
	"TEMP_LOWHIGH",
#ifdef BATT_40DC_800MA
	"TEMP_800MA_INIT",
	"TEMP_800MA",
#endif
	"SUSPENDED_INIT",
	"SUSPENDED",
	"OVV_PROTECT_INIT",
	"OVV_PROTECT",
	"SAFETY_TIMER_EXPIRED_INIT",
	"SAFETY_TIMER_EXPIRED",
	"BATT_REMOVED_INIT",
	"BATT_REMOVED",
	"WD_EXPIRED_INIT",
	"WD_EXPIRED",
};

struct ab8500_chargalg_events {
	bool batt_unknown;
	bool mainextchnotok;
	bool batt_ovv;
	bool batt_rem;
	bool btemp_underover;
	bool btemp_lowhigh;
#ifdef BATT_40DC_800MA
	bool btemp_800mA;
#endif
	bool main_thermal_prot;
	bool usb_thermal_prot;
	bool main_ovv;
	bool vbus_ovv;
	bool usbchargernotok;
	bool safety_timer_expired;
	bool maintenance_timer_expired;
	bool p99_1h_timer_expired; /* HTC_KER_ADD, ken, full condition */
	bool p100_30m_timer_expired; /* HTC_KER_ADD, ken, full condition */
	bool ac_wd_expired;
	bool usb_wd_expired;
	bool ac_cv_active;
	bool usb_cv_active;
	bool vbus_collapsed;
};

/**
 * struct ab8500_charge_curr_maximization - Charger maximization parameters
 * @original_iset:	the non optimized/maximised charger current
 * @current_iset:	the charging current used at this moment
 * @test_delta_i:	the delta between the current we want to charge and the
			current that is really going into the battery
 * @condition_cnt:	number of iterations needed before a new charger current
			is set
 * @max_current:	maximum charger current
 * @wait_cnt:		to avoid too fast current step down in case of charger
 *			voltage collapse, we insert this delay between step
 *			down
 * @level:		tells in how many steps the charging current has been
			increased
 */
struct ab8500_charge_curr_maximization {
	int original_iset;
	int current_iset;
	int test_delta_i;
	int condition_cnt;
	int max_current;
	int wait_cnt;
	u8 level;
};

enum maxim_ret {
	MAXIM_RET_NOACTION,
	MAXIM_RET_CHANGE,
	MAXIM_RET_IBAT_TOO_HIGH,
};

enum maintenance_state {
	MAINT_A,
	MAINT_B,
};

/* HTC_KER_START ken, porting from FIT#U */
/* +++ copy from ds2746_param_config.h */
static INT32 over_high_temp_lock_01c = 600;
static INT32 over_high_temp_release_01c = 570;
static INT32 over_low_temp_lock_01c; /*over_low_temp_lock_01c = 0*/
static INT32 over_low_temp_release_01c = 30;
/* --- copy from ds2746_param_config.h */

/* +++ copy from htc_battery.c */
static int htc_full_level_flag = 0; /* HTC_KER_ADD, ken, full_level */
/* --- copy from htc_battery.c */

static u8 is_init = 0; /* HTC_KER_ADD, ken, fix cp2dcg its#53 */ 

/* HTC_KER_START, ken, prediction mode */
// 0: predict_init, 1: predict_ongoing, 2: predict_done, 3: predict_finish
int predict_flag = 0;
static int predict_cnt = 0;
extern int htc_charger_is_vbus_present(void);
/* HTC_KER_END */

extern void htc_dump_reg(struct device *dev); /* HTC_KER_ADD, ken, to debug charging issue */

/* +++ copy from ds2746_battery_config.h */
/* #define HTC_BATT_BOARD_NAME "ACE" */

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
	config->full_level = 0;
}
/* HTC_KER_END ken, porting from FIT#U */

/**
 * struct ab8500_chargalg - ab8500 Charging algorithm device information
 * @dev:		pointer to the structure device
 * @charge_status:	battery operating status
 * @eoc_cnt:		counter used to determine end-of_charge
 * @maintenance_chg:	indicate if maintenance charge is active
 * @hold_chg:		indicate if hold charge is active
 * @is_pre_eoc_1:	indicate if capacity is 100 before start charging
 * @is_start_chg:	indicate if start charging
 * @is_phone_call:	indicate if phone_call_is_active
 * @maint_state:	indicate what maintenance state we should go to next
 * @t_hyst_norm		temperature hysteresis when the temperature has been
 *			over or under normal limits
 * @t_hyst_lowhigh	temperature hysteresis when the temperature has been
 *			over or under the high or low limits
 * @charge_state:	current state of the charging algorithm
 * @ccm			charging current maximization parameters
 * @chg_info:		information about connected charger types
 * @batt_data:		data of the battery
 * @susp_status:	current charger suspension status
 * @parent:		pointer to the struct ab8500
 * @pdata:		pointer to the ab8500_chargalg platform data
 * @bat:		pointer to the ab8500_bm platform data
 * @chargalg_psy:	structure that holds the battery properties exposed by
 *			the charging algorithm
 * @events:		structure for information about events triggered
 * @chargalg_wq:		work queue for running the charging algorithm
 * @chargalg_periodic_work:	work to run the charging algorithm periodically
 * @chargalg_wd_work:		work to kick the charger watchdog periodically
 * @phone_call_work:		work to set limit current during phone call
 * @chargalg_work:		work to run the charging algorithm instantly
 * @safety_timer:		charging safety timer
 * @maintenance_timer:		maintenance charging timer
 * @p99_1h_timer:		charging timer that 99% for 1 hour then change to full
 * @p100_30m_timer:		EOC charging timer
 * @chargalg_kobject:		structure of type kobject
 */
struct ab8500_chargalg {
	struct device *dev;
	int charge_status;
	int eoc_cnt;
	bool maintenance_chg;
	bool hold_chg; /* HTC_KER_ADD, ken, full condition */
	bool is_pre_eoc_1; /* HTC_KER_ADD, ken, full condition */
	bool is_start_chg; /* HTC_KER_ADD, ken, phone_call */
	bool is_phone_call; /* HTC_KER_ADD, ken, phone_call */
	enum maintenance_state maint_state;
	int t_hyst_norm;
#ifdef BATT_40DC_800MA
	int t_hyst_40;
#endif
	int t_hyst_lowhigh;
	enum ab8500_chargalg_states charge_state;
	struct ab8500_charge_curr_maximization ccm;
	struct ab8500_chargalg_charger_info chg_info;
	struct ab8500_chargalg_battery_data batt_data;
	struct ab8500_chargalg_suspension_status susp_status;
	struct ab8500 *parent;
	struct ab8500_chargalg_platform_data *pdata;
	struct ab8500_bm_data *bat;
	struct power_supply chargalg_psy;
	struct ux500_charger *ac_chg;
	struct ux500_charger *usb_chg;
	struct ab8500_chargalg_events events;
	struct workqueue_struct *chargalg_wq;
	struct delayed_work chargalg_periodic_work;
	struct delayed_work chargalg_wd_work;
	struct delayed_work phone_call_work; /* HTC_KER_ADD, ken, phone_call */
	struct work_struct chargalg_work;
	struct timer_list safety_timer;
	struct timer_list maintenance_timer;
	struct timer_list p99_1h_timer; /* HTC_KER_ADD, ken, full condition */
	struct timer_list p100_30m_timer; /* HTC_KER_ADD, ken, full condition */
	struct kobject chargalg_kobject;
};

/* Main battery properties */
static enum power_supply_property ab8500_chargalg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
};

/* HTC_KER_START ken, porting from FIT#U */
/* +++ porting from ds2746_battery.c */
static struct poweralg_type poweralg = {0};
static struct poweralg_config_type config = {0};
static struct poweralg_config_type debug_config = {0};

/* HTC_KER_START : battery alarm */
static struct alarm ab8500_chargalg_alarm;
static u32 slow_poll = 0;
static ktime_t last_poll;
#ifdef CONFIG_HAS_EARLYSUSPEND
static struct early_suspend batt_alarm_early_suspend;
#endif
struct wake_lock batt_alarm_wake_lock;
/* HTC_KER_END : battery alarm */

/* --- porting from ds2746_battery.c */

struct htc_battery_info {
	int device_id;
	int present;
	unsigned long update_time;

	/* lock to protect the battery info */
	struct mutex lock;

	/* lock held while calling the arm9 to query the battery info */
	struct mutex rpc_lock;
	struct battery_info_reply rep;
#if 0
	int (*func_show_batt_attr)(struct device_attribute *attr, char *buf);
#endif
	int gpio_mbat_in;
	int gpio_mbat_in_trigger_level;
#if 0
	int gpio_usb_id;
	int gpio_mchg_en_n;
	int gpio_iset;
	int guage_driver;
	int m2a_cable_detect;
	int charger;
	int gpio_adp_9v;
	int (*func_battery_charging_ctrl)(enum batt_ctl_t ctl);
#endif
	struct power_supply batt_psy;
};

static struct htc_battery_info htc_batt_info;
static struct ab8500_chargalg *g_di = NULL; /* HTC_KER_ADD, ken */

static bool is_charging_full = false; /* HTC_KER_ADD, ken */

/* HTC dedicated attributes */
static ssize_t htc_battery_show_property(struct device *dev,
					  struct device_attribute *attr,
					  char *buf);
int htc_battery_update_change(struct ab8500_chargalg *di);

extern int htc_charger_is_usb_online(void); /* HTC_KER_ADD, ken, full condition */
extern int htc_charger_is_ac_online(void); /* HTC_KER_ADD, ken, full condition */
extern int htc_ab8500_fg_get_current_percentage(void); /* HTC_KER_ADD, ken, get real percentage */
extern bool htc_battery_is_HV_batt(void); /* HTC_KER_ADD, ken, detect HV battery */
extern int ab8500_fg_get_volt(void); /* HTC_KER_ADD, ken, prediction mode */
extern int ab8500_fg_is_boot_up_VCBI_ready(void); /* HTC_KER_ADD, ken, prediction mode */
extern int htc_ab8500_fg_set_capacity_full(void); /* HTC_KER_ADD, ken, fix the issue that the RARC does not reach 99% */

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

/* HTC_KER_START, ken, full condition */
int htc_battery_get_charging_status(void)
{
	if (!g_di)	return 0;

	return g_di->charge_status;
}
EXPORT_SYMBOL(htc_battery_get_charging_status);
/* HTC_KER_END */

/* HTC_KER_START, ken, full_level */
int htc_battery_get_full_level_flag(void)
{
	return htc_full_level_flag;
}
EXPORT_SYMBOL(htc_battery_get_full_level_flag);
/* HTC_KER_END */

/* HTC_KER_START, ken, flash LED while temperature over 48 dC */
int htc_battery_get_temp(void)
{
	if (!g_di)	return 0;

	return g_di->batt_data.temp;
}
EXPORT_SYMBOL(htc_battery_get_temp);

int htc_battery_get_low_high_temp_event(void)
{
	if (!g_di)	return 0;

	return g_di->events.btemp_lowhigh;
}
EXPORT_SYMBOL(htc_battery_get_low_high_temp_event);
/* HTC_KER_END */

/* +++ porting from ds2746_param.c */
/*========================================================================================

over temperature protection

========================================================================================*/

static BOOL is_over_temp(struct battery_data *battery)
{
	/* stop charging*/
	if (battery->temp_01c < over_low_temp_lock_01c || battery->temp_01c >= over_high_temp_lock_01c)
		return TRUE;

	return FALSE;
}

static BOOL is_not_over_temp(struct battery_data *battery)
{
	/* start charging*/
	if (battery->temp_01c >= over_low_temp_release_01c &&
		battery->temp_01c < over_high_temp_release_01c) {
		return TRUE;
	}

	return FALSE;
}

static void __protect_flags_update(struct battery_data *battery,
	struct protect_flags_type *flags)
{
	/* Flags:
	is_charging_enable_available		- Over temperature, need to stop charging
	is_charging_high_current_avaialble	- Temperature is too high so that we have to slow charge*/

	if (NULL != flags->func_update_charging_protect_flag) {
		flags->func_update_charging_protect_flag(
			battery->current_mA, battery->voltage_mV,
			battery->temp_01c,
			&(flags->is_charging_enable_available),
			&(flags->is_charging_high_current_avaialble),
			&(flags->is_temperature_fault));
	} else {
		if (is_over_temp(battery)) {
			/* Ex: T<0 or T>45 */
			flags->is_charging_enable_available = FALSE;
			flags->is_charging_high_current_avaialble = FALSE;
			flags->is_temperature_fault = TRUE;
		} else if (is_not_over_temp(battery)) {
			/* Ex: T<42 or T>3*/
			flags->is_charging_enable_available = TRUE;
			flags->is_charging_high_current_avaialble = TRUE;
			flags->is_temperature_fault = FALSE;
		}
	}

	/* Flags:
	is_battery_dead	- If battery is dead, show special indicator for it*/
/*	if (battery->voltage_mV < BATTERY_DEAD_VOLTAGE_LEVEL)
		flags->is_battery_dead = TRUE;
	else
		flags->is_battery_dead = FALSE;
*/
}

/*========================================================================================

battery param update, the coef are referenced from power spec

========================================================================================*/

static BOOL __battery_param_udpate(struct battery_data *battery, struct ab8500_chargalg *di)
{
	battery->voltage_mV = di->batt_data.volt;
	battery->current_mA = di->batt_data.inst_curr;

	battery->temp_01c = di->batt_data.temp * 10;

	return TRUE;
}

BOOL battery_param_update(struct battery_data *battery,	struct protect_flags_type *flags, struct ab8500_chargalg *di)
{
	if (!__battery_param_udpate(battery, di))
		return FALSE;
#if 1
	if (flags->is_disable_temp_protect) {
		battery->temp_01c = 250;
		BATT_LOG("fake temp=%d(%x)",
		battery->temp_01c,
		battery->temp_adc);
	}
#endif
	__protect_flags_update(battery, flags);

	return TRUE;
}

void battery_param_init(struct battery_data *battery)
{
	memset(battery, 0, sizeof(battery));
	/* default to 25C unless we can get valid battery temp from adc*/
	battery->temp_01c = 250;
	battery->vbus_ac = 0;  /* HTC_KER_ADD, ken, monitor VBUS */
	battery->vbus_usb = 0;  /* HTC_KER_ADD, ken, monitor VBUS */
}
/* --- porting from ds2746_param.c */

/* +++ porting from ds2746_battery.c */
/* HTC_KER_START, ken, full_level */
/*========================================================================================

	HTC supporting MFG testing member and functions

=========================================================================================*/

static BOOL b_is_charge_off_by_bounding = FALSE;
static void bounding_fullly_charged_level(int upperbd)
{
	static int pingpong = 1;
	int lowerbd;
	int current_level;
	b_is_charge_off_by_bounding = FALSE;
	if (upperbd <= 0)
		return; /* doesn't activated this function */
	lowerbd = upperbd - 5; /* 5% range */

	if (lowerbd < 0)
		lowerbd = 0;
#if 1
	current_level = poweralg.capacity_01p / 10; /*CEILING(X, 10);*/
#else
	current_level = CEILING(poweralg.capacity_01p, 10);
#endif

	if (pingpong == 1 && upperbd <= current_level) {
		printk(DRIVER_ZONE "MFG: lowerbd=%d, upperbd=%d, current=%d, pingpong:1->0 turn off\n", lowerbd, upperbd, current_level);
		b_is_charge_off_by_bounding = TRUE;
		pingpong = 0;
	} else if (pingpong == 0 && lowerbd < current_level) {
		printk(DRIVER_ZONE "MFG: lowerbd=%d, upperbd=%d, current=%d, toward 0, turn off\n", lowerbd, upperbd, current_level);
		b_is_charge_off_by_bounding = TRUE;
	} else if (pingpong == 0 && current_level <= lowerbd) {
		printk(DRIVER_ZONE "MFG: lowerbd=%d, upperbd=%d, current=%d, pingpong:0->1 turn on\n", lowerbd, upperbd, current_level);
		pingpong = 1;
	} else {
		printk(DRIVER_ZONE "MFG: lowerbd=%d, upperbd=%d, current=%d, toward %d, turn on\n", lowerbd, upperbd, current_level, pingpong);
	}

}

static BOOL is_charge_off_by_bounding_condition(void)
{
	return b_is_charge_off_by_bounding;
}
/* HTC_KER_END, ken */

static BOOL is_high_current_charging_avaialable(struct ab8500_chargalg *di)
{
	/* ignore charging control in temp protection disable mode */
	if (!poweralg.protect_flags.is_charging_high_current_avaialble &&
		!poweralg.protect_flags.is_disable_temp_protect)
		return FALSE;

	if (!(di->chg_info.charger_type & AC_CHG))
		return FALSE;

/*	if (poweralg.charge_state == CHARGE_STATE_UNKNOWN)
		return FALSE;
*/
	return TRUE;
}

static BOOL is_super_current_charging_avaialable(void)
{
	if (!poweralg.is_super_ac)
		return FALSE;

	return TRUE;
}

void power_alg_init(struct poweralg_config_type *debug_config)
{
	/*-------------------------------------------------------------
	1. setup default poweralg data*/
	poweralg.batt_state = 0;
	poweralg.charge_state = 0; /* CHARGE_STATE_UNKNOWN; */
	poweralg.capacity_01p = 990;
/*	poweralg.last_capacity_01p = poweralg.capacity_01p; */
/*	poweralg.fst_discharge_capacity_01p = 0; */
/*	poweralg.fst_discharge_acr_mAh = 0; */
/*	poweralg.is_need_calibrate_at_49p = TRUE; */
/*	poweralg.is_need_calibrate_at_14p = TRUE; */
/*	poweralg.is_charge_over_load = FALSE; */
	poweralg.is_cable_in = FALSE;
	poweralg.is_china_ac_in = FALSE;
	poweralg.is_super_ac = FALSE;
/*	poweralg.is_voltage_stable = FALSE; */
/*	poweralg.is_software_charger_timeout = FALSE; */
/*	poweralg.is_superchg_software_charger_timeout = FALSE; */
/*	poweralg.is_need_toggle_charger = FALSE; */
	/*poweralg.last_charger_enable_toggled_time_ms = 0;*/
	/*poweralg.state_start_time_ms = 0;*/
/*	poweralg.start_ktime = ktime_get_real(); */
/*	cable_remove_ktime = ktime_set(0, 0); */

	poweralg.charging_source = 0;
#if 0
	if (get_cable_status() == CONNECT_TYPE_USB) {
		poweralg.is_cable_in = TRUE;
		poweralg.charging_source = CONNECT_TYPE_USB;
		ds2746_charger_control(ENABLE_SLOW_CHG);
	} else if (get_cable_status() == CONNECT_TYPE_AC) {
		poweralg.is_cable_in = TRUE;
		poweralg.is_china_ac_in = TRUE;
		poweralg.charging_source = CONNECT_TYPE_AC;
		ds2746_charger_control(ENABLE_FAST_CHG);
	} else if (get_cable_status() == CONNECT_TYPE_9V_AC) {
		poweralg.is_cable_in = TRUE;
		poweralg.is_china_ac_in = TRUE;
		poweralg.is_super_ac = TRUE;
		poweralg.charging_source = CONNECT_TYPE_9V_AC;
		ds2746_charger_control(ENABLE_SUPER_CHG);
	} else {
		poweralg.charging_source = CONNECT_TYPE_NONE;
		if (!poweralg.protect_flags.is_battery_dead)
			ds2746_charger_control(DISABLE);
	}
#endif /* 0 */
	/*-------------------------------------------------------------
	2. setup default config flags (board dependent)*/
	if (poweralg.pdata && poweralg.pdata->func_poweralg_config_init)
		poweralg.pdata->func_poweralg_config_init(&config);
	else
		poweralg_config_init(&config);

#if 0 /* no use */
	if (htc_get_config(8) & 0x1000) { /* reset charger for enabling over 13hr */
		config.charger_hw_safety_timer_watchdog_sec = 46800;
		pr_info(DRIVER_ZONE "reset charger for enabling over 13hr\n");
	}

	if (htc_get_config(6) & 0x2000) { /* BIT13 */
		config.debug_always_charger_on = TRUE;
		pr_info(DRIVER_ZONE "Always enable charger for PA test\n");
	}
#endif

	if (debug_config) {
		config.debug_disable_shutdown = debug_config->debug_disable_shutdown;
		config.debug_disable_temp_protect = debug_config->debug_disable_temp_protect;
		config.debug_disable_hw_timer = debug_config->debug_disable_hw_timer;
		config.debug_always_predict = debug_config->debug_always_predict;

		/* writeconfig 6 4
		a. Disable temperature protection
		b. Disable 16 safety timer
		c. Disable fully charging termination */
		if (config.debug_disable_temp_protect != 0) {
			/* reset charger for enabling over 13hr */
			config.charger_hw_safety_timer_watchdog_sec = 46800;
			BATT_LOG("reset charger for enabling over 13hr");

			config.debug_always_charger_on = TRUE;
			BATT_LOG("Always enable charger for PA test");
		}
	}

	/* if ( BAHW_IsTestMode() )
	{
		config.debug_disable_shutdown = TRUE;
		config.debug_disable_temp_protect = TRUE;
		config.debug_disable_hw_timer = TRUE;
	}*/

	/*-------------------------------------------------------------
	3. setup default protect flags*/
	poweralg.protect_flags.is_charging_enable_available = TRUE;
	/*poweralg.protect_flags.is_battery_dead = FALSE;*/
	poweralg.protect_flags.is_charging_high_current_avaialble = FALSE;
	poweralg.protect_flags.is_temperature_fault = FALSE;
	poweralg.protect_flags.is_disable_temp_protect = config.debug_disable_temp_protect;
#if 0
	poweralg.protect_flags.is_charging_reverse_protect = FALSE;
	poweralg.protect_flags.func_update_charging_protect_flag = NULL;
#endif /* 0 */

	/*-------------------------------------------------------------
	4. setup default battery structure*/
	battery_param_init(&poweralg.battery);

	/*pr_info(DRIVER_ZONE "power alg inited with board name <%s>\n", HTC_BATT_BOARD_NAME);*/
}

/* Set Fake temperature by writeconfig 6 4 */
static int __init ab8500_fake_temp_setup(char *str)
{
	if (!strcmp(str, "true"))
		debug_config.debug_disable_temp_protect = TRUE;
	else
		debug_config.debug_disable_temp_protect = FALSE;
	return 1;
}
__setup("battery_fake_temp=", ab8500_fake_temp_setup);

/* Set Fake percentage by writeconfig 6 8000 */
static int __init ab8500_fake_percentage_setup(char *str)
{
	if (!strcmp(str, "true"))
		debug_config.debug_enable_fake_percentage = TRUE;
	else
		debug_config.debug_enable_fake_percentage = FALSE;
	return 1;
}
__setup("battery_fake_percentage=", ab8500_fake_percentage_setup);

/* HTC_KER_START : battery alarm */
static void ab8500_chargalg_program_alarm(int seconds)
{
	ktime_t low_interval = ktime_set(seconds, 0);
	ktime_t slack = ktime_set(1, 0);
	ktime_t next;

	last_poll = alarm_get_elapsed_realtime();
	next = ktime_add(last_poll, low_interval);

	alarm_start_range(&ab8500_chargalg_alarm, next, ktime_add(next, slack));

	printk(DRIVER_ZONE "chargalg_program_alarm: last_poll=%lld + %d s = %lld\n",
		ktime_to_ns(last_poll), seconds, ktime_to_ns(next));

}

static void ab8500_chargalg_battery_alarm(struct alarm *alarm)
{
	if (slow_poll) {
		if (poweralg.charging_source == 0/*CONNECT_TYPE_NONE*/) {
			BATT_LOG("Battery Alarm!");
			/* Make sure the update of batt info can be done before suspend */
			wake_lock_timeout(&batt_alarm_wake_lock, 5 * HZ);
		}

		/* At most one extra alarm after ab8500_chargalg_late_resume() */
		ab8500_chargalg_program_alarm(
			(g_di->batt_data.percent <= 5) ?
			600/*(config.polling_time_extension1_sec)*/ :
			3600/*(config.polling_time_extension2_sec)*/ );
	}
}
/* HTC_KER_END : battery alarm */

/* --- porting from ds2746_battery.c */

/**
 * ab8500_chargalg_is_disable_temp_protect()
 *
 * This function is called by ab8500_btemp.c to get the flag
 */
int ab8500_chargalg_is_disable_temp_protect(void)
{
	return debug_config.debug_disable_temp_protect;
}
/* HTC_KER_END ken, porting from FIT#U */

/**
 * ab8500_chargalg_safety_timer_expired() - Expiration of the safety timer
 * @data:	pointer to the ab8500_chargalg structure
 *
 * This function gets called when the safety timer for the charger
 * expires
 */
static void ab8500_chargalg_safety_timer_expired(unsigned long data)
{
	struct ab8500_chargalg *di = (struct ab8500_chargalg *) data;
	BATT_ERR("Safety timer expired");
	di->events.safety_timer_expired = true;

	/* Trigger execution of the algorithm instantly */
	queue_work(di->chargalg_wq, &di->chargalg_work);
}

/**
 * ab8500_chargalg_maintenance_timer_expired() - Expiration of
 * the maintenance timer
 * @i:		pointer to the ab8500_chargalg structure
 *
 * This function gets called when the maintenence timer
 * expires
 */
static void ab8500_chargalg_maintenance_timer_expired(unsigned long data)
{

	struct ab8500_chargalg *di = (struct ab8500_chargalg *) data;
	BATT_LOG("Maintenance timer expired");
	di->events.maintenance_timer_expired = true;

	/* Trigger execution of the algorithm instantly */
	queue_work(di->chargalg_wq, &di->chargalg_work);
}

/* HTC_KER_START, ken, full condition */
/**
 * ab8500_chargalg_p99_1h_timer_expired() - Expiration of the p99_1h timer
 * @data:	pointer to the ab8500_chargalg structure
 *
 * This function gets called when the p99_1h timer for the charger
 * expires
 */
static void ab8500_chargalg_p99_1h_timer_expired(unsigned long data)
{
	struct ab8500_chargalg *di = (struct ab8500_chargalg *) data;

	BATT_LOG("p99_1h_timer_expired");

	di->events.p99_1h_timer_expired = true;

	/* Trigger execution of the algorithm instantly */
	queue_work(di->chargalg_wq, &di->chargalg_work);
}

/**
 * ab8500_chargalg_p100_30m_timer_expired() - Expiration of the p100_30m timer
 * @data:	pointer to the ab8500_chargalg structure
 *
 * This function gets called when the p100_30m timer for the charger
 * expires
 */
static void ab8500_chargalg_p100_30m_timer_expired(unsigned long data)
{
	struct ab8500_chargalg *di = (struct ab8500_chargalg *) data;

	BATT_LOG("p100_30m_timer_expired");

	di->events.p100_30m_timer_expired = true;

	/* Trigger execution of the algorithm instantly */
	queue_work(di->chargalg_wq, &di->chargalg_work);
}
/* HTC_KER_END */

/**
 * ab8500_chargalg_state_to() - Change charge state
 * @di:		pointer to the ab8500_chargalg structure
 *
 * This function gets called when a charge state change should occur
 */
static void ab8500_chargalg_state_to(struct ab8500_chargalg *di,
	enum ab8500_chargalg_states state)
{
	BATT_LOG(
		"State changed: %s (From state: [%d] %s =to=> [%d] %s )",
		di->charge_state == state ? "NO" : "YES",
		di->charge_state,
		states[di->charge_state],
		state,
		states[state]);

	di->charge_state = state;
}

/**
 * ab8500_chargalg_check_charger_connection() - Check charger connection change
 * @di:		pointer to the ab8500_chargalg structure
 *
 * This function will check if there is a change in the charger connection
 * and change charge state accordingly. AC has precedence over USB.
 */
static int ab8500_chargalg_check_charger_connection(struct ab8500_chargalg *di)
{
	if (di->chg_info.conn_chg != di->chg_info.prev_conn_chg ||
		di->susp_status.suspended_change) {
		/*
		 * Charger state changed or suspension
		 * has changed since last update
		 */
		if ((di->chg_info.conn_chg & AC_CHG) &&
			!di->susp_status.ac_suspended) {
			BATT_LOG("Charging source is AC");
			if (di->chg_info.charger_type != AC_CHG) {
				di->chg_info.charger_type = AC_CHG;
				ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
			}
		} else if ((di->chg_info.conn_chg & USB_CHG) &&
			!di->susp_status.usb_suspended) {
			BATT_LOG("Charging source is USB");
			di->chg_info.charger_type = USB_CHG;
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		} else if (di->chg_info.conn_chg &&
			(di->susp_status.ac_suspended ||
			di->susp_status.usb_suspended)) {
			BATT_LOG("Charging is suspended");
			di->chg_info.charger_type = NO_CHG;
			ab8500_chargalg_state_to(di, STATE_SUSPENDED_INIT);
		} else {
			BATT_LOG("Charging source is OFF");
			di->chg_info.charger_type = NO_CHG;
			ab8500_chargalg_state_to(di, STATE_HANDHELD_INIT);
		}
		di->chg_info.prev_conn_chg = di->chg_info.conn_chg;
		di->susp_status.suspended_change = false;
	}
	return di->chg_info.conn_chg;
}

/**
 * ab8500_chargalg_start_safety_timer() - Start charging safety timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The safety timer is used to avoid overcharging of old or bad batteries.
 * There are different timers for AC and USB
 */
static void ab8500_chargalg_start_safety_timer(struct ab8500_chargalg *di)
{
	unsigned long timer_expiration = 0;

	switch (di->chg_info.charger_type) {
	case AC_CHG:
		timer_expiration =
		round_jiffies(jiffies +
			(di->bat->main_safety_tmr_h * 3600 * HZ));
		break;

	case USB_CHG:
		timer_expiration =
		round_jiffies(jiffies +
			(di->bat->usb_safety_tmr_h * 3600 * HZ));
		break;

	default:
		BATT_ERR("Unknown charger to charge from");
		break;
	}

	di->events.safety_timer_expired = false;
	di->safety_timer.expires = timer_expiration;
	if (!timer_pending(&di->safety_timer))
		add_timer(&di->safety_timer);
	else
		mod_timer(&di->safety_timer, timer_expiration);
}

/**
 * ab8500_chargalg_stop_safety_timer() - Stop charging safety timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The safety timer is stopped whenever the NORMAL state is exited
 */
static void ab8500_chargalg_stop_safety_timer(struct ab8500_chargalg *di)
{
	di->events.safety_timer_expired = false;
	if (timer_pending(&di->safety_timer))
		del_timer(&di->safety_timer);
}

/**
 * ab8500_chargalg_start_maintenance_timer() - Start charging maintenance timer
 * @di:		pointer to the ab8500_chargalg structure
 * @duration:	duration of ther maintenance timer in hours
 *
 * The maintenance timer is used to maintain the charge in the battery once
 * the battery is considered full. These timers are chosen to match the
 * discharge curve of the battery
 */
static void ab8500_chargalg_start_maintenance_timer(struct ab8500_chargalg *di,
	int duration)
{
	unsigned long timer_expiration;

	/* Convert from hours to jiffies */
	timer_expiration = round_jiffies(jiffies + (duration * 3600 * HZ));

	di->events.maintenance_timer_expired = false;
	di->maintenance_timer.expires = timer_expiration;
	if (!timer_pending(&di->maintenance_timer))
		add_timer(&di->maintenance_timer);
	else
		mod_timer(&di->maintenance_timer, timer_expiration);
}

/**
 * ab8500_chargalg_stop_maintenance_timer() - Stop maintenance timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The maintenance timer is stopped whenever maintenance ends or when another
 * state is entered
 */
static void ab8500_chargalg_stop_maintenance_timer(struct ab8500_chargalg *di)
{
	di->events.maintenance_timer_expired = false;
	del_timer(&di->maintenance_timer);
}

/* HTC_KER_START, ken, full condition */
/**
 * ab8500_chargalg_start_p99_1h_timer() - Start 99 percent for 1 hour charging timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * If the percent is 99, keep to charging for 1 hour, and then force to set 100 percent
 */
static void ab8500_chargalg_start_p99_1h_timer(struct ab8500_chargalg *di)
{
	unsigned long timer_expiration = 0;

	BATT_LOG("start_p99_1h_timer");

	timer_expiration =
		round_jiffies(jiffies + 3600 * HZ);

	di->events.p99_1h_timer_expired = false;
	di->p99_1h_timer.expires = timer_expiration;
	// if (!timer_pending(&di->p99_1h_timer))
		add_timer(&di->p99_1h_timer);
	// else
	//	mod_timer(&di->p99_1h_timer, timer_expiration);
}

/**
 * ab8500_chargalg_stop_p99_1h_timer() - Stop 99 percent for 1 hour charging timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The p99_1h timer is stopped whenever the NORMAL state is exited
 */
static void ab8500_chargalg_stop_p99_1h_timer(struct ab8500_chargalg *di)
{
//	BATT_LOG("stop_p99_1h_timer");

	di->events.p99_1h_timer_expired = false;
	if (timer_pending(&di->p99_1h_timer))
		del_timer(&di->p99_1h_timer);
}

/**
 * ab8500_chargalg_start_p100_30m_timer() - Start 100 percent for 30 mins charging timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * If the percent is 100,  keep to charging for 1 hour and then EOC
 */
static void ab8500_chargalg_start_p100_30m_timer(struct ab8500_chargalg *di)
{
	unsigned long timer_expiration = 0;

	BATT_LOG("start_p100_30m_timer");

	timer_expiration =
		round_jiffies(jiffies + 1800 * HZ);

	di->events.p100_30m_timer_expired = false;
	di->p100_30m_timer.expires = timer_expiration;
	// if (!timer_pending(&di->p100_30m_timer))
		add_timer(&di->p100_30m_timer);
	// else
	//	mod_timer(&di->p100_30m_timer, timer_expiration);
}

/**
 * ab8500_chargalg_stop_p100_30m_timer() - Stop 100 percent for 30 mins charging timer
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The p100_30m timer is stopped whenever the NORMAL state is exited
 */
static void ab8500_chargalg_stop_p100_30m_timer(struct ab8500_chargalg *di)
{
//	BATT_LOG("stop_p100_30m_timer");

	di->events.p100_30m_timer_expired = false;
	if (timer_pending(&di->p100_30m_timer))
		del_timer(&di->p100_30m_timer);
}
/* HTC_KER_END */

/**
 * ab8500_chargalg_kick_watchdog() - Kick charger watchdog
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The charger watchdog have to be kicked periodically whenever the charger is
 * on, else the ABB will reset the system
 */
static int ab8500_chargalg_kick_watchdog(struct ab8500_chargalg *di)
{
	/* Check if charger exists and kick watchdog if charging */
	if (di->ac_chg && di->ac_chg->ops.kick_wd &&
			di->chg_info.online_chg & AC_CHG) {
		/*
		 * If AB charger watchdog expired, pm2xxx charging
		 * gets disabled. To be safe, kick both AB charger watchdog
		 * and pm2xxx watchdog.
		 */
		if (di->ac_chg->external &&
				di->usb_chg && di->usb_chg->ops.kick_wd)
			di->usb_chg->ops.kick_wd(di->usb_chg);

		return di->ac_chg->ops.kick_wd(di->ac_chg);
	}
	else if (di->usb_chg && di->usb_chg->ops.kick_wd &&
			di->chg_info.online_chg & USB_CHG)
		return di->usb_chg->ops.kick_wd(di->usb_chg);

	return -ENXIO;
}

/**
 * ab8500_chargalg_ac_en() - Turn on/off the AC charger
 * @di:		pointer to the ab8500_chargalg structure
 * @enable:	charger on/off
 * @vset:	requested charger output voltage
 * @iset:	requested charger output current
 *
 * The AC charger will be turned on/off with the requested charge voltage and
 * current
 */
static int ab8500_chargalg_ac_en(struct ab8500_chargalg *di, int enable,
	int vset, int iset)
{
	if (!di->ac_chg || !di->ac_chg->ops.enable)
		return -ENXIO;

	/* HTC_KER_START ken, porting from FIT#U */
	if (enable) {
		if (is_high_current_charging_avaialable(di)) {
			if (is_super_current_charging_avaialable()) {
				vset = 4200; iset = 900; /* ENABLE_SUPER_CHG */
			} else {
				vset = 4200; iset = 900; /* ENABLE_FAST_CHG */
			}
		} else {
			vset = 4200; iset = 500; /* ENABLE_SLOW_CHG */
		}
		BATT_LOG(
			"AC parameters: Vset %d, Ich %d", vset, iset);
	}
	/* HTC_KER_END ken, porting from FIT#U */

	/* Select maximum of what both the charger and the battery supports */
	if (di->ac_chg->max_out_volt)
		vset = min(vset, di->ac_chg->max_out_volt);
	if (di->ac_chg->max_out_curr)
		iset = min(iset, di->ac_chg->max_out_curr);

	di->chg_info.ac_iset = iset;
	di->chg_info.ac_vset = vset;

	return di->ac_chg->ops.enable(di->ac_chg, enable, vset, iset);
}

/**
 * ab8500_chargalg_usb_en() - Turn on/off the USB charger
 * @di:		pointer to the ab8500_chargalg structure
 * @enable:	charger on/off
 * @vset:	requested charger output voltage
 * @iset:	requested charger output current
 *
 * The USB charger will be turned on/off with the requested charge voltage and
 * current
 */
static int ab8500_chargalg_usb_en(struct ab8500_chargalg *di, int enable,
	int vset, int iset)
{
	if (!di->usb_chg || !di->usb_chg->ops.enable)
		return -ENXIO;

#if 0
	/* HTC_KER_START ken, porting from FIT#U */
	if (enable) {
		if (is_high_current_charging_avaialable(di)) {
			if (is_super_current_charging_avaialable()) {
				vset = 4200; iset = 900; /* ENABLE_SUPER_CHG */
			} else {
				vset = 4200; iset = 900; /* ENABLE_FAST_CHG */
			}
		} else {
			vset = 4200; iset = 500; /* ENABLE_SLOW_CHG */
		}
		BATT_LOG(
			"USB parameters: Vset %d, Ich %d", vset, iset);
	}
	/* HTC_KER_END ken, porting from FIT#U */
#endif

	/* Select maximum of what both the charger and the battery supports */
	if (di->usb_chg->max_out_volt)
		vset = min(vset, di->usb_chg->max_out_volt);
	if (di->usb_chg->max_out_curr)
		iset = min(iset, di->usb_chg->max_out_curr);

	di->chg_info.usb_iset = iset;
	di->chg_info.usb_vset = vset;

	return di->usb_chg->ops.enable(di->usb_chg, enable, vset, iset);
}

/**
 * ab8500_chargalg_update_chg_curr() - Update charger current
 * @di:		pointer to the ab8500_chargalg structure
 * @iset:	requested charger output current
 *
 * The charger output current will be updated for the charger
 * that is currently in use
 */
static int ab8500_chargalg_update_chg_curr(struct ab8500_chargalg *di,
		int iset)
{
	/* Check if charger exists and update current if charging */
	if (di->ac_chg && di->ac_chg->ops.update_curr &&
			di->chg_info.charger_type & AC_CHG) {
		/*
		 * Select maximum of what both the charger
		 * and the battery supports
		 */
		if (di->ac_chg->max_out_curr)
			iset = min(iset, di->ac_chg->max_out_curr);

		di->chg_info.ac_iset = iset;

		return di->ac_chg->ops.update_curr(di->ac_chg, iset);
	} else if (di->usb_chg && di->usb_chg->ops.update_curr &&
			di->chg_info.charger_type & USB_CHG) {
		/*
		 * Select maximum of what both the charger
		 * and the battery supports
		 */
		if (di->usb_chg->max_out_curr)
			iset = min(iset, di->usb_chg->max_out_curr);

		di->chg_info.usb_iset = iset;

		return di->usb_chg->ops.update_curr(di->usb_chg, iset);
	}

	return -ENXIO;
}

/**
 * ab8500_chargalg_stop_charging() - Stop charging
 * @di:		pointer to the ab8500_chargalg structure
 *
 * This function is called from any state where charging should be stopped.
 * All charging is disabled and all status parameters and timers are changed
 * accordingly
 */
static void ab8500_chargalg_stop_charging(struct ab8500_chargalg *di)
{
	ab8500_chargalg_ac_en(di, false, 0, 0);
	ab8500_chargalg_usb_en(di, false, 0, 0);
	ab8500_chargalg_stop_safety_timer(di);
	ab8500_chargalg_stop_maintenance_timer(di);
	ab8500_chargalg_stop_p99_1h_timer(di); /* HTC_KER_ADD, ken, full condition */
	ab8500_chargalg_stop_p100_30m_timer(di); /* HTC_KER_ADD, ken, full condition */
#if 0
	di->charge_status = POWER_SUPPLY_STATUS_NOT_CHARGING;
#else /* HTC_KER_START, ken, modify charge_status to fit HTC behavior */
	di->charge_status = POWER_SUPPLY_STATUS_DISCHARGING;
#endif /* HTC_KER_END */
	di->maintenance_chg = false;
	di->hold_chg = false; /* HTC_KER_ADD, ken, full condition */
	di->is_pre_eoc_1 = false; /* HTC_KER_ADD, ken, full condition */
	di->is_start_chg = false; /* HTC_KER_ADD, ken, phone_call */
	cancel_delayed_work(&di->chargalg_wd_work);
	cancel_delayed_work(&di->phone_call_work); /* HTC_KER_ADD, ken, phone_call */
	power_supply_changed(&di->chargalg_psy);
}

/**
 * ab8500_chargalg_hold_charging() - Pauses charging
 * @di:		pointer to the ab8500_chargalg structure
 *
 * This function is called in the case where maintenance charging has been
 * disabled and instead a battery voltage mode is entered to check when the
 * battery voltage has reached a certain recharge voltage
 */
static void ab8500_chargalg_hold_charging(struct ab8500_chargalg *di)
{
	ab8500_chargalg_ac_en(di, false, 0, 0);
	ab8500_chargalg_usb_en(di, false, 0, 0);
	ab8500_chargalg_stop_safety_timer(di);
	ab8500_chargalg_stop_maintenance_timer(di);
	ab8500_chargalg_stop_p99_1h_timer(di); /* HTC_KER_ADD, ken, full condition */
	ab8500_chargalg_stop_p100_30m_timer(di); /* HTC_KER_ADD, ken, full condition */
	di->maintenance_chg = false;
	di->hold_chg = true; /* HTC_KER_ADD, ken, full condition */
	di->is_pre_eoc_1 = false; /* HTC_KER_ADD, ken, full condition */
	di->is_start_chg = false; /* HTC_KER_ADD, ken, phone_call */
	cancel_delayed_work(&di->chargalg_wd_work);
	cancel_delayed_work(&di->phone_call_work); /* HTC_KER_ADD, ken, phone_call */
}

/**
 * ab8500_chargalg_start_charging() - Start the charger
 * @di:		pointer to the ab8500_chargalg structure
 * @vset:	requested charger output voltage
 * @iset:	requested charger output current
 *
 * A charger will be enabled depending on the requested charger type that was
 * detected previously.
 */
static void ab8500_chargalg_start_charging(struct ab8500_chargalg *di,
	int vset, int iset)
{
	bool start_chargalg_wd = true;

	di->is_start_chg = true; /* HTC_KER_ADD, ken, phone_call */

	switch (di->chg_info.charger_type) {
#if 0
	case AC_CHG:
		pr_info(DRIVER_ZONE 
			"AC parameters: Vset %d, Ich %d\n", vset, iset);
		ab8500_chargalg_usb_en(di, false, 0, 0);
		ab8500_chargalg_ac_en(di, true, vset, iset);
		break;

	case USB_CHG:
		pr_info(DRIVER_ZONE 
			"USB parameters: Vset %d, Ich %d\n", vset, iset);
		ab8500_chargalg_ac_en(di, false, 0, 0);
		ab8500_chargalg_usb_en(di, true, vset, iset);
		break;
#else /* HTC_KER_START ken, porting from FIT#U */
	case USB_CHG:
	case AC_CHG:
		if (di->bat->batt_id != 0 && !htc_battery_is_HV_batt()) // not HV battery
			vset = 4200;

		if (di->is_phone_call)
			iset = USB_CH_IN_CUR_MAX_LVL_PHONE_CALL; /* HTC_KER_ADD, ken, phone_call */

		if (di->chg_info.charger_type == USB_CHG)
			BATT_LOG("USB parameters: Vset %d, Ich %d", vset, iset);
		else
			BATT_LOG("AC parameters: Vset %d, Ich %d", vset, iset);

		ab8500_chargalg_usb_en(di, true, vset, iset);
		/*ab8500_chargalg_ac_en(di, true, vset, iset);*/
		break;
#endif /* HTC_KER_END ken, porting from FIT#U */

	default:
		BATT_ERR("Unknown charger to charge from");
		start_chargalg_wd = false;
		break;
	}

	if (start_chargalg_wd && !delayed_work_pending(&di->chargalg_wd_work))
		queue_delayed_work(di->chargalg_wq, &di->chargalg_wd_work, 0);
}

/**
 * ab8500_chargalg_check_temp() - Check battery temperature ranges
 * @di:		pointer to the ab8500_chargalg structure
 *
 * The battery temperature is checked against the predefined limits and the
 * charge state is changed accordingly
 */
#define TEMP_40	40 // to decrease the temperature during data_cahll
static void ab8500_chargalg_check_temp(struct ab8500_chargalg *di)
{
#if 0
	if (di->batt_data.temp > (di->bat->temp_low + di->t_hyst_norm) &&
		di->batt_data.temp < (di->bat->temp_high - di->t_hyst_norm)) {
		/* Temp OK! */
		di->events.btemp_underover = false;
		di->events.btemp_lowhigh = false;
		di->t_hyst_norm = 0;
		di->t_hyst_lowhigh = 0;
	} else {
		if (((di->batt_data.temp >= di->bat->temp_high) &&
			(di->batt_data.temp <
				(di->bat->temp_over - di->t_hyst_lowhigh))) ||
			((di->batt_data.temp >
				(di->bat->temp_under + di->t_hyst_lowhigh)) &&
			(di->batt_data.temp <= di->bat->temp_low))) {
			/* TEMP minor!!!!! */
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = 0;
		} else if (di->batt_data.temp <= di->bat->temp_under ||
			di->batt_data.temp >= di->bat->temp_over) {
			/* TEMP major!!!!! */
			di->events.btemp_underover = true;
			di->events.btemp_lowhigh = false;
			di->t_hyst_norm = 0;
			di->t_hyst_lowhigh = di->bat->temp_hysteresis;
		} else {
		/* Within hysteresis */
		BATT_LOG("Within hysteresis limit temp: %d "
				"hyst_lowhigh %d, hyst normal %d",
				di->batt_data.temp, di->t_hyst_lowhigh,
				di->t_hyst_norm);
		}
	}
#else /* HTC_KER_START, ken, modify temperature protection */
#ifndef BATT_40DC_800MA
	/* t <= 0 */
	if (di->batt_data.temp <= 0) {
		di->events.btemp_underover = true;
		di->events.btemp_lowhigh = true;
		di->t_hyst_norm = 0;
		di->t_hyst_lowhigh = 0;
	/* 0 < t <= 48 */
	} else if (di->batt_data.temp > 0 && di->batt_data.temp <= di->bat->temp_high) {
		/* 45 < t  <= 48 */
		if ((di->t_hyst_norm != 0 || di->t_hyst_lowhigh != 0)
			&& di->batt_data.temp > di->bat->temp_high - di->t_hyst_norm
			&& di->batt_data.temp <= di->bat->temp_high) {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = 0;
		} else {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
			di->t_hyst_norm = 0;
			di->t_hyst_lowhigh = 0;
		}
	/* 48 < t  <= 58 */
	} else if (di->batt_data.temp > di->bat->temp_high
		&& di->batt_data.temp <= di->bat->temp_over) {
		/* 55 < t  <= 58 */
		if (di->t_hyst_lowhigh != 0
			&& di->batt_data.temp > di->bat->temp_over - di->t_hyst_lowhigh
			&& di->batt_data.temp <= di->bat->temp_over) {
			di->events.btemp_underover = true;
			di->events.btemp_lowhigh = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = di->bat->temp_hysteresis;
		} else {		
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = 0;
		}
	/* 58 < t */
	} else if (di->batt_data.temp > di->bat->temp_over){
		di->events.btemp_underover = true;
		di->events.btemp_lowhigh = true;
		di->t_hyst_norm = di->bat->temp_hysteresis;
		di->t_hyst_lowhigh = di->bat->temp_hysteresis;
#else // BATT_40DC_800MA
#if 0
	/* t <= 0 */
	if (di->batt_data.temp <= 0) {
		di->events.btemp_underover = true;
		di->events.btemp_lowhigh = true;
		di->events.btemp_800mA = true;
		di->t_hyst_norm = 0;
		di->t_hyst_40 = 0;
		di->t_hyst_lowhigh = 0;
	/* 0 < t  <= 40 */
	} else if (di->batt_data.temp > 0 && di->batt_data.temp <= TEMP_40) {
#else
	/* when test high low temperature, please make sure tester will follow the temperature range to change the state step by step */
	/* ex : please do not start test in 41dC and then jump to 3dC, it will mistake the if confition */
	/*
		state	temp	hysteresis
		0		<= 0 	(1~3)
		1		4 ~ 37	(38 ~ 40)
		2		41 ~ 45	(46 ~ 48)
		3		49 ~ 55	(56 ~ 58)
		4		> 58
	*/

	/* t <= 3 */
	if (di->batt_data.temp <= 3) {
		/* 0 < t  <= 3 */
		if (di->t_hyst_norm == 0
			&& di->t_hyst_lowhigh == 0
			&& di->batt_data.temp > 0
			&& di->batt_data.temp <= 3) {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
			di->events.btemp_800mA = false;
			di->t_hyst_norm = 0;
			di->t_hyst_40 = 0;
			di->t_hyst_lowhigh = 0;
		} else {
			di->events.btemp_underover = true;
			di->events.btemp_lowhigh = true;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = 0;
			di->t_hyst_lowhigh = di->bat->temp_hysteresis;
		}
	/* 3 < t  <= 40 */
	} else if (di->batt_data.temp > 3 && di->batt_data.temp <= TEMP_40) {
#endif
		/* 37 < t  <= 40 */
		if ((di->t_hyst_norm != 0 || di->t_hyst_40 != 0 || di->t_hyst_lowhigh != 0)
			&& di->batt_data.temp > TEMP_40 - di->t_hyst_norm
			&& di->batt_data.temp <= TEMP_40) {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = 0;
			di->t_hyst_lowhigh = 0;
		} else {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
			di->events.btemp_800mA = false;
			di->t_hyst_norm = 0;
			di->t_hyst_40 = 0;
			di->t_hyst_lowhigh = 0;
		}
	/* 40 < t  <= 48 */
	} else if (di->batt_data.temp > TEMP_40 && di->batt_data.temp <= 48) {
		/* 45 < t  <= 48 */
		if ((di->t_hyst_40 != 0 || di->t_hyst_lowhigh != 0)
			&& di->batt_data.temp > di->bat->temp_high - di->t_hyst_norm
			&& di->batt_data.temp <= di->bat->temp_high) {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = 0;
		} else {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = 0;
			di->t_hyst_lowhigh = 0;
		}
	/* 48 < t  <= 58 */
	} else if (di->batt_data.temp > di->bat->temp_high
		&& di->batt_data.temp <= di->bat->temp_over) {
		/* 55 < t  <= 58 */
		if (di->t_hyst_lowhigh != 0
			&& di->batt_data.temp > di->bat->temp_over - di->t_hyst_lowhigh
			&& di->batt_data.temp <= di->bat->temp_over) {
			di->events.btemp_underover = true;
			di->events.btemp_lowhigh = true;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = di->bat->temp_hysteresis;
		} else {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
			di->events.btemp_800mA = true;
			di->t_hyst_norm = di->bat->temp_hysteresis;
			di->t_hyst_40 = di->bat->temp_hysteresis;
			di->t_hyst_lowhigh = 0;
		}
	/* 58 < t */
	} else if (di->batt_data.temp > di->bat->temp_over){
		di->events.btemp_underover = true;
		di->events.btemp_lowhigh = true;
		di->events.btemp_800mA = true;
		di->t_hyst_norm = di->bat->temp_hysteresis;
		di->t_hyst_40 = di->bat->temp_hysteresis;
		di->t_hyst_lowhigh = di->bat->temp_hysteresis;
#endif
	} else {
		/* Within hysteresis */
		BATT_LOG("Within hysteresis limit temp: %d "
				"hyst_lowhigh %d, hyst normal %d",
				di->batt_data.temp, di->t_hyst_lowhigh,
				di->t_hyst_norm);
	}
#endif /* HTC_KER_END */

#ifndef BATT_40DC_800MA
	BATT_LOG("ev.uo=%d, ev.lh=%d\n", di->events.btemp_underover, di->events.btemp_lowhigh);
#else // BATT_40DC_800MA
	BATT_LOG("ev.uo=%d, ev.800=%d, ev.lh=%d\n",
		di->events.btemp_underover, di->events.btemp_800mA, di->events.btemp_lowhigh);
#endif

	/* HTC_KER_START ken, porting from FIT#U */
	/* ds2746_param.c battery_param_update() */
	battery_param_update(&poweralg.battery, &poweralg.protect_flags, di);
	BATT_LOG("flag.slowC=%d, highC=%d, tmpFlt=%d, disTmpPro=%d\n",
		poweralg.protect_flags.is_charging_enable_available,
		poweralg.protect_flags.is_charging_high_current_avaialble,
		poweralg.protect_flags.is_temperature_fault,
		poweralg.protect_flags.is_disable_temp_protect);

#ifndef BATT_40DC_800MA
	/* reset btemp_underover & btemp_lowhigh */
	if (poweralg.protect_flags.is_charging_enable_available == TRUE) {
		if (poweralg.protect_flags.is_charging_high_current_avaialble == TRUE) {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = false;
		} else {
			di->events.btemp_underover = false;
			di->events.btemp_lowhigh = true;
		}
	} else {
		di->events.btemp_underover = true;
		di->events.btemp_lowhigh = true;
	}
	/* HTC_KER_END ken, porting from FIT#U */

	BATT_LOG("ev.uo=%d, ev.lh=%d\n", di->events.btemp_underover, di->events.btemp_lowhigh);
#endif
}

/**
 * ab8500_chargalg_check_charger_voltage() - Check charger voltage
 * @di:		pointer to the ab8500_chargalg structure
 *
 * Charger voltage is checked against maximum limit
 */
static void ab8500_chargalg_check_charger_voltage(struct ab8500_chargalg *di)
{
	if (di->chg_info.usb_volt > di->bat->chg_params->usb_volt_max)
		di->chg_info.usb_chg_ok = false;
	else
		di->chg_info.usb_chg_ok = true;

	if (di->chg_info.ac_volt > di->bat->chg_params->ac_volt_max)
		di->chg_info.ac_chg_ok = false;
	else
		di->chg_info.ac_chg_ok = true;

}

/**
 * ab8500_chargalg_end_of_charge() - Check if end-of-charge criteria is fulfilled
 * @di:		pointer to the ab8500_chargalg structure
 *
 * End-of-charge criteria is fulfilled when the battery voltage is above a
 * certain limit and the battery current is below a certain limit for a
 * predefined number of consecutive seconds. If true, the battery is full
 */
static void ab8500_chargalg_end_of_charge(struct ab8500_chargalg *di)
{
	static bool is_pre_eoc = false; /* HTC_KER_ADD, ken, full condition */

#if 0
	if (di->charge_status == POWER_SUPPLY_STATUS_CHARGING &&
		di->charge_state == STATE_NORMAL &&
		!di->maintenance_chg &&	(di->batt_data.volt >=
		di->bat->bat_type[di->bat->batt_id].termination_vol ||
		di->events.usb_cv_active || di->events.ac_cv_active) &&
		di->batt_data.avg_curr <
		di->bat->bat_type[di->bat->batt_id].termination_curr &&
		di->batt_data.avg_curr > 0) {
		if (++di->eoc_cnt >= EOC_COND_CNT) {
			di->eoc_cnt = 0;
			di->charge_status = POWER_SUPPLY_STATUS_FULL;
			di->maintenance_chg = true;
			BATT_LOG("EOC reached!");
			power_supply_changed(&di->chargalg_psy);
		} else {
			BATT_LOG(
				" EOC limit reached for the %d"
				" time, out of %d before EOC",
				di->eoc_cnt,
				EOC_COND_CNT);
		}
	} else {
		di->eoc_cnt = 0;
	}
#else /* HTC_KER_START, ken, modify charing full & EOC condition */
	if (!poweralg.is_cable_in
		|| (poweralg.is_cable_in && config.debug_always_charger_on)) {
		ab8500_chargalg_stop_p99_1h_timer(di);
		ab8500_chargalg_stop_p100_30m_timer(di);
		is_pre_eoc = false;

		return;
	}

	/* HTC_KER_START, ken, full_level */
	if (htc_full_level_flag) {
		bounding_fullly_charged_level(htc_batt_info.rep.full_level); /* HTC_KER_ADD, ken, full_level */
		if (b_is_charge_off_by_bounding) {
			if (di->charge_state != STATE_WAIT_FOR_RECHARGE) {
				di->charge_status = POWER_SUPPLY_STATUS_CHARGING; /* use CHARGING instead of FULL to fit the test tool requirement */
				is_pre_eoc = false;
				di->maintenance_chg = true;
				power_supply_changed(&di->chargalg_psy);
				BATT_LOG("reach full_level(%d)", htc_batt_info.rep.full_level);
			}
		} else {
			BATT_LOG("start charging to full_level(%d)", htc_batt_info.rep.full_level);
		}
		return;
	}
	/* HTC_KER_END */

	if ((di->charge_status == POWER_SUPPLY_STATUS_CHARGING
		|| di->charge_status == POWER_SUPPLY_STATUS_FULL)
		&& di->charge_state == STATE_NORMAL
		&& !di->maintenance_chg) {
		if (!is_pre_eoc) {
			if (di->is_pre_eoc_1) { /* if (di->batt_data.percent == 100) */
				di->is_pre_eoc_1 = false;
				is_pre_eoc = true;
				BATT_LOG("pre EOC, reach no.1 full charging condition");
			} else if (di->batt_data.volt >= di->bat->bat_type[di->bat->batt_id].termination_vol
				&& di->batt_data.inst_curr < di->bat->bat_type[di->bat->batt_id].termination_curr
				&& di->batt_data.inst_curr > 0) {
					if(htc_batt_info.rep.capacity >= 99) {
						is_pre_eoc = true;
						BATT_LOG("pre EOC, reach no.2 full charging condition");
					} else {
						/* HTC_KER_ADD, ken, fix the issue that the RARC does not reach 99% */
						htc_ab8500_fg_set_capacity_full();
					}
			} else if (di->batt_data.percent >= 99
				&& di->batt_data.volt > 4250) {
				if (!timer_pending(&di->p99_1h_timer) && !di->events.p99_1h_timer_expired)
					ab8500_chargalg_start_p99_1h_timer(di);

				if (di->events.p99_1h_timer_expired) {
					is_pre_eoc = true;
					BATT_LOG("pre EOC, reach no.3 full charging condition");
				}
			}
		}

		if (is_pre_eoc
			&& (!timer_pending(&di->p100_30m_timer)
			&& !di->events.p100_30m_timer_expired)) {

			ab8500_chargalg_stop_p99_1h_timer(di);
			ab8500_chargalg_start_p100_30m_timer(di);
			di->charge_status = POWER_SUPPLY_STATUS_FULL;
			is_charging_full = true;
			power_supply_changed(&di->chargalg_psy);
			BATT_LOG("pre EOC, charging full, start 30m to EOC");
		}

		if (di->events.p100_30m_timer_expired) {
			ab8500_chargalg_stop_p100_30m_timer(di);
			is_pre_eoc = false;
			di->maintenance_chg = true;
			BATT_LOG("EOC reached!");
		}
	}

#endif /* HTC_KER_END */
}

static void init_maxim_chg_curr(struct ab8500_chargalg *di)
{
	di->ccm.original_iset =
		di->bat->bat_type[di->bat->batt_id].normal_cur_lvl;
	di->ccm.current_iset =
		di->bat->bat_type[di->bat->batt_id].normal_cur_lvl;
	di->ccm.test_delta_i = di->bat->maxi->charger_curr_step;
	di->ccm.max_current = di->bat->maxi->chg_curr;
	di->ccm.condition_cnt = di->bat->maxi->wait_cycles;
	di->ccm.level = 0;
}

/**
 * ab8500_chargalg_chg_curr_maxim - increases the charger current to
 *			compensate for the system load
 * @di		pointer to the ab8500_chargalg structure
 *
 * This maximization function is used to raise the charger current to get the
 * battery current as close to the optimal value as possible. The battery
 * current during charging is affected by the system load
 */
static enum maxim_ret ab8500_chargalg_chg_curr_maxim(struct ab8500_chargalg *di)
{
	int delta_i;

	if (!di->bat->maxi->ena_maxi)
		return MAXIM_RET_NOACTION;

	delta_i = di->ccm.original_iset - di->batt_data.inst_curr;

	if (di->events.vbus_collapsed) {
		BATT_LOG("Charger voltage has collapsed %d",
				di->ccm.wait_cnt);
		if (di->ccm.wait_cnt == 0) {
			BATT_LOG("lowering current");
			di->ccm.wait_cnt++;
			di->ccm.condition_cnt = di->bat->maxi->wait_cycles;
			di->ccm.max_current =
				di->ccm.current_iset - di->ccm.test_delta_i;
			di->ccm.current_iset = di->ccm.max_current;
			di->ccm.level--;
			return MAXIM_RET_CHANGE;
		} else {
			BATT_LOG("waiting");
			/* Let's go in here twice before lowering curr again */
			di->ccm.wait_cnt = (di->ccm.wait_cnt + 1) % 3;
			return MAXIM_RET_NOACTION;
		}
	}

	di->ccm.wait_cnt = 0;

	if ((di->batt_data.inst_curr > di->ccm.original_iset)) {
		BATT_LOG(" Maximization Ibat (%dmA) too high"
			" (limit %dmA) (current iset: %dmA)!",
			di->batt_data.inst_curr, di->ccm.original_iset,
			di->ccm.current_iset);

		if (di->ccm.current_iset == di->ccm.original_iset)
			return MAXIM_RET_NOACTION;

		di->ccm.condition_cnt =	di->bat->maxi->wait_cycles;
		di->ccm.current_iset = di->ccm.original_iset;
		di->ccm.level = 0;

		return MAXIM_RET_IBAT_TOO_HIGH;
	}

	if (delta_i > di->ccm.test_delta_i &&
		(di->ccm.current_iset + di->ccm.test_delta_i) <
		di->ccm.max_current) {
		if (di->ccm.condition_cnt-- == 0) {
			/* Increse the iset with cco.test_delta_i */
			di->ccm.condition_cnt =	di->bat->maxi->wait_cycles;
			di->ccm.current_iset += di->ccm.test_delta_i;
			di->ccm.level++;
			BATT_LOG(" Maximization needed, increase"
				" with %d mA to %dmA (Optimal ibat: %d)"
				" Level %d",
				di->ccm.test_delta_i,
				di->ccm.current_iset,
				di->ccm.original_iset,
				di->ccm.level);
			return MAXIM_RET_CHANGE;
		} else {
			return MAXIM_RET_NOACTION;
		}
	}  else {
		di->ccm.condition_cnt =	di->bat->maxi->wait_cycles;
		return MAXIM_RET_NOACTION;
	}
}

static void handle_maxim_chg_curr(struct ab8500_chargalg *di)
{
	enum maxim_ret ret;
	int result;

	ret = ab8500_chargalg_chg_curr_maxim(di);
	switch (ret) {
	case MAXIM_RET_CHANGE:
		result = ab8500_chargalg_update_chg_curr(di,
			di->ccm.current_iset);
		if (result)
			BATT_ERR("failed to set chg curr");
		break;
	case MAXIM_RET_IBAT_TOO_HIGH:
		result = ab8500_chargalg_update_chg_curr(di,
			di->bat->bat_type[di->bat->batt_id].normal_cur_lvl);
		if (result)
			BATT_ERR("failed to set chg curr");
		break;

	case MAXIM_RET_NOACTION:
	default:
		/* Do nothing..*/
		break;
	}
}

static void ab8500_chargalg_check_safety_timer(struct ab8500_chargalg *di)
{
	/* HTC_KER_START ken, porting from FIT#U */
	/* if writeconfig 6 4, disable safety timer setting */
	if (config.charger_hw_safety_timer_watchdog_sec != 0)
		return;
	/* HTC_KER_END ken, porting from FIT#U */
	/*
	 * The safety timer will not be started until the capacity reported
	 * from the FG algorithm is 100%. Then we know that the amount of
	 * charge that's gone into the battery is enough for the battery
	 * to be full. If it has not reached end-of-charge before the safety
	 * timer has expired then we know that the battery is overcharged
	 * and charging will be stopped to protect the battery.
	 */
	if (di->batt_data.percent == 100 &&
		!timer_pending(&di->safety_timer)) {
		ab8500_chargalg_start_safety_timer(di);
		pr_debug(DRIVER_ZONE "start safety timer\n");
	} else if (di->batt_data.percent != 100 &&
			timer_pending(&di->safety_timer)) {
		ab8500_chargalg_stop_safety_timer(di);
		pr_debug(DRIVER_ZONE "stop safety timer\n");
	}
}

static int ab8500_chargalg_get_ext_psy_data(struct device *dev, void *data)
{
	struct power_supply *psy;
	struct power_supply *ext;
	struct ab8500_chargalg *di;
	union power_supply_propval ret;
	int i, j;
	bool psy_found = false;
	bool capacity_updated = false;

	psy = (struct power_supply *)data;
	ext = dev_get_drvdata(dev);
	di = to_ab8500_chargalg_device_info(psy);

	/* For all psy where the driver name appears in any supplied_to */
	for (i = 0; i < ext->num_supplicants; i++) {
		if (!strcmp(ext->supplied_to[i], psy->name))
			psy_found = true;
	}

	if (!psy_found)
		return 0;

	/*
	 *  If external is not registering 'POWER_SUPPLY_PROP_CAPACITY' to its
	 * property because of handling that sysfs entry on its own, this is
	 * the place to get the battery capacity.
	 */
	if (!ext->get_property(ext, POWER_SUPPLY_PROP_CAPACITY, &ret)) {
		di->batt_data.percent = ret.intval;
		capacity_updated = true;
	}

	/* Go through all properties for the psy */
	for (j = 0; j < ext->num_properties; j++) {
		enum power_supply_property prop;
		prop = ext->properties[j];

		/* Initialize chargers if not already done */
		if (!di->ac_chg &&
			ext->type == POWER_SUPPLY_TYPE_MAINS)
			di->ac_chg = psy_to_ux500_charger(ext);
		else if (!di->usb_chg &&
			ext->type == POWER_SUPPLY_TYPE_USB)
			di->usb_chg = psy_to_ux500_charger(ext);

		if (ext->get_property(ext, prop, &ret))
			continue;

		switch (prop) {
		case POWER_SUPPLY_PROP_PRESENT:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				/* Battery present */
				if (ret.intval)
					di->events.batt_rem = false;
				/* Battery removed */
				else
					di->events.batt_rem = true;
				break;
			case POWER_SUPPLY_TYPE_MAINS:
				/* AC disconnected */
				if (!ret.intval &&
					(di->chg_info.conn_chg & AC_CHG)) {
					di->chg_info.prev_conn_chg =
						di->chg_info.conn_chg;
					di->chg_info.conn_chg &= ~AC_CHG;
				}
				/* AC connected */
				else if (ret.intval &&
					!(di->chg_info.conn_chg & AC_CHG)) {
					di->chg_info.prev_conn_chg =
						di->chg_info.conn_chg;
					di->chg_info.conn_chg |= AC_CHG;
				}
				break;
			case POWER_SUPPLY_TYPE_USB:
				/* USB disconnected */
				if (!ret.intval &&
					(di->chg_info.conn_chg & USB_CHG)) {
					di->chg_info.prev_conn_chg =
						di->chg_info.conn_chg;
					di->chg_info.conn_chg &= ~USB_CHG;
				}
				/* USB connected */
				else if (ret.intval &&
					!(di->chg_info.conn_chg & USB_CHG)) {
					di->chg_info.prev_conn_chg =
						di->chg_info.conn_chg;
					di->chg_info.conn_chg |= USB_CHG;
				}
				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_ONLINE:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				break;
			case POWER_SUPPLY_TYPE_MAINS:
				/* HTC_KER_START, ken, full condition */
				if (di->charge_status == POWER_SUPPLY_STATUS_FULL)
					ret.intval = htc_charger_is_ac_online();
				/* HTC_KER_END */
				/* AC offline */
				if (!ret.intval &&
					(di->chg_info.online_chg & AC_CHG)) {
					di->chg_info.prev_online_chg =
						di->chg_info.online_chg;
					di->chg_info.online_chg &= ~AC_CHG;
				}
				/* AC online */
				else if (ret.intval &&
					!(di->chg_info.online_chg & AC_CHG)) {
					di->chg_info.prev_online_chg =
						di->chg_info.online_chg;
					di->chg_info.online_chg |= AC_CHG;
					queue_delayed_work(di->chargalg_wq,
						&di->chargalg_wd_work, 0);
				}
				break;
			case POWER_SUPPLY_TYPE_USB:
				/* HTC_KER_START, ken, full condition */
				if (di->charge_status == POWER_SUPPLY_STATUS_FULL)
					ret.intval = htc_charger_is_usb_online();
				/* HTC_KER_END */
				/* USB offline */
				if (!ret.intval &&
					(di->chg_info.online_chg & USB_CHG)) {
					di->chg_info.prev_online_chg =
						di->chg_info.online_chg;
					di->chg_info.online_chg &= ~USB_CHG;
				}
				/* USB online */
				else if (ret.intval &&
					!(di->chg_info.online_chg & USB_CHG)) {
					di->chg_info.prev_online_chg =
						di->chg_info.online_chg;
					di->chg_info.online_chg |= USB_CHG;
					queue_delayed_work(di->chargalg_wq,
						&di->chargalg_wd_work, 0);
				}
				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_HEALTH:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				break;
			case POWER_SUPPLY_TYPE_MAINS:
				switch (ret.intval) {
				case POWER_SUPPLY_HEALTH_UNSPEC_FAILURE:
					di->events.mainextchnotok = true;
					di->events.main_thermal_prot = false;
					di->events.main_ovv = false;
					di->events.ac_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_DEAD:
					di->events.ac_wd_expired = true;
					di->events.mainextchnotok = false;
					di->events.main_ovv = false;
					di->events.main_thermal_prot = false;
					break;
				case POWER_SUPPLY_HEALTH_COLD:
				case POWER_SUPPLY_HEALTH_OVERHEAT:
					di->events.main_thermal_prot = true;
					di->events.mainextchnotok = false;
					di->events.main_ovv = false;
					di->events.ac_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_OVERVOLTAGE:
					di->events.main_ovv = true;
					di->events.mainextchnotok = false;
					di->events.main_thermal_prot = false;
					di->events.ac_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_GOOD:
					di->events.main_thermal_prot = false;
					di->events.mainextchnotok = false;
					di->events.main_ovv = false;
					di->events.ac_wd_expired = false;
					break;
				default:
					break;
				}
				break;

			case POWER_SUPPLY_TYPE_USB:
				switch (ret.intval) {
				case POWER_SUPPLY_HEALTH_UNSPEC_FAILURE:
					di->events.usbchargernotok = true;
					di->events.usb_thermal_prot = false;
					di->events.vbus_ovv = false;
					di->events.usb_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_DEAD:
					di->events.usb_wd_expired = true;
					di->events.usbchargernotok = false;
					di->events.usb_thermal_prot = false;
					di->events.vbus_ovv = false;
					break;
				case POWER_SUPPLY_HEALTH_COLD:
				case POWER_SUPPLY_HEALTH_OVERHEAT:
					di->events.usb_thermal_prot = true;
					di->events.usbchargernotok = false;
					di->events.vbus_ovv = false;
					di->events.usb_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_OVERVOLTAGE:
					di->events.vbus_ovv = true;
					di->events.usbchargernotok = false;
					di->events.usb_thermal_prot = false;
					di->events.usb_wd_expired = false;
					break;
				case POWER_SUPPLY_HEALTH_GOOD:
					di->events.usbchargernotok = false;
					di->events.usb_thermal_prot = false;
					di->events.vbus_ovv = false;
					di->events.usb_wd_expired = false;
					break;
				default:
					break;
				}
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_VOLTAGE_NOW:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				di->batt_data.volt = ret.intval / 1000;
				if (di->batt_data.volt >= BATT_OVV_VALUE)
					di->events.batt_ovv = true;
				else
					di->events.batt_ovv = false;
				break;
			case POWER_SUPPLY_TYPE_MAINS:
				di->chg_info.ac_volt = ret.intval / 1000;
				break;
			case POWER_SUPPLY_TYPE_USB:
				di->chg_info.usb_volt = ret.intval / 1000;
				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_VOLTAGE_AVG:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_MAINS:
				/* AVG is used to indicate when we are
				 * in CV mode */
				if (ret.intval)
					di->events.ac_cv_active = true;
				else
					di->events.ac_cv_active = false;

				break;
			case POWER_SUPPLY_TYPE_USB:
				/* AVG is used to indicate when we are
				 * in CV mode */
				if (ret.intval)
					di->events.usb_cv_active = true;
				else
					di->events.usb_cv_active = false;

				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_TECHNOLOGY:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				if (ret.intval)
					di->events.batt_unknown = false;
				else
					di->events.batt_unknown = true;

				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_TEMP:
			di->batt_data.temp = ret.intval / 10;
			break;

		case POWER_SUPPLY_PROP_CURRENT_NOW:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_MAINS:
					di->chg_info.ac_curr =
						ret.intval / 1000;
					break;
			case POWER_SUPPLY_TYPE_USB:
					di->chg_info.usb_curr =
						ret.intval / 1000;
				break;
			case POWER_SUPPLY_TYPE_BATTERY:
				di->batt_data.inst_curr = ret.intval / 1000;
				break;
			default:
				break;
			}
			break;

		case POWER_SUPPLY_PROP_CURRENT_AVG:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				di->batt_data.avg_curr = ret.intval / 1000;
				break;
			case POWER_SUPPLY_TYPE_USB:
				if (ret.intval)
					di->events.vbus_collapsed = true;
				else
					di->events.vbus_collapsed = false;
				break;
			default:
				break;
			}
			break;
		case POWER_SUPPLY_PROP_CAPACITY:
			if (!capacity_updated)
				di->batt_data.percent = ret.intval;
			break;
		default:
			break;
		}
	}
	return 0;
}

/**
 * ab8500_chargalg_external_power_changed() - callback for power supply changes
 * @psy:       pointer to the structure power_supply
 *
 * This function is the entry point of the pointer external_power_changed
 * of the structure power_supply.
 * This function gets executed when there is a change in any external power
 * supply that this driver needs to be notified of.
 */
static void ab8500_chargalg_external_power_changed(struct power_supply *psy)
{
	struct ab8500_chargalg *di = to_ab8500_chargalg_device_info(psy);
	BATT_LOG("external power changed");

	/*
	 * Trigger execution of the algorithm instantly and read
	 * all power_supply properties there instead
	 */
	queue_work(di->chargalg_wq, &di->chargalg_work);
}

/**
 * ab8500_chargalg_algorithm() - Main function for the algorithm
 * @di:		pointer to the ab8500_chargalg structure
 *
 * This is the main control function for the charging algorithm.
 * It is called periodically or when something happens that will
 * trigger a state change
 */
static void ab8500_chargalg_algorithm(struct ab8500_chargalg *di)
{
	int charger_status, vbat;

	/* HTC_KER_START, ken, fix cp2dcg its#53 */
	if (is_init == 0) {
		BATT_LOG("ab8500_cgargalg still not finish probe()");
		return;
	}
	/* HTC_KER_END, ken */

	/* Collect data from all power_supply class devices */
	class_for_each_device(power_supply_class, NULL,
		&di->chargalg_psy, ab8500_chargalg_get_ext_psy_data);

	ab8500_chargalg_end_of_charge(di);
	ab8500_chargalg_check_temp(di);
	ab8500_chargalg_check_charger_voltage(di);
	charger_status = ab8500_chargalg_check_charger_connection(di);

	/* HTC_KER_START ken, porting from FIT#U */
	poweralg.is_cable_in = (charger_status == NO_CHG) ? FALSE : TRUE;
	htc_battery_update_change(di);
	/* HTC_KER_END ken, porting from FIT#U */

	/* HTC_KER_START, ken, prediction mode */
	if (!htc_charger_is_vbus_present())
		predict_flag = 3;
	else if (predict_flag == 0) {
		int cnt = 0;

		BATT_LOG("start prediction mode");
		// get vbat
		do {
			vbat = ab8500_fg_get_volt();
			if (vbat < 0) {
				cnt++;
				msleep(100);
			}
		} while(vbat < 0 && cnt < 10);

		if (cnt == 10) // get volt error
			predict_flag = 3;
		else {
			if (vbat < 3600) {
				predict_flag = 2;
				queue_delayed_work(di->chargalg_wq,
					&di->chargalg_periodic_work,
					HZ);
				return;
			} else { // (vbat >= 3600)
				predict_flag = 1;
				predict_cnt++;
				ab8500_chargalg_stop_charging(di);
				queue_delayed_work(di->chargalg_wq,
					&di->chargalg_periodic_work,
					HZ);
				return;
			}
		}
	} else if (predict_flag == 1) { // count 10 sec
		if (predict_cnt == 9)
			predict_flag = 2;

		predict_cnt++;
		// predict_flag == 1 or 2, run work again
		queue_delayed_work(di->chargalg_wq,
			&di->chargalg_periodic_work,
			HZ);
		return;
	} else if (predict_flag == 2) {
		// get VCBI ready
		if(ab8500_fg_is_boot_up_VCBI_ready())
			predict_flag = 3;
		else {
			queue_delayed_work(di->chargalg_wq,
				&di->chargalg_periodic_work,
				HZ);
			return;
		}
	}
	/* HTC_KER_END */

	poweralg.batt_state = 1; // let animation deamon know driver layer is ready 
	BATT_LOG("poweralg.batt_state=%d", poweralg.batt_state);

	/*
	 * First check if we have a charger connected.
	 * Also we don't allow charging of unknown batteries if configured
	 * this way
	 */
	if (!charger_status ||
		(di->events.batt_unknown && !di->bat->chg_unknown_bat)) {
		if (di->charge_state != STATE_HANDHELD) {
			di->events.safety_timer_expired = false;
			ab8500_chargalg_state_to(di, STATE_HANDHELD_INIT);
		}
	}

	/* If suspended, we should not continue checking the flags */
	else if (di->charge_state == STATE_SUSPENDED_INIT ||
		di->charge_state == STATE_SUSPENDED) {
		/* We don't do anything here, just don,t continue */
	}

	/* Safety timer expiration */
	else if (di->events.safety_timer_expired) {
		if (di->charge_state !=	STATE_SAFETY_TIMER_EXPIRED)
			ab8500_chargalg_state_to(di,
				STATE_SAFETY_TIMER_EXPIRED_INIT);
	}
	/*
	 * Check if any interrupts has occured
	 * that will prevent us from charging
	 */

	/* Battery removed */
	else if (di->events.batt_rem) {
		if (di->charge_state != STATE_BATT_REMOVED)
			ab8500_chargalg_state_to(di, STATE_BATT_REMOVED_INIT);
	}
	/* Main or USB charger not ok. */
	else if (di->events.mainextchnotok || di->events.usbchargernotok) {
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Main or USB charger not ok but Always enable charger for PA test");
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		/*
		 * If vbus_collapsed is set, we have to lower the charger
		 * current, which is done in the normal state below
		 */
		if (di->charge_state != STATE_CHG_NOT_OK &&
				!di->events.vbus_collapsed)
			ab8500_chargalg_state_to(di, STATE_CHG_NOT_OK_INIT);
		}
	}
	/* VBUS, Main or VBAT OVV. */
	else if (di->events.vbus_ovv ||
			di->events.main_ovv ||
			di->events.batt_ovv ||
			!di->chg_info.usb_chg_ok ||
			!di->chg_info.ac_chg_ok) {
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("VBUS, Main or VBAT OVV but Always enable charger for PA test");
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		if (di->charge_state != STATE_OVV_PROTECT)
			ab8500_chargalg_state_to(di, STATE_OVV_PROTECT_INIT);
		}
	}
	/* USB Thermal, stop charging */
	else if (di->events.main_thermal_prot ||
		di->events.usb_thermal_prot) {
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("USB Thermal, stop charging but Always enable charger for PA test");
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		if (di->charge_state != STATE_HW_TEMP_PROTECT)
			ab8500_chargalg_state_to(di,
				STATE_HW_TEMP_PROTECT_INIT);
		}
	}
	/* HTC_KER_START, ken, full_level */
	else if (htc_full_level_flag && di->maintenance_chg
		&& (di->charge_state != STATE_WAIT_FOR_RECHARGE
		|| di->charge_state != STATE_WAIT_FOR_RECHARGE_INIT)) {
		ab8500_chargalg_state_to(di,
			STATE_WAIT_FOR_RECHARGE_INIT);
	}
	/* HTC_KER_END */
	/* Battery temp over/under */
#if 0
	else if (di->events.btemp_underover) {
#else /* HTC_KER_START, ken, modify temperature protection */
	else if (di->events.btemp_underover
		&& (di->charge_state != STATE_WAIT_FOR_RECHARGE
		|| di->charge_state != STATE_WAIT_FOR_RECHARGE_INIT)) {
#endif /* HTC_KER_END */
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Battery temp over/under but Always enable charger for PA test");
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		if (di->charge_state != STATE_TEMP_UNDEROVER)
			ab8500_chargalg_state_to(di,
				STATE_TEMP_UNDEROVER_INIT);
		}
	}
	/* Watchdog expired */
	else if (di->events.ac_wd_expired ||
		di->events.usb_wd_expired) {
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Watchdog expired but Always enable charger for PA test");
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		if (di->charge_state != STATE_WD_EXPIRED)
			ab8500_chargalg_state_to(di, STATE_WD_EXPIRED_INIT);
		}
	}
	/* Battery temp high/low */
#if 0
	else if (di->events.btemp_lowhigh) {
#else /* HTC_KER_START, ken, modify temperature protection */
	else if (di->events.btemp_lowhigh
		&& di->charge_state != STATE_WAIT_FOR_RECHARGE
		&& di->charge_state != STATE_WAIT_FOR_RECHARGE_INIT) {
#endif /* HTC_KER_END */
		/* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Battery temp high/low(%d) but Always enable charger for PA test", di->batt_data.temp);
		} else {
		/* HTC_KER_END ken, porting from FIT#U */
		if (di->charge_state != STATE_TEMP_LOWHIGH)
			ab8500_chargalg_state_to(di, STATE_TEMP_LOWHIGH_INIT);
		}
	}
#ifdef BATT_40DC_800MA
	else if (di->events.btemp_800mA
		&& di->charge_state != STATE_WAIT_FOR_RECHARGE
		&& di->charge_state != STATE_WAIT_FOR_RECHARGE_INIT) {
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Battery temp high/low(%d) but Always enable charger for PA test", di->batt_data.temp);
/* full_level
		} else if (htc_full_level_flag) {
			BATT_LOG("Battery temp high/low(%d) but full_level(%d) enable", di->batt_data.temp, htc_batt_info.rep.full_level);
*/
		} else {
			if (di->charge_state != STATE_TEMP_800MA)
				ab8500_chargalg_state_to(di, STATE_TEMP_800MA_INIT);
			}
		}
#endif

#if 0
	dev_dbg(di->dev,
		"[CHARGALG] Vb %d Ib_avg %d Ib_inst %d Tb %d Cap %d Maint %d "
		"State %s Active_chg %d Chg_status %d AC %d USB %d "
		"AC_online %d USB_online %d AC_CV %d USB_CV %d AC_I %d "
		"USB_I %d AC_Vset %d AC_Iset %d USB_Vset %d USB_Iset %d\n",
		di->batt_data.volt,
		di->batt_data.avg_curr,
		di->batt_data.inst_curr,
		di->batt_data.temp,
		di->batt_data.percent,
		di->maintenance_chg,
		states[di->charge_state],
		di->chg_info.charger_type,
		di->charge_status,
		di->chg_info.conn_chg & AC_CHG,
		di->chg_info.conn_chg & USB_CHG,
		di->chg_info.online_chg & AC_CHG,
		di->chg_info.online_chg & USB_CHG,
		di->events.ac_cv_active,
		di->events.usb_cv_active,
		di->chg_info.ac_curr,
		di->chg_info.usb_curr,
		di->chg_info.ac_vset,
		di->chg_info.ac_iset,
		di->chg_info.usb_vset,
		di->chg_info.usb_iset);
#else /* HTC_KER_START ken, porting from FIT#U */
	BATT_LOG("ID=%d V=%d Ii=%d Ia=%d T=%d P=%d rP=%d curP=%d MC=%d HC=%d S=%s "
		"Csrc=%d Cen=%d Cs=%d VBUS_AC/USB=%d/%d CV_AC/USB=%d/%d I_AC/USB=%d/%d "
		"AC_V/Iset=%d/%d",
		poweralg.battery.id_index,
		di->batt_data.volt,
		di->batt_data.inst_curr,
		di->batt_data.avg_curr,
		di->batt_data.temp,
		di->batt_data.percent,
		htc_batt_info.rep.capacity, /* HTC_KER_ADD, ken, to cmopare the real % & reported % */
		htc_ab8500_fg_get_current_percentage(), /* HTC_KER_ADD ken, get real percentage */
		di->maintenance_chg,
		di->hold_chg,
		states[di->charge_state],
		htc_batt_info.rep.charging_source,
		htc_batt_info.rep.charging_enabled,
		di->charge_status,
		poweralg.battery.vbus_ac, /*di->chg_info.ac_volt, */  /* HTC_KER_ADD, ken, monitor VBUS */
		poweralg.battery.vbus_usb, /* di->chg_info.usb_volt, */  /* HTC_KER_ADD, ken, monitor VBUS */
		/*di->chg_info.conn_chg & AC_CHG,
		di->chg_info.conn_chg & USB_CHG,
		di->chg_info.online_chg & AC_CHG,
		di->chg_info.online_chg & USB_CHG,*/
		di->events.ac_cv_active,
		di->events.usb_cv_active,
		di->chg_info.ac_curr,
		di->chg_info.usb_curr,
		di->chg_info.ac_vset,
		di->chg_info.ac_iset/*,
		di->chg_info.usb_vset,
		di->chg_info.usb_iset*/);
#endif /* HTC_KER_END ken, porting from FIT#U */

	htc_dump_reg(di->dev); /* HTC_KER_ADD, ken, to debug charging issue */

	switch (di->charge_state) {
	case STATE_HANDHELD_INIT:
		ab8500_chargalg_stop_charging(di);
	#if 0
		di->charge_status = POWER_SUPPLY_STATUS_DISCHARGING;
	#else /* HTC_KER_START, ken, modify charge_status to fit HTC behavior */
		di->charge_status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	#endif /* HTC_KER_END */
		ab8500_chargalg_state_to(di, STATE_HANDHELD);
		/* Intentional fallthrough */

	case STATE_HANDHELD:
		break;

	case STATE_SUSPENDED_INIT:
		if (di->susp_status.ac_suspended)
			ab8500_chargalg_ac_en(di, false, 0, 0);
		if (di->susp_status.usb_suspended)
			ab8500_chargalg_usb_en(di, false, 0, 0);
		ab8500_chargalg_stop_safety_timer(di);
		ab8500_chargalg_stop_maintenance_timer(di);
		ab8500_chargalg_stop_p99_1h_timer(di); /* HTC_KER_ADD, ken, full condition */
		ab8500_chargalg_stop_p100_30m_timer(di); /* HTC_KER_ADD, ken, full condition */
	#if 0
		di->charge_status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	#else /* HTC_KER_START, ken, modify charge_status to fit HTC behavior */
		di->charge_status = POWER_SUPPLY_STATUS_DISCHARGING;
	#endif /* HTC_KER_END */
		di->maintenance_chg = false;
		di->hold_chg = false; /* HTC_KER_ADD, ken, full condition */
		di->is_pre_eoc_1 = false; /* HTC_KER_ADD, ken, full condition */
		ab8500_chargalg_state_to(di, STATE_SUSPENDED);
		power_supply_changed(&di->chargalg_psy);
		/* Intentional fallthrough */

	case STATE_SUSPENDED:
		/* CHARGING is suspended */
		break;

	case STATE_BATT_REMOVED_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_BATT_REMOVED);
		/* Intentional fallthrough */

	case STATE_BATT_REMOVED:
		if (!di->events.batt_rem)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

	case STATE_HW_TEMP_PROTECT_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_HW_TEMP_PROTECT);
		/* Intentional fallthrough */

	case STATE_HW_TEMP_PROTECT:
		if (!di->events.main_thermal_prot &&
				!di->events.usb_thermal_prot)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

	case STATE_OVV_PROTECT_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_OVV_PROTECT);
		/* Intentional fallthrough */

	case STATE_OVV_PROTECT:
		if (!di->events.vbus_ovv &&
				!di->events.main_ovv &&
				!di->events.batt_ovv &&
				di->chg_info.usb_chg_ok &&
				di->chg_info.ac_chg_ok)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

	case STATE_CHG_NOT_OK_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_CHG_NOT_OK);
		/* Intentional fallthrough */

	case STATE_CHG_NOT_OK:
		if (!di->events.mainextchnotok &&
				!di->events.usbchargernotok)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

	case STATE_SAFETY_TIMER_EXPIRED_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_SAFETY_TIMER_EXPIRED);
		/* Intentional fallthrough */

	case STATE_SAFETY_TIMER_EXPIRED:
		/* We exit this state when charger is removed */
		break;

	case STATE_NORMAL_INIT:
		ab8500_chargalg_start_charging(di,
			di->bat->bat_type[di->bat->batt_id].normal_vol_lvl,
			di->bat->bat_type[di->bat->batt_id].normal_cur_lvl);
		ab8500_chargalg_state_to(di, STATE_NORMAL);
		ab8500_chargalg_stop_maintenance_timer(di);
		init_maxim_chg_curr(di);
#if 0
		di->charge_status = POWER_SUPPLY_STATUS_CHARGING;
#else /* HTC_KER_START, ken, full condition */
		/* to go to start pre eoc p100_30m due to the capacity is 100 before charging */
		if (di->charge_status == POWER_SUPPLY_STATUS_NOT_CHARGING && htc_batt_info.rep.capacity == 100) {
			di->charge_status = POWER_SUPPLY_STATUS_FULL;
			is_charging_full = true;
			di->is_pre_eoc_1 = true;
		/* recharge will go to NORMAL_INIT to charge, therefore, set charge_status value protection here */
		/* Ken_T: add is_charging_full condition to fix the phone_call during pre_eoc */
		}else if (!di->hold_chg && !is_charging_full)
			di->charge_status = POWER_SUPPLY_STATUS_CHARGING;
#endif /* HTC_KER_END */
		di->eoc_cnt = 0;
		di->maintenance_chg = false;
		di->maint_state = MAINT_A;
		power_supply_changed(&di->chargalg_psy);

		break;

	case STATE_NORMAL:
	#if 0
		handle_maxim_chg_curr(di);
		if (di->charge_status == POWER_SUPPLY_STATUS_FULL &&
				di->maintenance_chg)
			ab8500_chargalg_state_to(di,
				STATE_WAIT_FOR_RECHARGE_INIT);
	#else /* HTC_KER_START ken, porting from FIT#U */
		/* debug_always_charger_on */
		if (poweralg.is_cable_in && config.debug_always_charger_on) {
			BATT_LOG("Always enable charger for PA test");
		} else {
		#if 0
			if (di->charge_status == POWER_SUPPLY_STATUS_FULL &&
				di->maintenance_chg) {
		#else /* HTC_KER_START, ken, full_level */
			if ((di->charge_status == POWER_SUPPLY_STATUS_FULL
				|| htc_full_level_flag)
				&& di->maintenance_chg) {
		#endif /* HTC_KER_END */
				if (di->bat->no_maintenance)
					ab8500_chargalg_state_to(di,
						STATE_WAIT_FOR_RECHARGE_INIT);
				else
					ab8500_chargalg_state_to(di,
						STATE_MAINTENANCE_A_INIT);
			}
		}
	#endif /* HTC_KER_END ken, porting from FIT#U */

		/* Check whether we should start the safety timer or not */
		ab8500_chargalg_check_safety_timer(di);
		break;

	/* This state will be used when the maintenance state is disabled */
	case STATE_WAIT_FOR_RECHARGE_INIT:
		ab8500_chargalg_hold_charging(di);
		ab8500_chargalg_state_to(di, STATE_WAIT_FOR_RECHARGE);
		/* Intentional fallthrough */

	case STATE_WAIT_FOR_RECHARGE:
		if (di->bat->no_maintenance) {
		#if 0
			if (di->batt_data.percent <=
				di->bat->bat_type[di->bat->batt_id].
				recharge_cap)
		#else /* HTC_KER_START, ken, full_level */
			if (htc_full_level_flag) {
				if (!b_is_charge_off_by_bounding)
					ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
			} else if (di->batt_data.percent <=
				di->bat->bat_type[di->bat->batt_id].
				recharge_cap)
		#endif /* HTC_KER_END */
				ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		} else {
			/* Maintenance A */
			if (di->maint_state == MAINT_A &&
					di->batt_data.volt <
					di->bat->bat_type[di->bat->batt_id].
					maint_a_vol_lvl) {
				ab8500_chargalg_state_to(di,
						STATE_MAINTENANCE_A_INIT);
			}
			/* Maintenance B */
			else if (di->maint_state == MAINT_B &&
					di->batt_data.volt <
					di->bat->bat_type[di->bat->batt_id].
					maint_b_vol_lvl)  {
				ab8500_chargalg_state_to(di,
						STATE_MAINTENANCE_B_INIT);
			}
		}
		break;

	case STATE_MAINTENANCE_A_INIT:
		ab8500_chargalg_stop_safety_timer(di);
		ab8500_chargalg_start_maintenance_timer(di,
			di->bat->bat_type[
				di->bat->batt_id].maint_a_chg_timer_h);
		ab8500_chargalg_start_charging(di,
			di->bat->bat_type[
				di->bat->batt_id].maint_a_vol_lvl,
			di->bat->bat_type[
				di->bat->batt_id].maint_a_cur_lvl);
		ab8500_chargalg_state_to(di, STATE_MAINTENANCE_A);
		di->maint_state = MAINT_B;
		power_supply_changed(&di->chargalg_psy);
		/* Intentional fallthrough*/

	case STATE_MAINTENANCE_A:
		if (di->events.maintenance_timer_expired) {
			ab8500_chargalg_stop_maintenance_timer(di);
			ab8500_chargalg_state_to(di,
				STATE_WAIT_FOR_RECHARGE_INIT);
		}
		break;

	case STATE_MAINTENANCE_B_INIT:
		ab8500_chargalg_start_maintenance_timer(di,
			di->bat->bat_type[
				di->bat->batt_id].maint_b_chg_timer_h);
		ab8500_chargalg_start_charging(di,
			di->bat->bat_type[
				di->bat->batt_id].maint_b_vol_lvl,
			di->bat->bat_type[
				di->bat->batt_id].maint_b_cur_lvl);
		ab8500_chargalg_state_to(di, STATE_MAINTENANCE_B);
		power_supply_changed(&di->chargalg_psy);
		/* Intentional fallthrough*/

	case STATE_MAINTENANCE_B:
		if (di->events.maintenance_timer_expired) {
			ab8500_chargalg_stop_maintenance_timer(di);
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		}
		break;

	case STATE_TEMP_LOWHIGH_INIT:
#ifndef BATT_40DC_800MA
		ab8500_chargalg_start_charging(di,
			di->bat->bat_type[
				di->bat->batt_id].low_high_vol_lvl,
			di->bat->bat_type[
				di->bat->batt_id].low_high_cur_lvl);
#else // BATT_40DC_800MA
		ab8500_chargalg_start_charging(di,
			di->bat->bat_type[
				di->bat->batt_id].low_high_vol_lvl,
			800);
#endif
		ab8500_chargalg_stop_maintenance_timer(di);
		di->charge_status = POWER_SUPPLY_STATUS_CHARGING;
		ab8500_chargalg_state_to(di, STATE_TEMP_LOWHIGH);
		power_supply_changed(&di->chargalg_psy);
		/* Intentional fallthrough */

	case STATE_TEMP_LOWHIGH:
		if (!di->events.btemp_lowhigh)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

#ifdef BATT_40DC_800MA
		case STATE_TEMP_800MA_INIT:
			ab8500_chargalg_start_charging(di,
				di->bat->bat_type[
					di->bat->batt_id].normal_vol_lvl,
				800);
			ab8500_chargalg_stop_maintenance_timer(di);
			di->charge_status = POWER_SUPPLY_STATUS_CHARGING;
			ab8500_chargalg_state_to(di, STATE_TEMP_800MA);
			power_supply_changed(&di->chargalg_psy);
			/* Intentional fallthrough */
	
		case STATE_TEMP_800MA:
			if (!di->events.btemp_800mA)
				ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
			break;
#endif
	
	case STATE_WD_EXPIRED_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_WD_EXPIRED);
		/* Intentional fallthrough */

	case STATE_WD_EXPIRED:
		if (!di->events.ac_wd_expired &&
				!di->events.usb_wd_expired)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;

	case STATE_TEMP_UNDEROVER_INIT:
		ab8500_chargalg_stop_charging(di);
		ab8500_chargalg_state_to(di, STATE_TEMP_UNDEROVER);
		/* Intentional fallthrough */

	case STATE_TEMP_UNDEROVER:
		if (!di->events.btemp_underover)
			ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
		break;
	}

	/* Start charging directly if the new state is a charge state */
	if (di->charge_state == STATE_NORMAL_INIT ||
			di->charge_state == STATE_MAINTENANCE_A_INIT ||
			di->charge_state == STATE_MAINTENANCE_B_INIT ||
			di->charge_state == STATE_WAIT_FOR_RECHARGE_INIT)
		queue_work(di->chargalg_wq, &di->chargalg_work);
}

/**
 * ab8500_chargalg_periodic_work() - Periodic work for the algorithm
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for the charging algorithm
 */
static void ab8500_chargalg_periodic_work(struct work_struct *work)
{
	struct ab8500_chargalg *di = container_of(work,
		struct ab8500_chargalg, chargalg_periodic_work.work);

	ab8500_chargalg_algorithm(di);

	/*
	 * If a charger is connected then the battery has to be monitored
	 * frequently, else the work can be delayed.
	 */
	if (di->chg_info.conn_chg)
		queue_delayed_work(di->chargalg_wq,
			&di->chargalg_periodic_work,
			di->bat->interval_charging * HZ);
	else
		queue_delayed_work(di->chargalg_wq,
			&di->chargalg_periodic_work,
			di->bat->interval_not_charging * HZ);
}

/**
 * ab8500_chargalg_wd_work() - periodic work to kick the charger watchdog
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for kicking the charger watchdog
 */
static void ab8500_chargalg_wd_work(struct work_struct *work)
{
	int ret;
	int refresh_time;

	struct ab8500_chargalg *di = container_of(work,
		struct ab8500_chargalg, chargalg_wd_work.work);

	pr_debug(DRIVER_ZONE "ab8500_chargalg_wd_work\n");

	ret = ab8500_chargalg_kick_watchdog(di);
	if (ret < 0)
		BATT_ERR("failed to kick watchdog");

	if (di->chg_info.online_chg & AC_CHG)
		refresh_time = di->ac_chg->wdt_refresh;
	else if (di->chg_info.online_chg & USB_CHG)
		refresh_time = di->usb_chg->wdt_refresh;
	else
		refresh_time = CHG_WD_INTERVAL;

	queue_delayed_work(di->chargalg_wq,
		&di->chargalg_wd_work, refresh_time);
}

/* HTC_KER_START, ken, phone_call */
/*
 * ab8500_chargalg_phone_call_work() - periodic work to set limit current during phone call
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for setting limit current during phone call
 */
static void ab8500_chargalg_phone_call_work(struct work_struct *work)
{
	int ret;
	int refresh_time;

	struct ab8500_chargalg *di = container_of(work,
		struct ab8500_chargalg, phone_call_work.work);

	BATT_LOG("phone_call_work");

	if (!poweralg.is_cable_in) {
		BATT_LOG("return due to cable is not existed");
		return;
	}

	if (!di->is_start_chg) {
		BATT_LOG("return due to charging is not started");
		return;
	}

	if (di->charge_state == STATE_NORMAL && !di->maintenance_chg) // add full flag to fix state error when phone call and full charge at the same time
		ab8500_chargalg_state_to(di, STATE_NORMAL_INIT);
	else if (di->charge_state == STATE_TEMP_LOWHIGH)
		ab8500_chargalg_state_to(di, STATE_TEMP_LOWHIGH_INIT);
#ifdef BATT_40DC_800MA
	else if (di->charge_state == STATE_TEMP_800MA)
		ab8500_chargalg_state_to(di, STATE_TEMP_800MA_INIT);
#endif
	else {
		BATT_LOG("state(%d), is not in charging state", di->charge_state);
		return;
	}

	BATT_LOG("change to new state(%d) to modify limit current", di->charge_state);
	queue_work(di->chargalg_wq, &di->chargalg_work);
}
/* HTC_KER_END */

/**
 * ab8500_chargalg_work() - Work to run the charging algorithm instantly
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for calling the charging algorithm
 */
static void ab8500_chargalg_work(struct work_struct *work)
{
	struct ab8500_chargalg *di = container_of(work,
		struct ab8500_chargalg, chargalg_work);

	ab8500_chargalg_algorithm(di);
}

/**
 * ab8500_chargalg_get_property() - get the chargalg properties
 * @psy:	pointer to the power_supply structure
 * @psp:	pointer to the power_supply_property structure
 * @val:	pointer to the power_supply_propval union
 *
 * This function gets called when an application tries to get the
 * chargalg properties by reading the sysfs files.
 * status:     charging/discharging/full/unknown
 * health:     health of the battery
 * Returns error code in case of failure else 0 on success
 */
static int ab8500_chargalg_get_property(struct power_supply *psy,
	enum power_supply_property psp,
	union power_supply_propval *val)
{
	struct ab8500_chargalg *di;

	di = to_ab8500_chargalg_device_info(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = di->charge_status;
		/* HTC_KER_START ken, meet UI behavior when unknown battery charging */
		if (di->bat->batt_id == 0)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		/* HTC_KER_END */
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		if (di->events.batt_ovv) {
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		} else if (di->events.btemp_underover) {
			if (di->batt_data.temp <= di->bat->temp_under)
				val->intval = POWER_SUPPLY_HEALTH_OVERHEAT; // POWER_SUPPLY_HEALTH_COLD; // framework issue, all projects sent the same value when temperature is low.
			else
				val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		} else if (di->charge_state == STATE_SAFETY_TIMER_EXPIRED ||
				di->charge_state ==
				STATE_SAFETY_TIMER_EXPIRED_INIT) {
			val->intval = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		} else {
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		}
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* HTC_KER_START ken, porting from FIT#U */
static int ab8500_chargalg_get_property_2(struct power_supply *psy,
	enum power_supply_property psp,
	union power_supply_propval *val)
{
#if 0
	struct ab8500_chargalg *di;

	di = to_ab8500_chargalg_device_info(psy);
#endif

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = poweralg.charge_state;
		/* HTC_KER_START ken, meet UI behavior when unknown battery charging */
		if (g_di->bat->batt_id == 0)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		/* HTC_KER_END */
		break;
	case POWER_SUPPLY_PROP_HEALTH:
#if 0
		if (di->events.batt_ovv) {
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		} else if (di->events.btemp_underover) {
			if (di->batt_data.temp <= di->bat->temp_under)
				val->intval = POWER_SUPPLY_HEALTH_COLD;
			else
				val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		} else {
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		}
#else /* HTC_KER_START, ken, flash LED while temperature over 48 dC */
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		if (htc_battery_get_low_high_temp_event()) {
			if (htc_battery_get_temp() > 45)
				val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
			else if (htc_battery_get_temp() <= 0)
				val->intval = POWER_SUPPLY_HEALTH_OVERHEAT; // POWER_SUPPLY_HEALTH_COLD; // framework issue, all projects sent the same value when temperature is low.
			else
				val->intval = POWER_SUPPLY_HEALTH_GOOD;
		}
#endif /* HTC_KER_END */
		break;
	default:
		return -EINVAL;
	}
	return 0;
}
/* HTC_KER_END ken, porting from FIT#U */

/* Exposure to the sysfs interface */

/**
 * ab8500_chargalg_sysfs_show() - sysfs show operations
 * @kobj:      pointer to the struct kobject
 * @attr:      pointer to the struct attribute
 * @buf:       buffer that holds the parameter to send to userspace
 *
 * Returns a buffer to be displayed in user space
 */
static ssize_t ab8500_chargalg_sysfs_show(struct kobject *kobj,
	struct attribute *attr, char *buf)
{
	struct ab8500_chargalg *di = container_of(kobj,
		struct ab8500_chargalg, chargalg_kobject);

	if ((di->susp_status.ac_suspended == true) &&
		(di->susp_status.usb_suspended == true))
		return sprintf(buf, "0\n");
	else
		return sprintf(buf, "1\n");
}

/**
 * ab8500_chargalg_sysfs_charger() - sysfs store operations
 * @kobj:      pointer to the struct kobject
 * @attr:      pointer to the struct attribute
 * @buf:       buffer that holds the parameter passed from userspace
 * @length:    length of the parameter passed
 *
 * Returns length of the buffer(input taken from user space) on success
 * else error code on failure
 * The operation to be performed on passing the parameters from the user space.
 */
static ssize_t ab8500_chargalg_sysfs_charger(struct kobject *kobj,
	struct attribute *attr, const char *buf, size_t length)
{
	struct ab8500_chargalg *di = container_of(kobj,
		struct ab8500_chargalg, chargalg_kobject);
	long int param;
	int ac_usb;
	int ret;
	char entry = *attr->name;

	BATT_LOG("chargalg_sysfs_charger");

	switch (entry) {
	case 'c':
		ret = strict_strtol(buf, 10, &param);
		if (ret < 0)
			return ret;

		ac_usb = param;
		BATT_LOG("ac_usb = %d", ac_usb);
		switch (ac_usb) {
		case 0:
			/* Disable charging */
			di->susp_status.ac_suspended = true;
			di->susp_status.usb_suspended = true;
			di->susp_status.suspended_change = true;
			/* Trigger a state change */
			queue_work(di->chargalg_wq,
				&di->chargalg_work);
			break;
		case 1:
			/* Enable AC Charging */
			di->susp_status.ac_suspended = false;
			di->susp_status.suspended_change = true;
			/* Trigger a state change */
			queue_work(di->chargalg_wq,
				&di->chargalg_work);
			break;
		case 2:
			/* Enable USB charging */
			di->susp_status.usb_suspended = false;
			di->susp_status.suspended_change = true;
			/* Trigger a state change */
			queue_work(di->chargalg_wq,
				&di->chargalg_work);
			break;
		default:
			dev_info(di->dev, "Wrong input\n"
				"Enter 0. Disable AC/USB Charging\n"
				"1. Enable AC charging\n"
				"2. Enable USB Charging\n");
		};
		break;
	};
	return strlen(buf);
}

static struct attribute ab8500_chargalg_en_charger = \
{
	.name = "chargalg",
	.mode = S_IRUGO | S_IWUSR,
};

static struct attribute *ab8500_chargalg_chg[] = {
	&ab8500_chargalg_en_charger,
	NULL
};

const struct sysfs_ops ab8500_chargalg_sysfs_ops = {
	.show = ab8500_chargalg_sysfs_show,
	.store = ab8500_chargalg_sysfs_charger,
};

static struct kobj_type ab8500_chargalg_ktype = {
	.sysfs_ops = &ab8500_chargalg_sysfs_ops,
	.default_attrs = ab8500_chargalg_chg,
};

/**
 * ab8500_chargalg_sysfs_exit() - de-init of sysfs entry
 * @di:                pointer to the struct ab8500_chargalg
 *
 * This function removes the entry in sysfs.
 */
static void ab8500_chargalg_sysfs_exit(struct ab8500_chargalg *di)
{
	kobject_del(&di->chargalg_kobject);
}

/**
 * ab8500_chargalg_sysfs_init() - init of sysfs entry
 * @di:                pointer to the struct ab8500_chargalg
 *
 * This function adds an entry in sysfs.
 * Returns error code in case of failure else 0(on success)
 */
static int ab8500_chargalg_sysfs_init(struct ab8500_chargalg *di)
{
	int ret = 0;

	ret = kobject_init_and_add(&di->chargalg_kobject,
		&ab8500_chargalg_ktype,
		NULL, "ab8500_chargalg");
	if (ret < 0)
		BATT_ERR("failed to create sysfs entry");

	return ret;
}
/* Exposure to the sysfs interface <<END>> */

#if defined(CONFIG_PM)
static int ab8500_chargalg_resume(struct platform_device *pdev)
{
	struct ab8500_chargalg *di = platform_get_drvdata(pdev);

	/* Kick charger watchdog if charging (any charger online) */
	if (di->chg_info.online_chg)
		queue_delayed_work(di->chargalg_wq, &di->chargalg_wd_work, 0);

	/*
	 * Run the charging algorithm directly to be sure we don't
	 * do it too seldom
	 */
	queue_delayed_work(di->chargalg_wq, &di->chargalg_periodic_work, 0);

	return 0;
}

static int ab8500_chargalg_suspend(struct platform_device *pdev,
	pm_message_t state)
{
	struct ab8500_chargalg *di = platform_get_drvdata(pdev);

	if (di->chg_info.online_chg)
		cancel_delayed_work_sync(&di->chargalg_wd_work);

	cancel_delayed_work_sync(&di->chargalg_periodic_work);

	return 0;
}
#else
#define ab8500_chargalg_suspend      NULL
#define ab8500_chargalg_resume       NULL
#endif

/* HTC_KER_START : battery alarm */
#ifdef CONFIG_HAS_EARLYSUSPEND
static void ab8500_chargalg_late_resume(struct early_suspend *data)
{
	/* BATT_LOG("ab8500_chargalg_late_resume!"); */
	if (slow_poll) {
		alarm_cancel(&ab8500_chargalg_alarm);
		slow_poll = 0;
	}
}

static void ab8500_chargalg_early_suspend(struct early_suspend *data)
{
	/* BATT_LOG("ab8500_chargalg_early_suspend! (percentage = %d)", g_di->batt_data.percent); */
	ab8500_chargalg_program_alarm(
		(g_di->batt_data.percent <= 5) ?
		600/*(config.polling_time_extension1_sec)*/ :
		3600/*(config.polling_time_extension2_sec)*/ );
	slow_poll = 1;
}
#endif
/* HTC_KER_END : battery alarm */

static int __devexit ab8500_chargalg_remove(struct platform_device *pdev)
{
	struct ab8500_chargalg *di = platform_get_drvdata(pdev);

	/* sysfs interface to enable/disbale charging from user space */
	ab8500_chargalg_sysfs_exit(di);

	/* Delete the work queue */
	destroy_workqueue(di->chargalg_wq);

	flush_scheduled_work();
	power_supply_unregister(&di->chargalg_psy);
	power_supply_unregister(&htc_batt_info.batt_psy); /* HTC_KER_ADD ken, porting from FIT#U */
	platform_set_drvdata(pdev, NULL);
	/* HTC_KER_START : battery alarm */
	unregister_early_suspend(&batt_alarm_early_suspend);
	wake_lock_destroy(&batt_alarm_wake_lock);
	/* HTC_KER_END : battery alarm */
	kfree(di);

	return 0;
}

/* HTC_KER_START ken, porting from FIT#U */
void ab8500_chargalg_update_adc(int update_adc, struct battery_data *update_batt_data)
{
	u8 is_changed = 0;

	if (!is_init)	return; /* HTC_KEN_ADD, ken */

	if (update_adc & ADC_ID) {
		/* BATT_LOG("%s update ADC_ID\n", __func__); */

		poweralg.battery.id_adc = update_batt_data->id_adc;
		poweralg.battery.id_volt = update_batt_data->id_volt;
		poweralg.battery.id_ohm = update_batt_data->id_ohm;
		poweralg.battery.id_index = update_batt_data->id_index;
		is_changed = 1;
	}

	if (update_adc & ADC_TEMP) {
		/* BATT_LOG("%s update ADC_TEMP\n", __func__); */

		poweralg.battery.temp_adc = update_batt_data->temp_adc;
		poweralg.battery.temp_volt = update_batt_data->temp_volt;
		poweralg.battery.temp_ohm = update_batt_data->temp_ohm;
		poweralg.battery.temp_index = update_batt_data->temp_index;
		is_changed = 1;
	}

	if (update_adc & ADC_VOLTAGE) {
		/* BATT_LOG("%s update ADC_VOLTAGE\n", __func__); */

		poweralg.battery.voltage_adc = update_batt_data->voltage_adc;
		poweralg.battery.voltage_mV = update_batt_data->voltage_mV;
		is_changed = 1;
	}

	/* HTC_KER_START, ken, add to show on Battery View & log */
	if (update_adc & FG_PARAM) {
		poweralg.battery.MBI = update_batt_data->MBI;
		poweralg.battery.RARC_01p = update_batt_data->RARC_01p;
		poweralg.battery.temp_01c = update_batt_data->temp_01c;
		poweralg.battery.charge_counter_mAh = update_batt_data->charge_counter_mAh;
		poweralg.battery.charge_full_real_mAh = update_batt_data->charge_full_real_mAh;
		poweralg.battery.voltage_mV = update_batt_data->voltage_mV;
		poweralg.battery.current_mA = update_batt_data->current_mA;
		poweralg.battery.pd_m = update_batt_data->pd_m;
		poweralg.battery.KADC_01p = update_batt_data->KADC_01p;
		poweralg.battery.fst_V = update_batt_data->fst_V;
		poweralg.battery.fst_I = update_batt_data->fst_I;
		poweralg.battery.fst_T = update_batt_data->fst_T;
		poweralg.battery.fst_P = update_batt_data->fst_P;
		is_changed = 1;
	}
	/* HTC_KER_END */

/*	if (is_changed == 1)
		power_supply_changed(&htc_batt_info.batt_psy);
*/
}

/* +++ porting from ds2746_battery.c */
ssize_t htc_battery_show_attr(struct device_attribute *attr, char *buf)
{
	int len = 0;
	if (!strcmp(attr->attr.name, "batt_attr_text")) {
		len += scnprintf(buf +
				len,
				PAGE_SIZE -
				len,
				"Temp_adc: %d;\n"
				"Temp_volt: %d;\n"
				"Temp_resist: %d;\n"
				"Temp: %d;\n"
				"Battery_ID_adc: %d;\n"
				"Battery_ID_volt: %d;\n"
				"Battery_ID_resist: %d;\n"
				"Battery_ID: %d;\n"
				"VBUS_AC: %d;\n"
				"VBUS_USB: %d;\n"
				"Percentage(%%): %d;\n"
				"R_Percentage(%%): %d;\n"
				"RP(%%): %d;\n"
				"RARC(%%): %d;\n"
				"MBI(%%): %d;\n"
				"KADC(VCBI)(%%): %d;\n"
				"V_MBAT(adc): %d;\n"
				"V_MBAT(mV): %d;\n"
/*				"Battery_ID: %d;\n" */
				"pd_M: %d;\n"
				"Current(mA): %d;\n"
				"Temp: %d;\n"
				"Charging_source: %d;\n"
				"Charging_enable: %d;\n"
				"ACR(u%%): %d;\n"
				"FULL(mAh): %d;\n"
				"1st_V(mV): %d;\n"
				"1st_I(mA): %d;\n"
				"1st_T(dC): %d;\n"
				"1st_P(%%): %d;\n"
				"protect_flags: %d%d%d%d%d%d;\n"
				"config_dbg: %d%d%d%d%d%d;\n",
				poweralg.battery.temp_adc,
				poweralg.battery.temp_volt,
				poweralg.battery.temp_ohm,
				poweralg.battery.temp_index,
				poweralg.battery.id_adc,
				poweralg.battery.id_volt,
				poweralg.battery.id_ohm,
				poweralg.battery.id_index,
				poweralg.battery.vbus_ac,  /* HTC_KER_ADD, ken, monitor VBUS */
				poweralg.battery.vbus_usb,  /* HTC_KER_ADD, ken, monitor VBUS */
#if 1
				poweralg.capacity_01p / 10, /*CEILING(X, 10);*/
#else
				CEILING(poweralg.capacity_01p, 10),
#endif
				htc_batt_info.rep.capacity, /* HTC_KER_ADD, ken, to cmopare the real % & reported % */
				poweralg.battery.RP_KADC / 10,
#if 1
				poweralg.battery.RARC_01p / 10, /*CEILING(X, 10);*/
#else
				CEILING(poweralg.battery.RARC_01p, 10),
#endif
				poweralg.battery.MBI,
				poweralg.battery.KADC_01p / 10, /*CEILING(X, 10);*/
				poweralg.battery.voltage_adc,
				poweralg.battery.voltage_mV,
/*				poweralg.battery.id_index, */
				poweralg.battery.pd_m,
				poweralg.battery.current_mA,
				poweralg.battery.temp_01c / 10, /*CEILING(X, 10);*/
				poweralg.charging_source,
				poweralg.charging_enable,
				poweralg.battery.charge_counter_mAh,
				poweralg.battery.charge_full_real_mAh,
#if 0
				poweralg.fst_discharge_capacity_01p / 10, /*CEILING(X, 10);*/
				0, /* poweralg.fst_discharge_acr_mAh, */
#else
				poweralg.battery.fst_V,
				poweralg.battery.fst_I,
				poweralg.battery.fst_T,
				poweralg.battery.fst_P,
#endif
				poweralg.protect_flags.is_charging_enable_available,
				poweralg.protect_flags.is_charging_high_current_avaialble,
				0, /* poweralg.protect_flags.is_battery_dead, */
				poweralg.protect_flags.is_temperature_fault,
				0, /* poweralg.protect_flags.is_charging_reverse_protect, */
				0, /* poweralg.is_software_charger_timeout, */
				config.debug_disable_shutdown,
				config.debug_disable_temp_protect,
				config.debug_disable_hw_timer,
				config.debug_always_predict,
				config.debug_always_charger_on,
				config.debug_enable_fake_percentage
		);
	}
	return len;
}
/* --- porting from ds2746_battery.c */

/* +++ porting from htc_battery.c */
static ssize_t htc_battery_show_batt_attr(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
#if 0
	switch (htc_batt_info.guage_driver) {
	case GUAGE_MODEM:
#ifdef CONFIG_HTC_BATTCHG_SMEM
		return htc_battery_show_smem(dev, attr, buf);
#endif
		break;
	case GUAGE_DS2784:
	case GUAGE_DS2746:
		return htc_batt_info.func_show_batt_attr(attr, buf);
		break;
	}
#else
	return htc_battery_show_attr(attr, buf);
#endif
	return 0;
}

#define HTC_BATTERY_ATTR(_name)							\
{										\
	.attr = { .name = #_name, .mode = S_IRUGO/*, .owner = THIS_MODULE*/ },	\
	.show = htc_battery_show_property,					\
	.store = NULL,								\
}

static struct device_attribute htc_battery_attrs[] = {
	HTC_BATTERY_ATTR(batt_id),
	HTC_BATTERY_ATTR(batt_vol),
	HTC_BATTERY_ATTR(batt_temp),
	HTC_BATTERY_ATTR(batt_current),
	HTC_BATTERY_ATTR(charging_source),
	HTC_BATTERY_ATTR(charging_enabled),
	HTC_BATTERY_ATTR(full_bat),
	HTC_BATTERY_ATTR(over_vchg),
	HTC_BATTERY_ATTR(batt_state),
	HTC_BATTERY_ATTR(capacity),
	__ATTR(batt_attr_text, S_IRUGO, htc_battery_show_batt_attr, NULL),
};

enum {
	BATT_ID = 0,
	BATT_VOL,
	BATT_TEMP,
	BATT_CURRENT,
	CHARGING_SOURCE,
	CHARGING_ENABLED,
	FULL_BAT,
	OVER_VCHG,
	BATT_STATE,
	CAPACITY
};

/* HTC_KER_START, ken, full_level */
/*
*	For PA and QA test
*	0x10-> fake temp to 250
*	0x11-> dump reg for PYD-TD
*	0x12->TBD if needed
*	....
*/
static ssize_t htc_battery_debug_flag(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
#if 0
	int res;
	unsigned long debug_flag;
	/* consider using strict_strtoul in preference to simple_strtoul */
	/* debug_flag = simple_strtoul(buf, NULL, 10); */
	res = strict_strtoul(buf, 10, &debug_flag); /* HTC_KER_MOD, ken fix wrong params */
	if (res < 0)
		return res;

	if (debug_flag > 100 || debug_flag == 0)
		return -EINVAL;

	if (debug_flag == 17) { /* 0x11 */
		schedule_delayed_work(&dump_reg_work, 0);
		return 0;
	}

	mutex_lock(&htc_batt_info.lock);
	blocking_notifier_call_chain(&cable_status_notifier_list,
		debug_flag, 0);
	mutex_unlock(&htc_batt_info.lock);
#endif
	return 0;
}

static ssize_t htc_battery_charger_stat(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	int i = 0;
#if 0
	i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n", charger_ctrl_stat);
#endif
	return i;
}

static ssize_t htc_battery_charger_switch(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
#if 0
	int rc;
	unsigned long enable = 0;

	/* consider using strict_strtoul in preference to simple_strtoul */
	/* enable = simple_strtoul(buf, NULL, 10); */
	rc = strict_strtoul(buf, 10, &enable); /* HTC_KER_MOD, ken fix wrong params */
	if (rc < 0)
		return rc;

	if (enable >= END_CHARGER)
		return -EINVAL;

	mutex_lock(&htc_batt_info.rpc_lock);
	rc = htc_rpc_charger_switch(enable);
	mutex_unlock(&htc_batt_info.rpc_lock);
	if (rc < 0)
		return rc;

	alarm_cancel(&batt_charger_ctrl_alarm);
	charger_ctrl_stat = (unsigned int)enable;
#endif
	return count;
}

static ssize_t htc_battery_charger_timer(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
#if 0
	int rc;
	unsigned long time_out = 0;
	ktime_t interval;
	ktime_t next_alarm;

	/* consider using strict_strtoul in preference to simple_strtoul */
	/* time_out = simple_strtoul(buf, NULL, 10); */
	rc = strict_strtoul(buf, 10, &time_out); /* HTC_KER_MOD, ken fix wrong params */
	if (rc < 0)
		return rc;

	if (time_out > 65536)
		return -EINVAL;

	if (time_out > 0) {
		rc = htc_rpc_charger_switch(STOP_CHARGER);
		if (rc < 0)
			return rc;
		interval = ktime_set(time_out, 0);
		next_alarm = ktime_add(alarm_get_elapsed_realtime(), interval);
		alarm_start_range(&batt_charger_ctrl_alarm,
					next_alarm, next_alarm);
		charger_ctrl_stat = STOP_CHARGER;
	} else if (time_out == 0) {
		rc = htc_rpc_charger_switch(ENABLE_CHARGER);
		if (rc < 0)
			return rc;
		alarm_cancel(&batt_charger_ctrl_alarm);
		charger_ctrl_stat = ENABLE_CHARGER;
	}
#endif
	return count;
}

/* HTC_KER_START, ken, add full_level read function */
static ssize_t htc_battery_get_full_level(struct device *dev,
                                        struct device_attribute *attr,
                                        char *buf)
{
	sprintf(buf, "%d", htc_batt_info.rep.full_level);

	return sizeof(buf);
}
/* HTC_KER_END */

static ssize_t htc_battery_set_full_level(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int rc = 0;
	unsigned long percent = 100;

	/* consider using strict_strtoul in preference to simple_strtoul */
	/* percent = simple_strtoul(buf, NULL, 10); */
	rc = strict_strtoul(buf, 10, &percent); /* HTC_KER_MOD, ken fix wrong params */
	BATT_LOG("set_full_level = %d", percent);
	if (rc< 0)
		return rc;

	if (percent > 100 || percent == 0)
		return -EINVAL;

/*
	switch (htc_batt_info.guage_driver) {
	case GUAGE_MODEM:
		mutex_lock(&htc_batt_info.rpc_lock);
		htc_batt_info.rep.full_level = percent;
		rc = htc_rpc_set_full_level(percent);
		mutex_unlock(&htc_batt_info.rpc_lock);
		break;
	case GUAGE_DS2784:
	case GUAGE_DS2746:
		if (htc_full_level_flag == 0) {
*/
			mutex_lock(&htc_batt_info.lock);
			htc_full_level_flag = (percent == 100) ? 0 : 1;
			htc_batt_info.rep.full_level = percent;

//			blocking_notifier_call_chain(&cable_status_notifier_list,
//					0xff, (void *) &htc_batt_info.rep.full_level);

			mutex_unlock(&htc_batt_info.lock);
//		}
		rc = 0;
/*
		break;
	}
*/

	return count; /* HTC_KER_MOD, ken, modify return value to fix the fail to write issue */
}

/* HTC_KER_START, ken, phone_call */
static ssize_t htc_battery_get_phone_call(struct device *dev,
                                        struct device_attribute *attr,
                                        char *buf)
{
	int phone_call = 0;

	if (g_di == NULL)	return 0;

	phone_call = (g_di->is_phone_call == true) ? 1 : 0;

	BATT_LOG("g_di->is_phone_call = %d", g_di->is_phone_call);
	sprintf(buf, "%d\n", phone_call);

	return strlen(buf);
}

static ssize_t htc_battery_set_phone_call(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	unsigned long phone_call = 0;
	bool is_phone_call = false;
	int rc = 0;

	rc = strict_strtoul(buf, 10, &phone_call);
	if (rc) 	return rc;

	if (!g_di) {
		BATT_LOG("g_di is not ready");
		return count;
	}

	BATT_LOG("set context phone_call=%lu", phone_call);

	is_phone_call = (phone_call != 0) ? true : false;

	if (is_phone_call != g_di->is_phone_call) {
		g_di->is_phone_call = is_phone_call;
		queue_work(g_di->chargalg_wq, &g_di->phone_call_work);
	} else
		BATT_LOG("phone_call status is not changed");

	return count;
}
/* HTC_KER_END */

static struct device_attribute htc_set_delta_attrs[] = {
//	__ATTR(delta, S_IWUSR | S_IWGRP, NULL, htc_battery_set_delta),
	__ATTR(full_level, S_IWUSR | S_IWGRP, htc_battery_get_full_level,
						htc_battery_set_full_level),
/*
	__ATTR(batt_debug_flag, S_IWUSR | S_IWGRP, NULL,
						htc_battery_debug_flag),
	__ATTR(charger_control, S_IWUSR | S_IWGRP, htc_battery_charger_stat,
						htc_battery_charger_switch),
	__ATTR(charger_timer, S_IWUSR | S_IWGRP, NULL,
						htc_battery_charger_timer),
*/
	__ATTR(phone_call, S_IWUSR | S_IWGRP, htc_battery_get_phone_call,
						htc_battery_set_phone_call), /* HTC_KER_ADD, ken, phone_call */
};
/* HTC_KER_END, ken */

static int htc_battery_create_attrs(struct device *dev)
{
	int i = 0, j = 0, rc = 0;

	for (i = 0; i < ARRAY_SIZE(htc_battery_attrs); i++) {
		rc = device_create_file(dev, &htc_battery_attrs[i]);
		if (rc)
			goto htc_attrs_failed;
	}

	for (j = 0; j < ARRAY_SIZE(htc_set_delta_attrs); j++) {
		rc = device_create_file(dev, &htc_set_delta_attrs[j]);
		if (rc)
			goto htc_delta_attrs_failed;
	}

	goto succeed;

htc_attrs_failed:
	while (i--)
		device_remove_file(dev, &htc_battery_attrs[i]);
htc_delta_attrs_failed:
	while (j--)
		device_remove_file(dev, &htc_set_delta_attrs[j]);
succeed:
	return rc;
}

static ssize_t htc_battery_show_property(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	int i = 0;
	const ptrdiff_t off = attr - htc_battery_attrs;

	/* rpc lock is used to prevent two threads from calling
	 * into the get info rpc at the same time
	 */

	mutex_lock(&htc_batt_info.rpc_lock);
	/* check cache time to decide if we need to update */
	if (htc_batt_info.update_time &&
			time_before(jiffies, htc_batt_info.update_time +
			msecs_to_jiffies(1000))) {
		/* BATT_LOG("%s: use cached values", __func__); */
		goto dont_need_update;
	}

	/* if (!update_batt_info()) */
		htc_batt_info.update_time = jiffies;

dont_need_update:
	mutex_unlock(&htc_batt_info.rpc_lock);

	mutex_lock(&htc_batt_info.lock);
	switch (off) {
	case BATT_ID:
		/* HTC_KER_START ken, meet UI behavior when unknown battery charging */
		if (htc_batt_info.rep.batt_id == 0)
			i += scnprintf(buf + i, PAGE_SIZE - i, "255\n");
		else 
		/* HTC_KER_END */
			i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
				       htc_batt_info.rep.batt_id);
		break;
	case BATT_VOL:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.batt_vol * 1000); /* HTC_KER_MOD, ken, make *#*#4636#*#* show correct voltage value */
		break;
	case BATT_TEMP:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.batt_temp * 10); /* HTC_KER_MOD, ken 2012.07.10 */
		break;
	case BATT_CURRENT:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.batt_current);
		break;
	case CHARGING_SOURCE:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.charging_source);
		break;
	case CHARGING_ENABLED:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.charging_enabled);
		break;
	case FULL_BAT:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.full_bat);
		break;
	case OVER_VCHG:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.over_vchg);
		break;
	case BATT_STATE:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.batt_state);
		break;
	case CAPACITY:
		i += scnprintf(buf + i, PAGE_SIZE - i, "%d\n",
			       htc_batt_info.rep.capacity);
		break;
	default:
		i = -EINVAL;
	}
	mutex_unlock(&htc_batt_info.lock);

#if 0
	if (htc_batt_debug_mask & HTC_BATT_DEBUG_USER_QUERY) {
		if (i < 0)
			BATT_LOG("%s: battery: attribute is not supported: %d", __func__, off);
		else
			BATT_LOG("%s: battery: %s=%s", __func__, attr->attr.name, buf);
	}
#endif
	return i;
}

int htc_battery_update_change(struct ab8500_chargalg *di)
{
#if 0
	struct battery_info_reply new_batt_info_rep;
	int is_send_batt_uevent = 0, is_send_acusb_uevent = 0;
#endif

	/* MATT: this is not good to update batt_info like this */
#if 0
	ds2746_get_battery_info(&new_batt_info_rep);
#endif
	/* update batt_info */
	mutex_lock(&htc_batt_info.lock);
#if 0
	if (htc_batt_info.rep.charging_enabled != new_batt_info_rep.charging_enabled) {
		htc_batt_info.rep.charging_enabled = new_batt_info_rep.charging_enabled;
		is_send_acusb_uevent = 1;
		is_send_batt_uevent = 1;
	}
	if ((htc_batt_info.rep.level != new_batt_info_rep.level) ||
		(htc_batt_info.rep.batt_temp != new_batt_info_rep.batt_temp)) {
		htc_batt_info.rep.level = new_batt_info_rep.level;
		htc_batt_info.rep.batt_temp = new_batt_info_rep.batt_temp;
		htc_batt_info.rep.temp_fault = new_batt_info_rep.temp_fault;
		is_send_batt_uevent = 1;
	}
	if (force_update) {
		is_send_acusb_uevent = 1;
		is_send_batt_uevent = 1;
	}
#endif
	htc_batt_info.rep.batt_id = di->bat->batt_id;
	htc_batt_info.rep.batt_vol = di->batt_data.volt;
	htc_batt_info.rep.batt_temp = di->batt_data.temp;
	htc_batt_info.rep.batt_current = di->batt_data.inst_curr;
	/* HTC_KER_START, ken, full condition */
	if (di->batt_data.percent >= 100) {
		switch (di->charge_status) {
		case POWER_SUPPLY_STATUS_CHARGING: /* pre EOC */
			htc_batt_info.rep.capacity = 99;
			break;
		case POWER_SUPPLY_STATUS_FULL: /* EOC */
			htc_batt_info.rep.capacity = 100;
			break;
		default: /* not charging */
			if (is_charging_full)
				htc_batt_info.rep.capacity = 100;
			else
				htc_batt_info.rep.capacity = 99;
			// htc_batt_info.rep.capacity don't change
			break;
		}
	} else { // (di->batt_data.percent != 100)
		switch (di->charge_status) {
		case POWER_SUPPLY_STATUS_CHARGING: /* normal charging */
			htc_batt_info.rep.capacity = di->batt_data.percent;
			break;
		case POWER_SUPPLY_STATUS_FULL: /* EOC, recharging */
			htc_batt_info.rep.capacity = 100;
			break;
		default: /* not charging */
			htc_batt_info.rep.capacity = di->batt_data.percent;
			is_charging_full = false;
			break;
		}
	}
	/* HTC_KER_END */

	/* Set Fake percentage by writeconfig 6 8000 */
	if (debug_config.debug_enable_fake_percentage)
		htc_batt_info.rep.capacity = 70;

	switch (di->chg_info.charger_type) {
	case AC_CHG:
		htc_batt_info.rep.charging_source = 2;
		break;

	case USB_CHG:
		htc_batt_info.rep.charging_source = 1;
		break;

	default:
		htc_batt_info.rep.charging_source = 0;
		break;
	}

	if (di->chg_info.online_chg & AC_CHG)
		htc_batt_info.rep.charging_enabled = 2;
	else if (di->chg_info.online_chg & USB_CHG)
		htc_batt_info.rep.charging_enabled = 1;
	else
		htc_batt_info.rep.charging_enabled = 0;

	htc_batt_info.rep.full_bat = 1800; /* full battery mAh */

	if (di->charge_state == STATE_OVV_PROTECT
			|| di->charge_state == STATE_OVV_PROTECT_INIT)
		htc_batt_info.rep.over_vchg = 1;
	else
		htc_batt_info.rep.over_vchg = 0;

	htc_batt_info.rep.batt_state = poweralg.batt_state; /* 0: normal, 1:charge unknown state, 2:charge prediction statehtc_batt_info.rpe.o */

	poweralg.capacity_01p = di->batt_data.percent * 10;
	poweralg.battery.voltage_mV = di->batt_data.volt;
	poweralg.battery.id_index = di->bat->batt_id;
	poweralg.battery.current_mA = di->batt_data.inst_curr;
	poweralg.battery.vbus_ac = di->chg_info.ac_volt; /* HTC_KER_ADD, ken, monitor VBUS */
	poweralg.battery.vbus_usb = di->chg_info.usb_volt; /* HTC_KER_ADD, ken, monitor VBUS */
	poweralg.charging_source = htc_batt_info.rep.charging_source;
	poweralg.charging_enable = htc_batt_info.rep.charging_enabled;
	poweralg.charge_state = di->charge_status;

	power_supply_changed(&htc_batt_info.batt_psy); /* HTC_KER_ADD PoChien : fix charging status */

	mutex_unlock(&htc_batt_info.lock);
#if 0
	/* send uevent if need */
	if (is_send_batt_uevent) {
		power_supply_changed(&htc_power_supplies[CHARGER_BATTERY]);
		if (htc_batt_debug_mask & HTC_BATT_DEBUG_UEVT)
			BATT_LOG("power_supply_changed: battery");
	}
	if (is_send_acusb_uevent) {
		power_supply_changed(&htc_power_supplies[CHARGER_AC]);
		power_supply_changed(&htc_power_supplies[CHARGER_USB]);
		if (htc_batt_debug_mask & HTC_BATT_DEBUG_UEVT)
			BATT_LOG("power_supply_changed: ac/usb");
	}
#endif
	return 0;
}

/*  MBAT_IN interrupt handler	*/
extern void kernel_power_off(void);
static void mbat_in_func(struct work_struct *work);
static DECLARE_DELAYED_WORK(mbat_in_struct, mbat_in_func);
#define BAT_MV_OUT_RETRY        3

static void mbat_in_func(struct work_struct *work)
{
	static u8 recheck = 0;
	
	BATT_LOG("shut down device due to MBAT_IN interrupt, reckeck = %d", recheck);

	/* HTC_KER_START, ken */
	/* workaround for HW ESD issue */
	if (gpio_get_value(CP2_GPIO_MBAT_IN)
			== htc_batt_info.gpio_mbat_in_trigger_level) {
		if (recheck < BAT_MV_OUT_RETRY) {
			recheck++;
			schedule_delayed_work(&mbat_in_struct, msecs_to_jiffies(100));
			return;
		} /* else {
			// power off
		} */
	} else {
		BATT_LOG("shut down device failed due to MBAT_IN purse");
		recheck = 0;
		return;
	}

	recheck = 0;
	/* HTC_KER_END, ken */

#if 0
	if (htc_batt_info.charger == LINEAR_CHARGER)
		htc_batt_info.func_battery_charging_ctrl(DISABLE);
	else if (htc_batt_info.charger == SWITCH_CHARGER_TPS65200)
		tps_set_charger_ctrl(DISABLE);
#else
	if (g_di)
		ab8500_chargalg_stop_charging(g_di);
#endif
	kernel_power_off();
}

static irqreturn_t mbat_int_handler(int irq, void *data)
{
	struct htc_battery_info *pdata = data;

	BATT_LOG("%s", __func__);

	disable_irq_nosync(pdata->gpio_mbat_in);

	schedule_delayed_work(&mbat_in_struct, msecs_to_jiffies(50));

	return IRQ_HANDLED;
}
/*  MBAT_IN interrupt handler end   */
/* --- porting from htc_battery.c */
/* HTC_KER_END ken, porting from FIT#U */

static int __devinit ab8500_chargalg_probe(struct platform_device *pdev)
{
	struct ab8500_platform_data *plat;
	int ret = 0;

	struct ab8500_chargalg *di =
		kzalloc(sizeof(struct ab8500_chargalg), GFP_KERNEL);
	if (!di) {
		BATT_ERR("chargalg_probe, allocate di failed");
		return -ENOMEM;
	}

	BATT_LOG("chargalg_probe");

	if (!g_di) g_di = di; /* HTC_KER_MOD, ken, move to here */

	di->is_start_chg = false; /* HTC_KER_ADD, ken, phone_call */
	di->is_phone_call = false; /* HTC_KER_ADD, ken, phone_call */

	/* get parent data */
	di->dev = &pdev->dev;
	di->parent = dev_get_drvdata(pdev->dev.parent);

	plat = dev_get_platdata(di->parent->dev);

	/* get chargalg specific platform data */
	if (!plat->chargalg) {
		BATT_ERR("no chargalg platform data supplied");
		ret = -EINVAL;
		goto free_device_info;
	}
	di->pdata = plat->chargalg;

	/* get battery specific platform data */
	if (!plat->battery) {
		BATT_ERR("no battery platform data supplied");
		ret = -EINVAL;
		goto free_device_info;
	}
	di->bat = plat->battery;

	/* HTC_KER_START ken, porting from FIT#U */
	/* check function platform data */
	if (!plat->func) {
		BATT_ERR("no function platform data supplied");
		ret = -EINVAL;
		goto free_device_info;
	}
	power_alg_init(&debug_config);
	/* must set func hook after power_alg_init(). */
	poweralg.protect_flags.func_update_charging_protect_flag = plat->func->func_update_charging_protect_flag;
	/* HTC_KER_END ken, porting from FIT#U */

	/* chargalg supply */
	di->chargalg_psy.name = "ab8500_chargalg";
	di->chargalg_psy.type = POWER_SUPPLY_TYPE_BATTERY;
	di->chargalg_psy.properties = ab8500_chargalg_props;
	di->chargalg_psy.num_properties = ARRAY_SIZE(ab8500_chargalg_props);
	di->chargalg_psy.get_property = ab8500_chargalg_get_property;
	di->chargalg_psy.supplied_to = di->pdata->supplied_to;
	di->chargalg_psy.num_supplicants = di->pdata->num_supplicants;
	di->chargalg_psy.external_power_changed =
		ab8500_chargalg_external_power_changed;

	/* HTC_KER_START ken, porting from FIT#U */
	htc_batt_info.batt_psy.name = "battery";
	htc_batt_info.batt_psy.type = POWER_SUPPLY_TYPE_BATTERY;

	htc_batt_info.batt_psy.properties = ab8500_chargalg_props;
	htc_batt_info.batt_psy.num_properties = ARRAY_SIZE(ab8500_chargalg_props);
	htc_batt_info.batt_psy.get_property = ab8500_chargalg_get_property_2;

	/* init structure data member */
	htc_batt_info.update_time 	= jiffies;
	/* A9 will shutdown the phone if battery is pluged out, so this value is always 1.
	htc_batt_info.present 		= gpio_get_value(GPIO_TROUT_MBAT_IN);
	*/
	htc_batt_info.present 		= 1;

	/* +++ porting from htc_battery.c */
	htc_batt_info.rep.full_level = 100; /* HTC_KER_ADD, ken, full_level */
	htc_batt_info.gpio_mbat_in = GPIO_TO_IRQ(CP2_GPIO_MBAT_IN); /* TODO: get MBAT_IN GPIO from config */
	htc_batt_info.gpio_mbat_in_trigger_level = 1; /* TODO: get MBAT_IN trigger from config */

	/* MBAT_IN init */
	do {
		int rc = 1;
		INIT_DELAYED_WORK(&mbat_in_struct, mbat_in_func);
		if (htc_batt_info.gpio_mbat_in_trigger_level == 1)
			rc = request_irq(htc_batt_info.gpio_mbat_in,
					mbat_int_handler, IRQF_TRIGGER_RISING,
					"mbat_in", &htc_batt_info);
		else if (htc_batt_info.gpio_mbat_in_trigger_level == 0)
			rc = request_irq(htc_batt_info.gpio_mbat_in,
					mbat_int_handler, IRQF_TRIGGER_FALLING,
					"mbat_in", &htc_batt_info); /*IRQF_TRIGGER_LOW*/
		if (rc)
			BATT_ERR("request mbat_in irq failed! rc=%d", rc);
		else
			irq_set_irq_wake(htc_batt_info.gpio_mbat_in, 1);
	} while(0);
	/* --- porting from htc_battery.c */
	/* HTC_KER_END ken, porting from FIT#U */

	/* HTC_KER_START : battery alarm */
	alarm_init(&ab8500_chargalg_alarm,
		ANDROID_ALARM_ELAPSED_REALTIME_WAKEUP,
		ab8500_chargalg_battery_alarm);
#ifdef CONFIG_HAS_EARLYSUSPEND
	batt_alarm_early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN + 1;
	batt_alarm_early_suspend.suspend = ab8500_chargalg_early_suspend;
	batt_alarm_early_suspend.resume = ab8500_chargalg_late_resume;
	register_early_suspend(&batt_alarm_early_suspend);
#endif
	wake_lock_init(&batt_alarm_wake_lock, WAKE_LOCK_SUSPEND, "batt_alarm");
	/* HTC_KER_END : battery alarm */

	/* Initilialize safety timer */
	init_timer(&di->safety_timer);
	di->safety_timer.function = ab8500_chargalg_safety_timer_expired;
	di->safety_timer.data = (unsigned long) di;

	/* Initilialize maintenance timer */
	init_timer(&di->maintenance_timer);
	di->maintenance_timer.function =
		ab8500_chargalg_maintenance_timer_expired;
	di->maintenance_timer.data = (unsigned long) di;

	/* HTC_KER_START, ken, full condition */
	init_timer(&di->p99_1h_timer);
	di->p99_1h_timer.function = ab8500_chargalg_p99_1h_timer_expired;
	di->p99_1h_timer.data = (unsigned long) di;

	init_timer(&di->p100_30m_timer);
	di->p100_30m_timer.function = ab8500_chargalg_p100_30m_timer_expired;
	di->p100_30m_timer.data = (unsigned long) di;
	/* HTC_KER_END */

	/* Create a work queue for the chargalg */
	di->chargalg_wq =
		create_singlethread_workqueue("ab8500_chargalg_wq");
	if (di->chargalg_wq == NULL) {
		BATT_ERR("failed to create work queue");
		goto free_device_info;
	}

	/* Init work for chargalg */
	INIT_DELAYED_WORK_DEFERRABLE(&di->chargalg_periodic_work,
		ab8500_chargalg_periodic_work);
	INIT_DELAYED_WORK_DEFERRABLE(&di->chargalg_wd_work,
		ab8500_chargalg_wd_work);
	INIT_DELAYED_WORK_DEFERRABLE(&di->phone_call_work,
	ab8500_chargalg_phone_call_work); /* HTC_KER_ADD, ken, phone_call */

	/* Init work for chargalg */
	INIT_WORK(&di->chargalg_work, ab8500_chargalg_work);

	/* To detect charger at startup */
	di->chg_info.prev_conn_chg = -1;

	/* Register chargalg power supply class */
	ret = power_supply_register(di->dev, &di->chargalg_psy);
	if (ret) {
		BATT_ERR("failed to register chargalg psy");
		goto free_chargalg_wq;
	}

	/* HTC_KER_START ken, porting from FIT#U */
	ret = power_supply_register(di->dev, &htc_batt_info.batt_psy);
	if (ret) {
		BATT_ERR("failed to register battery psy");
		goto free_chargalg_psy;
	}
	/* HTC_KER_END ken, porting from FIT#U */

	platform_set_drvdata(pdev, di);

	/* sysfs interface to enable/disable charging from user space */
	ret = ab8500_chargalg_sysfs_init(di);
	if (ret) {
		BATT_ERR("failed to create sysfs entry");
		goto free_psy;
	}

	/* HTC_KER_ADD ken, porting from FIT#U */
	htc_battery_create_attrs(htc_batt_info.batt_psy.dev);

#if 0
	di->charge_status = POWER_SUPPLY_STATUS_DISCHARGING;
#else /* HTC_KER_START, ken, modify charge_status to fit HTC behavior */
	di->charge_status = POWER_SUPPLY_STATUS_NOT_CHARGING;
#endif /* HTC_KER_END */
	ab8500_chargalg_state_to(di, STATE_HANDHELD);

	is_init = 1; /* HTC_KER_ADD, ken, fix cp2dcg its#53 */

	/* Run the charging algorithm */
	queue_delayed_work(di->chargalg_wq, &di->chargalg_periodic_work, 0);
//	poweralg.batt_state = 1; /* HTC_KER_ADD ken, porting from FIT#U */
	return ret;

free_psy:
	power_supply_unregister(&htc_batt_info.batt_psy); /* HTC_KER_ADD ken, porting from FIT#U */
free_chargalg_psy:                                        /* HTC_KER_ADD ken, porting from FIT#U */
	power_supply_unregister(&di->chargalg_psy);
free_chargalg_wq:
	destroy_workqueue(di->chargalg_wq);
free_device_info:
	/* HTC_KER_START : battery alarm */
	unregister_early_suspend(&batt_alarm_early_suspend);
	wake_lock_destroy(&batt_alarm_wake_lock);
	/* HTC_KER_END : battery alarm */

	kfree(di);

	return ret;
}

static struct platform_driver ab8500_chargalg_driver = {
	.probe = ab8500_chargalg_probe,
	.remove = __devexit_p(ab8500_chargalg_remove),
	.suspend = ab8500_chargalg_suspend,
	.resume = ab8500_chargalg_resume,
	.driver = {
		.name = "ab8500-chargalg",
		.owner = THIS_MODULE,
	},
};

static int __init ab8500_chargalg_init(void)
{
	/* HTC_KER_START ken, porting from FIT#U */
	mutex_init(&htc_batt_info.lock);
	mutex_init(&htc_batt_info.rpc_lock);
	/* HTC_KER_END ken, porting from FIT#U */

	return platform_driver_register(&ab8500_chargalg_driver);
}

static void __exit ab8500_chargalg_exit(void)
{
	platform_driver_unregister(&ab8500_chargalg_driver);
}

module_init(ab8500_chargalg_init);
module_exit(ab8500_chargalg_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Johan Palsson, Karl Komierowski");
MODULE_ALIAS("platform:ab8500-chargalg");
MODULE_DESCRIPTION("AB8500 battery temperature driver");
