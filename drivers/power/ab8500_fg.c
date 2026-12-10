/*
 * Copyright (C) ST-Ericsson AB 2010
 *
 * Main and Back-up battery management driver.
 *
 * Note: Backup battery management is required in case of Li-Ion battery and not
 * for capacitive battery. HREF boards have capacitive battery and hence backup
 * battery management is not used and the supported code is available in this
 * driver.
 *
 * License Terms: GNU General Public License v2
 * Author: Johan Palsson <johan.palsson@stericsson.com>
 * Author: Karl Komierowski <karl.komierowski@stericsson.com>
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/kobject.h>
#include <linux/mfd/ab8500.h>
#include <linux/mfd/abx500.h>
#include <linux/slab.h>
#include <linux/mfd/abx500/ab8500-bm.h>
#include <linux/delay.h>
#include <linux/mfd/abx500/ab8500-gpadc.h>
#include <linux/mfd/abx500.h>
#include <linux/time.h>
#include <linux/completion.h>
#include <linux/kernel.h>
#include <linux/rtc.h> /* HTC_KER_ADD PoChien : for using BATT_LOG() & BATT_ERR() */
#include "ab8500_fg.h"
#include <plat/gpio-nomadik.h>
#include <plat/pincfg.h> // for PIN_OUTPUT_HIGH
#include "../../arch/arm/mach-ux500/pins-db8500.h" // for GPIO76_GPIO

#define DRIVER_ZONE			"[BATT]" /* HTC_KER_ADD ken, porting form FIT#U */

/* HTC_KER_START, ken battery algorithm */
#if defined(CONFIG_MACH_CP2DCG)
#define RCONNECT	20
#define PDT_FORMOSA	121
#define PDT_WTE		52
#define RPACK		44
#define IREF 		360
#define LOW_BAT_TH1 3400
#define LOW_BAT_TH2	3150
#define LOW_BAT_TH3	2910
#elif defined(CONFIG_MACH_CP2DTG)
#define RCONNECT	20
#define PDT_FORMOSA	121
#define PDT_WTE		52
#define RPACK		44
#define IREF 		360
#define LOW_BAT_TH1 3400
#define LOW_BAT_TH2	3150
#define LOW_BAT_TH3	2910
#elif defined(CONFIG_MACH_CP2DUG)
#define RCONNECT	20
#define PDT_FORMOSA	121
#define PDT_WTE		52
#define RPACK		44
#define IREF 		360
#define LOW_BAT_TH1 3400
#define LOW_BAT_TH2	3150
#define LOW_BAT_TH3	2910
#elif defined(CONFIG_MACH_PROTOTD)
#define RCONNECT	20
#define PDT_FORMOSA	122
#define PDT_WTE		107
#define RPACK		0
#define IREF 		330
#define LOW_BAT_TH1 3500
#define LOW_BAT_TH2	3320
#define LOW_BAT_TH3	2910
#else /* TODO:default */
#define RCONNECT	20
#define PDT_FORMOSA	121
#define PDT_WTE		52
#define RPACK		44
#define IREF 		360
#define LOW_BAT_TH1 3400
#define LOW_BAT_TH2	3150
#define LOW_BAT_TH3	2910
#endif
/* HTC_KER_END */

char *discharge_state[] = {
	"DISCHARGE_INIT",
	"DISCHARGE_INITMEASURING",
	"DISCHARGE_INIT_RECOVERY",
	"DISCHARGE_RECOVERY",
	"DISCHARGE_READOUT_INIT",
	"DISCHARGE_READOUT",
	"DISCHARGE_WAKEUP",
};

char *charge_state[] = {
	"CHARGE_INIT",
	"CHARGE_READOUT",
};

#define interpolate(x, x1, y1, x2, y2) \
	((y1) + ((((y2) - (y1)) * ((x) - (x1))) / ((x2) - (x1))));

#define to_ab8500_fg_device_info(x) container_of((x), \
	struct ab8500_fg, fg_psy);

static LIST_HEAD(ab8500_fg_list);

/**
 * ab8500_fg_get() - returns a reference to the primary AB8500 fuel gauge
 * (i.e. the first fuel gauge in the instance list)
 */
struct ab8500_fg *ab8500_fg_get(void)
{
	struct ab8500_fg *fg;

	if (list_empty(&ab8500_fg_list))
		return NULL;

	fg = list_first_entry(&ab8500_fg_list, struct ab8500_fg, node);
	return fg;
}

/* Main battery properties */
static enum power_supply_property ab8500_fg_props[] = {
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
};

/* HTC_KER_START, ken battery algorithm */
#if defined (CONFIG_MACH_PROTOTD)
static struct t_to_fl temp_to_fl_ael_tbl_formosa[] = {
	{ 40, 1658},
	{ 30, 1640},
	{ 20, 1631},
	{ 10, 1615},
	{ 00, 1572},
	{-10, 1451},
	{-20, 1300},
};
static struct t_to_fl temp_to_fl_ael_tbl_wte[] = {
	{ 40, 1675},
	{ 30, 1656},
	{ 20, 1649},
	{ 10, 1631},
	{ 00, 1599},
	{-10, 1492},
	{-20, 1340},
};
#else
static struct t_to_fl temp_to_fl_ael_tbl_formosa[] = {
        { 40, 1803},
        { 30, 1802},
        { 20, 1782},
        { 10, 1745},
        { 00, 1686},
        {-10, 1615},
        {-20, 1459},
};
static struct t_to_fl temp_to_fl_ael_tbl_wte[] = {
        { 40, 1815},
        { 30, 1805},
        { 20, 1795},
        { 10, 1731},
        { 00, 1673},
        {-10, 1533},
        {-20, 1288},
};
#endif

enum {
	FG_LOW_EVT_NONE,
	FG_LOW_EVT_3400,
	FG_LOW_EVT_3150,
	FG_LOW_EVT_2910,
};
/* HTC_KER_END */

static struct ab8500_fg *g_di = NULL; /* HTC_KER_ADD, ken */
static int g_batt_id = 0; /* HTC_KER_ADD, ken */

extern int htc_charger_is_usb_online(void); /* HTC_KER_ADD, ken, full condition */
extern int htc_charger_is_ac_online(void); /* HTC_KER_ADD, ken, full condition */

extern void kernel_power_off(void); /* HTC_KER_ADD, ken */
extern void kernel_restart(char *cmd); /* HTC_KER_ADD, ken */

/* HTC_KER_START, ken battery algorithm */
static int MBI, RARC, RP, ACR, VCBI;
static bool VCBI_resume = false;
static bool fg_init = true;
/* HTC_KER_END */

static struct battery_data fg_batt_data; /* HTC_KER_ADD, ken, show in Battery View & Log */
/* HTC_KER_START, ken, for timer update */
static ktime_t p_update_ktime;
static ktime_t fg_suspend_ktime;
static ktime_t fg_resume_ktime;
#define MSPERIOD(end, start)	(u64)ktime_to_ms(ktime_sub(end, start))
/* HTC_KER_END */

struct mutex g_vcbi_lock; /* HTC_KER_ADD, ken, fix the issue that the RARC does not reach 99% */

/* HTC_KER_START ken, porting form FIT#U */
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
/* HTC_KER_END ken, porting form FIT#U */

/*
 * This array maps the raw hex value to lowbat voltage used by the AB8500
 * Values taken from the UM0836
 */
static int ab8500_fg_lowbat_voltage_map[] = {
	2300 ,
	2325 ,
	2350 ,
	2375 ,
	2400 ,
	2425 ,
	2450 ,
	2475 ,
	2500 ,
	2525 ,
	2550 ,
	2575 ,
	2600 ,
	2625 ,
	2650 ,
	2675 ,
	2700 ,
	2725 ,
	2750 ,
	2775 ,
	2800 ,
	2825 ,
	2850 ,
	2875 ,
	2900 ,
	2925 ,
	2950 ,
	2975 ,
	3000 ,
	3025 ,
	3050 ,
	3075 ,
	3100 ,
	3125 ,
	3150 ,
	3175 ,
	3200 ,
	3225 ,
	3250 ,
	3275 ,
	3300 ,
	3325 ,
	3350 ,
	3375 ,
	3400 ,
	3425 ,
	3450 ,
	3475 ,
	3500 ,
	3525 ,
	3550 ,
	3575 ,
	3600 ,
	3625 ,
	3650 ,
	3675 ,
	3700 ,
	3725 ,
	3750 ,
	3775 ,
	3800 ,
	3825 ,
	3850 ,
	3850 ,
};

static ktime_t pre_percent_update_ktime; /* HTC_KER_START, ken */
static int ab8500_fg_calc_MBI(struct ab8500_fg *di, bool is_new_accu); /* HTC_KER_START, ken */


/* HTC_KER_START, ken, add batt_id value in cmdline to pass to kernel */
static int __init enable_batt_id_setup(char *str)
{
	int ret;
	long cal;

	/* consider using strict_strtol in preference to simple_strtol */
	ret = strict_strtol(str, 0, &cal);

	if (ret) {
		BATT_ERR("%s failed,", __func__);
		g_batt_id = 0;
		return 0;
	}

	g_batt_id = (int)cal;
	return 1;
}
__setup("androidboot.battid=", enable_batt_id_setup);
/* HTC_KER_END */

/* HTC_KER_START, ken to update the real percentage */
int htc_ab8500_fg_get_current_percentage(void)
{
	return DIV_ROUND_CLOSEST(g_di->bat_cap.permille, 10);
}
EXPORT_SYMBOL(htc_ab8500_fg_get_current_percentage);
/* HTC_KER_END */

/* HTC_KER_START, ken, fix the issue that the RARC does not reach 99% */
int htc_ab8500_fg_set_capacity_full(void)
{
	mutex_lock(&g_vcbi_lock);
	VCBI = 1000;
	ACR = 0;
	mutex_unlock(&g_vcbi_lock);
}
EXPORT_SYMBOL(htc_ab8500_fg_set_capacity_full);
/* HTC_KER_END */

/* HTC_KER_START, ken, prediction mode */
#define FG_SIZE_OF_VOLT_ARRAY	7
static u8 avg_sample = SAMPLE_16;
static u8 trig_edge = RISING_EDGE;
static u8 conv_type = ADC_SW;
static u8 trig_timer = 0;

static bool fg_init_done = false;
static bool vcbi_init_done = false;

extern int predict_flag;

static int ab8500_fg_calc_avg_volt(struct ab8500_fg *di, u8 channel, u8 num_sample, u8 num_ignore)
{
	int volt_ary[FG_SIZE_OF_VOLT_ARRAY], volt, count, i, j, k, sum = 0, adc_value, vbat;

	if (num_sample <= num_ignore * 2) {
		BATT_ERR("can not calculate due to no sample\n");
		return 0;
	}
	memset(volt_ary, 0, sizeof(volt_ary));

	for (count = 0; count < num_sample; count++) {
		if(count != 0)
			mdelay(2);

		/* 1. get adc volt */
		volt = ab8500_gpadc_read_raw(di->gpadc, channel, avg_sample, trig_edge, trig_timer, conv_type);

		/* 2. put in the array */
		if (count == 0) /* count : the volt cout which put in the array */
			volt_ary[0] = volt;
		else {
			for (j = 0; j < count; j++) {
				if (volt_ary[j] >= volt)
					continue;
				for (k = count - 1; k >= j; k--) {
					volt_ary[k + 1] = volt_ary[k];
					if (k == j)
						volt_ary[k] = volt;
				}
				break;
			}
			if (j == count)
				volt_ary[count] = volt;
		}
	}

	BATT_LOG("volt[%d][%d][%d][%d][%d][%d][%d], count = %d\n", \
		volt_ary[0], volt_ary[1], volt_ary[2], volt_ary[3], volt_ary[4], \
		volt_ary[5], volt_ary[6], count);

	/* num_ignore : ignore number on one side */
	for (i = num_ignore; i < num_sample - num_ignore; i++)
		sum += volt_ary[i];

	adc_value = sum / (num_sample - num_ignore * 2);

	/* 3. convert to voltage*/
	vbat = ab8500_gpadc_ad_to_voltage(di->gpadc, MAIN_BAT_V, adc_value);

	return vbat;
}

static int fg_init_vbat = 0;
int ab8500_fg_get_volt(void)
{
	if (!fg_init_done)	return -1;

	fg_init_vbat = ab8500_fg_calc_avg_volt(g_di, MAIN_BAT_V, 7, 1);
	return fg_init_vbat;
}
EXPORT_SYMBOL(ab8500_fg_get_volt);

int ab8500_fg_is_boot_up_VCBI_ready(void)
{
	if (!fg_init_done)	return -1;

	return vcbi_init_done;
}
EXPORT_SYMBOL(ab8500_fg_is_boot_up_VCBI_ready);
/* HTC_KER_END */

static u8 ab8500_volt_to_regval(int voltage)
{
	int i;

	if (voltage < ab8500_fg_lowbat_voltage_map[0])
		return 0;

	for (i = 0; i < ARRAY_SIZE(ab8500_fg_lowbat_voltage_map); i++) {
		if (voltage < ab8500_fg_lowbat_voltage_map[i])
			return (u8) i - 1;
	}

	/* If not captured above, return index of last element */
	return (u8) ARRAY_SIZE(ab8500_fg_lowbat_voltage_map) - 1;
}

/**
 * ab8500_fg_is_low_curr() - Low or high current mode
 * @di:		pointer to the ab8500_fg structure
 * @curr:	the current to base or our decision on
 *
 * Low current mode if the current consumption is below a certain threshold
 */
static int ab8500_fg_is_low_curr(struct ab8500_fg *di, int curr)
{
	/*
	 * We want to know if we're in low current mode
	 */
	if (curr > -di->bat->fg_params->high_curr_threshold)
		return true;
	else
		return false;
}

/**
 * ab8500_fg_add_cap_sample() - Add capacity to average filter
 * @di:		pointer to the ab8500_fg structure
 * @sample:	the capacity in mAh to add to the filter
 *
 * A capacity is added to the filter and a new mean capacity is calculated and
 * returned
 */
static int ab8500_fg_add_cap_sample(struct ab8500_fg *di, int sample)
{
	struct timespec ts;
	struct ab8500_fg_avg_cap *avg = &di->avg_cap;

	printk("[BATT] nbr_samples=%d, sample=%d\n", avg->nbr_samples, sample);

	getnstimeofday(&ts);

	do {
		avg->sum += sample - avg->samples[avg->pos];
		avg->samples[avg->pos] = sample;
		avg->time_stamps[avg->pos] = ts.tv_sec;
		avg->pos++;

		if (avg->pos == NBR_AVG_SAMPLES)
			avg->pos = 0;

		if (avg->nbr_samples < NBR_AVG_SAMPLES)
			avg->nbr_samples++;

		/*
		 * Check the time stamp for each sample. If too old,
		 * replace with latest sample
		 */
	} while (ts.tv_sec - VALID_CAPACITY_SEC > avg->time_stamps[avg->pos]);

	avg->avg = avg->sum / avg->nbr_samples;

	return avg->avg;
}

/**
 * ab8500_fg_clear_cap_samples() - Clear average filter
 * @di:		pointer to the ab8500_fg structure
 *
 * The capacity filter is is reset to zero.
 */
static void ab8500_fg_clear_cap_samples(struct ab8500_fg *di)
{
	int i;
	struct ab8500_fg_avg_cap *avg = &di->avg_cap;

	avg->pos = 0;
	avg->nbr_samples = 0;
	avg->sum = 0;
	avg->avg = 0;

	for (i = 0; i < NBR_AVG_SAMPLES; i++) {
		avg->samples[i] = 0;
		avg->time_stamps[i] = 0;
	}
}

/**
 * ab8500_fg_fill_cap_sample() - Fill average filter
 * @di:		pointer to the ab8500_fg structure
 * @sample:	the capacity in mAh to fill the filter with
 *
 * The capacity filter is filled with a capacity in mAh
 */
static void ab8500_fg_fill_cap_sample(struct ab8500_fg *di, int sample)
{
	int i;
	struct timespec ts;
	struct ab8500_fg_avg_cap *avg = &di->avg_cap;

	getnstimeofday(&ts);

	for (i = 0; i < NBR_AVG_SAMPLES; i++) {
		avg->samples[i] = sample;
		avg->time_stamps[i] = ts.tv_sec;
	}

	avg->pos = 0;
	avg->nbr_samples = NBR_AVG_SAMPLES;
	avg->sum = sample * NBR_AVG_SAMPLES;
	avg->avg = sample;
}

/**
 * ab8500_fg_coulomb_counter() - enable coulomb counter
 * @di:		pointer to the ab8500_fg structure
 * @enable:	enable/disable
 *
 * Enable/Disable coulomb counter.
 * On failure returns negative value.
 */
int ab8500_fg_coulomb_counter(struct ab8500_fg *di, bool enable)
{
	int ret = 0;
	mutex_lock(&di->cc_lock);
	if (enable) {
		/* To be able to reprogram the number of samples, we have to
		 * first stop the CC and then enable it again */
		ret = abx500_set_register_interruptible(di->dev, AB8500_RTC,
			AB8500_RTC_CC_CONF_REG, 0x00);
		if (ret)
			goto cc_err;

		/* Program the samples */
		if (!di->test.enable) {
			ret = abx500_set_register_interruptible(di->dev,
				AB8500_GAS_GAUGE, AB8500_GASG_CC_NCOV_ACCU,
				di->fg_samples);
			if (ret)
				goto cc_err;
		}

		/* Start the CC */
		ret = abx500_set_register_interruptible(di->dev, AB8500_RTC,
			AB8500_RTC_CC_CONF_REG,
			(CC_DEEP_SLEEP_ENA | CC_PWR_UP_ENA));
		if (ret)
			goto cc_err;

		di->flags.fg_enabled = true;
	} else {
		/* Clear any pending read requests */
		ret = abx500_mask_and_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG,
			(RESET_ACCU | READ_REQ), 0);
		if (ret)
			goto cc_err;

		ret = abx500_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_NCOV_ACCU_CTRL, 0);
		if (ret)
			goto cc_err;

		/* Stop the CC */
		ret = abx500_set_register_interruptible(di->dev, AB8500_RTC,
			AB8500_RTC_CC_CONF_REG, 0);
		if (ret)
			goto cc_err;

		di->flags.fg_enabled = false;

	}
	BATT_LOG(" CC enabled: %d Samples: %d",
		enable, di->fg_samples);

	mutex_unlock(&di->cc_lock);

	return ret;
cc_err:
	BATT_ERR("Enabling coulomb counter failed");
	mutex_unlock(&di->cc_lock);
	return ret;
}

/**
 * ab8500_fg_inst_curr_start() - start battery instantaneous current
 * @di:         pointer to the ab8500_fg structure
 *
 * Returns 0 or error code
 * Note: This is part "one" and has to be called before
 * ab8500_fg_inst_curr_finalize()
 */
int ab8500_fg_inst_curr_start(struct ab8500_fg *di)
{
	u8 reg_val;
	int ret;

	mutex_lock(&di->cc_lock);

	di->nbr_cceoc_irq_cnt = 0;
	ret = abx500_get_register_interruptible(di->dev, AB8500_RTC,
		AB8500_RTC_CC_CONF_REG, &reg_val);
	if (ret < 0)
		goto fail;

	if (!(reg_val & CC_PWR_UP_ENA)) {
		pr_debug(DRIVER_ZONE "Enable FG\n");
		di->turn_off_fg = true;

		/* Program the samples */
		ret = abx500_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_NCOV_ACCU,
			SEC_TO_SAMPLE(10));
		if (ret)
			goto fail;

		/* Start the CC */
		ret = abx500_set_register_interruptible(di->dev, AB8500_RTC,
			AB8500_RTC_CC_CONF_REG,
			(CC_DEEP_SLEEP_ENA | CC_PWR_UP_ENA));
		if (ret)
			goto fail;
	} else {
		di->turn_off_fg = false;
	}

	/* Return and WFI */
	INIT_COMPLETION(di->ab8500_fg_started);
	INIT_COMPLETION(di->ab8500_fg_complete);
	enable_irq(di->irq);

	/* Note: cc_lock is still locked */
	return 0;
fail:
	mutex_unlock(&di->cc_lock);
	return ret;
}

/**
 * ab8500_fg_inst_curr_started() - check if fg conversion has started
 * @di:         pointer to the ab8500_fg structure
 *
 * Returns 1 if conversion started, 0 if still waiting
 */
int ab8500_fg_inst_curr_started(struct ab8500_fg *di)
{
	return completion_done(&di->ab8500_fg_started);
}

/**
 * ab8500_fg_inst_curr_done() - check if fg conversion is done
 * @di:         pointer to the ab8500_fg structure
 *
 * Returns 1 if conversion done, 0 if still waiting
 */
int ab8500_fg_inst_curr_done(struct ab8500_fg *di)
{
	return completion_done(&di->ab8500_fg_complete);
}

/**
 * ab8500_fg_inst_curr_finalize() - battery instantaneous current
 * @di:         pointer to the ab8500_fg structure
 * @res:	battery instantenous current(on success)
 *
 * Returns 0 or an error code
 * Note: This is part "two" and has to be called at earliest 250 ms
 * after ab8500_fg_inst_curr_start()
 */
int ab8500_fg_inst_curr_finalize(struct ab8500_fg *di, int *res)
{
	u8 low, high;
	int val;
	int ret;
	int timeout;

	if (!completion_done(&di->ab8500_fg_complete)) {
		timeout = wait_for_completion_timeout(
			&di->ab8500_fg_complete,
			INS_CURR_TIMEOUT);
		pr_debug(DRIVER_ZONE "Finalize time: %d ms\n",
			((INS_CURR_TIMEOUT - timeout) * 1000) / HZ);
		if (!timeout) {
			ret = -ETIME;
			disable_irq(di->irq);
			di->nbr_cceoc_irq_cnt = 0;
			BATT_ERR("completion timed out [%d]",
				__LINE__);
			goto fail;
		}
	}

	disable_irq(di->irq);
	di->nbr_cceoc_irq_cnt = 0;

	ret = abx500_mask_and_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG,
			READ_REQ, READ_REQ);

	/* 100uS between read request and read is needed */
	usleep_range(100, 100);

	/* Read CC Sample conversion value Low and high */
	ret = abx500_get_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_SMPL_CNVL_REG,  &low);
	if (ret < 0)
		goto fail;

	ret = abx500_get_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_SMPL_CNVH_REG,  &high);
	if (ret < 0)
		goto fail;

	/*
	 * negative value for Discharging
	 * convert 2's compliment into decimal
	 */
	if (high & 0x10)
		val = (low | (high << 8) | 0xFFFFE000);
	else
		val = (low | (high << 8));

	/*
	 * Convert to unit value in mA
	 * Full scale input voltage is
	 * 66.660mV => LSB = 66.660mV/(4096*res) = 1.627mA
	 * Given a 250ms conversion cycle time the LSB corresponds
	 * to 112.9 nAh. Convert to current by dividing by the conversion
	 * time in hours (250ms = 1 / (3600 * 4)h)
	 * 112.9nAh assumes 10mOhm, but fg_res is in 0.1mOhm
	 */
	val = (val * QLSB_NANO_AMP_HOURS_X10 * 36 * 4) /
		(1000 * di->bat->fg_res);

	if (di->turn_off_fg) {
		pr_debug(DRIVER_ZONE "Disable FG\n");

		/* Clear any pending read requests */
		ret = abx500_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG, 0);
		if (ret)
			goto fail;

		/* Stop the CC */
		ret = abx500_set_register_interruptible(di->dev, AB8500_RTC,
			AB8500_RTC_CC_CONF_REG, 0);
		if (ret)
			goto fail;
	}
	mutex_unlock(&di->cc_lock);
	(*res) = val;

	return 0;
fail:
	mutex_unlock(&di->cc_lock);
	return ret;
}

/**
 * ab8500_fg_inst_curr_blocking() - battery instantaneous current
 * @di:         pointer to the ab8500_fg structure
 * @res:	battery instantenous current(on success)
 *
 * Returns 0 else error code
 */
int ab8500_fg_inst_curr_blocking(struct ab8500_fg *di)
{
	int ret;
	int timeout;
	int res = 0;

	ret = ab8500_fg_inst_curr_start(di);
	if (ret) {
		BATT_ERR("Failed to initialize fg_inst");
		return 0;
	}

	/* Wait for CC to actually start */
	if (!completion_done(&di->ab8500_fg_started)) {
		timeout = wait_for_completion_timeout(
			&di->ab8500_fg_started,
			INS_CURR_TIMEOUT);
		pr_debug(DRIVER_ZONE "Start time: %d ms\n",
			((INS_CURR_TIMEOUT - timeout) * 1000) / HZ);
		if (!timeout) {
			ret = -ETIME;
			BATT_ERR("completion timed out [%d]",
				__LINE__);
			goto fail;
		}
	}

	ret = ab8500_fg_inst_curr_finalize(di, &res);
	if (ret) {
		BATT_ERR("Failed to finalize fg_inst");
		return 0;
	}

	pr_debug(DRIVER_ZONE "instant current: %d", res);
	return res;
fail:
	disable_irq(di->irq);
	mutex_unlock(&di->cc_lock);
	return ret;
}

/**
 * ab8500_fg_acc_cur_work() - average battery current
 * @work:	pointer to the work_struct structure
 *
 * Updated the average battery current obtained from the
 * coulomb counter.
 */
static void ab8500_fg_acc_cur_work(struct work_struct *work)
{
	int val;
	int ret;
	u8 low, med, high;

	struct ab8500_fg *di = container_of(work,
		struct ab8500_fg, fg_acc_cur_work);

	mutex_lock(&di->cc_lock);
	ret = abx500_set_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_NCOV_ACCU_CTRL, RD_NCONV_ACCU_REQ);
	if (ret)
		goto exit;

	ret = abx500_get_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_NCOV_ACCU_LOW,  &low);
	if (ret < 0)
		goto exit;

	ret = abx500_get_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_NCOV_ACCU_MED,  &med);
	if (ret < 0)
		goto exit;

	ret = abx500_get_register_interruptible(di->dev, AB8500_GAS_GAUGE,
		AB8500_GASG_CC_NCOV_ACCU_HIGH, &high);
	if (ret < 0)
		goto exit;

	/* Check for sign bit in case of negative value, 2's compliment */
	if (high & 0x10)
		val = (low | (med << 8) | (high << 16) | 0xFFE00000);
	else
		val = (low | (med << 8) | (high << 16));

	/*
	 * Convert to uAh
	 * Given a 250ms conversion cycle time the LSB corresponds
	 * to 112.9 nAh.
	 * 112.9nAh assumes 10mOhm, but fg_res is in 0.1mOhm
	 */
	di->accu_charge = (val * QLSB_NANO_AMP_HOURS_X10) /
		(100 * di->bat->fg_res);
	BATT_LOG("di->accu_charge=%d, val=0x%X", di->accu_charge, val);

	ab8500_fg_calc_MBI(di, true); /* HTC_KER_ADD, ken */

	/*
	 * Convert to unit value in mA
	 * by dividing by the conversion
	 * time in hours (= samples / (3600 * 4)h)
	 * and multiply with 1000
	 */

	di->avg_curr = (di->accu_charge * 36) /
			((di->fg_samples / 4) * 10);

	di->flags.conv_done = true;

	mutex_unlock(&di->cc_lock);

	queue_work(di->fg_wq, &di->fg_work);

	pr_debug(DRIVER_ZONE "fg_res: %d, fg_samples: %d, gasg: %d, accu_charge: %d \n",
				di->bat->fg_res, di->fg_samples, val, di->accu_charge);
	return;
exit:
	BATT_ERR(
		"Failed to read or write gas gauge registers");
	mutex_unlock(&di->cc_lock);
	queue_work(di->fg_wq, &di->fg_work);
}

/**
 * ab8500_fg_bat_voltage() - get battery voltage
 * @di:		pointer to the ab8500_fg structure
 *
 * Returns battery voltage(on success) else error code
 */
static int ab8500_fg_bat_voltage(struct ab8500_fg *di)
{
	int vbat;
	static int prev;
	/* HTC_KER_START, ken, to show voltage ADC in the BatteryView */
	struct battery_data batt;
	int ad_value;
	int voltage;
	/* HTC_KER_END */

#if 1
	vbat = ab8500_gpadc_convert(di->gpadc, MAIN_BAT_V);
#else /* HTC_KER_START, ken, to show voltage ADC in the BatteryView */
	
	ad_value = ab8500_gpadc_read_raw(di->gpadc, MAIN_BAT_V, SAMPLE_16, 0, 0, ADC_SW);
	/* On failure retry a second time */
	if (ad_value < 0)
		ad_value = ab8500_gpadc_read_raw(di->gpadc, MAIN_BAT_V, SAMPLE_16, 0, 0, ADC_SW);
	if (ad_value < 0) {
		BATT_ERR("GPADC raw value failed ch: %d\n",
				MAIN_BAT_V);
		return ad_value;
	}

	vbat = ab8500_gpadc_ad_to_voltage(di->gpadc, MAIN_BAT_V, ad_value);
	if (vbat < 0)
		BATT_ERR("GPADC to voltage conversion failed ch:"
			" %d AD: 0x%x\n", MAIN_BAT_V, ad_value);
#endif /* HTC_KER_END */
	if (vbat < 0) {
		BATT_ERR(
			"gpadc conversion failed, using previous value");
		return prev;
	}

#if 0 // move to ab8500_fg_calc_VCBI()
	/* HTC_KER_START, ken, to show voltage ADC in the BatteryView */
	batt.voltage_adc = ad_value;
	batt.voltage_mV = vbat;
	ab8500_chargalg_update_adc(ADC_VOLTAGE, &batt);
	/* HTC_KER_END */
#endif

	prev = vbat;
	return vbat;
}

/**
 * ab8500_fg_volt_to_capacity() - Voltage based capacity
 * @di:		pointer to the ab8500_fg structure
 * @voltage:	The voltage to convert to a capacity
 *
 * Returns battery capacity in per mille based on voltage
 */
static int ab8500_fg_volt_to_capacity(struct ab8500_fg *di, int voltage)
{
	int i, tbl_size;
	struct v_to_cap *tbl;
	int cap = 0;

	tbl = di->bat->bat_type[di->bat->batt_id].v_to_cap_tbl,
	tbl_size = di->bat->bat_type[di->bat->batt_id].n_v_cap_tbl_elements;

	for (i = 0; i < tbl_size; ++i) {
		if (voltage > tbl[i].voltage)
			break;
	}

	if ((i > 0) && (i < tbl_size)) {
		cap = interpolate(voltage,
			tbl[i].voltage,
			tbl[i].capacity * 10,
			tbl[i-1].voltage,
			tbl[i-1].capacity * 10);
	} else if (i == 0) {
		cap = 1000;
	} else {
		cap = 0;
	}

	pr_debug(DRIVER_ZONE "Vbat: %d, Cap: %d per mille",
		voltage, cap);

	return cap;
}

/**
 * ab8500_fg_uncomp_volt_to_capacity() - Uncompensated voltage based capacity
 * @di:		pointer to the ab8500_fg structure
 *
 * Returns battery capacity based on battery voltage that is not compensated
 * for the voltage drop due to the load
 */
static int ab8500_fg_uncomp_volt_to_capacity(struct ab8500_fg *di)
{
	di->vbat = ab8500_fg_bat_voltage(di);
printk("[BATT][ADC][VOLT] 1.di->vbat = %d mV\n", di->vbat);
	return ab8500_fg_volt_to_capacity(di, di->vbat);
}

/**
 * ab8500_fg_battery_resistance() - Returns the battery inner resistance
 * @di:		pointer to the ab8500_fg structure
 *
 * Returns battery inner resistance added with the fuel gauge resistor value
 * to get the total resistance in the whole link from gnd to bat+ node.
 */
static int ab8500_fg_battery_resistance(struct ab8500_fg *di)
{
	int i, tbl_size;
	struct batres_vs_temp *tbl;
	int resist = 0;

	tbl = di->bat->bat_type[di->bat->batt_id].batres_tbl;
	tbl_size = di->bat->bat_type[di->bat->batt_id].n_batres_tbl_elements;

#if 0
	for (i = 0; i < tbl_size; ++i) {
		if (di->bat_temp / 10 > tbl[i].temp)
			break;
	}

	if ((i > 0) && (i < tbl_size)) {
		resist = interpolate(di->bat_temp / 10,
			tbl[i].temp,
			tbl[i].resist,
			tbl[i-1].temp,
			tbl[i-1].resist);
	} else if (i == 0) {
		resist = tbl[0].resist;
	} else {
		resist = tbl[tbl_size - 1].resist;
	}
#else /* HTC_KER_START, ken battery algorithm */
printk("[BATT] di->bat_temp = %d\n", di->bat_temp);

	for (i = 0; i < tbl_size; ++i) {
		if (di->bat_temp / 10 >= tbl[i].temp)
			break;
	}

	if ((i > 0) && (i < tbl_size)) {
		resist = tbl[i].resist;
	} else if (i == 0) {
		resist = tbl[0].resist;
	} else {
		resist = tbl[tbl_size - 1].resist;
	}
#endif /* HTC_KER_END */

	pr_debug(DRIVER_ZONE "Temp: %d battery internal resistance: %d"
		" fg resistance %d, total: %d (mOhm)\n",
		di->bat_temp, resist, di->bat->fg_res / 10,
		(di->bat->fg_res / 10) + resist);

	/* fg_res variable is in 0.1mOhm */
	resist += di->bat->fg_res / 10;

	return resist;
}

/* HTC_KER_START, ken battery algorithm */
static int ab8500_fg_calc_FLTemp(struct ab8500_fg *di)
{
	int Temp, FLatA, FLatA1, FLTemp;
	int A, B;
	int i, size;
	struct t_to_fl *tfl;

	Temp = di->bat_temp;

	/* TODO : unknown battery */
//	printk("[BATT][ALG] di->bat->batt_id = %d\n", di->bat->batt_id);
	tfl = ((di->bat->batt_id) == 1) ? temp_to_fl_ael_tbl_formosa : temp_to_fl_ael_tbl_wte;
	size = ARRAY_SIZE(temp_to_fl_ael_tbl_formosa);

	if (Temp >= (tfl[0].temp * 10))
		FLTemp = tfl[0].fl;
	else if (Temp <= (tfl[size - 1].temp * 10))
		FLTemp = tfl[size - 1].fl;
	else {
		if (Temp >= 0) {
			A = 10 * (Temp / 100);
			B = Temp / 10 - A;
		} else {
			A = 10 * ((Temp / 10 - 10) / 10);
			B = Temp / 10 - A;
		}

		for (i = 0; i < size; i++) {
//printk("[BATT][ALG] tfl[%d].temp = %d, tfl[%d].fl = %d, A = %d\n", i, tfl[i].temp, i, tfl[i].fl, A);
			if (tfl[i].temp == A) {
				FLatA = tfl[i].fl;
				break;
			}
		}
		if (i == size)	i = size - 1;
		FLatA1 = (i == 0) ? tfl[i].fl : tfl[i - 1].fl;
//printk("[BATT][ALG] FLatA1=%d, tfl[%d].temp = %d, tfl[%d].fl = %d, A = %d\n", FLatA1, i, tfl[i].temp, i-1, tfl[i-1].fl, A);
		FLTemp = FLatA + B * (FLatA1 - FLatA) / 10;
//	printk("[BATT][ALG] FLTemp = %d\n", FLTemp);
//	printk("[BATT][ALG] FLatA = %d, FLatA1 = %d\n", FLatA, FLatA1);
//	printk("[BATT][ALG] i = %d, A = %d, B = %d, size = %d\n", i, A, B, size);
	}

	di->bat_cap.max_mah = FLTemp * MILLI_TO_MICRO;

	return FLTemp;
}

static int ab8500_fg_calc_MBI(struct ab8500_fg *di, bool is_new_accu)
{
	int u_accr_percent, FLTemp, accu;

	FLTemp = ab8500_fg_calc_FLTemp(di);

	accu = (is_new_accu) ? di->accu_charge : 0;

	// u_accr_percent = (accu * 1000000) / (FLTemp * 1000); // make MBI between 0 ~ 1000000
	u_accr_percent = (accu * 1000) / FLTemp; // make MBI between 0 ~ 1000000
	ACR += u_accr_percent;
	RARC = VCBI + ACR / 1000; /* RARC is real percentage */

	/* if MBI is full, should adjust RARC value */
	if (RARC > 1000) {
		RARC = 1000;
		printk("[BATT][ALG] RARC adjust to %d\n", RARC);
	} else if (RARC < 0) {
		RARC = 0;
		printk("[BATT][ALG] RARC adjust to %d\n", RARC);
	}

	/* round up percentage */
#if 0
	if (RARC < 1000 && RARC > 0)
		RP = RARC + 10;
	else
		RP = RARC;
#else /* modify round up percentage */
	if ((RARC % 10) == 0)
		RP = RARC;
	else
		RP = RARC + 10;
#endif
/* ken_RARC_+1 */
	printk("[BATT][ALG] RP=%d, RARC=%d, ACR=%d, FLTemp=%d, accu=%d, VCBI=%d, ID=%d\n",
		RP, RARC, ACR, FLTemp, di->accu_charge, VCBI, di->bat->batt_id);

	fg_batt_data.RP_KADC = RP;
	fg_batt_data.RARC_01p = RARC;
	fg_batt_data.temp_01c = di->bat_temp;
	fg_batt_data.charge_counter_mAh = ACR;
	fg_batt_data.charge_full_real_mAh = FLTemp;
	ab8500_chargalg_update_adc(FG_PARAM, &fg_batt_data);

	return RP;
}

static int ab8500_fg_calc_VCBI(struct ab8500_fg *di, bool is_calc_new_VCBI)
{
	int vbat_comp, res;
	int i = 0;
	int vbat = 0;

	int mVi, mV, mI, T, mPd_m;
	int mPd_temp, Temp, mIt, Pdt;
	int Pini, mVth, mdVi, FLTemp, vCBI;
	struct v_to_cap *tbl;
	int tbl_size;

	//nmk_config_pin(GPIO76_GPIO | PIN_OUTPUT_HIGH, false);
//	printk ("[HW TEST] GPIO76 set high, ibat\n");
	ab8500_fg_inst_curr_start(di);

	do {
		vbat += ab8500_fg_bat_voltage(di);
		i++;
	} while (!ab8500_fg_inst_curr_done(di));

	ab8500_fg_inst_curr_finalize(di, &di->inst_curr);
//	printk ("[HW TEST] GPIO76 set low, ibat\n");
	// nmk_config_pin(GPIO76_GPIO | PIN_OUTPUT_LOW, false);

//	printk("[BATT][ADC][CURR] 0.di->inst_curr = %d mA\n", di->inst_curr);
//	printk("i = %d\n", i);

	di->vbat = vbat / i;
	res = ab8500_fg_battery_resistance(di);

	mV = di->vbat;
	mI = (di->inst_curr < 0) ? di->inst_curr * (-1) : di->inst_curr;
	T = res;

	// Vi = ( V + I*(1/T) +I*(Rpack+Rconnect)) (V)	 ;(Rpack=0.044,  Rconnect=0.02)
	mPd_m = (mI * 100) / T + mI * (RPACK + RCONNECT) / 1000;
	mVi = mV + mPd_m;
//	printk("[BATT][ALG] mVi = %d\n", mVi);
//	printk("[BATT][ALG] mV = %d, mI = %d, T = %d\n", mV, mI, T);

	Temp = di->bat_temp;
	mIt = (mI > IREF) ? IREF : mI;
	switch (di->bat->batt_id)
	{
	case 1:
		Pdt = PDT_FORMOSA;
		break;
	case 2:
		Pdt = PDT_WTE;
		break;
	default:
		Pdt = PDT_FORMOSA;
	}
	// Pd_temp=(30-Temp)*It*Pdt 	;( It=I,  if It>0.36, It=0.36 )
	// mPd_temp = (300 - Temp) * mIt * Pdt * 1000 / (10 * 1000 * 10000); // overflow
	mPd_temp = (300 - Temp) * mIt * Pdt / (10 * 10000);
//	printk("[BATT][ALG] mPd_temp = %d\n", mPd_temp);
//	printk("[BATT][ALG] Temp = %d, mIt = %d, Pdt = %d\n", Temp, mIt, Pdt);

	tbl = di->bat->bat_type[di->bat->batt_id].v_to_cap_tbl;
	tbl_size = di->bat->bat_type[di->bat->batt_id].n_v_cap_tbl_elements;
	for (i = 0; i < tbl_size; ++i) {
		if (mVi > tbl[i].voltage)
			break;
	}
	if (i == tbl_size)	i = tbl_size - 1;
#if 0
	if (mVi > tbl[0].voltage)
		Pini = tbl[0].capacity; // 100
	else if (mVi < tbl[tbl_size - 1].voltage)
		Pini = tbl[tbl_size - 1].capacity; // 0
	else
		Pini = (mVi - tbl[i].voltage) * (tbl[i - 1].capacity - tbl[i].capacity) \
			/ (tbl[i - 1].voltage - tbl[i].voltage) + tbl[i].capacity;
#else
	Pini = tbl[i].capacity;
#endif
	mVth = tbl[i].voltage;
	if (Pini >= 90) /* FIXME : Pini = 100  */
		mdVi = tbl[0].voltage - tbl[1].voltage + mPd_temp;
	else
		mdVi = tbl[i - 1].voltage - tbl[i].voltage;
	// VCBI= { (%(ini))+ 10*[(Vi-(Vth-Pd_temp))/dVi ]}*100	 (%)
	vCBI = (Pini * 10 + ((mVi - (mVth - mPd_temp)) * 10 * 10 / mdVi)); // make VCBI between 0 ~ 1000
	vCBI = (vCBI > 1000) ? 1000 : vCBI;
	vCBI = (vCBI < 0) ? 0 : vCBI;

	if (is_calc_new_VCBI)
		VCBI = vCBI;
	printk("[BATT][ALG] VCBI = %d\n", vCBI);
//	printk("[BATT][ALG] Pini = %d, mVth = %d, mdVi = %d\n", Pini, mVth, mdVi);

	FLTemp = ab8500_fg_calc_FLTemp(di);

//	RARC = VCBI;
//	MBI = ab8500_fg_calc_MBI(di);

//	BATT_LOG("Measured Vbat: %dmV,Compensated Vbat %dmV, "
//		"R: %dmOhm, Current: %dmA Vbat Samples: %d",
//		di->vbat, vbat_comp, res, di->inst_curr, i);

	fg_batt_data.voltage_mV = di->vbat;
	fg_batt_data.current_mA = di->inst_curr;
	fg_batt_data.pd_m = mPd_m;
	fg_batt_data.KADC_01p = vCBI;
	if (di->init_capacity) {
		fg_batt_data.fst_V = di->vbat;
		fg_batt_data.fst_I = di->inst_curr;
		fg_batt_data.fst_T = di->bat_temp;
		fg_batt_data.fst_P = VCBI;
	}
	// ab8500_chargalg_update_adc(FG_PARAM, &fg_batt_data);

	return VCBI;
}
/* HTC_KER_END */
/**
 * ab8500_fg_load_comp_volt_to_capacity() - Load compensated voltage based capacity
 * @di:		pointer to the ab8500_fg structure
 *
 * Returns battery capacity based on battery voltage that is load compensated
 * for the voltage drop
 */
static int ab8500_fg_load_comp_volt_to_capacity(struct ab8500_fg *di)
{
	int vbat_comp, res;
	int i = 0;
	int vbat = 0;
	int ret = 0; /* HTC_KER_ADD, ken, ste patch */
	struct timeval tv; /* HTC_KER_ADD, ken, ste patch */

	//nmk_config_pin(GPIO76_GPIO | PIN_OUTPUT_HIGH, false);
	printk ("[HW TEST] GPIO76 set high, ibat\n");
	ab8500_fg_inst_curr_start(di);

	do {
		vbat += ab8500_fg_bat_voltage(di);
		i++;
	} while (!ab8500_fg_inst_curr_done(di));

	ab8500_fg_inst_curr_finalize(di, &di->inst_curr);
	printk ("[HW TEST] GPIO76 set low, ibat\n");
	//nmk_config_pin(GPIO76_GPIO | PIN_OUTPUT_LOW, false);

	di->vbat = vbat / i;
	res = ab8500_fg_battery_resistance(di); // return value is T * 100

	/* Use Ohms law to get the load compensated voltage */
#if 0
	vbat_comp = di->vbat - (di->inst_curr * res) / 1000;
#else
	/* Pd_M = (I) *(1/T+Rpack+Rconnect)     ;(Rpack=0.044,  Rconnect=0.02) */
	/* Vi = ( Vbat +Pd_M) */
	vbat_comp = di->vbat + ((di->inst_curr * 100) / res + di->inst_curr * (RPACK + RCONNECT) / 1000); 
#endif

	pr_info(DRIVER_ZONE "Measured Vbat: %dmV,Compensated Vbat %dmV, "
		"R: %dmOhm, Current: %dmA Vbat Samples: %d\n",
		di->vbat, vbat_comp, res, di->inst_curr, i);

	ret = ab8500_fg_volt_to_capacity(di, vbat_comp);
	return ret;
}

/**
 * ab8500_fg_convert_mah_to_permille() - Capacity in mAh to permille
 * @di:		pointer to the ab8500_fg structure
 * @cap_mah:	capacity in mAh
 *
 * Converts capacity in mAh to capacity in permille
 */
static int ab8500_fg_convert_mah_to_permille(struct ab8500_fg *di, int cap_mah)
{
#if 0
	return (cap_mah * 1000) / di->bat_cap.max_mah_design;
#else /* HTC_KER_START, ken battery algorithm */
	return (cap_mah * 1000) / di->bat_cap.max_mah;
#endif /* HTC_KER_END */
}

/**
 * ab8500_fg_convert_permille_to_mah() - Capacity in permille to mAh
 * @di:		pointer to the ab8500_fg structure
 * @cap_pm:	capacity in permille
 *
 * Converts capacity in permille to capacity in mAh
 */
static int ab8500_fg_convert_permille_to_mah(struct ab8500_fg *di, int cap_pm)
{
#if 0
	return cap_pm * di->bat_cap.max_mah_design / 1000;
#else /* HTC_KER_START, ken battery algorithm */
	return cap_pm * di->bat_cap.max_mah / 1000;
#endif/* HTC_KER_END */
}

/**
 * ab8500_fg_convert_mah_to_uwh() - Capacity in mAh to uWh
 * @di:		pointer to the ab8500_fg structure
 * @cap_mah:	capacity in mAh
 *
 * Converts capacity in mAh to capacity in uWh
 */
static int ab8500_fg_convert_mah_to_uwh(struct ab8500_fg *di, int cap_mah)
{
	u64 div_res;
	u32 div_rem;

	div_res = ((u64) cap_mah) * ((u64) di->vbat_nom);
	div_rem = do_div(div_res, 1000);

	/* Make sure to round upwards if necessary */
	if (div_rem >= 1000 / 2)
		div_res++;

	return (int) div_res;
}

/**
 * ab8500_fg_calc_cap_charging() - Calculate remaining capacity while charging
 * @di:		pointer to the ab8500_fg structure
 *
 * Return the capacity in mAh based on previous calculated capcity and the FG
 * accumulator register value. The filter is filled with this capacity
 */
static int ab8500_fg_calc_cap_charging(struct ab8500_fg *di)
{
	pr_debug(DRIVER_ZONE "cap_mah %d accu_charge %d\n",
		di->bat_cap.mah,
		di->accu_charge);

	/* Capacity should not be less than 0 */
	if (di->bat_cap.mah + di->accu_charge > 0)
		di->bat_cap.mah += di->accu_charge;
	else
		di->bat_cap.mah = 0;
	/*
	 * We force capacity to 100% once when the algorithm
	 * reports that it's full.
	 */
	if (di->bat_cap.mah >= di->bat_cap.max_mah_design ||
		di->flags.force_full) {
		di->bat_cap.mah = di->bat_cap.max_mah_design;
	}

	ab8500_fg_fill_cap_sample(di, di->bat_cap.mah);
	di->bat_cap.permille =
		ab8500_fg_convert_mah_to_permille(di, di->bat_cap.mah);
printk("[BATT] di->bat_cap.permille = %d\n", di->bat_cap.permille);

	/* We need to update battery voltage and inst current when charging */
	di->vbat = ab8500_fg_bat_voltage(di);
printk("[BATT][ADC][VOLT] 2.di->vbat = %d mV\n", di->vbat);
	di->inst_curr = ab8500_fg_inst_curr_blocking(di);
printk("[BATT][ADC][CURR] 2.di->inst_curr = %d mA\n", di->inst_curr);

	return di->bat_cap.mah;
}

/**
 * ab8500_fg_calc_cap_discharge_voltage() - Capacity in discharge with voltage
 * @di:		pointer to the ab8500_fg structure
 * @comp:	if voltage should be load compensated before capacity calc
 *
 * Return the capacity in mAh based on the battery voltage. The voltage can
 * either be load compensated or not. This value is added to the filter and a
 * new mean value is calculated and returned.
 */
static int ab8500_fg_calc_cap_discharge_voltage(struct ab8500_fg *di, bool comp)
{
	int permille, mah;

#if 0
	if (comp)
		permille = ab8500_fg_load_comp_volt_to_capacity(di);
	else
		permille = ab8500_fg_uncomp_volt_to_capacity(di);
#else /* HTC_KER_START, ken battery algorithm */
	/* one of 3 condition */
	if (di->init_capacity
		|| VCBI_resume
		|| di->low_bat_event == FG_LOW_EVT_3400) {
		if (di->init_capacity)
			printk("[BATT][ALG] 1.calculate VCBI, when init capacity\n");
		else if (VCBI_resume)
			printk("[BATT][ALG] 2.calculate VCBI, when resume\n");
		else /* di->low_bat_event == FG_LOW_EVT_3400 */ 
			printk("[BATT][ALG] 3.calculate VCBI, when low battery 3.4V\n");

		ab8500_fg_clear_cap_samples(di);

		mutex_lock(&g_vcbi_lock);
		ACR = 0;
		ab8500_fg_calc_VCBI(di, true);
		mutex_unlock(&g_vcbi_lock);

		if (di->init_capacity && fg_init_vbat != 0 && fg_init_vbat < 3600) {
			VCBI = 20;
			fg_batt_data.fst_P = VCBI; // update first VCBI
		}

		VCBI_resume = false;

		permille = ab8500_fg_calc_MBI(di, false);
	} else {
		ab8500_fg_calc_VCBI(di, false);  /* HTC_KER_ADD, ken, only use for debug in Battery View & Log */
		if (comp)
			permille = ab8500_fg_load_comp_volt_to_capacity(di); // ken_alg : first volt
		else
			permille = ab8500_fg_uncomp_volt_to_capacity(di);

		permille = RP;
	}
#endif /* HTC_KER_END */

	mah = ab8500_fg_convert_permille_to_mah(di, permille);

	di->bat_cap.mah = ab8500_fg_add_cap_sample(di, mah);
#if 0
	di->bat_cap.permille =
		ab8500_fg_convert_mah_to_permille(di, di->bat_cap.mah);
#else /* HTC_KER_START, ken battery algorithm */
	di->bat_cap.permille = permille; // MBI
printk("[BATT] di->bat_cap.permille = %d\n", di->bat_cap.permille);
#endif /* HTC_KER_END */

	return di->bat_cap.mah;
}

/**
 * ab8500_fg_calc_cap_discharge_fg() - Capacity in discharge with FG
 * @di:		pointer to the ab8500_fg structure
 *
 * Return the capacity in mAh based on previous calculated capcity and the FG
 * accumulator register value. This value is added to the filter and a
 * new mean value is calculated and returned.
 */
static int ab8500_fg_calc_cap_discharge_fg(struct ab8500_fg *di)
{
	int permille_volt, permille;

	pr_debug(DRIVER_ZONE "cap_mah %d accu_charge %d\n",
		di->bat_cap.mah,
		di->accu_charge);

	/* Capacity should not be less than 0 */
	if (di->bat_cap.mah + di->accu_charge > 0)
		di->bat_cap.mah += di->accu_charge;
	else
		di->bat_cap.mah = 0;

	if (di->bat_cap.mah >= di->bat_cap.max_mah_design)
		di->bat_cap.mah = di->bat_cap.max_mah_design;

	/*
	 * Check against voltage based capacity. It can not be lower
	 * than what the uncompensated voltage says
	 */
	permille = ab8500_fg_convert_mah_to_permille(di, di->bat_cap.mah);
#if 0 /* HTC_KER_START, ken, use coulomb counter */
	permille_volt = ab8500_fg_uncomp_volt_to_capacity(di);

	if (permille < permille_volt) {
		di->bat_cap.permille = permille_volt;
printk("[BATT] %s, 1. di->bat_cap.permille = %d\n", __func__, di->bat_cap.permille);
		di->bat_cap.mah = ab8500_fg_convert_permille_to_mah(di,
			di->bat_cap.permille);

		BATT_LOG("%s voltage based: perm %d perm_volt %d",
			__func__,
			permille,
			permille_volt);

		ab8500_fg_fill_cap_sample(di, di->bat_cap.mah);
	} else {
#endif /* HTC_KER_END */
		ab8500_fg_fill_cap_sample(di, di->bat_cap.mah);
		di->bat_cap.permille =
			ab8500_fg_convert_mah_to_permille(di, di->bat_cap.mah);
printk("[BATT] 2. di->bat_cap.permille = %d\n", di->bat_cap.permille);
#if 0 /* HTC_KER_START, ken */
	}
#endif /* HTC_KER_END */

	return di->bat_cap.mah;
}

/**
 * ab8500_fg_capacity_level() - Get the battery capacity level
 * @di:		pointer to the ab8500_fg structure
 *
 * Get the battery capacity level based on the capacity in percent
 */
static int ab8500_fg_capacity_level(struct ab8500_fg *di)
{
	int ret, percent;

	percent = DIV_ROUND_CLOSEST(di->bat_cap.permille, 10);

	if (percent <= di->bat->cap_levels->critical ||
		di->flags.low_bat)
		ret = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
	else if (percent <= di->bat->cap_levels->low)
		ret = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	else if (percent <= di->bat->cap_levels->normal)
		ret = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
	else if (percent <= di->bat->cap_levels->high)
		ret = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
	else
		ret = POWER_SUPPLY_CAPACITY_LEVEL_FULL;

	return ret;
}

/**
 * ab8500_fg_calculate_scaled_capacity() - Capacity scaling
 * @di:		pointer to the ab8500_fg structure
 *
 * Calculates the capacity to be shown to upper layers. Scales the capacity
 * to have 100% as a reference from the actual capacity upon removal of charger
 * when charging is in maintenance mode.
 */
static int ab8500_fg_calculate_scaled_capacity(struct ab8500_fg *di)
{
	struct ab8500_fg_cap_scaling *cs = &di->bat_cap.cap_scale;
	int capacity = di->bat_cap.prev_percent;

	if (!cs->enable)
		return capacity;

	/*
	 * As long as we are in fully charge mode scale the capacity
	 * to show 100%.
	 */
	if (di->flags.fully_charged) {
		cs->cap_to_scale[0] = 100;
		cs->cap_to_scale[1] =
			max(capacity, di->bat->fg_params->maint_thres);
		pr_debug(DRIVER_ZONE "Scale cap with %d/%d\n",
			 cs->cap_to_scale[0], cs->cap_to_scale[1]);
	}

	/* Calculates the scaled capacity. */
	if ((cs->cap_to_scale[0] != cs->cap_to_scale[1])
					&& (cs->cap_to_scale[1] > 0))
		capacity = min(100,
				 DIV_ROUND_CLOSEST(di->bat_cap.prev_percent *
						 cs->cap_to_scale[0],
						 cs->cap_to_scale[1]));

	if (di->flags.charging) {
		if (capacity < cs->disable_cap_level) {
			cs->disable_cap_level = capacity;
			pr_debug(DRIVER_ZONE "Cap to stop scale lowered %d%%\n",
				cs->disable_cap_level);
		} else if (!di->flags.fully_charged) {
			if (di->bat_cap.prev_percent >=
			    cs->disable_cap_level) {
				pr_debug(DRIVER_ZONE "Disabling scaled capacity\n");
				cs->enable = false;
				capacity = di->bat_cap.prev_percent;
			} else {
				pr_debug(DRIVER_ZONE
					"Waiting in cap to level %d%%\n",
					cs->disable_cap_level);
				capacity = cs->disable_cap_level;
			}
		}
	}

	return capacity;
}

/**
 * ab8500_fg_update_cap_scalers() - Capacity scaling
 * @di:		pointer to the ab8500_fg structure
 *
 * To be called when state change from charge<->discharge to update
 * the capacity scalers.
 */
static void ab8500_fg_update_cap_scalers(struct ab8500_fg *di)
{
	struct ab8500_fg_cap_scaling *cs = &di->bat_cap.cap_scale;

	if (!cs->enable)
		return;
	if (di->flags.charging) {
		di->bat_cap.cap_scale.disable_cap_level =
			di->bat_cap.cap_scale.scaled_cap;
		pr_debug(DRIVER_ZONE "Cap to stop scale at charge %d%%\n",
				di->bat_cap.cap_scale.disable_cap_level);
	} else {
		if (cs->scaled_cap != 100) {
			cs->cap_to_scale[0] = cs->scaled_cap;
			cs->cap_to_scale[1] = di->bat_cap.prev_percent;
		} else {
			cs->cap_to_scale[0] = 100;
			cs->cap_to_scale[1] =
				max(di->bat_cap.prev_percent,
				    di->bat->fg_params->maint_thres);
		}

		pr_debug(DRIVER_ZONE "Cap to scale at discharge %d/%d\n",
				cs->cap_to_scale[0], cs->cap_to_scale[1]);
	}
}

/**
 * ab8500_fg_check_capacity_limits() - Check if capacity has changed
 * @di:		pointer to the ab8500_fg structure
 * @init:	capacity is allowed to go up in init mode
 *
 * Check if capacity or capacity limit has changed and notify the system
 * about it using the power_supply framework
 */
static void ab8500_fg_check_capacity_limits(struct ab8500_fg *di, bool init)
{
	bool changed = false;
#if 0
	int percent = DIV_ROUND_CLOSEST(di->bat_cap.permille, 10);
printk("[BATT] %s, di->bat_cap.permille = %d\n", __func__, di->bat_cap.permille);
#else /* HTC_KER_START, ken battery algorithm */
	int percent;
	ktime_t now_time_ktime = ktime_get_real();

	BATT_LOG("fg_check_capacity_limits");

	if (!di->flags.low_bat && di->low_bat_event == FG_LOW_EVT_NONE) {
		ab8500_fg_calc_VCBI(di, false); // for update Battery View item
		di->bat_cap.permille = RP;
	}

	if (di->low_bat_event == FG_LOW_EVT_3400) {
		BATT_LOG("!!!!!! Battery low, 3400mV !!!!!!");
		ab8500_fg_calc_cap_discharge_voltage(di, true);
		di->low_bat_event = FG_LOW_EVT_NONE;
	}
#if 0
	percent = DIV_ROUND_CLOSEST(di->bat_cap.permille, 10);
#else /* HTC_KER_MOD, ken, round up had been done in RP */
	percent = di->bat_cap.permille / 10;
#endif
printk("[BATT] di->bat_cap.permille = %d\n", di->bat_cap.permille);
	di->bat_cap.mah = ab8500_fg_convert_permille_to_mah(di, di->bat_cap.permille);
#endif /* HTC_KER_END */

	di->bat_cap.level = ab8500_fg_capacity_level(di);

	if (di->bat_cap.level != di->bat_cap.prev_level) {
		/*
		 * We do not allow reported capacity level to go up
		 * unless we're charging or if we're in init
		 */
		if (!(!di->flags.charging && di->bat_cap.level >
			di->bat_cap.prev_level) || init) {
			BATT_LOG("level changed from %d to %d",
				di->bat_cap.prev_level,
				di->bat_cap.level);
			di->bat_cap.prev_level = di->bat_cap.level;
			changed = true;
		} else {
			BATT_LOG("level not allowed to go up "
				"since no charger is connected: %d to %d",
				di->bat_cap.prev_level,
				di->bat_cap.level);
		}
	}

	/*
	 * If we have received the LOW_BAT IRQ, set capacity to 0 to initiate
	 * shutdown
	 */
#if 0
	if (di->flags.low_bat) {
		BATT_LOG("Battery low, set capacity to 0");
		di->bat_cap.prev_percent = 0;
		di->bat_cap.permille = 0;
		percent = 0;
		di->bat_cap.prev_mah = 0;
		di->bat_cap.mah = 0;
		changed = true;
#else
	// 2.91V low battery
	if (di->flags.low_bat && percent != 0) {
		BATT_LOG("!!!!!! Battery low, 2910mV !!!!!!, set capacity to 0");
		mutex_lock(&g_vcbi_lock);
		VCBI = 0;
		ACR = 0;
		mutex_unlock(&g_vcbi_lock);
		RARC = 0;
		RP = 0;
		di->bat_cap.prev_percent = 0;
		di->bat_cap.permille = 0;
		di->bat_cap.prev_mah = 0;
		di->bat_cap.mah = 0;
		percent = 0;
		changed = true;
	/* HTC_KER_START, ken, handle 3.15V low battery */
	} else if (di->low_bat_event == FG_LOW_EVT_3150) {
		BATT_LOG("!!!!!! Battery low, 3150mV !!!!!!");
		di->low_bat_event = FG_LOW_EVT_NONE;
		if (RARC > 10) {
			mutex_lock(&g_vcbi_lock);
			VCBI = 10;
			ACR = 0;
			mutex_unlock(&g_vcbi_lock);
			RARC = 10;
			RP = 10;
			di->bat_cap.prev_percent = 1;
			di->bat_cap.permille = 10;
			di->bat_cap.prev_mah = 1;
			di->bat_cap.mah = 1;
			percent = 1;
			changed = true;
		}
#endif /* HTC_KER_END, ken */
#if 0 // move to above to avoid the percentage increased issue
	/* HTC_KER_START, ken battery algorithm */
	} else if (di->low_bat_event == FG_LOW_EVT_3400) {
		BATT_LOG("!!!!!! Battery low, 3400mV !!!!!!");
		ab8500_fg_calc_cap_discharge_voltage(di, true);
		di->bat_cap.prev_mah = di->bat_cap.mah;
		di->bat_cap.prev_percent = di->bat_cap.permille / 10;
		di->low_bat_event = FG_LOW_EVT_NONE;
		changed = true;
	/* HTC_KER_END */
#endif
	} else if (di->flags.fully_charged) {
		/*
		 * We report 100% if algorithm reported fully charged
		 * and show 100% during maintenance charging (scaling).
		 */
		if (di->flags.force_full) {
			di->bat_cap.prev_percent = percent;
			di->bat_cap.prev_mah = di->bat_cap.mah;

			changed = true;

			if (!di->bat_cap.cap_scale.enable &&
						di->bat->capacity_scaling) {
				di->bat_cap.cap_scale.enable = true;
				di->bat_cap.cap_scale.cap_to_scale[0] = 100;
				di->bat_cap.cap_scale.cap_to_scale[1] =
						di->bat_cap.prev_percent;
				di->bat_cap.cap_scale.disable_cap_level = 100;
			}
		} else if (di->bat_cap.prev_percent != percent) {
			pr_debug(DRIVER_ZONE
				"battery reported full "
				"but capacity dropping: %d\n",
				percent);
			di->bat_cap.prev_percent = percent;
			di->bat_cap.prev_mah = di->bat_cap.mah;

			changed = true;
		}
	} else if (di->bat_cap.prev_percent != percent) {
	#if 0
		if (percent == 0) {
			/*
			 * We will not report 0% unless we've got
			 * the LOW_BAT IRQ, no matter what the FG
			 * algorithm says.
			 */
			di->bat_cap.prev_percent = 1;
			di->bat_cap.permille = 1;
			di->bat_cap.prev_mah = 1;
			di->bat_cap.mah = 1;
			percent = 1;

			changed = true;
		} else if (!(!di->flags.charging &&
			percent > di->bat_cap.prev_percent) || init) {
	#else /* HTC_KER_MOD, try to fix percentage under 0 issue */
		if (!(!di->flags.charging &&
			percent > di->bat_cap.prev_percent) || di->init_capacity) {
	#endif
			/*
			 * We do not allow reported capacity to go up
			 * unless we're charging or if we're in init
			 */
			BATT_LOG(
				"capacity changed from %d to %d (%d)",
				di->bat_cap.prev_percent,
				percent,
				di->bat_cap.permille);
		#if 0
			di->bat_cap.prev_percent = percent;
		#else
			/* HTC_KER_START, ken, change percentage not more than 2% */
			if (di->init_capacity) {
				di->bat_cap.prev_percent = percent;
				changed = true;
			} else {
				u64 p_time = 0;
				int delta = percent - di->bat_cap.prev_percent;

				p_time = MSPERIOD(now_time_ktime, pre_percent_update_ktime);
				BATT_LOG("p_time=%llu ms, delta=%d, di->sleep_time=%d", p_time, delta, di->sleep_time);

				if (di->sleep_time <= (3 * 60) && di->sleep_time > 0) {				
					if (delta > 0)
						di->bat_cap.prev_percent += 1;
					else if (delta < 0)
						di->bat_cap.prev_percent -= 1;
					else
						di->bat_cap.prev_percent = percent;

					changed = true;

				} else if (p_time >= 1 * 55 * 1000) { // || (di->sleep_time > 3 * 60)
					if (delta >= 2)
						di->bat_cap.prev_percent += 2;
					else if (delta <= -2)
						di->bat_cap.prev_percent -= 2;
					else
						di->bat_cap.prev_percent = percent;

					changed = true;
				}

				if (di->bat_cap.prev_percent > 100)
					di->bat_cap.prev_percent = 100;

				if (di->bat_cap.prev_percent < 0)
					di->bat_cap.prev_percent = 0;
				
				if (di->bat_cap.prev_percent == 0) {
					di->bat_cap.permille = 0;
					di->bat_cap.prev_mah = 0;
					di->bat_cap.mah = 0;
					percent = 0;
				}
			}
			/* HTC_KER_END */
		#endif
			di->bat_cap.prev_mah = di->bat_cap.mah;

			if (changed)
				BATT_LOG("changed=%d", changed);
		} else {
			BATT_LOG("capacity not allowed to go up since "
				"no charger is connected: %d to %d (%d)",
				di->bat_cap.prev_percent,
				percent,
				di->bat_cap.permille);
		}
#if 0 /* HTC_KER_START, ken battery algorithm */
	/* HTC_KER_START, ken, to fast adjust capacity temply*/
	}else if (!(!di->flags.charging &&
		percent > di->bat_cap.prev_percent) || init) {
		if (di->vbat <= di->bat->bat_type[di->bat->batt_id].v_to_cap_tbl[9].voltage
			&& di->bat_cap.prev_percent > 10) {
			di->bat_cap.prev_percent = 10;
			di->bat_cap.prev_mah = di->bat_cap.prev_percent * di->bat_cap.max_mah_design / 1000;
			di->bat_cap.mah = di->bat_cap.prev_mah;
			changed = true;
			BATT_LOG("%s 2 : force 10 percent\n", __func__);
		}
	
		if (di->vbat <= di->bat->bat_type[di->bat->batt_id].v_to_cap_tbl[10].voltage
			&& di->bat_cap.prev_percent > 1) {
			di->bat_cap.prev_percent = 1;
			di->bat_cap.permille = 1;
			di->bat_cap.prev_mah = 1;
			di->bat_cap.mah = 1;
			percent = 1;
			changed = true;
			BATT_LOG("%s 2 : force 1 percent\n", __func__);
		}
	/* HTC_KER_END */
#endif /* HTC_KER_END */
	}

	/* HTC_KER_START, ken, updaet to Battery View */
	MBI = di->bat_cap.prev_percent;
	fg_batt_data.MBI = MBI;
	printk("[BATT][ALG] MBI = %d\n", MBI);
	ab8500_chargalg_update_adc(FG_PARAM, &fg_batt_data);
	/* HTC_KER_END */

	di->sleep_time = 0; // reset value

	if (changed) {
		pre_percent_update_ktime = now_time_ktime;
		if (di->bat->capacity_scaling) {
			di->bat_cap.cap_scale.scaled_cap =
				ab8500_fg_calculate_scaled_capacity(di);

			BATT_LOG("capacity=%d (%d)",
				di->bat_cap.prev_percent,
				di->bat_cap.cap_scale.scaled_cap);
		}
		power_supply_changed(&di->fg_psy);
		if (di->flags.fully_charged && di->flags.force_full) {
			pr_debug(DRIVER_ZONE "Battery full, notifying.\n");
			di->flags.force_full = false;
			sysfs_notify(&di->fg_kobject, NULL, "charge_full");
		}
		sysfs_notify(&di->fg_kobject, NULL, "charge_now");
	}
}

void ab8500_fg_charge_state_to(struct ab8500_fg *di,
	enum ab8500_fg_charge_state new_state)
{
	BATT_LOG("Charge state from %d [%s] to %d [%s]",
		di->charge_state,
		charge_state[di->charge_state],
		new_state,
		charge_state[new_state]);

	di->charge_state = new_state;
}

void ab8500_fg_discharge_state_to(struct ab8500_fg *di,
	enum ab8500_fg_charge_state new_state)
{
	BATT_LOG("Disharge state from %d [%s] to %d [%s]",
		di->discharge_state,
		discharge_state[di->discharge_state],
		new_state,
		discharge_state[new_state]);

	di->discharge_state = new_state;
}

/**
 * ab8500_fg_algorithm_charging() - FG algorithm for when charging
 * @di:		pointer to the ab8500_fg structure
 *
 * Battery capacity calculation state machine for when we're charging
 */
static void ab8500_fg_algorithm_charging(struct ab8500_fg *di)
{
	/*
	 * If we change to discharge mode
	 * we should start with recovery
	 */
	if (di->discharge_state != AB8500_FG_DISCHARGE_INIT_RECOVERY)
		ab8500_fg_discharge_state_to(di,
			AB8500_FG_DISCHARGE_INIT_RECOVERY);

	switch (di->charge_state) {
	case AB8500_FG_CHARGE_INIT:
		di->fg_samples = SEC_TO_SAMPLE(
			di->bat->fg_params->accu_charging); // about 30 sec

		ab8500_fg_coulomb_counter(di, true);
		ab8500_fg_charge_state_to(di, AB8500_FG_CHARGE_READOUT);

		break;

	case AB8500_FG_CHARGE_READOUT:
		/*
		 * Read the FG and calculate the new capacity
		 */
		mutex_lock(&di->cc_lock);
		if (!di->flags.conv_done && !di->flags.force_full) {
			/* Wasn't the CC IRQ that got us here */
			mutex_unlock(&di->cc_lock);
			BATT_LOG("CC conv not done");

			break;
		}
		di->flags.conv_done = false;
		mutex_unlock(&di->cc_lock);

		ab8500_fg_calc_cap_charging(di);

		break;

	default:
		break;
	}

	/* Check capacity limits */
	ab8500_fg_check_capacity_limits(di, false);

	/* HTC_KER_START, ken battery algorithm */
	if (di->low_bat_hold == LOW_BAT_TH2) {
		static int cnt = 0;
		if (di->vbat > LOW_BAT_TH1)
			cnt++;
		if (cnt > 3) {
			int ret;

			cnt = 0;
			di->low_bat_hold = LOW_BAT_TH1;

			/* Low Battery Voltage */
			ret = abx500_set_register_interruptible(di->dev,
				AB8500_SYS_CTRL2_BLOCK,
				AB8500_LOW_BAT_REG,
				ab8500_volt_to_regval(
					di->low_bat_hold) << 1 |
				LOW_BAT_ENABLE);
			if (ret) {
				BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
				/* goto out; */
			}
		}
	}
	/* HTC_KER_END */
}

static void force_capacity(struct ab8500_fg *di)
{
	int cap;

	ab8500_fg_clear_cap_samples(di);
	cap = di->bat_cap.user_mah;
	if (cap > di->bat_cap.max_mah_design) {
		pr_debug(DRIVER_ZONE "Remaining cap %d can't be bigger than total"
			" %d\n", cap, di->bat_cap.max_mah_design);
		cap = di->bat_cap.max_mah_design;
	}
	ab8500_fg_fill_cap_sample(di, di->bat_cap.user_mah);
	di->bat_cap.permille = ab8500_fg_convert_mah_to_permille(di, cap);
printk("[BATT] di->bat_cap.permille = %d\n", di->bat_cap.permille);
	di->bat_cap.mah = cap;
	ab8500_fg_check_capacity_limits(di, true);
}

static bool check_sysfs_capacity(struct ab8500_fg *di)
{
	int cap, lower, upper;
	int cap_permille;

	cap = di->bat_cap.user_mah;

	cap_permille = ab8500_fg_convert_mah_to_permille(di,
		di->bat_cap.user_mah);

	lower = di->bat_cap.permille - di->bat->fg_params->user_cap_limit * 10;
	upper = di->bat_cap.permille + di->bat->fg_params->user_cap_limit * 10;

	if (lower < 0)
		lower = 0;
	/* 1000 is permille, -> 100 percent */
	if (upper > 1000)
		upper = 1000;

	pr_debug(DRIVER_ZONE "Capacity limits:"
		" (Lower: %d User: %d Upper: %d) [user: %d, was: %d]\n",
		lower, cap_permille, upper, cap, di->bat_cap.mah);

	/* If within limits, use the saved capacity and exit estimation...*/
	if (cap_permille > lower && cap_permille < upper) {
		pr_debug(DRIVER_ZONE "OK! Using users cap %d uAh now\n", cap);
		force_capacity(di);
		return true;
	}
	pr_debug(DRIVER_ZONE "Capacity from user out of limits, ignoring");
	return false;
}

/**
 * ab8500_fg_algorithm_discharging() - FG algorithm for when discharging
 * @di:		pointer to the ab8500_fg structure
 *
 * Battery capacity calculation state machine for when we're discharging
 */
static void ab8500_fg_algorithm_discharging(struct ab8500_fg *di)
{
	int sleep_time;
	int ret; /* HTC_KER_ADD, ken, ste patch (62.5 ms) */

printk("[BATT] discharge_state = %d\n", di->discharge_state);

	/* If we change to charge mode we should start with init */
	if (di->charge_state != AB8500_FG_CHARGE_INIT)
		ab8500_fg_charge_state_to(di, AB8500_FG_CHARGE_INIT);

	switch (di->discharge_state) {
	case AB8500_FG_DISCHARGE_INIT:
		/* We use the FG IRQ to work on */
		di->init_cnt = 0;
		di->fg_samples = SEC_TO_SAMPLE(di->bat->fg_params->init_timer);
		ab8500_fg_coulomb_counter(di, true);
		ab8500_fg_discharge_state_to(di,
			AB8500_FG_DISCHARGE_INITMEASURING);

		/* Intentional fallthrough */
	case AB8500_FG_DISCHARGE_INITMEASURING:
		/*
		 * Discard a number of samples during startup.
		 * After that, use compensated voltage for a few
		 * samples to get an initial capacity.
		 * Then go to READOUT
		 */
		sleep_time = di->bat->fg_params->init_timer;

		/* Discard the first [x] seconds */
		if (di->init_cnt > di->bat->fg_params->init_discard_time) {
			ab8500_fg_calc_cap_discharge_voltage(di, true);

			ab8500_fg_check_capacity_limits(di, true);
		}

		di->init_cnt += sleep_time;
		if (di->init_cnt > di->bat->fg_params->init_total_time)
			ab8500_fg_discharge_state_to(di,
				AB8500_FG_DISCHARGE_READOUT_INIT);

		break;

	case AB8500_FG_DISCHARGE_INIT_RECOVERY:
		di->recovery_cnt = 0;
		di->recovery_needed = true;
		ab8500_fg_discharge_state_to(di,
			AB8500_FG_DISCHARGE_RECOVERY);

		/* Intentional fallthrough */

	case AB8500_FG_DISCHARGE_RECOVERY:
		sleep_time = di->bat->fg_params->recovery_sleep_timer;

		/*
		 * We should check the power consumption
		 * If low, go to READOUT (after x min) or
		 * RECOVERY_SLEEP if time left.
		 * If high, go to READOUT
		 */
		di->inst_curr = ab8500_fg_inst_curr_blocking(di);
		printk("[BATT][ADC][CURR] 3.di->inst_curr = %d mA\n", di->inst_curr);

		if (ab8500_fg_is_low_curr(di, di->inst_curr)) {
			if (di->recovery_cnt >
				di->bat->fg_params->recovery_total_time) {
				di->fg_samples = SEC_TO_SAMPLE(
					di->bat->fg_params->accu_high_curr);
				ab8500_fg_coulomb_counter(di, true);
				ab8500_fg_discharge_state_to(di,
					AB8500_FG_DISCHARGE_READOUT);
				di->recovery_needed = false;
			} else {
				queue_delayed_work(di->fg_wq,
					&di->fg_periodic_work,
					sleep_time * HZ);
			}
			di->recovery_cnt += sleep_time;
		} else {
			di->fg_samples = SEC_TO_SAMPLE(
				di->bat->fg_params->accu_high_curr);
			ab8500_fg_coulomb_counter(di, true);
			ab8500_fg_discharge_state_to(di,
				AB8500_FG_DISCHARGE_READOUT);
		}
		break;

	case AB8500_FG_DISCHARGE_READOUT_INIT:
		di->fg_samples = SEC_TO_SAMPLE(
			di->bat->fg_params->accu_high_curr);
		ab8500_fg_coulomb_counter(di, true);
		ab8500_fg_discharge_state_to(di,
				AB8500_FG_DISCHARGE_READOUT);
		break;

	case AB8500_FG_DISCHARGE_READOUT:
		di->inst_curr = ab8500_fg_inst_curr_blocking(di);
		printk("[BATT][ADC][CURR] 4.di->inst_curr = %d mA\n", di->inst_curr);

		if (ab8500_fg_is_low_curr(di, di->inst_curr)) {
			/* Detect mode change */
			if (di->high_curr_mode) {
				di->high_curr_mode = false;
				di->high_curr_cnt = 0;
			}

			if (di->recovery_needed) {
				ab8500_fg_discharge_state_to(di,
					AB8500_FG_DISCHARGE_RECOVERY);

				queue_delayed_work(di->fg_wq,
					&di->fg_periodic_work, 0);

				break;
			}

			ab8500_fg_calc_cap_discharge_voltage(di, true);
		} else {
			mutex_lock(&di->cc_lock);
			if (!di->flags.conv_done) {
				/* Wasn't the CC IRQ that got us here */
				mutex_unlock(&di->cc_lock);
				BATT_LOG("CC conv not done");

				break;
			}
			di->flags.conv_done = false;
			mutex_unlock(&di->cc_lock);

			/* Detect mode change */
			if (!di->high_curr_mode) {
				di->high_curr_mode = true;
				di->high_curr_cnt = 0;
			}

			di->high_curr_cnt +=
				di->bat->fg_params->accu_high_curr;
			if (di->high_curr_cnt >
				di->bat->fg_params->high_curr_time)
				di->recovery_needed = true;

			ab8500_fg_calc_cap_discharge_fg(di);
		}

		ab8500_fg_check_capacity_limits(di, false);

		break;

	case AB8500_FG_DISCHARGE_WAKEUP:
		/* HTC_KER_START, ken, ste patch (62.5 ms) to modify the current getting time from 250 ms to 62.5 ms when device resume */
		ret = abx500_set_register_interruptible(di->dev, 0x11, 0x00, 0x01);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}
		ret = abx500_set_register_interruptible(di->dev, 0x12, 0x02,
				di->bat->fg_params->dis_wkup_cc_inttime);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}
		ret = abx500_set_register_interruptible(di->dev, 0x11, 0x00, 0x00);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}

		di->fg_samples = 4;
		/* HTC_KER_END */

		ab8500_fg_coulomb_counter(di, true);
		ab8500_fg_calc_cap_discharge_voltage(di, true);

		/* HTC_KER_START, ken, ste patch (62.5 ms) */
		ab8500_fg_check_capacity_limits(di, false);
		/* HTC_KER_END */

		di->fg_samples = SEC_TO_SAMPLE(
			di->bat->fg_params->accu_high_curr);

		/* HTC_KER_START, ken, ste patch (62.5 ms) */
		/*set timings to default value */
		ret = abx500_set_register_interruptible(di->dev, 0x11, 0x00, 0x01);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}
		ret = abx500_set_register_interruptible(di->dev, 0x12, 0x02,
				di->bat->fg_params->default_cc_inttime);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}
		ret = abx500_set_register_interruptible(di->dev, 0x11, 0x00, 0x00);
		if (ret < 0) {
			dev_err(di->dev, "write reg failed %d\n", ret);
		}
		/* HTC_KER_END */

		ab8500_fg_coulomb_counter(di, true);
		ab8500_fg_discharge_state_to(di,
				AB8500_FG_DISCHARGE_READOUT);
		break;

	default:
		break;
	}
}

/**
 * ab8500_fg_algorithm_calibrate() - Internal columb counter offset calibration
 * @di:		pointer to the ab8500_fg structure
 *
 */
static void ab8500_fg_algorithm_calibrate(struct ab8500_fg *di)
{
	int ret;

	switch (di->calib_state) {
	case AB8500_FG_CALIB_INIT:
		BATT_LOG("Calibration ongoing...");

		ret = abx500_mask_and_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG,
			CC_INT_CAL_N_AVG_MASK, CC_INT_CAL_SAMPLES_8);
		if (ret < 0)
			goto err;

		ret = abx500_mask_and_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG,
			CC_INTAVGOFFSET_ENA, CC_INTAVGOFFSET_ENA);
		if (ret < 0)
			goto err;
		di->calib_state = AB8500_FG_CALIB_WAIT;
		break;
	case AB8500_FG_CALIB_END:
		ret = abx500_mask_and_set_register_interruptible(di->dev,
			AB8500_GAS_GAUGE, AB8500_GASG_CC_CTRL_REG,
			CC_MUXOFFSET, CC_MUXOFFSET);
		if (ret < 0)
			goto err;
		di->flags.calibrate = false;
		BATT_LOG("Calibration done...");
		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
		break;
	case AB8500_FG_CALIB_WAIT:
		BATT_LOG("Calibration WFI");
	default:
		break;
	}
	return;
err:
	/* Something went wrong, don't calibrate then */
	BATT_ERR("failed to calibrate the CC");
	di->flags.calibrate = false;
	di->calib_state = AB8500_FG_CALIB_INIT;
	queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
}

/**
 * ab8500_fg_algorithm() - Entry point for the FG algorithm
 * @di:		pointer to the ab8500_fg structure
 *
 * Entry point for the battery capacity calculation state machine
 */
static void ab8500_fg_algorithm(struct ab8500_fg *di)
{
	static int is_over_3150_cnt = 0;
	static int is_over_3400_cnt = 0;

	if (di->flags.calibrate)
		ab8500_fg_algorithm_calibrate(di);
	else {
		if (di->flags.charging)
			ab8500_fg_algorithm_charging(di);
		else
			ab8500_fg_algorithm_discharging(di);
	}

	/* HTC_KER_START, ken battery algorithm */
	/* if low batt threshold = 2910 & vbat >3150 with charging, re-set low batt thresthold */
	if (di->low_bat_hold == LOW_BAT_TH3 && di->vbat > LOW_BAT_TH2 && di->flags.charging) {

		if (is_over_3150_cnt < 3)
			is_over_3150_cnt++;
		else {
			int ret;

			BATT_LOG("%s, set next higher low batt threshold to %dmV due to charging");

			is_over_3150_cnt = 0;
		
			di->low_bat_hold = LOW_BAT_TH2;
			/* Low Battery Voltage */
			ret = abx500_set_register_interruptible(di->dev,
				AB8500_SYS_CTRL2_BLOCK,
				AB8500_LOW_BAT_REG,
				ab8500_volt_to_regval(
					di->low_bat_hold) << 1 |
				LOW_BAT_ENABLE);
			if (ret) {
				BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
				/* goto out; */
			}
		}
	} else
		is_over_3150_cnt = 0;

	/* if low batt threshold = 3150 & vbat >3400 with charging, re-set low batt thresthold */
	if (di->low_bat_hold == LOW_BAT_TH2 && di->vbat > LOW_BAT_TH1 && di->flags.charging) {

		if (is_over_3400_cnt < 3)
			is_over_3400_cnt++;
		else {
			int ret;

			is_over_3400_cnt = 0;
		
			BATT_LOG("%s, set next higher low batt threshold to %dmV due to charging");

			di->low_bat_hold = (di->vbat > LOW_BAT_TH1) ? LOW_BAT_TH1 : LOW_BAT_TH2;
			/* Low Battery Voltage */
			ret = abx500_set_register_interruptible(di->dev,
				AB8500_SYS_CTRL2_BLOCK,
				AB8500_LOW_BAT_REG,
				ab8500_volt_to_regval(
					di->low_bat_hold) << 1 |
				LOW_BAT_ENABLE);
			if (ret) {
				BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
				/* goto out; */
			}
		}
	} else
		is_over_3400_cnt = 0; 
	/* HTC_KER_END */

#if 0
	dev_dbg(di->dev, "[FG_DATA] %d %d %d %d %d %d %d %d %d "
		"%d %d %d %d %d %d %d\n",
		di->bat_cap.max_mah_design,
		di->bat_cap.mah,
		di->bat_cap.permille,
		di->bat_cap.level,
		di->bat_cap.prev_mah,
		di->bat_cap.prev_percent,
		di->bat_cap.prev_level,
		di->vbat,
		di->inst_curr,
		di->avg_curr,
		di->accu_charge,
		di->flags.charging,
		di->charge_state,
		di->discharge_state,
		di->high_curr_mode,
		di->recovery_needed);
#else /* HTC_KER_START ken, porting form FIT#U */
	BATT_LOG("V=%d Ii=%d Ia=%d AccuC=%d P=%d Cen=%d "
		"Cs=%d DCs=%d HI=%d RN=%d C=%d/%d/%d/%d/%d/%d",
		di->vbat,
		di->inst_curr,
		di->avg_curr,
		di->accu_charge,
		di->bat_cap.level,
		di->flags.charging,
		di->charge_state,
		di->discharge_state,
		di->high_curr_mode,
		di->recovery_needed,
		di->bat_cap.max_mah_design,
		di->bat_cap.mah,
		di->bat_cap.permille,
		di->bat_cap.prev_mah,
		di->bat_cap.prev_percent,
		di->bat_cap.prev_level);
#endif /* HTC_KER_END ken, porting form FIT#U */
}

/**
 * ab8500_fg_periodic_work() - Run the FG state machine periodically
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for periodic work
 */
static void ab8500_fg_periodic_work(struct work_struct *work)
{
	struct ab8500_fg *di = container_of(work, struct ab8500_fg,
		fg_periodic_work.work);

	int ret;

	if (di->init_capacity) {
		/* HTC_KER_START, ken battery algorithm */
		if (fg_init) {
			fg_init = false;
			queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 1000); // todo: adjust the time to get bTemp when run ab8500_fg_calc_cap_discharge_voltage()
			return;
		}

		/* HTC_KER_START, ken, prediction mode */
		if (predict_flag == 0 || predict_flag == 1) { // get the charging status
			queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 1000);
			return;
		}
		/* HTC_KER_END */

		/* HTC_KER_END */
		/* Get an initial capacity calculation */
		ab8500_fg_calc_cap_discharge_voltage(di, true);
		ab8500_fg_check_capacity_limits(di, true);
		vcbi_init_done = true; /* HTC_KER_ADD, ken, prediction mode */

		/* HTC_KER_START, ken battery algorithm */
		/* re-set low bat */
		if (di->vbat > LOW_BAT_TH1)
			di->low_bat_hold = LOW_BAT_TH1;
		else if (di->vbat > LOW_BAT_TH2)
			di->low_bat_hold = LOW_BAT_TH2;
		else // if (di->vbat > LOW_BAT_TH3)
			di->low_bat_hold = LOW_BAT_TH3;

		/* Low Battery Voltage */
		ret = abx500_set_register_interruptible(di->dev,
			AB8500_SYS_CTRL2_BLOCK,
			AB8500_LOW_BAT_REG,
			ab8500_volt_to_regval(
				di->low_bat_hold) << 1 |
			LOW_BAT_ENABLE);
		if (ret) {
			BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
			/* goto out; */
		}
		/* HTC_KER_END */
		di->init_capacity = false;

		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
	} else if (di->flags.user_cap) {
		if (check_sysfs_capacity(di)) {
			ab8500_fg_check_capacity_limits(di, true);
			if (di->flags.charging)
				ab8500_fg_charge_state_to(di,
					AB8500_FG_CHARGE_INIT);
			else
				ab8500_fg_discharge_state_to(di,
					AB8500_FG_DISCHARGE_READOUT_INIT);
		}
		di->flags.user_cap = false;
		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
	} else
		ab8500_fg_algorithm(di);

}

/**
 * ab8500_fg_check_hw_failure_work() - Check OVV_BAT condition
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for checking the OVV_BAT condition
 */
static void ab8500_fg_check_hw_failure_work(struct work_struct *work)
{
	int ret;
	u8 reg_value;

	struct ab8500_fg *di = container_of(work, struct ab8500_fg,
		fg_check_hw_failure_work.work);

	/*
	 * If we have had a battery over-voltage situation,
	 * check ovv-bit to see if it should be reset.
	 */
	ret = abx500_get_register_interruptible(di->dev,
		AB8500_CHARGER, AB8500_CH_STAT_REG,
		&reg_value);
	if (ret < 0) {
		BATT_ERR("fg_check_hw_failure_work, read failed");
		return;
	}
	if ((reg_value & BATT_OVV) == BATT_OVV) {
		if (!di->flags.bat_ovv) {
			pr_debug(DRIVER_ZONE "Battery OVV\n");
			di->flags.bat_ovv = true;
			power_supply_changed(&di->fg_psy);
		}
		/* Not yet recovered from ovv, reschedule this test */
		queue_delayed_work(di->fg_wq, &di->fg_check_hw_failure_work,
			HZ);
		} else {
			pr_debug(DRIVER_ZONE "Battery recovered from OVV\n");
			di->flags.bat_ovv = false;
			power_supply_changed(&di->fg_psy);
	}
}

/**
 * ab8500_fg_low_bat_work() - Check LOW_BAT condition
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for checking the LOW_BAT condition
 */
static void ab8500_fg_low_bat_work(struct work_struct *work)
{
	int vbat;

	struct ab8500_fg *di = container_of(work, struct ab8500_fg,
		fg_low_bat_work.work);

	BATT_LOG("low bat=%dmV", di->low_bat_hold);


#if 0
	vbat = ab8500_fg_bat_voltage(di);
printk("[BATT][ADC][VOLT] 3.di->vbat = %d mV\n", di->vbat);

	/* Check if LOW_BAT still fulfilled */
	if (vbat < di->bat->fg_params->lowbat_threshold) {
		/* Is it time to shut down? */
		if (di->low_bat_cnt < 1) {
			di->flags.low_bat = true;
			pr_warn(DRIVER_ZONE "Shut down pending..., V=%d\n", vbat);
		} else {
			/*
			* Else we need to re-schedule this check to be able to detect
			* if the voltage increases again during charging or
			* due to decreasing load.
			*/
			di->low_bat_cnt--;
			pr_warn(DRIVER_ZONE "Battery voltage still LOW\n");
			queue_delayed_work(di->fg_wq, &di->fg_low_bat_work,
				round_jiffies(LOW_BAT_CHECK_INTERVAL));
		}
	} else {
		di->flags.low_bat_delay = false;
		di->low_bat_cnt = 10;
		pr_warn(DRIVER_ZONE "Battery voltage OK again, V=%d\n", vbat);
	}

	/* This is needed to dispatch LOW_BAT */
	ab8500_fg_check_capacity_limits(di, false);
#else /* HTC_KER_START, ken battery algorithm */

	/* get voltage */
	ab8500_fg_load_comp_volt_to_capacity(di);

	if (di->vbat < di->low_bat_hold) {
		bool reset_low_bat_hold = false;

		/* Is it time to shut down? */
		if (di->low_bat_cnt < 1) {
			if (di->low_bat_hold == LOW_BAT_TH1) {
				di->low_bat_hold = LOW_BAT_TH2;
				di->low_bat_event = FG_LOW_EVT_3400;
				reset_low_bat_hold = true;
			} else if (di->low_bat_hold == LOW_BAT_TH2) {
				di->low_bat_hold = di->bat->fg_params->lowbat_threshold;
				di->low_bat_event = FG_LOW_EVT_3150;
				reset_low_bat_hold = true;
			} else if (di->low_bat_hold == di->bat->fg_params->lowbat_threshold) {
				/* FIXME */
				di->low_bat_event = FG_LOW_EVT_2910;
				di->flags.low_bat = true;
				pr_warn(DRIVER_ZONE "Shut down pending..., V=%d\n", di->vbat);

				if (di->flags.charging)
					kernel_restart("oem-89");
				else
					kernel_power_off();
			}

			/* ken_alg: re-set low bat */
			if (reset_low_bat_hold) {
				int ret; 
			
				/* Low Battery Voltage */
				ret = abx500_set_register_interruptible(di->dev,
					AB8500_SYS_CTRL2_BLOCK,
					AB8500_LOW_BAT_REG,
					ab8500_volt_to_regval(
						di->low_bat_hold) << 1 |
					LOW_BAT_ENABLE);
				if (ret) {
					BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
					/* goto out; */
				}
				di->flags.low_bat_delay = false;
				di->low_bat_cnt = 3;
				BATT_LOG("set low bat=%dmV", di->low_bat_hold);

				ab8500_fg_check_capacity_limits(di, true);
			}

		} else {
			/*
			* Else we need to re-schedule this check to be able to detect
			* if the voltage increases again during charging or
			* due to decreasing load.
			*/
			di->low_bat_cnt--;
			BATT_LOG("Battery voltage still LOW than %dmV, cnt=%d", di->low_bat_hold, di->low_bat_cnt);
			queue_delayed_work(di->fg_wq, &di->fg_low_bat_work,
				round_jiffies(1 * HZ));
		}
	} else {
		di->flags.low_bat_delay = false;
		di->low_bat_cnt = 3;
		pr_warn(DRIVER_ZONE "Battery voltage OK again, V=%d\n", di->vbat);
	}
#endif /* HTC_KER_END */
}

/**
 * ab8500_fg_battok_calc - calculate the bit pattern corresponding
 * to the target voltage.
 * @di:       pointer to the ab8500_fg structure
 * @target    target voltage
 *
 * Returns bit pattern closest to the target voltage
 * valid return values are 0-14. (0-BATT_OK_MAX_NR_INCREMENTS)
 */

static int ab8500_fg_battok_calc(struct ab8500_fg *di, int target)
{
	if (target > BATT_OK_MIN +
		(BATT_OK_INCREMENT * BATT_OK_MAX_NR_INCREMENTS))
		return BATT_OK_MAX_NR_INCREMENTS;
	if (target < BATT_OK_MIN)
		return 0;
	return (target - BATT_OK_MIN) / BATT_OK_INCREMENT;
}

/**
 * ab8500_fg_battok_init_hw_register - init battok levels
 * @di:       pointer to the ab8500_fg structure
 *
 */

static int ab8500_fg_battok_init_hw_register(struct ab8500_fg *di)
{
	int selected;
	int sel0;
	int sel1;
	int cbp_sel0;
	int cbp_sel1;
	int ret;
	int new_val;

	sel0 = di->bat->fg_params->battok_falling_th_sel0;
	sel1 = di->bat->fg_params->battok_raising_th_sel1;

	cbp_sel0 = ab8500_fg_battok_calc(di, sel0);
	cbp_sel1 = ab8500_fg_battok_calc(di, sel1);

	selected = BATT_OK_MIN + cbp_sel0 * BATT_OK_INCREMENT;

	if (selected != sel0)
		pr_warn(DRIVER_ZONE "Invalid voltage step:%d, using %d %d\n",
			sel0, selected, cbp_sel0);

	selected = BATT_OK_MIN + cbp_sel1 * BATT_OK_INCREMENT;

	if (selected != sel1)
		pr_warn(DRIVER_ZONE "Invalid voltage step:%d, using %d %d\n",
			sel1, selected, cbp_sel1);

	new_val = cbp_sel0 | (cbp_sel1 << 4);

	BATT_LOG("using: %x %d %d\n", new_val, cbp_sel0, cbp_sel1);
	ret = abx500_set_register_interruptible(di->dev, AB8500_SYS_CTRL2_BLOCK,
		AB8500_BATT_OK_REG, new_val);
	return ret;
}

/**
 * ab8500_fg_instant_work() - Run the FG state machine instantly
 * @work:	pointer to the work_struct structure
 *
 * Work queue function for instant work
 */
static void ab8500_fg_instant_work(struct work_struct *work)
{
	struct ab8500_fg *di = container_of(work, struct ab8500_fg, fg_work);

	ab8500_fg_algorithm(di);
}

/**
 * ab8500_fg_cc_data_end_handler() - isr to get battery avg current.
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */
static irqreturn_t ab8500_fg_cc_data_end_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	if (di->test.enable)
		complete(&di->test.cceoc_complete);
	else {
		if (!di->nbr_cceoc_irq_cnt) {
			di->nbr_cceoc_irq_cnt++;
			complete(&di->ab8500_fg_started);
		} else {
			di->nbr_cceoc_irq_cnt = 0;
			complete(&di->ab8500_fg_complete);
		}
	}
	return IRQ_HANDLED;
}

/**
 * ab8500_fg_cc_convend_handler() - isr to get battery avg current.
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */
static irqreturn_t ab8500_fg_cc_int_calib_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	if (di->test.enable) {
		complete(&di->test.cc_int_calib_complete);
	} else {
		di->calib_state = AB8500_FG_CALIB_END;
		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
	}
	return IRQ_HANDLED;
}

/**
 * ab8500_fg_cceoc_handler() - end of conversion isr.
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */

static irqreturn_t ab8500_fg_cceoc_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	if (di->test.enable)
		complete(&di->test.cceoc_complete);

	return IRQ_HANDLED;
}

/**
 * ab8500_fg_cc_convend_handler() - isr to get battery avg current.
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */
static irqreturn_t ab8500_fg_cc_convend_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	if (di->test.enable)
		complete(&di->test.nconv_accu_complete);
	else
		queue_work(di->fg_wq, &di->fg_acc_cur_work);

	return IRQ_HANDLED;
}

/**
 * ab8500_fg_batt_ovv_handler() - Battery OVV occured
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */
static irqreturn_t ab8500_fg_batt_ovv_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	BATT_LOG("Battery OVV");

	/* Schedule a new HW failure check */
	queue_delayed_work(di->fg_wq, &di->fg_check_hw_failure_work, 0);

	return IRQ_HANDLED;
}

/**
 * ab8500_fg_lowbatf_handler() - Battery voltage is below LOW threshold
 * @irq:       interrupt number
 * @_di:       pointer to the ab8500_fg structure
 *
 * Returns IRQ status(IRQ_HANDLED)
 */
static irqreturn_t ab8500_fg_lowbatf_handler(int irq, void *_di)
{
	struct ab8500_fg *di = _di;

	/* Initiate handling in ab8500_fg_low_bat_work() if not already initiated. */
	if (!di->flags.low_bat_delay) {
		pr_warn(DRIVER_ZONE "Battery voltage is below LOW threshold\n");
		di->flags.low_bat_delay = true;
		/*
		 * Start a timer to check LOW_BAT again after some time
		 * This is done to avoid shutdown on single voltage dips
		 */
		queue_delayed_work(di->fg_wq, &di->fg_low_bat_work,
			round_jiffies(LOW_BAT_CHECK_INTERVAL));
	}
	return IRQ_HANDLED;
}

/**
 * ab8500_fg_get_property() - get the fg properties
 * @psy:	pointer to the power_supply structure
 * @psp:	pointer to the power_supply_property structure
 * @val:	pointer to the power_supply_propval union
 *
 * This function gets called when an application tries to get the
 * fg properties by reading the sysfs files.
 * voltage_now:		battery voltage
 * current_now:		battery instant current
 * current_avg:		battery average current
 * charge_full_design:	capacity where battery is considered full
 * charge_now:		battery capacity in nAh
 * capacity:		capacity in percent
 * capacity_level:	capacity level
 *
 * Returns error code in case of failure else 0 on success
 */
static int ab8500_fg_get_property(struct power_supply *psy,
	enum power_supply_property psp,
	union power_supply_propval *val)
{
	struct ab8500_fg *di;

	di = to_ab8500_fg_device_info(psy);

	/*
	 * If battery is identified as unknown and charging of unknown
	 * batteries is disabled, we always report 100% capacity and
	 * capacity level UNKNOWN, since we can't calculate
	 * remaining capacity
	 */

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (di->flags.bat_ovv)
			val->intval = BATT_OVV_VALUE * 1000;
		else
			val->intval = di->vbat * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = di->inst_curr * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = di->avg_curr * 1000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		val->intval = ab8500_fg_convert_mah_to_uwh(di,
				di->bat_cap.max_mah_design);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		val->intval = ab8500_fg_convert_mah_to_uwh(di,
				di->bat_cap.max_mah);
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		if (di->flags.batt_unknown && !di->bat->chg_unknown_bat &&
				di->flags.batt_id_received)
			val->intval = ab8500_fg_convert_mah_to_uwh(di,
					di->bat_cap.max_mah);
		else
			val->intval = ab8500_fg_convert_mah_to_uwh(di,
					di->bat_cap.prev_mah);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = di->bat_cap.max_mah_design;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = di->bat_cap.max_mah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (di->flags.batt_unknown && !di->bat->chg_unknown_bat &&
				di->flags.batt_id_received)
			val->intval = di->bat_cap.max_mah;
		else
			val->intval = di->bat_cap.prev_mah;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (di->bat->capacity_scaling)
			val->intval = di->bat_cap.cap_scale.scaled_cap;
		else if (di->flags.batt_unknown && !di->bat->chg_unknown_bat &&
				di->flags.batt_id_received)
			val->intval = 100;
		else
			val->intval = di->bat_cap.prev_percent;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (di->flags.batt_unknown && !di->bat->chg_unknown_bat &&
				di->flags.batt_id_received)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;
		else
			val->intval = di->bat_cap.prev_level;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int ab8500_fg_get_ext_psy_data(struct device *dev, void *data)
{
	struct power_supply *psy;
	struct power_supply *ext;
	struct ab8500_fg *di;
	union power_supply_propval ret;
	int i, j;
	bool psy_found = false;

	psy = (struct power_supply *)data;
	ext = dev_get_drvdata(dev);
	di = to_ab8500_fg_device_info(psy);

	/*
	 * For all psy where the name of your driver
	 * appears in any supplied_to
	 */
	for (i = 0; i < ext->num_supplicants; i++) {
		if (!strcmp(ext->supplied_to[i], psy->name))
			psy_found = true;
	}

	if (!psy_found)
		return 0;

	/* Go through all properties for the psy */
	for (j = 0; j < ext->num_properties; j++) {
		enum power_supply_property prop;
		prop = ext->properties[j];

		if (ext->get_property(ext, prop, &ret))
			continue;

		switch (prop) {
		case POWER_SUPPLY_PROP_STATUS:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				switch (ret.intval) {
				case POWER_SUPPLY_STATUS_UNKNOWN:
				case POWER_SUPPLY_STATUS_DISCHARGING:
				case POWER_SUPPLY_STATUS_NOT_CHARGING:
					if (!di->flags.charging)
						break;
					if (di->flags.charging && di->flags.fully_charged) {
						/* reset when remove charger and charging full */
						mutex_lock(&g_vcbi_lock);
						VCBI = 1000; /* reset_VCBI_100p */
						ACR = 0; /* reset_VCBI_100p */
						mutex_unlock(&g_vcbi_lock);
						RARC = 1000;
						RP = 1000;
						di->bat_cap.prev_percent = 100;
						di->bat_cap.permille = 1000;
						di->bat_cap.prev_mah = ab8500_fg_convert_permille_to_mah(di, di->bat_cap.permille);;
						di->bat_cap.mah = di->bat_cap.prev_mah;
					}
					di->flags.charging = false;
					di->flags.fully_charged = false;
					if (di->bat->capacity_scaling)
						ab8500_fg_update_cap_scalers(di);
					queue_work(di->fg_wq, &di->fg_work);
					break;
				case POWER_SUPPLY_STATUS_FULL:
					if (di->flags.fully_charged)
						break;
					di->flags.charging = (htc_charger_is_usb_online() || htc_charger_is_ac_online()); /* HTC_KER_ADD, ken, full condition */
					di->flags.fully_charged = true;
					di->flags.force_full = true;
					/* Save current capacity as maximum */
					di->bat_cap.max_mah = di->bat_cap.mah;
					mutex_lock(&g_vcbi_lock);
					VCBI = 1000; /* reset_VCBI_100p */
					ACR = 0; /* reset_VCBI_100p */
					mutex_unlock(&g_vcbi_lock);
					RARC = 1000;
					RP = 1000;
					di->bat_cap.prev_percent = 100;
					di->bat_cap.permille = 1000;
					di->bat_cap.prev_mah = ab8500_fg_convert_permille_to_mah(di, di->bat_cap.permille);;
					di->bat_cap.mah = di->bat_cap.prev_mah;
					queue_work(di->fg_wq, &di->fg_work);
					break;
				case POWER_SUPPLY_STATUS_CHARGING:
					if (di->flags.charging &&
						!di->flags.fully_charged)
						break;
					di->flags.charging = true;
					di->flags.fully_charged = false;
					if (di->bat->capacity_scaling)
						ab8500_fg_update_cap_scalers(di);
					queue_work(di->fg_wq, &di->fg_work);
					break;
				};
			default:
				break;
			};
			break;
		case POWER_SUPPLY_PROP_TECHNOLOGY:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				if (!di->flags.batt_id_received) {
					const struct battery_type *b;
					b = &(di->bat->bat_type[di->bat->batt_id]);

					di->flags.batt_id_received = true;

					di->bat_cap.max_mah_design =
						MILLI_TO_MICRO *
						b->charge_full_design;

					di->bat_cap.max_mah =
						di->bat_cap.max_mah_design;

					di->vbat_nom = b->nominal_voltage;
				}

				if (ret.intval)
					di->flags.batt_unknown = false;
				else
					di->flags.batt_unknown = true;
				break;
			default:
				break;
			}
			break;
		case POWER_SUPPLY_PROP_TEMP:
			switch (ext->type) {
			case POWER_SUPPLY_TYPE_BATTERY:
				if (di->flags.batt_id_received)
					di->bat_temp = ret.intval;
				break;
			default:
				break;
			}
			break;
		default:
			break;
		}
	}
	return 0;
}

/**
 * ab8500_fg_init_hw_registers() - Set up FG related registers
 * @di:		pointer to the ab8500_fg structure
 *
 * Set up battery OVV, low battery voltage registers
 */
static int ab8500_fg_init_hw_registers(struct ab8500_fg *di)
{
	int ret;

	/* Set VBAT OVV threshold */
	ret = abx500_mask_and_set_register_interruptible(di->dev,
		AB8500_CHARGER,
		AB8500_BATT_OVV,
		BATT_OVV_TH_4P75,
		BATT_OVV_TH_4P75);
	if (ret) {
		BATT_ERR("failed to set BATT_OVV");
		goto out;
	}

	/* Enable VBAT OVV detection */
	ret = abx500_mask_and_set_register_interruptible(di->dev,
		AB8500_CHARGER,
		AB8500_BATT_OVV,
		BATT_OVV_ENA,
		BATT_OVV_ENA);
	if (ret) {
		BATT_ERR("failed to enable BATT_OVV");
		goto out;
	}

	/* Low Battery Voltage */
	ret = abx500_set_register_interruptible(di->dev,
		AB8500_SYS_CTRL2_BLOCK,
		AB8500_LOW_BAT_REG,
		ab8500_volt_to_regval(
			di->bat->fg_params->lowbat_threshold) << 1 |
		LOW_BAT_ENABLE);
	if (ret) {
		BATT_ERR("low batt volt %dmV write failed", di->low_bat_hold);
		goto out;
	}
	di->low_bat_hold = di->bat->fg_params->lowbat_threshold; /* HTC_KER_ADD, ken battery algorithm */
	di->low_bat_event = FG_LOW_EVT_NONE; /* HTC_KER_ADD, ken battery algorithm */

	/* Battery OK threshold */
	ret = ab8500_fg_battok_init_hw_register(di);
	if (ret) {
		BATT_ERR("BattOk init write failed.");
		goto out;
	}
out:
	return ret;
}

/**
 * ab8500_fg_external_power_changed() - callback for power supply changes
 * @psy:       pointer to the structure power_supply
 *
 * This function is the entry point of the pointer external_power_changed
 * of the structure power_supply.
 * This function gets executed when there is a change in any external power
 * supply that this driver needs to be notified of.
 */
static void ab8500_fg_external_power_changed(struct power_supply *psy)
{
	struct ab8500_fg *di = to_ab8500_fg_device_info(psy);

	class_for_each_device(power_supply_class, NULL,
		&di->fg_psy, ab8500_fg_get_ext_psy_data);
}

/**
 * abab8500_fg_reinit_work() - work to reset the FG algorithm
 * @work:	pointer to the work_struct structure
 *
 * Used to reset the current battery capacity to be able to
 * retrigger a new voltage base capacity calculation. For
 * test and verification purpose.
 */
static void ab8500_fg_reinit_work(struct work_struct *work)
{
	struct ab8500_fg *di = container_of(work, struct ab8500_fg,
		fg_reinit_work.work);

	if (di->flags.calibrate == false) {
		pr_debug(DRIVER_ZONE "Resetting FG state machine to init.\n");
		ab8500_fg_clear_cap_samples(di);
		ab8500_fg_calc_cap_discharge_voltage(di, true);
		ab8500_fg_charge_state_to(di, AB8500_FG_CHARGE_INIT);
		ab8500_fg_discharge_state_to(di, AB8500_FG_DISCHARGE_INIT);
		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);

	} else {
		BATT_ERR("Residual offset calibration ongoing "
			"retrying..");
		/* Wait one second until next try*/
		queue_delayed_work(di->fg_wq, &di->fg_reinit_work,
			round_jiffies(1));
	}
}

/**
 * ab8500_fg_reinit() - forces FG algorithm to reinitialize with current values
 *
 * This function can be used to force the FG algorithm to recalculate a new
 * voltage based battery capacity.
 */
void ab8500_fg_reinit(void)
{
	struct ab8500_fg *di = ab8500_fg_get();
	/* User won't be notified if a null pointer returned. */
	if (di != NULL)
		queue_delayed_work(di->fg_wq, &di->fg_reinit_work, 0);
}

/* Exposure to the sysfs interface */

struct ab8500_fg_sysfs_entry {
	struct attribute attr;
	ssize_t (*show)(struct ab8500_fg *, char *);
	ssize_t (*store)(struct ab8500_fg *, const char *, size_t);
};

static ssize_t charge_full_show(struct ab8500_fg *di, char *buf)
{
	return sprintf(buf, "%d\n", di->bat_cap.max_mah);
}

static ssize_t charge_full_store(struct ab8500_fg *di, const char *buf,
				 size_t count)
{
	unsigned long charge_full;
	ssize_t ret = -EINVAL;

	ret = strict_strtoul(buf, 10, &charge_full);

	pr_debug(DRIVER_ZONE "Ret %d charge_full %lu", ret, charge_full);

	if (!ret) {
		di->bat_cap.max_mah = (int) charge_full;
		ret = count;
	}
	return ret;
}

static ssize_t charge_now_show(struct ab8500_fg *di, char *buf)
{
	return sprintf(buf, "%d\n", di->bat_cap.prev_mah);
}

static ssize_t charge_now_store(struct ab8500_fg *di, const char *buf,
				 size_t count)
{
	unsigned long charge_now;
	ssize_t ret;

	ret = strict_strtoul(buf, 10, &charge_now);

	pr_debug(DRIVER_ZONE "Ret %d charge_now %lu was %d",
		ret, charge_now, di->bat_cap.prev_mah);

	if (!ret) {
		di->bat_cap.user_mah = (int) charge_now;
		di->flags.user_cap = true;
		ret = count;
		queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);
	}
	return ret;
}

static struct ab8500_fg_sysfs_entry charge_full_attr =
	__ATTR(charge_full, 0644, charge_full_show, charge_full_store);

static struct ab8500_fg_sysfs_entry charge_now_attr =
	__ATTR(charge_now, 0644, charge_now_show, charge_now_store);

static ssize_t
ab8500_fg_show(struct kobject *kobj, struct attribute *attr, char *buf)
{
	struct ab8500_fg_sysfs_entry *entry;
	struct ab8500_fg *di;

	entry = container_of(attr, struct ab8500_fg_sysfs_entry, attr);
	di = container_of(kobj, struct ab8500_fg, fg_kobject);

	if (!entry->show)
		return -EIO;

	return entry->show(di, buf);
}
static ssize_t
ab8500_fg_store(struct kobject *kobj, struct attribute *attr, const char *buf,
		size_t count)
{
	struct ab8500_fg_sysfs_entry *entry;
	struct ab8500_fg *di;

	entry = container_of(attr, struct ab8500_fg_sysfs_entry, attr);
	di = container_of(kobj, struct ab8500_fg, fg_kobject);

	if (!entry->store)
		return -EIO;

	return entry->store(di, buf, count);
}

const struct sysfs_ops ab8500_fg_sysfs_ops = {
	.show = ab8500_fg_show,
	.store = ab8500_fg_store,
};

static struct attribute *ab8500_fg_attrs[] = {
	&charge_full_attr.attr,
	&charge_now_attr.attr,
	NULL,
};

static struct kobj_type ab8500_fg_ktype = {
	.sysfs_ops = &ab8500_fg_sysfs_ops,
	.default_attrs = ab8500_fg_attrs,
};

/**
 * ab8500_chargalg_sysfs_exit() - de-init of sysfs entry
 * @di:                pointer to the struct ab8500_chargalg
 *
 * This function removes the entry in sysfs.
 */
static void ab8500_fg_sysfs_exit(struct ab8500_fg *di)
{
	kobject_del(&di->fg_kobject);
}

/**
 * ab8500_chargalg_sysfs_init() - init of sysfs entry
 * @di:                pointer to the struct ab8500_chargalg
 *
 * This function adds an entry in sysfs.
 * Returns error code in case of failure else 0(on success)
 */
static int ab8500_fg_sysfs_init(struct ab8500_fg *di)
{
	int ret = 0;

	ret = kobject_init_and_add(&di->fg_kobject,
		&ab8500_fg_ktype,
		NULL, "battery");
	if (ret < 0)
		BATT_ERR("failed to create sysfs entry");

	return ret;
}

static ssize_t ab8500_show_capacity(struct device *dev,
			     struct device_attribute *attr,
			     char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct ab8500_fg *di;
	int capacity;

	di = to_ab8500_fg_device_info(psy);

	if (di->bat->capacity_scaling)
		capacity = di->bat_cap.cap_scale.scaled_cap;
	else
		capacity = DIV_ROUND_CLOSEST(di->bat_cap.permille, 10);

	/* HTC_KER_ADD, ken, full condition */
	if (di->flags.charging && !di->flags.fully_charged && capacity == 100)
		capacity = 99;
	if (di->flags.fully_charged && capacity != 100)
		capacity = 100;
	/* HTC_KER_END */

	return scnprintf(buf, PAGE_SIZE, "%d\n", capacity);
}

static struct device_attribute ab8500_fg_sysfs_psy_attrs[] = {
	__ATTR(capacity, S_IRUGO, ab8500_show_capacity, NULL),
};

static int ab8500_fg_sysfs_psy_create_attrs(struct device *dev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ab8500_fg_sysfs_psy_attrs); i++)
		if (device_create_file(dev, &ab8500_fg_sysfs_psy_attrs[i]))
			goto sysfs_psy_create_attrs_failed;

	return 0;

sysfs_psy_create_attrs_failed:
	BATT_ERR("Failed creating sysfs psy attrs.");
	while (i--)
		device_remove_file(dev, &ab8500_fg_sysfs_psy_attrs[i]);

	return -EIO;
}

static void ab8500_fg_sysfs_psy_remove_attrs(struct device *dev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ab8500_fg_sysfs_psy_attrs); i++)
		(void)device_remove_file(dev, &ab8500_fg_sysfs_psy_attrs[i]);
}
/* Exposure to the sysfs interface <<END>> */

#if defined(CONFIG_PM)
static int ab8500_fg_resume(struct platform_device *pdev)
{
	struct ab8500_fg *di = platform_get_drvdata(pdev);
	u64 period = 0; /* HTC_KER_ADD, ken, timer handler */
	unsigned long long time = 0; // must init as 0
	unsigned long nanosec_rem;
	

	/* HTC_KER_START, ken, timer handler */
	VCBI_resume = true;
	printk("[BATT] update KADC due to resume\n");
	/* HTC_KER_END */

	/*
	 * Change state if we're not charging. If we're charging we will wake
	 * up on the FG IRQ
	 */
	if (!di->flags.charging) {
		ab8500_fg_discharge_state_to(di, AB8500_FG_DISCHARGE_WAKEUP);
		queue_work(di->fg_wq, &di->fg_work);
	}
	time = cpu_clock(smp_processor_id());
	nanosec_rem = do_div(time, 1000000000);

	di->sleep_time = (unsigned long)time - di->suspend_time;
	printk("[BATT] resume_t=%4lu\n", (unsigned long)time);

	return 0;
}

static int ab8500_fg_suspend(struct platform_device *pdev,
	pm_message_t state)
{
	struct ab8500_fg *di = platform_get_drvdata(pdev);
	struct sysinfo s;
	unsigned long long time = 0; // must init as 0
	unsigned long nanosec_rem;

	time = cpu_clock(smp_processor_id());
	nanosec_rem = do_div(time, 1000000000);
	di->suspend_time = (unsigned long)time;
	printk("[BATT] suspend_t=%4lu\n", di->suspend_time);

	flush_delayed_work_sync(&di->fg_periodic_work);

	/*
	 * If the FG is enabled we will disable it before going to suspend
	 * only if we're not charging
	 */
	if (di->flags.fg_enabled && !di->flags.charging)
		ab8500_fg_coulomb_counter(di, false);

	return 0;
}
#else
#define ab8500_fg_suspend      NULL
#define ab8500_fg_resume       NULL
#endif

static int __devexit ab8500_fg_remove(struct platform_device *pdev)
{
	int ret = 0;
	struct ab8500_fg *di = platform_get_drvdata(pdev);

	list_del(&di->node);

	/* Disable coulomb counter */
	ret = ab8500_fg_coulomb_counter(di, false);
	if (ret)
		BATT_ERR("failed to disable coulomb counter");

	destroy_workqueue(di->fg_wq);
	ab8500_fg_sysfs_exit(di);

	flush_scheduled_work();
	ab8500_fg_sysfs_psy_remove_attrs(di->fg_psy.dev);
	power_supply_unregister(&di->fg_psy);
	platform_set_drvdata(pdev, NULL);
	kfree(di);
	return ret;
}

/* ab8500 fg driver interrupts and their respective isr */
static struct ab8500_fg_interrupts ab8500_fg_irq[] = {
	{"NCONV_ACCU", ab8500_fg_cc_convend_handler},
	{"BATT_OVV", ab8500_fg_batt_ovv_handler},
	{"LOW_BAT_F", ab8500_fg_lowbatf_handler},
	{"CC_INT_CALIB", ab8500_fg_cc_int_calib_handler},
	{"CCEOC", ab8500_fg_cc_data_end_handler},
	{"CCEOC", ab8500_fg_cceoc_handler},
};

static int __devinit ab8500_fg_probe(struct platform_device *pdev)
{
	int i, irq;
	struct ab8500_platform_data *plat;
	int ret = 0;

	struct ab8500_fg *di =
		kzalloc(sizeof(struct ab8500_fg), GFP_KERNEL);
	if (!di)
		return -ENOMEM;

	BATT_LOG("fg_probe");

	/* HTC_KER_START, ken */
	if (!g_di)	g_di = di;
	/* HTC_KER_END */

	memset(&fg_batt_data, 0, sizeof(fg_batt_data)); /* HTC_KER_ADD, ken, show in Battery View & Log */

	mutex_init(&di->cc_lock);
	mutex_init(&g_vcbi_lock); /* HTC_KER_ADD, ken, fix the issue that the RARC does not reach 99% */

	/* get parent data */
	di->dev = &pdev->dev;
	di->parent = dev_get_drvdata(pdev->dev.parent);
	di->gpadc = ab8500_gpadc_get();

	plat = dev_get_platdata(di->parent->dev);

	/* get fg specific platform data */
	if (!plat->fg) {
		BATT_ERR("no fg platform data supplied");
		ret = -EINVAL;
		goto free_device_info;
	}
	di->pdata = plat->fg;

	/* get battery specific platform data */
	if (!plat->battery) {
		BATT_ERR("no battery platform data supplied");
		ret = -EINVAL;
		goto free_device_info;
	}
	di->bat = plat->battery;

	di->fg_psy.name = "ab8500_fg";
	di->fg_psy.type = POWER_SUPPLY_TYPE_BATTERY;
	di->fg_psy.properties = ab8500_fg_props;
	di->fg_psy.num_properties = ARRAY_SIZE(ab8500_fg_props);
	di->fg_psy.get_property = ab8500_fg_get_property;
	di->fg_psy.supplied_to = di->pdata->supplied_to;
	di->fg_psy.num_supplicants = di->pdata->num_supplicants;
	di->fg_psy.external_power_changed = ab8500_fg_external_power_changed;

	di->bat->batt_id = g_batt_id; /* HTC_KER_ADD, ken, add batt_id value in cmdline to pass to kernel */

	di->bat_cap.max_mah_design = MILLI_TO_MICRO *
		di->bat->bat_type[di->bat->batt_id].charge_full_design;

	di->bat_cap.max_mah = di->bat_cap.max_mah_design;

	di->vbat_nom = di->bat->bat_type[di->bat->batt_id].nominal_voltage;

	di->init_capacity = true;

	di->suspend_time = 0; /* HTC_KER_ADD, ken init */
	di->sleep_time = 0; /* HTC_KER_ADD, ken init */

	ab8500_fg_charge_state_to(di, AB8500_FG_CHARGE_INIT);
	ab8500_fg_discharge_state_to(di, AB8500_FG_DISCHARGE_INIT);

	ab8500_fg_test_init(di);

	/* Create a work queue for running the FG algorithm */
	di->fg_wq = create_singlethread_workqueue("ab8500_fg_wq");
	if (di->fg_wq == NULL) {
		BATT_ERR("failed to create work queue");
		goto free_device_info;
	}

	/* Init work for running the fg algorithm instantly */
	INIT_WORK(&di->fg_work, ab8500_fg_instant_work);

	/* Init work for getting the battery accumulated current */
	INIT_WORK(&di->fg_acc_cur_work, ab8500_fg_acc_cur_work);

	/* Init work for reinitialising the fg algorithm */
	INIT_DELAYED_WORK_DEFERRABLE(&di->fg_reinit_work,
		ab8500_fg_reinit_work);

	/* Work delayed Queue to run the state machine */
	INIT_DELAYED_WORK_DEFERRABLE(&di->fg_periodic_work,
		ab8500_fg_periodic_work);

	/* Work to check low battery condition */
	INIT_DELAYED_WORK_DEFERRABLE(&di->fg_low_bat_work,
		ab8500_fg_low_bat_work);

	/* Init work for HW failure check */
	INIT_DELAYED_WORK_DEFERRABLE(&di->fg_check_hw_failure_work,
		ab8500_fg_check_hw_failure_work);

	/* Reset battery low voltage flag */
	di->flags.low_bat = false;

	/* Initialize low battery counter */
#if 0
	di->low_bat_cnt = 10;
#else /* HTC_KER_ADD, ken battery algorithm */
	di->low_bat_cnt = 3;
#endif

	/* Initialize OVV, and other registers */
	ret = ab8500_fg_init_hw_registers(di);
	if (ret) {
		BATT_ERR("failed to initialize registers");
		goto free_inst_curr_wq;
	}

	/* Consider battery unknown until we're informed otherwise */
#if 0
	di->flags.batt_unknown = true;
	di->flags.batt_id_received = false;
#else /* HTC_KER_START, ken, add batt_id value in cmdline to pass to kernel */
	di->flags.batt_unknown = (di->bat->batt_id == 0) ? true : false;
	di->flags.batt_id_received = true;
#endif /* HTC_KER_END */

	/* Register FG power supply class */
	ret = power_supply_register(di->dev, &di->fg_psy);
	if (ret) {
		BATT_ERR("failed to register FG psy");
		goto free_inst_curr_wq;
	}

	di->fg_samples = SEC_TO_SAMPLE(di->bat->fg_params->init_timer);
	ab8500_fg_coulomb_counter(di, true);

	/*
	 * Initialize completion used to notify completion and start
	 * of inst current
	 */
	init_completion(&di->ab8500_fg_started);
	init_completion(&di->ab8500_fg_complete);

	/* Register interrupts */
	for (i = 0; i < ARRAY_SIZE(ab8500_fg_irq); i++) {
		irq = platform_get_irq_byname(pdev, ab8500_fg_irq[i].name);
		ret = request_threaded_irq(irq, NULL, ab8500_fg_irq[i].isr,
			IRQF_SHARED | IRQF_NO_SUSPEND,
			ab8500_fg_irq[i].name, di);

		if (ret != 0) {
			BATT_ERR("failed to request %s IRQ %d: %d"
				, ab8500_fg_irq[i].name, irq, ret);
			goto free_irq;
		}
		pr_debug(DRIVER_ZONE "Requested %s IRQ %d: %d\n",
			ab8500_fg_irq[i].name, irq, ret);
	}
	di->irq = platform_get_irq_byname(pdev, "CCEOC");
	disable_irq(di->irq);
	di->nbr_cceoc_irq_cnt = 0;

	platform_set_drvdata(pdev, di);

	ret = ab8500_fg_sysfs_init(di);
	if (ret) {
		BATT_ERR("failed to create sysfs entry");
		goto free_irq;
	}

	ret = ab8500_fg_sysfs_psy_create_attrs(di->fg_psy.dev);
	if (ret) {
		BATT_ERR("failed to create FG psy");
		ab8500_fg_sysfs_exit(di);
		goto free_irq;
	}

	/* Calibrate the fg first time */
	di->flags.calibrate = true;
	di->calib_state = AB8500_FG_CALIB_INIT;

	/* Use room temp as default value until we get an update from driver. */
	di->bat_temp = 210;

	pre_percent_update_ktime = ktime_get_real(); /* init value */

	/* Run the FG algorithm */
	queue_delayed_work(di->fg_wq, &di->fg_periodic_work, 0);

	list_add_tail(&di->node, &ab8500_fg_list);

	fg_init_done = true; /* HTC_KER_ADD, ken, prediction mode */

	return ret;

free_irq:
	power_supply_unregister(&di->fg_psy);

	/* We also have to free all successfully registered irqs */
	for (i = i - 1; i >= 0; i--) {
		irq = platform_get_irq_byname(pdev, ab8500_fg_irq[i].name);
		free_irq(irq, di);
	}
free_inst_curr_wq:
	destroy_workqueue(di->fg_wq);
free_device_info:
	kfree(di);

	return ret;
}

static struct platform_driver ab8500_fg_driver = {
	.probe = ab8500_fg_probe,
	.remove = __devexit_p(ab8500_fg_remove),
	.suspend = ab8500_fg_suspend,
	.resume = ab8500_fg_resume,
	.driver = {
		.name = "ab8500-fg",
		.owner = THIS_MODULE,
	},
};

static int __init ab8500_fg_init(void)
{
	return platform_driver_register(&ab8500_fg_driver);
}

static void __exit ab8500_fg_exit(void)
{
	platform_driver_unregister(&ab8500_fg_driver);
}

subsys_initcall_sync(ab8500_fg_init);
module_exit(ab8500_fg_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Johan Palsson, Karl Komierowski");
MODULE_ALIAS("platform:ab8500-fg");
MODULE_DESCRIPTION("AB8500 Fuel Gauge driver");
