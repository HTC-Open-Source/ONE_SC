/*
 * Copyright (C) STMicroelectronics 2009
 * Copyright (C) ST-Ericsson SA 2010-2011
 *
 * License Terms: GNU General Public License v2
 *
 * Authors: Rickard Andersson <rickard.andersson@stericsson.com>,
 *	    Jonas Aaberg <jonas.aberg@stericsson.com>,
 *          Sundar Iyer for ST-Ericsson.
 */

#include <linux/suspend.h>
#include <linux/mfd/dbx500-prcmu.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/ab8500-debug.h>
#include <linux/regulator/dbx500-prcmu.h>
#include <linux/mfd/dbx500-prcmu.h>
#include <linux/wakelock.h>

#include <plat/gpio-nomadik.h>

#include <mach/context.h>
#include <mach/pm.h>
#include <mach/id.h>
#include <mach/pm-timer.h>

#include "suspend_dbg.h"

#ifdef CONFIG_HTC_PRCMU_STRESS_TEST
#include <mach/pm-timer.h>
#endif

#ifdef CONFIG_HTC_PRCMU_STRESS_TEST
#define RUN_WITH_LOG(func) do {\
	pr_info("%s[%d]:%s ...\n", __func__, __LINE__, #func);\
	func;\
	pr_info("%s[%d]:%s done!\n", __func__, __LINE__, #func);\
} while(0);
#else
#define RUN_WITH_LOG(func) func;
#endif
static void (*pins_suspend_force)(void);
static void (*pins_suspend_force_mux)(void);

static bool suspend_ongoing;

static suspend_state_t suspend_state = PM_SUSPEND_ON;
static u32 suspend_wakeups;
static u32 running_wakeups;

void suspend_set_pins_force_fn(void (*force)(void), void (*force_mux)(void))
{
	pins_suspend_force = force;
	pins_suspend_force_mux = force_mux;
}

static atomic_t block_sleep = ATOMIC_INIT(0);

bool is_suspend_ongoing(void)
{
	return suspend_ongoing;
}

void suspend_block_sleep(void)
{
	atomic_inc(&block_sleep);
}

void suspend_unblock_sleep(void)
{
	atomic_dec(&block_sleep);
}

u32 alarm_sec = 0;

void suspend_set_alarm(u32 s)
{
	alarm_sec = s;
}

bool suspend_sleep_is_blocked(void)
{
	return (atomic_read(&block_sleep) != 0);
}

extern void log_clk_regs(u32 callerid, u32 reqclk, u32 reqtype);

static int suspend(bool do_deepsleep)
{
	bool pins_force = pins_suspend_force_mux && pins_suspend_force;
	int ret = 0;
	u32 pending_irq;
	bool keep_ulp_clk = false, keep_ap_pll = false;
	u8 state;
	if (suspend_sleep_is_blocked()) {
		pr_info("suspend/resume: interrupted by modem.\n");
		return -EBUSY;
	}

	if (has_wake_lock(WAKE_LOCK_SUSPEND)) {
		pr_info("suspend/resume: aborted. wakelock has been taken.\n");
		return -EBUSY;
	}

	RUN_WITH_LOG(nmk_gpio_clocks_enable());

	RUN_WITH_LOG(ux500_suspend_dbg_add_wake_on_uart());

	RUN_WITH_LOG(nmk_gpio_wakeups_suspend());
#ifdef CONFIG_HTC_PRCMU_STRESS_TEST
	RUN_WITH_LOG(suspend_set_alarm(2));
#endif
	/* configure the prcm for a sleep wakeup */
	RUN_WITH_LOG(prcmu_enable_wakeups(suspend_wakeups));

	RUN_WITH_LOG(ux500_rtcrtt_next_seconds(alarm_sec));

	RUN_WITH_LOG(ux500_suspend_dbg_test_set_wakeup());

	ux500_rtcrtt_next_seconds(alarm_sec);

	/*
	 * In deep debug mode, vape can be kept switch on
	 * in order to simulate idle and deep idle state
	 */
	if (ux500_suspend_ape())
	{
		log_clk_regs(2, 0xffffffff, 0xffffffff);
		RUN_WITH_LOG(context_vape_save());
	}

	if (pins_force && ux500_suspend_ape()) {
		/*
		 * Save GPIO settings before applying power save
		 * settings
		 */
		RUN_WITH_LOG(context_gpio_save());

		/* Apply GPIO power save mux settings */
		RUN_WITH_LOG(context_gpio_mux_safe_switch(true));
		RUN_WITH_LOG(pins_suspend_force_mux());
		RUN_WITH_LOG(context_gpio_mux_safe_switch(false));

		/* Apply GPIO power save settings */
		RUN_WITH_LOG(pins_suspend_force());
	}
	/*HTC_KERNEL_PM  cuke_wang add the gpio dump feature*/
	if(ux500_suspend_gpiodump_enabled())
	{
		nmk_gpio_dbg_show_suspend();
	}
	RUN_WITH_LOG(ux500_pm_gic_decouple());

	/* Copy GIC interrupt settings to PRCMU interrupt settings */
	RUN_WITH_LOG(ux500_pm_prcmu_copy_gic_settings());

	if (ux500_pm_gic_pending_interrupt()) {
		pr_info("suspend/resume: pending interrupt\n");
		RUN_WITH_LOG(ux500_pm_gic_pending_interrupt_dump());	/* HTC_KER_ADD, Winster @Sync gpio/suspend debug log from pydtd */

		/* Recouple GIC with the interrupt bus */
		RUN_WITH_LOG(ux500_pm_gic_recouple());
		ret = -EBUSY;

		goto exit;
	}

	if (ux500_pm_prcmu_pending_interrupt(&pending_irq)) {
		pr_info("suspend/resume: pending interrupt prcmu: %u\n",
				pending_irq);

		/* Recouple GIC with the interrupt bus */
		RUN_WITH_LOG(ux500_pm_gic_recouple());
		ret = -EBUSY;

		goto exit;
	}

	if (ux500_suspend_ape())
		RUN_WITH_LOG(ux500_pm_prcmu_set_ioforce(true));

	if (do_deepsleep) {
		RUN_WITH_LOG(context_varm_save_common());
		RUN_WITH_LOG(context_varm_save_core());
		RUN_WITH_LOG(context_gic_dist_disable_unneeded_irqs());
		RUN_WITH_LOG(context_save_cpu_registers());

		/*
		 * Due to we have only 100us between requesting a powerstate
		 * and wfi, we clean the cache before as well to assure the
		 * final cache clean before wfi has as little as possible to
		 * do.
		 */
		RUN_WITH_LOG(context_clean_l1_cache_all());
		state = PRCMU_AP_DEEP_SLEEP;
		/*  modify condition if hats test */
		RUN_WITH_LOG(ux500_suspend_dbg_cond(&state, &keep_ulp_clk, &keep_ap_pll));
		RUN_WITH_LOG((void) prcmu_set_power_state(state, keep_ulp_clk, keep_ap_pll));
		RUN_WITH_LOG(context_save_to_sram_and_wfi(true));

		RUN_WITH_LOG(context_restore_cpu_registers());
		RUN_WITH_LOG(context_varm_restore_core());
		RUN_WITH_LOG(context_varm_restore_common());

	} else {
		RUN_WITH_LOG(context_clean_l1_cache_all());
		state = PRCMU_AP_SLEEP;
		/*  modify condition if hats test */
		RUN_WITH_LOG(ux500_suspend_dbg_cond(&state, &keep_ulp_clk, &keep_ap_pll));
		RUN_WITH_LOG((void) prcmu_set_power_state(state, keep_ulp_clk, keep_ap_pll));
		RUN_WITH_LOG(dsb());
		RUN_WITH_LOG(__asm__ __volatile__("wfi\n\t" : : : "memory"));
	}

	if (ux500_suspend_ape())
	{
		RUN_WITH_LOG(context_vape_restore());
		log_clk_regs(2, 0xffffffff, 0xffffffff);
	}

	/* STE patch: fix hung in enabling/disbaling CPU during suspend. */
	//ux500_rtcrtt_off();

	RUN_WITH_LOG(ux500_suspend_dbg_show_wakeup_source());	/* HTC_KER_ADD, Winster @Sync gpio/suspend debug log from pydtd */

	/* If GPIO woke us up then save the pins that caused the wake up */
	RUN_WITH_LOG(ux500_pm_gpio_save_wake_up_status());

	RUN_WITH_LOG(ux500_suspend_dbg_sleep_status(do_deepsleep));

	/* APE was turned off, restore IO ring */
	if (ux500_suspend_ape())
		RUN_WITH_LOG(ux500_pm_prcmu_set_ioforce(false));

exit:
	/* STE patch: fix hung in enabling/disbaling CPU during suspend. */
	ux500_rtcrtt_off();

	if (pins_force && ux500_suspend_ape()) {
		/* Restore gpio settings */
		RUN_WITH_LOG(context_gpio_mux_safe_switch(true));
		RUN_WITH_LOG(context_gpio_restore_mux());
		RUN_WITH_LOG(context_gpio_mux_safe_switch(false));
		RUN_WITH_LOG(context_gpio_restore());
	}

	/* Configure the prcmu with the wake-ups that cpuidle needs */
	RUN_WITH_LOG(prcmu_enable_wakeups(running_wakeups));

	RUN_WITH_LOG(nmk_gpio_wakeups_resume());

	RUN_WITH_LOG(ux500_suspend_dbg_remove_wake_on_uart());

	RUN_WITH_LOG(nmk_gpio_clocks_disable());

	return ret;
}

static int ux500_suspend_enter(suspend_state_t state)
{
#ifdef CONFIG_HTC_PRCMU_STRESS_TEST
	pr_info("CONFIG_HTC_PRCMU_STRESS_TEST %s(state:%d)+\n", __func__, state);
#endif
	if (ux500_suspend_enabled()) {
		if (ux500_suspend_deepsleep_enabled() &&
		    state == PM_SUSPEND_MEM)
			return suspend(true);
		if (ux500_suspend_sleep_enabled())
			return suspend(false);
	}

	RUN_WITH_LOG(ux500_suspend_dbg_add_wake_on_uart());

	RUN_WITH_LOG(ux500_pm_prcmu_set_ioforce(true));

	RUN_WITH_LOG(dsb());
	RUN_WITH_LOG(__asm__ __volatile__("wfi\n\t" : : : "memory"));

	RUN_WITH_LOG(ux500_pm_prcmu_set_ioforce(false));
	RUN_WITH_LOG(ux500_suspend_dbg_remove_wake_on_uart());

	return 0;
}

static int ux500_suspend_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM || state == PM_SUSPEND_STANDBY;
}

static int ux500_suspend_prepare(void)
{
	int ret;

	ret = regulator_suspend_prepare(suspend_state);
	if (ret < 0)
		return ret;

	return 0;
}

static int ux500_suspend_prepare_late(void)
{
	/* ESRAM to retention instead of OFF until ROM is fixed */
	(void) prcmu_config_esram0_deep_sleep(ESRAM0_DEEP_SLEEP_STATE_RET);

	ab8500_regulator_debug_force();
	ux500_regulator_suspend_debug();
	return 0;
}

static void ux500_suspend_wake(void)
{
	ux500_regulator_resume_debug();
	ab8500_regulator_debug_restore();
	(void) prcmu_config_esram0_deep_sleep(ESRAM0_DEEP_SLEEP_STATE_RET);
}

static void ux500_suspend_finish(void)
{
	(void)regulator_suspend_finish();
}

static int ux500_suspend_begin(suspend_state_t state)
{
	/* HTC_KER_MARK_START, Winster @STE would pull CPU frequency upto 1GHz on suspending, but PerfLock prohibited. */
	/* (void) prcmu_qos_update_requirement(PRCMU_QOS_ARM_KHZ,
					    "suspend",
					    PRCMU_QOS_ARM_KHZ_MAX); */
	/* HTC_KER_MARK_END, Winster @STE would pull CPU frequency upto 1GHz on suspending, but PerfLock prohibited. */
	suspend_ongoing = true;

	suspend_state = state;
	return ux500_suspend_dbg_begin(state);
}

static void ux500_suspend_end(void)
{
	/* HTC_KER_MARK_START, Winster @STE would restore CPU frequency back to default value on resuming, but PerfLock prohibited. */
	/* (void) prcmu_qos_update_requirement(PRCMU_QOS_ARM_KHZ,
					    "suspend",
					    PRCMU_QOS_DEFAULT_VALUE); */
	/* HTC_KER_MARK_END, Winster @STE would restore CPU frequency back to default value on resuming, but PerfLock prohibited. */
	suspend_ongoing = false;
	suspend_state = PM_SUSPEND_ON;

	ux500_suspend_dbg_end();
}

static struct platform_suspend_ops ux500_suspend_ops = {
	.enter	      = ux500_suspend_enter,
	.valid	      = ux500_suspend_valid,
	.prepare      = ux500_suspend_prepare,
	.prepare_late = ux500_suspend_prepare_late,
	.wake	      = ux500_suspend_wake,
	.finish       = ux500_suspend_finish,
	.begin	      = ux500_suspend_begin,
	.end	      = ux500_suspend_end,
};

static __init int ux500_suspend_init(void)
{
	if (cpu_is_u9500()) {
		suspend_wakeups = (PRCMU_WAKEUP(ABB) | PRCMU_WAKEUP(RTC) |
				   PRCMU_WAKEUP(HSI0));
		running_wakeups = (PRCMU_WAKEUP(ARM) | PRCMU_WAKEUP(RTC) |
				   PRCMU_WAKEUP(ABB) | PRCMU_WAKEUP(HSI0));
	} else {
		suspend_wakeups = PRCMU_WAKEUP(ABB) | PRCMU_WAKEUP(RTC);
		running_wakeups = (PRCMU_WAKEUP(ARM) | PRCMU_WAKEUP(RTC) |
				   PRCMU_WAKEUP(ABB));
	}

	ux500_suspend_dbg_init();
	prcmu_qos_add_requirement(PRCMU_QOS_ARM_KHZ,
				  "suspend",
				  PRCMU_QOS_DEFAULT_VALUE);
	suspend_set_ops(&ux500_suspend_ops);
	return 0;
}
device_initcall(ux500_suspend_init);
