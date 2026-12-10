/* kernel/power/earlysuspend.c
 *
 * Copyright (C) 2005-2008 Google, Inc.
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

#include <linux/earlysuspend.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rtc.h>
/* #include <linux/syscalls.h> */ /* sys_sync */ /* HTC_KER_MARK PoChien : Move sys_sync calls to a separate workqueue */
#include <linux/wakelock.h>
#include <linux/workqueue.h>

#include "power.h"

enum {
	DEBUG_NO_SUSPEND = 1U << 0,
	DEBUG_SUSPEND = 1U << 2,
	DEBUG_USER_STATE = 1U << 3,
	DEBUG_VERBOSE = 1U << 4,
};
#ifdef CONFIG_NO_SUSPEND
static int debug_mask = DEBUG_USER_STATE | DEBUG_SUSPEND|DEBUG_NO_SUSPEND;  /*HTC_KER_MOD ,cuke default no suspend for CP2 DCG*/
#else
static int debug_mask = DEBUG_USER_STATE | DEBUG_SUSPEND;	/* HTC_KER_MOD, Winster @Sync gpio/suspend debug log from pydtd */
#endif
module_param_named(debug_mask, debug_mask, int, S_IRUGO | S_IWUSR | S_IWGRP);

extern void log_clk_regs(u32 callerid, u32 reqclk, u32 reqtype);
static DEFINE_MUTEX(early_suspend_lock);
static LIST_HEAD(early_suspend_handlers);
static void early_suspend(struct work_struct *work);
static void late_resume(struct work_struct *work);
static DECLARE_WORK(early_suspend_work, early_suspend);
static DECLARE_WORK(late_resume_work, late_resume);
static DEFINE_SPINLOCK(state_lock);
enum {
	SUSPEND_REQUESTED = 0x1,
	SUSPENDED = 0x2,
	SUSPEND_REQUESTED_AND_SUSPENDED = SUSPEND_REQUESTED | SUSPENDED,
};
static int state;
/* HTC_KER_START PoChien : implement on mode charging animation */
#ifdef CONFIG_HTC_ONMODE_CHARGING
static LIST_HEAD(onchg_suspend_handlers);
static void onchg_suspend(struct work_struct *work);
static void onchg_resume(struct work_struct *work);

static DECLARE_WORK(onchg_suspend_work, onchg_suspend);
static DECLARE_WORK(onchg_resume_work, onchg_resume);

static int state_onchg;
#endif
/* HTC_KER_END PoChien : implement on mode charging animation */
/* HTC_DISP_ADD chris_lu fix video overlay in on mode charge issue */
bool onchg_enabled = false;
/* HTC_DISP_ADD Luke fix video layer black issue in charge mode */
bool onchg_enabled_2 = false;


void register_early_suspend(struct early_suspend *handler)
{
	struct list_head *pos;

	mutex_lock(&early_suspend_lock);
	list_for_each(pos, &early_suspend_handlers) {
		struct early_suspend *e;
		e = list_entry(pos, struct early_suspend, link);
		if (e->level > handler->level)
			break;
	}
	list_add_tail(&handler->link, pos);
	if ((state & SUSPENDED) && handler->suspend)
		handler->suspend(handler);
	mutex_unlock(&early_suspend_lock);
}
EXPORT_SYMBOL(register_early_suspend);

void unregister_early_suspend(struct early_suspend *handler)
{
	mutex_lock(&early_suspend_lock);
	list_del(&handler->link);
	mutex_unlock(&early_suspend_lock);
}
EXPORT_SYMBOL(unregister_early_suspend);

static void early_suspend(struct work_struct *work)
{
	struct early_suspend *pos;
	unsigned long irqflags;
	int abort = 0;

	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("%s in +\n",__func__);
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
	mutex_lock(&early_suspend_lock);
	spin_lock_irqsave(&state_lock, irqflags);
	if (state == SUSPEND_REQUESTED) {
		state |= SUSPENDED;
/* HTC_KER_START PoChien : implement on mode charging animation */
#ifdef CONFIG_HTC_ONMODE_CHARGING
		state_onchg = SUSPEND_REQUESTED_AND_SUSPENDED;
#endif
/* HTC_KER_END PoChien : implement on mode charging animation */
	}
	else
		abort = 1;
	spin_unlock_irqrestore(&state_lock, irqflags);

	if (abort) {
		if (debug_mask & DEBUG_SUSPEND)
			pr_info("early_suspend: abort, state %d\n", state);
		mutex_unlock(&early_suspend_lock);
		goto abort;
	}

	if (debug_mask & DEBUG_SUSPEND)
		pr_info("early_suspend: call handlers\n");
	list_for_each_entry(pos, &early_suspend_handlers, link) {
		if (pos->suspend != NULL) {
			/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("suspend level : %d start\n", pos->level);
			/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
			if (debug_mask & DEBUG_VERBOSE)
				pr_info("early_suspend: calling %pf\n", pos->suspend);
			pos->suspend(pos);
			/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("suspend level : %d done\n", pos->level);
			/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
		}
	}
	mutex_unlock(&early_suspend_lock);

	if (debug_mask & DEBUG_SUSPEND)
		pr_info("early_suspend: sync\n");
       /*HTC_KER_MOD ,cuke temp no suspend for CP2 DCG*/
       if (debug_mask & DEBUG_NO_SUSPEND) {
              pr_info("DEBUG_NO_SUSPEND set, will not suspend\n");
              wake_lock(&no_suspend_wake_lock);
       }

	*(suspend_footprint + 1) = 1; /* HTC_KER_ADD PoChien : suspend footprint */

	suspend_sys_sync_queue(); /* HTC_KER_MOD PoChien : Move sys_sync calls to a separate workqueue */

	*(suspend_footprint + 1) = 2; /* HTC_KER_ADD PoChien : suspend footprint */
	log_clk_regs(4,0xffffffff, 0xffffffff); 
	pr_info("early_suspend: sync done\n");	/* HTC_KER_ADD, Winster @Sync gpio/suspend debug log from pydtd */
abort:
	spin_lock_irqsave(&state_lock, irqflags);
	/* HTC_KER_MOD_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (state == SUSPEND_REQUESTED_AND_SUSPENDED) {
		pr_info("wake_unlock main: start\n");
		wake_unlock(&main_wake_lock);
		pr_info("wake_unlock main: done\n");
	}

	/* HTC_KER_MOD_END, Winster @Sync gpio/suspend debug log from pydtd */
	spin_unlock_irqrestore(&state_lock, irqflags);
	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("%s out -\n",__func__);
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
}

static void late_resume(struct work_struct *work)
{
	struct early_suspend *pos;
	unsigned long irqflags;
	int abort = 0;

	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("%s  in +\n",__func__);
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */

	printk("-----------------late_resume: START\n"); /* HTC_KER_ADD, ken, ste patch */
	mutex_lock(&early_suspend_lock);
	spin_lock_irqsave(&state_lock, irqflags);
	if (state == SUSPENDED) {
		state &= ~SUSPENDED;
/* HTC_KER_START PoChien : implement on mode charging animation */
#ifdef CONFIG_HTC_ONMODE_CHARGING
		state_onchg &= ~SUSPEND_REQUESTED_AND_SUSPENDED;
#endif
/* HTC_KER_END PoChien : implement on mode charging animation */
	}
	else
		abort = 1;
	spin_unlock_irqrestore(&state_lock, irqflags);

	if (abort) {
		if (debug_mask & DEBUG_SUSPEND)
			pr_info("late_resume: abort, state %d\n", state);
		goto abort;
	}
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("late_resume: call handlers\n");
	list_for_each_entry_reverse(pos, &early_suspend_handlers, link) {
		if (pos->resume != NULL) {
			/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
			if (debug_mask & DEBUG_SUSPEND)
			/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
				pr_info("resume level : %d start\n", pos->level);
			if (debug_mask & DEBUG_VERBOSE)
				pr_info("late_resume: calling %pf\n", pos->resume);
			pos->resume(pos);
			/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("resume level : %d done\n", pos->level);
			/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
		}
	}
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("late_resume: done\n");
       /*HTC_KER_MOD ,cuke temp no suspend for CP2 DCG*/
       if (debug_mask & DEBUG_NO_SUSPEND)
              wake_unlock(&no_suspend_wake_lock);
abort:
	printk("-----------------late_resume: END\n"); /* HTC_KER_ADD, ken, ste patch */
	mutex_unlock(&early_suspend_lock);
	/* HTC_DISP_ADD chris_lu fix video overlay in on mode charge issue */
	onchg_enabled = false;
	/* HTC_DISP_ADD Luke fix video layer black issue in charging issue */
	onchg_enabled_2 = false;
	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("%s out -\n",__func__);
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
}

/* HTC_KER_START PoChien : implement on mode charging animation */
#ifdef CONFIG_HTC_ONMODE_CHARGING
void register_onchg_suspend(struct early_suspend *handler)
{
	struct list_head *pos;
	mutex_lock(&early_suspend_lock);
	list_for_each(pos, &onchg_suspend_handlers) {
		struct early_suspend *e;
		e = list_entry(pos, struct early_suspend, link);
		if (e->level > handler->level)
			break;
	}
	list_add_tail(&handler->link, pos);
	mutex_unlock(&early_suspend_lock);
}
EXPORT_SYMBOL(register_onchg_suspend);

void unregister_onchg_suspend(struct early_suspend *handler)
{
	mutex_lock(&early_suspend_lock);
	list_del(&handler->link);
	mutex_unlock(&early_suspend_lock);
}
EXPORT_SYMBOL(unregister_onchg_suspend);


static void onchg_suspend(struct work_struct *work)
{
	struct early_suspend *pos;
	unsigned long irqflags;
	int abort = 0;

	pr_info("[R] onchg_suspend start\n");
	mutex_lock(&early_suspend_lock);
	spin_lock_irqsave(&state_lock, irqflags);
	if (state == SUSPEND_REQUESTED_AND_SUSPENDED &&
	    state_onchg == SUSPEND_REQUESTED)
		state_onchg |= SUSPENDED;
	else
		abort = 1;
	spin_unlock_irqrestore(&state_lock, irqflags);

	if (abort) {
		if (debug_mask & DEBUG_SUSPEND)
			pr_info("onchg_suspend: abort, state %d, state_onchg: %d\n", state, state_onchg);
		mutex_unlock(&early_suspend_lock);
		goto abort;
	}

	if (debug_mask & DEBUG_SUSPEND)
		pr_info("onchg_suspend: call handlers\n");

	list_for_each_entry(pos, &onchg_suspend_handlers, link) {
		if (pos->suspend != NULL) {
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("onchg_suspend level : %d start\n", pos->level);
			if (debug_mask & DEBUG_VERBOSE)
				pr_info("onchg_suspend: calling %pf\n", pos->suspend);
			pos->suspend(pos);
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("onchg_suspend level : %d done\n", pos->level);
		}
	}
	mutex_unlock(&early_suspend_lock);

abort:
	pr_info("[R] onchg_suspend end\n");
}

static void onchg_resume(struct work_struct *work)
{
	struct early_suspend *pos;
	unsigned long irqflags;
	int abort = 0;

	pr_info("[R] onchg_resume start\n");
	mutex_lock(&early_suspend_lock);
	spin_lock_irqsave(&state_lock, irqflags);
	if ( state == SUSPEND_REQUESTED_AND_SUSPENDED &&
	     state_onchg == SUSPENDED)
		state_onchg &= ~SUSPENDED;
	else
		abort = 1;
	spin_unlock_irqrestore(&state_lock, irqflags);

	if (abort) {
		if (debug_mask & DEBUG_SUSPEND)
			pr_info("onchg_resume: abort, state %d, state_onchg: %d\n", state, state_onchg);
		goto abort;
	}
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("onchg_resume: call handlers\n");
	list_for_each_entry_reverse(pos, &onchg_suspend_handlers, link)
		if (pos->resume != NULL) {
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("onchg_resume level : %d start\n", pos->level);
			if (debug_mask & DEBUG_VERBOSE)
				pr_info("onchg_resume: calling %pf\n", pos->resume);
			pos->resume(pos);
			if (debug_mask & DEBUG_SUSPEND)
				pr_info("onchg_resume level : %d done\n", pos->level);
		}
	if (debug_mask & DEBUG_SUSPEND)
		pr_info("onchg_resume: done\n");
abort:
	mutex_unlock(&early_suspend_lock);
	pr_info("[R] onchg_resume end\n");
}

void request_onchg_state(int on)
{
	unsigned long irqflags;
	int old_sleep;

	pr_info("%s: in\n", __FUNCTION__);

	spin_lock_irqsave(&state_lock, irqflags);
	if (debug_mask & DEBUG_USER_STATE) {
		struct timespec ts;
		struct rtc_time tm;
		getnstimeofday(&ts);
		rtc_time_to_tm(ts.tv_sec, &tm);
		pr_info("request_onchg_state: %s (%d.%d)->%d at %lld "
			"(%d-%02d-%02d %02d:%02d:%02d.%09lu UTC)\n",
			on == 1 ? "on" : "off",
			state,
			!(state_onchg & SUSPEND_REQUESTED),
			on,
			ktime_to_ns(ktime_get()),
			tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
			tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec);
		if (on) onchg_enabled_2 = true;
	}
	if (state == SUSPEND_REQUESTED_AND_SUSPENDED) {
		old_sleep = state_onchg & SUSPEND_REQUESTED;
		if (!old_sleep && on == 0) {
			state_onchg |= SUSPEND_REQUESTED;
			queue_work(suspend_work_queue, &onchg_suspend_work);
		} else if (old_sleep && on ==1) {
			state_onchg &= ~SUSPEND_REQUESTED;
			onchg_enabled = true;
			queue_work(suspend_work_queue, &onchg_resume_work);
		}
	}
	spin_unlock_irqrestore(&state_lock, irqflags);
}

int get_onchg_state(void)
{
	return state_onchg;
}
#endif
/* HTC_KER_END PoChien : implement on mode charging animation */

void request_suspend_state(suspend_state_t new_state)
{
	unsigned long irqflags;
	int old_sleep;

	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND) {
		pr_info("%s in +\n",__func__);
		pr_info("new_state=%x,state=%x",new_state,state);
	}
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
	spin_lock_irqsave(&state_lock, irqflags);
	old_sleep = state & SUSPEND_REQUESTED;
	if (debug_mask & DEBUG_USER_STATE) {
		struct timespec ts;
		struct rtc_time tm;
		getnstimeofday(&ts);
		rtc_time_to_tm(ts.tv_sec, &tm);
		pr_info("request_suspend_state: %s (%d->%d) at %lld "
			"(%d-%02d-%02d %02d:%02d:%02d.%09lu UTC)\n",
			new_state != PM_SUSPEND_ON ? "sleep" : "wakeup",
			requested_suspend_state, new_state,
			ktime_to_ns(ktime_get()),
			tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
			tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec);
	}
	if (!old_sleep && new_state != PM_SUSPEND_ON) {
		state |= SUSPEND_REQUESTED;
		/* HTC_KER_START eric shen */
		pr_info("[Power] queue suspend_work");
		if (!queue_work(suspend_work_queue, &early_suspend_work))
			pr_info("[Power] Failure to queue early_suspend_work");
		/* HTC_KER_END eric shen*/
	} else if (old_sleep && new_state == PM_SUSPEND_ON) {
		/* HTC_KER_START eric shen*/
		pr_info("[Power] queue late_resume work");
		state &= ~SUSPEND_REQUESTED;
		wake_lock(&main_wake_lock);
		if (!queue_work(suspend_work_queue, &late_resume_work))
			pr_info("[Power] Failure to queue late_resume_work");
		/* HTC_KER_END eric shen */
	}
	requested_suspend_state = new_state;
	spin_unlock_irqrestore(&state_lock, irqflags);
	/* HTC_KER_START, Winster @Sync gpio/suspend debug log from pydtd */
	if (debug_mask & DEBUG_SUSPEND) {
		pr_info("%s out - state=%x\n",__func__,state);
	}
	/* HTC_KER_END, Winster @Sync gpio/suspend debug log from pydtd */
}

suspend_state_t get_suspend_state(void)
{
	return requested_suspend_state;
}
