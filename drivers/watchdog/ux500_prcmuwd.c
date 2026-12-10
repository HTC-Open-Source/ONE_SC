/*
 *	Watchdog driver for the mpcore watchdog timer
 *
 *	(c) Copyright 2004 ARM Limited
 *
 *	Based on the SoftDog driver:
 *	(c) Copyright 1996 Alan Cox <alan@lxorguk.ukuu.org.uk>,
 *						All Rights Reserved.
 *
 *	This program is free software; you can redistribute it and/or
 *	modify it under the terms of the GNU General Public License
 *	as published by the Free Software Foundation; either version
 *	2 of the License, or (at your option) any later version.
 *
 *	Neither Alan Cox nor CymruNet Ltd. admit liability nor provide
 *	warranty for any of this software. This material is provided
 *	"AS-IS" and at no charge.
 *
 *	(c) Copyright 1995    Alan Cox <alan@lxorguk.ukuu.org.uk>
 *
 */
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>
#include <linux/miscdevice.h>
#include <linux/watchdog.h>
#include <linux/fs.h>
#include <linux/reboot.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/cpufreq.h>
#include <linux/kexec.h>
#include <asm/smp_twd.h>
#include <linux/workqueue.h>
#include <linux/timer.h>
#include <linux/delay.h>
#include <linux/earlysuspend.h>
/* #include <mach/prcmu-fw-api.h> */
#include <linux/mfd/ux500_wdt.h>
#include <linux/pm.h>
#include <mach/board.h>
#include <mach/board_htc.h>

static struct ux500_wdt_ops *ux500_wdt_ops;
static struct platform_device *prcmu_wd_dev;

#define BIT0                    0x00000001
#define BIT9			0x00000200
#define WDTTIMEOUT 		60000	/* 32s->180s */
#ifdef CONFIG_HTC_PRCMU_STRESS_TEST
#define ALARMINTERVAL	100
#else
#define ALARMINTERVAL	10000
#endif
#define PRCMUWD_ZONE     "[PRCMUWD]"
static unsigned long kick_delay_time;

static u8 	wdogid = 0;
static int g_suspend = 0;
static int g_dog_start = 0;

/*
 * On the kernel command line specify
 * watchdog.enable=1 to enable the watchdog (0x6, 0x0)
 * watchdog.enable=0 to disable the watchdog (0x6, 0x1)
 * By default watchdog is turned on
 */
static int wdogenable = 1;
static int prcmu_wd_st = 0;

struct prcmu_wd_struct {
	cpumask_t		timer_alive;
	struct device	*dev;
	void __iomem	*base;
	int 			irq;
	unsigned int	perturb;
	char			expect_close;

	struct early_suspend early_suspend;
	struct work_struct monitor_work_trigger;
	struct workqueue_struct *wq_trigger;
	struct workqueue_struct *wq_kick;
	struct work_struct monitor_work_stop;
	struct workqueue_struct *wq_stop;

	ktime_t last_poll;
	spinlock_t wd_lock;
};
struct prcmu_wd_struct *prcmu_wd;

static void prcmu_wd_keepalive_kick_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(kick_work_struct, prcmu_wd_keepalive_kick_work);


int prcmu_wd_trigger(void);

static void prcmu_wd_keepalive_kick_work(struct work_struct *work)
{
	static int kick_count = 0;
	u8 ret = 0;
	if (g_suspend == 0) {
		/* printk(PRCMUWD_ZONE "%s+, g_suspend = %d\n", __func__, g_suspend); */
		ret = ux500_wdt_ops->kick(wdogid);
		if (ret != 0xf) {
			printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry kick\n", __func__, ret);
			ret = ux500_wdt_ops->kick(wdogid);
		}
	} else {
		/* printk(PRCMUWD_ZONE "%s+, g_suspend = %d\n", __func__, g_suspend); */
	}

	if(prcmu_wd_st == 0) {
		queue_delayed_work(prcmu_wd->wq_kick, &kick_work_struct, kick_delay_time);
		/* printk(PRCMUWD_ZONE "%s-, g_suspend = %d\n", __func__, g_suspend); */
	} else {
		/* do PRCMU watchdog stress test */
		printk("%s: kick_count = %d\n", __func__, kick_count);
		if(kick_count < 1) {
			kick_count++;
			queue_delayed_work(prcmu_wd->wq_kick, &kick_work_struct, kick_delay_time);
		} else {
			printk("%s: stop kick dog\n", __func__);
		}
	}
}

int prcmu_wd_stop(void)
{
	u8 ret = 0;
	/* printk(PRCMUWD_ZONE "%s+\n", __func__); */
	/* prcmu_config_a9wdog(1, true); */
	ret = ux500_wdt_ops->disable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry disable\n", __func__, ret);
		ret = ux500_wdt_ops->disable(wdogid);
	}
	/* printk(PRCMUWD_ZONE "%s-\n", __func__); */

	return 0;
}
EXPORT_SYMBOL(prcmu_wd_stop);

void prcmu_wd_kick_by_ds2746(void)
{
	u8 ret = 0;
	if (g_dog_start == 1) {
		/* printk(PRCMUWD_ZONE "%s: kick dog\n", __func__); */
		ret = ux500_wdt_ops->kick(wdogid);
		if (ret != 0xf) {
			printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry kick\n", __func__, ret);
			ret = ux500_wdt_ops->kick(wdogid);
		}
	}
}
EXPORT_SYMBOL(prcmu_wd_kick_by_ds2746);

static int prcmu_wd_start(struct prcmu_wd_struct *wdt, int seconds)
{
	u8 ret = 0;
	printk(KERN_INFO PRCMUWD_ZONE "%s+: timeout = %d(s), kick_delay_time = %ld(ms)\n", __func__, seconds, kick_delay_time);
	/* prcmu_config_a9wdog(1, true); */
	ret = ux500_wdt_ops->disable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry disable\n", __func__, ret);
		ret = ux500_wdt_ops->disable(wdogid);
	}
	ret = ux500_wdt_ops->load(wdogid, (u32)WDTTIMEOUT);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry load\n", __func__, ret);
		ret = ux500_wdt_ops->load(wdogid, (u32)WDTTIMEOUT);
	}
	ret = ux500_wdt_ops->enable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry enable\n", __func__, ret);
		ret = ux500_wdt_ops->enable(wdogid);
	}
	queue_delayed_work(prcmu_wd->wq_kick, &kick_work_struct, kick_delay_time);
	g_dog_start = 1;
	printk(KERN_INFO PRCMUWD_ZONE "%s-\n", __func__);

	return 0;
}

int prcmu_wd_trigger(void)
{
	struct prcmu_wd_struct *pwdog = platform_get_drvdata(prcmu_wd_dev);
	prcmu_wd_start(pwdog, WDTTIMEOUT);

	return 0;
}

/*
 *	System shutdown handler.  Turn off the watchdog if we're
 *	restarting or halting the system.
 */
static void prcmu_wd_shutdown(struct platform_device *dev)
{
	if (wdogenable) {
		if ((board_mfg_mode() != 2) && (board_mfg_mode() != 4) && (board_mfg_mode() != 6)) {
			printk(KERN_INFO PRCMUWD_ZONE "%s\n", __func__);
			prcmu_wd_stop();
			if (&kick_work_struct != NULL)
				cancel_delayed_work(&kick_work_struct);
			if (prcmu_wd->wq_kick != NULL)
				destroy_workqueue(prcmu_wd->wq_kick);
		}
	}
}

static int __devinit prcmu_wd_probe(struct platform_device *dev)
{
	struct prcmu_wd_struct *pwdog;
	int ret = 0;

	printk(KERN_INFO PRCMUWD_ZONE "%s\n", __func__);

	/* retrieve prcmu fops from plat data */
	ux500_wdt_ops = dev_get_platdata(&dev->dev);

	if (!ux500_wdt_ops) {
		dev_err(&dev->dev, "plat dat incorrect\n");
		return -EIO;
	}

	/* We only accept one device, and it must have an id of -1 */
	if (dev->id != -1)
		return -ENODEV;

	pwdog = kzalloc(sizeof(struct prcmu_wd_struct), GFP_KERNEL);
	if (!pwdog) {
		ret = -ENOMEM;
		goto err_out;
	}

	pwdog->dev = &dev->dev;

	if (ret) {
		dev_printk(KERN_ERR, pwdog->dev,
			"cannot register miscdev on minor=%d (err=%d)\n",
							WATCHDOG_MINOR, ret);
		goto err_misc;
	}
	platform_set_drvdata(dev, pwdog);
	prcmu_wd_dev = dev;
	if (wdogenable) {
		/* Under recovery mode, we don't trigger watch dog */
		if ((board_mfg_mode() != 2) && (board_mfg_mode() != 4) && (board_mfg_mode() != 6)) {
			printk(KERN_INFO PRCMUWD_ZONE "Do the prcmu_wd_trigger()\n");
			prcmu_wd_trigger();
		} else {
			printk(KERN_INFO PRCMUWD_ZONE "Not do the prcmu_wd_trigger()\n");
		}
	}
	return 0;

err_misc:
	kfree(pwdog);
err_out:
	return ret;

}

static int __devexit prcmu_wd_remove(struct platform_device *dev)
{
	struct prcmu_wd_struct *pwdog = NULL;

	printk(KERN_INFO PRCMUWD_ZONE "%s\n", __func__);

	pwdog = platform_get_drvdata(prcmu_wd_dev);

	platform_set_drvdata(dev, NULL);

	prcmu_wd_dev = NULL;

	kfree(pwdog);
	return 0;
}

static int prcmu_wd_suspend(struct device *dev)
{
	u8 ret = 0;
	printk(KERN_INFO PRCMUWD_ZONE "%s+\n", __func__);
	g_suspend = 1;
	ret = ux500_wdt_ops->disable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry disable\n", __func__, ret);
		ret = ux500_wdt_ops->disable(wdogid);
	}
	printk(KERN_INFO PRCMUWD_ZONE "%s-\n", __func__);
	return 0;
}

static void prcmu_wd_resume(struct device *dev)
{
	u8 ret = 0;
	printk(KERN_INFO PRCMUWD_ZONE "%s+, g_suspend = %d\n", __func__, g_suspend);
	ret = ux500_wdt_ops->disable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry disable\n", __func__, ret);
		ret = ux500_wdt_ops->disable(wdogid);
	}
	ret = ux500_wdt_ops->load(wdogid, (u32)WDTTIMEOUT);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry load\n", __func__, ret);
		ret = ux500_wdt_ops->load(wdogid, (u32)WDTTIMEOUT);
	}
	ret = ux500_wdt_ops->enable(wdogid);
	if (ret != 0xf) {
		printk(KERN_INFO PRCMUWD_ZONE "%s: ret = %x, retry enable\n", __func__, ret);
		ret = ux500_wdt_ops->enable(wdogid);
	}
	g_suspend = 0;
	printk(KERN_INFO PRCMUWD_ZONE "%s-, g_suspend = %d\n", __func__, g_suspend);
}

static struct dev_pm_ops prcmuwd_pm_ops = {
       .prepare = prcmu_wd_suspend,
       .complete  = prcmu_wd_resume,
};

/* work with hotplug and coldplug */
MODULE_ALIAS("platform:prcmu_wd");

static struct platform_driver prcmu_wd_driver = {
	.probe		= prcmu_wd_probe,
	.remove		= __devexit_p(prcmu_wd_remove),
	.shutdown	= prcmu_wd_shutdown,
	.driver		= {
		.owner	= THIS_MODULE,
		.name	= "ux500_wdt",
		.pm 	= &prcmuwd_pm_ops,
	},
};

static int __init prcmu_wd_init(void)
{
	if (get_kernel_flag() & BIT0)
		wdogenable = 0;

	if (get_kernel_flag() & BIT9)
		prcmu_wd_st = 1;

	kick_delay_time = msecs_to_jiffies(ALARMINTERVAL);

	if (wdogenable) {
		printk(KERN_INFO PRCMUWD_ZONE "%s\n", __func__);
		prcmu_wd = kzalloc(sizeof(struct prcmu_wd_struct), GFP_KERNEL);
		prcmu_wd->wq_kick = create_singlethread_workqueue("prcmuwd_keepalive_kick");
		return platform_driver_register(&prcmu_wd_driver);
	}
	return 0;
}

static void __exit prcmu_wd_exit(void)
{
	printk(KERN_INFO PRCMUWD_ZONE "%s\n", __func__);
	platform_driver_unregister(&prcmu_wd_driver);
}

module_init(prcmu_wd_init);
module_exit(prcmu_wd_exit);

MODULE_AUTHOR("ARM Limited");
MODULE_DESCRIPTION("MPcore Watchdog Device Driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS_MISCDEV(WATCHDOG_MINOR);
