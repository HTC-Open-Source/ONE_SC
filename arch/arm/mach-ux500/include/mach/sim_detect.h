/*
 * Copyright ST-Ericsson 2010 SA.
 *
 * Author: Bibek Basu <bibek.basu@stericsson.com>
 * Licensed under GPLv2.
 */

#ifndef _AB8500_SIM_DETECT_H
#define _AB8500_SIM_DETECT_H

/* HTC_RIL_START tim.tm_lin 20120801 : disable SIM event when SIM switched */
#ifdef CONFIG_MACH_CP2DCG
#define GPIO_SIM_SWITCH          155
#endif
/* HTC_RIL_END   tim.tm_lin 20120801 : disable SIM event when SIM switched */
/* HTC_RIL_START tim.tm_lin 20120704 : send uevent to U8500 RIL for SIM hot swap. */
#define GPIO_SIM1_DETECT_INT     93
#define L2_SIM_STATUS            0x01
#define L2_SIM_CONNECTED         0x01
#define L2_SIM_REMOVED           0x00
/* HTC_RIL_END   tim.tm_lin 20120704 : send uevent to U8500 RIL for SIM hot swap. */

/* HTC_RIL_START tim.tm_lin 20120608 : debug log for hTC style. */
#include <linux/device.h>

#define SIM_DETECT_TAG      "[SIM_DETECT]"

#define sim_dev_emerg(dev, fmt, ...)		\
	printk(KERN_EMERG SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_alert(dev, fmt, ...)		\
	printk(KERN_ALERT SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_crit(dev, fmt, ...)		\
	printk(KERN_CRIT SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_err(dev, fmt, ...)		    \
	printk(KERN_ERR SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_warn(dev, fmt, ...)		\
	printk(KERN_WARNING SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_notice(dev, fmt, ...)		\
	printk(KERN_NOTICE SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#define sim_dev_info(dev, fmt, ...)		\
	printk(KERN_INFO SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)

#if defined(DEBUG)
#define sim_dev_dbg(dev, fmt, ...)		    \
	printk(KERN_DEBUG SIM_DETECT_TAG " " fmt, ##__VA_ARGS__)
#elif defined(CONFIG_DYNAMIC_DEBUG)
#define sim_dev_dbg(dev, fmt, ...)		    \
do {						     \
	dynamic_pr_debug(SIM_DETECT_TAG " " fmt, ##__VA_ARGS__); \
} while (0)
#else
#define sim_dev_dbg(dev, fmt, ...)				\
({								\
	if (0)							\
		printk(KERN_DEBUG SIM_DETECT_TAG " " fmt, ##__VA_ARGS__);	\
	0;							\
})
#endif
/* HTC_RIL_END   tim.tm_lin 20120608 : debug log for hTC style. */

struct sim_detect_platform_data {
	int irq_num;
};

#endif
