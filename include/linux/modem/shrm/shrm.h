/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * Author: Biju Das <biju.das@stericsson.com> for ST-Ericsson
 * Author: Kumar Sanghavi <kumar.sanghvi@stericsson.com> for ST-Ericsson
 * Author: Arun Murthy <arun.murthy@stericsson.com> for ST-Ericsson
 * License terms: GNU General Public License (GPL) version 2
 */

#ifndef __SHM_DRIVER_IF_H__
#define __SHM_DRIVER_IF_H__

#include <linux/device.h>

/* HTC_RIL_START tim.tm_lin 20120607 : debug log for hTC style. */
#define SHRM_TAG      "[H6S_SHRM]"

#define shrm_dev_emerg(dev, fmt, ...)		\
	printk(KERN_EMERG SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_alert(dev, fmt, ...)		\
	printk(KERN_ALERT SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_crit(dev, fmt, ...)		\
	printk(KERN_CRIT SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_err(dev, fmt, ...)		    \
	printk(KERN_ERR SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_warn(dev, fmt, ...)		\
	printk(KERN_WARNING SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_notice(dev, fmt, ...)		\
	printk(KERN_NOTICE SHRM_TAG " " fmt, ##__VA_ARGS__)

#define shrm_dev_info(dev, fmt, ...)		\
	printk(KERN_INFO SHRM_TAG " " fmt, ##__VA_ARGS__)

#if defined(DEBUG)
#define shrm_dev_dbg(dev, fmt, ...)		    \
	printk(KERN_DEBUG SHRM_TAG " " fmt, ##__VA_ARGS__)
#elif defined(CONFIG_DYNAMIC_DEBUG)
#define shrm_dev_dbg(dev, fmt, ...)		    \
do {						     \
	dynamic_pr_debug(SHRM_TAG " " fmt, ##__VA_ARGS__); \
} while (0)
#else
#define shrm_dev_dbg(dev, fmt, ...)				\
({								\
	if (0)							\
		printk(KERN_DEBUG SHRM_TAG " " fmt, ##__VA_ARGS__);	\
	0;							\
})
#endif
/* HTC_RIL_END   tim.tm_lin 20120607 : debug log for hTC style. */

/* forward declaration */
struct shrm_dev;

typedef void (*rx_cb)(void *data, unsigned int length);
typedef void (*received_msg_handler)(unsigned char l2_header,
			void *msg_ptr, unsigned int length,
			struct shrm_dev *shrm);

#endif
