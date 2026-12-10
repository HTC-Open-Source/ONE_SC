/* STE: This will change linux standard. Please consider remove the file */

#ifndef _DISP_LOG_PREFIX_OVERWRITE_H
#define _DISP_LOG_PREFIX_OVERWRITE_H

#define PR_DISP_EMERG(fmt, args...) 		printk(KERN_EMERG "[DISP]"fmt, ##args);
#define PR_DISP_ALERT(fmt, args...) 		printk(KERN_ALERT "[DISP]"fmt, ##args);
#define PR_DISP_CRIT(fmt, args...) 		printk(KERN_CRIT "[DISP]"fmt, ##args);
#define PR_DISP_ERR(fmt, args...) 		printk(KERN_ERR "[DISP]"fmt, ##args);
#define PR_DISP_WARN(fmt, args...) 		printk(KERN_WARNING "[DISP]"fmt, ##args);
#define PR_DISP_NOTICE(fmt, args...)		printk(KERN_NOTICE "[DISP]"fmt, ##args);
#define PR_DISP_INFO(fmt, args...) 		printk(KERN_INFO "[DISP]"fmt, ##args)
#define PR_DISP_CONT(fmt, args...) 		printk(KERN_CONT "[DISP]"fmt, ##args);
#define PR_DISP_DEBUG(fmt, args...) 		printk(KERN_DEBUG "[DISP]"fmt, ##args);

/* Use our log prefix if htc_drv_prefix.h doesn't included. */
#ifndef _HTC_DRIVER_LOG_PREFIX_H
#define DRV_DISPLAY	"[DISP]"
#endif

/* overwrite dev_xxx (copy from include/linux/device.h) */
#ifdef dev_emerg
#undef dev_emerg
#define dev_emerg(dev, format, arg...)		\
	dev_printk(KERN_EMERG DRV_DISPLAY, dev , format , ## arg)
#else
#error "Please make sure include/linux/device.h is included first"
#endif

#ifdef dev_alert
#undef dev_alert
#define dev_alert(dev, format, arg...)		\
	dev_printk(KERN_ALERT DRV_DISPLAY, dev , format , ## arg)
#endif
#ifdef dev_crit
#undef dev_crit
#define dev_crit(dev, format, arg...)		\
	dev_printk(KERN_CRIT DRV_DISPLAY, dev , format , ## arg)
#endif
#ifdef dev_err
#undef dev_err
#define dev_err(dev, format, arg...)		\
	dev_printk(KERN_ERR DRV_DISPLAY, dev , format , ## arg)
#endif
#ifdef dev_warn
#undef dev_warn
#define dev_warn(dev, format, arg...)		\
	dev_printk(KERN_WARNING DRV_DISPLAY, dev , format , ## arg)
#endif
#ifdef dev_notice
#undef dev_notice
#define dev_notice(dev, format, arg...)		\
	dev_printk(KERN_NOTICE DRV_DISPLAY, dev , format , ## arg)
#endif
#ifdef dev_info
#undef dev_info
#define dev_info(dev, format, arg...)		\
	dev_printk(KERN_INFO DRV_DISPLAY, dev , format , ## arg)
#endif

#ifdef dev_dbg
#undef dev_dbg
#if defined(DEBUG)
#define dev_dbg(dev, format, arg...)		\
	dev_printk(KERN_DEBUG DRV_DISPLAY, dev , format , ## arg)
#elif defined(CONFIG_DYNAMIC_DEBUG)
#define dev_dbg(dev, format, ...) do { \
	dynamic_dev_dbg(dev, DRV_DISPLAY format, ##__VA_ARGS__); \
	} while (0)
#else
#define dev_dbg(dev, format, arg...)		\
	({ if (0) dev_printk(KERN_DEBUG, dev, format, ##arg); 0; })
#endif
#endif

#ifdef VERBOSE_DEBUG
#define dev_vdbg	dev_dbg
#else

#define dev_vdbg(dev, format, arg...)		\
	({ if (0) dev_printk(KERN_DEBUG, dev, format, ##arg); 0; })
#endif

/* overwrite pr_xxx (copy from include/linux/kernel.h) */
#ifdef pr_emerg
#undef pr_emerg
#define pr_emerg(fmt, ...) \
	printk(KERN_EMERG DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#else
#error "Please make sure include/linux/kernel.h is included frist"
#endif
#ifdef pr_alert
#undef pr_alert
#define pr_alert(fmt, ...) \
	printk(KERN_ALERT DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_crit
#undef pr_crit
#define pr_crit(fmt, ...) \
	printk(KERN_CRIT DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_err
#undef pr_err
#define pr_err(fmt, ...) \
	printk(KERN_ERR DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_warning
#undef pr_warning
#define pr_warning(fmt, ...) \
	printk(KERN_WARNING DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_notice
#undef pr_notice
#define pr_notice(fmt, ...) \
	printk(KERN_NOTICE DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_info
#undef pr_info
#define pr_info(fmt, ...) \
	printk(KERN_INFO DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#endif
#ifdef pr_cont
#undef pr_cont
#define pr_cont(fmt, ...) \
	printk(KERN_CONT DRV_DISPLAY fmt, ##__VA_ARGS__)
#endif

#ifdef pr_devel
#undef pr_devel
/* pr_devel() should produce zero code unless DEBUG is defined */
#ifdef DEBUG
#define pr_devel(fmt, ...) \
	printk(KERN_DEBUG DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#else
#define pr_devel(fmt, ...) \
	({ if (0) printk(KERN_DEBUG pr_fmt(fmt), ##__VA_ARGS__); 0; })
#endif
#endif

#ifdef pr_debug
#undef pr_debug
/* If you are writing a driver, please use dev_dbg instead */
#if defined(DEBUG)
#define pr_debug(fmt, ...) \
	printk(KERN_DEBUG DRV_DISPLAY pr_fmt(fmt), ##__VA_ARGS__)
#elif defined(CONFIG_DYNAMIC_DEBUG)
/* dynamic_pr_debug() uses pr_fmt() internally so we don't need it here */
#define pr_debug(fmt, ...) \
	dynamic_pr_debug(DRV_DISPLAY fmt, ##__VA_ARGS__)
#else
#define pr_debug(fmt, ...) \
	({ if (0) printk(KERN_DEBUG pr_fmt(fmt), ##__VA_ARGS__); 0; })
#endif
#endif

#endif /* _DISP_LOG_PREFIX_OVERWRITE_H */

