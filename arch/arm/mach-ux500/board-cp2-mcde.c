/*
 * Copyright (C) ST-Ericsson AB 2010
 *
 * Author: Marcus Lorentzon <marcus.xm.lorentzon@stericsson.com>
 * for ST-Ericsson.
 *
 * License terms: GNU General Public License (GPL), version 2.
 */
#include <linux/device.h>
#include <video/disp_log_prefix_overwrite.h>
#include <linux/platform_device.h>
#include <linux/kernel.h>
#include <linux/gpio.h>
#include <linux/mfd/abx500/ab8500-denc.h>
#include <linux/workqueue.h>
#include <linux/dispdev.h>
#include <linux/compdev.h>
#include <asm/mach-types.h>
#include <linux/clk.h>
#include <mach/devices.h>
#include <video/av8100.h>
#include <video/mcde_display.h>
#include <video/mcde_display-vuib500-dpi.h>
#include <video/mcde_display-sony_acx433akm_dsi.h>
#include <video/mcde_display-av8100.h>
#include <video/mcde_fb.h>
#include <video/mcde_dss.h>
#include <plat/pincfg.h>
#include "pins-db8500.h"
#include "pins.h"
#if defined(CONFIG_MACH_CP2DCG)
#include "board-cp2dcg.h"
#elif defined(CONFIG_MACH_CP2DTG)
#include "board-cp2dtg.h"
#elif defined(CONFIG_MACH_CP2DUG)
#include "board-cp2dug.h"
#elif defined(CONFIG_MACH_PROTOTD)
#include "board-prototd.h"
#else /* use DCG, should not be here!! */
#error Need to select one of cp2dcg/cp2dtg/cp2dug/prototd for using corresponding board settings."
#include "board-cp2dcg.h"
#endif

  /* HTC_DISP_START Alex.y_wang enable Triple buffer */
#define FB_NUM 3
  /* HTC_DISP_END Alex.y_wang enable Triple buffer */

/* DSI UI will be auto calculated in source code. */
#define DSI_UNIT_INTERVAL	0x0

#define DSI_PLL_FREQ_HZ		840320000
/* Based on PLL DDR Freq at 798,72 MHz */
#define HDMI_FREQ_HZ		33280000
#define TV_FREQ_HZ		38400000

/* HTC_DISP_START chris_lu Modify display parameters for different project in CP2 */
#ifdef CONFIG_MACH_CP2DCG
#define DSI_HS_FREQ_HZ 341120000
#elif defined(CONFIG_MACH_CP2DTG)
#define DSI_HS_FREQ_HZ 349440000
#elif defined(CONFIG_MACH_CP2DUG)
#define DSI_HS_FREQ_HZ 349440000
#else
#define DSI_HS_FREQ_HZ 349440000
#endif
/* HTC_DISP_END chris_lu Modify display parameters for different project in CP2 */
#define DSI_LP_FREQ_HZ 19200000

#define MCDE_FB_POST_REG_ERROR -1

/* HTC_DISP_ADD Hank, Copy boot image from hboot. hard-coded hbbot boot image address. */
#define HBOOT_BOOT_IMAGE_ADDR 0x8200000

enum {
	PRIMARY_DISPLAY_ID,
	SECONDARY_DISPLAY_ID,
	FICTIVE_DISPLAY_ID,
	AV8100_DISPLAY_ID,
	MCDE_NR_OF_DISPLAYS
};

static int display_initialized_during_boot;

static int __init startup_graphics_setup(char *str)
{

	if (get_option(&str, &display_initialized_during_boot) != 1)
		display_initialized_during_boot = 0;

	/* disable init LCM again if it was inited by HTC hboot */
	display_initialized_during_boot = 1;

	switch (display_initialized_during_boot) {
	case 1:
		pr_info("Startup graphics support\n");
		break;
	case 0:
	default:
		pr_info("No startup graphics supported\n");
		break;
	};

	return 1;
}
__setup("startup_graphics=", startup_graphics_setup);

static struct mcde_port port0 = {
	.type = MCDE_PORTTYPE_DSI,
	.mode = MCDE_PORTMODE_CMD,
	.pixel_format = MCDE_PORTPIXFMT_DSI_24BPP,
	.ifc = 1,
	.link = 0,
	#ifdef CONFIG_DISPLAY_GENERIC_DSI_PRIMARY_AUTO_SYNC
	.sync_src = MCDE_SYNCSRC_OFF,
	.update_auto_trig = true,
	#else
	.sync_src = MCDE_SYNCSRC_OFF,//HTC_DISP_MOD cheney, workaround for avoid mcde timeout, fix it later
	.frame_trig = MCDE_TRIG_SW,
	#endif
	.phy = {
		.dsi = {
			.virt_id = 0,
			.num_data_lanes = 2,
			.ui = DSI_UNIT_INTERVAL,
			.clk_cont = false,
			.data_lanes_swap = false,
			.host_eot_gen = true,
			.hs_freq = DSI_HS_FREQ_HZ,
			.lp_freq = DSI_LP_FREQ_HZ,
		},
	},
};

struct mcde_display_acx433akm_platform_data acx433akm_display0_pdata = {
	/* PYD-TD board use GPIO170 as reset pin */
	.reset_gpio = 170, /* LCD_RSTz_ID1 */
	.reset_delay = 10,

	/* Use the GPIO 198 and 197 to enable PMIC */
	.lcm_3v = 199,
	.lcm_io_1v8 = 198,
	.power_delay = 10,
	/* ID pin */
	.lcm_id1_im1 = 157,
	.lcm_id0_im1 = 161,
};

struct mcde_display_device acx433akm_display0 = {
	.name = "mcde_disp_acx433akm",
	.id = 0,
	.port = &port0,
	.chnl_id = MCDE_CHNL_A,
	.fifo = MCDE_FIFO_A,
	.default_pixel_format = MCDE_OVLYPIXFMT_RGBA8888, /* mhl_test */
	.native_x_res = 480,
	.native_y_res = 800,
	.physical_width  = 56,
	.physical_height = 94,
	.dev = {
		.platform_data = &acx433akm_display0_pdata,
	},
};

struct mcde_display_device *get_mcde_display_device(void)
{
	return &acx433akm_display0;
}

/*
* This function will create the framebuffer for the display that is registered.
*/
static int display_postregistered_callback(struct notifier_block *nb,
	unsigned long event, void *dev)
{
	struct mcde_display_device *ddev = dev;
	u16 width, height;
	u16 virtual_height;
	struct fb_info *fbi;
#if defined(CONFIG_DISPDEV) || defined(CONFIG_COMPDEV)
	struct mcde_fb *mfb;
#endif

	if (event != MCDE_DSS_EVENT_DISPLAY_REGISTERED)
		return 0;

	mcde_dss_get_native_resolution(ddev, &width, &height);
  /* HTC_DISP_START Alex.y_wang enable Triple buffer */
	if (ddev->id == PRIMARY_DISPLAY_ID)
		virtual_height = height * FB_NUM;
	else
		virtual_height = height * 2;
  /* HTC_DISP_END Alex.y_wang enable Triple buffer */

	/* Create frame buffer */
	fbi = mcde_fb_create(ddev, width, height, width, virtual_height,
				ddev->default_pixel_format, FB_ROTATE_UR);
	if (IS_ERR(fbi)) {
		dev_warn(&ddev->dev,
			"Failed to create fb for display %s\n", ddev->name);
		goto display_postregistered_callback_err;
	} else {
		dev_info(&ddev->dev, "Framebuffer created (%s)\n", ddev->name);
	}

#ifdef CONFIG_DISPDEV
	mfb = to_mcde_fb(fbi);

	/* Create a dispdev overlay for this display */
	if (dispdev_create(ddev, true, mfb->ovlys[0]) < 0) {
		dev_warn(&ddev->dev,
			"Failed to create disp for display %s\n", ddev->name);
		goto display_postregistered_callback_err;
	} else {
		dev_info(&ddev->dev, "Disp dev created for (%s)\n", ddev->name);
	}
#endif

#ifdef CONFIG_COMPDEV
	/* Only create compdev for the main display */
	if (ddev->id == PRIMARY_DISPLAY_ID) {
		bool mcde_rotation = false;

		/* Use mcde rotation for U8500 only */
		if (cpu_is_u8500())
			mcde_rotation = true;

		mfb = to_mcde_fb(fbi);
		/* Create a compdev overlay for this display */
		if (compdev_create(ddev, mfb->ovlys[0], mcde_rotation,
					NULL) < 0) {
			dev_warn(&ddev->dev,
				"Failed to create compdev for display %s\n",
						ddev->name);
			goto display_postregistered_callback_err;
		} else {
			dev_info(&ddev->dev, "compdev created for (%s)\n",
						ddev->name);
		}
	}
#endif

out:
	return 0;

display_postregistered_callback_err:
	return -1;
}

static struct notifier_block display_nb = {
	.notifier_call = display_postregistered_callback,
};

/* HTC_DISP_START Hank, convert rgb565 to rgba8888. For copy boot image from hboot */
typedef struct rgb565 {
  short b:5;
  short g:6;
  short r:5;
} rgb565_t;

typedef struct rgba8888 {
  char b;
  char g;
  char r;
  char a;
} rgba8888_t;

int rgb565_to_rgba8888(const char* src, char* dst, size_t pixel)
{
  struct rgb565  *from;
  struct rgba8888	*to;

  from = (struct rgb565 *) src;
  to   = (struct rgba8888 *) dst;

  int i = 0;
  /* traverse pixel of the row */
  while(i++ < pixel) {
	  to->r = from->r;
	  to->g = from->g;
	  to->b = from->b;
	  /* scale */
	  to->r <<= 3;
	  to->g <<= 2;
	  to->b <<= 3;
	  to->a = 0xff;

	  to--;
	  from--;
  }

  return 0;
}
/* HTC_DISP_END Hank, convert rgb565 to rgba8888. For copy boot image from hboot */


/*
* This function is used to refresh the display (lcd, hdmi, tvout) with black
* when the framebuffer is registered.
* The main display will not be updated if startup graphics is displayed
* from u-boot.
*/
static int framebuffer_postregistered_callback(struct notifier_block *nb,
	unsigned long event, void *data)
{
	int ret = 0;
	struct fb_event *event_data = data;
	struct fb_info *info;
	struct fb_var_screeninfo var;
	struct fb_fix_screeninfo fix;
	struct mcde_fb *mfb;
	u8 *addr;
/* HTC_DISP_START Hank, Copy boot image from hboot */
	u8 *hboot_phys;
	u8 *hboot_fbram;
	u32 hboot_fbsize;
	u8 *cptmp;
/* HTC_DISP_END Hank, Copy boot image from hboot */

	if (event != FB_EVENT_FB_REGISTERED)
		return 0;

	if (!event_data)
		return 0;

	info = event_data->info;
	mfb = to_mcde_fb(info);
	//if (mfb->id == 0 && display_initialized_during_boot)
		//goto out;

	var = info->var;
	fix = info->fix;

/* HTC_DISP_START Hank, Copy boot image from hboot */
	hboot_phys = HBOOT_BOOT_IMAGE_ADDR;
	hboot_fbsize = var.xres * var.yres * 2;

	hboot_fbram = ioremap((unsigned long)hboot_phys, hboot_fbsize);
	addr = ioremap(fix.smem_start, var.yres_virtual * fix.line_length);

	if (addr == NULL || hboot_fbram == NULL) {
		printk(KERN_ERR "fb postreg ioremap failed\n");
		return MCDE_FB_POST_REG_ERROR;
	}

	if ((hboot_phys >= fix.smem_start + var.xres * var.yres * var.bits_per_pixel / 8 * 2) ||
		(hboot_phys + var.xres * var.yres * 2 <= fix.smem_start + var.xres * var.yres * var.bits_per_pixel / 8)) {
		printk("Don't need kmalloc for Image format conversion\n");
		rgb565_to_rgba8888(hboot_fbram + hboot_fbsize - 2,
			addr + var.xres * var.yres * var.bits_per_pixel / 8 * 2 - 4, var.xres * var.yres);
	} else {
		printk("Need kmalloc for Image format conversion\n");
		cptmp = kmalloc(hboot_fbsize, GFP_KERNEL);
		if (cptmp == NULL) {
			printk(KERN_ERR "fb cptmp kmalloc failed\n");
			return MCDE_FB_POST_REG_ERROR;
		}
		memcpy(cptmp, hboot_fbram, hboot_fbsize);
		rgb565_to_rgba8888(cptmp + hboot_fbsize - 2,
			addr + var.xres * var.yres * var.bits_per_pixel / 8 * 2 - 4, var.xres * var.yres);
		kfree(cptmp);
	}
	iounmap(addr);
	iounmap(hboot_fbram);
/* HTC_DISP_END Hank, Copy boot image from hboot */

	var.yoffset = var.yoffset ? 0 : var.yres;
	if (info->fbops->fb_pan_display)
		ret = info->fbops->fb_pan_display(&var, info);
out:
	return ret;
}

static struct notifier_block framebuffer_nb = {
	.notifier_call = framebuffer_postregistered_callback,
};

static int __init init_display_devices(void)
{
	int ret;

	if (cp2_get_board_revision >= 1) {
		port0.mode = MCDE_PORTMODE_VID;
		port0.ifc = 0;
		port0.sync_src = MCDE_SYNCSRC_OFF;
		port0.update_auto_trig = true;
		port0.frame_trig = MCDE_TRIG_HW;
		port0.phy.dsi.vid_wakeup_time = 120;
		/* use burst mode here so that we can send DSI command */
		port0.phy.dsi.vid_mode = BURST_MODE_WITH_SYNC_EVENT;
	}
	
	ret = fb_register_client(&framebuffer_nb);
	if (ret)
		pr_warning("Failed to register framebuffer notifier\n");

	ret = mcde_dss_register_notifier(&display_nb);
	if (ret)
		pr_warning("Failed to register dss notifier\n");

	/* Set powermode to STANDBY if startup graphics is executed */
	if (display_initialized_during_boot) {
		acx433akm_display0.power_mode = MCDE_DISPLAY_PM_STANDBY;
		printk("[DISP] set power mode to STANBY\n");
	}

	/* Initialize all needed clocks*/
	if (!display_initialized_during_boot) {
		struct clk *clk_dsi_pll;
		struct clk *clk_hdmi;
		struct clk *clk_tv;

		printk("[DISP] Initialize all needed clocks\n");
		/*
		 * The TV CLK is used as parent for the
		 * DSI LP clock.
		 */
		clk_tv = clk_get(&ux500_mcde_device.dev, "tv");
		if (TV_FREQ_HZ != clk_round_rate(clk_tv, TV_FREQ_HZ))
			pr_warning("%s: TV_CLK freq differs %ld\n", __func__,
					clk_round_rate(clk_tv, TV_FREQ_HZ));
		clk_set_rate(clk_tv, TV_FREQ_HZ);
		clk_put(clk_tv);

		/*
		 * The HDMI CLK is used as parent for the
		 * DSI HS clock.
		 */
		clk_hdmi = clk_get(&ux500_mcde_device.dev, "hdmi");
		if (HDMI_FREQ_HZ != clk_round_rate(clk_hdmi, HDMI_FREQ_HZ))
			pr_warning("%s: HDMI freq differs %ld\n", __func__,
					clk_round_rate(clk_hdmi, HDMI_FREQ_HZ));
		clk_set_rate(clk_hdmi, HDMI_FREQ_HZ);
		clk_put(clk_hdmi);

		/*
		 * The DSI PLL CLK is used as DSI PLL for direct freq for
		 * link 2. Link 0/1 is then divided with 1/2/4 from this freq.
		 */
		clk_dsi_pll = clk_get(&ux500_mcde_device.dev, "dsihs2");
		printk("[DISP] DSI_PLL_FREQ_HZ=%d, clk_dsi_pll=%d\n", DSI_PLL_FREQ_HZ, clk_round_rate(clk_dsi_pll, DSI_PLL_FREQ_HZ));
		if (DSI_PLL_FREQ_HZ != clk_round_rate(clk_dsi_pll,
							DSI_PLL_FREQ_HZ))
			pr_warning("%s: DSI_PLL freq differs %ld\n", __func__,
				clk_round_rate(clk_dsi_pll, DSI_PLL_FREQ_HZ));
		clk_set_rate(clk_dsi_pll, DSI_PLL_FREQ_HZ);
		clk_put(clk_dsi_pll);
	}

	ret = mcde_display_device_register(&acx433akm_display0);

	if (ret)
		pr_warning("Failed to register generic display device 0\n");

       printk("[DISP] board-cp2dcg-mcde.c : init_display_devices() done, ret=%d\n", ret);
	return ret;
}
module_init(init_display_devices);
