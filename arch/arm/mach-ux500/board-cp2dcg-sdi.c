/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * Author: Hanumath Prasad <hanumath.prasad@stericsson.com>
 * License terms: GNU General Public License (GPL) version 2
 */

#include <linux/kernel.h>
#include <linux/gpio.h>
#include <linux/amba/bus.h>
#include <linux/amba/mmci.h>
#include <linux/mmc/host.h>
#include <linux/mmc/card.h>  //HTC_WIFI
#include <linux/platform_device.h>
#include <linux/delay.h>

#include <asm/mach-types.h>
#include <plat/gpio-nomadik.h>
#include <plat/ste_dma40.h>
#include <mach/devices.h>
#include <mach/hardware.h>
#include <mach/ste-dma40-db8500.h>

#include <mach/board_htc.h>
#include "devices-db8500.h"
#include "board-cp2dtg.h"
#include "pins-db8500.h"
#include "pins.h"


/*
 * SDI 0 (MicroSD slot)
 */

/* GPIO pins used by the sdi0 level shifter */
/* to eliminate the the compile warnings.
static int sdi0_en = GPIO_SDMMC_EN;
static int sdi0_vsel = GPIO_SDMMC_1V8_3V_SEL;
*/
extern void pincfg_sd_suspend(void);
extern void pincfg_sd_resume(void);
static int cp2dcg_sdi0_ios_handler(struct device *dev, struct mmc_ios *ios,
									enum rpm_status pm)
{
	int ret = 0;
	static int power_mode = -1;

	if (power_mode == ios->power_mode)
		return 0;

	switch (ios->power_mode) {
	case MMC_POWER_UP:
		break;
	case MMC_POWER_ON:
		/*
		 * Level shifter voltage should depend on vdd to when deciding
		 * on either 1.8V or 2.9V. Once the decision has been made the
		 * level shifter must be disabled and re-enabled with a changed
		 * select signal in order to switch the voltage. Since there is
		 * no framework support yet for indicating 1.8V in vdd, use the
		 * default 2.9V.
		 */
		ret = gpio_request(GPIO_SDMMC_1V8_3V_SEL, "SDMMC_1V8_3V_SEL enable");
		if (!ret){
			pr_info("[SD]%s 3V_SEL enable\n", __func__ );
			gpio_direction_output(GPIO_SDMMC_1V8_3V_SEL, 1);
			udelay(1000);
		}
		else
			pr_err( "[SD]%s GPIO_SDMMC_1V8_3V_SEL enable failed, %d\n", __func__, ret);

		gpio_free(GPIO_SDMMC_1V8_3V_SEL);

		ret = gpio_request(GPIO_SDMMC_EN, "level shift enable");
		if (!ret) {
			pr_info("[SD]%s level shift enable\n", __func__ );
			gpio_direction_output(GPIO_SDMMC_EN, 1);
			udelay(1000);
		} else
			pr_err( "[SD]%s level shift enable failed %d\n", __func__ , ret);

		gpio_free(GPIO_SDMMC_EN);

		pincfg_sd_resume();
		break;
	case MMC_POWER_OFF:
		pincfg_sd_suspend();
		ret = gpio_request(GPIO_SDMMC_EN, "level shift disable");
		if (!ret) {
			pr_info("[SD]%s level shift disable\n", __func__ );
			gpio_direction_output(GPIO_SDMMC_EN, 0);
			udelay(1000);
		} else
			pr_err("[SD]%s level shift disable failed\n", __func__);

		gpio_free(GPIO_SDMMC_EN);

		ret = gpio_request(GPIO_SDMMC_1V8_3V_SEL, "SDMMC_1V8_3V_SEL enable");
		if (!ret) {
			pr_info("[SD]%s 3V_SEL disable\n", __func__ );
			gpio_direction_output(GPIO_SDMMC_1V8_3V_SEL, 0);
			udelay(1000);
		}
		else
			pr_err( "[SD]%s GPIO_SDMMC_1V8_3V_SEL enable failed, %d\n", __func__, ret);

		gpio_free(GPIO_SDMMC_1V8_3V_SEL);
		break;
	}

	power_mode = ios->power_mode;

	return 0;
}

#ifdef CONFIG_STE_DMA40
struct stedma40_chan_cfg cp2dcg_sdi0_dma_cfg_rx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_PERIPH_TO_MEM,
	.src_dev_type = DB8500_DMA_DEV1_SD_MMC0_RX,
	.dst_dev_type = STEDMA40_DEV_DST_MEMORY,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
	.use_fixed_channel = true,
	.phy_channel = 0,
};

static struct stedma40_chan_cfg cp2dcg_sdi0_dma_cfg_tx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_MEM_TO_PERIPH,
	.src_dev_type = STEDMA40_DEV_SRC_MEMORY,
	.dst_dev_type = DB8500_DMA_DEV1_SD_MMC0_TX,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
	.use_fixed_channel = true,
	.phy_channel = 0,
};
#endif


static void modem_sdi0_configure(void)
{
	int ret = 0;

	/* pin 23-28, 4-bit MicroSD */
	nmk_config_pin(GPIO23_STMMOD_CLK, false);
	nmk_config_pin(GPIO24_UARTMOD_RXD, false);
	nmk_config_pin(GPIO25_STMMOD_DAT0, false);
	nmk_config_pin(GPIO26_STMMOD_DAT1, false);
	nmk_config_pin(GPIO27_STMMOD_DAT2, false);
	nmk_config_pin(GPIO28_STMMOD_DAT3, false);

	nmk_config_pin(GPIO18_GPIO | PIN_OUTPUT_LOW, false);
	nmk_config_pin(GPIO19_GPIO | PIN_OUTPUT_HIGH, false);
	nmk_config_pin(GPIO20_GPIO | PIN_OUTPUT_HIGH, false);
	/* pin 21 intentionally not included */
	nmk_config_pin(GPIO22_GPIO | PIN_INPUT_NOPULL, false);

	ret = gpio_request(GPIO200_GPIO, "level shift enable");
	if (!ret)
		gpio_direction_output(GPIO200_GPIO, 1);
	else
		printk(KERN_ERR "level shift enable failed\n");

	gpio_free(GPIO200_GPIO);

	return ;
}
static unsigned int cp2_SDCard_slot_type = MMC_TYPE_SD;
static struct mmci_platform_data cp2dcg_sdi0_data = {
	.ios_handler	= cp2dcg_sdi0_ios_handler,
	.ocr_mask	= MMC_VDD_29_30,
	.f_max		= 50000000,
	.capabilities	= MMC_CAP_4_BIT_DATA |
				MMC_CAP_SD_HIGHSPEED |
				MMC_CAP_MMC_HIGHSPEED,/* |
				MMC_CAP_UHS_SDR12 |
				MMC_CAP_UHS_SDR25,*/
	.capabilities2	= MMC_CAP2_DETECT_ON_ERR,
	.gpio_cd	= GPIO197_GPIO,
	.gpio_wp	= -1,
	.cd_invert	= 1,

	.sigdir		= MCI_ST_FBCLKEN |
				MCI_ST_CMDDIREN |
				MCI_ST_DATA0DIREN |
				MCI_ST_DATA2DIREN,
	.slot_type	= &cp2_SDCard_slot_type,
	.levelshifter = TRUE,
#ifdef CONFIG_STE_DMA40
	.dma_filter	= stedma40_filter,
	.dma_rx_param	= &cp2dcg_sdi0_dma_cfg_rx,
	.dma_tx_param	= &cp2dcg_sdi0_dma_cfg_tx,
#endif

};

/*
 * SDI1 (SDIO WLAN)
 */
//HTC_WIFI_START
#define CP2_WIFI_PMENA_GPIO  226
#define CP2_WIFI_IRQ_GPIO    156

static pin_cfg_t cp2_pins_sdio_power_on_wifi[] = {
	GPIO226_GPIO | PIN_OUTPUT_HIGH,      /* WIFI_ENABLE */
	GPIO156_GPIO | PIN_INPUT_PULLDOWN,   /* WIFI_IRQ */
	GPIO208_MC1_CLK,                     /* WIFI_SD_CLK */
	GPIO210_MC1_CMD         | PIN_INPUT_PULLUP,     /* WIFI_SD_CMD */
	GPIO211_MC1_DAT0        | PIN_INPUT_PULLUP,     /* WIFI_SD_D0 */
	GPIO212_MC1_DAT1        | PIN_INPUT_PULLUP,     /* WIFI_SD_D1 */
	GPIO213_MC1_DAT2        | PIN_INPUT_PULLUP,     /* WIFI_SD_D2 */
	GPIO214_MC1_DAT3        | PIN_INPUT_PULLUP,     /* WIFI_SD_D3 */
};

static pin_cfg_t cp2_pins_sdio_power_off_wifi[] = {
	GPIO226_GPIO | PIN_OUTPUT_LOW,       /* WIFI_ENABLE */
	GPIO156_GPIO | PIN_INPUT_PULLDOWN,   /* WIFI_IRQ */
	GPIO208_GPIO | PIN_OUTPUT_LOW,       /* WIFI_SD_CLK */
	GPIO210_GPIO | PIN_OUTPUT_LOW,     /* WIFI_SD_CMD */
	GPIO211_GPIO | PIN_OUTPUT_LOW,     /* WIFI_SD0 */
	GPIO212_GPIO | PIN_OUTPUT_LOW,     /* WIFI_SD1 */
	GPIO213_GPIO | PIN_OUTPUT_LOW,     /* WIFI_SD2 */
	GPIO214_GPIO | PIN_OUTPUT_LOW,     /* WIFI_SD3 */
};

/* BCM4329 returns wrong sdio_vsn(1) when we read cccr,
 * we use predefined value (sdio_vsn=2) here to initial sdio driver well
 */
static struct embedded_sdio_data cp2_wifi_emb_data = {
	.cccr   = {
		.sdio_vsn       = 2,
		.multi_block    = 1,
		.low_speed      = 0,
		.wide_bus       = 0,
		.high_power     = 1,
		.high_speed     = 1,
	}
};

static void (*wifi_status_cb)(int card_present, void *dev_id);
static void *wifi_status_cb_devid;

static int
cp2_wifi_status_register(void (*callback)(int card_present, void *dev_id),
		void *dev_id)
{
	if (wifi_status_cb)
		return -EAGAIN;

	wifi_status_cb = callback;
	wifi_status_cb_devid = dev_id;
	return 0;
}
static int cp2_wifi_cd;      /* WiFi virtual 'card detect' status */

static unsigned int cp2_wifi_status(struct device *dev)
{
	return cp2_wifi_cd;
}

int cp2_wifi_set_carddetect(int val)
{
	printk(KERN_INFO "%s: %d\n", __func__, val);
	cp2_wifi_cd = val;
	if (wifi_status_cb)
		wifi_status_cb(val, wifi_status_cb_devid);
	else
		printk(KERN_WARNING "%s: Nobody to notify\n", __func__);
	return 0;
}
EXPORT_SYMBOL(cp2_wifi_set_carddetect);

int cp2_wifi_power(int on)
{
	printk(KERN_INFO "%s: %d\n", __func__, on);

	if (on)
		nmk_config_pins(cp2_pins_sdio_power_on_wifi, ARRAY_SIZE(cp2_pins_sdio_power_on_wifi));
	else
		nmk_config_pins(cp2_pins_sdio_power_off_wifi, ARRAY_SIZE(cp2_pins_sdio_power_off_wifi));

	mdelay(1); /* Delay 1 ms, Recommand by Hardware */
	gpio_set_value(CP2_WIFI_PMENA_GPIO, on); /* WIFI_SHUTDOWN */

	mdelay(120);
	return 0;
}
EXPORT_SYMBOL(cp2_wifi_power);

int cp2_wifi_reset(int on)
{
	printk(KERN_INFO "%s: do nothing\n", __func__);
	return 0;
}
//HTC_WIFI_END

#ifdef CONFIG_STE_DMA40
static struct stedma40_chan_cfg sdi1_dma_cfg_rx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_PERIPH_TO_MEM,
	.src_dev_type = DB8500_DMA_DEV32_SD_MM1_RX,
	.dst_dev_type = STEDMA40_DEV_DST_MEMORY,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};

static struct stedma40_chan_cfg sdi1_dma_cfg_tx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_MEM_TO_PERIPH,
	.src_dev_type = STEDMA40_DEV_SRC_MEMORY,
	.dst_dev_type = DB8500_DMA_DEV32_SD_MM1_TX,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};
#endif

//HTC_WIFI_START
static unsigned int cp2_wifislot_type = MMC_TYPE_SDIO_WIFI;
//HTC_WIFI_END
static struct mmci_platform_data cp2dcg_sdi1_data = {
	.ocr_mask	= MMC_VDD_28_29,  //HTC_WIFI
	.f_max		= 50000000,
	.capabilities	= MMC_CAP_4_BIT_DATA | MMC_CAP_SD_HIGHSPEED,
	.gpio_cd	= -1,
	.gpio_wp	= -1,
#ifdef CONFIG_STE_DMA40
	.dma_filter	= stedma40_filter,
	.dma_rx_param	= &sdi1_dma_cfg_rx,
	.dma_tx_param	= &sdi1_dma_cfg_tx,
#endif
//HTC_WIFI_START
	.status                 = cp2_wifi_status,
	.register_status_notify = cp2_wifi_status_register,
	.embedded_sdio          = &cp2_wifi_emb_data,
	.slot_type	= &cp2_wifislot_type,
//HTC_WIFI_END
};

#if 0  //[HTC_REMOVE_FOR_STABILITY]
static void sdi0_sdi1_configure(void)
{
	int ret;
	u32 periphid = 0;


	ret = gpio_request(sdi0_en, "level shifter enable");
	if (!ret)
		ret = gpio_request(sdi0_vsel,
				   "level shifter 1v8-3v select");

	if (ret) {
		pr_warning("unable to config sdi0 gpios for level shifter.\n");
		return;
	}

	/* Select the default 2.9V and enable level shifter */
	gpio_direction_output(sdi0_vsel, 0);
	gpio_direction_output(sdi0_en, 1);


	db8500_add_sdi0(&cp2dcg_sdi0_data, periphid);
	db8500_add_sdi1(&cp2dcg_sdi1_data, periphid);
}

void cp2dcg_sdi_tc35892_init(void)
{
	cp2dcg_sdi0_data.gpio_cd = GPIO_SDMMC_CD;
	sdi0_en = GPIO_SDMMC_EN;
	sdi0_vsel = GPIO_SDMMC_1V8_3V_SEL;
	sdi0_sdi1_configure();
}
#endif //[HTC_REMOVE_FOR_STABILITY]

/*
 * SDI 2 (POP eMMC, not on DB8500ed)
 */

#ifdef CONFIG_STE_DMA40
struct stedma40_chan_cfg cp2dcg_sdi2_dma_cfg_rx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_PERIPH_TO_MEM,
	.src_dev_type =  DB8500_DMA_DEV28_SD_MM2_RX,
	.dst_dev_type = STEDMA40_DEV_DST_MEMORY,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};

static struct stedma40_chan_cfg cp2dcg_sdi2_dma_cfg_tx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_MEM_TO_PERIPH,
	.src_dev_type = STEDMA40_DEV_SRC_MEMORY,
	.dst_dev_type = DB8500_DMA_DEV28_SD_MM2_TX,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};
#endif

static unsigned int cp2_MMC_slot_type = MMC_TYPE_MMC;
static struct mmci_platform_data cp2dcg_sdi2_data = {
	.ocr_mask	= MMC_VDD_165_195,
	.f_max		= 50000000,
	.capabilities	= MMC_CAP_4_BIT_DATA |
				MMC_CAP_8_BIT_DATA |
				MMC_CAP_MMC_HIGHSPEED |
				MMC_CAP_ERASE |
				MMC_CAP_CMD23,
	.capabilities2	= MMC_CAP2_NO_SLEEP_CMD,
	.gpio_cd	= -1,
	.gpio_wp	= -1,
	.slot_type	= &cp2_MMC_slot_type,

#ifdef CONFIG_STE_DMA40
	.dma_filter	= stedma40_filter,
	.dma_rx_param	= &cp2dcg_sdi2_dma_cfg_rx,
	.dma_tx_param	= &cp2dcg_sdi2_dma_cfg_tx,
#endif
};

/*
 * SDI 3 SDIO CBP
 */
#ifdef CONFIG_STE_DMA40
static struct stedma40_chan_cfg cp2dcg_sdi3_dma_cfg_rx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_PERIPH_TO_MEM,
	.src_dev_type = DB8500_DMA_DEV41_SD_MM3_RX,
	.dst_dev_type = STEDMA40_DEV_DST_MEMORY,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};

static struct stedma40_chan_cfg cp2dcg_sdi3_dma_cfg_tx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_MEM_TO_PERIPH,
	.src_dev_type = STEDMA40_DEV_SRC_MEMORY,
	.dst_dev_type = DB8500_DMA_DEV41_SD_MM3_TX,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};
#endif

static unsigned int cp2_cbpslot_type = MMC_TYPE_SDIO_CBP;

static struct mmci_platform_data cp2dcg_sdi3_data = {
	.ocr_mask = MMC_VDD_29_30,
	.f_max = 50000000,
	.capabilities = MMC_CAP_4_BIT_DATA |
				MMC_CAP_SD_HIGHSPEED |
				MMC_CAP_SDIO_IRQ,
	.gpio_cd = -1,
	.gpio_wp = -1,
	.sigdir = MCI_ST_FBCLKEN,

#ifdef CONFIG_STE_DMA40
	.dma_filter = stedma40_filter,
	.dma_rx_param = &cp2dcg_sdi3_dma_cfg_rx,
	.dma_tx_param = &cp2dcg_sdi3_dma_cfg_tx,
#endif
	.slot_type	= &cp2_cbpslot_type,
};

/*
 * SDI 4 (on-board eMMC)
 */
/* to eliminate the the compile warnings.
#ifdef CONFIG_STE_DMA40
struct stedma40_chan_cfg cp2dcg_sdi4_dma_cfg_rx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_PERIPH_TO_MEM,
	.src_dev_type =  DB8500_DMA_DEV42_SD_MM4_RX,
	.dst_dev_type = STEDMA40_DEV_DST_MEMORY,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};

static struct stedma40_chan_cfg cp2dcg_sdi4_dma_cfg_tx = {
	.mode = STEDMA40_MODE_LOGICAL,
	.dir = STEDMA40_MEM_TO_PERIPH,
	.src_dev_type = STEDMA40_DEV_SRC_MEMORY,
	.dst_dev_type = DB8500_DMA_DEV42_SD_MM4_TX,
	.src_info.data_width = STEDMA40_WORD_WIDTH,
	.dst_info.data_width = STEDMA40_WORD_WIDTH,
};
#endif

static struct mmci_platform_data cp2dcg_sdi4_data = {
	.f_max		= 50000000,
	.capabilities	= MMC_CAP_4_BIT_DATA |
				MMC_CAP_8_BIT_DATA |
				MMC_CAP_MMC_HIGHSPEED |
				MMC_CAP_CMD23,
	.gpio_cd	= -1,
	.gpio_wp	= -1,

#ifdef CONFIG_STE_DMA40
	.dma_filter	= stedma40_filter,
	.dma_rx_param	= &cp2dcg_sdi4_dma_cfg_rx,
	.dma_tx_param	= &cp2dcg_sdi4_dma_cfg_tx,
#endif

};
*/
void __init cp2dcg_sdi_init(void)
{
	/* v2 has a new version of this block that need to be forced */
	u32 periphid = 0x10480180;

	db8500_add_sdi2(&cp2dcg_sdi2_data, periphid);/*EMMC*/

	if (!modem_own_sd_card()) {

		db8500_add_sdi0(&cp2dcg_sdi0_data, periphid);
	} else {
		/* If SD-card is used by modem, don't load SD driver */
		printk(KERN_INFO "SD-card interface is used by modem!\n");
		modem_sdi0_configure();
	}

	db8500_add_sdi1(&cp2dcg_sdi1_data, periphid);/*SDIO WLAN*/

	db8500_add_sdi3(&cp2dcg_sdi3_data, periphid);/*SDIO CBP*/
	/*
	 * On boards with the TC35892 GPIO expander, sdi0 and sdi1 will finally
	 * be added when the TC35892 initializes and calls
	 * cp2dcg_sdi_tc35892_init() above.
	 */
}
