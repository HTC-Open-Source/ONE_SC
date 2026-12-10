/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * License terms: GNU General Public License (GPL) version 2
 */

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/gpio.h>
#include <linux/io.h>
#include <linux/string.h>
#ifdef	CONFIG_TOUCHSCREEN_SYNAPTICS_3200
#include <linux/synaptics_i2c_rmi.h>
#endif
#ifdef CONFIG_TOUCHSCREEN_ATMEL
#include <linux/atmel_qt602240.h>
#endif
#ifdef CONFIG_TOUCHSCREEN_HIMAX
#include <linux/himax8526a.h>
#endif

#include <asm/mach-types.h>
#include <plat/pincfg.h>
#include <plat/gpio-nomadik.h>
#include <linux/mfd/abx500/ab8500-gpio.h>

#include <mach/hardware.h>
#include <mach/suspend.h>
#include <mach/board_htc.h>
#include <linux/module.h> /*HTC_KER_ADD Azhe_Liu, fix EXPORT_SYMBOL() warning*/
#include "pins-db8500.h"
#include "pins.h"

#include "board-pins-sleep-force.h"

enum custom_pin_cfg_t {
	PINS_FOR_DEFAULT,
	PINS_FOR_U9500,
};

static enum custom_pin_cfg_t pinsfor;

static pin_cfg_t cp2_pins_common[] = {

	/* pin 0-1 GPS */
	GPIO0_GPIO | PIN_OUTPUT_LOW,	/* GPS_UART_CTS, I(PU) */
	GPIO1_GPIO | PIN_OUTPUT_LOW,	/* GPS_UART_RTS, O(H) */

	/* pin 2-3, UART0  */
	GPIO2_U0_RXD    | PIN_INPUT_PULLUP,/* UART0_RXD, I(NP) */
	GPIO3_U0_TXD    | PIN_OUTPUT_HIGH,/* UART0_TXD, O(H) */

	/* pin 4-5, UART1  */
	GPIO4_GPIO | PIN_INPUT_PULLUP,  /* UART1_RXD, I(PU) */
	GPIO5_GPIO | PIN_OUTPUT_HIGH,   /* UART1_TXD, O(H) */

	/* pin 6-7, BT */
	GPIO6_GPIO | PIN_INPUT_PULLUP,  /* BT_CTS#, I(PU) */
	GPIO7_GPIO | PIN_OUTPUT_HIGH,   /* BT_RTS#, O(H) */

	/* pin 8-9, Camera */
	GPIO8_GPIO | PIN_OUTPUT_LOW,    /* CAM_I2C_SDA, O(L) */
	GPIO9_GPIO | PIN_OUTPUT_LOW,    /* CAM_I2C_SCL, O(L) */

	/* pin 10-11, GPS I2C Data */
	GPIO10_I2C2_SDA,  /* I2C2_SDA/GPS_UART_TXD, O(L) */
	GPIO11_I2C2_SCL, /* I2C2_SCL/GPS_UART_RXD, O(L) */

	/* pin 12-15 BT AUDIO Codec I2S BCM4329 */
	GPIO12_MSP0_TXD,    /* AUD_BTPCM_IN, Alt */
	GPIO13_MSP0_TFS,    /* AUD_BTPCM_SYNC, Alt */
	GPIO14_MSP0_TCK,    /* AUD_BTPCM_CLK, Alt */
	GPIO15_MSP0_RXD,    /* AUD_BTPCM_OUT, Alt */

	/* pin 16-17, Touch Window I2C    */
	GPIO16_I2C1_SCL, /* I2C1_SCL */
	GPIO17_I2C1_SDA, /* I2C1_SDA */

	/* pin 18-21, MC0 */
	GPIO18_GPIO | PIN_OUTPUT_LOW,   /* MC0_CMDDIR, O(L) */
	GPIO19_GPIO | PIN_OUTPUT_LOW,   /* MC0_DAT0DIR, O(L) */
	GPIO20_GPIO | PIN_OUTPUT_LOW,   /* MC0_DAT2DIR, O(L) */
	GPIO21_GPIO | PIN_OUTPUT_LOW,   /* MC0_DAT31DIR, O(L) */

	/* pin 22-28, 4-bit MicroSD, see also pin 30 */
	GPIO22_MC0_FBCLK,	/* MC0_FCLK, Alt */
	GPIO23_GPIO | PIN_OUTPUT_LOW,	/* MC0_CLK_0, O(L) */
	GPIO24_GPIO | PIN_OUTPUT_LOW,	/* MC0_CMD, O(L) */
	GPIO25_GPIO | PIN_OUTPUT_LOW,	/* MC0_D0, O(L) */
	GPIO26_GPIO | PIN_OUTPUT_LOW,	/* MC0_D1, O(L) */
	GPIO27_GPIO | PIN_OUTPUT_LOW,	/* MC0_D2, O(L) */
	GPIO28_GPIO | PIN_OUTPUT_LOW,	/* MC0_D3, O(L) */

#if defined(CONFIG_MACH_CP2DTG) || defined(CONFIG_MACH_PROTOTD)
	GPIO29_GPIO | PIN_OUTPUT_LOW,
	GPIO30_GPIO | PIN_OUTPUT_LOW,
	GPIO31_GPIO | PIN_OUTPUT_LOW,
	GPIO32_GPIO | PIN_OUTPUT_LOW,
#else
	/* pin 29-30, PC Debug UART */
	GPIO29_GPIO | PIN_INPUT_PULLUP, /* EXTMOD_UART_RXD, I(PU) */
	GPIO30_GPIO | PIN_OUTPUT_HIGH,  /* EXTMOD_UART_TXD, O(H) */
	/* pin 31, 4-bit MicroSD card detect, see also pin 22-28 */
	GPIO31_GPIO | PIN_INPUT_PULLUP, /* EXTMOD_UART_CTS, I(PU) */

	/* pin 32, TPA2051D3 Amplifier enable, 0: Disable 1: Enable */
	GPIO32_GPIO | PIN_OUTPUT_HIGH,  /* EXTMOD_UART_RTS, O(H) */ /* Always turn on temporary */
#endif

	/* pin 33-36, To AB8500 and TLV320AIC3254 */
	GPIO33_MSP1_TXD,    /* AUD_ABMSP1_TXD, Alt */
	GPIO34_MSP1_TFS,    /* AUD_ABMSP1_TFS, Alt */
	GPIO35_MSP1_TCK,    /* AUD_ABMSP1_TCK, Alt */
	GPIO36_MSP1_RXD,    /* AUD_ABMSP1_RXD, Alt */

	/* pin 37-63 doesn't exist in spec. */

//HTC_RIL_START terry.cr huang: IMC modem porting
#ifdef CONFIG_MACH_CP2DUG
	/* pin 64-67, Reserved for MHL, see also pin 70-87 */
	GPIO64_GPIO | PIN_INPUT_PULLDOWN,	/* EXTMOD_HS_CTRL1, O(L) */
	GPIO65_GPIO | PIN_INPUT_PULLDOWN,	/* EXTMOD_HS_CTRL2, O(L) */
	GPIO66_GPIO | PIN_OUTPUT_LOW,		/* EXTMOD_HS_CTRL3, O(L) */
	GPIO67_GPIO | PIN_INPUT_PULLDOWN,	/* EXTMOD_HS_CTRL4, O(L) */
#else
	/* pin 64-67, Reserved for MHL, see also pin 70-87 */
#ifdef CONFIG_MACH_CP2DCG
	GPIO64_GPIO | PIN_INPUT_NOPULL,   /* EXTMOD_HS_CTRL1, O(L) */
	GPIO65_GPIO | PIN_INPUT_NOPULL,   /* EXTMOD_HS_CTRL2, O(L) */
#else
	GPIO64_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL1, O(L) */
	GPIO65_GPIO | PIN_OUTPUT_LOW,
#endif
	GPIO66_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL3, O(L) */
	GPIO67_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL4, O(L) */
#endif
//HTC_RIL_END terry.cr huang: IMC modem porting

	/* pin 68 LCM */
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO68_LCD_VSI0,    /* LCD_HSYNC, Alt */

	/* pin 69, Pull-high for HV battery one-wire communication. HV BAT: Open-Drain) */
	GPIO69_GPIO | PIN_INPUT_NOPULL, /* MBAT_ID, I(NP) */

	/* pin 70-93 Reserved for MHL Display */
	GPIO70_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL5, O(L) */
	GPIO71_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL6, O(L) */
	GPIO72_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL7, O(L) */
	GPIO73_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL8, O(L) */
	GPIO74_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL9, O(L) */
	GPIO75_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL10, O(L) */
#if defined(CONFIG_MACH_CP2DTG) || defined(CONFIG_MACH_PROTOTD)
	GPIO76_GPIO | PIN_OUTPUT_LOW,   /* TD MDM NC pin */
#else
	GPIO76_GPIO | PIN_INPUT_PULLUP,   /* EXTMOD_HS_CTRL11, O(L) */
#endif
	GPIO77_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_HS_CTRL12, O(L) */
	GPIO78_GPIO | PIN_OUTPUT_LOW,   /* GPS_RESET_N, O(L) */
	GPIO79_GPIO | PIN_OUTPUT_LOW,        /*HTC_KER_MOD Azhe_liu, NC pin */
	/* HTC_KER_MARK_START, Winster @ CP2#U GPIO 80, 81 redefined. */
	/* Redefined in table {cp2_pins_evm} and {cp2_pins_evt_xa}. */
#if 0
	GPIO80_GPIO | PIN_OUTPUT_HIGH,  /* WDT_EN_CLR#, O(H) */
	GPIO81_GPIO | PIN_INPUT_NOPULL, /* CHG_WDT_EN, I(NP) */
#endif /* 0 */
#if defined(CONFIG_MACH_CP2DTG) || defined(CONFIG_MACH_PROTOTD)
	GPIO80_GPIO | PIN_OUTPUT_LOW,
	GPIO81_GPIO | PIN_OUTPUT_LOW,
#endif
	/* HTC_KER_MARK_END, Winster @ CP2#U GPIO 80, 81 redefined. */
	GPIO82_GPIO | PIN_OUTPUT_LOW,   /* BT_RESET#, O(L) */
	GPIO83_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_PWRON, O(L) */
	GPIO84_GPIO | PIN_OUTPUT_LOW,   /* EXTMOD_RESET#, O(L) */
	GPIO85_GPIO | PIN_OUTPUT_LOW,  /* MDM_DEBUG_SEL, O(L) => AP */
	GPIO86_GPIO | PIN_INPUT_PULLDOWN, /* GPS_HOST_REQ, I(PD) */
	GPIO87_GPIO | PIN_OUTPUT_LOW,   /* GPS_ON_OFF, O(L) */
	GPIO88_GPIO | PIN_OUTPUT_LOW,   /* LED_DRV_EN, O(L) */
	GPIO89_GPIO | PIN_OUTPUT_LOW,   /* NC(LED_DRV_TRIG), O(L) */
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO90_GPIO | PIN_INPUT_PULLDOWN,   /* LCD_D20, I(PD) */
	GPIO91_GPIO | PIN_OUTPUT_LOW,   /* DEBUG_UART_SEL, O(L) */
	GPIO92_GPIO | PIN_OUTPUT_LOW,   /* BT_SHUTDOWN#, O(L) */
	GPIO93_GPIO | PIN_INPUT_PULLUP, /* SIM_CD#, I(PU) */

	/* pin 94-95, NC */
/* HTC_KER_MARK_START, Winster @GPIO definitions for EVM & EVT_XA. */
/* Re-define GPIO94 to different value for EVM & EVT_XA */
#if 0
#ifdef CONFIG_REWORKED_EVM	//HTC_CAM_START chuck
	GPIO94_GPIO | PIN_INPUT_NOPULL,   /* CAM_PD, O(L) */ //Add it for reworked EVM => change CAM_PD from 94 to 81	
#else	
	GPIO94_GPIO | PIN_OUTPUT_LOW,   // Add itfor non-reworked EVM
#endif	//HTC_CAM_END
#endif /* 0 */
/* HTC_KER_MARK_END, Winster @GPIO definitions for EVM & EVT_XA. */
	GPIO95_GPIO | PIN_INPUT_NOPULL, /* AUD_REMO_PRES#, I(NP) */

	/* pin 96 Battery IN detect */
	GPIO96_GPIO | PIN_INPUT_NOPULL, /* MBAT_IN, I(NP) */

	/* pin #97, NC */
	GPIO97_GPIO | PIN_INPUT_PULLUP,   /* BAT_ALRT, I(PU) */

	/*  pin 128-138 eMMC on-board */
	GPIO128_MC2_CLKA,	/* EMMC_CLK, Alt */
	GPIO129_MC2_CMD,	/* EMMC_CMD, Alt */
	GPIO130_GPIO | PIN_OUTPUT_HIGH, /* EMMC_RST#, O(H) */
	GPIO131_MC2_DAT0,	/* EMMC_D0, Alt */
	GPIO132_MC2_DAT1,	/* EMMC_D1, Alt */
	GPIO133_MC2_DAT2,	/* EMMC_D2, Alt */
	GPIO134_MC2_DAT3,	/* EMMC_D3, Alt */
	GPIO135_MC2_DAT4,	/* EMMC_D4, Alt */
	GPIO136_MC2_DAT5,	/* EMMC_D5, Alt */
	GPIO137_MC2_DAT6,	/* EMMC_D6, Alt */
	GPIO138_MC2_DAT7,	/* EMMC_D7, Alt */

	/* pin 139-142 Audio, TLV320AIC3254 */
	GPIO139_GPIO | PIN_OUTPUT_LOW,  /* EXTMOD_SPI_DI, O(L) */
	GPIO140_GPIO | PIN_OUTPUT_LOW,  /* EXTMOD_SPI_DO, O(L) */
	GPIO141_GPIO | PIN_OUTPUT_LOW,  /* EXTMOD_SPI_CLK, O(L) */
	GPIO142_GPIO | PIN_OUTPUT_LOW,  /* EXTMOD_SPI_CS#, O(L) */

	/* pin 143-146 SSP0 to AB8500 */
	GPIO143_SSP0_CLK,   /* SSP0_CLK, Alt */
	GPIO144_SSP0_FRM,   /* SSP0_FRM, Alt */
	GPIO145_SSP0_RXD,   /* SSP0_RXD, Alt */
	GPIO146_SSP0_TXD,   /* SSP0_TXD, Alt */

	/* pin 147-148 I2C0  Generic I2C Clock */
	GPIO147_I2C0_SCL,   /* I2C0_SCL, Alt */
	GPIO148_I2C0_SDA,   /* I2C0_SDA, Alt */

	/* pin 149-150, Camera/flash */
	/* Main Cam(8M) Power down */
	GPIO149_GPIO | PIN_OUTPUT_LOW,      /* LP3923_PWRON#, O(L) */
	/* Enable the flash, Active :H */
	GPIO150_GPIO | PIN_OUTPUT_LOW,      /* FLASH_EN, O(L) */

	/* pin 151, NC */
	GPIO151_GPIO | PIN_OUTPUT_LOW,      /* BT_WAKE, O(L) */

	/* pin 152 Flash torsh */
	/* FLASH Torch Enable, Active :H */
	GPIO152_GPIO | PIN_OUTPUT_LOW,      /* TORCH_FLASH#, O(L) */

	/* pin 153 NC */
	GPIO153_GPIO | PIN_INPUT_NOPULL,    /* NFC_PWR_REQ, I(NP) */

	/* pin 154 NFC Download code setting GPIO H : enable download mode L : Normal boot mode */
	GPIO154_GPIO | PIN_OUTPUT_LOW,      /* NFC_WAKE (NC), O(L) */

	/* pin 155 Wifi Enable, Active :H */
	GPIO155_GPIO | PIN_OUTPUT_LOW,      /* UP_INT#, O(L) */

	/* pin 156 Wlan IRQ */
	GPIO156_GPIO | PIN_INPUT_PULLDOWN,    /* WW_IRQ, I(PD) */

	/* pin 157, Display ID LCD_ID detect, bit1, see also pin 20 and 170 */
	/*HTC_DISP_MOD Luke, need set ID0,1 no_pull gpio for PROTO_TD LCD panel detect*/
#if defined(CONFIG_MACH_PROTOTD)
	GPIO157_GPIO | PIN_INPUT_NOPULL,    /* LCD_ID1, I(PU) */
#else
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO157_GPIO | PIN_INPUT_PULLUP,    /* LCD_ID1, I(PU) */
#endif

	/* pin 158 for REGION_ID */
	GPIO158_GPIO | PIN_INPUT_PULLUP,    /* REGION_ID, I(PU) */

	/* pin 159 G-sensor Interrupt */
	GPIO159_GPIO | PIN_INPUT_PULLDOWN,    /* G_INT, I(PD) */

	/* pin 160, Reserved for USB_MHL_SW */
	GPIO160_GPIO | PIN_INPUT_PULLUP,    /* END_BTN#, I(PU) */

	/* pin 161 LCD_ID0 */
	/*HTC_DISP_MOD Luke, need set ID0,1 no_pull gpio for PROTO_TD LCD panel detect*/
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
#if defined(CONFIG_MACH_PROTOTD)
	GPIO161_GPIO | PIN_INPUT_NOPULL,    /* LCD_ID0, I(PU) */
#else
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO161_GPIO | PIN_INPUT_PULLUP,    /* LCD_ID0, I(PU) */
#endif
	/* pin 162 NFC interrupt Active : H */
	GPIO162_GPIO | PIN_OUTPUT_LOW,      /* NFC_I2C_REQ (NC), O(L) */ /* HTC_KER_MOD, Winster @CP2_U does not support NFC. */

	/* pin 163 MHL IRQ, Active :L*/
	GPIO163_GPIO | PIN_INPUT_NOPULL,    /* USB_ID_CPU, I(NP) */

	/* pin 164 CAM_ID */
	GPIO164_GPIO | PIN_OUTPUT_LOW,  /* CAM_ID, I(PD) */ //HTC_CAM_MOD chuck meet the power consumption

	/* pin 165, NFC Chip power enable H: Disable NFC chip L: Enable NFC chip */
	GPIO165_GPIO | PIN_OUTPUT_LOW,      /* NFC_REG_PU (NC), O(L) */

	/* pin 166 Reserved for MHL_RST */
	GPIO166_GPIO | PIN_INPUT_PULLUP,    /* VOL_UP_BTN#, I(PU) */

	/* pin 167 P-sensor Interrupt */
	GPIO167_GPIO | PIN_INPUT_PULLUP,    /* PS_INT#, I(PU) */

	/* pin 168 Compass Interrupt */
	GPIO168_GPIO | PIN_INPUT_PULLUP,    /* VOL_DN_BTN#, I(PU) */

	/* pin169 UART Wake for CG2900, Active :H */
	GPIO169_GPIO | PIN_INPUT_NOPULL,    /* RAW_INTR0, I(NP) */

	/*
	 * pin 170 LCM Reset/LCM ID, bit1, only once
	 * See also pin 20 and 157
	* Will/should switch to PIN_INPUT_NOPULL after release of reset (?)
	*/
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO170_GPIO | PIN_OUTPUT_LOW,      /* LCD_RST#, O(L) */

	/* pin 171 Reset CG2900, Active :L */
	GPIO171_GPIO | PIN_INPUT_NOPULL,    /* RAW_INTR1, I(NP) */

	/* pin 172 - 191 doesn't exist */

	/* pin 192, NC */
	GPIO192_GPIO | PIN_OUTPUT_LOW,      /* AUD_REMO_TX_OE#, O(L) */

	/* pin 193-196 Reserved for Audio_MM_I2S */
	GPIO193_MSP2_TXD,   /* AUD_MM_I2S_TXD, Alt */
	GPIO194_MSP2_TCK,   /* AUD_MM_I2S_TCK, Alt */
	GPIO195_MSP2_TFS,   /* AUD_MM_I2S_TFS, Alt */
	GPIO196_MSP2_RXD,   /* AUD_MM_I2S_RXD, Alt */

	GPIO197_GPIO | PIN_INPUT_PULLUP,    /* SDMC_CD#, I(PU) */

	/* pin 198-199 LCM PWR ENABLE Active  :H */
	/* HTC_DISP_MARK Hank, Don't init LCM related GPIO. For keep boot image from hboot */
	//GPIO198_GPIO | PIN_OUTPUT_LOW,      /* LCMIO_1V8_EN, O(L) */
	//GPIO199_GPIO | PIN_OUTPUT_LOW,      /* LCM_3V_EN, O(L) */

	/* pin 200, SD level shifter enable signal H: Enable L: Disable */
	GPIO200_GPIO | PIN_OUTPUT_LOW,      /* SDMC_LS_EN, O(L) */

	/* pin 201 , NC */
	GPIO201_GPIO | PIN_INPUT_PULLUP,    /* BT_HOST_WAKE, I(PU) */

	/* pin 202 Touch Panel interrupt */
	GPIO202_GPIO | PIN_INPUT_PULLUP,    /* TP_ATT#, I(PU) */

	/* pin 203 CAM VCM (Auto Focus) Power down */
	GPIO203_GPIO | PIN_OUTPUT_LOW,      /* VCM_PD, O(L) */

	/* pin 204 Touch Panel reset Active :L */
	GPIO204_GPIO | PIN_OUTPUT_HIGH,      /* TW_RST#, O(H) */

	/* pin 205 Audio HP Dectect, 0: HP insert 1: NO HP*/
	GPIO205_GPIO | PIN_INPUT_PULLUP,    /* AUD_HP_DET#, I(PU) */

	/* pin 206 Vibrator PWR enable */
	GPIO206_GPIO | PIN_OUTPUT_LOW,      /* VIB_3V_EN, O(L) */

	/* pin 207, Touch panel backup interrupt for Atmel + STE platform Active: L */
	GPIO207_GPIO | PIN_OUTPUT_LOW,      /* AUD_SPK_EN, O(L) */

	/* pin 208 WIFI, see also pin 210-214 */
	GPIO208_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_CLK_0, O(L) */

	/* HTC_RIL_MARK_START, TerryHuang @GPIO definitions for EVM & EVT_XA. */
	/* Re-define GPIO94 to different value for EVM & EVT_XA */
	#if 0
	/* pin 209 Virtual key white LED control. H: LED on. L: LED off. */
	GPIO209_GPIO | PIN_OUTPUT_LOW,      /* UP_RST# (NC), Phone 2nd SIM detection, O(L) */
	#endif
	/* HTC_RIL_MARK_END, TerryHuang @GPIO definitions for EVM & EVT_XA. */

	/* pin 210-214 WIFI, see also pin 208 */
	GPIO210_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_CMD, O(L) */
	GPIO211_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_D0, O(L) */
	GPIO212_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_D1, O(L) */
	GPIO213_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_D2, O(L) */
	GPIO214_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SD_D3, O(L) */

	GPIO216_GPIO            | PIN_OUTPUT_HIGH,
	GPIO217_SPI2_CLK        | PIN_OUTPUT_LOW,
	GPIO215_SPI2_TXD        | PIN_OUTPUT_LOW,
	GPIO218_SPI2_RXD        | PIN_INPUT_PULLDOWN,

	/* pin 219 AUDIO Codec, reset Active :L */
	GPIO219_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_CLK_0, O(L) */

	/* pin 220 , NC */
	GPIO220_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_FCLK, O(L) */

	/* pin 221-222 USB_ID detect, bit1 */
	GPIO221_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_CMD, O(L) */

	/* pin 222, NC */
	GPIO222_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_D0, O(L) */

	/* pin 223 - 225 Keys */
	GPIO223_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_D1, O(L) */
	GPIO224_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_D2, O(L) */
	GPIO225_GPIO | PIN_OUTPUT_LOW,      /* EXTMOD_SD_D3, O(L) */

	/* pin 226 CW1200 PMU enable signal. H: Enable L: Disable */
	GPIO226_GPIO | PIN_OUTPUT_LOW,      /* WIFI_SHUTDOWN#, O(L) */

	/* pin 227-228 Camera clocks */
	GPIO227_GPIO | PIN_OUTPUT_LOW,      /* RAW_RSTN, O(L) */
	GPIO228_GPIO | PIN_OUTPUT_LOW,      /* CAM_MCLK_1, O(L) */

	/* HTC_KER_MARK_START, Winster @ CP2#U GPIO v0.38 NFC redefined. */
#if 0
	/* pin 229-230, NFC_I2C */
	GPIO229_GPIO | PIN_OUTPUT_LOW,      /* NFC_I2C_SDA (NC), O(L) */
	GPIO230_GPIO | PIN_OUTPUT_LOW,      /* NFC_I2C_SCL (NC), O(L) */
#endif /* 0 */
	/* HTC_KER_MARK_END, Winster @ CP2#U GPIO v0.38 NFC redefined. */

	/* pin 231-255 does not exist/used for debugging */

	/* pin 256-267 USB, Is probably already setup correctly from */
	/* BootROM/boot stages, but we don't trust that and set it up anyway. */
	/* Setup initial state same as sleep state for WA to when without usb detect */
	GPIO256_GPIO | PIN_INPUT_PULLDOWN,  /* USB_NXT, I(PD) */
	GPIO257_GPIO | PIN_OUTPUT_LOW,      /* USB_STP, O(L) */
	GPIO258_GPIO | PIN_INPUT_PULLDOWN,  /* USB_XCLK, I(PD) */
	GPIO259_GPIO | PIN_INPUT_PULLDOWN,  /* USB_DIR, I(PD) */

	GPIO260_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_7, O(L) */
	GPIO261_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_6, O(L) */
	GPIO262_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_5, O(L) */
	GPIO263_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_4, O(L) */

	GPIO264_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_3, O(L) */
	GPIO265_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_2, O(L) */
	GPIO266_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_1, O(L) */
	GPIO267_GPIO | PIN_OUTPUT_LOW,      /* USB_DAT_0, O(L) */

};

/* HTC_KER_ADD_START, Winster @GPIO definitions for EVM & EVT_XA. */
/* Re-define GPIO94 to different value for EVM & EVT_XA */
static pin_cfg_t cp2_pins_evm[] = {
	/* HTC_KER_ADD_START, Winster @ CP2#U GPIO 80, 81 redefined. */
	GPIO80_GPIO | PIN_OUTPUT_HIGH,  /* WDT_EN_CLR#, O(H) */
	GPIO81_GPIO | PIN_INPUT_NOPULL, /* CHG_WDT_EN, I(NP) */
	/* HTC_KER_ADD_END, Winster @ CP2#U GPIO 80, 81 redefined. */
#ifdef CONFIG_REWORKED_EVM	//HTC_CAM_START chuck
	GPIO94_GPIO | PIN_INPUT_NOPULL,   /* CAM_PD, O(L) */ //Add it for reworked EVM => change CAM_PD from 94 to 81	
#else	
	GPIO94_GPIO | PIN_OUTPUT_LOW,   // Add itfor non-reworked EVM
#endif	//HTC_CAM_END
	GPIO209_GPIO | PIN_OUTPUT_LOW,	    /* UP_RST# (NC), Phone 2nd SIM detection, O(L) */

	/* HTC_KER_ADD_START, Winster @ CP2#U GPIO v0.38 NFC redefined. */
	GPIO229_GPIO | PIN_OUTPUT_LOW,      /* NFC_I2C_SDA (NC), O(L) */
	GPIO230_GPIO | PIN_OUTPUT_LOW,      /* NFC_I2C_SCL (NC), O(L) */
	/* HTC_KER_ADD_END, Winster @ CP2#U GPIO v0.38 NFC redefined. */
};

static pin_cfg_t cp2_pins_evt_xa[] = {
	/* HTC_KER_ADD_START, Winster @ CP2#U GPIO 80, 81 redefined. */
#if defined(CONFIG_MACH_CP2DTG) || defined(CONFIG_MACH_PROTOTD)
	GPIO80_GPIO | PIN_OUTPUT_LOW,   /* TD_AP_RESEND (reserved), O(L) */
	GPIO81_GPIO | PIN_OUTPUT_LOW,   /* TD_MDM_RESEND (reserved), O(L) */
#elif defined(CONFIG_MACH_CP2DCG)
	GPIO80_GPIO | PIN_OUTPUT_LOW,   /* CBP_LS_EN (CBP Level Shifter Enable), O(L) */
	GPIO81_GPIO | PIN_OUTPUT_LOW,   /* NC, O(L) */
#else /* CONFIG_MACH_CP2DUG */
	GPIO80_GPIO | PIN_OUTPUT_LOW,   /* NC, O(L) */
	GPIO81_GPIO | PIN_OUTPUT_LOW,   /* NC, O(L) */
#endif
	/* HTC_KER_ADD_END, Winster @ CP2#U GPIO 80, 81 redefined. */
	GPIO94_GPIO | PIN_OUTPUT_HIGH,
//HTC_RIL_START terry.cr huang: IMC modem SIM detect pin
#if defined(CONFIG_MACH_CP2DUG) || defined(CONFIG_MACH_CP2DCG)
	GPIO209_GPIO | PIN_INPUT_PULLUP,
#else
	GPIO209_GPIO | PIN_OUTPUT_LOW,		/* UP_RST# (NC), Phone 2nd SIM detection, O(L) */
#endif
//HTC_RIL_END terry.cr huang: IMC modem SIM detect pin

	/* HTC_KER_ADD_START, Winster @ CP2#U GPIO v0.38 NFC redefined. */
	GPIO229_I2C3_SDA,
	GPIO230_I2C3_SCL,
	/* HTC_KER_ADD_END, Winster @ CP2#U GPIO v0.38 NFC redefined. */
};
/* HTC_KER_ADD_END, Winster @GPIO definitions for EVM & EVT_XA. */

static UX500_PINS(cp2_pins_uart0,
	GPIO0_U0_CTSn	| PIN_INPUT_PULLUP,
	GPIO1_U0_RTSn	| PIN_OUTPUT_HIGH,
	GPIO2_U0_RXD	| PIN_INPUT_PULLUP,
	GPIO3_U0_TXD	| PIN_OUTPUT_HIGH,
);

/* I2C */
static UX500_PINS(cp2_pins_i2c0,
	GPIO147_I2C0_SCL | PIN_INPUT_NOPULL,
	GPIO148_I2C0_SDA | PIN_INPUT_NOPULL,

);

static UX500_PINS(cp2_pins_i2c1,
	GPIO16_I2C1_SCL | PIN_INPUT_NOPULL,
	GPIO17_I2C1_SDA | PIN_INPUT_NOPULL,

);

static UX500_PINS(cp2_pins_i2c2,
	GPIO10_I2C2_SDA	| PIN_INPUT_NOPULL,
	GPIO11_I2C2_SCL	| PIN_INPUT_NOPULL,
);


/* Touch panel */
static UX500_PINS(cp2_pins_touch,
	/* pin 202 Touch Panel interrupt. Active low */
	GPIO202_GPIO | PIN_INPUT_PULLUP, /* TP_ATT# */
	/* pin 204 Touch Panel reset. Active low */
	GPIO204_GPIO | PIN_OUTPUT_HIGH, /* TP_RST# */
);

/* sdi0 (removable MMC/SD/SDIO cards) */
static UX500_PINS(cp2_pins_sdi0,

	GPIO22_MC0_FBCLK	| PIN_INPUT_NOPULL,	/* MC0_FBCLK */
	GPIO23_MC0_CLK		| PIN_OUTPUT_LOW,	/* MC0_CLK */
	GPIO24_MC0_CMD		| PIN_OUTPUT_LOW,	/* MC0_CMD */
	GPIO25_MC0_DAT0		| PIN_OUTPUT_LOW,	/* MC0_D0 */
	GPIO26_MC0_DAT1		| PIN_OUTPUT_LOW,	/* MC0_D1 */
	GPIO27_MC0_DAT2		| PIN_OUTPUT_LOW,	/* MC0_D2 */
	GPIO28_MC0_DAT3		| PIN_OUTPUT_LOW,	/* MC0_D3 */

);

/* sdi1 (WLAN CW1200) */
static UX500_PINS(cp2_pins_sdi1,
	GPIO208_MC1_CLK		| PIN_OUTPUT_LOW,
	/* Not using GPIO209_MC1_FBCLK */
	GPIO210_MC1_CMD		| PIN_INPUT_PULLUP,
	GPIO211_MC1_DAT0	| PIN_INPUT_PULLUP,
	GPIO212_MC1_DAT1	| PIN_INPUT_PULLUP,
	GPIO213_MC1_DAT2	| PIN_INPUT_PULLUP,
	GPIO214_MC1_DAT3	| PIN_INPUT_PULLUP,
);

/* sdi2 (POP eMMC) */
static UX500_PINS(cp2_pins_sdi2,
/*HTC_KER_START Future_zhou, filter reset emmc_gpio into GPIO mode by STE  */
#if 0
	GPIO128_MC2_CLKA,	/* EMMC_CLK */
	GPIO129_MC2_CMD,	/* EMMC_CMD */
	GPIO130_MC2_RSTN,	/* EMMC_RST# */
	GPIO131_MC2_DAT0,	/* EMMC_D0 */
	GPIO132_MC2_DAT1,	/* EMMC_D1 */
	GPIO133_MC2_DAT2,	/* EMMC_D2 */
	GPIO134_MC2_DAT3,	/* EMMC_D3 */
	GPIO135_MC2_DAT4,	/* EMMC_D4 */
	GPIO136_MC2_DAT5,	/* EMMC_D5 */
	GPIO137_MC2_DAT6,	/* EMMC_D6 */
	GPIO138_MC2_DAT7,	/* EMMC_D7 */
#endif
/*HTC_KER_END Future_zhou, filter reset emmc_gpio into GPIO mode by STE  */
);

static UX500_PINS(cp2_pins_sdi3,
#ifdef CONFIG_VIATELECOM_AP_SYNC_CBP
	/*No need to do that*/
#else
	GPIO219_MC3_CLK		| PIN_OUTPUT_LOW,
#if !defined(CONFIG_MACH_CP2DTG) && !defined(CONFIG_MACH_PROTOTD)
	GPIO221_MC3_CMD		| PIN_INPUT_PULLUP,
	GPIO222_MC3_DAT0	| PIN_INPUT_PULLUP,
	GPIO223_MC3_DAT1	| PIN_INPUT_PULLUP,
	GPIO224_MC3_DAT2	| PIN_INPUT_PULLUP,
	GPIO225_MC3_DAT3	| PIN_INPUT_PULLUP,
#endif
#endif
);

/* USB */
static UX500_PINS(cp2_pins_usb,
	GPIO256_USB_NXT		| PIN_INPUT_PULLDOWN,
	GPIO257_USB_STP		| PIN_OUTPUT_LOW,
	GPIO258_USB_XCLK	| PIN_INPUT_PULLDOWN,
	GPIO259_USB_DIR		| PIN_INPUT_PULLDOWN,
	GPIO260_USB_DAT7	| PIN_OUTPUT_LOW,
	GPIO261_USB_DAT6	| PIN_OUTPUT_LOW,
	GPIO262_USB_DAT5	| PIN_OUTPUT_LOW,
	GPIO263_USB_DAT4	| PIN_OUTPUT_LOW,
	GPIO264_USB_DAT3	| PIN_OUTPUT_LOW,
	GPIO265_USB_DAT2	| PIN_OUTPUT_LOW,
	GPIO266_USB_DAT1	| PIN_OUTPUT_LOW,
	GPIO267_USB_DAT0	| PIN_OUTPUT_LOW,
);

static struct ux500_pin_lookup cp2_runtime_pins[] = {
	PIN_LOOKUP("uart0", &cp2_pins_uart0),
	PIN_LOOKUP("nmk-i2c.0", &cp2_pins_i2c0),
	PIN_LOOKUP("nmk-i2c.1", &cp2_pins_i2c1),
	PIN_LOOKUP("nmk-i2c.2", &cp2_pins_i2c2),
	/*PIN_LOOKUP("sdi0", &cp2_pins_sdi0),*/
	/*PIN_LOOKUP("sdi1", &cp2_pins_sdi1),*/
	PIN_LOOKUP("sdi2", &cp2_pins_sdi2),
	PIN_LOOKUP("sdi3", &cp2_pins_sdi3),
	#ifdef CONFIG_TOUCHSCREEN_SYNAPTICS_3200
	PIN_LOOKUP(SYNAPTICS_3200_NAME, &cp2_pins_touch),
	#endif
	#ifdef CONFIG_TOUCHSCREEN_ATMEL
	PIN_LOOKUP(ATMEL_QT602240_NAME, &cp2_pins_touch),
	#endif
	#ifdef CONFIG_TOUCHSCREEN_HIMAX
	PIN_LOOKUP(HIMAX8526A_NAME, &cp2_pins_touch),
	#endif
	PIN_LOOKUP("ab8500-usb.0", &cp2_pins_usb),
};

/*
 * Sleep pin configuration for u8500 platform.
 * If another HW is used the GPIO's must be configured
 * correctly when entering sleep for optimal power
 * consumption.
 */
static pin_cfg_t cp2_pins_common_power_save_bank0[] = {
	GPIO2_U0_RXD | PIN_SLPM_INPUT_PULLUP | PIN_SLPM_WAKEUP_DISABLE | PIN_SLPM_PDIS_DISABLED,
	GPIO3_U0_TXD | PIN_SLPM_OUTPUT_HIGH | PIN_SLPM_WAKEUP_DISABLE | PIN_SLPM_PDIS_DISABLED,
};

static pin_cfg_t cp2_pins_common_power_save_bank1[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank2[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank3[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank4[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank5[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank6[] = {
};

static pin_cfg_t cp2_pins_common_power_save_bank7[] = {
	/* HTC_KER_ADD_START, Winster @CP2_U does not support NFC. */
	GPIO229_I2C3_SDA,
	GPIO230_I2C3_SCL,
	/* HTC_KER_ADD_END, Winster @CP2_U does not support NFC. */
};

static pin_cfg_t cp2_pins_common_power_save_bank8[] = {
};

static void cp2_pins_suspend_force(void)
{
	//if (machine_is_hrefv60() || machine_is_u9540())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank0_href60,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank0_href60));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank0,
			ARRAY_SIZE(cp2_pins_common_power_save_bank0));

	sleep_pins_config_pm(cp2_pins_common_power_save_bank1,
		ARRAY_SIZE(cp2_pins_common_power_save_bank1));

	//if (machine_is_hrefv60() || machine_is_u9540())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank2_href60,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank2_href60));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank2,
			ARRAY_SIZE(cp2_pins_common_power_save_bank2));

	sleep_pins_config_pm(cp2_pins_common_power_save_bank3,
		ARRAY_SIZE(cp2_pins_common_power_save_bank3));


	//if (pins_for_u9500() && uib_is_u8500uibr3())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank4_u9500_uibr3,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank4_u9500_uibr3));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank4,
			ARRAY_SIZE(cp2_pins_common_power_save_bank4));

	//if (machine_is_hrefv60() || machine_is_u9540())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank5_href60,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank5_href60));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank5,
			ARRAY_SIZE(cp2_pins_common_power_save_bank5));

	//if (pins_for_u9500())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank6_u9500,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank6_u9500));
	//else if (machine_is_hrefv60() || machine_is_u9540())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank6_href60,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank6_href60));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank6,
			ARRAY_SIZE(cp2_pins_common_power_save_bank6));

	//if (pins_for_u9500())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank7_u9500,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank7_u9500));
	//else if (machine_is_hrefv60() || machine_is_u9540())
	//	sleep_pins_config_pm(cp2_pins_common_power_save_bank7_href60,
	//		ARRAY_SIZE(cp2_pins_common_power_save_bank7_href60));
	//else
		sleep_pins_config_pm(cp2_pins_common_power_save_bank7,
			ARRAY_SIZE(cp2_pins_common_power_save_bank7));

	sleep_pins_config_pm(cp2_pins_common_power_save_bank8,
		ARRAY_SIZE(cp2_pins_common_power_save_bank8));
}

/*
 * This function is called to force gpio power save
 * mux settings during suspend.
 * This is a temporary solution until all drivers are
 * controlling their pin settings when in inactive mode.
 */
static void cp2_pins_suspend_force_mux(void)
{
	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank0,
		ARRAY_SIZE(cp2_pins_common_power_save_bank0));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank1,
		ARRAY_SIZE(cp2_pins_common_power_save_bank1));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank2,
		ARRAY_SIZE(cp2_pins_common_power_save_bank2));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank3,
		ARRAY_SIZE(cp2_pins_common_power_save_bank3));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank4,
		ARRAY_SIZE(cp2_pins_common_power_save_bank4));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank5,
		ARRAY_SIZE(cp2_pins_common_power_save_bank5));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank6,
		ARRAY_SIZE(cp2_pins_common_power_save_bank6));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank7,
		ARRAY_SIZE(cp2_pins_common_power_save_bank7));

	sleep_pins_config_pm_mux(cp2_pins_common_power_save_bank8,
		ARRAY_SIZE(cp2_pins_common_power_save_bank8));
}

/*
 * passing "pinsfor=" in kernel cmdline allows for custom
 * configuration of GPIOs on u8500 derived boards.
 */
static int __init early_pinsfor(char *p)
{
	pinsfor = PINS_FOR_DEFAULT;

	if (strcmp(p, "u9500-21") == 0)
		pinsfor = PINS_FOR_U9500;

	return 0;
}
early_param("pinsfor", early_pinsfor);

int pins_for_u9500(void)
{
	if (pinsfor == PINS_FOR_U9500)
		return 1;

	return 0;
}
/*HTC_KER_START Azhe_Liu, fix warning that variable is defined but unused*/
#if 0
static UX500_PINS(cp2_offchip_gpio_cfg,
	/*
	 * Workaround for auto shutdown of 3.2MHz oscillator during
	 * deep sleep. APESPICSn/GPIO37 must be floating on the board
	 * to use this fix.
	 */
	AB8500_PIN_GPIO(37) | PIN_OUTPUT_HIGH,
);
#endif
/*HTC_KER_END Azhe_Liu*/
#if defined(CONFIG_MACH_CP2DCG)
static pin_cfg_t cp2dcg_cbp_pins[] = {
	GPIO64_GPIO | PIN_INPUT_NOPULL,		//MDM_RDY
	GPIO65_GPIO | PIN_INPUT_NOPULL,		//MDM_WKUP_AP
	GPIO66_GPIO | PIN_INPUT_NOPULL,		//MDM_FCTRL_IND
	GPIO67_GPIO | PIN_OUTPUT_LOW,		//AP_RDY
	GPIO70_GPIO | PIN_OUTPUT_LOW,		//AP_WKUP_MDM

	GPIO71_GPIO | PIN_OUTPUT_LOW,		//ETS_SEL
	GPIO72_GPIO | PIN_OUTPUT_LOW,		//AP_DL

	GPIO73_GPIO | PIN_INPUT_NOPULL,		//MDM_RST_IND
	GPIO74_GPIO | PIN_INPUT_NOPULL,		//MDM_ACK_N
	GPIO75_GPIO | PIN_OUTPUT_LOW,		//MDM_ETS_SEL
	GPIO76_GPIO | PIN_INPUT_PULLUP,		//MDM_AP_DL

	/*
	 * that pin should change status to I(NP),
	 * before modem power on.
	 * if modem power off, but ap is alvie,
	 * should set that pin to O(L).
	 */
	GPIO77_GPIO | PIN_INPUT_NOPULL,		//MDM_PWR_ON_IND

	GPIO83_GPIO | PIN_OUTPUT_LOW,		//MDM_PWR_ON
	GPIO84_GPIO | PIN_OUTPUT_LOW,		//MDM_RST
	/*GPIO149_GPIO | PIN_OUTPUT_HIGH,		//LP3923_PWRON*/

	GPIO29_U2_RXD,		//UART1 RX
	GPIO30_U2_TXD,		//UART1 TX
	GPIO31_U2_CTSn,		//UART1 CTS
	GPIO32_U2_RTSn,		//UART1 RTS

	GPIO219_MC3_CLK,
	GPIO221_MC3_CMD | PIN_INPUT_PULLUP,
	GPIO222_MC3_DAT0 | PIN_INPUT_PULLUP,
	GPIO223_MC3_DAT1 | PIN_INPUT_PULLUP,
	GPIO224_MC3_DAT2 | PIN_INPUT_PULLUP,
	GPIO225_MC3_DAT3 | PIN_INPUT_PULLUP,
};
#endif

#if defined(CONFIG_MACH_CP2DCG)
void __init cp2dcg_pins_init(void)
#elif defined(CONFIG_MACH_CP2DTG)
void __init cp2dtg_pins_init(void)
#elif defined(CONFIG_MACH_CP2DUG)
void __init cp2dug_pins_init(void)
#elif defined(CONFIG_MACH_PROTOTD)
void __init prototd_pins_init(void)
#else /* CP2 Common, Should not be here!! */
#error "Need to select one of cp2dcg/cp2dtg/cp2dug/prototd for using corresponding pins(GPIO) settings."
void __init cp2_pins_init(void)
#endif
{
	nmk_config_pins(cp2_pins_common,
				ARRAY_SIZE(cp2_pins_common));

	/* HTC_KER_ADD_START, Winster @GPIO definitions for EVM & EVT_XA. */
	if (cp2_get_board_revision() >= BOARD_EVT_XA) {
		nmk_config_pins(cp2_pins_evt_xa,
					ARRAY_SIZE(cp2_pins_evt_xa));
	}
	else {
		nmk_config_pins(cp2_pins_evm,
					ARRAY_SIZE(cp2_pins_evm));
	}
	/* HTC_KER_ADD_END, Winster @GPIO definitions for EVM & EVT_XA. */

#if defined(CONFIG_MACH_CP2DCG)
	nmk_config_pins(cp2dcg_cbp_pins,
				ARRAY_SIZE(cp2dcg_cbp_pins));
	if (cp2_get_board_revision() >= BOARD_EVT_XA) {
		nmk_config_pins(GPIO94_GPIO | PIN_OUTPUT_HIGH, false);
	} else {
		nmk_config_pins(GPIO149_GPIO | PIN_OUTPUT_HIGH, false);
	}
#endif

	ux500_pins_add(cp2_runtime_pins, ARRAY_SIZE(cp2_runtime_pins));

	suspend_set_pins_force_fn(cp2_pins_suspend_force,
				  cp2_pins_suspend_force_mux);
}

/* HTC_KER_START bruce_yang, add suspend resume function to correct emmc GPIO */
/* EMMC pin configure when do suspend / resume */
static pin_cfg_t cp2_pins_emmc_suspend[] = {
	GPIO128_MC2_CLKA,	/* EMMC_CLK */
	GPIO129_MC2_CMD,    /* EMMC_CMD */
	GPIO130_MC2_RSTN,	/* EMMC_RST#  Not FBCLK */
	GPIO131_MC2_DAT0,	/* EMMC_D0 */
	GPIO132_MC2_DAT1,	/* EMMC_D1 */
	GPIO133_MC2_DAT2,	/* EMMC_D2 */
	GPIO134_MC2_DAT3,	/* EMMC_D3 */
	GPIO135_MC2_DAT4,	/* EMMC_D4 */
	GPIO136_MC2_DAT5,	/* EMMC_D5 */
	GPIO137_MC2_DAT6,	/* EMMC_D6 */
	GPIO138_MC2_DAT7,	/* EMMC_D7 */
};

static pin_cfg_t cp2_pins_emmc_resume[] = {
	GPIO128_MC2_CLKA,	/* EMMC_CLK */
	GPIO129_MC2_CMD,	/* EMMC_CMD */
	GPIO130_MC2_RSTN,	/* EMMC_RST#  Not FBCLK */
	GPIO131_MC2_DAT0,	/* EMMC_D0 */
	GPIO132_MC2_DAT1,	/* EMMC_D1 */
	GPIO133_MC2_DAT2,	/* EMMC_D2 */
	GPIO134_MC2_DAT3,	/* EMMC_D3 */
	GPIO135_MC2_DAT4,	/* EMMC_D4 */
	GPIO136_MC2_DAT5,	/* EMMC_D5 */
	GPIO137_MC2_DAT6,	/* EMMC_D6 */
	GPIO138_MC2_DAT7,	/* EMMC_D7 */
};
/* HTC_KER_END */

/*  SD pin configure when do suspend / resume */
/*HTC_KER_START Azhe_Liu, fix warning that variable is defined but unused*/
#if 0
static pin_cfg_t cp2_evm_pins_sd_suspend[] = {
	GPIO22_GPIO     | PIN_INPUT_NOPULL,	/* MC0_FCLK */
	GPIO23_GPIO     | PIN_OUTPUT_LOW,	/* MC0_CLK */
	GPIO24_GPIO     | PIN_OUTPUT_LOW,	/* MC0_CMD */
	GPIO25_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D0 */
	GPIO26_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D1 */
	GPIO27_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D2 */
	GPIO28_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D3 */
	GPIO30_GPIO		| PIN_INPUT_PULLUP,	/* MC0_CD */
};

static pin_cfg_t cp2_evm_pins_sd_resume[] = {
	GPIO22_MC0_FBCLK,					/* MC0_FCLK */
	GPIO23_MC0_CLK,						/* MC0_CLK */
	GPIO24_MC0_CMD,						/* MC0_CMD */
	GPIO25_MC0_DAT0,					/* MC0_D0 */
	GPIO26_MC0_DAT1,					/* MC0_D1 */
	GPIO27_MC0_DAT2,					/* MC0_D2 */
	GPIO28_MC0_DAT3,					/* MC0_D3 */
	GPIO30_GPIO		| PIN_INPUT_PULLUP,	/* MC0_CD */
};
#endif
/*HTC_KER_END Azhe_Liu*/

static pin_cfg_t cp2_evt_pins_sd_suspend[] = {
	GPIO18_GPIO		| PIN_OUTPUT_LOW,	/* MC0_CMDDIR */
	GPIO19_GPIO		| PIN_OUTPUT_LOW,	/* MC0_DAT0DIR */
	GPIO20_GPIO		| PIN_OUTPUT_LOW,	/* MC0_DAT2DIR */
	GPIO21_GPIO		| PIN_OUTPUT_LOW,	/* MC0_DAT31DIR */
	GPIO22_GPIO     | PIN_INPUT_PULLDOWN,	/* MC0_FCLK */
	GPIO23_GPIO     | PIN_OUTPUT_LOW,	/* MC0_CLK */
	GPIO24_GPIO     | PIN_OUTPUT_LOW,	/* MC0_CMD */
	GPIO25_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D0 */
	GPIO26_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D1 */
	GPIO27_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D2 */
	GPIO28_GPIO     | PIN_OUTPUT_LOW,	/* MC0_D3 */
/*	GPIO200_GPIO	| PIN_OUTPUT_LOW,*/	/* LEVEL_SHIFT */
};

static pin_cfg_t cp2_evt_pins_sd_resume[] = {
	GPIO18_MC0_CMDDIR,					/* MC0_CMDDIR */
	GPIO19_MC0_DAT0DIR,					/* MC0_DAT0DIR */
	GPIO20_MC0_DAT2DIR,					/* MC0_DAT2DIR */
	GPIO21_GPIO| PIN_OUTPUT_LOW,		/* MC0_DAT31DIR */
	GPIO22_MC0_FBCLK,					/* MC0_FCLK */
	GPIO23_MC0_CLK,						/* MC0_CLK */
	GPIO24_MC0_CMD,						/* MC0_CMD */
	GPIO25_MC0_DAT0,					/* MC0_D0 */
	GPIO26_MC0_DAT1,					/* MC0_D1 */
	GPIO27_MC0_DAT2,					/* MC0_D2 */
	GPIO28_MC0_DAT3,					/* MC0_D3 */
/*	GPIO200_GPIO	| PIN_OUTPUT_HIGH,*//* LEVEL_SHIFT */
};

//HTC_RIL_START terry.cr huang: IMC modem porting
#ifdef CONFIG_MACH_CP2DUG
static unsigned long cp2dug_gsm_radio_on_table[] = {
	GPIO64_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_WAKE*/
	GPIO71_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_WAKE*/
	GPIO67_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_FATAL*/
	GPIO70_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_FATAL*/
	GPIO65_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_STATUS */
	GPIO66_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_STATUS*/
	//GPIO84_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_XMM_RESET */
	//GPIO83_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_XMM_PWR_EN*/
};

static unsigned long cp2dug_gsm_radio_off_table[] = {
	GPIO64_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_WAKE*/
	GPIO71_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_WAKE*/
	GPIO67_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_FATAL*/
	GPIO70_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_FATAL*/
	GPIO65_GPIO	| PIN_INPUT_PULLDOWN,	/* GPIO_XMM_AP_STATUS */
	GPIO66_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_AP_XMM_STATUS*/
	GPIO84_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_XMM_RESET */
	GPIO83_GPIO	| PIN_OUTPUT_LOW,	/* GPIO_XMM_PWR_EN*/
	/* UART2 config*/
	GPIO31_GPIO | PIN_INPUT_PULLDOWN,
	GPIO32_GPIO | PIN_OUTPUT_LOW,
	GPIO29_GPIO | PIN_INPUT_PULLDOWN,
	GPIO30_GPIO | PIN_OUTPUT_LOW,
};

void config_gsm_radio_table(int on)
{
	int ret = 0;

	if (on)
		ret = nmk_config_pins(cp2dug_gsm_radio_on_table, ARRAY_SIZE(cp2dug_gsm_radio_on_table));
	else
		ret = nmk_config_pins(cp2dug_gsm_radio_off_table, ARRAY_SIZE(cp2dug_gsm_radio_off_table));

	if(ret < 0)
		pr_err("[GSM_RADIO] Set modem %s pin fail\n", on ? "on" : "off");
}
EXPORT_SYMBOL(config_gsm_radio_table);
#endif
//HTC_RIL_END terry.cr huang: IMC modem porting

/* HTC_AUD_START jj_lee, config GPIO in sleep mode */
static pin_cfg_t cp2_evt_pins_msp0_suspend[] = {
	GPIO12_MSP0_TXD,    /* AUD_BTPCM_IN, Alt */
	GPIO13_MSP0_TFS,    /* AUD_BTPCM_SYNC, Alt */
	GPIO14_MSP0_TCK,    /* AUD_BTPCM_CLK, Alt */
	GPIO15_MSP0_RXD,    /* AUD_BTPCM_OUT, Alt */
};

static pin_cfg_t cp2_evt_pins_msp0_resume[] = {
	GPIO12_MSP0_TXD,    /* AUD_BTPCM_IN, Alt */
	GPIO13_MSP0_TFS,    /* AUD_BTPCM_SYNC, Alt */
	GPIO14_MSP0_TCK,    /* AUD_BTPCM_CLK, Alt */
	GPIO15_MSP0_RXD,    /* AUD_BTPCM_OUT, Alt */
};

static pin_cfg_t cp2_evt_pins_msp1_suspend[] = {
	GPIO33_MSP1_TXD,    /* AUD_ABMSP1_TXD, Alt */
	GPIO34_MSP1_TFS,    /* AUD_ABMSP1_TFS, Alt */
	GPIO35_MSP1_TCK,    /* AUD_ABMSP1_TCK, Alt */
	GPIO36_MSP1_RXD,    /* AUD_ABMSP1_RXD, Alt */
};

static pin_cfg_t cp2_evt_pins_msp1_resume[] = {
	GPIO33_MSP1_TXD,    /* AUD_ABMSP1_TXD, Alt */
	GPIO34_MSP1_TFS,    /* AUD_ABMSP1_TFS, Alt */
	GPIO35_MSP1_TCK,    /* AUD_ABMSP1_TCK, Alt */
	GPIO36_MSP1_RXD,    /* AUD_ABMSP1_RXD, Alt */
};

static pin_cfg_t cp2_evt_pins_msp2_suspend[] = {
	GPIO193_MSP2_TXD,   /* AUD_MM_I2S_TXD, Alt */
	GPIO194_MSP2_TCK,   /* AUD_MM_I2S_TCK, Alt */
	GPIO195_MSP2_TFS,   /* AUD_MM_I2S_TFS, Alt */
	GPIO196_MSP2_RXD,   /* AUD_MM_I2S_RXD, Alt */
};

static pin_cfg_t cp2_evt_pins_msp2_resume[] = {
	GPIO193_MSP2_TXD,   /* AUD_MM_I2S_TXD, Alt */
	GPIO194_MSP2_TCK,   /* AUD_MM_I2S_TCK, Alt */
	GPIO195_MSP2_TFS,   /* AUD_MM_I2S_TFS, Alt */
	GPIO196_MSP2_RXD,   /* AUD_MM_I2S_RXD, Alt */
};

/* HTC_AUD_END jj_lee, config GPIO in sleep mode */

/* HTC_KER_START bruce_yang, add suspend resume function to correct emmc GPIO */
void pincfg_emmc_suspend(void)
{
	nmk_config_pins(cp2_pins_emmc_suspend, ARRAY_SIZE(cp2_pins_emmc_suspend));
}
EXPORT_SYMBOL(pincfg_emmc_suspend);

void pincfg_emmc_resume(void)
{
	nmk_config_pins(cp2_pins_emmc_resume, ARRAY_SIZE(cp2_pins_emmc_resume));
}
EXPORT_SYMBOL(pincfg_emmc_resume);
/* HTC_KER_END */


void pincfg_sd_suspend(void)
{
	nmk_config_pins(cp2_evt_pins_sd_suspend, ARRAY_SIZE(cp2_evt_pins_sd_suspend));
}
EXPORT_SYMBOL(pincfg_sd_suspend);

void pincfg_sd_resume(void)
{
	nmk_config_pins(cp2_evt_pins_sd_resume, ARRAY_SIZE(cp2_evt_pins_sd_resume));
}
EXPORT_SYMBOL(pincfg_sd_resume);

#ifdef CONFIG_VIATELECOM_AP_SYNC_CBP
static pin_cfg_t cp2_pins_cbp_sdio_suspend[] = {
	GPIO219_MC3_CLK,
	GPIO220_MC3_FBCLK,
	GPIO221_MC3_CMD | PIN_INPUT_PULLUP,
	GPIO222_MC3_DAT0 | PIN_INPUT_PULLUP,
	GPIO223_MC3_DAT1 | PIN_INPUT_PULLUP,
	GPIO224_MC3_DAT2 | PIN_INPUT_PULLUP,
	GPIO225_MC3_DAT3 | PIN_INPUT_PULLUP
};

static pin_cfg_t cp2_pins_cbp_sdio_resume[] = {
	GPIO219_MC3_CLK,
	GPIO220_MC3_FBCLK,
	GPIO221_MC3_CMD | PIN_INPUT_PULLUP,
	GPIO222_MC3_DAT0 | PIN_INPUT_PULLUP,
	GPIO223_MC3_DAT1 | PIN_INPUT_PULLUP,
	GPIO224_MC3_DAT2 | PIN_INPUT_PULLUP,
	GPIO225_MC3_DAT3 | PIN_INPUT_PULLUP
};

void pincfg_cbp_sdio_suspend(void)
{
	nmk_config_pins(cp2_pins_cbp_sdio_suspend, ARRAY_SIZE(cp2_pins_cbp_sdio_suspend));
}
EXPORT_SYMBOL(pincfg_cbp_sdio_suspend);

void pincfg_cbp_sdio_resume(void)
{
	nmk_config_pins(cp2_pins_cbp_sdio_resume, ARRAY_SIZE(cp2_pins_cbp_sdio_resume));
}
EXPORT_SYMBOL(pincfg_cbp_sdio_resume);
#endif

/* HTC_AUD_START jj_lee, config GPIO in sleep mode */
void pincfg_msp0_suspend(void)
{
	nmk_config_pins(cp2_evt_pins_msp0_suspend, ARRAY_SIZE(cp2_evt_pins_msp0_suspend));
}
EXPORT_SYMBOL(pincfg_msp0_suspend);

void pincfg_msp0_resume(void)
{
	nmk_config_pins(cp2_evt_pins_msp0_resume, ARRAY_SIZE(cp2_evt_pins_msp0_resume));
}
EXPORT_SYMBOL(pincfg_msp0_resume);

void pincfg_msp1_suspend(void)
{
	nmk_config_pins(cp2_evt_pins_msp1_suspend, ARRAY_SIZE(cp2_evt_pins_msp1_suspend));
}
EXPORT_SYMBOL(pincfg_msp1_suspend);

void pincfg_msp1_resume(void)
{
	nmk_config_pins(cp2_evt_pins_msp1_resume, ARRAY_SIZE(cp2_evt_pins_msp1_resume));
}
EXPORT_SYMBOL(pincfg_msp1_resume);

void pincfg_msp2_suspend(void)
{
	nmk_config_pins(cp2_evt_pins_msp2_suspend, ARRAY_SIZE(cp2_evt_pins_msp2_suspend));
}
EXPORT_SYMBOL(pincfg_msp2_suspend);

void pincfg_msp2_resume(void)
{
	nmk_config_pins(cp2_evt_pins_msp2_resume, ARRAY_SIZE(cp2_evt_pins_msp2_resume));
}
EXPORT_SYMBOL(pincfg_msp2_resume);

/* HTC_AUD_END jj_lee, config GPIO in sleep mode */

#ifdef CONFIG_VIATELECOM_AP_SYNC_CBP
static unsigned long ap_slp_cbp_on_evm_table[] = {
	/*GPIO66_GPIO | PIN_INPUT_NOPULL,*/
	/*GPIO67_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO70_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO71_GPIO | PIN_OUTPUT_LOW,*/
	GPIO72_GPIO | PIN_OUTPUT_LOW,
	GPIO73_GPIO | PIN_INPUT_NOPULL,
	GPIO74_GPIO | PIN_INPUT_NOPULL,
	GPIO75_GPIO | PIN_OUTPUT_LOW,
	GPIO77_GPIO | PIN_INPUT_NOPULL,

	GPIO83_GPIO | PIN_OUTPUT_HIGH,
	GPIO84_GPIO | PIN_OUTPUT_LOW,
	/*GPIO149_GPIO | PIN_OUTPUT_HIGH,*/

	GPIO29_U2_RXD,
	GPIO30_U2_TXD,
	GPIO31_U2_CTSn,
	GPIO32_U2_RTSn,
};

static unsigned long ap_slp_cbp_on_evt_table[] = {
	/*GPIO66_GPIO | PIN_INPUT_NOPULL,*/
	/*GPIO67_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO70_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO71_GPIO | PIN_OUTPUT_LOW,*/
	GPIO72_GPIO | PIN_OUTPUT_LOW,
	GPIO73_GPIO | PIN_INPUT_NOPULL,
	GPIO74_GPIO | PIN_INPUT_NOPULL,
	GPIO75_GPIO | PIN_OUTPUT_LOW,
	GPIO77_GPIO | PIN_INPUT_NOPULL,

	GPIO80_GPIO | PIN_OUTPUT_HIGH,

	GPIO83_GPIO | PIN_OUTPUT_HIGH,
	GPIO84_GPIO | PIN_OUTPUT_LOW,
	/*GPIO94_GPIO | PIN_OUTPUT_HIGH,*/
	GPIO209_GPIO | PIN_INPUT_PULLUP,

	GPIO29_U2_RXD,
	GPIO30_U2_TXD,
	GPIO31_U2_CTSn,
	GPIO32_U2_RTSn,
};

static unsigned long ap_stby_cbp_on_evm_table[] = {
	/*GPIO66_GPIO | PIN_INPUT_NOPULL,*/
	/*GPIO70_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO71_GPIO | PIN_OUTPUT_LOW,*/
	GPIO72_GPIO | PIN_OUTPUT_LOW,
	GPIO73_GPIO | PIN_INPUT_NOPULL,
	GPIO74_GPIO | PIN_INPUT_NOPULL,
	GPIO75_GPIO | PIN_OUTPUT_LOW,
	GPIO77_GPIO | PIN_INPUT_NOPULL,

	GPIO83_GPIO | PIN_OUTPUT_HIGH,
	GPIO84_GPIO | PIN_OUTPUT_LOW,
	/*GPIO149_GPIO | PIN_OUTPUT_HIGH,*/

	GPIO29_U2_RXD,
	GPIO30_U2_TXD,
	GPIO31_U2_CTSn,
	GPIO32_U2_RTSn,
};

static unsigned long ap_stby_cbp_on_evt_table[] = {
	/*GPIO66_GPIO | PIN_INPUT_NOPULL,*/
	/*GPIO70_GPIO | PIN_OUTPUT_LOW,*/
	/*GPIO71_GPIO | PIN_OUTPUT_LOW,*/
	GPIO72_GPIO | PIN_OUTPUT_LOW,
	GPIO73_GPIO | PIN_INPUT_NOPULL,
	GPIO74_GPIO | PIN_INPUT_NOPULL,
	GPIO75_GPIO | PIN_OUTPUT_LOW,
	GPIO77_GPIO | PIN_INPUT_NOPULL,

	GPIO80_GPIO | PIN_OUTPUT_HIGH,
	GPIO83_GPIO | PIN_OUTPUT_HIGH,
	GPIO84_GPIO | PIN_OUTPUT_LOW,
	/*GPIO94_GPIO | PIN_OUTPUT_LOW,*/
	GPIO209_GPIO | PIN_INPUT_PULLUP,

	GPIO29_U2_RXD,
	GPIO30_U2_TXD,
	GPIO31_U2_CTSn,
	GPIO32_U2_RTSn,
};

void config_cbp_table(int status)
{
	int ret = 0;

	if (!status) {
		if (cp2_get_board_revision() == BOARD_EVM) {
			printk("%s @ evm board!\n", __func__);
			ret = nmk_config_pins(ap_slp_cbp_on_evm_table, ARRAY_SIZE(ap_slp_cbp_on_evm_table));
		} else {
			printk("%s @ evt board!\n", __func__);
			ret = nmk_config_pins(ap_slp_cbp_on_evt_table, ARRAY_SIZE(ap_slp_cbp_on_evt_table));
		}
	} else {
		if (cp2_get_board_revision() == BOARD_EVM) {
			printk("%s @ evm board!\n", __func__);
			ret = nmk_config_pins(ap_stby_cbp_on_evm_table, ARRAY_SIZE(ap_stby_cbp_on_evm_table));
		} else {
			printk("%s @ evt board!\n", __func__);
			ret = nmk_config_pins(ap_stby_cbp_on_evt_table, ARRAY_SIZE(ap_stby_cbp_on_evt_table));
		}
	}

	if(ret < 0)
		pr_err("[CBP_RADIO] Set cbp modem %s pin fail\n", status ? "suspend" : "resume");
}
EXPORT_SYMBOL(config_cbp_table);
#endif

/* HTC_KER_START, ken 2012.07.10 */
/* USB pin configure during cable in/out */
static pin_cfg_t cp2_pins_usb_suspend[] = {
	GPIO256_GPIO | PIN_INPUT_PULLDOWN,
	GPIO257_GPIO | PIN_OUTPUT_LOW,
	GPIO258_GPIO | PIN_INPUT_PULLDOWN,
	GPIO259_GPIO | PIN_INPUT_PULLDOWN,
	GPIO260_GPIO | PIN_OUTPUT_LOW,
	GPIO261_GPIO | PIN_OUTPUT_LOW,
	GPIO262_GPIO | PIN_OUTPUT_LOW,
	GPIO263_GPIO | PIN_OUTPUT_LOW,
	GPIO264_GPIO | PIN_OUTPUT_LOW,
	GPIO265_GPIO | PIN_OUTPUT_LOW,
	GPIO266_GPIO | PIN_OUTPUT_LOW,
	GPIO267_GPIO | PIN_OUTPUT_LOW,
};

static pin_cfg_t cp2_pins_usb_resume[] = {
	GPIO256_USB_NXT | PIN_INPUT_NOPULL,
	GPIO257_USB_STP | PIN_OUTPUT_LOW,
	GPIO258_USB_XCLK | PIN_INPUT_NOPULL,
	GPIO259_USB_DIR | PIN_INPUT_NOPULL,
	GPIO260_USB_DAT7 | PIN_OUTPUT_LOW,
	GPIO261_USB_DAT6 | PIN_OUTPUT_LOW,
	GPIO262_USB_DAT5 | PIN_OUTPUT_LOW,
	GPIO263_USB_DAT4 | PIN_OUTPUT_LOW,
	GPIO264_USB_DAT3 | PIN_OUTPUT_LOW,
	GPIO265_USB_DAT2 | PIN_OUTPUT_LOW,
	GPIO266_USB_DAT1 | PIN_OUTPUT_LOW,
	GPIO267_USB_DAT0 | PIN_OUTPUT_LOW,
};

void cp2_pincfg_usb_suspend(void)
{
	printk(KERN_INFO "[USB] %s\n", __func__);
	nmk_config_pins(cp2_pins_usb_suspend, ARRAY_SIZE(cp2_pins_usb_suspend));
}
EXPORT_SYMBOL(cp2_pincfg_usb_suspend);

void cp2_pincfg_usb_resume(void)
{
	printk(KERN_INFO "[USB] %s\n", __func__);
	nmk_config_pins(cp2_pins_usb_resume, ARRAY_SIZE(cp2_pins_usb_resume));
}
EXPORT_SYMBOL(cp2_pincfg_usb_resume);
/* HTC_KER_END, ken 2012.07.10 */

void  __init cp2_gps_init(void)
	{
	 	int err =0;
		err = gpio_request(AB8500_PIN_GPIO(13), "RF_VDDIO_1V8_EN");
		if (err) {
			pr_err("[GPS]Unable to get GPIO %d  err %d\n", AB8500_PIN_GPIO(13),err);
			gpio_free(AB8500_PIN_GPIO(13));
		}
		err = gpio_direction_output(AB8500_PIN_GPIO(13), 1);//GPIO_HIGH
		if (err) {
			pr_err("[GPS]Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(13), err);
		}
		
		 //gpio_set_value(AB8500_PIN_GPIO(13),1);
	}

static int __init cp2_offchip_gpio_init(void)
{
	//if (machine_is_hrefv60() || machine_is_u9540())
	//	ux500_offchip_gpio_init(&cp2_offchip_gpio_cfg);

	return 0;
}
/* Let gpio chip drivers initialize. */
late_initcall(cp2_offchip_gpio_init);
