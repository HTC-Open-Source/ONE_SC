/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * License terms: GNU General Public License (GPL) version 2
 */

#ifndef __BOARD_CP2DTG_H
#define __BOARD_CP2DTG_H

#define SHOW_DEBUG_MSG 0
/* This defines the NOMADIK_NR_GPIO */
#include <linux/mfd/abx500/ab8500-gpio.h>
#include <mach/gpio.h>

#if SHOW_DEBUG_MSG
#define CDBG(fmt, args...) printk("[CAM]" fmt, ##args)
#else
#define CDBG(fmt, args...)	/* Nothing */
#endif

/* Snowball GPIO for MMC card */
#define SNOWBALL_SDMMC_EN_GPIO		217
#define SNOWBALL_SDMMC_1V8_3V_GPIO	228
#define SNOWBALL_SDMMC_CD_GPIO		218

/* Snowball specific GPIO assignments, this board has no GPIO expander */
#define SNOWBALL_ACCEL_INT1_GPIO	163
#define SNOWBALL_ACCEL_INT2_GPIO	164
#define SNOWBALL_MAGNET_DRDY_GPIO	165

/*SIM Card Detection Setting*/
#define CP2DTG_GPIO_SIM1_DETECT_INT     93
#define CP2DTG_GPIO_SIM2_DETECT_INT     209

/* HREFv60-specific GPIO assignments, this board has no GPIO expander */
#define HREFV60_TOUCH_RST_GPIO		143
#define HREFV60_PROX_SENSE_GPIO		217
#define HREFV60_HAL_SW_GPIO		145
#define HREFV60_SDMMC_EN_GPIO		169
#define HREFV60_SDMMC_1V8_3V_GPIO	5
#define HREFV60_SDMMC_CD_GPIO		95
#define HREFV60_ACCEL_INT1_GPIO		82
#define HREFV60_ACCEL_INT2_GPIO		83
#define HREFV60_MAGNET_DRDY_GPIO	32
#define HREFV60_DISP1_RST_GPIO		65
#define HREFV60_DISP2_RST_GPIO		66
#define HREFV60_MMIO_XENON_CHARGE	170
#define HREFV60_XSHUTDOWN_SECONDARY_SENSOR 140
#define HREFV60_CAMERA_FLASH_ENABLE	21
#define XSHUTDOWN_PRIMARY_SENSOR	141
#define XSHUTDOWN_SECONDARY_SENSOR	142
#define CAMERA_FLASH_INT_PIN		7
#define CYPRESS_TOUCH_INT_PIN 84
#define CYPRESS_TOUCH_RST_GPIO 143
#define CYPRESS_SLAVE_SELECT_GPIO 216
/*Sensor Setting*/
#define CP2DTG_GPIO_COMPASS_INT     168
#define CP2DTG_GPIO_GSENSOR_INT     159
#define CP2DTG_EVM_LAYOUTS		{ \
		{ { 0,  1, 0}, { 1,  0,  0}, {0, 0, -1} }, \
		{ { 0, -1, 0}, {-1,  0,  0}, {0, 0,  1} }, \
		{ { 1,  0, 0}, { 0, -1,  0}, {0, 0, -1} }, \
		{ { 1,  0, 0}, { 0,  0,  1}, {0, 1,  0} }  \
					}
#define CP2DTG_EVT_LAYOUTS		{ \
		{ { 0,  1, 0}, { 1,  0,  0}, {0, 0, -1} }, \
		{ { 0, -1, 0}, {-1,  0,  0}, {0, 0,  1} }, \
		{ { 1,  0, 0}, { 0, -1,  0}, {0, 0, -1} }, \
		{ { 1,  0, 0}, { 0,  0,  1}, {0, 1,  0} }  \
					}

/* I2C */
#define CP2_GPIO_I2C0_SCL		147
#define CP2_GPIO_I2C0_SDA		148
#define CP2_GPIO_I2C1_SCL		16
#define CP2_GPIO_I2C1_SDA		17
#define CP2_GPIO_I2C2_SDA		10
#define CP2_GPIO_I2C2_SCL		11

#define CP2DTG_PS_VOUT              167

/* HEADSET DRIVER BEGIN */
#define CP2_AUD_UART_OEz		(192)
#define CP2_AUD_HP_INz			(205)
#define CP2_AUD_REMO_PRESz		(95)
#define CP2_AUD_2V85_EN			AB8500_PIN_GPIO(14)
#define CP2_AUD_UART_SEL		(91)

/* MOP500 generic GPIOs */
#define MOP500_HDMI_RST_GPIO		196

/* GPIOs on the TC35892 expander */
#define GPIO_MAGNET_DRDY		MOP500_EGPIO(1)
#define GPIO_SDMMC_CD			MOP500_EGPIO(3)
#define GPIO_CAMERA_FLASH_ENABLE	MOP500_EGPIO(4)
#define GPIO_MMIO_XENON_CHARGE		MOP500_EGPIO(5)
#define GPIO_PROX_SENSOR		MOP500_EGPIO(7)
#define GPIO_HAL_SENSOR			MOP500_EGPIO(8)
#define GPIO_ACCEL_INT1			MOP500_EGPIO(10)
#define GPIO_ACCEL_INT2			MOP500_EGPIO(11)
#define GPIO_BU21013_CS			MOP500_EGPIO(13)
#define MOP500_DISP2_RST_GPIO		MOP500_EGPIO(14)
#define MOP500_DISP1_RST_GPIO		MOP500_EGPIO(15)

#define GPIO_SDMMC_EN			GPIO200_GPIO
#define GPIO_SDMMC_1V8_3V_SEL		AB8500_PIN_GPIO(35)

struct i2c_board_info;

extern void cp2dtg_sdi_init(void);
extern void cp2dtg_sdi_tc35892_init(void);
extern int cp2dtg_get_acc_id(void);
void __init cp2dtg_u8500uib_init(void);
void __init cp2dtg_stuib_init(void);
void __init cp2dtg_msp_init(void);
void __init cp2dtg_pins_init(void);
void __init cp2dtg_vibra_init(void);
void cp2dtg_cyttsp_init(void);

int msp13_i2s_init(void);
int msp13_i2s_exit(void);

//HTC_WIFI_START
int __init cp2_wifi_init(void);
//HTC_WIFI_END
void __init cp2_gps_init(void);
#endif
