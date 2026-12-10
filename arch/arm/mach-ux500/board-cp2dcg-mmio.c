/*
 * Copyright (C) 2011 ST-Ericsson
 * Author: Joakim Axelsson <joakim.axelsson@stericsson.com> for ST-Ericsson
 * Author: Rajat Verma <rajat.verma@stericsson.com> for ST-Ericsson.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2, as
 * published by the Free Software Foundation.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/regulator/consumer.h>
#include <linux/vmalloc.h>
#include <asm/mach-types.h>
#include <plat/gpio-nomadik.h>
#include <plat/pincfg.h>
#include <mach/gpio.h>
#include <mach/devices.h>
#include <mach/hardware.h>
#include <mach/board_htc.h>
#include "pins-db8500.h"
#include "pins.h"
#include "board-cp2dcg.h"
#include <linux/mmio.h>

static pin_cfg_t i2c2_pins[] = {
	GPIO8_I2C2_SDA | PIN_INPUT_NOPULL,
	GPIO9_I2C2_SCL | PIN_INPUT_NOPULL
};
static pin_cfg_t ipi2c_pins[] = {
	GPIO8_IPI2C_SDA | PIN_INPUT_NOPULL,
	GPIO9_IPI2C_SCL | PIN_INPUT_NOPULL
};
static pin_cfg_t i2c_disable_pins[] = {
	GPIO8_GPIO | PIN_OUTPUT_LOW,
	GPIO9_GPIO | PIN_OUTPUT_LOW
};
static pin_cfg_t xshutdown_host_activeapio7[] = {
	//GPIO7_GPIO   | PIN_OUTPUT_HIGH //HTC-CAM Disable GPIO6,7 because of no 2nd cam chuck
};
/* Defines mode and value of the gpio when enabeling xshutdown by host */
static pin_cfg_t xshutdown_host[] = {
#ifdef CONFIG_EVT  //HTC_CAM_ADD Chuck define the EVT compile option
	GPIO149_GPIO | PIN_OUTPUT_LOW,
#else
	#ifdef CONFIG_REWORKED_EVM
	GPIO81_GPIO | PIN_OUTPUT_LOW,
	#else	
	GPIO94_GPIO | PIN_OUTPUT_LOW,  /* gpio MAIN_CAM_PD  disabled => set output low  */ //HTC_CAM_MOD chuck
	#endif
#endif	
	GPIO203_GPIO | PIN_OUTPUT_LOW,  /* gpio VCM_PD       disabled => set output low  */
	//GPIO6_GPIO   | PIN_OUTPUT_LOW, /* gpio CAM2_STANDBY disabled => set output high */
	//GPIO7_GPIO   | PIN_OUTPUT_LOW   /* gpio CAM2_RST     disabled => set output low  */
};
/* Defines mode and value of the gpio when enabeling xshutdown by XP70 fw */
static pin_cfg_t xshutdown_fw[] = {
#ifdef CONFIG_EVT
	GPIO149_IP_GPIO0,
#else	
	#ifdef CONFIG_REWORKED_EVM
	GPIO81_IP_GPIO5,
	#else
	GPIO94_KP_O7,              /* ip_gpio MAIN_CAM_PD                             */	//HTC_CAM_MOD chuck
	#endif
#endif	
	GPIO203_GPIO,  		/* gpio    VCM_PD       disabled => set output low  */
	//GPIO6_GPIO   | PIN_OUTPUT_LOW, /* gpio    CAM2_STANDBY disabled => set output high */
	//GPIO7_GPIO   | PIN_OUTPUT_LOW   /* gpio    CAM2_RST     disabled => set output low  */
};
/* Defines mode and value of the gpio when disabeling xshudown*/
static pin_cfg_t xshutdown_disable[] = {
#ifdef CONFIG_EVT
	GPIO149_GPIO | PIN_OUTPUT_LOW,
#else	
	#ifdef CONFIG_REWORKED_EVM
	GPIO81_GPIO | PIN_OUTPUT_LOW,
	#else
	GPIO94_GPIO | PIN_OUTPUT_LOW,  /* gpio MAIN_CAM_PD  disabled => set output low  *///HTC_CAM_MOD chuck
	#endif
#endif	
	GPIO203_GPIO | PIN_OUTPUT_LOW,  /* gpio VCM_PD       disabled => set output low  */
	//GPIO6_GPIO   | PIN_OUTPUT_LOW, /* gpio CAM2_STANDBY disabled => set output high */
	//GPIO7_GPIO   | PIN_OUTPUT_LOW   /* gpio CAM2_RST     disabled => set output low  */
};

struct mmio_board_data{
	int number_of_regulators;
	struct regulator **mmio_regulators;
	/* Pin configs  */
	int xenon_charge;
	struct mmio_gpio xshutdown_pins[CAMERA_SLOT_END];
	/* Internal clocks */
	struct clk *clk_ptr_bml;
	struct clk *clk_ptr_ipi2c;
	/* External clocks */
	struct clk *clk_ptr_ext[CAMERA_SLOT_END];
};

/* Fill names of regulators required for powering up the
 * camera sensor in below array */
/*static char *regulator_names[] = {"v-mmio-camera" , "v-ana"};*/
//static char *regulator_names[] = {"v-ana"};//org correct setting
//HTC_CAM use the DV20 regulator


static char *regulator_names_xa[] = {"vaux12v5" , "vddcsi1v2", "v-camio-1v8"};//HTC_CAM_MOD chuck add 1V8

static char *regulator_names_xb[] = {"vaux12v5" , "vddcsi1v2"};

/*  HTC_DISP_ADD chris_lu Fix display abnormal in continuous shoot mode of camera */
static bool mmio_power_enabled = false;
/* This function is used to translate the physical GPIO used for reset GPIO
 * to logical IPGPIO that needs to be communicated to Firmware. so that
 * firmware can control reset GPIO of a RAW Bayer sensor */
static int mmio_get_ipgpio(struct mmio_platform_data *pdata, int gpio,
			   int *ip_gpio)
{
	int err = 0;
	CDBG("chuck-mmio_get_ipgpio + , gpio= %d\n",gpio);
	dev_dbg(pdata->dev, "%s() : IPGPIO requested for %d", __func__, gpio);
	switch (gpio) {
	case 67:
	case 140:
		*ip_gpio = 7;
		break;
	case 5:
	case 66:
		*ip_gpio = 6;
		break;
	case 81:
	case 65:
		*ip_gpio = 5;
		break;
	case 80:
	case 64:
		*ip_gpio = 4;
		break;
	case 10:
	case 79:
	case 142:
		*ip_gpio = 3;
		break;
	case 11:
	case 78:
	case 141:
		*ip_gpio = 2;
		break;
	case 7:
	case 150:
		*ip_gpio = 1;
		break;
	case 6:
	case 149:
#ifdef CONFIG_REWORKED_EVM
#else	
	case 94:	
#endif	
		*ip_gpio = 0;
		break;
	default:
		*ip_gpio = -1;
		err = -1;
		break;
	}
	CDBG("chuck-mmio_get_ipgpio, *ip_gpio=%d - \n",*ip_gpio);
	return err;
}

static int mmio_clock_init(struct mmio_platform_data *pdata)
{
	int err;
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_clock_init +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);

	extra->clk_ptr_bml = clk_get_sys("bml", NULL);
	if (IS_ERR(extra->clk_ptr_bml)) {
		err = PTR_ERR(extra->clk_ptr_bml);
		dev_err(pdata->dev, "Error %d getting clock 'bml'\n", err);
		goto err_bml_clk;
	}
	extra->clk_ptr_ipi2c = clk_get_sys("ipi2", NULL);
	if (IS_ERR(extra->clk_ptr_ipi2c)) {
		err = PTR_ERR(extra->clk_ptr_ipi2c);
		dev_err(pdata->dev, "Error %d getting clock 'ipi2'\n", err);
		goto err_ipi2c_clk;
	}
	extra->clk_ptr_ext[PRIMARY_CAMERA] = clk_get_sys("pri-cam", NULL);
	if (IS_ERR(extra->clk_ptr_ext[PRIMARY_CAMERA])) {
		err = PTR_ERR(extra->clk_ptr_ext[PRIMARY_CAMERA]);
		dev_err(pdata->dev, "Error %d getting clock 'pri-cam'\n", err);
		goto err_pri_ext_clk;
	}
	extra->clk_ptr_ext[SECONDARY_CAMERA] = clk_get_sys("sec-cam", NULL);
	if (IS_ERR(extra->clk_ptr_ext[SECONDARY_CAMERA])) {
		err = PTR_ERR(extra->clk_ptr_ext[SECONDARY_CAMERA]);
		dev_err(pdata->dev, "Error %d getting clock 'sec-cam'\n", err);
		goto err_sec_ext_clk;
	}
	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
	CDBG("chuck-mmio_clock_init -\n");
	return 0;
err_sec_ext_clk:
	clk_put(extra->clk_ptr_ext[PRIMARY_CAMERA]);
err_pri_ext_clk:
	clk_put(extra->clk_ptr_ipi2c);
err_ipi2c_clk:
	clk_put(extra->clk_ptr_bml);
err_bml_clk:
	return err;
}
static void mmio_clock_exit(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_clock_exit +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	clk_put(extra->clk_ptr_bml);
	clk_put(extra->clk_ptr_ipi2c);
	clk_put(extra->clk_ptr_ext[PRIMARY_CAMERA]);
	clk_put(extra->clk_ptr_ext[SECONDARY_CAMERA]);
	CDBG("chuck-mmio_clock_exit -\n");
}


static int mmio_pin_cfg_init(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_pin_cfg_init +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
#ifdef CONFIG_EVT
	extra->xshutdown_pins[PRIMARY_CAMERA].gpio = 149;
#else	
	#ifdef CONFIG_REWORKED_EVM
	extra->xshutdown_pins[PRIMARY_CAMERA].gpio = 81;
	#else
	extra->xshutdown_pins[PRIMARY_CAMERA].gpio = 94;//HTC_CAM_MOD chuck
	#endif
#endif	
	extra->xshutdown_pins[PRIMARY_CAMERA].active_high = 1;
	extra->xshutdown_pins[PRIMARY_CAMERA].udelay = 0;

	extra->xshutdown_pins[SECONDARY_CAMERA].gpio = 7;
	extra->xshutdown_pins[SECONDARY_CAMERA].active_high = 1;
	extra->xshutdown_pins[SECONDARY_CAMERA].udelay = 0;

	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
	CDBG("chuck-mmio_pin_cfg_init -\n");
	return 0;
}

static void mmio_pin_cfg_exit(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_pin_cfg_exit +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	gpio_free(extra->xenon_charge);
	CDBG("chuck-mmio_pin_cfg_exit -\n");
}

/* For now, both sensors on HREF have some power up sequence. If different
 * sequences are needed for primary and secondary sensors, it can be
 * implemented easily. Just use camera_slot field of mmio_platform_data
 * to determine which camera needs to be powered up */
static int mmio_power_init(struct mmio_platform_data *pdata)
{
	int err = 0, i = 0;
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_power_init +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
        
        
	extra->number_of_regulators = htc_get_pcbid()?
		sizeof(regulator_names_xb)/	sizeof(regulator_names_xb[0]):
		sizeof(regulator_names_xa)/	sizeof(regulator_names_xa[0]);
		
   
	extra->mmio_regulators =
	    kzalloc(sizeof(struct regulator *) * extra->number_of_regulators,
		    GFP_KERNEL);
	if (!extra->mmio_regulators) {
		dev_err(pdata->dev , "Error while allocating memory for mmio"
				"regulators\n");
		err = -ENOMEM;
		goto err_no_mem_reg;
	}
	for (i = 0; i <
		extra->number_of_regulators; i++) {
 
		extra->mmio_regulators[i] =htc_get_pcbid()?
			regulator_get(pdata->dev,regulator_names_xb[i]):
     		regulator_get(pdata->dev,regulator_names_xa[i]);
		if (IS_ERR(extra->mmio_regulators[i])) {
			err = PTR_ERR(extra->mmio_regulators[i]);
			dev_err(pdata->dev , "Error %d getting regulator '%s'"
			"\n", err, htc_get_pcbid()?regulator_names_xb[i]:regulator_names_xa[i]);
			goto err_regulator;
		}
	}
	/*
	 * Request GPIO pins we are using for power.
	 */
	/* AB500 GPIO_9 (CAM_VCM2V85_EN)*/
	dev_dbg(pdata->dev , "Request CAM_VCM2V85_EN gpio %d.\n", AB8500_PIN_GPIO(9));
	err = gpio_request(AB8500_PIN_GPIO(9), "CAM_VCM2V85_EN");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(9));
		goto err_vcm_2V85;
	}
#ifdef CONFIG_REWORKED_EVM
	/* AB500 GPIO_13 (V_CAMIO_1V8_EN)*/ //HTC_CAM_MOD chuck add for Xb config
	if(htc_get_pcbid()){//If the EVT-XB exists
		dev_dbg(pdata->dev, "Request V_CAMIO_1V8_EN gpio %d.\n", AB8500_PIN_GPIO(13));
		err = gpio_request(AB8500_PIN_GPIO(13), "V_CAMIO_1V8_EN");
		if (err) {
			dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(13));
			goto err_camio_1V8;
		}
		
	}
#else
	/* AB500 GPIO_6 (V_CAMIO_1V8_EN)*/
	dev_dbg(pdata->dev, "Request V_CAMIO_1V8_EN gpio %d.\n", AB8500_PIN_GPIO(6));
	err = gpio_request(AB8500_PIN_GPIO(6), "V_CAMIO_1V8_EN");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(6));
		goto err_camio_1V8;
	}
#endif	
	dev_dbg(pdata->dev , "Request V_CAM_D1V8_EN gpio %d.\n", AB8500_PIN_GPIO(7));
	err = gpio_request(AB8500_PIN_GPIO(7), "V_CAM_D1V8_EN");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(7));
		goto err_cam_d1V8;
	}

	/* AB500 GPIO_8 (CAM_A2V8_EN)*/
	dev_dbg(pdata->dev , "Request CAM_A2V8_EN gpio %d.\n", AB8500_PIN_GPIO(8));
	err = gpio_request(AB8500_PIN_GPIO(8), "CAM_A2V8_EN");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(8));
		goto err_cam_a2V8;
	}	
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck enable for 3H2    
	/* AB500 GPIO_11 (CAM_1V2_EN)*/
	dev_dbg(pdata->dev , "Request CAM_1V2_EN gpio %d.\n", AB8500_PIN_GPIO(11));
	err = gpio_request(AB8500_PIN_GPIO(11), "CAM_1V2_EN");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", AB8500_PIN_GPIO(11));
		goto err_cam_d1V2;
	}
#endif
	/*
	 * Request GPIO pins we are using for primary camera.
	 */
#ifdef CONFIG_REWORKED_EVM
	/* GPIO_81 (MAIN_CAM_PD)*/ //HTC_CAM chuck disable it It will be controlled by ISP_FW
	/*dev_dbg(pdata->dev , "Request MAIN_CAM_PD gpio %d.\n", 81);//HTC_CAM_MOD chuck
	err = gpio_request(81, "MAIN_CAM_PD");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", 81);//HTC_CAM_MOD chuck
		goto err_main_cam_pd;
	}*/
#else	 
	/* GPIO_94 (MAIN_CAM_PD)*/
	dev_dbg(pdata->dev , "Request MAIN_CAM_PD gpio %d.\n", 94);//HTC_CAM_MOD chuck
	err = gpio_request(94, "MAIN_CAM_PD");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", 94);//HTC_CAM_MOD chuck
		goto err_main_cam_pd;
	}
#endif
	/* GPIO_203 (VCM_PD)*/
	dev_dbg(pdata->dev , "Request VCM_PD gpio %d.\n", 203);
	err = gpio_request(203, "VCM_PD");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", 203);
		goto err_vcm_pd;
	}
#if 0//HTC_CAM Disable CAM2 request
	/*
	 * Request GPIO pins we are using for secondary camera.
	 */
	/* GPIO_6 (CAM2_STANDBY)*/
	dev_dbg(pdata->dev , "Request CAM2_STANDBY gpio %d.\n", 6);
	err = gpio_request(6, "CAM2_STANDBY");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", 6);
		goto err_cam2_stby;
	}

	/* GPIO_7 (CAM2_RST)*/
	dev_dbg(pdata->dev , "Request CAM2_RST gpio %d.\n", 7);
	err = gpio_request(7, "CAM2_RST");
	if (err) {
		dev_err(pdata->dev, "Unable to get GPIO %d \n", 7);
		goto err_cam2_rst;
	}
	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
#endif	
	CDBG("chuck-mmio_power_init -\n");
	return 0;
#if 0//HTC_CAM Disable CAM2
err_cam2_rst:
	gpio_free(7);
err_cam2_stby:
	gpio_free(6);
#endif	
err_vcm_pd:
	gpio_free(203);
err_main_cam_pd:
#ifdef CONFIG_REWORKED_EVM
	//gpio_free(81);//HTC_CAM_MOD chuck
#else
	gpio_free(94);//HTC_CAM_MOD chuck
#endif	
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck Enable for 3H2	
err_cam_d1V2:
	gpio_free(AB8500_PIN_GPIO(11));
#endif	
err_cam_a2V8:
	gpio_free(AB8500_PIN_GPIO(8));
err_cam_d1V8:
	gpio_free(AB8500_PIN_GPIO(7));
#ifdef CONFIG_REWORKED_EVM
if(htc_get_pcbid()){
err_camio_1V8://HTC_CAM chuck xb
	gpio_free(AB8500_PIN_GPIO(13));
}
#else
err_camio_1V8:
	gpio_free(AB8500_PIN_GPIO(6));
#endif	
err_vcm_2V85:
	gpio_free(AB8500_PIN_GPIO(9));
err_reg_v_ana:
err_regulator:
	/* Return regulators we have already requested */
	while (i--)
		regulator_put(extra->mmio_regulators[i]);
	kfree(extra->mmio_regulators);
err_no_mem_reg:
	return err;
}
static void mmio_power_exit(struct mmio_platform_data *pdata)
{
	int i = 0;
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_power_exit +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	for (i = 0; i < extra->number_of_regulators; i++)
	/*
	 * Release regulators.
	 */
		regulator_put(extra->mmio_regulators[i]);
	kfree(extra->mmio_regulators);
	/*
	 * Release GPIO pins.
	 */
#if 0//HTC_CAM Disable CAM2	 
	gpio_free(7);//HTC_CAM_START chuck 
	gpio_free(6);
#endif	
	gpio_free(203);
#ifdef CONFIG_REWORKED_EVM
#else
	gpio_free(94);//HTC_CAM_END	
#endif	
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck Enable for 3H2	 
	gpio_free(AB8500_PIN_GPIO(11));
#endif
	gpio_free(AB8500_PIN_GPIO(8));
	gpio_free(AB8500_PIN_GPIO(7));
#ifdef CONFIG_REWORKED_EVM
	if(htc_get_pcbid()){//HTC_CAM_START chuck add power_exit for XB
	gpio_free(AB8500_PIN_GPIO(13));	
	}
#else
	gpio_free(AB8500_PIN_GPIO(6));
#endif
	gpio_free(AB8500_PIN_GPIO(9));
	CDBG("chuck-mmio_power_exit -\n");
}

static int mmio_platform_init(struct mmio_platform_data *pdata)
{
	int err = 0;
	struct mmio_board_data *extra = NULL;
	CDBG("chuck-mmio_platform_init +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	/* Alloc memory for our own extra data */
	extra = kzalloc(sizeof(struct mmio_board_data), GFP_KERNEL);
	if (!extra) {
		dev_err(pdata->dev, "%s: memory alloc failed for "
		"mmio_board_data\n", __func__);
		err = -ENOMEM;
		goto err_no_mem_extra;
	}
	/* Hook the data for other callbacks to use */
	pdata->extra = extra;

	err = mmio_power_init(pdata);
	if (err)
		goto err_regulator;
	err = mmio_clock_init(pdata);
	if (err)
		goto err_clock;
	err = mmio_pin_cfg_init(pdata);
	if (err)
		goto err_pin_cfg;
	/* Store logical IPGPIO for physical reset GPIOs used */
	err = mmio_get_ipgpio(pdata,
		extra->xshutdown_pins[PRIMARY_CAMERA].gpio,
		&(pdata->reset_ipgpio[PRIMARY_CAMERA]));
	if (err) {
		dev_err(pdata->dev, "Error getting ipgpio for pri cam\n");
		goto err_ipgpio;
	}

   /* Only mandatory if secondary sensor is manage by the XP70 fw*/
   /*

	err = mmio_get_ipgpio(pdata,
		extra->xshutdown_pins[SECONDARY_CAMERA].gpio,
		&(pdata->reset_ipgpio[SECONDARY_CAMERA]));
	if (err) {
		dev_err(pdata->dev, "Error getting ipgpio for sec cam\n");
		goto err_ipgpio;
	}
   */
	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
    CDBG("chuck-mmio_platform_init -\n");
	return 0;
err_ipgpio:
	mmio_pin_cfg_exit(pdata);
err_pin_cfg:
	mmio_clock_exit(pdata);
err_clock:
	mmio_power_exit(pdata);
err_regulator:
	kfree(extra);
err_no_mem_extra:
	return err;
}
static void mmio_platform_exit(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_platform_exit +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	mmio_power_exit(pdata);
	mmio_clock_exit(pdata);
	mmio_pin_cfg_exit(pdata);
	kfree(extra);
	pdata->extra = NULL;
	CDBG("chuck-mmio_platform_exit -\n");
}

/*
 * Execute all necessary gpio sequence for primary
 * camera before enabeling the primary xshudown pin.
 */
static int mmio_set_primary_hwif(struct mmio_platform_data *pdata)
{
	int err = 0;
    CDBG("chuck-mmio_set_primary_hwif +\n");
	/* GPIO_203 (VCM_PD); Output direction and set to 1*/
	dev_dbg(pdata->dev, "Enable VCM_PD gpio %d.\n", 203);
	//HTC_CAM chuck make VCM low acorrding to the timing diagram.
	err = gpio_direction_output(203, 1);//GPIO_HIGH
	if (err)
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", 203, err);
    CDBG("chuck-mmio_set_primary_hwif -\n");
	return err;
}

/*
 * Execute all necessary gpio sequence for secondary
 * camera before enabeling the secondary xshudown pin.
 */
static int mmio_set_secondary_hwif(struct mmio_platform_data *pdata)
{
	int err = 0;
    CDBG("chuck-mmio_set_secondary_hwif +\n");
#if 0 //HTC_CAM_MARK disable CAM2 request	
	/* GPIO_6 (CAM2_STANDBY); Output direction and set to 0*/
	dev_dbg(pdata->dev, "Enable CAM2_STANDBY gpio %d.\n", 6);
	err = gpio_direction_output(6, 0);//GPIO_LOW
	if (err)
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", 6, err);
#endif	
    CDBG("chuck-mmio_set_secondary_hwif -\n");
	return err;
}

/* Execute the camera/sensor power supply sequence */
static int mmio_power_enable(struct mmio_platform_data *pdata)
{
	int err = 0, i = 0;
	struct mmio_board_data *extra = pdata->extra;

	/*  HTC_DISP_ADD chris_lu Fix display abnormal in continuous shoot mode of camera */
	if (mmio_power_enabled) return;

	CDBG("chuck-mmio_power_enable +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	/*
	 * Enable gpio pins.
	 */
	/* AB500 GPIO_9 (CAM_VCM2V85_EN); Output direction and set to 1 to enabled power*/
	dev_dbg(pdata->dev, "Enable CAM_VCM2V85_EN gpio %d.\n", AB8500_PIN_GPIO(9));
	err = gpio_direction_output(AB8500_PIN_GPIO(9), 1);//GPIO_HIGH
	if (err) {
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(9), err);
		goto err_vcm_2V85;
	}

	
	/* AB500 GPIO_7 (V_CAM_D1V8_EN); Output direction and set to 1 to enabled power*/
	dev_dbg(pdata->dev, "Enable V_CAM_D1V8_EN gpio %d.\n", AB8500_PIN_GPIO(7));
	err = gpio_direction_output(AB8500_PIN_GPIO(7), 1);//GPIO_HIGH
	if (err) {
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(7), err);
		goto err_cam_d1V8;
	}

	/* AB500 GPIO_8 (CAM_A2V8_EN); Output direction and set to 1 to enabled power*/
	dev_dbg(pdata->dev, "Enable CAM_A2V8_EN gpio %d.\n", AB8500_PIN_GPIO(8));
	err = gpio_direction_output(AB8500_PIN_GPIO(8), 1);//GPIO_HIGH
	if (err) {
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(8), err);
		goto err_cam_a2V8;
	}
	/* AB500 GPIO_6 (V_CAMIO_1V8_EN); Output direction and set to 1 to enabled power*/ //HTC_CAM_START chuck appy the correct power-up sequence
#ifdef CONFIG_REWORKED_EVM
	if(htc_get_pcbid()){
	    //Add test for XB, HTC_CAM_MOD chuck
	    dev_dbg(pdata->dev, "Enable V_CAMIO_1V8_EN gpio %d.\n", AB8500_PIN_GPIO(13));
		err = gpio_direction_output(AB8500_PIN_GPIO(13), 1);//GPIO_HIGH
		if (err) {
			CDBG("chuck-mmio_power_enable_NG, err=%d\n", err);
			dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(13), err);
			goto err_camio_1V8;
		}
		
	}
#else	
	dev_dbg(pdata->dev, "Enable V_CAMIO_1V8_EN gpio %d.\n", AB8500_PIN_GPIO(6));
	err = gpio_direction_output(AB8500_PIN_GPIO(6), 1);//GPIO_HIGH
	if (err) {
		CDBG("chuck-mmio_power_enable_NG, err=%d\n", err);
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(6), err);
		goto err_camio_1V8;
	}
    CDBG("chuck-mmio_power_enable, err=%d\n", err);//HTC_CAM_END chuck
#endif	
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck Enable for 3H2	
	/* AB500 GPIO_11(CAM_1V2_EN); Output direction and set to 1 to enabled power*/
	dev_dbg(pdata->dev, "Enable CAM_1V2_EN gpio %d.\n", AB8500_PIN_GPIO(11));
	err = gpio_direction_output(AB8500_PIN_GPIO(11), 1);
	if (err) {
		dev_err(pdata->dev, "Unable to set GPIO %d in output mode, err %d\n", AB8500_PIN_GPIO(11), err);
		goto err_cam_1V2;
	}
#endif	

	/* Enable the regulators */
	for (i = 0; i < extra->number_of_regulators; i++) {
		err = regulator_enable(extra->mmio_regulators[i]);
		if (IS_ERR(extra->mmio_regulators[i])) {
			err = PTR_ERR(extra->mmio_regulators[i]);
			dev_err(pdata->dev , "Error %d enabling regulator '%s'"
			"\n", err, htc_get_pcbid()?regulator_names_xb[i]:regulator_names_xa[i]);
			goto err_regulator;
		}
	}
#ifdef CONFIG_REWORKED_EVM
    if(!htc_get_pcbid()){//if EVT-XB does not exist
    
		regulator_set_voltage(extra->mmio_regulators[2], 1800000, 1800000);//HTC_CAM_ADD chuck for change AB8500_GPIO_6 to aux3
    }
#endif
	if (pdata->camera_slot == PRIMARY_CAMERA)
		mmio_set_primary_hwif(pdata);
	else
		mmio_set_secondary_hwif(pdata);

	if (pdata->camera_slot == PRIMARY_CAMERA) {
		dev_dbg(pdata->dev , "Board %s() Enter PRIMARY_CAMERA\n", __func__);
		mmio_set_primary_hwif(pdata);
	} else {
		dev_dbg(pdata->dev , "Board %s() Enter SECONDARY_CAMERA\n", __func__);
		mmio_set_secondary_hwif(pdata);
	}
	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
	CDBG("chuck-mmio_power_enable -\n");

	/*  HTC_DISP_ADD chris_lu Fix display abnormal in continuous shoot mode of camera */
	mmio_power_enabled = true;

	return 0;
err_regulator:
	/* Disable regulators we already enabled */
	while (i--)
		regulator_disable(extra->mmio_regulators[i]);
err_vcm_2V85:
err_cam_a2V8:
err_cam_d1V8:
err_camio_1V8:
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck Enable for 3H2
err_cam_1V2:
#endif
err_reg_v_ana:
	return err;
}

static void mmio_power_disable(struct mmio_platform_data *pdata)
{
	int i;
	struct mmio_board_data *extra = pdata->extra;

	/*  HTC_DISP_ADD chris_lu Fix display abnormal in continuous shoot mode of camera */
	if (!mmio_power_enabled) return;

	CDBG("chuck-mmio_power_disable +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);

	/*
	 * Disable gpio pins.
	 */
#ifdef CONFIG_S5K3H2YX //HTC_CAM chuck Enable for 3H2
	gpio_set_value(AB8500_PIN_GPIO(11), 0);
#endif
#ifdef CONFIG_REWORKED_EVM
	if(htc_get_pcbid()){
	gpio_set_value(AB8500_PIN_GPIO(13), 0);//HTC_CAM_Chuck xb add
	
	}
#else
	gpio_set_value(AB8500_PIN_GPIO(6), 0);//GPIO_LOW //HTC_CAM_MOD chuck apply the correct power-up sequence
#endif	
#ifndef CONFIG_SENSOR_USE_OV5693
	gpio_set_value(AB8500_PIN_GPIO(8), 0);//GPIO_LOW
	gpio_set_value(AB8500_PIN_GPIO(7), 0);//GPIO_LOW	
	gpio_set_value(AB8500_PIN_GPIO(9), 0);//GPIO_LOW
	/* Disable the regulators */
	for (i = 0; i < extra->number_of_regulators; i++)
		regulator_disable(extra->mmio_regulators[i]);
	/*Disable Xenon Charge
	gpio_set_value(extra->xenon_charge, 0);
	*/
#else
	gpio_set_value(AB8500_PIN_GPIO(8), 0);//GPIO_LOW
	msleep(10); 
	gpio_set_value(AB8500_PIN_GPIO(7), 0);//GPIO_LOW	
	/* Disable the regulators */
	for (i = 0; i < extra->number_of_regulators; i++)
		regulator_disable(extra->mmio_regulators[i]);
	/*Disable Xenon Charge
	gpio_set_value(extra->xenon_charge, 0);
	*/
	gpio_set_value(AB8500_PIN_GPIO(9), 0);//GPIO_LOW
#endif
	CDBG("chuck-mmio_power_disable -\n");

	/*  HTC_DISP_ADD chris_lu Fix display abnormal in continuous shoot mode of camera */
	mmio_power_enabled = false;
}
static int mmio_clock_enable(struct mmio_platform_data *pdata)
{
	int err = 0;
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_clock_enable +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	/* Enable internal clocks */
	err = clk_enable(extra->clk_ptr_bml);
	if (err) {
		dev_err(pdata->dev, "Error activating bml clock %d\n", err);
		goto err_bml_clk;
	}
	err = clk_enable(extra->clk_ptr_ipi2c);
	if (err) {
		dev_err(pdata->dev, "Error activating i2c2 clock %d\n", err);
		goto err_ipi2c_clk;
	}
	/* Enable appropriate external clock */
	err = clk_enable(extra->clk_ptr_ext[pdata->camera_slot]);
	if (err) {
		dev_err(pdata->dev, "Error activating clock for sensor %d, err"
			"%d\n", pdata->camera_slot, err);
		goto err_ext_clk;
	}
	dev_dbg(pdata->dev , "Board %s() Exit\n", __func__);
	CDBG("chuck-mmio_clock_enable -\n");
	return 0;
err_ext_clk:
	clk_disable(extra->clk_ptr_ipi2c);
err_ipi2c_clk:
	clk_disable(extra->clk_ptr_bml);
err_bml_clk:
	return err;
}

static void mmio_clock_disable(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_clock_disable +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	clk_disable(extra->clk_ptr_bml);
	clk_disable(extra->clk_ptr_ipi2c);
#ifndef CONFIG_SENSOR_USE_OV5693		
	clk_disable(extra->clk_ptr_ext[pdata->camera_slot]);
#endif	
	CDBG("chuck-mmio_clock_disable -\n");
}


static int mmio_config_xshutdown_pins(struct mmio_platform_data *pdata,
				      enum mmio_select_xshutdown_t select,
				      int is_active_high)
{
	int err = 0;
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_config_xshutdown_pins +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	switch (select) {
	case MMIO_ENABLE_XSHUTDOWN_HOST:
	//Simon Not sure
	{
		if(is_active_high)
			err = nmk_config_pins(xshutdown_host_activeapio7, ARRAY_SIZE(xshutdown_host_activeapio7));
		else
		    err = nmk_config_pins(xshutdown_host, ARRAY_SIZE(xshutdown_host));
		break;
	}
	//End
	case MMIO_ENABLE_XSHUTDOWN_FW:
		err = nmk_config_pins(xshutdown_fw, ARRAY_SIZE(xshutdown_fw));
		break;
	case MMIO_DISABLE_XSHUTDOWN:
		err = nmk_config_pins(xshutdown_disable, ARRAY_SIZE(xshutdown_disable));
		break;
	default:
		break;
	}
	if (err)
		dev_dbg(pdata->dev , "Error configuring xshutdown, err = %d\n",
		err);
	CDBG("chuck-mmio_config_xshutdown_pins -\n");
	return err;
}
static void mmio_set_xshutdown(struct mmio_platform_data *pdata)
{
	struct mmio_board_data *extra = pdata->extra;
	CDBG("chuck-mmio_set_xshutdown +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);

if(pdata->camera_slot == PRIMARY_CAMERA){
	CDBG("chuck Board %s() Enter PRIMARY_CAMERA\n", __func__);
	mmio_set_primary_hwif(pdata);
}
else{
	CDBG("chuck Board %s() Enter SECONDARY_CAMERA\n", __func__);
	mmio_set_secondary_hwif(pdata);
}
	gpio_set_value(extra->xshutdown_pins[pdata->camera_slot].gpio ,
		(extra->xshutdown_pins[pdata->camera_slot].active_high ? 1 :
		0));
	udelay(extra->xshutdown_pins[pdata->camera_slot].udelay);
	CDBG("chuck-mmio_set_xshutdown -\n");
}
static int mmio_config_i2c_pins(struct mmio_platform_data *pdata,
				enum mmio_select_i2c_t select)
{
	int err = 0;
	int err6 = 0;
	int err7 = 0;
	CDBG("chuck-mmio_config_i2c_pins +\n");
	dev_dbg(pdata->dev , "Board %s() Enter\n", __func__);
	switch (select) {
	case MMIO_ACTIVATE_I2C_HOST:
#ifdef CONFIG_REWORKED_EVM
#else
	dev_dbg(pdata->dev, "Enable V_CAMIO_1V8_EN gpio6 %d.\n", AB8500_PIN_GPIO(6));
	err6 = gpio_direction_output(AB8500_PIN_GPIO(6), 1);//GPIO_HIGH
#endif	
	dev_dbg(pdata->dev, "Enable V_CAMIO_1V8_EN gpio7 %d.\n", AB8500_PIN_GPIO(7));
	err7 = gpio_direction_output(AB8500_PIN_GPIO(7), 1);//GPIO_HIGH
#ifdef CONFIG_REWORKED_EVM
#else
	if (err6) {
		dev_err(pdata->dev, "Unable to set GPIO6 %d in output mode, err %d\n", AB8500_PIN_GPIO(6), err);
		goto err_camio_1V8;
	}
#endif	
	if (err7) {
		dev_err(pdata->dev, "Unable to set GPIO7 %d in output mode, err %d\n", AB8500_PIN_GPIO(7), err);
		goto err_camio_1V8;
	}
		err = nmk_config_pins(i2c2_pins, ARRAY_SIZE(i2c2_pins));
		break;
	case MMIO_ACTIVATE_IPI2C2:
#ifdef CONFIG_REWORKED_EVM
#else
// HTC_CSP_START, We need to enable 1V8 while I2C2 active.
	dev_dbg(pdata->dev, "Disable V_CAMIO_1V8_EN gpio %d.\n", AB8500_PIN_GPIO(6));
	err6 = gpio_direction_output(AB8500_PIN_GPIO(6), 0);//GPIO_LOW
#endif	
	dev_dbg(pdata->dev, "Disable V_CAMIO_1V8_EN gpio7 %d.\n", AB8500_PIN_GPIO(7));
	err7 = gpio_direction_output(AB8500_PIN_GPIO(7), 0);//GPIO_LOW
#ifdef CONFIG_REWORKED_EVM
#else
	    if (err6) {
		dev_err(pdata->dev, "Unable to set GPIO6 %d in output mode, err %d\n", AB8500_PIN_GPIO(6), err);
		goto err_camio_1V8;
	    }
#endif		
		if (err7) {
		dev_err(pdata->dev, "Unable to set GPIO7 %d in output mode, err %d\n", AB8500_PIN_GPIO(7), err);
		goto err_camio_1V8;
		}
		err = nmk_config_pins(ipi2c_pins, ARRAY_SIZE(ipi2c_pins));
		break;
	case MMIO_DEACTIVATE_I2C:
		err = nmk_config_pins(i2c_disable_pins,
			ARRAY_SIZE(i2c_disable_pins));
		break;
	default:
		break;
	}

    CDBG("chuck-mmio_config_i2c_pins -, err=%d, err6=%d,err7=%d\n",err,err6,err7);
	err_camio_1V8:
		/*gpio_free(AB8500_PIN_GPIO(6));*/
		/*gpio_free(AB8500_PIN_GPIO(7));*/

	return err;
}
static struct mmio_platform_data mmio_config = {
	.platform_init = mmio_platform_init,
	.platform_exit = mmio_platform_exit,
	.power_enable = mmio_power_enable,
	.power_disable = mmio_power_disable,
	.clock_enable = mmio_clock_enable,
	.clock_disable = mmio_clock_disable,
	.config_i2c_pins = mmio_config_i2c_pins,
	.config_xshutdown_pins = mmio_config_xshutdown_pins,
	.set_xshutdown = mmio_set_xshutdown,
	.sia_base = U8500_SIA_BASE,
	.cr_base = U8500_CR_BASE
};

struct platform_device ux500_mmio_device = {
	.name = MMIO_NAME,
	.id = -1,
	.dev = {
		.platform_data = &mmio_config,
	}
};
