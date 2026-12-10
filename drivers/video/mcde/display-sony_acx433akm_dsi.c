/*
 * Copyright (C) ST-Ericsson SA 2011
 *
 * MCDE display DSI driver for Sony ACX433AKM
 *
 *  for ST-Ericsson.
 *
 * License terms: GNU General Public License (GPL), version 2.
 */

#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <plat/pincfg.h>
#include <video/mcde_display.h>
#include <video/mcde_display-sony_acx433akm_dsi.h>
#include <video/disp_log_prefix_overwrite.h>
#include <video/mcde_dss.h>
#include <plat/gpio-nomadik.h>

#define VID_MODE_REFRESH_RATE 60

#define DCS_CMD_SET_LED_CTRL		0x53
#define DCS_CMD_SET_BRI			0x51
#define DCS_CMD_WRITE_VIDEO_MODE_ENTER	0xFD
#define DCS_CMD_WRITE_VIDEO_MODE_EXIT	0xFE
#define MAX_COMMAND_SIZE 54

static struct mcde_display_device *mcde_disp_dev;

enum {
	AUO_NOVATEK_NT35512,
	JDI_NOVATEK_NT35512,
} lcm_vendor;

/*
 * Panel initial table
 */
struct panel_init_value {
	u8 reg;
	int len;
	u8 vals[MAX_COMMAND_SIZE];
};

static struct panel_init_value lg_nt35510_table[] = {
        { 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x01 } },
        { 0xB0, 3, { 0x07, 0x07, 0x07 } },
        { 0xB6, 3, { 0x34, 0x34, 0x34 } },
        { 0xB1, 3, { 0x07, 0x07, 0x07 } },
        { 0xB7, 3, { 0x24, 0x24, 0x24 } },
        { 0xB2, 3, { 0x00, 0x00, 0x00 } },
        { 0xB8, 3, { 0x24, 0x24, 0x24 } },
        { 0xB3, 3, { 0x08, 0x08, 0x08 } },
        { 0xB4, 3, { 0x28, 0x28, 0x28 } },
        { 0xB9, 3, { 0x24, 0x24, 0x24 } },
        { 0xBF, 1, { 0x01 } },
        { 0xB5, 3, { 0x08, 0x08, 0x08 } },
        { 0xBA, 3, { 0x14, 0x14, 0x14 } },
        { 0xBC, 3, { 0x00, 0xC7, 0x00 } },
        { 0xBD, 3, { 0x00, 0xC7, 0x00 } },
        { 0xBE, 1, { 0x69 } },
        { 0x11, 0, { NULL } },
        { 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x00 } },
        { 0xB1, 2, { 0xC8, 0x00 } },
        { 0xB5, 1, { 0x50 } },
        { 0xB6, 1, { 0x05 } },
        { 0xB7, 2, { 0x77, 0x77 } },
        { 0xB8, 4, { 0x01, 0x07, 0x07, 0x07 } },
        { 0xB9, 2, { 0x00, 0x40 } },
        { 0xBA, 1, { 0x05 } },
        { 0xBC, 3, { 0x00, 0x00, 0x00 } },
        { 0xBD, 5, { 0x01, 0x8C, 0x1C, 0x1C, 0x00 } },
        { 0xBE, 5, { 0x01, 0x8C, 0x1C, 0x1C, 0x00 } },
        { 0xBF, 5, { 0x01, 0x8C, 0x1C, 0x1C, 0x00 } },
        { 0xC9, 5, { 0xC2, 0x20, 0x20, 0x20, 0x20 } },
        { 0x36, 1, { 0x00 } },
        { 0x2A, 4, { 0x00, 0x00, 0x01, 0xDF } },
        { 0x2B, 4, { 0x00, 0x00, 0x03, 0x1F } },
        { 0x35, 1, { 0x00 } },
        { 0x51, 1, { 0xFF } },
        { 0x53, 1, { 0x2C } },
        { 0x2C, 0, { NULL } },
        { 0x13, 0, { NULL } },
        { 0x29, 0, { NULL } },
};

static struct panel_init_value auo_nt35512_table[] = {
        { 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x01 } },
        { 0xB0, 1, { 0x0F } },
        { 0xB1, 1, { 0x0F } },
        { 0xB2, 1, { 0x00 } },
        { 0xB3, 1, { 0x07 } },
        { 0xB6, 1, { 0x14 } },
        { 0xB7, 1, { 0x15 } },
        { 0xB8, 1, { 0x24 } },
        { 0xB9, 1, { 0x36 } },
        { 0xBA, 1, { 0x24 } },
        { 0xBF, 1, { 0x01 } },
        { 0xC3, 1, { 0x11 } },
        { 0xC2, 1, { 0x00 } },
        { 0xC0, 2, { 0x00, 0x00 } },
        { 0xBC, 3, { 0x00, 0x88, 0x00 } },
        { 0xBD, 3, { 0x00, 0x88, 0x00 } },
        /* Gamma table start */
        /* Modify length from 52 to 54 for DSI long command */
        /* Gamut R P */
        { 0xD1,54, { 0x00, 0x87, 0x00, 0x8F, 0x00, 0xA2, 0x00, 0xB1, 0x00, 0xC1, 0x00, 0xDF, 0x00, 0xF5, 0x01, 0x1B,
					0x01, 0x3E, 0x01, 0x75, 0x01, 0xA3, 0x01, 0xEE, 0x02, 0x2A, 0x02, 0x2B, 0x02, 0x62, 0x02, 0xA0,
					0x02, 0xC9, 0x03, 0x01, 0x03, 0x20, 0x03, 0x46, 0x03, 0x5F, 0x03, 0x7C, 0x03, 0x98, 0x03, 0xAC,
					0x03, 0xD4, 0x03, 0xF9 } },
        /* Gamut G P */
        { 0xD2,54, { 0x00, 0xD8, 0x00, 0xDC, 0x00, 0xEA, 0x00, 0xF4, 0x00, 0xFF, 0x01, 0x12, 0x01, 0x24, 0x01, 0x44,
					0x01, 0x60, 0x01, 0x90, 0x01, 0xB8, 0x01, 0xFB, 0x02, 0x35, 0x02, 0x35, 0x02, 0x6B, 0x02, 0xA7,
					0x02, 0xD0, 0x03, 0x07, 0x03, 0x27, 0x03, 0x4F, 0x03, 0x6A, 0x03, 0x8C, 0x03, 0xA7, 0x03, 0xC8,
					0x03, 0xE2, 0x03, 0xF8 } },
        /* Gamut B P */
        { 0xD3,54, { 0x00, 0x2B, 0x00, 0x3C, 0x00, 0x52, 0x00, 0x69, 0x00, 0x7E, 0x00, 0xA0, 0x00, 0xC1, 0x00, 0xF0,
					0x01, 0x19, 0x01, 0x59, 0x01, 0x8D, 0x01, 0xDF, 0x02, 0x21, 0x02, 0x21, 0x02, 0x5A, 0x02, 0x9B,
					0x02, 0xC5, 0x02, 0xFF, 0x03, 0x1F, 0x03, 0x49, 0x03, 0x66, 0x03, 0x97, 0x03, 0xBC, 0x03, 0xD1,
					0x03, 0xE1, 0x03, 0xFF } },
        /* Gamut R N */
        { 0xD4,54, { 0x00, 0x87, 0x00, 0x8F, 0x00, 0xA2, 0x00, 0xB1, 0x00, 0xC1, 0x00, 0xDF, 0x00, 0xF5, 0x01, 0x1B,
					0x01, 0x3E, 0x01, 0x75, 0x01, 0xA3, 0x01, 0xEE, 0x02, 0x2A, 0x02, 0x2B, 0x02, 0x62, 0x02, 0xA0,
					0x02, 0xC9, 0x03, 0x01, 0x03, 0x20, 0x03, 0x46, 0x03, 0x5F, 0x03, 0x7C, 0x03, 0x98, 0x03, 0xAC,
					0x03, 0xD4, 0x03, 0xF9 } },
        /* Gamut G N */
        { 0xD5,54, { 0x00, 0xD8, 0x00, 0xDC, 0x00, 0xEA, 0x00, 0xF4, 0x00, 0xFF, 0x01, 0x12, 0x01, 0x24, 0x01, 0x44,
					0x01, 0x60, 0x01, 0x90, 0x01, 0xB8, 0x01, 0xFB, 0x02, 0x35, 0x02, 0x35, 0x02, 0x6B, 0x02, 0xA7,
					0x02, 0xD0, 0x03, 0x07, 0x03, 0x27, 0x03, 0x4F, 0x03, 0x6A, 0x03, 0x8C, 0x03, 0xA7, 0x03, 0xC8,
					0x03, 0xE2, 0x03, 0xF8 } },
        /* Gamut B N */
        { 0xD6,54, { 0x00, 0x2B, 0x00, 0x3C, 0x00, 0x52, 0x00, 0x69, 0x00, 0x7E, 0x00, 0xA0, 0x00, 0xC1, 0x00, 0xF0,
					0x01, 0x19, 0x01, 0x59, 0x01, 0x8D, 0x01, 0xDF, 0x02, 0x21, 0x02, 0x21, 0x02, 0x5A, 0x02, 0x9B,
					0x02, 0xC5, 0x02, 0xFF, 0x03, 0x1F, 0x03, 0x49, 0x03, 0x66, 0x03, 0x97, 0x03, 0xBC, 0x03, 0xD1,
					0x03, 0xE1, 0x03, 0xFF } },
        /* Gamma table end */
        { 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x00 } },
        { 0xB6, 1, { 0x03 } },
        { 0xB7, 2, { 0x70, 0x70 } },
        { 0xB8, 4, {0x00, 0x02, 0x02, 0x02 } },
        /* dot inversion */
        { 0xBC, 1, { 0x00 } },
        { 0xB0, 5, { 0x00, 0x0A, 0x0E, 0x09, 0x04 } },
        { 0xB1, 3, { 0x60, 0x00, 0x01 } },
        { 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x80 } },
        { 0xF7,15, { 0x63, 0x40, 0x00, 0x00, 0x00, 0x01, 0xC4, 0xA2, 0x00, 0x02, 0x64, 0x54, 0x48, 0x00, 0xD0 } },//should remove at cut 2
        /* CABC start */
        { 0xE3,10, { 0xFF, 0xF7, 0xEF, 0xE7, 0xDF, 0xD7, 0xCF, 0xC7, 0xBF, 0xB7 } },
        { 0x5E, 1, { 0x06 } },
        { 0x55, 1, { 0x02 } }, /* CABC on (set 0x00 to off) */
        { 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x80 } },
        { 0xF5, 8, { 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0xD9, 0x17 } },
        { 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x00 } },
        /* CABC end */
        /* Vivid color & Skin tone start */
        /* Modify length from 16 to 18 for DSI long command */
	{ 0xB4, 18, { 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
        { 0xD6, 18, { 0x00, 0x05, 0x10, 0x17, 0x22, 0x26, 0x29, 0x29, 0x26, 0x23, 0x17, 0x12, 0x06, 0x02, 0x01, 0x00 } },
        { 0xD7, 12, { 0x30, 0x30, 0x30, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
        { 0xD8, 13, { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x30, 0x00 } },
        /* Vivid color & Skin tone end */
        { 0xF0, 5, { 0x55, 0xAA, 0x52, 0x00, 0x00 } },
        { 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x00 } },
};

static struct panel_init_value jdi_nt35512_table[] = {
	{ 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x00 } },
	{ 0xB1, 3, { 0x68, 0x00, 0x01 } },
	/* Vivid color & Skin tone start */
	/* Modify length from 16 to 18 for DSI long command */
	{ 0xB4, 18, { 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
	{ 0xD6, 18, { 0x00, 0x05, 0x10, 0x17, 0x22, 0x26, 0x29, 0x29, 0x26, 0x23, 0x17, 0x12, 0x06, 0x02, 0x01, 0x00 } },
	{ 0xD7, 12, { 0x30, 0x30, 0x30, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
	{ 0xD8, 13, { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x30, 0x00 } },
	/* Vivid color & Skin tone end */
	{ 0xB6, 1, { 0x07 } },
	{ 0xB7, 2, { 0x33, 0x03 } },
	{ 0xB8, 4, { 0x00, 0x00, 0x02, 0x00 } },
	{ 0xBA, 1, { 0x01 } },
	{ 0xBB, 2, { 0x44, 0x40 } },
	{ 0xC1, 1, { 0x01 } },
	{ 0xC2, 8, { 0x00, 0x00, 0x55, 0x55, 0x55, 0x00, 0x55, 0x55 } },
	{ 0xC7, 1, { 0x00 } },
	{ 0xCA, 13, { 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00 } },
	{ 0xE0, 2, { 0x00, 0x01 } },
	{ 0xE1, 2, { 0x00, 0xFF } },
	/* CABC start */
	{ 0xE3,10, { 0xFF, 0xF7, 0xEF, 0xE7, 0xDF, 0xD7, 0xCF, 0xC7, 0xBF, 0xB7 } },
	{ 0x5E, 1, { 0x06 } },
	{ 0x55, 1, { 0x02 } }, /* CABC on (set 0x00 to off) */
	{ 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x80 } },
	{ 0xF5, 8, { 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0xD9, 0x17 } },
	{ 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x00 } },
	/* CABC end */
	{ 0xF0, 5, { 0x55, 0xAA, 0x52, 0x08, 0x01 } },
	{ 0xB0, 1, { 0x0A } },
	{ 0xB1, 1, { 0x0A } },
	{ 0xB2, 1, { 0x00 } },
	{ 0xB3, 1, { 0x08 } },
	{ 0xB4, 1, { 0x28 } },
	{ 0xB5, 1, { 0x05 } },
	{ 0xB6, 1, { 0x35 } },
	{ 0xB7, 1, { 0x35 } },
	{ 0xB8, 1, { 0x25 } },
	{ 0xB9, 1, { 0x37 } },
	{ 0xBA, 1, { 0x15 } },
	{ 0xCC, 1, { 0x64 } },
	/* Gamma table start */
	/* Modify length from 52 to 54 for DSI long command */
	/* Gamut R P */
	{ 0xD1,54, { 0x00, 0xC7, 0x00, 0xCF, 0x00, 0xE2, 0x00, 0xE9, 0x00, 0xF8, 0x01, 0x0F, 0x01, 0x23, 0x01, 0x45,
							0x01, 0x62, 0x01, 0x93, 0x01, 0xBB, 0x01, 0xFB, 0x02, 0x2D, 0x02, 0x2E, 0x02, 0x62, 0x02, 0x98,
							0x02, 0xBA, 0x02, 0xEB, 0x03, 0x0D, 0x03, 0x38, 0x03, 0x53, 0x03, 0x7A, 0x03, 0x97, 0x03, 0xA6,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamut G P */
	{ 0xD2,54, { 0x00, 0x98, 0x00, 0xA1, 0x00, 0xBA, 0x00, 0xC8, 0x00, 0xD7, 0x00, 0xF3, 0x01, 0x0B, 0x01, 0x32,
						   0x01, 0x52, 0x01, 0x87, 0x01, 0xB2, 0x01, 0xF4, 0x02, 0x29, 0x02, 0x2A, 0x02, 0x5F, 0x02, 0x96,
							0x02, 0xB8, 0x02, 0xE9, 0x03, 0x0B, 0x03, 0x37, 0x03, 0x53, 0x03, 0x7A, 0x03, 0x96, 0x03, 0xAA,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamut B P */
	{ 0xD3,54, { 0x00, 0x3F, 0x00, 0x4C, 0x00, 0x71, 0x00, 0x7E, 0x00, 0x94, 0x00, 0xBB, 0x00, 0xD8, 0x01, 0x08,
							0x01, 0x2D, 0x01, 0x6A, 0x01, 0x9B, 0x01, 0xE6, 0x02, 0x1F, 0x02, 0x20, 0x02, 0x57, 0x02, 0x91,
							0x02, 0xB4, 0x02, 0xE7, 0x03, 0x09, 0x03, 0x37, 0x03, 0x54, 0x03, 0x7B, 0x03, 0x93, 0x03, 0xB3,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamut R N */
	{ 0xD4,54, { 0x00, 0xC7, 0x00, 0xCF, 0x00, 0xE2, 0x00, 0xE9, 0x00, 0xF8, 0x01, 0x0F, 0x01, 0x23, 0x01, 0x45,
							0x01, 0x62, 0x01, 0x93, 0x01, 0xBB, 0x01, 0xFB, 0x02, 0x2D, 0x02, 0x2E, 0x02, 0x62, 0x02, 0x98,
							0x02, 0xBA, 0x02, 0xEB, 0x03, 0x0D, 0x03, 0x38, 0x03, 0x53, 0x03, 0x7A, 0x03, 0x97, 0x03, 0xA6,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamut G N */
	{ 0xD5,54, { 0x00, 0x98, 0x00, 0xA1, 0x00, 0xBA, 0x00, 0xC8, 0x00, 0xD7, 0x00, 0xF3, 0x01, 0x0B, 0x01, 0x32,
						   0x01, 0x52, 0x01, 0x87, 0x01, 0xB2, 0x01, 0xF4, 0x02, 0x29, 0x02, 0x2A, 0x02, 0x5F, 0x02, 0x96,
							0x02, 0xB8, 0x02, 0xE9, 0x03, 0x0B, 0x03, 0x37, 0x03, 0x53, 0x03, 0x7A, 0x03, 0x96, 0x03, 0xAA,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamut B N */
	{ 0xD6,54, { 0x00, 0x3F, 0x00, 0x4C, 0x00, 0x71, 0x00, 0x7E, 0x00, 0x94, 0x00, 0xBB, 0x00, 0xD8, 0x01, 0x08,
							0x01, 0x2D, 0x01, 0x6A, 0x01, 0x9B, 0x01, 0xE6, 0x02, 0x1F, 0x02, 0x20, 0x02, 0x57, 0x02, 0x91,
							0x02, 0xB4, 0x02, 0xE7, 0x03, 0x09, 0x03, 0x37, 0x03, 0x54, 0x03, 0x7B, 0x03, 0x93, 0x03, 0xB3,
							0x03, 0xCA, 0x03, 0xD0 } },
	/* Gamma table end */
	{ 0xF0, 5, { 0x55, 0xAA, 0x52, 0x00, 0x00 } },
	{ 0xFF, 4, { 0xAA, 0x55, 0xA5, 0x00 } },
};


/* HTC_DISP_START chris_lu Add panel reinit function for color enhance test */
void set_panel_init_value(int panel, int reg, int cmd, u8 val)
{
	if (panel == AUO_NOVATEK_NT35512)
		auo_nt35512_table[reg].vals[cmd] = val;
	else if (panel == JDI_NOVATEK_NT35512)
		jdi_nt35512_table[reg].vals[cmd] = val;
	else
		printk("[DISP] set_panel_init_value: unknown panel!\n");
}
/* HTC_DISP_END chris_lu Add panel reinit function for color enhance test */

#if defined(CONFIG_MACH_CP2DCG) || defined(CONFIG_MACH_CP2DTG) || defined(CONFIG_MACH_CP2DUG)
int htc_get_lcm_id(void){
	return lcm_vendor;
}
EXPORT_SYMBOL(htc_get_lcm_id);
#endif

/* HTC_DISP_ADD chris_lu Fix sometimes backlight is dim after system resume */
static bool first_boot = true;
static int acx433akm_turn_on_display(struct mcde_display_device *ddev)
{
	int ret = 0;
	int item, tbl_cnt;
	struct panel_init_value *table = NULL;

	if (cp2_get_board_revision() >= 1) {
		if (lcm_vendor == AUO_NOVATEK_NT35512) {
			pr_info("Set AUO LCM initial sequence\n");

			table = &auo_nt35512_table[0];
			tbl_cnt = ARRAY_SIZE(auo_nt35512_table);
		} else if (lcm_vendor == JDI_NOVATEK_NT35512) {
			pr_info("Set JDI LCM initial sequence\n");

			table = &jdi_nt35512_table[0];
			tbl_cnt = ARRAY_SIZE(jdi_nt35512_table);
		} else {
			pr_info("unknown panel vendor for initial table!\n");
			return -1;
		}

		if (table) {
			for (item = 0; item < tbl_cnt; item++, table++) {
				/* HTC_DISP_START chris_lu Fix flashlight color abnormal issue */
				#ifdef CONFIG_MACH_CP2DCG
				if (!(first_boot && table->len == 54)) {
					ret = mcde_dsi_dcs_write(ddev->chnl_state,
						table->reg,
						&table->vals[0],
						table->len);
				}
				#else
				ret = mcde_dsi_dcs_write(ddev->chnl_state,
					table->reg,
					&table->vals[0],
					table->len);
				#endif
				/* HTC_DISP_END chris_lu Fix flashlight color abnormal issue */
				if (ret) {
					pr_info("initial code setting fail reg=0x%x\n", table->reg);
					break;
				}
			}
		}
	} else {
		pr_info("Set LG LCM initial sequence\n");

		table = &lg_nt35510_table[0];
		tbl_cnt = ARRAY_SIZE(lg_nt35510_table);

		if (table) {
			for (item = 0; item < tbl_cnt; item++, table++) {
				ret = mcde_dsi_dcs_write(ddev->chnl_state,
					table->reg,
					&table->vals[0],
					table->len);
				if (ret) {
					pr_info("initial code setting fail reg=0x%x\n", table->reg);
					break;
				}
			}
		}
	}

	return ret;
}

static int acx433akm_config(struct mcde_display_device *ddev)
{
	int ret;
	u8 wrbuf[4] = {0};
	/* HTC_DISP_ADD Hank, Indicate first time backlight on */
	static bool is_init = false;

	if (cp2_get_board_revision() >= 1) {
		/* Backlight enable */
		/* HTC_DISP_MOD chris_lu Disable panel dim feature */
		wrbuf[0] = 0x24; /* set 0x2c if need enable */
		mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_LED_CTRL, wrbuf, 1);

		/* HTC_DISP_START Hank, delay backlight on to skip afterimage of kernel boot */
		if (!is_init){
			is_init = true;
			hr_msleep(100);
		}
		/* HTC_DISP_END Hank, delay backlight on to skip afterimage of kernel boot */

		/* HTC_DISP_START Samuel.lhh, force recovery mode to default */
		extern int board_mfg_mode(void);
		if( board_mfg_mode() == 2 ) //recovery mode
			first_boot = true;
		/* HTC_DISP_END Samuel.lhh, force recovery mode to default */

		if (first_boot){
			wrbuf[0] =  0xFF;
			mcde_dsi_dcs_write(ddev->chnl_state,
				DCS_CMD_SET_BRI, wrbuf, 1);
			first_boot = false;
		} else {
			if (led_saved) {
				wrbuf[0] =  led_value;
				mcde_dsi_dcs_write(ddev->chnl_state,
					DCS_CMD_SET_BRI, wrbuf, 1);
				printk("[DISP] acx433akm_config: write back backlight %d\n", led_value);
			}
		}

		hr_msleep(10);
	} else {
		/* set_twolane */
		wrbuf[0] = 0x03;
		ret = mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_TWO_LANE, wrbuf, 1);
		if (ret)
			return ret;
		hr_msleep(10);

		/* set_width 540 - 1 */
		wrbuf[0] = 0x00;
		wrbuf[1] = 0x00;
		wrbuf[2] = 0x02;
		wrbuf[3] = 0x1B;
		ret = mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_WIDTH, wrbuf, 4);
		if (ret)
			return ret;
		hr_msleep(50);

		/* set_height 960- 1 */
		wrbuf[0] = 0x00;
		wrbuf[1] = 0x00;
		wrbuf[2] = 0x03;
		wrbuf[3] = 0xBF;
		ret = mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_HEIGHT, wrbuf, 4);
		if (ret)
			return ret;
		hr_msleep(50);

		/* Backlight enable */
		/* HTC_DISP_MOD chris_lu Disable panel dim feature */
		wrbuf[0] = 0x24; /* set 0x2c if need enable */
		mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_LED_CTRL, wrbuf, 1);

		wrbuf[0] = led_value;
		mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_BRI, wrbuf, 1);

		hr_msleep(10);

		/* set scanline 866 (0x362) */
		u8 scanline[2];
		scanline[0] = 0x62;
		scanline[1] = 0x3;
		ret = mcde_dsi_dcs_write(ddev->chnl_state,
			DCS_CMD_SET_TEAR_SCANLINE, scanline, 2);
	}
	
	return 0;
}

static void print_vmode(struct mcde_video_mode *vmode)
{
        pr_info("resolution: %dx%d\n", vmode->xres, vmode->yres);
        pr_info("  pixclock: %d\n",    vmode->pixclock);
        pr_info("       hbp: %d\n",    vmode->hbp);
        pr_info("       hfp: %d\n",    vmode->hfp);
        pr_info("       hsw: %d\n",    vmode->hsw);
        pr_info("       vbp: %d\n",    vmode->vbp);
        pr_info("       vfp: %d\n",    vmode->vfp);
        pr_info("       vsw: %d\n",    vmode->vsw);
        pr_info("interlaced: %s\n", vmode->interlaced ? "true" : "false");
}

static int try_video_mode(
        struct mcde_display_device *ddev, struct mcde_video_mode *video_mode)
{
        int res = -EINVAL;
	u32 pclk;
	dev_dbg(&ddev->dev, "[DPI] %s, video res=%d, %d\n", __func__, video_mode->xres, video_mode->yres);

        if (ddev == NULL || video_mode == NULL) {
                dev_warn(&ddev->dev, "%s:ddev = NULL or video_mode = NULL\n",
                        __func__);
                return res;
        }

        video_mode->interlaced = false;
        video_mode->xres = 480;
        video_mode->yres = 800;

        /* HTC_DISP_START chris_lu Modify display parameters for different project in CP2 */
        #ifdef CONFIG_MACH_CP2DCG
        dev_dbg(&ddev->dev, " %s: use cp2dcg display parameters\n", __func__);
        video_mode->hbp = 36;
        video_mode->hfp = 36;
        video_mode->hsw = 0;
        video_mode->vbp = 10;
        video_mode->vfp = 5;
        video_mode->vsw = 1;
        #elif defined(CONFIG_MACH_CP2DTG)
        dev_dbg(&ddev->dev, " %s: use cp2dtg display parameters\n", __func__);
	 video_mode->hbp = 44;
        video_mode->hfp = 44;
        video_mode->hsw = 0;
        video_mode->vbp = 10;
        video_mode->vfp = 5;
        video_mode->vsw = 1;
	 #elif defined(CONFIG_MACH_CP2DUG)
        dev_dbg(&ddev->dev, " %s: use cp2dug display parameters\n", __func__);
	 video_mode->hbp = 44;
        video_mode->hfp = 44;
        video_mode->hsw = 0;
        video_mode->vbp = 10;
        video_mode->vfp = 5;
        video_mode->vsw = 1;
	#else
        dev_dbg(&ddev->dev, " %s: use default display parameters\n", __func__);
        video_mode->hbp = 44;
        video_mode->hfp = 44;
        video_mode->hsw = 0;
        video_mode->vbp = 10;
        video_mode->vfp = 5;
        video_mode->vsw = 1;
	#endif
	/* HTC_DISP_END chris_lu Modify display parameters for different project in CP2 */

	pclk = 1000000000 / VID_MODE_REFRESH_RATE;
	pclk /= video_mode->xres + video_mode->hsw + video_mode->hbp +
								video_mode->hfp;
	pclk *= 1000;
	pclk /= video_mode->yres + video_mode->vsw + video_mode->vbp +
								video_mode->vfp;
	video_mode->pixclock = pclk;

        return 0;
}

static int set_video_mode(
        struct mcde_display_device *ddev, struct mcde_video_mode *video_mode)
{
        int res = -EINVAL;

        pr_info("%s\n", __func__);
        if (ddev == NULL || video_mode == NULL) {
                dev_warn(&ddev->dev, "%s:ddev = NULL or video_mode = NULL\n",
                        __func__);
                goto error;
        }

        ddev->video_mode = *video_mode;
        print_vmode(video_mode);

	res = mcde_chnl_set_video_mode(ddev->chnl_state, &ddev->video_mode);
	if (res < 0) {
		dev_warn(&ddev->dev, "%s:Failed to set video mode on channel\n",
			__func__);
		goto error;
	}

	/* notify mcde display driver about updated video mode */
	ddev->update_flags |= UPDATE_FLAG_VIDEO_MODE;

error:
        return res;
}

static pin_cfg_t lcm_pins_suspend[] = {
	PIN_CFG(68, GPIO) | PIN_INPUT_PULLDOWN,
	PIN_CFG(157,GPIO) | PIN_OUTPUT_LOW,
	PIN_CFG(161,GPIO) | PIN_OUTPUT_LOW,
};

static pin_cfg_t lcm_pins_resume[] = {
	PIN_CFG(68, ALT_A) | PIN_OUTPUT_LOW,
	PIN_CFG(157,GPIO) | PIN_INPUT_NOPULL,
	PIN_CFG(161,GPIO) | PIN_INPUT_NOPULL,
};

static int acx433akm_platform_enable(struct mcde_display_device *dev)
{
	struct mcde_display_acx433akm_platform_data *pdata =
		dev->dev.platform_data;

	if (cp2_get_board_revision() >= 1) {
		if (lcm_vendor == AUO_NOVATEK_NT35512) {
			dev_dbg(&dev->dev, "%s: Power on & reset AUO NT35512 display\n",
					__func__);
		
			pr_info("%s (AUO_NT35512)\n", __func__);
		
			/* HTC_DISP_MOD Hank, to fit power sequence of panel Spec. */
			gpio_set_value(pdata->reset_gpio, 0);
			gpio_set_value(pdata->lcm_io_1v8, 1);
			gpio_set_value(pdata->lcm_3v, 1);
			hr_msleep(15);
			/* HTC_DISP_MOD Hank, use NOP command instead of EXIT_SLEEP_MODE */
			mcde_dsi_dcs_write(dev->chnl_state, DCS_CMD_NOP, NULL, 0);
			hr_msleep(25);
			gpio_set_value(pdata->reset_gpio, 1);
			/* HTC_DISP_MARK Hank, remove 120ms delay since init MCDE hw take more than 120ms */
			//hr_msleep(120);
		} else if (lcm_vendor == JDI_NOVATEK_NT35512) {
			dev_dbg(&dev->dev, "%s: Power on & reset JDI NT35512 display\n",
					__func__);

			pr_info("%s (JDI_NT35512)\n", __func__);

			gpio_direction_output(pdata->lcm_id1_im1, 0);
			gpio_direction_output(pdata->lcm_io_1v8, 1);
			hr_msleep(5);
			gpio_direction_output(pdata->lcm_3v, 1);
			/* HTC_DISP_MOD Hank, to fit power sequence of panel Spec. */
			hr_msleep(5);
			/* HTC_DISP_MOD Hank, use NOP command instead of EXIT_SLEEP_MODE */
			mcde_dsi_dcs_write(dev->chnl_state, DCS_CMD_NOP, NULL, 0);
			hr_msleep(50);
			gpio_direction_output(pdata->reset_gpio, 1);
			hr_msleep(10);
			gpio_direction_output(pdata->reset_gpio, 0);
			hr_msleep(10);
			gpio_direction_output(pdata->reset_gpio, 1);
			/* HTC_DISP_MARK Hank, remove 120ms delay since init MCDE hw take more than 120ms */
			//hr_msleep(120);
		} else {
			pr_info("%s unknown panel for platform enable!\n", __func__);
		}
	} else {
		dev_dbg(&dev->dev, "%s: Power on & reset LG NT35510 display\n",
			__func__);

		pr_info("%s (LG_NT35510)\n", __func__);

		gpio_set_value(pdata->lcm_io_1v8, 1);
		hr_msleep(2);
		gpio_set_value(pdata->lcm_3v, 1);
		hr_msleep(2);
		gpio_set_value(pdata->lcm_id1_im1, 0);
		gpio_set_value(pdata->reset_gpio, 1);
		hr_msleep(10);
		gpio_set_value(pdata->reset_gpio, 0);
		hr_msleep(30);
		gpio_set_value(pdata->reset_gpio, 1);
		hr_msleep(60);

		mcde_dsi_dcs_write(dev->chnl_state, DCS_CMD_EXIT_SLEEP_MODE, NULL, 0);
		hr_msleep(10);
	}

	nmk_config_pins(lcm_pins_resume, ARRAY_SIZE(lcm_pins_resume));

	return 0;

}

static int acx433akm_platform_disable(struct mcde_display_device *dev)
{
	struct mcde_display_acx433akm_platform_data *pdata =
		dev->dev.platform_data;

	if (cp2_get_board_revision() >= 1) {
		if (lcm_vendor == AUO_NOVATEK_NT35512) {
			dev_dbg(&dev->dev, "%s: Power off AUO NT35512 display\n",
				__func__);

			/* HTC_DISP_START chris_lu Modify panel power off sequence */
			/* Need to disable video packet in power off sequence */
			mcde_chnl_disable(dev->chnl_state);
			hr_msleep(1);
			/* HTC_DISP_END chris_lu Modify panel power off sequence */

			gpio_set_value(pdata->reset_gpio, 0);
			hr_msleep(1);

			gpio_set_value(pdata->lcm_3v, 0);
			hr_msleep(1);

			gpio_set_value(pdata->lcm_io_1v8, 0);
			hr_msleep(1);
		} else if (lcm_vendor == JDI_NOVATEK_NT35512) {
			dev_dbg(&dev->dev, "%s: Power off JDI NT35512 display\n",
				__func__);

			/* HTC_DISP_START chris_lu Modify panel power off sequence */
			/* Need to disable video packet in power off sequence */
			mcde_chnl_disable(dev->chnl_state);
			hr_msleep(1);
			/* HTC_DISP_END chris_lu Modify panel power off sequence */

			gpio_set_value(pdata->reset_gpio, 0);
			hr_msleep(10);

			gpio_set_value(pdata->lcm_3v, 0);
			hr_msleep(5);

			gpio_set_value(pdata->lcm_io_1v8, 0);
			hr_msleep(1);
		} else {
			pr_info("%s unknown panel for patform disable!\n", __func__);
		}
	} else {
		dev_dbg(&dev->dev, "%s: Power off LG NT35510 display\n",
			__func__);

		gpio_set_value(pdata->reset_gpio, 0);
		hr_msleep(1);

		gpio_set_value(pdata->lcm_3v, 0);
		hr_msleep(1);

		gpio_set_value(pdata->lcm_io_1v8, 0);
		hr_msleep(1);
	}

	nmk_config_pins(lcm_pins_suspend, ARRAY_SIZE(lcm_pins_suspend));

	return 0;
}

/* We need to also enable back light and set resolution when enabling power */
static int acx433akm_set_power_mode(struct mcde_display_device *ddev,
	enum mcde_display_power_mode power_mode)
{
	int ret;

	printk("[DISP] acx433akm_set_power_mode: %d->%d\n", ddev->power_mode, power_mode);
	/* OFF -> STANDBY */
	if (ddev->power_mode == MCDE_DISPLAY_PM_OFF &&
		power_mode != MCDE_DISPLAY_PM_OFF) {
		if (ddev->platform_enable) {
			ret = ddev->platform_enable(ddev);
			if (ret)
				return ret;
		}
		ddev->power_mode = MCDE_DISPLAY_PM_STANDBY;
	}

	if (ddev->port->type == MCDE_PORTTYPE_DSI) {
		/* STANDBY -> ON */
		if (ddev->power_mode == MCDE_DISPLAY_PM_STANDBY &&
			power_mode == MCDE_DISPLAY_PM_ON) {

			dev_dbg(&ddev->dev, "%s: STANDBY -> ON\n", __func__);
			if (cp2_get_board_revision() >= 1) {
				u8 buf[4] = {0};
				int len = 1;

				acx433akm_turn_on_display(ddev);
				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_WRITE_VIDEO_MODE_ENTER, NULL, 0);
				if (!ret)
					dev_dbg(&ddev->dev, "%s: MIPI mode: turn on peripheral\n", __func__);

				/* For debug */
				//hr_msleep(100);
				//ret = mcde_dsi_dcs_read(ddev->chnl_state, 0x0a, buf, &len);
				//printk("[DISP] Display power mode = 0x%x\n", buf[0]);
				
				//buf[0] = 0x00;
				//ret = mcde_dsi_dcs_read(ddev->chnl_state, 0x0c, buf, &len);
				//printk("[DISP] Display pixel format = 0x%x\n", buf[0]);
				
				//buf[0] = 0x00;
				//ret = mcde_dsi_dcs_read(ddev->chnl_state, 0x0d, buf, &len);
				//printk("[DISP] Display image mode = 0x%x\n", buf[0]);

				ddev->power_mode = MCDE_DISPLAY_PM_ON;
				ddev->update(ddev, false);
				acx433akm_config(ddev);
			} else {
				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_EXIT_SLEEP_MODE, NULL, 0);
				if (!ret)
					dev_dbg(&ddev->dev, "%s: mcde_dsi_dcs_write DCS_CMD_EXIT_SLEEP_MODE success!\n", __func__);

				hr_msleep(100);
				acx433akm_turn_on_display(ddev);
				acx433akm_config(ddev);

				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_SET_DISPLAY_ON, NULL, 0);
				if (ret)
					return ret;

				ddev->power_mode = MCDE_DISPLAY_PM_ON;
				ddev->update(ddev, false);
			}
			printk(KERN_INFO "[DISP]panel on\n");
		}
		/* ON -> STANDBY */
		else if (ddev->power_mode == MCDE_DISPLAY_PM_ON &&
			power_mode <= MCDE_DISPLAY_PM_STANDBY) {
			if (cp2_get_board_revision() >= 1) {
				u8 val[4] = {0};
				val[0] = 0x00;

				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_SET_LED_CTRL, val, 1);
				if (ret)
					return ret;
				hr_msleep(1);

				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_WRITE_VIDEO_MODE_EXIT, NULL, 0);
				if (!ret)
					dev_dbg(&ddev->dev, "%s: MIPI mode: turn off peripheral\n", __func__);
				hr_msleep(60);
			} else {
				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_SET_DISPLAY_OFF, NULL, 0);
				if (ret)
					return ret;

				ret = mcde_dsi_dcs_write(ddev->chnl_state, DCS_CMD_ENTER_SLEEP_MODE, NULL, 0);
				if (ret)
					return ret;
			}

			ddev->power_mode = MCDE_DISPLAY_PM_STANDBY;
		}
	} else if (ddev->port->type == MCDE_PORTTYPE_DPI)
		ddev->power_mode = power_mode;
	else if (ddev->power_mode != power_mode)
		return -EINVAL;

	/* SLEEP -> OFF */
	if (ddev->power_mode == MCDE_DISPLAY_PM_STANDBY &&
		power_mode == MCDE_DISPLAY_PM_OFF) {
		if (ddev->platform_disable) {
			ret = ddev->platform_disable(ddev);
			if (ret)
				return ret;
		}
		ddev->power_mode = MCDE_DISPLAY_PM_OFF;
		printk(KERN_INFO "[DISP]panel off\n");
	}

	mcde_chnl_set_power_mode(ddev->chnl_state, ddev->power_mode);

	return ret;
}
static int acx433akm_turn_on(struct mcde_display_device *ddev)
{
	mcde_dss_enable_display(ddev);
	ddev->update(ddev, false);
	return 0;
}
static int acx433akm_turn_off(struct mcde_display_device *ddev)
{
	mcde_dss_disable_display(ddev);
	return 0;
}

static int nt35512_update(struct mcde_display_device *ddev, bool tripple_buffer)
{
        int ret = 0;

        if (ddev->power_mode != MCDE_DISPLAY_PM_ON && ddev->set_power_mode) {
                /* HTC_DISP_ADD chris_lu Fix display abnormal with charger issue */
                /* Delay 500ms after resume level 150 for other drivers resume in
                     on-mode-charge and late-resume race condition, then init panel driver.*/
                if (onchg_enabled_2) hr_msleep(500);
                ret = ddev->set_power_mode(ddev, MCDE_DISPLAY_PM_ON);
                if (ret < 0) {
                        dev_warn(&ddev->dev,"%s:Failed to set power mode to on\n",__func__);
                        return ret;
                }
        }

        ret = mcde_chnl_update(ddev->chnl_state, tripple_buffer);

        if (ret < 0) {
                dev_warn(&ddev->dev, "%s:Failed to update channel\n", __func__);
                return ret;
        }

        dev_vdbg(&ddev->dev, "Overlay updated, chnl=%d\n", ddev->chnl_id);

        return 0;
}

static int __devinit acx433akm_probe(struct mcde_display_device *dev)
{
	int ret = 0;
	int lcm_id0, lcm_id1;

	struct mcde_display_acx433akm_platform_data *pdata =
		dev->dev.platform_data;

	if (cp2_get_board_revision() >= 1) {
		dev_dbg(&dev->dev, "%s: Probe AUO NT35512 display\n",
			__func__);
	} else {
		dev_dbg(&dev->dev, "%s: Probe LG NT35510 display\n",
			__func__);
	}

	if (pdata == NULL) {
		dev_err(&dev->dev, "%s:Platform data missing\n", __func__);
		return -EINVAL;
	}

	if (dev->port->type != MCDE_PORTTYPE_DSI) {
		dev_err(&dev->dev,
			"%s:Invalid port type %d\n",
			__func__, dev->port->type);
		return -EINVAL;
	}

	mcde_disp_dev = dev;

	if (gpio_request(pdata->reset_gpio, dev->name))
		dev_err(&dev->dev, "%s:Failed to request gpio %d\n",
			__func__, pdata->reset_gpio);

	if (gpio_request(pdata->lcm_3v, dev->name))
		dev_err(&dev->dev, "%s:Failed to request gpio %d\n",
			__func__, pdata->lcm_3v);

	if (gpio_request(pdata->lcm_id0_im1, dev->name))
		dev_err(&dev->dev, "%s:Failed to request gpio %d\n",
			__func__, pdata->lcm_id0_im1);

	if (gpio_request(pdata->lcm_id1_im1, dev->name))
		dev_err(&dev->dev, "%s:Failed to request gpio %d\n",
			__func__, pdata->lcm_id1_im1);

	if (gpio_request(pdata->lcm_io_1v8, dev->name))
		dev_err(&dev->dev, "%s:Failed to request gpio %d\n",
			__func__, pdata->lcm_io_1v8);

	if (cp2_get_board_revision() >= 1) {
		gpio_direction_output(pdata->lcm_id0_im1, 1);
		gpio_direction_output(pdata->lcm_id1_im1, 1);
		hr_msleep(100);
		gpio_direction_input(pdata->lcm_id0_im1);
		gpio_direction_input(pdata->lcm_id1_im1);
		lcm_id0 = gpio_get_value(pdata->lcm_id0_im1);
		lcm_id1 = gpio_get_value(pdata->lcm_id1_im1);

		if ((lcm_id0 == 0) && (lcm_id1 == 1)) {
			lcm_vendor = AUO_NOVATEK_NT35512;
			pr_info("%s (AUO_NOVATEK)\n", __func__);

			/* HTC_DISP_MARK Hank, let power on and resume go through the same flow */
			/*gpio_direction_output(pdata->lcm_id1_im1, 0);
			gpio_direction_output(pdata->reset_gpio, 0);
			gpio_direction_output(pdata->lcm_io_1v8, 1);
			gpio_direction_output(pdata->lcm_3v, 1);
			hr_msleep(40);
			gpio_direction_output(pdata->reset_gpio, 1);
			gpio_direction_output(pdata->reset_gpio, 0);
			hr_msleep(1);
			gpio_direction_output(pdata->reset_gpio, 1);
			hr_msleep(120);*/
		} else if ((lcm_id0 == 1) && (lcm_id1 == 0)) {
			lcm_vendor = JDI_NOVATEK_NT35512;
			pr_info("%s (JDI_NOVATEK)\n", __func__);

			/* HTC_DISP_MARK Hank, let power on and resume go through the same flow */
			/*gpio_direction_output(pdata->lcm_id1_im1, 0);
			gpio_direction_output(pdata->lcm_io_1v8, 1);
			hr_msleep(5);
			gpio_direction_output(pdata->lcm_3v, 1);
			hr_msleep(50);
			gpio_direction_output(pdata->reset_gpio, 1);
			hr_msleep(10);
			gpio_direction_output(pdata->reset_gpio, 0);
			hr_msleep(10);
			gpio_direction_output(pdata->reset_gpio, 1);
			hr_msleep(120);*/
		} else {
			pr_info("%s unknown panel vendor for probe!\n", __func__);
		}
	} else {
		pr_info("%s (LG_NOVATEK)\n", __func__);

		gpio_direction_output(pdata->lcm_io_1v8, 1);
		hr_msleep(1);
		gpio_direction_output(pdata->lcm_io_1v8, 0);
		gpio_direction_output(pdata->lcm_io_1v8, 1);
		hr_msleep(2);
		gpio_direction_output(pdata->lcm_3v, 1);
		hr_msleep(2);
		gpio_direction_output(pdata->lcm_id1_im1, 0);
		gpio_direction_output(pdata->reset_gpio, 1);
		hr_msleep(10);
		gpio_direction_output(pdata->reset_gpio, 0);
		hr_msleep(30);
		gpio_direction_output(pdata->reset_gpio, 1);
		hr_msleep(60);
	}

	/* Setup IM1 as output after reading what we wanted */
	gpio_direction_output(pdata->lcm_id0_im1, 0);
	gpio_set_value(pdata->lcm_id0_im1, 0);
	gpio_direction_output(pdata->lcm_id1_im1, 0);
	gpio_set_value(pdata->lcm_id1_im1, 0);

	/* 
	 * HTC_DISP_ADD Hank, let video mode panel go through the 
	 * same flow as resume when power on. It is for power
	 * sequence of panel Spec.
	 */
	if (cp2_get_board_revision() >= 1) {
		dev->power_mode = MCDE_DISPLAY_PM_OFF;
	} else {
		/* Save state that power is now on */
		dev->power_mode = MCDE_DISPLAY_PM_STANDBY;
	}

	dev->platform_enable = acx433akm_platform_enable;
	dev->platform_disable = acx433akm_platform_disable;
	dev->set_power_mode = acx433akm_set_power_mode;

	if (cp2_get_board_revision() >= 1) {
		dev->try_video_mode = try_video_mode;
		dev->set_video_mode = set_video_mode;
		dev->update = nt35512_update;
	}

	if (cp2_get_board_revision() >= 1) {
		if (lcm_vendor == AUO_NOVATEK_NT35512)
			pr_info("AUO NT35512 display probed\n");
		else
			pr_info("JDI NT35512 display probed\n");
	} else {
		pr_info("LG NT35510 display probed\n");
	}

	goto out;

out:
	return ret;
}

static int __devexit acx433akm_remove(struct mcde_display_device *dev)
{
	struct mcde_display_acx433akm_platform_data *pdata =
		dev->dev.platform_data;

	dev->set_power_mode(dev, MCDE_DISPLAY_PM_OFF);

	/* Release all GPIOs */

	/* 1.8V control */
	gpio_direction_input(pdata->lcm_io_1v8);
	gpio_free(pdata->lcm_io_1v8);

	/* 3V control */
	gpio_direction_input(pdata->lcm_3v);
	gpio_free(pdata->lcm_3v);

	/* Reset GPIO */
	gpio_direction_input(pdata->reset_gpio);
	gpio_free(pdata->reset_gpio);

	/* IM1 */
	gpio_direction_input(pdata->lcm_id1_im1);
	gpio_free(pdata->lcm_id1_im1);

	/*ID0*/
	gpio_direction_input(pdata->lcm_id0_im1);
	gpio_free(pdata->lcm_id0_im1);
	return 0;
}

#if !defined(CONFIG_HAS_EARLYSUSPEND) && defined(CONFIG_PM)
static int acx433akm_resume(struct mcde_display_device *ddev)
{
	int ret;

	/* set_power_mode will handle call platform_enable */
	ret = ddev->set_power_mode(ddev, MCDE_DISPLAY_PM_STANDBY);
	if (ret < 0)
		dev_warn(&ddev->dev, "%s:Failed to resume display\n"
			, __func__);
	
	if (cp2_get_board_revision() < 1) {
		ddev->set_synchronized_update(ddev,
					ddev->get_synchronized_update(ddev));
	}
	
	ddev->update(ddev);
	return ret;
}

static int acx433akm_suspend(struct mcde_display_device *ddev, pm_message_t state)
{
	int ret;

	/* set_power_mode will handle call platform_disable */
	ret = ddev->set_power_mode(ddev, MCDE_DISPLAY_PM_OFF);
	if (ret < 0)
		dev_warn(&ddev->dev, "%s:Failed to suspend display\n"
			, __func__);
	return ret;
}
#endif

static struct mcde_display_driver acx433akm_driver = {
	.probe	= acx433akm_probe,
	.remove = acx433akm_remove,
#if !defined(CONFIG_HAS_EARLYSUSPEND) && defined(CONFIG_PM)
	.suspend = acx433akm_suspend,
	.resume = acx433akm_resume,
#else
	.suspend = NULL,
	.resume = NULL,
#endif
	.driver = {
		.name	= "mcde_disp_acx433akm",
	},
};

/* Module init */
static int __init mcde_display_acx433akm_init(void)
{
	pr_info("%s\n", __func__);

	return mcde_display_driver_register(&acx433akm_driver);
}
module_init(mcde_display_acx433akm_init);

static void __exit mcde_display_acx433akm_exit(void)
{
	pr_info("%s\n", __func__);

	mcde_display_driver_unregister(&acx433akm_driver);
}
module_exit(mcde_display_acx433akm_exit);

MODULE_AUTHOR("Snaku Lee<Snaku_Lee@htc.com>");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("ST-Ericsson MCDE DSI Sony ACX433AKM display driver");

