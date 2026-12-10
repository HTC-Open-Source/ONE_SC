/*
 * Copyright (C) HTC Corperation 2012
 *
 *
 * License terms:
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as published
 * by the Free Software Foundation.
 */

#ifndef BCM4330_CODEC_H
#define BCM4330_CODEC_H


struct bcm4330_codec_dai_data {
	struct mutex mutex;
	unsigned int rx_active;
	unsigned int tx_active;
	int input_select;
	int output_select;
};

struct bcm4330_codec{
	unsigned int session;
};

#define BCM4330_DAI_SLOT0_SHIFT	0
#define BCM4330_DAI_SLOT1_SHIFT	1
#define BCM4330_DAI_SLOT2_SHIFT	2
#define BCM4330_DAI_SLOT3_SHIFT	3

#define INTERFACE0_INPUT_SELECT 0x00
#define INTERFACE1_INPUT_SELECT 0x01
#define INTERFACE0_OUTPUT_SELECT 0x02
#define INTERFACE1_OUTPUT_SELECT 0x03

#endif /* BCM4330_CODEC_H */
