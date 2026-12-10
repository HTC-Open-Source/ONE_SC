/*
 * Copyright (C) ST-Ericsson SA 2011
 *
 * MCDE display DSI driver for HCT PYD-TD
 *
 * Author: Joakim Axelsson <joakim.axelsson AT stericsson.com>
 *  for ST-Ericsson.
 * Origin: display-generic-dsi.h written by:
 *  Marcus Lorentzon <marcus.xm.lorentzon@stericsson.com>
 *  for ST-Ericsson.
 *
 * License terms: GNU General Public License (GPL), version 2.
 */
#ifndef __MCDE_DISPLAY_SHARP_LS043T1__H__
#define __MCDE_DISPLAY_SHARP_LS043T1__H__

extern unsigned htc_get_pcbid(void);
extern unsigned htc_get_skuid(void);
extern int cp2_get_board_revision(void);
extern void mcde_chnl_stop_flow(struct mcde_chnl_state *chnl);

struct mcde_display_acx433akm_platform_data {
	int reset_gpio;
	int reset_delay; /* ms */
	int lcm_io_1v8;
	int lcm_3v;
	int power_delay;/* ms, Delay to wait for power on to stabilize */
	int lcm_id1_im1;
	int lcm_id0_im1;

};

#endif /* __MCDE_DISPLAY_SHARP_LS043T1__H__ */

