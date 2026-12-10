/*
 * Copyright (C) ST-Ericsson SA 2012
 * Author: Pankaj Chikhale <pankaj.chikhale@stericsson.com> for ST-Ericsson
 * License terms: GNU General Public License (GPL) version 2
 */

#include <linux/modem/shrm/shrm.h>
#include <linux/modem/shrm/shrm_driver.h>
#include <linux/modem/shrm/shrm_private.h>
#include <linux/modem/shrm/shrm_config.h>


int send_shrm_sim_msg(void *data, size_t len);
int shrm_sim_client_init(struct shrm_dev *shrm);
void shrm_sim_client_exit(void);

