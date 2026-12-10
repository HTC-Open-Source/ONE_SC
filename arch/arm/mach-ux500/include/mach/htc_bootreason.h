/*
 *  Copyright (C) 2011 HTC Incorporated
 *
 *  This software is licensed under the terms of the GNU General Public
 *  License version 2, as published by the Free Software Foundation, and
 *  may be copied, distributed, and modified under those terms.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 */

#ifndef _HTC_BOOTREASON_H
#define _HTC_BOOTREASON_H

#define RESET_REASON_RECORD_TAG			 0x55AA55AA
#define RESET_REASON_GLOBAL_COLD_RESET	 0x00000002
#define RESET_REASON_FASTBOOT			 0x77665500
#define RESET_REASON_REBOOT				 0x77665501
#define RESET_REASON_RECOVERY			 0x77665502
#define RESET_REASON_RAMDUMP			 0x77665503
#define RESET_REASON_NORMAL			     0x77665504

#define RESET_REASON_ERASEFLASH			 0x776655EF
#define RESET_REASON_OEM_BASE			 0x6F656D00

typedef struct _HTC_RESET_RECORD {
	unsigned int checksum;
	unsigned int tag;
	unsigned int size;
	unsigned int reset_reason;
} HTC_RESET_RECORD;

struct mem_boot_reason {
	u32 start;
	u32 size;
};

extern struct mem_boot_reason htc_boot_reason;
extern struct mem_boot_reason htc_boot_reason2;

#ifdef CONFIG_MACH_U8500_FIT
extern int modem_crash_state;
#endif
extern unsigned htc_get_config(unsigned id);
extern int get_crash_kernel_address(void);
#endif
