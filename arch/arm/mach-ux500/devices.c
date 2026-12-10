/*
 * Copyright (C) ST-Ericsson SA 2010
 *
 * Author: Rabin Vincent <rabin.vincent@stericsson.com> for ST-Ericsson
 * License terms: GNU General Public License (GPL) version 2
 */

#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/amba/bus.h>

/* HTC_PROC_EMMC_START */
#include <asm/mach/flash.h>
/* HTC_PROC_EMMC_END */

#include <mach/board.h>
#include <asm/setup.h>

#include <mach/crypto-ux500.h>
#include <mach/hardware.h>
#include <mach/setup.h>

static char *df_serialno = "000000000000";
static char *board_sn;
static int mfg_modem_mode = 0;
static char *ux500_chipset_id;

#define MFG_GPIO_TABLE_MAX_SIZE        0x400
static unsigned char mfg_gpio_table[MFG_GPIO_TABLE_MAX_SIZE];

#ifdef CONFIG_STE_TRACE_MODEM
#include <linux/db8500-modem-trace.h>
#endif

#ifdef CONFIG_USB_ANDROID
#include <linux/usb/android_composite.h>
#endif

#include <mach/board_revision.h>    /* HTC_KER_ADD, Winster @Get board revision by skuid & pcbid. */
#define XA 0	/* HTC_KER_ADD, Winster @API for checking PCB ID. */
#define XB 1	/* HTC_KER_ADD, Winster @API for checking PCB ID. */

static struct resource ram_console_resources[] = {
        {
                .start  = 0,
                .end    = 0,
                .flags  = IORESOURCE_MEM,
        },
};

static int __init early_ram_console(char *p)
{
	unsigned int size=0;

	size = memparse(p, &p)-SZ_128K;

	if (*p != '@')
		goto no_at;

	ram_console_resources[0].start = memparse(p + 1, &p);
	ram_console_resources[0].end = ram_console_resources[0].start + size -1;

	return 0;

no_at:
	return -EINVAL;
}
early_param("ram_console", early_ram_console);

struct platform_device ram_console_device = {
        .name           = "ram_console",
        .id             = -1,
        .num_resources  = ARRAY_SIZE(ram_console_resources),
        .resource       = ram_console_resources,
};


#ifdef CONFIG_STE_TRACE_MODEM
static struct resource trace_resource = {
	.start	= 0,
	.end	= 0,
	.name	= "db8500-trace-area",
	.flags	= IORESOURCE_MEM
};

static struct db8500_trace_platform_data trace_pdata = {
	.ape_base = U8500_APE_BASE,
	.modem_base = U8500_MODEM_BASE,
};

struct platform_device u8500_trace_modem = {
	.name	= "db8500-modem-trace",
	.id = 0,
	.dev = {
		.init_name = "db8500-modem-trace",
		.platform_data = &trace_pdata,
	},
	.num_resources = 1,
	.resource = &trace_resource,
};

static int __init early_trace_modem(char *p)
{
	struct resource *data = &trace_resource;
	u32 size = memparse(p, &p);
	if (*p == '@')
		data->start = memparse(p + 1, &p);
	data->end = data->start + size - 1;
	return 0;
}

early_param("mem_mtrace", early_trace_modem);
#endif

#ifdef CONFIG_HWMEM
struct platform_device ux500_hwmem_device = {
	.name = "hwmem",
};
#endif

void __init amba_add_devices(struct amba_device *devs[], int num)
{
	int i;

	for (i = 0; i < num; i++) {
		struct amba_device *d = devs[i];
		amba_device_register(d, &iomem_resource);
	}
}

/* HTC_KER_ADD_START, Winster @API for checking PCB ID. */
static unsigned g_htc_skuid;
unsigned htc_get_skuid(void)
{
	return g_htc_skuid;
}
EXPORT_SYMBOL(htc_get_skuid);

static unsigned g_htc_pcbid;
unsigned htc_get_pcbid(void)
{
	return g_htc_pcbid;
}
EXPORT_SYMBOL(htc_get_pcbid);
/* HTC_KER_ADD_END, Winster @API for checking PCB ID. */

#define ATAG_SMI 0x4d534D71
/* setup calls mach->fixup, then parse_tags, parse_cmdline
 * We need to setup meminfo in mach->fixup, so this function
 * will need to traverse each tag to find smi tag.
 */
int __init parse_tag_smi(const struct tag *tags)
{
	int smi_sz = 0, find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_SMI) {
			printk(KERN_DEBUG "[K] find the smi tag\n");
			find = 1;
			break;
		}
	}
	if (!find)
		return -1;

	printk(KERN_DEBUG "[K] parse_tag_smi: smi size = %d\n", t->u.mem.size);
	smi_sz = t->u.mem.size;
	return smi_sz;
}
__tagtable(ATAG_SMI, parse_tag_smi);


#define ATAG_HWID 0x4d534D72
int __init parse_tag_hwid(const struct tag *tags)
{
	int hwid = 0, find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_HWID) {
			printk(KERN_DEBUG "[K] find the hwid tag\n");
			find = 1;
			break;
		}
	}

	if (find)
		hwid = t->u.revision.rev;
	printk(KERN_DEBUG "[K] parse_tag_hwid: hwid = 0x%x\n", hwid);
	return hwid;
}
__tagtable(ATAG_HWID, parse_tag_hwid);

#define ATAG_SKUID 0x4d534D73
int __init parse_tag_skuid(const struct tag *tags)
{
	int skuid = 0, find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_SKUID) {
			printk(KERN_DEBUG "[K] find the skuid tag\n");
			find = 1;
			break;
		}
	}

	/* HTC_KER_MOD_START, Winster @API for checking PCB ID. */
	if (find) {
		skuid = t->u.revision.rev;
		g_htc_skuid = skuid;
	}
	/* HTC_KER_MOD_END, Winster @API for checking PCB ID. */
	printk(KERN_DEBUG "[K] parse_tag_skuid: hwid = 0x%x\n", skuid);
	return skuid;
}
__tagtable(ATAG_SKUID, parse_tag_skuid);

/* HTC_KER_ADD_START, Winster @API for checking PCB ID. */
int __init parse_tag_pcbid(const struct tag *tags)
{
	int pcbid= 0, find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_HTC_PCBID) {
			printk(KERN_DEBUG "find the pcbid tag\n");
			find = 1;
			break;
		}
	}

	if (find) {
		pcbid = t->u.revision.rev;
		g_htc_pcbid = pcbid;
	}
	printk(KERN_DEBUG "parse_tag_pcbid: pcbid = 0x%x\n", pcbid);
	return pcbid;
}
__tagtable(ATAG_HTC_PCBID, parse_tag_pcbid);
/* HTC_KER_ADD_END, Winster @API for checking PCB ID. */

#define ATAG_ENGINEERID 0x4d534D75
unsigned engineerid;
EXPORT_SYMBOL(engineerid);
int __init parse_tag_engineerid(const struct tag *tags)
{
	int find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_ENGINEERID) {
			printk(KERN_DEBUG "[K] find the engineer tag\n");
			find = 1;
			break;
		}
	}

	if (find)
		engineerid = t->u.revision.rev;
	printk(KERN_DEBUG "[K] parse_tag_engineerid: hwid = 0x%x\n", engineerid);
	return engineerid;
}
__tagtable(ATAG_ENGINEERID, parse_tag_engineerid);

/* Proximity sensor calibration values */
unsigned int als_kadc;
EXPORT_SYMBOL(als_kadc);
static int __init parse_tag_als_calibration(const struct tag *tag)
{
	als_kadc = tag->u.als_kadc.kadc;

	return 0;
}

__tagtable(ATAG_ALS, parse_tag_als_calibration);

/* G-Sensor calibration value */
unsigned int gs_kvalue;
EXPORT_SYMBOL(gs_kvalue);

static int __init parse_tag_gs_calibration(const struct tag *tag)
{
	gs_kvalue = tag->u.revision.rev;
	printk(KERN_DEBUG "[K] %s: gs_kvalue = 0x%x\n", __func__, gs_kvalue);
	return 0;
}

__tagtable(ATAG_GS, parse_tag_gs_calibration);

/* Proximity sensor calibration values */
unsigned int ps_kparam1;
EXPORT_SYMBOL(ps_kparam1);

unsigned int ps_kparam2;
EXPORT_SYMBOL(ps_kparam2);

static int __init parse_tag_ps_calibration(const struct tag *tag)
{
	ps_kparam1 = tag->u.serialnr.low;
	ps_kparam2 = tag->u.serialnr.high;

	printk(KERN_INFO "[K] %s: ps_kparam1 = 0x%x, ps_kparam2 = 0x%x\n",
		__func__, ps_kparam1, ps_kparam2);

	return 0;
}

__tagtable(ATAG_PS, parse_tag_ps_calibration);

/* camera values */
#define ATAG_CAM	0x54410021

int __init parse_tag_cam(const struct tag *tags)
{
int mem_size = 0, find = 0;
struct tag *t = (struct tag *)tags;

for (; t->hdr.size; t = tag_next(t)) {
	if (t->hdr.tag == ATAG_CAM) {
		printk(KERN_DEBUG "[K] find the memsize tag\n");
		find = 1;
		break;
	}
}

if (find) {
	mem_size = t->u.revision.rev;
}
printk(KERN_DEBUG "[K] parse_tag_memsize: %d\n", mem_size);
return mem_size;
}
__tagtable(ATAG_CAM, parse_tag_cam);

#define ATAG_HERO_PANEL_TYPE 0x4d534D74
int panel_type;
int __init tag_panel_parsing(const struct tag *tags)
{
	panel_type = tags->u.revision.rev;

	printk(KERN_DEBUG "[K] %s: panel type = %d\n", __func__,
		panel_type);

	return panel_type;
}
__tagtable(ATAG_HERO_PANEL_TYPE, tag_panel_parsing);

#define ATAG_MFG_GPIO_TABLE 0x59504551
int __init parse_tag_mfg_gpio_table(const struct tag *tags)
{
       unsigned char *dptr = (unsigned char *)(&tags->u);
       __u32 size;

       size = min((__u32)(tags->hdr.size - 2) * sizeof(__u32), (__u32)MFG_GPIO_TABLE_MAX_SIZE);
       memcpy(mfg_gpio_table, dptr, size);
       return 0;
}
__tagtable(ATAG_MFG_GPIO_TABLE, parse_tag_mfg_gpio_table);

char *board_get_mfg_sleep_gpio_table(void)
{
	return mfg_gpio_table;
}
EXPORT_SYMBOL(board_get_mfg_sleep_gpio_table);
static int mfg_mode;
int __init board_mfg_mode_init(char *s)
{
	if (!strcmp(s, "normal"))
		mfg_mode = 0;
	else if (!strcmp(s, "factory2"))
		mfg_mode = 1;
	else if (!strcmp(s, "recovery"))
		mfg_mode = 2;
	else if (!strcmp(s, "charge"))
		mfg_mode = 3;
	else if (!strcmp(s, "power_test"))
		mfg_mode = 4;
	else if (!strcmp(s, "offmode_charging"))
		mfg_mode = 5;
	else if (!strcmp(s, "mfgkernel:diag58"))
		mfg_mode = 6;
	else if (!strcmp(s, "gift_mode"))
		mfg_mode = 7;
	else if (!strcmp(s, "mfgkernel"))
		mfg_mode = 8;
	else if (!strcmp(s, "krouter_via"))
		mfg_mode = 9;
	else if (!strcmp(s, "radiorouter_via") || !strcmp(s, "krouter_ets") || !strcmp(s, "krouter_usb"))
		mfg_mode = 10;
	return 1;
}
__setup("androidboot.mode=", board_mfg_mode_init);


int board_mfg_mode(void)
{
	return mfg_mode;
}

EXPORT_SYMBOL(board_mfg_mode);

static int build_flag;

static int __init board_bootloader_setup(char *str)
{
	char temp[strlen(str) + 1];
	char *p = NULL;
	char *build = NULL;
	char *args = temp;

	printk(KERN_INFO "[K] %s: %s\n", __func__, str);

	strcpy(temp, str);

	/*parse the last parameter*/
	while ((p = strsep(&args, ".")) != NULL) build = p;

	/* Sometime hboot version would change from .X000 to .X001, .X002,...
	 * So compare the first character to avoid unnecessary error.
	 */
	if (build) {
		if (build[0] == '0') {
			printk(KERN_INFO "[K] %s: SHIP BUILD\n", __func__);
			build_flag = SHIP_BUILD;
		} else if (build[0] == '2') {
			printk(KERN_INFO "[K] %s: ENG BUILD\n", __func__);
			build_flag = ENG_BUILD;
		} else if (build[0] == '1') {
			printk(KERN_INFO "[K] %s: MFG BUILD\n", __func__);
			build_flag = MFG_BUILD;
		} else {
			printk(KERN_INFO "[K] %s: default ENG BUILD\n", __func__);
			build_flag = ENG_BUILD;
		}
	}
	return 1;
}
__setup("androidboot.bootloader=", board_bootloader_setup);

int board_build_flag(void)
{
	return build_flag;
}

EXPORT_SYMBOL(board_build_flag);

static int __init board_serialno_setup(char *serialno)
{
	char *str;

	if (board_mfg_mode() || !strlen(serialno))
		str = df_serialno;
	else
		str = serialno;
#ifdef CONFIG_USB_FUNCTION
	msm_hsusb_pdata.serial_number = str;
#endif
#ifdef CONFIG_USB_ANDROID
	android_usb_pdata.serial_number = str;
#endif
	printk(KERN_INFO "board_serialno_setup: board_sn = %s\n", str);
	board_sn = str;
	return 1;
}

__setup("androidboot.serialno=", board_serialno_setup);

char *board_serialno(void)
{
	return board_sn;
}

static unsigned int radio_flag;
int __init radio_flag_init(char *s)
{
	radio_flag = simple_strtoul(s, 0, 16);
	return 1;
}
__setup("radioflag=", radio_flag_init);

unsigned int get_radio_flag(void)
{
	return radio_flag;
}

static unsigned long kernel_flag;
int __init kernel_flag_init(char *s)
{
	int ret;
	ret = strict_strtoul(s, 16, &kernel_flag);
	return 1;
}
__setup("kernelflag=", kernel_flag_init);

unsigned long get_kernel_flag(void)
{
	return kernel_flag;
}

static char *sku_color_tag = NULL;
static int __init board_set_qwerty_color_tag(char *get_sku_color)
{
	if (strlen(get_sku_color))
		sku_color_tag = get_sku_color;
	else
		sku_color_tag = NULL;
	return 1;
}
__setup("androidboot.qwerty_color=", board_set_qwerty_color_tag);

void board_get_sku_color_tag(char **ret_data)
{
	*ret_data = sku_color_tag;
}
EXPORT_SYMBOL(board_get_sku_color_tag);

static int usb_ats;
int __init board_ats_init(char *s)
{
	usb_ats = simple_strtoul(s, 0, 10);
	return 1;
}
__setup("ats=", board_ats_init);


int board_get_usb_ats(void)
{
	return usb_ats;
}

EXPORT_SYMBOL(board_get_usb_ats);

int __init board_mfg_mdoem_mode_init(char *s)
{
	if (!strcmp(s, "normal"))
		mfg_modem_mode = 0;
	else if (!strcmp(s, "radiorouterA"))
		mfg_modem_mode = 2;
	else if (!strcmp(s, "radiorouter"))
		mfg_modem_mode = 1;

	return 1;
}
__setup("androidboot.testmode=", board_mfg_mdoem_mode_init);


int board_mfg_modem_mode(void)
{
	return mfg_modem_mode;
}

EXPORT_SYMBOL(board_mfg_modem_mode);

/* HTC_PROC_EMMC_START */
static char *emmc_tag;
static int __init board_set_emmc_tag(char *get_hboot_emmc)
{
	if (strlen(get_hboot_emmc))
		emmc_tag = get_hboot_emmc;
	else
		emmc_tag = NULL;
	return 1;
}
__setup("androidboot.emmc=", board_set_emmc_tag);

int board_emmc_boot(void)
{
	if (emmc_tag) {
		if (!strcmp(emmc_tag, "true"))
			return 1;
	}

	return 0;
}
struct flash_platform_data ux500_nand_data = {
	.parts		= NULL,
	.nr_parts	= 0,
};
/* HTC_PROC_EMMC_END */

/* HTC_KER_ADD_START, Winster @API for checking PCB ID. */
int cp2_is_evt_xa(void)
{
	if ((htc_get_pcbid()==XA) && htc_get_skuid()) {
		return 1;
	}
	return 0;
}
/* HTC_KER_ADD_END, Winster @API for checking PCB ID. */

/* HTC_KER_ADD_START, Winster @API for checking PCB ID. */
int cp2_is_evt_xb(void)
{
	if ((htc_get_pcbid()==XB) && htc_get_skuid()) {
		return 1;
	}
	return 0;
}
/* HTC_KER_ADD_END, Winster @API for checking PCB ID. */

/* HTC_KER_ADD_START, Winster @Get board revision by skuid & pcbid. */
int cp2_get_board_revision(void)
{
    unsigned int htc_skuid = 0, htc_pcbid = 0;

    /* Get HTC skuid & pcbid. */
    htc_skuid = htc_get_skuid();
    htc_pcbid = htc_get_pcbid();

    /* Check the board revision. */
    if (htc_skuid == 0) {
        return BOARD_EVM;       /* 0: EVM */
    }
    else {
        if ((htc_pcbid >= HTC_PCBID_EVT_MIN) && (htc_pcbid <= HTC_PCBID_EVT_MAX)) {
            /*
             * EVT/DVT build: htc_pcbid = 0(0x00) ~ 7(0x07)
             * htc_pcbid: XA=>0, XB=>1, XC=>2, ..., XH=>7,
             * return (htc_pcbid + 1): XA=>(0+1)=1, XB=>(1+1)=2, XC=>(2+1)=3, ..., XH=>(7+1)=8.
             */
            return (htc_pcbid + 1);
        }
        else if ((htc_pcbid >= HTC_PCBID_PVT_MIN) && (htc_pcbid <= HTC_PCBID_PVT_MAX)) {
            /*
             * PVT build: htc_pcbid = 128(0x80) ~ 135(0x87)
             * htc_pcbid: A=>128, B=>129, C=>130, ..., H=>135,
             * return (htc_pcbid): A=>128, B=>129, C=>130, ..., H=>135.
             */
            return htc_pcbid;
        }
        else {
            printk(KERN_ERR "%s(%d): Unknown board revision!! skuid=[0x%08X], pcbid=[0x%02X].\n", __func__, __LINE__, htc_skuid, htc_pcbid);
            return BOARD_UNKNOWN;   /* (-1): Unknown */
        }
    }
}
/* HTC_KER_ADD_END, Winster @Get board revision by skuid & pcbid. */

static char *emmc_mid_tag;
static int __init board_set_emmc_mid_tag(char *get_hboot_emmc)
{
	if (strlen(get_hboot_emmc))
		emmc_mid_tag = get_hboot_emmc;
	else
		emmc_mid_tag = NULL;
	return 1;
}
__setup("androidboot.emmc_mid=", board_set_emmc_mid_tag);

#define ATAG_MEMSIZE 0x5441001e
unsigned memory_size;
int __init parse_tag_memsize(const struct tag *tags)
{
	int mem_size = 0, find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_MEMSIZE) {
			printk(KERN_DEBUG "find the memsize tag\n");
			find = 1;
			break;
		}
	}

	if (find) {
		memory_size = t->u.revision.rev;
		mem_size = t->u.revision.rev;
	}
	printk(KERN_DEBUG "parse_tag_memsize: %d\n", memory_size);
	return mem_size;
}
__tagtable(ATAG_MEMSIZE, parse_tag_memsize);

/* HTC_KER_ADD_START,  jet,  to transfer some rf sku info to CBP */
#define ATAG_RFSKU 0x59504652
static struct tag_rfsku tag_rfsku_buf;
static struct tag_rfsku * rf_sku = &tag_rfsku_buf;
unsigned char * get_htc_smem(void)
{
	return (unsigned char *)rf_sku;
}
EXPORT_SYMBOL(get_htc_smem);

int __init parse_tag_rfsku(const struct tag *tags)
{
	int find = 0;
	struct tag *t = (struct tag *)tags;

	for (; t->hdr.size; t = tag_next(t)) {
		if (t->hdr.tag == ATAG_RFSKU) {
			printk(KERN_DEBUG "find the RFSKU tag\n");
			find = 1;
			break;
		}
	}

	if (find) {
		memcpy(rf_sku,&(t->u.rfsku),sizeof(t->u.rfsku));
	}
	return 0;
}

__tagtable(ATAG_RFSKU, parse_tag_rfsku);

/* HTC_KER_ADD_END,  jet,  to transfer some rf sku info to CBP */


#define ATAG_HTCCONFIG 0x54410449
#define HTC_CONFIG_SIZE 10

static unsigned g_htcconfig[HTC_CONFIG_SIZE];
static int __init parse_tag_htc_config(const struct tag *tag)
{
	int i;

	memset(g_htcconfig, 0x0, sizeof(g_htcconfig));
	for(i=0; i<HTC_CONFIG_SIZE; i++)
	{
		g_htcconfig[i] = *((unsigned *)(&tag->u)+i);
	}

	return 0;
}
__tagtable(ATAG_HTCCONFIG, parse_tag_htc_config);

unsigned htc_get_config(unsigned id)
{
	if( id>=HTC_CONFIG_SIZE ) return 0;

	return g_htcconfig[id];
}
EXPORT_SYMBOL(htc_get_config);

static int __init board_get_chipset_id(char *get_chipset_id)
{
	if (strlen(get_chipset_id))
		ux500_chipset_id = get_chipset_id;
	else
		ux500_chipset_id = NULL;
	printk(KERN_DEBUG "Chipset ID: %s\n", ux500_chipset_id);
	return 1;
}
__setup("chipset_id=", board_get_chipset_id);

char *get_ux500_chipset_id(void)
{
	return ux500_chipset_id;
}

EXPORT_SYMBOL(get_ux500_chipset_id);

static char *crash_kernel_tag;
static int __init board_get_crash_kernel_tag(char *get_crash_kernel)
{
	if (strlen(get_crash_kernel))
		crash_kernel_tag = get_crash_kernel;
	else
		crash_kernel_tag = NULL;
	return 1;
}
__setup("crashkernel=crashkernel=", board_get_crash_kernel_tag);

int ramdump_is_on(void)
{
	if (crash_kernel_tag) {
		if (!strcasecmp(crash_kernel_tag, "1M@0x5600000")) { // We regards the crash kernel postion is 0x5600000
			printk(KERN_DEBUG "Ramdump is on\n");
			return 1;
		}
	}
	printk(KERN_DEBUG "Ramdump is off\n");
	return 0;
}

EXPORT_SYMBOL(ramdump_is_on);

BLOCKING_NOTIFIER_HEAD(psensor_notifier_list);

int register_notifier_by_psensor(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&psensor_notifier_list, nb);
}

int unregister_notifier_by_psensor(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&psensor_notifier_list, nb);
}

static uint opt_disable_sdcard;

static int __init disablesdcard_setup(char *str)
{
	int cal = simple_strtol(str, NULL, 0);

	opt_disable_sdcard = cal;

	return 1;
}
#ifdef CONFIG_MACH_CP2DCG
__setup("board_cp2dcg.disable_sdcard=", disablesdcard_setup);
#endif
#ifdef CONFIG_MACH_CP2DTG
__setup("board_cp2dtg.disable_sdcard=", disablesdcard_setup);
#endif
#ifdef CONFIG_MACH_CP2DUG
__setup("board_cp2dug.disable_sdcard=", disablesdcard_setup);
#endif
#ifdef CONFIG_MACH_PROTOTD
__setup("board_prototd.disable_sdcard=", disablesdcard_setup);
#endif

int modem_own_sd_card(void)
{
	if (opt_disable_sdcard) {
		printk(KERN_DEBUG "Modem own SD Card\n");
		return 1;
	}
	printk(KERN_DEBUG "APE own SD Card\n");
	return 0;
}

EXPORT_SYMBOL(modem_own_sd_card);

static int crash_kernel_size = 0;
static int crash_kernel_address = 0;

static int __init crash_kernel(char *p)
{
	crash_kernel_size = memparse(p, &p);

	if (*p != '@')
		goto no_at;

	crash_kernel_address = memparse(p + 1, &p);

	return 0;

no_at:
	crash_kernel_size = 0;

	return -EINVAL;
}
early_param("crashkerne", crash_kernel);

int get_crash_kernel_address(void)
{
	if (!crash_kernel_address) {
		printk(KERN_DEBUG "Can't find out the crash kernel address\n");
		return -1;
	}

	printk(KERN_DEBUG "Crash kernel address=0x%x\n", crash_kernel_address);
	return crash_kernel_address;
}
EXPORT_SYMBOL(get_crash_kernel_address);

/* HTC_KER_START, footprint debug info */
//#define IDLE_MAGIC	0xaa11aa11
#define SUSPEND_MAGIC	0xbb22bb22		/* HTC_KER_ADD, Winster @Add suspend footprint */
#define CLKREQ_MAGIC	0xcc33cc33		/* HTC_KER_ADD, Michael Jiang for clock request debugging */

#if defined(CONFIG_MACH_CP2DCG)
void cp2dcg_debug_info_init(void)
{
	printk(KERN_EMERG "cp2dcg_debug_info_init start\n");
	//*(idle_enter_flag + 2) = IDLE_MAGIC;
	//*(idle_enter_flag + 3) = IDLE_MAGIC;
	/* HTC_KER_ADD_START, Winster @Add suspend footprint */
	*(suspend_footprint + 0) = SUSPEND_MAGIC;
	*(suspend_footprint + 1) = SUSPEND_MAGIC;
	*(suspend_footprint + 2) = SUSPEND_MAGIC;
	*(suspend_footprint + 3) = SUSPEND_MAGIC;
	/* HTC_KER_ADD_END, Winster @Add suspend footprint */

        /* HTC_KER_ADD_END, Michael Jiang  for clock request debugging */
        *(clkreq_fp + 0) = CLKREQ_MAGIC;
        *(clkreq_fp + 1) = CLKREQ_MAGIC;
        *(clkreq_fp + 2) = CLKREQ_MAGIC;
        *(clkreq_fp + 3) = CLKREQ_MAGIC;
        /* HTC_KER_ADD_END, Michael Jiang for clock request debugging  */

}
#elif defined(CONFIG_MACH_CP2DTG)
void cp2dtg_debug_info_init(void)
{
	printk(KERN_EMERG "cp2dtg_debug_info_init start\n");
	//*(idle_enter_flag + 2) = IDLE_MAGIC;
	//*(idle_enter_flag + 3) = IDLE_MAGIC;
	/* HTC_KER_ADD_START, Winster @Add suspend footprint */
	*(suspend_footprint + 0) = SUSPEND_MAGIC;
	*(suspend_footprint + 1) = SUSPEND_MAGIC;
	*(suspend_footprint + 2) = SUSPEND_MAGIC;
	*(suspend_footprint + 3) = SUSPEND_MAGIC;
	/* HTC_KER_ADD_END, Winster @Add suspend footprint */

        /* HTC_KER_ADD_END, Michael Jiang  for clock request debugging */
        *(clkreq_fp + 0) = CLKREQ_MAGIC;
        *(clkreq_fp + 1) = CLKREQ_MAGIC;
        *(clkreq_fp + 2) = CLKREQ_MAGIC;
        *(clkreq_fp + 3) = CLKREQ_MAGIC;
        /* HTC_KER_ADD_END, Michael Jiang for clock request debugging  */

}
#elif defined(CONFIG_MACH_CP2DUG)
void cp2dug_debug_info_init(void)
{
	printk(KERN_EMERG "cp2dug_debug_info_init start\n");
	//*(idle_enter_flag + 2) = IDLE_MAGIC;
	//*(idle_enter_flag + 3) = IDLE_MAGIC;
	/* HTC_KER_ADD_START, Winster @Add suspend footprint */
	*(suspend_footprint + 0) = SUSPEND_MAGIC;
	*(suspend_footprint + 1) = SUSPEND_MAGIC;
	*(suspend_footprint + 2) = SUSPEND_MAGIC;
	*(suspend_footprint + 3) = SUSPEND_MAGIC;
	/* HTC_KER_ADD_END, Winster @Add suspend footprint */

	/* HTC_KER_ADD_END, Michael Jiang  for clock request debugging */
        *(clkreq_fp + 0) = CLKREQ_MAGIC;
	*(clkreq_fp + 1) = CLKREQ_MAGIC;
	*(clkreq_fp + 2) = CLKREQ_MAGIC;
	*(clkreq_fp + 3) = CLKREQ_MAGIC;
	/* HTC_KER_ADD_END, Michael Jiang for clock request debugging  */
}
#elif defined(CONFIG_MACH_PROTOTD)
void prototd_debug_info_init(void)
{
	printk(KERN_EMERG "prototd_debug_info_init start\n");
	//*(idle_enter_flag + 2) = IDLE_MAGIC;
	//*(idle_enter_flag + 3) = IDLE_MAGIC;
	/* HTC_KER_ADD_START, Winster @Add suspend footprint */
	*(suspend_footprint + 0) = SUSPEND_MAGIC;
	*(suspend_footprint + 1) = SUSPEND_MAGIC;
	*(suspend_footprint + 2) = SUSPEND_MAGIC;
	*(suspend_footprint + 3) = SUSPEND_MAGIC;
	/* HTC_KER_ADD_END, Winster @Add suspend footprint */

        /* HTC_KER_ADD_END, Michael Jiang  for clock request debugging */
        *(clkreq_fp + 0) = CLKREQ_MAGIC;
        *(clkreq_fp + 1) = CLKREQ_MAGIC;
        *(clkreq_fp + 2) = CLKREQ_MAGIC;
        *(clkreq_fp + 3) = CLKREQ_MAGIC;
        /* HTC_KER_ADD_END, Michael Jiang for clock request debugging  */
}
#else /* CP2 Common, Should not be here!! */
void cp2_debug_info_init(void)
{
	printk(KERN_EMERG "cp2_debug_info_init start\n");
	//*(idle_enter_flag + 2) = IDLE_MAGIC;
	//*(idle_enter_flag + 3) = IDLE_MAGIC;
	/* HTC_KER_ADD_START, Winster @Add suspend footprint */
	*(suspend_footprint + 0) = SUSPEND_MAGIC;
	*(suspend_footprint + 1) = SUSPEND_MAGIC;
	*(suspend_footprint + 2) = SUSPEND_MAGIC;
	*(suspend_footprint + 3) = SUSPEND_MAGIC;
	/* HTC_KER_ADD_END, Winster @Add suspend footprint */
}
#endif
/* HTC_KER_END */
