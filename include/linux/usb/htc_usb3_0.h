

enum {
	USB_FUNCTION_UMS = 0,
	USB_FUNCTION_ADB = 1,
	USB_FUNCTION_RNDIS,
	USB_FUNCTION_DIAG,
	USB_FUNCTION_SERIAL,
	USB_FUNCTION_PROJECTOR,
	USB_FUNCTION_FSYNC,
	USB_FUNCTION_MTP,
	USB_FUNCTION_MODEM,
	USB_FUNCTION_ECM,
	USB_FUNCTION_ACM,
	USB_FUNCTION_DIAG_MDM,
	USB_FUNCTION_RMNET,
	USB_FUNCTION_PHONET, /* HTC_KER_ADD, ken, enable STE phonet function */
	USB_FUNCTION_STE_MODEM,
	USB_FUNCTION_ACCESSORY,
};

struct usb_pid_table {
	u32 usb_function_flag;
	u32 pid;
};

struct usb_string_node{
	u32 usb_function_flag;
	char *name;
};

struct htc_usb_pid {
	struct usb_pid_table *usb_pid_table_array;
	u32 length;
};

static struct usb_string_node usb_string_array[] = {
	{
		.usb_function_flag = 1 << USB_FUNCTION_RNDIS,
		.name = "rndis",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_UMS,
		.name = "mass_storage",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_ADB,
		.name = "adb",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_ECM,
		.name = "ecm",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_SERIAL,
		.name = "serial",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_MTP,
		.name = "mtp",
	},
	/* HTC_KER_START, ken, enable STE phonet function */
	{
		.usb_function_flag = 1 << USB_FUNCTION_ACM,
		.name = "acm",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_PHONET,
		.name = "phonet",
	},
	/* HTC_KER_END */
	{
		.usb_function_flag = 1 << USB_FUNCTION_STE_MODEM,
		.name = "ste_modem",
	},
	{
		.usb_function_flag = 1 << USB_FUNCTION_ACCESSORY,
		.name = "accessory",
	},
};
#define PID_ACM 0x0ff4

static struct usb_pid_table usb_products[] = {
	{
		.usb_function_flag = 1 << USB_FUNCTION_UMS,
		.pid = 0x0ff9,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_UMS) | (1 << USB_FUNCTION_ADB),
		.pid = 0x0cd3,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_UMS) | (1 << USB_FUNCTION_ADB) | (1 << USB_FUNCTION_SERIAL) ,
		.pid = 0x0fd1,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_RNDIS) | (1 << USB_FUNCTION_ADB),
		.pid = 0x0ffc,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_RNDIS),
		.pid = 0x0ffe,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_ECM),
		.pid = 0x0ff8,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_ADB) |(1 << USB_FUNCTION_MTP) ,
		.pid = 0x0ca8,
	},
	/* HTC_KER_START, ken, enable STE phonet function */
	{
		.usb_function_flag = (1 << USB_FUNCTION_ACM) | (1 << USB_FUNCTION_ECM) | (1 << USB_FUNCTION_UMS) | (1 << USB_FUNCTION_ADB) | (1 << USB_FUNCTION_PHONET),
		.pid = 0x2323,
	},
	/* HTC_KER_END */
	{
		.usb_function_flag = (1 << USB_FUNCTION_UMS) | (1 << USB_FUNCTION_ADB) | (1 << USB_FUNCTION_STE_MODEM) ,
		.pid = 0xfe8,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_UMS) | (1 << USB_FUNCTION_STE_MODEM) ,
		.pid = 0xfe9,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_ACCESSORY) | (1 << USB_FUNCTION_ADB),
		.pid = 0x2d01,
	},
	{
		.usb_function_flag = (1 << USB_FUNCTION_ACCESSORY),
		.pid = 0x2d00,
	},
};


static struct htc_usb_pid htc_usb_pid_table = {
	.usb_pid_table_array = usb_products,
	.length = ARRAY_SIZE(usb_products),
};
