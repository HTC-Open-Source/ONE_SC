
#include <linux/if_ether.h>

struct android_usb_platform_data {
	/* USB device descriptor fields */
	__u16 vendor_id;
	/* Default product ID. */
	__u16 product_id;
	/* To indicate the GPIO num for USB id
	 */
	int	usb_id_pin_gpio;
	char	*serial_number;

	char	*manufacturer_name;
	char	*product_name;

	/* rndis */
	char	*rndisVendorDescr;
	u32	rndisVendorID;
	u8	rndisEthaddr[ETH_ALEN];

	/* ecm */
	char	*ecmVendorDescr;
	u32	ecmVendorID;
	u8	ecmEthaddr[ETH_ALEN];
	/* serial */
	char *fserial_init_string;
	/* ums initial parameters */

	/* number of LUNS */
	int nluns;
	/* bitmap of lun to indicate cdrom disk.
	* NOTE: Only support one cdrom disk
	* and it must be located in last lun */
	int cdrom_lun;
};
