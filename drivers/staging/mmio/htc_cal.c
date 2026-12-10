/* Code to extract Camera AWB calibration information from ATAG
set up by the bootloader.

Copyright (C) 2008 Google, Inc.
Author: Dmitry Shmidt <dimitrysh@google.com>

This software is licensed under the terms of the GNU General Public
License version 2, as published by the Free Software Foundation, and
may be copied, distributed, and modified under those terms.
This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.
*/
 
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <asm/setup.h>
#include <linux/uaccess.h>
#include <linux/fs.h>

#define CAL_VERIFY "CAL_"
#define MAX_CAL_DATA_SIZE 1024

        struct htc_cal_header {
	    char               cal_verify[4];
            unsigned long int  header_size;
            unsigned long int  cal_data_size;
            unsigned long int  cal_data_checksum;
        };

        struct cal_file_type {
	    char               passfail[30];
	    char               Tolerance[30];
	    char               GoldenDataR_r[30];
	    char               GoldenDataR_g[30];
	    char               GoldenDataR_b[30];
	    char               ComputeNvmDataC_r[50];
	    char               ComputeNvmDataC_g[50];
	    char               ComputeNvmDataC_b[50];
            char               VariationVRg[30];
            char               VariationVBg[30];
            char               Fuse_ID1[30];
            char               Fuse_ID2[30];
	    char               Fuse_ID3[30];
            char               Fuse_ID4[30];
			char Delta[30];//HTC_CAM_ADD chuck
	};

struct htc_cal_struct {

        struct htc_cal_header  nvm_header;
        unsigned long int      nvm_header_checksum;
        char                   nvm_data[MAX_CAL_DATA_SIZE];

        struct htc_cal_header  gsample_header;
        unsigned long int      gsample_header_checksum;
        char                   gsample_data[MAX_CAL_DATA_SIZE];

        struct cal_file_type   cal_file;
        unsigned long int      cal_file_size;
        unsigned long int      cal_file_checksum;
};

/* configuration tags specific*/
#define ATAG_HTC_CAL	0x59504550 

#define AWB_CAL_MAX_SIZE	0x1000U     /* 0x1000 = 4096 bytes */

static unsigned char cam_awb_ram[AWB_CAL_MAX_SIZE];
static unsigned char cam_awb_ram_flash[AWB_CAL_MAX_SIZE];//HTC_CAM chuck

static int gCAM_AWB_CAL_LEN;

static int gCal_verify;
static int gCal_verify_flash;//HTC_CAM chuck

static unsigned long int gCal_file_len;
static unsigned long int gCal_file_len_flash;

static char gCal_file_buf[1024];
static char gCal_file_buf_flash[1024];


static unsigned long int check_sum(void *pData, unsigned long int data_size) {

	unsigned long int i, sum = 0;
        unsigned char* p;

        if (pData == NULL) goto end;

        p = (unsigned char*) pData;
		printk("chuck-p=%d\n", p);
		printk("chuck-data_size=%d\n", data_size);
        for (i = 0, sum = 0; i < data_size; i++)
            sum += p[i];
end:
	return sum;
}

int cal_verify(struct htc_cal_struct* pCal_str) {

        int ret = -1;

        if (strncmp( pCal_str->nvm_header.cal_verify, CAL_VERIFY, 4)) {
            goto end;
        }

		if(pCal_str->nvm_header.header_size == 16){//HTC_CAM add header size protection
	        if (pCal_str->nvm_header_checksum != check_sum( &(pCal_str->nvm_header), pCal_str->nvm_header.header_size)) {
	            goto end;
	        }
		}
		//printk("chuck-pCal_str->nvm_header.header_size=%ld\n", pCal_str->nvm_header.header_size);

		if(pCal_str->nvm_header.cal_data_size == 704){
	        if (pCal_str->nvm_header.cal_data_checksum != check_sum( pCal_str->nvm_data, pCal_str->nvm_header.cal_data_size)) {
	            goto end;
	        }
		}
		//printk("chuck-nvm_header.cal_data_checksum=%ld\n", pCal_str->nvm_header.cal_data_checksum);
        if (strncmp( pCal_str->gsample_header.cal_verify, CAL_VERIFY, 4)) {
            goto end;
        }

		if(pCal_str->gsample_header.header_size == 16){
	        if (pCal_str->gsample_header_checksum != check_sum( &(pCal_str->gsample_header), pCal_str->gsample_header.header_size)) {
	            goto end;
	        }
		}
		//printk("chuck-pCal_str->gsample_header.header_size=%ld\n", pCal_str->gsample_header.header_size);
		if(pCal_str->gsample_header.cal_data_size = 704){
	        if (pCal_str->gsample_header.cal_data_checksum != check_sum( pCal_str->gsample_data, pCal_str->gsample_header.cal_data_size)) {
	            goto end;
	        }
		}
		//printk("chuck-gsample_header.cal_data_checksum=%ld\n", pCal_str->gsample_header.cal_data_checksum);
		if(pCal_str->cal_file_size == 510){
	        if (pCal_str->cal_file_checksum != check_sum( &(pCal_str->cal_file), pCal_str->cal_file_size)) {
	            goto end;
	        }
		}
		//printk("chuck-pCal_str->cal_file_size=%ld\n", pCal_str->cal_file_size);

        ret = 0;
end:
	return ret;
}

unsigned char *get_cam_awb_cal(void)
{
	return cam_awb_ram;
}
unsigned char *get_cam_awb_cal_flash(void)
{
	return cam_awb_ram_flash;
}

EXPORT_SYMBOL(get_cam_awb_cal);
EXPORT_SYMBOL(get_cam_awb_cal_flash);

static int __init parse_tag_cam_awb_cal(const struct tag *tag)
{
	unsigned char *dptr = (unsigned char *)(&tag->u);
	unsigned int size;
        unsigned long int len;
		unsigned long int len_flash;//HTC_CAM_Add for flashlight calibration.
        char tempstr[40] = {0}; /* HTC_KER_MOD ken, modify size from 30 to 40 to fix PYD-TD-ICS Klocwork ANDROID #1521 */

	struct htc_cal_struct *pCal_str;
	struct htc_cal_struct *pCal_str_flash;

	size = min((tag->hdr.size - 2) * sizeof(__u32), AWB_CAL_MAX_SIZE);

	printk(KERN_INFO "CAM_AWB_CAL Data size = %d , 0x%x, size = %d\n",
			tag->hdr.size, tag->hdr.tag, size);

        gCAM_AWB_CAL_LEN = size;
	memcpy(cam_awb_ram, dptr, size);
	memcpy(cam_awb_ram_flash, dptr + size, size);
		
		pCal_str = (struct htc_cal_struct *) cam_awb_ram;
		pCal_str_flash = (struct htc_cal_struct *) cam_awb_ram_flash;
		
	
		gCal_verify = cal_verify(pCal_str);
			
		gCal_verify_flash = cal_verify(pCal_str_flash);
		
		
        gCal_file_len = 0;
		gCal_file_len_flash = 0;
        len = 0;
		len_flash =0;

        if (!gCal_verify) {

            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.passfail, len = strlen(pCal_str->cal_file.passfail));
            gCal_file_len += len;
            sprintf(tempstr, "nvm_cal_size:%lu\n\0", pCal_str->nvm_header.cal_data_size); /* HTC_KER_MOD ken, PYD-TD-ICS Klocwork ANDROID #1519 */
            memcpy(gCal_file_buf + gCal_file_len, tempstr, len = strlen(tempstr));
            gCal_file_len += len;
            sprintf(tempstr, "golden_sample_size:%lu\n\0", pCal_str->gsample_header.cal_data_size); /* HTC_KER_MOD ken, PYD-TD-ICS Klocwork ANDROID #1519 */
            memcpy(gCal_file_buf + gCal_file_len, tempstr, len = strlen(tempstr));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Tolerance, len = strlen(pCal_str->cal_file.Tolerance));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.GoldenDataR_r, len = strlen(pCal_str->cal_file.GoldenDataR_r));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.GoldenDataR_g, len = strlen(pCal_str->cal_file.GoldenDataR_g));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.GoldenDataR_b, len = strlen(pCal_str->cal_file.GoldenDataR_b));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.ComputeNvmDataC_r, len = strlen(pCal_str->cal_file.ComputeNvmDataC_r));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.ComputeNvmDataC_g, len = strlen(pCal_str->cal_file.ComputeNvmDataC_g));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.ComputeNvmDataC_b, len = strlen(pCal_str->cal_file.ComputeNvmDataC_b));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.VariationVRg, len = strlen(pCal_str->cal_file.VariationVRg));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.VariationVBg, len = strlen(pCal_str->cal_file.VariationVBg));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Fuse_ID1, len = strlen(pCal_str->cal_file.Fuse_ID1));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Fuse_ID2, len = strlen(pCal_str->cal_file.Fuse_ID2));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Fuse_ID3, len = strlen(pCal_str->cal_file.Fuse_ID3));
            gCal_file_len += len;
            memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Fuse_ID4, len = strlen(pCal_str->cal_file.Fuse_ID4));
            gCal_file_len += len;
			memcpy(gCal_file_buf + gCal_file_len, pCal_str->cal_file.Delta, len = strlen(pCal_str->cal_file.Delta));
            gCal_file_len += len;
         }
		//HTC_CAM copy the calibration data from aother 4k ram allocated.
		
		
		
		if(!gCal_verify_flash) {

            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.passfail, len_flash = strlen(pCal_str_flash->cal_file.passfail));
            gCal_file_len_flash += len_flash;
            sprintf(tempstr, "nvm_cal_size:%lu\n\0", pCal_str_flash->nvm_header.cal_data_size); /* HTC_KER_MOD ken, PYD-TD-ICS Klocwork ANDROID #1519 */
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, tempstr, len_flash = strlen(tempstr));
            gCal_file_len_flash += len_flash;
            sprintf(tempstr, "golden_sample_size:%lu\n\0", pCal_str_flash->gsample_header.cal_data_size); /* HTC_KER_MOD ken, PYD-TD-ICS Klocwork ANDROID #1519 */
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, tempstr, len_flash = strlen(tempstr));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Tolerance, len_flash = strlen(pCal_str_flash->cal_file.Tolerance));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.GoldenDataR_r, len_flash = strlen(pCal_str_flash->cal_file.GoldenDataR_r));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.GoldenDataR_g, len_flash = strlen(pCal_str_flash->cal_file.GoldenDataR_g));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.GoldenDataR_b, len_flash = strlen(pCal_str_flash->cal_file.GoldenDataR_b));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.ComputeNvmDataC_r, len_flash = strlen(pCal_str_flash->cal_file.ComputeNvmDataC_r));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.ComputeNvmDataC_g, len_flash = strlen(pCal_str_flash->cal_file.ComputeNvmDataC_g));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.ComputeNvmDataC_b, len_flash = strlen(pCal_str_flash->cal_file.ComputeNvmDataC_b));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.VariationVRg, len_flash = strlen(pCal_str_flash->cal_file.VariationVRg));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.VariationVBg, len_flash = strlen(pCal_str_flash->cal_file.VariationVBg));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Fuse_ID1, len_flash = strlen(pCal_str_flash->cal_file.Fuse_ID1));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Fuse_ID2, len_flash = strlen(pCal_str_flash->cal_file.Fuse_ID2));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Fuse_ID3, len_flash = strlen(pCal_str_flash->cal_file.Fuse_ID3));
            gCal_file_len_flash += len_flash;
            memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Fuse_ID4, len_flash = strlen(pCal_str_flash->cal_file.Fuse_ID4));
            gCal_file_len_flash += len_flash;			
			memcpy(gCal_file_buf_flash + gCal_file_len_flash, pCal_str_flash->cal_file.Delta, len_flash = strlen(pCal_str_flash->cal_file.Delta));
            gCal_file_len_flash += len_flash;
         }
		

#if 0
   {
         printk("cal_verify: %d\n", cal_verify(pCal_str));
	 printk("sizeof(struct htc_cal_struct): %d\n", sizeof(struct htc_cal_struct));
         printk("cal_str.nvm_header.cal_data_size: %d\n", pCal_str->nvm_header.cal_data_size);
         printk("cal_str.gsample_header.cal_data_size: %d\n", pCal_str->gsample_header.cal_data_size);
         printk("passfail: %s", pCal_str->cal_file.passfail);
         printk("Tolerance: %s", pCal_str->cal_file.Tolerance);
         printk("GoldenDataR_r: %s", pCal_str->cal_file.GoldenDataR_r);
         printk("GoldenDataR_g: %s", pCal_str->cal_file.GoldenDataR_g);
         printk("GoldenDataR_b: %s", pCal_str->cal_file.GoldenDataR_b);
         printk("ComputeNvmDataC_r: %s", pCal_str->cal_file.ComputeNvmDataC_r);
         printk("ComputeNvmDataC_g: %s", pCal_str->cal_file.ComputeNvmDataC_g);
         printk("ComputeNvmDataC_b: %s", pCal_str->cal_file.ComputeNvmDataC_b);
         printk("VariationVRg: %s", pCal_str->cal_file.VariationVRg);
         printk("VariationVBg: %s", pCal_str->cal_file.VariationVBg);
         printk("Fuse_ID1: %s", pCal_str->cal_file.Fuse_ID1);
         printk("Fuse_ID2: %s", pCal_str->cal_file.Fuse_ID2);
         printk("Fuse_ID3: %s", pCal_str->cal_file.Fuse_ID3);
         printk("Fuse_ID4: %s", pCal_str->cal_file.Fuse_ID4);
   }
#endif

	return 0;
}

__tagtable(ATAG_HTC_CAL, parse_tag_cam_awb_cal);

static ssize_t nvm_cal_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str;

	pCal_str = (struct htc_cal_struct *) get_cam_awb_cal();

	if (!gCal_verify) {
            ret = pCal_str->nvm_header.cal_data_size;
	    memcpy(buf, pCal_str->nvm_data, ret);
        }

	return ret;
}
static ssize_t nvm_cal_show_flash(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str_flash;

	pCal_str_flash = (struct htc_cal_struct *) get_cam_awb_cal_flash();

	if (!gCal_verify_flash) {
            ret = pCal_str_flash->nvm_header.cal_data_size;
	    memcpy(buf, pCal_str_flash->nvm_data, ret);
        }

	return ret;
}

static ssize_t golden_sample_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str;

	pCal_str = (struct htc_cal_struct *) get_cam_awb_cal();

	if (!gCal_verify) {
            ret = pCal_str->gsample_header.cal_data_size;
	    memcpy(buf, pCal_str->gsample_data, ret);
        }

	return ret;
}

static ssize_t golden_sample_show_flash(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str_flash;

	pCal_str_flash = (struct htc_cal_struct *) get_cam_awb_cal_flash();

	if (!gCal_verify_flash) {
            ret = pCal_str_flash->gsample_header.cal_data_size;
	    memcpy(buf, pCal_str_flash->gsample_data, ret);
        }

	return ret;
}

static ssize_t calibration_txt_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str;

	pCal_str = (struct htc_cal_struct *) get_cam_awb_cal();

	if (!gCal_verify) {
            ret = gCal_file_len;
	    memcpy(buf, gCal_file_buf, ret);
        }

	return ret;
}
static ssize_t calibration_txt_show_flash(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	struct htc_cal_struct *pCal_str_flash;

	pCal_str_flash = (struct htc_cal_struct *) get_cam_awb_cal_flash();

	if (!gCal_verify_flash) {
            ret = gCal_file_len_flash;
	    memcpy(buf, gCal_file_buf_flash, ret);
        }

	return ret;
}

static DEVICE_ATTR(nvm_cal, 0444, nvm_cal_show, NULL);
static DEVICE_ATTR(golden_sample, 0444, golden_sample_show, NULL);
static DEVICE_ATTR(calibration_txt, 0444, calibration_txt_show, NULL);
static DEVICE_ATTR(nvm_cal_flash, 0444, nvm_cal_show_flash, NULL);
static DEVICE_ATTR(golden_sample_flash, 0444, golden_sample_show_flash, NULL);
static DEVICE_ATTR(calibration_txt_flash, 0444, calibration_txt_show_flash, NULL);

static struct kobject *cam_awb_cal;

static int cam_get_awb_cal(void)
{
	int ret ;
        printk("chuck-cam_get_awb_cal + \n");
	cam_awb_cal = kobject_create_and_add("android_camera_awb_cal", NULL);
	if (cam_awb_cal == NULL) {
		pr_info("[CAM]cam_get_awb_cal: subsystem_register failed\n");
		ret = -ENOMEM;
		return ret ;
	}

	ret = sysfs_create_file(cam_awb_cal, &dev_attr_nvm_cal.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file nvm failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}

	ret = sysfs_create_file(cam_awb_cal, &dev_attr_golden_sample.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file golden_sample failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}

	ret = sysfs_create_file(cam_awb_cal, &dev_attr_calibration_txt.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file calibration failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}
    //HTC_CAM create new node
    ret = sysfs_create_file(cam_awb_cal, &dev_attr_nvm_cal_flash.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file nvm_flash failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}

	ret = sysfs_create_file(cam_awb_cal, &dev_attr_golden_sample_flash.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file golden_sample_flash failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}

	ret = sysfs_create_file(cam_awb_cal, &dev_attr_calibration_txt_flash.attr);
	if (ret) {
		pr_info("[CAM]cam_get_awb_cal:: sysfs_create_file calibration_flash failed\n");
		kobject_del(cam_awb_cal);
                goto done;
	}
	//HTC_CAM_END
done:
        printk("chuck-cam_get_awb_cal - \n");
	return 0 ;
}

late_initcall(cam_get_awb_cal);
