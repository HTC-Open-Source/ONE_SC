/*
 * Author: Pankaj Chikhale <pankaj.chikhale@stericsson.com> for ST-Ericsson
 * License terms: GNU General Public License (GPL) version 2
 */

#include <linux/module.h>
#include <linux/errno.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/string.h>
#include <mach/shrm_sim_client.h>

static u8 wr_sim_msg[10];
struct shrm_sim_client_info {
	
	struct shrm_dev *shrm;
	u8 l2_header;
};

static struct shrm_sim_client_info *cli_info;


/**
 * send_shrm_sim_msg() - Send sim message to modem
 * @data:	user buffer pointer
 * @len:	size of requested data transfer
 *
 * To provide interface for sim driver to send sim detect
 * message to modem
 *
 */

int send_shrm_sim_msg(void *data, size_t len)
{
	int i, ret, err;

	shrm_dev_info(cli_info->shrm->dev, "%s: length =%d\n", __func__, len);

	spin_lock_bh(&cli_info->shrm->isa_context->common_tx);
	memcpy(wr_sim_msg, data, len);
        for (i=0; i<len; i++)
		shrm_dev_info(cli_info->shrm->dev, "data[%d] = %02x\t", i, wr_sim_msg[i]);

	err = shm_write_msg(cli_info->shrm, cli_info->l2_header, wr_sim_msg,
				len);
	if (!err)
		ret = len;
	else
		ret = err;
	spin_unlock_bh(&cli_info->shrm->isa_context->common_tx);

	return ret;

}

int shrm_sim_client_init(struct shrm_dev *shrm)
{

	struct shrm_sim_client_info *info;
	info = kzalloc(sizeof(struct shrm_sim_client_info), GFP_KERNEL);
	if (info == NULL) {
		printk(KERN_ERR "unable to allocate kernel client struct\n");
		return -ENOMEM;
	}

	info->shrm = shrm;
	cli_info = info;
	cli_info->l2_header = SIM_MESSAGING;

	return 0;

}

void shrm_sim_client_exit(void)
{
	kfree(cli_info);
}

