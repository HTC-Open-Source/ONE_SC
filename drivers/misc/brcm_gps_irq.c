//  Sample interrupt request code to connect an IRQ
//  from the GPS device to a device driver.

#include <linux/device.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <mach/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/miscdevice.h>
#include <linux/wait.h>
#include <linux/sched.h>
//#include <mach/irqs.h>

#define GPS_VERSION	"1.00"

#define GPS_IRQ_NUM  86
#define debug_msg(fmt, ...) 
//#define debug_msg(fmt, ...) pr_info("[GPS]"fmt"\n", ##__VA_ARGS__)
struct gps_irq {
        wait_queue_head_t       wait;
        int irq;
        int host_req_pin;
};

irqreturn_t gps_irq_handler(int irq, void *dev_id)
{
        struct gps_irq* ac_data = dev_id;

        wake_up_interruptible(&ac_data->wait);  	
        debug_msg("%s:wake_up",__func__);
        return IRQ_HANDLED;    
}

static int gps_irq_open(struct inode *inode, struct file *filp)
{
        int ret;
        int irq;

        struct gps_irq* ac_data = kzalloc(sizeof(struct gps_irq), GFP_KERNEL); 

        debug_msg("%s ++", __func__);
        filp->private_data = ac_data;

        init_waitqueue_head(&ac_data->wait);

        /*
         * Allocate the IRQ
         */
         
        gpio_request(GPS_IRQ_NUM, "gps_irq");
        gpio_direction_input(GPS_IRQ_NUM);
        //    irq = sprd_alloc_gpio_irq(GPS_IRQ_NUM);
        irq = NOMADIK_GPIO_TO_IRQ(GPS_IRQ_NUM);

        debug_msg("irq line=%d", irq);
        if (irq < 0) 
        {
                printk("sprd_alloc_gpio_irq failed!\n");	
                return -1; 
        }	

        ac_data->irq = irq;
        ac_data->host_req_pin = GPS_IRQ_NUM;

        // use IRQF_TRIGGER_FALLING instead of IRQF_TRIGGER_RISING for EVK
        ret = request_threaded_irq(irq, NULL,
                                gps_irq_handler,
		                IRQF_TRIGGER_RISING | IRQF_ONESHOT, 
		                "gps_interrupt", ac_data);   // IRQF_TRIGGER_FALLING IRQF_TRIGGER_RISING


        if (ret) 
        {
                printk("sprd request irq failed!\n");	
        }

        return ret;
}

static int gps_irq_release(struct inode *inode, struct file *filp)
{
        struct gps_irq *ac_data = filp->private_data;
        /*
         * Free the interrupt
         */
        free_irq(ac_data->irq, ac_data);

        //    sprd_free_gpio_irq(ac_data->irq);

        kfree(ac_data);
        filp->private_data = NULL;

        return 0;
}


static unsigned int gps_irq_poll(struct file *filp, poll_table *wait)
{
        char gpio_value;
        struct gps_irq *ac_data = filp->private_data;
        
        poll_wait(filp, &ac_data->wait, wait);


        gpio_value = gpio_get_value(ac_data->host_req_pin);
        //debug_msg("%s: host_req=%d",__func__,gpio_value);

        // invert the gpio_value for EVK
        if (gpio_value)
        {
                return POLLIN | POLLRDNORM;
        }

        return 0;
}

static ssize_t gps_irq_read(struct file *filp, char *buffer, size_t length, loff_t *offset)
{
        char gpio_value;
        struct gps_irq *ac_data = filp->private_data;

        gpio_value = gpio_get_value(ac_data->host_req_pin);
        
        debug_msg("%s: host_req=%d",__func__,gpio_value);

        // invert the gpio_value for EVK       
        put_user(gpio_value, buffer);
        return 1;
}

static const struct file_operations gps_irq_fops = {
        .open    =  gps_irq_open,
        .release =  gps_irq_release,
        .poll    =  gps_irq_poll,
        .read    =  gps_irq_read
};

static struct miscdevice gps_irq_dev = {
        .minor =    MISC_DYNAMIC_MINOR,
        .name  =    "gps_irq",
        .fops  =    &gps_irq_fops
};

static int gps_irq_init(void)
{
        printk(KERN_INFO "Generic GPS IRQ Driver v%s\n", GPS_VERSION);

        return misc_register(&gps_irq_dev);
}

static void gps_irq_exit(void)
{
        misc_deregister(&gps_irq_dev);
}

module_init(gps_irq_init);
module_exit(gps_irq_exit);

MODULE_DESCRIPTION("Driver for gps interrupt");

