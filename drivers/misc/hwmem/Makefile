hwmem-objs := hwmem-main.o hwmem-ioctl.o cache_handler.o contig_alloc.o scatt_alloc.o

obj-$(CONFIG_HWMEM) += hwmem.o

#HTC_KER_START: jerry_white, Add debug log option
#HWMEM_DEBUG=0: disable debug log
#HWMEM_DEBUG=1: enable debug log
KBUILD_CFLAGS += -DHWMEM_DEBUG=0
#HTC_KER_END: jerry_white, Add debug log option
