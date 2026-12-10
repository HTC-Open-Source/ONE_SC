#
# Makefile for the linux kernel, UX500 machine.
#

# HTC_KER_ADD MichaelJiang add htc_debug.c for LOGP
obj-y				:= clock.o cpu.o devices.o dcache.o \
				   devices-common.o id.o pins.o \
				   usb.o reboot_reasons.o timer.o \
				   uart-db8500.o clock-debug.o htc_debug.o 
obj-y += nand_partitions.o
obj-y				+= pm/ test/



ifeq ($(CONFIG_UX500_SOC_DB5500), y)
obj-$(CONFIG_UX500_SOC_DBX500)	+= cpu-db5500.o dma-db5500.o \
				   devices-db5500.o clock-db5500.o
obj-$(CONFIG_TOUCHSCREEN_CYTTSP_SPI)    += board-u5500-cyttsp.o
endif
ifeq ($(CONFIG_UX500_SOC_DB8500), y)

obj-$(CONFIG_UX500_SOC_DBX500)	+= cpu-db8500.o devices-db8500.o \
				   clock-db8500.o dma-db8500.o cpu-db9500.o
endif
#obj-$(CONFIG_MACH_U8500)	+= board-mop500.o board-mop500-sdi.o \
#				board-mop500-regulators.o \
#				board-mop500-uib.o board-mop500-stuib.o \
#				board-mop500-u8500uib.o board-mop500-pins.o \
#				board-mop500-msp.o board-mop500-bm.o \
#				board-pins-sleep-force.o \
#				board-mop500-wlan.o \
#				board-mop500-cyttsp.o

#				board-mop500-u9540uib.o 
obj-$(CONFIG_MACH_CCU9540)      +=  board-ccu9540.o \
				board-ccu9540-ver.o \
				board-ccu9540-regulators.o \
				board-ccu9540-pins.o

obj-$(CONFIG_ANDROID_STE_TIMED_VIBRA)	+= board-mop500-vibra.o
obj-$(CONFIG_MACH_CP2DCG)	+= board-cp2dcg.o board-cp2dcg-sdi.o \
					board-cp2-wifi.o htc_wifi_nvs.o \
					board-cp2dcg-regulators.o \
					board-cp2-pins.o \
					board-cp2-mcde.o \
					board-cp2dcg-mmio.o \
					board-cp2dcg-msp.o \
					board-cp2dcg-bm.o \
					board-cp2dcg-rfkill.o \
					htc_bdaddress.o \
					board-pins-sleep-force.o
obj-$(CONFIG_MACH_CP2DTG)	+= board-cp2dtg.o board-cp2dtg-sdi.o \
					board-cp2-wifi.o htc_wifi_nvs.o \
					board-cp2dtg-regulators.o \
					board-cp2-pins.o \
					board-cp2-mcde.o \
					board-cp2dtg-mmio.o \
					board-cp2dtg-msp.o \
					board-cp2dtg-bm.o \
					board-cp2dtg-rfkill.o \
					htc_bdaddress.o \
					board-cp2dtg-sprd.o \
					board-pins-sleep-force.o
obj-$(CONFIG_MACH_CP2DUG)	+= board-cp2dug.o board-cp2dug-sdi.o \
					board-cp2-wifi.o htc_wifi_nvs.o \
					board-cp2dug-regulators.o \
					board-cp2-pins.o \
					board-cp2-mcde.o \
					board-cp2dug-mmio.o \
					board-cp2dug-msp.o \
					board-cp2dug-bm.o \
					board-cp2dug-gsm-radio.o \
					board-cp2dug-rfkill.o \
					htc_bdaddress.o \
					board-pins-sleep-force.o
obj-$(CONFIG_MACH_PROTOTD)	+= board-prototd.o board-prototd-sdi.o \
					board-cp2-wifi.o htc_wifi_nvs.o \
					board-prototd-regulators.o \
					board-cp2-pins.o \
					board-prototd-mcde.o \
					board-prototd-mmio.o \
					board-prototd-msp.o \
					board-prototd-bm.o \
					board-prototd-rfkill.o \
					htc_bdaddress.o \
					board-prototd-sprd.o \
					board-pins-sleep-force.o
obj-$(CONFIG_MACH_FIT)	+= board-fit.o board-fit-sdi.o \
					board-fit-regulators.o \
					board-fit-pins.o \
					board-fit-mcde.o \
					board-fit-mmio.o \
					board-fit-msp.o \
					board-fit-bm.o \
					board-pins-sleep-force.o
obj-$(CONFIG_MACH_U5500)	+= board-u5500.o board-u5500-sdi.o \
					board-u5500-regulators.o \
					board-u5500-pins.o \
					board-u5500-wlan.o
obj-$(CONFIG_U5500_MMIO)	+= board-u5500-mmio.o
#obj-$(CONFIG_U8500_MMIO)	+= board-mop500-mmio.o board-mop500-mmio_raw.o board-mop500-mmio_yuv.o
obj-$(CONFIG_SMP)		+= platsmp.o headsmp.o
obj-$(CONFIG_HOTPLUG_CPU)	+= hotplug.o
obj-$(CONFIG_LOCAL_TIMERS)	+= localtimer.o
obj-$(CONFIG_U5500_MODEM_IRQ)	+= modem-irq-db5500.o
obj-$(CONFIG_TEE_UX500) 	+= tee_ux500.o product.o
obj-$(CONFIG_TEE_SVP)		+= tee_service_svp.o
obj-$(CONFIG_TEE_SVP)		+= tee_ta_start_modem_svp.o
obj-$(CONFIG_DB8500_MLOADER) 	+= mloader-db8500.o open_modem_shared_memory.o
obj-$(CONFIG_U5500_MLOADER)	+= mloader-db5500.o
obj-$(CONFIG_U8500_REGULATOR_DEBUG)	+= virt-regulator-u8500.o
obj-$(CONFIG_UX500_DEBUG_HWREG) 	+= hwreg.o
obj-$(CONFIG_HWMEM)			+= hwmem-int.o
obj-$(CONFIG_UX500_L2X0_PREFETCH_CTRL)	+= l2x0-prefetch.o
obj-$(CONFIG_AB5500_BM)			+= board-u5500-bm.o
obj-$(CONFIG_DBX500_PRCMU_DEBUG)	+= prcmu-debug.o
obj-$(CONFIG_UX500_DB_DUMP)		+= dbx500_dump.o
obj-$(CONFIG_UX500_DEBUG_LAST_IO)	+= debug-last-io.o
obj-$(CONFIG_RTC_HCTOHC)		+= hctohc.o
obj-$(CONFIG_UX500_HW_OBSERVER)		+= hw-observer-debug.o
ifeq ($(CONFIG_UX500_SOC_DB8500), y)
obj-$(CONFIG_STM_TRACE)			+= board-mop500-stm.o
endif
#HTC_KER_MARK obj-$(CONFIG_SWITCH)			+= android_switch.o
obj-$(CONFIG_INPUT_AB8505_MICRO_USB_DETECT)	+= ssg_micro_usb_iddet.o abx_micro_usb_iddet.o
obj-$(CONFIG_HTC_FLASHLIGHT)		+= htc_flashlight.o
obj-$(CONFIG_HTC_HEADSET_MGR)		+= htc_headset_mgr.o
obj-$(CONFIG_HTC_HEADSET_GPIO)		+= htc_headset_gpio.o
obj-$(CONFIG_HTC_HEADSET_ONE_WIRE)	+= htc_headset_one_wire.o
