# Ux500 Platform Support

ifdef CONFIG_SND_SOC_UX500_DEBUG
CFLAGS_u8500.o := -DDEBUG
CFLAGS_ux500_pcm.o := -DDEBUG
CFLAGS_ux500_msp_dai.o := -DDEBUG
CFLAGS_ux500_ab3550.o := -DDEBUG
CFLAGS_ux500_ab8500.o := -DDEBUG
CFLAGS_ux500_av8100.o := -DDEBUG
CFLAGS_ux500_cg29xx.o := -DDEBUG
## HTC_AUD_START jj_lee
#   BT audio support
CFLAGS_ux500_bcm4330.o := -DDEBUG
#   2nd modem audio support
CFLAGS_ux500_imc118.o := -DDEBUG
CFLAGS_ux500_sc8803.o := -DDEBUG
CFLAGS_ux500_via.o := -DDEBUG
## HTC_AUD_END jj_lee
CFLAGS_ux500_msp_i2s.o := -DDEBUG
endif

ifdef CONFIG_UX500_SOC_DBX500
snd-soc-ux500-platform-objs := ux500_pcm.o ux500_msp_dai.o ux500_msp_i2s.o
obj-y += snd-soc-ux500-platform.o
endif

ifdef CONFIG_SND_SOC_UX500_AB8500
snd-soc-ux500-machine-objs += ux500_ab8500.o
endif

ifdef CONFIG_SND_SOC_UX500_AV8100
snd-soc-ux500-machine-objs += ux500_av8100.o
endif

ifdef CONFIG_SND_SOC_UX500_CG29XX
snd-soc-ux500-machine-objs += ux500_cg29xx.o
endif

## HTC_AUD_START jj_lee
#   BT audio support
ifdef CONFIG_SND_SOC_UX500_BCM4330
snd-soc-ux500-machine-objs += ux500_bcm4330.o
endif

#   2nd modem
ifdef CONFIG_SND_SOC_UX500_IMC118
snd-soc-ux500-machine-objs += ux500_imc118.o
endif

ifdef CONFIG_SND_SOC_UX500_SC8803
snd-soc-ux500-machine-objs += ux500_sc8803.o
endif

ifdef CONFIG_SND_SOC_UX500_VIA
snd-soc-ux500-machine-objs += ux500_via.o
endif
## HTC_AUD_END jj_lee

ifdef CONFIG_SND_SOC_UX500_AB5500
snd-soc-ux500-machine-objs += ux500_ab5500.o
endif

obj-y += snd-soc-ux500-machine.o

ifdef CONFIG_UX500_SOC_DB8500
snd-soc-u8500-objs := u8500.o
obj-y += snd-soc-u8500.o
endif

ifdef CONFIG_UX500_SOC_DB5500
snd-soc-u5500-objs := u5500.o
obj-y += snd-soc-u5500.o
endif

