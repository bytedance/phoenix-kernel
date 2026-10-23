# SPDX-License-Identifier: GPL-2.0-only

ccflags-y += -I$(srctree)/techpack/camera/include/uapi
ccflags-y += -I$(srctree)/techpack/camera/drivers/cam_utils
ccflags-y += -I$(srctree)/techpack/camera/drivers/pico_bridge
ccflags-$(CONFIG_MSM_GLOBAL_SYNX) += -I$(srctree)/drivers/media/platform/msm/synx
ccflags-y += -I$(src)
#added by liubo@pico 20221128, add pico bridge
ccflags-y += -I$(srctree)/techpack/camera/drivers/pico_bridge

obj-$(CONFIG_SPECTRA_CAMERA) += cam_sync.o cam_sync_util.o
