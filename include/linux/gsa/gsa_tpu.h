/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google Edge TPU firmware management interface (GSA)
 *
 * Copyright (C) 2020 Google LLC
 *
 * The GSA (the security core of Google Tensor SoCs) authenticates and locks
 * the Edge TPU's signed firmware image, and starts, suspends or resets the
 * TPU. This is the vendor kernel's GSA TPU header, which Google's GPL-2.0
 * janeiro driver (drivers/edgetpu/) uses, with the
 * implementation in drivers/soc/google/gsa.c. Without CONFIG_GOOGLE_GSA the
 * calls fail with -EOPNOTSUPP, so the driver still builds on a tree that has
 * no GSA driver.
 */
#ifndef __LINUX_GSA_TPU_H
#define __LINUX_GSA_TPU_H

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

/**
 * enum gsa_tpu_state - TPU state
 * @GSA_TPU_STATE_INACTIVE: TPU firmware is not loaded and TPU is in reset
 * @GSA_TPU_STATE_LOADED:   TPU firmware image is loaded but TPU is in reset
 * @GSA_TPU_STATE_RUNNING:  TPU is running
 * @GSA_TPU_STATE_SUSPENDED: TPU is suspended
 */
enum gsa_tpu_state {
	GSA_TPU_STATE_INACTIVE = 0,
	GSA_TPU_STATE_LOADED,
	GSA_TPU_STATE_RUNNING,
	GSA_TPU_STATE_SUSPENDED,
};

/**
 * enum gsa_tpu_cmd - TPU management commands
 * @GSA_TPU_GET_STATE: return current TPU state
 * @GSA_TPU_START:     take TPU out of reset and start executing loaded
 *                     firmware
 * @GSA_TPU_SUSPEND:   put TPU into suspended state
 * @GSA_TPU_RESUME:    take TPU out of suspended state and resume executing
 * @GSA_TPU_SHUTDOWN:  reset TPU
 */
enum gsa_tpu_cmd {
	GSA_TPU_GET_STATE = 0,
	GSA_TPU_START,
	GSA_TPU_SUSPEND,
	GSA_TPU_RESUME,
	GSA_TPU_SHUTDOWN,
};

#if IS_ENABLED(CONFIG_GOOGLE_GSA)

/**
 * gsa_load_tpu_fw_image() - load specified TPU firmware image
 * @gsa: pointer to GSA &struct device
 * @img_hdr: dma address of TPU image meta information
 * @img_body: physical address of TPU image body
 *
 * This routine authenticates, locks and loads the TPU firmware image
 * specified by @img_hdr/@img_body. The image header (always 4 KiB) must be
 * in memory allocated with dma_alloc_coherent() for the GSA device; it can
 * be freed once this returns. The body must be in physically contiguous
 * memory at the load address named in the header, and becomes inaccessible
 * to the AP after a successful load.
 *
 * Return: 0 on success, negative error otherwise
 */
int gsa_load_tpu_fw_image(struct device *gsa, dma_addr_t img_hdr,
			  phys_addr_t img_body);

/**
 * gsa_unload_tpu_fw_image() - unlocks and unloads TPU firmware image
 * @gsa: pointer to GSA &struct device
 *
 * This routine unlocks memory regions locked by a previously loaded TPU
 * firmware image, making them accessible to the AP again. The TPU must be
 * shut down first.
 *
 * Return: 0 on success, negative error otherwise
 */
int gsa_unload_tpu_fw_image(struct device *gsa);

/**
 * gsa_send_tpu_cmd() - execute specified TPU management command
 * @gsa: pointer to GSA &struct device
 * @cmd: &enum gsa_tpu_cmd to execute
 *
 * Return: new TPU state (&enum gsa_tpu_state) on success, negative error code
 *         otherwise.
 */
int gsa_send_tpu_cmd(struct device *gsa, enum gsa_tpu_cmd cmd);

#else /* IS_ENABLED(CONFIG_GOOGLE_GSA) */

static inline int gsa_load_tpu_fw_image(struct device *gsa, dma_addr_t img_hdr,
					phys_addr_t img_body)
{
	return -EOPNOTSUPP;
}

static inline int gsa_unload_tpu_fw_image(struct device *gsa)
{
	return -EOPNOTSUPP;
}

static inline int gsa_send_tpu_cmd(struct device *gsa, enum gsa_tpu_cmd cmd)
{
	return -EOPNOTSUPP;
}

#endif /* IS_ENABLED(CONFIG_GOOGLE_GSA) */

#endif /* __LINUX_GSA_TPU_H */
