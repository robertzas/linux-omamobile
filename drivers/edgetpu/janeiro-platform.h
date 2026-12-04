/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Platform device driver for the Google Edge TPU ML accelerator.
 *
 * Copyright (C) 2020 Google, Inc.
 */

#ifndef __JANEIRO_PLATFORM_H__
#define __JANEIRO_PLATFORM_H__

#include "edgetpu-internal.h"
#include "edgetpu-mobile-platform.h"

#define to_janeiro_dev(etdev)                                                                      \
	container_of((to_mobile_dev(etdev)), struct janeiro_platform_dev, mobile_dev)

struct janeiro_platform_dev {
	struct edgetpu_mobile_platform_dev mobile_dev;
	/* SYSREG_TPU, CMU_TPU and the TPU's S2MPU (BLK_TPU state, see .c) */
	void __iomem *sysreg;
	void __iomem *cmu;
	void __iomem *s2mpu;
	struct notifier_block pd_nb;
	u32 *blk_saved;
	bool blk_valid;
};

#endif /* __JANEIRO_PLATFORM_H__ */
