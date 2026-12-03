/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Mobile Edge TPU ACPM interface.
 *
 * Google's mobile driver uses a global vendor API for TPU power states. The
 * implementation lives in edgetpu-acpm.c and maps it onto the upstream ACPM
 * protocol (DVFS domain 7, channel 0).
 */

#ifndef __ACPM_DVFS_H__
#define __ACPM_DVFS_H__

struct device;

int edgetpu_acpm_init(struct device *dev);

int exynos_acpm_set_rate(unsigned int id, unsigned long rate);
unsigned long exynos_acpm_get_rate(unsigned int id, unsigned long dbg_val);
int exynos_acpm_set_init_freq(unsigned int id, unsigned long freq);
int exynos_acpm_set_policy(unsigned int id, unsigned long policy);

#endif /* __ACPM_DVFS_H__ */
