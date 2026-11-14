/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Stand-in for Android pKVM's S2MPU device links. Omarchy Mobile runs no
 * pKVM, so there is no protected VM to link, and the SysMMU uses the
 * S2MPUs the bootloader configured.
 */
#ifndef __SOC_GOOGLE_PKVM_S2MPU_H
#define __SOC_GOOGLE_PKVM_S2MPU_H

struct device;

static inline int pkvm_s2mpu_of_link(struct device *parent)
{
	return 0;
}

#endif /* __SOC_GOOGLE_PKVM_S2MPU_H */
