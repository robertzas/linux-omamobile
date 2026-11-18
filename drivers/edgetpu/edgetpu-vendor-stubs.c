// SPDX-License-Identifier: GPL-2.0
/*
 * T1 offline-port stubs for vendor hooks that this tree does not carry yet.
 *
 * The TPU thermal pause hook belongs to Google's gs_tmu_v3 driver. Until that
 * driver is ported, registering the callback is a no-op: the Edge TPU's own
 * thermal zone is neither registered nor used in T1.
 */

#include <linux/device.h>
#include <linux/thermal.h>
#include <soc/google/gs_tmu_v3.h>

void register_tpu_thermal_pause_cb(tpu_pause_cb tpu_cb, void *data)
{
	(void)tpu_cb;
	(void)data;
}
