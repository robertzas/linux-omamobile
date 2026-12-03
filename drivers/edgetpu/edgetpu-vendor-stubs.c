// SPDX-License-Identifier: GPL-2.0
/*
 * Vendor hooks the Edge TPU driver calls that this kernel does not have.
 *
 * Google's TPU thermal code registers a pause callback with Google's TMU
 * driver (gs_tmu_v3), which is not part of this kernel: nothing would ever
 * call it, so registering it does nothing. The TPU's own cooling device is
 * registered with the thermal framework as usual (mobile-thermal.c).
 */

#include <linux/device.h>
#include <linux/thermal.h>
#include <soc/google/gs_tmu_v3.h>

void register_tpu_thermal_pause_cb(tpu_pause_cb tpu_cb, void *data)
{
}
