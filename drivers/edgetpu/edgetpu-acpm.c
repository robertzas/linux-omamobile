// SPDX-License-Identifier: GPL-2.0
/*
 * ACPM power-state shim for the mobile Edge TPU drivers.
 *
 * Google's mobile driver asks a global vendor API (exynos_acpm_set_rate() and
 * friends, with the TPU's ACPM domain as the id) for TPU power states. The
 * upstream ACPM protocol is per-handle and takes (handle, channel, clk_id,
 * rate); the TPU is DVFS domain 7 on the same channel as the other gs201
 * domains (channel 0, as clk-acpm uses).
 *
 * The driver gets its handle from the standard "samsung,acpm-ipc" phandle.
 * Until the gs201 TPU node carries that property, fall back to the single
 * gs201 ACPM IPC node by compatible, so the module can be tested without a
 * new DTB. Remove the fallback once the DT property is in place.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/of.h>

#include <linux/acpm_dvfs.h>

/* DVFS requests, including the TPU's power-state values, ride channel 0. */
#define EDGETPU_ACPM_DVFS_CHAN	0

static struct acpm_handle *edgetpu_acpm;

int edgetpu_acpm_init(struct device *dev)
{
	struct acpm_handle *handle;

	if (edgetpu_acpm)
		return 0;

	handle = devm_acpm_get_by_phandle(dev);
	if (IS_ERR(handle)) {
		struct device_node *np;

		np = of_find_compatible_node(NULL, NULL,
					     "google,gs201-acpm-ipc");
		if (!np)
			return PTR_ERR(handle);
		handle = devm_acpm_get_by_node(dev, np);
		of_node_put(np);
		if (IS_ERR(handle))
			return PTR_ERR(handle);
	}

	if (!handle->ops || !handle->ops->dvfs.set_rate ||
	    !handle->ops->dvfs.get_rate)
		return -ENODEV;

	edgetpu_acpm = handle;
	return 0;
}

int exynos_acpm_set_rate(unsigned int id, unsigned long rate)
{
	if (!edgetpu_acpm)
		return -ENODEV;

	return edgetpu_acpm->ops->dvfs.set_rate(edgetpu_acpm,
						EDGETPU_ACPM_DVFS_CHAN,
						id, rate * 1000);
}

unsigned long exynos_acpm_get_rate(unsigned int id, unsigned long dbg_val)
{
	if (!edgetpu_acpm)
		return 0;

	/*
	 * dbg_val selects the vendor's debug paths (TPU_DEBUG_REQ); the
	 * upstream protocol has no such request, so report the domain's
	 * current rate for both.
	 */
	return edgetpu_acpm->ops->dvfs.get_rate(edgetpu_acpm,
						EDGETPU_ACPM_DVFS_CHAN, id) / 1000;
}

int exynos_acpm_set_init_freq(unsigned int id, unsigned long freq)
{
	return exynos_acpm_set_rate(id, freq);
}

int exynos_acpm_set_policy(unsigned int id, unsigned long policy)
{
	return exynos_acpm_set_rate(id, policy);
}
