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
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mutex.h>

#include <linux/acpm_dvfs.h>

/* DVFS requests, including the TPU's power-state values, ride channel 0. */
#define EDGETPU_ACPM_DVFS_CHAN	0

/* Vendor debug requests carry this bit (mobile-pm.h TPU_DEBUG_REQ). */
#define EDGETPU_ACPM_DEBUG_REQ	BIT(31)
/* TPU_OFF in config-pwr-state.h. */
#define EDGETPU_ACPM_STATE_OFF	0

static struct acpm_handle *edgetpu_acpm;

/*
 * The thermal policy is a ceiling ACPM applies to every TPU level, the TPU
 * firmware's own requests included. The thermal framework may change it while
 * the TPU is off, and no ACPM request may reach the domain then (its power
 * domain may be off), so keep the ceiling here and send it while the TPU is
 * on: at once, and again after each power-up's first rate request.
 */
static DEFINE_MUTEX(edgetpu_acpm_lock);
static unsigned long edgetpu_acpm_state;
static unsigned long edgetpu_acpm_policy;

static int edgetpu_acpm_send_policy(unsigned int id)
{
	if (!edgetpu_acpm_policy || edgetpu_acpm_state == EDGETPU_ACPM_STATE_OFF)
		return 0;
	return edgetpu_acpm->ops->dvfs.set_policy(edgetpu_acpm,
						  EDGETPU_ACPM_DVFS_CHAN, id,
						  edgetpu_acpm_policy * 1000);
}

int edgetpu_acpm_init(struct device *dev)
{
	struct acpm_handle *handle;

	if (edgetpu_acpm)
		return 0;

	handle = devm_acpm_get_by_phandle(dev);
	if (IS_ERR(handle))
		return PTR_ERR(handle);

	if (!handle->ops || !handle->ops->dvfs.set_rate ||
	    !handle->ops->dvfs.get_rate || !handle->ops->dvfs.set_policy)
		return -ENODEV;

	edgetpu_acpm = handle;
	return 0;
}

int exynos_acpm_set_rate(unsigned int id, unsigned long rate)
{
	int ret;

	if (!edgetpu_acpm)
		return -ENODEV;

	ret = edgetpu_acpm->ops->dvfs.set_rate(edgetpu_acpm,
					       EDGETPU_ACPM_DVFS_CHAN, id,
					       rate * 1000);
	if (ret || (rate & EDGETPU_ACPM_DEBUG_REQ))
		return ret;

	mutex_lock(&edgetpu_acpm_lock);
	edgetpu_acpm_state = rate;
	ret = edgetpu_acpm_send_policy(id);
	mutex_unlock(&edgetpu_acpm_lock);

	return ret;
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
	int ret;

	if (!edgetpu_acpm)
		return -ENODEV;

	mutex_lock(&edgetpu_acpm_lock);
	edgetpu_acpm_policy = policy;
	ret = edgetpu_acpm_send_policy(id);
	mutex_unlock(&edgetpu_acpm_lock);

	return ret;
}
