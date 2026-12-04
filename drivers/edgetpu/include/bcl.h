/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Stand-in for the Edge TPU's BCL (battery current limiter) interface.
 *
 * The real header belongs to Google's power/mitigation module, which this
 * kernel does not have. CONFIG_GOOGLE_BCL is not set, so no BCL call is
 * compiled; this only satisfies the unconditional include in mobile-pm.c.
 */
#ifndef __BCL_H
#define __BCL_H

struct bcl_device;

#endif /* __BCL_H */
