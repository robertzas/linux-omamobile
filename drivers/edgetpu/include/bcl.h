/* SPDX-License-Identifier: GPL-2.0 */
/*
 * T1 stub for the Edge TPU BCL interface.
 *
 * The real header lives in Google's power/mitigation module, which is not
 * ported. T1 builds with CONFIG_GOOGLE_BCL unset, so no BCL call is compiled;
 * this header only satisfies the unconditional include in mobile-pm.c.
 */
#ifndef __BCL_H
#define __BCL_H

struct bcl_device;

#endif /* __BCL_H */
