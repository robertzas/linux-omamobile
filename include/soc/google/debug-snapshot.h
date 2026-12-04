/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal stand-in for Google's debug-snapshot framework, which Omarchy
 * Mobile does not run. The SysMMU v8 driver asks it for a DPM policy on a
 * page fault; with no debug snapshot there is nothing to record.
 */
#ifndef __SOC_GOOGLE_DEBUG_SNAPSHOT_H
#define __SOC_GOOGLE_DEBUG_SNAPSHOT_H

/* Vendor DPM policy id for "panic" (debug-snapshot-def.h). */
#define GO_PANIC_ID		1

static inline void dbg_snapshot_do_dpm_policy(unsigned int policy, const char *str)
{
}

#endif /* __SOC_GOOGLE_DEBUG_SNAPSHOT_H */
