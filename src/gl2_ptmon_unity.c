/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Single-TU unity build wrapper for the resident GL2 page-table + fTPM +
 * hibernation monitor blob so whole-blob machine outlining and section GC
 * operate across all monitor C components while keeping every source file
 * standalone for host unit tests.
 */
#define GL2_PTMON_BLOB 1
#define GL2_PTMON_UNITY 1
#include "gl2_pt_insn_scan.c"
#include "gl2_pt_core.c"
#include "gl2_pt_dma.c"
#include "gl2_ftpm_core.c"
#include "gl2_pt_hib.c"
