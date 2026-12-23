/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_INSN_SCAN_H__
#define __GL2_PT_INSN_SCAN_H__

/*
 * Freestanding AArch64 forbidden-instruction scanner for the GL2 page-table
 * monitor. Contains no pointer-bearing rodata (zero ELF relocations under
 * -fPIC) and no libc, kernel, or fTPM dependencies.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Rule classification flags */
#define GL2_PT_INSN_RULE_FORBID		(1U << 0) /* Refused in executable text */
#define GL2_PT_INSN_RULE_REPORT		(1U << 1) /* Hardware-blocked/locked; non-blocking */
#define GL2_PT_INSN_RULE_ANY		(GL2_PT_INSN_RULE_FORBID | GL2_PT_INSN_RULE_REPORT)

/* Coarse pre-filter common to all MSR(op0=3) / MSRR(op0=3) / SYS(op0=1) rules */
#define GL2_PT_INSN_FAST_MASK		0xFFA80000U
#define GL2_PT_INSN_FAST_VALUE		0xD5080000U
#define GL2_PT_INSN_SYS_MASK		0xFFFFFFE0U

/* System instruction encoding builders (AArch64 little-endian 32-bit words) */
#define GL2_PT_ENC_MSR(op0, op1, crn, crm, op2)				\
	(0xD5000000U |							\
	 (((uint32_t)(op0) & 0x3U) << 19) |				\
	 (((uint32_t)(op1) & 0x7U) << 16) |				\
	 (((uint32_t)(crn) & 0xFU) << 12) |				\
	 (((uint32_t)(crm) & 0xFU) << 8)  |				\
	 (((uint32_t)(op2) & 0x7U) << 5))

#define GL2_PT_ENC_MSRR(op0, op1, crn, crm, op2)			\
	(0xD5400000U |							\
	 (((uint32_t)(op0) & 0x3U) << 19) |				\
	 (((uint32_t)(op1) & 0x7U) << 16) |				\
	 (((uint32_t)(crn) & 0xFU) << 12) |				\
	 (((uint32_t)(crm) & 0xFU) << 8)  |				\
	 (((uint32_t)(op2) & 0x7U) << 5))

#define GL2_PT_ENC_SYS(op1, crn, crm, op2)				\
	GL2_PT_ENC_MSR(1U, op1, crn, crm, op2)

/* Pure-integer rule record (12 bytes; zero pointers -> zero PIC relocations) */
struct gl2_pt_insn_rule {
	uint32_t mask;
	uint32_t value;
	uint16_t id;
	uint16_t flags;
};

struct gl2_pt_insn_hit {
	size_t offset;
	uint32_t insn;
	uint16_t rule_id;
	uint16_t flags;
};

/* Numeric identifiers for all 79 GL2 page-table monitor scanner rules */
enum gl2_pt_insn_rule_id {
	GL2_IR_NONE = 0,
	/* SPRR, GXF, and GL-banked control registers */
	GL2_IR_APPLE_SPRR_CONFIG,
	GL2_IR_APPLE_GXF_CONFIG,
	GL2_IR_APPLE_SPRR_USER,
	GL2_IR_APPLE_SPRR_KERNEL,
	GL2_IR_APPLE_SPRR_UMASK0,
	GL2_IR_APPLE_GXF_STATUS,
	GL2_IR_APPLE_GXF_ENTER,
	GL2_IR_APPLE_GXF_ABORT,
	GL2_IR_APPLE_VBAR_GL1,
	GL2_IR_APPLE_SP_GL12,
	GL2_IR_APPLE_TPIDR_GL1,
	GL2_IR_APPLE_SPSR_GL1,
	GL2_IR_APPLE_ASPSR_GL1,
	GL2_IR_APPLE_ESR_GL1,
	GL2_IR_APPLE_ELR_GL1,
	GL2_IR_APPLE_FAR_GL1,
	GL2_IR_APPLE_VBAR_GL12,
	GL2_IR_APPLE_SPSR_GL12,
	GL2_IR_APPLE_ASPSR_GL12,
	GL2_IR_APPLE_ESR_GL12,
	GL2_IR_APPLE_ELR_GL12,
	GL2_IR_APPLE_FAR_GL12,
	GL2_IR_APPLE_AFSR1_GL1,
	GL2_IR_APPLE_AFSR1_GL12,
	GL2_IR_APPLE_GXF_ENTER_EL12,
	GL2_IR_APPLE_GXF_ABORT_EL12,
	GL2_IR_APPLE_SPRR_PERM_EL12,
	GL2_IR_APPLE_SPRR_PERM_EL02,
	GL2_IR_APPLE_SPR_LOCKDOWN_EL2,
	GL2_IR_APPLE_SPR_LOCKDOWN_EL1,
	GL2_IR_APPLE_AHCR_EL2,
	/* FEAT_S1PIE */
	GL2_IR_PIRE0_EL1,
	GL2_IR_PIR_EL1,
	GL2_IR_PIRE0_EL2,
	GL2_IR_PIR_EL2,
	/* Stage-1 TTBR (MSR & MSRR) */
	GL2_IR_TTBR0_EL1,
	GL2_IR_TTBR1_EL1,
	GL2_IR_TTBR0_EL2,
	GL2_IR_TTBR1_EL2,
	GL2_IR_MSRR_TTBR0_EL1,
	GL2_IR_MSRR_TTBR1_EL1,
	GL2_IR_MSRR_TTBR0_EL2,
	GL2_IR_MSRR_TTBR1_EL2,
	/* TCR / TCR2 / aliases */
	GL2_IR_TCR_EL1,
	GL2_IR_TCR_EL2,
	GL2_IR_TCR2_EL1,
	GL2_IR_TCR2_EL2,
	GL2_IR_TCRALIAS_EL1,
	GL2_IR_TCR2ALIAS_EL1,
	/* SCTLR / SCTLR2 / aliases */
	GL2_IR_SCTLR_EL1,
	GL2_IR_SCTLR_EL2,
	GL2_IR_SCTLR2_EL1,
	GL2_IR_SCTLR2_EL2,
	GL2_IR_SCTLRALIAS_EL1,
	GL2_IR_SCTLR2ALIAS_EL1,
	/* VBAR */
	GL2_IR_VBAR_EL1,
	GL2_IR_VBAR_EL2,
	/* MAIR / AMAIR */
	GL2_IR_MAIR_EL1,
	GL2_IR_MAIR_EL2,
	GL2_IR_MAIR2_EL1,
	GL2_IR_MAIR2_EL2,
	GL2_IR_AMAIR_EL1,
	GL2_IR_AMAIR_EL2,
	GL2_IR_AMAIR2_EL1,
	GL2_IR_AMAIR2_EL2,
	/* Stage-2 roots and controls */
	GL2_IR_VTTBR_EL2,
	GL2_IR_MSRR_VTTBR_EL2,
	GL2_IR_VTCR_EL2,
	GL2_IR_VSTTBR_EL2,
	GL2_IR_MSRR_VSTTBR_EL2,
	GL2_IR_VSTCR_EL2,
	GL2_IR_S2PIR_EL2,
	/* Hypervisor configuration */
	GL2_IR_HCR_EL2,
	GL2_IR_HCRX_EL2,
	/* Set/way invalidate-only data cache maintenance */
	GL2_IR_DC_ISW,
	GL2_IR_DC_IGSW,
	GL2_IR_DC_IGDSW,
	/* Apple VMSA lock controls (appended to preserve existing rule IDs) */
	GL2_IR_APPLE_VMSA_LOCK_EL1,
	GL2_IR_APPLE_VMSA_LOCK_EL12,
};

#ifdef GL2_PTMON_UNITY
#define GL2_INSN_UNITY static __attribute__((unused))
#else
#define GL2_INSN_UNITY
#endif

/* Match a single 32-bit A64 instruction against the policy table */
GL2_INSN_UNITY const struct gl2_pt_insn_rule *gl2_pt_insn_match(uint32_t insn, uint16_t flag_mask);

/* Scan complete 4-byte little-endian words in [buf, buf + len) */
GL2_INSN_UNITY bool gl2_pt_insn_scan_buf(const void *buf, size_t len, uint16_t flag_mask,
			  struct gl2_pt_insn_hit *hit_out);

/* Scan an array of 32-bit little-endian instruction words */
GL2_INSN_UNITY bool gl2_pt_insn_scan_words(const uint32_t *words, size_t count, uint16_t flag_mask,
			    size_t *fail_idx_out, struct gl2_pt_insn_hit *hit_out);

/*
 * Standard 16 KiB frame scanner (gl2_pt_exec_scan_fn compatible).
 * Returns GL2_PT_OK if all 4096 words pass GL2_PT_INSN_RULE_FORBID, or
 * GL2_PT_ERR_ACCES if any forbidden instruction is present.
 */
GL2_INSN_UNITY int gl2_pt_scan_exec_page(uint64_t pa, const void *page_va, void *opaque);

/* Expose the static policy table for host self-tests */
GL2_INSN_UNITY const struct gl2_pt_insn_rule *gl2_pt_insn_policy_rules(size_t *count_out);

#endif /* __GL2_PT_INSN_SCAN_H__ */
