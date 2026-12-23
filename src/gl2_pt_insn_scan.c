/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Freestanding AArch64 forbidden-instruction scanner for the GL2 page-table
 * monitor.
 *
 * Defines the monitor's executable-text instruction policy (79 rules:
 * 68 FORBID, 11 REPORT) covering GL-banked/GXF/SPRR registers, architectural
 * EL2 VHE translation and exception-vector controls, and set/way invalidate
 * instructions, using pure integer descriptors (zero pointers -> zero PIC
 * relocations in the GL2 blob).
 *
 * AArch64 A64 instructions have fixed 32-bit width and 4-byte alignment; an
 * instruction cannot straddle a 4-byte or 16 KiB frame boundary. Every 4-byte
 * word in an executable frame — including any embedded literal pool or data —
 * is inspected uniformly because any 4-byte-aligned word inside a KERNEL_EXEC
 * frame is fetchable if control flow reaches it.
 */

#include "gl2_pt_insn_scan.h"
#include "gl2_ptmon_abi.h"

#define GL2_IR_MSR(rid, rflags, op0, op1, crn, crm, op2)		\
	{								\
		.mask  = GL2_PT_INSN_SYS_MASK,				\
		.value = GL2_PT_ENC_MSR(op0, op1, crn, crm, op2),	\
		.id    = (uint16_t)(rid),				\
		.flags = (uint16_t)(rflags),				\
	}

#define GL2_IR_MSRR(rid, rflags, op0, op1, crn, crm, op2)		\
	{								\
		.mask  = GL2_PT_INSN_SYS_MASK,				\
		.value = GL2_PT_ENC_MSRR(op0, op1, crn, crm, op2),	\
		.id    = (uint16_t)(rid),				\
		.flags = (uint16_t)(rflags),				\
	}

#define GL2_IR_SYS(rid, rflags, op1, crn, crm, op2)			\
	{								\
		.mask  = GL2_PT_INSN_SYS_MASK,				\
		.value = GL2_PT_ENC_SYS(op1, crn, crm, op2),		\
		.id    = (uint16_t)(rid),				\
		.flags = (uint16_t)(rflags),				\
	}

#define FORBID	GL2_PT_INSN_RULE_FORBID
#define REPORT	GL2_PT_INSN_RULE_REPORT

#ifdef GL2_PTMON_UNITY
/*
 * Compact 4-byte packed rule encoding for the resident GL2 blob:
 *   bits [17:0]  : (value >> 5) & 0x3FFFF (covers MSR/MSRR/SYS bits [22:5])
 *   bits [23:22] : rule flags (FORBID / REPORT)
 *   bits [31:24] : rule id (0..255)
 * Every rule uses mask GL2_PT_INSN_SYS_MASK (0xFFFFFFE0) and base 0xD5000000.
 */
#define GL2_IR_PACK(rid, rflags, enc)					\
	((((uint32_t)(enc) >> 5) & 0x3FFFFU) |				\
	 (((uint32_t)(rflags) & 0x3U) << 22) |				\
	 (((uint32_t)(rid) & 0xFFU) << 24))
#undef GL2_IR_MSR
#undef GL2_IR_MSRR
#undef GL2_IR_SYS
#define GL2_IR_MSR(rid, rflags, op0, op1, crn, crm, op2)		\
	GL2_IR_PACK(rid, rflags, GL2_PT_ENC_MSR(op0, op1, crn, crm, op2))
#define GL2_IR_MSRR(rid, rflags, op0, op1, crn, crm, op2)		\
	GL2_IR_PACK(rid, rflags, GL2_PT_ENC_MSRR(op0, op1, crn, crm, op2))
#define GL2_IR_SYS(rid, rflags, op1, crn, crm, op2)			\
	GL2_IR_PACK(rid, rflags, GL2_PT_ENC_SYS(op1, crn, crm, op2))

static const uint32_t gl2_pt_policy_packed[] = {
#else
static const struct gl2_pt_insn_rule gl2_pt_policy_table[] = {
#endif
	/* SPRR, GXF, and GL-banked control registers (op0=3, op1=6/4, CRn=15) */
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_CONFIG,      REPORT, 3, 6, 15,  1, 0),
	GL2_IR_MSR(GL2_IR_APPLE_GXF_CONFIG,       FORBID, 3, 6, 15,  1, 2),
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_USER,        FORBID, 3, 6, 15,  1, 5),
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_KERNEL,      REPORT, 3, 6, 15,  1, 6),
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_UMASK0,      FORBID, 3, 6, 15,  3, 0),
	GL2_IR_MSR(GL2_IR_APPLE_GXF_STATUS,       FORBID, 3, 6, 15,  8, 0),
	GL2_IR_MSR(GL2_IR_APPLE_GXF_ENTER,        FORBID, 3, 6, 15,  8, 1),
	GL2_IR_MSR(GL2_IR_APPLE_GXF_ABORT,        FORBID, 3, 6, 15,  8, 2),
	GL2_IR_MSR(GL2_IR_APPLE_VBAR_GL1,         FORBID, 3, 6, 15, 10, 2),
	/* GL1/GL12-banked stack pointer and exception/fault context */
	GL2_IR_MSR(GL2_IR_APPLE_SP_GL12,          FORBID, 3, 6, 15, 10, 0),
	GL2_IR_MSR(GL2_IR_APPLE_TPIDR_GL1,        FORBID, 3, 6, 15, 10, 1),
	GL2_IR_MSR(GL2_IR_APPLE_SPSR_GL1,         FORBID, 3, 6, 15, 10, 3),
	GL2_IR_MSR(GL2_IR_APPLE_ASPSR_GL1,        FORBID, 3, 6, 15, 10, 4),
	GL2_IR_MSR(GL2_IR_APPLE_ESR_GL1,          FORBID, 3, 6, 15, 10, 5),
	GL2_IR_MSR(GL2_IR_APPLE_ELR_GL1,          FORBID, 3, 6, 15, 10, 6),
	GL2_IR_MSR(GL2_IR_APPLE_FAR_GL1,          FORBID, 3, 6, 15, 10, 7),
	GL2_IR_MSR(GL2_IR_APPLE_VBAR_GL12,        FORBID, 3, 6, 15,  9, 2),
	GL2_IR_MSR(GL2_IR_APPLE_SPSR_GL12,        FORBID, 3, 6, 15,  9, 3),
	GL2_IR_MSR(GL2_IR_APPLE_ASPSR_GL12,       FORBID, 3, 6, 15,  9, 4),
	GL2_IR_MSR(GL2_IR_APPLE_ESR_GL12,         FORBID, 3, 6, 15,  9, 5),
	GL2_IR_MSR(GL2_IR_APPLE_ELR_GL12,         FORBID, 3, 6, 15,  9, 6),
	GL2_IR_MSR(GL2_IR_APPLE_FAR_GL12,         FORBID, 3, 6, 15,  9, 7),
	GL2_IR_MSR(GL2_IR_APPLE_AFSR1_GL1,        FORBID, 3, 6, 15,  0, 1),
	GL2_IR_MSR(GL2_IR_APPLE_AFSR1_GL12,       FORBID, 3, 6, 15,  0, 3),
	/* GXF/SPRR EL12/EL02 aliases and SPR/hypervisor lockdown controls */
	GL2_IR_MSR(GL2_IR_APPLE_GXF_ENTER_EL12,   FORBID, 3, 6, 15, 15, 2),
	GL2_IR_MSR(GL2_IR_APPLE_GXF_ABORT_EL12,   FORBID, 3, 6, 15, 15, 3),
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_PERM_EL12,   FORBID, 3, 6, 15, 15, 7),
	GL2_IR_MSR(GL2_IR_APPLE_SPRR_PERM_EL02,   FORBID, 3, 4, 15,  5, 2),
	GL2_IR_MSR(GL2_IR_APPLE_SPR_LOCKDOWN_EL2, FORBID, 3, 4, 15,  0, 5),
	GL2_IR_MSR(GL2_IR_APPLE_SPR_LOCKDOWN_EL1, FORBID, 3, 4, 15,  0, 6),
	GL2_IR_MSR(GL2_IR_APPLE_AHCR_EL2,         FORBID, 3, 4, 15, 12, 1),

	/* Stage-1 Permission Indirection registers (FEAT_S1PIE) */
	GL2_IR_MSR(GL2_IR_PIRE0_EL1,          FORBID, 3, 0, 10,  2, 2),
	GL2_IR_MSR(GL2_IR_PIR_EL1,            FORBID, 3, 0, 10,  2, 3),
	GL2_IR_MSR(GL2_IR_PIRE0_EL2,          FORBID, 3, 4, 10,  2, 2),
	GL2_IR_MSR(GL2_IR_PIR_EL2,            FORBID, 3, 4, 10,  2, 3),

	/* Stage-1 translation table roots (MSR and FEAT_D128 MSRR) */
	GL2_IR_MSR(GL2_IR_TTBR0_EL1,          REPORT, 3, 0,  2,  0, 0),
	GL2_IR_MSR(GL2_IR_TTBR1_EL1,          REPORT, 3, 0,  2,  0, 1),
	GL2_IR_MSR(GL2_IR_TTBR0_EL2,          FORBID, 3, 4,  2,  0, 0),
	GL2_IR_MSR(GL2_IR_TTBR1_EL2,          FORBID, 3, 4,  2,  0, 1),
	GL2_IR_MSRR(GL2_IR_MSRR_TTBR0_EL1,    FORBID, 3, 0,  2,  0, 0),
	GL2_IR_MSRR(GL2_IR_MSRR_TTBR1_EL1,    FORBID, 3, 0,  2,  0, 1),
	GL2_IR_MSRR(GL2_IR_MSRR_TTBR0_EL2,    FORBID, 3, 4,  2,  0, 0),
	GL2_IR_MSRR(GL2_IR_MSRR_TTBR1_EL2,    FORBID, 3, 4,  2,  0, 1),

	/* Translation control registers (TCR, FEAT_TCR2, FEAT_SRMASK) */
	GL2_IR_MSR(GL2_IR_TCR_EL1,            REPORT, 3, 0,  2,  0, 2),
	GL2_IR_MSR(GL2_IR_TCR_EL2,            FORBID, 3, 4,  2,  0, 2),
	GL2_IR_MSR(GL2_IR_TCR2_EL1,           FORBID, 3, 0,  2,  0, 3),
	GL2_IR_MSR(GL2_IR_TCR2_EL2,           FORBID, 3, 4,  2,  0, 3),
	GL2_IR_MSR(GL2_IR_TCRALIAS_EL1,       FORBID, 3, 0,  2,  7, 6),
	GL2_IR_MSR(GL2_IR_TCR2ALIAS_EL1,      FORBID, 3, 0,  2,  7, 7),

	/* System control registers (SCTLR, FEAT_SCTLR2, FEAT_SRMASK) */
	GL2_IR_MSR(GL2_IR_SCTLR_EL1,          REPORT, 3, 0,  1,  0, 0),
	GL2_IR_MSR(GL2_IR_SCTLR_EL2,          FORBID, 3, 4,  1,  0, 0),
	GL2_IR_MSR(GL2_IR_SCTLR2_EL1,         FORBID, 3, 0,  1,  0, 3),
	GL2_IR_MSR(GL2_IR_SCTLR2_EL2,         FORBID, 3, 4,  1,  0, 3),
	GL2_IR_MSR(GL2_IR_SCTLRALIAS_EL1,     FORBID, 3, 0,  1,  4, 6),
	GL2_IR_MSR(GL2_IR_SCTLR2ALIAS_EL1,    FORBID, 3, 0,  1,  4, 7),

	/* Exception vector base registers */
	GL2_IR_MSR(GL2_IR_VBAR_EL1,           FORBID, 3, 0, 12,  0, 0),
	GL2_IR_MSR(GL2_IR_VBAR_EL2,           FORBID, 3, 4, 12,  0, 0),

	/* Memory attribute indirection registers (MAIR, AMAIR, FEAT_AIE) */
	GL2_IR_MSR(GL2_IR_MAIR_EL1,           REPORT, 3, 0, 10,  2, 0),
	GL2_IR_MSR(GL2_IR_MAIR_EL2,           FORBID, 3, 4, 10,  2, 0),
	GL2_IR_MSR(GL2_IR_MAIR2_EL1,          FORBID, 3, 0, 10,  2, 1),
	GL2_IR_MSR(GL2_IR_MAIR2_EL2,          FORBID, 3, 4, 10,  1, 1),
	GL2_IR_MSR(GL2_IR_AMAIR_EL1,          FORBID, 3, 0, 10,  3, 0),
	GL2_IR_MSR(GL2_IR_AMAIR_EL2,          FORBID, 3, 4, 10,  3, 0),
	GL2_IR_MSR(GL2_IR_AMAIR2_EL1,         FORBID, 3, 0, 10,  3, 1),
	GL2_IR_MSR(GL2_IR_AMAIR2_EL2,         FORBID, 3, 4, 10,  3, 1),

	/* Stage-2 translation roots and controls (EL2-only) */
	GL2_IR_MSR(GL2_IR_VTTBR_EL2,          REPORT, 3, 4,  2,  1, 0),
	GL2_IR_MSRR(GL2_IR_MSRR_VTTBR_EL2,    FORBID, 3, 4,  2,  1, 0),
	GL2_IR_MSR(GL2_IR_VTCR_EL2,           REPORT, 3, 4,  2,  1, 2),
	GL2_IR_MSR(GL2_IR_VSTTBR_EL2,         FORBID, 3, 4,  2,  6, 0),
	GL2_IR_MSRR(GL2_IR_MSRR_VSTTBR_EL2,   FORBID, 3, 4,  2,  6, 0),
	GL2_IR_MSR(GL2_IR_VSTCR_EL2,          FORBID, 3, 4,  2,  6, 2),
	GL2_IR_MSR(GL2_IR_S2PIR_EL2,          FORBID, 3, 4, 10,  2, 5),

	/* Hypervisor configuration registers (EL2-only) */
	GL2_IR_MSR(GL2_IR_HCR_EL2,            REPORT, 3, 4,  1,  1, 0),
	GL2_IR_MSR(GL2_IR_HCRX_EL2,           REPORT, 3, 4,  1,  2, 2),

	/* Unpermissioned set/way data-cache invalidate-only instructions */
	GL2_IR_SYS(GL2_IR_DC_ISW,             FORBID, 0,  7,  6, 2),
	GL2_IR_SYS(GL2_IR_DC_IGSW,            FORBID, 0,  7,  6, 4),
	GL2_IR_SYS(GL2_IR_DC_IGDSW,           FORBID, 0,  7,  6, 6),
	/* Apple VMSA lock controls (appended to preserve existing rule IDs) */
	GL2_IR_MSR(GL2_IR_APPLE_VMSA_LOCK_EL1,  FORBID, 3, 4, 15, 1, 2),
	GL2_IR_MSR(GL2_IR_APPLE_VMSA_LOCK_EL12, FORBID, 3, 4, 15, 2, 6),
};

#undef FORBID
#undef REPORT

#ifdef GL2_PTMON_UNITY
#define GL2_PT_POLICY_COUNT	(sizeof(gl2_pt_policy_packed) / sizeof(gl2_pt_policy_packed[0]))

GL2_INSN_UNITY bool gl2_pt_insn_scan_words(const uint32_t *words, size_t count, uint16_t flag_mask,
			    size_t *fail_idx_out, struct gl2_pt_insn_hit *hit_out)
{
	uint32_t fmask = ((uint32_t)(flag_mask & 0x3U)) << 22;

	if (!words || !fmask)
		return false;

	for (size_t i = 0; i < count; i++) {
		uint32_t insn = words[i];

		if ((insn & GL2_PT_INSN_FAST_MASK) != GL2_PT_INSN_FAST_VALUE)
			continue;
		uint32_t key = (insn >> 5) & 0x3FFFFU;

		if ((insn & 0xFF800000U) != 0xD5000000U)
			continue;

		for (size_t r = 0; r < GL2_PT_POLICY_COUNT; r++) {
			uint32_t p = gl2_pt_policy_packed[r];

			if ((p & fmask) && (p & 0x3FFFFU) == key) {
				if (fail_idx_out)
					*fail_idx_out = i;
				if (hit_out) {
					hit_out->offset = i * 4U;
					hit_out->insn = insn;
					hit_out->rule_id = (uint16_t)(p >> 24);
					hit_out->flags = (uint16_t)((p >> 22) & 0x3U);
				}
				return true;
			}
		}
	}
	return false;
}
#else
#define GL2_PT_POLICY_COUNT	(sizeof(gl2_pt_policy_table) / sizeof(gl2_pt_policy_table[0]))

static inline uint32_t gl2_pt_read_le32(const uint8_t *p)
{
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

const struct gl2_pt_insn_rule *gl2_pt_insn_policy_rules(size_t *count_out)
{
	if (count_out)
		*count_out = GL2_PT_POLICY_COUNT;
	return gl2_pt_policy_table;
}

const struct gl2_pt_insn_rule *gl2_pt_insn_match(uint32_t insn, uint16_t flag_mask)
{
	if (!flag_mask)
		return NULL;
	if ((insn & GL2_PT_INSN_FAST_MASK) != GL2_PT_INSN_FAST_VALUE)
		return NULL;

	for (size_t i = 0; i < GL2_PT_POLICY_COUNT; i++) {
		const struct gl2_pt_insn_rule *r = &gl2_pt_policy_table[i];

		if ((r->flags & flag_mask) && (insn & r->mask) == r->value)
			return r;
	}
	return NULL;
}

bool gl2_pt_insn_scan_buf(const void *buf, size_t len, uint16_t flag_mask,
			  struct gl2_pt_insn_hit *hit_out)
{
	const uint8_t *bytes = (const uint8_t *)buf;

	if (!buf || !flag_mask || len < 4U)
		return false;

	size_t limit = len & ~(size_t)3U;

	for (size_t off = 0; off < limit; off += 4U) {
		uint32_t insn = gl2_pt_read_le32(bytes + off);

		if ((insn & GL2_PT_INSN_FAST_MASK) != GL2_PT_INSN_FAST_VALUE)
			continue;

		const struct gl2_pt_insn_rule *r = gl2_pt_insn_match(insn, flag_mask);

		if (r) {
			if (hit_out) {
				hit_out->offset = off;
				hit_out->insn = insn;
				hit_out->rule_id = r->id;
				hit_out->flags = r->flags;
			}
			return true;
		}
	}
	return false;
}

GL2_INSN_UNITY bool gl2_pt_insn_scan_words(const uint32_t *words, size_t count, uint16_t flag_mask,
			    size_t *fail_idx_out, struct gl2_pt_insn_hit *hit_out)
{
	if (!words || !flag_mask)
		return false;

	for (size_t i = 0; i < count; i++) {
		uint32_t insn = words[i];

		if ((insn & GL2_PT_INSN_FAST_MASK) != GL2_PT_INSN_FAST_VALUE)
			continue;

		const struct gl2_pt_insn_rule *r = gl2_pt_insn_match(insn, flag_mask);

		if (r) {
			if (fail_idx_out)
				*fail_idx_out = i;
			if (hit_out) {
				hit_out->offset = i * 4U;
				hit_out->insn = insn;
				hit_out->rule_id = r->id;
				hit_out->flags = r->flags;
			}
			return true;
		}
	}
	return false;
}
#endif

GL2_INSN_UNITY int gl2_pt_scan_exec_page(uint64_t pa, const void *page_va, void *opaque)
{
	(void)pa;
	(void)opaque;

	if (!page_va)
		return GL2_PT_ERR_INVAL;

	const uint32_t *words = (const uint32_t *)page_va;

	if (gl2_pt_insn_scan_words(words, GL2_PT_PAGE_SIZE / 4U,
				   GL2_PT_INSN_RULE_FORBID, NULL, NULL))
		return GL2_PT_ERR_ACCES;
	return GL2_PT_OK;
}
