/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PTMON_ABI_H__
#define __GL2_PTMON_ABI_H__

/*
 * Stable firmware ABI for the GL2 page-table monitor service.
 *
 * Full normative specification: gl2_ptmon_abi.md (alongside this header).
 *
 * Design properties:
 *   - Separate opcode range (0x0100..0x01FF), disjoint from fTPM opcodes
 *     (0x0000..0x00FF) sharing the same genter switchboard.
 *   - Hardware- and OS-neutral: speaks strictly in physical frame addresses,
 *     AArch64 Stage-1 translation table levels (0..3), raw 64-bit descriptor
 *     values, and architecture-defined permission bits.
 *   - Versioned and discoverable via GL2_PT_OP_VERSION and GL2_PT_OP_GET_CAPS;
 *     existing opcode numbers and semantics are never renumbered or broken.
 */

#ifdef __ASSEMBLER__
#define _GL2_PT_U(x)	x
#define _GL2_PT_ULL(x)	x
#else
#define _GL2_PT_U(x)	x##U
#define _GL2_PT_ULL(x)	x##ULL
#endif

/* ABI version (returned in x0 as (MAJOR << 16) | MINOR by GL2_PT_OP_VERSION) */
#define GL2_PT_ABI_MAJOR		_GL2_PT_U(1)
#define GL2_PT_ABI_MINOR		_GL2_PT_U(19)
#define GL2_PT_ABI_VERSION		((GL2_PT_ABI_MAJOR << 16) | GL2_PT_ABI_MINOR)

/* Architectural granule and static monitor limits */
#define GL2_PT_PAGE_SHIFT		_GL2_PT_U(14) /* 16 KiB translation granule */
#define GL2_PT_PAGE_SIZE		(_GL2_PT_ULL(1) << GL2_PT_PAGE_SHIFT)
#define GL2_PT_PAGE_MASK		(GL2_PT_PAGE_SIZE - _GL2_PT_ULL(1))
#define GL2_PT_4K_SHIFT			_GL2_PT_U(12) /* 4 KiB alternate user granule */
#define GL2_PT_4K_SIZE			(_GL2_PT_ULL(1) << GL2_PT_4K_SHIFT)
#define GL2_PT_4K_MASK			(GL2_PT_4K_SIZE - _GL2_PT_ULL(1))
#define GL2_PT_64K_SHIFT		_GL2_PT_U(16) /* 64 KiB alternate user granule */
#define GL2_PT_64K_SIZE			(_GL2_PT_ULL(1) << GL2_PT_64K_SHIFT)
#define GL2_PT_64K_MASK			(GL2_PT_64K_SIZE - _GL2_PT_ULL(1))
#define GL2_PT_MAX_CPUS			_GL2_PT_U(32)
#define GL2_PT_MAX_BATCH		_GL2_PT_U(32)
#define GL2_PT_MAX_RANGE		_GL2_PT_U(512) /* Max entries per WRITE_RANGE call */
#define GL2_PT_MAX_RANGE_BLOCK_4K	_GL2_PT_U(16)  /* Max 2 MiB block entries per WRITE_RANGE */
#define GL2_PT_MAX_PATCH_WORDS		_GL2_PT_U(64)  /* Max 32-bit words (256 B) per PATCH_EXEC call */

#define GL2_PT_STATE_MAGIC		_GL2_PT_U(0x474c3250) /* "GL2P" */

/*
 * Page-table monitor genter opcodes (passed in x0, arguments in x1..x5).
 * Range 0x0100..0x01FF is reserved for the page-table monitor service.
 *
 * Every call returns a signed 64-bit status in x0 (0 or positive version on
 * success, negative GL2_PT_ERR_* on failure) and a 64-bit auxiliary value in
 * x1 (0 unless the operation specifies an auxiliary return).
 */
#define GL2_PT_OP_BASE			_GL2_PT_ULL(0x0100)
#define GL2_PT_OP_VERSION		_GL2_PT_ULL(0x0100) /* -> x0=version, x1=features */
#define GL2_PT_OP_GET_CAPS		_GL2_PT_ULL(0x0101) /* x1=cap_id -> x0=0, x1=val */
#define GL2_PT_OP_SET_LAYOUT		_GL2_PT_ULL(0x0102) /* x1=layout_flags */
#define GL2_PT_OP_ADOPT			_GL2_PT_ULL(0x0103) /* x1=root_pa, x2=flags (activation only) */
#define GL2_PT_OP_RETYPE		_GL2_PT_ULL(0x0104) /* x1=page_pa, x2=type, x3=lvl, x4=flags */
#define GL2_PT_OP_WRITE_ENTRY		_GL2_PT_ULL(0x0105) /* x1=tbl_pa, x2=idx, x3=pte, x4=lvl */
#define GL2_PT_OP_WRITE_BATCH		_GL2_PT_ULL(0x0106) /* x1=batch_pa, x2=cnt, x3=flags -> x1=fail_idx */
#define GL2_PT_OP_XCHG_ENTRY		_GL2_PT_ULL(0x0107) /* x1=tbl_pa, x2=idx, x3=pte, x4=lvl -> x1=old */
#define GL2_PT_OP_CMPXCHG_ENTRY		_GL2_PT_ULL(0x0108) /* x1=tbl_pa, x2=idx, x3=old, x4=new, x5=lvl -> x1=actual */
#define GL2_PT_OP_SWITCH_USER_ROOT	_GL2_PT_ULL(0x0109) /* x1=root_pa, x2=asid|flags, x3=gran_cfg/tcr_clr, x4=0/tcr_set */
#define GL2_PT_OP_APPROVE_EXEC		_GL2_PT_ULL(0x010A) /* x1=start_pa, x2=pages, x3=flags -> x1=fail_idx */
#define GL2_PT_OP_PARK			_GL2_PT_ULL(0x010B) /* Park secondary CPU during activation */
#define GL2_PT_OP_ARM_CPU		_GL2_PT_ULL(0x010C) /* x1=arm_flags (0=arm, BIT(0)=rearm) */
#define GL2_PT_OP_SET_TCR		_GL2_PT_ULL(0x010D) /* x1=tcr_el1 */
#define GL2_PT_OP_SET_SCTLR		_GL2_PT_ULL(0x010E) /* x1=sctlr_el1 */
#define GL2_PT_OP_SET_MAIR		_GL2_PT_ULL(0x010F) /* x1=mair_el1 (must equal baseline) */
#define GL2_PT_OP_SET_HCR		_GL2_PT_ULL(0x0110) /* x1=hcr_el2 (host baseline or guest class) */
#define GL2_PT_OP_SET_STAGE2		_GL2_PT_ULL(0x0111) /* x1=s2_root_pa, x2=vttbr_meta, x3=vtcr_el2 */
#define GL2_PT_OP_ENTER_GUEST_CTX	_GL2_PT_ULL(0x0112) /* x1=s2_root_pa, x2=vttbr_meta, x3=vtcr, x4=hcr, x5=hcrx */
#define GL2_PT_OP_LEAVE_GUEST_CTX	_GL2_PT_ULL(0x0113) /* x1=leave_flags (BIT(0)=unpin_s2) */
#define GL2_PT_OP_STAGE2_TLBI		_GL2_PT_ULL(0x0114) /* x1=s2_root_pa, x2=vttbr_meta, x3=op[|HAS_VTCR|vtcr<<32], x4=arg0, x5=arg1 */
#define GL2_PT_OP_SET_CPU_START		_GL2_PT_ULL(0x0115) /* x1=target_cpu, x2=req_pa, x3=flags */
#define GL2_PT_OP_PREPARE_SLEEP		_GL2_PT_ULL(0x0116) /* x1=flags (0|DISABLE_DCACHE|ABORT): unpin/park or abort sleep */
/* Reserved opcodes for planned DMA mediation (all return -ENOSYS in v1.4) */
#define GL2_PT_OP_DEV_TLBI		_GL2_PT_ULL(0x0117) /* RESERVED: DART Gen3 TLBI (1 entry) */
#define GL2_PT_OP_DART_GEN3_TLBI	GL2_PT_OP_DEV_TLBI
#define GL2_PT_OP_DEV_TLBI_BATCH	_GL2_PT_ULL(0x0118) /* RESERVED: DART Gen3 TLBI (batched) */
#define GL2_PT_OP_DART_GEN3_TLBI_BATCH	GL2_PT_OP_DEV_TLBI_BATCH
#define GL2_PT_OP_SET_USER_PERM		_GL2_PT_ULL(0x0119) /* x1=sprr_perm_el0 (AP[1]==0 slots must be 0) */
#define GL2_PT_OP_WRITE_RANGE		_GL2_PT_ULL(0x011A) /* x1=tbl_pa, x2=idx|cnt<<32, x3=a0, x4=a1, x5=lvl|mode<<8 -> x1=acc/fail */
#define GL2_PT_OP_AT_EXEC		_GL2_PT_ULL(0x011B) /* x1=req_pa, x2=flags -> x1=par_el1 */
#define GL2_PT_OP_GET_STATS		_GL2_PT_ULL(0x011C) /* x1=cpu/SELF, x2=op/0/1, x3=flags -> x1=count */
#define GL2_PT_OP_GET_LAST_ERR		_GL2_PT_ULL(0x011D) /* x1=cpu/SELF, x2=field, x3=flags -> x1=val */
#define GL2_PT_OP_SET_PANIC_ENTRY	_GL2_PT_ULL(0x011E) /* x1=panic_entry_va, x2=panic_arg */
#define GL2_PT_OP_PATCH_EXEC		_GL2_PT_ULL(0x011F) /* x1=va, x2=insn|buf_pa|u64, x3=cnt, x4=flags -> x1=fail_idx */

/* DMA mediation opcode ranges (0x0120..0x014F; DART/SART active in v1.14, NVMMU in v1.15) */
#define GL2_PT_OP_DART_BASE		_GL2_PT_ULL(0x0120) /* 0x0120..0x012F: Apple DART IOMMU tables & regs */
#define GL2_PT_OP_DART_REGISTER_MMIO	_GL2_PT_ULL(0x0120) /* x1=pa_base, x2=size, x3=dart_flags */
#define GL2_PT_OP_DART_WRITE_MMIO32	_GL2_PT_ULL(0x0121) /* x1=mmio_va, x2=val32, x3=flags(0) */
#define GL2_PT_OP_DART_WRITE_ENTRY	_GL2_PT_ULL(0x0122) /* x1=tbl_pa, x2=idx, x3=pte, x4=lvl|flags */
#define GL2_PT_OP_DART_CMPXCHG_ENTRY	_GL2_PT_ULL(0x0123) /* x1=tbl_pa, x2=idx, x3=old, x4=new, x5=lvl|flags -> x1=actual */
#define GL2_PT_OP_DART_WRITE_RANGE	_GL2_PT_ULL(0x0124) /* x1=tbl_pa, x2=idx|cnt<<32, x3=first_pte, x4=pa_step, x5=mode|flags -> x1=fail_idx */
#define GL2_PT_OP_DART_END		_GL2_PT_ULL(0x012F)
#define GL2_PT_OP_GPU_UAT_BASE		_GL2_PT_ULL(0x0130) /* 0x0130..0x013F: GPU UAT tables & TTBAT */
#define GL2_PT_OP_GPU_UAT_REGISTER	_GL2_PT_ULL(0x0130) /* x1=pa_base, x2=size, x3=role, x4=flags */
#define GL2_PT_OP_GPU_UAT_SET_TTB	_GL2_PT_ULL(0x0131) /* x1=ttbat_pa, x2=slot, x3=ttb0, x4=ttb1, x5=flags */
#define GL2_PT_OP_GPU_UAT_WRITE_ENTRY	_GL2_PT_ULL(0x0132) /* x1=tbl_pa, x2=idx, x3=pte, x4=lvl|flags -> x1=queued */
#define GL2_PT_OP_GPU_UAT_WRITE_RANGE	_GL2_PT_ULL(0x0133) /* x1=tbl_pa, x2=idx|cnt<<16|flags<<32, x3=arg2, x4=arg3 */
#define GL2_PT_OP_GPU_UAT_TLBI		_GL2_PT_ULL(0x0134) /* x1=op|flags, x2=arg1, x3=arg2 */
#define GL2_PT_OP_GPU_UAT_END		_GL2_PT_ULL(0x013F)
#define GL2_PT_OP_NVME_DMA_BASE		_GL2_PT_ULL(0x0140) /* 0x0140..0x014F: ANS2 SART, NVMMU & DMA checks */
#define GL2_PT_OP_SART_REGISTER_MMIO	_GL2_PT_ULL(0x0140) /* x1=pa_base, x2=size, x3=sart_flags */
#define GL2_PT_OP_SART_WRITE_MMIO32	_GL2_PT_ULL(0x0141) /* x1=mmio_va, x2=val32, x3=flags(0) */
#define GL2_PT_OP_DMA_CHECK_PA		_GL2_PT_ULL(0x0142) /* x1=pa, x2=size, x3=flags(0) */
#define GL2_PT_OP_NVMMU_REGISTER_MMIO	_GL2_PT_ULL(0x0143) /* x1=nvmmu_page_pa, x2=size, x3=flags, x4=ctrl_status_pa */
#define GL2_PT_OP_NVMMU_CONFIG_QUEUE	_GL2_PT_ULL(0x0144) /* x1=nvmmu_page_pa, x2=qid|num<<8|flags<<16, x3=tcb_pa, x4=0 */
#define GL2_PT_OP_NVMMU_SET_TCB		_GL2_PT_ULL(0x0145) /* x1=nvmmu_page_pa, x2=qid|tag<<8|nprps<<16|flags<<32, x3=req_pa, x4=shadow_prp_pa */
#define GL2_PT_OP_NVMMU_INVAL_TCB	_GL2_PT_ULL(0x0146) /* x1=nvmmu_page_pa, x2=qid|tag<<8|flags<<16 -> x1=tcb_stat */
#define GL2_PT_OP_NVMMU_RESET_CTRL	_GL2_PT_ULL(0x0147) /* x1=nvmmu_page_pa, x2=flags */
#define GL2_PT_OP_NVME_DMA_END		_GL2_PT_ULL(0x014F)
#define GL2_PT_OP_SET_GUEST_VBAR	_GL2_PT_ULL(0x0150) /* x1=vbar_va, x2=slot(0..3), x3=flags(0) */
#define GL2_PT_OP_PRE_ADOPT_WRITE	_GL2_PT_ULL(0x0151) /* x1=tbl_pa, x2=idx, x3=pte; refused once active */
#define GL2_PT_OP_HIBERNATE_BEGIN	_GL2_PT_ULL(0x0152) /* x1=begin_req_pa, x2=flags(0) -> x1=snap_bytes */
#define GL2_PT_OP_HIBERNATE_HASH	_GL2_PT_ULL(0x0153) /* x1=hash_desc_pa, x2=count -> x1=total_pages */
#define GL2_PT_OP_HIBERNATE_FINALIZE	_GL2_PT_ULL(0x0154) /* x1=hib_hdr_pa, x2=flags(0) */
#define GL2_PT_OP_HIBERNATE_RESTORE	_GL2_PT_ULL(0x0155) /* x1=restore_req_pa, x2=flags(0) -> GEXIT to reenter_va */
#define GL2_PT_OP_HIBERNATE_PARK	_GL2_PT_ULL(0x0156) /* x1=flags(0) -> park secondary on mon_hib_ttbr1 until SET_CPU_START */
#define GL2_PT_OP_SEP_MBOX_SEND		_GL2_PT_ULL(0x0157) /* x1=mmio_pa, x2=msg0, x3=msg1 */
#define GL2_PT_OP_SEP_MBOX_RECV		_GL2_PT_ULL(0x0158) /* x1=mmio_pa, x2=flags(0) -> x0=0|(POPPED|msg1), x1=ctrl32|msg0 */
#define GL2_PT_SEP_RECV_POPPED		(_GL2_PT_ULL(1) << 32)

/* Feature flags returned in x1 by GL2_PT_OP_VERSION */
#define GL2_PT_FEAT_L2_BLOCKS		(_GL2_PT_ULL(1) << 0)  /* 32 MiB L2 block leaves validated per-frame */
#define GL2_PT_FEAT_BATCH		(_GL2_PT_ULL(1) << 1)  /* All-or-nothing WRITE_BATCH supported */
#define GL2_PT_FEAT_XCHG		(_GL2_PT_ULL(1) << 2)  /* XCHG_ENTRY and CMPXCHG_ENTRY supported */
#define GL2_PT_FEAT_EXEC_APPROVE	(_GL2_PT_ULL(1) << 3)  /* APPROVE_EXEC backed by live code scanner */
#define GL2_PT_FEAT_READY		(_GL2_PT_ULL(1) << 4)  /* Frame table + monitor TTBR0 reserved */
#define GL2_PT_FEAT_ACTIVE		(_GL2_PT_ULL(1) << 5)  /* Kernel root adopted; enforcement active */
#define GL2_PT_FEAT_LOCKED_EL1		(_GL2_PT_ULL(1) << 6)  /* Hardware SPRR_CONFIG + KERNEL_PERM locked */
#define GL2_PT_FEAT_EXEC_REVOKE		(_GL2_PT_ULL(1) << 7)  /* RETYPE(KERNEL_EXEC -> ORDINARY) supported */
#define GL2_PT_FEAT_MON_TTBR0		(_GL2_PT_ULL(1) << 8)  /* Monitor uses private TTBR0 for RAM/FT access */
#define GL2_PT_FEAT_PARK		(_GL2_PT_ULL(1) << 9)  /* GL2_PT_OP_PARK activation barrier supported */
#define GL2_PT_FEAT_ARM_GXF		(_GL2_PT_ULL(1) << 10) /* Per-CPU GXF lock arming (GL2_PT_OP_ARM_CPU) */
#define GL2_PT_FEAT_REG_OPS		(_GL2_PT_ULL(1) << 11) /* Mediated TCR/SCTLR/MAIR/HCR ops */
#define GL2_PT_FEAT_STAGE2		(_GL2_PT_ULL(1) << 12) /* Stage-2 tables, VTCR/VTTBR, guest switch & TLBI */
#define GL2_PT_FEAT_CPU_LIFECYCLE	(_GL2_PT_ULL(1) << 13) /* SET_CPU_START & PREPARE_SLEEP lifecycle ops */
#define GL2_PT_FEAT_LOCKED_EL0		(_GL2_PT_ULL(1) << 14) /* Hardware SPRR_CONFIG + USER_PERM locked */
#define GL2_PT_FEAT_HCRX		(_GL2_PT_ULL(1) << 15) /* ENTER/LEAVE_GUEST_CTX mediate HCRX_EL2 */
#define GL2_PT_FEAT_ALT_GRANULES	(_GL2_PT_ULL(1) << 16) /* 4 KiB and 64 KiB user translation granules */
#define GL2_PT_FEAT_WRITE_RANGE		(_GL2_PT_ULL(1) << 17) /* GL2_PT_OP_WRITE_RANGE compact range ops */
#define GL2_PT_FEAT_AT_EXEC		(_GL2_PT_ULL(1) << 18) /* GL2_PT_OP_AT_EXEC mediated AT sequence */
#define GL2_PT_FEAT_REGS_MODE		(_GL2_PT_ULL(1) << 19) /* Bring-up regs-only mode (NO security guarantee) */
#define GL2_PT_FEAT_DIAG		(_GL2_PT_ULL(1) << 20) /* Per-CPU call counters & last-error diagnostics */
#define GL2_PT_FEAT_CRASH_REC		(_GL2_PT_ULL(1) << 21) /* RO_VIEW crash record, breadcrumbs & SET_PANIC_ENTRY */
#define GL2_PT_FEAT_DMA_DART		(_GL2_PT_ULL(1) << 22) /* DART_PT ownership, DART table ops & DART MMIO mediation */
#define GL2_PT_FEAT_DMA_SART		(_GL2_PT_ULL(1) << 23) /* SART MMIO mediation & DMA_CHECK_PA */
#define GL2_PT_FEAT_PATCH_EXEC		(_GL2_PT_ULL(1) << 24) /* GL2_PT_OP_PATCH_EXEC mediated text patching */
#define GL2_PT_FEAT_ADOPT_DIAG		(_GL2_PT_ULL(1) << 25) /* Structured ADOPT refusal diag in RO_VIEW + GET_LAST_ERR */
#define GL2_PT_FEAT_GUEST_VBAR		(_GL2_PT_ULL(1) << 26) /* Pre-arming SET_GUEST_VBAR + atomic VBAR swap on guest ctx */
#define GL2_PT_FEAT_DMA_NVMMU		(_GL2_PT_ULL(1) << 27) /* ANS2 NVMMU TCB/PRP ownership, shadow PRP & MMIO mediation */
#define GL2_PT_FEAT_DMA_GPU_UAT		(_GL2_PT_ULL(1) << 28) /* GPU UAT page-table & TTBAT mediation */
#define GL2_PT_FEAT_PRE_ADOPT_WRITE	(_GL2_PT_ULL(1) << 29) /* GL2_PT_OP_PRE_ADOPT_WRITE before activation */
#define GL2_PT_FEAT_HIBERNATE		(_GL2_PT_ULL(1) << 30) /* GL2-mediated authenticated S4 hibernation */
#define GL2_PT_FEAT_GXF_STICKY_LOCK	(_GL2_PT_ULL(1) << 31) /* Sticky GXF lock (0x29) armed unconditionally */
#define GL2_PT_FEAT_SEP_MBOX		(_GL2_PT_ULL(1) << 32) /* Mediated SEP ASC mailbox TX/RX (SEP_MBOX_SEND/RECV) */
#define GL2_PT_FEAT_FTPM_NV		(_GL2_PT_ULL(1) << 33) /* UID1-sealed fTPM persistent-handle NV export/load */

/* Capability selectors passed in x1 to GL2_PT_OP_GET_CAPS */
#define GL2_PT_CAP_MAX_BATCH		_GL2_PT_ULL(0)  /* Maximum entries per WRITE_BATCH */
#define GL2_PT_CAP_GRANULE_SHIFT	_GL2_PT_ULL(1)  /* Translation granule log2 bytes (14) */
#define GL2_PT_CAP_RAM_BASE		_GL2_PT_ULL(2)  /* Physical start of managed RAM */
#define GL2_PT_CAP_RAM_SIZE		_GL2_PT_ULL(3)  /* Managed RAM span in bytes */
#define GL2_PT_CAP_FRAME_TABLE_PA	_GL2_PT_ULL(4)  /* Physical base of frame table (0 if unreserved) */
#define GL2_PT_CAP_FRAME_TABLE_SIZE	_GL2_PT_ULL(5)  /* Reserved frame table bytes (0 if unreserved) */
#define GL2_PT_CAP_MAX_CPUS		_GL2_PT_ULL(6)  /* Maximum CPUs supported by monitor */
#define GL2_PT_CAP_MON_ASID		_GL2_PT_ULL(7)  /* Reserved ASID for monitor private TTBR0 */
#define GL2_PT_CAP_TCR_MUTABLE_MASK	_GL2_PT_ULL(8)  /* Runtime-mutable bits in TCR_EL1 */
#define GL2_PT_CAP_SCTLR_MUTABLE_MASK	_GL2_PT_ULL(9)  /* Runtime-mutable bits in SCTLR_EL1 */
#define GL2_PT_CAP_HCR_GUEST_MUST_SET	_GL2_PT_ULL(10) /* Bits required to be 1 in guest HCR_EL2 */
#define GL2_PT_CAP_HCR_GUEST_MUST_CLR	_GL2_PT_ULL(11) /* Bits required to be 0 in guest HCR_EL2 */
#define GL2_PT_CAP_MAX_RANGE		_GL2_PT_ULL(12) /* Maximum entries per WRITE_RANGE */
#define GL2_PT_CAP_MODE			_GL2_PT_ULL(13) /* Active mode: GL2_PT_MODE_OFF/REGS/FULL */
#define GL2_PT_CAP_DIAG_RO_OFF		_GL2_PT_ULL(14) /* Offset of gl2_pt_diag_view inside RO_VIEW */
#define GL2_PT_CAP_DIAG_RO_SIZE		_GL2_PT_ULL(15) /* Byte size of struct gl2_pt_diag_view */
#define GL2_PT_CAP_TCR_SET_ONLY_MASK	_GL2_PT_ULL(16) /* One-way 0->1 bits in TCR_EL1 (mode-dependent) */
#define GL2_PT_CAP_TCR_CLR_ONLY_MASK	_GL2_PT_ULL(17) /* One-way 1->0 bits in TCR_EL1 */
#define GL2_PT_CAP_SCTLR_SET_ONLY_MASK	_GL2_PT_ULL(18) /* One-way 0->1 bits in SCTLR_EL1 */
#define GL2_PT_CAP_SCTLR_CLR_ONLY_MASK	_GL2_PT_ULL(19) /* One-way 1->0 bits in SCTLR_EL1 */
#define GL2_PT_CAP_CRASH_RO_OFF		_GL2_PT_ULL(20) /* Offset of gl2_pt_crash_record inside RO_VIEW */
#define GL2_PT_CAP_CRASH_RO_SIZE	_GL2_PT_ULL(21) /* Byte size of struct gl2_pt_crash_record (128) */
#define GL2_PT_CAP_MAX_DMA_MMIO		_GL2_PT_ULL(22) /* Maximum registered DART/SART MMIO windows */
#define GL2_PT_CAP_DMA_MMIO_COUNT	_GL2_PT_ULL(23) /* Currently registered DART/SART MMIO windows */
#define GL2_PT_CAP_MAX_DMA_TTBR_PINS	_GL2_PT_ULL(24) /* Maximum active pinned DART TTBR roots */
#define GL2_PT_CAP_MAX_PATCH_WORDS	_GL2_PT_ULL(25) /* Maximum 32-bit words per PATCH_EXEC call (64) */
#define GL2_PT_CAP_GUEST_VBAR_SLOTS	_GL2_PT_ULL(26) /* Number of guest VBAR_EL1 registration slots (4) */
#define GL2_PT_CAP_MAX_DMA_TLBI_PINS	_GL2_PT_ULL(27) /* Maximum deferred DART TLBI quarantine pins */
#define GL2_PT_CAP_DMA_INV_RO_OFF	_GL2_PT_ULL(28) /* Offset of gl2_pt_dma_inv_view in RO_VIEW */
#define GL2_PT_CAP_DMA_INV_RO_SIZE	_GL2_PT_ULL(29) /* Byte size of struct gl2_pt_dma_inv_view */
#define GL2_PT_CAP_DMA_LEAF_RO_OFF	_GL2_PT_ULL(30) /* Offset of gl2_pt_dma_leaf_view in RO_VIEW */
#define GL2_PT_CAP_DMA_LEAF_RO_SIZE	_GL2_PT_ULL(31) /* Byte size of struct gl2_pt_dma_leaf_view */
#define GL2_PT_CAP_MAX_DMA_NVMMU	_GL2_PT_ULL(32) /* Maximum registered ANS2 NVMMU controllers */
#define GL2_PT_CAP_MAX_DMA_UAT		_GL2_PT_ULL(33) /* Maximum GPU UAT contexts (64) */
#define GL2_PT_CAP_HW_ROOT_FLAGS	_GL2_PT_ULL(34) /* Hardware-rooted secret status flags */
#define GL2_PT_CAP_HIB_SNAP_MAX_PAGES	_GL2_PT_ULL(35) /* Maximum snapshot pages for HIBERNATE_BEGIN */
#define GL2_PT_CAP_HIB_PARKED_MASK	_GL2_PT_ULL(36) /* Bitmask of secondaries parked in HIBERNATE_PARK */
#define GL2_PT_CAP_FTPM_NV_SEQ		_GL2_PT_ULL(37) /* Monotonic fTPM EvictControl NV sequence floor */
#define GL2_PT_CAP_SEP_REV_FLOOR	_GL2_PT_ULL(38) /* Monotonic SEP xART revision anti-rollback floor */

/* Monitor enforcement modes (returned by GL2_PT_OP_GET_CAPS(GL2_PT_CAP_MODE)) */
#define GL2_PT_MODE_OFF			_GL2_PT_U(0) /* Disabled (fTPM only) */
#define GL2_PT_MODE_REGS		_GL2_PT_U(1) /* Register bring-up only (NO security guarantee) */
#define GL2_PT_MODE_FULL		_GL2_PT_U(2) /* Full page-table and register enforcement */

/* Explicit status / error codes (match POSIX negative errno magnitudes) */
#define GL2_PT_OK			0
#define GL2_PT_ERR_PERM			(-1)  /* Not in GL2 or SPRR EL1 permissions not locked */
#define GL2_PT_ERR_IO			(-5)  /* Monitor state uninitialized or layout not set */
#define GL2_PT_ERR_AGAIN		(-11) /* CMPXCHG observed value != expected */
#define GL2_PT_ERR_ACCES		(-13) /* Validation rule violation or scanner rejection */
#define GL2_PT_ERR_FAULT		(-14) /* Hardware abort or physical address outside RAM */
#define GL2_PT_ERR_BUSY			(-16) /* Frame referenced, already typed, or layout locked */
#define GL2_PT_ERR_INVAL		(-22) /* Invalid argument, alignment, level, index, or non-zero page */
#define GL2_PT_ERR_NOSYS		(-38) /* Unsupported op, unreserved frame table, or unattached scanner */
#define GL2_PT_ERR_OVERFLOW		(-75) /* Reference or root-pin count overflow */
#define GL2_PT_ERR_OPNOTSUPP		(-95) /* Operation unavailable in current mode (e.g. PT op in REGS mode) */
#define GL2_PT_ERR_TIMEDOUT		(-110) /* Hardware poll timed out (e.g. DART TLB invalidate busy) */

/* Physical frame types (4-bit type field in 8-byte record per 16 KiB RAM frame) */
#define GL2_PT_FRAME_ORDINARY		_GL2_PT_U(0)
#define GL2_PT_FRAME_PT			_GL2_PT_U(1) /* Stage-1 16 KiB page-table page */
#define GL2_PT_FRAME_KERNEL_EXEC	_GL2_PT_U(2)
#define GL2_PT_FRAME_MONITOR		_GL2_PT_U(3)
#define GL2_PT_FRAME_S2_PT		_GL2_PT_U(4) /* Stage-2 (guest IPA->PA) 16 KiB page-table page */
#define GL2_PT_FRAME_USER_4K_PT		_GL2_PT_U(5) /* 16 KiB frame holding up to 4 x 4 KiB user sub-tables */
#define GL2_PT_FRAME_USER_64K_PT	_GL2_PT_U(6) /* 4 contiguous 16 KiB frames = one 64 KiB user table */
/* DMA mediation frame types (kernel-RO; DART_PT active in v1.14, NVMMU_TCB in v1.15) */
#define GL2_PT_FRAME_DART_PT		_GL2_PT_U(7) /* Apple DART IOMMU page-table page */
#define GL2_PT_FRAME_GPU_UAT_PT		_GL2_PT_U(8) /* RESERVED: GPU UAT page-table / TTBAT page */
#define GL2_PT_FRAME_NVMMU_TCB		_GL2_PT_U(9) /* ANS2 NVMMU TCB array or shadow PRP page */

/* User translation granules and flags for GL2_PT_OP_SWITCH_USER_ROOT (x2, x3, x4) */
#define GL2_PT_GRANULE_16K		_GL2_PT_U(0)
#define GL2_PT_GRANULE_4K		_GL2_PT_U(1)
#define GL2_PT_GRANULE_64K		_GL2_PT_U(2)
#define GL2_PT_SWITCH_ASID_MASK		_GL2_PT_ULL(0xFFFF)
#define GL2_PT_SWITCH_F_CNP		(_GL2_PT_ULL(1) << 16) /* Set TTBR0_EL1.CnP (x2 flag) */
#define GL2_PT_SWITCH_F_TCR_MASK	(_GL2_PT_ULL(1) << 17) /* x3=tcr_clear, x4=tcr_set (x2 flag) */
#define GL2_PT_SWITCH_X2_MASK		(GL2_PT_SWITCH_ASID_MASK | \
					 GL2_PT_SWITCH_F_CNP | \
					 GL2_PT_SWITCH_F_TCR_MASK)
#define GL2_PT_SWITCH_T0SZ_MASK		_GL2_PT_ULL(0x3F)
#define GL2_PT_SWITCH_GRANULE_SHIFT	_GL2_PT_U(8)
#define GL2_PT_SWITCH_GRANULE_MASK	(_GL2_PT_ULL(0x3) << 8)
#define GL2_PT_SWITCH_USE_GRANULE	(_GL2_PT_ULL(1) << 16)
#define GL2_PT_SWITCH_CFG_MASK		(GL2_PT_SWITCH_USE_GRANULE | \
					 GL2_PT_SWITCH_GRANULE_MASK | \
					 GL2_PT_SWITCH_T0SZ_MASK)

/* Per-CPU diagnostics (GET_STATS / GET_LAST_ERR and RO_VIEW + GL2_PT_DIAG_RO_OFF) */
#define GL2_PT_DIAG_MAGIC		_GL2_PT_U(0x474c3244) /* "GL2D" */
#define GL2_PT_DIAG_RO_OFF		_GL2_PT_U(0x4000)     /* Sub-offset inside 64 KiB RO_VIEW */
#define GL2_PT_DIAG_OP_SLOTS		_GL2_PT_U(32)         /* Opcodes 0x0100..0x011F */
#define GL2_PT_DIAG_RESET_OFF		_GL2_PT_U(10304)      /* offsetof(gl2_pt_diag_view, cpu_reset) */
#define GL2_PT_DIAG_ADOPT_OFF		_GL2_PT_U(10816)      /* offsetof(gl2_pt_diag_view, adopt_fail), ABI v1.12 */
#define GL2_PT_DIAG_UAT_SCAN_OFF	_GL2_PT_U(10880)      /* offsetof(gl2_pt_diag_view, uat_scan_fail) */
#define GL2_PT_DIAG_UAT_SCAN_LOG_OFF	_GL2_PT_U(10928)      /* offsetof(gl2_pt_diag_view, uat_scan_log) */
#define GL2_PT_BREADCRUMB_OP_MASK	_GL2_PT_ULL(0xFFFF)
#define GL2_PT_BREADCRUMB_SEQ_SHIFT	_GL2_PT_U(16)

/* Per-slot secondary/wake reset status in gl2_pt_diag_view.cpu_reset[slot].status */
#define GL2_PT_RESET_ST_MASK		_GL2_PT_ULL(0xFF)
#define GL2_PT_RESET_ST_NONE		_GL2_PT_U(0)    /* Not yet in reset wait loop */
#define GL2_PT_RESET_ST_WAITING		_GL2_PT_U(1)    /* Parked in WFE wait for SET_CPU_START */
#define GL2_PT_RESET_ST_PREP_MMU	_GL2_PT_U(2)    /* Woke from WFE; installing EL2/SPRR/MMU */
#define GL2_PT_RESET_ST_TRAMPOLINE	_GL2_PT_U(3)    /* Entering MMU-on/GXF/genter trampoline */
#define GL2_PT_RESET_ST_IN_GL2		_GL2_PT_U(4)    /* Entered gl2_ftpm_reset_entry in GL2 */
#define GL2_PT_RESET_ST_ARMED		_GL2_PT_U(5)    /* Armed & gexiting to kernel entry_va */
#define GL2_PT_RESET_ST_FAILED		_GL2_PT_U(0x80) /* Bit 7: failed and parked (no reboot) */
#define GL2_PT_RESET_REASON_SHIFT	_GL2_PT_U(8)    /* Bits [15:8]: GL2_PT_ABORT_RESET_* */
#define GL2_PT_RESET_DETAIL_SHIFT	_GL2_PT_U(16)   /* Bits [63:16]: rc / stage / ESR detail */

/*
 * Monitor crash/abort record published in RO_VIEW (G:RW, N:RO) at offset
 * GL2_PT_CRASH_RO_OFF (32 KiB into RO_VIEW, CODE + 0x28000). Written by the
 * GL2 abort handler using registers only before any stack check or unwind.
 */
#define GL2_PT_CRASH_MAGIC		_GL2_PT_U(0x474c3243) /* "GL2C" */
#define GL2_PT_CRASH_VERSION		_GL2_PT_U(1)
#define GL2_PT_CRASH_RO_OFF		_GL2_PT_U(0x8000)     /* Sub-offset inside 64 KiB RO_VIEW */
#define GL2_PT_CRASH_RO_SIZE		_GL2_PT_U(128)
#define GL2_PT_CRASH_CPU_INVALID	_GL2_PT_U(0xFFFFFFFF)

/* Abort classification codes in gl2_pt_crash_record.check_failed */
#define GL2_PT_ABORT_OK_EFAULT		_GL2_PT_U(0) /* Intact frame; unwound and returned -EFAULT */
#define GL2_PT_ABORT_SP_BELOW		_GL2_PT_U(1) /* sp <= STACKS_BASE */
#define GL2_PT_ABORT_SP_ABOVE		_GL2_PT_U(2) /* sp > STACKS_END */
#define GL2_PT_ABORT_NO_LIVE_FRAME	_GL2_PT_U(3) /* [frame + 8] != GL2_FRAME_LIVE */
#define GL2_PT_ABORT_RESET_FAIL		_GL2_PT_U(4) /* gl2_ftpm_reset_entry / reset_enter failure */
#define GL2_PT_ABORT_RESET_BAD_MPIDR	_GL2_PT_U(5) /* Secondary MPIDR not in CPU slot map */
#define GL2_PT_ABORT_RESET_BAD_STATE	_GL2_PT_U(6) /* Bad pt->magic, wake state, or root PA */
#define GL2_PT_ABORT_RESET_EXC		_GL2_PT_U(7) /* Unexpected EL2 exception in reset path */

/* Exception vector source codes in gl2_pt_crash_record.vector_slot */
/* 0x00..0x0F = VBAR_GL1 vector slot 0..15 */
#define GL2_PT_VEC_GXF_ABORT		_GL2_PT_U(0x10) /* Direct GXF_ABORT_EL1 entry (0x0200) */
#define GL2_PT_VEC_RESET_FAIL		_GL2_PT_U(0x11) /* Secondary/wake reset entry failure */

/* Bitmask flags in gl2_pt_crash_record.flags */
#define GL2_PT_CRASH_F_PANIC_REDIRECT	_GL2_PT_U(1 << 0) /* Redirected via gexit to panic_entry_va */
#define GL2_PT_CRASH_F_FROM_GUARDED	_GL2_PT_U(1 << 1) /* ASPSR_GL1 bit 0 set (fault in GL2) */
#define GL2_PT_CRASH_F_INTACT_FRAME	_GL2_PT_U(1 << 2) /* Entry frame was intact (GL2_FRAME_LIVE) */
#define GL2_PT_CPU_SELF			_GL2_PT_ULL(0xFFFFFFFF)
#define GL2_PT_STAT_TOTAL_CALLS		_GL2_PT_ULL(0)
#define GL2_PT_STAT_TOTAL_ERRORS	_GL2_PT_ULL(1)
#define GL2_PT_STAT_F_RESET		(_GL2_PT_ULL(1) << 0)
#define GL2_PT_ERR_INFO_SUMMARY		_GL2_PT_ULL(0) /* x1 = err32 | op16<<32 | seq16<<48 */
#define GL2_PT_ERR_INFO_ARG0		_GL2_PT_ULL(1) /* x1 = last_err_arg0 */
#define GL2_PT_ERR_INFO_ARG1		_GL2_PT_ULL(2) /* x1 = last_err_arg1 */
#define GL2_PT_ERR_INFO_SEQ		_GL2_PT_ULL(3) /* x1 = last_err_seq (monotonic error count) */
#define GL2_PT_ERR_INFO_CODE		_GL2_PT_ULL(4) /* x1 = (uint64_t)(int64_t)last_err */
#define GL2_PT_ERR_INFO_OP		_GL2_PT_ULL(5) /* x1 = last_err_op */
#define GL2_PT_ERR_INFO_ADOPT_PA	_GL2_PT_ULL(6) /* x1 = adopt_fail.fail_pa (exact insn PA on FORBID_INSN) */
#define GL2_PT_ERR_INFO_ADOPT_VA	_GL2_PT_ULL(7) /* x1 = adopt_fail.fail_va (mapped VA if known, else 0) */
#define GL2_PT_ERR_INFO_ADOPT_RULE	_GL2_PT_ULL(8) /* x1 = rule_id[15:0]|reason[23:16]|level[31:24]|seq[63:32] */
#define GL2_PT_ERR_INFO_ADOPT_INSN	_GL2_PT_ULL(9) /* x1 = adopt_fail.insn (32-bit A64 word, or 0) */
#define GL2_PT_ERR_INFO_ADOPT_PTE	_GL2_PT_ULL(10) /* x1 = adopt_fail.pte (offending descriptor, or 0) */
#define GL2_PT_ERR_F_CLEAR		(_GL2_PT_ULL(1) << 0)

/* ADOPT refusal reason codes (gl2_pt_adopt_diag.reason, ABI v1.12) */
#define GL2_PT_ADOPT_REASON_NONE	_GL2_PT_U(0) /* No recorded ADOPT refusal */
#define GL2_PT_ADOPT_REASON_PRECOND	_GL2_PT_U(1) /* Precondition, flags, active, or CPUs not parked */
#define GL2_PT_ADOPT_REASON_MONITOR_WIN	_GL2_PT_U(2) /* Monitor upper-half window verification/freeze failed */
#define GL2_PT_ADOPT_REASON_TABLE_ATTR	_GL2_PT_U(3) /* Non-zero table attrs [63:59] or high OA [49:48] */
#define GL2_PT_ADOPT_REASON_TABLE_CLAIM	_GL2_PT_U(4) /* Root/child table PA bad, out-of-RAM, busy, or typed */
#define GL2_PT_ADOPT_REASON_LEAF_GEOM	_GL2_PT_U(5) /* Invalid leaf type, CONT, alignment, high OA, partial RAM */
#define GL2_PT_ADOPT_REASON_LEAF_WX	_GL2_PT_U(6) /* W^X violation (writable + kernel-executable) */
#define GL2_PT_ADOPT_REASON_LEAF_FRAME	_GL2_PT_U(7) /* Disallowed frame type/perm (MONITOR, PT, MMIO X, ref!=0) */
#define GL2_PT_ADOPT_REASON_FORBID_INSN	_GL2_PT_U(8) /* Executable frame contains FORBID instruction */
#define GL2_PT_ADOPT_REASON_DMA		_GL2_PT_U(9) /* DMA ADOPT finalize failed (fail_pa=IOMMU, rule_id=subcode, fail_va=pd_states) */
#define GL2_PT_ADOPT_LEVEL_NA		_GL2_PT_U(0xFFFFFFFF)

/* GL2_PT_ADOPT_REASON_DMA subcodes recorded in adopt_fail.rule_id */
#define GL2_DMA_ADOPT_ERR_PD_TOTAL	_GL2_PT_U(1) /* pd_psreg_count out of bounds */
#define GL2_DMA_ADOPT_ERR_PD_BOUNDS	_GL2_PT_U(2) /* entry pd_start/pd_count out of bounds */
#define GL2_DMA_ADOPT_ERR_PD_READ	_GL2_PT_U(3) /* PMGR PS register read failed */
#define GL2_DMA_ADOPT_ERR_PD_NONACTIVE	_GL2_PT_U(4) /* PMGR PS domain CLKGATE or transitional */
#define GL2_DMA_ADOPT_ERR_PD_MIXED	_GL2_PT_U(5) /* Mixed PWRGATE and ACTIVE domains */
#define GL2_DMA_ADOPT_ERR_MON_MAP	_GL2_PT_U(6) /* mon_ttbr0 MMIO map failed */
#define GL2_DMA_ADOPT_ERR_DART_LIVE	_GL2_PT_U(7) /* DART locked/stuck/overflow at ADOPT */
#define GL2_DMA_ADOPT_ERR_SART_SNAP	_GL2_PT_U(8) /* SART boot-entry snapshot/pin failed */
#define GL2_DMA_ADOPT_ERR_UAT_ADOPT	_GL2_PT_U(9) /* GPU UAT reserved-table adopt/scan failed */
#define GL2_DMA_ADOPT_ERR_RESET_VECTOR	_GL2_PT_U(10) /* Sealed CPU reset vector changed (fail_pa=register) */

/* GL2_PT_OP_WRITE_RANGE modes (x5[15:8]) and accumulated return bits (x1) */
#define GL2_PT_RANGE_SET		_GL2_PT_U(0) /* Write first_pte + i * pa_stride */
#define GL2_PT_RANGE_CLEAR		_GL2_PT_U(1) /* Clear slots to 0, return old AF/dirty/DBM */
#define GL2_PT_RANGE_CHPROT		_GL2_PT_U(2) /* Update valid leaves: (old & ~clr) | set */
#define GL2_PT_RANGE_LEVEL_MASK		_GL2_PT_ULL(0x3)
#define GL2_PT_RANGE_MODE_SHIFT		_GL2_PT_U(8)
#define GL2_PT_RANGE_MODE_MASK		(_GL2_PT_ULL(0xFF) << 8)
#define GL2_PT_RANGE_ACC_AF		(_GL2_PT_ULL(1) << 0) /* Old leaf had AF (bit 10) set */
#define GL2_PT_RANGE_ACC_DIRTY		(_GL2_PT_ULL(1) << 1) /* Old leaf was writable/dirty */
#define GL2_PT_RANGE_ACC_DBM		(_GL2_PT_ULL(1) << 2) /* Old leaf had DBM (bit 51) set */
#define GL2_PT_RANGE_ACC_CNT_SHIFT	_GL2_PT_U(32)         /* Bits [63:32]: valid leaves modified */

/* Per-CPU lifecycle state machine */
#define GL2_PT_CPU_NEVER_STARTED	_GL2_PT_U(0) /* Not yet armed since boot */
#define GL2_PT_CPU_ARMED		_GL2_PT_U(1) /* Armed and running under GXF lock */
#define GL2_PT_CPU_PARKED_SLEEP		_GL2_PT_U(2) /* Parked via PREPARE_SLEEP for power-down */
#define GL2_PT_CPU_REARMED		_GL2_PT_U(3) /* Re-armed after wake from deep sleep/offline */

/* GL2_PT_OP_ARM_CPU flags (x1) */
#define GL2_PT_ARM_REARM		(_GL2_PT_ULL(1) << 0) /* Re-arm from PARKED_SLEEP on wake */

/* GL2_PT_OP_PREPARE_SLEEP flags (x1, ABI v1.10) */
#define GL2_PT_SLEEP_F_DISABLE_DCACHE	(_GL2_PT_ULL(1) << 0) /* Clean GL2 stack to PoC and clear SCTLR_EL1.C */
#define GL2_PT_SLEEP_F_ABORT		(_GL2_PT_ULL(1) << 1) /* Abort sleep: PARKED_SLEEP -> REARMED */

/* GL2_PT_OP_ENTER_GUEST_CTX guest VBAR slot selector (in x2 bits [2:1], ABI v1.13) */
#define GL2_PT_MAX_GUEST_VBAR_SLOTS	_GL2_PT_U(4)
#define GL2_PT_ENTER_VBAR_SLOT_SHIFT	_GL2_PT_U(1)
#define GL2_PT_ENTER_VBAR_SLOT_MASK	(_GL2_PT_ULL(0x3) << 1)

/* GL2_PT_OP_LEAVE_GUEST_CTX flags (x1) */
#define GL2_PT_LEAVE_UNPIN_S2		(_GL2_PT_ULL(1) << 0) /* Clear VTTBR_EL2 and unpin active S2 root */
#define GL2_PT_LEAVE_SKIP_HCRX		(_GL2_PT_ULL(1) << 1) /* Skip HCRX_EL2 restore (not written on enter) */

/* GL2_PT_OP_STAGE2_TLBI operations (x3) and flags */
#define GL2_PT_S2_TLBI_VMALLS12		_GL2_PT_ULL(0) /* Invalidate all S1+S2 entries for VMID */
#define GL2_PT_S2_TLBI_IPA		_GL2_PT_ULL(1) /* x4=ipa_op(IPA[55:12]), x5=flags */
#define GL2_PT_S2_TLBI_IPA_RANGE	_GL2_PT_ULL(2) /* x4=start_ipa>>12, x5=count | flags<<32 */
#define GL2_PT_S2_TLBI_IPA_NSH		_GL2_PT_ULL(3) /* Local IPAS2E1 + VMALLE1 (NSH) */
#define GL2_PT_S2_TLBI_CPU_CTX		_GL2_PT_ULL(4) /* Local VMALLE1 + IC IALLU (NSH) */
#define GL2_PT_S2_TLBI_S1E2		_GL2_PT_ULL(5) /* Nested S1E2: x4=va_op, x5=GL2_PT_S1E2_TLBI_* */
#define GL2_PT_S2_TLBI_F_LEAF		(_GL2_PT_ULL(1) << 0) /* Use IPAS2LE1IS (leaf only) */
#define GL2_PT_S2_TLBI_F_SKIP_S1	(_GL2_PT_ULL(1) << 1) /* Skip follow-up guest VMALLE1IS */
#define GL2_PT_S2_TLBI_MAX_PAGES	_GL2_PT_U(512)
#define GL2_PT_S2_TLBI_OP_MASK		_GL2_PT_ULL(0xFF)
#define GL2_PT_S2_TLBI_OP_HAS_VTCR	(_GL2_PT_ULL(1) << 31) /* x3[63:32] carries VTCR_EL2[31:0] (ABI v1.10) */
#define GL2_PT_S2_TLBI_VTCR_SHIFT	_GL2_PT_U(32)

/* Sub-op selectors passed in x5 for GL2_PT_S2_TLBI_S1E2 (OS-neutral) */
#define GL2_PT_S1E2_TLBI_VMALLE1IS	_GL2_PT_ULL(0)
#define GL2_PT_S1E2_TLBI_VAE1IS		_GL2_PT_ULL(1)
#define GL2_PT_S1E2_TLBI_VALE1IS	_GL2_PT_ULL(2)
#define GL2_PT_S1E2_TLBI_ASIDE1IS	_GL2_PT_ULL(3)
#define GL2_PT_S1E2_TLBI_VAAE1IS	_GL2_PT_ULL(4)
#define GL2_PT_S1E2_TLBI_VAALE1IS	_GL2_PT_ULL(5)
#define GL2_PT_S1E2_TLBI_RVAE1IS	_GL2_PT_ULL(6)
#define GL2_PT_S1E2_TLBI_RVALE1IS	_GL2_PT_ULL(7)
#define GL2_PT_S1E2_TLBI_RVAAE1IS	_GL2_PT_ULL(8)
#define GL2_PT_S1E2_TLBI_RVAALE1IS	_GL2_PT_ULL(9)

/* GL2_PT_OP_AT_EXEC operations (struct gl2_pt_at_req.at_op) and flags */
#define GL2_PT_AT_S1E1R			_GL2_PT_U(0)
#define GL2_PT_AT_S1E1W			_GL2_PT_U(1)
#define GL2_PT_AT_S1E0R			_GL2_PT_U(2)
#define GL2_PT_AT_S1E0W			_GL2_PT_U(3)
#define GL2_PT_AT_S1E1RP		_GL2_PT_U(4)
#define GL2_PT_AT_S1E1WP		_GL2_PT_U(5)
#define GL2_PT_AT_S1E1A			_GL2_PT_U(6)
#define GL2_PT_AT_F_PAN			(_GL2_PT_U(1) << 0) /* Guest PSTATE.PAN for S1E1RP/WP */
#define GL2_PT_AT_F_SWITCH_S2		(_GL2_PT_U(1) << 1) /* Temporarily switch VTCR/VTTBR */

/*
 * GL2_PT_OP_PATCH_EXEC flags (x4, ABI v1.11; mutually exclusive modes):
 *   0                      : single inline 32-bit A64 word in x2[31:0], x3 == 1
 *   GL2_PT_PATCH_F_RANGE   : copy x3 (1..64) 32-bit words from RAM PA x2
 *   GL2_PT_PATCH_F_FILL    : fill x3 (1..64) 32-bit words with inline x2[31:0]
 *   GL2_PT_PATCH_F_LITERAL64: single atomic 64-bit literal in x2, x3 == 2,
 *                            8-byte aligned target_va; both 32-bit halves scanned
 */
#define GL2_PT_PATCH_F_RANGE		(_GL2_PT_ULL(1) << 0)
#define GL2_PT_PATCH_F_FILL		(_GL2_PT_ULL(1) << 1)
#define GL2_PT_PATCH_F_LITERAL64	(_GL2_PT_ULL(1) << 2)
#define GL2_PT_PATCH_FLAGS_MASK		(GL2_PT_PATCH_F_RANGE | \
					 GL2_PT_PATCH_F_FILL | \
					 GL2_PT_PATCH_F_LITERAL64)

/*
 * GXF_CONFIG_EL1 (s3_6_c15_c1_2) bits (single-machine M4 observations; see
 * gl2_ptmon_abi.md — not an architectural specification):
 *   bit 0: GXF enabled
 *   bits 1, 2, 4, 6: read back and clearable from GL2; no lock effect observed
 *                    (bit 4 allowed EL2 read of VBAR_GL1)
 *   bit 3: EL2 lock (traps EL2 writes to GXF_ENTER/ABORT/CONFIG; GL2 can clear)
 *   bit 5: sticky lock (same, plus traps later GL2 writes; opt-in only)
 */
#define GL2_GXF_CONFIG_EN		(_GL2_PT_ULL(1) << 0)
#define GL2_GXF_CONFIG_LOCK_EL2		(_GL2_PT_ULL(1) << 3)
#define GL2_GXF_CONFIG_LOCK_STICKY	(_GL2_PT_ULL(1) << 5)

/*
 * SPRR_CONFIG_EL1 (s3_6_c15_c1_0) bits (single-machine M4 observations; see
 * gl2_ptmon_abi.md — not an architectural specification):
 *   bit 0: SPRR enabled
 *   bits 1, 3, 6, 7: read back and clearable; no effect observed on M4
 *   bit 2: sticky lock on SPRR_CONFIG_EL1 itself (subsequent writes fault)
 *   bit 4: ignores EL2 writes to SPRR_PERM_EL0 and traps writes to SPRR_UMASK0
 *   bit 5: ignores EL2 writes to SPRR_PERM_EL1
 *   bits 8..63: did not read back
 */
#define GL2_SPRR_CONFIG_EN		(_GL2_PT_ULL(1) << 0)
#define GL2_SPRR_CONFIG_LOCK_CONFIG	(_GL2_PT_ULL(1) << 2)
#define GL2_SPRR_CONFIG_LOCK_USER_PERM	(_GL2_PT_ULL(1) << 4)
#define GL2_SPRR_CONFIG_LOCK_KERNEL_PERM (_GL2_PT_ULL(1) << 5)
#define GL2_SPRR_CONFIG_EL1_LOCK_MASK	(GL2_SPRR_CONFIG_EN | \
					 GL2_SPRR_CONFIG_LOCK_CONFIG | \
					 GL2_SPRR_CONFIG_LOCK_KERNEL_PERM)
#define GL2_SPRR_CONFIG_ALL_LOCK_MASK	(GL2_SPRR_CONFIG_EL1_LOCK_MASK | \
					 GL2_SPRR_CONFIG_LOCK_USER_PERM)

/*
 * Kernel-only SPRR slots (slots 0..3, 8, 10, 11). These nibbles MUST be zero
 * (EL0:---) in SPRR_PERM_EL0 so neither EL0 nor EL2 can ever access MONITOR,
 * PT, S2_PT, or KERNEL_EXEC frames via user permissions. Slot 9 (AP[2]=1,
 * AP[1]=0, UXN=0, PXN=1, unused in SPRR_PERM_EL1) may be 0x0 (---) or 0x9
 * (EL0 execute-only, zero R/W) for user execute-only mappings.
 */
#define GL2_SPRR_EL0_KERNEL_SLOTS_MASK	_GL2_PT_ULL(0x0000FF0F0000FFFF)
#define GL2_SPRR_EL0_SLOT9_SHIFT	_GL2_PT_U(36)
#define GL2_SPRR_EL0_SLOT9_EXEC_ONLY	_GL2_PT_U(9)

/*
 * Fixed register policy masks (see gl2_ptmon_abi.md for per-bit rationale):
 *   TCR_EL1 mutable  : T0SZ[5:0] (bounded by pinned user root granule/level when EPD0=0) | EPD0[7]
 *   TCR_EL1 set-only : E0PD1[56] (FULL & REGS), HD[40] (REGS only; refused in FULL)
 *   TCR_EL1 clr-only : none (0)
 *   SCTLR_EL1 mutable: EnDB[13] | EnDA[27] | EnIB[30] | EnIA[31] | BT0[35] | BT1[36] |
 *                      TCF0[39:38] | TCF[41:40] | ATA0[42] | DSSBS[44] | EnFPM[50] |
 *                      MSCEn[59] | EnTP2[60] | TIDCP[63]
 *   SCTLR_EL1 set-only: none (0)
 *   SCTLR_EL1 clr-only: SPAN[23] (1->0 enables automatic PAN on exception entry)
 *                       UCT[15] (1->0 traps EL0 reads of CTR_EL0)
 *   HCR_EL2 guest    : MUST_SET = VM[0] | SWIO[1] | TIDCP[20] | E2H[34]
 *                      MUST_CLR = TGE[27]
 *                      (TACR[21] cleared on purpose for guests on this hardware;
 *                       NV, NV1, NV2, DC, AT, TTLB, FMO/IMO/AMO, TSC, RW unconstrained;
 *                       TLB-maintenance TGE=0/VM=0/TIDCP=0 and AT-vEL2 TIDCP=0 exist
 *                       exclusively inside GL2_PT_OP_STAGE2_TLBI and GL2_PT_OP_AT_EXEC)
 */
#define GL2_PT_TCR_MUTABLE_MASK		_GL2_PT_ULL(0x00000000000000BF)
#define GL2_PT_TCR_SET_ONLY_FULL	_GL2_PT_ULL(0x0100000000000000) /* E0PD1[56] */
#define GL2_PT_TCR_SET_ONLY_REGS	_GL2_PT_ULL(0x0100010000000000) /* HD[40] | E0PD1[56] */
#define GL2_PT_TCR_CLR_ONLY_MASK	_GL2_PT_ULL(0x0000000000000000)
#define GL2_PT_SCTLR_MUTABLE_MASK	_GL2_PT_ULL(0x980417D8C8002000)
#define GL2_PT_SCTLR_SET_ONLY_MASK	_GL2_PT_ULL(0x0000000000000000)
#define GL2_PT_SCTLR_CLR_ONLY_MASK	_GL2_PT_ULL(0x0000000000808000) /* UCT[15] | SPAN[23] */
#define GL2_PT_HCR_GUEST_MUST_SET	_GL2_PT_ULL(0x0000000400100003)
#define GL2_PT_HCR_GUEST_MUST_CLR	_GL2_PT_ULL(0x0000000008000000)

/* Standard monitor-private TTBR0 lower-half VA bases (64 GiB aligned under L0[0]) */
#define GL2_PT_MON_PHYS_VA_BASE		_GL2_PT_ULL(0x0000200000000000) /* 32 TiB: linear RAM */
#define GL2_PT_MON_FT_VA_BASE		_GL2_PT_ULL(0x0000400000000000) /* 64 TiB: frame table */
#define GL2_PT_MON_MMIO_VA_BASE		_GL2_PT_ULL(0x0000600000000000) /* 96 TiB: monitor-owned DMA MMIO */
#define GL2_PT_MON_MMIO_SLOTS		_GL2_PT_U(2048)                 /* 1 L3 page = 32 MiB */
#define GL2_PT_MON_MMIO_SIZE		(_GL2_PT_ULL(2048) << 14)       /* 32 MiB */

/* Translation table root domains (TTBR0 vs TTBR1) */
#define GL2_PT_ROOT_USER		_GL2_PT_U(0) /* Lower VA space (TTBR0) */
#define GL2_PT_ROOT_KERNEL		_GL2_PT_U(1) /* Upper VA space (TTBR1) */

/* GL2_PT_OP_SET_LAYOUT flags (x1) */
#define GL2_PT_LAYOUT_USER_LVL_SHIFT	_GL2_PT_U(0)
#define GL2_PT_LAYOUT_USER_LVL_MASK	_GL2_PT_ULL(0x3)
#define GL2_PT_LAYOUT_KERN_LVL_SHIFT	_GL2_PT_U(2)
#define GL2_PT_LAYOUT_KERN_LVL_MASK	(_GL2_PT_ULL(0x3) << 2)
#define GL2_PT_LAYOUT_ASID_IN_TTBR1	(_GL2_PT_ULL(1) << 4) /* OS holds active ASID in TTBR1_EL1 */
#define GL2_PT_LAYOUT_FLAGS_MASK	(GL2_PT_LAYOUT_USER_LVL_MASK | \
					 GL2_PT_LAYOUT_KERN_LVL_MASK | \
					 GL2_PT_LAYOUT_ASID_IN_TTBR1)

/* GL2_PT_OP_ADOPT flags (x2) */
#define GL2_PT_ADOPT_LEVEL_MASK		_GL2_PT_ULL(0x3) /* bits [1:0]: root table level (0..3) */
#define GL2_PT_ADOPT_KERNEL		(_GL2_PT_ULL(1) << 2) /* 0=USER (TTBR0), 1=KERNEL (TTBR1) */
#define GL2_PT_ADOPT_PIN_ROOT		(_GL2_PT_ULL(1) << 3) /* Increment root_pin_cnt on root_pa */
#define GL2_PT_ADOPT_ALLOW_MONITOR_GL	(_GL2_PT_ULL(1) << 4) /* KERNEL only: allow N:-- GL-only MONITOR leaves */

/* GL2_PT_OP_RETYPE flags (x4) */
#define GL2_PT_RETYPE_KERNEL		(_GL2_PT_ULL(1) << 0) /* PT: 0=USER (TTBR0), 1=KERNEL (TTBR1) */
#define GL2_PT_RETYPE_IS_ROOT		(_GL2_PT_ULL(1) << 1) /* Frame may be loaded as a table root */
#define GL2_PT_RETYPE_DART2		(_GL2_PT_ULL(1) << 2) /* DART_PT: 0=DART1 (T8020), 1=DART2 (T8110) */

/* DMA mediation constants (0x0120..0x0124, 0x0140..0x0147) */
#define GL2_PT_MAX_DMA_MMIO		_GL2_PT_U(128)
#define GL2_PT_MAX_DMA_TTBR_PINS	_GL2_PT_U(256)
#define GL2_PT_MAX_DMA_TLBI_PINS	_GL2_PT_U(256)
#define GL2_PT_MAX_DMA_TLBI_PINS_PER_DART _GL2_PT_U(64)
#define GL2_PT_MAX_DMA_NVMMU		_GL2_PT_U(2)
#define GL2_PT_NVMMU_MAX_TAGS		_GL2_PT_U(64)
#define GL2_PT_NVMMU_MAX_PRPS		_GL2_PT_U(2046) /* Fits in one 16 KiB shadow PRP page */
#define GL2_PT_UAT_MAX_CTX		_GL2_PT_U(64)
#define GL2_PT_UAT_MAX_REGIONS		_GL2_PT_U(4)
#define GL2_PT_MAX_DMA_UAT_MMIO		_GL2_PT_U(64)
#define GL2_PT_MAX_DMA_UAT_FW_MEM	_GL2_PT_U(16)
#define GL2_PT_UAT_MAX_TLBI_PINS	_GL2_PT_U(256)
#define GL2_PT_UAT_MAX_OWNED_SLOTS	_GL2_PT_U(1024)

/* GL2_PT_OP_RETYPE(GL2_PT_FRAME_GPU_UAT_PT) flags (x4) */
#define GL2_PT_UAT_RETYPE_F_CLEAN_POC	(_GL2_PT_ULL(1) << 3) /* Clean zeroed page to PoC */

/* GL2_PT_OP_GPU_UAT_REGISTER roles (x3) and flags (x4) */
#define GL2_PT_UAT_ROLE_TTBAT		_GL2_PT_U(0) /* 16 KiB TTBAT page (64 ctx x 16 B) */
#define GL2_PT_UAT_ROLE_FW_ROOT		_GL2_PT_U(1) /* Firmware pagetables range (page 0 = L1 root) */
#define GL2_PT_UAT_ROLE_RES_TABLE	_GL2_PT_U(2) /* Reserved L2 table beneath kernel address range */
#define GL2_PT_UAT_REG_F_CLEAN_POC	(_GL2_PT_ULL(1) << 0) /* Non-coherent GPU: clean writes to PoC */
#define GL2_PT_UAT_REG_OAS_SHIFT	_GL2_PT_U(8)          /* Optional OAS bits [15:8] (36..48; 0=42) */
#define GL2_PT_UAT_REG_OAS_MASK		(_GL2_PT_ULL(0xFF) << 8)
#define GL2_PT_UAT_REG_SEC_ROOT_SHIFT	_GL2_PT_U(16)         /* Optional FW_ROOT secondary L1 root page index [23:16] */
#define GL2_PT_UAT_REG_SEC_ROOT_MASK	(_GL2_PT_ULL(0xFF) << 16)
#define GL2_PT_UAT_REG_FLAGS_MASK	(GL2_PT_UAT_REG_F_CLEAN_POC | \
					 GL2_PT_UAT_REG_OAS_MASK | \
					 GL2_PT_UAT_REG_SEC_ROOT_MASK)

/* GL2_PT_OP_GPU_UAT_SET_TTB / WRITE_ENTRY / WRITE_RANGE flags */
#define GL2_PT_UAT_LEVEL_MASK		_GL2_PT_ULL(0x3)      /* 0=L3 leaf, 1=L2 branch, 2=L1 root */
#define GL2_PT_UAT_PTE_F_MMIO		(_GL2_PT_ULL(1) << 2) /* Leaf may map non-sensitive MMIO */
#define GL2_PT_UAT_PTE_F_CLEAN_POC	(_GL2_PT_ULL(1) << 3) /* Clean written entry/range to PoC */
#define GL2_PT_UAT_ENTRY_FLAGS_MASK	(GL2_PT_UAT_LEVEL_MASK | \
					 GL2_PT_UAT_PTE_F_MMIO | \
					 GL2_PT_UAT_PTE_F_CLEAN_POC)
#define GL2_PT_UAT_TTB_FLAGS_MASK	GL2_PT_UAT_PTE_F_CLEAN_POC

/* GL2_PT_OP_GPU_UAT_WRITE_RANGE modes (in bits [33:32] of x2) */
#define GL2_PT_UAT_RANGE_SET		_GL2_PT_U(0) /* Write arg2 + i * arg3 (pa_step=0 or 16K) */
#define GL2_PT_UAT_RANGE_CLEAR		_GL2_PT_U(1) /* Clear leaf slots to 0 */
#define GL2_PT_UAT_RANGE_REPROT		_GL2_PT_U(2) /* Update prot bits: (old & ~arg2) | arg3 */
#define GL2_PT_UAT_RANGE_MODE_MASK	_GL2_PT_ULL(0x3)
#define GL2_PT_UAT_RANGE_FLAGS_MASK	(GL2_PT_UAT_RANGE_MODE_MASK | \
					 GL2_PT_UAT_PTE_F_MMIO | \
					 GL2_PT_UAT_PTE_F_CLEAN_POC)

/* GL2_PT_OP_GPU_UAT_TLBI ops (x1[7:0]) */
#define GL2_PT_UAT_TLBI_ALL		_GL2_PT_U(0) /* dsb sy; tlbi vmalle1os; dsb sy; drain all pins */
#define GL2_PT_UAT_TLBI_ASID		_GL2_PT_U(1) /* dsb sy; tlbi aside1os, asid<<48; dsb sy */
#define GL2_PT_UAT_TLBI_INVAL_RESERVED	_GL2_PT_U(2) /* dc civac registered FW/RES tables & rescan */

/*
 * RETYPE returning -EBUSY reports why in x1 (diagnostic, best effort):
 * [15:0] frame reference count, [23:16] frame type, flag bits below,
 * [47:32] queued GPU releases, [63:48] queued DART releases.
 */
#define GL2_PT_BUSY_CAUSE_SART		(_GL2_PT_ULL(1) << 24)
#define GL2_PT_BUSY_CAUSE_GPU_FW_MEM	(_GL2_PT_ULL(1) << 25)
#define GL2_PT_BUSY_CAUSE_GPU_QUEUED	(_GL2_PT_ULL(1) << 26)
#define GL2_PT_BUSY_CAUSE_DART_QUEUED	(_GL2_PT_ULL(1) << 27)

/* GL2_PT_OP_RETYPE(GL2_PT_FRAME_NVMMU_TCB) role selector in pt_level (x3) */
#define GL2_PT_NVMMU_ROLE_TCB		_GL2_PT_U(0) /* 64 x 128 B TCB table page */
#define GL2_PT_NVMMU_ROLE_PRP		_GL2_PT_U(1) /* 16 KiB shadow PRP list page */

/* GL2_PT_OP_NVMMU_REGISTER_MMIO flags (x3) */
#define GL2_PT_NVMMU_MMIO_F_SECURE_LSQ	(_GL2_PT_ULL(1) << 0) /* SECURE_LINEAR_SQ_CTRL (+0x13c) */
#define GL2_PT_NVMMU_MMIO_F_WRITEQ_32	(_GL2_PT_ULL(1) << 1) /* Program 64-bit TCB_BASE as lo/hi 32-bit writes */
#define GL2_PT_NVMMU_MMIO_FLAGS_MASK	(GL2_PT_NVMMU_MMIO_F_SECURE_LSQ | \
					 GL2_PT_NVMMU_MMIO_F_WRITEQ_32)

/* GL2_PT_OP_NVMMU_CONFIG_QUEUE / SET_TCB / INVAL_TCB queue IDs and flags */
#define GL2_PT_NVMMU_Q_ASQ		_GL2_PT_U(0)
#define GL2_PT_NVMMU_Q_IOSQ		_GL2_PT_U(1)
#define GL2_PT_NVMMU_CFG_F_ENABLE_LSQ	(_GL2_PT_ULL(1) << 0) /* Enable SECURE_LINEAR_SQ_CTRL (+0x13c) */
#define GL2_PT_NVMMU_CFG_F_LSQ_ONLY	(_GL2_PT_ULL(1) << 1) /* Write SECURE_LINEAR_SQ_CTRL only (skip TCB_BASE) */
#define GL2_PT_NVMMU_CFG_FLAGS_MASK	(GL2_PT_NVMMU_CFG_F_ENABLE_LSQ | \
					 GL2_PT_NVMMU_CFG_F_LSQ_ONLY)
#define GL2_PT_NVMMU_RESET_F_STOPPED	(_GL2_PT_ULL(1) << 0) /* Allow releasing stale TCBs after verified CC/CSTS stop */
#define GL2_PT_NVMMU_RESET_FLAGS_MASK	GL2_PT_NVMMU_RESET_F_STOPPED

/* GL2_PT_OP_DART_REGISTER_MMIO flags (x3) */
#define GL2_PT_DART_MMIO_F_T8110	(_GL2_PT_ULL(1) << 0) /* T8110 MMIO layout (else T8020/T6000) */
#define GL2_PT_DART_MMIO_F_DART2_FMT	(_GL2_PT_ULL(1) << 1) /* DART2 PTE format (e.g. T6000 or T8110) */
#define GL2_PT_DART_MMIO_F_T8020_USB4	(_GL2_PT_ULL(1) << 2) /* 64-stream T8020 USB4 MMIO layout */
#define GL2_PT_DART_MMIO_FLAGS_MASK	(GL2_PT_DART_MMIO_F_T8110 | \
					 GL2_PT_DART_MMIO_F_DART2_FMT | \
					 GL2_PT_DART_MMIO_F_T8020_USB4)

/* GL2_PT_OP_SART_REGISTER_MMIO flags (x3) */
#define GL2_PT_SART_MMIO_F_V2		(_GL2_PT_ULL(1) << 0) /* SARTv2 (24-bit size in CONFIG) */
#define GL2_PT_SART_MMIO_F_V3		(_GL2_PT_ULL(1) << 1) /* SARTv3 (PADDR@0x40, SIZE@0x80) */
#define GL2_PT_SART_MMIO_F_V4		(_GL2_PT_ULL(1) << 2) /* SARTv4 (PADDR@0x60, SIZE@0xc0) */
#define GL2_PT_SART_MMIO_FLAGS_MASK	(GL2_PT_SART_MMIO_F_V2 | \
					 GL2_PT_SART_MMIO_F_V3 | \
					 GL2_PT_SART_MMIO_F_V4)

/* GL2_PT_OP_DART_WRITE_ENTRY / CMPXCHG_ENTRY / WRITE_RANGE flags */
#define GL2_PT_DART_LEVEL_MASK		_GL2_PT_ULL(0x3)      /* bits [1:0]: level (1=L1 root, 2=L2, 3=leaf) */
#define GL2_PT_DART_PTE_F_MMIO		(_GL2_PT_ULL(1) << 8) /* Leaf may map non-sensitive MMIO outside RAM */
#define GL2_PT_DART_ENTRY_FLAGS_MASK	(GL2_PT_DART_LEVEL_MASK | GL2_PT_DART_PTE_F_MMIO)

/* GL2_PT_OP_DART_WRITE_RANGE modes (x5[7:0]) */
#define GL2_PT_DART_RANGE_SET		_GL2_PT_U(0) /* Write first_pte + i * pa_step */
#define GL2_PT_DART_RANGE_CLEAR		_GL2_PT_U(1) /* Clear leaf slots to 0 */
#define GL2_PT_DART_RANGE_MODE_MASK	_GL2_PT_ULL(0xFF)
#define GL2_PT_DART_RANGE_FLAGS_MASK	(GL2_PT_DART_RANGE_MODE_MASK | GL2_PT_DART_PTE_F_MMIO)

#ifndef __ASSEMBLER__

#include <stdint.h>

/*
 * One element of the physical array passed to GL2_PT_OP_WRITE_BATCH.
 * Layout is fixed across ABI v1.x (24 bytes, naturally aligned).
 */
struct gl2_pt_batch_entry {
	uint64_t table_pa;
	uint64_t new_pte;
	uint32_t index;
	uint32_t expected_level;
};

/*
 * Per-CPU start/wake request passed by physical address to GL2_PT_OP_SET_CPU_START.
 * Layout is fixed across ABI v1.x (64 bytes, naturally aligned).
 *
 * The bootloader reset vector arms and locks GXF on the waking/starting CPU,
 * installs these monitor-validated register values, turns the MMU on with
 * kernel_root_pa, and enters the kernel at entry_va (which must translate in
 * kernel_root_pa to a GL2_PT_FRAME_KERNEL_EXEC frame with k_exec permission)
 * with x0 = context_arg.
 */
struct gl2_pt_cpu_start_req {
	uint64_t kernel_root_pa;
	uint64_t tcr_el1;
	uint64_t mair_el1;
	uint64_t sctlr_el1;
	uint64_t vbar_el1;
	uint64_t entry_va;
	uint64_t context_arg;
	uint64_t flags;
};

/*
 * Mediated AT instruction request passed by physical address to GL2_PT_OP_AT_EXEC.
 * Layout is fixed across ABI v1.x (64 bytes, naturally aligned).
 * Runs wholly inside GL2 (no guest instructions execute), restoring host HCR_EL2
 * and any switched Stage-2 context before returning PAR_EL1 in x1.
 */
struct gl2_pt_at_req {
	uint64_t s2_root_pa;
	uint64_t vttbr_meta;
	uint64_t vtcr_el2;
	uint64_t hcr_el2;
	uint64_t vaddr;
	uint32_t at_op;
	uint32_t flags;
	uint64_t reserved[2];
};

/*
 * ANS2 NVMMU TCB template passed by physical address to GL2_PT_OP_NVMMU_SET_TCB.
 * Layout matches hardware struct apple_nvmmu_tcb (128 bytes, naturally aligned).
 */
struct gl2_pt_nvmmu_tcb_req {
	uint8_t opcode;
	uint8_t dma_flags;
	uint8_t command_id;
	uint8_t unk0;
	uint16_t length;
	uint8_t unk1[18];
	uint64_t prp1;
	uint64_t prp2;
	uint8_t unk2[16];
	uint8_t aes_iv[8];
	uint8_t aes_key[64];
};

/*
 * Boot-time physical geometry published by the bootloader into monitor-private
 * STATE before handing off to the OS.
 */
struct gl2_pt_boot_info {
	uint64_t ram_base;
	uint64_t ram_size;
	uint64_t carveout_pa;
	uint64_t carveout_size;
	uint64_t frame_table_pa;
	uint64_t frame_table_size;
	uint64_t frame_count;
	uint32_t user_root_level;
	uint32_t kernel_root_level;
	uint64_t mon_ttbr0_pa;       /* L0 root of monitor-owned private TTBR0 tables */
	uint64_t mon_ttbr0_size;     /* Total bytes of monitor TTBR0 table pages */
	uint64_t mon_phys_va_base;   /* Lower-half VA mapping ram_base inside mon_ttbr0 */
	uint64_t mon_ft_va_base;     /* Lower-half VA mapping frame_table_pa inside mon_ttbr0 */
	uint32_t mon_asid;           /* Reserved 16-bit ASID for mon_ttbr0 (never OS-assigned) */
	uint32_t mode;               /* GL2_PT_MODE_OFF / REGS / FULL (0=FULL if ft!=0 else OFF) */
	uint64_t mon_hib_ttbr1_pa;   /* 4 x 16 KiB monitor-only TTBR1 scratch tables for hib copy */
	uint64_t hmac_mmio_pa;       /* Monitor-private hardware HMAC MMIO page PA (0 if absent) */
};

/*
 * Per-CPU call counters and last-refusal diagnostics published inside the
 * monitor's RO_VIEW carveout at offset GL2_PT_DIAG_RO_OFF (G:RW, N:RO).
 * Also readable via GL2_PT_OP_GET_STATS and GL2_PT_OP_GET_LAST_ERR.
 */
struct gl2_pt_cpu_diag {
	uint64_t op_counts[GL2_PT_DIAG_OP_SLOTS]; /* Per-opcode count for 0x0100..0x011F */
	int64_t last_err;                         /* Last negative GL2_PT_ERR_* (0 if none) */
	uint64_t last_err_op;                     /* Opcode of last refused call */
	uint64_t last_err_arg0;                   /* x1 of last refused call */
	uint64_t last_err_arg1;                   /* x2 of last refused call */
	uint64_t last_err_seq;                    /* Monotonic refusal count on this CPU */
	uint64_t total_calls;                     /* Total 0x0100..0x01FF calls on this CPU */
	uint64_t last_op_entered;                 /* Entry breadcrumb: (seq << 16) | (op & 0xFFFF) */
	uint64_t last_op_completed;               /* Exit breadcrumb:  (seq << 16) | (op & 0xFFFF) */
};

struct gl2_pt_cpu_reset_diag {
	uint64_t status; /* GL2_PT_RESET_ST_* | (reason << 8) | (detail << 16) */
	uint64_t mpidr;  /* Hardware MPIDR_EL1 of the core occupying this slot */
};

/*
 * Structured last-ADOPT-refusal diagnostic (64 bytes, naturally aligned).
 * Appended to gl2_pt_diag_view at offset GL2_PT_DIAG_ADOPT_OFF (10816) in
 * ABI v1.12 so all v1.8..v1.11 offsets remain unchanged.
 */
struct gl2_pt_adopt_diag {
	uint64_t seq;      /* +0x00: Monotonic ADOPT refusal sequence (0 if none) */
	int64_t err;       /* +0x08: Returned negative GL2_PT_ERR_* (0 if none) */
	uint64_t fail_pa;  /* +0x10: Failing PA (exact insn PA on FORBID_INSN) */
	uint64_t fail_va;  /* +0x18: Mapped VA if known (exact insn VA on FORBID_INSN), else 0 */
	uint64_t pte;      /* +0x20: Offending PTE or table descriptor (0 if N/A) */
	uint32_t rule_id;  /* +0x28: GL2_IR_* scanner rule ID on FORBID_INSN, else 0 */
	uint32_t insn;     /* +0x2C: Offending 32-bit A64 word on FORBID_INSN, else 0 */
	uint32_t reason;   /* +0x30: GL2_PT_ADOPT_REASON_* */
	uint32_t level;    /* +0x34: Table level (0..3, or GL2_PT_ADOPT_LEVEL_NA) */
	uint64_t reserved; /* +0x38: Reserved (0), pads struct to 64 bytes */
};

/* GPU UAT firmware-table scan refusal reason codes */
#define GL2_PT_UAT_SCAN_ERR_NONE		_GL2_PT_U(0)
#define GL2_PT_UAT_SCAN_ERR_BAD_DESC		_GL2_PT_U(1)  /* non-zero invalid or block descriptor */
#define GL2_PT_UAT_SCAN_ERR_BAD_HI_BITS		_GL2_PT_U(2)  /* bits set above OAS width ([51:oas]) */
#define GL2_PT_UAT_SCAN_ERR_CHILD_NOT_RAM	_GL2_PT_U(3)  /* child table PA outside RAM */
#define GL2_PT_UAT_SCAN_ERR_ROOT_CYCLE		_GL2_PT_U(4)  /* child table points to a FW root page */
#define GL2_PT_UAT_SCAN_ERR_CHILD_TYPE		_GL2_PT_U(5)  /* child table frame is not GPU_UAT_PT */
#define GL2_PT_UAT_SCAN_ERR_CHILD_UNRES		_GL2_PT_U(6)  /* child table not reserved (during ADOPT) */
#define GL2_PT_UAT_SCAN_ERR_CHILD_LEVEL		_GL2_PT_U(7)  /* child table has wrong level */
#define GL2_PT_UAT_SCAN_ERR_CHILD_UNREF		_GL2_PT_U(8)  /* kernel-made child table has ref_cnt == 0 */
#define GL2_PT_UAT_SCAN_ERR_ROLE_CONFLICT	_GL2_PT_U(9)  /* FW_ROOT page used as both L2 and L3 */
#define GL2_PT_UAT_SCAN_ERR_LEAF_NOT_ORD	_GL2_PT_U(10) /* RAM leaf target not ORDINARY */
#define GL2_PT_UAT_SCAN_ERR_LEAF_FROZEN		_GL2_PT_U(11) /* RAM leaf target frame is frozen */
#define GL2_PT_UAT_SCAN_ERR_LEAF_MMIO		_GL2_PT_U(12) /* MMIO leaf target not in allowlist */
#define GL2_PT_UAT_SCAN_ERR_SEC_ROOT		_GL2_PT_U(13) /* secondary root offset out of bounds */
#define GL2_PT_UAT_SCAN_ERR_LEAF_NOT_FW_MEM	_GL2_PT_U(14) /* RAM leaf target outside GPU FW regions */
#define GL2_PT_UAT_SCAN_ERR_CHILD_UNOWNED	_GL2_PT_U(15) /* non-reserved child is not the one the monitor linked */
#define GL2_PT_UAT_SCAN_ERR_COUNT		_GL2_PT_U(16)
#define GL2_PT_UAT_SCAN_LOG_MAX			_GL2_PT_U(8)

#define GL2_PT_UAT_SCAN_F_IN_ADOPT		(_GL2_PT_U(1) << 0)
#define GL2_PT_UAT_SCAN_F_SEC_ROOT		(_GL2_PT_U(1) << 1)
#define GL2_PT_UAT_SCAN_F_FROZEN		(_GL2_PT_U(1) << 2)
#define GL2_PT_UAT_SCAN_F_TGT_LVL_SHIFT		_GL2_PT_U(4)
#define GL2_PT_UAT_SCAN_F_TGT_LVL_MASK		_GL2_PT_U(0x30)

/*
 * Structured last GPU UAT firmware-table scan refusal (48 bytes, aligned).
 * Appended to gl2_pt_diag_view at offset GL2_PT_DIAG_UAT_SCAN_OFF (10880).
 */
struct gl2_pt_uat_scan_diag {
	uint64_t seq;         /* +0x00: Monotonic refusal sequence (0 if none) */
	uint64_t pte;         /* +0x08: Raw offending descriptor */
	uint64_t target_pa;   /* +0x10: Extracted child/leaf PA (0 if N/A) */
	uint64_t table_pa;    /* +0x18: Physical address of scanned table page */
	uint16_t entry_idx;   /* +0x20: Entry index inside table page (0..2047) */
	uint8_t  region_role; /* +0x22: GL2_PT_UAT_ROLE_* */
	uint8_t  page_idx;    /* +0x23: Page index inside region (0..63) */
	uint8_t  level;       /* +0x24: Table level (2=L1 root, 1=L2, 0=L3) */
	uint8_t  reason;      /* +0x25: GL2_PT_UAT_SCAN_ERR_* */
	uint8_t  target_type; /* +0x26: GL2_PT_FRAME_* (0xFF if N/A) */
	uint8_t  flags;       /* +0x27: GL2_PT_UAT_SCAN_F_* */
	uint64_t reserved;    /* +0x28: Reserved (0), pads struct to 48 bytes */
};

/*
 * Single recorded entry inside gl2_pt_uat_scan_log (32 bytes, aligned).
 */
struct gl2_pt_uat_scan_entry {
	uint64_t pte;         /* +0x00: Raw offending descriptor */
	uint64_t target_pa;   /* +0x08: Extracted child/leaf PA (0 if N/A) */
	uint64_t table_pa;    /* +0x10: Physical address of scanned table page */
	uint16_t entry_idx;   /* +0x18: Entry index inside table page (0..2047) */
	uint8_t  region_role; /* +0x1A: GL2_PT_UAT_ROLE_* */
	uint8_t  page_idx;    /* +0x1B: Page index inside region (0..63) */
	uint8_t  level;       /* +0x1C: Table level (2=L1 root, 1=L2, 0=L3) */
	uint8_t  reason;      /* +0x1D: GL2_PT_UAT_SCAN_ERR_* */
	uint8_t  target_type; /* +0x1E: GL2_PT_FRAME_* (0xFF if N/A) */
	uint8_t  flags;       /* +0x1F: GL2_PT_UAT_SCAN_F_* */
};

/*
 * Multi-failure summary for the last failed GPU UAT firmware-table scan
 * (336 bytes, aligned). Appended at GL2_PT_DIAG_UAT_SCAN_LOG_OFF (10928).
 */
struct gl2_pt_uat_scan_log {
	uint64_t seq;                                      /* +0x00: Matches uat_scan_fail.seq */
	uint32_t total_count;                              /* +0x08: Total refusals in scan */
	uint32_t recorded;                                 /* +0x0C: Valid entries[] (0..8) */
	uint32_t reason_counts[GL2_PT_UAT_SCAN_ERR_COUNT]; /* +0x10: Per-reason refusal counts */
	struct gl2_pt_uat_scan_entry entries[GL2_PT_UAT_SCAN_LOG_MAX]; /* +0x50: Distinct entries */
};

struct gl2_pt_diag_view {
	uint32_t magic;              /* GL2_PT_DIAG_MAGIC ("GL2D") */
	uint32_t abi_version;        /* GL2_PT_ABI_VERSION */
	uint32_t mode;               /* GL2_PT_MODE_OFF / REGS / FULL */
	uint32_t max_cpus;           /* GL2_PT_MAX_CPUS (32) */
	uint32_t op_slots;           /* GL2_PT_DIAG_OP_SLOTS (32) */
	uint32_t cpu_stride;         /* sizeof(struct gl2_pt_cpu_diag) (320) */
	uint64_t reserved[5];        /* Pad header to 64 bytes */
	struct gl2_pt_cpu_diag cpus[GL2_PT_MAX_CPUS];
	struct gl2_pt_cpu_reset_diag cpu_reset[GL2_PT_MAX_CPUS]; /* +10304 (0x2840), ABI v1.8 */
	struct gl2_pt_adopt_diag adopt_fail;                     /* +10816 (0x2A40), ABI v1.12 */
	struct gl2_pt_uat_scan_diag uat_scan_fail;               /* +10880 (0x2A80) */
	struct gl2_pt_uat_scan_log uat_scan_log;                 /* +10928 (0x2AB0) */
};

/*
 * Hardware-abort / unexpected-exception crash record in RO_VIEW at offset
 * GL2_PT_CRASH_RO_OFF (128 bytes, naturally aligned). Written by gl2_ftpm_abort
 * before stack unwind or panic-entry redirection.
 */
struct gl2_pt_crash_record {
	uint32_t magic;         /* +0x00: GL2_PT_CRASH_MAGIC ("GL2C"), 0 if no abort */
	uint32_t version;       /* +0x04: GL2_PT_CRASH_VERSION (1) */
	uint64_t seq;           /* +0x08: Monotonic abort sequence (1, 2, ...) */
	uint32_t cpu_slot;      /* +0x10: 0..31 if sp inside STACKS, else 0xFFFFFFFF */
	uint32_t check_failed;  /* +0x14: GL2_PT_ABORT_* classification */
	uint32_t vector_slot;   /* +0x18: 0..15 (VBAR_GL1), 0x10 (GXF_ABORT_EL1), 0x11 (reset) */
	uint32_t flags;         /* +0x1C: GL2_PT_CRASH_F_* bitmask */
	uint64_t op;            /* +0x20: In-flight op (intact frame) or x0 at abort */
	uint64_t arg0;          /* +0x28: In-flight arg0 (intact frame) or x1 at abort */
	uint64_t arg1;          /* +0x30: In-flight arg1 (intact frame) or x2 at abort */
	uint64_t esr_gl1;       /* +0x38: ESR_GL1 at abort entry */
	uint64_t elr_gl1;       /* +0x40: ELR_GL1 at abort entry */
	uint64_t far_gl1;       /* +0x48: FAR_GL1 at abort entry */
	uint64_t spsr_gl1;      /* +0x50: SPSR_GL1 at abort entry */
	uint64_t aspsr_gl1;     /* +0x58: ASPSR_GL1 at abort entry */
	uint64_t sp_at_abort;   /* +0x60: SP_GL2 at abort entry */
	uint64_t orig_elr_gl1;  /* +0x68: Caller ELR_GL1 from live frame (0 if none) */
	uint64_t orig_spsr_gl1; /* +0x70: Caller SPSR_GL1 from live frame (0 if none) */
	uint64_t tcr_at_abort;  /* +0x78: TCR_EL1 at abort entry */
};

/*
 * Sealed boot-time DART/SART DMA inventory published read-only in RO_VIEW
 * (G:RW, N:RO) at offset GL2_PT_DMA_INV_RO_OFF (discoverable via
 * GL2_PT_CAP_DMA_INV_RO_OFF / GL2_PT_CAP_DMA_INV_RO_SIZE). Entry state/reason
 * fields are updated in place when a claim succeeds or discovers a locked DART.
 */
#define GL2_PT_DMA_INV_MAGIC		_GL2_PT_U(0x474c3249) /* "GL2I" */
#define GL2_PT_DMA_INV_VERSION		_GL2_PT_U(2)
#define GL2_PT_DMA_INV_RO_OFF		_GL2_PT_U(0xC000)     /* Sub-offset inside 64 KiB RO_VIEW */
#define GL2_PT_DMA_INV_MAX_ENTRIES	_GL2_PT_U(128)
#define GL2_PT_DMA_INV_RO_SIZE		_GL2_PT_U(3088)       /* 16 + 128 * 24 */

#define GL2_DMA_INV_KIND_NONE		_GL2_PT_U(0)
#define GL2_DMA_INV_KIND_DART		_GL2_PT_U(1)
#define GL2_DMA_INV_KIND_SART		_GL2_PT_U(2)
#define GL2_DMA_INV_KIND_NVMMU		_GL2_PT_U(3)
#define GL2_DMA_INV_KIND_CPU_RESET	_GL2_PT_U(4)
#define GL2_DMA_INV_KIND_SEP_MBOX	_GL2_PT_U(5)

#define GL2_DMA_INV_S_SCANNING		(_GL2_PT_U(1) << 0)
#define GL2_DMA_INV_S_READY		(_GL2_PT_U(1) << 1)
#define GL2_DMA_INV_S_UNMEDIATED	(_GL2_PT_U(1) << 2)
#define GL2_DMA_INV_S_HAS_CTC		(_GL2_PT_U(1) << 3)
#define GL2_DMA_INV_S_BOOT_INV		(_GL2_PT_U(1) << 4)
#define GL2_DMA_INV_S_MON_MAPPED	(_GL2_PT_U(1) << 5)
#define GL2_DMA_INV_S_SART_SNAP		(_GL2_PT_U(1) << 6)
#define GL2_DMA_INV_S_PROBED		(_GL2_PT_U(1) << 7) /* Probed unlocked at install/handoff */
#define GL2_DMA_INV_S_DEFER_USB		(_GL2_PT_U(1) << 8) /* Deferred USB DART, decided at ADOPT */
#define GL2_DMA_INV_S_ADOPTED		(_GL2_PT_U(1) << 9) /* Processed by ADOPT finalize */
#define GL2_DMA_INV_S_FAULTED		(_GL2_PT_U(1) << 10) /* Latched faulted after TTBR mismatch */
#define GL2_DMA_INV_S_RO_ONLY		(_GL2_PT_U(1) << 11) /* Sealed read-only (disabled; never claimed) */

#define GL2_DMA_INV_REASON_MEDIATED		_GL2_PT_U(0)  /* Clean at install (or SART) */
#define GL2_DMA_INV_REASON_MEDIATED_QUIESCED	_GL2_PT_U(1)  /* Unlocked; stale state quiesced */
#define GL2_DMA_INV_REASON_UNMED_COMPAT		_GL2_PT_U(2)  /* Unsupported/display/Gen3 compat */
#define GL2_DMA_INV_REASON_UNMED_GEOMETRY	_GL2_PT_U(3)  /* Undersized (<16 KiB) or unaligned */
#define GL2_DMA_INV_REASON_UNMED_DT_PROP	_GL2_PT_U(4)  /* bypass/retain/managed/clk-prot prop */
#define GL2_DMA_INV_REASON_UNMED_CONSUMER	_GL2_PT_U(5)  /* display/DCP/SEP/MTP/rtkit consumer */
#define GL2_DMA_INV_REASON_UNMED_LOCKED		_GL2_PT_U(6)  /* Hardware-locked at loader probe */
#define GL2_DMA_INV_REASON_UNMED_LIVE_USB	_GL2_PT_U(7)  /* Active USB translation at install */
#define GL2_DMA_INV_REASON_UNMED_POWER_FAIL	_GL2_PT_U(8)  /* Power domain missing/protected/fail */
#define GL2_DMA_INV_REASON_UNMED_FAULT		_GL2_PT_U(9)  /* Guarded MMIO fault or stuck quiesce */
#define GL2_DMA_INV_REASON_UNMED_LOCKED_CLAIM	_GL2_PT_U(10) /* Hardware-locked discovered at claim */
#define GL2_DMA_INV_REASON_RO_SEALED		_GL2_PT_U(11) /* Disabled range sealed read-only */
#define GL2_DMA_INV_REASON_UNMED_MISSING_OAS	_GL2_PT_U(12) /* GPU node missing apple,uat-oas */
#define GL2_DMA_INV_REASON_RESET_VECTOR		_GL2_PT_U(13) /* CPU reset-vector register sealed read-only */
#define GL2_DMA_INV_REASON_SEP_MBOX		_GL2_PT_U(14) /* SEP ASC mailbox TX/RX mediated via SEP_MBOX_SEND/RECV */

#define GL2_DMA_PROBE_F_DID_POWER	(_GL2_PT_U(1) << 0) /* Powered on PD(s) at install probe */
#define GL2_DMA_PROBE_F_DEFERRED	(_GL2_PT_U(1) << 1) /* USB DART deferred at install */
#define GL2_DMA_PROBE_F_ADOPT_RAN	(_GL2_PT_U(1) << 2) /* ADOPT evaluated the deferred DART */
#define GL2_DMA_PROBE_F_ADOPT_PROMOTED	(_GL2_PT_U(1) << 3) /* Promoted to mediated at ADOPT */
#define GL2_DMA_PROBE_F_ADOPT_GATED	(_GL2_PT_U(1) << 4) /* Promoted while power-gated, untouched */
#define GL2_DMA_PROBE_F_USB_RETAINED	(_GL2_PT_U(1) << 5) /* usb_iodev_shutdown() kept controller(s) */
#define GL2_DMA_PROBE_F_ADOPT_SAW_TCR	(_GL2_PT_U(1) << 6) /* ADOPT saw active TCR translate */
#define GL2_DMA_PROBE_F_ADOPT_SAW_TTBR	(_GL2_PT_U(1) << 7) /* ADOPT saw valid TTBR */
#define GL2_DMA_PRE_PS_NONE		_GL2_PT_U(0x0F)     /* No PDs recorded/probed (min>max sentinel) */

struct gl2_pt_dma_inv_entry {
	uint64_t pa_base;    /* +0x00: Physical base of reg[0] window */
	uint32_t size;       /* +0x08: Byte size of reg[0] window */
	uint16_t kind;       /* +0x0C: GL2_DMA_INV_KIND_* */
	uint16_t flags;      /* +0x0E: GL2_PT_DART_MMIO_F_* or GL2_PT_SART_MMIO_F_* */
	uint16_t state;      /* +0x10: Live state snapshot (GL2_DMA_INV_S_*) */
	uint16_t tun_count;  /* +0x12: Loader-verified tunable entries for this DART */
	uint8_t reason;      /* +0x14: GL2_DMA_INV_REASON_* */
	uint8_t probe_flags; /* +0x15: GL2_DMA_PROBE_F_* loader probe decision bits */
	uint8_t pre_ps;      /* +0x16: Pre-probe PMGR ACTUAL min[3:0]|max[7:4], 0x0F if none */
	uint8_t pd_count;    /* +0x17: Number of PMGR power-domains recorded */
};

struct gl2_pt_dma_inv_view {
	uint32_t magic;            /* +0x00: GL2_PT_DMA_INV_MAGIC ("GL2I") */
	uint32_t version;          /* +0x04: GL2_PT_DMA_INV_VERSION (2) */
	uint32_t count;            /* +0x08: Number of valid entries (<= 128) */
	uint16_t tunable_total;    /* +0x0C: Total loader-verified tunables */
	uint8_t tunable_overflow;  /* +0x0E: Non-zero if tunable table overflowed */
	uint8_t pad;               /* +0x0F: Reserved (0) */
	struct gl2_pt_dma_inv_entry entries[GL2_PT_DMA_INV_MAX_ENTRIES]; /* +0x10 */
};

/*
 * Sealed merged non-RAM DART leaf allowlist published read-only in RO_VIEW
 * (G:RW, N:RO) at offset GL2_PT_DMA_LEAF_RO_OFF (discoverable via
 * GL2_PT_CAP_DMA_LEAF_RO_OFF / GL2_PT_CAP_DMA_LEAF_RO_SIZE).
 */
#define GL2_PT_DMA_LEAF_MAGIC		_GL2_PT_U(0x474c324c) /* "GL2L" */
#define GL2_PT_DMA_LEAF_VERSION		_GL2_PT_U(1)
#define GL2_PT_DMA_LEAF_RO_OFF		_GL2_PT_U(0xD000)     /* Sub-offset inside 64 KiB RO_VIEW */
#define GL2_PT_DMA_LEAF_MAX_ENTRIES	_GL2_PT_U(128)
#define GL2_PT_DMA_LEAF_RO_SIZE		_GL2_PT_U(2064)       /* 16 + 128 * 16 */

struct gl2_pt_dma_leaf_entry {
	uint64_t pa_base; /* +0x00: 16 KiB-aligned non-RAM physical base */
	uint64_t size;    /* +0x08: 16 KiB-aligned byte size */
};

struct gl2_pt_dma_leaf_view {
	uint32_t magic;   /* +0x00: GL2_PT_DMA_LEAF_MAGIC ("GL2L") */
	uint32_t version; /* +0x04: GL2_PT_DMA_LEAF_VERSION (1) */
	uint32_t count;   /* +0x08: Number of valid merged entries (<= 128) */
	uint32_t pad;     /* +0x0C: Reserved (0) */
	struct gl2_pt_dma_leaf_entry entries[GL2_PT_DMA_LEAF_MAX_ENTRIES]; /* +0x10 */
};

/*
 * GL2-mediated authenticated S4 hibernation ABI (v1.18).
 *
 * Suspend path (single boot CPU, IRQs masked, quiescent RAM):
 *   1. GL2_PT_OP_HIBERNATE_BEGIN: RLE-encodes ft[] + DMA state into
 *      caller-supplied snap_pages[] (part of the saved image) and starts
 *      the ascending-PFN image SHA-256 accumulator.
 *   2. GL2_PT_OP_HIBERNATE_HASH: streams batches of (orig_pa, data_pa)
 *      descriptors in strictly ascending orig_pa order (data_pa == 0 denotes
 *      a 16 KiB zero page).
 *   3. GL2_PT_OP_HIBERNATE_FINALIZE: computes HMAC-SHA256 over the header,
 *      image digest, and snapshot digest using the monitor-private hib_key.
 *
 * Resume path (single boot CPU, all secondaries powered off, IRQs masked):
 *   GL2_PT_OP_HIBERNATE_RESTORE validates the HMAC tag, all sorted PBEs,
 *   all saved ranges, the full image digest, and the snapshot payload
 *   strictly BEFORE writing a single byte of boot kernel memory. Only after
 *   verification succeeds does it switch TTBR1_EL1 to the monitor-owned
 *   mon_hib_ttbr1 scratch tables, copy all PBEs with PoC cache cleaning,
 *   restore ft[] (preserving monitor frames) and DMA state, re-freeze the
 *   monitor window in target_ttbr1, install target_ttbr1, and GEXIT directly
 *   to the verified KERNEL_EXEC reenter_va.
 */
#define GL2_PT_HIB_MAGIC		_GL2_PT_U(0x474c3248) /* "GL2H" */
#define GL2_PT_HIB_VERSION		_GL2_PT_U(1)
#define GL2_PT_HIB_MAX_SNAP_PAGES	_GL2_PT_U(128)        /* 2 MiB max RLE ft[] + DMA snap */
#define GL2_PT_HIB_MAX_HASH_BATCH	_GL2_PT_U(2048)       /* Max entries per HIBERNATE_HASH */
#define GL2_PT_HIB_MAX_PBE_PAGES	_GL2_PT_U(704)        /* Up to 720,896 PBEs (11 GiB copy) */
#define GL2_PT_HIB_MAX_RANGE_PAGES	_GL2_PT_U(64)         /* Up to 65,536 PFN ranges */
#define GL2_PT_HIB_TTBR1_PAGES		_GL2_PT_U(4)          /* L0..L3 scratch tables (64 KiB) */
#define GL2_PT_HIB_TTBR1_BYTES		(GL2_PT_HIB_TTBR1_PAGES * GL2_PT_PAGE_SIZE)

struct gl2_pt_hib_begin_req {
	uint32_t snap_page_count;
	uint32_t reserved;
	uint64_t snap_pages[GL2_PT_HIB_MAX_SNAP_PAGES];
};

struct gl2_pt_hib_hash_entry {
	uint64_t orig_pa; /* 16 KiB-aligned destination frame PA (strictly ascending) */
	uint64_t data_pa; /* 16 KiB-aligned source copy PA, or 0 for all-zero page */
};

struct gl2_pt_hib_header {
	uint32_t magic;
	uint32_t version;
	uint64_t target_ttbr1;
	uint64_t reenter_va;
	uint64_t reserved_ttbr0;
	uint64_t monitor_va_base;
	uint64_t carveout_pa;
	uint64_t ram_base;
	uint64_t ram_size;
	uint64_t boot_layout;
	uint64_t page_count;
	uint64_t snap_bytes;
	uint64_t ft_runs;
	uint32_t snap_page_count;
	uint32_t flags;
	uint64_t snap_pages[GL2_PT_HIB_MAX_SNAP_PAGES];
	uint8_t pages_sha[32];
	uint8_t snap_sha[32];
	uint8_t nonce[16];
	uint64_t nv_seq_floor;
	uint64_t sep_rev_floor;
	/* Everything before tag[] is covered by HMAC-SHA256(hib_key, ...). */
	uint8_t tag[32];
};

struct gl2_pt_hib_pbe {
	uint64_t dst_pa; /* 16 KiB-aligned target frame PA (strictly ascending) */
	uint64_t src_pa; /* 16 KiB-aligned safe copy frame PA */
};

struct gl2_pt_hib_range {
	uint64_t start_pa; /* 16 KiB-aligned start PA of saved run */
	uint64_t nr_pages; /* Number of contiguous 16 KiB saved pages (>= 1) */
};

struct gl2_pt_hib_restore_req {
	struct gl2_pt_hib_header hdr;
	uint64_t pbe_pages_pa;    /* PA of uint64_t[pbe_page_count] page PA array */
	uint32_t pbe_page_count;
	uint32_t pbe_count;
	uint64_t range_pages_pa;  /* PA of uint64_t[range_page_count] page PA array */
	uint32_t range_page_count;
	uint32_t range_count;
};

#endif /* !__ASSEMBLER__ */
#endif /* __GL2_PTMON_ABI_H__ */
