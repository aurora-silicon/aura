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
#define GL2_PT_ABI_MINOR		_GL2_PT_U(1)
#define GL2_PT_ABI_VERSION		((GL2_PT_ABI_MAJOR << 16) | GL2_PT_ABI_MINOR)

/* Architectural granule and static monitor limits */
#define GL2_PT_PAGE_SHIFT		_GL2_PT_U(14) /* 16 KiB translation granule */
#define GL2_PT_PAGE_SIZE		(_GL2_PT_ULL(1) << GL2_PT_PAGE_SHIFT)
#define GL2_PT_PAGE_MASK		(GL2_PT_PAGE_SIZE - _GL2_PT_ULL(1))
#define GL2_PT_MAX_CPUS			_GL2_PT_U(32)
#define GL2_PT_MAX_BATCH		_GL2_PT_U(32)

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
#define GL2_PT_OP_SWITCH_USER_ROOT	_GL2_PT_ULL(0x0109) /* x1=root_pa, x2=ttbr0_meta */
#define GL2_PT_OP_APPROVE_EXEC		_GL2_PT_ULL(0x010A) /* x1=start_pa, x2=pages, x3=flags -> x1=fail_idx */
#define GL2_PT_OP_PARK			_GL2_PT_ULL(0x010B) /* Park secondary CPU during activation */

/* Feature flags returned in x1 by GL2_PT_OP_VERSION */
#define GL2_PT_FEAT_L2_BLOCKS		(_GL2_PT_ULL(1) << 0) /* 32 MiB L2 block leaves validated per-frame */
#define GL2_PT_FEAT_BATCH		(_GL2_PT_ULL(1) << 1) /* All-or-nothing WRITE_BATCH supported */
#define GL2_PT_FEAT_XCHG		(_GL2_PT_ULL(1) << 2) /* XCHG_ENTRY and CMPXCHG_ENTRY supported */
#define GL2_PT_FEAT_EXEC_APPROVE	(_GL2_PT_ULL(1) << 3) /* APPROVE_EXEC backed by live code scanner */
#define GL2_PT_FEAT_READY		(_GL2_PT_ULL(1) << 4) /* Frame table + monitor TTBR0 reserved */
#define GL2_PT_FEAT_ACTIVE		(_GL2_PT_ULL(1) << 5) /* Kernel root adopted; enforcement active */
#define GL2_PT_FEAT_LOCKED_EL1		(_GL2_PT_ULL(1) << 6) /* Hardware SPRR_CONFIG + KERNEL_PERM locked */
#define GL2_PT_FEAT_EXEC_REVOKE		(_GL2_PT_ULL(1) << 7) /* RETYPE(KERNEL_EXEC -> ORDINARY) supported */
#define GL2_PT_FEAT_MON_TTBR0		(_GL2_PT_ULL(1) << 8) /* Monitor uses private TTBR0 for RAM/FT access */
#define GL2_PT_FEAT_PARK		(_GL2_PT_ULL(1) << 9) /* GL2_PT_OP_PARK activation barrier supported */

/* Capability selectors passed in x1 to GL2_PT_OP_GET_CAPS */
#define GL2_PT_CAP_MAX_BATCH		_GL2_PT_ULL(0) /* Maximum entries per WRITE_BATCH */
#define GL2_PT_CAP_GRANULE_SHIFT	_GL2_PT_ULL(1) /* Translation granule log2 bytes (14) */
#define GL2_PT_CAP_RAM_BASE		_GL2_PT_ULL(2) /* Physical start of managed RAM */
#define GL2_PT_CAP_RAM_SIZE		_GL2_PT_ULL(3) /* Managed RAM span in bytes */
#define GL2_PT_CAP_FRAME_TABLE_PA	_GL2_PT_ULL(4) /* Physical base of frame table (0 if unreserved) */
#define GL2_PT_CAP_FRAME_TABLE_SIZE	_GL2_PT_ULL(5) /* Reserved frame table bytes (0 if unreserved) */
#define GL2_PT_CAP_MAX_CPUS		_GL2_PT_ULL(6) /* Maximum CPUs supported by monitor */
#define GL2_PT_CAP_MON_ASID		_GL2_PT_ULL(7) /* Reserved ASID for monitor private TTBR0 */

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

/* Physical frame types (one 8-byte record per 16 KiB RAM frame) */
#define GL2_PT_FRAME_ORDINARY		_GL2_PT_U(0)
#define GL2_PT_FRAME_PT			_GL2_PT_U(1)
#define GL2_PT_FRAME_KERNEL_EXEC	_GL2_PT_U(2)
#define GL2_PT_FRAME_MONITOR		_GL2_PT_U(3)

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

/* GL2_PT_OP_RETYPE flags (x4, when new_type == GL2_PT_FRAME_PT) */
#define GL2_PT_RETYPE_KERNEL		(_GL2_PT_ULL(1) << 0) /* 0=USER (TTBR0), 1=KERNEL (TTBR1) */
#define GL2_PT_RETYPE_IS_ROOT		(_GL2_PT_ULL(1) << 1) /* Frame may be loaded as a table root */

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
	uint32_t reserved0;
};

#endif /* !__ASSEMBLER__ */
#endif /* __GL2_PTMON_ABI_H__ */
