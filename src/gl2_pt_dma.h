/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DMA_H__
#define __GL2_PT_DMA_H__

/*
 * Freestanding DMA isolation module interface for the GL2 page-table monitor.
 *
 * In the resident AArch64 monitor, gl2_pt_dma.c is linked into its own
 * position-independent 32 KiB G:RX / N:-- module (gl2_ptmon_dma_blob.bin)
 * mapped inside monitor-private TTBR0 so the fixed 64 KiB fTPM v1 CODE slot
 * remains untouched. All calls enter at gl2_pt_dma_entry() via pt->dma_code_va.
 * On host tests (-DGL2_PT_HOST), gl2_pt_dma.c is linked directly and both the
 * direct functions and gl2_pt_dma_entry() are available.
 */

#include <stdbool.h>
#include <stdint.h>

#include "gl2_pt_core.h"

/* Internal dispatch opcodes passed to gl2_pt_dma_entry() alongside 0x0120..0x0147 */
#define GL2_PT_DMA_INT_RETYPE_TO	0x1001ULL
#define GL2_PT_DMA_INT_RETYPE_FROM	0x1002ULL
#define GL2_PT_DMA_INT_ABORT_CLEANUP	0x1003ULL
#define GL2_PT_DMA_INT_RETYPE_TO_NVMMU	0x1004ULL
#define GL2_PT_DMA_INT_RETYPE_FROM_NVMMU 0x1005ULL
#define GL2_PT_DMA_INT_RETYPE_TO_UAT	0x1006ULL
#define GL2_PT_DMA_INT_RETYPE_FROM_UAT	0x1007ULL

struct gl2_pt_dma_call_args {
	uint64_t a0;
	uint64_t a1;
	uint64_t a2;
	uint64_t a3;
	uint64_t a4;
	uint64_t *aux_out;
};

typedef int64_t (*gl2_pt_dma_entry_fn)(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t op,
				       const struct gl2_pt_dma_call_args *args);

/* Record that a non-RAM Stage-1 user or Stage-2 leaf was installed */
static inline void gl2_pt_dma_note_non_ram_leaf(struct gl2_pt_state *pt, bool is_s2)
{
	struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!dma)
		return;
	if (is_s2)
		__atomic_store_n(&dma->s2_mmio_seen, 1ULL, __ATOMIC_RELEASE);
	else
		__atomic_store_n(&dma->user_mmio_seen, 1ULL, __ATOMIC_RELEASE);
}

/* Lock-free inline MMIO overlap check for Stage-1 and Stage-2 leaf validators */
static inline bool gl2_pt_dma_mmio_overlaps(const struct gl2_pt_state *pt,
					    uint64_t pa, uint64_t size)
{
	const struct gl2_pt_dma_state *dma = gl2_pt_dma_state_ptr(pt);

	if (!dma || pt->magic != GL2_PT_STATE_MAGIC || size == 0)
		return false;

	uint32_t cnt = __atomic_load_n(&dma->mmio_count, __ATOMIC_ACQUIRE);

	if (cnt > GL2_PT_MAX_DMA_MMIO)
		cnt = GL2_PT_MAX_DMA_MMIO;

	uint64_t a_last = (pa > UINT64_MAX - (size - 1ULL)) ?
			  UINT64_MAX : pa + (size - 1ULL);

	for (uint32_t i = 0; i < cnt; i++) {
		uint64_t b_start = dma->mmio[i].pa_base;
		uint64_t b_size = dma->mmio[i].size;

		if (b_size == 0)
			continue;
		uint64_t b_last = (b_start > UINT64_MAX - (b_size - 1ULL)) ?
				  UINT64_MAX : b_start + (b_size - 1ULL);

		if (pa <= b_last && b_start <= a_last)
			return true;
	}
	return false;
}

/* Indirect call into the out-of-line G:RX DMA module (mon_ttbr0 must be active) */
static inline int64_t gl2_pt_dma_call(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t op, uint64_t a0, uint64_t a1,
				      uint64_t a2, uint64_t a3, uint64_t a4,
				      uint64_t *aux_out)
{
	if (!pt || pt->dma_code_va == 0)
		return GL2_PT_ERR_NOSYS;

	struct gl2_pt_dma_call_args args = {
		.a0 = a0,
		.a1 = a1,
		.a2 = a2,
		.a3 = a3,
		.a4 = a4,
		.aux_out = aux_out,
	};
	gl2_pt_dma_entry_fn fn = (gl2_pt_dma_entry_fn)pt->dma_code_va;

	return fn(pt, cpu_id, op, &args);
}

/* Entry point of gl2_ptmon_dma_blob.bin (offset 0x0000, section .entry) */
int64_t gl2_pt_dma_entry(struct gl2_pt_state *pt, uint32_t cpu_id, uint64_t op,
			 const struct gl2_pt_dma_call_args *args);

/* Direct symbols (exported for host unit tests and internal module implementation) */
int64_t gl2_pt_dma_retype_to_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t page_pa, uint64_t pt_level,
				     uint64_t pt_flags);
int64_t gl2_pt_dma_retype_from_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa);
int64_t gl2_pt_dma_dart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags);
int64_t gl2_pt_dma_dart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_pa, uint64_t val64,
				     uint64_t flags);
int64_t gl2_pt_dma_dart_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t index,
				    uint64_t new_pte, uint64_t level_and_flags);
int64_t gl2_pt_dma_dart_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t expected_old_pte, uint64_t new_pte,
				      uint64_t level_and_flags,
				      uint64_t *actual_old_out);
int64_t gl2_pt_dma_dart_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t start_and_count,
				    uint64_t first_pte, uint64_t pa_step,
				    uint64_t mode_and_flags,
				    uint64_t *fail_idx_out);
int64_t gl2_pt_dma_sart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags);
int64_t gl2_pt_dma_sart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_pa, uint64_t val64,
				     uint64_t flags);
int64_t gl2_pt_dma_check_pa(const struct gl2_pt_state *pt, uint64_t pa,
			    uint64_t size, uint64_t flags);
int64_t gl2_pt_dma_retype_to_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa, uint64_t role,
				       uint64_t flags);
int64_t gl2_pt_dma_retype_from_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t page_pa);
int64_t gl2_pt_dma_nvmmu_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t pa_base, uint64_t size,
				       uint64_t flags, uint64_t ctrl_status_pa);
int64_t gl2_pt_dma_nvmmu_config_queue(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t cfg_packed,
				      uint64_t tcb_pa, uint64_t flags2);
int64_t gl2_pt_dma_nvmmu_set_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t pa_base, uint64_t slot_packed,
				 uint64_t req_pa, uint64_t shadow_prp_pa);
int64_t gl2_pt_dma_nvmmu_inval_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t slot_packed,
				   uint64_t *stat_out);
int64_t gl2_pt_dma_nvmmu_reset_ctrl(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t pa_base, uint64_t flags);
int64_t gl2_pt_dma_retype_to_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t page_pa, uint64_t level,
				    uint64_t flags);
int64_t gl2_pt_dma_retype_from_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t page_pa);
int64_t gl2_pt_dma_uat_register(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t pa_base, uint64_t size,
				uint64_t role, uint64_t flags);
int64_t gl2_pt_dma_uat_set_ttb(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t ttbat_pa, uint64_t slot,
			       uint64_t ttb0, uint64_t ttb1, uint64_t flags);
int64_t gl2_pt_dma_uat_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t index,
				   uint64_t pte_val, uint64_t level_and_flags);
int64_t gl2_pt_dma_uat_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t packed,
				   uint64_t arg2, uint64_t arg3);
int64_t gl2_pt_dma_uat_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t op_and_flags, uint64_t arg1,
			    uint64_t arg2);
void gl2_pt_dma_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id);

#endif /* __GL2_PT_DMA_H__ */
