/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_PT_DMA_H__
#define __GL2_PT_DMA_H__

/*
 * Freestanding DMA isolation module for the GL2 page-table monitor:
 *   - GL2_PT_FRAME_DART_PT ownership (promote/demote with zero-check and refcounts)
 *   - Mediated DART page-table writes (WRITE_ENTRY, CMPXCHG_ENTRY, WRITE_RANGE)
 *   - DART and SART MMIO registration, Stage-1/Stage-2 RO lockdown, and mediated
 *     32-bit register writes (TCR bypass block, TTBR root pinning, SART bounds)
 *   - GL2_PT_OP_DMA_CHECK_PA physical DMA target validation
 */

#include <stdbool.h>
#include <stdint.h>

#include "gl2_pt_core.h"

/* DART PTE and TCR constants shared with Stage 2 live pre-typing */
#define GL2_DART_PTE_VALID		(1ULL << 0)
#define GL2_DART1_PADDR_MASK		0x0000000FFFFFF000ULL
#define GL2_DART2_PADDR_MASK		0x0000003FFFFFFC00ULL
#define GL2_DART2_PADDR_SHIFT		4U
#define GL2_DART1_TCR_TRANSLATE_EN	(1U << 7)
#define GL2_DART1_TCR_REMAP_EN		(1U << 24)
#define GL2_DART1_TCR_ALLOWED_MASK	(GL2_DART1_TCR_TRANSLATE_EN | \
					 GL2_DART1_TCR_REMAP_EN)
#define GL2_DART2_TCR_TRANSLATE_EN	(1U << 0)
#define GL2_DART2_TCR_FOUR_LEVEL	(1U << 3)
#define GL2_DART2_TCR_REMAP_EN		(1U << 7)
#define GL2_DART2_TCR_REMAP_SHIFT	8U
#define GL2_DART2_TCR_REMAP_MASK	0xFU
#define GL2_DART2_TCR_ALLOWED_MASK	(GL2_DART2_TCR_TRANSLATE_EN | \
					 GL2_DART2_TCR_FOUR_LEVEL | \
					 GL2_DART2_TCR_REMAP_EN | \
					 (GL2_DART2_TCR_REMAP_MASK << GL2_DART2_TCR_REMAP_SHIFT))

/* Packed ttbr_pins[] encoding: [63:32]=pfn, [31:16]=reg_off, [15:8]=mmio_idx, [1]=zombie, [0]=used */
#define GL2_TTBR_PIN_USED		(1ULL << 0)
#define GL2_TTBR_PIN_ZOMBIE		(1ULL << 1)
#define GL2_TTBR_PIN_IDX_SHIFT		8U
#define GL2_TTBR_PIN_IDX_MASK		(0xFFULL << 8)
#define GL2_TTBR_PIN_OFF_SHIFT		16U
#define GL2_TTBR_PIN_OFF_MASK		(0xFFFFULL << 16)
#define GL2_TTBR_PIN_PFN_SHIFT		32U
#define GL2_TTBR_PIN_KEY_MASK		(GL2_TTBR_PIN_USED | \
					 GL2_TTBR_PIN_IDX_MASK | \
					 GL2_TTBR_PIN_OFF_MASK)

/* Packed tlbi_pins[] and uat.ttbat_pins[] / uat.tlbi_pins[] encoding */
#define GL2_TLBI_PIN_PFN_MASK		0x3FFFFFFFU
#define GL2_TLBI_PIN_DART_PT		(1U << 30)
#define GL2_TLBI_PIN_AUX		(1U << 31)
#define GL2_UAT_TLBI_PIN_AUX		(1U << 31)
#define GL2_UAT_TLBI_PIN_PFN_MASK	0x3FFFFFFFU
#define GL2_UAT_TTB_PIN_VALID		(1ULL << 63)
#define GL2_UAT_TTB_PIN_PFN_MASK	0x000000003FFFFFFFULL

/* Lock-free overlap checks used by Stage-1/Stage-2 leaf validators and RETYPE */
GL2_UNITY_HELPER bool gl2_pt_dma_mmio_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
GL2_UNITY_HELPER bool gl2_pt_dma_sep_mbox_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
GL2_UNITY_HELPER bool gl2_pt_dma_sart_overlaps(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
GL2_UNITY_HELPER bool gl2_pt_dma_is_gpu_fw_mem(const struct gl2_pt_state *pt, uint64_t pa, uint64_t size);
GL2_UNITY_HELPER uint64_t gl2_pt_dma_busy_cause(const struct gl2_pt_state *pt, uint64_t pa);

/* Called from gl2_pt_retype() for GL2_PT_FRAME_DART_PT transitions */
GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_to_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t page_pa, uint64_t pt_level,
				     uint64_t pt_flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_from_dart_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa);

/* Packed diagnostic detail returned in x1 on REGISTER_MMIO failure */
#define GL2_DMA_CLAIM_ERR_NOT_IN_INV	1U
#define GL2_DMA_CLAIM_ERR_FLAGS		2U
#define GL2_DMA_CLAIM_ERR_ALIAS		3U
#define GL2_DMA_CLAIM_ERR_TCR_STUCK	4U
#define GL2_DMA_CLAIM_ERR_TTBR_STUCK	5U
#define GL2_DMA_CLAIM_ERR_TLBI_TMO	6U
#define GL2_DMA_CLAIM_ERR_PIN_OVF	7U
#define GL2_DMA_CLAIM_ERR_MON_MAP	8U
#define GL2_DMA_CLAIM_ERR_SART_SNAP	9U
#define GL2_DMA_CLAIM_ERR_USB_POWER	10U
#define GL2_DMA_CLAIM_ERR_USB_PARAMS	11U
#define GL2_DMA_CLAIM_ERR_USB_RECHECK	12U

static inline uint64_t gl2_dma_claim_detail(uint32_t reason, uint32_t sid,
					    uint32_t off, uint32_t val)
{
	return ((uint64_t)(reason & 0xFFU) << 56) |
	       ((uint64_t)(sid & 0xFFU) << 48) |
	       ((uint64_t)(off & 0xFFFFU) << 32) |
	       (uint64_t)val;
}

/* DART mediation operations (0x0120..0x0124) */
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t pa_base, uint64_t size,
					 uint64_t flags, uint64_t *detail_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t index,
				    uint64_t new_pte, uint64_t level_and_flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_cmpxchg_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t expected_old_pte, uint64_t new_pte,
				      uint64_t level_and_flags,
				      uint64_t *actual_old_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_dart_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t table_pa, uint64_t start_and_count,
				    uint64_t first_pte, uint64_t pa_step,
				    uint64_t mode_and_flags,
				    uint64_t *fail_idx_out);

/* SART and general DMA mediation operations (0x0140..0x0142) */
GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t size,
				      uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t pa_base, uint64_t size,
					 uint64_t flags, uint64_t *detail_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_sart_write_mmio32(struct gl2_pt_state *pt, uint32_t cpu_id,
				     uint64_t mmio_va, uint64_t val64,
				     uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_check_pa(const struct gl2_pt_state *pt, uint64_t pa,
			    uint64_t size, uint64_t flags);

/* ANS2 NVMMU mediation operations (0x0143..0x0147, ABI v1.15) */
GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_to_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t page_pa, uint64_t role,
				       uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_retype_from_nvmmu_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
					 uint64_t page_pa);
GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_register_mmio_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
					  uint64_t pa_base, uint64_t size,
					  uint64_t flags, uint64_t ctrl_status_pa,
					  uint64_t *detail_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_register_mmio(struct gl2_pt_state *pt, uint32_t cpu_id,
				       uint64_t pa_base, uint64_t size,
				       uint64_t flags, uint64_t ctrl_status_pa);
GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_config_queue(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t pa_base, uint64_t cfg_packed,
				      uint64_t tcb_pa, uint64_t flags2);
GL2_CLANG_HELPER int64_t gl2_pt_dma_nvmmu_set_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t pa_base, uint64_t slot_packed,
				 uint64_t req_pa, uint64_t shadow_prp_pa);
GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_inval_tcb(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t pa_base, uint64_t slot_packed,
				   uint64_t *stat_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_nvmmu_reset_ctrl(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t pa_base, uint64_t flags);
GL2_CLANG_HELPER int64_t gl2_pt_dma_retype_to_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				    uint64_t page_pa, uint64_t level,
				    uint64_t flags);
GL2_CLANG_HELPER int64_t gl2_pt_dma_retype_from_uat_pt(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t page_pa);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_register(struct gl2_pt_state *pt, uint32_t cpu_id,
				uint64_t pa_base, uint64_t size,
				uint64_t role, uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_set_ttb(struct gl2_pt_state *pt, uint32_t cpu_id,
			       uint64_t ttbat_pa, uint64_t slot,
			       uint64_t ttb0, uint64_t ttb1, uint64_t flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_entry_ex(struct gl2_pt_state *pt, uint32_t cpu_id,
				      uint64_t table_pa, uint64_t index,
				      uint64_t pte_val, uint64_t level_and_flags,
				      bool *queued_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_entry(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t index,
				   uint64_t pte_val, uint64_t level_and_flags);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_write_range(struct gl2_pt_state *pt, uint32_t cpu_id,
				   uint64_t table_pa, uint64_t packed,
				   uint64_t arg2, uint64_t arg3);
GL2_UNITY_HELPER int64_t gl2_pt_dma_uat_tlbi(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t op_and_flags, uint64_t arg1,
			    uint64_t arg2);

/* Mediated SEP ASC mailbox TX/RX (0x0157..0x0158, ABI v1.19) */
GL2_UNITY_LOCAL int64_t gl2_pt_dma_sep_mbox_send(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t mmio_pa, uint64_t msg0, uint64_t msg1,
				 uint8_t attest_digest[32], uint8_t *attest_valid);
GL2_UNITY_LOCAL int64_t gl2_pt_dma_sep_mbox_recv(struct gl2_pt_state *pt, uint32_t cpu_id,
				 uint64_t mmio_pa, uint64_t flags,
				 uint64_t *val_out);
GL2_UNITY_HELPER int gl2_pt_dma_sep_xart_verify_floor(struct gl2_pt_state *pt,
				     uint32_t cpu_id, uint64_t floor);

struct gl2_pt_dma_adopt_err {
	uint64_t pa_base; /* Failing IOMMU reg[0] PA (0 if global) */
	uint64_t detail;  /* Packed PD ACTUAL nibbles [31:0] | pd_count [39:32], or 0 */
	uint32_t code;    /* GL2_DMA_ADOPT_ERR_* */
	uint32_t pad;
};

/* Called from gl2_pt_activate_and_adopt() to snapshot SARTs and check live DARTs */
GL2_UNITY_HELPER int64_t gl2_pt_dma_adopt_finalize_ex(struct gl2_pt_state *pt,
				     struct gl2_pt_dma_adopt_err *err_out);
GL2_UNITY_HELPER int64_t gl2_pt_dma_adopt_finalize(struct gl2_pt_state *pt);

/* Called from gl2_pt_prepare_sleep_ex() when the last CPU parks for sleep */
GL2_UNITY_HELPER void gl2_pt_dma_prepare_sleep(struct gl2_pt_state *pt);

/* Quiesce live mediated DART, non-boot SART, and NVMMU DMA before S4 restore */
GL2_UNITY_HELPER int gl2_pt_dma_hib_quiesce(struct gl2_pt_state *pt);
GL2_UNITY_HELPER void gl2_dma_release_tlbi_pin_range(struct gl2_pt_state *pt,
						     uint32_t pfn_and_kind,
						     uint16_t count);

/* Abort cleanup hook: release pt->dma.lock if held by the faulting CPU */
GL2_UNITY_HELPER void gl2_pt_dma_abort_cleanup(struct gl2_pt_state *pt, uint32_t cpu_id);

#endif /* __GL2_PT_DMA_H__ */
