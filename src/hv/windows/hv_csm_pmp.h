/* SPDX-License-Identifier: MIT */

#ifndef HV_CSM_PMP_H
#define HV_CSM_PMP_H

#include "types.h"

/* PMP SRAM header & bootargs offsets (verified on T6030/T6031/T6034). */
#define HV_CSM_PMP_SRAM_UUID_MAGIC_OFF 0x204U
#define HV_CSM_PMP_SRAM_UUID_VER_OFF   0x208U
#define HV_CSM_PMP_SRAM_UUID_RAW_OFF   0x214U
#define HV_CSM_PMP_SRAM_BOOTARGS_OFF   0x22cU
#define HV_CSM_PMP_SRAM_BOOTARGS_SIZE  0x230U

#define HV_CSM_PMP_SRAM_UUID_MAGIC 0x64697575U /* "uuid" */
#define HV_CSM_PMP_SRAM_UUID_VER   5U
#define HV_CSM_PMP_BOOTARGS_MAX    16384U

/* PMP ASC CPU control register offset and run bit. */
#define HV_CSM_PMP_ASC_CPU_CONTROL     0x44U
#define HV_CSM_PMP_ASC_CPU_CONTROL_RUN BIT(4)

/* PMGR power state register fields. */
#define HV_CSM_PMGR_ACTUAL_MASK GENMASK(7, 4)
#define HV_CSM_PMGR_MIN_MASK    GENMASK(19, 16)
#define HV_CSM_PMGR_STATE_ON    0xfU

/* PMP RTKit endpoint 0x20 opcodes. */
#define HV_CSM_PMP_EP                   0x20U
#define HV_CSM_PMP_OPC_SHIFT            48U
#define HV_CSM_PMP_OPC_ACK              0x01ULL
#define HV_CSM_PMP_OPC_GET_IOVA_TABLE   0x10ULL
#define HV_CSM_PMP_OPC_MALLOC           0x12ULL
#define HV_CSM_PMP_OPC_FREE             0x14ULL
#define HV_CSM_PMP_OPC_SET_BUF          0x30ULL
#define HV_CSM_PMP_OPC_REGISTER_IOREG   0x32ULL
#define HV_CSM_PMP_OPC_SET_IOREG        0x34ULL
#define HV_CSM_PMP_OPC_UPDATE_IOREG     0x36ULL
#define HV_CSM_PMP_OPC_CONFIRM_IOREG    0x37ULL
#define HV_CSM_PMP_MALLOC_SIZE_MASK     0x00ffffffULL
#define HV_CSM_PMP_IOVA_MASK            0xffffffffffffULL
#define HV_CSM_PMP_SET_IOREG_INDEX_MASK 0xffffULL

/* PMP DART IOVA allocator window (32 MiB aligned as required by iovad_init()). */
#define HV_CSM_PMP_DART_IOVA_ALIGN (32ULL * 1024ULL * 1024ULL)
#define HV_CSM_PMP_DART_IOVA_START 0x02000000ULL
#define HV_CSM_PMP_DART_IOVA_LIMIT 0x10000000ULL

/* Bounded wait timeouts (microseconds). */
#define HV_CSM_PMP_STATUS_TIMEOUT_US 3000000ULL /* 3 s */
#define HV_CSM_PMP_ACK_TIMEOUT_US    1000000ULL /* 1 s */

/* PMP TLV bootargs patch entry. */
struct hv_csm_pmp_patch {
    u32 key;
    u32 value;
};

/* Per-SoC PMP descriptor (table-driven for T6031, T6030, T6034; NULL for T8122). */
struct hv_csm_pmp_soc {
    u32 chip_id;
    const char *name;
    const char *pmp_path;
    const char *pmp_alt_path;
    const char *nub_path;
    const char *nub_alt_path;
    const char *dart_path;
    const char *dart_alt_path;
    const char *pmp_uuid;
    const char *pmp_uuid_alt;
    u64 ptd_base;
    u32 ptd_status_off;
    u32 ptd_req_read_off;
    u32 ptd_req_write_off;
    u32 ptd_ack_off;
    u8 disp_bit;
    u8 ans_bit;
    bool register_ack_index;
    bool confirm_ioreg_len;
    bool use_vm_base;
    u64 ps_disp_sys;
    u64 ps_disp_fe;
    u64 ps_disp_cpu;
    u64 ps_ans;
    u64 ps_pmp;
    u64 ps_pms_sram;
    u64 default_vm_base;
};

/* I/O backend seam allowing real hardware and host E2E harnesses to share all PMP logic. */
struct hv_csm_pmp_io {
    void *ctx;
    u32 (*read32)(void *ctx, u64 addr);
    void (*write32)(void *ctx, u64 addr, u32 val);
    u64 (*read64)(void *ctx, u64 addr);
    void (*write64)(void *ctx, u64 addr, u64 val);
    u64 (*now_us)(void *ctx);
    void (*udelay)(void *ctx, u32 us);
    void (*pet_wdt)(void *ctx);
    /* Resolve PMGR PS register by ADT name; returns 0 if unavailable (falls back to table). */
    u64 (*pmgr_psreg)(void *ctx, const char *name);
    /* Read an ADT property from chosen, /arm-io/pmgr, or the PMP nub. */
    int (*adt_get_chosen_u32)(void *ctx, const char *prop, u32 *out);
    int (*adt_get_pmgr_u32)(void *ctx, const char *prop, u32 *out);
    int (*adt_get_nub_prop)(void *ctx, const char *prop, void *dst, size_t max_len);
    /* Resolve PMP ASC base and SRAM base/size from ADT. */
    int (*adt_get_pmp_regs)(void *ctx, u64 *asc_base_out, u64 *sram_base_out, u64 *sram_size_out,
                            u64 *ptd_base_out);
    /* Initialize dart-pmp SID 0, start PMP ASC, boot PMP RTKit, and start EP 0x20. */
    int (*rtkit_start)(void *ctx, u64 asc_base);
    /* Non-blocking poll for an EP 0x20 message: returns 1 on msg, 0 idle, < 0 error. */
    int (*rtkit_recv)(void *ctx, u8 *ep_out, u64 *msg_out);
    /* Send an EP 0x20 reply message; returns 0 on success, < 0 on error. */
    int (*rtkit_send)(void *ctx, u8 ep, u64 msg);
    /* Permanently allocate a 16 KiB-aligned zeroed DMA buffer mapped in dart-pmp SID 0. */
    int (*dma_alloc)(void *ctx, size_t size, void **cpu_out, u64 *dva_out);
    /* Cache clean/invalidate for PMP DMA buffers. */
    void (*dma_clean)(void *ctx, void *cpu, size_t size);
    void (*dma_inval)(void *ctx, void *cpu, size_t size);
};

/* Pure helpers (shared between production and E2E tests). */
const struct hv_csm_pmp_soc *hv_csm_pmp_soc_lookup(u32 chip_id);
bool hv_csm_pmp_parse_uuid(const char *str, u8 out[16]);
bool hv_csm_pmp_bootargs_region_valid(u32 offset, u32 size, u64 sram_size);
bool hv_csm_pmp_patch_bootargs(u8 *bytes, size_t len, const struct hv_csm_pmp_patch *patches,
                               size_t patch_count);

/* Start PMP for the given SoC using explicit I/O ops (idempotent + permanent retention). */
int hv_csm_pmp_start_with_io(u32 chip_id, const struct hv_csm_pmp_io *io);
/* Non-blocking drain of pending PMP RTKit / EP 0x20 messages after ready. */
int hv_csm_pmp_poll_with_io(const struct hv_csm_pmp_io *io);

/* Production entry points backed by Aura's live ADT/PMGR/DART/ASC/RTKit drivers. */
int hv_csm_pmp_start(void);
void hv_csm_pmp_poll(void);
bool hv_csm_pmp_started(void);
u64 hv_csm_pmp_last_diag(void);

#ifdef HV_CSM_DISPLAY_HOST_TEST
void hv_csm_pmp_reset_for_test(void);
#endif

#endif
