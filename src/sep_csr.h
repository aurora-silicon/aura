/* SPDX-License-Identifier: MIT */

#ifndef SEP_CSR_H
#define SEP_CSR_H

#include "types.h"

/* Binary Measured Boot Event Log (AURMBL01) wire constants */
#define AURORA_MBL_MAGIC_STR   "AURMBL01"
#define AURORA_MBL_VERSION     1u
#define AURORA_MBL_HEADER_SIZE 88u
#define AURORA_MBL_ENTRY_SIZE  128u
#define AURORA_MBL_MAX_ENTRIES 32u

#define SEP_CSR_SLOT_UUID_LEN 16u
#define SEP_CSR_DIGEST_LEN    48u
#define SEP_CSR_SHA256_LEN    32u
#define SEP_CSR_MAX_ENDPOINTS 64u
#define SEP_CSR_MAX_MESSAGES  64u

/* SEP SKS sealedHashes slot flags */
#define SEP_CSR_FLAG_NONE          0x00u
#define SEP_CSR_FLAG_RACHET        0x02u
#define SEP_CSR_FLAG_RACHET_LOCKED 0x04u
#define SEP_CSR_FLAG_RACHET_LOCK   (SEP_CSR_FLAG_RACHET | SEP_CSR_FLAG_RACHET_LOCKED)

/* SEP endpoints and SKS op 0x1a / sub_op 0x12 (sealed_hashes_set) constants */
#define SEP_CSR_EP_CONTROL          0x00u
#define SEP_CSR_EP_SKS              0x12u
#define SEP_CSR_EP_XARM             0x13u
#define SEP_CSR_EP_DISCOVER         0xfdu
#define SEP_CSR_DISCOVER_DESCRIPTOR 0x00u
#define SEP_CSR_DISCOVER_CONFIG     0x01u
#define SEP_CSR_EP_SHMEM            0xfeu
#define SEP_CSR_SKS_OP_GENERIC      0x1au
#define SEP_CSR_SKS_SUBOP_SET_HASH  0x12u
#define SEP_CSR_SKS_REPLY_BIT       0x80u
#define SEP_CSR_SKS_CLIENT_ID       0x4c494e5558534b53ULL /* b"LINUXSKS" BE u64, stored LE */
#define SEP_CSR_SKS_BAG_NONE        (-1)
#define SEP_CSR_V1_HEADER_SIZE      0x50u
#define SEP_CSR_V1_HEADER_WIRE      0x54u
#define SEP_CSR_V1_DIGEST_START     0x10u
#define SEP_CSR_V1_DIGEST_END       0x48u
#define SEP_CSR_MAX_DER_LEN         80u
#define SEP_CSR_MAX_IMAGE_LEN       256u

/* Cold SEP (left loaded but not started by the firmware): boot endpoint handshake. */
#define SEP_CSR_EP_BOOT         0xffu
#define SEP_CSR_BOOT_TZ0        0x05u
#define SEP_CSR_BOOT_IMG4       0x06u
#define SEP_CSR_SET_SHMEM       0x18u
#define SEP_CSR_BOOT_TZ0_ACK1   0x69u
#define SEP_CSR_BOOT_TZ0_ACK2   0xd2u
#define SEP_CSR_BOOT_IMG4_ACK   0x6au
#define SEP_CSR_BOOT_TIMEOUT_US 5000000u

/* /chosen/aurora,sep-handoff contract constants */
#define SEP_HANDOFF_VERSION            1u
#define SEP_HANDOFF_FLAG_SHMEM_LIVE    (1u << 0)
#define SEP_HANDOFF_FLAG_XARM_OOL_LIVE (1u << 1)
#define SEP_HANDOFF_FLAG_SKS_OOL_LIVE  (1u << 2)
#define SEP_HANDOFF_FLAG_CSR_LOCKED    (1u << 3)

#define SEP_HANDOFF_LIVE_FLAGS                                                                     \
    (SEP_HANDOFF_FLAG_SHMEM_LIVE | SEP_HANDOFF_FLAG_XARM_OOL_LIVE |                                \
     SEP_HANDOFF_FLAG_SKS_OOL_LIVE | SEP_HANDOFF_FLAG_CSR_LOCKED)

/* Contiguous 16 KiB-aligned reserved-memory handoff layout */
#define SEP_HANDOFF_SHMEM_SIZE_M1      0x30000u
#define SEP_HANDOFF_SHMEM_SIZE_DEFAULT 0x40000u
#define SEP_HANDOFF_XARM_SIZE          0x08000u
#define SEP_HANDOFF_SKS_SIZE           0x08000u
#define SEP_HANDOFF_SKS_OUT_DECLARED   0x04000u
#define SEP_HANDOFF_MBL_CAP            0x04000u
#define SEP_HANDOFF_TOTAL_SIZE                                                                     \
    (SEP_HANDOFF_SHMEM_SIZE_DEFAULT + 2u * SEP_HANDOFF_XARM_SIZE + 2u * SEP_HANDOFF_SKS_SIZE +     \
     SEP_HANDOFF_MBL_CAP)
#define SEP_HANDOFF_DEFAULT_IOVA_BASE 0x10000004000ULL
/* First-generation SEP DART (t8103/t6000) with no apple,dma-range: 32-bit IOVAs above 0. */
#define SEP_HANDOFF_NO_WINDOW_IOVA_BASE 0x4000ULL
#define SEP_HANDOFF_NO_WINDOW_IOVA_END  (1ULL << 32)

/* Event types recorded in AURMBL01 entries */
enum aurora_mbl_event_type {
    AURORA_MBL_EVENT_STAGE1_INFO = 1,
    AURORA_MBL_EVENT_STAGE2 = 2,
    AURORA_MBL_EVENT_UBOOT = 3,
    AURORA_MBL_EVENT_DTB = 4,
    AURORA_MBL_EVENT_KERNEL = 5,
    AURORA_MBL_EVENT_INITRAMFS = 6,
    AURORA_MBL_EVENT_CMDLINE = 7,
    AURORA_MBL_EVENT_SECBOOT_POLICY = 8,
    AURORA_MBL_EVENT_UKI = 9,
};

/* Binary AURMBL01 header (88 bytes, little-endian) */
struct aurora_mbl_header {
    u8 magic[8];
    u32 version;
    u32 count;
    u32 slot_flags;
    u32 total_bytes;
    u8 slot_uuid[SEP_CSR_SLOT_UUID_LEN];
    u8 final_digest[SEP_CSR_DIGEST_LEN];
};

_Static_assert(sizeof(struct aurora_mbl_header) == AURORA_MBL_HEADER_SIZE,
               "aurora_mbl_header must be 88 bytes");
_Static_assert(offsetof(struct aurora_mbl_header, magic) == 0, "magic offset");
_Static_assert(offsetof(struct aurora_mbl_header, version) == 8, "version offset");
_Static_assert(offsetof(struct aurora_mbl_header, count) == 12, "count offset");
_Static_assert(offsetof(struct aurora_mbl_header, slot_flags) == 16, "slot_flags offset");
_Static_assert(offsetof(struct aurora_mbl_header, total_bytes) == 20, "total_bytes offset");
_Static_assert(offsetof(struct aurora_mbl_header, slot_uuid) == 24, "slot_uuid offset");
_Static_assert(offsetof(struct aurora_mbl_header, final_digest) == 40, "final_digest offset");

/* Binary AURMBL01 entry (128 bytes, little-endian) */
struct aurora_mbl_entry {
    u32 seq;
    u32 event_type;
    u32 verdict;
    u32 data_len;
    u8 component_sha384[SEP_CSR_DIGEST_LEN];
    char component[64];
};

_Static_assert(sizeof(struct aurora_mbl_entry) == AURORA_MBL_ENTRY_SIZE,
               "aurora_mbl_entry must be 128 bytes");
_Static_assert(offsetof(struct aurora_mbl_entry, seq) == 0, "seq offset");
_Static_assert(offsetof(struct aurora_mbl_entry, event_type) == 4, "event_type offset");
_Static_assert(offsetof(struct aurora_mbl_entry, verdict) == 8, "verdict offset");
_Static_assert(offsetof(struct aurora_mbl_entry, data_len) == 12, "data_len offset");
_Static_assert(offsetof(struct aurora_mbl_entry, component_sha384) == 16,
               "component_sha384 offset");
_Static_assert(offsetof(struct aurora_mbl_entry, component) == 64, "component offset");

/* Canonical Aurora Measured Boot Slot UUID: UUIDv5(DNS, "aurora.silicon.measured-boot.v1") */
extern const u8 sep_csr_slot_uuid[SEP_CSR_SLOT_UUID_LEN];

/* Streaming SHA-384 context */
struct sep_sha384_ctx {
    u64 h[8];
    u64 total_lo;
    u64 total_hi;
    u8 buf[128];
    size_t buf_len;
};

/* In-memory AURMBL01 log accumulator */
struct sep_csr_log {
    struct aurora_mbl_entry entries[AURORA_MBL_MAX_ENTRIES];
    u32 count;
    u32 slot_flags;
    u8 slot_uuid[SEP_CSR_SLOT_UUID_LEN];
    u8 final_digest[SEP_CSR_DIGEST_LEN];
    bool finalized;
    bool record_failed;
};

/* Reserved-memory layout and SEP handoff state published in /chosen/aurora,sep-handoff */
struct sep_csr_handoff {
    /* Contiguous u32 group exported in order to /chosen/aurora,sep-handoff */
    u32 version;
    u32 flags;
    u32 shmem_size;
    u32 xarm_size;
    u32 sks_size;
    u32 sks_seq;
    u32 mbl_size;
    u32 csr_slot_flags;

    u64 region_pa;
    u64 region_size;

    /* Contiguous u64 group exported in order to /chosen/aurora,sep-handoff */
    u64 shmem_pa;
    u64 shmem_iova;
    u64 xarm_in_pa;
    u64 xarm_in_iova;
    u64 xarm_out_pa;
    u64 xarm_out_iova;
    u64 sks_in_pa;
    u64 sks_in_iova;
    u64 sks_out_pa;
    u64 sks_out_iova;
    u64 mbl_pa;

    u8 csr_slot_uuid[SEP_CSR_SLOT_UUID_LEN];
    u8 csr_digest[SEP_CSR_DIGEST_LEN];

    u32 discovered_endpoint_count;
    u32 discovered_message_count;
    u8 discovered_endpoints[SEP_CSR_MAX_ENDPOINTS];
    u64 discovered_messages[SEP_CSR_MAX_MESSAGES];

    /*
     * Internal only: a zero firmware IOVA means a warm attach. Both paths use the boot
     * timeout for xARM discovery. A cold SEP also gets that budget for the handshake.
     */
    u64 cold_fw_iova;
    u32 boot_timeout_us;
};

/* Serve one xARM request using read-only xART data, including its DMA sync and reply. */
struct sep_csr_transport;
typedef int (*sep_csr_xarm_service_fn)(const struct sep_csr_transport *tp,
                                       const struct sep_csr_handoff *h, u64 msg0, u32 msg1);

/* Abstract SEP mailbox/DMA transport (real ASC/DART on Stage 2, mockable in host tests) */
struct sep_csr_transport {
    void *ctx;
    void *xarm_ctx;
    sep_csr_xarm_service_fn xarm_service;
    /* Called once the xARM buffers are registered, to answer requests held back until then. */
    int (*xarm_ready)(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h);
    int (*send_msg)(void *ctx, u64 msg0, u32 msg1);
    int (*recv_msg)(void *ctx, u64 *msg0, u32 *msg1, u32 timeout_us);
    u64 (*now_us)(void *ctx);
    void (*dma_to_dev)(void *ctx, void *addr, size_t len);
    void (*dma_from_dev)(void *ctx, void *addr, size_t len);
};

#ifdef SEP_CSR_HOST
#define SEP_CSR_EXPORT
#else
#define SEP_CSR_EXPORT static
#endif

/* Standalone SHA-384 primitives */
#ifdef SEP_CSR_HOST
void sep_sha384_init(struct sep_sha384_ctx *ctx);
void sep_sha384_update(struct sep_sha384_ctx *ctx, const void *data, size_t len);
void sep_sha384_final(struct sep_sha384_ctx *ctx, u8 out[SEP_CSR_DIGEST_LEN]);
void sep_sha384(const void *data, size_t len, u8 out[SEP_CSR_DIGEST_LEN]);

/* Event log construction & streaming SHA-384 replay */
void sep_csr_log_init(struct sep_csr_log *log);
int sep_csr_entry_digest(const struct aurora_mbl_entry *entry, u8 out[SEP_CSR_DIGEST_LEN]);
int sep_csr_record_to(struct sep_csr_log *log, u32 event_type, u32 verdict, const char *component,
                      const void *data, size_t len);
int sep_csr_record_digest_to(struct sep_csr_log *log, u32 event_type, u32 verdict,
                             const char *component, size_t data_len,
                             const u8 component_sha384[SEP_CSR_DIGEST_LEN]);
int sep_csr_finalize_log(struct sep_csr_log *log, u32 slot_flags, void *out_buf, size_t out_cap,
                         size_t *out_len);
void sep_csr_reset(void);
u32 sep_csr_count(void);
const struct sep_csr_log *sep_csr_get_log(void);

/* Exact SKS sealed_hashes_set (EP 0x12, op 0x1a / sub_op 0x12) wire encoders & parser */
int sep_csr_build_der(const u8 uuid[SEP_CSR_SLOT_UUID_LEN], u32 flags, const u8 *digest,
                      size_t digest_len, u8 *out, size_t out_cap, size_t *out_len);
int sep_csr_build_sks_image(u64 timestamp_us, const u8 *der, size_t der_len, u8 *out,
                            size_t out_cap, size_t *out_len);
u64 sep_csr_encode_mbox(u8 seq, u16 image_len);
u8 sep_csr_sks_seq_wire(u32 counter);
int sep_csr_parse_sks_response(const u8 *resp, size_t resp_len, s32 *sks_status);

/* SEP shmem table & mailbox attach / ratchet-lock protocol helpers */
int sep_csr_build_shmem(void *buf, size_t capacity, const char first_fourcc[4], const void *opla,
                        size_t opla_len, const void *ipis, size_t ipis_len);
u64 sep_csr_encode_shmem_reg(u64 iova, u32 size);
u32 sep_csr_boot_timeout_us(const void *dt, int sep_node);
int sep_csr_register_shmem(const struct sep_csr_transport *tp, struct sep_csr_handoff *h);
int sep_csr_cold_boot(const struct sep_csr_transport *tp, struct sep_csr_handoff *h);
bool sep_csr_sep_is_cold(bool has_sepfw_booted, int sepfw_len, const u64 sepfw[2]);
int sep_csr_register_ool(const struct sep_csr_transport *tp, struct sep_csr_handoff *h, u8 endpoint,
                         u64 in_iova, u32 in_size, u64 out_iova, u32 out_size, u8 *tag_counter);
int sep_csr_send_sealed_hash(const struct sep_csr_transport *tp, struct sep_csr_handoff *h,
                             void *sks_in_buf, void *sks_out_buf,
                             const u8 uuid[SEP_CSR_SLOT_UUID_LEN], u32 flags, const u8 *digest,
                             size_t digest_len);
int sep_csr_ratchet_and_lock(const struct sep_csr_transport *tp, struct sep_csr_handoff *h,
                             const struct sep_csr_log *log, void *sks_in_buf, void *sks_out_buf,
                             u32 target_flags);
int sep_csr_attach(const struct sep_csr_transport *tp, struct sep_csr_handoff *h);
int sep_csr_attach_and_lock(const struct sep_csr_transport *tp, struct sep_csr_handoff *h,
                            const struct sep_csr_log *log, void *sks_in_buf, void *sks_out_buf);

/* Reserved-memory layout & FDT handoff export */
int sep_csr_dma_window(const void *dt, u64 *base, u64 *offset);
void sep_csr_layout_region(struct sep_csr_handoff *h, u64 region_pa, u64 iova_base, u32 shmem_size);
int sep_csr_export_fdt(void *dt, const struct sep_csr_handoff *h);
struct sep_xarm_ctx;
int sep_csr_export_xarm_log(void *dt, const struct sep_xarm_ctx *xc);
int sep_csr_reserve_dart_read_uuid(void *dt, const u64 *pages, size_t count,
                                   struct sep_xarm_ctx *xc);
int sep_csr_cold_fw_region(const void *dt, u64 *pa, u64 *size);
int sep_csr_cold_fw_iova(const void *dt, u64 fw_size, u64 *iova);
int sep_csr_reserve_cold_fw(void *dt, u64 iova, u64 size);
int sep_csr_os_identity_file(const void *data, size_t size, u8 uuid[16], bool *found);
#endif

/* Global Stage 2 measurement accumulator */
void sep_csr_record_failed(void);
u32 sep_csr_event_type_for_component(const char *component);
int sep_csr_record(u32 event_type, u32 verdict, const char *component, const void *data,
                   size_t len);

/* Reserve before dt_set_memory(), finish after the warm firmware split. */
#ifdef ESP_STAGE2
struct sep_stage2_gl2_info {
    bool xart_attached;
    bool xart_refused;
    bool has_os_uuid;
    bool nv_blob_present;
    bool sks_ool_live;
    u64 xart_kind1_rev;
    u64 xart_max_rev;
    u8 os_uuid[16];
    u64 sep_dart_pa;
    u64 sks_stage_pa;
    u64 sks_hw_in_pa;
    u64 sks_in_dart_iova;
    u64 sks_in_bus_iova;
};

const struct sep_stage2_gl2_info *sep_csr_stage2_gl2_info(const u8 **nv_blob_out,
                                                          size_t *nv_len_out);
void sep_csr_stage2_wipe_nv_blob(void);
#endif

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
#ifdef GL2_PTMON
int sep_csr_stage2_remap_sks_hw_in(void *dt, int dt_bufsize);
int sep_csr_stage2_restore_sks_stage(void *dt, int dt_bufsize);
#endif

void sep_csr_stage2_reserve(const void *dt);
/*
 * T8152: attach the SEP on a secondary CPU while the boot CPU loads boot= files. fdt is the checked
 * payload tree, esp the ESP's PARTUUID as the next stage will see it; NVMe must be up. Every start
 * is followed by a wait before the secondaries are used again.
 */
void sep_csr_stage2_start(const void *fdt, const char *esp);
void sep_csr_stage2_wait(void);
#endif
#if defined(ESP_STAGE2) || defined(SEP_CSR_HOST)
int sep_csr_stage2_finish(void *dt);
#endif

#endif
