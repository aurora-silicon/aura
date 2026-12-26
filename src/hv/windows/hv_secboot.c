/* SPDX-License-Identifier: MIT */
/*
 * Universal M1-M6 Windows Secure Boot, SEP CSR Measured Boot, Auth-NVRAM handoff,
 * and Read-Only EL2 SEP Attestation HVC service.
 *
 * Security invariants:
 *   - Strictly read-only on xART (EP_XARM) and PNON (allowlist 0x0E/0x26/0x36/0x3E).
 *   - Strictly read-only on SKS system-key queries (oskgp/oskc2 allowlist only; no
 *     proposed generation, no keybag creation, no xART mutation).
 *   - J804 (T8152 board 0x22) AppleMesaBio SEP ownership is never disturbed: EL2
 *     defers SEP mailbox attach and sets AURA_SECBOOT_FLAG_SEP_DEFERRED_J804.
 *   - CSR stays ratchet-open (AURA_SECBOOT_FLAG_CSR_OPEN) across Mu boot so Mu can
 *     extend UEFI policy and bootmgfw.efi, then one-way locks (SEP flags=0x06) on
 *     OP_LOCK; all subsequent OP_EXTEND calls are refused with -EPERM.
 */

#include "../../../build/build_cfg.h"

#include "hv_secboot.h"
#include "hv.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "windows_gpu_fw.h"

#include "adt.h"
#include "asc.h"
#include "dart.h"
#include "malloc.h"
#include "memory.h"
#include "nvme.h"
#include "secboot.h"
#include "sep_csr.h"
#include "sep_xarm.h"
#include "soc.h"
#include "string.h"
#include "tinf/tinf.h"
#include "utils.h"
#include "xnuboot.h"

extern void aura_sha256(const void *data, size_t size, u8 digest[SEP_CSR_SHA256_LEN]);
extern int rust_load_image(const char *spec, void **image, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity);
extern void rust_free_image(void *image, size_t size);

/* POSIX negative errno return values for the EL2 HVC ABI */
#define SB_EPERM      (-1LL)
#define SB_ENOENT     (-2LL)
#define SB_EIO        (-5LL)
#define SB_EACCES     (-13LL)
#define SB_EBUSY      (-16LL)
#define SB_ENODEV     (-19LL)
#define SB_EINVAL     (-22LL)
#define SB_ENOSPC     (-28LL)
#define SB_EOPNOTSUPP (-95LL)

/* SEP PNON (EP 0x15, LAYOUT_7) protocol constants */
#define WIN_SEP_EP_PNON        0x15u
#define WIN_PNON_FOURCC        0x706e6f6eu /* "pnon" BE u32 */
#define WIN_PNON_LAYOUT_7      0x05050707u /* send_min=5, recv_min=5, send_max=7, recv_max=7 */
#define WIN_PNON_ALLOC_SPAN    0x1C000u    /* 7 * 16 KiB per buffer */
#define WIN_PNON_IN_DECLARED   0x1C000u    /* 7 pages */
#define WIN_PNON_OUT_DECLARED  0x14000u    /* 5 pages */
#define WIN_PNON_CALL_TAG      0x02u
#define WIN_PNON_HEADER_LEN    32u
#define WIN_PNON_REQ_MAGIC     0x42506368u /* "hcPB" LE */
#define WIN_PNON_RESP_MAGIC    0x42507268u /* "hrPB" LE */
#define WIN_PNON_OP_BLESSED    0x0Eu
#define WIN_PNON_OP_OIC        0x26u
#define WIN_PNON_OP_BOOTED_LP  0x36u
#define WIN_PNON_OP_STATE_READ 0x3Eu
#define WIN_PNON_POISON_BYTE   0x5Au

/* SEP SKS PERFORM_OPERATION (0x22) constants */
#define WIN_SKS_OP_PERFORM_OP  0x22u
#define WIN_SKS_ENVELOPE_V2    2u
#define WIN_SKS_ENVELOPE_V3    3u
#define WIN_SKS_MAX_DER_LEN    4096u
#define WIN_SKS_MAX_IMG_LEN    4352u
#define WIN_SKS_EPHEM_RK_CAP   2048u
#define WIN_SKS_TIMEOUT_US     5000000u

/* Resident EL2 state (kept alive across guest execution) */
static struct sep_csr_log win_csr_log;
static struct sep_csr_log win_csr_preview;
static struct sep_csr_handoff win_sep_handoff;
static struct sep_xarm_store win_xarm_store;
static struct sep_xarm_ctx win_xarm_ctx;
static asc_dev_t *win_asc;
static dart_dev_t *win_dart;
static void *win_dma_region;
static u64 win_pnon_in_pa;
static u64 win_pnon_in_iova;
static u64 win_pnon_out_pa;
static u64 win_pnon_out_iova;
static bool win_pnon_live;
static bool win_sep_attach_attempted;
static bool win_sep_deferred_j804;
static bool win_csr_locked;
static bool win_prepared;
static u8 win_control_tag = 1u;

static u8 *win_mbl_buf;
static u32 win_mbl_size;
static u8 *win_lpol_buf;
static u32 win_lpol_size;
static u8 *win_nvstore_staging;
static u32 win_nvstore_staging_size;
static u32 win_nvstore_generation;
static u32 win_mu_verdict = AURA_VERDICT_UNSIGNED;
static bool win_mu_verdict_set;

static struct aura_windows_secboot_handoff win_handoff;
static u8 *win_proxy_handoff_buf;
static u64 win_guest_adt_handoff_pa;
static u64 win_guest_ram_base;
static u64 win_guest_ram_size;

static u8 win_sks_mac_in[WIN_SKS_MAX_IMG_LEN];
static u8 win_sks_der_buf[WIN_SKS_MAX_DER_LEN];
static u8 win_ephem_refkey[WIN_SKS_EPHEM_RK_CAP];
static size_t win_ephem_refkey_len;
static s32 win_ephem_refkey_handle;
static u32 win_ephem_refkey_env;
static bool win_ephem_refkey_tried;

static inline bool is_m1_sep_chip(void)
{
    return chip_id == T8103 || chip_id == T6000 || chip_id == T6001 || chip_id == T6002;
}

static bool dram_range_valid(u64 pa, u64 size)
{
    if (!pa || !size || !ram_base || !mem_size_actual)
        return false;
    if (pa > UINT64_MAX - size || ram_base > UINT64_MAX - mem_size_actual)
        return false;
    return pa >= ram_base && (pa + size) <= (ram_base + mem_size_actual);
}

static bool guest_pa_valid(u64 pa, u64 len)
{
    if (!win_guest_ram_size || !pa)
        return false;
    if (len > win_guest_ram_size)
        return false;
    if (pa > UINT64_MAX - len || win_guest_ram_base > UINT64_MAX - win_guest_ram_size)
        return false;
    return pa >= win_guest_ram_base && (pa + len) <= (win_guest_ram_base + win_guest_ram_size);
}

static bool secboot_sep_required(void)
{
    if (!secboot_enforcing() || !adt)
        return false;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0)
        return false;
    return adt_getprop(adt, chosen, "aurora,sep-csr-required", NULL) != NULL;
}

static void win_sync_handoff_crc_and_mirrors(void)
{
    win_handoff.magic = AURA_WIN_SECBOOT_MAGIC;
    win_handoff.version = AURA_WIN_SECBOOT_VERSION;
    win_handoff.total_size = sizeof(win_handoff);
    win_handoff.crc32 =
        tinf_crc32((const u8 *)&win_handoff + 16u, (unsigned int)(sizeof(win_handoff) - 16u));

    if (win_proxy_handoff_buf) {
        memcpy(win_proxy_handoff_buf, &win_handoff, sizeof(win_handoff));
        dc_civac_range(win_proxy_handoff_buf, sizeof(win_handoff));
    }
    if (win_guest_adt_handoff_pa && guest_pa_valid(win_guest_adt_handoff_pa, sizeof(win_handoff))) {
        u32 magic = 0;
        dc_civac_range((void *)win_guest_adt_handoff_pa, sizeof(magic));
        sysop("dsb sy");
        memcpy(&magic, (const void *)win_guest_adt_handoff_pa, sizeof(magic));
        if (magic == AURA_WIN_SECBOOT_MAGIC) {
            memcpy((void *)win_guest_adt_handoff_pa, &win_handoff, sizeof(win_handoff));
            dc_civac_range((void *)win_guest_adt_handoff_pa, sizeof(win_handoff));
        }
    }
    sysop("dsb sy");
}

static bool win_refresh_mbl_preview(void)
{
    if (!win_mbl_buf || !win_csr_log.count)
        return false;
    memcpy(&win_csr_preview, &win_csr_log, sizeof(win_csr_preview));
    size_t len = 0;
    if (sep_csr_finalize_log(&win_csr_preview, SEP_CSR_FLAG_NONE, win_mbl_buf, SZ_16K, &len))
        return false;
    dc_civac_range(win_mbl_buf, SZ_16K);
    sysop("dsb sy");
    win_mbl_size = (u32)len;
    win_handoff.mbl_size = win_mbl_size;
    win_handoff.mbl_event_count = win_csr_log.count;
    memcpy(win_handoff.csr_digest, win_csr_preview.final_digest, SEP_CSR_DIGEST_LEN);
    return true;
}

static bool win_read_manifest_prop(const char *name, u64 *out_pa, u64 *out_size)
{
    if (!adt)
        return false;
    int node = adt_path_offset(adt, "/chosen/boot-object-manifests");
    if (node < 0)
        return false;
    u64 range[2] = {0, 0};
    if (adt_getprop_copy(adt, node, name, range, sizeof(range)) != sizeof(range))
        return false;
    if (!range[0] || !range[1] || range[1] > (1ULL << 20) || !dram_range_valid(range[0], range[1]))
        return false;
    *out_pa = range[0];
    *out_size = range[1];
    return true;
}

static void win_load_lpol_from_adt(void)
{
    if (win_lpol_buf && win_lpol_size)
        return;
    u64 lpol_pa = 0, lpol_sz = 0;
    if (!win_read_manifest_prop("lpol", &lpol_pa, &lpol_sz))
        return;
    size_t alloc_sz = ALIGN_UP((size_t)lpol_sz, SZ_16K);
    u8 *buf = memalign(SZ_16K, alloc_sz);
    if (!buf)
        return;
    memset(buf, 0, alloc_sz);
    memcpy(buf, (const void *)lpol_pa, (size_t)lpol_sz);
    dc_civac_range(buf, alloc_sz);
    sysop("dsb sy");
    win_lpol_buf = buf;
    win_lpol_size = (u32)lpol_sz;
}

/* T8142 xART load leaves ANS running with controller disabled and RTKit quiesced for Mu. */
static bool win_post_m4_false(void)
{
    return false;
}

static int win_xarm_load_default(struct sep_xarm_store *store)
{
    return sep_xarm_load(NULL, NULL, store);
}

static bool win_t8142_nvme_quiesce_shutdown(void)
{
    nvme_quiesce_for_next = true;
    nvme_request_normal_shutdown();
    bool ok = nvme_shutdown();
    nvme_quiesce_for_next = false;
    return ok;
}

static void win_preload_esp_authvars_while_up(void *arg)
{
    (void)arg;
    if (win_nvstore_staging && win_nvstore_staging_size == AURA_AUTHVARS_STORE_SIZE)
        return;

    u8 *blk = memalign(4096, 4096);
    if (!blk)
        return;

    if (!nvme_read(1, 1, blk) || memcmp(blk, "EFI PART", 8) != 0) {
        free(blk);
        return;
    }

    u32 hdr_size = 0, num_parts = 0, entry_size = 0;
    u64 part_lba = 0;
    memcpy(&hdr_size, blk + 12u, sizeof(hdr_size));
    memcpy(&part_lba, blk + 72u, sizeof(part_lba));
    memcpy(&num_parts, blk + 80u, sizeof(num_parts));
    memcpy(&entry_size, blk + 84u, sizeof(entry_size));
    if (hdr_size < 92u || !part_lba || !num_parts || num_parts > 128u || entry_size < 128u ||
        entry_size > 4096u || (4096u % entry_size) != 0) {
        free(blk);
        return;
    }

    static const u8 esp_type_guid[16] = {
        0x28, 0x73, 0x2a, 0xc1, 0x1f, 0xf8, 0xd2, 0x11,
        0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b,
    };
    static const char *const slot_paths[2] = {
        "EFI/Aurora/authvars_a.bin",
        "EFI/Aurora/authvars_b.bin",
    };

    void *best_img = NULL;
    size_t best_alloc_size = 0;
    u64 best_gen = 0;
    bool have_best = false;

    u32 per_block = 4096u / entry_size;
    u32 nblocks = (num_parts + per_block - 1u) / per_block;
    for (u32 b = 0; b < nblocks; b++) {
        if (!nvme_read(1, part_lba + b, blk))
            break;
        for (u32 e = 0; e < per_block && (b * per_block + e) < num_parts; e++) {
            const u8 *ent = blk + (size_t)e * entry_size;
            if (memcmp(ent, esp_type_guid, 16u) != 0)
                continue;

            const u8 *g = ent + 16u;
            u32 d1 = 0;
            u16 d2 = 0, d3 = 0;
            memcpy(&d1, g + 0u, 4u);
            memcpy(&d2, g + 4u, 2u);
            memcpy(&d3, g + 6u, 2u);
            char uuid_str[40];
            snprintf(uuid_str, sizeof(uuid_str),
                     "%08x-%04x-%04x-%02x%02x-%02x%02x%02x%02x%02x%02x", d1, d2, d3, g[8], g[9],
                     g[10], g[11], g[12], g[13], g[14], g[15]);

            for (int slot = 0; slot < 2; slot++) {
                char spec[96];
                if (snprintf(spec, sizeof(spec), "%s;%s", uuid_str, slot_paths[slot]) >=
                    (int)sizeof(spec))
                    continue;
                void *av_img = NULL;
                size_t av_size = 0;
                if (rust_load_image(spec, &av_img, &av_size, NULL, NULL, 0) || !av_img)
                    continue;
                if (av_size == sizeof(struct aura_authvars_header) + AURA_AUTHVARS_STORE_SIZE) {
                    struct aura_authvars_header hdr;
                    memcpy(&hdr, av_img, sizeof(hdr));
                    u32 hcrc =
                        tinf_crc32(&hdr, offsetof(struct aura_authvars_header, header_crc32));
                    const u8 *payload_bytes = (const u8 *)av_img + sizeof(hdr);
                    u32 pcrc = tinf_crc32(payload_bytes, AURA_AUTHVARS_STORE_SIZE);
                    if (hdr.magic == AURA_AUTHVARS_MAGIC && hdr.version == AURA_AUTHVARS_VERSION &&
                        hdr.store_size == AURA_AUTHVARS_STORE_SIZE && hdr.header_crc32 == hcrc &&
                        hdr.payload_crc32 == pcrc) {
                        printf("HV secboot: preloaded ESP authvars slot %c (gen=%lu, esp=%s)\n",
                               slot == 0 ? 'a' : 'b', (unsigned long)hdr.generation, uuid_str);
                        if (!have_best || hdr.generation > best_gen) {
                            if (best_img)
                                rust_free_image(best_img, best_alloc_size);
                            best_img = av_img;
                            best_alloc_size = av_size;
                            best_gen = hdr.generation;
                            have_best = true;
                            av_img = NULL;
                        }
                    }
                }
                if (av_img)
                    rust_free_image(av_img, av_size);
            }
        }
    }

    if (have_best) {
        hv_windows_secboot_set_nvstore((const u8 *)best_img + sizeof(struct aura_authvars_header),
                                       AURA_AUTHVARS_STORE_SIZE, (u32)best_gen);
        rust_free_image(best_img, best_alloc_size);
    }

    free(blk);
}

static int win_load_xarm_nvme(struct sep_xarm_store *store)
{
    if (chip_id == T8132 || chip_id == T6040 || chip_id == T6041 || chip_id == T8142 ||
        chip_id == T6050 || chip_id == T6051) {
        bool keep = false;
        const struct sep_xarm_nvme_ops ops = {
            .init = nvme_init,
            .shutdown = win_t8142_nvme_quiesce_shutdown,
            .post_m4 = win_post_m4_false,
            .load = win_xarm_load_default,
            .while_up = win_preload_esp_authvars_while_up,
        };
        return sep_xarm_load_nvme_with_ops(&ops, &keep, NULL, store);
    }
    return sep_xarm_load_nvme(store, win_preload_esp_authvars_while_up, NULL);
}

static bool win_discover_pnon_layout7(const struct sep_csr_handoff *h)
{
    bool have_desc = false;
    bool have_cfg = false;
    for (u32 i = 0; i < h->discovered_message_count; i++) {
        u64 m = h->discovered_messages[i];
        u8 ep = (u8)m;
        u8 ty = (u8)(m >> 16);
        u8 param = (u8)(m >> 24);
        u32 data_lo = (u32)(m >> 32);
        if (ep != SEP_CSR_EP_DISCOVER || param != WIN_SEP_EP_PNON)
            continue;
        if (ty == SEP_CSR_DISCOVER_DESCRIPTOR && data_lo == WIN_PNON_FOURCC)
            have_desc = true;
        else if (ty == SEP_CSR_DISCOVER_CONFIG && data_lo == WIN_PNON_LAYOUT_7)
            have_cfg = true;
    }
    return have_desc && have_cfg;
}

static void win_drain_discovery(const struct sep_csr_transport *tp, struct sep_csr_handoff *h,
                                u32 wait_us)
{
    u64 start = ticks_to_usecs(get_ticks());
    for (unsigned int i = 0; i < 64u; i++) {
        if (win_discover_pnon_layout7(h))
            return;
        u64 elapsed = ticks_to_usecs(get_ticks()) - start;
        if (elapsed >= wait_us)
            return;
        struct asc_message msg = {0};
        if (!asc_recv_timeout(win_asc, &msg, (u32)(wait_us - elapsed)))
            return;
        if (sep_csr_handle_async_msg(tp, h, msg.msg0, msg.msg1))
            return;
    }
}

void hv_windows_secboot_set_mu_verdict(uint32_t verdict)
{
    win_mu_verdict = verdict;
    win_mu_verdict_set = true;
}

void hv_windows_secboot_set_nvstore(const void *data, uint32_t size, uint32_t generation)
{
    if (win_nvstore_staging) {
        free(win_nvstore_staging);
        win_nvstore_staging = NULL;
        win_nvstore_staging_size = 0;
        win_nvstore_generation = 0;
    }
    if (!data || size != AURA_AUTHVARS_STORE_SIZE)
        return;
    u8 *copy = malloc(size);
    if (!copy) {
        printf("HV secboot: failed to stage %u-byte authvars store\n", size);
        return;
    }
    memcpy(copy, data, size);
    win_nvstore_staging = copy;
    win_nvstore_staging_size = size;
    win_nvstore_generation = generation;
}

bool hv_windows_secboot_has_nvstore(uint32_t *out_size, uint32_t *out_generation)
{
    if (!win_nvstore_staging || !win_nvstore_staging_size)
        return false;
    if (out_size)
        *out_size = win_nvstore_staging_size;
    if (out_generation)
        *out_generation = win_nvstore_generation;
    return true;
}

int hv_windows_secboot_attach_sep(void)
{
    if (win_sep_attach_attempted)
        return 0;
    win_sep_attach_attempted = true;

    /* Always capture raw iBoot LocalPolicy IM4M if present in ADT. */
    win_load_lpol_from_adt();

    /*
     * On boards where AppleMesaBio owns SEP's one-shot warm mailbox registration,
     * never touch SEP mailbox/DART/xART here.
     */
#ifdef WINDOWS_TOUCHID
    bool sep_owned_by_mesa = hv_sep_j804_ready() || hv_sep_j804_board_supported();
#else
    bool sep_owned_by_mesa =
        hv_sep_j804_ready() || (chip_id == T8152 && hv_sep_j804_board_supported());
#endif
    if (sep_owned_by_mesa) {
#ifdef WINDOWS_TOUCHID
        if (!hv_standalone_mu_active() && chip_id != T8152 && hv_sep_j804_board_supported()) {
            bool started_here = !nvme_session_live();
            if (!started_here || nvme_init()) {
                win_preload_esp_authvars_while_up(NULL);
                if (hv_sep_j804_snapshot_xart_nvme() < 0)
                    printf("HV secboot: Touch ID xART snapshot unavailable (non-fatal)\n");
                if (started_here) {
                    if (chip_id == T8142 || chip_id == T6050 || chip_id == T6051)
                        (void)win_t8142_nvme_quiesce_shutdown();
                    else
                        (void)nvme_shutdown();
                }
            } else {
                printf("HV secboot: NVMe init failed during Touch ID xART snapshot (non-fatal)\n");
            }
        }
#endif
        win_sep_deferred_j804 = true;
        printf("HV secboot: SEP owned by AppleMesaBio; deferring EL2 SEP attach\n");
        return 0;
    }

    bool required = secboot_sep_required();
    if (!adt)
        return required ? -1 : 0;

    int sep_adt = adt_path_offset(adt, "/arm-io/sep");
    if (sep_adt < 0) {
        printf("HV secboot: /arm-io/sep absent in ADT; running software MBL only\n");
        return required ? -1 : 0;
    }

    u64 lpol_pa = 0, lpol_sz = 0, ibot_pa = 0, ibot_sz = 0;
    if (!win_read_manifest_prop("lpol", &lpol_pa, &lpol_sz) ||
        !win_read_manifest_prop("ibot", &ibot_pa, &ibot_sz)) {
        printf("HV secboot: /chosen/boot-object-manifests/{lpol,ibot} unavailable; skipping SEP\n");
        return required ? -1 : 0;
    }

    bool has_sepfw_booted = adt_getprop(adt, sep_adt, "sepfw-booted", NULL) != NULL;
    u64 fw[2] = {0, 0};
    int fw_len = 0;
    int mmap = adt_path_offset(adt, "/chosen/memory-map");
    if (mmap >= 0)
        fw_len = adt_getprop_copy(adt, mmap, "SEPFW", fw, sizeof(fw));
    bool is_cold = sep_csr_sep_is_cold(has_sepfw_booted, fw_len, fw);
    if (!has_sepfw_booted && !is_cold) {
        printf("HV secboot: SEP not booted and SEPFW unusable; skipping SEP attach\n");
        return required ? -1 : 0;
    }
    if (is_cold &&
        ((fw[0] & (SZ_16K - 1)) || fw[1] > (1ULL << 32) || !dram_range_valid(fw[0], fw[1]))) {
        printf("HV secboot: cold SEPFW range invalid; skipping SEP attach\n");
        return required ? -1 : 0;
    }

    if (win_load_xarm_nvme(&win_xarm_store)) {
        printf("HV secboot: read-only xART snapshot unavailable; skipping SEP attach\n");
        return required ? -1 : 0;
    }

    const size_t total_dma = SEP_HANDOFF_TOTAL_SIZE + 2u * WIN_PNON_ALLOC_SPAN;
    win_dma_region = memalign(SZ_16K, total_dma);
    if (!win_dma_region) {
        printf("HV secboot: failed to allocate %zu-byte EL2 SEP DMA region\n", total_dma);
        sep_xarm_free(&win_xarm_store);
        return required ? -1 : 0;
    }
    memset(win_dma_region, 0, total_dma);

    bool m1 = is_m1_sep_chip();
    u32 shmem_size = m1 ? SEP_HANDOFF_SHMEM_SIZE_M1 : SEP_HANDOFF_SHMEM_SIZE_DEFAULT;
    u64 iova_base = m1 ? SEP_HANDOFF_NO_WINDOW_IOVA_BASE : SEP_HANDOFF_DEFAULT_IOVA_BASE;

    sep_csr_layout_region(&win_sep_handoff, (u64)win_dma_region, iova_base, shmem_size);
    win_pnon_in_pa = (u64)win_dma_region + SEP_HANDOFF_TOTAL_SIZE;
    win_pnon_in_iova = iova_base + SEP_HANDOFF_TOTAL_SIZE;
    win_pnon_out_pa = win_pnon_in_pa + WIN_PNON_ALLOC_SPAN;
    win_pnon_out_iova = win_pnon_in_iova + WIN_PNON_ALLOC_SPAN;

    if (sep_csr_build_shmem((void *)win_sep_handoff.shmem_pa, win_sep_handoff.shmem_size,
                            m1 ? "CNIP" : "CINP", (const void *)lpol_pa, (size_t)lpol_sz,
                            (const void *)ibot_pa, (size_t)ibot_sz)) {
        printf("HV secboot: sep_csr_build_shmem failed\n");
        goto fail_before_sep;
    }

    win_dart = dart_init_adt("/arm-io/dart-sep", 0, 0, false);
    if (!win_dart)
        win_dart = dart_gen3_init_adt_cold("/arm-io/dart-sep", 0, 0);
    if (!win_dart) {
        printf("HV secboot: /arm-io/dart-sep SID 0 unavailable; skipping SEP attach\n");
        goto fail_before_sep;
    }

    if (dart_map(win_dart, iova_base, win_dma_region, total_dma)) {
        printf("HV secboot: dart_map for SEP DMA region failed\n");
        goto fail_before_sep;
    }

    win_sep_handoff.boot_timeout_us = SEP_CSR_BOOT_TIMEOUT_US;
    if (is_cold) {
        u64 fw_iova = iova_base + total_dma;
        size_t fw_mapped = ALIGN_UP((size_t)fw[1], SZ_16K);
        if ((fw_iova >> 12) > 0xffffffffULL ||
            dart_map(win_dart, fw_iova, (void *)fw[0], fw_mapped)) {
            printf("HV secboot: dart_map for cold SEPFW failed\n");
            goto fail_before_sep;
        }
        win_sep_handoff.cold_fw_iova = fw_iova;
        printf("HV secboot: cold SEP boot (SEPFW 0x%lx+0x%lx at IOVA 0x%lx)\n", fw[0], fw[1],
               fw_iova);
    }

    memset(&win_xarm_ctx, 0, sizeof(win_xarm_ctx));
    win_xarm_ctx.store = &win_xarm_store;
    win_xarm_ctx.xarm_in = (void *)win_sep_handoff.xarm_in_pa;
    win_xarm_ctx.xarm_out = (void *)win_sep_handoff.xarm_out_pa;

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0) {
        u32 ulen = 0;
        const char *uuid_str = adt_getprop(adt, chosen, "apfs-preboot-uuid", &ulen);
        if (uuid_str && ulen > 0) {
            int slen = (int)ulen;
            if (uuid_str[slen - 1] == '\0')
                slen--;
            win_xarm_ctx.has_os_uuid = !sep_xarm_parse_uuid(uuid_str, slen, win_xarm_ctx.os_uuid);
        }
    }

    memset((void *)win_sep_handoff.xarm_out_pa, SEP_XARM_POISON_OUT, win_sep_handoff.xarm_size);
    dc_cvac_range((void *)win_sep_handoff.shmem_pa, win_sep_handoff.shmem_size);
    dc_cvac_range((void *)win_sep_handoff.xarm_out_pa, win_sep_handoff.xarm_size);

    win_asc = asc_init("/arm-io/sep");
    if (!win_asc) {
        printf("HV secboot: asc_init(/arm-io/sep) failed\n");
        goto fail_before_sep;
    }

    struct sep_csr_transport tp = {
        .ctx = win_asc,
        .xarm_ctx = &win_xarm_ctx,
    };

    win_control_tag = 1u;
    if (sep_csr_register_shmem(&tp, &win_sep_handoff)) {
        printf("HV secboot: SEP shmem registration failed\n");
        goto fail_after_sep;
    }
    if (sep_csr_register_ool(&tp, &win_sep_handoff, SEP_CSR_EP_XARM, win_sep_handoff.xarm_in_iova,
                             win_sep_handoff.xarm_size, win_sep_handoff.xarm_out_iova,
                             win_sep_handoff.xarm_size, &win_control_tag)) {
        printf("HV secboot: SEP EP_XARM OOL registration failed\n");
        goto fail_after_sep;
    }
    win_sep_handoff.flags |= SEP_HANDOFF_FLAG_XARM_OOL_LIVE;

    if (sep_xarm_release_query(&tp, &win_sep_handoff)) {
        printf("HV secboot: SEP xARM deferred query release failed\n");
        goto fail_after_sep;
    }
    if (sep_csr_wait_endpoint(&tp, &win_sep_handoff, SEP_CSR_EP_SKS, 5000000u)) {
        printf("HV secboot: timed out waiting for SEP EP_SKS\n");
        goto fail_after_sep;
    }
    if (sep_csr_register_ool(&tp, &win_sep_handoff, SEP_CSR_EP_SKS, win_sep_handoff.sks_in_iova,
                             win_sep_handoff.sks_size, win_sep_handoff.sks_out_iova,
                             SEP_HANDOFF_SKS_OUT_DECLARED, &win_control_tag)) {
        printf("HV secboot: SEP EP_SKS OOL registration failed\n");
        goto fail_after_sep;
    }
    win_sep_handoff.flags |= SEP_HANDOFF_FLAG_SKS_OOL_LIVE;

    /* Capture any trailing endpoint advertisements (such as EP_PNON) and register PNON if found. */
    win_drain_discovery(&tp, &win_sep_handoff, 100000u);
    if (win_discover_pnon_layout7(&win_sep_handoff)) {
        if (!sep_csr_register_ool(&tp, &win_sep_handoff, WIN_SEP_EP_PNON, win_pnon_in_iova,
                                  WIN_PNON_IN_DECLARED, win_pnon_out_iova, WIN_PNON_OUT_DECLARED,
                                  &win_control_tag)) {
            win_pnon_live = true;
        } else {
            printf("HV secboot: SEP EP_PNON OOL registration failed (continuing without PNON)\n");
        }
    }

    printf("HV secboot: SEP attached ratchet-open (eps=%u, xarm_reqs=%u, refused=%u, pnon=%s)\n",
           win_sep_handoff.discovered_endpoint_count, win_xarm_ctx.log_count, win_xarm_ctx.refused,
           win_pnon_live ? "live" : "absent");
    return 0;

fail_before_sep:
    /* SEP was never contacted: safe to release temporary xART/DMA memory cleanly. */
    if (win_dart) {
        dart_shutdown(win_dart);
        win_dart = NULL;
    }
    free(win_dma_region);
    win_dma_region = NULL;
    sep_xarm_free(&win_xarm_store);
    memset(&win_sep_handoff, 0, sizeof(win_sep_handoff));
    return required ? -1 : 0;

fail_after_sep:
    /* SEP already received shmem: keep DMA and DART resident so SEP never DMAs into freed RAM. */
    printf("HV secboot: SEP attach incomplete (flags=0x%x); continuing without live SKS\n",
           win_sep_handoff.flags);
    return required ? -1 : 0;
}

static int win_build_handoff_common(const void *mu_image, size_t mu_size, u64 guest_ram_base,
                                    u64 guest_ram_size, u64 nvstore_pa, u32 nvstore_size,
                                    u32 nvstore_gen)
{
    if (!mu_image || !mu_size || mu_size > UINT32_MAX)
        return -1;

    win_load_lpol_from_adt();

    if (!win_mbl_buf) {
        win_mbl_buf = memalign(SZ_16K, SZ_16K);
        if (!win_mbl_buf)
            return -1;
    }
    memset(win_mbl_buf, 0, SZ_16K);

    if (guest_ram_size) {
        win_guest_ram_base = guest_ram_base;
        win_guest_ram_size = guest_ram_size;
    }

    u8 policy = AURA_SECBOOT_POLICY_OFF;
    u8 state = AURA_SECBOOT_STATE_UNVERIFIED;
    u8 s1_flav = AURA_SECBOOT_FLAVOUR_DEV;
    u8 s2_flav = AURA_SECBOOT_FLAVOUR_DEV;
    bool enforcing = false;
    secboot_get_windows_summary(&policy, &state, &s1_flav, &s2_flav, &enforcing);

    static const char *const pol_names[3] = {"off", "audit", "enforce"};
    static const char *const state_names[3] = {"unverified", "partial", "verified"};
    static const char *const flav_names[2] = {"dev", "secure"};
#ifdef ESP_STAGE2
    const char *stage_str = "stage2";
#else
    const char *stage_str = "aura";
#endif

    memset(&win_handoff, 0, sizeof(win_handoff));
    win_handoff.magic = AURA_WIN_SECBOOT_MAGIC;
    win_handoff.version = AURA_WIN_SECBOOT_VERSION;
    win_handoff.total_size = sizeof(win_handoff);
    win_handoff.flags = AURA_SECBOOT_FLAG_STAGE_INFO_VALID | AURA_SECBOOT_FLAG_CSR_OPEN;
    if (enforcing)
        win_handoff.flags |= AURA_SECBOOT_FLAG_ENFORCING;
    if (win_sep_deferred_j804)
        win_handoff.flags |= AURA_SECBOOT_FLAG_SEP_DEFERRED_J804;
    if (win_sep_handoff.flags & SEP_HANDOFF_FLAG_SHMEM_LIVE)
        win_handoff.flags |= AURA_SECBOOT_FLAG_SEP_SHMEM_LIVE;
    if (win_sep_handoff.flags & SEP_HANDOFF_FLAG_XARM_OOL_LIVE)
        win_handoff.flags |= AURA_SECBOOT_FLAG_SEP_XARM_LIVE;
    if (win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE)
        win_handoff.flags |= AURA_SECBOOT_FLAG_SEP_SKS_LIVE;
    if (win_pnon_live)
        win_handoff.flags |= AURA_SECBOOT_FLAG_SEP_PNON_LIVE;
    if (win_lpol_buf && win_lpol_size)
        win_handoff.flags |= AURA_SECBOOT_FLAG_LPOL_VALID;
    if (nvstore_pa && nvstore_size)
        win_handoff.flags |= AURA_SECBOOT_FLAG_NVSTORE_PRELOAD;

    win_handoff.aura_policy = policy;
    win_handoff.aura_state = state;
    win_handoff.stage1_flavour = s1_flav;
    win_handoff.stage2_flavour = s2_flav;

    u32 mu_verdict = win_mu_verdict_set ? win_mu_verdict : AURA_VERDICT_MEASURED;
    win_handoff.mu_verdict = mu_verdict;
    win_handoff.hvc_call = AURA_WIN_SECBOOT_HVC_CALL;
    win_handoff.mbl_pa = (u64)win_mbl_buf;
    win_handoff.lpol_pa = (u64)win_lpol_buf;
    win_handoff.lpol_size = win_lpol_size;
    win_handoff.nvstore_pa = nvstore_pa;
    win_handoff.nvstore_size = nvstore_size;
    win_handoff.nvstore_generation = nvstore_gen;
    memcpy(win_handoff.csr_slot_uuid, sep_csr_slot_uuid, SEP_CSR_SLOT_UUID_LEN);

    const void *tbpm_ptr = NULL;
    u32 tbpm_len = 0;
    if (adt) {
        int chosen = adt_path_offset(adt, "/chosen");
        if (chosen >= 0) {
            u32 v = 0;
            if (ADT_GETPROP(adt, chosen, "secure-boot", &v) == sizeof(v))
                win_handoff.apple_secure_boot = v;
            v = 0;
            if (ADT_GETPROP(adt, chosen, "effective-security-mode-ap", &v) == sizeof(v))
                win_handoff.effective_security_mode_ap = v;
            tbpm_ptr = adt_getprop(adt, chosen, "trusted-boot-policy-measurement", &tbpm_len);
            if (tbpm_ptr && tbpm_len > 0) {
                size_t copy = tbpm_len < sizeof(win_handoff.tbpm) ? tbpm_len
                                                                  : sizeof(win_handoff.tbpm);
                memcpy(win_handoff.tbpm, tbpm_ptr, copy);
                win_handoff.flags |= AURA_SECBOOT_FLAG_TBPM_VALID;
            }
        }
        int asmb = adt_path_offset(adt, "/chosen/asmb");
        if (asmb >= 0) {
            u32 clen = 0;
            const void *coih = adt_getprop(adt, asmb, "lp-coih", &clen);
            if (coih && clen > 0) {
                size_t copy =
                    clen < sizeof(win_handoff.lp_coih) ? clen : sizeof(win_handoff.lp_coih);
                memcpy(win_handoff.lp_coih, coih, copy);
                win_handoff.flags |= AURA_SECBOOT_FLAG_LP_COIH_VALID;
            }
        }
    }

    sep_sha384(mu_image, mu_size, win_handoff.mu_sha384);

    /* Record initial Aura events into win_csr_log (CSR remains ratchet-open for Mu). */
    sep_csr_log_init(&win_csr_log);
    win_csr_locked = false;

    u32 stage_verdict =
        (state == AURA_SECBOOT_STATE_VERIFIED) ? AURA_VERDICT_VERIFIED : AURA_VERDICT_MEASURED;
    if (tbpm_ptr && tbpm_len > 0) {
        if (sep_csr_record_to(&win_csr_log, AURA_MBL_EVENT_STAGE1_INFO, stage_verdict,
                              "stage1-info", tbpm_ptr, (size_t)tbpm_len))
            return -1;
    }
    if (sep_csr_record_digest_to(&win_csr_log, AURA_MBL_EVENT_UBOOT, mu_verdict, "u-boot", mu_size,
                                 win_handoff.mu_sha384))
        return -1;

    char pol_str[128];
    int plen = snprintf(pol_str, sizeof(pol_str), "stage=%s;policy=%s;state=%s;flavour=%s",
                        stage_str, pol_names[policy < 3 ? policy : 0],
                        state_names[state < 3 ? state : 0], flav_names[s2_flav < 2 ? s2_flav : 0]);
    if (plen <= 0 || (size_t)plen >= sizeof(pol_str))
        return -1;
    if (sep_csr_record_to(&win_csr_log, AURA_MBL_EVENT_SECBOOT_POLICY, stage_verdict,
                          "secboot-policy", pol_str, (size_t)plen))
        return -1;

    if (!win_refresh_mbl_preview())
        return -1;

    win_prepared = true;
    win_sync_handoff_crc_and_mirrors();
    return 0;
}

int hv_windows_secboot_map_stage2(void)
{
    if (!win_prepared)
        return 0;

    if (win_mbl_buf) {
        u64 pa = (u64)win_mbl_buf;
        if (hv_t8152_allow(pa, pa, SZ_16K, true, "secboot-mbl") < 0 ||
            hv_map_hw_ro(pa, pa, SZ_16K) < 0) {
            printf("HV secboot: failed to map RO MBL page 0x%lx\n", pa);
            return -1;
        }
    }
    if (win_lpol_buf && win_lpol_size) {
        u64 pa = (u64)win_lpol_buf;
        u64 sz = ALIGN_UP((u64)win_lpol_size, SZ_16K);
        if (hv_t8152_allow(pa, pa, sz, true, "secboot-lpol") < 0 ||
            hv_map_hw_ro(pa, pa, sz) < 0) {
            printf("HV secboot: failed to map RO lpol 0x%lx+0x%lx\n", pa, sz);
            return -1;
        }
    }
    return 0;
}

int hv_windows_secboot_prepare(void *guest_adt, size_t *guest_adt_size, size_t guest_adt_cap,
                               const void *mu_image, size_t mu_size, uint64_t guest_ram_base,
                               uint64_t guest_ram_size, uint64_t nvstore_pa)
{
    if (!guest_adt || !guest_adt_size || !mu_image || !mu_size)
        return -1;

    u32 nv_size = 0;
    u32 nv_gen = 0;
    if (win_nvstore_staging && win_nvstore_staging_size == AURA_AUTHVARS_STORE_SIZE && nvstore_pa) {
        memcpy((void *)nvstore_pa, win_nvstore_staging, win_nvstore_staging_size);
        dc_civac_range((void *)nvstore_pa, win_nvstore_staging_size);
        sysop("dsb sy");
        nv_size = win_nvstore_staging_size;
        nv_gen = win_nvstore_generation;
        free(win_nvstore_staging);
        win_nvstore_staging = NULL;
        win_nvstore_staging_size = 0;
    } else {
        nvstore_pa = 0;
    }

    win_guest_adt_handoff_pa = 0;
    if (win_build_handoff_common(mu_image, mu_size, guest_ram_base, guest_ram_size, nvstore_pa,
                                 nv_size, nv_gen) < 0)
        return -1;

    if (!hv_windows_adt_set_or_insert(guest_adt, guest_adt_size, guest_adt_cap, "/chosen",
                                      AURA_WIN_SECBOOT_ADT_PROP, &win_handoff,
                                      sizeof(win_handoff))) {
        printf("HV secboot: failed to insert /chosen/%s\n", AURA_WIN_SECBOOT_ADT_PROP);
        return -1;
    }

    int gchosen = adt_path_offset(guest_adt, "/chosen");
    if (gchosen >= 0) {
        u32 plen = 0;
        const void *ptr = adt_getprop(guest_adt, gchosen, AURA_WIN_SECBOOT_ADT_PROP, &plen);
        if (ptr && plen == sizeof(win_handoff))
            win_guest_adt_handoff_pa = (u64)ptr;
    }

    if (hv_windows_secboot_map_stage2() < 0)
        return -1;

    printf("HV secboot: handoff ready (flags=0x%x, mbl=%uB/%u ev, lpol=%uB, nvstore=%uB)\n",
           win_handoff.flags, win_handoff.mbl_size, win_handoff.mbl_event_count,
           win_handoff.lpol_size, win_handoff.nvstore_size);
    return 0;
}

uint64_t hv_windows_secboot_proxy_prepare(uint64_t mu_pa, uint64_t mu_size, uint64_t nvstore_pa,
                                          uint64_t nvstore_size)
{
    if (!mu_pa || !mu_size || mu_size > (512ULL << 20) || !dram_range_valid(mu_pa, mu_size)) {
        printf("HV secboot: proxy prepare rejected invalid Mu range 0x%lx+0x%lx\n", mu_pa, mu_size);
        return 0;
    }
    if (nvstore_pa) {
        if (nvstore_size != AURA_AUTHVARS_STORE_SIZE || !dram_range_valid(nvstore_pa, nvstore_size))
            return 0;
    } else {
        nvstore_size = 0;
    }

    if (hv_windows_secboot_attach_sep() < 0)
        return 0;

    if (!win_proxy_handoff_buf) {
        win_proxy_handoff_buf = memalign(SZ_16K, SZ_16K);
        if (!win_proxy_handoff_buf)
            return 0;
        memset(win_proxy_handoff_buf, 0, SZ_16K);
    }

    u64 handed_nv_pa = 0;
    u32 handed_nv_size = 0;
    u32 handed_nv_gen = 0;
    if (nvstore_pa && nvstore_size == AURA_AUTHVARS_STORE_SIZE && win_nvstore_staging &&
        win_nvstore_staging_size == AURA_AUTHVARS_STORE_SIZE) {
        memcpy((void *)nvstore_pa, win_nvstore_staging, AURA_AUTHVARS_STORE_SIZE);
        dc_cvac_range((void *)nvstore_pa, AURA_AUTHVARS_STORE_SIZE);
        sysop("dsb sy");
        handed_nv_pa = nvstore_pa;
        handed_nv_size = AURA_AUTHVARS_STORE_SIZE;
        handed_nv_gen = win_nvstore_generation;
    }

    win_guest_adt_handoff_pa = 0;
    if (win_build_handoff_common((const void *)mu_pa, (size_t)mu_size, 0, 0, handed_nv_pa,
                                 handed_nv_size, handed_nv_gen) < 0)
        return 0;

    printf("HV secboot: proxy handoff ready at 0x%lx (flags=0x%x, mbl=%uB/%u ev, lpol=%uB, nvstore=%uB/gen=%u)\n",
           (u64)win_proxy_handoff_buf, win_handoff.flags, win_handoff.mbl_size,
           win_handoff.mbl_event_count, win_handoff.lpol_size, win_handoff.nvstore_size,
           win_handoff.nvstore_generation);
    return (u64)win_proxy_handoff_buf;
}

void hv_windows_secboot_guest_enter(const struct boot_args *gba)
{
    if (!win_prepared)
        return;

    if (gba && gba->phys_base && gba->mem_size) {
        win_guest_ram_base = gba->phys_base;
        win_guest_ram_size = gba->mem_size;
        if (!win_guest_adt_handoff_pa && gba->devtree && gba->devtree_size > 0 &&
            gba->devtree_size <= (4UL << 20)) {
            u64 gadt_pa = (u64)gba->devtree - gba->virt_base + gba->phys_base;
            if (guest_pa_valid(gadt_pa, gba->devtree_size)) {
                int gchosen = adt_path_offset((const void *)gadt_pa, "/chosen");
                if (gchosen >= 0) {
                    u32 plen = 0;
                    const void *ptr = adt_getprop((const void *)gadt_pa, gchosen,
                                                  AURA_WIN_SECBOOT_ADT_PROP, &plen);
                    if (ptr && plen == sizeof(win_handoff))
                        win_guest_adt_handoff_pa = (u64)ptr;
                }
            }
        }
    }

    if (hv_windows_secboot_map_stage2() < 0)
        printf("HV secboot: WARNING: Stage-2 RO mapping failed at guest entry\n");
}

/* ---- Read-only PNON (EP 0x15) helper ---- */

static bool pnon_op_allowed(u32 op)
{
    return op == WIN_PNON_OP_BLESSED || op == WIN_PNON_OP_OIC || op == WIN_PNON_OP_BOOTED_LP ||
           op == WIN_PNON_OP_STATE_READ;
}

static s64 win_pnon_read_ro(u32 op, u64 out_pa, u64 out_cap, u64 *out_written)
{
    if (!pnon_op_allowed(op))
        return SB_EACCES;
    if (!win_pnon_live || !win_asc || !win_pnon_in_pa || !win_pnon_out_pa)
        return SB_ENODEV;

    u8 *in_buf = (u8 *)win_pnon_in_pa;
    u8 *out_buf = (u8 *)win_pnon_out_pa;

    memset(in_buf, 0, WIN_PNON_HEADER_LEN);
    u32 magic = WIN_PNON_REQ_MAGIC;
    memcpy(in_buf + 0u, &magic, sizeof(magic));
    memcpy(in_buf + 4u, &op, sizeof(op));

    memset(out_buf, WIN_PNON_POISON_BYTE, WIN_PNON_OUT_DECLARED);
    dc_cvac_range(in_buf, WIN_PNON_HEADER_LEN);
    dc_cvac_range(out_buf, WIN_PNON_OUT_DECLARED);
    sysop("dsb sy");

    struct asc_message tx = {
        .msg0 = (u64)WIN_SEP_EP_PNON | ((u64)WIN_PNON_CALL_TAG << 8) |
                ((u64)WIN_PNON_HEADER_LEN << 32),
        .msg1 = 0,
    };
    if (!asc_send(win_asc, &tx))
        return SB_EIO;

    struct sep_csr_transport tp = {
        .ctx = win_asc,
        .xarm_ctx = &win_xarm_ctx,
    };

    u64 start = ticks_to_usecs(get_ticks());
    for (unsigned int tries = 0; tries < 128u; tries++) {
        u64 elapsed = ticks_to_usecs(get_ticks()) - start;
        if (elapsed >= WIN_SKS_TIMEOUT_US)
            return SB_EIO;
        struct asc_message rx = {0};
        if (!asc_recv_timeout(win_asc, &rx, (u32)(WIN_SKS_TIMEOUT_US - elapsed)))
            return SB_EIO;
        u8 rep = (u8)rx.msg0;
        if (rep != WIN_SEP_EP_PNON) {
            if (sep_csr_handle_async_msg(&tp, &win_sep_handoff, rx.msg0, rx.msg1))
                return SB_EIO;
            continue;
        }
        u8 rtag = (u8)(rx.msg0 >> 8);
        u8 status = (u8)(rx.msg0 >> 16);
        u8 param = (u8)(rx.msg0 >> 24);
        u32 rlen = (u32)(rx.msg0 >> 32);
        if (rtag != WIN_PNON_CALL_TAG)
            continue;
        if (status != 0 || param != 0 || rlen < WIN_PNON_HEADER_LEN || rlen > WIN_PNON_OUT_DECLARED)
            return SB_EIO;

        dc_civac_range(out_buf, rlen);
        sysop("dsb sy");

        u32 resp_magic = 0, resp_res = 0;
        memcpy(&resp_magic, out_buf + 0u, sizeof(resp_magic));
        memcpy(&resp_res, out_buf + 4u, sizeof(resp_res));
        if (resp_magic != WIN_PNON_RESP_MAGIC || resp_res != 0)
            return SB_EIO;

        if (out_cap < rlen) {
            *out_written = rlen;
            return SB_ENOSPC;
        }
        if (!guest_pa_valid(out_pa, rlen))
            return SB_EINVAL;

        memcpy((void *)out_pa, out_buf, rlen);
        dc_civac_range((void *)out_pa, rlen);
        sysop("dsb sy");
        *out_written = rlen;
        return 0;
    }

    return SB_EIO;
}

/* ---- Read-only SKS system-key (oskgp / oskc2) helpers ---- */

static bool syskey_readonly_allowed(u32 skt, u32 skg)
{
    return (skt == 1u && skg == 1u) || /* SIK factory */
           (skt == 2u && skg == 2u) || /* UIK committed */
           (skt == 6u && skg == 2u) || /* OIK committed */
           (skt == 9u && skg == 2u) || /* DAK committed */
           (skt == 10u && skg == 2u);  /* SDAK committed */
}

/*
 * Canonical key-sorted DER SET OF SEQUENCE for SKS PERFORM_OPERATION:
 *   oskgp: { ("o", "oskgp"), ("skg", INT), ("skt", INT) }
 *   oskc2: { ("o", "oskc2"), [optional ("salt", OCTET)], ("skg", INT), ("skt", INT) }
 * Keys are strictly sorted lexicographically: "o" < "salt" < "skg" < "skt".
 * All lengths fit short-form DER (< 128).
 */
static int build_syskey_der(bool is_cert, u32 skt, u32 skg, const u8 *salt, u32 salt_len, u8 *out,
                            size_t out_cap, size_t *out_len)
{
    if (!syskey_readonly_allowed(skt, skg))
        return -1;
    if (!is_cert && salt_len != 0)
        return -1;
    if (salt_len > 32u)
        return -1;

    /* 12 ("o") + optional (10 + salt_len) ("salt") + 10 ("skg") + 10 ("skt") */
    size_t inner = 12u + (salt_len ? (10u + salt_len) : 0u) + 10u + 10u;
    if (inner >= 128u || 2u + inner > out_cap)
        return -1;

    size_t pos = 0;
    out[pos++] = 0x31u; /* SET */
    out[pos++] = (u8)inner;

    /* ("o", "oskgp" | "oskc2") */
    out[pos++] = 0x30u;
    out[pos++] = 0x0au;
    out[pos++] = 0x0cu;
    out[pos++] = 0x01u;
    out[pos++] = 'o';
    out[pos++] = 0x0cu;
    out[pos++] = 0x05u;
    memcpy(out + pos, is_cert ? "oskc2" : "oskgp", 5u);
    pos += 5u;

    /* Optional ("salt", OCTET STRING) */
    if (salt_len) {
        out[pos++] = 0x30u;
        out[pos++] = (u8)(8u + salt_len);
        out[pos++] = 0x0cu;
        out[pos++] = 0x04u;
        memcpy(out + pos, "salt", 4u);
        pos += 4u;
        out[pos++] = 0x04u;
        out[pos++] = (u8)salt_len;
        memcpy(out + pos, salt, salt_len);
        pos += salt_len;
    }

    /* ("skg", INTEGER) */
    out[pos++] = 0x30u;
    out[pos++] = 0x08u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x03u;
    memcpy(out + pos, "skg", 3u);
    pos += 3u;
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = (u8)skg;

    /* ("skt", INTEGER) */
    out[pos++] = 0x30u;
    out[pos++] = 0x08u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x03u;
    memcpy(out + pos, "skt", 3u);
    pos += 3u;
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = (u8)skt;

    *out_len = pos;
    return 0;
}

static size_t der_len_size(size_t n)
{
    if (n < 128u)
        return 1u;
    if (n < 256u)
        return 2u;
    return 3u;
}

static int der_put_len(u8 *out, size_t *pos, size_t cap, size_t n)
{
    if (n < 128u) {
        if (*pos + 1u > cap)
            return -1;
        out[(*pos)++] = (u8)n;
        return 0;
    }
    if (n < 256u) {
        if (*pos + 2u > cap)
            return -1;
        out[(*pos)++] = 0x81u;
        out[(*pos)++] = (u8)n;
        return 0;
    }
    if (n < 65536u) {
        if (*pos + 3u > cap)
            return -1;
        out[(*pos)++] = 0x82u;
        out[(*pos)++] = (u8)(n >> 8);
        out[(*pos)++] = (u8)(n & 0xffu);
        return 0;
    }
    return -1;
}

/*
 * Canonical key-sorted DER SET OF SEQUENCE for ephemeral in-RAM ref-key creation:
 *   { ("bc", INT(bc)), ("kt", INT(kt)), ("o", UTF8("oc")) }
 * Keys sorted strictly lexicographically: "bc" < "kt" < "o".
 */
static int build_ephem_refkey_create_der(u32 bc, u32 kt, u8 *out, size_t cap, size_t *out_len)
{
    if (bc > 127u || kt > 127u || cap < 29u)
        return -1;
    size_t pos = 0;
    out[pos++] = 0x31u; /* SET */
    out[pos++] = 27u;

    /* ("bc", INTEGER) */
    out[pos++] = 0x30u;
    out[pos++] = 0x07u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x02u;
    out[pos++] = 'b';
    out[pos++] = 'c';
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = (u8)bc;

    /* ("kt", INTEGER) */
    out[pos++] = 0x30u;
    out[pos++] = 0x07u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x02u;
    out[pos++] = 'k';
    out[pos++] = 't';
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = (u8)kt;

    /* ("o", UTF8("oc")) */
    out[pos++] = 0x30u;
    out[pos++] = 0x07u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x01u;
    out[pos++] = 'o';
    out[pos++] = 0x0cu;
    out[pos++] = 0x02u;
    out[pos++] = 'o';
    out[pos++] = 'c';

    *out_len = pos;
    return 0;
}

/*
 * Canonical key-sorted DER SET OF SEQUENCE for read-only SKS oska(DAK):
 *   { ("o", UTF8("oska")), ("rk", DER(rk)), ("salt", OCTET(salt)), ("skg", INT(2)), ("skt", INT(9)) }
 * Keys sorted strictly lexicographically: "o" < "rk" < "salt" < "skg" < "skt".
 */
static int build_oska_dak_der(const u8 *rk, size_t rk_len, const u8 *salt, u32 salt_len, u8 *out,
                              size_t cap, size_t *out_len)
{
    if (!rk || !rk_len || rk_len > WIN_SKS_EPHEM_RK_CAP || !salt || salt_len < 16u ||
        salt_len > 32u)
        return -1;

    size_t rk_seq_inner = 4u + rk_len; /* 0c 02 'r' 'k' + raw DER rk */
    size_t rk_seq_total = 1u + der_len_size(rk_seq_inner) + rk_seq_inner;
    size_t salt_seq_inner = 8u + salt_len; /* 0c 04 "salt" 04 <len> <salt> */
    size_t salt_seq_total = 2u + salt_seq_inner;
    size_t set_inner = 11u + rk_seq_total + salt_seq_total + 10u + 10u;
    size_t total = 1u + der_len_size(set_inner) + set_inner;
    if (total > cap)
        return -1;

    size_t pos = 0;
    out[pos++] = 0x31u; /* SET */
    if (der_put_len(out, &pos, cap, set_inner))
        return -1;

    /* ("o", UTF8("oska")) */
    out[pos++] = 0x30u;
    out[pos++] = 0x09u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x01u;
    out[pos++] = 'o';
    out[pos++] = 0x0cu;
    out[pos++] = 0x04u;
    memcpy(out + pos, "oska", 4u);
    pos += 4u;

    /* ("rk", DER(rk)) */
    out[pos++] = 0x30u;
    if (der_put_len(out, &pos, cap, rk_seq_inner))
        return -1;
    out[pos++] = 0x0cu;
    out[pos++] = 0x02u;
    out[pos++] = 'r';
    out[pos++] = 'k';
    memcpy(out + pos, rk, rk_len);
    pos += rk_len;

    /* ("salt", OCTET(salt)) */
    out[pos++] = 0x30u;
    out[pos++] = (u8)salt_seq_inner;
    out[pos++] = 0x0cu;
    out[pos++] = 0x04u;
    memcpy(out + pos, "salt", 4u);
    pos += 4u;
    out[pos++] = 0x04u;
    out[pos++] = (u8)salt_len;
    memcpy(out + pos, salt, salt_len);
    pos += salt_len;

    /* ("skg", INTEGER(2)) */
    out[pos++] = 0x30u;
    out[pos++] = 0x08u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x03u;
    memcpy(out + pos, "skg", 3u);
    pos += 3u;
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = 2u;

    /* ("skt", INTEGER(9)) */
    out[pos++] = 0x30u;
    out[pos++] = 0x08u;
    out[pos++] = 0x0cu;
    out[pos++] = 0x03u;
    memcpy(out + pos, "skt", 3u);
    pos += 3u;
    out[pos++] = 0x02u;
    out[pos++] = 0x01u;
    out[pos++] = 9u;

    *out_len = pos;
    return 0;
}

static int build_sks_perform_op_image(u64 ts_us, s32 keybag, u32 envelope, const u8 *der,
                                      size_t der_len, u8 *out, size_t out_cap, size_t *out_len)
{
    if (!der || !der_len || der_len > WIN_SKS_MAX_DER_LEN)
        return -1;
    size_t body_len = (0x18u + der_len + 3u) & ~(size_t)3u;
    size_t total_len = SEP_CSR_V1_HEADER_WIRE + body_len;
    if (total_len > WIN_SKS_MAX_IMG_LEN || total_len > out_cap)
        return -1;

    memset(out, 0, total_len);
    u32 hdr_sz = SEP_CSR_V1_HEADER_SIZE;
    memcpy(out, &hdr_sz, sizeof(hdr_sz));

    u8 *hdr = out + 4u;
    u32 ver = 1u;
    memcpy(hdr + 0x10u, &ver, sizeof(ver));
    memcpy(hdr + 0x14u, &ts_us, sizeof(ts_us));

    u8 *body = out + SEP_CSR_V1_HEADER_WIRE;
    u64 client_id = SEP_CSR_SKS_CLIENT_ID;
    u32 kb = (u32)keybag;
    u32 env = envelope;
    u32 dlen = (u32)der_len;
    memcpy(body + 0x04u, &client_id, sizeof(client_id));
    memcpy(body + 0x0cu, &kb, sizeof(kb));
    memcpy(body + 0x10u, &env, sizeof(env));
    memcpy(body + 0x14u, &dlen, sizeof(dlen));
    memcpy(body + 0x18u, der, der_len);

    const size_t hdr_span = SEP_CSR_V1_DIGEST_END - SEP_CSR_V1_DIGEST_START;
    u8 mac[SEP_CSR_SHA256_LEN];
    memcpy(win_sks_mac_in, hdr + SEP_CSR_V1_DIGEST_START, hdr_span);
    memcpy(win_sks_mac_in + hdr_span, body, body_len);
    aura_sha256(win_sks_mac_in, hdr_span + body_len, mac);
    memcpy(hdr, mac, 16u);

    *out_len = total_len;
    return 0;
}

static s64 win_sks_perform_op_buf(s32 keybag, u32 envelope, const u8 *der, size_t der_len,
                                  void *dst_buf, u64 dst_cap, bool is_guest, u64 *out_written,
                                  bool *enclave_refused, s8 *out_mbox_status, s32 *out_op_status)
{
    *enclave_refused = false;
    if (out_mbox_status)
        *out_mbox_status = 0;
    if (out_op_status)
        *out_op_status = 0;

    u8 *sks_in = (u8 *)win_sep_handoff.sks_in_pa;
    u8 *sks_out = (u8 *)win_sep_handoff.sks_out_pa;

    size_t img_len = 0;
    if (build_sks_perform_op_image(ticks_to_usecs(get_ticks()), keybag, envelope, der, der_len,
                                   sks_in, win_sep_handoff.sks_size, &img_len))
        return SB_EINVAL;

    memset(sks_out, 0, SEP_HANDOFF_SKS_OUT_DECLARED);
    dc_cvac_range(sks_in, img_len);
    dc_cvac_range(sks_out, SEP_HANDOFF_SKS_OUT_DECLARED);
    sysop("dsb sy");

    u8 seq_wire = sep_csr_sks_seq_wire(win_sep_handoff.sks_seq++);
    struct asc_message tx = {
        .msg0 = (u64)SEP_CSR_EP_SKS | ((u64)WIN_SKS_OP_PERFORM_OP << 8) | ((u64)seq_wire << 16) |
                ((u64)(u16)img_len << 48),
        .msg1 = 0,
    };
    if (!asc_send(win_asc, &tx))
        return SB_EIO;

    struct sep_csr_transport tp = {
        .ctx = win_asc,
        .xarm_ctx = &win_xarm_ctx,
    };

    s64 ret = SB_EIO;
    u64 start = ticks_to_usecs(get_ticks());
    for (unsigned int tries = 0; tries < 128u; tries++) {
        u64 elapsed = ticks_to_usecs(get_ticks()) - start;
        if (elapsed >= WIN_SKS_TIMEOUT_US)
            break;
        struct asc_message rx = {0};
        if (!asc_recv_timeout(win_asc, &rx, (u32)(WIN_SKS_TIMEOUT_US - elapsed)))
            break;
        u8 rep = (u8)rx.msg0;
        if (rep != SEP_CSR_EP_SKS) {
            if (sep_csr_handle_async_msg(&tp, &win_sep_handoff, rx.msg0, rx.msg1))
                break;
            continue;
        }
        u8 sel_raw = (u8)(rx.msg0 >> 8);
        u8 rseq = (u8)(rx.msg0 >> 16);
        s8 mbox_status = (s8)(rx.msg0 >> 24);
        u16 resp_size = (u16)(rx.msg0 >> 48);

        if (!(sel_raw & SEP_CSR_SKS_REPLY_BIT) ||
            (sel_raw & ~SEP_CSR_SKS_REPLY_BIT) != WIN_SKS_OP_PERFORM_OP || rseq != seq_wire)
            continue;

        if (out_mbox_status)
            *out_mbox_status = mbox_status;
        if (mbox_status != 0) {
            *enclave_refused = true;
            ret = SB_EACCES;
            break;
        }
        if (resp_size < 4u || resp_size > SEP_HANDOFF_SKS_OUT_DECLARED) {
            ret = SB_EIO;
            break;
        }

        dc_civac_range(sks_out, resp_size);
        sysop("dsb sy");

        u32 hdr_size = 0;
        memcpy(&hdr_size, sks_out, sizeof(hdr_size));
        if (hdr_size < 0x14u || hdr_size > resp_size - 4u) {
            ret = SB_EIO;
            break;
        }
        size_t body_off = 4u + (size_t)hdr_size;
        if (resp_size - body_off < 8u) {
            ret = SB_EIO;
            break;
        }
        s32 op_status = 0;
        u32 blob_len = 0;
        memcpy(&op_status, sks_out + body_off, sizeof(op_status));
        memcpy(&blob_len, sks_out + body_off + 4u, sizeof(blob_len));
        if (out_op_status)
            *out_op_status = op_status;
        if (op_status != 0) {
            *enclave_refused = true;
            ret = SB_EACCES;
            break;
        }
        if (!blob_len || blob_len > resp_size - body_off - 8u) {
            ret = SB_EIO;
            break;
        }

        if (dst_cap < blob_len) {
            *out_written = blob_len;
            ret = SB_ENOSPC;
            break;
        }
        if (is_guest && !guest_pa_valid((u64)dst_buf, blob_len)) {
            ret = SB_EINVAL;
            break;
        }
        memcpy(dst_buf, sks_out + body_off + 8u, blob_len);
        if (is_guest) {
            dc_civac_range(dst_buf, blob_len);
            sysop("dsb sy");
        }
        *out_written = blob_len;
        ret = 0;
        break;
    }

    memset(sks_in, 0, img_len);
    memset(sks_out, 0, SEP_HANDOFF_SKS_OUT_DECLARED);
    dc_cvac_range(sks_in, img_len);
    dc_cvac_range(sks_out, SEP_HANDOFF_SKS_OUT_DECLARED);
    return ret;
}

static bool win_sks_ensure_ephem_refkey(void)
{
    if (win_ephem_refkey_len > 0)
        return true;
    if (win_ephem_refkey_tried)
        return false;
    win_ephem_refkey_tried = true;

    if (!(win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE) || !win_asc)
        return false;

    /*
     * Lazily mint a single same-boot ephemeral ref-key in SEP RAM (zero xART
     * writes; EP_XARM has no write path) so oska(DAK) can emit a full Header v0
     * hardware attestation carrying meta[11] sealedHashes.
     */
    static const struct {
        s32 handle;
        u32 env;
        u32 bc;
        u32 kt;
    } tries[] = {
        {SEP_CSR_SKS_BAG_NONE, WIN_SKS_ENVELOPE_V2, 6u, 5u},  /* Class F, Variant5 P-256 */
        {SEP_CSR_SKS_BAG_NONE, WIN_SKS_ENVELOPE_V2, 4u, 5u},  /* Class D, Variant5 P-256 */
        {0,                    WIN_SKS_ENVELOPE_V2, 6u, 5u},  /* Bag 0, Class F */
        {0,                    WIN_SKS_ENVELOPE_V2, 4u, 5u},  /* Bag 0, Class D */
        {SEP_CSR_SKS_BAG_NONE, WIN_SKS_ENVELOPE_V2, 12u, 5u}, /* Class F alt */
        {SEP_CSR_SKS_BAG_NONE, WIN_SKS_ENVELOPE_V3, 6u, 4u},  /* SEPOS 13.5 fallback */
    };

    for (size_t i = 0; i < sizeof(tries) / sizeof(tries[0]); i++) {
        size_t der_len = 0;
        if (build_ephem_refkey_create_der(tries[i].bc, tries[i].kt, win_sks_der_buf,
                                          sizeof(win_sks_der_buf), &der_len))
            continue;
        u64 written = 0;
        bool refused = false;
        s8 mbox_st = 0;
        s32 op_st = 0;
        s64 ret = win_sks_perform_op_buf(tries[i].handle, tries[i].env, win_sks_der_buf, der_len,
                                         win_ephem_refkey, sizeof(win_ephem_refkey), false,
                                         &written, &refused, &mbox_st, &op_st);
        if (ret == 0 && written > 0 && written <= sizeof(win_ephem_refkey)) {
            win_ephem_refkey_len = (size_t)written;
            win_ephem_refkey_handle = tries[i].handle;
            win_ephem_refkey_env = tries[i].env;
            printf("HV secboot: minted ephemeral SKS refkey (%zu B, bag=%d env=%u bc=%u kt=%u)\n",
                   win_ephem_refkey_len, tries[i].handle, tries[i].env, tries[i].bc, tries[i].kt);
            return true;
        }
        printf("HV secboot: ephem refkey try bag=%d env=%u bc=%u kt=%u -> ret=%ld mbox=%d op=%d\n",
               tries[i].handle, tries[i].env, tries[i].bc, tries[i].kt, (long)ret, (int)mbox_st,
               (int)op_st);
    }
    return false;
}

static s64 win_sks_attest_dak(u64 req_pa, u64 req_size, u64 *out_written)
{
    if (req_size != 0 && req_size != sizeof(struct aura_secboot_dak_req))
        return SB_EINVAL;
    if (!guest_pa_valid(req_pa, sizeof(struct aura_secboot_dak_req)))
        return SB_EINVAL;

    dc_civac_range((void *)req_pa, sizeof(struct aura_secboot_dak_req));
    sysop("dsb sy");
    struct aura_secboot_dak_req req;
    memcpy(&req, (const void *)req_pa, sizeof(req));
    if (req.salt_len < 16u || req.salt_len > 32u || !req.out_cap ||
        !guest_pa_valid(req.out_pa, req.out_cap))
        return SB_EINVAL;

    if (!(win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE) || !win_asc)
        return SB_ENODEV;

    if (!win_sks_ensure_ephem_refkey())
        return SB_ENOENT;

    size_t der_len = 0;
    if (build_oska_dak_der(win_ephem_refkey, win_ephem_refkey_len, req.salt, req.salt_len,
                           win_sks_der_buf, sizeof(win_sks_der_buf), &der_len))
        return SB_EINVAL;

    bool refused = false;
    s8 mbox_st = 0;
    s32 op_st = 0;
    s64 ret = win_sks_perform_op_buf(win_ephem_refkey_handle, win_ephem_refkey_env, win_sks_der_buf,
                                     der_len, (void *)req.out_pa, req.out_cap, true, out_written,
                                     &refused, &mbox_st, &op_st);
    if (ret != 0) {
        printf("HV secboot: oska(DAK) failed ret=%ld mbox=%d op=%d (bag=%d env=%u)\n", (long)ret,
               (int)mbox_st, (int)op_st, win_ephem_refkey_handle, win_ephem_refkey_env);
    }
    return ret;
}

static s64 win_sks_syskey_query(bool is_cert, u64 req_pa, u64 req_size, u64 *out_written)
{
    if (req_size != 0 && req_size != sizeof(struct aura_secboot_syskey_req))
        return SB_EINVAL;
    if (!guest_pa_valid(req_pa, sizeof(struct aura_secboot_syskey_req)))
        return SB_EINVAL;

    dc_civac_range((void *)req_pa, sizeof(struct aura_secboot_syskey_req));
    sysop("dsb sy");
    struct aura_secboot_syskey_req req;
    memcpy(&req, (const void *)req_pa, sizeof(req));

    if (!syskey_readonly_allowed(req.skt, req.skg))
        return SB_EINVAL;
    if (!is_cert && req.salt_len != 0)
        return SB_EINVAL;
    if (req.salt_len > 32u)
        return SB_EINVAL;

    if (!(win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE) || !win_asc)
        return SB_ENODEV;

    size_t der_len = 0;
    if (build_syskey_der(is_cert, req.skt, req.skg, req.salt, req.salt_len, win_sks_der_buf,
                         sizeof(win_sks_der_buf), &der_len))
        return SB_EINVAL;

    bool refused = false;
    s64 ret = win_sks_perform_op_buf(SEP_CSR_SKS_BAG_NONE, WIN_SKS_ENVELOPE_V2, win_sks_der_buf,
                                     der_len, (void *)req.out_pa, req.out_cap, true, out_written,
                                     &refused, NULL, NULL);
    if (ret != 0 && refused) {
        /* Some SEPOS builds expect device keybag handle 0 instead of -1 for system keys. */
        ret = win_sks_perform_op_buf(0, WIN_SKS_ENVELOPE_V2, win_sks_der_buf, der_len,
                                     (void *)req.out_pa, req.out_cap, true, out_written, &refused,
                                     NULL, NULL);
    }
    return ret;
}

/* ---- EL2 HVC dispatcher (runs under HV bhl) ---- */

static bool valid_extend_component(const char comp[64])
{
    size_t n = 0;
    while (n < 64u && comp[n] != '\0') {
        unsigned char c = (unsigned char)comp[n];
        if (c < 0x20u || c > 0x7eu || n >= 63u)
            return false;
        n++;
    }
    return n > 0 && n < 64u;
}

bool hv_windows_secboot_hvc(uint64_t *regs)
{
    if (!regs || regs[0] != AURA_WIN_SECBOOT_HVC_CALL)
        return false;

    u64 op = regs[1];
    u64 a0 = regs[2];
    u64 a1 = regs[3];
    u64 a2 = regs[4];

    regs[0] = AURA_WIN_SECBOOT_HVC_ACK;
    regs[1] = 0;
    regs[2] = 0;
    regs[3] = 0;

    switch (op) {
        case AURA_SECBOOT_HVC_OP_INFO:
            if (!win_prepared) {
                regs[1] = (u64)SB_ENODEV;
                return true;
            }
            regs[2] = win_handoff.flags;
            regs[3] = ((u64)win_handoff.mbl_event_count << 32) | (u64)win_handoff.mbl_size;
            return true;

        case AURA_SECBOOT_HVC_OP_EXTEND: {
            if (!win_prepared) {
                regs[1] = (u64)SB_ENODEV;
                return true;
            }
            if (win_csr_locked) {
                regs[1] = (u64)SB_EPERM;
                return true;
            }
            if (a1 != 0 && a1 != sizeof(struct aura_secboot_extend_req)) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }
            if (!guest_pa_valid(a0, sizeof(struct aura_secboot_extend_req))) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }

            dc_civac_range((void *)a0, sizeof(struct aura_secboot_extend_req));
            sysop("dsb sy");
            struct aura_secboot_extend_req req;
            memcpy(&req, (const void *)a0, sizeof(req));

            if (req.event_type < AURA_MBL_EVENT_STAGE1_INFO ||
                req.event_type > AURA_MBL_EVENT_UKI || req.verdict > AURA_VERDICT_TEST_KEY ||
                !valid_extend_component(req.component)) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }
            if (win_csr_log.count >= AURORA_MBL_MAX_ENTRIES) {
                regs[1] = (u64)SB_ENOSPC;
                return true;
            }
            for (u32 i = 0; i < win_csr_log.count; i++) {
                if (!strcmp(win_csr_log.entries[i].component, req.component)) {
                    regs[1] = (u64)SB_EINVAL;
                    return true;
                }
            }

            if (sep_csr_record_digest_to(&win_csr_log, req.event_type, req.verdict, req.component,
                                         req.data_len, req.sha384)) {
                regs[1] = (u64)SB_EIO;
                return true;
            }
            if (!win_refresh_mbl_preview()) {
                regs[1] = (u64)SB_EIO;
                return true;
            }
            win_sync_handoff_crc_and_mirrors();
            regs[2] = win_handoff.mbl_size;
            regs[3] = win_handoff.mbl_event_count;
            return true;
        }

        case AURA_SECBOOT_HVC_OP_LOCK: {
            if (!win_prepared) {
                regs[1] = (u64)SB_ENODEV;
                return true;
            }
            if (win_csr_locked) {
                regs[2] = win_handoff.flags;
                regs[3] = win_handoff.csr_slot_flags;
                return true;
            }

            u32 uefi_mode = (u32)(a0 & 0xffu);
            u32 setup_mode = (u32)((a0 >> 8) & 0xffu);
            u32 key_profile = (u32)((a0 >> 16) & 0xffu);
            if (uefi_mode > AURA_UEFI_SECBOOT_ENFORCE || setup_mode > 1u ||
                key_profile > AURA_UEFI_KEY_PROFILE_CUSTOM) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }

            u8 uefi_pol_sha[48] = {0};
            if (a1 != 0) {
                if (!guest_pa_valid(a1, sizeof(uefi_pol_sha))) {
                    regs[1] = (u64)SB_EINVAL;
                    return true;
                }
                dc_civac_range((void *)a1, sizeof(uefi_pol_sha));
                sysop("dsb sy");
                memcpy(uefi_pol_sha, (const void *)a1, sizeof(uefi_pol_sha));
            }

            size_t final_len = 0;
            if (sep_csr_finalize_log(&win_csr_log, SEP_CSR_FLAG_RACHET_LOCK, win_mbl_buf, SZ_16K,
                                     &final_len)) {
                regs[1] = (u64)SB_EIO;
                return true;
            }
            dc_civac_range(win_mbl_buf, SZ_16K);
            sysop("dsb sy");

            win_csr_locked = true;
            win_mbl_size = (u32)final_len;
            win_handoff.mbl_size = win_mbl_size;
            win_handoff.mbl_event_count = win_csr_log.count;
            memcpy(win_handoff.csr_digest, win_csr_log.final_digest, SEP_CSR_DIGEST_LEN);
            win_handoff.uefi_secboot_mode = uefi_mode;
            win_handoff.uefi_setup_mode = setup_mode;
            win_handoff.uefi_key_profile = key_profile;
            if (a1 != 0)
                memcpy(win_handoff.uefi_policy_sha384, uefi_pol_sha, sizeof(uefi_pol_sha));
            win_handoff.flags &= ~AURA_SECBOOT_FLAG_CSR_OPEN;

            bool hw_ok = true;
            if ((win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE) && win_asc) {
                struct sep_csr_transport tp = {
                    .ctx = win_asc,
                    .xarm_ctx = &win_xarm_ctx,
                };
                if (sep_csr_ratchet_and_lock(&tp, &win_sep_handoff, &win_csr_log,
                                             (void *)win_sep_handoff.sks_in_pa,
                                             (void *)win_sep_handoff.sks_out_pa,
                                             SEP_CSR_FLAG_RACHET_LOCK)) {
                    printf("HV secboot: hardware SEP SKS ratchet-lock failed\n");
                    hw_ok = false;
                } else {
                    printf("HV secboot: hardware SEP CSR locked flags=0x%x (%u events)\n",
                           win_sep_handoff.csr_slot_flags, win_csr_log.count);
                }
            }

            if (hw_ok) {
                win_handoff.flags |= AURA_SECBOOT_FLAG_CSR_LOCKED;
                win_handoff.csr_slot_flags = SEP_CSR_FLAG_RACHET_LOCK;
            } else {
                win_handoff.csr_slot_flags = 0;
            }
            win_sync_handoff_crc_and_mirrors();

            if (!hw_ok) {
                regs[1] = (u64)SB_EIO;
                return true;
            }
            regs[2] = win_handoff.flags;
            regs[3] = win_handoff.csr_slot_flags;
            return true;
        }

        case AURA_SECBOOT_HVC_OP_READ_MBL:
            if (!win_prepared || !win_mbl_buf || !win_mbl_size) {
                regs[1] = (u64)SB_ENODEV;
                return true;
            }
            if (a1 < win_mbl_size) {
                regs[1] = (u64)SB_ENOSPC;
                regs[2] = win_mbl_size;
                regs[3] = win_handoff.mbl_event_count;
                return true;
            }
            if (!guest_pa_valid(a0, win_mbl_size)) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }
            memcpy((void *)a0, win_mbl_buf, win_mbl_size);
            dc_civac_range((void *)a0, win_mbl_size);
            sysop("dsb sy");
            regs[2] = win_mbl_size;
            regs[3] = win_handoff.mbl_event_count;
            return true;

        case AURA_SECBOOT_HVC_OP_READ_PNON: {
            u64 written = 0;
            if (a0 > UINT32_MAX) {
                regs[1] = (u64)SB_EACCES;
                return true;
            }
            s64 ret = win_pnon_read_ro((u32)a0, a1, a2, &written);
            regs[1] = (u64)ret;
            regs[2] = (ret == 0 || ret == SB_ENOSPC) ? written : 0;
            return true;
        }

        case AURA_SECBOOT_HVC_OP_READ_LPOL:
            if (!win_lpol_buf || !win_lpol_size) {
                regs[1] = (u64)SB_ENODEV;
                return true;
            }
            if (a1 < win_lpol_size) {
                regs[1] = (u64)SB_ENOSPC;
                regs[2] = win_lpol_size;
                return true;
            }
            if (!guest_pa_valid(a0, win_lpol_size)) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }
            memcpy((void *)a0, win_lpol_buf, win_lpol_size);
            dc_civac_range((void *)a0, win_lpol_size);
            sysop("dsb sy");
            regs[2] = win_lpol_size;
            return true;

        case AURA_SECBOOT_HVC_OP_GET_INFO_STRUCT: {
            if (a1 < sizeof(struct aura_sep_attest_info)) {
                regs[1] = (u64)SB_ENOSPC;
                regs[2] = sizeof(struct aura_sep_attest_info);
                return true;
            }
            if (!guest_pa_valid(a0, sizeof(struct aura_sep_attest_info))) {
                regs[1] = (u64)SB_EINVAL;
                return true;
            }
            struct aura_sep_attest_info info;
            memset(&info, 0, sizeof(info));
            info.version = 1u;
            info.sks_ready = !!(win_sep_handoff.flags & SEP_HANDOFF_FLAG_SKS_OOL_LIVE);
            info.pnon_available = win_pnon_live ? 1u : 0u;
            info.machine_refkey_present = win_ephem_refkey_len > 0 ? 1u : 0u;
            info.handoff_active = win_prepared ? 1u : 0u;
            info.csr_locked = (win_handoff.flags & AURA_SECBOOT_FLAG_CSR_LOCKED) ? 1u : 0u;
            info.mbl_len = win_handoff.mbl_size;
            memcpy(info.csr_slot_uuid, win_handoff.csr_slot_uuid, sizeof(info.csr_slot_uuid));
            info.csr_slot_flags = win_handoff.csr_slot_flags;
            memcpy(info.csr_digest, win_handoff.csr_digest, sizeof(info.csr_digest));

            memcpy((void *)a0, &info, sizeof(info));
            dc_civac_range((void *)a0, sizeof(info));
            sysop("dsb sy");
            regs[2] = sizeof(info);
            return true;
        }

        case AURA_SECBOOT_HVC_OP_SKS_ATTEST_DAK: {
            u64 written = 0;
            s64 ret = win_sks_attest_dak(a0, a1, &written);
            regs[1] = (u64)ret;
            regs[2] = (ret == 0 || ret == SB_ENOSPC) ? written : 0;
            return true;
        }

        case AURA_SECBOOT_HVC_OP_SKS_SYSKEY_PUB:
        case AURA_SECBOOT_HVC_OP_SKS_SYSKEY_CERT: {
            u64 written = 0;
            bool is_cert = (op == AURA_SECBOOT_HVC_OP_SKS_SYSKEY_CERT);
            s64 ret = win_sks_syskey_query(is_cert, a0, a1, &written);
            regs[1] = (u64)ret;
            regs[2] = (ret == 0 || ret == SB_ENOSPC) ? written : 0;
            return true;
        }

        default:
            regs[1] = (u64)SB_EOPNOTSUPP;
            return true;
    }
}
