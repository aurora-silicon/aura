/* SPDX-License-Identifier: MIT */
/*
 * Table-driven T6031 / T6030 / T6034 PMP starter for standalone CSM ProMotion.
 *
 * Enforces hardware bring-up invariants:
 *   - Verify PMGR ACTUAL [7:4] == 0xf on DISP_SYS, DISP_FE, DISP_CPU, ANS, PMP, PMS_SRAM.
 *   - Raise and read back DISP_CPU MIN [19:16] = 0xf before starting PMP.
 *   - Verify PMP ASC is halted and SRAM header + firmware UUID match the qualified image.
 *   - Two-pass TLV bootargs validation & patching (zero writes to SRAM on invalid TLV).
 *   - Seed BIT_ULL(disp_bit) | BIT_ULL(ans_bit) into PTD target-write and verify readback
 *     before asserting PMP ASC RUN; never wait on ans_bit in SOC-DEV-PS-ACK.
 *   - Permanent retention: once started, never halt PMP CPU or free/unmap PMP buffers.
 */

#include "hv_csm_pmp.h"
#include "hv_csm_display.h"

#ifndef HV_CSM_DISPLAY_HOST_TEST
#include "adt.h"
#include "asc.h"
#include "cpu_regs.h"
#include "dart.h"
#include "hv.h"
#include "iova.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "rtkit.h"
#include "soc.h"
#include "string.h"
#include "utils.h"
#else
#include <errno.h>
#include <stdio.h>
#include <string.h>
#ifndef T6030
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#define T8122 0x8122
#endif
#ifndef SZ_16K
#define SZ_16K 0x4000U
#endif
#endif

#define PMP_MAX_ALLOCS      512U
#define PMP_MAX_IOREGS      1024U
#define PMP_IOREG_NAME_LEN  48U
#define PMP_DART_IOVA_START HV_CSM_PMP_DART_IOVA_START
#define PMP_DART_IOVA_LIMIT HV_CSM_PMP_DART_IOVA_LIMIT

_Static_assert((PMP_DART_IOVA_START & (HV_CSM_PMP_DART_IOVA_ALIGN - 1ULL)) == 0ULL,
               "PMP_DART_IOVA_START must be 32 MiB aligned for iovad_init()");
_Static_assert((PMP_DART_IOVA_LIMIT & (HV_CSM_PMP_DART_IOVA_ALIGN - 1ULL)) == 0ULL &&
                   PMP_DART_IOVA_LIMIT > PMP_DART_IOVA_START,
               "PMP_DART_IOVA_LIMIT must be 32 MiB aligned and > start");

#define PMP_KEY_BDID 0x42444944U
#define PMP_KEY_DVID 0x44564944U
#define PMP_KEY_DCAP 0x44434150U
#define PMP_KEY_DCHD 0x44434844U
#define PMP_KEY_PMC_ 0x504d435fU
#define PMP_KEY_PMCX 0x504d4358U
#define PMP_KEY_CVAR 0x43564152U
#define PMP_KEY_PMCV 0x504d4356U
#define PMP_KEY_PMCB 0x504d4342U

static const struct hv_csm_pmp_soc pmp_soc_table[] = {
    {
        .chip_id = T6031,
        .name = "T6031",
        .pmp_path = "/arm-io/pmp0",
        .pmp_alt_path = "/arm-io/pmp",
        .nub_path = "/arm-io/pmp0/iop-pmp0-nub",
        .nub_alt_path = "/arm-io/pmp/iop-pmp-nub",
        .dart_path = "/arm-io/dart-pmp0",
        .dart_alt_path = "/arm-io/dart-pmp",
        .pmp_uuid = "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB",
        .pmp_uuid_alt = "5135AF78-00F4-3217-9DA3-B33A2B9CCA70",
        .ptd_base = 0x2903c0000ULL,
        .ptd_status_off = 0x10U,
        .ptd_req_read_off = 0x2000U,
        .ptd_req_write_off = 0x11000U,
        .ptd_ack_off = 0x2080U,
        .disp_bit = 0x10U,
        .ans_bit = 0x21U,
        .register_ack_index = true,
        .confirm_ioreg_len = false,
        .use_vm_base = true,
        .ps_disp_sys = 0x292280200ULL,
        .ps_disp_fe = 0x292280298ULL,
        .ps_disp_cpu = 0x2922802a0ULL,
        .ps_ans = 0x292280550ULL,
        .ps_pmp = 0x292800550ULL,
        .ps_pms_sram = 0x292800560ULL,
        .default_vm_base = 0ULL,
    },
    {
        .chip_id = T6034,
        .name = "T6034",
        .pmp_path = "/arm-io/pmp0",
        .pmp_alt_path = "/arm-io/pmp",
        .nub_path = "/arm-io/pmp0/iop-pmp0-nub",
        .nub_alt_path = "/arm-io/pmp/iop-pmp-nub",
        .dart_path = "/arm-io/dart-pmp0",
        .dart_alt_path = "/arm-io/dart-pmp",
        .pmp_uuid = "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB",
        .pmp_uuid_alt = "5135AF78-00F4-3217-9DA3-B33A2B9CCA70",
        .ptd_base = 0x2903c0000ULL,
        .ptd_status_off = 0x10U,
        .ptd_req_read_off = 0x2000U,
        .ptd_req_write_off = 0x11000U,
        .ptd_ack_off = 0x2080U,
        .disp_bit = 0x10U,
        .ans_bit = 0x21U,
        .register_ack_index = true,
        .confirm_ioreg_len = false,
        .use_vm_base = true,
        .ps_disp_sys = 0x292280200ULL,
        .ps_disp_fe = 0x292280298ULL,
        .ps_disp_cpu = 0x2922802a0ULL,
        .ps_ans = 0x292280550ULL,
        .ps_pmp = 0x292800550ULL,
        .ps_pms_sram = 0x292800560ULL,
        .default_vm_base = 0ULL,
    },
    {
        .chip_id = T6030,
        .name = "T6030",
        .pmp_path = "/arm-io/pmp",
        .pmp_alt_path = "/arm-io/pmp0",
        .nub_path = "/arm-io/pmp/iop-pmp-nub",
        .nub_alt_path = "/arm-io/pmp0/iop-pmp0-nub",
        .dart_path = "/arm-io/dart-pmp",
        .dart_alt_path = "/arm-io/dart-pmp0",
        .pmp_uuid = "2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7",
        .pmp_uuid_alt = "5D66805B-E4AD-335E-BDC3-26828C682AAC",
        .ptd_base = 0x3503c0000ULL,
        .ptd_status_off = 0x10U,
        .ptd_req_read_off = 0x1180U,
        .ptd_req_write_off = 0x108c0U,
        .ptd_ack_off = 0x11c0U,
        .disp_bit = 0x07U,
        .ans_bit = 0x10U,
        .register_ack_index = false,
        .confirm_ioreg_len = true,
        .use_vm_base = true,
        .ps_disp_sys = 0x3507001c0ULL,
        .ps_disp_fe = 0x350700258ULL,
        .ps_disp_cpu = 0x350710000ULL,
        .ps_ans = 0x350700510ULL,
        .ps_pmp = 0x3507004c8ULL,
        .ps_pms_sram = 0x3507004d0ULL,
        .default_vm_base = 0x10000000000ULL,
    },
};

struct pmp_alloc_entry {
    void *cpu;
    u64 dva;
    size_t size;
    bool retired;
};

static struct {
    bool started;
    bool ready;
    bool failed;
    int latched_err;
    u64 latched_diag;
    u64 hw_diag;
    u32 ep20_rx_count;
    u8 last_ep20_opc;
    bool register_ack_index;
    bool confirm_ioreg_len;
    bool has_value_buf;
    u64 value_buf_dva;
    u32 alloc_count;
    struct pmp_alloc_entry allocs[PMP_MAX_ALLOCS];
    u32 ioreg_count;
    u32 ioreg_sizes[PMP_MAX_IOREGS];
    u32 ioreg_ids[PMP_MAX_IOREGS];
} pmp_state;

enum pmp_diag_stage {
    PMP_DIAG_STAGE_BAD_IO = 1,
    PMP_DIAG_STAGE_ADT_REGS = 2,
    PMP_DIAG_STAGE_ASC_BUSY = 3,
    PMP_DIAG_STAGE_PMGR = 4,
    PMP_DIAG_STAGE_UUID = 5,
    PMP_DIAG_STAGE_BOOTARGS = 6,
    PMP_DIAG_STAGE_PTD_SEED = 7,
    PMP_DIAG_STAGE_DART = 8,
    PMP_DIAG_STAGE_RTKIT_BOOT = 9,
    PMP_DIAG_STAGE_RTKIT_EP20 = 10,
    PMP_DIAG_STAGE_STATUS_WAIT = 11,
    PMP_DIAG_STAGE_ACK_WAIT = 12,
};

static inline void pmp_record_diag(u16 stage, u16 sub, u32 detail)
{
    if (!pmp_state.latched_diag)
        pmp_state.latched_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, stage, sub, detail);
}

/* Static scratch buffer avoids large EL2 stack frames during SRAM bootargs patching. */
static u8 pmp_bootargs_scratch[HV_CSM_PMP_BOOTARGS_MAX];

static inline u32 pmp_get_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline u64 pmp_get_le64(const u8 *p)
{
    return (u64)pmp_get_le32(p) | ((u64)pmp_get_le32(p + 4) << 32);
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

const struct hv_csm_pmp_soc *hv_csm_pmp_soc_lookup(u32 id)
{
    for (size_t i = 0; i < ARRAY_SIZE(pmp_soc_table); i++) {
        if (pmp_soc_table[i].chip_id == id)
            return &pmp_soc_table[i];
    }
    return NULL;
}

bool hv_csm_pmp_parse_uuid(const char *str, u8 out[16])
{
    if (!str || !out)
        return false;

    size_t out_idx = 0;
    for (size_t i = 0; i < 36U; i++) {
        char c = str[i];
        if (!c)
            return false;
        if (i == 8U || i == 13U || i == 18U || i == 23U) {
            if (c != '-')
                return false;
            continue;
        }
        int hi = hex_nibble(c);
        int lo = hex_nibble(str[i + 1U]);
        if (hi < 0 || lo < 0 || out_idx >= 16U)
            return false;
        out[out_idx++] = (u8)((hi << 4) | lo);
        i++;
    }
    return out_idx == 16U && str[36] == '\0';
}

bool hv_csm_pmp_bootargs_region_valid(u32 offset, u32 size, u64 sram_size)
{
    return size != 0U && size <= HV_CSM_PMP_BOOTARGS_MAX && (u64)offset <= sram_size &&
           (u64)size <= sram_size - (u64)offset;
}

static bool patch_list_find(const struct hv_csm_pmp_patch *patches, size_t count, u32 key,
                            u32 *val_out)
{
    for (size_t i = 0; i < count; i++) {
        if (patches[i].key == key) {
            if (val_out)
                *val_out = patches[i].value;
            return true;
        }
    }
    return false;
}

/*
 * Two-pass TLV validator and patcher matching Linux pmp_bootargs.rs:
 *   Pass 1 validates every record boundary and ensures every matched key has
 *   width in [1, 8] without writing a single byte.
 *   Pass 2 writes matched LE zero-extended u64 values truncated to record width,
 *   preserving unknown records and updating duplicate keys.
 */
bool hv_csm_pmp_patch_bootargs(u8 *bytes, size_t len, const struct hv_csm_pmp_patch *patches,
                               size_t patch_count)
{
    if (!bytes || !len || (!patches && patch_count))
        return false;

    size_t pos = 0;
    while (pos < len) {
        if (len - pos < 8U)
            return false;
        u32 key = pmp_get_le32(bytes + pos);
        u32 rec_len = pmp_get_le32(bytes + pos + 4U);
        pos += 8U;
        if (rec_len > len - pos)
            return false;
        if (patch_list_find(patches, patch_count, key, NULL) && (rec_len < 1U || rec_len > 8U))
            return false;
        pos += rec_len;
    }

    pos = 0;
    while (pos < len) {
        u32 key = pmp_get_le32(bytes + pos);
        u32 rec_len = pmp_get_le32(bytes + pos + 4U);
        pos += 8U;
        u32 val = 0;
        if (patch_list_find(patches, patch_count, key, &val)) {
            u64 v64 = (u64)val;
            for (u32 b = 0; b < rec_len; b++)
                bytes[pos + b] = (u8)((v64 >> (b * 8U)) & 0xffU);
        }
        pos += rec_len;
    }

    return true;
}

/* Read bytes from Device-nGnRE SRAM using strictly 32-bit aligned accesses. */
static void sram_read_bytes(const struct hv_csm_pmp_io *io, u64 sram_base, u32 offset, u8 *dst,
                            u32 size)
{
    u32 done = 0;
    while (done < size) {
        u32 addr_off = offset + done;
        u32 aligned = addr_off & ~3U;
        u32 lane = addr_off & 3U;
        u32 word = io->read32(io->ctx, sram_base + aligned);
        while (lane < 4U && done < size) {
            dst[done++] = (u8)((word >> (lane * 8U)) & 0xffU);
            lane++;
        }
    }
}

/* Write bytes to Device-nGnRE SRAM using strictly 32-bit aligned accesses. */
static void sram_write_bytes(const struct hv_csm_pmp_io *io, u64 sram_base, u32 offset,
                             const u8 *src, u32 size)
{
    u32 done = 0;
    while (done < size) {
        u32 addr_off = offset + done;
        u32 aligned = addr_off & ~3U;
        u32 lane = addr_off & 3U;
        u32 chunk = 4U - lane;
        if (chunk > size - done)
            chunk = size - done;

        u32 word = (chunk == 4U) ? 0U : io->read32(io->ctx, sram_base + aligned);
        for (u32 i = 0; i < chunk; i++) {
            u32 shift = (lane + i) * 8U;
            word = (word & ~(0xffU << shift)) | ((u32)src[done + i] << shift);
        }
        io->write32(io->ctx, sram_base + aligned, word);
        done += chunk;
    }
    /* Read back first word to flush Device-nGnRE posted writes before starting PMP. */
    (void)io->read32(io->ctx, sram_base + (offset & ~3U));
}

static struct pmp_alloc_entry *pmp_find_alloc(u64 dva, bool include_retired)
{
    for (u32 i = pmp_state.alloc_count; i > 0U; i--) {
        struct pmp_alloc_entry *e = &pmp_state.allocs[i - 1U];
        if (e->dva == dva && (include_retired || !e->retired))
            return e;
    }
    return NULL;
}

static int pmp_handle_ep20(const struct hv_csm_pmp_io *io, u64 msg)
{
    u64 opc = (msg >> HV_CSM_PMP_OPC_SHIFT) & 0xffULL;
    u64 reply = 0;

    pmp_state.ep20_rx_count++;
    pmp_state.last_ep20_opc = (u8)opc;

    switch (opc) {
        case HV_CSM_PMP_OPC_GET_IOVA_TABLE:
            reply = (HV_CSM_PMP_OPC_GET_IOVA_TABLE | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT;
            break;

        case HV_CSM_PMP_OPC_MALLOC: {
            size_t req_size = (size_t)(msg & HV_CSM_PMP_MALLOC_SIZE_MASK);
            if (!req_size)
                return -ENOMEM;
            size_t alloc_size = (req_size + (SZ_16K - 1U)) & ~(size_t)(SZ_16K - 1U);
            u64 dva = 0;
            /* Reuse an explicitly FREE'd slot of identical page-aligned size while
             * keeping its DART mapping and backing page permanently retained (T6031
             * 27.2 issues 340+ MALLOC/REGISTER_IOREG/FREE cycles during boot). */
            for (u32 i = 0; i < pmp_state.alloc_count; i++) {
                struct pmp_alloc_entry *e = &pmp_state.allocs[i];
                if (e->retired && e->size == alloc_size) {
                    memset(e->cpu, 0, alloc_size);
                    if (io->dma_clean)
                        io->dma_clean(io->ctx, e->cpu, alloc_size);
                    e->retired = false;
                    dva = e->dva;
                    break;
                }
            }
            if (!dva) {
                if (pmp_state.alloc_count >= PMP_MAX_ALLOCS)
                    return -ENOMEM;
                void *cpu = NULL;
                int ret = io->dma_alloc(io->ctx, alloc_size, &cpu, &dva);
                if (ret < 0 || !cpu || !dva)
                    return ret < 0 ? ret : -ENOMEM;
                memset(cpu, 0, alloc_size);
                if (io->dma_clean)
                    io->dma_clean(io->ctx, cpu, alloc_size);
                pmp_state.allocs[pmp_state.alloc_count++] = (struct pmp_alloc_entry){
                    .cpu = cpu,
                    .dva = dva,
                    .size = alloc_size,
                    .retired = false,
                };
            }
            reply = ((HV_CSM_PMP_OPC_MALLOC | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT) |
                    (dva & HV_CSM_PMP_IOVA_MASK);
            break;
        }

        case HV_CSM_PMP_OPC_FREE: {
            u64 dva = msg & HV_CSM_PMP_IOVA_MASK;
            struct pmp_alloc_entry *e = pmp_find_alloc(dva, false);
            if (!e)
                return -EIO;
            /* Permanent retention invariant: mark retired only, never free or unmap. */
            e->retired = true;
            reply = (HV_CSM_PMP_OPC_FREE | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT;
            break;
        }

        case HV_CSM_PMP_OPC_SET_BUF: {
            u64 dva = msg & HV_CSM_PMP_IOVA_MASK;
            if (pmp_state.has_value_buf)
                return -EIO;
            struct pmp_alloc_entry *e = pmp_find_alloc(dva, false);
            if (!e || e->size < 8U)
                return -EIO;
            if (io->dma_inval)
                io->dma_inval(io->ctx, e->cpu, 8U);
            pmp_state.value_buf_dva = pmp_get_le64((const u8 *)e->cpu);
            pmp_state.has_value_buf = true;
            reply = (HV_CSM_PMP_OPC_SET_BUF | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT;
            break;
        }

        case HV_CSM_PMP_OPC_REGISTER_IOREG: {
            u64 dva = msg & HV_CSM_PMP_IOVA_MASK;
            struct pmp_alloc_entry *e = pmp_find_alloc(dva, false);
            if (!e || e->size < 0x44U || pmp_state.ioreg_count >= PMP_MAX_IOREGS)
                return -EIO;
            size_t inval_len = (e->size >= 0x4cU) ? 0x4cU : 0x44U;
            if (io->dma_inval)
                io->dma_inval(io->ctx, e->cpu, inval_len);
            const u8 *desc = (const u8 *)e->cpu;
            u32 prop_size = pmp_get_le32(desc + 0x40U);
            u32 ioreg_id = (e->size >= 0x4cU) ? pmp_get_le32(desc + 0x48U) : 0xffffffffU;
            if (prop_size == 0U) {
                char name[PMP_IOREG_NAME_LEN + 1U];
                memcpy(name, desc, PMP_IOREG_NAME_LEN);
                name[PMP_IOREG_NAME_LEN] = '\0';
                if (!pmp_state.has_value_buf)
                    return -EIO;
                struct pmp_alloc_entry *val_buf = pmp_find_alloc(pmp_state.value_buf_dva, false);
                if (!val_buf)
                    return -EIO;
                if (name[0] != '\0' && io->adt_get_nub_prop) {
                    int n = io->adt_get_nub_prop(io->ctx, name, val_buf->cpu, val_buf->size);
                    if (n > 0 && (size_t)n <= val_buf->size) {
                        if (io->dma_clean)
                            io->dma_clean(io->ctx, val_buf->cpu, (size_t)n);
                        prop_size = (u32)n;
                    }
                }
            }
            u32 slot = pmp_state.ioreg_count++;
            pmp_state.ioreg_sizes[slot] = prop_size;
            pmp_state.ioreg_ids[slot] = ioreg_id;
            u64 index = pmp_state.register_ack_index ? (u64)pmp_state.ioreg_count : 0ULL;
            reply = ((HV_CSM_PMP_OPC_REGISTER_IOREG | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT) |
                    (index << 32) | (u64)prop_size;
            break;
        }

        case HV_CSM_PMP_OPC_SET_IOREG: {
            u32 idx = (u32)(msg & HV_CSM_PMP_SET_IOREG_INDEX_MASK);
            if (idx >= pmp_state.ioreg_count)
                return -EIO;
            u32 len = pmp_state.ioreg_sizes[idx];
            reply = ((HV_CSM_PMP_OPC_SET_IOREG | HV_CSM_PMP_OPC_ACK) << HV_CSM_PMP_OPC_SHIFT) |
                    (u64)len;
            break;
        }

        case HV_CSM_PMP_OPC_UPDATE_IOREG: {
            /* Exact confirmation word: 0x37 << 48 | value (0 on 14.7 T6031/T6034; entry len on
             * 27.2 T6031/T6034 & T6030, matching Linux HW_CFG_T6031 / HW_CFG_T6030).
             */
            u64 val = 0ULL;
            if (pmp_state.confirm_ioreg_len) {
                u32 id = (u32)(msg & HV_CSM_PMP_SET_IOREG_INDEX_MASK);
                for (u32 i = 0; i < pmp_state.ioreg_count; i++) {
                    if (pmp_state.ioreg_ids[i] == id) {
                        val = (u64)pmp_state.ioreg_sizes[i];
                        break;
                    }
                }
            }
            reply = (HV_CSM_PMP_OPC_CONFIRM_IOREG << HV_CSM_PMP_OPC_SHIFT) | val;
            break;
        }

        default:
            return -EPROTO;
    }

    return io->rtkit_send(io->ctx, HV_CSM_PMP_EP, reply);
}

static int pmp_pump_messages(const struct hv_csm_pmp_io *io)
{
    for (u32 budget = 0; budget < 64U; budget++) {
        u8 ep = 0;
        u64 msg = 0;
        int r = io->rtkit_recv(io->ctx, &ep, &msg);
        if (r < 0)
            return r;
        if (r == 0)
            return 0;
        if (ep != HV_CSM_PMP_EP)
            continue;
        int ret = pmp_handle_ep20(io, msg);
        if (ret < 0)
            return ret;
    }
    return 0;
}

static int pmp_verify_pmgr(const struct hv_csm_pmp_soc *soc, const struct hv_csm_pmp_io *io)
{
    const struct {
        const char *name;
        u64 fallback;
    } domains[6] = {
        {"DISP_SYS", soc->ps_disp_sys}, {"DISP_FE", soc->ps_disp_fe},
        {"DISP_CPU", soc->ps_disp_cpu}, {"ANS", soc->ps_ans},
        {"PMP", soc->ps_pmp},           {"PMS_SRAM", soc->ps_pms_sram},
    };
    u64 ps_disp_cpu = 0;

    for (size_t i = 0; i < ARRAY_SIZE(domains); i++) {
        u64 reg = io->pmgr_psreg ? io->pmgr_psreg(io->ctx, domains[i].name) : 0;
        if (!reg)
            reg = domains[i].fallback;
        if (!reg) {
            pmp_record_diag(PMP_DIAG_STAGE_PMGR, (u16)i, ENODEV);
            return -ENODEV;
        }

        u32 val = io->read32(io->ctx, reg);
        if (FIELD_GET(HV_CSM_PMGR_ACTUAL_MASK, val) != HV_CSM_PMGR_STATE_ON) {
            pmp_record_diag(PMP_DIAG_STAGE_PMGR, (u16)i, val & 0xffffffU);
            return -EIO;
        }
        if (i == 2U)
            ps_disp_cpu = reg;
    }

    /* Raise and verify DISP_CPU MIN [19:16] = 0xf BEFORE starting PMP. */
    u32 before = io->read32(io->ctx, ps_disp_cpu);
    u32 target = (before & ~(u32)HV_CSM_PMGR_MIN_MASK) |
                 FIELD_PREP(HV_CSM_PMGR_MIN_MASK, HV_CSM_PMGR_STATE_ON);
    io->write32(io->ctx, ps_disp_cpu, target);
    u32 after = io->read32(io->ctx, ps_disp_cpu);
    if (FIELD_GET(HV_CSM_PMGR_MIN_MASK, after) != HV_CSM_PMGR_STATE_ON ||
        FIELD_GET(HV_CSM_PMGR_ACTUAL_MASK, after) != HV_CSM_PMGR_STATE_ON) {
        pmp_record_diag(PMP_DIAG_STAGE_PMGR, 6U, after & 0xffffffU);
        return -EIO;
    }

    return 0;
}

static int pmp_collect_patches(const struct hv_csm_pmp_io *io, struct hv_csm_pmp_patch *out,
                               size_t max_out, size_t *count_out)
{
    u32 bdid = 0, dvid = 0;
    size_t n = 0;

    if (!io->adt_get_chosen_u32 || io->adt_get_chosen_u32(io->ctx, "board-id", &bdid) < 0 ||
        io->adt_get_chosen_u32(io->ctx, "dram-vendor-id", &dvid) < 0)
        return -ENODEV;

    if (max_out < 9U)
        return -ENOSPC;
    out[n++] = (struct hv_csm_pmp_patch){.key = PMP_KEY_BDID, .value = bdid};
    out[n++] = (struct hv_csm_pmp_patch){.key = PMP_KEY_DVID, .value = dvid};

    if (io->adt_get_nub_prop) {
        const struct {
            u32 key;
            const char *prop;
        } opt[] = {
            {PMP_KEY_DCAP, "dram-capacity"},
            {PMP_KEY_DCHD, "dram-channel-disable"},
            {PMP_KEY_PMCX, "pmc-msg-disabled"},
            {PMP_KEY_CVAR, "soc-chip-variant"},
        };
        for (size_t i = 0; i < ARRAY_SIZE(opt); i++) {
            u8 raw[4];
            if (io->adt_get_nub_prop(io->ctx, opt[i].prop, raw, sizeof(raw)) == 4) {
                out[n++] = (struct hv_csm_pmp_patch){
                    .key = opt[i].key,
                    .value = pmp_get_le32(raw),
                };
            }
        }
    }

    /* Per kboot.c:dt_set_pmp_pmgr(), pmc and pmc-pmgr live on /arm-io/pmgr. */
    if (io->adt_get_pmgr_u32) {
        u32 pmc = 0;
        if (io->adt_get_pmgr_u32(io->ctx, "pmc", &pmc) == 0)
            out[n++] = (struct hv_csm_pmp_patch){.key = PMP_KEY_PMC_, .value = pmc};
        u32 pmc_pmgr = 0;
        if (io->adt_get_pmgr_u32(io->ctx, "pmc-pmgr", &pmc_pmgr) == 0) {
            out[n++] = (struct hv_csm_pmp_patch){.key = PMP_KEY_PMCV, .value = pmc_pmgr & 1U};
            out[n++] =
                (struct hv_csm_pmp_patch){.key = PMP_KEY_PMCB, .value = (pmc_pmgr >> 3) & 1U};
        }
    }

    *count_out = n;
    return 0;
}

int hv_csm_pmp_start_with_io(u32 chip, const struct hv_csm_pmp_io *io)
{
    if (pmp_state.ready)
        return 0;
    if (pmp_state.failed)
        return pmp_state.latched_err;
    if (!io || !io->read32 || !io->write32 || !io->read64 || !io->write64 || !io->now_us ||
        !io->udelay || !io->adt_get_pmp_regs || !io->rtkit_start || !io->rtkit_recv ||
        !io->rtkit_send || !io->dma_alloc) {
        pmp_record_diag(PMP_DIAG_STAGE_BAD_IO, 1U, EINVAL);
        return -EINVAL;
    }

    const struct hv_csm_pmp_soc *soc = hv_csm_pmp_soc_lookup(chip);
    if (!soc) {
        pmp_record_diag(PMP_DIAG_STAGE_BAD_IO, 2U, chip & 0xffffffU);
        return -ENODEV;
    }

    /* 1. Locate PMP ASC, SRAM, and PTD apertures (strictly read-only). */
    u64 asc_base = 0, sram_base = 0, sram_size = 0, ptd_base = 0;
    int ret = io->adt_get_pmp_regs(io->ctx, &asc_base, &sram_base, &sram_size, &ptd_base);
    if (ret < 0) {
        pmp_record_diag(PMP_DIAG_STAGE_ADT_REGS, 1U, (u32)(-ret));
        goto fail;
    }
    if (!ptd_base)
        ptd_base = soc->ptd_base;
    if (!asc_base || !sram_base || sram_size < 0x240ULL || !ptd_base) {
        pmp_record_diag(PMP_DIAG_STAGE_ADT_REGS, 2U, (u32)(sram_size & 0xffffffULL));
        ret = -ENODEV;
        goto fail;
    }

    /* 2. Verify PMP ASC is currently halted BEFORE writing any PMGR register (-EBUSY is 0-write).
     */
    u32 cpu_ctl = io->read32(io->ctx, asc_base + HV_CSM_PMP_ASC_CPU_CONTROL);
    if (cpu_ctl & HV_CSM_PMP_ASC_CPU_CONTROL_RUN) {
        pmp_record_diag(PMP_DIAG_STAGE_ASC_BUSY, 0U, cpu_ctl & 0xffffffU);
        ret = -EBUSY;
        goto fail;
    }

    /* 3. Verify PMGR ACTUAL == 0xf on all 6 domains and raise DISP_CPU MIN = 0xf. */
    ret = pmp_verify_pmgr(soc, io);
    if (ret < 0)
        goto fail;

    /* 4. Verify PMP SRAM header magic, version, and firmware UUID (14.7 or 27.2). */
    u8 expected_uuid[16];
    u8 expected_uuid_alt[16];
    bool has_alt_uuid = false;
    if (!hv_csm_pmp_parse_uuid(soc->pmp_uuid, expected_uuid)) {
        pmp_record_diag(PMP_DIAG_STAGE_UUID, 0U, EINVAL);
        ret = -EINVAL;
        goto fail;
    }
    if (soc->pmp_uuid_alt) {
        if (!hv_csm_pmp_parse_uuid(soc->pmp_uuid_alt, expected_uuid_alt)) {
            pmp_record_diag(PMP_DIAG_STAGE_UUID, 0U, EINVAL);
            ret = -EINVAL;
            goto fail;
        }
        has_alt_uuid = true;
    }
    u32 magic = io->read32(io->ctx, sram_base + HV_CSM_PMP_SRAM_UUID_MAGIC_OFF);
    u32 version = io->read32(io->ctx, sram_base + HV_CSM_PMP_SRAM_UUID_VER_OFF);
    if (magic != HV_CSM_PMP_SRAM_UUID_MAGIC || version != HV_CSM_PMP_SRAM_UUID_VER) {
        pmp_record_diag(PMP_DIAG_STAGE_UUID, 1U, ((version & 0xffU) << 16) | (magic & 0xffffU));
        ret = -ENODEV;
        goto fail;
    }
    u8 sram_uuid[16];
    sram_read_bytes(io, sram_base, HV_CSM_PMP_SRAM_UUID_RAW_OFF, sram_uuid, sizeof(sram_uuid));
    bool matched_primary = memcmp(sram_uuid, expected_uuid, sizeof(expected_uuid)) == 0;
    bool matched_alt = !matched_primary && has_alt_uuid &&
                       memcmp(sram_uuid, expected_uuid_alt, sizeof(expected_uuid_alt)) == 0;
    if (!matched_primary && !matched_alt) {
        pmp_record_diag(PMP_DIAG_STAGE_UUID, 2U, pmp_get_le32(sram_uuid) & 0xffffffU);
        ret = -ENODEV;
        goto fail;
    }
    /* 27.2 PMP firmware (pmp_uuid_alt: 5135AF78 / 5D66805B) matches Linux HW_CFG_T6031/T6030:
     * REGISTER_IOREG omits index in bits [47:32] and UPDATE_IOREG confirms with entry length.
     */
    pmp_state.register_ack_index = matched_alt ? false : soc->register_ack_index;
    pmp_state.confirm_ioreg_len = matched_alt ? true : soc->confirm_ioreg_len;

    /* 5. Validate and patch TLV bootargs (two-pass; never modifies SRAM on error). */
    u32 ba_off = io->read32(io->ctx, sram_base + HV_CSM_PMP_SRAM_BOOTARGS_OFF);
    u32 ba_size = io->read32(io->ctx, sram_base + HV_CSM_PMP_SRAM_BOOTARGS_SIZE);
    if (!hv_csm_pmp_bootargs_region_valid(ba_off, ba_size, sram_size)) {
        pmp_record_diag(PMP_DIAG_STAGE_BOOTARGS, 1U, ba_size & 0xffffffU);
        ret = -EINVAL;
        goto fail;
    }
    struct hv_csm_pmp_patch patches[12];
    size_t patch_count = 0;
    ret = pmp_collect_patches(io, patches, ARRAY_SIZE(patches), &patch_count);
    if (ret < 0) {
        pmp_record_diag(PMP_DIAG_STAGE_BOOTARGS, 2U, (u32)(-ret));
        goto fail;
    }

    sram_read_bytes(io, sram_base, ba_off, pmp_bootargs_scratch, ba_size);
    if (!hv_csm_pmp_patch_bootargs(pmp_bootargs_scratch, ba_size, patches, patch_count)) {
        pmp_record_diag(PMP_DIAG_STAGE_BOOTARGS, 3U, ba_size & 0xffffffU);
        ret = -EINVAL;
        goto fail;
    }
    sram_write_bytes(io, sram_base, ba_off, pmp_bootargs_scratch, ba_size);

    /* 6. Seed BIT(disp_bit) | BIT(ans_bit) into PTD and verify readback BEFORE RUN. */
    u64 seed = BIT(soc->disp_bit) | BIT(soc->ans_bit);
    io->write64(io->ctx, ptd_base + soc->ptd_req_write_off, seed);
    u64 rb = io->read64(io->ctx, ptd_base + soc->ptd_req_read_off);
    if ((rb & seed) != seed) {
        pmp_record_diag(PMP_DIAG_STAGE_PTD_SEED, 0U, (u32)(rb & 0xffffffULL));
        ret = -EIO;
        goto fail;
    }

    /* 7. Init dart-pmp SID 0, start PMP ASC, boot PMP RTKit, and open EP 0x20. */
    pmp_state.started = true;
    pmp_state.hw_diag = 0;
    ret = io->rtkit_start(io->ctx, asc_base);
    if (ret < 0) {
        if (pmp_state.hw_diag)
            pmp_state.latched_diag = pmp_state.hw_diag;
        else
            pmp_record_diag(PMP_DIAG_STAGE_RTKIT_BOOT, 0U, (u32)(-ret));
        goto fail;
    }

    /* 8. Pump EP 0x20 until PMP-STATUS & 1 (bounded 3 s). */
    u64 t0 = io->now_us(io->ctx);
    for (;;) {
        u64 st = io->read64(io->ctx, ptd_base + soc->ptd_status_off);
        if (st & 1ULL)
            break;
        ret = pmp_pump_messages(io);
        if (ret < 0) {
            pmp_record_diag(PMP_DIAG_STAGE_STATUS_WAIT, (u16)(0x8000U | ((u32)(-ret) & 0x7fffU)),
                            ((u32)pmp_state.last_ep20_opc << 16) |
                                (u32)(pmp_state.ep20_rx_count & 0xffffU));
            goto fail;
        }
        if (io->pet_wdt)
            io->pet_wdt(io->ctx);
        if (io->now_us(io->ctx) - t0 >= HV_CSM_PMP_STATUS_TIMEOUT_US) {
            pmp_record_diag(
                PMP_DIAG_STAGE_STATUS_WAIT,
                (u16)((pmp_state.ep20_rx_count > 0xffU ? 0xffU : pmp_state.ep20_rx_count) |
                      ((u32)pmp_state.last_ep20_opc << 8)),
                (u32)(st & 0xffffffULL));
            ret = -ETIMEDOUT;
            goto fail;
        }
        io->udelay(io->ctx, 100U);
    }

    /* 9. Wait bounded (1 s) for SOC-DEV-PS-ACK & BIT(disp_bit) ONLY (NEVER wait on ans_bit!). */
    u64 disp_ack_mask = BIT(soc->disp_bit);
    u64 t1 = io->now_us(io->ctx);
    for (;;) {
        u64 ack = io->read64(io->ctx, ptd_base + soc->ptd_ack_off);
        if (ack & disp_ack_mask)
            break;
        ret = pmp_pump_messages(io);
        if (ret < 0) {
            pmp_record_diag(PMP_DIAG_STAGE_ACK_WAIT, (u16)(0x8000U | ((u32)(-ret) & 0x7fffU)),
                            ((u32)pmp_state.last_ep20_opc << 16) |
                                (u32)(pmp_state.ep20_rx_count & 0xffffU));
            goto fail;
        }
        if (io->pet_wdt)
            io->pet_wdt(io->ctx);
        if (io->now_us(io->ctx) - t1 >= HV_CSM_PMP_ACK_TIMEOUT_US) {
            pmp_record_diag(
                PMP_DIAG_STAGE_ACK_WAIT,
                (u16)((pmp_state.ep20_rx_count > 0xffU ? 0xffU : pmp_state.ep20_rx_count) |
                      ((u32)pmp_state.last_ep20_opc << 8)),
                (u32)(ack & 0xffffffULL));
            ret = -ETIMEDOUT;
            goto fail;
        }
        io->udelay(io->ctx, 100U);
    }

    pmp_state.ready = true;
    return 0;

fail:
    /* Permanent retention: if PMP was started, never halt CPU or free/unmap buffers. */
    pmp_state.failed = true;
    pmp_state.latched_err = (ret < 0) ? ret : -EIO;
    return pmp_state.latched_err;
}

int hv_csm_pmp_poll_with_io(const struct hv_csm_pmp_io *io)
{
    if (!pmp_state.ready || pmp_state.failed || !io || !io->rtkit_recv || !io->rtkit_send)
        return 0;
    int ret = pmp_pump_messages(io);
    if (ret < 0) {
        pmp_state.failed = true;
        pmp_state.latched_err = ret;
    }
    return ret;
}

bool hv_csm_pmp_started(void)
{
    return pmp_state.ready;
}

u64 hv_csm_pmp_last_diag(void)
{
    return pmp_state.latched_diag;
}

#ifndef HV_CSM_DISPLAY_HOST_TEST

struct pmp_hw_ctx {
    const struct hv_csm_pmp_soc *soc;
    const char *pmp_path;
    const char *nub_path;
    const char *dart_path;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    asc_dev_t *asc;
    rtkit_dev_t *rtk;
};

static struct pmp_hw_ctx pmp_hw;

static u32 pmp_hw_read32(void *ctx, u64 addr)
{
    (void)ctx;
    return read32(addr);
}

static void pmp_hw_write32(void *ctx, u64 addr, u32 val)
{
    (void)ctx;
    write32(addr, val);
}

static u64 pmp_hw_read64(void *ctx, u64 addr)
{
    (void)ctx;
    return read64(addr);
}

static void pmp_hw_write64(void *ctx, u64 addr, u64 val)
{
    (void)ctx;
    write64(addr, val);
}

static u64 pmp_hw_now_us(void *ctx)
{
    (void)ctx;
    u64 freq = mrs(CNTFRQ_EL0);
    if (!freq)
        return 0;
    u64 ticks = mrs(CNTPCT_EL0);
    return (ticks / freq) * 1000000ULL + ((ticks % freq) * 1000000ULL) / freq;
}

static void pmp_hw_udelay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static void pmp_hw_pet_wdt(void *ctx)
{
    (void)ctx;
    hv_wdt_pet();
}

static u64 pmp_hw_pmgr_psreg(void *ctx, const char *name)
{
    (void)ctx;
    return (u64)pmgr_psreg_by_name(0, name);
}

static int pmp_hw_adt_chosen_u32(void *ctx, const char *prop, u32 *out)
{
    (void)ctx;
    if (!adt)
        return -ENODEV;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0)
        return -ENODEV;
    u32 len = 0;
    const void *p = adt_getprop(adt, chosen, prop, &len);
    if (!p || len != sizeof(u32))
        return -ENOENT;
    memcpy(out, p, sizeof(u32));
    return 0;
}

static int pmp_hw_adt_pmgr_u32(void *ctx, const char *prop, u32 *out)
{
    (void)ctx;
    if (!adt)
        return -ENODEV;
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    if (pmgr < 0)
        return -ENODEV;
    u32 len = 0;
    const void *p = adt_getprop(adt, pmgr, prop, &len);
    if (!p || len != sizeof(u32))
        return -ENOENT;
    memcpy(out, p, sizeof(u32));
    return 0;
}

static int pmp_hw_adt_nub_prop(void *ctx, const char *prop, void *dst, size_t max_len)
{
    struct pmp_hw_ctx *hw = ctx;
    if (!adt || !hw->nub_path)
        return -ENODEV;
    int nub = adt_path_offset(adt, hw->nub_path);
    if (nub < 0)
        return -ENODEV;
    u32 len = 0;
    const void *p = adt_getprop(adt, nub, prop, &len);
    if (!p || !len)
        return -ENOENT;
    if ((size_t)len > max_len)
        return -ENOSPC;
    memcpy(dst, p, len);
    return (int)len;
}

static int pmp_hw_adt_pmp_regs(void *ctx, u64 *asc_base_out, u64 *sram_base_out, u64 *sram_size_out,
                               u64 *ptd_base_out)
{
    struct pmp_hw_ctx *hw = ctx;
    if (!adt)
        return -ENODEV;

    int path[8];
    const char *cand = hw->soc->pmp_path;
    if (adt_path_offset_trace(adt, cand, path) < 0) {
        cand = hw->soc->pmp_alt_path;
        if (!cand || adt_path_offset_trace(adt, cand, path) < 0)
            return -ENODEV;
    }
    hw->pmp_path = cand;

    if (adt_path_offset(adt, hw->soc->nub_path) >= 0)
        hw->nub_path = hw->soc->nub_path;
    else if (hw->soc->nub_alt_path && adt_path_offset(adt, hw->soc->nub_alt_path) >= 0)
        hw->nub_path = hw->soc->nub_alt_path;
    else
        return -ENODEV;

    if (adt_path_offset(adt, hw->soc->dart_path) >= 0)
        hw->dart_path = hw->soc->dart_path;
    else if (hw->soc->dart_alt_path && adt_path_offset(adt, hw->soc->dart_alt_path) >= 0)
        hw->dart_path = hw->soc->dart_alt_path;
    else
        return -ENODEV;

    u64 asc_base = 0, asc_size = 0, sram_base = 0, sram_size = 0;
    if (adt_get_reg(adt, path, "reg", 0, &asc_base, &asc_size) < 0 ||
        adt_get_reg(adt, path, "reg", 2, &sram_base, &sram_size) < 0)
        return -ENODEV;

    u64 ptd_base = hw->soc->ptd_base;
    int mcc_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/mcc", mcc_path) >= 0) {
        u64 mcc_reg0 = 0;
        if (adt_get_reg(adt, mcc_path, "reg", 0, &mcc_reg0, NULL) == 0 && mcc_reg0)
            ptd_base = mcc_reg0;
    }

    *asc_base_out = asc_base;
    *sram_base_out = sram_base;
    *sram_size_out = sram_size;
    *ptd_base_out = ptd_base;
    return 0;
}

static u64 pmp_adt_dart_vm_base(const char *dart_path, u64 fallback)
{
    int node = adt ? adt_path_offset(adt, dart_path) : -1;
    if (node < 0)
        return fallback;
    u32 len = 0;
    const void *p = adt_getprop(adt, node, "vm-base", &len);
    if (!p)
        return fallback;
    if (len == sizeof(u64)) {
        u64 v = 0;
        memcpy(&v, p, sizeof(v));
        return v;
    }
    if (len == sizeof(u32)) {
        u32 v = 0;
        memcpy(&v, p, sizeof(v));
        return (u64)v;
    }
    return fallback;
}

static bool pmp_find_free_iova_window(dart_dev_t *dart, u64 iova_base, u64 *start_out)
{
    const u64 step = HV_CSM_PMP_DART_IOVA_ALIGN;
    const u64 win_size = 64ULL * 1024ULL * 1024ULL;
    const u64 max_limit = 0x100000000ULL;

    for (u64 off_base = PMP_DART_IOVA_START; off_base + win_size <= max_limit; off_base += step) {
        bool free_all = true;
        for (u64 off = 0; off < win_size; off += SZ_16K) {
            if (dart_translate_silent(dart, iova_base + off_base + off) != NULL) {
                free_all = false;
                break;
            }
        }
        if (free_all) {
            *start_out = off_base;
            return true;
        }
    }
    return false;
}

static int pmp_hw_rtkit_start(void *ctx, u64 asc_base)
{
    struct pmp_hw_ctx *hw = ctx;

    bool dart_locked = dart_adt_locked(hw->dart_path, 0);
    hw->dart = dart_locked ? dart_init_adt_display(hw->dart_path, 0, 0)
                           : dart_init_adt(hw->dart_path, 0, 0, false);
    if (!hw->dart || dart_has_failed(hw->dart)) {
        pmp_state.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_DART,
                                     hw->dart ? 2U : 1U, dart_get_t8110_diag(hw->dart));
        return -EIO;
    }

    u64 vm_base =
        hw->soc->use_vm_base ? pmp_adt_dart_vm_base(hw->dart_path, hw->soc->default_vm_base) : 0ULL;
    if (!dart_locked && vm_base >= BIT(36) && dart_t8110_va_width(hw->dart) > 36U) {
        if (!dart_t8110_enable_four_level(hw->dart)) {
            pmp_state.hw_diag =
                hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_DART, 3U,
                                         dart_get_t8110_diag(hw->dart));
            return -EIO;
        }
    }
    if (!dart_is_three_tables(hw->dart) && ((vm_base >> 36) & 3ULL) != 0ULL)
        vm_base = 0ULL;

    u64 iova_base = ALIGN_UP(vm_base, HV_CSM_PMP_DART_IOVA_ALIGN);
    if (dart_locked) {
        u64 raw_start = 0;
        if (!pmp_find_free_iova_window(hw->dart, iova_base, &raw_start)) {
            pmp_state.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP,
                                                         PMP_DIAG_STAGE_DART, 7U, ENOSPC);
            return -ENOSPC;
        }
        hw->iovad =
            iovad_init(iova_base + raw_start, iova_base + raw_start + 64ULL * 1024ULL * 1024ULL);
    } else {
        hw->iovad = iovad_init(iova_base + PMP_DART_IOVA_START, iova_base + PMP_DART_IOVA_LIMIT);
    }
    if (!hw->iovad) {
        pmp_state.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_DART, 4U, ENOMEM);
        return -ENOMEM;
    }

    hw->asc = asc_init(hw->pmp_path);
    if (!hw->asc) {
        pmp_state.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_DART, 5U, EIO);
        return -EIO;
    }

    hw->rtk = rtkit_init("csm-pmp", hw->asc, hw->dart, hw->iovad, NULL, false);
    if (!hw->rtk) {
        pmp_state.hw_diag =
            hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP, PMP_DIAG_STAGE_DART, 6U, EIO);
        return -EIO;
    }

    /* Drain any stale mailbox messages before asserting RUN and booting RTKit. */
    struct asc_message old;
    for (u32 i = 0; i < 64U && asc_recv(hw->asc, &old); i++)
        ;

    /* Assert PMP ASC CPU_CONTROL_RUN (BIT(4)), boot/wake RTKit (supporting 27.2 self-ACK),
     * and start EP 0x20.
     */
    set32(asc_base + HV_CSM_PMP_ASC_CPU_CONTROL, HV_CSM_PMP_ASC_CPU_CONTROL_RUN);
    if (!rtkit_boot_or_wake_timed(hw->rtk, 50000U, 3000000U)) {
        u16 sub = 0;
        u32 detail = 0;
        rtkit_get_boot_diag(hw->rtk, &sub, &detail);
        pmp_state.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP,
                                                     PMP_DIAG_STAGE_RTKIT_BOOT, sub, detail);
        return rtkit_is_crashed(hw->rtk) ? -EIO : -ETIMEDOUT;
    }
    if (!rtkit_start_ep(hw->rtk, HV_CSM_PMP_EP)) {
        pmp_state.hw_diag = hv_csm_display_pack_diag(HV_CSM_DISP_DIAG_BACKEND_PMP,
                                                     PMP_DIAG_STAGE_RTKIT_EP20, 0U, EIO);
        return -EIO;
    }

    return 0;
}

static int pmp_hw_rtkit_recv(void *ctx, u8 *ep_out, u64 *msg_out)
{
    struct pmp_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    struct rtkit_message m = {0};
    int r = rtkit_recv(hw->rtk, &m);
    if (r == 1) {
        *ep_out = m.ep;
        *msg_out = m.msg;
    }
    return r;
}

static int pmp_hw_rtkit_send(void *ctx, u8 ep, u64 msg)
{
    struct pmp_hw_ctx *hw = ctx;
    if (!hw->rtk)
        return -EIO;
    struct rtkit_message m = {.ep = ep, .msg = msg};
    return rtkit_send(hw->rtk, &m) ? 0 : -EIO;
}

static int pmp_hw_dma_alloc(void *ctx, size_t size, void **cpu_out, u64 *dva_out)
{
    struct pmp_hw_ctx *hw = ctx;
    if (!hw->dart || !hw->iovad || !size)
        return -EINVAL;
    void *cpu = memalign(SZ_16K, size);
    if (!cpu)
        return -ENOMEM;
    u64 dva = iova_alloc(hw->iovad, size);
    if (!dva) {
        free(cpu);
        return -ENOSPC;
    }
    if (dart_map(hw->dart, dva, cpu, size) < 0) {
        /* Never reuse uncertain mappings; keep allocated. */
        return -EIO;
    }
    *cpu_out = cpu;
    *dva_out = dva;
    return 0;
}

static void pmp_hw_dma_clean(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    dc_cvac_range(cpu, size);
    sysop("dsb sy");
}

static void pmp_hw_dma_inval(void *ctx, void *cpu, size_t size)
{
    (void)ctx;
    dc_civac_range(cpu, size);
    dma_rmb();
}

static const struct hv_csm_pmp_io pmp_hw_io = {
    .ctx = &pmp_hw,
    .read32 = pmp_hw_read32,
    .write32 = pmp_hw_write32,
    .read64 = pmp_hw_read64,
    .write64 = pmp_hw_write64,
    .now_us = pmp_hw_now_us,
    .udelay = pmp_hw_udelay,
    .pet_wdt = pmp_hw_pet_wdt,
    .pmgr_psreg = pmp_hw_pmgr_psreg,
    .adt_get_chosen_u32 = pmp_hw_adt_chosen_u32,
    .adt_get_pmgr_u32 = pmp_hw_adt_pmgr_u32,
    .adt_get_nub_prop = pmp_hw_adt_nub_prop,
    .adt_get_pmp_regs = pmp_hw_adt_pmp_regs,
    .rtkit_start = pmp_hw_rtkit_start,
    .rtkit_recv = pmp_hw_rtkit_recv,
    .rtkit_send = pmp_hw_rtkit_send,
    .dma_alloc = pmp_hw_dma_alloc,
    .dma_clean = pmp_hw_dma_clean,
    .dma_inval = pmp_hw_dma_inval,
};

int hv_csm_pmp_start(void)
{
    const struct hv_csm_pmp_soc *soc = hv_csm_pmp_soc_lookup(chip_id);
    if (!soc)
        return -ENODEV;

    pmp_hw.soc = soc;

    int ret = hv_csm_pmp_start_with_io(chip_id, &pmp_hw_io);
    if (ret == 0)
        printf("HV CSM Display: %s PMP ready (disp bit 0x%x acknowledged)\n", soc->name,
               soc->disp_bit);
    else
        printf("HV CSM Display: %s PMP start failed (%d)\n", soc->name, ret);
    return ret;
}

void hv_csm_pmp_poll(void)
{
    (void)hv_csm_pmp_poll_with_io(&pmp_hw_io);
}

#else

int hv_csm_pmp_start(void)
{
    return -ENODEV;
}

void hv_csm_pmp_poll(void)
{
}

void hv_csm_pmp_reset_for_test(void)
{
    memset(&pmp_state, 0, sizeof(pmp_state));
    memset(pmp_bootargs_scratch, 0, sizeof(pmp_bootargs_scratch));
}

#endif
