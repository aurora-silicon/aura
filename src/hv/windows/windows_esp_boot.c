/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Standalone ESP Stage 2-W launcher for J815 (MacBook Air 15-inch M5 / T8142).
 * Boots an appended gzip-compressed Project Mu UEFI FD under Aura's Windows EL2
 * hypervisor with EL2-fenced carrier AHCI-over-NVMe (GSIV 972), MTP handoff,
 * Centauri N1 acquire, CPUFREQ, and TSO -- without requiring a USB host Mac.
 */

#include "windows_esp_boot.h"
#include "adt.h"
#include "cpufreq.h"
#include "exception.h"
#include "fb.h"
#include "heapblock.h"
#include "hv.h"
#include "hv_ahci.h"
#include "hv_ahci_nvme.h"
#include "hv_logstrip.h"
#include "iodev.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "pmu_counter.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "tinf/tinf.h"
#include "utils.h"
#include "wdt.h"
#include "windows_esp_part.h"
#include "windows_n1.h"
#include "xnuboot.h"

#define SMC_KEY_MBSE  0x4d425345 /* MBSE */
#define SMC_MBSE_OFFW 0x6f666677 /* offw */
#define SMC_MBSE_OFF1 0x6f666631 /* off1 */

#define J815_MTP_RESERVE_END 0x10020200000ULL
#define J815_MU_ENTRY_OFFSET 0x0ULL

/* Insert or overwrite a property in an editable copy of an Apple ADT blob. */
static bool adt_buf_set_or_insert(u8 *buf, size_t *size, size_t capacity, const char *path,
                                  const char *name, const void *val, u32 val_len)
{
    int node = adt_path_offset(buf, path);
    if (node < 0)
        return false;

    u32 existing_len = 0;
    if (adt_getprop(buf, node, name, &existing_len) && existing_len == val_len)
        return adt_setprop(buf, node, name, (void *)val, val_len) == (int)val_len;

    u32 rec_len = 32u + 4u + ALIGN_UP(val_len, 4u);
    if (*size + rec_len > capacity)
        return false;

    size_t insert_off = (size_t)node + sizeof(struct adt_node_hdr);
    memmove(buf + insert_off + rec_len, buf + insert_off, *size - insert_off);
    memset(buf + insert_off, 0, rec_len);
    size_t nlen = strlen(name);
    if (nlen >= 32)
        nlen = 31;
    memcpy(buf + insert_off, name, nlen);
    memcpy(buf + insert_off + 32, &val_len, 4);
    if (val_len)
        memcpy(buf + insert_off + 36, val, val_len);

    struct adt_node_hdr hdr;
    memcpy(&hdr, buf + node, sizeof(hdr));
    hdr.property_count += 1;
    memcpy(buf + node, &hdr, sizeof(hdr));
    *size += rec_len;
    return true;
}

static u64 read_cells(const u32 *p, u32 cells)
{
    u64 v = 0;
    for (u32 i = 0; i < cells; i++)
        v |= ((u64)p[i]) << (32u * i);
    return v;
}

static bool map_arm_io_mmio(void)
{
    int root = 0;
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return false;

    u32 p_ac = 2, c_ac = 2, c_sc = 2;
    ADT_GETPROP(adt, root, "#address-cells", &p_ac);
    ADT_GETPROP(adt, arm_io, "#address-cells", &c_ac);
    ADT_GETPROP(adt, arm_io, "#size-cells", &c_sc);

    u32 len = 0;
    const u32 *ranges = adt_getprop(adt, arm_io, "ranges", &len);
    if (!ranges || !len)
        return false;

    u32 stride = c_ac + p_ac + c_sc;
    u32 count = (len / 4) / stride;
    for (u32 i = 0; i < count; i++) {
        const u32 *r = ranges + i * stride;
        u64 parent_addr = read_cells(r + c_ac, p_ac);
        u64 size = read_cells(r + c_ac + p_ac, c_sc);
        if (!size)
            continue;
        printf("WIN-ESP: map MMIO 0x%lx..0x%lx\n", parent_addr, parent_addr + size);
        if (hv_map_hw(parent_addr, parent_addr, size) < 0) {
            printf("WIN-ESP: failed to map MMIO 0x%lx+0x%lx\n", parent_addr, size);
            return false;
        }
    }
    return true;
}

static void unmap_adt_node_regs(const char *path)
{
    int trace[8];
    if (adt_path_offset_trace(adt, path, trace) < 0)
        return;
    for (int idx = 0; idx < 16; idx++) {
        u64 addr = 0, size = 0;
        if (adt_get_reg(adt, trace, "reg", idx, &addr, &size) < 0)
            break;
        if (!size)
            continue;
        u64 start = ALIGN_DOWN(addr, SZ_16K);
        u64 end = ALIGN_UP(addr + size, SZ_16K);
        printf("WIN-ESP: fence-unmap %s reg[%d] 0x%lx..0x%lx\n", path, idx, start, end);
        hv_unmap(start, end - start);
    }
}

/*
 * The GPU firmware iBoot loaded: the primary's (gfx-asc) __TEXT followed by the secondary's
 * (gfx1-asc), measured as Linux's asahi fwid does (both TEXTs, with the GKTS/ECAP entropy
 * payloads and the ranges iBoot fills per boot zeroed). The result goes to Mu as
 * /chosen/aura,windows-gpu-fw-v1, so the Windows GPU device is published only for a build
 * whose tables the driver carries.
 */
struct windows_gpu_fw {
    u32 build; /* J815_GPU_FW_* when the digest matched, 0 when it did not */
    u32 text_size;
    u64 text_phys;
    u8 digest[32];
} PACKED;

#define J815_GPU_FW_26B123 0x0026b123

static const struct {
    u32 build;
    u32 text_size;
    u32 entropy[2][2];
    u32 fill[8][2];
    u8 sha[32];
} j815_gpu_fw_builds[] = {
    {J815_GPU_FW_26B123,
     0x9c000,
     {{0x49d54, 0x49e37}, {0x997e4, 0x998c7}},
     {{0x224, 4},
      {0x23c, 8},
      {0x49614, 0x740},
      {0x49d54, 0x231},
      {0x50224, 4},
      {0x5023c, 8},
      {0x990a4, 0x740},
      {0x997e4, 0x231}},
     {0xe3, 0xab, 0x32, 0x7b, 0x73, 0x1b, 0xf2, 0xf1, 0x74, 0x9b, 0x04,
      0x44, 0x1f, 0x5c, 0xb5, 0xab, 0xfc, 0x23, 0xf3, 0x41, 0xc3, 0x99,
      0x72, 0x8e, 0x2c, 0xb4, 0x6f, 0x68, 0xb1, 0x7a, 0x39, 0xb9}},
};

extern void aura_sha256(const void *data, size_t size, u8 digest[32]);

/* A role's __TEXT from its ASC node's first segment-ranges entry, named __TEXT. */
static bool windows_gpu_text(const char *path, u64 *phys, u32 *size)
{
    int node = adt_path_offset(adt, path);
    u32 len = 0;
    const struct adt_segment_ranges *seg =
        node < 0 ? NULL : adt_getprop(adt, node, "segment-ranges", &len);
    if (!seg || len < sizeof(*seg) || len % sizeof(*seg))
        return false;
    const char *names = adt_getprop(adt, node, "segment-names", &len);
    if (!names || len < 6 || memcmp(names, "__TEXT", 6) || (len > 6 && names[6] != ';'))
        return false;
    *phys = seg[0].phys;
    *size = seg[0].size;
    return *phys && *size && !(*phys & (SZ_16K - 1));
}

/* Returns false when the firmware cannot be measured (fw is then not published). */
static bool windows_gpu_fw_measure(struct windows_gpu_fw *fw)
{
    u64 gfx, gfx1;
    u32 gfx_size, gfx1_size;

    memset(fw, 0, sizeof(*fw));
    if (!windows_gpu_text("/arm-io/gfx-asc", &gfx, &gfx_size) ||
        !windows_gpu_text("/arm-io/gfx1-asc", &gfx1, &gfx1_size) || gfx1 != gfx + gfx_size ||
        gfx_size + gfx1_size < gfx_size) {
        printf("WIN-ESP: GPU firmware: no contiguous gfx/gfx1 __TEXT in the ADT\n");
        return false;
    }
    fw->text_phys = gfx;
    fw->text_size = gfx_size + gfx1_size;

    u8 *copy = malloc(fw->text_size);
    if (!copy) {
        printf("WIN-ESP: GPU firmware: no memory for a 0x%x byte copy\n", fw->text_size);
        return false;
    }
    enum exc_guard_t guard = exc_guard;
    int faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    memcpy(copy, (const void *)gfx, fw->text_size);
    exc_guard = guard;
    if (exc_count != faults) {
        printf("WIN-ESP: GPU firmware: __TEXT 0x%lx+0x%x faulted\n", gfx, fw->text_size);
        free(copy);
        return false;
    }

    /* Without a known build, the plain digest is still published for the log. */
    aura_sha256(copy, fw->text_size, fw->digest);
    for (size_t b = 0; b < ARRAY_SIZE(j815_gpu_fw_builds); b++) {
        const typeof(j815_gpu_fw_builds[0]) *k = &j815_gpu_fw_builds[b];
        static const char tags[2][4] = {"GKTS", "ECAP"};
        bool records = k->text_size == fw->text_size;

        for (int r = 0; records && r < 2; r++)
            for (int t = 0; records && t < 2; t++) {
                u32 off = k->entropy[r][t];
                records = off + 16 <= fw->text_size && !memcmp(copy + off, tags[t], 4) &&
                          copy[off + 4] == 8 && !copy[off + 5] && !copy[off + 6] &&
                          !copy[off + 7];
            }
        if (!records)
            continue;
        for (int r = 0; r < 2; r++)
            for (int t = 0; t < 2; t++)
                memset(copy + k->entropy[r][t] + 8, 0, 8);
        for (int i = 0; i < 8; i++)
            if (k->fill[i][0] + k->fill[i][1] <= fw->text_size)
                memset(copy + k->fill[i][0], 0, k->fill[i][1]);
        aura_sha256(copy, fw->text_size, fw->digest);
        if (!memcmp(fw->digest, k->sha, sizeof(fw->digest))) {
            fw->build = k->build;
            break;
        }
    }
    free(copy);

    printf("WIN-ESP: GPU firmware __TEXT 0x%lx+0x%x build 0x%x, digest ", fw->text_phys,
           fw->text_size, fw->build);
    for (int i = 0; i < 32; i++)
        printf("%02x", fw->digest[i]);
    printf("\n");
    return true;
}

void windows_esp_boot(const void *mu_gz, size_t mu_gz_size, const char *winpart)
{
    fb_set_active(true);
    printf("\nWIN-ESP: starting Aurora Windows Stage 2-W for J815...\n");

    if (chip_id != T8142) {
        printf("WIN-ESP: refusing: expected T8142 (got chip 0x%x)\n", chip_id);
        return;
    }

    /* The carrier partition comes from this image's winpart= line; the GPT fence checks it. */
    struct hv_ahci_nvme_req carrier_req;
    const char *why = NULL;
    if (windows_esp_part_parse(winpart, &carrier_req, &why) < 0) {
        printf("WIN-ESP: refusing: %s\n", why);
        return;
    }

    /* Windows runs indefinitely; disarm Stage 2's boot watchdog. */
    wdt_disarm_boot();

    u64 flags = HV_WINDOWS_GUEST_COMPAT | HV_WINDOWS_FB_SHADOW | HV_WINDOWS_MTP |
                HV_WINDOWS_CPUFREQ | HV_WINDOWS_TSO | HV_WINDOWS_SOFT_GIC_TRAPALL |
                HV_WINDOWS_T8152_AHCI;
    if (hv_windows_configure(flags) < 0) {
        printf("WIN-ESP: hv_windows_configure(0x%lx) failed\n", flags);
        return;
    }

    if (hv_init() < 0) {
        printf("WIN-ESP: hv_init() failed\n");
        return;
    }

    u8 n1_desc[HV_WINDOWS_N1_DESCRIPTOR_SIZE];
    memset(n1_desc, 0, sizeof(n1_desc));
    int n1_rc = hv_windows_n1_acquire(n1_desc, sizeof(n1_desc));
    bool n1_ok = (n1_rc == 0);
    printf("WIN-ESP: Centauri N1 handoff: %s (rc=%d)\n",
           n1_ok ? "acquired" : "skipped (non-fatal)", n1_rc);

    struct windows_gpu_fw gpu_fw;
    bool gpu_fw_ok = windows_gpu_fw_measure(&gpu_fw);

    /* Place guest RAM cleanly above Aura's heap, BGRA FB shadow, bounce pool, and MTP staging [0x10020000000, +2M). */
    u64 hw = heapblock_high_water();
    u64 min_phys = hw + (96UL << 20);
    u64 phys_base = ALIGN_UP(min_phys > J815_MTP_RESERVE_END ? min_phys : J815_MTP_RESERVE_END,
                             16UL << 20);
    u64 ram_base = cur_boot_args.phys_base & ~0xffffffffULL;
    u64 mem_top = cur_boot_args.phys_base + cur_boot_args.mem_size;
    if (phys_base >= mem_top) {
        printf("WIN-ESP: invalid guest RAM layout (phys=0x%lx top=0x%lx)\n", phys_base, mem_top);
        return;
    }
    u64 mem_size = mem_top - phys_base;

    /* Map /arm-io MMIO, then immediately unmap raw ANS/SART so guest can only use fenced AHCI. */
    if (!map_arm_io_mmio())
        return;
    unmap_adt_node_regs("/arm-io/ans");
    unmap_adt_node_regs("/arm-io/sart-ans");
    unmap_adt_node_regs("/arm-io/dart-ans");

    /* No serial cable here: show the guest's uart0 output on the panel instead (hv_logstrip.h). */
    if (hv_logstrip_map_guest_uart() < 0)
        printf("WIN-ESP: guest uart0 log strip unavailable\n");

    /* Attach carrier AHCI-over-NVMe (installs hardware LBA fence + hooks ABAR 0xF40000000). */
    if (hv_ahci_attach_nvme_direct(&carrier_req, phys_base, mem_top) < 0) {
        printf("WIN-ESP: carrier AHCI-over-NVMe attach failed\n");
        return;
    }

    /* Map guest DRAM (RAM-LOW + RAM-HIGH) and unmap MCC TZ carveouts. */
    u64 ram_low_size = cur_boot_args.phys_base - ram_base;
    if (ram_low_size && hv_map_hw(ram_base, ram_base, ram_low_size) < 0) {
        printf("WIN-ESP: failed to map RAM-LOW\n");
        return;
    }
    u64 ram_high_end = ram_base + cur_boot_args.rv3.mem_size_actual;
    if (cur_boot_args.revision <= 1)
        ram_high_end = ram_base + cur_boot_args.rv1.mem_size_actual;
    else if (cur_boot_args.revision == 2)
        ram_high_end = ram_base + cur_boot_args.rv2.mem_size_actual;
    if (ram_high_end < mem_top)
        ram_high_end = mem_top;
    if (hv_map_hw(phys_base, phys_base, ram_high_end - phys_base) < 0) {
        printf("WIN-ESP: failed to map RAM-HIGH\n");
        return;
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        if (mcc_carveouts[i].size)
            hv_unmap(mcc_carveouts[i].base, mcc_carveouts[i].size);
    }

    /* Read SEPFW / TrustCache / preoslog memory-map entries from live ADT. */
    int mm = adt_path_offset(adt, "/chosen/memory-map");
    if (mm < 0) {
        printf("WIN-ESP: missing /chosen/memory-map\n");
        return;
    }
    u64 sepfw[2] = {0, 0}, tc[2] = {0, 0}, preoslog[2] = {0, 0};
    if (ADT_GETPROP_ARRAY(adt, mm, "SEPFW", sepfw) != sizeof(sepfw) ||
        ADT_GETPROP_ARRAY(adt, mm, "TrustCache", tc) != sizeof(tc)) {
        printf("WIN-ESP: missing SEPFW or TrustCache\n");
        return;
    }
    bool has_preoslog = (ADT_GETPROP_ARRAY(adt, mm, "preoslog", preoslog) == sizeof(preoslog));

    /* Guest region layout (matching proxyclient/aura/hv/__init__.py:load_raw). */
    u64 cursor = phys_base + (16UL << 20);
    u64 adt_base = cursor;
    size_t adt_cap = ALIGN_UP(cur_boot_args.devtree_size + 0x4000u, SZ_16K);
    cursor += adt_cap;
    u64 tc_base = cursor;
    cursor += ALIGN_UP(tc[1], SZ_16K);
    u64 guest_base = ALIGN_UP(cursor, 0x10000ULL);

    /* Decompress Project Mu UEFI FD directly into guest_base. */
    unsigned int fd_len = 64u << 20;
    unsigned int src_len = (unsigned int)mu_gz_size;
    int zrc = tinf_gzip_uncompress((void *)guest_base, &fd_len, mu_gz, &src_len);
    if (zrc != TINF_OK || fd_len < 0x10000u) {
        printf("WIN-ESP: failed to decompress Mu UEFI FD (rc=%d len=%u)\n", zrc, fd_len);
        return;
    }
    printf("WIN-ESP: decompressed Mu UEFI FD: %u -> %u bytes at 0x%lx\n", src_len, fd_len,
           guest_base);

    u64 image_size = ALIGN_UP((u64)fd_len, SZ_16K);
    u64 sepfw_off = image_size;
    image_size += ALIGN_UP(sepfw[1], SZ_16K);
    u64 preoslog_off = image_size;
    if (has_preoslog)
        image_size += preoslog[1];
    u64 bootargs_off = image_size;
    u64 bootargs_size = 0x4000ULL;
    image_size += bootargs_size;

    if (guest_base + image_size > mem_top) {
        printf("WIN-ESP: Mu region exceeds guest RAM\n");
        return;
    }

    memcpy((void *)(guest_base + sepfw_off), (const void *)sepfw[0], sepfw[1]);
    memcpy((void *)tc_base, (const void *)tc[0], tc[1]);
    if (has_preoslog && preoslog[1])
        memcpy((void *)(guest_base + preoslog_off), (const void *)preoslog[0], preoslog[1]);

    /* Build guest ADT copy with memory-map updates and /chosen Windows handoff properties. */
    u8 *gadt = (u8 *)adt_base;
    size_t gadt_size = cur_boot_args.devtree_size;
    memcpy(gadt, adt, gadt_size);

    u64 new_sepfw[2] = {guest_base + sepfw_off, sepfw[1]};
    u64 new_tc[2] = {tc_base, tc[1]};
    u64 new_preoslog[2] = {guest_base + preoslog_off, preoslog[1]};
    u64 new_ba[2] = {guest_base + bootargs_off, bootargs_size};
    u64 new_kmh[2] = {guest_base, 0};

    adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "SEPFW", new_sepfw,
                          sizeof(new_sepfw));
    adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "TrustCache", new_tc,
                          sizeof(new_tc));
    adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "BootArgs", new_ba,
                          sizeof(new_ba));
    if (has_preoslog)
        adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "preoslog",
                              new_preoslog, sizeof(new_preoslog));
    if (adt_getprop(gadt, adt_path_offset(gadt, "/chosen/memory-map"), "Kernel-mach_header", NULL))
        adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "Kernel-mach_header",
                              new_kmh, sizeof(new_kmh));

    /* 24-byte /chosen/aura,windows-ahci-v1 handshake: ABAR, size, GSIV=972, boot=0 (disk). */
    struct {
        u64 abar;
        u64 size;
        u32 gsiv;
        u32 boot;
    } PACKED ahci_prop = {
        .abar = HV_AHCI_ABAR,
        .size = HV_AHCI_ABAR_SIZE,
        .gsiv = hv_ahci_intid(),
        .boot = 0,
    };
    u32 one = 1, zero = 0;
    if (!adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-ahci-v1",
                               &ahci_prop, sizeof(ahci_prop)) ||
        !adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-cpufreq-v1",
                               &one, sizeof(one)) ||
        !adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-mtp-disabled",
                               &zero, sizeof(zero)) ||
        !adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-usb-disabled",
                               &one, sizeof(one))) {
        printf("WIN-ESP: failed to insert /chosen Windows properties\n");
        return;
    }
    if (n1_ok) {
        adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-n1-v1", n1_desc,
                              sizeof(n1_desc));
    }
    if (gpu_fw_ok &&
        !adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen", "aura,windows-gpu-fw-v1",
                               &gpu_fw, sizeof(gpu_fw)))
        printf("WIN-ESP: failed to insert /chosen/aura,windows-gpu-fw-v1\n");
#ifdef WINDOWS_UNIFIED_DISPLAY
    /* Mu (AuraJ813UnifiedDisplay.c): exactly 4 bytes, LE 1, selects the unified GPU+panel
     * device AURA8171 and withholds AURA8170 + AURA8180. Any other value keeps the pair. */
    if (!adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen",
                               "aura,windows-unified-display-v1", &one, sizeof(one)))
        printf("WIN-ESP: failed to insert /chosen/aura,windows-unified-display-v1\n");
    else
        printf("WIN-ESP: unified display selected (AURA8171)\n");
#endif

    u64 new_dt[2] = {adt_base, ALIGN_UP(gadt_size, SZ_16K)};
    adt_buf_set_or_insert(gadt, &gadt_size, adt_cap, "/chosen/memory-map", "DeviceTree", new_dt,
                          sizeof(new_dt));

    /* Build guest boot_args. */
    struct boot_args gba;
    memcpy(&gba, &cur_boot_args, sizeof(gba));
    gba.mem_size = mem_size;
    gba.phys_base = phys_base;
    gba.virt_base = 0xfffffe0010000000ULL + (phys_base & ((32UL << 20) - 1));
    gba.devtree = (void *)(adt_base - phys_base + gba.virt_base);
    gba.devtree_size = (u32)gadt_size;
    gba.top_of_kernel_data = guest_base + image_size;
    memcpy((void *)(guest_base + bootargs_off), &gba, sizeof(gba));

    dc_cvau_range((void *)adt_base, (guest_base + image_size) - adt_base);
    ic_ivau_range((void *)guest_base, fd_len);

    printf("WIN-ESP: jumping to Mu UEFI at 0x%lx (boot_args=0x%lx)...\n",
           (u64)(guest_base + J815_MU_ENTRY_OFFSET), (u64)(guest_base + bootargs_off));
    fb_shutdown(false);
    hv_logstrip_start();

    u64 regs[4] = {guest_base + bootargs_off, 0, 0, 0};
    int status = hv_start((void *)(guest_base + J815_MU_ENTRY_OFFSET), regs);
    printf("WIN-ESP: guest exited with status %d\n", status);
    /* PSCI SYSTEM_RESET (2): a normal restart, no 60 s log hold. SYSTEM_OFF (1) keeps the hold
     * for the case the power-off below falls back to a restart, so its reason stays readable. */
    if (status == 2) {
        hv_logstrip_clean_exit();
        /* A restart: clear the power-off flag a previous Shut down may have left set. */
        pmu_prepare_shutdown(false);
    }

    /* hv_ahci_session_end() inside hv_start() already shut down NVMe cleanly. */
    if (status == 1) {
        /* PSCI SYSTEM_OFF: power off like the Linux macsmc-reboot driver does (MBSE = offw, the
         * PMU shutdown flag, then MBSE = off1). A reboot is the fallback if the SMC ignores it. */
        bool nvme_down = hv_ahci_nvme_reset_close();
        /* The guest's SMC drivers leave the SMC running with their session: adopt it. */
        smc_dev_t *smc = nvme_down ? smc_init_adopt_timed(2 * USEC_PER_SEC) : NULL;
        if (!nvme_down)
            printf("WIN-ESP: power-off skipped: the NVMe close was not confirmed\n");
        else if (!smc)
            printf("WIN-ESP: power-off skipped: no SMC\n");
        if (smc) {
            if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_OFFW))
                printf("WIN-ESP: MBSE = offw failed\n");
            if (pmu_prepare_shutdown(true))
                printf("WIN-ESP: no PMU shutdown flag, the machine may restart\n");
            iodev_console_flush();
            if (smc_write_u32(smc, SMC_KEY_MBSE, SMC_MBSE_OFF1))
                printf("WIN-ESP: MBSE = off1 failed\n");
            else
                mdelay(100);
            printf("WIN-ESP: still running after off1, restarting instead\n");
            smc_shutdown(smc);
        }
    }
    flush_and_reboot();
}
