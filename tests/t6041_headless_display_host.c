/* SPDX-License-Identifier: MIT */
/*
 * Host integration test for headless T6041 (J575c) internal DCP sleep-host handoff.
 *
 * Reuses the production kboot_display_handoff.c + libfdt harness and synthetic DART/PMGR world
 * from t6041_display_host.c without touching hardware or embedding Apple firmware bytes.
 */
#define main desktop26_main
#include "t6041_display_host.c"
#undef main

static const char J575C[] = "apple,j575c\0apple,t6041\0apple,arm-platform";
static const char J773S[] = "apple,j773s\0apple,t6040\0apple,arm-platform";

#define UUID27          "964EDE5B-8F78-38C2-A727-519CC9F0AF27"
#define UUID27_26B131   "71F140DC-F18D-31B3-9772-537A5CC8400D"
#define EXT2            0x606e00000ULL
#define EXT_DART2       0x606340000ULL
#define DUMMY_VRAM      (TB + 0x2c0000000ULL)
#define DUMMY_VRAM_SIZE 0x20000ULL

static u64 ext_headless_base(int which)
{
    return which == 0 ? EXT0 : which == 1 ? EXT1 : EXT2;
}

static u64 ext_headless_dart_base(int which)
{
    return which == 0 ? EXT_DART0 : which == 1 ? EXT_DART1 : EXT_DART2;
}

static void build_ext_headless(void *dt, int which)
{
    if (which < 2) {
        build_ext(dt, which);
        return;
    }
    const u64 base = ext_headless_base(which);
    const u64 dart_base = ext_headless_dart_base(which);
    const u32 dart_ph = 100 + which;
    char name[64], path[96];
    snprintf(name, sizeof(name), "iommu@%llx", (unsigned long long)dart_base);
    dart(dt, 0, name, dart_base, dart_ph);
    snprintf(name, sizeof(name), "dcp@%llx", (unsigned long long)base);
    int dcp = OK(fdt_add_subnode(dt, 0, name));
    OK(fdt_setprop_string(dt, dcp, "compatible", "apple,t6041-dcpext"));
    reg2(dt, dcp, base, 0x4000);
    iommus(dt, dcp, dart_ph, 23);
    OK(fdt_setprop_string(dt, dcp, "status", "disabled"));
    fdt32_t mr[3];
    static const char *const parts[] = {"text", "data", "heap"};
    for (int i = 0; i < 3; i++) {
        snprintf(name, sizeof(name), "dcpext%d-%s", which, parts[i]);
        int region = OK(fdt_add_subnode(dt, fdt_path_offset(dt, "/reserved-memory"), name));
        OK(fdt_setprop_string(dt, region, "compatible", "apple,asc-mem"));
        reg2(dt, region, 0, 0x4000);
        OK(fdt_setprop_empty(dt, region, "no-map"));
        OK(fdt_setprop_string(dt, region, "status", "disabled"));
        OK(fdt_setprop_u32(dt, region, "phandle", 110 + which * 3 + i));
        mr[i] = cpu_to_fdt32(110 + which * 3 + i);
    }
    snprintf(path, sizeof(path), "/dcp@%llx", (unsigned long long)base);
    dcp = fdt_path_offset(dt, path);
    OK(fdt_setprop(dt, dcp, "memory-region", mr, sizeof(mr)));
    static const char names[] = "text\0data\0heap";
    OK(fdt_setprop(dt, dcp, "memory-region-names", names, sizeof(names)));
}

static void world_ext_headless(int which)
{
    if (which < 2) {
        world_ext(which);
        return;
    }
    const u64 base = ext_headless_base(which);
    const u64 dart_base = ext_headless_dart_base(which);
    struct seg ext[4] = {
        {segs[SEG_TEXT].phys, 0, segs[SEG_TEXT].remap, segs[SEG_TEXT].size, 1},
        {TB + 0x281200000ULL + which * 0x200000, 0, TB + 0x51000000 + which * 0x100000, 0x8000, 0},
        {TB + 0x28030000ULL + which * 0x40000, 0, TB + 0x28030000ULL + which * 0x40000, 0x4000,
         0xa},
        {TB + 0x282200000ULL + which * 0x200000, ~0ULL, TB + 0x52000000 + which * 0x100000, 0x10000,
         2},
    };
    char path[96];
    snprintf(path, sizeof(path), "/arm-io/dcpext%d", which);
    reg_add(path, base, 0x4000);
    snprintf(path, sizeof(path), "/arm-io/dart-dcpext%d", which);
    reg_add(path, dart_base, 0x4000);
    snprintf(path, sizeof(path), "/arm-io/dcpext%d/iop-dcpext%d-nub", which, which);
    prop_set(path, "segment-ranges", ext, sizeof(ext));
    prop_str(path, "segment-names", "__TEXT;__DATA;__OS_LOG;unknown");
    prop_u32(path, "pre-loaded", 1);
    prop_u32(path, "running", 1);
}

static void world_headless(bool with_disp_heap, bool bad_disp_pa, bool zero_vram_size)
{
    struct opts opts = {0};
    world_j616s(&opts);
    chip_id = T6041;
    /* No panel: the ADT's disp0 is external, as on every desktop (t6041_headless()). */
    prop_u32("/arm-io/disp0", "external", 1);

    /* Headless internal DCP has no /vram segment in iop-dcp-nub. */
    const char *nub = "/arm-io/dcp/iop-dcp-nub";
    prop_set(nub, "segment-ranges", segs, (NSEGS - 1) * sizeof(segs[0]));
    prop_str(nub, "segment-names", "__TEXT;__DATA;__OS_LOG;unknown;unknown;unknown");

    /* /vram is iBoot's dummy boot framebuffer outside the firmware segments. */
    node_drop("/vram");
    reg_add("/vram", DUMMY_VRAM, zero_vram_size ? 0 : DUMMY_VRAM_SIZE);
    fb_base = DUMMY_VRAM;
    cur_boot_args.video.stride = 4096;
    cur_boot_args.video.height = 16;

    /* Rebuild DART page tables without SEG_VRAM; disp0 maps dummy /vram pages. */
    struct pt pd = {TB + 0x2f0000000ULL, TB + 0x2f0004000ULL};
    struct pt p0 = {TB + 0x2f0100000ULL, TB + 0x2f0104000ULL};
    struct pt pp = {TB + 0x2f0200000ULL, TB + 0x2f0204000ULL};
    memset(mem(pd.lo, 0x20000), 0, 0x20000);
    memset(mem(p0.lo, 0x10000), 0, 0x10000);
    memset(mem(pp.lo, 0x10000), 0, 0x10000);
    for (int i = 0; i < NSEGS - 1; i++) {
        if (i != SEG_OSLOG)
            pt_map(&pd, segs[i].remap - TB, segs[i].phys, seg_size(i));
        if (with_disp_heap && i == SEG_HEAP4)
            pt_map(&p0, segs[i].remap - TB, segs[i].phys, seg_size(i));
        if (PIODMA_SEGS & (1u << i))
            pt_map(&pp, segs[i].remap - TB, segs[i].phys, seg_size(i));
    }
    pt_map(&p0, 0x1a54000, DUMMY_VRAM, 0x8000);
    if (bad_disp_pa)
        pt_map(&p0, 0x5000000, TB + 0x10000000, 0x4000);

    poke32(DART_DCP + 0x1400 + 4 * SID_DCP, ttbr_of(pd.lo));
    poke32(DART_DISP0 + 0x1400 + 4 * SID_DISP, ttbr_of(p0.lo));
    poke32(DART_DISP0 + 0x1400 + 4 * SID_PIODMA, ttbr_of(pp.lo));
}

/*
 * A panel-less M4 Pro (J773s): the live ADT has no internal display processor and no display
 * pipe at all, only the external processors, loaded and running.
 */
static void world_dcpext_only(void)
{
    world_headless(false, false, false);
    chip_id = T6040;
    node_drop("/arm-io/dcp/iop-dcp-nub");
    node_drop("/arm-io/dcp");
    node_drop("/arm-io/disp0");
    node_drop("/arm-io/dart-dcp");
    node_drop("/arm-io/dart-disp0");
}

static void check_ext_published_ex(const void *dt, int which, bool want, const char *want_uuid)
{
    char path[40], ph_name[24];
    int len = 0;
    snprintf(path, sizeof(path), "/dcp@%llx", (unsigned long long)ext_headless_base(which));
    int ext = fdt_path_offset(dt, path);
    const fdt32_t *mr = ext < 0 ? NULL : fdt_getprop(dt, ext, "memory-region", NULL);
    check(ext >= 0 && mr && status_is(dt, ext, "disabled"),
          "dcpext%d stays disabled for the display gate", which);
    if (ext < 0 || !mr)
        return;
    const char *euuid = fdt_getprop(dt, ext, "apple,firmware-uuid", NULL);
    const void *cids = fdt_getprop(dt, ext, "apple,clock-ids", &len);
    if (!want) {
        check(!fdt_getprop(dt, ext, "apple,firmware-version", NULL) &&
                  !fdt_getprop(dt, ext, "apple,firmware-compat", NULL) && !euuid && !cids,
              "dcpext%d refused cleanly without firmware or clock properties", which);
        for (int j = 0; j < 3; j++) {
            int region = fdt_node_offset_by_phandle(dt, fdt32_ld(&mr[j]));
            check(region >= 0 && status_is(dt, region, "disabled"),
                  "dcpext%d placeholder %d stays disabled on refusal", which, j);
        }
        return;
    }
    int text_reg = fdt_node_offset_by_phandle(dt, fdt32_ld(&mr[0]));
    const char *text_name = text_reg < 0 ? NULL : fdt_get_name(dt, text_reg, NULL);
    check(text_name && !strncmp(text_name, "dcp-text@", 9),
          "dcpext%d text points to shared dcp-text@", which);
    snprintf(ph_name, sizeof(ph_name), "dcpext%d-text", which);
    check(fdt_subnode_offset(dt, fdt_path_offset(dt, "/reserved-memory"), ph_name) < 0,
          "dcpext%d text placeholder removed", which);
    for (int j = 1; j < 3; j++) {
        int region = fdt_node_offset_by_phandle(dt, fdt32_ld(&mr[j]));
        check(region >= 0 && status_is(dt, region, "okay"), "dcpext%d segment %d enabled", which,
              j);
    }
    if (want_uuid) {
        const u32 want_ver[3] = {27, 2, 0};
        check(u32s_are(dt, ext, "apple,firmware-version", want_ver, 3) &&
                  u32s_are(dt, ext, "apple,firmware-compat", want_ver, 3) && euuid &&
                  !strcmp(euuid, want_uuid) && cids && len == 0,
              "dcpext%d published on 27.2 with matching UUID and empty apple,clock-ids", which);
    } else {
        const u32 want_ver[3] = {26, 6, 2};
        check(u32s_are(dt, ext, "apple,firmware-version", want_ver, 3) &&
                  u32s_are(dt, ext, "apple,firmware-compat", want_ver, 3) && !euuid && !cids,
              "dcpext%d published on 26.6.2 without 27.2 UUID or clock-ids", which);
    }
}

static void check_ext_published(const void *dt, int which)
{
    check_ext_published_ex(dt, which, true, NULL);
}

static void check_headless_sleep_host(const void *dt, bool with_disp_heap)
{
    int dcp = alias_node(dt, "dcp");
    int disp = alias_node(dt, "disp0");
    int pio = alias_node(dt, "disp0-piodma");
    int dart_disp = fdt_path_offset(dt, "/soc/iommu@402300000");

    check(marker_set(dt, dcp) && marker_set(dt, disp) && marker_set(dt, pio),
          "sleep-host: " MARKER " set on dcp, display and piodma");
    check(status_is(dt, dcp, "disabled") && status_is(dt, disp, "disabled") &&
              status_is(dt, dart_disp, "disabled"),
          "sleep-host: dcp, display and disp0 DART stay disabled for kernel gate");
    check(linked_segments(dt, dcp) == (1u << (NSEGS - 1)) - 1 && region_count(dt, dcp) == NSEGS - 1,
          "sleep-host: all 6 headless iop-dcp-nub segments published on dcp");
    check(linked_segments(dt, pio) == PIODMA_SEGS && dvas_match(dt, pio, PIODMA_SEGS),
          "sleep-host: piodma segment published");

    int fb_idx = fdt_stringlist_search(dt, disp, "memory-region-names", "framebuffer");
    int fb = fb_idx >= 0 ? region_at(dt, disp, fb_idx) : -1;
    u64 fb_phys = 0, fb_sz = 0;
    check(fb >= 0 && !fdt_node_check_compatible(dt, fb, "framebuffer") &&
              reg_of(dt, fb, &fb_phys, &fb_sz) && fb_phys == DUMMY_VRAM && fb_sz == 0x10000,
          "sleep-host: display has dummy boot framebuffer memory-region");
    int want_disp_regions = with_disp_heap ? 2 : 1;
    check(region_count(dt, disp) == want_disp_regions &&
              fdt_stringlist_count(dt, disp, "memory-region-names") == want_disp_regions,
          "sleep-host: display memory-region count matches (%d)", want_disp_regions);
    if (with_disp_heap)
        check(segment_region(dt, disp, SEG_HEAP4) >= 0,
              "sleep-host: display kept its DART-mapped heap segment alongside framebuffer");
    check(mmio_writes == 1 && last_write == DART_DCP + 0x200 && (peek32(DART_DCP + 0x200) & 1),
          "sleep-host: dart-dcp locked after validation");
    oslog_check(dt, true);
    check_ext_published(dt, 0);
    check_ext_published(dt, 1);
}

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    const char *s = argv[1];
    static u8 dt[DT_SIZE], in[DT_SIZE];

    bool with_disp_heap = is(s, "j575c-sleep-host-heap");
    bool bad_disp_pa = is(s, "j575c-sleep-host-bad-disp-pa");
    bool zero_vram = is(s, "j575c-sleep-host-zero-vram");
    bool dcpext_only_27 =
        is(s, "j773s-dcpext-only-27") || is(s, "j773s-dcpext-only-27-26b131") ||
        is(s, "j773s-dcpext-only-27-repeat") || is(s, "j773s-dcpext-only-27-dcpext1-only") ||
        is(s, "j773s-dcpext-only-27-wrong-uuid") || is(s, "j773s-dcpext-only-27-mixed-uuid") ||
        is(s, "j773s-dcpext-only-27-stage1-refuse-26b131");
    bool dcpext_only = is(s, "j773s-dcpext-only") || is(s, "j773s-dcpext-only-repeat") ||
                       is(s, "j773s-dcpext-only-wrong-os") || dcpext_only_27;
    bool is_26b131 = is(s, "j773s-dcpext-only-27-26b131") ||
                     is(s, "j773s-dcpext-only-27-dcpext1-only") ||
                     is(s, "j773s-dcpext-only-27-stage1-refuse-26b131");
    const char *want_uuid = is_26b131 ? UUID27_26B131 : UUID27;
    if (dcpext_only)
        world_dcpext_only();
    else
        world_headless(with_disp_heap, bad_disp_pa, zero_vram);

    if (dcpext_only) {
        build_dt(dt, J773S, sizeof(J773S));
        if (is(s, "j773s-dcpext-only-wrong-os"))
            os_firmware =
                (struct fw_version_info){V27_0, "27.0", {27, 0, 0}, 3, "mBoot-20457.1.29"};
        else if (dcpext_only_27)
            os_firmware =
                (struct fw_version_info){V27_2, "27.2", {27, 2, 0}, 3, "mBoot-20457.41.3"};
        for (int i = 0; i < 3; i++) {
            build_ext_headless(dt, i);
            if (is(s, "j773s-dcpext-only-27-dcpext1-only") && i != 1)
                continue;
            world_ext_headless(i);
            char nub[96];
            snprintf(nub, sizeof(nub), "/arm-io/dcpext%d/iop-dcpext%d-nub", i, i);
            if (is(s, "j773s-dcpext-only-27-wrong-uuid"))
                prop_str(nub, "uuid", DCP_UUID);
            else if (is(s, "j773s-dcpext-only-27-mixed-uuid")) {
                if (i == 0)
                    prop_str(nub, "uuid", UUID27);
                else if (i == 1)
                    prop_str(nub, "uuid", UUID27_26B131);
            } else if (dcpext_only_27) {
                prop_str(nub, "uuid", want_uuid);
            }
        }
    } else if (is(s, "j616c-no-vram")) {
        build_dt(dt, J616C, sizeof(J616C));
    } else {
        build_dt(dt, J575C, sizeof(J575C));
        build_ext(dt, 0);
        build_ext(dt, 1);
        world_ext(0);
        world_ext(1);
        if (!is(s, "j575c-external-only"))
            OK(fdt_setprop_empty(dt, alias_node(dt, "dcp"), "apple,sleep-host-stop"));
    }

    OK(fdt_pack(dt));
    OK(fdt_open_into(dt, dt, DT_SIZE));
    memcpy(in, dt, fdt_totalsize(dt));

    mmio_reads = mmio_writes = 0;
    check(dt_set_display_handoff(dt) == 0, "dt_set_display_handoff() returns 0");
    check(exc_count == 0, "no MMIO fault");

    if (is(s, "j575c-sleep-host") || is(s, "j575c-sleep-host-heap") ||
        is(s, "j575c-sleep-host-repeat")) {
        check_headless_sleep_host(dt, with_disp_heap);
        if (is(s, "j575c-sleep-host-repeat")) {
            static u8 first[DT_SIZE];
            memcpy(first, dt, fdt_totalsize(dt));
            int writes = mmio_writes;
            check(dt_set_display_handoff(dt) == 0 && fdt_totalsize(dt) == fdt_totalsize(first) &&
                      !memcmp(first, dt, fdt_totalsize(first)) && mmio_writes == writes,
                  "repeat call leaves FDT identical and writes no MMIO");
        }
    } else if (is(s, "j575c-external-only") || is(s, "j575c-sleep-host-bad-disp-pa") ||
               is(s, "j575c-sleep-host-zero-vram")) {
        int dcp = alias_node(dt, "dcp");
        int disp = alias_node(dt, "disp0");
        int dart_disp = fdt_path_offset(dt, "/soc/iommu@402300000");
        check(!marker_set(dt, dcp) && !marker_set(dt, disp),
              "external-only/fallback: no internal handoff marker set");
        check(mmio_writes == 0 && !(peek32(DART_DCP + 0x200) & 1),
              "external-only/fallback: dart-dcp left unlocked");
        check(status_is(dt, disp, "okay") && status_is(dt, dart_disp, "okay"),
              "external-only/fallback: display subsystem and disp0 DART enabled for externals");
        int fb_idx = fdt_stringlist_search(dt, disp, "memory-region-names", "framebuffer");
        check(fb_idx >= 0 && region_at(dt, disp, fb_idx) >= 0,
              "external-only/fallback: display subsystem has framebuffer memory-region");
        check_ext_published(dt, 0);
        check_ext_published(dt, 1);
    } else if (is(s, "j773s-dcpext-only-wrong-os")) {
        check(fdt_totalsize(dt) == fdt_totalsize(in) && !memcmp(in, dt, fdt_totalsize(in)),
              "dcpext-only wrong-os: FDT byte for byte unchanged");
        check(mmio_reads == 0 && mmio_writes == 0, "dcpext-only wrong-os: zero MMIO");
    } else if (is(s, "j773s-dcpext-only-27-wrong-uuid") ||
               is(s, "j773s-dcpext-only-27-stage1-refuse-26b131")) {
        int dcp = alias_node(dt, "dcp");
        int disp = alias_node(dt, "disp0");
        int dart_disp = fdt_path_offset(dt, "/soc/iommu@402300000");
        check(!marker_set(dt, dcp) && !marker_set(dt, disp),
              "dcpext-only refused: no internal handoff marker set");
        check(mmio_reads == 0 && mmio_writes == 0, "dcpext-only refused: zero MMIO");
        check(status_is(dt, dcp, "disabled") && status_is(dt, disp, "disabled") &&
                  status_is(dt, dart_disp, "disabled"),
              "dcpext-only refused: dcp, display subsystem and disp0 DART stay disabled");
        for (int i = 0; i < 3; i++)
            check_ext_published_ex(dt, i, false, NULL);
    } else if (dcpext_only) {
        int dcp = alias_node(dt, "dcp");
        int disp = alias_node(dt, "disp0");
        int dart_disp = fdt_path_offset(dt, "/soc/iommu@402300000");
        const char *exp_uuid = dcpext_only_27 ? want_uuid : NULL;
        check(!marker_set(dt, dcp) && !marker_set(dt, disp),
              "dcpext-only: no internal handoff marker set");
        check(mmio_reads == 0 && mmio_writes == 0, "dcpext-only: zero MMIO");
        check(status_is(dt, dcp, "disabled"), "dcpext-only: the internal processor stays disabled");
        check(status_is(dt, disp, "okay"),
              "dcpext-only: display subsystem enabled for the external processors");
        check(status_is(dt, dart_disp, "disabled"),
              "dcpext-only: the display DART the ADT does not have stays disabled");
        int fb_idx = fdt_stringlist_search(dt, disp, "memory-region-names", "framebuffer");
        check(fb_idx >= 0 && region_at(dt, disp, fb_idx) >= 0,
              "dcpext-only: display subsystem has framebuffer memory-region");
        if (is(s, "j773s-dcpext-only-27-dcpext1-only")) {
            check_ext_published_ex(dt, 0, false, NULL);
            check_ext_published_ex(dt, 1, true, exp_uuid);
            check_ext_published_ex(dt, 2, false, NULL);
        } else if (is(s, "j773s-dcpext-only-27-mixed-uuid")) {
            check_ext_published_ex(dt, 0, true, exp_uuid);
            check_ext_published_ex(dt, 1, false, NULL);
            check_ext_published_ex(dt, 2, false, NULL);
        } else {
            for (int i = 0; i < 3; i++)
                check_ext_published_ex(dt, i, true, exp_uuid);
        }
        if (is(s, "j773s-dcpext-only-repeat") || is(s, "j773s-dcpext-only-27-repeat")) {
            static u8 first[DT_SIZE];
            memcpy(first, dt, fdt_totalsize(dt));
            check(dt_set_display_handoff(dt) == 0 && fdt_totalsize(dt) == fdt_totalsize(first) &&
                      !memcmp(first, dt, fdt_totalsize(first)) && mmio_reads == 0 &&
                      mmio_writes == 0,
                  "dcpext-only: repeat call leaves FDT identical and writes no MMIO");
        }
    } else if (is(s, "j616c-no-vram")) {
        refusal_check(in, dt, true);
    } else {
        printf("FAIL unknown scenario %s\n", s);
        return 2;
    }

    printf("%s: %s\n", s, failures ? "FAIL" : "pass");
    return failures ? 1 : 0;
}
