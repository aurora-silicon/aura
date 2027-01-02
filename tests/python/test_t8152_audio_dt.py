# SPDX-License-Identifier: MIT
"""The T8152 DT path runs amp configuration and speaker ID before fdt_pack().

Extracts the real dt_prepare_t8152() from src/kboot.c and runs it against the in-tree
libfdt in both loader modes (with and without aurora,minimal-boot), checking that both
steps run while the tree still has room.
"""
from fdt_harness import PRELUDE, REPO, definition, run

HARNESS = PRELUDE + r'''
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

static void *adt = (void *)0xad7;
static bool dt_ready;
static char calls[512];
static int amp_written;
static int speaker_id_called;

static int leaf(const char *name)
{
    strcat(calls, name);
    strcat(calls, " ");
    return 0;
}

static int dt_set_serial_number(void) { return leaf("serial"); }
static int dt_set_display_t8152(void) { return leaf("display"); }
static int dt_set_live_afk_t8152(void) { return leaf("afk"); }
static int dt_set_gpu(void *tree) { assert(tree == dt); return leaf("gpu"); }
static int dt_set_t8152_dcp_handoff(void) { return 0; }
static void dt_set_t8152_dcpext_handoff(void) {}
static void dt_set_dcpext_t8152(void) { leaf("dcpext"); }
static void dt_set_t8152_isp(void) {}
static int dt_set_ave(void) { return 0; }
static int dt_set_dcp_state_t8152(void) { return leaf("dcp_state"); }
static void dt_set_pmp_t8152(void) {}
static void dt_set_isp_adt_t8152(void) {}
static int dt_set_gpu_perf_states_t8152(void *tree) { assert(tree == dt); return 0; }
static int dt_set_clpc_low_power(void) { return 0; }
static int dt_set_cpus(void) { return leaf("cpus"); }
static int dt_set_mac_addresses(void) { return leaf("mac"); }
static int dt_set_nvram(void) { return 0; }
static int kboot_setup_atc(void *tree) { assert(tree == dt); return leaf("atc"); }
static int dt_set_acio_tunables(void) { return leaf("acio"); }
static int dt_set_pcie_tunables(void) { return leaf("pcie"); }
static int dt_prune_absent_blocks(void *tree) { assert(tree == dt); return leaf("prune"); }
static void dt_copy_dart_tunables(const char *const *darts)
{
    assert(darts[0] && !strcmp(darts[0], "dart-acio"));
    assert(darts[1] && !strcmp(darts[1], "dart-apciec"));
    assert(darts[2] == NULL);
    leaf("dart");
}
static int dt_set_fb2_t8152(void) { return leaf("fb2"); }
static struct {
    u64 phys_base, mem_size;
} cur_boot_args = {0x10000000000, 0x200000000};
static int dart_reserve_legacy_tables(void *tree, u64 base, u64 size)
{
    assert(tree == dt && base == cur_boot_args.phys_base && size == cur_boot_args.mem_size);
    return leaf("legacy");
}
static int dt_set_sep(void) { return 0; }
__attribute__((unused)) static int dt_set_ane_firmware(void) { return 0; }
static int dt_setup_sio(void) { return 0; }
static int dt_set_memory(void) { return leaf("memory"); }
static void dt_reserve_rtbuddyseg_logs(void) { leaf("logs"); }

static int kboot_audio_amp_config(void *tree, const void *from)
{
    static const u8 row[4] = {0x00, 0x0f, 0x00, 0x02};
    int node = fdt_node_offset_by_compatible(tree, -1, "ti,sn012776");
    assert(tree == dt && from == adt && node >= 0);
    /* Must succeed before fdt_pack() removes free space from the tree. */
    amp_written = (fdt_setprop(tree, node, "apple,speaker-config", row, sizeof(row)) == 0);
    leaf("amp");
    return 0;
}

static int kboot_audio_speaker_id(void *tree, const void *from)
{
    assert(tree == dt && from == adt);
    speaker_id_called = 1;
    leaf("speaker_id");
    return 0;
}

@BODY@

static void build_tree(bool minimal)
{
    static const char aic_compat[] = "apple,t8152-aic3\0apple,t8122-aic3";
    fdt32_t reg38 = cpu_to_fdt32(0x38);

    fresh();
    dt_ready = false;
    calls[0] = '\0';
    amp_written = 0;
    speaker_id_called = 0;

    if (minimal)
        assert(!fdt_setprop(dt, 0, "aurora,minimal-boot", NULL, 0));

    int soc = node_at("/", "soc");
    int aic = fdt_add_subnode(dt, soc, "interrupt-controller@301000000");
    assert(aic >= 0);
    assert(!fdt_setprop(dt, aic, "compatible", aic_compat, sizeof(aic_compat)));

    int i2c = fdt_add_subnode(dt, fdt_path_offset(dt, "/soc"), "i2c@33101c000");
    assert(i2c >= 0);
    int amp = fdt_add_subnode(dt, i2c, "codec@38");
    assert(amp >= 0);
    assert(!fdt_setprop_string(dt, amp, "compatible", "ti,sn012776"));
    assert(!fdt_setprop(dt, amp, "reg", &reg38, sizeof(reg38)));
}

int main(void)
{
    /* 1. Minimal-boot mode: amp set, speaker ID called. */
    build_tree(true);
    assert(dt_prepare_t8152() == 0);
    assert(dt_ready);
    assert(amp_written == 1);
    assert(speaker_id_called == 1);
    int amp = fdt_node_offset_by_compatible(dt, -1, "ti,sn012776");
    int len = 0;
    const u8 *cfg = fdt_getprop(dt, amp, "apple,speaker-config", &len);
    assert(cfg && len == 4 && cfg[1] == 0x0f);
    assert(!strcmp(calls,
                   "amp speaker_id serial display afk gpu dcpext dcp_state cpus mac "
                   "atc acio pcie prune dart fb2 legacy memory logs "));

    /* 2. Non-minimal mode: same audio setup, skips minimal-only steps. */
    build_tree(false);
    assert(dt_prepare_t8152() == 0);
    assert(dt_ready);
    assert(amp_written == 1);
    assert(speaker_id_called == 1);
    assert(!strcmp(calls, "amp speaker_id dcp_state cpus mac atc acio pcie prune dart fb2 legacy memory logs "));

    puts("t8152-audio-dt ok");
    return 0;
}
'''


def test_t8152_audio_dt(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    body = definition(source, "static int dt_prepare_t8152(void)")
    run(tmp_path, "t8152_audio_dt", HARNESS.replace("@BODY@", body), "t8152-audio-dt ok")
