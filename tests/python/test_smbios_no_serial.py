# SPDX-License-Identifier: MIT
"""An empty serial number leaves the SMBIOS serial fields out and nothing else."""

from fdt_harness import PRELUDE, REPO, definition, run


def test_smbios_without_a_serial_number(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    first = source.index("/* SMBIOS 3.7 values used below */")
    defines = source[first:source.index("/* An ADT string property", first)]
    functions = "".join(
        definition(source, signature)
        for signature in (
            "static const char *adt_string(",
            "static int dt_smbios_node(",
            "static u32 smbios_memory_type(",
            "static void dt_cpu_summary(",
            "static const char *adt_padded_string(",
            "static u32 dt_dram_data_rate(",
            "static u32 dt_l2_summary(",
            "static u32 smbios_cache_size16(",
            "static bool smbios_is_date(",
            "static void smbios_product_name(",
            "static int dt_set_smbios(void)\n",
        )
    )
    code = (
        PRELUDE
        + r"""
#define ID_AA64PFR1_SME 1
#define SYS_ID_AA64PFR1_EL1 0
#define FIELD_GET(mask, val) ((val) & (mask))
#define mrs(reg) (reg)
#define min(a, b) ((a) < (b) ? (a) : (b))
#define BIT(x) (1UL << (x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ADT_GETPROP(blob, node, name, val) \
    ((void)(blob), (void)(node), (void)(name), (void)(val), -1)
static const char *aura_version = "host";
static void *adt;
static const char *serial;
static u32 serial_len;
static bool in_el2(void) { return true; }
static int rust_platform_uuid(u8 *uuid) { (void)uuid; return -1; }
static int adt_path_offset(void *blob, const char *path)
{
    (void)blob;
    return !strcmp(path, "/") ? 0 : -1;
}
static const char *adt_getprop(void *blob, int node, const char *name, u32 *len)
{
    (void)blob;
    assert(node == 0);
    const char *value = !strcmp(name, "manufacturer") ? "Apple Inc."
                        : !strcmp(name, "model")      ? "Mac14,2"
                        : !strcmp(name, "target-type") ? "J413"
                                                       : NULL;
    if (!strcmp(name, "serial-number")) {
        *len = serial_len;
        return serial;
    }
    if (value)
        *len = strlen(value) + 1;
    return value;
}
"""
        + defines
        + functions
        + r"""
static const char *value(const char *path, const char *name)
{
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    return fdt_getprop(dt, node, name, NULL);
}
static void check(const char *text, u32 len, const char *expect)
{
    static const char *const nodes[] = {"/smbios/smbios/system", "/smbios/smbios/chassis"};
    fresh();
    serial = text;
    serial_len = len;
    assert(!dt_set_smbios());
    for (unsigned i = 0; i < 2; i++) {
        const char *got = value(nodes[i], "serial");
        assert(expect ? got && !strcmp(got, expect) : !got);
        assert(!strcmp(value(nodes[i], "manufacturer"), "Apple Inc."));
    }
    assert(!strcmp(value("/smbios/smbios/system", "sku"), "Mac14,2"));
    assert(!strcmp(value("/smbios/smbios/baseboard", "product"), "J413"));
}
int main(void)
{
    static const char empty[32];
    static const char padded[32] = "TESTSERIAL";
    check(padded, sizeof(padded), "TESTSERIAL");
    check(empty, sizeof(empty), NULL);
    check(NULL, 0, NULL);
    puts("SMBIOS without a serial number OK");
}
"""
    )
    run(tmp_path, "smbios-no-serial", code, "SMBIOS without a serial number OK")
