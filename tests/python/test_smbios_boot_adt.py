# SPDX-License-Identifier: MIT
"""Identify the boot ADT separately from the OS and system firmware in SMBIOS."""

from fdt_harness import PRELUDE, REPO, definition, run


def test_boot_adt_inventory(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    helpers = "".join(
        definition(source, signature)
        for signature in (
            "static const char *adt_string(",
            "static int dt_smbios_node(",
            "static int dt_smbios_firmware(",
            "static int dt_set_smbios_firmware(",
        )
    )
    code = (
        PRELUDE
        + r"""
#define SMBIOS_FW_STATE_ENABLED 4
#define SMBIOS_FW_UPDATABLE 1
#define ADT_GETPROP(...) (-1)
static const char *aura_version = "host";
static struct { const char *string, *iboot; }
    system_firmware = {"system", "new"}, os_firmware = {"os", "old"};
static void *adt;
static const char *tag;
static u32 size;
static int adt_path_offset(void *blob, const char *path)
{
    assert(blob == adt);
    return !strcmp(path, "/") ? 0 : -1;
}
static const char *adt_getprop(void *blob, int node, const char *name, u32 *len)
{
    assert(blob == adt && node == 0 && !strcmp(name, "device-tree-tag"));
    *len = size;
    return tag;
}
"""
        + helpers
        + r"""
#define INV "/smbios/smbios/firmware-inventory/"
static void check(const char *value, u32 len, bool present)
{
    fresh();
    node_at("/", "smbios");
    node_at("/smbios", "smbios");
    tag = value;
    size = len;
    assert(!dt_set_smbios_firmware());
    int boot = fdt_path_offset(dt, INV "boot-adt");
    if (present) {
        assert(boot >= 0);
        assert(!strcmp(fdt_getprop(dt, boot, "component-name", NULL), "Apple Boot Device Tree"));
        assert(!strcmp(fdt_getprop(dt, boot, "version", NULL), value));
        assert(!fdt32_to_cpu(*(const fdt32_t *)fdt_getprop(dt, boot, "characteristics", NULL)));
    } else {
        assert(boot == -FDT_ERR_NOTFOUND);
    }
    int system = fdt_path_offset(dt, INV "system");
    int os = fdt_path_offset(dt, INV "os");
    assert(!strcmp(fdt_getprop(dt, system, "version", NULL), "system (new)"));
    assert(!strcmp(fdt_getprop(dt, os, "version", NULL), "os (old)"));
    assert(fdt_path_offset(dt, INV "stage2") >= 0);
}
int main(void)
{
    static const char padded[] = "EmbeddedDeviceTrees-1.2.3\0\0";
    char long_tag[65];
    memset(long_tag, 'x', sizeof(long_tag));
    long_tag[64] = 0;
    check(padded, sizeof(padded), true);
    long_tag[63] = 0;
    check(long_tag, 64, true);
    long_tag[63] = 'x';
    check(NULL, 0, false);
    /* An inventory with room only for the original entries must still boot. */
    assert(!fdt_pack(dt));
    tag = padded;
    size = sizeof(padded);
    assert(!dt_set_smbios_firmware());
    assert(fdt_path_offset(dt, INV "boot-adt") == -FDT_ERR_NOTFOUND);
    assert(fdt_path_offset(dt, INV "stage2") >= 0);
    check("", 1, false);
    check("bad", 3, false);
    check(long_tag, sizeof(long_tag), false);
    puts("boot ADT inventory OK");
}
"""
    )
    run(tmp_path, "boot-adt", code, "boot ADT inventory OK")
