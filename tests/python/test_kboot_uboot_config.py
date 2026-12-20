# SPDX-License-Identifier: MIT
"""Apply proxy U-Boot settings to new and preconfigured device trees."""

from fdt_harness import PRELUDE, REPO, definition, run


def test_uboot_config_overlay(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    code = PRELUDE + r'''
#define MAX_UBOOT_CONFIGS 4
static char *uboot_config[MAX_UBOOT_CONFIGS][2];
''' + definition(source, "int kboot_fdt_path_exact(") + definition(
        source, "static int dt_set_uboot_config(") + r'''
int main(void)
{
    fresh();
    assert(!dt_set_uboot_config());
    assert(fdt_path_offset(dt, "/config") == -FDT_ERR_NOTFOUND);

    int config = node_at("/", "config");
    assert(!fdt_setprop_string(dt, config, "bootdelay", "10"));
    assert(!fdt_setprop_u32(dt, config, "keep", 42));
    node_at("/config", "child");

    uboot_config[0][0] = "bootcmd";
    uboot_config[0][1] = "booti";
    uboot_config[1][0] = "bootdelay";
    uboot_config[1][1] = "0";
    assert(!dt_set_uboot_config());
    assert(!strcmp(fdt_getprop(dt, config, "bootcmd", NULL), "booti"));
    assert(!strcmp(fdt_getprop(dt, config, "bootdelay", NULL), "0"));
    assert(fdt32_ld(fdt_getprop(dt, config, "keep", NULL)) == 42);
    assert(fdt_path_offset(dt, "/config/child") >= 0);

    /* A unit-addressed sibling must not receive the proxy settings. */
    int other = node_at("/", "config@1");
    assert(!dt_set_uboot_config());
    assert(!fdt_getprop(dt, other, "bootcmd", NULL));

    fresh();
    assert(!dt_set_uboot_config());
    config = fdt_path_offset(dt, "/config");
    assert(config >= 0);
    assert(!strcmp(fdt_getprop(dt, config, "bootcmd", NULL), "booti"));

    fresh();
    assert(!fdt_pack(dt));
    assert(dt_set_uboot_config() < 0);
    puts("U-Boot config passed");
    return 0;
}
'''
    run(tmp_path, "uboot_config", code, "U-Boot config passed")
