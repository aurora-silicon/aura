/* SPDX-License-Identifier: MIT */
/*
 * LEGACY-ASAHI(2027-02-28): aurora_legacy_chosen_aliases() on a real libfdt tree. A /chosen
 * published under the aurora, names gets the pre-rename asahi, names next to the ones released
 * kernels and U-Boot read, with the same bytes; nothing else gets an alias.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "kboot_legacy.h"

#include "libfdt/libfdt.h"

static unsigned char blob[65536];

static const char *str(void *dt, const char *path, const char *name)
{
    int node = fdt_path_offset(dt, path);
    return node < 0 ? NULL : fdt_getprop(dt, node, name, NULL);
}

int main(void)
{
    void *dt = blob;
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    int chosen = fdt_add_subnode(dt, 0, "chosen");
    assert(chosen >= 0);
    assert(!fdt_setprop_string(dt, chosen, "aurora,os-fw-version", "26.6.2"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,aura-stage1-version", "s1"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,aura-stage2-version", "s2"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,aura-oslog-overlap", "1"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,efi-system-partition", "UUID"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,t8122-gpu", "1"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,t6034-gpu", "1"));
    assert(!fdt_setprop_u32(dt, chosen, "aurora,speaker-id", 3));
    /* names that never had an asahi, form stay as they are */
    assert(!fdt_setprop_string(dt, chosen, "aurora,stage1-log", "x"));
    assert(!fdt_setprop_string(dt, chosen, "aurora,external-display-preflight", "x"));
    assert(!fdt_setprop_string(dt, chosen, "bootargs", "quiet"));
    /* an owner who also set the old name keeps theirs */
    assert(!fdt_setprop_string(dt, chosen, "aurora,show-notch", "1"));
    assert(!fdt_setprop_string(dt, chosen, "asahi,show-notch", "0"));

    chosen = fdt_path_offset(dt, "/chosen");
    int pmp = fdt_add_subnode(dt, chosen, "aurora,t8122-pmp");
    assert(pmp >= 0);
    assert(!fdt_setprop_u32(dt, pmp, "value", 0x1234));
    int sub = fdt_add_subnode(dt, pmp, "child");
    assert(sub >= 0);
    assert(!fdt_setprop_string(dt, sub, "name2", "deep"));

    chosen = fdt_path_offset(dt, "/chosen");
    int pmp34 = fdt_add_subnode(dt, chosen, "aurora,t6034-pmp");
    assert(pmp34 >= 0);
    assert(!fdt_setprop_u32(dt, pmp34, "value", 0x5678));

    chosen = fdt_path_offset(dt, "/chosen");
    assert(fdt_add_subnode(dt, chosen, "aurora,t8122-gpu-diagnostics") >= 0);

    /* Explicit custom asahi,* outside rename inventory stays untouched */
    chosen = fdt_path_offset(dt, "/chosen");
    assert(!fdt_setprop_string(dt, chosen, "asahi,custom-probe", "keepme"));
    assert(!aurora_legacy_wants_prop("aurora,custom-probe"));

    /* GPU node stand-in property gets its legacy alias */
    int gpu = fdt_add_subnode(dt, 0, "gpu");
    assert(gpu >= 0);
    assert(!fdt_setprop_string(dt, gpu, "aurora,t6031-gpu-standin", "apple,core-leak-coef"));
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    assert(aliases >= 0);
    assert(!fdt_setprop_string(dt, aliases, "gpu", "/gpu"));

    int n = aurora_legacy_chosen_aliases(dt);
    printf("aliases: %d\n", n);
    assert(n == 11); /* 8 chosen properties + 2 chosen nodes + 1 gpu property */

    assert(!strcmp(str(dt, "/chosen", "asahi,os-fw-version"), "26.6.2"));
    assert(!strcmp(str(dt, "/chosen", "asahi,m1n1-stage1-version"), "s1"));
    assert(!strcmp(str(dt, "/chosen", "asahi,m1n1-stage2-version"), "s2"));
    assert(!strcmp(str(dt, "/chosen", "asahi,aura-oslog-overlap"), "1"));
    assert(!str(dt, "/chosen", "asahi,m1n1-oslog-overlap"));
    assert(!strcmp(str(dt, "/chosen", "asahi,efi-system-partition"), "UUID"));
    assert(!strcmp(str(dt, "/chosen", "asahi,t8122-gpu"), "1"));
    assert(!strcmp(str(dt, "/chosen", "asahi,t6034-gpu"), "1"));
    assert(fdt32_to_cpu(*(const fdt32_t *)str(dt, "/chosen", "asahi,speaker-id")) == 3);
    assert(!strcmp(str(dt, "/chosen", "asahi,show-notch"), "0"));
    assert(!str(dt, "/chosen", "asahi,stage1-log"));
    assert(!str(dt, "/chosen", "asahi,external-display-preflight"));
    assert(!strcmp(str(dt, "/chosen", "aurora,os-fw-version"), "26.6.2"));
    assert(fdt32_to_cpu(*(const fdt32_t *)str(dt, "/chosen/asahi,t8122-pmp", "value")) == 0x1234);
    assert(!strcmp(str(dt, "/chosen/asahi,t8122-pmp/child", "name2"), "deep"));
    assert(fdt32_to_cpu(*(const fdt32_t *)str(dt, "/chosen/asahi,t6034-pmp", "value")) == 0x5678);
    assert(fdt_path_offset(dt, "/chosen/aurora,t8122-pmp") >= 0);
    assert(fdt_path_offset(dt, "/chosen/aurora,t6034-pmp") >= 0);
    assert(fdt_path_offset(dt, "/chosen/asahi,t8122-gpu-diagnostics") < 0);
    assert(!strcmp(str(dt, "/chosen", "asahi,custom-probe"), "keepme"));
    assert(!strcmp(str(dt, "/gpu", "asahi,t6031-gpu-standin"), "apple,core-leak-coef"));

    /* A second call adds nothing new */
    assert(aurora_legacy_chosen_aliases(dt) == 0);
    assert(fdt_path_offset(dt, "/chosen/asahi,t8122-pmp/child") >= 0);

    /* A full tree: -1, and the aurora, names are untouched */
    static unsigned char small[512];
    assert(!fdt_create_empty_tree(small, sizeof(small)));
    chosen = fdt_add_subnode(small, 0, "chosen");
    for (int i = 0; i < 64; i++) {
        char name[48];
        snprintf(name, sizeof(name), "aurora,t8122-x%d", i);
        if (fdt_setprop_string(small, fdt_path_offset(small, "/chosen"), name, "1"))
            break;
    }
    assert(aurora_legacy_chosen_aliases(small) == -1);
    assert(str(small, "/chosen", "aurora,t8122-x0"));

    /* Tight FDT during subnode copy: partial /chosen/asahi,* subnode is deleted */
    unsigned char payload[128];
    memset(payload, 0x5a, sizeof(payload));
    int saw_partial_oom = 0;
    for (size_t sz = 256; sz < 640; sz += 8) {
        unsigned char tight[640];
        if (fdt_create_empty_tree(tight, sz))
            continue;
        int c = fdt_add_subnode(tight, 0, "chosen");
        if (c < 0)
            continue;
        int p = fdt_add_subnode(tight, c, "aurora,t8122-pmp");
        if (p < 0)
            continue;
        if (fdt_setprop_u32(tight, p, "first", 1))
            continue;
        if (fdt_setprop(tight, p, "big", payload, sizeof(payload)))
            continue;
        int r = aurora_legacy_chosen_aliases(tight);
        if (r == -1) {
            saw_partial_oom = 1;
            assert(fdt_path_offset(tight, "/chosen/asahi,t8122-pmp") < 0);
            assert(fdt_path_offset(tight, "/chosen/aurora,t8122-pmp") >= 0);
        } else {
            assert(r == 1);
            assert(fdt_path_offset(tight, "/chosen/asahi,t8122-pmp") >= 0);
            break;
        }
    }
    assert(saw_partial_oom);

    puts("kboot_legacy_host: PASS");
    return 0;
}
