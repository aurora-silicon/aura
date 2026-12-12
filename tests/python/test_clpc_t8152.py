# SPDX-License-Identifier: MIT
"""T8152 runs dt_set_clpc_low_power() on both boot paths before fdt_pack().

Extracts the real dt_set_clpc_low_power() from src/kboot.c and runs it against
the in-tree libfdt for an apple,t8152-clpc node with and without
apple,power-key-id, and checks the call site in dt_prepare_t8152().
"""
from fdt_harness import PRELUDE, REPO, definition, run

HARNESS = PRELUDE + r'''
static void *adt = (void *)0xad7;

static u32 adt_mhz = 3504;
static u32 adt_target = 0x09000000; /* 9.0 W in 8.24 fixed point */

static int adt_path_offset(const void *tree, const char *path)
{
    assert(tree == adt);
    return !strcmp(path, "/arm-io/pmgr/clpc") ? 1 : -1;
}

static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    assert(tree == adt && node == 1);
    if (!strcmp(name, "cpu-low-power-frequency-max")) {
        if (len)
            *len = sizeof(adt_mhz);
        return &adt_mhz;
    }
    if (!strcmp(name, "pkg-lpm-power-target")) {
        if (len)
            *len = sizeof(adt_target);
        return &adt_target;
    }
    return NULL;
}

#define ADT_GETPROP(tree, node, name, out)                                                        \
    ({                                                                                            \
        u32 _l = 0;                                                                               \
        const void *_p = adt_getprop((tree), (node), (name), &_l);                                \
        int _ret = -1;                                                                            \
        if (_p && _l >= sizeof(*(out))) {                                                         \
            memcpy((out), _p, sizeof(*(out)));                                                    \
            _ret = (int)_l;                                                                       \
        }                                                                                         \
        _ret;                                                                                     \
    })

@BODY@

static int build_t8152_clpc_tree(bool with_power_key)
{
    fresh();
    int soc = node_at("/", "soc");
    int pmc = fdt_add_subnode(dt, soc, "power-management@302800000");
    assert(pmc >= 0);
    int clpc = fdt_add_subnode(dt, pmc, "performance-controller@1");
    assert(clpc >= 0);
    assert(!fdt_setprop_string(dt, clpc, "compatible", "apple,t8152-clpc"));
    if (with_power_key)
        assert(!fdt_setprop_string(dt, clpc, "apple,power-key-id", "PHPC"));
    return clpc;
}

int main(void)
{
    int len = 0;

    /* With apple,power-key-id: both CPU ceiling and power target are populated. */
    build_t8152_clpc_tree(true);
    assert(dt_set_clpc_low_power() == 0);
    int clpc = fdt_path_offset(dt, "/soc/power-management@302800000/performance-controller@1");
    assert(clpc >= 0);
    const fdt32_t *mhz = fdt_getprop(dt, clpc, "apple,low-power-frequency-max-mhz", &len);
    assert(mhz && len == 4 && fdt32_to_cpu(*mhz) == 3504);
    const fdt32_t *mw = fdt_getprop(dt, clpc, "apple,low-power-mw", &len);
    assert(mw && len == 4 && fdt32_to_cpu(*mw) == 9000);

    /* Without apple,power-key-id: ceiling is set, power target is omitted. */
    build_t8152_clpc_tree(false);
    assert(dt_set_clpc_low_power() == 0);
    clpc = fdt_path_offset(dt, "/soc/power-management@302800000/performance-controller@1");
    assert(clpc >= 0);
    mhz = fdt_getprop(dt, clpc, "apple,low-power-frequency-max-mhz", &len);
    assert(mhz && len == 4 && fdt32_to_cpu(*mhz) == 3504);
    assert(!fdt_getprop(dt, clpc, "apple,low-power-mw", &len));

    puts("clpc-t8152 ok");
    return 0;
}
'''


def extract(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first)]


def test_t8152_clpc_call_site():
    source = (REPO / "src/kboot.c").read_text()
    body = extract(source, "static int dt_prepare_t8152(void)\n{", "\n}\n")
    minimal = extract(body, 'if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)) {', "\n    }\n")
    assert "dt_set_clpc_low_power" not in minimal
    assert body.count("dt_set_clpc_low_power()") == 1
    assert "    if (dt_set_clpc_low_power())\n        return -1;\n" in body
    assert body.index("dt_set_clpc_low_power()") < body.index("dt_set_memory()") < body.index("fdt_pack(dt)")


def test_t8152_clpc_low_power_fdt(tmp_path):
    source = (REPO / "src/kboot.c").read_text()
    body = definition(source, "static int dt_set_clpc_low_power(void)")
    run(tmp_path, "clpc_t8152", HARNESS.replace("@BODY@", body), "clpc-t8152 ok")
