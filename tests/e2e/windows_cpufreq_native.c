/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define AURA_WINDOWS 1
#define BIT(n) (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
typedef uint64_t u64;
typedef uint32_t u32;

#include "cpufreq-defines.inc"

#define IODEV_USB0 4
#define USB_IODEV_COUNT 2

static bool hv_windows_initialized;
static u64 hv_windows_flags;
static u32 hv_windows_ecpu_state;
static u32 hv_windows_ecpu_khz;
static u32 chip_id = T8142;
static u32 board_id = 0x24;
static unsigned uartproxy_iodev = IODEV_USB0;
static unsigned writes;

static bool hv_windows_serial_available(void)
{
    return true;
}

#include "cpufreq-platform.inc"

/* Modeled ADT PMGR node for the extracted cpufreq_t8142_ecpu_khz(). */
static const char adt[] = "adt";
static const u32 j813_e_khz[8] = {
    972000, 1152000, 1584000, 1992000, 2352000, 2700000, 2964000, 3048000,
};
static u32 e_table[16];
static u32 e_table_len;
static bool pmgr_missing;

static int adt_path_offset(const void *tree, const char *path)
{
    assert(tree == adt);
    return pmgr_missing || strcmp(path, "/arm-io/pmgr") ? -1 : 42;
}

static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    assert(tree == adt && node == 42);
    if (strcmp(name, "voltage-states1-sram"))
        return NULL;
    *len = e_table_len;
    return e_table;
}

#include "cpufreq-ecpu-khz.inc"

bool hv_absent_pmuv3(void);
#include "cpufreq-native.inc"

static int cpufreq_init(void)
{
    writes++;
    return 7;
}

static int cpufreq_set_cluster_pstate(unsigned c, unsigned s)
{
    (void)c;
    (void)s;
    writes++;
    return 8;
}

static u64 cpufreq_get_cluster_hz(unsigned c)
{
    (void)c;
    return 9;
}

enum {
    P_HV_WINDOWS_CONFIG,
    P_HV_WINDOWS_ECPU_BOOT_STATE,
    P_CPUFREQ_INIT,
    P_CPUFREQ_GET_CLUSTER_HZ,
    P_CPUFREQ_SET_CLUSTER_PSTATE,
};

struct req {
    unsigned opcode;
    u64 args[2];
};

struct rep {
    u64 retval;
};

static void dispatch(struct req *request, struct rep *reply)
{
    switch (request->opcode) {
#include "cpufreq-proxy.inc"
    }
}

static void reset(void)
{
    hv_windows_initialized = false;
    hv_windows_flags = 0;
    hv_windows_ecpu_state = 0;
    hv_windows_ecpu_khz = 0;
    chip_id = T8142;
    board_id = 0x24;
    uartproxy_iodev = IODEV_USB0;
    writes = 0;
    pmgr_missing = false;
    for (unsigned i = 0; i < ARRAY_SIZE(j813_e_khz); i++) {
        e_table[2 * i] = j813_e_khz[i];
        e_table[2 * i + 1] = 900;
    }
    e_table_len = sizeof(e_table);
}

int main(void)
{
    struct req q = {0};
    struct rep r = {0};

    /* 1. Unconfigured baseline: host INIT/SET/GET work; >UINT32_MAX args fail safely. */
    reset();
    assert(!hv_windows_cpufreq_owned());
    q = (struct req){P_CPUFREQ_INIT, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == 7 && writes == 1);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {0, 2}};
    dispatch(&q, &r);
    assert(r.retval == 8 && writes == 2);
    q = (struct req){P_CPUFREQ_GET_CLUSTER_HZ, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == 9 && writes == 2);
    q = (struct req){P_CPUFREQ_GET_CLUSTER_HZ, {(u64)UINT32_MAX + 1, 0}};
    dispatch(&q, &r);
    assert(r.retval == 0 && writes == 2);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {(u64)UINT32_MAX + 1, 2}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 2);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {0, (u64)UINT32_MAX + 1}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 2);

    /* 2. J813 boot-dvfs + E6 path: HV_WINDOWS_CPUFREQ + P_HV_WINDOWS_ECPU_BOOT_STATE(6, 2352000). */
    reset();
    q = (struct req){P_HV_WINDOWS_CONFIG, {HV_WINDOWS_CPUFREQ, 0}};
    dispatch(&q, &r);
    assert(r.retval == 0 && hv_windows_cpufreq_owned());
    /* Revoking CPUFREQ bit before init is rejected and keeps ownership latched. */
    q = (struct req){P_HV_WINDOWS_CONFIG, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && hv_windows_cpufreq_owned());
    /* Latch E6 (2352000 kHz) via real cpufreq_t8142_ecpu_khz() and proxy dispatch. */
    q = (struct req){P_HV_WINDOWS_ECPU_BOOT_STATE, {6, 2352000}};
    dispatch(&q, &r);
    assert(r.retval == 0 && hv_windows_ecpu_state == 6 && hv_windows_ecpu_khz == 2352000);
    /* Second E-cluster boot-state request on the same resident is rejected. */
    q = (struct req){P_HV_WINDOWS_ECPU_BOOT_STATE, {5, 1992000}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && hv_windows_ecpu_state == 6 && hv_windows_ecpu_khz == 2352000);
    /* Host write paths are blocked while read-only Hz query remains available. */
    q = (struct req){P_CPUFREQ_INIT, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 0);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {0, 2}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 0);
    q = (struct req){P_CPUFREQ_GET_CLUSTER_HZ, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == 9 && writes == 0);
    /* Post-initialization reconfiguration is rejected and ownership stays closed. */
    hv_windows_initialized = true;
    q = (struct req){P_HV_WINDOWS_CONFIG, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && hv_windows_cpufreq_owned());
    q = (struct req){P_HV_WINDOWS_CONFIG, {HV_WINDOWS_CPUFREQ, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && hv_windows_cpufreq_owned());
    q = (struct req){P_CPUFREQ_INIT, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 0);

    /* 3. Explicit E6 alone (without HV_WINDOWS_CPUFREQ) still closes host INIT/SET. */
    reset();
    q = (struct req){P_HV_WINDOWS_ECPU_BOOT_STATE, {6, 2352000}};
    dispatch(&q, &r);
    assert(r.retval == 0 && hv_windows_flags == 0 && hv_windows_ecpu_state == 6);
    assert(hv_windows_cpufreq_owned());
    q = (struct req){P_CPUFREQ_INIT, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 0);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {0, 2}};
    dispatch(&q, &r);
    assert(r.retval == (u64)-1 && writes == 0);
    q = (struct req){P_CPUFREQ_GET_CLUSTER_HZ, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == 9 && writes == 0);

    /* 4. Combined J813 Windows profile flags (incl. NESTED_EL2 -> auto SOFT_GIC_TRAPALL) + E6. */
    reset();
    u64 j813_flags = HV_WINDOWS_GUEST_COMPAT | HV_WINDOWS_FB_SHADOW | HV_WINDOWS_SERIAL_CDC |
                     HV_WINDOWS_MTP | HV_WINDOWS_CPUFREQ | HV_WINDOWS_NESTED_EL2;
    assert(hv_windows_configure(j813_flags) == 0);
    assert((hv_windows_flags & HV_WINDOWS_SOFT_GIC_TRAPALL) != 0);
    assert(hv_windows_configure_ecpu(6, 2352000) == 0);
    assert(hv_windows_cpufreq_owned());
    assert(hv_windows_configure(j813_flags | BIT(30)) < 0);

    /* 5. Real hv_soc_caps_table policy: SoC-level in native C; J813 manual board check is at host. */
    reset();
    board_id = 0x25;
    assert(hv_soc_caps_get()->supports_cpufreq_hvc && hv_soc_caps_get()->supports_t8142_ecpu_cfg);
    assert(hv_windows_configure(HV_WINDOWS_CPUFREQ) == 0 && hv_windows_cpufreq_owned());
    assert(hv_windows_configure_ecpu(6, 2352000) == 0);

    reset();
    chip_id = T8152;
    board_id = 0x22;
    assert(hv_soc_caps_get()->supports_cpufreq_hvc && !hv_soc_caps_get()->supports_t8142_ecpu_cfg);
    assert(hv_windows_configure(HV_WINDOWS_CPUFREQ) == 0 && hv_windows_cpufreq_owned());
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && hv_windows_ecpu_state == 0);

    reset();
    chip_id = 0xdead;
    board_id = 0x24;
    assert(!hv_soc_caps_get()->supports_cpufreq_hvc && !hv_soc_caps_get()->supports_t8142_ecpu_cfg);
    assert(hv_windows_configure(HV_WINDOWS_CPUFREQ) < 0 && !hv_windows_cpufreq_owned());
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    /* 6. E-cluster boot-state negative cases via real cpufreq_t8142_ecpu_khz(). */
    const u64 bad_states[] = {0, 1, 10, 31, 32};
    for (size_t i = 0; i < ARRAY_SIZE(bad_states); i++) {
        reset();
        assert(hv_windows_configure_ecpu(bad_states[i], 2352000) < 0);
        assert(!hv_windows_cpufreq_owned());
    }
    reset();
    assert(hv_windows_configure_ecpu(6, 0) < 0 && !hv_windows_cpufreq_owned());
    assert(hv_windows_configure_ecpu(6, 2352001) < 0 && !hv_windows_cpufreq_owned());
    assert(hv_windows_configure_ecpu(6, 1992000) < 0 && !hv_windows_cpufreq_owned());

    reset();
    hv_windows_initialized = true;
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    reset();
    pmgr_missing = true;
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    reset();
    e_table_len = 60;
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    reset();
    e_table[8] = e_table[6]; /* nonmonotonic E ladder */
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    reset();
    e_table[0] = 0;
    assert(hv_windows_configure_ecpu(6, 2352000) < 0 && !hv_windows_cpufreq_owned());

    /* 7. Fresh resident reset restores host INIT/SET availability. */
    reset();
    q = (struct req){P_CPUFREQ_INIT, {0, 0}};
    dispatch(&q, &r);
    assert(r.retval == 7 && writes == 1);
    q = (struct req){P_CPUFREQ_SET_CLUSTER_PSTATE, {0, 2}};
    dispatch(&q, &r);
    assert(r.retval == 8 && writes == 2);

    puts("native configuration, E6 boot-state, SoC caps, and proxy ownership cases passed");
    return 0;
}
