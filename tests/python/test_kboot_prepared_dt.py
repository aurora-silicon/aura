# SPDX-License-Identifier: MIT
"""kboot_boot() starts the OS only on a tree kboot_prepare_dt() finished.

A preparation that gives up part way (a display handoff it refuses, say) leaves an incomplete tree
behind. The proxy's P_KBOOT_BOOT is a separate request from P_KBOOT_PREPARE_DT, so a host can ask
for a boot after a failed preparation: kboot_boot() must refuse it, before it touches the
hardware or publishes an entry point, and the proxy reply must say so. A later preparation that
succeeds boots normally, and a failed one after it does not boot the earlier tree.

A tree that says ANS stays running for Linux is good only while nvme_shutdown() will leave it so. The
proxy drops that request when it refuses a boot: a retry without a new preparation is refused too,
instead of booting a tree that says ANS is running with ANS powered off.
"""

import re

from test_locked_dart_tables import function
from test_smp_timeouts import REPO, compile_and_run


def proxy_case(proxy, request):
    case = proxy[proxy.index(f"        case {request}:\n"):]
    return case[:case.index("\n        case P_", 1) + 1]


def prepared_dt_harness(main):
    source = (REPO / "src/kboot.c").read_text()
    # Preparation: its own prologue, then either a failure part way or its own success tail
    prepare = source[source.index("int kboot_prepare_dt("):]
    prologue = prepare[:prepare.index("    if (dt) {")]
    tail_start = prepare.index("    dt_retained_live_dcp = local_dcp || inherited_dcp;\n")
    tail = prepare[tail_start:prepare.index("    return 0;\n}\n", tail_start)]
    assert "dt_ready = true;" in tail
    boot = function(source, "kboot_boot")
    proxy = (REPO / "src/proxy.c").read_text()
    cases = "".join(proxy_case(proxy, request) for request in (
        "P_VECTOR", "P_KBOOT_BOOT", "P_KBOOT_PREPARE_DT", "P_KBOOT_BOOT_STORAGE",
        "P_NVME_INIT", "P_NVME_SHUTDOWN"))
    nvme = (REPO / "src/nvme.c").read_text()
    leaves_ans_live = re.search(
        r"if \((nvme_type == NVME_T8132 && nvme_keep_running_for_linux && [^)]*)\) \{", nvme).group(1)
    tree_state = "\n".join(re.findall(r"^static bool dt_(?:ready|retained_\w+);", source, re.M))
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64; typedef uint32_t u32;
#define T8140 0x8140
#define T8142 0x8142
#define T8132 0x8132
#define T8152 0x8152
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
#define SZ_16K 16384
#define S_OK 0
#define S_ERROR -2
enum {
    P_VECTOR = 1, P_KBOOT_BOOT, P_KBOOT_PREPARE_DT, P_KBOOT_BOOT_STORAGE,
    P_NVME_INIT, P_NVME_SHUTDOWN
};
enum { NVME_T8103, NVME_T8132 };
#define min(a, b) ((a) < (b) ? (a) : (b))
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
typedef uint64_t generic_func(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
static struct { void *entry; u64 args[5]; bool restore_logo; } next_stage;
static void *dt = (void *)0x1000;
static int dt_bufsize = 0x10000;
''' + tree_state + r'''
static int chip_id = T8132, hardware_calls, prepare_fails;
static bool pending_calls;
static bool smp_has_pending_calls(void) { return pending_calls; }
/* ANS: the session this stage has, and what the tree and the handoff make of it */
struct sart_entry { u64 paddr, size; u32 index, flags; };
typedef struct sart_dev sart_dev_t;
static bool nvme_initialized, nvme_secure_regs, nvme_keep_running_for_linux, nvme_handed_on_live;
static int nvme_type = NVME_T8132, nvme_sart_saved_cnt;
static struct sart_entry nvme_sart_saved[16];
static sart_dev_t *nvme_sart;
static bool tree_ans_off, ans_left_live, ans_powered_off;
static bool nvme_will_hand_on_live(void) { return false; }
static bool nvme_post_m4(void) { return nvme_type == NVME_T8132; }
static bool nvme_ans_is_powered(void) { return true; }
static sart_dev_t *sart_init(const char *path) { return NULL; }
static void sart_release(sart_dev_t *sart) {}
static int sart_get_entries(sart_dev_t *sart, struct sart_entry *entries, int max) { return 1; }
static bool nvme_init(void) { nvme_initialized = true; return true; }
/* nvme_shutdown() on a healthy session: test_nvme_adoption.py has the rest */
static bool nvme_shutdown(void)
{
    if (!nvme_initialized)
        return true;
    if (''' + leaves_ans_live + r''') {
        nvme_keep_running_for_linux = false;
        ans_left_live = true;
    } else {
        ans_powered_off = true;
    }
    nvme_initialized = false;
    return true;
}
''' + function(nvme, "nvme_keep_for_kboot") + "\n" + function(nvme, "nvme_keeping_for_linux") + "\n" + function(nvme, "nvme_sart_entries") + r'''
static int payload_boot_storage(const char *spec)
{
    (void)spec;
    nvme_init();
    assert(!nvme_keep_running_for_linux);
    assert(nvme_shutdown());
    return -1;
}
static void usb_hpm_restore_irqs(bool force) {}
static void iodev_console_flush(void) {}
static bool ctxr_exec_os_may_start(void) { return true; }
static int kboot_move_to_exec_window(void **kernel) { return 0; }
static void dt_add_legacy_aliases(void) {}
static void *kboot_hibernate_handoff_dt(void) { return dt; }
static int kboot_boot_t8152(void *kernel) { abort(); }
static int display_prepare_live_handoff(void) { return 0; }
static bool display_needs_live_receiver(void) { return false; }
static int mcc_enable_cache(void) { hardware_calls++; return 0; }
static void tunables_apply_static(void) { hardware_calls++; }
static void clk_init(void) { hardware_calls++; }
static void usb_init(void) { hardware_calls++; }
static int radio, pwren, controller_error, handoffs, disabled;
static int pcie_init(void) { hardware_calls++; return controller_error; }
static bool pcie_radio_board_fdt(void *p) { return radio; }
static int pcie_prepare_fdt(void *p) { hardware_calls++; return pwren; }
static int pcie_handoff_fdt(void *p) { handoffs++; return 0; }
static int pcie_t6050_handoff_fdt(void *p) { abort(); }
static int pcie_apcie_tables_fdt(void *p, int capacity) { return 0; }
static void pcie_set_os_restores_apcie(bool restores) {}
static void pcie_set_os_restores_hosts(void *p) {}
static int fdt_node_check_compatible(void *p, int node, const char *compatible) { return 1; }
static int dt_disable_j713_pcie(void) { disabled++; return 0; }
static int dt_disable_t8140_pcie(void) { return 0; }
static int fdt_pack(void *p) { return 0; }
static u32 fdt_totalsize(void *p) { return 0x8000; }
static int dapf_init_fdt(void *p) { return 0; }
static int dapf_init_all(void) { return 0; }
static int dapf_init_all_but_encoders(void) { return 0; }
static int dt_set_ave_dapf(void) { return 0; }
static void pcie_shutdown(void) {}
static void smp_set_wfe_mode(bool value) {}
static int board_id;
static void *adt;
static bool adt_is_compatible(void *tree, int node, const char *compatible) { return false; }
static int fdt_open_into(void *from, void *to, int size) { return -1; }
static int fdt_node_offset_by_compatible(void *p, int start, const char *compatible) { return -1; }
static int fdt_setprop_string(void *p, int node, const char *name, const char *value) { return -1; }
static bool dapf_j614s_aop_ready(void) { return false; }
static bool dapf_j614s_isp_ready(void) { return false; }
static int dt_finish_j614s_aop(void *tree, bool ready) { return -1; }
static int dt_finish_j614s_isp(bool ready) { return -1; }
static int dt_t8140_recheck_display(void) { return 0; }
/* kboot_prepare_dt(): its prologue, then a refusal part way, or its own success tail */
static int prepare_rest(void)
{
    bool local_dcp = false, inherited_dcp = false;
    struct sart_entry sart[16];
    if (prepare_fails)
        return -1;
    nvme_sart_entries(sart, 16, &tree_ans_off);
''' + tail + r'''    return 0;
}
''' + prologue + "    return prepare_rest();\n}\n" + boot + r'''
struct request { u64 type; u64 args[6]; };
struct reply { u64 type; int64_t status; u64 retval; };
/* The proxy's requests, as proxy.c handles them */
static int proxy_request(struct request *request, struct reply *reply)
{
    reply->status = S_OK;
    reply->retval = 0;
    switch (request->type) {
''' + cases + r'''    }
    return 0;
}
''' + main


def test_boot_after_failed_preparation_is_refused(tmp_path):
    compile_and_run(tmp_path, "kboot-prepared-dt", prepared_dt_harness(r'''
int main(void)
{
    struct request req = {P_KBOOT_BOOT, {0xface}};
    struct reply rep;

    /* A preparation that gave up part way: no boot, no hardware touched, the error reported */
    prepare_fails = 1;
    assert(kboot_prepare_dt((void *)1) == -1);
    next_stage.entry = (void *)0xdead;
    assert(kboot_boot((void *)0xface) == -1 && !next_stage.entry && !hardware_calls);
    assert(proxy_request(&req, &rep) == 0 && rep.status == S_ERROR && !next_stage.entry);
    assert(!hardware_calls);
    assert(!nvme_keep_running_for_linux);

    /* A preparation that succeeds: it boots */
    prepare_fails = 0;
    assert(kboot_prepare_dt((void *)1) == 0);
    assert(proxy_request(&req, &rep) == 1 && next_stage.entry == (void *)0xface);
    assert(next_stage.args[0] == (u64)dt);

    /* A failed preparation after it does not boot the earlier tree */
    prepare_fails = 1;
    hardware_calls = 0;
    assert(kboot_prepare_dt((void *)1) == -1);
    next_stage.entry = (void *)0xdead;
    assert(kboot_boot((void *)0xface) == -1 && !next_stage.entry && !hardware_calls);
    assert(!ans_left_live && !ans_powered_off);
    return 0;
}
'''))


LIVE_ANS = r'''
static int64_t status;
static int request(u64 type)
{
    struct request req = {type, {0xface}};
    struct reply rep;
    int leave = proxy_request(&req, &rep);
    status = rep.status;
    return leave;
}
/* P_NVME_INIT, then P_KBOOT_PREPARE_DT: a tree that says ANS stays running */
static void prepare_live(void)
{
    assert(request(P_NVME_INIT) == 0 && nvme_initialized && !nvme_keep_running_for_linux);
    assert(request(P_KBOOT_PREPARE_DT) == 0 && status == S_OK);
    assert(nvme_keep_running_for_linux && !tree_ans_off);
    next_stage.entry = NULL;
    hardware_calls = 0;
    ans_left_live = ans_powered_off = false;
}
static void boot_refused(void)
{
    next_stage.entry = (void *)0xdead;
    assert(request(P_KBOOT_BOOT) == 0 && status == S_ERROR);
    assert(!next_stage.entry && !hardware_calls && !nvme_keep_running_for_linux);
}
/* The stage leaves the proxy: main() runs nvme_shutdown(), and Linux must find what its tree says */
static void boots_live(void)
{
    assert(request(P_KBOOT_BOOT) == 1 && next_stage.entry == (void *)0xface);
    assert(nvme_shutdown());
    assert(!tree_ans_off && ans_left_live && !ans_powered_off && !nvme_keep_running_for_linux);
}
static void chainloads(void)
{
    assert(request(P_VECTOR) == 1 && next_stage.entry == (void *)0xface);
    assert(nvme_shutdown());
    assert(!ans_left_live && ans_powered_off && !nvme_keep_running_for_linux);
}
'''


def test_live_ans_tree_is_not_booted_without_its_handoff(tmp_path):
    compile_and_run(tmp_path, "kboot-live-ans-retry", prepared_dt_harness(LIVE_ANS + r'''
int main(void)
{
    /* Prepare, boot */
    prepare_live();
    boots_live();

    /* Prepare, a boot refused for a pending callback, retries without a new preparation */
    prepare_live();
    pending_calls = true;
    boot_refused();
    pending_calls = false;
    boot_refused();
    boot_refused();
    /* A new preparation describes the session again, and boots */
    prepare_live();
    boots_live();

    /* NVMe stopped, or started again, after the preparation */
    prepare_live();
    assert(request(P_NVME_SHUTDOWN) == 0 && status == S_OK && ans_powered_off);
    boot_refused();
    prepare_live();
    assert(request(P_NVME_INIT) == 0 && nvme_initialized);
    boot_refused();
    prepare_live();
    boots_live();

    /* payload.c's boot= sets the flag itself */
    nvme_init();
    nvme_keep_running_for_linux = true;
    assert(kboot_prepare_dt((void *)1) == 0 && kboot_boot((void *)0xface) == 0);
    nvme_keep_running_for_linux = false;
    nvme_initialized = false;

    /* No session to keep: a boot refused for a pending callback is retried on the same tree */
    for (int i = 0; i < 3; i++) {
        nvme_initialized = i > 0;
        nvme_secure_regs = i == 1;
        nvme_type = i == 2 ? NVME_T8103 : NVME_T8132;
        assert(request(P_KBOOT_PREPARE_DT) == 0 && !nvme_keep_running_for_linux);
        hardware_calls = 0;
        pending_calls = true;
        boot_refused();
        pending_calls = false;
        assert(request(P_KBOOT_BOOT) == 1 && next_stage.entry == (void *)0xface);
    }

    /* Non-live-ANS controller after a failed payload boot=: retry on the same tree succeeds */
    for (int i = 0; i < 2; i++) {
        nvme_initialized = true;
        nvme_secure_regs = i == 0;
        nvme_type = i == 1 ? NVME_T8103 : NVME_T8132;
        nvme_keep_running_for_linux = true;
        assert(kboot_prepare_dt((void *)1) == 0);
        nvme_keep_running_for_linux = false;
        next_stage.entry = NULL;
        hardware_calls = 0;
        assert(request(P_KBOOT_BOOT) == 1 && next_stage.entry == (void *)0xface);
    }
    nvme_initialized = false;
    nvme_secure_regs = false;
    nvme_type = NVME_T8132;

    /* P_KBOOT_BOOT_STORAGE after P_KBOOT_PREPARE_DT clears the stale keep flag before shutdown */
    prepare_live();
    assert(request(P_KBOOT_BOOT_STORAGE) == 0 && status == S_ERROR);
    assert(!ans_left_live && ans_powered_off && !nvme_keep_running_for_linux);
    boot_refused();
    return 0;
}
'''))


def test_chainload_after_preparation_powers_ans_off(tmp_path):
    compile_and_run(tmp_path, "kboot-live-ans-chainload", prepared_dt_harness(LIVE_ANS + r'''
int main(void)
{
    /* The control: prepare, then a chainload instead of a boot */
    prepare_live();
    chainloads();

    /* The same after a refused boot */
    prepare_live();
    pending_calls = true;
    boot_refused();
    pending_calls = false;
    chainloads();
    return 0;
}
'''))


def test_radio_handoff_needs_a_ready_controller(tmp_path):
    compile_and_run(tmp_path, "kboot-radio", prepared_dt_harness(r'''
int main(void)
{
    radio = 1;
    for (pwren = 0; pwren <= 1; pwren++) {
        for (controller_error = -1; controller_error <= 0; controller_error++) {
            disabled = handoffs = 0;
            assert(!kboot_prepare_dt((void *)1));
            assert(!kboot_boot((void *)0xface));
            assert(disabled == !!controller_error && handoffs == !controller_error);
        }
    }
    return 0;
}
'''))
