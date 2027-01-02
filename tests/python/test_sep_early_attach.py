# SPDX-License-Identifier: MIT
"""T8152 attaches the SEP on a secondary CPU while boot= files load (sep_csr_stage2_start()).

The production Stage 2 code runs here against the mock SEP of tests/test_sep_csr.c, on device trees
the production dt_set_sep() and dt_set_chosen() complete, in both orders: all at once in
sep_csr_stage2_finish(), and attached first."""

from pathlib import Path
import subprocess

import pytest

from fdt_harness import LIBFDT, LIBFDT_SOURCES, REPO, definition
from host_compiler import host_cc

PROLOGUE = r'''
#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include "sep_csr.h"
#include "sep_xarm.h"
#include "libfdt/libfdt.h"

enum { T8103 = 0x8103, T6000 = 0x6000, T6001, T6002, T8142 = 0x8142, T8152 = 0x8152 };
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define ADT_GETPROP(a, n, p, v) adt_getprop_copy(a, n, p, (v), sizeof(*(v)))
#define ADT_GETPROP_ARRAY(a, n, p, v) adt_getprop_copy(a, n, p, (v), sizeof(v))
#define sysop(op) ((void)0)
#define dc_cvac_range(p, n) ((void)(p), (void)(n))
#define MAX_CPUS 12
#define SMP_TIMEOUT -2
#define smp_call0(cpu, f) smp_call4(cpu, f, 0, 0, 0, 0)
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)

typedef struct asc_dev asc_dev_t;
typedef struct dart_dev dart_dev_t;
struct asc_message { u64 msg0; u32 msg1; };
static int chip_id = T8152, boot_cpu_idx = 6;
static u64 ram_base, mem_size_actual;

void sep_csr_stage2_reserve(const void *dt);
void sep_csr_stage2_start(const void *fdt, const char *esp);
void sep_csr_stage2_wait(void);
int sep_xarm_load_nvme(struct sep_xarm_store *store, void (*while_up)(void *arg), void *arg);
int sep_xarm_load_default(struct sep_xarm_store *store);
static asc_dev_t *asc_init(const char *path);
static int smp_call4(int cpu, void *func, u64 a, u64 b, u64 c, u64 d);
static int smp_wait_timed(int cpu, u64 *ret, u32 timeout_ms);
static bool asc_send(asc_dev_t *asc, const struct asc_message *msg) { (void)asc; (void)msg; abort(); }
static bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 us)
{ (void)asc; (void)msg; (void)us; abort(); }

/* The mock SEP does not check the request's MAC. */
void aura_sha256(const void *data, size_t len, u8 out[32])
{
    memset(out, 0, 32);
    for (size_t i = 0; i < len; i++)
        out[i % 32] = (u8)(out[i % 32] * 31 + ((const u8 *)data)[i]);
}

static const char *scenario;
static bool is(const char *name) { return !strcmp(scenario, name); }
static bool trusted_enforcing;
/* This isolated generated translation unit stubs the trusted boot policy;
 * target Stage 2 links the real secboot implementation. */
bool secboot_refuses_unverified(void) { return trusted_enforcing; }

/* The ADT as iBoot leaves it: 16-byte UUIDs, [address, size] manifests. */
#define ESP "11111111-2222-3333-4444-555555555555"
static u8 ram[8 * 1024 * 1024] __attribute__((aligned(16384)));
static void *adt = ram;
static u8 os_uuid[16] = {0xa0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
static u64 lpol[2], ibot[2], sepfw[2];
enum { N_SEP = 1, N_CHOSEN, N_MAP, N_MANIFESTS };

static int adt_path_offset(const void *tree, const char *path)
{
    static const char *const paths[] = {"/arm-io/sep", "/chosen", "/chosen/memory-map",
                                        "/chosen/boot-object-manifests"};
    (void)tree;
    for (size_t i = 0; i < ARRAY_SIZE(paths); i++)
        if (!strcmp(path, paths[i]))
            return N_SEP + (int)i;
    return -1;
}

static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    static const u32 one = 1;
    const struct { int node; const char *name; const void *data; u32 len; } props[] = {
        {N_SEP, "sepfw-booted", is("sep-not-running") ? NULL : &one, 4},
        {N_CHOSEN, "dram-base", &ram_base, 8},
        {N_CHOSEN, "dram-size", &mem_size_actual, 8},
        {N_CHOSEN, is("boot-uuid") ? "boot-uuid" : "apfs-preboot-uuid", is("no-uuid") ? NULL : os_uuid,
         16},
        {N_MAP, "SEPFW", sepfw, 16},
        {N_MANIFESTS, "lpol", is("no-manifest") ? NULL : lpol, 16},
        {N_MANIFESTS, "ibot", ibot, 16},
    };
    (void)tree;
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        if (props[i].node != node || strcmp(props[i].name, name) || !props[i].data)
            continue;
        if (len)
            *len = props[i].len;
        return props[i].data;
    }
    return NULL;
}

static int adt_getprop_copy(const void *tree, int node, const char *name, void *out, size_t len)
{
    u32 have;
    const void *p = adt_getprop(tree, node, name, &have);
    if (!p || have != len)
        return -1;
    memcpy(out, p, len);
    return (int)len;
}

/* A stream that carries a table already cannot be set up a second time. */
static int dart_inits, tops;
static dart_dev_t *dart_init_adt(const char *path, int instance, int device, bool keep)
{ (void)path; (void)instance; (void)device; (void)keep; return NULL; }
static dart_dev_t *dart_gen3_init_adt_cold(const char *path, int instance, int device)
{
    assert(!strcmp(path, "/arm-io/dart-sep") && !instance && !device);
    return dart_inits++ ? NULL : (dart_dev_t *)ram;
}
static int dart_map(dart_dev_t *dart, u64 iova, void *bfr, size_t len)
{
    assert(dart && iova == 0x10000004000ULL && len == SEP_HANDOFF_TOTAL_SIZE - SEP_HANDOFF_MBL_CAP);
    assert((u8 *)bfr >= ram && (u8 *)bfr + len <= ram + sizeof(ram));
    return is("dart-map-fails") ? -1 : 0;
}
static int dart_collect_tables(dart_dev_t *dart, u64 *pages, size_t capacity, size_t *count)
{
    assert(dart && capacity >= 2);
    pages[0] = 0x9f0000000ULL;
    pages[1] = 0x9f0008000ULL;
    *count = 2;
    return 0;
}
/* Once in either order: what aura takes from the top can cost Linux MTE (kboot_mte.c). */
static u64 top_of_memory_alloc(size_t size)
{
    assert(!tops++);
    return (u64)(uintptr_t)(ram + sizeof(ram) - size);
}
static u64 ticks;
static u64 get_ticks(void) { return ticks += 24000; }
static u64 ticks_to_msecs(u64 t) { return t / 24000; }

static bool smp_is_alive(int cpu)
{ return is("no-other-cpu") ? cpu == boot_cpu_idx : cpu >= 0 && cpu < MAX_CPUS; }
static int smp_start_secondaries(void) { return is("cpu-missing") ? -1 : 0; }

static int xart_loads;
int sep_xarm_load_default(struct sep_xarm_store *store)
{
    static const u8 value[] = "root record";
    if (is("no-xart") || (!xart_loads++ && is("xart-late")))
        return -1;
    memset(store, 0, sizeof(*store));
    store->count = 1;
    store->records[0] = (struct sep_xarm_record){.kind = 1, .len = sizeof(value),
                                                 .data = malloc(sizeof(value))};
    memcpy(store->records[0].data, value, sizeof(value));
    return 0;
}
int sep_xarm_load_nvme(struct sep_xarm_store *store, void (*while_up)(void *arg), void *arg)
{
    while_up(arg);
    return sep_xarm_load_default(store);
}
static const char identity[] = "deadbeef-0000-1111-2222-333344445555\n";
int rust_load_image(const char *spec, void **image, size_t *size, bool *proxy_request, char *trial,
                    size_t trial_capacity)
{
    assert(!proxy_request && !trial && !trial_capacity);
    assert(!strcmp(spec, ESP ";aurora/sep-os-identity"));
    if (is("bad-identity-file")) {
        *image = (void *)"nonsense";
        *size = 8;
        return 0;
    }
    if (!is("identity-file") && !is("identity-file-at-once"))
        return -1;
    *image = (void *)identity;
    *size = sizeof(identity) - 1;
    return 0;
}
void rust_free_image(void *image, size_t size) { (void)image; (void)size; }
'''

HARNESS = r'''
static struct mock_sep mock;
static bool finishing;

/* The SKS buffers are in the shared region here, not in the mock. */
static int wire_send(void *ctx, u64 msg0, u32 msg1)
{
    const struct sep_csr_handoff *h = &stage2_sep.h;
    bool sks = (u8)msg0 == SEP_CSR_EP_SKS;
    if (sks) {
        assert(finishing); /* nothing is sealed before the log is complete */
        memcpy(mock.sks_in, (void *)h->sks_in_pa, sizeof(mock.sks_in));
    }
    int ret = mock_send(ctx, msg0, msg1);
    if (sks)
        memcpy((void *)h->sks_out_pa, mock.sks_out, sizeof(mock.sks_out));
    return ret;
}

static asc_dev_t *asc_init(const char *path)
{
    assert(!strcmp(path, "/arm-io/sep"));
    stage2_sep.tp.send_msg = wire_send;
    stage2_sep.tp.recv_msg = mock_recv;
    stage2_sep.tp.now_us = mock_now_us;
    stage2_sep.tp.xarm_service = sep_xarm_service;
    stage2_sep.tp.xarm_ready = sep_xarm_release_query;
    return (asc_dev_t *)&mock;
}

/* The secondary CPU: it may be done at once, or only just when it is waited for. */
static u64 (*job)(void);
static u64 job_ret;
static bool job_done;
static struct { u8 bytes[sizeof(stage2_sep)]; } handed;

static int smp_call4(int cpu, void *func, u64 a, u64 b, u64 c, u64 d)
{
    assert(cpu != boot_cpu_idx && smp_is_alive(cpu) && !job && !a && !b && !c && !d);
    if (is("call-refused"))
        return -1;
    job = (u64 (*)(void))func;
    memcpy(handed.bytes, &stage2_sep, sizeof(stage2_sep));
    if (!is("cpu-late") && !is("cpu-hangs")) {
        job_ret = job();
        job_done = true;
    }
    return is("cpu-late") ? SMP_TIMEOUT : 0;
}

static int smp_wait_timed(int cpu, u64 *ret, u32 timeout_ms)
{
    assert(cpu != boot_cpu_idx && job && timeout_ms > 30000);
    if (is("cpu-hangs"))
        return SMP_TIMEOUT;
    if (!job_done) {
        assert(!memcmp(handed.bytes, &stage2_sep, sizeof(stage2_sep)));
        job_ret = job();
    }
    job = NULL;
    *ret = job_ret;
    return 0;
}

static int dt_chosen_uuid(void)
{
    int node = fdt_path_offset(dt, "/chosen");
CHOSEN_UUID
    return 0;
}

/* What Stage 2 does with boot=: attach (or not), load, measure, complete the tree, finish. */
static int run_scenario(const char *name, const char *out_path)
{
    static u8 payload[32768] ALIGNED(8), tree[65536] ALIGNED(8);
    static const char *const at_once[] = {"at-once", "identity-file-at-once"};

    static const char enforce_prefix[] = "enforcing-";
    trusted_enforcing = !strncmp(name, enforce_prefix, sizeof(enforce_prefix) - 1);
    scenario = trusted_enforcing ? name + sizeof(enforce_prefix) - 1 : name;
    ram_base = (u64)(uintptr_t)ram;
    mem_size_actual = sizeof(ram);
    memset(ram + 0x100, 0x30, 2847); /* the sizes on a J873g */
    memset(ram + 0x4000, 0x31, 8608);
    lpol[0] = ram_base + 0x100, lpol[1] = 2847;
    ibot[0] = ram_base + 0x4000, ibot[1] = 8608;
    sepfw[0] = ram_base + 0x10000, sepfw[1] = 0x4000;
    sep_sha384_init(&mock.ratchet_ctx);
    mock.serviced = true;
    mock.query_early = true;
    mock.timeout = is("no-key-store");

    build_fixture(payload, sizeof(payload), false);
    int sep = fdt_path_offset(payload, SEP_PATH);
    assert(!fdt_delprop(payload, sep, "memory-region"));
    assert(!fdt_delprop(payload, sep, "memory-region-names"));
    if (is("no-handoff-support"))
        assert(!fdt_delprop(payload, sep, "aurora,sep-handoff-version"));

    bool early = true;
    for (size_t i = 0; i < ARRAY_SIZE(at_once); i++)
        early &= !is(at_once[i]);
    if (is("other-chip"))
        chip_id = T8142;
    if (early) {
        sep_csr_stage2_start(payload, is("no-esp") ? NULL : ESP);
        sep_csr_stage2_wait();
        assert(!job || is("cpu-hangs"));
    }
    printf("before the log: %u words, %d DART\n", (unsigned)mock.sent_cnt, dart_inits);
    if (is("sep-not-running"))
        return 0; /* starting a cold SEP is sep_csr_stage2_finish()'s, see tests/test_sep_csr.c */

    assert(!sep_csr_record(AURORA_MBL_EVENT_KERNEL, 5, "esp-kernel", "kernel", 6));
    assert(!sep_csr_record(AURORA_MBL_EVENT_DTB, 5, "esp-dtb", "dtb", 3));
    assert(!sep_csr_record(AURORA_MBL_EVENT_INITRAMFS, 5, "esp-initramfs", "initramfs", 9));

    dt = tree;
    dt_bufsize = sizeof(tree);
    assert(!fdt_open_into(payload, dt, dt_bufsize));
    if (is("other-uuid"))
        os_uuid[15] ^= 1;
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/chosen"), "aurora,efi-system-partition",
                               is("other-esp") ? "99999999-2222-3333-4444-555555555555" : ESP));
    assert(!dt_chosen_uuid() && !dt_set_sep());
    sep = fdt_path_offset(dt, SEP_PATH);
    if (is("other-window")) {
        fdt64_t range[] = {cpu_to_fdt64(0x10000008000ULL), cpu_to_fdt64(0xfffe0000)};
        assert(!fdt_setprop(dt, sep, "apple,dma-range", range, sizeof(range)));
    }
    if (is("other-stream")) {
        fdt32_t iommus[] = {cpu_to_fdt32(3), cpu_to_fdt32(1)};
        assert(!fdt_setprop(dt, sep, "iommus", iommus, sizeof(iommus)));
    }
    if (is("other-policy"))
        assert(!fdt_setprop_inplace_namelen_partial(dt, sep, "local-policy-manifest", 21, 2846, "x", 1));
    if (is("other-kernel"))
        assert(!fdt_delprop(dt, sep, "aurora,sep-handoff-version"));
    assert(!sep_csr_record(AURORA_MBL_EVENT_CMDLINE, 6, "cmdline", "quiet", 5));

    finishing = true;
    sep_csr_stage2_reserve(dt);
    int ret = sep_csr_stage2_finish(dt);
    printf("finish %d, %u sealed, locked %d, %d DART\n", ret, mock.sks_calls, mock.locked, dart_inits);

    /* What Linux and the SEP got. */
    FILE *out = fopen(out_path, "wb");
    assert(out && !fdt_pack(dt));
    fwrite(dt, 1, fdt_totalsize(dt), out);
    fwrite(mock.sent_msgs, 1, sizeof(mock.sent_msgs), out);
    fwrite(mock.latched_digest, 1, sizeof(mock.latched_digest), out);
    if (stage2_sep.h.region_pa) {
        fwrite((void *)stage2_sep.h.shmem_pa, 1, stage2_sep.h.shmem_size, out);
        /* the answers to its requests: OS identity, key store */
        fwrite((void *)stage2_sep.h.xarm_in_pa, 1, stage2_sep.h.xarm_size, out);
    }
    fclose(out);
    return 0;
}

/* Fork one child per scenario so every run shares the same &ram address under PIE/ASLR
 * while starting from pristine static state. */
int main(int argc, char **argv)
{
    if (argc == 3)
        return run_scenario(argv[1], argv[2]);
    assert(argc == 2);
    char name[128];
    while (fgets(name, sizeof(name), stdin)) {
        name[strcspn(name, "\r\n")] = '\0';
        char out[PATH_MAX], log[PATH_MAX];
        assert(snprintf(out, sizeof(out), "%s/%s.bin", argv[1], name) < (int)sizeof(out));
        assert(snprintf(log, sizeof(log), "%s/%s.log", argv[1], name) < (int)sizeof(log));
        unlink(out);
        fflush(NULL);
        pid_t pid = fork();
        assert(pid >= 0);
        if (!pid) {
            assert(freopen(log, "w", stdout));
            int rc = run_scenario(name, out);
            fflush(NULL);
            _exit(rc);
        }
        int status = 0;
        assert(waitpid(pid, &status, 0) == pid);
        printf("%d\n", WIFEXITED(status) ? WEXITSTATUS(status) : -1);
        fflush(stdout);
    }
    return 0;
}
'''


@pytest.fixture(scope="module")
def stage2(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("sep-early")
    sep = (REPO / "src/sep_csr.c").read_text()
    target_only = "#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)"
    assert sep.count(target_only) >= 3
    c_test = (REPO / "tests/test_sep_csr.c").read_text()
    mock = definition(c_test, "static u32 rd_le32(") + definition(c_test, "static void wr_le32(")
    mock += c_test[c_test.index("static const u8 initial_eps[]"):c_test.index("static int mock_xarm(")]
    fixture = c_test[c_test.index("#define SEP_PATH "):c_test.index("static void test_secboot_import(")]
    kboot = (REPO / "src/kboot.c").read_text()
    chosen = kboot[kboot.index("static int dt_set_chosen(void)\n{"):]
    uuid = chosen[chosen.index("    if (adt) {"):chosen.index("    /*\n     * On M2 (T8112")]
    code = "\n".join([
        PROLOGUE, sep.replace(target_only, "#if 1"),
        "static void *dt;\nstatic int dt_bufsize;",
        definition(kboot, "static int dt_get_or_add_reserved_mem("),
        definition(kboot, "static int dt_device_add_mem_region("),
        definition(kboot, "static int dt_set_sep(void)"),
        mock, fixture, HARNESS.replace("CHOSEN_UUID", uuid)])
    (tmp / "stage2.c").write_text(code)
    build = subprocess.run(
        host_cc() + ["-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                     "-Wno-pointer-to-int-cast", "-fsanitize=address,undefined",
                     "-fno-sanitize-recover=undefined", "-DSEP_CSR_HOST", "-DESP_STAGE2",
                     "-DAURA_XTEXT=", f"-I{REPO / 'src'}", str(tmp / "stage2.c"),
                     str(REPO / "src/sep_xarm.c")] +
        [str(LIBFDT / f) for f in (*LIBFDT_SOURCES, "fdt_addresses.c")] + ["-o", str(tmp / "stage2")],
        capture_output=True, text=True)
    assert build.returncode == 0, build.stdout + build.stderr

    proc = subprocess.Popen(
        [str(tmp / "stage2"), str(tmp)],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, env={"ASAN_OPTIONS": "detect_leaks=0"})

    def run(scenario):
        assert proc.stdin and proc.stdout and proc.stderr
        proc.stdin.write(f"{scenario}\n")
        proc.stdin.flush()
        rc = proc.stdout.readline().strip()
        log_file = tmp / f"{scenario}.log"
        out = tmp / f"{scenario}.bin"
        log = log_file.read_text() if log_file.exists() else ""
        if rc != "0":
            err = proc.stderr.read() if proc.poll() is not None else ""
            pytest.fail(f"{scenario} exited with {rc!r}\n{log}{err}")
        return log, out.read_bytes() if out.exists() else b""

    try:
        yield run
    finally:
        if proc.stdin:
            proc.stdin.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


ESP_LINES = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define MAX_VAR_NAME 64
#define MAX_CHOSEN_PARAMS 16
static char *chosen_params[MAX_CHOSEN_PARAMS][2];
static bool chosen_is_default[MAX_CHOSEN_PARAMS], chosen_lost;
static size_t chosen_cnt;
static char *chosen[18];
SET_CHOSEN
PAYLOAD_ESP
static void publish(void)
{
LOOP
}
int main(int argc, char **argv)
{
    const char *published = NULL;
    for (chosen_cnt = 0; chosen_cnt + 1 < (size_t)argc; chosen_cnt++)
        chosen[chosen_cnt] = argv[chosen_cnt + 1];
    const char *early = payload_esp();
    publish();
    for (int i = 0; i < MAX_CHOSEN_PARAMS && chosen_params[i][0]; i++)
        if (!strcmp(chosen_params[i][0], "aurora,efi-system-partition"))
            published = chosen_params[i][1];
    assert(!chosen_lost && !early == !published && (!early || !strcmp(early, published)));
    printf("%s", early ? early : "none");
    return 0;
}
'''


def test_the_esp_read_early_is_the_one_linux_is_told(tmp_path):
    payload = (REPO / "src/payload.c").read_text()
    kboot = (REPO / "src/kboot.c").read_text()
    loop = payload[payload.index("        for (size_t i = 0; i < chosen_cnt; i++) {\n"
                                 "            char *val"):]
    loop = loop[:loop.index("\n        }\n") + 11]
    code = ESP_LINES
    for name, text in (("SET_CHOSEN", definition(kboot, "int kboot_set_chosen(")), ("LOOP", loop),
                       ("PAYLOAD_ESP", definition(payload, "const char *payload_esp(void)\n{"))):
        code = code.replace(name, text)
    (tmp_path / "esp.c").write_text(code)
    subprocess.run(host_cc() + ["-std=gnu11", "-Wall", "-Wextra", "-Werror", str(tmp_path / "esp.c"),
                                "-o", str(tmp_path / "esp")], check=True)

    def esp(*lines):
        return subprocess.run([str(tmp_path / "esp"), *lines], check=True, capture_output=True,
                              text=True).stdout

    new, legacy = "chosen.aurora,efi-system-partition=", "chosen.asahi,efi-system-partition="
    assert esp("chosen.bootargs=quiet", new + "one", "chosen.aurora,trial=x") == "one"
    assert esp(new + "one", new + "two") == "two"
    assert esp(legacy + "one") == "one"
    assert esp(new + "one", legacy + "two") == "two" and esp(legacy + "one", new + "two") == "two"
    assert esp("chosen.bootargs=" + new + "x", "chosen.aurora,efi-system-partition-2=x") == "none"
    assert esp() == "none"


# finish 0 with the four events sealed
SEALED = "finish 0, 4 sealed, locked 1, 1 DART\n"
UNTOUCHED = "before the log: 0 words, 0 DART\n"


@pytest.mark.parametrize("scenario", ["cpu-done", "cpu-late", "boot-uuid"])
def test_attached_early_the_sep_and_linux_get_the_same(stage2, scenario):
    log, at_once = stage2("at-once")
    assert UNTOUCHED in log and SEALED in log
    log, early = stage2(scenario)
    assert UNTOUCHED not in log and "SEP CSR: early attach done after" in log
    assert SEALED in log
    # The tree Linux gets, every word to the SEP, the sealed digest and the shared memory.
    assert early == at_once


def test_the_identity_file_counts_early_too(stage2):
    log, at_once = stage2("identity-file-at-once")
    assert SEALED in log and "OS identity from the ESP" in log
    log, early = stage2("identity-file")
    assert SEALED in log and UNTOUCHED not in log
    assert early == at_once and early != stage2("at-once")[1]


@pytest.mark.parametrize("scenario", ["other-chip", "no-esp", "cpu-missing", "no-other-cpu",
                                      "xart-late"])
def test_what_cannot_start_early_is_done_at_once(stage2, scenario):
    log, late = stage2(scenario)
    assert UNTOUCHED in log and SEALED in log
    assert late == stage2("at-once")[1]


@pytest.mark.parametrize("scenario", ["no-handoff-support", "no-manifest", "no-xart",
                                      "bad-identity-file"])
def test_a_sep_left_to_linux_is_not_touched_early(stage2, scenario):
    log, _ = stage2(scenario)
    assert UNTOUCHED in log and "finish 0, 0 sealed, locked 0, 0 DART\n" in log


@pytest.mark.parametrize("scenario", ["no-handoff-support", "no-manifest", "no-xart",
                                      "bad-identity-file"])
def test_enforcing_policy_refuses_unavailable_handoff(stage2, scenario):
    log, _ = stage2("enforcing-" + scenario)
    assert UNTOUCHED in log and "finish -1, 0 sealed, locked 0, 0 DART\n" in log


def test_enforcing_policy_accepts_available_handoff(stage2):
    log, _ = stage2("enforcing-at-once")
    assert SEALED in log


def test_a_cold_sep_is_not_started_early(stage2):
    assert UNTOUCHED in stage2("sep-not-running")[0]


def test_without_an_os_uuid_the_step_stays_at_its_place(stage2):
    log, _ = stage2("no-uuid")
    assert UNTOUCHED in log and SEALED in log


@pytest.mark.parametrize("scenario", ["other-window", "other-stream", "other-policy", "other-uuid",
                                      "other-esp", "other-kernel"])
def test_a_tree_the_sep_was_not_started_for_stops_the_boot(stage2, scenario):
    log, _ = stage2(scenario)
    assert UNTOUCHED not in log and "finish -1, 0 sealed, locked 0, 1 DART\n" in log


@pytest.mark.parametrize("scenario", ["no-key-store", "cpu-hangs", "call-refused", "dart-map-fails"])
def test_a_failed_early_attach_stops_the_boot(stage2, scenario):
    log, _ = stage2(scenario)
    assert "finish -1, 0 sealed, locked 0, 1 DART\n" in log
    assert "warm SEP attach failed, stopping" in log
