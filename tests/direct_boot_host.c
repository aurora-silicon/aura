/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host ASan/UBSan test of Aura Stage 2 direct_boot= (src/boot_storage.c + src/boot_spec.c +
 * src/payload.c): verifies valid direct.conf loading (with dtb=- reusing embedded DTB, explicit
 * ESP dtb, single/multi initrd, cmdline= override), clean fallthrough to embedded U-Boot on any
 * error/skip/enforcing secboot without polluting measurements or kernel/fdt/initrd state,
 * direct-once trial semantics, and NVMe handoff state on both post-M4 and M1-M3 fallbacks.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;

#define CHAINLOADING  1
#define SZ_4K         4096
#define SZ_1M         (1024 * 1024)
#define T8152         0x8152
#define UNUSED(x)     ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b)     ((a) < (b) ? (a) : (b))

#include "boot_spec.h"

struct kernel_header {
    u32 code[2];
    u64 text_offset;
    u64 image_size;
    u64 flags;
    u64 res2;
    u64 res3;
    u64 res4;
    u32 magic;
    u32 res5;
};

/* Fake embedded payloads and ESP objects */
static struct kernel_header uboot_kernel = {.image_size = 0x1000, .magic = 0x644d5241};
static struct kernel_header esp_kernel = {.image_size = 0x2000, .magic = 0x644d5241};
static struct kernel_header bad_kernel = {.image_size = 0x2000, .magic = 0xdeadbeef};
static u8 embedded_fdt_buf[64];
static u8 esp_fdt_buf[64];
static u8 bad_fdt_buf[64];
static u8 initrd_a[] = "070701initrd-a";
static u8 initrd_b[] = {0x28, 0xb5, 0x2f, 0xfd, 0x01, 0x02};
static u8 bad_initrd[] = "NOTANINITRD";

/* Controllable mock ESP state */
static const char *mock_conf_text;
static size_t mock_conf_size_override;
static const char *mock_trial_conf_text;
static bool mock_kernel_missing;
static bool mock_kernel_bad;
static bool mock_dtb_bad;
static bool mock_initrd_bad;
static bool mock_initrd_missing;
static bool mock_enforcing;
static int mock_prepare_ret;
static const char *mock_once_path;
static bool mock_post_m4;
static bool mock_nvme_init_fail;

/* Observable side-effects */
static bool nvme_is_up;
static int nvme_init_calls;
static int nvme_shutdown_calls;
static bool nvme_keep_running_for_linux;
static bool trial_enabled;
static int trial_wdt_arms;
static void *cur_initrd;
static size_t cur_initrd_size;
static int set_initrd_calls;
static char last_bootargs[DIRECT_CMDLINE_MAX + 1];
static char last_trial_chosen[256];
static char last_esp_chosen[128];
static bool secboot_all_verified;
static int measure_cnt;
static char measure_names[16][32];

enum secboot_verdict {
    SECBOOT_VERIFIED = 0,
    SECBOOT_UNSIGNED = 5,
    SECBOOT_MEASURED = 6,
};

static void reset_mocks(void)
{
    mock_conf_text = NULL;
    mock_conf_size_override = 0;
    mock_trial_conf_text = NULL;
    mock_kernel_missing = false;
    mock_kernel_bad = false;
    mock_dtb_bad = false;
    mock_initrd_bad = false;
    mock_initrd_missing = false;
    mock_enforcing = false;
    mock_prepare_ret = 0;
    mock_once_path = NULL;
    mock_post_m4 = true;
    mock_nvme_init_fail = false;

    nvme_is_up = false;
    nvme_init_calls = 0;
    nvme_shutdown_calls = 0;
    nvme_keep_running_for_linux = false;
    trial_enabled = false;
    trial_wdt_arms = 0;
    cur_initrd = NULL;
    cur_initrd_size = 0;
    set_initrd_calls = 0;
    last_bootargs[0] = '\0';
    last_trial_chosen[0] = '\0';
    last_esp_chosen[0] = '\0';
    secboot_all_verified = true;
    measure_cnt = 0;
    memset(measure_names, 0, sizeof(measure_names));
}

/* Mocked platform dependencies for boot_storage.c's loader block */
static bool nvme_init(void)
{
    nvme_init_calls++;
    if (mock_nvme_init_fail)
        return false;
    nvme_is_up = true;
    return true;
}

static bool nvme_shutdown(void)
{
    if (nvme_is_up) {
        nvme_shutdown_calls++;
        nvme_is_up = false;
    }
    return true;
}

static bool nvme_keep_for_kboot(bool keep)
{
    nvme_keep_running_for_linux = keep && nvme_is_up && mock_post_m4;
    return nvme_keep_running_for_linux;
}

static int rust_direct_prepare(const char *uuid, const char *skip_path, const char *once_path,
                               char *once_buf, size_t once_capacity)
{
    assert(uuid && skip_path);
    if (once_buf && once_capacity)
        once_buf[0] = '\0';
    if (mock_prepare_ret != 0)
        return mock_prepare_ret;
    if (once_path && once_buf && mock_once_path) {
        assert(strlen(mock_once_path) < once_capacity);
        strcpy(once_buf, mock_once_path);
        mock_once_path = NULL; /* spent once */
    }
    return 0;
}

static void *dup_bytes(const void *src, size_t len)
{
    void *p = malloc(len ? len : 1);
    assert(p);
    if (len)
        memcpy(p, src, len);
    return p;
}

static int rust_load_image(const char *spec, void **data, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    assert(!proxy_request && !trial && !trial_capacity);
    *data = NULL;
    *size = 0;

    if (!strcmp(spec, "ESP;aurora/direct.conf")) {
        if (!mock_conf_text)
            return -1;
        size_t sz = mock_conf_size_override ? mock_conf_size_override : strlen(mock_conf_text);
        *data = dup_bytes(mock_conf_text, sz);
        *size = sz;
        return 0;
    }
    if (!strcmp(spec, "ESP;aurora/direct-trial.conf")) {
        if (!mock_trial_conf_text)
            return -1;
        size_t sz = strlen(mock_trial_conf_text);
        *data = dup_bytes(mock_trial_conf_text, sz);
        *size = sz;
        return 0;
    }
    if (!strcmp(spec, "ESP;Aurora/direct/Image")) {
        if (mock_kernel_missing)
            return -1;
        const struct kernel_header *hdr = mock_kernel_bad ? &bad_kernel : &esp_kernel;
        *data = dup_bytes(hdr, sizeof(*hdr));
        *size = sizeof(*hdr);
        return 0;
    }
    if (!strcmp(spec, "ESP;Aurora/direct/board.dtb")) {
        const void *buf = mock_dtb_bad ? bad_fdt_buf : esp_fdt_buf;
        *data = dup_bytes(buf, sizeof(esp_fdt_buf));
        *size = sizeof(esp_fdt_buf);
        return 0;
    }
    if (!strcmp(spec, "ESP;Aurora/direct/initramfs.img")) {
        if (mock_initrd_missing)
            return -1;
        if (mock_initrd_bad) {
            *data = dup_bytes(bad_initrd, sizeof(bad_initrd));
            *size = sizeof(bad_initrd);
        } else {
            *data = dup_bytes(initrd_a, sizeof(initrd_a));
            *size = sizeof(initrd_a);
        }
        return 0;
    }
    if (!strcmp(spec, "ESP;Aurora/direct/fw.cpio")) {
        *data = dup_bytes(initrd_b, sizeof(initrd_b));
        *size = sizeof(initrd_b);
        return 0;
    }
    return -1;
}

static void rust_free_image(void *data, size_t size)
{
    (void)size;
    free(data);
}

static int rust_take_boot_trial(const char *uuid, char *buf, size_t capacity)
{
    (void)uuid;
    (void)buf;
    (void)capacity;
    return -1;
}

static int rust_dump_esp_log(const char *uuid, const void *data, size_t len)
{
    (void)uuid;
    (void)data;
    (void)len;
    return -1;
}

static size_t iodev_console_snapshot(char *dst, size_t max_len)
{
    (void)dst;
    (void)max_len;
    return 0;
}

static bool secboot_refuses_unverified(void)
{
    return mock_enforcing;
}

static bool secboot_allow_unverified(const char *what)
{
    (void)what;
    secboot_all_verified = false;
    return !mock_enforcing;
}

static void secboot_measure(const char *component, const void *data, size_t size,
                            enum secboot_verdict verdict)
{
    (void)data;
    (void)size;
    (void)verdict;
    assert(measure_cnt < 16);
    strncpy(measure_names[measure_cnt], component, sizeof(measure_names[0]) - 1);
    measure_cnt++;
}

static bool mock_dtb_no_chosen;
static u64 mock_ctxr_max_span;

static int fdt_path_offset(const void *fdt, const char *path)
{
    (void)fdt;
    if (!strcmp(path, "/chosen") && mock_dtb_no_chosen)
        return -1;
    return 0;
}

static bool kboot_hibernate_layout_requested(void)
{
    return false;
}

static u64 ctxr_exec_max_kernel_span(bool fixed_wanted)
{
    (void)fixed_wanted;
    return mock_ctxr_max_span;
}

static int boot_check_dtb(const void *data, size_t size)
{
    return size == sizeof(esp_fdt_buf) && !memcmp(data, esp_fdt_buf, sizeof(esp_fdt_buf)) ? 0 : -1;
}

static struct kernel_header *boot_prepare_image(const void *data, size_t size)
{
    if (size < sizeof(struct kernel_header))
        return NULL;
    const struct kernel_header *hdr = data;
    if (hdr->magic != 0x644d5241)
        return NULL;
    esp_kernel = *hdr;
    return &esp_kernel;
}

static void kboot_set_initrd(void *data, size_t size)
{
    set_initrd_calls++;
    cur_initrd = data;
    cur_initrd_size = size;
}

static bool aura_trial_enabled(void)
{
    return trial_enabled;
}

static void boot_options_set_trial(bool trial)
{
    trial_enabled = trial;
}

static int wdt_arm_trial(void)
{
    trial_wdt_arms++;
    return 0;
}

static int kboot_set_chosen(const char *name, const char *value)
{
    if (!strcmp(name, "bootargs")) {
        strncpy(last_bootargs, value, sizeof(last_bootargs) - 1);
        return 0;
    }
    if (!strcmp(name, "aurora,trial")) {
        strncpy(last_trial_chosen, value, sizeof(last_trial_chosen) - 1);
        return 0;
    }
    if (!strcmp(name, "asahi,efi-system-partition")) {
        strncpy(last_esp_chosen, value, sizeof(last_esp_chosen) - 1);
        return 0;
    }
    assert(0 && "unexpected chosen key");
    return -1;
}

/* Pull in the real production boot_storage_load / boot_storage_load_direct implementation. */
#include "boot_storage_loader_slice.inc"

/* Mirrors payload.c's fallback/handoff logic around boot_storage_load_direct(). */
static void simulate_payload_handoff(const char *direct_spec, struct kernel_header **kernel,
                                     void **fdt, const char *payload_bootargs)
{
    bool direct_active = false;
    bool used_esp_dtb = false;
    const char *direct_cmdline = NULL;

    if (!boot_storage_load_direct(direct_spec, kernel, fdt, &used_esp_dtb, &direct_cmdline))
        direct_active = true;

    assert(*kernel && *fdt);

    bool nvme_keep_live = !direct_active && nvme_keep_for_kboot(true);
    nvme_keep_running_for_linux = direct_active || nvme_keep_live;
    if (!nvme_keep_running_for_linux)
        assert(nvme_shutdown());

    if (payload_bootargs)
        kboot_set_chosen("bootargs", payload_bootargs);
    if (direct_active && direct_cmdline)
        kboot_set_chosen("bootargs", direct_cmdline);

    if (!direct_active) {
        secboot_measure("dtb", *fdt, 64, SECBOOT_VERIFIED);
        secboot_measure("kernel", *kernel, 64, SECBOOT_VERIFIED);
    } else if (!used_esp_dtb) {
        secboot_measure("dtb", *fdt, 64, SECBOOT_VERIFIED);
    }
}

int main(void)
{
    memset(embedded_fdt_buf, 0x11, sizeof(embedded_fdt_buf));
    memset(esp_fdt_buf, 0x22, sizeof(esp_fdt_buf));
    memset(bad_fdt_buf, 0x33, sizeof(bad_fdt_buf));

    /* 1. Valid direct.conf with dtb=- (embedded DTB), multi-initrd, and cmdline override. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\n"
                     "dtb=-\n"
                     "initrd=/Aurora/direct/initramfs.img;Aurora/direct/fw.cpio\n"
                     "cmdline=root=LABEL=AURORA_ROOT quiet\n";
    struct kernel_header *k = &uboot_kernel;
    void *f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "old-payload-bootargs");
    assert(k == &esp_kernel);
    assert(f == embedded_fdt_buf);
    assert(cur_initrd &&
           cur_initrd_size == ((sizeof(initrd_a) + 3) & ~(size_t)3) + sizeof(initrd_b));
    assert(!strcmp(last_bootargs, "root=LABEL=AURORA_ROOT quiet"));
    assert(nvme_keep_running_for_linux && nvme_is_up && nvme_shutdown_calls == 0);
    assert(measure_cnt == 3);
    assert(!strcmp(measure_names[0], "esp-kernel"));
    assert(!strcmp(measure_names[1], "esp-initramfs"));
    assert(!strcmp(measure_names[2], "dtb"));
    free(cur_initrd);

    /* 2. Valid direct.conf with explicit ESP dtb and single initrd. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\n"
                     "dtb=/Aurora/direct/board.dtb\n"
                     "initrd=/Aurora/direct/initramfs.img\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "kept-bootargs");
    assert(k == &esp_kernel);
    assert(f != embedded_fdt_buf && !memcmp(f, esp_fdt_buf, sizeof(esp_fdt_buf)));
    assert(cur_initrd && cur_initrd_size == sizeof(initrd_a));
    assert(!strcmp(last_bootargs, "kept-bootargs"));
    assert(measure_cnt == 3);
    assert(!strcmp(measure_names[0], "esp-kernel"));
    assert(!strcmp(measure_names[1], "esp-dtb"));
    assert(!strcmp(measure_names[2], "esp-initramfs"));
    free(f);
    free(cur_initrd);

    /* 3. Missing direct.conf -> clean fallback to embedded U-Boot (post-M4 keeps ANS live). */
    reset_mocks();
    mock_post_m4 = true;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "uboot-args");
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(set_initrd_calls == 0 && secboot_all_verified);
    assert(nvme_keep_running_for_linux && nvme_is_up && nvme_shutdown_calls == 0);
    assert(measure_cnt == 2 && !strcmp(measure_names[0], "dtb") &&
           !strcmp(measure_names[1], "kernel"));

    /* 4. Missing direct.conf on M1-M3 (!post-M4) -> clean NVMe shutdown before U-Boot! */
    reset_mocks();
    mock_post_m4 = false;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(!nvme_keep_running_for_linux && !nvme_is_up && nvme_shutdown_calls == 1);
    assert(secboot_all_verified);

    /* 5. Enforcing secboot -> refuses BEFORE touching NVMe, preserves verified U-Boot state! */
    reset_mocks();
    mock_enforcing = true;
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(nvme_init_calls == 0 && !nvme_is_up);
    assert(secboot_all_verified);
    assert(measure_cnt == 2 && !strcmp(measure_names[0], "dtb") &&
           !strcmp(measure_names[1], "kernel"));

    /* 6. Skip marker (rust_direct_prepare returns 1) -> falls back to U-Boot cleanly. */
    reset_mocks();
    mock_prepare_ret = 1;
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(set_initrd_calls == 0 && secboot_all_verified);

    /* 7. Malformed, oversized, path-traversal, bad kernel, bad dtb, bad/missing initrd -> clean
     *    fallback with zero leaked allocations and zero bogus measurements! */
    const char *bad_confs[] = {
        "bogus line without equals\n",
        "kernel=/Aurora/../direct/Image\ndtb=-\n",
        "kernel=/Aurora/direct/Image\nunknown=1\n",
    };
    for (size_t i = 0; i < ARRAY_SIZE(bad_confs); i++) {
        reset_mocks();
        mock_conf_text = bad_confs[i];
        k = &uboot_kernel;
        f = embedded_fdt_buf;
        simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
        assert(k == &uboot_kernel && f == embedded_fdt_buf);
        assert(set_initrd_calls == 0 && secboot_all_verified);
        assert(measure_cnt == 2 && !strcmp(measure_names[0], "dtb"));
    }

    /* Oversized direct.conf (> DIRECT_CONF_MAX). */
    reset_mocks();
    char *huge_conf = malloc(DIRECT_CONF_MAX + 16);
    assert(huge_conf);
    memset(huge_conf, '#', DIRECT_CONF_MAX + 15);
    huge_conf[DIRECT_CONF_MAX + 15] = '\0';
    mock_conf_text = huge_conf;
    mock_conf_size_override = DIRECT_CONF_MAX + 1;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf && secboot_all_verified);
    free(huge_conf);

    /* Bad kernel header AFTER valid dtb and initrds -> discards all partial state cleanly! */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\n"
                     "dtb=/Aurora/direct/board.dtb\n"
                     "initrd=/Aurora/direct/initramfs.img;Aurora/direct/fw.cpio\n"
                     "cmdline=should-not-stick\n";
    mock_kernel_bad = true;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "uboot-cmdline");
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(set_initrd_calls == 0 && secboot_all_verified);
    assert(!strcmp(last_bootargs, "uboot-cmdline"));
    assert(measure_cnt == 2 && !strcmp(measure_names[0], "dtb") &&
           !strcmp(measure_names[1], "kernel"));

    /* Bad ESP DTB -> falls back cleanly. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=/Aurora/direct/board.dtb\n";
    mock_dtb_bad = true;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf && secboot_all_verified);

    /* Bad initrd -> falls back cleanly. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ninitrd=/Aurora/direct/initramfs.img\n";
    mock_initrd_bad = true;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf && secboot_all_verified);

    /* ESP DTB missing /chosen -> falls back cleanly before commit. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=/Aurora/direct/board.dtb\n";
    mock_dtb_no_chosen = true;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf && secboot_all_verified);
    mock_dtb_no_chosen = false;

    /* Kernel larger than armed CTXR exec window -> falls back cleanly before commit. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    mock_ctxr_max_span = 0x1000; /* smaller than mock kernel image_size */
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &uboot_kernel && f == embedded_fdt_buf && secboot_all_verified);
    mock_ctxr_max_span = 0;

    /* 8. direct-once trial succeeds -> sets trial chosen + arms trial WDT. */
    reset_mocks();
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=trial-boot\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=normal-boot\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &esp_kernel && f == embedded_fdt_buf);
    assert(!strcmp(last_bootargs, "trial-boot"));
    assert(!strcmp(last_trial_chosen, "aurora/direct-trial.conf"));
    assert(!strcmp(last_esp_chosen, "ESP"));
    assert(trial_enabled && trial_wdt_arms == 1);

    /* 9. direct-once trial fails -> falls back to main direct.conf WITHOUT arming trial WDT! */
    reset_mocks();
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "broken-trial-conf\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=normal-boot\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &esp_kernel && f == embedded_fdt_buf);
    assert(!strcmp(last_bootargs, "normal-boot"));
    assert(last_trial_chosen[0] == '\0' && !trial_enabled && trial_wdt_arms == 0);

    /* 10. Already in Stage 1 aura-try trial -> direct-once is ignored, main direct.conf boots! */
    reset_mocks();
    trial_enabled = true;
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=trial-boot\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=normal-boot\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(k == &esp_kernel && !strcmp(last_bootargs, "normal-boot"));
    assert(mock_once_path != NULL && trial_wdt_arms == 0);

    printf("PASS: direct_boot= loads valid direct.conf, handles direct-once/direct-skip, "
           "enforces secboot, and falls back cleanly to embedded U-Boot\n");
    return 0;
}
