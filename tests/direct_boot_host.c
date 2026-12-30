/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host ASan/UBSan test of Aura Stage 2 direct_boot= (src/boot_storage.c + src/boot_spec.c +
 * src/payload.c): verifies valid direct.conf loading (with dtb=- reusing embedded DTB, explicit
 * ESP dtb, single/multi initrd, cmdline= override), clean fallthrough to embedded U-Boot on any
 * error/skip/enforcing secboot without polluting measurements or kernel/fdt/initrd state,
 * direct-once trial semantics, and NVMe handoff state on both post-M4 and M1-M3 fallbacks. A
 * refused kernel takes no heapblock space, and no file is asked for beyond its limit.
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

#define CHAINLOADING   1
#define SZ_4K          4096
#define SZ_1M          (1024 * 1024)
#define T8152          0x8152
#define UNUSED(x)      ((void)(x))
#define ARRAY_SIZE(a)  (sizeof(a) / sizeof((a)[0]))
#define min(a, b)      ((a) < (b) ? (a) : (b))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))

#include "boot_spec.h"

#include "tinf/tinf.h"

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
static struct kernel_header big_kernel = {.image_size = 0x400000, .magic = 0x644d5241};
static u8 esp_kernel_gz[256];
static size_t esp_kernel_gz_size;
static u8 embedded_fdt_buf[64];
static u8 esp_fdt_buf[64];
static u8 bad_fdt_buf[64];
static u8 initrd_a[] = "070701initrd-a";
static u8 initrd_b[] = {0x28, 0xb5, 0x2f, 0xfd, 0x01, 0x02};
static u8 bad_initrd[] = "NOTANINITRD";
static u8 big_initrd[5000] = "070701";

/* Controllable mock ESP state */
static const char *mock_conf_text;
static size_t mock_conf_size_override;
static const char *mock_trial_conf_text;
static bool mock_kernel_missing;
static bool mock_kernel_bad;
static bool mock_kernel_gz;
static size_t mock_kernel_size_override;
static size_t mock_dtb_size_override;
static bool mock_dtb_bad;
static bool mock_initrd_bad;
static bool mock_initrd_missing;
static bool mock_enforcing;
static int mock_prepare_ret;
static const char *mock_once_path;
static bool mock_post_m4;
static bool mock_nvme_init_fail;

static size_t mock_chosen_free;
static bool mock_ctxr_unusable;
static u64 mock_ctxr_max_span;

/* RAM for heapblock: malloc() is the host's, so only prepared images move the high water. */
#define RAM_SIZE (64UL * SZ_1M)
static struct {
    u64 phys_base, mem_size;
} cur_boot_args;
static u64 heap_base, heap_limit, heap_allocs;

/* Observable side-effects */
static int files_allocated;
static int files_over_limit;
static size_t kernel_max_size, dtb_max_size, conf_max_size, initrd_max_size;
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
    mock_kernel_gz = false;
    mock_kernel_size_override = 0;
    mock_dtb_size_override = 0;
    esp_kernel.text_offset = 0;
    esp_kernel.image_size = 0x2000;
    mock_dtb_bad = false;
    mock_initrd_bad = false;
    mock_initrd_missing = false;
    mock_enforcing = false;
    mock_prepare_ret = 0;
    mock_once_path = NULL;
    mock_post_m4 = true;
    mock_nvme_init_fail = false;
    mock_chosen_free = 16;
    mock_ctxr_unusable = false;
    mock_ctxr_max_span = UINT64_MAX;

    heap_base = cur_boot_args.phys_base + 0x123440; /* not aligned */
    heap_limit = 0;
    heap_allocs = 0;
    files_allocated = files_over_limit = 0;
    kernel_max_size = dtb_max_size = conf_max_size = initrd_max_size = 0;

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

static u64 heapblock_high_water(void)
{
    return heap_base;
}

static u64 heapblock_limit(void)
{
    return heap_limit;
}

/* As heapblock.c, which panics where this asserts. */
static void *heapblock_alloc_aligned(size_t size, size_t align)
{
    u64 block = ALIGN_UP(heap_base, (u64)align);
    assert(!heap_limit || block + size <= heap_limit);
    assert(block + size <= cur_boot_args.phys_base + cur_boot_args.mem_size);
    heap_base = block + size;
    heap_allocs++;
    return (void *)block;
}

/* boot= only: no direct_boot= file may be loaded without a limit. */
static int rust_load_image(const char *spec, void **data, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    (void)spec, (void)data, (void)size, (void)proxy_request, (void)trial, (void)trial_capacity;
    assert(0 && "direct_boot= loaded a file without a limit");
    return -1;
}

/* What the ESP holds: contents of len bytes, of which only real are backed here. */
static int mock_file(const void *src, size_t len, size_t real, size_t max_size, void **data,
                     size_t *size)
{
    if (len > max_size) {
        files_over_limit++;
        return -1;
    }
    assert(real == len && "a file that should have been over its limit was loaded");
    files_allocated++;
    *data = dup_bytes(src, len);
    *size = len;
    return 0;
}

static int rust_load_file(const char *spec, size_t max_size, void **data, size_t *size)
{
    *data = NULL;
    *size = 0;

    if (!strcmp(spec, "ESP;aurora/direct.conf")) {
        if (!mock_conf_text)
            return -1;
        conf_max_size = max_size;
        size_t sz = mock_conf_size_override ? mock_conf_size_override : strlen(mock_conf_text);
        return mock_file(mock_conf_text, sz, min(sz, strlen(mock_conf_text)), max_size, data, size);
    }
    if (!strcmp(spec, "ESP;aurora/direct-trial.conf")) {
        if (!mock_trial_conf_text)
            return -1;
        size_t sz = strlen(mock_trial_conf_text);
        return mock_file(mock_trial_conf_text, sz, sz, max_size, data, size);
    }
    if (!strcmp(spec, "ESP;Aurora/direct/Image")) {
        if (mock_kernel_missing)
            return -1;
        kernel_max_size = max_size;
        const void *src = mock_kernel_bad  ? (void *)&bad_kernel
                          : mock_kernel_gz ? (void *)esp_kernel_gz
                                           : (void *)&esp_kernel;
        size_t real = mock_kernel_gz ? esp_kernel_gz_size : sizeof(struct kernel_header);
        return mock_file(src, mock_kernel_size_override ? mock_kernel_size_override : real, real,
                         max_size, data, size);
    }
    if (!strcmp(spec, "ESP;Aurora/direct/board.dtb")) {
        dtb_max_size = max_size;
        const void *buf = mock_dtb_bad ? bad_fdt_buf : esp_fdt_buf;
        size_t real = sizeof(esp_fdt_buf);
        return mock_file(buf, mock_dtb_size_override ? mock_dtb_size_override : real, real,
                         max_size, data, size);
    }
    if (!strcmp(spec, "ESP;Aurora/direct/initramfs.img")) {
        if (mock_initrd_missing)
            return -1;
        initrd_max_size = max_size;
        if (mock_initrd_bad)
            return mock_file(bad_initrd, sizeof(bad_initrd), sizeof(bad_initrd), max_size, data,
                             size);
        return mock_file(initrd_a, sizeof(initrd_a), sizeof(initrd_a), max_size, data, size);
    }
    if (!strcmp(spec, "ESP;Aurora/direct/Big"))
        return mock_file(&big_kernel, sizeof(big_kernel), sizeof(big_kernel), max_size, data, size);
    if (!strcmp(spec, "ESP;Aurora/direct/big.img"))
        return mock_file(big_initrd, sizeof(big_initrd), sizeof(big_initrd), max_size, data, size);
    if (!strcmp(spec, "ESP;Aurora/direct/fw.cpio")) {
        return mock_file(initrd_b, sizeof(initrd_b), sizeof(initrd_b), max_size, data, size);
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

static const size_t con_buf_size = 32768;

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

static int fdt_path_offset(const void *fdt, const char *path)
{
    (void)fdt;
    if (!strcmp(path, "/chosen") && mock_dtb_no_chosen)
        return -1;
    return 0;
}

static bool ctxr_exec_max_kernel_span(u64 *span)
{
    *span = mock_ctxr_max_span;
    return !mock_ctxr_unusable;
}

static bool payload_chosen_fits(size_t extra)
{
    return 1 + extra <= mock_chosen_free;
}

static int boot_check_dtb(const void *data, size_t size)
{
    return size == sizeof(esp_fdt_buf) && !memcmp(data, esp_fdt_buf, sizeof(esp_fdt_buf)) ? 0 : -1;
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

/* The ESP kernel, prepared once in heapblock space at its text_offset. */
static bool is_esp_kernel(const struct kernel_header *k)
{
    u64 at = (u64)k, ram = cur_boot_args.phys_base;

    return at >= ram && at < ram + RAM_SIZE && heap_allocs == 1 &&
           at % IMAGE_ALIGN == esp_kernel.text_offset && heap_base == at + esp_kernel.image_size &&
           !memcmp(k, &esp_kernel, sizeof(*k));
}

/* direct_boot= gave way to the embedded payload, and left heapblock and everything else alone. */
static void falls_back(void)
{
    struct kernel_header *k = &uboot_kernel;
    void *f = embedded_fdt_buf;
    u64 high_water = heap_base;

    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "uboot-args");
    assert(k == &uboot_kernel && f == embedded_fdt_buf);
    assert(heapblock_high_water() == high_water && !heap_allocs);
    assert(set_initrd_calls == 0 && secboot_all_verified && !trial_enabled);
    assert(!strcmp(last_bootargs, "uboot-args"));
    assert(measure_cnt == 2 && !strcmp(measure_names[0], "dtb") &&
           !strcmp(measure_names[1], "kernel"));
}

/* esp_kernel as an Image.gz: one stored block. */
static void make_kernel_gz(void)
{
    static const u8 head[10] = {0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 3};
    uint16_t len = sizeof(esp_kernel), nlen = ~len;
    u32 crc = tinf_crc32(&esp_kernel, len), isize = len;
    u8 *p = esp_kernel_gz;

    memcpy(p, head, sizeof(head));
    p += sizeof(head);
    *p++ = 1; /* the last block, stored */
    memcpy(p, &len, 2);
    memcpy(p + 2, &nlen, 2);
    memcpy(p + 4, &esp_kernel, len);
    p += 4 + len;
    memcpy(p, &crc, 4);
    memcpy(p + 4, &isize, 4);
    esp_kernel_gz_size = p + 8 - esp_kernel_gz;
}

static void test_refused_kernels_take_no_heap(void)
{
    for (int gz = 0; gz < 2; gz++) {
        /* The window holds exactly the span, text_offset included: it boots. */
        reset_mocks();
        mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
        mock_kernel_gz = gz;
        esp_kernel.text_offset = 0x1000;
        esp_kernel.image_size = 0x300000;
        make_kernel_gz();
        mock_ctxr_max_span = 0x301000;
        struct kernel_header *k = &uboot_kernel;
        void *f = embedded_fdt_buf;
        simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
        assert(is_esp_kernel(k) && f == embedded_fdt_buf);

        /* One byte less, or a window smaller than the header: refused. */
        u64 spans[] = {0x300fff, sizeof(struct kernel_header) + gz * 64 - 1};
        for (size_t i = 0; i < ARRAY_SIZE(spans); i++) {
            reset_mocks();
            mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
            mock_kernel_gz = gz;
            esp_kernel.text_offset = 0x1000;
            esp_kernel.image_size = 0x300000;
            mock_ctxr_max_span = spans[i];
            falls_back();
            assert(kernel_max_size == spans[i]);
        }

        /* Each refusal by itself. */
        reset_mocks();
        mock_kernel_gz = gz;
        esp_kernel.image_size = 0x300000;
        make_kernel_gz();
        size_t size = gz ? esp_kernel_gz_size : sizeof(esp_kernel);
        const void *data = gz ? (void *)esp_kernel_gz : (void *)&esp_kernel;
        u64 high_water = heap_base;
        assert(!boot_prepare_image(data, size, 0x2fffff));
        /* An enforcing stage. */
        mock_enforcing = true;
        assert(!boot_prepare_image(data, size, UINT64_MAX));
        mock_enforcing = false;
        /* RAM, or the heap's limit, ends before the image does. */
        heap_limit = cur_boot_args.phys_base + IMAGE_ALIGN + 0x2fffff;
        assert(!boot_prepare_image(data, size, UINT64_MAX));
        heap_limit = cur_boot_args.phys_base + IMAGE_ALIGN;
        assert(!boot_prepare_image(data, size, UINT64_MAX));
        assert(heapblock_high_water() == high_water && !heap_allocs);
        heap_limit = cur_boot_args.phys_base + IMAGE_ALIGN + 0x300000;
        k = boot_prepare_image(data, size, 0x300000);
        assert(k && is_esp_kernel(k));
        for (u64 i = sizeof(*k); i < k->image_size; i += 0x1000)
            assert(!((u8 *)k)[i]);
    }

    /* A direct-once kernel that does not fit costs the configured one no heap. */
    reset_mocks();
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "kernel=/Aurora/direct/Big\ndtb=-\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    mock_ctxr_max_span = 0x300000;
    struct kernel_header *k = &uboot_kernel;
    void *f = embedded_fdt_buf;
    u64 first = ALIGN_UP(heap_base, (u64)IMAGE_ALIGN);
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(is_esp_kernel(k) && (u64)k == first && !trial_enabled);

    /* Not even the config is read when the armed window cannot be used: no "no limit" there. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    mock_ctxr_unusable = true;
    falls_back();
    assert(!files_allocated && !conf_max_size);
}

static void test_file_limits(void)
{
    static const char full[] = "kernel=/Aurora/direct/Image\n"
                               "dtb=/Aurora/direct/board.dtb\n"
                               "initrd=/Aurora/direct/initramfs.img;Aurora/direct/fw.cpio\n";

    /* A direct.conf of any size over DIRECT_CONF_MAX is refused before anything is allocated. */
    size_t huge[] = {DIRECT_CONF_MAX + 1, 200 * SZ_1M, SIZE_MAX};
    for (size_t i = 0; i < ARRAY_SIZE(huge); i++) {
        reset_mocks();
        mock_conf_text = full;
        mock_conf_size_override = huge[i];
        falls_back();
        assert(conf_max_size == DIRECT_CONF_MAX && files_over_limit == 1 && !files_allocated);
    }

    /* The other files: Linux's own limit for a devicetree, and the room left in RAM. */
    reset_mocks();
    mock_conf_text = full;
    mock_dtb_size_override = DIRECT_DTB_MAX + 1;
    falls_back();
    assert(dtb_max_size == DIRECT_DTB_MAX && files_over_limit == 1 && files_allocated == 1);

    reset_mocks();
    mock_conf_text = full;
    mock_kernel_size_override = RAM_SIZE;
    falls_back();
    u64 room = cur_boot_args.phys_base + RAM_SIZE - heap_base - DIRECT_HEAP_SLACK;
    assert(initrd_max_size == room && kernel_max_size == room && files_over_limit == 1);

    /* The heap's own limit counts too. */
    reset_mocks();
    mock_conf_text = full;
    heap_limit = heap_base + DIRECT_HEAP_SLACK + 1000;
    mock_dtb_size_override = 1001;
    falls_back();
    assert(dtb_max_size == 1000 && files_over_limit == 1);

    /* Each initramfs piece fits, the two joined do not. */
    for (int fits = 0; fits < 2; fits++) {
        reset_mocks();
        mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n"
                         "initrd=/Aurora/direct/big.img;Aurora/direct/big.img\n";
        heap_limit = heap_base + DIRECT_HEAP_SLACK + 2 * sizeof(big_initrd) + 6 - !fits;
        if (!fits) {
            falls_back();
            assert(files_allocated == 3 && !files_over_limit && !kernel_max_size);
            continue;
        }
        struct kernel_header *k = &uboot_kernel;
        void *f = embedded_fdt_buf;
        simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
        assert(is_esp_kernel(k) && cur_initrd_size == 2 * sizeof(big_initrd));
        free(cur_initrd);
    }

    /* No room at all, down to the slack, and past the end. */
    reset_mocks();
    mock_conf_text = full;
    heap_limit = heap_base + DIRECT_HEAP_SLACK;
    assert(!boot_direct_room(1));
    heap_limit = heap_base - 1;
    assert(!boot_direct_room(1));
    falls_back();
    assert(conf_max_size == 0 && !files_allocated);
}

static void test_bootargs_need_room_in_chosen(void)
{
    /* The configured cmdline has no slot: U-Boot, before any other file is read. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=root=LABEL=x\n";
    mock_chosen_free = 0;
    falls_back();
    assert(files_allocated == 1);

    /* Without a cmdline= there is nothing to lose. */
    reset_mocks();
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\n";
    mock_chosen_free = 0;
    struct kernel_header *k = &uboot_kernel;
    void *f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, "kept");
    assert(is_esp_kernel(k) && !strcmp(last_bootargs, "kept"));

    /* The trial's two lines do not fit beside its bootargs, the configured bootargs do. */
    reset_mocks();
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=trial-boot\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=normal-boot\n";
    mock_chosen_free = 2;
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(is_esp_kernel(k) && !strcmp(last_bootargs, "normal-boot"));
    assert(!trial_enabled && !trial_wdt_arms && !last_trial_chosen[0]);
}

int main(void)
{
    /* IMAGE_ALIGN-aligned RAM */
    u8 *ram = aligned_alloc(IMAGE_ALIGN, RAM_SIZE);
    assert(ram);
    cur_boot_args.phys_base = (u64)ram;
    cur_boot_args.mem_size = RAM_SIZE;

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
    assert(is_esp_kernel(k));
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
    assert(is_esp_kernel(k));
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
    char *huge_conf = malloc(DIRECT_CONF_MAX + 2);
    assert(huge_conf);
    memset(huge_conf, '#', DIRECT_CONF_MAX + 1);
    huge_conf[DIRECT_CONF_MAX + 1] = '\0';
    mock_conf_text = huge_conf;
    falls_back();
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
    falls_back();

    /* 8. direct-once trial succeeds -> sets trial chosen + arms trial WDT. */
    reset_mocks();
    mock_once_path = "aurora/direct-trial.conf";
    mock_trial_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=trial-boot\n";
    mock_conf_text = "kernel=/Aurora/direct/Image\ndtb=-\ncmdline=normal-boot\n";
    k = &uboot_kernel;
    f = embedded_fdt_buf;
    simulate_payload_handoff("ESP;/aurora/direct.conf", &k, &f, NULL);
    assert(is_esp_kernel(k) && f == embedded_fdt_buf);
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
    assert(is_esp_kernel(k) && f == embedded_fdt_buf);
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
    assert(is_esp_kernel(k) && !strcmp(last_bootargs, "normal-boot"));
    assert(mock_once_path != NULL && trial_wdt_arms == 0);

    test_refused_kernels_take_no_heap();
    test_file_limits();
    test_bootargs_need_room_in_chosen();
    free(ram);

    printf("PASS: direct_boot= loads valid direct.conf, handles direct-once/direct-skip, "
           "enforces secboot, and falls back cleanly to embedded U-Boot\n");
    return 0;
}
