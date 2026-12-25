/* SPDX-License-Identifier: GPL-2.0-only */

#include "../build/build_cfg.h"

#include "boot_storage.h"
#include "adt.h"
#include "boot_options.h"
#include "boot_spec.h"
#include "heapblock.h"
#include "iodev.h"
#include "kboot.h"
#include "malloc.h"
#include "nvme.h"
#include "payload.h"
#include "secboot.h"
#include "sep_csr.h"
#include "string.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"
#include "tinf/tinf.h"

#define IMAGE_CAP   (512 * SZ_1M)
#define IMAGE_ALIGN (2 * SZ_1M)

#ifdef CHAINLOADING
int rust_load_image(const char *spec, void **image, size_t *size, bool *proxy_request, char *trial,
                    size_t trial_capacity);
int rust_take_boot_trial(const char *uuid, char *buf, size_t capacity);
int rust_dump_esp_log(const char *uuid, const void *data, size_t len);
void rust_free_image(void *image, size_t size);

static int boot_image_header(const void *data, size_t file_size, u64 *text_offset, u64 *image_size)
{
    if (file_size < sizeof(struct kernel_header))
        return -1;
    const struct kernel_header *header = data;
    if (header->magic != 0x644d5241 || (header->flags & 1) || header->text_offset >= IMAGE_ALIGN ||
        (header->text_offset & (SZ_4K - 1)) || header->image_size < file_size ||
        header->image_size > IMAGE_CAP)
        return -1;
    if (header->image_size > UINT64_MAX - header->text_offset)
        return -1;
    *text_offset = header->text_offset;
    *image_size = header->image_size;
    return 0;
}

static int boot_ram_end(u64 *end)
{
    if (!cur_boot_args.mem_size || cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
        return -1;
    *end = cur_boot_args.phys_base + cur_boot_args.mem_size;
    return 0;
}

static struct kernel_header *boot_prepare_image(const void *data, size_t file_size)
{
    u64 ram_end, text_offset, image_size;
    if (boot_ram_end(&ram_end))
        return NULL;

    bool compressed =
        file_size >= 18 && ((const u8 *)data)[0] == 0x1f && ((const u8 *)data)[1] == 0x8b;
    if (compressed) {
        printf("boot: inflating Image.gz (%lu bytes)\n", file_size);
        u64 dest = (u64)heapblock_alloc_aligned(0, IMAGE_ALIGN);
        if (dest >= ram_end)
            return NULL;
        u64 cap = min((u64)IMAGE_CAP, ram_end - dest);
        u32 expected_size;
        memcpy(&expected_size, (const u8 *)data + file_size - 4, sizeof(expected_size));
        if (!expected_size || expected_size > cap)
            return NULL;
        unsigned int source_len = file_size;
        unsigned int dest_len = cap;
        if (tinf_gzip_uncompress((void *)dest, &dest_len, data, &source_len) != TINF_OK ||
            source_len != file_size || dest_len != expected_size ||
            boot_image_header((void *)dest, dest_len, &text_offset, &image_size))
            return NULL;
        u64 span = text_offset + image_size;
        if (span > ram_end - dest || heapblock_alloc_aligned(span, IMAGE_ALIGN) != (void *)dest)
            return NULL;
        memmove((void *)(dest + text_offset), (void *)dest, dest_len);
        memset((void *)(dest + text_offset + dest_len), 0, image_size - dest_len);
        return (struct kernel_header *)(dest + text_offset);
    }

    if (boot_image_header(data, file_size, &text_offset, &image_size))
        return NULL;
    u64 span = text_offset + image_size;
    u64 dest = ALIGN_UP(heapblock_high_water(), IMAGE_ALIGN);
    if (dest >= ram_end || span > ram_end - dest)
        return NULL;
    void *block = heapblock_alloc_aligned(span, IMAGE_ALIGN);
    memset(block, 0, span);
    memcpy((u8 *)block + text_offset, data, file_size);
    return (struct kernel_header *)((u8 *)block + text_offset);
}

static int boot_check_dtb(const void *data, size_t size)
{
    if (size > UINT32_MAX || fdt_check_full(data, size) || (size_t)fdt_totalsize(data) != size)
        return -1;

    u32 target_len;
    const char *target = adt_getprop(adt, 0, "target-type", &target_len);
    if (!target || !target_len || target_len > 200)
        return -1;
    char compat[256] = "apple,";
    size_t i = 0;
    while (i < target_len && target[i]) {
        compat[6 + i] = tolower(target[i]);
        i++;
    }
    if (i == target_len)
        return -1;
    compat[6 + i] = 0;
    return fdt_node_check_compatible(data, 0, compat);
}
#endif

#ifdef CHAINLOADING
/*
 * Hand Linux the n initramfs pieces in files[] as one initrd, each piece on a 4-byte boundary
 * (boot_initrd_layout()). One piece goes as loaded. More are copied into one buffer sized from
 * them, each freed as soon as it is copied. Returns 0 with *initrd and *size set; the pieces are
 * then all freed (one piece becomes the initrd itself).
 */
static int boot_storage_join_initrd(void **files, size_t *sizes, size_t n, void **initrd,
                                    size_t *size)
{
    size_t offsets[BOOT_INITRD_MAX], total;

    if (n == 1) {
        *initrd = files[0];
        *size = sizes[0];
        files[0] = NULL;
        return 0;
    }
    if (boot_initrd_layout(sizes, n, offsets, &total)) {
        printf("boot: the %lu initramfs pieces do not fit in memory together\n", n);
        return -1;
    }
    void *joined = malloc(total);
    if (!joined) {
        printf("boot: no room for one %lu-byte initrd of %lu pieces\n", total, n);
        return -1;
    }
    for (size_t i = 0; i < n; i++) {
        boot_initrd_place(joined, total, i, files[i], sizes[i], offsets, n);
        rust_free_image(files[i], sizes[i]);
        files[i] = NULL;
    }
    printf("boot: joined %lu initramfs pieces into one %lu-byte initrd\n", n, total);
    *initrd = joined;
    *size = total;
    return 0;
}

/*
 * Load and check the files spec names from the partition uuid; on success the kernel is prepared
 * and *kernel and *fdt are set. Each refusal says why. A trial's files may still be refused for
 * the configured ones, so only those start the SEP while the rest loads.
 */
static int boot_storage_files(const char *uuid, const struct boot_spec *spec, bool trial,
                              struct kernel_header **kernel, void **fdt)
{
    size_t count = 2 + spec->initrds;
    const char *names[2 + BOOT_INITRD_MAX] = {spec->kernel, spec->dtb};
    size_t cap = strlen(uuid) + 2 * BOOT_SPEC_MAX + 2;
    char *file_spec = malloc(cap);
    void *files[2 + BOOT_INITRD_MAX] = {0};
    size_t sizes[2 + BOOT_INITRD_MAX] = {0};
    void *initrd = NULL;
    size_t initrd_size = 0;
    bool dtb_ok = false;
    int ret = -1;

    for (size_t i = 0; i < spec->initrds; i++)
        names[2 + i] = spec->initrd[i];
    if (!file_spec)
        return -1;
    for (size_t n = 0; n < count; n++) {
        /* The dtb first: it says whether this kernel takes the SEP over from us. */
        size_t i = n < 2 ? 1 - n : n;
        const char *what = i == 0 ? "kernel" : i == 1 ? "dtb" : "initramfs";
        int len = snprintf(file_spec, cap, "%s;%s", uuid, names[i]);
        if (len < 0 || (size_t)len >= cap) {
            printf("boot: %s name %s is too long\n", what, names[i]);
            goto out;
        }
        if (rust_load_image(file_spec, &files[i], &sizes[i], NULL, NULL, 0) || !files[i]) {
            printf("boot: could not read the %s %s\n", what, names[i]);
            goto out;
        }
        if (!sizes[i]) {
            printf("boot: the %s %s is empty\n", what, names[i]);
            goto out;
        }
        if (i != 1 || boot_check_dtb(files[1], sizes[1]))
            continue;
        dtb_ok = true;
        /* ESP files carry no signature: an enforcing stage does not boot them. */
        if (!secboot_allow_unverified("an ESP boot= kernel"))
            goto out;
#ifdef ESP_STAGE2
        if (!trial)
            sep_csr_stage2_start(files[1], payload_esp());
#endif
    }

    if (!dtb_ok) {
        printf("boot: dtb %s is not a valid devicetree for this machine's target-type\n", names[1]);
        goto out;
    }
    secboot_measure("esp-kernel", files[0], sizes[0], SECBOOT_UNSIGNED);
    secboot_measure("esp-dtb", files[1], sizes[1], SECBOOT_UNSIGNED);
    for (size_t i = 2; i < count; i++) {
        const char *bad = boot_initrd_check(files[i], sizes[i]);
        if (bad) {
            printf("boot: initramfs %s is %s\n", names[i], bad);
            goto out;
        }
    }
    if (spec->initrds &&
        boot_storage_join_initrd(&files[2], &sizes[2], spec->initrds, &initrd, &initrd_size))
        goto out;
    /* What Linux gets: one piece as before, or the joined initrd. */
    if (initrd)
        secboot_measure("esp-initramfs", initrd, initrd_size, SECBOOT_UNSIGNED);

    struct kernel_header *prepared = boot_prepare_image(files[0], sizes[0]);
    if (!prepared) {
        printf("boot: kernel %s is not an arm64 Image or Image.gz that fits in RAM\n", names[0]);
        goto out;
    }
    kboot_set_initrd(initrd, initrd_size);
    *kernel = prepared;
    *fdt = files[1];
    files[1] = initrd = NULL;
    printf("boot: ESP image and DTB validated%s\n",
           spec->initrds ? " with initramfs" : " without initramfs");
    ret = 0;

out:
    for (size_t i = 0; i < count; i++)
        rust_free_image(files[i], sizes[i]);
    if (initrd) {
        if (spec->initrds == 1)
            rust_free_image(initrd, initrd_size);
        else
            free(initrd);
    }
    free(file_spec);
#ifdef ESP_STAGE2
    sep_csr_stage2_wait();
#else
    UNUSED(trial);
#endif
    return ret;
}

/*
 * aura-try for boot=: an armed marker at the ESP root naming "<kernel>;<dtb>;<initramfs>[;...]"
 * boots those files once instead of the configured ones (trial.rs). The marker is spent before they
 * are read, so if the trial never comes up, the next boot takes the configured files again.
 * Once the trial files validate, enable trial mode and arm the trial watchdog (wdt.c) so the
 * hand-off keeps it running into the next stage instead of disarming the boot watchdog, and record
 * the trial line in chosen/aurora,trial and its ESP in chosen/asahi,efi-system-partition.
 */
static bool boot_storage_trial(const char *uuid, struct kernel_header **kernel, void **fdt)
{
    if (aura_trial_enabled())
        return false;
    /* The line as taken, then a copy split into its names. */
    char *trial = malloc(2 * (BOOT_SPEC_MAX + 1));
    struct boot_spec spec;
    char why[BOOT_SPEC_WHY_MAX];
    if (!trial || rust_take_boot_trial(uuid, trial, BOOT_SPEC_MAX + 1))
        goto none;
    if (boot_spec_split(strcpy(trial + BOOT_SPEC_MAX + 1, trial), false, &spec, why, sizeof(why))) {
        printf("boot: aura-try line %s refused: %s; booting the configured files\n", trial, why);
        goto none;
    }
    printf("boot: aura-try: booting %s once\n", trial);
    if (boot_storage_files(uuid, &spec, true, kernel, fdt)) {
        printf("boot: aura-try files failed; booting the configured files\n");
        goto none;
    }
    if (kboot_set_chosen("aurora,trial", trial) < 0)
        printf("boot: could not record the trial in chosen\n");
    if (kboot_set_chosen("asahi,efi-system-partition", uuid) < 0)
        printf("boot: could not record the trial ESP in chosen\n");
    boot_options_set_trial(true);
    if (wdt_arm_trial())
        printf("WDT: could not arm the trial watchdog\n");
    free(trial);
    return true;

none:
    free(trial);
    return false;
}

static char esp_log_uuid[48];
static bool esp_log_in_progress;
#endif

void boot_storage_clear_esp_log(void)
{
#ifdef CHAINLOADING
    esp_log_uuid[0] = '\0';
#endif
}

void boot_storage_log_checkpoint(const char *tag)
{
#ifdef CHAINLOADING
    if (!esp_log_uuid[0] || esp_log_in_progress)
        return;
    esp_log_in_progress = true;
    printf("boot-log: %s\n", tag ? tag : "checkpoint");
    const size_t cap = 8192;
    char *buf = malloc(cap);
    if (buf) {
        size_t len = iodev_console_snapshot(buf, cap);
        if (len > 0)
            rust_dump_esp_log(esp_log_uuid, buf, len);
        free(buf);
    }
    esp_log_in_progress = false;
#else
    UNUSED(tag);
#endif
}

#ifdef ESP_STAGE2
void boot_storage_log_payload_rejection(const char *uuid)
{
    if (strlen(uuid) != 36 || !nvme_init())
        return;

    strcpy(esp_log_uuid, uuid);
    boot_storage_log_checkpoint("embedded_payload_rejected");
    boot_storage_clear_esp_log();
    nvme_shutdown();
}
#endif

int boot_storage_load(const char *spec, struct kernel_header **kernel, void **fdt)
{
#ifndef CHAINLOADING
    UNUSED(spec);
    UNUSED(kernel);
    UNUSED(fdt);
    printf("boot: internal storage is not supported in this build\n");
    return -1;
#else
    if (!spec || !kernel || !fdt)
        return -1;
    size_t spec_len = strnlen(spec, BOOT_SPEC_MAX + 1);
    if (!spec_len || spec_len > BOOT_SPEC_MAX) {
        if (spec_len)
            printf("boot: boot= is longer than %d bytes; not booting from storage\n",
                   BOOT_SPEC_MAX);
        else
            printf("boot: boot= is empty; not booting from storage\n");
        return -1;
    }

    char *fields = malloc(spec_len + 1);
    if (!fields)
        return -1;
    memcpy(fields, spec, spec_len + 1);
    struct boot_spec parsed;
    char why[BOOT_SPEC_WHY_MAX];
    if (boot_spec_split(fields, true, &parsed, why, sizeof(why))) {
        printf("boot: boot=%s refused: %s\n", spec, why);
        goto fail_specs;
    }

    /* EFI payloads such as U-Boot let the selected OS supply its initramfs ("-"). */
    if (!nvme_init()) {
        printf("boot: NVMe did not start; not booting from storage\n");
        goto fail_specs;
    }
    if (strlen(parsed.uuid) < sizeof(esp_log_uuid))
        strcpy(esp_log_uuid, parsed.uuid);
    if (!boot_storage_trial(parsed.uuid, kernel, fdt) &&
        boot_storage_files(parsed.uuid, &parsed, false, kernel, fdt))
        goto fail;
    free(fields);
    return 0;

fail:
    printf("boot: internal storage load failed; returning to proxy\n");
    boot_storage_log_checkpoint("boot_storage_failed");
    boot_storage_clear_esp_log();
    nvme_shutdown();
fail_specs:
    boot_storage_clear_esp_log();
    free(fields);
    return -1;
#endif
}
