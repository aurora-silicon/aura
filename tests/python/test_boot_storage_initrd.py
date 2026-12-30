# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the production ESP loader with and without an OS initramfs, with several initramfs
pieces, its aura-try trial, and the SEP that an ESP Stage 2 attaches while the files load."""

from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize("flags", [[], ["-DESP_STAGE2"]], ids=["plain", "esp-stage2"])
def test_optional_initramfs(tmp_path, flags):
    source = (Path(__file__).resolve().parents[2] / "src/boot_storage.c").read_text()
    # The files loader and the trial sit in their own #ifdef CHAINLOADING block.
    loader = "#ifdef CHAINLOADING\n" + source[source.index("static int boot_storage_join_initrd("):]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint64_t u64;
#define CHAINLOADING 1
#define SZ_1M (1 << 20)
#define DIRECT_DTB_MAX (2 * SZ_1M)
#define DIRECT_FILE_MAX (256 * SZ_1M)
#define DIRECT_HEAP_SLACK (4 * SZ_1M)
#define T8140 0x8140
#define UNUSED(x) (void)(x)
#include "boot_spec.c"
struct kernel_header { u64 text_offset, image_size; };
static struct kernel_header image;
static char tree, trial_tree, archive[] = "070701", fw[] = "070701fw";
static int loaded, shutdowns, trial_wdt_arms;
static bool invalid_initrd, missing_initrd, trial_enabled, trial_wdt_fail;
static const char *armed, *chosen, *chosen_esp;
static char chosen_value[BOOT_SPEC_MAX + 1], chosen_esp_value[64];
static void *initrd;
static size_t initrd_size;
/* What happened, in order, since NVMe was last asked for. */
static char trace[512];
static void note(const char *what) { strcat(strcat(trace, trace[0] ? " " : ""), what); }
static bool nvme_init(void) { trace[0] = 0; return true; }
static bool nvme_shutdown(void) { shutdowns++; note("nvme-off"); return true; }
static int rust_load_image(const char *spec, void **data, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    assert(!proxy_request && !trial && !trial_capacity);
    loaded++;
    note(spec + strlen("esp;"));
    if (!strcmp(spec, "esp;image")) { *data = &image; *size = sizeof(image); }
    else if (!strcmp(spec, "esp;dtb")) { *data = &tree; *size = 1; }
    else if (!strcmp(spec, "esp;trial-dtb")) { *data = &trial_tree; *size = 1; }
    else if (!strcmp(spec, "esp;bad-dtb")) { *data = archive; *size = 1; }
    else if (!strcmp(spec, "esp;bad-initrd")) { *data = archive; *size = 1; }
    else if (!strcmp(spec, "esp;fw")) { *data = fw; *size = sizeof(fw); }
    else if (!strcmp(spec, "esp;initrd") && !missing_initrd) {
        *data = archive; *size = invalid_initrd ? 1 : sizeof(archive);
    } else return -1;
    return 0;
}
static void rust_free_image(void *data, size_t size) { (void)data; (void)size; }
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
/* secboot.c: ESP files are only measured, or refused by an enforcing stage */
enum secboot_verdict { SECBOOT_UNSIGNED = 5 };
static bool enforcing;
static bool secboot_refuses_unverified(void) { return enforcing; }
static bool secboot_allow_unverified(const char *what) { (void)what; return !enforcing; }
static int rust_direct_prepare(const char *uuid, const char *skip_path, const char *once_path,
                               char *once_buf, size_t once_capacity)
{
    (void)uuid; (void)skip_path; (void)once_path; (void)once_buf; (void)once_capacity;
    return -1;
}
static void secboot_measure(const char *c, const void *d, size_t s, enum secboot_verdict v)
{
    (void)d; (void)s; (void)v;
    note(c);
}
static int fdt_path_offset(const void *fdt, const char *path)
{ (void)fdt; (void)path; return 0; }
static bool ctxr_exec_max_kernel_span(u64 *span) { *span = UINT64_MAX; return true; }
static bool payload_chosen_fits(size_t extra) { (void)extra; return true; }
static u64 heapblock_high_water(void) { return 0; }
static int boot_ram_end(u64 *end) { *end = 1 << 30; return 0; }
/* direct_boot= only */
static int rust_load_file(const char *spec, size_t max_size, void **data, size_t *size)
{ (void)spec; (void)max_size; (void)data; (void)size; return -1; }
#ifdef ESP_STAGE2
static bool happened(const char *want)
{
    if (strcmp(trace, want))
        printf("want: %s\n got: %s\n", want, trace);
    return !strcmp(trace, want);
}
static const char *payload_esp(void) { return "stage1-esp"; }
static bool sep_running;
static void sep_csr_stage2_start(const void *fdt, const char *esp)
{
    assert(fdt == &tree && !strcmp(esp, "stage1-esp") && !sep_running);
    sep_running = true;
    note("SEP:");
}
static void sep_csr_stage2_wait(void)
{
    if (sep_running)
        note(":SEP");
    sep_running = false;
}
#endif
static int boot_check_dtb(const void *data, size_t size)
{ return (data == &tree || data == &trial_tree) && size == 1 ? 0 : -1; }
static struct kernel_header *boot_prepare_image(const void *data, size_t size, u64 max_span)
{ assert(max_span == UINT64_MAX); return data == &image && size == sizeof(image) ? &image : NULL; }
static void kboot_set_initrd(void *data, size_t size)
{ initrd = data; initrd_size = size; }
static bool aura_trial_enabled(void) { return trial_enabled; }
static void boot_options_set_trial(bool trial) { trial_enabled = trial; }
static int wdt_arm_trial(void) { trial_wdt_arms++; return trial_wdt_fail ? -1 : 0; }
/* An armed marker is spent when taken, as trial.rs does on disk. */
static int rust_take_boot_trial(const char *uuid, char *buf, size_t capacity)
{
    assert(!strcmp(uuid, "esp") && capacity == BOOT_SPEC_MAX + 1);
    if (!armed)
        return -1;
    strcpy(buf, armed);
    armed = NULL;
    return 0;
}
/* Copies the value, as the FDT property does: the caller frees its buffer. */
static int kboot_set_chosen(const char *name, const char *value)
{
    if (!strcmp(name, "aurora,trial")) {
        assert(strlen(value) < sizeof(chosen_value));
        chosen = strcpy(chosen_value, value);
        return 0;
    }
    if (!strcmp(name, "asahi,efi-system-partition")) {
        assert(strlen(value) < sizeof(chosen_esp_value));
        chosen_esp = strcpy(chosen_esp_value, value);
        return 0;
    }
    assert(0 && "unexpected chosen property");
    return -1;
}
''' + loader + r'''
int main(void)
{
    struct kernel_header *kernel = NULL;
    void *dtb = NULL;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
    assert(loaded == 3 && kernel == &image && dtb == &tree);
    assert(initrd == archive && initrd_size == sizeof(archive));

    /* An EFI payload must not inherit even the previous valid initramfs. */
    loaded = 0;
    assert(boot_storage_load("esp;image;dtb;-", &kernel, &dtb) == 0);
    assert(loaded == 2 && initrd == NULL && initrd_size == 0);
    assert(shutdowns == 0);

    /* Only the explicit dash omits the file; bad/missing files still fail. */
    invalid_initrd = true;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == -1);
    invalid_initrd = false;
    missing_initrd = true;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == -1);
    assert(shutdowns == 2);
    loaded = 0;
    assert(boot_storage_load("esp;image;dtb;", &kernel, &dtb) == -1);
    assert(boot_storage_load("esp;image;dtb;-;extra", &kernel, &dtb) == -1);
    assert(boot_storage_load("esp;image;dtb;initrd;-", &kernel, &dtb) == -1);
    assert(loaded == 0);

    /* More pieces join into one initrd, each on a 4-byte boundary: the 7-byte first piece is
     * padded with one zero. */
    missing_initrd = false;
    assert(boot_storage_load("esp;image;dtb;initrd;fw", &kernel, &dtb) == 0);
    assert(loaded == 4 && kernel == &image && dtb == &tree);
    assert(initrd != archive && initrd_size == 8 + sizeof(fw));
    assert(!memcmp(initrd, archive, sizeof(archive)) && ((char *)initrd)[7] == 0);
    assert(!memcmp((char *)initrd + 8, fw, sizeof(fw)));
    free(initrd);
    /* A bad later piece fails the boot like a bad first one. */
    assert(boot_storage_load("esp;image;dtb;initrd;bad-initrd", &kernel, &dtb) == -1);
    assert(shutdowns == 3);
    loaded = 0;

    /* A trial boots its files once, enables trial mode, arms the trial WDT, and records chosen. */
    assert(!trial_enabled && trial_wdt_arms == 0 && !chosen_esp);
    armed = "image;trial-dtb;initrd";
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
    assert(loaded == 3 && dtb == &trial_tree && initrd == archive);
    assert(chosen && !strcmp(chosen, "image;trial-dtb;initrd") && !armed);
    assert(chosen_esp && !strcmp(chosen_esp, "esp"));
    assert(trial_enabled && trial_wdt_arms == 1);

    /* When already in a trial (e.g. Stage 1 took aura-try), boot_storage_trial() leaves it alone. */
    loaded = 0;
    armed = "image;trial-dtb;initrd";
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
    assert(loaded == 3 && dtb == &tree && armed && trial_wdt_arms == 1);
    trial_enabled = false;
    trial_wdt_arms = 0;
    armed = NULL;

    /* Trial files get the configured files' DTB and initramfs checks; failing one, the
     * configured files boot in the same boot without enabling trial mode or arming the trial WDT. */
    const char *bad[] = { "image;bad-dtb;initrd", "image;trial-dtb;bad-initrd" };
    for (size_t i = 0; i < 2; i++) {
        loaded = 0;
        chosen = chosen_esp = NULL;
        armed = bad[i];
        assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
        assert(loaded == 6 && dtb == &tree && !chosen && !chosen_esp && !armed);
        assert(!trial_enabled && trial_wdt_arms == 0);
    }

    /* A trial line without three names is left alone. */
    loaded = 0;
    chosen = chosen_esp = NULL;
    armed = "image;trial-dtb";
    assert(boot_storage_load("esp;image;dtb;-", &kernel, &dtb) == 0);
    assert(loaded == 2 && dtb == &tree && !chosen && !chosen_esp);
    assert(!trial_enabled && trial_wdt_arms == 0);

    /* A trial may carry more pieces too, and still enables trial mode even if WDT arming fails. */
    loaded = 0;
    trial_wdt_fail = true;
    armed = "image;trial-dtb;initrd;fw";
    assert(boot_storage_load("esp;image;dtb;-", &kernel, &dtb) == 0);
    assert(loaded == 4 && dtb == &trial_tree && initrd_size == 8 + sizeof(fw));
    assert(!strcmp(chosen, "image;trial-dtb;initrd;fw"));
    assert(chosen_esp && !strcmp(chosen_esp, "esp"));
    assert(trial_enabled && trial_wdt_arms == 1);
    free(initrd);
    assert(shutdowns == 3);

#ifdef ESP_STAGE2
    /* The SEP attaches while everything after the dtb loads, and is joined before NVMe goes off
     * or another CPU is needed. The measurements keep their order. */
    trial_enabled = false;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
    assert(happened("dtb SEP: image initrd esp-kernel esp-dtb esp-initramfs :SEP"));
    missing_initrd = true;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == -1);
    assert(happened("dtb SEP: image initrd :SEP nvme-off"));
    missing_initrd = false;
    /* Not for a tree that does not fit this Mac, nor for a stage that will refuse the files. */
    assert(boot_storage_load("esp;image;bad-dtb;initrd", &kernel, &dtb) == -1);
    assert(happened("bad-dtb image initrd nvme-off"));
    enforcing = true;
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == -1);
    assert(happened("dtb nvme-off"));
    enforcing = false;
    /* A trial's tree may still give way to the configured one, so the SEP waits for that. */
    armed = "image;trial-dtb;initrd";
    assert(boot_storage_load("esp;image;dtb;initrd", &kernel, &dtb) == 0);
    assert(happened("trial-dtb image initrd esp-kernel esp-dtb esp-initramfs"));
    trial_enabled = false;
    armed = "image;trial-dtb;bad-initrd";
    assert(boot_storage_load("esp;image;dtb;-", &kernel, &dtb) == 0);
    assert(happened("trial-dtb image bad-initrd esp-kernel esp-dtb dtb SEP: image esp-kernel esp-dtb "
                    ":SEP"));
#endif
    return 0;
}
'''
    binary = tmp_path / "boot-storage-initrd"
    src = Path(__file__).resolve().parents[2] / "src"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-DBOOT_SPEC_HOST", *flags,
                    f"-I{src}", "-x", "c", "-", "-o", str(binary)],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_rust_boot_trial_parser_matches_boot_spec_sentinel(tmp_path):
    source = (Path(__file__).resolve().parents[2] / "rust/src/chainload.rs").read_text()
    path_start = source.index("fn valid_fat_path(")
    path_end = source.index("#[cfg(test)]", path_start)
    trial_start = source.index("fn valid_boot_trial(")
    trial_end = source.index("\n}\n", trial_start) + 3
    harness = source[path_start:path_end] + source[trial_start:trial_end] + r'''
fn main() {
    for good in [
        "Image;x.dtb;-",
        "Image;x.dtb;initrd",
        "Image;x.dtb;initrd;fw.cpio",
        "Image;x.dtb;a;b;c;d;e;f;g;h",
    ] {
        assert!(valid_boot_trial(good), "rejected {good:?}");
    }
    for bad in [
        "Image;x.dtb",
        "Image;x.dtb;",
        "Image;x.dtb;-;fw.cpio",
        "Image;x.dtb;initrd;-",
        "Image;x.dtb;initrd;-;fw.cpio",
        "Image;x.dtb;a;b;c;d;e;f;g;h;i",
    ] {
        assert!(!valid_boot_trial(bad), "accepted {bad:?}");
    }
}
'''
    binary = tmp_path / "rust-boot-trial"
    subprocess.run(["rustc", "--edition=2021", "-Dwarnings", "-o", str(binary), "-"],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)
