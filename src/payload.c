/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"
#include "../build/build_tag.h"

#include "payload.h"
#include "adt.h"
#include "assert.h"
#include "boot_options.h"
#include "chainload.h"
#include "display.h"
#include "firmware.h"
#include "heapblock.h"
#include "nvme.h"
#include "secboot.h"
#include "smp.h"
#ifdef SPTM_VIRT_ESP
#include "sptm_virt.h"
#endif
#include "stage1_config.h"
#include "string.h"
#include "utils.h"

#ifndef STAGE1
#include "boot_storage.h"
#ifdef ESP_STAGE2
#include "bringup_t8152.h"
#endif
#include "cpufreq.h"
#include "kboot.h"
#include "mitigations.h"
#include "payload_profile.h"

#include "libfdt/libfdt.h"
#include "minilzlib/minlzma.h"
#include "tinf/tinf.h"
#endif

// Kernels must be 2MB aligned
#define KERNEL_ALIGN (2 << 20)

#ifndef STAGE1
static const u8 gz_magic[] = {0x1f, 0x8b};
static const u8 xz_magic[] = {0xfd, '7', 'z', 'X', 'Z', 0x00};
static const u8 fdt_magic[] = {0xd0, 0x0d, 0xfe, 0xed};
static const u8 kernel_magic[] = {'A', 'R', 'M', 0x64};   // at 0x38
static const u8 cpio_magic[] = {'0', '7', '0', '7', '0'}; // '1' or '2' next
#endif
static const u8 img4_magic[] = {0x16, 0x04, 'I', 'M', 'G', '4'}; // IA5String 'IMG4'
/*
 * A Mach-O boot object (tools/macho_boot_object.py) has its __PRELINK_INFO plist right after the
 * raw image, where iBoot loads it. No payload or config line starts this way.
 */
static const u8 prelink_info_magic[] = {'<', '?', 'x', 'm', 'l', ' '};
/*
 * aura's own payload records start "aura_". Payloads made for the bootloader aura replaced
 * start "m1n1_" instead; both are accepted so existing installs and payload builders keep
 * working. The two prefixes are the same length, so the record layout is unchanged.
 */
#define PAYLOAD_PREFIX_LEN 5
static const u8 payload_prefix[PAYLOAD_PREFIX_LEN] = {'a', 'u', 'r', 'a', '_'};
static const u8 legacy_payload_prefix[PAYLOAD_PREFIX_LEN] = {'m', '1', 'n', '1', '_'};
static const u8 sig_magic[] = {'s', 'i', 'g'};
static const u8 initramfs_magic[] = {'i', 'n', 'i', 't', 'r', 'a', 'm', 'f', 's'};
// followed by size as little endian uint32_t
static const u8 empty[] = {0, 0, 0, 0};

// custom logo is RGBA with 256x256 retina logo followed by half resolution
static const u8 custom_logo_magic[] = {'l', 'o', 'g', 'o', '_', '2', '5', '6', '1', '2', '8'};
#define CUSTOM_LOGO_SIZE (4 * ((256 * 256) + (128 * 128)))

#ifndef STAGE1
static char expect_compatible[256];
static struct kernel_header *kernel = NULL;
static void *fdt = NULL;
static int fdt_rank;
static enum secboot_verdict fdt_verdict = SECBOOT_MEASURED;
static enum secboot_verdict kernel_verdict = SECBOOT_MEASURED;
static enum secboot_verdict stream_verdict = SECBOOT_MEASURED;
static unsigned int decompress_depth = 0;
static char *boot_spec = NULL;
static char *direct_boot_spec = NULL;
#endif
static char *chainload_spec = NULL;
#ifdef SPTM_VIRT_ESP
static char *macos_spec = NULL; /* macos=: boot macOS under SPTM-virt from the ESP */
#endif
static bool payload_scanned = false;
#ifndef STAGE1
static bool payload_end_reached = false;
static bool payload_target_ready = false;
#endif
#ifndef ESP_STAGE2
static bool stage1_config_applied = false;
static char stage1_esp_chosen[96];
#endif

static void *load_one_payload(void *start, size_t size);
static void payload_scan_stopped(void);
#ifndef STAGE1
static void *payload_start(void);
#endif

bool stage1_chained;
#ifdef DEBUGUSB_PROXY
bool stage1_window_passed;
#endif

/* Length of the "aura_<tag>" (or legacy "m1n1_<tag>") record header at p, or 0. */
static size_t payload_record(const u8 *p, const u8 *tag, size_t tag_len)
{
    if (memcmp(p, payload_prefix, PAYLOAD_PREFIX_LEN) &&
        memcmp(p, legacy_payload_prefix, PAYLOAD_PREFIX_LEN))
        return 0;
    if (memcmp(p + PAYLOAD_PREFIX_LEN, tag, tag_len))
        return 0;
    return PAYLOAD_PREFIX_LEN + tag_len;
}

#ifndef STAGE1
static enum secboot_verdict payload_source_verdict(const void *p, size_t len)
{
    if (decompress_depth)
        return stream_verdict;
    return secboot_payload_verdict(p, len);
}

static void finalize_uncompression(void *dest, size_t dest_len, enum secboot_verdict verdict)
{
    // Actually reserve the space. malloc is safe after this, but...
    assert(dest == heapblock_alloc_aligned(dest_len, KERNEL_ALIGN));

    enum secboot_verdict prev_verdict = stream_verdict;
    stream_verdict = verdict;
    decompress_depth++;

    void *end = ((u8 *)dest) + dest_len;
    void *next = load_one_payload(dest, dest_len);
    assert(!next || next >= dest);

    decompress_depth--;
    stream_verdict = prev_verdict;

    // If the payload needs padding, we need to reserve more, so it better have not used
    // malloc either.
    if (next > end) {
        // Explicitly *un*aligned or it'll fail this assert, since 64b alignment is the default
        assert(end == heapblock_alloc_aligned((u8 *)next - (u8 *)end, 1));
    }
}

/* True when scanning an unbounded inline stream (avail == 0) or when avail >= need bytes. */
static bool payload_has_bytes(size_t avail, size_t need)
{
    return !avail || avail >= need;
}

static void *decompress_gz(void *p, size_t size)
{
    if (size > UINT32_MAX) {
        printf("Compressed payload too large (0x%lx bytes)\n", (unsigned long)size);
        return NULL;
    }

    unsigned int source_len = size, dest_len = 1 << 30; // 1 GiB should be enough hopefully

    // Start at the end of the heap area, no allocation yet. The following code must not use
    // malloc or heapblock, until finalize_uncompression is called.
    void *dest = heapblock_alloc_aligned(0, KERNEL_ALIGN);

    printf("Uncompressing... ");
    int ret = tinf_gzip_uncompress(dest, &dest_len, p, &source_len);

    if (ret != TINF_OK) {
        printf("Error %d\n", ret);
        return NULL;
    }

    printf("%d bytes uncompressed to %d bytes\n", source_len, dest_len);

    finalize_uncompression(dest, dest_len, payload_source_verdict(p, source_len));

    return ((u8 *)p) + source_len;
}

static void *decompress_xz(void *p, size_t size)
{
    if (size > UINT32_MAX) {
        printf("Compressed payload too large (0x%lx bytes)\n", (unsigned long)size);
        return NULL;
    }

    uint32_t source_len = size, dest_len = 1 << 30; // 1 GiB should be enough hopefully

    // Start at the end of the heap area, no allocation yet. The following code must not use
    // malloc or heapblock, until finalize_uncompression is called.
    void *dest = heapblock_alloc_aligned(0, KERNEL_ALIGN);

    printf("Uncompressing... ");
    int ret = XzDecode(p, &source_len, dest, &dest_len);

    if (!ret) {
        printf("XZ decode failed\n");
        return NULL;
    }

    printf("%d bytes uncompressed to %d bytes\n", source_len, dest_len);

    finalize_uncompression(dest, dest_len, payload_source_verdict(p, source_len));

    return ((u8 *)p) + source_len;
}

static void *load_fdt(void *p, size_t size)
{
    /*
     * The tree comes from the payload. libfdt's read and open functions only probe the magic and
     * version and leave the block offsets and sizes to fdt_check_header(); where the payload
     * gives the tree's size, the header must agree with it too. An inline tree that fails ends
     * the scan: nothing says where whatever follows it starts.
     */
    if ((size && size < sizeof(struct fdt_header)) || fdt_check_header(p) ||
        (size && size != fdt_totalsize(p))) {
        printf("Ignoring an invalid devicetree at %p\n", p);
        if (!size)
            payload_scan_stopped();
        return NULL;
    }

    /* Ranking walks the whole tree; only a tree for this Mac can be chosen, so check that first. */
    if (expect_compatible[0] && fdt_node_check_compatible(p, 0, expect_compatible) == 0) {
#ifdef ESP_STAGE2
        enum fw_version os_fw = firmware_os_components();
        int rank = payload_profile_rank_fw(p, os_fw == V26_6_2, os_fw >= V27_0);
#else
        int rank = payload_profile_rank(p, firmware_os_components() == V26_6_2);
#endif
        if (rank && rank >= fdt_rank) {
            printf("Found a devicetree for %s at %p\n", expect_compatible, p);
            fdt = p;
            fdt_rank = rank;
            fdt_verdict = payload_source_verdict(p, fdt_totalsize(p));
        }
    }
    return ((u8 *)p) + fdt_totalsize(p);
}

static void *load_cpio(void *p, size_t size)
{
    if (!size) {
        // We could handle this, but who uses uncompressed initramfs?
        printf("Uncompressed cpio archives not supported\n");
        return NULL;
    }

#ifdef ESP_STAGE2
    secboot_measure("initramfs", p, size, payload_source_verdict(p, size));
#endif
    kboot_set_initrd(p, size);
    return ((u8 *)p) + size;
}

static size_t kernel_payload_size;

static void *load_kernel(void *p, size_t size)
{
    struct kernel_header *hdr = p;

    if (size && size < sizeof(*hdr)) {
        printf("Ignoring a truncated kernel at %p (size=0x%lx)\n", p, (unsigned long)size);
        return NULL;
    }

    if (hdr->image_size < sizeof(*hdr) || (size && size > hdr->image_size) ||
        hdr->image_size > (u64)(UINTPTR_MAX - (uintptr_t)p)) {
        printf("Ignoring an invalid kernel at %p (size=0x%lx, image_size=0x%lx)\n", p,
               (unsigned long)size, (unsigned long)hdr->image_size);
        if (!size)
            payload_scan_stopped();
        return NULL;
    }

    kernel = hdr;
    kernel_payload_size = size ? size : kernel->image_size;
    kernel_verdict = payload_source_verdict(p, kernel_payload_size);

    // If this is an in-line kernel, it's probably not aligned, so we need to make a copy
    if (((u64)kernel) & (KERNEL_ALIGN - 1)) {
        void *new_addr = heapblock_alloc_aligned(kernel->image_size, KERNEL_ALIGN);
        memcpy(new_addr, kernel, size ? size : kernel->image_size);
        kernel = new_addr;
    }

    /*
     * Kernel blobs unfortunately do not have an accurate file size header, so
     * this will fail for in-line payloads. However, conversely, this is required for
     * compressed payloads, in order to allocate padding that the kernel needs, which will be
     * beyond the end of the compressed data. So if we know the input size, tell the caller
     * about the true image size; otherwise don't.
     */
    if (size) {
        return ((u8 *)p) + kernel->image_size;
    } else {
        payload_end_reached = true;
        return NULL;
    }
}
#endif

#define MAX_VAR_NAME 64
#define MAX_VAR_SIZE 1024

#define IS_VAR(x) !strncmp((char *)*p, x, strlen(x))

#define MAX_CHOSEN_VARS 16
/*
 * Passed after every other line to a chainloaded stage when a config line was lost.
 * LEGACY-ASAHI(2027-02-28): keep the m1n1.config-lost=1 wire spelling during the transition
 * so a new Stage 1 paired with a previous Stage 2 still signals config loss; Stage 2 accepts
 * both aura.config-lost= and m1n1.config-lost=.
 */
#define CONFIG_LOST_VAR "m1n1.config-lost=1"

/* The two extra slots carry CONFIG_LOST_VAR and nvme.sart without reducing the chosen limit. */
#ifdef CHAINLOADING
static size_t chosen_cnt = 1;
static char *chosen[MAX_CHOSEN_VARS + 2] = {
    "chosen.aurora,aura-stage1-version=" BUILD_TAG,
};
#else
static size_t chosen_cnt = 0;
static char *chosen[MAX_CHOSEN_VARS + 2];
#endif

#ifndef STAGE1
#define MAX_MEASURE_VARS 10
#define TAIL_SCAN_MAX    (64 * 1024)
static const char measure_prefix[] = "chosen.aurora,measure-";
static size_t measure_chosen_cnt = 0;
static char *measure_chosen[MAX_MEASURE_VARS];
static bool enable_tso = false;
#endif

/*
 * A config line that cannot be kept or read: a chosen. line past the end of chosen[]; a line of a
 * variable m1n1 knows that has no newline or a name or value too long (the scan stops there), or
 * that a line without '=' took into its name; or a stop at unknown data or an invalid inline
 * devicetree after the kernel or a config line, before config that may follow. A chainloading
 * stage 1 that lost one says so with CONFIG_LOST_VAR. The value the config set before the lost
 * line still stands, an owner's chosen.<switch>=1 against a lost =0 perhaps, so on the Macs with
 * M3 graphics defaults kboot then hands no graphics over (kboot_set_config_lost()). Everything
 * else boots as before.
 */
static bool config_lost = false;
static bool config_seen = false;
static bool config_lost_passed = false;

static const char *const config_names[] = {
    "chosen.",      "chainload=",        "boot=",
    "nvme.sart=",   "display=",          "mitigations=",
    "tso=",         "aura.config-lost=", "m1n1.config-lost=",
    "hib=",         "dcp.afk-live=",
#ifndef STAGE1
    "direct_boot=",
#endif
#ifdef SPTM_VIRT_ESP
    "macos=",
#endif
};

/* The start of a line of a variable m1n1 knows */
#ifdef STAGE1
static bool config_line(const char *s)
{
    for (size_t i = 0; i < ARRAY_SIZE(config_names); i++)
        if (!strncmp(s, config_names[i], strlen(config_names[i])))
            return true;
    return false;
}

/* check_var() cannot read this line: lost if it is one of m1n1's */
static bool config_unreadable(u8 *p)
{
    if (config_line((char *)p))
        config_lost = true;
    return false;
}

static bool check_var(u8 **p)
{
    char *val = memchr(*p, '=', strnlen((char *)*p, MAX_VAR_NAME + 1));
    if (!val)
        return config_unreadable(*p);
    /* A line without '=' took the lines after it into this name */
    for (char *nl = memchr(*p, '\n', val - (char *)*p); nl; nl = memchr(nl + 1, '\n', val - nl - 1))
        if (config_line(nl + 1))
            config_lost = true;

    val++;

    char *end = memchr(val, '\n', strnlen(val, MAX_VAR_SIZE + 1));
    if (!end)
        return config_unreadable(*p);
#else
static bool config_line(const char *s, size_t max_len)
{
    for (size_t i = 0; i < ARRAY_SIZE(config_names); i++) {
        size_t len = strlen(config_names[i]);
        if ((!max_len || max_len >= len) && !strncmp(s, config_names[i], len))
            return true;
    }
    return false;
}

/* check_var() cannot read this line: lost if it is one of m1n1's */
static bool config_unreadable(u8 *p, size_t size)
{
    if (config_line((char *)p, size))
        config_lost = true;
    return false;
}

/*
 * Scan [buf, buf + len) for chosen.aurora,measure- lines swallowed by a malformed earlier line
 * or left past a stopped payload scan. Each match is passed line-bounded to secboot_note_chosen()
 * so an earlier stage's enforce policy can only tighten this stage and cannot be lost silently.
 */
static bool scan_secboot_markers(const u8 *buf, size_t len)
{
    const size_t plen = sizeof(measure_prefix) - 1;
    bool found = false;

    if (len < plen)
        return false;
    for (size_t i = 0; i <= len - plen; i++) {
        if (memcmp(buf + i, measure_prefix, plen))
            continue;
        found = true;
        char line[256];
        size_t n = 0;
        while (n < sizeof(line) - 1 && i + n < len && buf[i + n] && buf[i + n] != '\n') {
            line[n] = (char)buf[i + n];
            n++;
        }
        line[n] = '\0';
        secboot_note_chosen(line);
    }
    return found;
}

/*
 * Bounded byte-by-byte tail scan when load_one_payload() stops on non-sentinel bytes. Stops at
 * the 4th consecutive zero byte (chainload_image() pads at least 4 zero bytes in its zeroed
 * allocation), prelink_info_magic, img4_magic, or TAIL_SCAN_MAX, never reading past the sentinel.
 */
static void payload_scan_tail_for_secboot(const u8 *start)
{
    size_t len = 0;
    size_t zeros = 0;

    while (len < TAIL_SCAN_MAX) {
        u8 b = start[len++];
        if (b == 0) {
            if (++zeros == sizeof(empty)) {
                len -= sizeof(empty);
                break;
            }
        } else {
            zeros = 0;
        }
        if (len >= sizeof(prelink_info_magic) &&
            !memcmp(start + len - sizeof(prelink_info_magic), prelink_info_magic,
                    sizeof(prelink_info_magic))) {
            len -= sizeof(prelink_info_magic);
            break;
        }
        if (len >= 0x05 + sizeof(img4_magic) && start[len - (0x05 + sizeof(img4_magic))] == 0x30 &&
            start[len - (0x05 + sizeof(img4_magic)) + 1] == 0x83 &&
            !memcmp(start + len - sizeof(img4_magic), img4_magic, sizeof(img4_magic))) {
            len -= 0x05 + sizeof(img4_magic);
            break;
        }
    }

    if (len) {
        config_lost = true;
        scan_secboot_markers(start, len);
    }
}

static bool check_var(u8 **p, size_t size)
{
    size_t name_lim = MAX_VAR_NAME + 1;
    if (size && size < name_lim)
        name_lim = size;
    char *val = memchr(*p, '=', strnlen((char *)*p, name_lim));
    if (!val)
        return config_unreadable(*p, size);
    /* A line without '=' took the lines after it into this name */
    for (char *nl = memchr(*p, '\n', val - (char *)*p); nl; nl = memchr(nl + 1, '\n', val - nl - 1))
        if (config_line(nl + 1, size ? size - (size_t)((nl + 1) - (char *)*p) : 0))
            config_lost = true;

    val++;

    size_t val_lim = MAX_VAR_SIZE + 1;
    if (size) {
        size_t rem = size - (size_t)(val - (char *)*p);
        if (rem < val_lim)
            val_lim = rem;
    }
    char *end = memchr(val, '\n', strnlen(val, val_lim));
    if (!end)
        return config_unreadable(*p, size);
#endif

    *end = 0;
#ifndef STAGE1
    if (end > (char *)*p + 1 && scan_secboot_markers(*p + 1, (size_t)(end - (char *)*p) - 1))
        config_lost = true;
#endif
    printf("Found variable %.*s\n", (int)(val - (char *)*p - 1), (char *)*p);

    if (IS_VAR("chosen.")) {
        secboot_note_chosen((char *)*p);
#ifndef STAGE1
        if (IS_VAR(measure_prefix)) {
            size_t name_eq = (size_t)(val - (char *)*p);
            size_t slot = 0;
            while (slot < measure_chosen_cnt && strncmp(measure_chosen[slot], (char *)*p, name_eq))
                slot++;
            if (slot < measure_chosen_cnt) {
                measure_chosen[slot] = (char *)*p;
            } else if (measure_chosen_cnt >= MAX_MEASURE_VARS) {
                printf("Too many measurement chosen vars, ignoring %.*s\n",
                       (int)(val - (char *)*p - 1), (char *)*p);
                config_lost = true;
            } else {
                measure_chosen[measure_chosen_cnt++] = (char *)*p;
            }
        } else
#endif
            if (chosen_cnt >= MAX_CHOSEN_VARS) {
            printf("Too many chosen vars, ignoring %.*s\n", (int)(val - (char *)*p - 1),
                   (char *)*p);
            config_lost = true;
        } else {
            chosen[chosen_cnt++] = (char *)*p;
        }
    } else if (IS_VAR("aura.config-lost=") || IS_VAR("m1n1.config-lost=")) {
        /* Any value: an earlier stage lost a line, and nothing after it can take that back */
        config_lost = true;
    } else if (IS_VAR("chainload=")) {
        chainload_spec = val;
#ifndef STAGE1
    } else if (IS_VAR("boot=")) {
        if (!boot_spec)
            boot_spec = val;
    } else if (IS_VAR("direct_boot=")) {
        if (!direct_boot_spec)
            direct_boot_spec = val;
#endif
#ifdef SPTM_VIRT_ESP
    } else if (IS_VAR("macos=")) {
        if (!macos_spec)
            macos_spec = val;
#endif
    } else if (IS_VAR("nvme.sart=")) {
        /* Started by an earlier aura stage, which has had its host window already. */
        if (nvme_set_sart_var(val))
            stage1_chained = true;
    } else if (IS_VAR("dcp.afk-live=")) {
        /* An earlier aura stage's display, adopted here with its live endpoints. */
        if (!display_set_afk_live(val))
            printf("Payload: malformed dcp.afk-live=%s\n", val);
    } else if (IS_VAR("nvme.adopt=")) {
        /* An older Stage 1 hands its session on running; nvme_init() finds it by itself. */
        stage1_chained = true;
#ifdef DEBUGUSB_PROXY
    } else if (IS_VAR("aura.host-window=")) {
        stage1_window_passed = true;
#endif
    } else if (IS_VAR("display=")) {
        display_configure(val);
    } else if (IS_VAR("display2=")) {
        display_configure_second(val);
#ifndef STAGE1
    } else if (IS_VAR("mitigations=")) {
        mitigations_configure(val);
    } else if (IS_VAR("tso=")) {
        enable_tso = val[0] == '1';
    } else if (IS_VAR("hib=")) {
        bool on = val[0] == '1';

        kboot_request_hibernate_layout(on);
        kboot_request_hibernate_resume_boot(on);
#endif
    } else {
        printf("Unknown variable %.*s\n", (int)(val - (char *)*p - 1), (char *)*p);
    }

    *p = (u8 *)(end + 1);
    config_seen = true;
    return true;
}

#ifndef STAGE1
static void *load_sized_payload(u8 *p, size_t size);
#endif

static void *load_one_payload(void *start, size_t size)
{
    u8 *p = start;
    size_t hdr;

#ifdef STAGE1
    UNUSED(size);
#endif
    if (!start)
        return NULL;

#ifndef STAGE1
    if (payload_has_bytes(size, sizeof gz_magic) && !memcmp(p, gz_magic, sizeof gz_magic)) {
        printf("Found a gzip compressed payload at %p\n", p);
        return decompress_gz(p, size);
    } else if (payload_has_bytes(size, sizeof xz_magic) && !memcmp(p, xz_magic, sizeof xz_magic)) {
        printf("Found an XZ compressed payload at %p\n", p);
        return decompress_xz(p, size);
    } else if (payload_has_bytes(size, sizeof fdt_magic) &&
               !memcmp(p, fdt_magic, sizeof fdt_magic)) {
        return load_fdt(p, size);
    } else if (payload_has_bytes(size, sizeof cpio_magic) &&
               !memcmp(p, cpio_magic, sizeof cpio_magic)) {
        printf("Found a cpio initramfs at %p\n", p);
        return load_cpio(p, size);
    } else if (payload_has_bytes(size, sizeof(struct kernel_header)) &&
               !memcmp(p + 0x38, kernel_magic, sizeof kernel_magic)) {
        printf("Found a kernel at %p\n", p);
        return load_kernel(p, size);
    } else if (size) {
        return load_sized_payload(p, size);
    } else
#endif
        if ((hdr = payload_record(p, sig_magic, sizeof sig_magic))) {
        u32 sig_size;
        memcpy(&sig_size, p + hdr, 4);
#ifndef STAGE1
        if (sig_size < hdr + 4) {
            printf("Invalid signature record size 0x%x at %p\n", sig_size, p);
            payload_scan_stopped();
            return NULL;
        }
#endif

        printf("Found a signature at %p, skipping 0x%x bytes\n", p, sig_size);
        /*
         * An image trailer (secboot.c) ends the signed image. A Stage 1 older than the trailer
         * leaves it in place and appends its lines (ESP, NVMe hand-over, trial) after the footer:
         * an ESP Stage 2 goes on with those. Stage 1 keeps stopping there.
         */
        if (!memcmp(p + sig_size + 8, "AURSIGT1", 8)) {
#ifdef ESP_STAGE2
            /*
             * aurora-secboot looks for this text before it signs a Stage 2 that a Stage 1 older
             * than the trailer loads: keep it word for word.
             */
            printf("Found an image trailer, reading the loader lines after it\n");
            return p + sig_size + 16;
#else
#ifndef STAGE1
            payload_end_reached = true;
#endif
            return NULL;
#endif
        }
        return p + sig_size;
    } else if ((hdr = payload_record(p, initramfs_magic, sizeof initramfs_magic))) {
#ifndef STAGE1
        u32 initrd_size;
        memcpy(&initrd_size, p + hdr, 4);
        printf("Found an initramfs payload at %p, 0x%x bytes\n", p, initrd_size);
        p += hdr + 4;
        return load_cpio(p, initrd_size);
#else
        printf("Stage 1: ignoring initramfs payload at %p\n", p);
        payload_scan_stopped();
        return NULL;
#endif
    } else if ((hdr = payload_record(p, custom_logo_magic, sizeof custom_logo_magic))) {
        printf("Found a custom logo payload at %p, skipping 0x%lx bytes\n", p,
               hdr + CUSTOM_LOGO_SIZE);
        return p + hdr + CUSTOM_LOGO_SIZE;
    } else if (!memcmp(p, empty, sizeof empty) ||
               !memcmp(p + 0x05, img4_magic, sizeof img4_magic) || // SEPFW after aura
               !memcmp(p, prelink_info_magic, sizeof prelink_info_magic)) {
        /* Before check_var(): an end whose bytes also read as a line is still the end */
        printf("No more payloads at %p\n", p);
#ifndef STAGE1
        payload_end_reached = true;
#endif
        return NULL;
#ifdef STAGE1
    } else if (check_var(&p)) {
#else
    } else if (check_var(&p, 0)) {
#endif
        return p;
    } else {
        payload_scan_stopped();
        printf("Unknown payload at %p (magic: %02x%02x%02x%02x)\n", p, p[0], p[1], p[2], p[3]);
        return NULL;
    }
}

#ifndef STAGE1
static void *load_sized_payload(u8 *p, size_t size)
{
    size_t hdr;

    if (size >= PAYLOAD_PREFIX_LEN + sizeof sig_magic + 4 &&
        (hdr = payload_record(p, sig_magic, sizeof sig_magic))) {
        u32 sig_size;
        memcpy(&sig_size, p + hdr, 4);
        if (sig_size < hdr + 4 || sig_size > size) {
            printf("Invalid signature record size 0x%x at %p\n", sig_size, p);
            payload_scan_stopped();
            return NULL;
        }
        printf("Found a signature at %p, skipping 0x%x bytes\n", p, sig_size);
        if (size - sig_size >= 16 && !memcmp(p + sig_size + 8, "AURSIGT1", 8)) {
#ifdef ESP_STAGE2
            printf("Found an image trailer, reading the loader lines after it\n");
            return p + sig_size + 16;
#else
            return NULL;
#endif
        }
        return p + sig_size;
    } else if (size >= PAYLOAD_PREFIX_LEN + sizeof initramfs_magic + 4 &&
               (hdr = payload_record(p, initramfs_magic, sizeof initramfs_magic))) {
        u32 initrd_size;
        memcpy(&initrd_size, p + hdr, 4);
        if (initrd_size > size - (hdr + 4)) {
            printf("Ignoring truncated initramfs payload at %p (0x%x > 0x%lx)\n", p, initrd_size,
                   (unsigned long)(size - (hdr + 4)));
            return NULL;
        }
        printf("Found an initramfs payload at %p, 0x%x bytes\n", p, initrd_size);
        p += hdr + 4;
        return load_cpio(p, initrd_size);
    } else if (size >= PAYLOAD_PREFIX_LEN + sizeof custom_logo_magic &&
               (hdr = payload_record(p, custom_logo_magic, sizeof custom_logo_magic))) {
        if (size < hdr + CUSTOM_LOGO_SIZE) {
            printf("Ignoring truncated custom logo payload at %p\n", p);
            return NULL;
        }
        printf("Found a custom logo payload at %p, skipping 0x%lx bytes\n", p,
               hdr + CUSTOM_LOGO_SIZE);
        return p + hdr + CUSTOM_LOGO_SIZE;
    } else if ((size >= sizeof empty && !memcmp(p, empty, sizeof empty)) ||
               (size >= 0x05 + sizeof img4_magic &&
                !memcmp(p + 0x05, img4_magic, sizeof img4_magic)) || // SEPFW after aura
               (size >= sizeof prelink_info_magic &&
                !memcmp(p, prelink_info_magic, sizeof prelink_info_magic))) {
        /* Before check_var(): an end whose bytes also read as a line is still the end */
        printf("No more payloads at %p\n", p);
        return NULL;
    } else if (check_var(&p, size)) {
        return p;
    } else {
        payload_scan_stopped();
        if (size >= 4)
            printf("Unknown payload at %p (magic: %02x%02x%02x%02x)\n", p, p[0], p[1], p[2], p[3]);
        else
            printf("Unknown payload at %p (%lu bytes)\n", p, (unsigned long)size);
        return NULL;
    }
}
#endif

/* The scan ends at data it cannot step over, an unknown payload or an invalid inline devicetree */
static void payload_scan_stopped(void)
{
    /* After the kernel or a config line, more config may follow (update-m1n1 puts it last) */
#ifdef STAGE1
    if (config_seen)
#else
    if (kernel || config_seen)
#endif
        config_lost = true;
}

#ifndef STAGE1
static bool payload_init_target(void)
{
    if (payload_target_ready)
        return true;

    const char *target = adt_getprop(adt, 0, "target-type", NULL);
    if (!target)
        return false;

    strcpy(expect_compatible, "apple,");
    char *p = expect_compatible + strlen(expect_compatible);
    while (*target && p != expect_compatible + sizeof(expect_compatible) - 1) {
        *p++ = tolower(*target++);
    }
    *p = 0;
    printf("Devicetree compatible value: %s\n", expect_compatible);
    payload_target_ready = true;
    return true;
}

int payload_scan(void)
{
    if (payload_scanned)
        return 0;

    payload_init_target();

    u8 *p = payload_start();
    cpufreq_payload_boost(true);
    /* Before anything in the payloads is parsed: an enforcing stage runs only signed ones. */
    if (secboot_check_payloads(p, &p)) {
        cpufreq_payload_boost(false);
        next_stage.entry = NULL;
        return -1;
    }
    payload_end_reached = false;
    u8 *stopped_at = NULL;
    while (p && (p = secboot_payload_next(p))) {
        /*
         * Config prefixes are disjoint from every binary payload magic. If a config step
         * skipped unreadable bytes (with config_lost set), scan the bounded span [p, next)
         * so a swallowed prior-stage enforcing marker still latches.
         */
        bool was_config = config_line((char *)p, 0);
        u8 *next = load_one_payload(p, 0);
        if (!next) {
            stopped_at = p;
            break;
        }
        if (was_config && config_lost && next > p && (size_t)(next - p) <= TAIL_SCAN_MAX)
            scan_secboot_markers(p, (size_t)(next - p));
        p = next;
    }
    if (stopped_at && !payload_end_reached)
        payload_scan_tail_for_secboot(stopped_at);
    cpufreq_payload_boost(false);
    payload_scanned = true;
    return 0;
}
#endif

void do_enable_tso(void)
{
#ifndef STAGE1
    u64 actlr = mrs(ACTLR_EL1);
    actlr |= BIT(1); // Enable TSO
    msr(ACTLR_EL1, actlr);
#endif
}

/*
 * Set by start.S when this stage moved itself above the chainloaded image, or
 * down to the run base stage 1 put in its load header (chainload.h): the
 * payload is still after the image at the old base. In .data, because start.S
 * writes it before .bss is cleared.
 */
u64 relocated_from __attribute__((section(".data"))) = 0;

/*
 * Read by start.S before anything else runs: only an ESP stage 2 moves, and only on M3 (start.S
 * checks the CPU part), where a stage 1 chainloads it to stage 1's own base.
 */
#ifdef ESP_STAGE2
const u32 stage2_relocates = 1;
#else
const u32 stage2_relocates = 0;
#endif

static void *payload_start(void)
{
    if (relocated_from)
        return (void *)(relocated_from + (_payload_start - _base));
    return _payload_start;
}

bool payload_logo(void **custom_128, void **custom_256)
{
    void *p = payload_start();

    *custom_128 = NULL;
    *custom_256 = NULL;

    size_t hdr = payload_record(p, custom_logo_magic, sizeof custom_logo_magic);
    if (hdr) {
        void *data = p + hdr;
        printf("Found a custom logo payload at %p\n", p);
        *custom_256 = data;
        *custom_128 = data + 4 * 256 * 256;

        return true;
    }

    return false;
}

#ifdef ESP_STAGE2
const char *payload_esp(void)
{
    /* LEGACY-ASAHI(2027-02-28): kboot_set_chosen() reads both names as one property. */
    static const char *const lines[] = {"chosen.aurora,efi-system-partition=",
                                        "chosen.asahi,efi-system-partition="};

    /* As there, the last line counts. */
    for (size_t i = chosen_cnt; i-- > 0;)
        for (size_t j = 0; j < ARRAY_SIZE(lines); j++)
            if (!strncmp(chosen[i], lines[j], strlen(lines[j])))
                return chosen[i] + strlen(lines[j]);
    return NULL;
}
#endif

#ifndef STAGE1
/* Whether chosen lines a and b set the same name. */
static bool chosen_same_name(const char *a, const char *b)
{
    size_t len = strchr(a, '=') + 1 - a;

    return !strncmp(a, b, len);
}

bool payload_chosen_fits(size_t extra)
{
    size_t need = extra + 1 + enable_tso; /* bootargs, apple,tso */

    for (size_t i = 0; i < chosen_cnt; i++) {
        bool counted = chosen_same_name("chosen.bootargs=", chosen[i]);
        for (size_t j = 0; j < i && !counted; j++)
            counted = chosen_same_name(chosen[i], chosen[j]);
        need += !counted;
    }
    return need <= kboot_chosen_free();
}
#endif

int payload_run(void)
{
#ifndef STAGE1
    if (!payload_init_target()) {
        printf("Cannot find target type! %p\n", adt);
        return -1;
    }
    if (payload_scan())
        return -1;
#else
    if (!payload_scanned) {
        u8 *p = payload_start();
        /* Before anything in the payloads is parsed: an enforcing stage runs only signed ones. */
        if (secboot_check_payloads(p, &p)) {
            next_stage.entry = NULL;
            return -1;
        }
        while (p && (p = secboot_payload_next(p)))
            p = load_one_payload(p, 0);
        payload_scanned = true;
    }
#endif

#ifndef ESP_STAGE2
    if (!stage1_config_applied) {
        const char *target = stage1_config_target();
        if (target) {
            if (chainload_spec && strcmp(chainload_spec, target)) {
                printf("Payload: embedded and appended chainload targets differ\n");
                return -1;
            }
            chainload_spec = (char *)target;
            if (chosen_cnt >= MAX_CHOSEN_VARS)
                return -1;
            snprintf(stage1_esp_chosen, sizeof(stage1_esp_chosen),
                     "chosen.aurora,efi-system-partition=%s", stage1_config_esp_uuid());
            chosen[chosen_cnt++] = stage1_esp_chosen;
        }
        stage1_config_applied = true;
    }
#endif

#ifdef DEBUGUSB_PROXY
    /* Before NVMe is touched: a host that takes the window finds it as the firmware left it. */
    if (debugusb_proxy_window())
        return next_stage.entry ? 0 : -1;
#endif

#ifndef STAGE1
    if (chainload_spec && boot_spec) {
        printf("Payload: cannot combine boot= and chainload=\n");
        next_stage.entry = NULL;
        return -1;
    }
#endif

#ifdef SPTM_VIRT_ESP
    if (macos_spec) {
        /* An explicit line in this image only, never a default: returns only on failure. */
        next_stage.entry = NULL;
        if (chainload_spec || boot_spec)
            printf("Payload: macos= takes this boot; ignoring boot= and chainload=\n");
        sptm_virt_esp_boot(macos_spec);
        nvme_shutdown();
        return -1;
    }
#endif

    if (chainload_spec) {
        next_stage.entry = NULL;
        /* Last, after every owner line, in a slot of its own: the next stage cannot miss it */
        if (config_lost && !config_lost_passed) {
            printf("Payload: a config line was lost: telling the next stage\n");
            chosen[chosen_cnt++] = CONFIG_LOST_VAR;
            config_lost_passed = true;
        }
#ifdef STAGE1
        int ret = chainload_load(chainload_spec, chosen, &chosen_cnt, ARRAY_SIZE(chosen));
#else
        char *fwd[ARRAY_SIZE(chosen) + MAX_MEASURE_VARS];
        size_t fwd_cnt = 0;
        for (size_t k = 0; k < chosen_cnt; k++)
            fwd[fwd_cnt++] = chosen[k];
        for (size_t k = 0; k < measure_chosen_cnt; k++)
            fwd[fwd_cnt++] = measure_chosen[k];
        int ret = chainload_load(chainload_spec, fwd, &fwd_cnt, ARRAY_SIZE(fwd));
#endif
        if (ret) {
            next_stage.entry = NULL;
            nvme_shutdown();
        }
        return ret;
    }

#ifndef STAGE1
    if (boot_spec) {
        cpufreq_payload_boost(true);
        int ret = boot_storage_load(boot_spec, &kernel, &fdt);
        cpufreq_payload_boost(false);
        if (ret) {
            next_stage.entry = NULL;
            return -1;
        }
    }

    bool direct_boot_active = false;
    bool direct_boot_esp_dtb = false;
    const char *direct_boot_cmdline = NULL;
#ifndef BRINGUP
    if (!boot_spec && direct_boot_spec) {
        cpufreq_payload_boost(true);
        int ret = boot_storage_load_direct(direct_boot_spec, &kernel, &fdt, &direct_boot_esp_dtb,
                                           &direct_boot_cmdline);
        cpufreq_payload_boost(false);
        if (!ret) {
            direct_boot_active = true;
        } else {
            printf("Payload: direct_boot= skipped or failed; falling back to embedded payload\n");
        }
    }
#endif

    if (kernel && fdt) {
        bool storage_boot = boot_spec || direct_boot_active;
#ifdef BRINGUP
        /*
         * A BRINGUP build skips MMU, MCC, AIC and SMP init: no carveouts are unmapped and no
         * secondary CPU is started or set up. A kernel would get a half-initialized machine, so
         * these builds never hand off; they are for the proxy only. Refuse here, before NVMe or
         * CPU work, with a message that says why.
         */
        printf("BRINGUP build: kernel handoff is not supported (no MMU/MCC/AIC/SMP init); "
               "use the proxy\n");
        goto boot_failed;
#endif
        /*
         * Linux adopts a running post-M4 ANS from boot= or direct_boot=. The U-Boot we embed
         * adopts a running post-M4 ANS too, and can't start one from off: if an earlier stage
         * powered ANS off (nvme.sart=), start it here and hand it on running, as for boot=.
         * If direct_boot= started a post-M4 ANS and fell back to U-Boot, keep that live session
         * running for U-Boot adoption instead of powering ANS off; on M1-M3/T8152 shut it down.
         */
        bool nvme_started = !storage_boot && nvme_post_m4_passed_off();
        if (nvme_started && !nvme_init())
            goto boot_failed;
        bool nvme_keep_live = !storage_boot && !nvme_started && nvme_keep_for_kboot(true);
        nvme_keep_running_for_linux = storage_boot || nvme_started || nvme_keep_live;
        if (!nvme_keep_running_for_linux && !nvme_shutdown())
            goto boot_failed;
        cpufreq_init();
        /*
         * Fail closed on every chip. smp_start_secondaries() only counts a CPU as missing when
         * the ADT lists it: iBoot drops the node of a fused-off core (J773s has no cpu9), so a
         * binned part has nothing missing. A listed core that did not start, or one that did
         * not take its mitigation or TSO setup, would reach the kernel half initialized.
         */
        if (smp_start_secondaries()) {
            printf("SMP: refusing payload handoff with missing CPUs\n");
            goto boot_failed;
        }
        if (nvme_keep_running_for_linux)
            boot_storage_log_checkpoint("after_smp_start_secondaries");
        if (mitigations_perform()) {
            printf("Mitigations: refusing payload handoff with incomplete CPU initialization\n");
            goto boot_failed;
        }
        if (nvme_keep_running_for_linux)
            boot_storage_log_checkpoint("after_mitigations");
        if (enable_tso) {
            int tso_errs[MAX_CPUS];
            kboot_delete_chosen("apple,tso");
            if (smp_call_all_sync0(do_enable_tso, tso_errs)) {
                for (int i = 0; i < MAX_CPUS; i++) {
                    if (tso_errs[i])
                        printf("TSO: CPU %d initialization failed, refusing payload handoff\n", i);
                }
                goto boot_failed;
            }
            kboot_set_chosen("apple,tso", "");
        }

        for (size_t i = 0; i < chosen_cnt; i++) {
            char *val = memchr(chosen[i], '=', MAX_VAR_NAME + 1);
            char var[MAX_VAR_NAME + 1];

            assert(val);
            memcpy(var, chosen[i], val - chosen[i]);
            var[val - chosen[i]] = 0; // Terminate var name
            if (kboot_set_chosen(var + 7, val + 1) < 0)
                printf("Failed to kboot set %s\n", var + 7);
        }
        for (size_t i = 0; i < measure_chosen_cnt; i++) {
            char *val = memchr(measure_chosen[i], '=', MAX_VAR_NAME + 1);
            char var[MAX_VAR_NAME + 1];

            assert(val);
            memcpy(var, measure_chosen[i], val - measure_chosen[i]);
            var[val - measure_chosen[i]] = 0; // Terminate var name
            if (kboot_set_chosen(var + 7, val + 1) < 0) {
                printf("Failed to kboot set %s\n", var + 7);
                config_lost = true;
            }
        }
        if (direct_boot_active && direct_boot_cmdline) {
            /* payload_chosen_fits() saw room for it. Never start Linux without it. */
            if (kboot_set_chosen("bootargs", direct_boot_cmdline) < 0) {
                printf("Failed to kboot set bootargs, refusing payload handoff\n");
                goto boot_failed;
            }
        }

        if (config_lost)
            kboot_set_config_lost();
        if (!storage_boot) {
            secboot_measure("dtb", fdt, fdt_totalsize(fdt), fdt_verdict);
            secboot_measure("kernel", kernel, kernel_payload_size, kernel_verdict);
        } else if (direct_boot_active && !direct_boot_esp_dtb) {
            secboot_measure("dtb", fdt, fdt_totalsize(fdt), fdt_verdict);
        }
#ifdef SPTM_VIRT
        /*
         * An SPTM-virt image hosts a macOS guest (via run_guest_sptm.py or the ESP macos= path)
         * and never prepares a Linux devicetree or hands off to a Linux kernel. Gating out the
         * Linux kboot/DT/display/GPU-initdata/PCIe tree keeps both _file_vital_end below the DCP
         * __OS_LOG buffer (aura-raw.ld _file_limit) and the full in-place image below it.
         */
        panic("payload: Linux kboot path is gated out of SPTM_VIRT builds\n");
#else
        /* T8152: hand the display controllers this stage started to Linux powered off, with
         * their endpoints stopped and RTKit running, before the device tree reports them. */
        if (chip_id == T8152 && display_shutdown(DCP_HANDOFF) < 0)
            printf("display: a DCP endpoint did not stop; Linux is told which\n");
#if defined(ESP_STAGE2) && !defined(NO_DISPLAY)
        /*
         * The display search woke T8152's USB-C port controllers, and a reset takes them 0.3 s:
         * let that run while kboot_prepare_dt() waits for the SEP. With boot= the SEP is ready by
         * then (sep_csr_stage2_start()).
         */
        if (chip_id == T8152 && !boot_spec)
            t8152_usb_reset_early(fdt);
#endif
        if (kboot_prepare_dt(fdt)) {
            printf("Failed to prepare FDT!\n");
            goto boot_failed;
        }
        if (nvme_keep_running_for_linux)
            boot_storage_log_checkpoint("before_kernel_jump");

        if (kboot_boot(kernel))
            goto boot_failed;
        return 0;
#endif

    boot_failed:
        next_stage.entry = NULL;
#if defined(ESP_STAGE2) && !defined(NO_DISPLAY)
        /* A proxy may wake the port controllers next, and must not find one resetting. */
        t8152_usb_reset_early_wait();
#endif
        if (storage_boot)
            kboot_set_initrd(NULL, 0);
        if (nvme_keep_running_for_linux) {
            nvme_keep_running_for_linux = false;
            boot_storage_log_checkpoint("payload_boot_failed");
            boot_storage_clear_esp_log();
            nvme_shutdown();
        }
        return -1;
    } else {
        if (kernel && !fdt) {
            printf("ERROR: Kernel found but no devicetree for %s available.\n", expect_compatible);
        } else if (!kernel && fdt) {
            printf("ERROR: Devicetree found but no kernel.\n");
#ifdef ESP_STAGE2
            const char esp_prefix[] = "chosen.aurora,efi-system-partition=";
            for (size_t i = 0; i < chosen_cnt; i++) {
                if (!strncmp(chosen[i], esp_prefix, sizeof(esp_prefix) - 1)) {
                    boot_storage_log_payload_rejection(chosen[i] + sizeof(esp_prefix) - 1);
                    break;
                }
            }
#endif
        }
        if (direct_boot_spec)
            nvme_shutdown();
    }
#endif

    return -1;
}

#ifndef STAGE1
int payload_boot_storage(const char *spec)
{
    if (!spec)
        return -1;
    boot_spec = (char *)spec;
    return payload_run();
}
#endif
