/* SPDX-License-Identifier: MIT */
/*
 * Runs boot stages against the model in ans.c, one word of the command line at a time. Each stage
 * is its own build of src/nvme.c and src/rtkit.c with its own state, and starts with that state
 * empty: only the coprocessor and RAM carry anything from one stage to the next.
 */
#include <stdio.h>

#include "ans.h"
#undef printf

struct stage {
    const char *name;
    bool (*init)(void), (*shutdown)(void), (*passed_off)(void);
    bool (*read)(u32, u64, void *, u32), (*write)(u32, u64, const void *), (*flush)(u32);
    int (*sart_entries)(struct sart_entry *, int, bool *);
    bool *keep, *next_takes_over, *previous_boot_ok;
};
#define STAGE(p)                                                                                   \
    bool p##_nvme_init(void), p##_nvme_shutdown(void), p##_nvme_post_m4_passed_off(void);          \
    bool p##_nvme_read_blocks(u32, u64, void *, u32), p##_nvme_write(u32, u64, const void *);      \
    bool p##_nvme_flush(u32);                                                                      \
    int p##_nvme_sart_entries(struct sart_entry *, int, bool *);                                   \
    extern bool p##_nvme_keep_running_for_linux, p##_nvme_next_takes_over,                         \
        p##_nvme_previous_boot_ok;
#define STAGE_ENTRY(p)                                                                             \
    {#p,                                                                                           \
     p##_nvme_init,                                                                                \
     p##_nvme_shutdown,                                                                            \
     p##_nvme_post_m4_passed_off,                                                                  \
     p##_nvme_read_blocks,                                                                         \
     p##_nvme_write,                                                                               \
     p##_nvme_flush,                                                                               \
     p##_nvme_sart_entries,                                                                        \
     &p##_nvme_keep_running_for_linux,                                                             \
     &p##_nvme_next_takes_over,                                                                    \
     &p##_nvme_previous_boot_ok}
STAGE(stage1)
STAGE(stage2)
STAGE(syslog)
STAGE(other)
static const struct stage stages[] = {STAGE_ENTRY(stage1), STAGE_ENTRY(stage2), STAGE_ENTRY(syslog),
                                      STAGE_ENTRY(other)};

/* 64 blocks with one command, as aura loads files */
static bool read_back(const struct stage *s)
{
    u32 *buf = host_memalign(SZ_16K, 64 * SZ_4K);

    if (!s->read(1, 8, buf, 64))
        return false;
    for (unsigned i = 0; i < 64; i++)
        for (unsigned w = 0; w < SZ_4K / 4; w++)
            if (buf[i * SZ_4K / 4 + w] != ((0x5a5a0000 + 8 + i) ^ w))
                return false;
    return true;
}

/* payload_run() with U-Boot in the image */
static bool run_payload(const struct stage *s)
{
    *s->keep = s->passed_off();
    return *s->keep ? s->init() : s->shutdown();
}

/* sep_xarm_load_nvme_with_ops(): the SEP's key store is on the SSD */
static bool sep_step(const struct stage *s)
{
    if (*s->keep)
        return read_back(s);
    bool ok = s->init() && read_back(s);
    *s->keep = true;
    return s->shutdown() && ok;
}

/* kboot_prepare_dt(): the device tree tells Linux that ANS is on, and what it may write to */
static bool describe(const struct stage *s)
{
    struct sart_entry entries[16];
    bool off;

    return s->sart_entries(entries, 16, &off) == (int)ans_sart_used() && !off;
}

#define MARKER     200 /* the block an aura-try marker is spent in */
#define MARKER_NEW 0xa11c0de

int main(int argc, char **argv)
{
    const struct stage *s = NULL;

    ans_reset();
    for (int i = 1; i < argc; i++) {
        const char *word = argv[i], *arg = strchr(word, '=');
        u64 n = arg ? strtoul(arg + 1, NULL, 0) : 0, start = get_ticks();
        int result = -1;

#define IS(name) (!strncmp(word, name, strlen(name)) && strchr("=", word[strlen(name)]))
        if (IS("stage1") || IS("stage2") || IS("syslog") || IS("other")) {
            for (s = stages; strcmp(s->name, word);)
                s++;
            next_stage.entry = NULL;
        } else if (IS("open")) {
            result = s->init();
        } else if (IS("read")) {
            result = read_back(s);
        } else if (IS("write")) {
            u32 *block = host_memalign(SZ_16K, SZ_4K);
            block[0] = MARKER_NEW;
            result = s->write(1, MARKER, block);
        } else if (IS("flush")) {
            result = s->flush(1);
        } else if (IS("payload")) {
            result = run_payload(s);
        } else if (IS("sep")) {
            result = sep_step(s);
        } else if (IS("tree")) {
            result = describe(s);
        } else if (IS("keep")) { /* =1: on the way to a kernel, =0: that failed */
            *s->keep = n;
        } else if (IS("iboot-count")) { /* t8152_run_proxy() in Stage 1: the boots that failed */
            *s->previous_boot_ok = !n;
        } else if (IS("takes-over")) { /* chainload_image(): the next image says it can */
            *s->next_takes_over = true;
        } else if (IS("jump")) { /* the next stage is known */
            next_stage.entry = &next_stage;
        } else if (IS("close")) {
            result = s->shutdown();
        } else if (IS("ms")) {
            ans_wait(n * 1000);
        } else if (IS("leave")) {
            ans_leave_running();
        } else if (IS("fw-log")) {
            ans_log(n);
        } else if (IS("fw-crash")) {
            ans_crash();
        } else if (IS("fw-work")) {
            ans.work = n * 1000;
        } else if (IS("fw-recovers")) {
            ans_recover();
        } else if (IS("fw-slow-disable")) {
            ans.disable = n * 1000;
        } else if (IS("fw-no-quiesce")) {
            ans.no_quiesce = true;
        } else if (IS("fw-crash-in-quiesce")) {
            ans.crash_in_quiesce = true;
        } else if (IS("fw-never-ready")) {
            ans.never_ready = true;
        } else if (IS("fw-refuses")) {
            ans.refuses = n;
        } else if (IS("fw-flush-fails")) {
            ans.flush_fails = true;
        } else if (IS("adt")) {
            ans_adt = n;
        } else {
            fprintf(stderr, "unknown word %s\n", word);
            return 2;
        }
        printf("%s", word);
        if (result >= 0)
            printf(" ok=%d", result);
        printf(" ms=%lu\n", (get_ticks() - start) / 1000);
    }
    printf("end hello=%d sart=%u unanswered=%u marker=%d shut-down=%d broken=%u\n",
           ans_answers_hello(), ans_sart_used(), ans_unanswered(),
           ans_on_flash(MARKER) == MARKER_NEW, ans_shut_down(), ans_broken_rules());
    return 0;
}
