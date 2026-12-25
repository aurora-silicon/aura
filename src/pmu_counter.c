/* SPDX-License-Identifier: MIT */

#include "pmu_counter.h"
#include "adt.h"
#include "pmgr.h"
#include "soc.h"
#include "spmi.h"
#include "string.h"
#include "utils.h"

/*
 * iBoot keeps a record of each boot in the primary PMU's legacy scratchpad (info-leg_scrpad): the
 * boot stage reached at +1, the failed-boot and panic counts at +2 (low and high nibble) and the
 * stage a failed boot had reached at +3. It counts a boot that ended without a clean shutdown and
 * drops to recoveryOS once the count is too high. macOS and Linux clear the counts once they run.
 */
#define PMU_SCRPAD_COUNTS 2

/* Find the primary PMU: its SPMI bus path, its SPMI address and the scratchpad offset. */
static int pmu_find_scratchpad(char *path, size_t path_len, u8 *addr, u16 *scrpad)
{
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return -1;

    int bnode = arm_io;
    ADT_FOREACH_CHILD(adt, bnode)
    {
        const char *bus = adt_get_name(adt, bnode);
        if (!bus || (strncmp(bus, "nub-spmi", 8) && strncmp(bus, "spmi", 4)))
            continue;

        int node = bnode;
        ADT_FOREACH_CHILD(adt, node)
        {
            u32 primary = 0, base, reg_len = 0;
            if (!adt_is_compatible(adt, node, "pmu,spmi") ||
                ADT_GETPROP(adt, node, "is-primary", &primary) < 0 || primary != 1)
                continue;
            /* reg is several words; only the first (the SPMI address) is used. */
            const u32 *reg = adt_getprop(adt, node, "reg", &reg_len);
            if (ADT_GETPROP(adt, node, "info-leg_scrpad", &base) < 0 || !reg || reg_len < 4 ||
                base > 0xffff - 3) {
                printf("pmu: %s/%s lacks leg_scrpad or reg\n", bus, adt_get_name(adt, node));
                return -1;
            }

            snprintf(path, path_len, "/arm-io/%s", bus);
            *addr = reg[0] & 0xff;
            *scrpad = base;
            return 0;
        }
    }
    printf("pmu: no primary SPMI PMU found\n");
    return -1;
}

/*
 * An aura chain that never reaches an OS which clears the counts must clear them itself, or
 * repeated test boots end in the recovery error screen.
 */
int pmu_clear_panic_counter(void)
{
    char path[64];
    u8 addr;
    u16 scrpad;
    if (pmu_find_scratchpad(path, sizeof(path), &addr, &scrpad))
        return -1;

    spmi_dev_t *spmi = spmi_init(path);
    if (!spmi)
        return -1;

    u16 counter = scrpad + PMU_SCRPAD_COUNTS;
    u8 val = 0, zero = 0;
    int ret = spmi_ext_read_long(spmi, addr, counter, &val, 1);
    if (!ret && val)
        ret = spmi_ext_write_long(spmi, addr, counter, &zero, 1);
    spmi_shutdown(spmi);
    if (ret) {
        printf("pmu: failed to access the panic counter at %s:%02x reg %x\n", path, addr, counter);
        return -1;
    }
    printf("pmu: panic counter at %s:%02x reg %x was %u%s\n", path, addr, counter, val,
           val ? ", cleared" : "");
    return 0;
}

/* Read iBoot's record of the previous boot: the counts byte and the failed boot's stage. */
int pmu_read_boot_record(u8 *counts, u8 *error_stage)
{
    char path[64];
    u8 addr;
    u16 scrpad;
    if (pmu_find_scratchpad(path, sizeof(path), &addr, &scrpad))
        return -1;

    spmi_dev_t *spmi = spmi_init(path);
    if (!spmi)
        return -1;

    u8 record[2] = {0};
    int ret = spmi_ext_read_long(spmi, addr, scrpad + PMU_SCRPAD_COUNTS, record, sizeof(record));
    spmi_shutdown(spmi);
    if (ret) {
        printf("pmu: failed to read the boot record at %s:%02x reg %x\n", path, addr,
               scrpad + PMU_SCRPAD_COUNTS);
        return -1;
    }
    *counts = record[0];
    *error_stage = record[1];
    return 0;
}

/*
 * Ready the PMU for a clean power-off (off = true) or restart: mark the boot as cleanly ended (boot
 * stage 0 at +1) and set or clear the shutdown flag (bit 3 of +0xf). With the flag clear, MBSE = off1
 * reboots the machine instead of leaving it off; left set, a restart may power off. Same cells and
 * values as the Linux macsmc-reboot driver (t8142-j813-power.dtsi).
 */
#define PMU_SCRPAD_BOOT_STAGE 1
#define PMU_SCRPAD_SHUTDOWN   0xf
#define PMU_SHUTDOWN_FLAG     BIT(3)

static DECLARE_SPINLOCK(pmu_note_lock);

int pmu_prepare_shutdown(bool off)
{
    char path[64];
    u8 addr;
    u16 scrpad;
    if (pmu_find_scratchpad(path, sizeof(path), &addr, &scrpad) ||
        scrpad > 0xffff - PMU_SCRPAD_SHUTDOWN)
        return -1;

    spin_lock(&pmu_note_lock);
    /* Ensure NUB_SPMI0 is powered if S2R/S0ix left it auto-gated. */
    (void)pmgr_power_on(0, "NUB_SPMI0");
    spmi_dev_t *spmi = spmi_init(path);
    if (!spmi) {
        spin_unlock(&pmu_note_lock);
        return -1;
    }

    u8 stage = 0, flags = 0;
    int ret = spmi_ext_write_long(spmi, addr, scrpad + PMU_SCRPAD_BOOT_STAGE, &stage, 1);
    if (!ret)
        ret = spmi_ext_read_long(spmi, addr, scrpad + PMU_SCRPAD_SHUTDOWN, &flags, 1);
    if (!ret) {
        flags = off ? (flags | PMU_SHUTDOWN_FLAG) : (flags & ~PMU_SHUTDOWN_FLAG);
        ret = spmi_ext_write_long(spmi, addr, scrpad + PMU_SCRPAD_SHUTDOWN, &flags, 1);
    }
    spmi_shutdown(spmi);
    spin_unlock(&pmu_note_lock);
    if (ret) {
        printf("pmu: failed to write the shutdown flag at %s:%02x reg %x\n", path, addr,
               scrpad + PMU_SCRPAD_SHUTDOWN);
        return -1;
    }
    printf("pmu: shutdown flag %s (%s:%02x reg %x = %02x)\n", off ? "set" : "clear", path, addr,
           scrpad + PMU_SCRPAD_SHUTDOWN, flags);
    return 0;
}

/*
 * Shared with Linux's apple-sleep, which keeps its own note in these two bytes under tag 0xa5. The
 * tag tells whose note it is, but there is room for one: a Windows boot overwrites the note of a
 * Linux sleep, and the other way round. Read either before the other system runs.
 */
#define PMU_WIN_NOTE_TAG 0xb7

/* At most this many bytes in one extended SPMI access. */
#define PMU_SPMI_MAX 8

static int pmu_win_io(u16 reg, u8 *buf, u8 len, bool write)
{
    char path[64];
    u8 addr;
    u16 scrpad;
    if (pmu_find_scratchpad(path, sizeof(path), &addr, &scrpad))
        return -1;

    spin_lock(&pmu_note_lock);
    /* The lock is recursive: a fault taken inside this very access must not start another one. */
    static bool busy;
    if (busy) {
        spin_unlock(&pmu_note_lock);
        return -1;
    }
    busy = true;
    /* Ensure NUB_SPMI0 is powered if S2R/S0ix left it auto-gated. */
    (void)pmgr_power_on(0, "NUB_SPMI0");
    /* Kept from the first access, at the start-up of the one core there is: later ones come from
     * paths without aura's lock, and its allocator has none of its own. */
    static spmi_dev_t *spmi;
    if (!spmi)
        spmi = spmi_init(path);
    int ret = spmi ? 0 : -1;
    for (u8 done = 0; !ret && done < len;) {
        u8 n = len - done > PMU_SPMI_MAX ? PMU_SPMI_MAX : len - done;
        ret = write ? spmi_ext_write_long(spmi, addr, reg + done, buf + done, n)
                    : spmi_ext_read_long(spmi, addr, reg + done, buf + done, n);
        done += n;
    }
    busy = false;
    spin_unlock(&pmu_note_lock);
    return ret ? -1 : 0;
}

static int pmu_win_note(u8 note[2], bool write)
{
    return pmu_win_io(PMU_WIN_NOTE, note, 2, write);
}

static u8 pmu_win_flags;

void pmu_win_note_flags(u8 flags)
{
    pmu_win_flags |= flags;
}

/* Only where these bytes are known to be free: T8142. */
int pmu_set_win_note(u8 step)
{
    u8 note[2] = {PMU_WIN_NOTE_TAG, step | pmu_win_flags};
    return chip_id == T8142 ? pmu_win_note(note, true) : -1;
}

int pmu_set_win_detail(u8 first, const u8 *detail, u8 len)
{
    u8 buf[PMU_NOTE_DETAIL_LEN];
    if (chip_id != T8142 || !len || first >= sizeof(buf) || len > sizeof(buf) - first)
        return -1;
    memcpy(buf, detail, len);
    return pmu_win_io(PMU_WIN_DETAIL + first, buf, len, true);
}

int pmu_take_win_note(u8 *step)
{
    u8 note[2] = {0};
    if (chip_id != T8142 || pmu_win_note(note, false) || note[0] != PMU_WIN_NOTE_TAG)
        return -1;
    *step = note[1];
    u8 clear[2] = {0, 0};
    if (pmu_win_note(clear, true))
        printf("pmu: Windows exit note not cleared\n");
    return 0;
}

#define PMU_RTC_MIN_EPOCH 1577836800ULL /* 2020-01-01 00:00:00 UTC */
#define PMU_RTC_MAX_EPOCH 4102444800ULL /* 2100-01-01 00:00:00 UTC */

/* Under pmu_note_lock too: the clock sits on the notes' own bus. */
static bool pmu_rtc_probed;
static bool pmu_rtc_ready;
static spmi_dev_t *pmu_rtc_spmi;
static char pmu_rtc_path[64];
static u8 pmu_rtc_addr;
static u16 pmu_rtc_cnt_reg;
static u16 pmu_rtc_off_reg;
static u8 pmu_rtc_off_len;

static u64 pmu_read_le48(const u8 b[6])
{
    return ((u64)b[0]) | ((u64)b[1] << 8) | ((u64)b[2] << 16) | ((u64)b[3] << 24) |
           ((u64)b[4] << 32) | ((u64)b[5] << 40);
}

static u64 pmu_read_le64(const u8 b[8])
{
    return ((u64)b[0]) | ((u64)b[1] << 8) | ((u64)b[2] << 16) | ((u64)b[3] << 24) |
           ((u64)b[4] << 32) | ((u64)b[5] << 40) | ((u64)b[6] << 48) | ((u64)b[7] << 56);
}

static void pmu_write_le48(u64 val, u8 b[6])
{
    b[0] = (u8)(val & 0xff);
    b[1] = (u8)((val >> 8) & 0xff);
    b[2] = (u8)((val >> 16) & 0xff);
    b[3] = (u8)((val >> 24) & 0xff);
    b[4] = (u8)((val >> 32) & 0xff);
    b[5] = (u8)((val >> 40) & 0xff);
}

static void pmu_write_le64(u64 val, u8 b[8])
{
    b[0] = (u8)(val & 0xff);
    b[1] = (u8)((val >> 8) & 0xff);
    b[2] = (u8)((val >> 16) & 0xff);
    b[3] = (u8)((val >> 24) & 0xff);
    b[4] = (u8)((val >> 32) & 0xff);
    b[5] = (u8)((val >> 40) & 0xff);
    b[6] = (u8)((val >> 48) & 0xff);
    b[7] = (u8)((val >> 56) & 0xff);
}

static int pmu_find_rtc(char *path, size_t path_len, u8 *addr, u16 *rtc_reg, u16 *off_reg,
                        u8 *off_len)
{
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return -1;

    bool found = false;
    char found_path[64] = {0};
    u8 found_addr = 0, found_off_len = 0;
    u16 found_rtc_reg = 0, found_off_reg = 0;

    int bnode = arm_io;
    ADT_FOREACH_CHILD(adt, bnode)
    {
        const char *bus = adt_get_name(adt, bnode);
        if (!bus || (strncmp(bus, "nub-spmi", 8) && strncmp(bus, "spmi", 4)))
            continue;

        int node = bnode;
        ADT_FOREACH_CHILD(adt, node)
        {
            u32 primary = 0;
            if (!adt_is_compatible(adt, node, "pmu,spmi") ||
                ADT_GETPROP(adt, node, "is-primary", &primary) != sizeof(primary) || primary != 1)
                continue;

            if (found) {
                printf("pmu: multiple primary SPMI PMU nodes found; refusing RTC\n");
                return -1;
            }

            u32 reg_len = 0, off_prop_len = 0, rtc_base = 0;
            const u32 *reg = adt_getprop(adt, node, "reg", &reg_len);
            const u32 *offp = adt_getprop(adt, node, "info-clock_offset", &off_prop_len);
            if (!reg || reg_len < 4 || (reg_len % 4) != 0 || reg[0] > 0x0f) {
                printf("pmu: %s/%s has invalid reg for RTC\n", bus, adt_get_name(adt, node));
                return -1;
            }
            if (ADT_GETPROP(adt, node, "info-rtc", &rtc_base) != sizeof(rtc_base) ||
                rtc_base == 0 || rtc_base > 0x10000 - 6) {
                printf("pmu: %s/%s has invalid info-rtc\n", bus, adt_get_name(adt, node));
                return -1;
            }
            if (!offp || (off_prop_len != 4 && off_prop_len != 8)) {
                printf("pmu: %s/%s has invalid info-clock_offset length %u\n", bus,
                       adt_get_name(adt, node), off_prop_len);
                return -1;
            }

            u32 obase = offp[0];
            u32 olen = (off_prop_len == 8) ? offp[1] : 6;
            if ((olen != 6 && olen != 8) || obase == 0 || obase > 0x10000 - olen ||
                (rtc_base < obase + olen && obase < rtc_base + 6)) {
                printf("pmu: %s/%s has invalid RTC offset range (rtc=0x%x off=0x%x/%u)\n", bus,
                       adt_get_name(adt, node), rtc_base, obase, olen);
                return -1;
            }

            int n = snprintf(found_path, sizeof(found_path), "/arm-io/%s", bus);
            if (n < 0 || (size_t)n >= sizeof(found_path) || (size_t)n >= path_len) {
                printf("pmu: %s path too long for RTC\n", bus);
                return -1;
            }

            found_addr = (u8)reg[0];
            found_rtc_reg = (u16)rtc_base;
            found_off_reg = (u16)obase;
            found_off_len = (u8)olen;
            found = true;
        }
    }

    if (!found) {
        printf("pmu: no primary SPMI PMU RTC node found\n");
        return -1;
    }

    snprintf(path, path_len, "%s", found_path);
    *addr = found_addr;
    *rtc_reg = found_rtc_reg;
    *off_reg = found_off_reg;
    *off_len = found_off_len;
    return 0;
}

/*
 * Probe once on the boot CPU before SMP guest entry so runtime EL2 HVC / MMIO
 * RTC reads and writes perform zero heap allocations and zero ADT walks.
 */
static int pmu_rtc_ensure_ready_locked(void)
{
    /* As for the notes: a sleep may have left the bus gated. */
    (void)pmgr_power_on(0, "NUB_SPMI0");
    if (pmu_rtc_probed)
        return pmu_rtc_ready ? 0 : -1;

    pmu_rtc_probed = true;
    pmu_rtc_ready = false;

    if (pmu_find_rtc(pmu_rtc_path, sizeof(pmu_rtc_path), &pmu_rtc_addr, &pmu_rtc_cnt_reg,
                     &pmu_rtc_off_reg, &pmu_rtc_off_len) < 0)
        return -1;

    pmu_rtc_spmi = spmi_init(pmu_rtc_path);
    if (!pmu_rtc_spmi)
        return -1;

    pmu_rtc_ready = true;
    return 0;
}

int pmu_rtc_init(void)
{
    spin_lock(&pmu_note_lock);
    int ret = pmu_rtc_ensure_ready_locked();
    spin_unlock(&pmu_note_lock);
    return ret;
}

int pmu_read_rtc_epoch(u64 *out_epoch)
{
    if (!out_epoch)
        return -1;

    u8 cnt_buf[6] = {0};
    u8 off_buf[8] = {0};
    u8 off_len = 0;
    int ret;

    spin_lock(&pmu_note_lock);
    if (pmu_rtc_ensure_ready_locked() < 0) {
        spin_unlock(&pmu_note_lock);
        return -1;
    }

    off_len = pmu_rtc_off_len;
    ret = spmi_ext_read_long(pmu_rtc_spmi, pmu_rtc_addr, pmu_rtc_cnt_reg, cnt_buf, sizeof(cnt_buf));
    if (!ret)
        ret = spmi_ext_read_long(pmu_rtc_spmi, pmu_rtc_addr, pmu_rtc_off_reg, off_buf, off_len);
    spin_unlock(&pmu_note_lock);

    if (ret) {
        printf("pmu: failed to read RTC at %s:%02x (rtc=0x%x off=0x%x/%u)\n", pmu_rtc_path,
               pmu_rtc_addr, pmu_rtc_cnt_reg, pmu_rtc_off_reg, off_len);
        return -1;
    }

    u64 cnt48 = pmu_read_le48(cnt_buf);
    u64 epoch = 0;
    if (off_len == 6) {
        u64 raw_off = pmu_read_le48(off_buf);
        s64 off32k = (raw_off & (1ULL << 47)) ? (s64)(raw_off | ~0xffffffffffffULL) : (s64)raw_off;
        s64 ticks65536 = (s64)cnt48 + (off32k * 2LL);
        if (ticks65536 < 0)
            return -1;
        epoch = ((u64)ticks65536) >> 16;
    } else {
        u64 raw_off = pmu_read_le64(off_buf);
        u64 cnt_sec = cnt48 >> 16;
        s64 off_sec = (s64)raw_off;
        if (off_sec > (s64)(0x7fffffffffffffffULL - cnt_sec))
            return -1;
        s64 combined = off_sec + (s64)cnt_sec;
        if (combined < 0)
            return -1;
        epoch = (u64)combined;
    }

    if (epoch < PMU_RTC_MIN_EPOCH || epoch > PMU_RTC_MAX_EPOCH) {
        printf("pmu: RTC epoch %lu out of range (cnt=0x%lx off_len=%u)\n", (unsigned long)epoch,
               (unsigned long)cnt48, off_len);
        return -1;
    }

    *out_epoch = epoch;
    return 0;
}

int pmu_write_rtc_epoch(u64 target_epoch)
{
    if (target_epoch < PMU_RTC_MIN_EPOCH || target_epoch > PMU_RTC_MAX_EPOCH)
        return -1;

    u8 cnt_buf[6] = {0};
    u8 off_buf[8] = {0};
    u8 off_len = 0;
    int ret;

    spin_lock(&pmu_note_lock);
    if (pmu_rtc_ensure_ready_locked() < 0) {
        spin_unlock(&pmu_note_lock);
        return -1;
    }

    off_len = pmu_rtc_off_len;
    ret = spmi_ext_read_long(pmu_rtc_spmi, pmu_rtc_addr, pmu_rtc_cnt_reg, cnt_buf, sizeof(cnt_buf));
    if (!ret) {
        u64 cnt48 = pmu_read_le48(cnt_buf);
        if (off_len == 6) {
            s64 target32k = (s64)(target_epoch << 15);
            s64 cnt32k = (s64)(cnt48 >> 1);
            s64 off32k = target32k - cnt32k;
            if (off32k < -(1LL << 47) || off32k > ((1LL << 47) - 1LL)) {
                spin_unlock(&pmu_note_lock);
                return -1;
            }
            pmu_write_le48((u64)off32k & 0xffffffffffffULL, off_buf);
        } else {
            u64 cnt_sec = cnt48 >> 16;
            s64 off_sec = (s64)target_epoch - (s64)cnt_sec;
            pmu_write_le64((u64)off_sec, off_buf);
        }
        ret = spmi_ext_write_long(pmu_rtc_spmi, pmu_rtc_addr, pmu_rtc_off_reg, off_buf, off_len);
    }
    spin_unlock(&pmu_note_lock);

    if (ret) {
        printf("pmu: failed to write RTC offset at %s:%02x (off=0x%x/%u ret=%d)\n", pmu_rtc_path,
               pmu_rtc_addr, pmu_rtc_off_reg, off_len, ret);
        return -1;
    }

    printf("pmu: RTC offset updated (epoch=%lu %s:%02x off=0x%x/%u)\n", (unsigned long)target_epoch,
           pmu_rtc_path, pmu_rtc_addr, pmu_rtc_off_reg, off_len);
    return 0;
}
