/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * Universal ADT-driven Touch ID (AppleMesaBio / ACPI\NTAS00B0) EL2 support
 * across Apple Silicon (M1..M6).
 *
 * Security & safety invariants:
 *   - Aura EL2 NEVER sends a message to the SEP mailbox, preserving iBoot's
 *     one-shot warm registration (or M1 cold boot) for Windows. The one
 *     exception is the SoC's sleep on a T8142 (hv_s2r_sep.h): the sleep request
 *     and the wake message, neither a registration.
 *   - dart-sep stays strictly EL2-owned and is NEVER reset or exposed to
 *     Windows. Only SID 0 is programmed; SID 1/2 are verified unchanged
 *     before/after, and dart-sep / asc_mbox are unmapped from Stage-2 on
 *     non-allowlisted platforms.
 *   - Shared NUB GPIO, AP GPIO, and PMGR pages are NEVER mapped to Windows:
 *     only exact sensor power pin (RW, polarity-normalized), data-ready pin
 *     (RO), ps_spi_p (RW), and ps_spi2 (RW) are forwarded through an alias page.
 *   - On AHCI-NVMe boots (J804), APFS Fletcher-64 metadata lookup locates the
 *     sole contiguous 6 MiB .gl extent before AHCI's partition fence is armed,
 *     and registers a separate narrow NVMe xART fence.
 *   - On native-NVMe boots (M1..M5), Aura copies the APFS-validated 6 MiB
 *     .gl store before NVMe handoff and publishes a verified XARTWIN1 native
 *     write window; EL2 never writes the SSD after Windows boots.
 *   - Windows derives its own deterministic SEP OS identity UUID from
 *     /chosen/apfs-preboot-uuid (distinct from both macOS and Linux) and NEVER
 *     prints UUIDs, manifests, or xART payloads to the serial log.
 */

#include "hv_sep_j804.h"
#include "adt.h"
#include "adt_gpio.h"
#include "cpu_regs.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_s2r_sep.h"
#include "hv_t8152.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_dart_t8152.h"
#include "nvme.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "utils.h"

extern void aura_sha256(const void *data, size_t size, u8 digest[32]);

#define J804_SEP_DART_PROTECT    0x200UL
#define J804_SEP_DART_ENABLE     0xC00UL
#define J804_SEP_DART_TCR(sid)   (0x1000UL + 4UL * (sid))
#define J804_SEP_DART_TTBR(sid)  (0x1400UL + 4UL * (sid))
#define J804_SEP_DART_GEN3_ROUTE 0x4604UL
#define J804_SEP_DART_TLBI       0x200000880UL

#define SEP_T8020_DART_CONFIG         0x60UL
#define SEP_T8020_DART_LOCK           BIT(15)
#define SEP_T8020_DART_ENABLED        0xFCUL
#define SEP_T8020_DART_TCR(sid)       (0x100UL + 4UL * (sid))
#define SEP_T8020_DART_TCR_EN         BIT(7)
#define SEP_T8020_DART_TTBR(sid, idx) (0x200UL + 16UL * (sid) + 4UL * (idx))
#define SEP_T8020_DART_TTBR_VALID     BIT(31)

#define J804_PMGR_PS_SPI_P_PA 0x300700D40UL
#define J804_PMGR_PS_SPI2_PA  0x3007010C0UL

#define J804_SEP_MBOX_SIZE 0x80UL
#define SEP_SPI2_SIZE      0x4000UL

#define MESA_SENSOR_ID_R3 0x3352U /* "R3" */
#define MESA_SENSOR_ID_V3 0x3356U /* "V3" */

enum sep_dart_kind {
    SEP_DART_GEN3 = 0,
    SEP_DART_T8110,
    SEP_DART_T8020,
    SEP_DART_T6000,
};

/* Discovered board SEP + Mesa hardware layout. The guest sees the uniform J804 alias layout. */
struct sep_hw {
    u32 chip;
    char name[24];
    char spi_path[64];
    char pwr_gpio_path[64];
    char ready_gpio_path[64];
    char os_id_domain[64];
    u32 board_tag;
    u64 spi_base;
    u64 power_gpio;
    bool power_active_high;
    u64 ready_gpio;
    u64 ps_spi_p;
    u64 ps_spi2;
    u64 ps_sep;           /* the SEP's own domain, for the SoC's sleep; 0: aura does not sleep it */
    bool mbox_postoffice; /* true: ASCWrap-v8 post-office FIFO; false: ASC v4/v6 mailbox */
    u64 mbox_phys;        /* post-office PA or ASC v4/v6 mailbox base (reg[0] + 0x8000) */
    enum sep_dart_kind dart_kind;
    u64 dart_base;
    u64 tlbi_aperture;
    u64 arena_dva;
    bool sensor_r3;
    bool spi_mode2;
    bool cold_boot;
    bool sepos13;
};

static bool sep_hw_probed;
static bool sep_hw_valid;
static struct sep_hw sep_hw_cached;

static bool sep_adt_prop_eq_str(const void *a, int node, const char *prop, const char *val)
{
    u32 len = 0;
    const char *s = adt_getprop(a, node, prop, &len);
    size_t vlen = strlen(val);
    return s && ((len == vlen + 1 && !memcmp(s, val, vlen + 1)) ||
                 (len == vlen && !memcmp(s, val, vlen)));
}

/* Firmware ADTs use both 32-bit integer and NUL-terminated string boolean properties (see asc.c). */
static int sep_adt_get_bool(int node, const char *name)
{
    u32 len = 0;
    const void *prop = adt_getprop(adt, node, name, &len);
    if (!prop)
        return 0;
    if (len == sizeof(u32)) {
        u32 value = 0;
        memcpy(&value, prop, sizeof(value));
        return !!value;
    }
    if (len == 5 && !memcmp(prop, "true", 5))
        return 1;
    if (len == 6 && !memcmp(prop, "false", 6))
        return 0;
    return -1;
}

static int sep_find_mesa_child(int spi_node)
{
    int c = spi_node;
    ADT_FOREACH_CHILD(adt, c)
    {
        if (adt_is_compatible(adt, c, "biosensor,mesa"))
            return c;
    }
    return -1;
}

static bool sep_find_arm_io_path_by_phandle(int arm_io, u32 phandle, char *out, size_t out_sz)
{
    int node = arm_io;
    ADT_FOREACH_CHILD(adt, node)
    {
        u32 ph = 0;
        if (ADT_GETPROP(adt, node, "AAPL,phandle", &ph) != sizeof(ph) || ph != phandle)
            continue;
        const char *name = adt_get_name(adt, node);
        if (!name || !name[0])
            return false;
        return snprintf(out, out_sz, "/arm-io/%s", name) < (int)out_sz;
    }
    return false;
}

static const struct sep_hw *sep_hw_discover(void)
{
    if (!adt)
        return NULL;

    struct sep_hw hw;
    memset(&hw, 0, sizeof(hw));
    hw.chip = chip_id;

    /* 1. Walk /arm-io SPI controllers for a child with compatible "biosensor,mesa". */
    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        return NULL;

    int spi_node = -1, mesa_node = -1;
    int child = arm_io;
    ADT_FOREACH_CHILD(adt, child)
    {
        if (!adt_is_compatible(adt, child, "spi-1,spimc") &&
            !sep_adt_prop_eq_str(adt, child, "device_type", "spi"))
            continue;
        int m = sep_find_mesa_child(child);
        if (m >= 0) {
            spi_node = child;
            mesa_node = m;
            break;
        }
    }
    if (spi_node < 0 || mesa_node < 0)
        return NULL;

    /* Derive os_id_domain and board_tag from root /target-type. */
    char target_lower[17];
    size_t tn = 0;
    u32 tlen = 0;
    const char *tt = adt_getprop(adt, 0, "target-type", &tlen);
    if (!tt || !tlen)
        return NULL;
    for (u32 i = 0; i < tlen && tt[i] != '\0'; i++) {
        char c = tt[i];
        if (c >= 'A' && c <= 'Z')
            c = (char)(c - 'A' + 'a');
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
            continue;
        if (tn >= 16)
            break;
        target_lower[tn++] = c;
    }
    target_lower[tn] = '\0';
    if (!tn)
        return NULL;

    snprintf(hw.name, sizeof(hw.name), "T%04x/%s", chip_id, target_lower);
    snprintf(hw.os_id_domain, sizeof(hw.os_id_domain), "aurora-windows-%s-sep-os-id-v1",
             target_lower);
    if (tn >= 4) {
        hw.board_tag = ((u32)(u8)target_lower[0]) | ((u32)(u8)target_lower[1] << 8) |
                       ((u32)(u8)target_lower[2] << 16) | ((u32)(u8)target_lower[3] << 24);
    }

    const char *spi_name = adt_get_name(adt, spi_node);
    if (!spi_name || !spi_name[0] ||
        snprintf(hw.spi_path, sizeof(hw.spi_path), "/arm-io/%s", spi_name) >=
            (int)sizeof(hw.spi_path))
        return NULL;

    int spi_trace[8];
    u64 spi_base = 0, spi_size = 0;
    if (adt_path_offset_trace(adt, hw.spi_path, spi_trace) < 0 ||
        adt_get_reg(adt, spi_trace, "reg", 0, &spi_base, &spi_size) < 0 || !spi_base ||
        spi_size < SEP_SPI2_SIZE)
        return NULL;
    hw.spi_base = spi_base;

    /* 2. Read mesa sensor-id (0x3352 "R3" or 0x3356 "V3"; fail closed otherwise). */
    u32 sid_len = 0;
    const u8 *sid_prop = adt_getprop(adt, mesa_node, "sensor-id", &sid_len);
    u32 sensor_id = 0;
    if (!sid_prop)
        return NULL;
    if (sid_len == sizeof(u32)) {
        memcpy(&sensor_id, sid_prop, sizeof(u32));
    } else if (sid_len == sizeof(u16) || (sid_len == 3 && sid_prop[2] == 0)) {
        u16 v16 = 0;
        memcpy(&v16, sid_prop, sizeof(u16));
        sensor_id = v16;
    } else {
        return NULL;
    }

    if (sensor_id == MESA_SENSOR_ID_R3)
        hw.sensor_r3 = true;
    else if (sensor_id == MESA_SENSOR_ID_V3)
        hw.sensor_r3 = false;
    else
        return NULL;

    hw.spi_mode2 = !hw.sensor_r3 || chip_id == T6000 || chip_id == T6001 || chip_id == T6020 ||
                   chip_id == T6021 || strcmp(target_lower, "j293") == 0;

    /* 3. Resolve power GPIO via function-mesa_pwr (non-GPIO rails e.g. SMC pcLD fail closed). */
    struct adt_gpio_pin pwr_pin;
    memset(&pwr_pin, 0, sizeof(pwr_pin));
    if (adt_gpio_function_pin(adt, mesa_node, "function-mesa_pwr", &pwr_pin) != 0 || !pwr_pin.reg)
        return NULL;

    struct adt_function_gpio pwr_fn;
    if (ADT_GETPROP(adt, mesa_node, "function-mesa_pwr", &pwr_fn) != sizeof(pwr_fn) ||
        !sep_find_arm_io_path_by_phandle(arm_io, pwr_fn.phandle, hw.pwr_gpio_path,
                                         sizeof(hw.pwr_gpio_path)))
        return NULL;
    hw.power_gpio = pwr_pin.reg;
    hw.power_active_high = pwr_pin.active_high;

    /* 4. Resolve data-ready GPIO from mesa interrupt-parent + interrupts[0]. */
    u32 irq_parent = 0;
    if (ADT_GETPROP(adt, mesa_node, "interrupt-parent", &irq_parent) != sizeof(irq_parent))
        return NULL;
    u32 irq_len = 0;
    const u8 *irq_prop = adt_getprop(adt, mesa_node, "interrupts", &irq_len);
    if (!irq_prop || irq_len < sizeof(u32))
        return NULL;
    u32 ready_pin = 0;
    memcpy(&ready_pin, irq_prop, sizeof(ready_pin));
    u64 ready_base = 0;
    u32 ready_npins = 0;
    if (adt_gpio_by_phandle(adt, irq_parent, &ready_base, &ready_npins) < 0 || !ready_base ||
        ready_pin >= ready_npins)
        return NULL;
    hw.ready_gpio = ready_base + 4ULL * ready_pin;
    (void)sep_find_arm_io_path_by_phandle(arm_io, irq_parent, hw.ready_gpio_path,
                                          sizeof(hw.ready_gpio_path));

    /* 5. Resolve PMGR ps_spi2 and ps_spi_p. */
    struct pmgr_gate spi_gate;
    memset(&spi_gate, 0, sizeof(spi_gate));
    if (pmgr_adt_gate(hw.spi_path, "clock-gates", 0, &spi_gate) == 0) {
        if (!spi_gate.found || spi_gate.virt || !spi_gate.psreg)
            return NULL;
        hw.ps_spi2 = spi_gate.psreg;

        u8 die = spi_gate.die;
        u16 pid = spi_gate.parent[0];
        for (int hop = 0; hop < 4 && pid; hop++) {
            struct pmgr_gate pgate;
            memset(&pgate, 0, sizeof(pgate));
            if (pmgr_device_gate(die, pid, &pgate) < 0 || !pgate.found)
                break;
            if (!pgate.virt && pgate.psreg) {
                hw.ps_spi_p = pgate.psreg;
                break;
            }
            pid = pgate.parent[0];
        }
    } else {
        hw.ps_spi_p = pmgr_psreg_by_name(0, "SPI_P");
        hw.ps_spi2 = pmgr_psreg_by_name(0, "SPI2");
        if (chip_id == T8152) {
            if (!hw.ps_spi_p)
                hw.ps_spi_p = J804_PMGR_PS_SPI_P_PA;
            if (!hw.ps_spi2)
                hw.ps_spi2 = J804_PMGR_PS_SPI2_PA;
        }
    }
    if (!hw.ps_spi_p || !hw.ps_spi2)
        return NULL;

    /* 6. Resolve /arm-io/sep mailbox and cold-boot state. */
    int sep_trace[8];
    int sep_node = adt_path_offset_trace(adt, "/arm-io/sep", sep_trace);
    if (sep_node < 0)
        return NULL;

    if (adt_is_compatible(adt, sep_node, "iop-sep,ascwrap-v8") ||
        adt_is_compatible(adt, sep_node, "iop,ascwrap-v8")) {
        u64 msgbox = 0, msgbox_size = 0;
        u32 mailbox = 0, mailbox_len = 0;
        const void *mailbox_prop = adt_getprop(adt, sep_node, "msgbox-mailbox-num", &mailbox_len);
        if (mailbox_prop) {
            if (mailbox_len != sizeof(mailbox))
                return NULL;
            memcpy(&mailbox, mailbox_prop, sizeof(mailbox));
        }
        int postoffice = sep_adt_get_bool(sep_node, "msgbox-using-postoffice");
        int using_alias = sep_adt_get_bool(sep_node, "msgbox-using-alias");
        if (postoffice < 0 || using_alias < 0 ||
            adt_get_reg(adt, sep_trace, "reg", 2, &msgbox, &msgbox_size) < 0 || !msgbox)
            return NULL;

        u64 offset = (2ULL * mailbox + (u64)(!postoffice)) * 0x80ULL;
        if (!using_alias)
            offset += 0x10000ULL;
        if (msgbox_size < J804_SEP_MBOX_SIZE || offset > msgbox_size - J804_SEP_MBOX_SIZE)
            return NULL;
        hw.mbox_postoffice = true;
        hw.mbox_phys = msgbox + offset;
    } else if (adt_is_compatible(adt, sep_node, "iop-sep,ascwrap-v4") ||
               adt_is_compatible(adt, sep_node, "iop-sep,ascwrap-v6") ||
               adt_is_compatible(adt, sep_node, "iop,ascwrap-v4") ||
               adt_is_compatible(adt, sep_node, "iop,ascwrap-v6")) {
        u64 sep_base = 0, sep_size = 0;
        if (adt_get_reg(adt, sep_trace, "reg", 0, &sep_base, &sep_size) < 0 || !sep_base ||
            sep_size < 0x9000UL)
            return NULL;
        hw.mbox_postoffice = false;
        hw.mbox_phys = sep_base + 0x8000UL;
    } else {
        return NULL;
    }

    hw.ps_sep = pmgr_psreg_by_name(0, "SEP");

    if (!adt_getprop(adt, sep_node, "sepfw-booted", NULL)) {
        hw.cold_boot = true;
        hw.sepos13 = true;
    }

    /* 7. Resolve /arm-io/dart-sep (always reg[0], ignoring live extra GAPF reg[1..2]). */
    int dart_trace[8];
    int dart_node = adt_path_offset_trace(adt, "/arm-io/dart-sep", dart_trace);
    if (dart_node < 0)
        return NULL;

    u64 dart_base = 0, dart_size = 0;
    if (adt_get_reg(adt, dart_trace, "reg", 0, &dart_base, &dart_size) < 0 || !dart_base)
        return NULL;

    if (adt_is_compatible(adt, dart_node, "dart,gen3")) {
        if (dart_size < J804_SEP_DART_GEN3_ROUTE + 4UL)
            return NULL;
        hw.dart_kind = SEP_DART_GEN3;
        hw.dart_base = dart_base;
        hw.arena_dva = HV_MESA_DVA_BASE;

        u64 ap_base = 0, ap_size = 0, ap_off = 0;
        int tlbi_trace[8];
        int tlbi_node = adt_path_offset_trace(adt, "/arm-io/dart-tlbi-aperture", tlbi_trace);
        u32 off_len = 0;
        const void *off_prop = adt_getprop(adt, dart_node, "tlbi-aperture-offset", &off_len);
        bool have_off = false;
        if (off_prop && off_len == sizeof(u64)) {
            memcpy(&ap_off, off_prop, sizeof(u64));
            have_off = true;
        } else if (off_prop && off_len == sizeof(u32)) {
            u32 tmp = 0;
            memcpy(&tmp, off_prop, sizeof(u32));
            ap_off = tmp;
            have_off = true;
        }
        if (tlbi_node >= 0 && have_off &&
            adt_get_reg(adt, tlbi_trace, "reg", 0, &ap_base, &ap_size) == 0 && ap_base &&
            ap_size >= 16 && ap_off <= ap_size - 16 && !(ap_off & 15)) {
            hw.tlbi_aperture = ap_base + ap_off;
        } else if (chip_id == T8152) {
            hw.tlbi_aperture = J804_SEP_DART_TLBI;
        } else {
            return NULL;
        }
    } else if (adt_is_compatible(adt, dart_node, "dart,t8110")) {
        if (dart_size < 0x2000UL)
            return NULL;
        hw.dart_kind = SEP_DART_T8110;
        hw.dart_base = dart_base;
        hw.arena_dva = (chip_id == T8112) ? HV_MESA_DVA_BASE_32 : HV_MESA_DVA_BASE;
    } else if (adt_is_compatible(adt, dart_node, "dart,t8020")) {
        if (dart_size < 0x1000UL)
            return NULL;
        hw.dart_kind = SEP_DART_T8020;
        hw.dart_base = dart_base;
        hw.arena_dva = HV_MESA_DVA_BASE_32;
    } else if (adt_is_compatible(adt, dart_node, "dart,t6000")) {
        if (dart_size < 0x1000UL)
            return NULL;
        hw.dart_kind = SEP_DART_T6000;
        hw.dart_base = dart_base;
        hw.arena_dva = HV_MESA_DVA_BASE_32;
    } else {
        return NULL;
    }

    sep_hw_cached = hw;
    sep_hw_valid = true;
    return &sep_hw_cached;
}

static const struct sep_hw *sep_hw_get(void)
{
    if (!sep_hw_probed) {
        sep_hw_probed = true;
        (void)sep_hw_discover();
    }
    return sep_hw_valid ? &sep_hw_cached : NULL;
}

bool hv_sep_j804_board_supported(void)
{
    return sep_hw_get() != NULL;
}

/* ASC v4/v6 mailbox (the guest's J804-style FIFO is emulated on top of it) */
#define ASC_A2I_CONTROL   0x110UL
#define ASC_I2A_CONTROL   0x114UL
#define ASC_CONTROL_ON    BIT(0) /* I2A: towards the AP */
#define ASC_CONTROL_FULL  BIT(16)
#define ASC_CONTROL_EMPTY BIT(17)
#define ASC_A2I_SEND0     0x800UL
#define ASC_A2I_SEND1     0x808UL
#define ASC_I2A_RECV0     0x830UL
#define ASC_I2A_RECV1     0x838UL

#define APFS_BLOCK               4096U
#define APFS_ROOT_INFO_SIZE      40U
#define APFS_XART_ROLE           0x100U
#define APFS_GL_FILE_SIZE        0x600000ULL
#define APFS_GL_BLOCKS           (APFS_GL_FILE_SIZE / APFS_BLOCK) /* 1536 */
#define APFS_FS_UNENCRYPTED      1ULL
#define APFS_INODE_WAS_CLONED    0x10ULL
#define APFS_INODE_EVER_CLONED   0x400ULL
#define APFS_FLETCHER_MOD        0xFFFFFFFFULL

/* Apple iBootSystemContainer (iSC) GPT partition type GUID in on-disk LE order:
 * 69646961-6700-11aa-aa11-00306543ecac */
static const u8 isc_type_guid[16] = {
    0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
    0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
};

static bool sep_prepared;
static bool sep_warm_shmem_sent;
static u8 *sep_handoff_buf; /* 64 KiB RO handoff region */
static u8 *sep_arena_buf;   /* 4 MiB NC DMA arena */
static u8 *sep_xart_bounce; /* 4 KiB EL2-heap bounce for NVMe xART block I/O */

static bool xart_discovered;
static bool xart_write_ok;
static bool xart_writes_armed;
static u64 xart_gl_first_lba;
static u64 xart_gl_byte_off;
/* What the GPT walk saw, for the native write window (struct j804_mesa_xart_window). */
static u8 xart_disk_guid[16];
static u8 xart_part_guid[16];
static u64 xart_part_first, xart_part_last, xart_disk_blocks;
/* Snapshot boot: the APFS single-owner check passed, so Windows may write inside the window. */
static bool xart_snapshot_writable;
/* A driver armed the native window: WRITE_BLOCK updates only the snapshot. */
static bool xart_native_armed;
/*
 * winmu= boot: the whole .gl store, read while Aura still owned NVMe (Windows' AppleNvme owns the
 * controller afterwards, so the HVC cannot reach the disk). Reads are served from it; EL2 never
 * writes the SSD after Windows boots.
 */
static u8 *xart_snapshot;

static u16 rd16(const u8 *p, u32 off)
{
    return (u16)p[off] | ((u16)p[off + 1] << 8);
}

static u32 rd32(const u8 *p, u32 off)
{
    return (u32)p[off] | ((u32)p[off + 1] << 8) | ((u32)p[off + 2] << 16) |
           ((u32)p[off + 3] << 24);
}

static u64 rd64(const u8 *p, u32 off)
{
    return (u64)rd32(p, off) | ((u64)rd32(p, off + 4) << 32);
}

static bool safe_read32(u64 pa, u32 *out)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 v = read32(pa);
    sysop("dsb sy");
    exc_guard = saved;
    if (exc_count != before)
        return false;
    *out = v;
    return true;
}

static inline void sep_gen3_tlbi_sid0(u64 tlbi_aperture, u32 route)
{
    u64 lo = (1ULL << 60) | ((u64)(route & 0xfU) << 56);
    u64 hi = 0;

    sysop("dsb st");
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_tlbi(u64 aperture, u64 lo, u64 hi);
    host_sep_tlbi(tlbi_aperture, lo, hi);
#else
    __asm__ volatile("stp %0, %1, [%2]\n\t"
                     "dsb ish\n\t"
                     ".inst 0xd50881bf\n\t" /* tlbi vale1os, xzr */
                     "dsb osh\n\t"
                     :
                     : "r"(lo), "r"(hi), "r"((uintptr_t)tlbi_aperture)
                     : "memory");
#endif
}

/* ---- APFS Fletcher-64 xART .gl extent locator -------------------------------------------- */

struct apfs_ctx {
    j804_sep_block_read_fn read_fn;
    void *opaque;
    u64 part_first_lba;
    u64 part_blocks;
    u8 *dma_blk;
};

static u64 apfs_checksum(const u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < APFS_BLOCK; off += 4) {
        s1 = (s1 + (u64)rd32(blk, off)) % APFS_FLETCHER_MOD;
        s2 = (s2 + s1) % APFS_FLETCHER_MOD;
    }
    u64 c1 = (APFS_FLETCHER_MOD - (s1 + s2) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD;
    u64 c2 = (APFS_FLETCHER_MOD - (s1 + c1) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD;
    return (c2 << 32) | c1;
}

static bool apfs_read_obj(struct apfs_ctx *ctx, u64 container_blocks, u64 paddr, u8 out[APFS_BLOCK])
{
    if (paddr >= container_blocks || paddr >= ctx->part_blocks)
        return false;
    if (!ctx->read_fn(ctx->opaque, ctx->part_first_lba + paddr, 1, ctx->dma_blk))
        return false;
    if (rd64(ctx->dma_blk, 0) != apfs_checksum(ctx->dma_blk))
        return false;
    memcpy(out, ctx->dma_blk, APFS_BLOCK);
    return true;
}

static bool apfs_valid_checkpoint(struct apfs_ctx *ctx, u64 container_blocks, const u8 *sb,
                                  u64 sb_paddr, u64 desc_base, u64 desc_count, u8 *tmp1, u8 *tmp2)
{
    if (rd64(sb, 112) != desc_base || (u64)rd32(sb, 104) != desc_count)
        return false;
    u64 index = rd32(sb, 136);
    u64 len = rd32(sb, 140);
    if (index >= desc_count || len < 2 || len > desc_count)
        return false;
    u64 last = desc_base + (index + len - 1) % desc_count;
    if (last != sb_paddr)
        return false;
    u64 xid = rd64(sb, 16);
    for (u64 j = 0; j < len - 1; j++) {
        u64 paddr = desc_base + (index + j) % desc_count;
        if (!apfs_read_obj(ctx, container_blocks, paddr, tmp1))
            return false;
        if ((rd32(tmp1, 24) & 0xffffU) != 12U || rd64(tmp1, 16) != xid)
            return false;
        u32 flags = rd32(tmp1, 32);
        if ((flags & 1U) != (u32)(j == len - 2))
            return false;
        u32 count = rd32(tmp1, 36);
        if (count > (APFS_BLOCK - 40U) / 40U)
            return false;
        for (u32 i = 0; i < count; i++) {
            u32 at = 40U + i * 40U;
            if (rd32(tmp1, at + 8) != APFS_BLOCK)
                return false;
            if (!apfs_read_obj(ctx, container_blocks, rd64(tmp1, at + 32), tmp2))
                return false;
            if (rd64(tmp2, 8) != rd64(tmp1, at + 24) || rd64(tmp2, 16) != xid ||
                rd32(tmp2, 24) != rd32(tmp1, at))
                return false;
        }
    }
    return true;
}

static bool apfs_node_entry(const u8 *node, u32 index, bool fixed, const u8 **key_out,
                            u32 *klen_out, const u8 **val_out, u32 *vlen_out)
{
    u16 flags = rd16(node, 32);
    u32 count = rd32(node, 36);
    if (index >= count)
        return false;
    u16 toc_off = rd16(node, 40);
    u16 toc_len = rd16(node, 42);
    u32 toc_base = 56U + toc_off;
    u32 key_base = toc_base + toc_len;
    u32 val_end = (flags & 1U) ? (APFS_BLOCK - APFS_ROOT_INFO_SIZE) : APFS_BLOCK;
    if (key_base > val_end || val_end > APFS_BLOCK)
        return false;

    if (fixed) {
        u32 ent = toc_base + index * 4U;
        if (ent + 4U > key_base)
            return false;
        u16 k_off = rd16(node, ent);
        u16 v_off = rd16(node, ent + 2U);
        if (key_base + k_off + 16U > val_end || v_off < 16U || v_off > val_end - key_base)
            return false;
        *key_out = node + key_base + k_off;
        *klen_out = 16U;
        *val_out = node + val_end - v_off;
        *vlen_out = 16U;
        return true;
    }

    u32 ent = toc_base + index * 8U;
    if (ent + 8U > key_base)
        return false;
    u16 k_off = rd16(node, ent);
    u16 k_len = rd16(node, ent + 2U);
    u16 v_off = rd16(node, ent + 4U);
    u16 v_len = rd16(node, ent + 6U);
    if (key_base + k_off + k_len > val_end || v_off < v_len || v_off > val_end - key_base)
        return false;
    *key_out = node + key_base + k_off;
    *klen_out = k_len;
    *val_out = node + val_end - v_off;
    *vlen_out = v_len;
    return true;
}

static bool apfs_omap_lookup(struct apfs_ctx *ctx, u64 container_blocks, u64 omap_paddr, u64 oid,
                             u64 xid, u64 *paddr_out, u8 *tmp1, u8 *tmp2)
{
    if (!apfs_read_obj(ctx, container_blocks, omap_paddr, tmp1))
        return false;
    if (rd64(tmp1, 8) != omap_paddr)
        return false;
    u64 tree_paddr = rd64(tmp1, 48);
    if (!apfs_read_obj(ctx, container_blocks, tree_paddr, tmp2))
        return false;
    if (rd64(tmp2, 8) != tree_paddr || rd16(tmp2, 34) != 0 || !(rd16(tmp2, 32) & 4U))
        return false;
    u32 count = rd32(tmp2, 36);
    bool have = false;
    u64 best_xid = 0, best_paddr = 0;
    u32 best_flags = 0, best_sz = 0;
    for (u32 i = 0; i < count; i++) {
        const u8 *k, *v;
        u32 kl, vl;
        if (!apfs_node_entry(tmp2, i, true, &k, &kl, &v, &vl))
            return false;
        u64 k_oid = rd64(k, 0);
        u64 k_xid = rd64(k, 8);
        if (k_oid == oid && k_xid <= xid && (!have || k_xid > best_xid)) {
            have = true;
            best_xid = k_xid;
            best_flags = rd32(v, 0);
            best_sz = rd32(v, 4);
            best_paddr = rd64(v, 8);
        }
    }
    if (!have || (best_flags & 1U) || best_sz != APFS_BLOCK)
        return false;
    *paddr_out = best_paddr;
    return true;
}

static bool is_hex_digit(u8 c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

static bool apfs_is_gl_name(const u8 *name, u32 len)
{
    if (len == 3 && name[0] == '.' && name[1] == 'g' && name[2] == 'l')
        return true;
    if (len != 39 || name[36] != '.' || name[37] != 'g' || name[38] != 'l')
        return false;
    for (u32 i = 0; i < 36; i++) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (name[i] != '-')
                return false;
        } else if (!is_hex_digit(name[i])) {
            return false;
        }
    }
    return true;
}

static bool apfs_validate_write_ownership(struct apfs_ctx *ctx, u64 container_blocks,
                                          const u8 *vol, u64 xid, u64 private_id, u64 inode_flags,
                                          u64 physical, u8 *tmp)
{
    if (rd64(vol, 264) != APFS_FS_UNENCRYPTED || rd64(vol, 216) != 0 || rd64(vol, 160) != 0 ||
        rd64(vol, 168) != 0 || (inode_flags & (APFS_INODE_WAS_CLONED | APFS_INODE_EVER_CLONED)))
        return false;
    u64 tree_paddr = rd64(vol, 144);
    if (!apfs_read_obj(ctx, container_blocks, tree_paddr, tmp))
        return false;
    if (rd64(tmp, 8) != tree_paddr || rd64(tmp, 16) > xid || rd32(tmp, 24) != 0x40000002U ||
        rd32(tmp, 28) != 0x0fU || rd16(tmp, 32) != 3U || rd16(tmp, 34) != 0 ||
        rd32(tmp, 36) != 1U)
        return false;
    const u8 *k, *v;
    u32 kl, vl;
    if (!apfs_node_entry(tmp, 0, false, &k, &kl, &v, &vl))
        return false;
    if (kl != 8U || vl < 20U || rd64(k, 0) != ((2ULL << 60) | physical) ||
        rd64(v, 0) != ((1ULL << 60) | APFS_GL_BLOCKS) || rd64(v, 8) != private_id ||
        rd32(v, 16) != 1U)
        return false;
    return true;
}

static bool apfs_locate_xart(struct apfs_ctx *ctx, u64 *gl_paddr_out, bool *write_ok_out)
{
    u8 *base = malloc(APFS_BLOCK);
    u8 *best = malloc(APFS_BLOCK);
    u8 *cand = malloc(APFS_BLOCK);
    u8 *vol = malloc(APFS_BLOCK);
    u8 *root = malloc(APFS_BLOCK);
    u8 *tmp1 = malloc(APFS_BLOCK);
    u8 *tmp2 = malloc(APFS_BLOCK);
    bool ok = false;

    if (!base || !best || !cand || !vol || !root || !tmp1 || !tmp2)
        goto out;

    if (!apfs_read_obj(ctx, ctx->part_blocks, 0, base))
        goto out;
    if (memcmp(base + 32, "NXSB", 4) != 0 || rd32(base, 36) != APFS_BLOCK)
        goto out;
    u64 blocks = rd64(base, 40);
    if (!blocks || blocks > ctx->part_blocks || rd64(base, 56) != 0 || rd64(base, 64) != 2)
        goto out;
    u32 desc_count_raw = rd32(base, 104);
    if (desc_count_raw & (1U << 31))
        goto out;
    u64 desc_count = desc_count_raw;
    u64 desc_base = rd64(base, 112);
    if (!desc_count || desc_count > 1024 || desc_base > blocks || desc_count > blocks - desc_base)
        goto out;

    bool have_best = false;
    u64 best_xid = 0;
    for (u64 p = desc_base; p < desc_base + desc_count; p++) {
        if (!apfs_read_obj(ctx, blocks, p, cand))
            continue;
        u64 cxid = rd64(cand, 16);
        if (memcmp(cand + 32, "NXSB", 4) == 0 && rd32(cand, 36) == APFS_BLOCK &&
            rd64(cand, 40) == blocks && rd64(cand, 56) == 0 && rd64(cand, 64) == 2 &&
            apfs_valid_checkpoint(ctx, blocks, cand, p, desc_base, desc_count, tmp1, tmp2) &&
            cxid > best_xid) {
            best_xid = cxid;
            memcpy(best, cand, APFS_BLOCK);
            have_best = true;
        }
    }
    if (!have_best)
        goto out;

    u64 xid = rd64(best, 16);
    u64 omap = rd64(best, 160);
    bool found_xart = false;
    u64 gl_paddr = 0;
    bool w_ok = false;

    for (u32 i = 0; i < 100U; i++) {
        u64 oid = rd64(best, 184U + i * 8U);
        if (!oid)
            continue;
        u64 vpaddr = 0;
        if (!apfs_omap_lookup(ctx, blocks, omap, oid, xid, &vpaddr, tmp1, tmp2))
            goto out;
        if (!apfs_read_obj(ctx, blocks, vpaddr, vol))
            goto out;
        if (memcmp(vol + 32, "APSB", 4) != 0 || rd64(vol, 8) != oid || rd64(vol, 16) > xid)
            goto out;
        if (rd16(vol, 964) != APFS_XART_ROLE)
            continue;
        if (found_xart)
            goto out; /* multiple xART volumes: fail closed */
        if (!(rd64(vol, 264) & APFS_FS_UNENCRYPTED))
            goto out;

        u64 vxid = rd64(vol, 16);
        u64 vomap = rd64(vol, 128);
        u64 root_oid = rd64(vol, 136);
        u64 root_paddr = 0;
        if (!apfs_omap_lookup(ctx, blocks, vomap, root_oid, vxid, &root_paddr, tmp1, tmp2))
            goto out;
        if (!apfs_read_obj(ctx, blocks, root_paddr, root))
            goto out;
        if (rd64(root, 8) != root_oid || rd64(root, 16) > vxid || rd16(root, 34) != 0 ||
            (rd16(root, 32) & 4U))
            goto out;

        u32 rcount = rd32(root, 36);
        bool have_file = false;
        u64 gl_file = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl < 12U || vl < 8U || rd64(k, 0) != ((9ULL << 60) | 2ULL))
                continue;
            u32 nlen = rd32(k, 8) & 0x3ffU;
            if (!nlen || 12U + nlen > kl || k[12U + nlen - 1U] != 0)
                goto out;
            if (apfs_is_gl_name(k + 12, nlen - 1U)) {
                if (have_file)
                    goto out;
                have_file = true;
                gl_file = rd64(v, 0);
            }
        }
        if (!have_file)
            goto out;

        bool have_inode = false;
        u64 priv_id = 0, inode_flags = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl >= 8U && rd64(k, 0) == ((3ULL << 60) | gl_file)) {
                if (vl < 92U || have_inode)
                    goto out;
                have_inode = true;
                priv_id = rd64(v, 8);
                inode_flags = rd64(v, 48);
            }
        }
        if (!have_inode)
            goto out;

        bool have_ext = false;
        u64 ext_paddr = 0;
        for (u32 j = 0; j < rcount; j++) {
            const u8 *k, *v;
            u32 kl, vl;
            if (!apfs_node_entry(root, j, false, &k, &kl, &v, &vl))
                goto out;
            if (kl < 16U || rd64(k, 0) != ((8ULL << 60) | priv_id))
                continue;
            if (vl < 24U || rd64(k, 8) != 0 || rd64(v, 0) != APFS_GL_FILE_SIZE || rd64(v, 16) != 0)
                goto out;
            u64 ep = rd64(v, 8);
            if (ep > blocks || APFS_GL_BLOCKS > blocks - ep || have_ext)
                goto out;
            have_ext = true;
            ext_paddr = ep;
        }
        if (!have_ext)
            goto out;

        w_ok = apfs_validate_write_ownership(ctx, blocks, vol, vxid, priv_id, inode_flags,
                                             ext_paddr, tmp1);
        gl_paddr = ext_paddr;
        found_xart = true;
    }

    if (found_xart) {
        *gl_paddr_out = gl_paddr;
        *write_ok_out = w_ok;
        ok = true;
    }

out:
    free(tmp2);
    free(tmp1);
    free(root);
    free(vol);
    free(cand);
    free(best);
    free(base);
    return ok;
}

void hv_sep_j804_discover_xart_nvme(j804_sep_block_read_fn read_fn, void *opaque, u64 nsze,
                                    u8 *scratch_4k)
{
    xart_discovered = false;
    xart_write_ok = false;
    xart_writes_armed = false;
    xart_gl_first_lba = 0;
    xart_gl_byte_off = 0;

    if (!sep_hw_get() || !read_fn || !scratch_4k || nsze < 34)
        return;

    /* Read primary GPT header at LBA 1. */
    if (!read_fn(opaque, 1, 1, scratch_4k))
        return;
    if (memcmp(scratch_4k, "EFI PART", 8) != 0)
        return;
    memcpy(xart_disk_guid, scratch_4k + 0x38, sizeof(xart_disk_guid));
    xart_disk_blocks = nsze;

    u64 ent_lba = rd64(scratch_4k, 0x48);
    u32 ent_count = rd32(scratch_4k, 0x50);
    u32 ent_size = rd32(scratch_4k, 0x54);
    if (ent_size < 128U || ent_size > APFS_BLOCK || (APFS_BLOCK % ent_size) != 0 ||
        !ent_count || ent_count > 128U || ent_lba < 2)
        return;

    u32 per_blk = APFS_BLOCK / ent_size;
    u32 nblks = (ent_count + per_blk - 1U) / per_blk;
    if (ent_lba > nsze || nblks > nsze - ent_lba)
        return;

    bool found_isc = false;
    u64 isc_first = 0, isc_last = 0;
    for (u32 b = 0; b < nblks && !found_isc; b++) {
        if (!read_fn(opaque, ent_lba + b, 1, scratch_4k))
            return;
        for (u32 i = 0; i < per_blk && b * per_blk + i < ent_count; i++) {
            const u8 *e = scratch_4k + i * ent_size;
            if (memcmp(e, isc_type_guid, 16) == 0) {
                isc_first = rd64(e, 0x20);
                isc_last = rd64(e, 0x28);
                memcpy(xart_part_guid, e + 0x10, sizeof(xart_part_guid));
                if (isc_first > 0 && isc_last >= isc_first && isc_last < nsze)
                    found_isc = true;
                break;
            }
        }
    }
    if (!found_isc) {
        printf("HV: SEP: iSC partition not found in GPT\n");
        return;
    }

    struct apfs_ctx ctx = {
        .read_fn = read_fn,
        .opaque = opaque,
        .part_first_lba = isc_first,
        .part_blocks = isc_last - isc_first + 1,
        .dma_blk = scratch_4k,
    };

    u64 gl_paddr = 0;
    bool w_ok = false;
    if (!apfs_locate_xart(&ctx, &gl_paddr, &w_ok)) {
        printf("HV: SEP: APFS .gl xART extent not found or validation failed\n");
        return;
    }

    xart_gl_first_lba = isc_first + gl_paddr;
    xart_part_first = isc_first;
    xart_part_last = isc_last;
    xart_gl_byte_off = gl_paddr * APFS_BLOCK;
    xart_write_ok = w_ok;
    xart_discovered = true;

    /* Arm the narrow xART NVMe fence in READ-ONLY mode initially (writable=false). */
    nvme_set_xart_fence(1, xart_gl_first_lba, xart_gl_first_lba + APFS_GL_BLOCKS - 1, false);
    printf("HV: SEP: APFS .gl extent validated at iSC+0x%lx (1536 blocks, write_ok=%d, "
           "writes_armed=0)\n",
           xart_gl_byte_off, (int)xart_write_ok);
}

static bool xart_snapshot_read(void *opaque, u64 lba, u32 count, void *buf)
{
    UNUSED(opaque);
    return nvme_read_blocks(1, lba, buf, count);
}

int hv_sep_j804_snapshot_xart_nvme(void)
{
    if (!sep_hw_get() || xart_snapshot)
        return -1;

    u8 *id = memalign(SZ_16K, APFS_BLOCK);
    if (!id)
        return -1;
    memset(id, 0, APFS_BLOCK);
    if (!nvme_identify_ns(1, id)) {
        free(id);
        return -1;
    }
    u64 nsze = rd64(id, 0);
    u32 lbads = (rd32(id, 128 + 4 * (id[26] & 0xf)) >> 16) & 0xff;
    if (lbads != 12) {
        printf("HV: SEP: namespace 1 LBA is not 4 KiB (LBADS %u); no xART snapshot\n", lbads);
        free(id);
        return -1;
    }

    hv_sep_j804_discover_xart_nvme(xart_snapshot_read, NULL, nsze, id);
    int ret = -1;
    u8 *store = xart_discovered ? memalign(SZ_16K, APFS_GL_BLOCKS * APFS_BLOCK) : NULL;
    for (u32 i = 0; store && i < APFS_GL_BLOCKS; i++) {
        if (!nvme_xart_read_block(xart_gl_first_lba + i, id)) {
            printf("HV: SEP: xART snapshot read failed at block %u\n", i);
            free(store);
            store = NULL;
            break;
        }
        memcpy(store + (u64)i * APFS_BLOCK, id, APFS_BLOCK);
    }
    nvme_clear_fence();
    /*
     * EL2 never writes the SSD once Windows owns NVMe. If the APFS single-owner check passed,
     * Windows may write inside the published window itself (J804_MESA_FLAG_XART_NATIVE_WINDOW).
     */
    xart_snapshot_writable = xart_write_ok;
    xart_write_ok = false;
    if (store) {
        xart_snapshot = store;
        ret = 0;
        printf("HV: SEP: xART .gl store copied (%u blocks, native_win_ok=%d)\n",
               (u32)APFS_GL_BLOCKS, (int)xart_snapshot_writable);
    } else {
        xart_discovered = false;
    }
    free(id);
    return ret;
}

bool hv_sep_j804_xart_snapshotted(void)
{
    return xart_snapshot != NULL;
}

/* ---- Stage-2 hooks ----------------------------------------------------------------------- */

static u64 sep_mbox_recv_hi_latch;
static u64 sep_mbox_send_lo_latch;
static struct hv_s2r_sep sep_kept; /* the SoC's sleep: what is lost, and messages kept from it */
static int sep_kept_exc;

static inline void sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi);
    host_sep_mbox_ldp(pa, lo, hi);
#else
    asm volatile("ldp %0, %1, [%2]" : "=r"(*lo), "=r"(*hi) : "r"(pa) : "memory");
#endif
}

static inline void sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{
#ifdef HV_SEP_J804_HOST_TEST
    extern void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi);
    host_sep_mbox_stp(pa, lo, hi);
#else
    asm volatile("stp %0, %1, [%2]" : : "r"(lo), "r"(hi), "r"(pa) : "memory");
#endif
}

/*
 * J804's post-office layout over an ASC v4/v6 mailbox: status at +0x20 (bits 3:0 messages waiting,
 * 11:8 free slots), a message read as two 64-bit halves at +0x00/+0x08, sent at +0x10/+0x18. The
 * second half's access is what moves the FIFO, as on the post office.
 */
static bool sep_asc_mbox(u64 base, u64 off, u64 *val, bool write, int width)
{
    if (!write)
        val[0] = 0;
    if (!write && width > 3)
        val[1] = 0;

    /* hv_s2r_sep.h, 4: no message and no free slot; the block may be off */
    if (sep_kept.lost)
        return true;

    if (!write && off == 0x20UL && width >= 2) {
        u32 rx = read32(base + ASC_I2A_CONTROL);
        u32 tx = read32(base + ASC_A2I_CONTROL);
        val[0] = ((rx & ASC_CONTROL_EMPTY) && !sep_kept.carried ? 0 : 1) |
                 ((tx & ASC_CONTROL_FULL) ? 0 : BIT(8));
    } else if (!write && off == 0x00UL && width >= 3) {
        u64 lo = 0, hi = 0;
        struct hv_s2r_sep_msg kept;
        if (hv_s2r_sep_pop(&sep_kept, &kept)) { /* 6: older than what the mailbox has */
            lo = kept.lo;
            hi = kept.hi;
        } else if (!(read32(base + ASC_I2A_CONTROL) & ASC_CONTROL_EMPTY)) {
            lo = read64(base + ASC_I2A_RECV0);
            hi = read64(base + ASC_I2A_RECV1);
        }
        val[0] = lo;
        if (width > 3)
            val[1] = hi;
        sep_mbox_recv_hi_latch = hi;
    } else if (!write && off == 0x08UL && width == 3) {
        val[0] = sep_mbox_recv_hi_latch;
    } else if (write && off == 0x10UL && width == 3) {
        sep_mbox_send_lo_latch = val[0];
    } else if (write && ((off == 0x18UL && width == 3) || (off == 0x10UL && width == 4))) {
        u64 lo = width == 4 ? val[0] : sep_mbox_send_lo_latch;
        u64 hi = width == 4 ? val[1] : val[0];
        if ((lo & 0xFFULL) == 0xFEULL)
            sep_warm_shmem_sent = true;
        sysop("dsb sy");
        write64(base + ASC_A2I_SEND0, lo);
        write64(base + ASC_A2I_SEND1, hi);
    }
    return true;
}

static bool sep_mbox_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_MESA_MBOX_ALIAS_BASE;
    if (off >= J804_SEP_MBOX_SIZE) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }

    const struct sep_hw *hw = sep_hw_get();
    if (!hw) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }
    if (!hw->mbox_postoffice)
        return sep_asc_mbox(hw->mbox_phys, off, val, write, width);

    /* ASCWrap-v8 SEP uses the counted post-office FIFO, which transfers messages via
     * 128-bit LDP/STP at +0x00 (RX) and +0x10 (TX) and 32-bit status at +0x20.
     * Support native 128-bit (width==4), split 64-bit (width==3), and 32-bit (width==2). */
    u64 mbox = hw->mbox_phys;
    if (width == 4 && !(off & 15)) {
        if (write) {
            if (off == 0x10UL && (val[0] & 0xFFULL) == 0xFEULL)
                sep_warm_shmem_sent = true;
            sep_mbox_stp(mbox + off, val[0], val[1]);
        } else {
            u64 lo = 0, hi = 0;
            sep_mbox_ldp(mbox + off, &lo, &hi);
            val[0] = lo;
            val[1] = hi;
        }
        return true;
    }

    if (width == 3 && !(off & 7)) {
        if (!write) {
            if (off == 0x00UL) {
                u64 lo = 0, hi = 0;
                sep_mbox_ldp(mbox + 0x00UL, &lo, &hi);
                sep_mbox_recv_hi_latch = hi;
                val[0] = lo;
            } else if (off == 0x08UL) {
                val[0] = sep_mbox_recv_hi_latch;
            } else {
                val[0] = read64(mbox + off);
            }
        } else {
            if (off == 0x10UL) {
                sep_mbox_send_lo_latch = val[0];
            } else if (off == 0x18UL) {
                if ((sep_mbox_send_lo_latch & 0xFFULL) == 0xFEULL)
                    sep_warm_shmem_sent = true;
                sep_mbox_stp(mbox + 0x10UL, sep_mbox_send_lo_latch, val[0]);
            } else {
                write64(mbox + off, val[0]);
            }
        }
        return true;
    }

    if (width == 2 && !(off & 3)) {
        if (write)
            write32(mbox + off, (u32)val[0]);
        else
            val[0] = read32(mbox + off);
        return true;
    }

    if (!write) {
        val[0] = 0;
        if (width > 3)
            val[1] = 0;
    }
    return true;
}

static bool sep_spi2_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 base = ALIGN_DOWN(addr, SEP_SPI2_SIZE);
    u64 off = addr - base;
    if (width != 2 || (off & 3) || off >= 0x200UL) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }

    u64 pa = base + off;
    if (write) {
        write32(pa, (u32)val[0]);
    } else {
        u32 v = 0;
        val[0] = safe_read32(pa, &v) ? v : 0;
    }
    return true;
}

static bool sep_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_MESA_GPIO_ALIAS_BASE;
    const struct sep_hw *hw = sep_hw_get();
    if (width != 2 || !hw) {
        if (!write) {
            val[0] = 0;
            if (width > 3)
                val[1] = 0;
        }
        return true;
    }

    u64 pa = 0;
    bool allow_write = false;
    bool invert_data = false;
    switch (off) {
        case 0x00:
            pa = hw->power_gpio;
            allow_write = true;
            invert_data = !hw->power_active_high;
            break;
        case 0x04:
            pa = hw->ready_gpio;
            allow_write = false;
            break;
        case 0x08:
            pa = hw->ps_spi_p;
            allow_write = true;
            break;
        case 0x0C:
            pa = hw->ps_spi2;
            allow_write = true;
            break;
        default:
            if (!write)
                val[0] = 0;
            return true;
    }

    if (write) {
        if (allow_write) {
            u32 v = (u32)val[0];
            if (invert_data)
                v ^= (u32)ADT_GPIO_PIN_DATA;
            write32(pa, v);
        }
    } else {
        u32 v = 0;
        if (safe_read32(pa, &v)) {
            if (invert_data)
                v ^= (u32)ADT_GPIO_PIN_DATA;
            val[0] = v;
        } else {
            val[0] = 0;
        }
    }
    return true;
}

/* ---- dart-sep owned SID 0 setup (2-table-level ias=36 walk, TCR=1, ZERO reset) ----------- */

static int sep_map_dart_sid0(const struct sep_hw *hw, u64 arena_pa, u64 arena_size,
                             struct j804_mesa_handoff *h)
{
    if (arena_size != HV_MESA_ARENA_SIZE || (arena_pa & (MTP_DART_PAGE - 1)))
        return -1;

    u64 base = hw->dart_base;
    u32 protect = 0, enable = 0, s0_tcr = 0, s0_ttbr = 0;
    u32 s1_tcr = 0, s1_ttbr = 0, s2_tcr = 0, s2_ttbr = 0, route = 0;

    if (!safe_read32(base + J804_SEP_DART_PROTECT, &protect) ||
        !safe_read32(base + J804_SEP_DART_ENABLE, &enable) ||
        !safe_read32(base + J804_SEP_DART_TCR(0), &s0_tcr) ||
        !safe_read32(base + J804_SEP_DART_TTBR(0), &s0_ttbr) ||
        !safe_read32(base + J804_SEP_DART_TCR(1), &s1_tcr) ||
        !safe_read32(base + J804_SEP_DART_TTBR(1), &s1_ttbr) ||
        !safe_read32(base + J804_SEP_DART_TCR(2), &s2_tcr) ||
        !safe_read32(base + J804_SEP_DART_TTBR(2), &s2_ttbr) ||
        !safe_read32(base + J804_SEP_DART_GEN3_ROUTE, &route)) {
        printf("HV: %s SEP: dart-sep register read faulted\n", hw->name);
        return -1;
    }

    h->sid1_tcr_before = s1_tcr;
    h->sid1_ttbr_before = s1_ttbr;
    h->sid2_tcr_before = s2_tcr;
    h->sid2_ttbr_before = s2_ttbr;

    if (protect & 1U) {
        printf("HV: %s SEP: dart-sep is locked (protect=0x%x); refusing\n", hw->name, protect);
        return -1;
    }
    if ((enable & 1U) || (s0_ttbr & 1U)) {
        printf("HV: %s SEP: dart-sep SID 0 already in use (enable=0x%x ttbr0=0x%x); refusing\n",
               hw->name, enable, s0_ttbr);
        return -1;
    }

    /* Allocate 2-table-level page tables (L1 root + L2 leaf table, 16 KiB each).
     * Under TCR=1 (ias=36):
     *   L1 index = (dva >> 25) & 0x7ff  -> 0 for 0x100_0000_4000..0x100_0040_3FFF
     *   L2 index = (dva >> 14) & 0x7ff  -> 1..256 (page 0 left unmapped as null guard)
     */
    u64 *l1 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    u64 *l2 = memalign(MTP_DART_PAGE, MTP_DART_PAGE);
    if (!l1 || !l2) {
        free(l1);
        free(l2);
        printf("HV: %s SEP: cannot allocate dart-sep L1/L2 tables\n", hw->name);
        return -1;
    }
    memset(l1, 0, MTP_DART_PAGE);
    memset(l2, 0, MTP_DART_PAGE);

    u32 pages = (u32)(arena_size / MTP_DART_PAGE); /* 256 pages = 4 MiB */
    u32 start_idx = (u32)((hw->arena_dva >> 14) & (MTP_DART_ENTRIES - 1)); /* 1 */
    for (u32 i = 0; i < pages; i++)
        l2[start_idx + i] = mtp_dart_leaf_pte(arena_pa + (u64)i * MTP_DART_PAGE);
    l1[0] = mtp_dart_table_pte((u64)l2);

    dc_cvac_range(l2, MTP_DART_PAGE);
    dc_cvac_range(l1, MTP_DART_PAGE);
    sysop("dsb sy");

    u32 ttbr0_val = (u32)((((u64)l1 >> 14) << 2) | 1U);
    write32(base + J804_SEP_DART_TTBR(0), ttbr0_val);
    write32(base + J804_SEP_DART_TCR(0), 1U);
    sysop("dsb sy");

    sep_gen3_tlbi_sid0(hw->tlbi_aperture, route & 0xfU);

    /* W1S bit 0 only: never touches SID 1 or SID 2. */
    write32(base + J804_SEP_DART_ENABLE, 1U);
    sysop("dsb sy");

    u32 s0_tcr_a = 0, s0_ttbr_a = 0, en_a = 0;
    u32 s1_tcr_a = 0, s1_ttbr_a = 0, s2_tcr_a = 0, s2_ttbr_a = 0;
    (void)safe_read32(base + J804_SEP_DART_TCR(0), &s0_tcr_a);
    (void)safe_read32(base + J804_SEP_DART_TTBR(0), &s0_ttbr_a);
    (void)safe_read32(base + J804_SEP_DART_ENABLE, &en_a);
    (void)safe_read32(base + J804_SEP_DART_TCR(1), &s1_tcr_a);
    (void)safe_read32(base + J804_SEP_DART_TTBR(1), &s1_ttbr_a);
    (void)safe_read32(base + J804_SEP_DART_TCR(2), &s2_tcr_a);
    (void)safe_read32(base + J804_SEP_DART_TTBR(2), &s2_ttbr_a);

    h->sid0_tcr_after = s0_tcr_a;
    h->sid0_ttbr_after = s0_ttbr_a;
    h->dart_enable_after = en_a;
    h->sid1_tcr_after = s1_tcr_a;
    h->sid1_ttbr_after = s1_ttbr_a;
    h->sid2_tcr_after = s2_tcr_a;
    h->sid2_ttbr_after = s2_ttbr_a;

    if (s1_tcr_a != s1_tcr || s1_ttbr_a != s1_ttbr || s2_tcr_a != s2_tcr ||
        s2_ttbr_a != s2_ttbr || !(en_a & 1U) || s0_ttbr_a != ttbr0_val) {
        printf("HV: %s SEP: dart-sep post-check failed (en=0x%x s0_ttbr=0x%x)\n", hw->name, en_a,
               s0_ttbr_a);
        return -1;
    }

    printf("HV: %s SEP: dart-sep SID 0 mapped 4 MiB arena PA 0x%lx -> IOVA 0x%llx "
           "(TTBR0=0x%x, route=%u, SID1/SID2 unchanged)\n",
           hw->name, arena_pa, (unsigned long long)hw->arena_dva, ttbr0_val, route & 0xfU);
    return 0;
}

/* A t8110 dart-sep: owned SID 0, SID 1/2 untouched, no reset. Its streams ignore the
 * BIT(40) alias the SEP puts on an address, as J804's ias-36 walk does. */
static int sep_map_t8110_sid0(const struct sep_hw *hw, u64 arena_pa, struct j804_mesa_handoff *h)
{
    u64 base = hw->dart_base;
    u32 protect = 0, enable = 0, tcr[3] = {0}, ttbr[3] = {0};
    if (!safe_read32(base + J804_SEP_DART_PROTECT, &protect) ||
        !safe_read32(base + J804_SEP_DART_ENABLE, &enable))
        return -1;
    for (u32 sid = 0; sid < 3; sid++)
        if (!safe_read32(base + J804_SEP_DART_TCR(sid), &tcr[sid]) ||
            !safe_read32(base + J804_SEP_DART_TTBR(sid), &ttbr[sid]))
            return -1;
    printf("HV: %s SEP: dart-sep protect=0x%x enable=0x%x tcr=%x/%x/%x ttbr=%x/%x/%x\n", hw->name,
           protect, enable, tcr[0], tcr[1], tcr[2], ttbr[0], ttbr[1], ttbr[2]);
    h->sid1_tcr_before = tcr[1];
    h->sid1_ttbr_before = ttbr[1];
    h->sid2_tcr_before = tcr[2];
    h->sid2_ttbr_before = ttbr[2];
    if ((protect & 1U) || (ttbr[0] & 1U)) {
        printf("HV: %s SEP: dart-sep SID 0 is locked or in use; refusing\n", hw->name);
        return -1;
    }

    dart_dev_t *dart = dart_init(base, 0, false, DART_T8110);
    if (!dart)
        return -1;
    if (dart_map(dart, HV_MESA_DVA_BASE_32, (void *)arena_pa, HV_MESA_ARENA_SIZE) < 0) {
        printf("HV: %s SEP: cannot map the arena in dart-sep\n", hw->name);
        dart_shutdown(dart);
        return -1;
    }

    (void)safe_read32(base + J804_SEP_DART_TCR(0), &h->sid0_tcr_after);
    (void)safe_read32(base + J804_SEP_DART_TTBR(0), &h->sid0_ttbr_after);
    (void)safe_read32(base + J804_SEP_DART_ENABLE, &h->dart_enable_after);
    (void)safe_read32(base + J804_SEP_DART_TCR(1), &h->sid1_tcr_after);
    (void)safe_read32(base + J804_SEP_DART_TTBR(1), &h->sid1_ttbr_after);
    (void)safe_read32(base + J804_SEP_DART_TCR(2), &h->sid2_tcr_after);
    (void)safe_read32(base + J804_SEP_DART_TTBR(2), &h->sid2_ttbr_after);
    if (h->sid1_tcr_after != tcr[1] || h->sid1_ttbr_after != ttbr[1] ||
        h->sid2_tcr_after != tcr[2] || h->sid2_ttbr_after != ttbr[2] ||
        !(h->dart_enable_after & 1U) || !(h->sid0_ttbr_after & 1U) || h->sid0_tcr_after != 1U) {
        printf("HV: %s SEP: dart-sep post-check failed (en=0x%x s0_tcr=0x%x s0_ttbr=0x%x)\n",
               hw->name, h->dart_enable_after, h->sid0_tcr_after, h->sid0_ttbr_after);
        dart_shutdown(dart);
        return -1;
    }
    printf("HV: %s SEP: dart-sep SID 0 mapped 4 MiB arena PA 0x%lx -> IOVA 0x%llx (TTBR0=0x%x)\n",
           hw->name, arena_pa, (unsigned long long)hw->arena_dva, h->sid0_ttbr_after);
    return 0;
}

/* A t8020/t6000 dart-sep (M1 / M1 Pro / M1 Max): owned SID 0 at 32-bit IOVA 0x4000, plus cold
 * SEPFW image mapped at HV_MESA_SEPFW_DVA (0x1000000) when iBoot did not pre-boot SEP. */
static int sep_map_t8020_sid0(const struct sep_hw *hw, u64 arena_pa, u64 sepfw_pa, u64 sepfw_size,
                              u64 dram_base, u64 dram_size, struct j804_mesa_handoff *h)
{
    u64 base = hw->dart_base;
    u32 config = 0, enabled = 0, tcr[3] = {0}, ttbr0[3] = {0};
    u32 s0_ttbr[4] = {0};
    if (!safe_read32(base + SEP_T8020_DART_CONFIG, &config) ||
        !safe_read32(base + SEP_T8020_DART_ENABLED, &enabled))
        return -1;
    for (u32 sid = 0; sid < 3; sid++) {
        if (!safe_read32(base + SEP_T8020_DART_TCR(sid), &tcr[sid]) ||
            !safe_read32(base + SEP_T8020_DART_TTBR(sid, 0), &ttbr0[sid]))
            return -1;
    }
    for (u32 idx = 0; idx < 4; idx++) {
        if (!safe_read32(base + SEP_T8020_DART_TTBR(0, idx), &s0_ttbr[idx]))
            return -1;
    }
    printf("HV: %s SEP: dart-sep cfg=0x%x en=0x%x tcr=%x/%x/%x ttbr=%x/%x/%x\n", hw->name, config,
           enabled, tcr[0], tcr[1], tcr[2], ttbr0[0], ttbr0[1], ttbr0[2]);
    h->sid1_tcr_before = tcr[1];
    h->sid1_ttbr_before = ttbr0[1];
    h->sid2_tcr_before = tcr[2];
    h->sid2_ttbr_before = ttbr0[2];
    if ((config & SEP_T8020_DART_LOCK) || (s0_ttbr[0] & SEP_T8020_DART_TTBR_VALID) ||
        (s0_ttbr[1] & SEP_T8020_DART_TTBR_VALID) || (s0_ttbr[2] & SEP_T8020_DART_TTBR_VALID) ||
        (s0_ttbr[3] & SEP_T8020_DART_TTBR_VALID)) {
        printf("HV: %s SEP: dart-sep SID 0 is locked or in use; refusing\n", hw->name);
        return -1;
    }

    u64 sepfw_mapped = 0;
    if (hw->cold_boot) {
        if ((sepfw_pa & (SZ_16K - 1)) || !sepfw_size || sepfw_size > (256ULL << 20)) {
            printf("HV: %s SEP: cold SEPFW alignment/size invalid; refusing\n", hw->name);
            return -1;
        }
        sepfw_mapped = ALIGN_UP(sepfw_size, SZ_16K);
        if (sepfw_pa < dram_base || sepfw_pa > dram_base + dram_size ||
            sepfw_mapped > dram_base + dram_size - sepfw_pa ||
            sepfw_mapped > (1ULL << 32) - HV_MESA_SEPFW_DVA) {
            printf("HV: %s SEP: cold SEPFW out of bounds; refusing\n", hw->name);
            return -1;
        }
    }

    enum dart_type_t dtype = (hw->dart_kind == SEP_DART_T6000) ? DART_T6000 : DART_T8020;
    dart_dev_t *dart = dart_init(base, 0, false, dtype);
    if (!dart)
        return -1;
    if (dart_map(dart, HV_MESA_DVA_BASE_32, (void *)arena_pa, HV_MESA_ARENA_SIZE) < 0) {
        printf("HV: %s SEP: cannot map the arena in dart-sep\n", hw->name);
        dart_shutdown(dart);
        return -1;
    }
    if (hw->cold_boot &&
        dart_map(dart, HV_MESA_SEPFW_DVA, (void *)sepfw_pa, (size_t)sepfw_mapped) < 0) {
        printf("HV: %s SEP: cannot map cold SEPFW in dart-sep\n", hw->name);
        dart_shutdown(dart);
        return -1;
    }

    (void)safe_read32(base + SEP_T8020_DART_TCR(0), &h->sid0_tcr_after);
    (void)safe_read32(base + SEP_T8020_DART_TTBR(0, 0), &h->sid0_ttbr_after);
    (void)safe_read32(base + SEP_T8020_DART_ENABLED, &h->dart_enable_after);
    (void)safe_read32(base + SEP_T8020_DART_TCR(1), &h->sid1_tcr_after);
    (void)safe_read32(base + SEP_T8020_DART_TTBR(1, 0), &h->sid1_ttbr_after);
    (void)safe_read32(base + SEP_T8020_DART_TCR(2), &h->sid2_tcr_after);
    (void)safe_read32(base + SEP_T8020_DART_TTBR(2, 0), &h->sid2_ttbr_after);
    if (h->sid1_tcr_after != tcr[1] || h->sid1_ttbr_after != ttbr0[1] ||
        h->sid2_tcr_after != tcr[2] || h->sid2_ttbr_after != ttbr0[2] ||
        !(h->dart_enable_after & 1U) || !(h->sid0_ttbr_after & SEP_T8020_DART_TTBR_VALID) ||
        h->sid0_tcr_after != SEP_T8020_DART_TCR_EN) {
        printf("HV: %s SEP: dart-sep post-check failed (en=0x%x s0_tcr=0x%x s0_ttbr=0x%x)\n",
               hw->name, h->dart_enable_after, h->sid0_tcr_after, h->sid0_ttbr_after);
        dart_shutdown(dart);
        return -1;
    }
    printf("HV: %s SEP: dart-sep SID 0 mapped 4 MiB arena PA 0x%lx -> IOVA 0x%llx%s "
           "(TTBR0=0x%x)\n",
           hw->name, arena_pa, (unsigned long long)hw->arena_dva,
           hw->cold_boot ? " + cold SEPFW at 0x1000000" : "", h->sid0_ttbr_after);
    return 0;
}

/* ---- HVC interface for APFS-validated xART .gl block I/O --------------------------------- */

bool hv_sep_j804_xart_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_J804_SEP_XART_CALL)
        return false;

    u64 op = regs[1];
    u64 arg0 = regs[2];
    u64 arg1 = regs[3];

    regs[0] = HV_WINDOWS_J804_SEP_XART_ACK;
    regs[1] = 1; /* default: error */
    regs[2] = 0;
    regs[3] = 0;

    if (!sep_prepared || !sep_arena_buf || !sep_xart_bounce)
        return true;

    switch (op) {
        case HV_SEP_XART_OP_INFO: {
            u64 flags = 0;
            if (xart_discovered)
                flags |= 1ULL;
            if (xart_write_ok)
                flags |= 2ULL;
            if (xart_writes_armed)
                flags |= 4ULL;
            if (sep_warm_shmem_sent)
                flags |= 8ULL;
            if (xart_snapshot && xart_snapshot_writable)
                flags |= HV_SEP_XART_INFO_NATIVE_WINDOW;
            regs[1] = 0;
            regs[2] = xart_discovered ? APFS_GL_BLOCKS : 0;
            regs[3] = flags;
            return true;
        }
        case HV_SEP_XART_OP_READ_BLOCK: {
            if (!xart_discovered || arg0 >= APFS_GL_BLOCKS)
                return true;
            if ((arg1 & (APFS_BLOCK - 1)) || arg1 > HV_MESA_ARENA_SIZE - APFS_BLOCK)
                return true;
            if (xart_snapshot)
                memcpy(sep_xart_bounce, xart_snapshot + arg0 * APFS_BLOCK, APFS_BLOCK);
            else if (!hv_ahci_nvme_xart_read(xart_gl_first_lba + arg0, sep_xart_bounce))
                return true;
            memcpy(sep_arena_buf + arg1, sep_xart_bounce, APFS_BLOCK);
            sysop("dsb sy");
            regs[1] = 0;
            return true;
        }
        case HV_SEP_XART_OP_WRITE_BLOCK: {
            if (xart_snapshot) {
                /*
                 * Native window: the guest already wrote, flushed and read back this block on
                 * the SSD. Keep EL2's copy coherent for the SEP's next read. Never touch NVMe.
                 */
                if (!xart_discovered || !xart_native_armed || arg0 >= APFS_GL_BLOCKS ||
                    (arg1 & (APFS_BLOCK - 1)) || arg1 > HV_MESA_ARENA_SIZE - APFS_BLOCK)
                    return true;
                memcpy(xart_snapshot + arg0 * APFS_BLOCK, sep_arena_buf + arg1, APFS_BLOCK);
                regs[1] = 0;
                return true;
            }
            if (!xart_discovered || !xart_write_ok || !xart_writes_armed ||
                arg0 >= APFS_GL_BLOCKS)
                return true;
            if ((arg1 & (APFS_BLOCK - 1)) || arg1 > HV_MESA_ARENA_SIZE - APFS_BLOCK)
                return true;
            memcpy(sep_xart_bounce, sep_arena_buf + arg1, APFS_BLOCK);
            if (!hv_ahci_nvme_xart_write(xart_gl_first_lba + arg0, sep_xart_bounce))
                return true;
            regs[1] = 0;
            return true;
        }
        case HV_SEP_XART_OP_ARM_WRITES: {
            if (arg0 == HV_SEP_XART_ARM_NATIVE_MAGIC) {
                if (!xart_discovered || !xart_snapshot || !xart_snapshot_writable)
                    return true;
                xart_native_armed = true;
                xart_writes_armed = true;
                printf("HV: SEP: xART native write window armed: Windows writes the SSD, EL2 "
                       "keeps its copy coherent\n");
                regs[1] = 0;
                return true;
            }
            if (arg0 != HV_SEP_XART_ARM_MAGIC || !xart_discovered || !xart_write_ok ||
                xart_snapshot || hv_ahci_nvme_read_only())
                return true;
            nvme_xart_set_writable(true);
            xart_writes_armed = true;
            printf("HV: T8152 SEP: xART .gl writes ARMED (APFS single-owner extent verified)\n");
            regs[1] = 0;
            return true;
        }
        default:
            return true;
    }
}

bool hv_sep_j804_ready(void)
{
    return sep_prepared;
}

/* ---- The SoC's sleep (hv_s2r_sep.h) ------------------------------------------------------- */

static u32 sep_kept_dart_r32(void *ctx, u32 offset)
{
    return read32(((const struct sep_hw *)ctx)->dart_base + offset);
}

static void sep_kept_dart_w32(void *ctx, u32 offset, u32 val)
{
    write32(((const struct sep_hw *)ctx)->dart_base + offset, val);
}

static u32 sep_kept_ps_r32(void *ctx)
{
    return read32(((const struct sep_hw *)ctx)->ps_sep);
}

static void sep_kept_ps_w32(void *ctx, u32 val)
{
    write32(((const struct sep_hw *)ctx)->ps_sep, val);
}

static bool sep_kept_can_send(void *ctx)
{
    return !(read32(((const struct sep_hw *)ctx)->mbox_phys + ASC_A2I_CONTROL) & ASC_CONTROL_FULL);
}

static bool sep_kept_can_recv(void *ctx)
{
    return !(read32(((const struct sep_hw *)ctx)->mbox_phys + ASC_I2A_CONTROL) & ASC_CONTROL_EMPTY);
}

static void sep_kept_send(void *ctx, const struct hv_s2r_sep_msg *m)
{
    u64 base = ((const struct sep_hw *)ctx)->mbox_phys;

    sysop("dsb sy");
    write64(base + ASC_A2I_SEND0, m->lo);
    write64(base + ASC_A2I_SEND1, m->hi);
}

static void sep_kept_recv(void *ctx, struct hv_s2r_sep_msg *m)
{
    u64 base = ((const struct sep_hw *)ctx)->mbox_phys;

    m->lo = read64(base + ASC_I2A_RECV0);
    m->hi = read64(base + ASC_I2A_RECV1);
}

static void sep_kept_recv_enable(void *ctx, bool on)
{
    u64 control = ((const struct sep_hw *)ctx)->mbox_phys + ASC_I2A_CONTROL;
    u32 val = read32(control);

    write32(control, on ? val | ASC_CONTROL_ON : val & ~(u32)ASC_CONTROL_ON);
}

static bool sep_kept_faulted(void *ctx)
{
    UNUSED(ctx);
    sysop("dsb sy"); /* a write's fault too */
    return exc_count != sep_kept_exc;
}

static void sep_kept_delay(void *ctx, u32 us)
{
    UNUSED(ctx);
    udelay(us);
}

static struct hv_s2r_sep_io sep_kept_io = {
    .dart_r32 = sep_kept_dart_r32,
    .dart_w32 = sep_kept_dart_w32,
    .ps_r32 = sep_kept_ps_r32,
    .ps_w32 = sep_kept_ps_w32,
    .can_send = sep_kept_can_send,
    .can_recv = sep_kept_can_recv,
    .send = sep_kept_send,
    .recv = sep_kept_recv,
    .recv_enable = sep_kept_recv_enable,
    .faulted = sep_kept_faulted,
    .delay_us = sep_kept_delay,
};

bool hv_sep_soc_save(void)
{
    const struct sep_hw *hw = sep_hw_get();
    enum exc_guard_t saved = exc_guard;

    if (sep_prepared && !sep_warm_shmem_sent) {
        static bool unattached_logged;
        if (!unattached_logged) {
            printf("HV: SEP: no SoC sleep: guest has not attached SEP yet (no 0xFE SHMEM)\n");
            unattached_logged = true;
        }
        return false;
    }

    sep_kept_io.ctx = (void *)hw;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    sep_kept_exc = exc_count;
    enum hv_s2r_sep_stop r = hv_s2r_sep_save(&sep_kept, &sep_kept_io,
                                             sep_prepared && hw && !hw->mbox_postoffice &&
                                                 hw->dart_kind == SEP_DART_T8110 && hw->ps_sep);
    exc_guard = saved;
    if (r == HV_S2R_SEP_NO_SEP)
        printf("HV: SEP: no SoC sleep: no SEP handoff in this boot (WINDOWS_TOUCHID=1)\n");
    else if (r == HV_S2R_SEP_NOT_LIVE || r == HV_S2R_SEP_FAULT)
        printf("HV: SEP: no SoC sleep: the SEP is not as aura set it up (%u: power 0x%x, dart-sep "
               "protect 0x%x enable 0x%x SID 0 %x/%x)\n",
               r, sep_kept.ps, sep_kept.dart.protect, sep_kept.dart.enable, sep_kept.dart.tcr[0],
               sep_kept.dart.ttbr[0]);
    return r == HV_S2R_SEP_STOPPED;
}

bool hv_sep_soc_stop(bool *lost)
{
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    sep_kept_exc = exc_count;
    enum hv_s2r_sep_stop r = hv_s2r_sep_stop(&sep_kept, &sep_kept_io);
    exc_guard = saved;
    /* aura's image was cleaned before this; the way back reads it */
    dc_cvac_range(&sep_kept, sizeof(sep_kept));
    sysop("dsb sy");
    *lost = r == HV_S2R_SEP_LOST;
    if (*lost)
        printf("HV: SEP: it did not go to sleep (answer 0x%lx after %u us, power 0x%x); no Touch "
               "ID until a reboot\n",
               sep_kept.answer, sep_kept.answer_us, sep_kept.ps);
    return r == HV_S2R_SEP_STOPPED;
}

bool hv_sep_soc_woke(void)
{
    bool slept = sep_kept.asleep;
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    sep_kept_exc = exc_count;
    enum hv_s2r_sep_woke r = hv_s2r_sep_woke(&sep_kept, &sep_kept_io);
    exc_guard = saved;
    if (!slept)
        return true;
    if (r != HV_S2R_SEP_WOKE) {
        printf("HV: SEP: it did not come through the SoC sleep (%u: wake messages %u, dart-sep "
               "registers written back %u); no Touch ID until a reboot\n",
               r, sep_kept.seen, sep_kept.restored);
        return false;
    }
    if (sep_kept.restored || sep_kept.no_disable || sep_kept.dropped)
        printf("HV: SEP: awake after %u us; dart-sep registers written back %u, power-down %s, "
               "messages dropped %u\n",
               sep_kept.wake_us, sep_kept.restored, sep_kept.no_disable ? "not seen" : "seen",
               sep_kept.dropped);
    return true;
}

static bool derive_windows_os_uuid(u8 out[16])
{
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0)
        return false;
    u32 len = 0;
    const u8 *raw = adt_getprop(adt, chosen, "apfs-preboot-uuid", &len);
    if (!raw || len < 16)
        return false;

    /* Check non-zero. */
    bool nz = false;
    for (u32 i = 0; i < 16; i++)
        if (raw[i])
            nz = true;
    if (!nz)
        return false;

    /* Deterministic domain-separated SHA-256 -> Windows-isolated SEP OS identity.
     * Distinct from both macOS and Linux (/chosen/apfs-preboot-uuid). Never printed. */
    const struct sep_hw *hw = sep_hw_get();
    if (!hw)
        return false;
    size_t dlen = strlen(hw->os_id_domain);
    u8 msg[64 + 16];
    u8 digest[32];
    if (dlen > 64)
        return false;
    memcpy(msg, hw->os_id_domain, dlen);
    memcpy(msg + dlen, raw, 16);
    aura_sha256(msg, dlen + 16, digest);
    memcpy(out, digest, 16);
    /* RFC 4122 v5 version/variant bits so it is a well-formed non-zero UUID. */
    out[6] = (u8)((out[6] & 0x0fU) | 0x50U);
    out[8] = (u8)((out[8] & 0x3fU) | 0x80U);
    memset(msg, 0, sizeof(msg));
    memset(digest, 0, sizeof(digest));
    return true;
}

int hv_sep_j804_prepare(void)
{
    const struct sep_hw *hw = sep_hw_get();
    if (!hw || (hw->chip == T8152 && !hv_t8152_policy_armed()))
        return 0;
    if (sep_prepared)
        return 0;

    int chosen = adt_path_offset(adt, "/chosen");
    int mmap_node = adt_path_offset(adt, "/chosen/memory-map");
    int man_node = adt_path_offset(adt, "/chosen/boot-object-manifests");
    if (chosen < 0 || mmap_node < 0 || man_node < 0) {
        printf("HV: %s SEP: missing /chosen nodes; skipping Touch ID\n", hw->name);
        return 0;
    }

    u64 dram_base = 0, dram_size = 0;
    if (ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size)) {
        printf("HV: %s SEP: missing DRAM bounds; skipping Touch ID\n", hw->name);
        return 0;
    }

    u64 sepfw[2] = {0, 0};
    if (ADT_GETPROP_ARRAY(adt, mmap_node, "SEPFW", sepfw) != sizeof(sepfw) || !sepfw[0] ||
        !sepfw[1] || sepfw[0] < dram_base || sepfw[0] > dram_base + dram_size ||
        sepfw[1] > dram_base + dram_size - sepfw[0]) {
        printf("HV: %s SEP: invalid SEPFW carveout; skipping Touch ID\n", hw->name);
        return 0;
    }

    /* Deny SEPFW carveout from Windows Stage-2 on allow-listed T8152. */
    if (hw->chip == T8152)
        (void)hv_t8152_gpu_deny(sepfw[0], ALIGN_UP(sepfw[0] + sepfw[1], SZ_16K),
                                "SEP firmware carveout");

    u64 lpol[2] = {0, 0}, ibot[2] = {0, 0};
    if (ADT_GETPROP_ARRAY(adt, man_node, "lpol", lpol) != sizeof(lpol) || !lpol[0] || !lpol[1] ||
        lpol[1] > 0x7000 || lpol[0] < dram_base || lpol[0] > dram_base + dram_size ||
        lpol[1] > dram_base + dram_size - lpol[0]) {
        printf("HV: %s SEP: missing/invalid lpol manifest; skipping Touch ID\n", hw->name);
        return 0;
    }
    if (ADT_GETPROP_ARRAY(adt, man_node, "ibot", ibot) != sizeof(ibot) || !ibot[0] || !ibot[1] ||
        ibot[1] > 0x7000 || ibot[0] < dram_base || ibot[0] > dram_base + dram_size ||
        ibot[1] > dram_base + dram_size - ibot[0]) {
        printf("HV: %s SEP: missing/invalid ibot manifest; skipping Touch ID\n", hw->name);
        return 0;
    }

    sep_handoff_buf = memalign(SZ_16K, HV_MESA_HANDOFF_SIZE);
    sep_arena_buf = memalign(SZ_16K, HV_MESA_ARENA_SIZE);
    sep_xart_bounce = memalign(SZ_16K, APFS_BLOCK);
    if (!sep_handoff_buf || !sep_arena_buf || !sep_xart_bounce) {
        printf("HV: %s SEP: allocation failed; skipping Touch ID\n", hw->name);
        return 0;
    }
    memset(sep_handoff_buf, 0, HV_MESA_HANDOFF_SIZE);
    memset(sep_xart_bounce, 0, APFS_BLOCK);

    dc_civac_range(sep_arena_buf, HV_MESA_ARENA_SIZE);
    sysop("dsb sy");
    mmu_add_mapping((u64)sep_arena_buf, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE, MAIR_IDX_NORMAL_NC,
                    PERM_RW);
    mmu_flush_own_tlb();
    memset(sep_arena_buf, 0, HV_MESA_ARENA_SIZE);
    dc_civac_range(sep_arena_buf, HV_MESA_ARENA_SIZE);
    sysop("dsb sy");

    struct j804_mesa_handoff *h = (struct j804_mesa_handoff *)sep_handoff_buf;
    h->magic = J804_MESA_HANDOFF_MAGIC;
    h->version = J804_MESA_HANDOFF_VERSION;
    h->sepfw_pa = sepfw[0];
    h->sepfw_size = sepfw[1];
    h->arena_ipa = HV_MESA_ARENA_IPA;
    h->arena_dva = hw->arena_dva;
    h->arena_size = HV_MESA_ARENA_SIZE;
    h->spi_clk_hz = 24000000U;
    h->board_tag = hw->board_tag;
    if (hw->sensor_r3)
        h->flags |= J804_MESA_FLAG_SENSOR_R3;
    if (hw->spi_mode2)
        h->flags |= J804_MESA_FLAG_SPI_MODE2;
    if (hw->cold_boot)
        h->flags |= J804_MESA_FLAG_COLD_BOOT;
    if (hw->sepos13)
        h->flags |= J804_MESA_FLAG_SEPOS13;

    /* Copy lpol and ibot manifests into the 64 KiB RO handoff region. */
    u32 off = 0x1000U;
    memcpy(sep_handoff_buf + off, (const void *)lpol[0], lpol[1]);
    h->lpol_offset = off;
    h->lpol_size = (u32)lpol[1];
    h->flags |= J804_MESA_FLAG_LPOL_VALID;

    off = (u32)ALIGN_UP(off + lpol[1], 16U);
    memcpy(sep_handoff_buf + off, (const void *)ibot[0], ibot[1]);
    h->ibot_offset = off;
    h->ibot_size = (u32)ibot[1];
    h->flags |= J804_MESA_FLAG_IBOT_VALID;

    if (derive_windows_os_uuid(h->win_os_uuid))
        h->flags |= J804_MESA_FLAG_OS_UUID_VALID;

    if (xart_discovered) {
        h->flags |= J804_MESA_FLAG_XART_FOUND;
        h->xart_gl_blocks = (u32)APFS_GL_BLOCKS;
        h->xart_gl_byte_off = xart_gl_byte_off;
        if (xart_write_ok)
            h->flags |= J804_MESA_FLAG_XART_WRITE_OK;
    }

    /* Windows owns the SSD and may write the .gl store itself: publish exactly where. */
    if (xart_discovered && xart_snapshot && xart_snapshot_writable &&
        off + ibot[1] <= J804_MESA_XART_WINDOW_OFFSET && xart_part_first &&
        xart_part_last >= xart_part_first && xart_gl_first_lba >= xart_part_first &&
        xart_gl_first_lba + APFS_GL_BLOCKS - 1 <= xart_part_last &&
        xart_part_last < xart_disk_blocks) {
        struct j804_mesa_xart_window *w =
            (struct j804_mesa_xart_window *)(sep_handoff_buf + J804_MESA_XART_WINDOW_OFFSET);
        w->magic = J804_MESA_XART_WINDOW_MAGIC;
        w->version = J804_MESA_XART_WINDOW_VERSION;
        w->block_size = APFS_BLOCK;
        w->first_lba = xart_gl_first_lba;
        w->blocks = (u32)APFS_GL_BLOCKS;
        memcpy(w->disk_guid, xart_disk_guid, sizeof(w->disk_guid));
        w->disk_blocks = xart_disk_blocks;
        memcpy(w->part_guid, xart_part_guid, sizeof(w->part_guid));
        w->part_first_lba = xart_part_first;
        w->part_last_lba = xart_part_last;
        h->flags |= J804_MESA_FLAG_XART_NATIVE_WINDOW;
        printf("HV: %s SEP: xART native write window published (%u blocks at iSC+0x%lx); "
               "Windows writes it, EL2 never does\n",
               hw->name, (u32)APFS_GL_BLOCKS, xart_gl_byte_off);
    }

    if (hw->chip != T8152) {
        /* Ensure parent SIO/SPI_P/SPI and Mesa power/ready GPIO PMGR domains are awake for Windows. */
        (void)pmgr_adt_power_enable(hw->spi_path);
        (void)pmgr_adt_power_enable(hw->pwr_gpio_path);
        if (hw->ready_gpio_path[0] && strcmp(hw->ready_gpio_path, hw->pwr_gpio_path) != 0)
            (void)pmgr_adt_power_enable(hw->ready_gpio_path);

        if (hv_unmap(ALIGN_DOWN(hw->dart_base, SZ_16K), SZ_16K) < 0 ||
            hv_unmap(ALIGN_DOWN(hw->mbox_phys, SZ_16K), SZ_16K) < 0) {
            printf("HV: %s SEP: failed to unmap dart-sep/asc_mbox from stage 2\n", hw->name);
            return -1;
        }
    }

    int dart_rc = -1;
    switch (hw->dart_kind) {
        case SEP_DART_GEN3:
            dart_rc = sep_map_dart_sid0(hw, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE, h);
            break;
        case SEP_DART_T8110:
            dart_rc = sep_map_t8110_sid0(hw, (u64)sep_arena_buf, h);
            break;
        case SEP_DART_T8020:
        case SEP_DART_T6000:
            dart_rc = sep_map_t8020_sid0(hw, (u64)sep_arena_buf, sepfw[0], sepfw[1], dram_base,
                                         dram_size, h);
            break;
    }
    if (dart_rc < 0) {
        printf("HV: %s SEP: dart-sep SID 0 setup failed; Touch ID disabled this boot\n", hw->name);
        return 0;
    }
    h->flags |= J804_MESA_FLAG_DART_MAPPED;

    dc_civac_range(sep_handoff_buf, HV_MESA_HANDOFF_SIZE);
    sysop("dsb sy");
    if ((hw->chip == T8152 &&
         hv_t8152_allow(HV_MESA_HANDOFF_BASE, (u64)sep_handoff_buf, HV_MESA_HANDOFF_SIZE, true,
                        "Borealis SEP handoff (NTAS00B0)") < 0) ||
        hv_map_hw_ro(HV_MESA_HANDOFF_BASE, (u64)sep_handoff_buf, HV_MESA_HANDOFF_SIZE) < 0) {
        printf("HV: %s SEP: failed to map RO handoff into stage 2\n", hw->name);
        return -1;
    }

    if ((hw->chip == T8152 &&
         hv_t8152_allow(HV_MESA_ARENA_IPA, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE, false,
                        "Borealis SEP DMA arena (NTAS00B0)") < 0) ||
        hv_map_hw(HV_MESA_ARENA_IPA, (u64)sep_arena_buf, HV_MESA_ARENA_SIZE) < 0) {
        printf("HV: %s SEP: failed to map 4 MiB arena into stage 2\n", hw->name);
        return -1;
    }

    /*
     * J804 traps SPI2 (its stage 2 is an allow-list). Elsewhere it stays plain identity-mapped
     * MMIO: a capture frame is ~29 KB through a 16-byte FIFO the sensor fills at 8 MHz, and a
     * trap per register access drains it too slowly, losing bytes.
     */
    if ((hw->chip == T8152 && hv_map_hook(hw->spi_base, sep_spi2_hook, SEP_SPI2_SIZE) < 0) ||
        hv_map_hook(HV_MESA_MBOX_ALIAS_BASE, sep_mbox_hook, HV_MESA_MBOX_ALIAS_SIZE) < 0 ||
        hv_map_hook(HV_MESA_GPIO_ALIAS_BASE, sep_gpio_hook, HV_MESA_GPIO_ALIAS_SIZE) < 0) {
        printf("HV: %s SEP: failed to register Stage-2 hooks\n", hw->name);
        return -1;
    }

    sep_prepared = true;
    printf("HV: %s SEP: Touch ID (NTAS00B0) ready (lpol=%u B, ibot=%u B, xart=%d, write_ok=%d, "
           "native_win=%d, r3=%d, mode2=%d, cold=%d)\n",
           hw->name, h->lpol_size, h->ibot_size, (int)xart_discovered, (int)xart_write_ok,
           (int)((h->flags & J804_MESA_FLAG_XART_NATIVE_WINDOW) != 0U), (int)hw->sensor_r3,
           (int)hw->spi_mode2, (int)hw->cold_boot);
    return 0;
}

#ifdef HV_SEP_J804_HOST_TEST
void hv_sep_j804_host_reset(void)
{
    sep_hw_probed = false;
    sep_hw_valid = false;
    memset(&sep_hw_cached, 0, sizeof(sep_hw_cached));
    sep_prepared = false;
    sep_warm_shmem_sent = false;
    free(sep_handoff_buf);
    sep_handoff_buf = NULL;
    free(sep_arena_buf);
    sep_arena_buf = NULL;
    free(sep_xart_bounce);
    sep_xart_bounce = NULL;
    free(xart_snapshot);
    xart_snapshot = NULL;
    xart_discovered = false;
    xart_write_ok = false;
    xart_writes_armed = false;
    xart_gl_first_lba = 0;
    xart_gl_byte_off = 0;
    xart_snapshot_writable = false;
    xart_native_armed = false;
    sep_mbox_recv_hi_latch = 0;
    sep_mbox_send_lo_latch = 0;
    memset(&sep_kept, 0, sizeof(sep_kept));
}
#endif
