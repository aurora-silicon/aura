/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../config.h"

#include "adt.h"
#include "adt_gpio.h"
#include "afk.h"
#include "dcp.h"
#include "firmware.h"
#include "malloc.h"
#include "pmgr.h"
#include "rtkit.h"
#include "smc.h"
#include "string.h"
#include "utils.h"

#include "dcp/dptx_phy.h"

struct adt_function_smc_gpio {
    u32 phandle;
    char four_cc[4];
    u32 gpio;
    u32 unk;
};

/* The pcon power enable can also be pKW8("pcIO", lo, hi): an eight-byte SMC
 * write of (hi << 32) | lo | level (t8152 J873, t6050 J873s ADTs). The pKW4
 * form above (t8132, t6040, t6041 ADTs) names an SMC GPIO key instead. */
struct adt_function_smc_pw8 {
    u32 phandle;
    char four_cc[4];
    u32 key;
    u32 lo;
    u32 hi;
};

/*
 * How long a legacy-mailbox DCP may take to report IOP power after its endpoint map. Working DCPs
 * report it well inside this; the margin follows the 6 s an M4 ANS needed (rtkit.c), and it is far
 * inside the 178 s boot watchdog.
 */
#define DCP_IOP_POWER_TIMEOUT_US (6 * USEC_PER_SEC)

/* The ADT stores the function name byte-reversed: "pKW8" reads "8WKp". */
static const struct adt_function_smc_pw8 *dcp_adt_pw8(int node, const char *name)
{
    u32 size;
    const struct adt_function_smc_pw8 *fn = adt_getprop(adt, node, name, &size);

    if (!fn || size != sizeof(*fn) || memcmp(fn->four_cc, "8WKp", 4))
        return NULL;
    return fn;
}

/* T8152 PMGR2 PSD service blocks (as in t8152-j873-gpu.dtsi): request at
 * +0x90, acknowledge bit 0 at +0xbc, state at +0x80 (read after the ACK)
 * with the current power state in bits 2:0, 0 when powered and 6 idle. */
#define T8152_PSD_BASE      0x303a10000
#define T8152_PSD_STRIDE    0x100
#define T8152_PSD_STATE     0x80
#define T8152_PSD_STATE_CUR GENMASK(2, 0)
#define T8152_PSD_REQUEST   0x90
#define T8152_PSD_ACK       0xbc

static int t8152_psd_power_on(u32 service)
{
    u64 base = T8152_PSD_BASE + service * T8152_PSD_STRIDE;

    if (!t8152_psd_state(service))
        return 0;
    write32(base + T8152_PSD_REQUEST, 0);
    if (poll32(base + T8152_PSD_ACK, 1, 1, 1000000)) {
        printf("dcp: PSD service %u did not acknowledge power on\n", service);
        return -1;
    }
    u32 state = t8152_psd_state(service);
    printf("dcp: PSD service %u state %u\n", service, state);
    return state ? -1 : 0;
}

/* A T8152 PSD service's current state, 0 when powered. Read only. */
u32 t8152_psd_state(u32 service)
{
    return FIELD_GET(T8152_PSD_STATE_CUR,
                     read32(T8152_PSD_BASE + service * T8152_PSD_STRIDE + T8152_PSD_STATE));
}

static char dcp_pmgr_dev[16] = "DISP0_CPU0";
static u32 dcp_die;

/* Set when the last dcp_init() found its DCP's CPU domain left under hardware control: the boot
 * loader started that DCP, so its power state is not written and it is not reset. */
static bool dcp_power_inherited;

/* Set when a DCP did not stop. Its buffers and mappings are kept, and the next
 * stage must not be entered while the firmware may still use them. */
static bool dcp_running;

static void dcp_mark_running(void)
{
    printf("dcp: firmware did not stop; keeping its buffers and mappings\n");
    dcp_running = true;
}

bool dcp_left_running(void)
{
    return dcp_running;
}

/* Set when the last dcp_init() booted the DCP's RTKit, failed a later step and
 * quiesced it again. */
static bool dcp_init_quiesced;

bool dcp_init_left_quiesced(void)
{
    return dcp_init_quiesced;
}

/*
 * The level of the converter's HPD pin (ADT function-hdmi_hpd): 1 when a sink asserts it, 0 when
 * it does not, -1 when that cannot be told. The pin belongs to its controller's owner (it is an
 * interrupt input there), so it is only read, never reconfigured.
 *
 * A sink raises HPD only after it sees the connector's +5 V, and a slow one (a TV in standby, a
 * monitor waking its scaler, or a +5 V-powered capture device) takes a while to. So a low pin
 * means "no sink" only when the 5 V was already on before this stage switched it on; when this
 * stage has just turned it on, or its state could not be read, wait briefly for HPD to rise
 * before telling the DCP firmware to probe the link, and treat a remaining low level as unknown.
 * With another display lit, this one is not needed: a sink that is slower still is left to the OS.
 */
int dcp_hdmi_hpd_level(dcp_dev_t *dcp, bool needed)
{
    u32 cfg;

    if (!dcp->hpd_pin.reg)
        return -1;

    int level = adt_gpio_pin_sample(&dcp->hpd_pin, &cfg);
    if (level < 0) {
        printf("dcp: HPD pin is not a readable input (0x%08x), level unknown\n", cfg);
        return -1;
    }
    if (!level && !dcp->hdmi_5v_was_on) {
        for (int i = 0; i < 100 && !level; i++) {
            mdelay(20);
            level = adt_gpio_pin_sample(&dcp->hpd_pin, &cfg);
            if (level < 0)
                return -1;
        }
    }
    printf("dcp: HPD pin 0x%08x: %s, HDMI 5 V %s\n", cfg, level ? "asserted" : "not asserted",
           dcp->hdmi_5v_was_on ? "on before this stage" : "switched on by this stage");
    if (!level && !dcp->hdmi_5v_was_on && needed)
        return -1;
    return level;
}

static int dcp_hdmi_dptx_init(dcp_dev_t *dcp, const display_config_t *cfg)
{
    dcp->hdmi_5v_was_on = false;
    if (cfg->dp2hdmi_gpio[0]) {
        int node = adt_path_offset(adt, cfg->dp2hdmi_gpio);
        if (node < 0) {
            printf("dcp: failed to find dp2hdmi-gpio node '%s'\n", cfg->dp2hdmi_gpio);
            return -1;
        }
        dcp->dp2hdmi = true;
        int hpd = adt_gpio_function_pin(adt, node, "function-hdmi_hpd", &dcp->hpd_pin);
        dcp->hpd_on_ap = hpd <= 0;
        if (hpd)
            dcp->hpd_pin.reg = 0;
        if (hpd < 0)
            printf("dcp: function-hdmi_hpd is not an AP gpio pin, its level stays unread\n");
        struct adt_function_smc_gpio dp2hdmi_pwr, hdmi_pwr;
        /* Take the SMC key-write path when the ADT function says pKW8, on any chip. */
        const struct adt_function_smc_pw8 *pw8_dp2hdmi =
            dcp_adt_pw8(node, "function-dp2hdmi_pwr_en");

        if (pw8_dp2hdmi) {
            const struct adt_function_smc_pw8 *pw8_hdmi = dcp_adt_pw8(node, "function-hdmi_pwr_en");
            smc_dev_t *smc = smc_init();
            if (smc) {
                int r1 = smc_write_u64(smc, pw8_dp2hdmi->key,
                                       ((u64)pw8_dp2hdmi->hi << 32) | pw8_dp2hdmi->lo | 1);
                int r2 = -1;
                if (pw8_hdmi)
                    r2 = smc_write_u64(smc, pw8_hdmi->key,
                                       ((u64)pw8_hdmi->hi << 32) | pw8_hdmi->lo | 1);
                else
                    printf("dcp: function-hdmi_pwr_en is not a pKW8 like dp2hdmi_pwr_en\n");
                if (r1 || r2)
                    printf("dcp: pcon power failed: dp2hdmi=%d hdmi=%d\n", r1, r2);
                smc_shutdown(smc);
            } else {
                printf("dcp: failed to initialize SMC for pcon power\n");
            }
        } else {
            int err = adt_getprop_copy(adt, node, "function-dp2hdmi_pwr_en", &dp2hdmi_pwr,
                                       sizeof(dp2hdmi_pwr));
            if (err < 0)
                printf("dcp: failed to get dp2hdmi_pwr_en gpio\n");
            else
                dcp->dp2hdmi_pwr_gpio = dp2hdmi_pwr.gpio;
            err = adt_getprop_copy(adt, node, "function-hdmi_pwr_en", &hdmi_pwr, sizeof(hdmi_pwr));
            if (err < 0)
                printf("dcp: failed to get hdmi_pwr_en gpio\n");
            else
                dcp->hdmi_pwr_gpio = hdmi_pwr.gpio;

            if (dcp->dp2hdmi_pwr_gpio && dcp->hdmi_pwr_gpio) {
                smc_dev_t *smc = smc_init();
                if (smc) {
                    /* Whether the connector's 5 V was already on decides what the HPD pin means:
                     * its SMC gpio's output latch, queried without changing it */
                    u32 was;
                    int r = smc_rw_u32(smc, dcp->hdmi_pwr_gpio, SMC_GPIO_CMD_OUTPUT, &was);
                    dcp->hdmi_5v_was_on = !r && (was & 1);
                    if (r)
                        printf("dcp: HDMI 5 V state unknown (%d)\n", r);
                    else
                        printf("dcp: HDMI 5 V before this stage: 0x%x\n", was);
                    smc_write_u32(smc, dcp->dp2hdmi_pwr_gpio, 0x800001);
                    smc_write_u32(smc, dcp->hdmi_pwr_gpio, 0x800001);
                    smc_shutdown(smc);
                }
            }
        }
    } else {
        dcp->hpd_on_ap = true;
        dcp->hpd_pin.reg = 0;
    }

    dcp->die = cfg->die;

    dcp->phy = dptx_phy_init(cfg->dptx_phy, cfg->dcp_index);
    if (!dcp->phy) {
        printf("dcp: failed to init (lp)dptx-phy '%s'\n", cfg->dptx_phy);
        return -1;
    }

    dcp->dpav_ep = dcp_dpav_init(dcp);
    if (!dcp->dpav_ep) {
        printf("dcp: failed to initialize dpav endpoint\n");
        return -1;
    }

    dcp->dptx_ep = dcp_dptx_init(dcp, cfg->num_dptxports);
    if (!dcp->dptx_ep) {
        printf("dcp: failed to initialize dptx-port endpoint\n");
        dcp_dpav_shutdown(dcp->dpav_ep);
        return -1;
    }

    /*
     * The firmware announces which message format its dptx-port service speaks. The AFKv2
     * format is the same on every firmware that has it. The older format's layouts were only
     * checked against the 13.5 firmware, so other firmware with that format is not driven.
     */
    if (!dcp_dptx_is_afkv2(dcp->dptx_ep) && os_firmware.version != V13_5) {
        printf("dcp: dptx-port uses the pre-AFKv2 format, checked on 13.5 firmware only\n");
        dcp_dptx_shutdown(dcp->dptx_ep);
        dcp_dpav_shutdown(dcp->dpav_ep);
        return -1;
    }

#ifdef RTKIT_SYSLOG
    // start system endpoint when extended logging is requested
    dcp->system_ep = dcp_system_init(dcp);
    if (!dcp->system_ep) {
        printf("dcp: failed to initialize system endpoint\n");
        dcp_dptx_shutdown(dcp->dptx_ep);
        dcp_dpav_shutdown(dcp->dpav_ep);
        return -1;
    }

    dcp_system_set_property_u64(dcp->system_ep, "gAFKConfigLogMask", 0xffff);
#endif

    return 0;
}

/*
 * Whether the firmware has to be told about HPD. When the converter's HPD reaches an AP gpio
 * (function-hdmi_hpd on its dp2hdmi-gpio node) instead of the phy, a dptx-port service that speaks
 * AFKv2 brings the port up only once the AP reports HPD. The older format never needed it.
 */
bool dcp_dptx_needs_ap_hpd(dcp_dev_t *dcp)
{
    return dcp->hpd_on_ap && dcp_dptx_is_afkv2(dcp->dptx_ep);
}

int dcp_connect_dptx(dcp_dev_t *dcp)
{
    if (dcp->dptx_ep && dcp->phy) {
        return dcp_dptx_connect(dcp->dptx_ep, dcp->phy, dcp->die, 0);
    }

    return 0;
}

int dcp_work(dcp_dev_t *dcp)
{
    return afk_epic_work(dcp->afk, -1);
}

/* Is entry @index of the ';'-separated ADT segment-names list exactly @name? */
static bool seg_name_is(const char *names, u32 names_len, unsigned int index, const char *name)
{
    if (!names)
        return false;
    u32 pos = 0;
    for (unsigned int i = 0; i < index; i++) {
        while (pos < names_len && names[pos] && names[pos] != ';')
            pos++;
        if (pos >= names_len || names[pos] != ';')
            return false;
        pos++;
    }
    size_t len = strlen(name);
    return pos + len <= names_len && !memcmp(names + pos, name, len) &&
           (pos + len == names_len || names[pos + len] == ';' || !names[pos + len]);
}

static int dcp_create_firmware_mappings(const display_config_t *cfg, dcp_dev_t *dcp)
{
    int created = 0;
    int dcp_node = adt_path_offset(adt, cfg->dcp);
    int node = adt_first_child_offset(adt, dcp_node);
    if (node < 0) {
        printf("dcp: iop-dcp*-nub not found!\n");
        return -1;
    }

    u64 asc_dram_mask;
    if (ADT_GETPROP(adt, node, "asc-dram-mask", &asc_dram_mask) < 0)
        asc_dram_mask = 0;

    const struct adt_segment_ranges *seg;
    u32 segments_len;

    seg = adt_getprop(adt, node, "segment-ranges", &segments_len);
    unsigned int count = segments_len / sizeof(*seg);
    u32 names_len = 0;
    const char *names = adt_getprop(adt, node, "segment-names", &names_len);

    for (unsigned int i = 0; i < count; i++) {
        u64 iova = seg[i].remap & ~asc_dram_mask;
        if (dart_translate_silent(dcp->dart_dcp, iova))
            continue;

        /* On M6, iBoot maps every segment the firmware needs into the locked
         * DCP DART except the __OS_LOG buffer, which it places right after the
         * boot object without a mapping (remap == phys). The log is optional
         * (chainload drops it for XNU), and chainload stages the next image in
         * that memory, so do not grant the firmware DMA into it. */
        if (dart_is_locked(dcp->dart_dcp) && seg_name_is(names, names_len, i, "__OS_LOG")) {
            printf("dcp: Leaving unmapped segment #%u __OS_LOG to the locked DART\n", i);
            continue;
        }

        size_t len = ALIGN_UP(seg[i].size, SZ_16K);
        u32 flags = i == 0 ? 0b0100 : 0; // TEXT gets this bit set?
        printf("dcp: Mapping segment #%u %lx -> %lx [%lx]\n", i, iova, seg[i].phys, len);
        if (dart_map_flags(dcp->dart_dcp, iova, (void *)seg[i].phys, len, flags)) {
            printf("dcp: Failed to map segment\n");
            return -1;
        }
        created++;
    }

    return created;
}

dcp_dev_t *dcp_init(const display_config_t *cfg)
{
    u32 sid;

    dcp_init_quiesced = false;
    dcp_power_inherited = false;

    if (cfg && cfg->dptx_phy[0]) {
        strncpy(dcp_pmgr_dev, cfg->pmgr_dev, sizeof(dcp_pmgr_dev));
        dcp_die = cfg->die;
        /* A DCP the boot loader started has its CPU domain targeted on with AUTO_ENABLE, the
         * hardware gating it while the controller idles. Taking that domain over (clearing
         * AUTO_ENABLE, or a reset) raises an asynchronous SError, so leave it as it is. */
        dcp_power_inherited = pmgr_power_is_auto(dcp_die, dcp_pmgr_dev) == 1;
        if (dcp_power_inherited) {
            printf("dcp: %s: %s left on under hardware control; keeping its power state\n",
                   cfg->dcp, dcp_pmgr_dev);
        } else if (pmgr_adt_power_enable(cfg->dcp) < 0) {
            pmgr_power_on(dcp_die, cfg->pmgr_dev);
            if (!strcmp(cfg->dcp, "/arm-io/dcpext"))
                pmgr_adt_power_enable("/arm-io/dispext0");
        }
        int phy_node = adt_path_offset(adt, cfg->dptx_phy);
        if (phy_node >= 0 && adt_is_compatible(adt, phy_node, "dptx-phy,t8152")) {
            /* The T8152 dptx-phy node lists gate 5 in power-gates, which is
             * an E-core, not the phy's PMGR device. Enabling it leaves the
             * phy gated and the first register access aborts. */
            if (pmgr_power_on(dcp_die, "DPTX_PHY") < 0) {
                printf("dcp: failed to power DPTX_PHY\n");
                return NULL;
            }
            /* On PMGR2 that gate is a PSD service, as the GPU's sgx/gfx-asc
             * gates are. It idles at state 6 until requested; the register
             * interface works without it, the transmitter does not. */
            u32 gate;
            if (ADT_GETPROP(adt, phy_node, "power-gates", &gate) < 0 ||
                t8152_psd_power_on(gate) < 0) {
                printf("dcp: failed to power dptx-phy PSD service\n");
                return NULL;
            }
        } else {
            pmgr_adt_power_enable(cfg->dptx_phy);
        }
        mdelay(25);
    }

    int dart_node = adt_path_offset(adt, cfg->dcp_dart);
    int node = adt_first_child_offset(adt, dart_node);
    if (node < 0) {
        printf("dcp: mapper-dcp* not found!\n");
        return NULL;
    }
    if (ADT_GETPROP(adt, node, "reg", &sid) < 0) {
        printf("dcp: failed to read dart stream ID!\n");
        return NULL;
    }

    dcp_dev_t *dcp = calloc(1, sizeof(dcp_dev_t));
    if (!dcp)
        return NULL;

    dcp->dart_dcp = dart_init_adt_display(cfg->dcp_dart, 0, sid);
    if (!dcp->dart_dcp) {
        printf("dcp: failed to initialize DCP DART\n");
        goto out_free;
    }
    u64 vm_base = dart_vm_base(dcp->dart_dcp);
    dart_setup_pt_region(dcp->dart_dcp, cfg->dcp_dart, sid, vm_base);

    dcp->dart_disp = dart_init_adt_display(cfg->disp_dart, 0, 0);
    if (!dcp->dart_disp) {
        printf("dcp: failed to initialize DISP DART\n");
        goto out_dart_dcp;
    }
    // set disp0's page tables at dart-dcp's vm-base
    dart_setup_pt_region(dcp->dart_disp, cfg->disp_dart, 0, vm_base);

    dcp->iovad_dcp = iovad_init(vm_base + 0x10000000, vm_base + 0x20000000);

    int ret = dcp_create_firmware_mappings(cfg, dcp);
    if (ret < 0) {
        printf("dcp: failed to create firmware mappings\n");
        goto out_iovad;
    }
    if (ret > 0 && !dcp_power_inherited) {
        pmgr_reset(dcp_die, dcp_pmgr_dev);
    }

    dcp->asc = asc_init(cfg->dcp);
    if (!dcp->asc) {
        printf("dcp: failed to initialize ASC\n");
        goto out_iovad;
    }

    dcp->rtkit = rtkit_init("dcp", dcp->asc, dcp->dart_dcp, dcp->iovad_dcp, NULL, false);
    if (!dcp->rtkit) {
        printf("dcp: failed to initialize RTKit\n");
        goto out_iovad;
    }

    printf("dcp: starting RTKit on %s (CPU %s, status 0x%x)\n", cfg->dcp,
           asc_cpu_running(dcp->asc) ? "started" : "stopped", asc_cpu_status(dcp->asc));

    /*
     * Keep unqualified ASCWrap-v8 firmware from trapping startup in a wait. On the legacy mailbox
     * bound the IOP power report too: a DCP that never sends it (T6050 J775c, aura#584) would
     * otherwise hold Stage 1 there until a reset. Giving up stops the CPU and drains stale
     * mailbox traffic (and resets PMGR when power was not inherited) before tearing down the
     * DARTs, leaving the display off so Stage 2 can start cold — unless DCP already claimed aura
     * heap buffers before timing out (out_running still blocks handoff in display_shutdown() for
     * DMA safety).
     */
    bool booted = asc_is_v8(dcp->asc) ? rtkit_boot_timed(dcp->rtkit, 2000000)
                                      : rtkit_boot_bounded(dcp->rtkit, DCP_IOP_POWER_TIMEOUT_US);
    if (!booted) {
        printf("dcp: failed to boot RTKit\n");
        if (rtkit_has_owned_buffers(dcp->rtkit))
            goto out_running;
        rtkit_stop(dcp->rtkit);
        if (!dcp_power_inherited)
            pmgr_reset(dcp_die, dcp_pmgr_dev);
        rtkit_free(dcp->rtkit);
        goto out_iovad;
    }

    dcp->afk = afk_epic_init(dcp->rtkit);
    if (!dcp->afk) {
        printf("dcp: failed to initialize AFK\n");
        goto out_rtkit;
    }

    if (cfg && cfg->dptx_phy[0]) {
        int ret = dcp_hdmi_dptx_init(dcp, cfg);
        if (ret < 0)
            goto out_afk;
    }

    return dcp;

out_afk:
    if (afk_epic_shutdown(dcp->afk) < 0)
        goto out_running;
out_rtkit:
    if (!rtkit_quiesce(dcp->rtkit))
        goto out_running;
    dcp_init_quiesced = true;
    rtkit_free(dcp->rtkit);
out_iovad:
    iovad_shutdown(dcp->iovad_dcp, dcp->dart_dcp);
    dart_shutdown(dcp->dart_disp);
out_dart_dcp:
    dart_shutdown(dcp->dart_dcp);
out_free:
    free(dcp);
    return NULL;
out_running:
    dcp_mark_running();
    return NULL;
}

/*
 * Stop every AFK endpoint but leave RTKit running, with its buffers and DART mappings: the next
 * owner adopts the running core and starts the endpoints again. An interface whose endpoint
 * stopped is freed; one that did not stays allocated and keeps its AFK endpoint, so
 * afk_epic_live_endpoints() still reports it. The AFK context goes once every endpoint has
 * stopped (afk_epic_shutdown() frees it), and is then no longer referenced. -1 if any did not
 * stop.
 */
int dcp_handoff(dcp_dev_t *dcp)
{
    int ret = 0;
    if (dcp_system_shutdown(dcp->system_ep) < 0)
        ret = -1;
    else
        dcp->system_ep = NULL;
    if (dcp_dptx_shutdown(dcp->dptx_ep) < 0)
        ret = -1;
    else
        dcp->dptx_ep = NULL;
    if (dcp_dpav_shutdown(dcp->dpav_ep) < 0)
        ret = -1;
    else
        dcp->dpav_ep = NULL;
    if (afk_epic_shutdown(dcp->afk) < 0)
        ret = -1;
    else
        dcp->afk = NULL;
    return ret;
}

static bool dcp_handed_on;

/*
 * Hand a running DCP on to the next stage: its endpoints stopped (dcp_handoff()), RTKit, its
 * buffers and DART mappings and the scanout left running. It counts as running from here on, so
 * it is not started again and the next stage keeps its memory (kboot reserves the heap).
 */
static struct rtkit_live_state dcp_live_state;
static bool dcp_live_state_valid;

int dcp_hand_on(dcp_dev_t *dcp)
{
    /* Stopping the endpoints changes neither the endpoint map nor the system buffers. */
    dcp_live_state_valid = rtkit_get_live_state(dcp->rtkit, &dcp_live_state);
    int ret = dcp_handoff(dcp);
    dcp_running = true;
    dcp_handed_on = !ret;
    return ret;
}

bool dcp_handed_on_live(void)
{
    return dcp_handed_on;
}

/* The RTKit session of the DCP handed on running, if this stage negotiated it. */
const struct rtkit_live_state *dcp_live_rtkit_state(void)
{
    return dcp_handed_on && dcp_live_state_valid ? &dcp_live_state : NULL;
}

int dcp_shutdown(dcp_dev_t *dcp, bool sleep)
{
    /* The ASCWrap-v8 sleep path needs a PMGR2 reset, which is not implemented
     * yet. Quiescing has a working RTKit wake/renegotiation path on T8152. */
    if (sleep && asc_is_v8(dcp->asc)) {
        printf("dcp: using quiesce instead of sleep without PMGR2 reset\n");
        sleep = false;
    }
    /* dcp/dcp0 on desktop M2 and M2 Pro/Max devices do not wake from sleep */
    if (sleep && dcp->dptx_ep && !strcmp(dcp_pmgr_dev, "DISP0_CPU0")) {
        printf("dcp: using quiesce instead of sleep on primary desktop DCP (%s)\n", dcp_pmgr_dev);
        sleep = false;
    }
    /* An interface whose endpoint did not stop stays allocated and attached,
     * since its callbacks can still run while another endpoint is polled. */
    int ret = 0;
    if (dcp_system_shutdown(dcp->system_ep) < 0)
        ret = -1;
    else
        dcp->system_ep = NULL;
    if (dcp_dptx_shutdown(dcp->dptx_ep) < 0)
        ret = -1;
    else
        dcp->dptx_ep = NULL;
    if (dcp_dpav_shutdown(dcp->dpav_ep) < 0)
        ret = -1;
    else
        dcp->dpav_ep = NULL;
    /* The DPTX ports use the PHY until their endpoint has stopped. */
    if (!dcp->dptx_ep) {
        dptx_phy_shutdown(dcp->phy);
        dcp->phy = NULL;
    }
    /* The firmware may still use every buffer and mapping below until it has
     * stopped, so keep them all and report the failure. */
    if (ret < 0 || afk_epic_shutdown(dcp->afk) < 0) {
        dcp_mark_running();
        return -1;
    }
    if (!(sleep ? rtkit_sleep(dcp->rtkit) : rtkit_quiesce(dcp->rtkit))) {
        dcp_mark_running();
        return -1;
    }
    if (sleep && !dcp_power_inherited)
        pmgr_reset(dcp_die, dcp_pmgr_dev);
    rtkit_free(dcp->rtkit);
    dart_shutdown(dcp->dart_disp);
    iovad_shutdown(dcp->iovad_dcp, dcp->dart_dcp);
    dart_shutdown(dcp->dart_dcp);
    free(dcp);

    return 0;
}
