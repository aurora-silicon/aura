/* SPDX-License-Identifier: MIT */

/*
 * The TPM_GUEST back end on the freestanding TCG reference TPM (TPM_ENGINE_LIB=<libtpmengine.a>,
 * TPM_ENGINE_INC=<its include dir>). Built only with
 * TPM_ENGINE_LIB; the stub (tpm_guest_stub.c) stands in otherwise.
 *
 * P1 limits, on purpose: the TPM's NV lives in RAM only (nv_load/nv_save NULL: every boot
 * manufactures a fresh TPM, new seeds, no persistence), and its entropy is a SHA-256 counter
 * generator over a seed the monitor took from the SEP's RNG while preparing the device tree (aura
 * still owns the SEP then); after the hand-off the SEP mailbox is Linux's (D3 3.2: P2 moves it).
 */

#include "../build/build_cfg.h"

#include <string.h>

#include "tpm_engine.h"
#include "tpm_guest_backend.h"
#include "tpm_tis.h"
#include "utils.h"

void aura_sha256(const void *data, size_t size, u8 digest[32]);

/* The monitor's locality: TPM2_Startup and aura's extends run there (PCR0 starts 00..03). */
#define TPMG_LOCALITY 3

static struct {
    u8 key[32];
    u64 counter;
    bool seeded;
} rng;

static int tpmg_entropy(void *ctx, uint8_t *buf, size_t len)
{
    UNUSED(ctx);
    if (!rng.seeded)
        return -1;
    while (len) {
        struct {
            u8 key[32];
            u64 counter, time;
        } in;
        u8 out[32];
        memcpy(in.key, rng.key, sizeof(in.key));
        in.counter = rng.counter++;
        in.time = mrs(CNTPCT_EL0);
        aura_sha256(&in, sizeof(in), out);
        size_t n = len < sizeof(out) ? len : sizeof(out);
        memcpy(buf, out, n);
        buf += n;
        len -= n;
    }
    return 0;
}

static uint64_t tpmg_ms(void *ctx)
{
    UNUSED(ctx);
    return mrs(CNTPCT_EL0) / (mrs(CNTFRQ_EL0) / 1000);
}

static void tpmg_debug(void *ctx, const char *msg)
{
    UNUSED(ctx);
    printf("TPMG[engine]: %s\n", msg);
}

static void tpmg_fatal(void *ctx, const char *msg)
{
    UNUSED(ctx);
    printf("TPMG[engine]: FATAL %s; this CPU stops\n", msg);
    while (1)
        sysop("wfe");
}

/* The monitor's rules over the guest's commands (D3 2.5), P1 subset: the guest may not replace
 * the endorsement or platform seeds nor change the PCR banks (U-Boot's log check needs SHA-256
 * only). The engine answers a refused command with the code returned here. */
#define TPM_CC_HIERARCHY_CONTROL     0x121U
#define TPM_CC_CHANGE_EPS            0x124U
#define TPM_CC_CHANGE_PPS            0x125U
#define TPM_CC_CLEAR                 0x126U
#define TPM_CC_HIERARCHY_CHANGE_AUTH 0x129U
#define TPM_CC_PCR_ALLOCATE          0x12bU
#define TPM_CC_SHUTDOWN              0x145U
#define TPM_CC_READ_PUBLIC           0x173U
#define TPM_RH_ENDORSEMENT           0x4000000bU
#define TPM_RH_PLATFORM              0x4000000cU
#define TPM_RC_COMMAND_CODE          0x143U
#define TPM_RC_HANDLE                0x08bU

static u32 tpmg_protected_handle;

static u32 tpmg_be32(const u8 *p)
{
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3];
}

void tpmg_backend_protect_handle(u32 handle)
{
    tpmg_protected_handle = handle;
}

static uint32_t tpmg_filter(void *ctx, uint8_t locality, uint32_t cc, const uint8_t *cmd,
                            size_t len)
{
    UNUSED(ctx);
    if (locality == TPMG_LOCALITY)
        return 0; /* the monitor's own */
    if (cc == TPM_CC_CHANGE_EPS || cc == TPM_CC_CHANGE_PPS || cc == TPM_CC_PCR_ALLOCATE ||
        cc == TPM_CC_CLEAR || cc == TPM_CC_HIERARCHY_CONTROL || cc == TPM_CC_SHUTDOWN) {
        printf("TPMG[engine]: guest command 0x%x refused\n", cc);
        return TPM_RC_COMMAND_CODE;
    }
    if (cc == TPM_CC_HIERARCHY_CHANGE_AUTH && len >= 14) {
        u32 h = tpmg_be32(cmd + 10);
        if (h == TPM_RH_ENDORSEMENT || h == TPM_RH_PLATFORM) {
            printf("TPMG[engine]: guest HierarchyChangeAuth(0x%x) refused\n", h);
            return TPM_RC_HANDLE;
        }
    }
    if (tpmg_protected_handle != 0 && cc != TPM_CC_READ_PUBLIC && len >= 14) {
        if (tpmg_be32(cmd + 10) == tpmg_protected_handle ||
            (len >= 18 && tpmg_be32(cmd + 14) == tpmg_protected_handle)) {
            printf("TPMG[engine]: guest access to EL2 AK 0x%x (cc=0x%x) refused\n",
                   tpmg_protected_handle, cc);
            return TPM_RC_HANDLE;
        }
    }
    return 0;
}

static const struct tpm_engine_callbacks tpmg_cb = {
    .get_entropy = tpmg_entropy,
    .monotonic_ms = tpmg_ms,
    .debug_print = tpmg_debug,
    .fatal = tpmg_fatal,
    .command_filter = tpmg_filter,
};

/* TPM2_HierarchyChangeAuth(TPM_RH_PLATFORM, random): the platform hierarchy is the monitor's, and
 * nobody keeps the value, so nothing after this step can use it. */
static int tpmg_lock_platform(void)
{
    static const u8 hdr[27] = {
        0x80, 0x02,             /* TPM_ST_SESSIONS */
        0,    0,    0,    61,   /* commandSize */
        0,    0,    0x01, 0x29, /* TPM_CC_HierarchyChangeAuth */
        0x40, 0,    0,    0x0c, /* authHandle TPM_RH_PLATFORM */
        0,    0,    0,    9,    /* authorizationSize */
        0x40, 0,    0,    0x09, /* TPM_RS_PW */
        0,    0,                /* nonceCaller: empty */
        0,                      /* sessionAttributes */
        0,    0,                /* hmac: the (empty) platform password */
    };
    u8 cmd[61], rsp[64] = {0};
    size_t rsp_len = 0;

    memcpy(cmd, hdr, sizeof(hdr));
    cmd[27] = 0; /* newAuth: 32 random bytes */
    cmd[28] = 32;
    if (tpmg_entropy(NULL, cmd + 29, 32))
        return -1;
    int ret = tpm_engine_execute(TPMG_LOCALITY, cmd, sizeof(cmd), rsp, sizeof(rsp), &rsp_len);
    memset(cmd + 29, 0, 32);
    if (ret || rsp_len < 10 || rsp[6] || rsp[7] || rsp[8] || rsp[9]) {
        printf("TPMG[engine]: platform auth change failed (%d, rc %02x%02x%02x%02x)\n", ret, rsp[6],
               rsp[7], rsp[8], rsp[9]);
        return -1;
    }
    return 0;
}

int tpmg_backend_init(const u8 seed[32], u8 *startup_locality)
{
    u32 rc = 0;
    int ret;

    *startup_locality = 0;
    memcpy(rng.key, seed, sizeof(rng.key));
    rng.seeded = true;
    if ((ret = tpm_engine_init(&tpmg_cb)) || (ret = tpm_engine_power_on())) {
        printf("TPMG[engine]: init/power-on failed (%d)\n", ret);
        return -1;
    }
    tpm_tis_init(0, 0);
    ret = tpm_engine_startup(TPMG_LOCALITY, TPM_ENGINE_SU_CLEAR, &rc);
    if (ret) {
        printf("TPMG[engine]: TPM2_Startup failed (%d, rc 0x%x)\n", ret, rc);
        return -1;
    }
    *startup_locality = TPMG_LOCALITY;
    /* The platform hierarchy is not the guest's (D3 2.5). Without that, no TPM for it. */
    if (tpmg_lock_platform())
        return -1;
    return 0;
}

int tpmg_backend_extend(unsigned pcr, const u8 digest[32])
{
    u32 rc = 0;
    int ret = tpm_engine_pcr_extend(TPMG_LOCALITY, pcr, TPM_ENGINE_ALG_SHA256, digest, 32, &rc);
    if (ret)
        printf("TPMG[engine]: extend PCR%u failed (%d, rc 0x%x)\n", pcr, ret, rc);
    return ret;
}

int tpmg_backend_exec(u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp, size_t rsp_cap,
                      size_t *rsp_len)
{
    return tpm_engine_execute(locality, cmd, cmd_len, rsp, rsp_cap, rsp_len);
}

u64 tpmg_backend_tis_read(u32 off, unsigned size)
{
    return tpm_tis_mmio_read(off, size);
}

void tpmg_backend_tis_write(u32 off, unsigned size, u64 val)
{
    tpm_tis_mmio_write(off, size, val);
}

const char *tpmg_backend_name(void)
{
    return "tcg-ref";
}
