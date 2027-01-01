/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "adt.h"
#include "assert.h"
#include "malloc.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"

#define SMC_READ_KEY         0x10
#define SMC_WRITE_KEY        0x11
#define SMC_GET_KEY_BY_INDEX 0x12
#define SMC_GET_KEY_INFO     0x13
#define SMC_INITIALIZE       0x17
#define SMC_NOTIFICATION     0x18
#define SMC_RW_KEY           0x20

#define SMC_MSG_TYPE GENMASK(7, 0)
#define SMC_MSG_ID   GENMASK(15, 12)

#define SMC_WRITE_KEY_WSIZE GENMASK(31, 24)
#define SMC_WRITE_KEY_SIZE  GENMASK(23, 16)
#define SMC_WRITE_KEY_KEY   GENMASK(63, 32)

#define SMC_RESULT_RESULT GENMASK(7, 0)
#define SMC_RESULT_ID     GENMASK(15, 12)
#define SMC_RESULT_SIZE   GENMASK(31, 16)
#define SMC_RESULT_VALUE  GENMASK(63, 32)

#define SMC_NUM_IDS 16

#define SMC_ENDPOINT 0x20

/* Minimum usable SMC shared-memory window inside the SMC SRAM aperture (matches Linux macsmc.c). */
#define SMC_SHMEM_SIZE 0x1000UL

struct smc_dev {
    asc_dev_t *asc;
    rtkit_dev_t *rtkit;

    void *shmem;
    u64 sram_base;
    u64 sram_size;
    u32 msgid;

    bool outstanding[SMC_NUM_IDS];
    u64 ret[SMC_NUM_IDS];
    u32 timeout_usec;
    bool adopted;
};

/*
 * Every Apple Silicon SoC describes the SMC's own SRAM carveout via region-base and
 * region-size on /arm-io/smc/iop-smc-nub (the first child of /arm-io/smc).
 */
static bool smc_get_sram_range(asc_dev_t *asc, u64 *base_out, u64 *size_out)
{
    int nub = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub");
    if (nub < 0)
        nub = asc_get_iop_node(asc);
    if (nub < 0)
        return false;

    u64 base = 0, size = 0;
    if (ADT_GETPROP(adt, nub, "region-base", &base) < 0 ||
        ADT_GETPROP(adt, nub, "region-size", &size) < 0)
        return false;
    if (!base || size < SMC_SHMEM_SIZE || base > UINT64_MAX - size)
        return false;

    *base_out = base;
    *size_out = size;
    return true;
}

static bool smc_shmem_valid(const smc_dev_t *smc, u64 addr)
{
    if (!addr || (addr & 3ULL) || smc->sram_size < SMC_SHMEM_SIZE)
        return false;
    return addr >= smc->sram_base && addr - smc->sram_base <= smc->sram_size - SMC_SHMEM_SIZE;
}

static void smc_handle_msg(smc_dev_t *smc, u64 msg)
{
    u8 result = FIELD_GET(SMC_RESULT_RESULT, msg);
    if (!smc->shmem) {
        /*
         * Ignore async notifications (low byte 0x18) while waiting for SMC_INITIALIZE's
         * shared-memory base address. When adopting a live guest SMC session, a late reply
         * to an older guest command (result 0 in bits 7:0, value in bits 63:32) can arrive
         * first, so only accept an aligned address inside the SMC's ADT SRAM range with
         * room for the shared-memory region.
         */
        if (result == SMC_NOTIFICATION || (smc->adopted && !smc_shmem_valid(smc, msg))) {
            printf("SMC: ignoring pre-init msg 0x%016lx\n", msg);
            return;
        }
        smc->shmem = (void *)msg;
    } else {
        u8 id = FIELD_GET(SMC_RESULT_ID, msg);
        if (result == SMC_NOTIFICATION) {
            printf("SMC: Notification: 0x%08lx\n", FIELD_GET(SMC_RESULT_VALUE, msg));
            return;
        }
        smc->outstanding[id] = false;
        smc->ret[id] = msg;
    }
}

static int smc_work(smc_dev_t *smc)
{
    int ret;
    struct rtkit_message msg;

    ret = rtkit_recv(smc->rtkit, &msg);
    if (ret < 0)
        printf("SMC: rtkit_recv failed!\n");
    if (ret <= 0)
        return ret;

    if (msg.ep != SMC_ENDPOINT) {
        printf("SMC: received message for unexpected endpoint 0x%02x\n", msg.ep);
        return 0;
    }

    smc_handle_msg(smc, msg.msg);

    return 0;
}

static bool smc_send(smc_dev_t *smc, u64 message)
{
    struct rtkit_message msg;

    msg.ep = SMC_ENDPOINT;
    msg.msg = message;

    return rtkit_send(smc->rtkit, &msg);
}

static int smc_cmd_raw(smc_dev_t *smc, u64 message, u64 *reply)
{
    u8 id = smc->msgid++ & 0xF;
    assert(!smc->outstanding[id]);
    smc->outstanding[id] = true;

    message |= FIELD_PREP(SMC_MSG_ID, id);

    if (!smc_send(smc, message)) {
        smc->outstanding[id] = false;
        printf("SMC: smc_send[0x%x] failed\n", id);
        return -1;
    }
    u64 timeout = smc->timeout_usec ? timeout_calculate(smc->timeout_usec) : 0;
    while (smc->outstanding[id]) {
        if (smc_work(smc) < 0) {
            smc->outstanding[id] = false;
            return -1;
        }
        if (timeout && timeout_expired(timeout)) {
            smc->outstanding[id] = false;
            printf("SMC: smc_cmd[0x%x] timed out\n", id);
            return -1;
        }
    }

    u64 result = smc->ret[id];
    if (reply)
        *reply = result;
    u32 ret = FIELD_GET(SMC_RESULT_RESULT, result);
    if (ret) {
        return ret;
    }

    return 0;
}

static int smc_cmd(smc_dev_t *smc, u64 message, u64 *reply)
{
    int ret = smc_cmd_raw(smc, message, reply);
    if (ret > 0)
        printf("SMC: smc_cmd failed: %u\n", (u32)ret);
    return ret;
}

void smc_set_timeout(smc_dev_t *smc, u32 usec)
{
    smc->timeout_usec = usec;
}

bool smc_is_adopted(const smc_dev_t *smc)
{
    return smc->adopted;
}

void smc_shutdown_timed(smc_dev_t *smc, u32 timeout_usec)
{
    if (!smc)
        return;
    rtkit_quiesce_timed(smc->rtkit, timeout_usec);
    smc_detach(smc);
}

void smc_shutdown(smc_dev_t *smc)
{
    rtkit_quiesce(smc->rtkit);
    rtkit_free(smc->rtkit);
    asc_free(smc->asc);
    free(smc);
}

smc_dev_t *smc_init(void)
{
    return smc_init_timed(0);
}

/*
 * As smc_init(), with every wait bounded when `timeout_usec` is not 0: the RTKit boot's waits
 * (HELLO and the endpoint map are bounded at 1 s each already; the IOP and AP power states by
 * `timeout_usec`) and the SMC_INITIALIZE answer (the shared memory) by `timeout_usec`.
 */
static smc_dev_t *smc_init_common(u32 timeout_usec, bool allow_adopt, bool direct_adopt);

smc_dev_t *smc_init_timed(u32 timeout_usec)
{
    return smc_init_common(timeout_usec, chip_id == T8152, false);
}

/*
 * As smc_init_timed(), for a caller that may find a guest's session on the SMC (e.g., Windows
 * power-off/restart after the guest's SMC drivers used it): a running SMC is taken over directly,
 * without resetting its endpoint map. When it doesn't answer (no guest driver started it since
 * aura's last smc_shutdown() put it to sleep), it is woken with the usual handshake instead.
 * `timeout_usec` must not be 0, and also bounds every subsequent command on the handle.
 */
smc_dev_t *smc_init_adopt_timed(u32 timeout_usec)
{
    if (!timeout_usec)
        return NULL;
    smc_dev_t *smc = smc_init_common(timeout_usec, true, true);
    if (!smc) {
        printf("SMC: no live session to take over, trying the handshake\n");
        smc = smc_init_common(timeout_usec, true, false);
    }
    if (smc)
        smc_set_timeout(smc, timeout_usec);
    return smc;
}

static smc_dev_t *smc_init_common(u32 timeout_usec, bool allow_adopt, bool direct_adopt)
{
    smc_dev_t *smc = calloc(1, sizeof(smc_dev_t));
    if (!smc)
        return NULL;

    smc->asc = asc_init("/arm-io/smc");
    if (!smc->asc) {
        printf("SMC: failed to initialize ASC\n");
        goto out_free;
    }

    smc->rtkit = rtkit_init("smc", smc->asc, NULL, NULL, NULL, true);
    if (!smc->rtkit) {
        printf("SMC: failed to initialize RTKit\n");
        goto out_asc;
    }

    /* On T8152 (J873g) a previous stage leaves the SMC running with its RTKit
     * session established (handshake-first fallback); only the explicit guest-adoption
     * caller (smc_init_adopt_timed) uses direct adoption. */
    bool adopted = false;
    bool booted;
    if (direct_adopt)
        booted = adopted = rtkit_adopt_running_timed(smc->rtkit, timeout_usec);
    else if (allow_adopt)
        booted = rtkit_boot_or_adopt_timed(smc->rtkit, timeout_usec, &adopted);
    else
        booted = timeout_usec ? rtkit_boot_timed(smc->rtkit, timeout_usec)
                              : rtkit_boot(smc->rtkit);
    if (!booted) {
        printf("SMC: failed to boot RTKit\n");
        goto out_rtkit;
    }
    smc->adopted = adopted;
    if (smc->adopted && !smc_get_sram_range(smc->asc, &smc->sram_base, &smc->sram_size)) {
        printf("SMC: missing or invalid SRAM range in ADT, refusing adoption\n");
        goto out_rtkit;
    }

    if (!direct_adopt && !rtkit_start_ep(smc->rtkit, SMC_ENDPOINT)) {
        printf("SMC: failed start SMC endpoint\n");
        goto out_rtkit;
    }

    u64 initialize =
        FIELD_PREP(SMC_MSG_TYPE, SMC_INITIALIZE) | FIELD_PREP(SMC_MSG_ID, smc->msgid++);

    if (!smc_send(smc, initialize)) {
        printf("SMC: failed to send SMC_INITIALIZE\n");
        goto out_rtkit;
    }

    /* An adopted session is confirmed only by the SMC endpoint answering. */
    u64 timeout = timeout_calculate(timeout_usec ? timeout_usec : 2 * USEC_PER_SEC);
    while (!smc->shmem) {
        int ret = smc_work(smc);
        if (ret < 0)
            goto out_rtkit;
        if ((adopted || timeout_usec) && timeout_expired(timeout)) {
            printf("SMC: %s did not answer SMC_INITIALIZE, giving up\n",
                   adopted ? "adopted session" : "SMC");
            goto out_rtkit;
        }
    }

    return smc;

out_rtkit:
    rtkit_free(smc->rtkit);
out_asc:
    asc_free(smc->asc);
out_free:
    free(smc);
    return NULL;
}

/*
 * Write @wvalue to @key and read four bytes back in one exchange. On an SMC GPIO key, a write of
 * the output command (SMC_GPIO_CMD_OUTPUT) with no level returns the pin's output latch without
 * changing it.
 */
int smc_rw_u32(smc_dev_t *smc, u32 key, u32 wvalue, u32 *value)
{
    u64 reply;
    write32((u64)smc->shmem, wvalue);
    sysop("dsb sy");
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_RW_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_WSIZE, sizeof(wvalue));
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(*value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    int ret = smc_cmd(smc, msg, &reply);
    if (ret)
        return ret;
    /* A value of up to four bytes comes back in the reply itself */
    if (FIELD_GET(SMC_RESULT_SIZE, reply) != sizeof(*value))
        return -1;
    *value = FIELD_GET(SMC_RESULT_VALUE, reply);
    return 0;
}

int smc_read_key(smc_dev_t *smc, u32 key, void *buf, u32 size)
{
    if (!smc || !buf || size == 0 || size > 64)
        return -1;

    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_READ_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, size);
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    u64 result = 0;
    int ret = smc_cmd_raw(smc, msg, &result);
    if (ret)
        return ret;

    u32 rsize = FIELD_GET(SMC_RESULT_SIZE, result);
    if (rsize > size)
        rsize = size;
    if (rsize == 0)
        rsize = size;

    if (size <= 4) {
        u32 val = FIELD_GET(SMC_RESULT_VALUE, result);
        memcpy(buf, &val, rsize);
    } else {
        memcpy(buf, smc->shmem, rsize);
    }
    return 0;
}

int smc_key_size(smc_dev_t *smc, u32 key, u8 *size)
{
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_GET_KEY_INFO) | FIELD_PREP(SMC_WRITE_KEY_KEY, key);
    int ret = smc_cmd_raw(smc, msg, NULL);
    if (!ret) {
        sysop("dsb sy");
        *size = read8((u64)smc->shmem);
    }
    return ret;
}

int smc_write_u8(smc_dev_t *smc, u32 key, u8 value)
{
    write8((u64)smc->shmem, value);
    sysop("dsb sy");
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);
    return smc_cmd(smc, msg, NULL);
}

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value)
{
    write32((u64)smc->shmem, value);
    sysop("dsb sy");
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg, NULL);
}

int smc_write_u64(smc_dev_t *smc, u32 key, u64 value)
{
    write32((u64)smc->shmem, (u32)value);
    write32((u64)smc->shmem + 4, (u32)(value >> 32));
    sysop("dsb sy");
    u64 msg = FIELD_PREP(SMC_MSG_TYPE, SMC_WRITE_KEY);
    msg |= FIELD_PREP(SMC_WRITE_KEY_SIZE, sizeof(value));
    msg |= FIELD_PREP(SMC_WRITE_KEY_KEY, key);

    return smc_cmd(smc, msg, NULL);
}

/* ADT pKW4/pKW8 function: the phandle of the SMC node or one of its children, the function
 * name, then its arguments */
struct smc_adt_function_prop {
    u32 phandle;
    char four_cc[4];
    u32 key;
    u32 lo;
    u32 hi; /* pKW8 only */
};

/* Whether phandle names node or any node below it. The functions point at the SMC's PMU (J704:
 * /arm-io/smc/iop-smc-nub/smc-pmu), not at /arm-io/smc itself; the whole (finite) subtree is
 * searched, so no particular layout is assumed. */
static bool smc_adt_node_has_phandle(int node, u32 phandle)
{
    u32 own;

    if (ADT_GETPROP(adt, node, "AAPL,phandle", &own) >= 0 && own == phandle)
        return true;

    int child = node;
    ADT_FOREACH_CHILD(adt, child)
    {
        if (smc_adt_node_has_phandle(child, phandle))
            return true;
    }
    return false;
}

int smc_adt_function_get(const char *path, const char *prop, struct smc_adt_function *fn)
{
    struct smc_adt_function_prop raw = {0};
    u32 len;
    int node = adt_path_offset(adt, path);
    const void *val = node < 0 ? NULL : adt_getprop(adt, node, prop, &len);

    if (!val || len < 12)
        return 1;
    memcpy(&raw, val, min(len, (u32)sizeof(raw)));
    bool wide = !memcmp(raw.four_cc, "8WKp", 4);
    if (!(wide && len == 20) && !(!memcmp(raw.four_cc, "4WKp", 4) && len == 16))
        return 1; /* a GPIO or other non-SMC function */
    int smc_node = adt_path_offset(adt, "/arm-io/smc");
    if (smc_node < 0 || !smc_adt_node_has_phandle(smc_node, raw.phandle)) {
        /* A pKW4/pKW8 aimed at a controller other than the SMC: present but unusable, so the
         * caller must not treat it as "no function". */
        printf("SMC: %s %s names phandle %u, not /arm-io/smc or a node below it: refused\n", path,
               prop, raw.phandle);
        return -1;
    }

    *fn = (struct smc_adt_function){.key = raw.key, .lo = raw.lo, .hi = raw.hi, .wide = wide};
    return 0;
}

int smc_adt_function_write(smc_dev_t *smc, const struct smc_adt_function *fn, u32 level)
{
    return fn->wide ? smc_write_u64(smc, fn->key, ((u64)fn->hi << 32) | fn->lo | level)
                    : smc_write_u32(smc, fn->key, fn->lo | level);
}

int smc_adt_function_reset(const char *path, u32 settle_ms)
{
    struct smc_adt_function fn;
    int ret = smc_adt_function_get(path, "function-reset", &fn);

    if (ret)
        return ret;

    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = smc_adt_function_write(smc, &fn, level);
        mdelay(settle_ms);
    }
    smc_shutdown(smc);
    printf("SMC: %s function-reset %c%c%c%c released: %d\n", path, fn.key >> 24, fn.key >> 16,
           fn.key >> 8, fn.key, ret);
    return ret ? -1 : 0;
}

/*
 * Like smc_adt_function_reset(), but leaves SMC RTKit awake (no rtkit_quiesce)
 * so a guest SMC driver (Borealis AppleSmcGpio) can keep talking to endpoint 0x20.
 */
int smc_adt_function_reset_keep_awake(const char *path, u32 settle_ms)
{
    struct smc_adt_function fn;
    int ret = smc_adt_function_get(path, "function-reset", &fn);

    if (ret)
        return ret;

    smc_dev_t *smc = smc_init_timed(2000000);
    if (!smc)
        return -1;
    smc_set_timeout(smc, 2000000);
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = smc_adt_function_write(smc, &fn, level);
        mdelay(settle_ms);
    }
    smc_detach(smc);
    printf("SMC: %s function-reset %c%c%c%c released (awake): %d\n", path, fn.key >> 24,
           fn.key >> 16, fn.key >> 8, fn.key, ret);
    return ret ? -1 : 0;
}

void smc_detach(smc_dev_t *smc)
{
    if (!smc)
        return;
    rtkit_free(smc->rtkit);
    asc_free(smc->asc);
    free(smc);
}

/* Set an ADT SMC function (pKW4/pKW8) other than function-reset to one level. */
int smc_adt_function_set(const char *path, const char *name, u32 level, u32 settle_ms)
{
    struct smc_adt_function fn;
    int ret = smc_adt_function_get(path, name, &fn);

    if (ret)
        return ret;

    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;
    ret = smc_adt_function_write(smc, &fn, level);
    smc_shutdown(smc);
    mdelay(settle_ms);
    printf("SMC: %s %s %c%c%c%c = %u: %d\n", path, name, fn.key >> 24, fn.key >> 16, fn.key >> 8,
           fn.key, level, ret);
    return ret ? -1 : 0;
}
