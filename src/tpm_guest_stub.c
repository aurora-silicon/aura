/* SPDX-License-Identifier: MIT */

/*
 * The TPM_GUEST stub back end (no TPM_ENGINE_LIB): a TCG PC Client TIS FIFO front end for
 * locality 0 (TCG PC Client Platform TPM Profile, FIFO interface) whose "TPM" answers every
 * command with TPM_RC_FAILURE in a TPM 2.0 frame. U-Boot's tpm2_tis_mmio and Linux's tpm_tis
 * find a 2.0 TPM there and then see it fail its self test; aura's own PCR extends fail too. It
 * exists so a TPM_GUEST image links and its trap path can be proven before the engine is ready.
 */

#include <string.h>

#include "tpm_guest_backend.h"

/* A placeholder: no TCG vendor ID is ours. DID 0x0001, VID 0xa5a5. */
#define STUB_DID_VID 0x0001a5a5U
#define STUB_RID     0x01

#define ACCESS_VALID     0x80
#define ACCESS_ACTIVE    0x20
#define ACCESS_SEIZE     0x08
#define ACCESS_REQUEST   0x02
#define ACCESS_ESTABLISH 0x01

#define STS_VALID     0x80
#define STS_CMD_READY 0x40
#define STS_GO        0x20
#define STS_DATA      0x10
#define STS_EXPECT    0x08
#define STS_RETRY     0x02
#define STS_FAMILY_20 (1U << 26)

#define BURST 64

#define BUF_SIZE 4096

enum stub_state { IDLE, READY, RECEPTION, COMPLETION };

static struct {
    bool active;
    enum stub_state state;
    u32 int_enable;
    u8 cmd[BUF_SIZE];
    u32 cmd_len;
    u8 rsp[16];
    u32 rsp_len, rsp_pos;
} t;

int tpmg_backend_init(const u8 seed[32], u8 *startup_locality)
{
    UNUSED(seed);
    memset(&t, 0, sizeof(t));
    *startup_locality = 0;
    return 0;
}

int tpmg_backend_extend(unsigned pcr, const u8 digest[32])
{
    UNUSED(pcr);
    UNUSED(digest);
    return -1; /* no TPM behind the stub */
}

int tpmg_backend_exec(u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp, size_t rsp_cap,
                      size_t *rsp_len)
{
    UNUSED(locality);
    UNUSED(cmd);
    UNUSED(cmd_len);
    UNUSED(rsp);
    UNUSED(rsp_cap);
    UNUSED(rsp_len);
    return -1; /* no TPM behind the stub */
}

void tpmg_backend_protect_handle(u32 handle)
{
    UNUSED(handle);
}

const char *tpmg_backend_name(void)
{
    return "stub";
}

static u32 cmd_size(void)
{
    if (t.cmd_len < 6)
        return 0;
    return (u32)t.cmd[2] << 24 | (u32)t.cmd[3] << 16 | (u32)t.cmd[4] << 8 | t.cmd[5];
}

static bool cmd_complete(void)
{
    u32 size = cmd_size();
    return size && t.cmd_len >= size;
}

static void execute(void)
{
    /* TPM_ST_NO_SESSIONS, responseSize 10, TPM_RC_FAILURE */
    static const u8 failure[10] = {0x80, 0x01, 0, 0, 0, 10, 0, 0, 0x01, 0x01};
    memcpy(t.rsp, failure, sizeof(failure));
    t.rsp_len = sizeof(failure);
    t.rsp_pos = 0;
    t.state = COMPLETION;
}

static u32 sts_value(void)
{
    u32 v = STS_FAMILY_20 | STS_VALID;
    u32 burst = BURST;

    switch (t.state) {
        case IDLE:
            burst = 0;
            break;
        case READY:
            v |= STS_CMD_READY;
            break;
        case RECEPTION:
            if (!cmd_complete())
                v |= STS_EXPECT;
            if (t.cmd_len >= BUF_SIZE)
                burst = 0;
            break;
        case COMPLETION:
            if (t.rsp_pos < t.rsp_len) {
                v |= STS_DATA;
                burst = t.rsp_len - t.rsp_pos;
            } else {
                burst = 0;
            }
            break;
    }
    return v | burst << 8;
}

static u8 reg_byte(u32 reg, bool *ok)
{
    *ok = true;
    switch (reg) {
        case 0x000: /* TPM_ACCESS */
            return ACCESS_VALID | ACCESS_ESTABLISH | (t.active ? ACCESS_ACTIVE : 0);
        case 0x008 ... 0x00b: /* TPM_INT_ENABLE: storage only, no interrupts */
            return t.int_enable >> (8 * (reg - 0x008));
        case 0x00c ... 0x013: /* TPM_INT_VECTOR, TPM_INT_STATUS */
            return 0;
        case 0x014 ... 0x017: { /* TPM_INTF_CAPABILITY: TPM 2.0 FIFO, static 64-byte burst */
            u32 caps = (3U << 28) | (3U << 9) | (1U << 8);
            return caps >> (8 * (reg - 0x014));
        }
        case 0x018 ... 0x01b: /* TPM_STS */
            return sts_value() >> (8 * (reg - 0x018));
        case 0x024 ... 0x027: /* TPM_DATA_FIFO */
        case 0x080 ... 0x083: /* TPM_XDATA_FIFO */
            if (t.state == COMPLETION && t.rsp_pos < t.rsp_len)
                return t.rsp[t.rsp_pos++];
            return 0xff;
        case 0x030 ... 0x033: /* TPM_INTERFACE_ID: FIFO interface for TPM 2.0 */
            return 0;
        case 0xf00 ... 0xf03: /* TPM_DID_VID */
            return STUB_DID_VID >> (8 * (reg - 0xf00));
        case 0xf04: /* TPM_RID */
            return STUB_RID;
        default:
            *ok = false;
            return 0xff;
    }
}

static void reg_write_byte(u32 reg, u8 v)
{
    switch (reg) {
        case 0x000:
            if (v & (ACCESS_REQUEST | ACCESS_SEIZE))
                t.active = true;
            else if (v & ACCESS_ACTIVE)
                t.active = false;
            if (!t.active)
                t.state = IDLE;
            break;
        case 0x008 ... 0x00b: {
            u32 shift = 8 * (reg - 0x008);
            t.int_enable = (t.int_enable & ~(0xffU << shift)) | (u32)v << shift;
            break;
        }
        case 0x018:
            if (!t.active)
                break;
            if (v & STS_CMD_READY) {
                t.state = READY;
                t.cmd_len = 0;
                t.rsp_len = t.rsp_pos = 0;
            } else if ((v & STS_GO) && t.state == RECEPTION && cmd_complete()) {
                execute();
            } else if ((v & STS_RETRY) && t.state == COMPLETION) {
                t.rsp_pos = 0;
            }
            break;
        case 0x024 ... 0x027:
        case 0x080 ... 0x083:
            if (!t.active)
                break;
            if (t.state == READY) {
                t.state = RECEPTION;
                t.cmd_len = 0;
            }
            if (t.state == RECEPTION && t.cmd_len < BUF_SIZE)
                t.cmd[t.cmd_len++] = v;
            break;
        default:
            break;
    }
}

/* FIFO accesses wider than a byte move several bytes through the same register. */
static bool is_fifo(u32 reg)
{
    return (reg >= 0x024 && reg <= 0x027) || (reg >= 0x080 && reg <= 0x083);
}

u64 tpmg_backend_tis_read(u32 off, unsigned size)
{
    u64 v = 0;
    if (size != 1 && size != 2 && size != 4 && size != 8)
        return 0;
    if (off >= 0x1000)
        return ~0ULL >> (64 - 8 * size);
    for (unsigned i = 0; i < size; i++) {
        bool ok;
        u32 reg = is_fifo(off) ? off : off + i;
        v |= (u64)reg_byte(reg, &ok) << (8 * i);
    }
    return v;
}

void tpmg_backend_tis_write(u32 off, unsigned size, u64 val)
{
    if (off >= 0x1000 || (size != 1 && size != 2 && size != 4 && size != 8))
        return;
    for (unsigned i = 0; i < size; i++)
        reg_write_byte(is_fifo(off) ? off : off + i, val >> (8 * i));
}
