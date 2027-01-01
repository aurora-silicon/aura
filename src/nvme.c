/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "adt.h"
#include "assert.h"
#include "exception.h"
#include "malloc.h"
#include "nvme.h"
#include "pcie.h"
#include "pmgr.h"
#include "rtkit.h"
#include "sart.h"
#include "smp.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define NVME_TIMEOUT 1000000
/*
 * Writes and flushes (only the aura-try marker is ever written) may wait on the drive's write
 * cache and background work after a warm reboot; Linux allows every I/O command 30 s.
 */
#define NVME_WRITE_TIMEOUT    30000000
#define NVME_SHUTDOWN_TIMEOUT 5000000
#define NVME_SUSPEND_TIMEOUT  35000 /* macOS's, from its console */
/*
 * The firmware first ends its own work, and that takes longer after a boot that no shutdown ended.
 * To give up means such an end again: the next boot would meet the same wait.
 */
#define NVME_QUIESCE_TIMEOUT 60000000
#define NVME_QUEUE_SIZE      64
/*
 * D5: the Windows carrier's own bounds for a write and a flush it issues through
 * nvme_exec_command() (gate W0 measures); a longer nvme_cmd_timeout_us (nvme_exec_io_write())
 * still wins.
 */
#define NVME_D5_WRITE_TIMEOUT 5000000
#define NVME_FLUSH_TIMEOUT    10000000

static u32 nvme_cmd_timeout_us = NVME_TIMEOUT;

/* NVMe Base Specification 2.0, 3.1.4.1: CAP.MPSMIN, the smallest host memory page size. */
#define NVME_CAP        0x00
#define NVME_CAP_MPSMIN GENMASK(51, 48)
/*
 * CAP.TO: the controller's reported worst-case time to set CSTS.RDY after CC.EN transitions
 * from 0 to 1, in 500 ms units (NVMe Base Specification 2.0, 3.1.4.1). Honor CAP.TO while
 * keeping at least the previous 5 s floor and clamping at 60 s so an invalid value cannot hang
 * boot.
 */
#define NVME_CAP_TO             GENMASK(31, 24)
#define NVME_CAP_TO_UNIT_US     500000
#define NVME_ENABLE_TIMEOUT_MIN 5000000
#define NVME_ENABLE_TIMEOUT_MAX 60000000

#define NVME_CC 0x14
/* 3.1.4.5: CC.MPS, host memory page size 2^(12 + MPS); PRP entries use it (4.1.1). */
#define NVME_CC_MPS         GENMASK(10, 7)
#define NVME_CC_MPS_4K      0
#define NVME_CC_SHN         GENMASK(15, 14)
#define NVME_CC_SHN_NONE    0
#define NVME_CC_SHN_NORMAL  1
#define NVME_CC_SHN_ABRUPT  2
#define NVME_CC_SHN_SUSPEND 3 /* Apple: what macOS writes before a sleep */
#define NVME_CC_EN          BIT(0)

#define NVME_CSTS             0x1c
#define NVME_CSTS_SHST        GENMASK(3, 2)
#define NVME_CSTS_SHST_NORMAL 0
#define NVME_CSTS_SHST_BUSY   1
#define NVME_CSTS_SHST_DONE   2
#define NVME_CSTS_RDY         BIT(0)
#define NVME_CSTS_CFS         BIT(1)

#define NVME_AQA 0x24
#define NVME_ASQ 0x28
#define NVME_ACQ 0x30

#define NVME_DB_ACQ  0x1004
#define NVME_DB_IOCQ 0x100c

#define NVME_BOOT_STATUS    0x1300
#define NVME_BOOT_STATUS_OK 0xde71ce55

#define NVME_LINEAR_SQ_CTRL    0x24908
#define NVME_LINEAR_SQ_CTRL_EN BIT(0)

/*
 * ADT nvme-secure-reg-layout (T8152): AQA/ASQ/ACQ and the I/O queue registers
 * move up by 0x4000 and LINEAR_SQ_CTRL moves into the NVMMU block. CC/CSTS,
 * BOOT_STATUS, the doorbells and the NVMMU TCB registers stay.
 */
#define NVME_SECURE_QREG_SHIFT     0x4000
#define NVME_SECURE_LINEAR_SQ_CTRL 0x2813c

#define NVME_IOQ_CMDS           0x1200
#define NVME_IOQ_CQES           0x1208
#define NVME_MAX_PEND_CMDS_CTRL 0x1210
#define NVME_DB_LINEAR_ASQ      0x2490c
#define NVME_DB_LINEAR_IOSQ     0x24910

#define NVMMU_NUM       0x28100
#define NVMMU_ASQ_BASE  0x28108
#define NVMMU_IOSQ_BASE 0x28110
#define NVMMU_TCB_INVAL 0x28118
#define NVMMU_TCB_STAT  0x28120

#define NVME_ADMIN_CMD_DELETE_SQ 0x00
#define NVME_ADMIN_CMD_CREATE_SQ 0x01
#define NVME_ADMIN_CMD_DELETE_CQ 0x04
#define NVME_ADMIN_CMD_CREATE_CQ 0x05
#define NVME_ADMIN_CMD_IDENTIFY  0x06
#define NVME_QUEUE_CONTIGUOUS    BIT(0)

#define NVME_CMD_FLUSH 0x00
#define NVME_CMD_WRITE 0x01
#define NVME_CMD_READ  0x02

#define NVMMU_TCB_DMA_FROM_DEVICE BIT(0)
#define NVMMU_TCB_DMA_TO_DEVICE   BIT(1)

struct nvme_command {
    u8 opcode;
    u8 flags;
    u8 tag;
    u8 rsvd; // normal NVMe has tag as u16
    u32 nsid;
    u32 cdw2;
    u32 cdw3;
    u64 metadata;
    u64 prp1;
    u64 prp2;
    u32 cdw10;
    u32 cdw11;
    u32 cdw12;
    u32 cdw13;
    u32 cdw14;
    u32 cdw15;
};

struct nvme_completion {
    u64 result;
    u32 rsvd; // normal NVMe has the sq_head and sq_id here
    u16 tag;
    u16 status;
};

struct apple_nvmmu_tcb {
    u8 opcode;
    u8 dma_flags;
    u8 slot_id;
    u8 unk0;
    u32 len;
    u64 unk1[2];
    u64 prp1;
    u64 prp2;
    u64 unk2[2];
    u8 aes_iv[8];
    u8 _aes_unk[64];
};

struct nvme_queue {
    struct apple_nvmmu_tcb *tcbs;
    struct nvme_command *cmds;
    struct nvme_completion *cqes;

    u8 cq_head;
    u8 cq_phase;

    bool adminq;
    bool failed;
};

static_assert(sizeof(struct nvme_command) == 64, "invalid nvme_command size");
static_assert(sizeof(struct nvme_completion) == 16, "invalid nvme_completion size");
static_assert(sizeof(struct apple_nvmmu_tcb) == 128, "invalid apple_nvmmu_tcb size");

static enum {
    NVME_T8103 = 0,
    NVME_T8132 = 1,
} nvme_type;

static bool nvme_initialized = false;
static bool nvme_secure_regs;
static bool nvme_reboot_required;
/*
 * Post-M4: the SART entries in use when the last owner powered ANS off. The SART loses them with
 * ANS's power, and the firmware keeps the buffers they cover, so its next start writes them back.
 */
static struct sart_entry nvme_sart_saved[16];
static int nvme_sart_saved_cnt;
/* aura only reads the drive; only a proxy-issued flush means the drive has data to settle. */
static bool nvme_wrote;
bool nvme_keep_running_for_linux = false;
bool nvme_quiesce_for_next = false;
static u8 nvme_die;
/* When this stage started the ANS firmware, for the shutdown timing line. */
static u64 nvme_boot_ticks;
/*
 * Post-M4: this stage started the session from off (an earlier stage powered ANS off and passed
 * its SART entries, or this stage cycled a session it found), rather than taking iBoot's session
 * or adopting a live one. Such a session goes on powered off, as it came (nvme_shutdown()).
 */
static bool nvme_session_from_off;
/* nvme_shutdown() handed the session on running: the next stage must not be told ANS is off. */
static bool nvme_handed_on_live;

static asc_dev_t *nvme_asc = NULL;
static rtkit_dev_t *nvme_rtkit = NULL;
static sart_dev_t *nvme_sart = NULL;

static u64 nvme_base;
static u64 nvmmu_base;
/* Block holding LINEAR_SQ_CTRL and the linear submission queue doorbells. */
static u64 nvme_lsq_base;
static bool nvme_lsq_in_nvmmu;

static struct nvme_queue adminq, ioq;
static bool nvme_cmd_timed_out;
static bool nvme_multi_enabled = true;
static bool nvme_multi_verified;
/* Multi-block reads served one block at a time after the multi-block path was turned off. */
static u32 nvme_multi_fallback_reads;
static u64 *nvme_prp_list;
static u8 *nvme_verify_bounce;

/* D5: the I/O fence (nvme.h), the forced normal shutdown and the poll hook. */
static bool nvme_fence_on;
static u32 nvme_fence_nsid;
static u64 nvme_fence_first, nvme_fence_last, nvme_fence_hits;
static bool nvme_xart_fence_on;
static bool nvme_xart_writable;
static u32 nvme_xart_nsid;
static u64 nvme_xart_first, nvme_xart_last;
static bool nvme_force_normal_shutdown;
/* This session's normal shutdown reached SHST done (whatever failed after it). */
static bool nvme_shst_confirmed;
void (*nvme_poll_hook)(void);
/*
 * Set by a closer waiting for the controller lock (nvme_abort_io): the owner finishes the I/O
 * command in flight and issues no further I/O command, so the lock comes free within one
 * command timeout.  Admin commands (the shutdown's queue deletes) are not affected.
 */
static volatile bool nvme_io_abort;

/* unused: the host tests compile this block without the I/O paths */
static inline __attribute__((unused)) bool nvme_fence_allows(u32 nsid, u64 lba, u32 count)
{
    if (!nvme_fence_on)
        return true;
    if (count && nsid == nvme_fence_nsid && lba >= nvme_fence_first && lba <= nvme_fence_last &&
        count - 1 <= nvme_fence_last - lba)
        return true;
    nvme_fence_hits++;
    return false;
}

/* How long one command may take before its queue is declared failed. */
#define NVME_COMMAND_TIMEOUT(admin, opcode)                                                        \
    ((admin)                      ? NVME_TIMEOUT                                                   \
     : (opcode) == NVME_CMD_WRITE ? NVME_D5_WRITE_TIMEOUT                                          \
     : (opcode) == NVME_CMD_FLUSH ? NVME_FLUSH_TIMEOUT                                             \
                                  : NVME_TIMEOUT)

static u64 nvme_read64_lo_hi(u64 addr)
{
    u64 lo = read32(addr);
    return lo | ((u64)read32(addr + 4) << 32);
}

static u64 nvme_qreg(u32 reg)
{
    return nvme_base + reg + (nvme_secure_regs ? NVME_SECURE_QREG_SHIFT : 0);
}

static u64 nvme_lsq_ctrl(void)
{
    return nvme_secure_regs ? nvme_base + NVME_SECURE_LINEAR_SQ_CTRL
                            : nvme_lsq_base + NVME_LINEAR_SQ_CTRL;
}

static void nvme_log_entry_state(bool running)
{
    u32 boot_status = read32(nvme_base + NVME_BOOT_STATUS);
    u32 csts = read32(nvme_base + NVME_CSTS);

    printf("nvme: entry RUN=%d BOOT_STATUS=0x%x saved SART entries=%d\n", running, boot_status,
           nvme_sart_saved_cnt);
    /*
     * aura#613: on a J773g, an earlier stage's idle that finished left BOOT_STATUS 0 and CSTS 0
     * here (39 of 39 handoffs). The two that didn't (the firmware timed out or crashed in the idle,
     * then was stopped anyway) left BOOT_STATUS OK or CSTS.CFS, and ANS didn't start from off.
     */
    if (chip_id == T8132 && !running && nvme_sart_saved_cnt &&
        (boot_status == NVME_BOOT_STATUS_OK || (csts & NVME_CSTS_CFS)))
        printf("nvme: entry: the earlier stage stopped ANS before its idle finished\n");
    printf("nvme: entry CC=0x%x CSTS=0x%x AQA=0x%x IOSQ=0x%lx IOCQ=0x%lx IOQA=0x%x\n",
           read32(nvme_base + NVME_CC), read32(nvme_base + NVME_CSTS), read32(nvme_qreg(NVME_AQA)),
           nvme_read64_lo_hi(nvme_qreg(NVME_IOQ_CMDS)), nvme_read64_lo_hi(nvme_qreg(NVME_IOQ_CQES)),
           read32(nvme_qreg(NVME_MAX_PEND_CMDS_CTRL)));
    printf("nvme: entry LINEAR_SQ=0x%x NVMMU_NUM=0x%x NVMMU_ASQ_TCB=0x%lx "
           "NVMMU_IOSQ_TCB=0x%lx\n",
           read32(nvme_lsq_ctrl()), read32(nvmmu_base + NVMMU_NUM),
           nvme_read64_lo_hi(nvmmu_base + NVMMU_ASQ_BASE),
           nvme_read64_lo_hi(nvmmu_base + NVMMU_IOSQ_BASE));
}

static bool alloc_queue(struct nvme_queue *q)
{
    memset(q, 0, sizeof(*q));

    q->tcbs = memalign(SZ_16K, NVME_QUEUE_SIZE * sizeof(*q->tcbs));
    if (!q->tcbs)
        return false;

    q->cmds = memalign(SZ_16K, NVME_QUEUE_SIZE * sizeof(*q->cmds));
    if (!q->cmds)
        goto free_tcbs;

    q->cqes = memalign(SZ_16K, NVME_QUEUE_SIZE * sizeof(*q->cqes));
    if (!q->cqes)
        goto free_cmds;

    memset(q->tcbs, 0, NVME_QUEUE_SIZE * sizeof(*q->tcbs));
    memset(q->cmds, 0, NVME_QUEUE_SIZE * sizeof(*q->cmds));
    memset(q->cqes, 0, NVME_QUEUE_SIZE * sizeof(*q->cqes));
    q->cq_head = 0;
    q->cq_phase = 1;
    return true;

free_cmds:
    free(q->cmds);
free_tcbs:
    free(q->tcbs);
    return false;
}

static void free_queue(struct nvme_queue *q)
{
    free(q->cmds);
    free(q->tcbs);
    free(q->cqes);
}

static void nvme_poll_syslog(void)
{
    if (nvme_poll_hook)
        nvme_poll_hook();
    if (!nvme_rtkit)
        return;
    struct rtkit_message msg;
    rtkit_recv(nvme_rtkit, &msg);
}

static bool nvme_ctrl_disable(void)
{
    u64 timeout = timeout_calculate(NVME_TIMEOUT);

    clear32(nvme_base + NVME_CC, NVME_CC_EN);
    while (read32(nvme_base + NVME_CSTS) & NVME_CSTS_RDY && !timeout_expired(timeout))
        nvme_poll_syslog();

    return !(read32(nvme_base + NVME_CSTS) & NVME_CSTS_RDY);
}

static bool nvme_ctrl_enable(void)
{
    u32 cap_to = FIELD_GET(NVME_CAP_TO, nvme_read64_lo_hi(nvme_base + NVME_CAP));
    u32 wait_us =
        min(max(cap_to * NVME_CAP_TO_UNIT_US, NVME_ENABLE_TIMEOUT_MIN), NVME_ENABLE_TIMEOUT_MAX);
    u64 start = get_ticks();
    u64 timeout = timeout_calculate(wait_us);

    mask32(nvme_base + NVME_CC, NVME_CC_SHN, NVME_CC_EN);
    while (!(read32(nvme_base + NVME_CSTS) & NVME_CSTS_RDY) && !timeout_expired(timeout))
        nvme_poll_syslog();

    bool ready = read32(nvme_base + NVME_CSTS) & NVME_CSTS_RDY;
    printf("nvme: CAP.TO %u (%u ms): CSTS.RDY %s after %lu ms (wait up to %u ms)\n", cap_to,
           cap_to * (NVME_CAP_TO_UNIT_US / 1000), ready ? "set" : "not set",
           ticks_to_usecs(get_ticks() - start) / 1000, wait_us / 1000);
    return ready;
}

/*
 * `mailbox` false: poll CSTS only (and the poll hook), never the RTKit mailbox, for a caller
 * that may share the controller with a CPU still inside nvme_exec_command (D5 reset path).
 */
static bool nvme_ctrl_shutdown_poll(bool mailbox)
{
    u64 timeout = timeout_calculate(NVME_SHUTDOWN_TIMEOUT);

    mask32(nvme_base + NVME_CC, NVME_CC_SHN, FIELD_PREP(NVME_CC_SHN, NVME_CC_SHN_NORMAL));
    while (FIELD_GET(NVME_CSTS_SHST, read32(nvme_base + NVME_CSTS)) != NVME_CSTS_SHST_DONE &&
           !timeout_expired(timeout)) {
        if (mailbox)
            nvme_poll_syslog();
        else if (nvme_poll_hook)
            nvme_poll_hook();
    }

    return FIELD_GET(NVME_CSTS_SHST, read32(nvme_base + NVME_CSTS)) == NVME_CSTS_SHST_DONE;
}

static bool nvme_ctrl_shutdown(void)
{
    return nvme_ctrl_shutdown_poll(true);
}

/* As macOS before a sleep: the suspend shutdown, EN kept, until CSTS reports it done. */
static bool nvme_ctrl_suspend(void)
{
    u64 timeout = timeout_calculate(NVME_SUSPEND_TIMEOUT);

    mask32(nvme_base + NVME_CC, NVME_CC_SHN, FIELD_PREP(NVME_CC_SHN, NVME_CC_SHN_SUSPEND));
    while (FIELD_GET(NVME_CSTS_SHST, read32(nvme_base + NVME_CSTS)) != NVME_CSTS_SHST_DONE &&
           !timeout_expired(timeout))
        nvme_poll_syslog();

    return FIELD_GET(NVME_CSTS_SHST, read32(nvme_base + NVME_CSTS)) == NVME_CSTS_SHST_DONE;
}

/*
 * Put an M1-M3 ANS to sleep and reset it, leaving it for the next owner to boot afresh: CPU
 * stopped, mailbox empty, block reset. The next stage (U-Boot, Linux) sets RUN and expects the
 * firmware's HELLO as its first message. Returns whether the firmware acknowledged the sleep.
 */
static bool nvme_ans_sleep_and_reset(void)
{
    bool asleep = nvme_rtkit && rtkit_sleep(nvme_rtkit);

    if (!asleep) {
        /*
         * Without the acknowledgement rtkit_sleep() leaves RUN set, and a reset under a
         * running CPU hands U-Boot an ANS that never says HELLO. Stop it first, as a
         * completed sleep would have.
         */
        printf("nvme: ANS did not acknowledge sleep; stopping it before the reset\n");
        if (nvme_rtkit)
            rtkit_stop(nvme_rtkit);
        else
            asc_cpu_stop(nvme_asc);
    }
    // Some machines call this ANS, some ANS2...
    pmgr_reset(nvme_die, "ANS");
    pmgr_reset(nvme_die, "ANS2");
    return asleep;
}

static bool nvme_exec_command(struct nvme_queue *q, struct nvme_command *cmd, u64 *result)
{
    /* A timed-out command may still own slot 0 and its DMA mappings. */
    if (nvme_reboot_required || q->failed)
        return false;

    bool found = false;
    bool completed = false;
    u64 timeout;
    u8 tag = 0;
    struct nvme_command *queue_cmd = &q->cmds[tag];
    struct apple_nvmmu_tcb *tcb = &q->tcbs[tag];

    if (!q->adminq && __atomic_load_n(&nvme_io_abort, __ATOMIC_ACQUIRE)) {
        /* Like a timeout for the callers: no single-block fallback, no retry. */
        nvme_cmd_timed_out = true;
        return false;
    }
    nvme_cmd_timed_out = false;
    memcpy(queue_cmd, cmd, sizeof(*cmd));
    queue_cmd->tag = tag;

    memset(tcb, 0, sizeof(*tcb));
    tcb->opcode = 0;
    if (!queue_cmd->prp1)
        tcb->dma_flags = 0;
    else if (queue_cmd->opcode & 1)
        tcb->dma_flags = NVMMU_TCB_DMA_TO_DEVICE;
    else
        tcb->dma_flags = NVMMU_TCB_DMA_FROM_DEVICE;
    tcb->slot_id = tag;
    tcb->len = queue_cmd->cdw12;
    tcb->prp1 = queue_cmd->prp1;
    tcb->prp2 = queue_cmd->prp2;

    /* make sure ANS2 can see the command and tcb before triggering it */
    dma_wmb();

    nvme_poll_syslog();
    if (q->adminq)
        write32(nvme_lsq_base + NVME_DB_LINEAR_ASQ, tag);
    else
        write32(nvme_lsq_base + NVME_DB_LINEAR_IOSQ, tag);
    nvme_poll_syslog();

    u32 limit_us = NVME_COMMAND_TIMEOUT(q->adminq, queue_cmd->opcode);
    timeout = timeout_calculate(nvme_cmd_timeout_us > limit_us ? nvme_cmd_timeout_us : limit_us);
    struct nvme_completion cqe;
    while (!timeout_expired(timeout)) {
        nvme_poll_syslog();

        /* we need a DMA read barrier here since the CQ will be updated using DMA */
        dma_rmb();
        memcpy(&cqe, &q->cqes[q->cq_head], sizeof(cqe));
        if ((cqe.status & 1) != q->cq_phase)
            continue;
        completed = true;

        if (cqe.tag == tag) {
            found = true;
            if (result)
                *result = cqe.result;
        } else {
            printf("nvme: invalid tag in CQ: expected %d but got %d\n", tag, cqe.tag);
        }

        write32(nvmmu_base + NVMMU_TCB_INVAL, cqe.tag);
        if (read32(nvmmu_base + NVMMU_TCB_STAT))
            printf("nvme: NVMMU invalidation for tag %d failed\n", cqe.tag);

        /* increment head and switch phase once the end of the queue has been reached */
        q->cq_head += 1;
        if (q->cq_head == NVME_QUEUE_SIZE) {
            q->cq_head = 0;
            q->cq_phase ^= 1;
        }

        if (q->adminq)
            write32(nvme_base + NVME_DB_ACQ, q->cq_head);
        else
            write32(nvme_base + NVME_DB_IOCQ, q->cq_head);
        break;
    }

    if (!found) {
        nvme_cmd_timed_out = !completed;
        q->failed = true;
        printf("nvme: could not find command completion in CQ (opcode 0x%x, %s queue, CSTS 0x%x)\n",
               queue_cmd->opcode, q->adminq ? "admin" : "I/O", read32(nvme_base + NVME_CSTS));
        return false;
    }

    cqe.status >>= 1;
    if (cqe.status) {
        printf("nvme: command failed with status %d\n", cqe.status);
        return false;
    }

    return true;
}

/* The ADT describes a post-M4 ANS: its firmware buffers outlive the stage that gave them. */
bool nvme_post_m4(void)
{
    int node = adt_path_offset(adt, "/arm-io/ans");

    return node >= 0 && (adt_get_property(adt, node, "nvme-secure-bar") ||
                         adt_get_property(adt, node, "nvme-secure-reg-layout"));
}

/* ANS is powered through its own storage gates (pcie_ans_power_off()), not the APCIe block. */
static bool nvme_ans_storage_gated(void)
{
    return chip_id == T6050 || chip_id == T6051 || chip_id == T8142;
}

/* An adopted session has no RTKit instance of this stage's until it is powered off or quiesced. */
static bool nvme_own_rtkit(void)
{
    return nvme_rtkit ||
           (nvme_rtkit = rtkit_init("nvme", nvme_asc, NULL, NULL, nvme_sart, false)) != NULL;
}

/*
 * T6040/T6041 (M4 Pro/Max): a cold start of ANS after the generic power-off gets no RTKit HELLO
 * (ASC CPU running, pmgr domains on), and an RTKit quiesce times out. Keep ANS live between
 * stages and adopt it in the next stage, as T6050 does.
 *
 * Not every post-M4 ANS (nvme_post_m4()) is listed. T8132 (M4) powers ANS off and passes its SART
 * entries: a next aura stage's PCIe init faults on a live ANS (synchronous external abort in
 * pcie_init(), J713 console on aura#406), whether it adopts the session or starts it again. The
 * power-off path is what every 1.0.0b13 stage does on T8132. T8152 stays quiesced: its Linux
 * driver wakes ANS with a fresh RTKit handshake and neither adopts a live session nor restarts a
 * stopped one. T8140 keeps the power-off path, which works there; live adoption by the next stage
 * is untested.
 */
static bool nvme_post_m4_keeps_live(void)
{
    return chip_id == T6040 || chip_id == T6041;
}

static bool nvme_post_m4_hands_on_live(void)
{
    return nvme_ans_storage_gated() || nvme_post_m4_keeps_live();
}

/*
 * nvme_shutdown() will hand this stage's session on running to the next aura stage. Asked before
 * the handoff too: chainload_load() builds nvme.sart= after nvme_init() and before nvme_shutdown(),
 * and a session that goes on live must not be reported off there either.
 */
static bool nvme_will_hand_on_live(void)
{
    return nvme_type == NVME_T8132 && nvme_post_m4_keeps_live() && !nvme_quiesce_for_next &&
           !nvme_session_from_off && !nvme_keep_running_for_linux;
}

/*
 * The idle at the end of a stage, with time for a late acknowledgement. A firmware whose CPU was
 * stopped before it acknowledged the idle doesn't start again from off: on a J773g both failed
 * Stage 2 starts of aura#613 came right after an earlier stage's "ANS didn't acknowledge idle,
 * stopping it anyway", and no warm or cold start, reset or power cycle brought ANS back before a
 * reboot. An IDLE that was sent and missed its five seconds is waited for longer, without asking
 * again. Every other failed idle (IDLE never sent, the firmware crashed, or the CPU didn't stop)
 * takes the old path, so a normal handoff, whose IDLE is acknowledged in time, is unchanged.
 *
 * NVME_TEST_IDLE_NACK (test builds only) gives up on the first wait after 1 ms, while the
 * firmware is still idling: 1 then waits for the late acknowledgement, 2 stops the CPU at once as
 * before (the aura#613 handoff, on demand).
 */
#define NVME_ANS_IDLE_LATE_US (10 * USEC_PER_SEC)

static bool nvme_ans_idle(void)
{
#ifdef NVME_TEST_IDLE_NACK
    printf("nvme: test build: giving up on the idle after 1 ms\n");
    if (rtkit_idle_timed(nvme_rtkit, 1000))
        return true;
#if NVME_TEST_IDLE_NACK == 2
    return false;
#endif
#else
    if (rtkit_idle(nvme_rtkit))
        return true;
#endif
    if (!rtkit_idle_late(nvme_rtkit))
        return false;
    printf("nvme: ANS didn't acknowledge idle in time; waiting up to %d s more\n",
           (int)(NVME_ANS_IDLE_LATE_US / USEC_PER_SEC));
    u64 start = get_ticks();
    if (!rtkit_idle_wait(nvme_rtkit, NVME_ANS_IDLE_LATE_US))
        return false;
    printf("nvme: ANS acknowledged idle %lu ms late\n", ticks_to_msecs(get_ticks() - start));
    return true;
}

/*
 * Post-M4, done with ANS: stop the controller, idle the firmware as macOS does before a sleep,
 * keep the SART entries, then power ANS and the PCIe block it runs on off. Every later stage that
 * needs it starts it again with nvme_ans_power_on(). The firmware resumes from what it saves at
 * the idle. On T6050 the controller step is macOS's suspend shutdown (traced); elsewhere it is
 * the normal shutdown, then the disable, as iBoot hands ANS on and as M1-M3 do.
 *
 * The normal shutdown comes first even when this stage only read. Without it the firmware does
 * its shutdown work under the idle, and the idle can find commands still open: on a J773g
 * (T8132), 14 of 57 1.0.0b13 Stage 1 boots, which only read, had the firmware crash in the idle
 * with commands open and no shutdown seen (4) or not acknowledge the idle within its 5 s (10;
 * the others took up to 5.1 s), and the next stage could not start ANS again. iBoot had shut the
 * controller down normally and disabled it on every one of those boots (CC.SHN normal, CC.EN
 * clear at entry).
 */
static bool nvme_ans_power_off(void)
{
    if (!nvme_own_rtkit())
        return false;
    u64 t_start = get_ticks();
    if (chip_id == T6050 || chip_id == T6051) {
        if ((read32(nvme_base + NVME_CC) & NVME_CC_EN) && !nvme_ctrl_suspend())
            printf("nvme: controller suspend timed out\n");
    } else if (read32(nvme_base + NVME_CC) & NVME_CC_EN) {
        if (!nvme_ctrl_shutdown())
            printf("nvme: controller shutdown timed out\n");
        if (!nvme_ctrl_disable())
            printf("nvme: controller disable timed out\n");
    }
    nvme_sart_saved_cnt = sart_get_entries(nvme_sart, nvme_sart_saved, ARRAY_SIZE(nvme_sart_saved));
    u64 t_ctrl = get_ticks();
    if (!nvme_ans_idle()) {
        printf("nvme: ANS didn't acknowledge idle, stopping it anyway\n");
        asc_cpu_stop(nvme_asc);
    }
    u64 t_idle = get_ticks();
    if (pcie_ans_power_off()) {
        printf("nvme: couldn't power ANS off; it stays down until a reboot\n");
        return false;
    }
    printf("nvme: ANS powered off, %d SART entries kept (controller %lu ms, idle %lu ms)\n",
           nvme_sart_saved_cnt, ticks_to_msecs(t_ctrl - t_start), ticks_to_msecs(t_idle - t_ctrl));
    return true;
}

/* Post-M4, ANS off: power, the SART entries back, then the firmware's start after a power loss. */
/*
 * Discard what an earlier owner left in the receive mailbox before the run bit: the warm start's
 * handshake would read it in place of the firmware's HELLO.
 */
static void nvme_ans_drain(void)
{
    struct asc_message msg;
    u32 count = 0;

    asc_i2a_enable(nvme_asc, true);
    while (count < 256 && asc_recv(nvme_asc, &msg)) {
        if (count < 4)
            printf("nvme: stale ANS message: 0x%lx ep 0x%x\n", msg.msg0, msg.msg1);
        count++;
    }
    if (count)
        printf("nvme: discarded %u stale ANS message%s\n", count, count == 1 ? "" : "s");
}

/* The firmware's start after a power loss: the run bit, then the HELLO it sends unasked. */
static bool nvme_ans_start_warm(void)
{
    if (!rtkit_boot_warm(nvme_rtkit, BIT(0))) {
        printf("nvme: no warm handshake (CPU status 0x%x)\n", asc_cpu_status(nvme_asc));
        return false;
    }
    if (poll32(nvme_base + NVME_BOOT_STATUS, 0xffffffff, NVME_BOOT_STATUS_OK, USEC_PER_SEC) < 0) {
        printf("nvme: BOOT_STATUS 0x%x after the handshake\n",
               read32(nvme_base + NVME_BOOT_STATUS));
        return false;
    }
    return true;
}

/*
 * The firmware's power report may come late after a start from a reset, as after a power loss
 * (rtkit_boot_warm()); a start that says HELLO and never reports fails rather than hanging.
 */
#define NVME_ANS_COLD_TIMEOUT_US (6 * USEC_PER_SEC)

/* The normal RTKit start, for a reset ANS: the run bit, INIT, then HELLO. */
static bool nvme_ans_start_cold(void)
{
    if (!rtkit_boot_timed(nvme_rtkit, NVME_ANS_COLD_TIMEOUT_US)) {
        printf("nvme: no cold handshake (CPU status 0x%x)\n", asc_cpu_status(nvme_asc));
        return false;
    }
    if (poll32(nvme_base + NVME_BOOT_STATUS, 0xffffffff, NVME_BOOT_STATUS_OK, USEC_PER_SEC) < 0) {
        printf("nvme: BOOT_STATUS 0x%x after the handshake\n",
               read32(nvme_base + NVME_BOOT_STATUS));
        return false;
    }
    return true;
}

/* The last failed start said HELLO and then went quiet (nvme_ans_silent()). */
static bool nvme_ans_went_quiet;
/* nvme_ans_reset_for_start() got as far as stopping ANS's CPU. */
static bool nvme_ans_stopped_for_reset;

/*
 * Stop ANS's CPU and reset ANS alone through PMGR, after a power cycle of ANS and its PCIe block
 * when asked, then put the SART entries back and take a fresh RTKit instance for the next start.
 * A start that got far enough to grant the firmware buffers keeps them, as rtkit_free() does,
 * and isn't retried.
 */
static bool nvme_ans_reset_for_start(bool power_cycle)
{
    if (rtkit_has_owned_buffers(nvme_rtkit)) {
        printf("nvme: the failed start granted ANS buffers; not starting it again\n");
        return false;
    }
    /* Last look before the stop discards the mailbox: a quiet firmware that spoke isn't reset. */
    if (nvme_ans_went_quiet && rtkit_can_recv(nvme_rtkit)) {
        printf("nvme: ANS sent a message before its reset; not resetting it\n");
        return false;
    }
    /*
     * The CPU is stopped right after that look, and only then is the mailbox drained
     * (rtkit_stop()): nothing it sent before the stop is dropped without being looked at.
     */
    asc_cpu_stop(nvme_asc);
    nvme_ans_stopped_for_reset = true;
    if (rtkit_can_recv(nvme_rtkit))
        printf("nvme: ANS sent a message as it was stopped; resetting it\n");
    rtkit_stop(nvme_rtkit);
    rtkit_free(nvme_rtkit);
    nvme_rtkit = NULL;
    if (power_cycle && (pcie_ans_power_off() || pcie_ans_power_on())) {
        printf("nvme: couldn't power-cycle ANS\n");
        return false;
    }

    u32 before = asc_cpu_status(nvme_asc);
    int ret = pmgr_reset_held(nvme_die, "ANS");
    /* Some machines call it ANS2, as nvme_ans_sleep_and_reset() notes. */
    if (ret)
        ret = pmgr_reset_held(nvme_die, "ANS2");
    printf("nvme: ANS reset%s: CPU status 0x%x before, 0x%x after\n", ret ? " FAILED" : "", before,
           asc_cpu_status(nvme_asc));
    if (ret)
        return false;
    nvme_ans_drain();
    if (!sart_set_entries(nvme_sart, nvme_sart_saved, nvme_sart_saved_cnt)) {
        printf("nvme: couldn't restore the %d SART entries\n", nvme_sart_saved_cnt);
        return false;
    }

    nvme_rtkit = rtkit_init("nvme", nvme_asc, NULL, NULL, nvme_sart, false);
    return nvme_rtkit != NULL;
}

/*
 * A failed start that got no HELLO at all, or HELLO and then nothing at all: no message of any
 * kind during its IOP power wait, nor in the short grace after it (seen on the J713 with CPU
 * status 0x6e), or a warm start that crashed before its power report with nothing granted
 * (rtkit_crashed_in_warm_start()): a crashed firmware isn't resuming. A firmware that reported a
 * power state, sent anything else, or got as far as BOOT_STATUS may be resuming (NAND work around
 * these transitions, a slow power report) and isn't reset under it.
 */
static bool nvme_ans_silent(void)
{
    if (!nvme_rtkit)
        return false;
    bool no_hello = rtkit_no_hello(nvme_rtkit);
    nvme_ans_went_quiet = !no_hello && rtkit_silent_after_power_wait(nvme_rtkit);
    if (no_hello || nvme_ans_went_quiet)
        return true;
    /*
     * A warm start that crashed before its power report (J773g, 1 boot in 7: HELLO, the endpoint
     * map, then an IOP crash with CPU status 0x68) never comes back by itself, and nothing of the
     * session is lost by a reset: it holds no queue and no buffer this start granted.
     */
    if (rtkit_crashed_in_warm_start(nvme_rtkit)) {
        printf("nvme: ANS crashed in its warm start, before reporting power\n");
        return true;
    }
    return false;
}

/*
 * Post-M4, ANS off: power, the SART entries back, then the firmware's start after a power loss.
 *
 * A firmware whose CPU was stopped without a reset since it last ran (an earlier owner's idle
 * that the SoC reset caught halfway, a watchdog reset with ANS stopped for sleep) sends no HELLO
 * after the run bit, then or later, and the state survives warm reboots. Such a start is made
 * again from a reset ANS, warm and then cold: first after a reset of ANS alone, then after a
 * power cycle of ANS and its PCIe block as well. Only a start that got no HELLO, or HELLO and no
 * power report at all, is made again.
 */
static bool nvme_ans_power_on(void)
{
    bool ok = !pcie_ans_power_on();

    if (!ok)
        printf("nvme: couldn't power ANS on\n");
    if (ok)
        nvme_ans_drain();
    if (ok && !(ok = sart_set_entries(nvme_sart, nvme_sart_saved, nvme_sart_saved_cnt)))
        printf("nvme: couldn't restore the %d SART entries\n", nvme_sart_saved_cnt);
    if (!ok) {
        printf("nvme: ANS didn't start from off; it stays down until a reboot\n");
        return false;
    }

    bool started = nvme_ans_start_warm();
    for (int attempt = 0; !started && attempt < 2; attempt++) {
        if (!nvme_ans_silent()) {
            printf("nvme: ANS answered but didn't finish its start; not resetting it\n");
            break;
        }
        printf("nvme: ANS didn't start from off (CPU status 0x%x); %s\n", asc_cpu_status(nvme_asc),
               attempt ? "power-cycling and resetting it" : "resetting it");
        if (!nvme_ans_reset_for_start(attempt > 0))
            break;
        started = nvme_ans_start_warm();
        if (!started) {
            if (!nvme_ans_silent()) {
                printf("nvme: ANS answered but didn't finish its start; not resetting it\n");
                break;
            }
            printf("nvme: no warm start after the reset; starting ANS cold\n");
            if (!nvme_ans_reset_for_start(false))
                break;
            started = nvme_ans_start_cold();
        }
        if (started)
            printf("nvme: ANS started from a reset\n");
    }
    if (!started) {
        printf("nvme: ANS didn't start from off; it stays down until a reboot\n");
        return false;
    }
    nvme_boot_ticks = get_ticks();
    /* ANS is running now; only a power-off retains a SART snapshot. */
    nvme_sart_saved_cnt = 0;
    printf("nvme: ANS started from off\n");
    return true;
}

/* A write or flush, timed: the Stage 1 log then shows how close a marker spend came. */
static bool nvme_exec_io_write(struct nvme_command *cmd, const char *what)
{
    u64 start = get_ticks();
    nvme_cmd_timeout_us = NVME_WRITE_TIMEOUT;
    bool ok = nvme_exec_command(&ioq, cmd, NULL);
    nvme_cmd_timeout_us = NVME_TIMEOUT;
    printf("nvme: %s %s in %lu us\n", what, ok ? "done" : "FAILED",
           (unsigned long)ticks_to_usecs(get_ticks() - start));
    return ok;
}

bool nvme_io_failed(void)
{
    return nvme_reboot_required || ioq.failed || adminq.failed;
}

/* Nothing at all arrives in ANS's mailbox for this long; it is only looked at, never read. */
static bool nvme_ans_mailbox_stays_empty(u32 usec)
{
    u64 timeout = timeout_calculate(usec);

    while (!timeout_expired(timeout))
        if (rtkit_can_recv(nvme_rtkit))
            return false;
    return true;
}

#define NVME_ANS_RESET_GRACE_US (500 * 1000)

/*
 * One failed start of ANS running from iBoot, made again from a reset: only when the firmware sent
 * no HELLO, or HELLO and then nothing at all, the start granted it no buffers, and nothing arrives
 * in the mailbox for another 0.5 s (a late HELLO stays queued and stops the reset; a start that
 * went quiet already had that grace in rtkit_silent_after_power_wait()). Without this the boot
 * stops with NVMe down, and the reboot that follows resets ANS as well.
 */
static bool nvme_ans_running_may_reset(void)
{
    if (!nvme_ans_silent()) {
        printf("nvme: ANS answered but didn't finish its start; not resetting it\n");
        return false;
    }
    if (rtkit_has_owned_buffers(nvme_rtkit)) {
        printf("nvme: the failed start granted ANS buffers; not starting it again\n");
        return false;
    }
    if (!nvme_ans_went_quiet && !nvme_ans_mailbox_stays_empty(NVME_ANS_RESET_GRACE_US)) {
        printf("nvme: ANS sent a message after its failed start; not resetting it\n");
        return false;
    }
    return true;
}

/*
 * Post-M4, ANS running from iBoot: its one RTKit handshake, with the IOP power report bounded as a
 * start from off has it, so a firmware that says HELLO and then nothing fails rather than hangs.
 *
 * A start that nvme_ans_running_may_reset() lets go again is made from a reset of ANS alone, cold,
 * as iBoot starts it at every boot, then once more after a power cycle of ANS and its PCIe block
 * (nvme_ans_reset_for_start(), with iBoot's SART entries put back). A cold start asks this stage
 * for new buffers, so nothing iBoot gave the firmware is used after the reset. *reset_taken says
 * whether ANS's CPU was stopped for a reset: a failure after that keeps the queues and needs a
 * reboot. A session that started from a reset is handed on as one that came running, like
 * iBoot's, which was also started cold.
 */
static bool nvme_ans_boot_running(bool *reset_taken)
{
    *reset_taken = false;
#ifdef NVME_TEST_RUNNING_FALLBACK
    /*
     * Test builds only: the reset path on a healthy ANS. No handshake; iBoot's session is idled
     * instead, and reset only once the firmware acknowledged the idle.
     */
    printf("nvme: test build: idling running ANS instead of its handshake\n");
    if (!rtkit_idle(nvme_rtkit)) {
        printf("nvme: test build: ANS didn't acknowledge idle; not resetting it\n");
        return false;
    }
    bool started = false;
#else
    bool started = rtkit_boot_bounded(nvme_rtkit, NVME_ANS_COLD_TIMEOUT_US);
#endif
    if (started) {
        nvme_boot_ticks = get_ticks();
        if (poll32(nvme_base + NVME_BOOT_STATUS, 0xffffffff, NVME_BOOT_STATUS_OK, USEC_PER_SEC) <
            0) {
            printf("nvme: ANS did not boot correctly.\n");
            return false;
        }
        return true;
    }
#ifndef NVME_TEST_RUNNING_FALLBACK
    if (!nvme_ans_running_may_reset())
        return false;
#endif

    /* iBoot's entries, put back after each reset; never reported as ANS powered off. */
    nvme_sart_saved_cnt = sart_get_entries(nvme_sart, nvme_sart_saved, ARRAY_SIZE(nvme_sart_saved));
    for (int attempt = 0; attempt < 2; attempt++) {
        printf("nvme: running ANS didn't start (CPU status 0x%x); %s\n", asc_cpu_status(nvme_asc),
               attempt ? "power-cycling and resetting it" : "resetting it");
        if (attempt && !nvme_ans_running_may_reset())
            break;
        /* Last look just before the stop, which would discard a late HELLO. */
        if (rtkit_can_recv(nvme_rtkit)) {
            printf("nvme: ANS sent a message before its reset; not resetting it\n");
            break;
        }
        /* nvme_ans_reset_for_start() looks once more, right before its stop, for both cases. */
        nvme_ans_went_quiet = true;
        nvme_ans_stopped_for_reset = false;
        bool reset = nvme_ans_reset_for_start(attempt > 0);
        *reset_taken = *reset_taken || nvme_ans_stopped_for_reset;
        if (!reset)
            break;
        if (nvme_ans_start_cold()) {
            nvme_boot_ticks = get_ticks();
            /* The snapshot was for the resets only: ANS runs, and only a power-off saves it. */
            nvme_sart_saved_cnt = 0;
            printf("nvme: ANS started from a reset\n");
            return true;
        }
    }
    nvme_sart_saved_cnt = 0;
    printf("nvme: ANS didn't start from a reset; reboot required\n");
    return false;
}

bool nvme_init(void)
{
    if (nvme_reboot_required) {
        printf("nvme: setup failed; reboot required before initialization\n");
        return false;
    }
    if (nvme_initialized) {
        printf("nvme: already initialized\n");
        return true;
    }

    nvme_base = 0;
    nvmmu_base = 0;
    nvme_lsq_base = 0;
    nvme_lsq_in_nvmmu = false;
    nvme_secure_regs = false;
    nvme_die = 0;
    nvme_asc = NULL;
    nvme_rtkit = NULL;
    nvme_sart = NULL;
    memset(&adminq, 0, sizeof(adminq));
    memset(&ioq, 0, sizeof(ioq));
    nvme_multi_enabled = true;
    nvme_multi_verified = false;
    nvme_multi_fallback_reads = 0;
    nvme_shst_confirmed = false;
    __atomic_store_n(&nvme_io_abort, false, __ATOMIC_RELEASE);
    nvme_prp_list = NULL;
    nvme_verify_bounce = NULL;
    nvme_boot_ticks = 0;
    nvme_session_from_off = false;
    nvme_handed_on_live = false;

    bool from_off = false, earlier = false, adopted = false, restarted = false;
    int adt_path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/ans", adt_path);
    if (node < 0) {
        printf("nvme: Error getting NVMe node /arm-io/ans\n");
        goto out_reset;
    }

    u32 secure_len;
    const void *secure_bar = adt_getprop(adt, node, "nvme-secure-bar", &secure_len);
    if (secure_bar) {
        if (secure_len || !adt_is_compatible(adt, node, "iop,ascwrap-v6")) {
            printf("nvme: invalid split secure BAR descriptor\n");
            goto out_reset;
        }
        // M4+ generations have the nvme-secure-bar property and 10+ regs.
        // They use reg[3] for NVMMU registers and reg[9] for NVMe registers,
        // and require extra writes to set up the IO queues.
        nvme_type = NVME_T8132;
    } else if (adt_get_property(adt, node, "nvme-secure-reg-layout")) {
        // T8152 has the post-M4 queue setup in one reg[3] window like M1-M3,
        // with the queue registers moved (nvme-secure-reg-layout).
        nvme_type = NVME_T8132;
        nvme_secure_regs = true;
    } else {
        // M1-M3 generations use reg[3] for both NVMMU and NVMe registers.
        nvme_type = NVME_T8103;
    }

    u64 nvmmu_size, nvme_size;
    if (adt_get_reg(adt, adt_path, "reg", 3, &nvmmu_base, &nvmmu_size) < 0 || !nvmmu_base) {
        printf("nvme: Error getting NVMMU base address.\n");
        goto out_reset;
    }
    if (nvme_type == NVME_T8132 && !nvme_secure_regs) {
        if (adt_get_reg(adt, adt_path, "reg", 9, &nvme_base, &nvme_size) < 0 || !nvme_base) {
            printf("nvme: Error getting NVMe base address.\n");
            goto out_reset;
        }
        /*
         * The J700 and J713 ADTs advertise only the first 64 KiB of this alias.
         * Its linear queue registers live at +0x24908..+0x24910 in the
         * same non-secure alias. The public T8140 Linux binding describes
         * the full 0x30000 aperture. Admit only that measured SoC/layout;
         * retain the normal bounds and overlap checks for every other BAR.
         */
        if (nvme_size == 0x10000 &&
            ((chip_id == T8140 && nvmmu_base == 0x38dcc0000 && nvme_base == 0x3cdcc0000) ||
             (chip_id == T8132 && nvmmu_base == 0x485cc0000 && nvme_base == 0x4c5cc0000) ||
             /* J616C (T6041) has the same split layout: 64 KiB advertised, LSQ at +0x24908. */
             (chip_id == T6041 && nvmmu_base == 0x40dcc0000 && nvme_base == 0x44dcc0000) ||
             /* J813 (T8142) has the same split layout: 64 KiB advertised, LSQ at +0x24908. */
             (chip_id == T8142 && nvmmu_base == 0x485cc0000 && nvme_base == 0x4c5cc0000)))
            nvme_size = 0x30000;
        /*
         * On T6040/T6041 the "nvme" block really ends at 0x10000: LINEAR_SQ_CTRL and the
         * linear submission queue doorbells sit at the same offsets in the NVMMU block,
         * and the firmware enables the linear queues itself (as the Linux driver's
         * apple,t6041-nvme-ans2 entry does). T6050/T6051 have the same layout
         * (apple,t6050-nvme-ans2).
         */
        nvme_lsq_in_nvmmu =
            chip_id == T6040 || chip_id == T6041 || chip_id == T6050 || chip_id == T6051;
        u64 lsq_size = nvme_lsq_in_nvmmu ? nvmmu_size : nvme_size;
        u64 nvme_need =
            nvme_lsq_in_nvmmu ? NVME_BOOT_STATUS + sizeof(u32) : NVME_DB_LINEAR_IOSQ + sizeof(u32);
        if (nvmmu_size < NVMMU_TCB_STAT + sizeof(u32) || nvme_size < nvme_need ||
            lsq_size < NVME_DB_LINEAR_IOSQ + sizeof(u32) || nvmmu_base > UINT64_MAX - nvmmu_size ||
            nvme_base > UINT64_MAX - nvme_size ||
            (nvmmu_base < nvme_base + nvme_size && nvme_base < nvmmu_base + nvmmu_size)) {
            printf("nvme: invalid split BAR geometry\n");
            goto out_reset;
        }
    } else {
        nvme_base = nvmmu_base;
    }
    nvme_lsq_base = nvme_lsq_in_nvmmu ? nvmmu_base : nvme_base;

    u32 cg;
    if (ADT_GETPROP(adt, node, "clock-gates", &cg) < 0) {
        printf("nvme: clock-gates not set\n");
        nvme_die = (nvme_base >> 37) & 3;
    } else {
        nvme_die = FIELD_GET(PMGR_DIE_ID, cg);
    }
    printf("nvme: ANS is on die %d\n", nvme_die);

    if (!alloc_queue(&adminq)) {
        printf("nvme: Error allocating admin queue\n");
        goto out_reset;
    }
    if (!alloc_queue(&ioq)) {
        printf("nvme: Error allocating admin queue\n");
        goto out_adminq;
    }

    ioq.adminq = false;
    adminq.adminq = true;

    nvme_asc = asc_init("/arm-io/ans");
    if (!nvme_asc)
        goto out_ioq;

    if (nvme_type == NVME_T8132 && !nvme_secure_regs) {
        /* ANS that an earlier owner powered off has nothing to read until its power is back. */
        if (nvme_sart_saved_cnt && pcie_ans_power_on()) {
            printf("nvme: couldn't power ANS back on\n");
            goto out_asc;
        }
        bool running = asc_cpu_running(nvme_asc);
        nvme_log_entry_state(running);
        /*
         * iBoot leaves its session running before the one-time RTKit handshake, with none of the
         * queue setup an aura stage leaves. An older aura stage passed its session on running.
         */
        earlier = running && (read32(nvme_base + NVME_CC) & NVME_CC_EN) &&
                  (nvme_read64_lo_hi(nvmmu_base + NVMMU_ASQ_BASE) ||
                   read32(nvme_qreg(NVME_MAX_PEND_CMDS_CTRL)));
        /*
         * T6050: adopt a healthy session as it is. Left 16 s (an ESP Stage 2 behind its host
         * window), its firmware no longer acknowledged the idle, and ANS didn't start from off.
         * T8142 does the same with a session an older stage handed on running.
         */
        adopted = earlier && nvme_post_m4_hands_on_live() &&
                  read32(nvme_base + NVME_BOOT_STATUS) == NVME_BOOT_STATUS_OK &&
                  !(read32(nvme_base + NVME_CSTS) & NVME_CSTS_CFS);
        from_off = !running || (earlier && !adopted);
        if (from_off && !earlier && !nvme_sart_saved_cnt) {
            printf("nvme: ANS is off and no earlier stage passed its SART entries\n");
            goto out_asc;
        }
    }

    nvme_sart = sart_init("/arm-io/sart-ans");
    if (!nvme_sart)
        goto out_asc;

    if (adopted) {
        printf("nvme: adopting the live post-M4 ANS session\n");
        goto setup_controller;
    }

    nvme_rtkit = rtkit_init("nvme", nvme_asc, NULL, NULL, nvme_sart, false);
    if (!nvme_rtkit)
        goto out_sart;

    if (from_off) {
        /* An older stage's running session is shut down first, as that stage should have. */
        if ((earlier && !nvme_ans_power_off()) || !nvme_ans_power_on())
            goto out_preserve;
    } else if (nvme_type == NVME_T8132 && !nvme_secure_regs) {
        bool reset_taken;
        if (!nvme_ans_boot_running(&reset_taken)) {
            if (reset_taken)
                goto out_preserve;
            goto out_shutdown;
        }
    } else {
        if (!rtkit_boot(nvme_rtkit))
            goto out_rtkit;
        nvme_boot_ticks = get_ticks();

        if (poll32(nvme_base + NVME_BOOT_STATUS, 0xffffffff, NVME_BOOT_STATUS_OK, USEC_PER_SEC) <
            0) {
            printf("nvme: ANS did not boot correctly.\n");
            goto out_shutdown;
        }
    }

setup_controller:
    /* setup controller and NVMMU for linear submission queue */
    if (!nvme_lsq_in_nvmmu)
        set32(nvme_lsq_ctrl(), NVME_LINEAR_SQ_CTRL_EN);
    write32(nvme_qreg(NVME_MAX_PEND_CMDS_CTRL),
            ((NVME_QUEUE_SIZE - 1) << 16) | (NVME_QUEUE_SIZE - 1));
    write32(nvmmu_base + NVMMU_NUM, NVME_QUEUE_SIZE - 1);
    write64_lo_hi(nvmmu_base + NVMMU_ASQ_BASE, (u64)adminq.tcbs);
    write64_lo_hi(nvmmu_base + NVMMU_IOSQ_BASE, (u64)ioq.tcbs);

    /* setup admin queue */
    if (!nvme_ctrl_disable()) {
        printf("nvme: timeout while waiting for CSTS.RDY to clear\n");
        goto out_shutdown;
    }
    /*
     * The PRPs nvme_read_blocks() builds describe 4 KiB memory pages: PRP2 is the second page,
     * or a list of 4 KiB page addresses. The controller reads them in CC.MPS pages, and CC keeps
     * whatever the previous owner wrote, so set 4 KiB here, while CC.EN is clear (3.1.4.5), as
     * Linux does. A controller that can't take 4 KiB pages (CAP.MPSMIN) gets single-block
     * reads only: a 4 KiB transfer at a 4 KiB-aligned PRP1 fits any page size.
     */
    u64 cap = nvme_read64_lo_hi(nvme_base + NVME_CAP);
    u32 cc = read32(nvme_base + NVME_CC);
    if (FIELD_GET(NVME_CAP_MPSMIN, cap)) {
        printf("nvme: CAP 0x%lx: MPSMIN %lu is above 4 KiB pages; reading one block per "
               "command\n",
               cap, FIELD_GET(NVME_CAP_MPSMIN, cap));
        nvme_multi_enabled = false;
    } else if (FIELD_GET(NVME_CC_MPS, cc) != NVME_CC_MPS_4K) {
        printf("nvme: CC.MPS was %u (%u KiB pages) from the previous owner; setting 4 KiB\n",
               (u32)FIELD_GET(NVME_CC_MPS, cc), 4u << (u32)FIELD_GET(NVME_CC_MPS, cc));
        mask32(nvme_base + NVME_CC, NVME_CC_MPS, FIELD_PREP(NVME_CC_MPS, NVME_CC_MPS_4K));
    }
    write64_lo_hi(nvme_qreg(NVME_ASQ), (u64)adminq.cmds);
    write64_lo_hi(nvme_qreg(NVME_ACQ), (u64)adminq.cqes);
    write32(nvme_qreg(NVME_AQA), ((NVME_QUEUE_SIZE - 1) << 16) | (NVME_QUEUE_SIZE - 1));
    bool ready = nvme_ctrl_enable();
#ifdef NVME_TEST_ADOPT_RESTART
    ready = ready && !(earlier && !restarted);
#endif
    if (!ready) {
        printf("nvme: timeout while waiting for CSTS.RDY to be set: CC=0x%x CSTS=0x%x "
               "BOOT_STATUS=0x%x\n",
               read32(nvme_base + NVME_CC), read32(nvme_base + NVME_CSTS),
               read32(nvme_base + NVME_BOOT_STATUS));
        if (earlier && !restarted && nvme_ans_storage_gated()) {
            restarted = true;
            if (!nvme_ans_power_off() || !nvme_ans_power_on())
                goto out_preserve;
            earlier = adopted = false;
            from_off = true;
            goto setup_controller;
        }
        goto out_disable_ctrl;
    }

    /* setup IO queue */
    struct nvme_command cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_CREATE_CQ;
    cmd.prp1 = (u64)ioq.cqes;
    cmd.cdw10 = 1; // cq id
    cmd.cdw10 |= (NVME_QUEUE_SIZE - 1) << 16;
    cmd.cdw11 = NVME_QUEUE_CONTIGUOUS;
    if (!nvme_exec_command(&adminq, &cmd, NULL)) {
        printf("nvme: create cq command failed\n");
        goto out_disable_ctrl;
    }

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_CREATE_SQ;
    cmd.prp1 = (u64)ioq.cmds;
    cmd.cdw10 = 1; // sq id
    cmd.cdw10 |= (NVME_QUEUE_SIZE - 1) << 16;
    cmd.cdw11 = NVME_QUEUE_CONTIGUOUS;
    cmd.cdw11 |= 1 << 16; // cq id for this sq
    if (!nvme_exec_command(&adminq, &cmd, NULL)) {
        printf("nvme: create sq command failed\n");
        goto out_delete_cq;
    }

    if (nvme_type == NVME_T8132) {
        // Extra write required to set up the IO queues on M4+.
        // Otherwise, the ANS crashes and the crashlog says
        // `I/O SQ  : 0x000000000` / `I/O CQ  : 0x000000000`.
        write64_lo_hi(nvme_qreg(NVME_IOQ_CQES), (u64)ioq.cqes);
        write64_lo_hi(nvme_qreg(NVME_IOQ_CMDS), (u64)ioq.cmds);
    }

    nvme_session_from_off = from_off;
    nvme_initialized = true;
    printf("nvme: initialized at 0x%lx\n", nvme_base);
    return true;

out_delete_cq:
    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_DELETE_CQ;
    cmd.cdw10 = 1; // cq id
    if (!nvme_exec_command(&adminq, &cmd, NULL))
        printf("nvme: delete cq command failed\n");
out_disable_ctrl:
    nvme_ctrl_shutdown();
    nvme_ctrl_disable();
    nvme_poll_syslog();
out_shutdown:
    if (from_off || adopted) {
        /* ANS may still reference the queues if controller shutdown failed. */
        printf("nvme: preserving ANS queues after setup failure; reboot required\n");
        goto out_preserve;
    }
    if (nvme_type != NVME_T8132)
        nvme_ans_sleep_and_reset();
out_rtkit:
    if (nvme_type == NVME_T8132 && nvme_asc && asc_cpu_running(nvme_asc)) {
        printf("nvme: preserving running post-M4 ANS after setup failure; reboot required\n");
        goto out_preserve;
    }
    rtkit_free(nvme_rtkit);
out_sart:
    sart_free(nvme_sart);
out_asc:
    asc_free(nvme_asc);
out_ioq:
    free_queue(&ioq);
out_adminq:
    free_queue(&adminq);
out_reset:
    memset(&adminq, 0, sizeof(adminq));
    memset(&ioq, 0, sizeof(ioq));
    nvme_asc = NULL;
    nvme_rtkit = NULL;
    nvme_sart = NULL;
    nvme_base = 0;
    nvmmu_base = 0;
    nvme_lsq_base = 0;
    nvme_lsq_in_nvmmu = false;
    nvme_die = 0;
    return false;

out_preserve:
    /* Retained DMA resources must not be reused or handed off to another image. */
    nvme_reboot_required = true;
    return false;
}

void nvme_ensure_shutdown(void)
{
    if (nvme_post_m4()) {
        printf("nvme: refusing post-M4 ANS power-down\n");
        return;
    }

    nvme_asc = asc_init("/arm-io/ans");
    if (!nvme_asc)
        return;

    if (!asc_cpu_running(nvme_asc)) {
        printf("nvme: ANS not running\n");
        asc_free(nvme_asc);
        nvme_asc = NULL;
        return;
    }

    printf("nvme: Found ANS left powered, doing a proper shutdown\n");

    nvme_sart = sart_init("/arm-io/sart-ans");
    if (!nvme_sart)
        goto fail;

    nvme_rtkit = rtkit_init("nvme", nvme_asc, NULL, NULL, nvme_sart, false);
    if (!nvme_rtkit)
        goto fail;

    if (!rtkit_boot(nvme_rtkit)) {
        rtkit_free(nvme_rtkit);
        nvme_rtkit = NULL;
    }

fail:
    nvme_ans_sleep_and_reset();
    if (nvme_rtkit) {
        rtkit_free(nvme_rtkit);
        nvme_rtkit = NULL;
    }
    if (nvme_sart) {
        sart_free(nvme_sart);
        nvme_sart = NULL;
    }
    asc_free(nvme_asc);
    nvme_asc = NULL;
}

/*
 * D5: the controller lock (nvme.h).  An owner-tagged CPU lock rather than a spinlock_t, so the
 * reset path can ask who holds it and wait a bounded time.
 */
static s64 nvme_lock_cpu = -1;
static u32 nvme_lock_depth;

bool nvme_lock_acquire(u32 usec)
{
    s64 me = smp_id();
    if (__atomic_load_n(&nvme_lock_cpu, __ATOMIC_ACQUIRE) == me) {
        nvme_lock_depth++;
        return true;
    }
    u64 timeout = usec ? timeout_calculate(usec) : 0;
    while (1) {
        s64 free_ = -1;
        if (__atomic_compare_exchange_n(&nvme_lock_cpu, &free_, me, false, __ATOMIC_ACQUIRE,
                                        __ATOMIC_RELAXED)) {
            nvme_lock_depth = 1;
            return true;
        }
        if (usec && timeout_expired(timeout))
            return false;
        /* A bounded wait is progress: keep the carrier's watchdog quiet meanwhile. */
        if (usec && nvme_poll_hook)
            nvme_poll_hook();
    }
}

void nvme_lock_release(void)
{
    if (__atomic_load_n(&nvme_lock_cpu, __ATOMIC_RELAXED) != smp_id() || !nvme_lock_depth)
        return;
    if (!--nvme_lock_depth)
        __atomic_store_n(&nvme_lock_cpu, -1, __ATOMIC_RELEASE);
}

int nvme_lock_owner(void)
{
    return (int)__atomic_load_n(&nvme_lock_cpu, __ATOMIC_ACQUIRE);
}

bool nvme_shutdown_for_reset(bool mailbox)
{
    if (!nvme_base || (!nvme_initialized && !nvme_reboot_required))
        return true; /* no session: nothing for the controller to commit */
    if (nvme_shst_confirmed)
        return true; /* the normal shutdown completed; a later step (disable, quiesce) failed */
    u32 csts = read32(nvme_base + NVME_CSTS);
    if (FIELD_GET(NVME_CSTS_SHST, csts) == NVME_CSTS_SHST_DONE)
        return true;
    if (!(read32(nvme_base + NVME_CC) & NVME_CC_EN) || !(csts & NVME_CSTS_RDY)) {
        printf("nvme: reset shutdown: controller not enabled (CC 0x%x, CSTS 0x%x)\n",
               read32(nvme_base + NVME_CC), csts);
        return false;
    }
    bool done = nvme_ctrl_shutdown_poll(mailbox);
    if (done)
        nvme_shst_confirmed = true;
    printf("nvme: reset shutdown: CC.SHN normal%s, SHST %s (CSTS 0x%x)\n",
           mailbox ? "" : " (CSTS only, mailbox left to its owner)", done ? "done" : "NOT done",
           read32(nvme_base + NVME_CSTS));
    return done;
}

/*
 * A guest that drives ANS itself (Windows on J514s, where /arm-io is the guest's) leaves aura no
 * NVMe session, so nvme_shutdown_for_reset() has nothing to close. Ask the controller for a normal
 * shutdown through CC.SHN and wait for CSTS.SHST, then clear CC.EN and wait for CSTS.RDY = 0, also
 * when the guest did only the first half. CC and CSTS only: the guest's queues and RTKit mailbox
 * are not touched. True when nothing can be in flight (ANS powered off, the controller disabled) or
 * once the controller confirms both; false otherwise, and the caller must not reset.
 */
static int nvme_ans_die(void);

bool nvme_guest_controller_shutdown(void)
{
    int adt_path[8];
    u64 base = 0, size = 0;
    int node = adt_path_offset_trace(adt, "/arm-io/ans", adt_path);
    /*
     * M1-M3 and T8152 (nvme-secure-reg-layout, where CC/CSTS stay at the standard
     * offsets in reg[3]) keep the NVMe registers in reg[3]; the split secure BAR
     * (T8132/T8140/T8142/T605x) moves them to reg[9], as nvme_init() reads them.
     */
    u32 secure_len = 0;
    bool split = node >= 0 && adt_getprop(adt, node, "nvme-secure-bar", &secure_len);

    if (split && (secure_len || !adt_is_compatible(adt, node, "iop,ascwrap-v6"))) {
        printf("nvme: guest controller shutdown: invalid split secure BAR descriptor\n");
        return false;
    }
    if (node < 0 || adt_get_reg(adt, adt_path, "reg", split ? 9 : 3, &base, &size) < 0 || !base ||
        size < NVME_CSTS + sizeof(u32)) {
        printf("nvme: guest controller shutdown: no ANS NVMe register window in the ADT\n");
        return false;
    }
    int die = nvme_ans_die();
    if (die < 0)
        die = 0;
    int powered = pmgr_adt_is_powered("/arm-io/ans");
    if (powered < 0)
        powered = pmgr_name_is_powered(die, "ANS2");
    if (powered < 0)
        powered = pmgr_name_is_powered(die, "ANS");
    if (powered == 1) {
        /*
         * When /arm-io/ans has no clock-gates (or only lists one gate), also verify
         * ANS and any present storage-fabric gates on this die before touching MMIO.
         */
        static const char *const st_gates[] = {
            "ANS2", "ANS", "APCIE_SYS_ST", "APCIE_SYS_ST0", "APCIE_ST", "APCIE_ST0",
        };
        for (size_t i = 0; i < ARRAY_SIZE(st_gates); i++) {
            if (pmgr_name_is_powered(die, st_gates[i]) == 0) {
                powered = 0;
                break;
            }
        }
    }
    if (powered == 0) {
        printf("nvme: guest controller shutdown: ANS is powered off; nothing in flight\n");
        return true;
    }
    if (powered < 0) {
        printf("nvme: guest controller shutdown: ANS power state unknown\n");
        return false;
    }

    enum exc_guard_t guard = exc_guard;
    int faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    u32 cc = read32(base + NVME_CC), csts = read32(base + NVME_CSTS);
    sysop("dsb sy");
    sysop("isb");
    if (exc_count != faults) {
        exc_guard = guard;
        printf("nvme: guest controller shutdown: MMIO fault reading CC/CSTS\n");
        return false;
    }
    bool shst_done = FIELD_GET(NVME_CSTS_SHST, csts) == NVME_CSTS_SHST_DONE;
    if (!(cc & NVME_CC_EN) && !(csts & NVME_CSTS_RDY)) {
        exc_guard = guard;
        printf("nvme: guest controller shutdown: %s (CC 0x%x, CSTS 0x%x)\n",
               shst_done ? "already shut down" : "controller not running", cc, csts);
        return true;
    }

    /* Not ready, or disabled already (stopping): there is nothing to shut down, only EN and RDY. */
    bool done = shst_done || !(cc & NVME_CC_EN) || !(csts & NVME_CSTS_RDY);
    if (!done) {
        u64 timeout = timeout_calculate(NVME_SHUTDOWN_TIMEOUT);
        mask32(base + NVME_CC, NVME_CC_SHN, FIELD_PREP(NVME_CC_SHN, NVME_CC_SHN_NORMAL));
        while (exc_count == faults &&
               FIELD_GET(NVME_CSTS_SHST, read32(base + NVME_CSTS)) != NVME_CSTS_SHST_DONE &&
               !timeout_expired(timeout))
            ;
        csts = read32(base + NVME_CSTS);
        sysop("dsb sy");
        sysop("isb");
        done = exc_count == faults && FIELD_GET(NVME_CSTS_SHST, csts) == NVME_CSTS_SHST_DONE;
    }
    if (done) {
        /* A controller left enabled across the reset can keep the next boot stage from starting. */
        u64 timeout = timeout_calculate(NVME_SHUTDOWN_TIMEOUT);
        clear32(base + NVME_CC, NVME_CC_EN);
        while (exc_count == faults && (read32(base + NVME_CSTS) & NVME_CSTS_RDY) &&
               !timeout_expired(timeout))
            ;
        csts = read32(base + NVME_CSTS);
        sysop("dsb sy");
        sysop("isb");
        done = exc_count == faults && !(csts & NVME_CSTS_RDY);
    }
    u32 end_cc = read32(base + NVME_CC), end_csts = read32(base + NVME_CSTS);
    sysop("dsb sy");
    sysop("isb");
    bool faulted = exc_count != faults;
    exc_guard = guard;
    if (faulted) {
        printf("nvme: guest controller shutdown: MMIO fault during shutdown\n");
        return false;
    }
    printf("nvme: guest controller shutdown: %s (CC 0x%x, CSTS 0x%x)\n", done ? "done" : "NOT done",
           end_cc, end_csts);
    return done;
}

/*
 * Post-M4: an earlier stage powered ANS off and passed its SART entries on (nvme.sart=), and this
 * stage hasn't started it again.
 */
bool nvme_post_m4_passed_off(void)
{
    return !nvme_initialized && nvme_sart_saved_cnt && nvme_post_m4();
}

/*
 * A proxy kboot (P_KBOOT_PREPARE_DT, then P_KBOOT_BOOT) hands Linux this stage's ANS session, as
 * payload.c's boot= does. Key on the same controller state nvme_shutdown() acts on for boot=
 * (NVME_T8132 with non-secure registers), so the two Linux entry points cannot drift apart: the
 * tree describes ANS as running, and nvme_shutdown() verifies the controller and leaves it and
 * RTKit to Linux, or refuses an unhealthy one and the stage returns to the proxy.
 */
bool nvme_keep_for_kboot(bool keep)
{
    nvme_keep_running_for_linux =
        keep && nvme_initialized && nvme_type == NVME_T8132 && !nvme_secure_regs;
    return nvme_keep_running_for_linux;
}

bool nvme_keeping_for_linux(void)
{
    return nvme_keep_running_for_linux && nvme_initialized && nvme_type == NVME_T8132 &&
           !nvme_secure_regs;
}

/*
 * The last step, the RTKit handshake, waits for the ANS firmware to finish its own work first. Name
 * the phases, so a slow handoff shows where it spent its time and how long the firmware had run.
 */
static void nvme_log_shutdown(u64 start, u64 queues, u64 disabled, const char *ctrl,
                              const char *rtkit)
{
    u64 end = get_ticks();

    printf("nvme: shutdown %lu ms: queues %lu ms, %s %lu ms, %s %lu ms; ANS up %lu ms\n",
           ticks_to_msecs(end - start), ticks_to_msecs(queues - start), ctrl,
           ticks_to_msecs(disabled - queues), rtkit, ticks_to_msecs(end - disabled),
           nvme_boot_ticks ? ticks_to_msecs(end - nvme_boot_ticks) : 0);
}

static bool nvme_shutdown_inner(void)
{
    if (nvme_reboot_required) {
        printf("nvme: refusing shutdown after setup failure; reboot required\n");
        return false;
    }
    if (!nvme_initialized) {
        // nvme_ensure_shutdown();
        return true;
    }
    if (nvme_multi_fallback_reads)
        printf("nvme: %u multi-block reads were served one block per command\n",
               nvme_multi_fallback_reads);

    /* A failed queue can still own DMA even when the controller looks ready. */
    if (nvme_type == NVME_T8132 && (adminq.failed || ioq.failed))
        goto out_preserve;

    if (nvme_type == NVME_T8132 && nvme_keep_running_for_linux && !nvme_secure_regs) {
        u32 cc = read32(nvme_base + NVME_CC);
        u32 csts = read32(nvme_base + NVME_CSTS);
        u32 boot_status = read32(nvme_base + NVME_BOOT_STATUS);
        if (!nvme_asc || !asc_cpu_running(nvme_asc) || boot_status != NVME_BOOT_STATUS_OK ||
            !(cc & NVME_CC_EN) || !(csts & NVME_CSTS_RDY) || (csts & NVME_CSTS_CFS)) {
            printf("nvme: refusing Linux handoff: CC=0x%x CSTS=0x%x BOOT_STATUS=0x%x\n", cc, csts,
                   boot_status);
            return false;
        }
        nvme_initialized = false;
        nvme_keep_running_for_linux = false;
        printf("nvme: leaving controller and RTKit running for Linux adoption\n");
        return true;
    }

    struct nvme_command cmd;
    u64 t_start = get_ticks();

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_DELETE_SQ;
    cmd.cdw10 = 1; // sq id
    if (!nvme_exec_command(&adminq, &cmd, NULL)) {
        printf("nvme: delete sq command failed\n");
        if (nvme_type == NVME_T8132)
            goto out_preserve;
    }

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_DELETE_CQ;
    cmd.cdw10 = 1; // cq id
    if (!nvme_exec_command(&adminq, &cmd, NULL)) {
        printf("nvme: delete cq command failed\n");
        if (nvme_type == NVME_T8132)
            goto out_preserve;
    }

    /*
     * T6040/T6041: the firmware acknowledges neither an RTKit power transition (quiesce times out)
     * nor a start after power-off (no HELLO), but a session left fully running is adopted by the
     * next nvme_init() and reads correctly (J614c, 3/3 cycles). T8132 is handed on the same way
     * (J713). Hand it on with the controller enabled and RTKit untouched; only the I/O queue
     * registers are cleared. A next stage that asks for a quiesced ANS still gets one.
     *
     * Only a session that came to this stage running, iBoot's or one an earlier stage handed on
     * live, goes on live. One this stage started from off goes on as it came, powered off with
     * its SART entries passed on: the earlier stage chose that, and the firmware has just shown
     * it starts from off. On a J713, a 1.0.0b13 Stage 1 (ANS off, nvme.sart=) followed by a
     * Stage 1 that handed its from-off session on live reset the Mac at the handoff, whichever
     * Stage 2 came next.
     */
    if (nvme_will_hand_on_live()) {
        write64_lo_hi(nvme_qreg(NVME_IOQ_CMDS), 0);
        write64_lo_hi(nvme_qreg(NVME_IOQ_CQES), 0);
        nvme_initialized = false;
        nvme_handed_on_live = true;
        printf("nvme: handing the live ANS session on: CC=0x%x CSTS=0x%x BOOT_STATUS=0x%x\n",
               read32(nvme_base + NVME_CC), read32(nvme_base + NVME_CSTS),
               read32(nvme_base + NVME_BOOT_STATUS));
        return true;
    }
    if (nvme_type == NVME_T8132 && !nvme_secure_regs && !nvme_quiesce_for_next) {
        write64_lo_hi(nvme_qreg(NVME_IOQ_CMDS), 0);
        write64_lo_hi(nvme_qreg(NVME_IOQ_CQES), 0);
        if (!nvme_ans_power_off())
            goto out_preserve;
        /* The firmware keeps the RTKit buffers through the power loss: they stay allocated. */
        free_queue(&ioq);
        free_queue(&adminq);
        nvme_initialized = false;
        return true;
    }

    u64 t_queues = get_ticks();
    /*
     * The M1-M3 firmware finishes its GC bitmap rebuild and saves its context before it stops,
     * for a normal shutdown or, without one, inside the RTKit sleep below. Skipping the shutdown
     * saves nothing there; it only moves that work (0.15 to 0.55 s, varying by boot) under the
     * sleep handshake. T8152 keeps its session running, so only a stage that wrote pays there.
     */
    bool normal_shutdown = nvme_wrote || nvme_force_normal_shutdown || nvme_type != NVME_T8132;
    if (normal_shutdown && !nvme_ctrl_shutdown()) {
        printf("nvme: timeout while waiting for controller shutdown\n");
        if (nvme_type == NVME_T8132)
            goto out_preserve;
    } else if (normal_shutdown) {
        nvme_shst_confirmed = true;
    }
    if (!nvme_ctrl_disable()) {
        printf("nvme: timeout while waiting for CSTS.RDY to clear\n");
        if (nvme_type == NVME_T8132)
            goto out_preserve;
    }
    u64 t_disabled = get_ticks();
    const char *ctrl = normal_shutdown ? "shutdown+disable" : "disable";

    if (nvme_type == NVME_T8132) {
        /* T8152: Linux wakes ANS with a fresh RTKit handshake and neither adopts a live session
         * nor restarts a stopped ANS. Quiesce RTKit and leave the ASC running, as iBoot does. */
        write64_lo_hi(nvme_qreg(NVME_IOQ_CMDS), 0);
        write64_lo_hi(nvme_qreg(NVME_IOQ_CQES), 0);
        bool quiesced = nvme_own_rtkit() && rtkit_quiesce_timed(nvme_rtkit, NVME_QUIESCE_TIMEOUT);
        nvme_log_shutdown(t_start, t_queues, t_disabled, ctrl,
                          quiesced ? "RTKit quiesce" : "RTKit quiesce FAILED");
        if (!quiesced)
            goto out_preserve;
        nvme_fence_on = false;
        nvme_xart_fence_on = false;
        nvme_xart_writable = false;
        nvme_force_normal_shutdown = false;
        nvme_initialized = false;
        printf("nvme: controller disabled%s, RTKit quiesced\n",
               normal_shutdown ? " after a normal shutdown" : "");
        return true;
    }

    bool asleep = nvme_ans_sleep_and_reset();
    nvme_log_shutdown(t_start, t_queues, t_disabled, ctrl,
                      asleep ? "IOP sleep" : "IOP sleep FAILED");
    rtkit_free(nvme_rtkit);
    sart_free(nvme_sart);
    asc_free(nvme_asc);
    free_queue(&ioq);
    free_queue(&adminq);
    nvme_initialized = false;

    printf("nvme: shutdown done\n");
    return true;

out_preserve:
    /* Leave every queue allocation and the live RTKit session owned. */
    nvme_reboot_required = true;
    printf("nvme: unsafe post-M4 queue handoff; retaining DMA resources until reboot\n");
    return false;
}

bool nvme_shutdown(void)
{
    bool ok = nvme_shutdown_inner();
    nvme_quiesce_for_next = false;
    nvme_force_normal_shutdown = false;
    return ok;
}

static int nvme_ans_die(void)
{
    int adt_path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/ans", adt_path);
    if (node < 0)
        return -1;

    u32 len = 0;
    const u32 *cg = adt_getprop(adt, node, "clock-gates", &len);
    if (cg && len >= sizeof(*cg) && (len % sizeof(*cg)) == 0) {
        u32 val;
        memcpy(&val, cg, sizeof(val));
        return FIELD_GET(PMGR_DIE_ID, val);
    }

    u64 base = 0;
    if (adt_get_reg(adt, adt_path, "reg", 3, &base, NULL) >= 0 && base)
        return (base >> 37) & 3;
    if (adt_get_reg(adt, adt_path, "reg", 0, &base, NULL) >= 0 && base)
        return (base >> 37) & 3;

    return 0;
}

/*
 * Check whether ANS's PMGR power domain is active before touching /arm-io/sart-ans:
 * reading SART registers while ANS is power-gated faults the bus.
 */
static bool nvme_ans_is_powered(void)
{
    int die = nvme_ans_die();
    if (die < 0)
        return false;

    int on = pmgr_power_is_on(die, "ANS");
    if (on < 0)
        on = pmgr_power_is_on(die, "ANS2");
    return on > 0;
}

/*
 * ANS's SART entries for the next stage, and whether ANS will be off when it starts: this
 * stage's own session unless Linux adopts it, else what an earlier stage powered off with, else
 * a running session an older stage passed on, which the next stage receives as it is.
 */
int nvme_sart_entries(struct sart_entry *entries, int max, bool *off)
{
    *off = false;
    /*
     * A session handed on running is the next stage's to adopt; entries kept from an earlier
     * power-off no longer describe it (J713: nvme.sart= beside a live ANS faulted the next stage).
     */
    if (nvme_handed_on_live)
        return 0;
    if (nvme_initialized) {
        if (nvme_type != NVME_T8132 || nvme_will_hand_on_live())
            return 0;
        *off = !nvme_secure_regs && !nvme_keep_running_for_linux;
        return sart_get_entries(nvme_sart, entries, max);
    }
    if (nvme_sart_saved_cnt) {
        *off = true;
        memcpy(entries, nvme_sart_saved, min(max, nvme_sart_saved_cnt) * sizeof(*entries));
        return min(max, nvme_sart_saved_cnt);
    }
    if (!nvme_post_m4())
        return 0;
    if (!nvme_ans_is_powered())
        return 0;
    sart_dev_t *sart = sart_init("/arm-io/sart-ans");
    int count = sart ? sart_get_entries(sart, entries, max) : 0;
    if (sart)
        sart_release(sart);
    return count;
}

/* "nvme.sart=" and, per entry, (index << 8 | flags), address and size as 16 hex digits each */
char *nvme_sart_var(void)
{
    static char var[sizeof("nvme.sart=") + 16 * 48];
    struct sart_entry e[16];
    bool off;
    int n = nvme_sart_entries(e, ARRAY_SIZE(e), &off);
    char *p = var + snprintf(var, sizeof(var), "nvme.sart=");

    if (!off || !n)
        return NULL;
    for (int i = 0; i < n; i++)
        p += snprintf(p, var + sizeof(var) - p, "%016lx%016lx%016lx",
                      (u64)e[i].index << 8 | e[i].flags, e[i].paddr, e[i].size);
    return var;
}

bool nvme_set_sart_var(const char *val)
{
    size_t len = strlen(val);
    u64 word[3];

    nvme_sart_saved_cnt = 0;
    if (len % 48 || len / 48 > ARRAY_SIZE(nvme_sart_saved)) {
        printf("nvme: malformed nvme.sart\n");
        return false;
    }
    for (size_t i = 0; i < len / 16; i++) {
        word[i % 3] = 0;
        for (int d = 0; d < 16; d++) {
            char c = val[16 * i + d];
            word[i % 3] = word[i % 3] << 4 | (c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
        }
        if (i % 3 == 2)
            nvme_sart_saved[nvme_sart_saved_cnt++] = (struct sart_entry){
                .index = word[0] >> 8, .flags = word[0], .paddr = word[1], .size = word[2]};
    }
    return true;
}

/*
 * T8142, for an OS loader that wakes ANS as iBoot hands it over: Mu's AppleNANDStorageDxe takes
 * its WAKE path (INIT to a running CPU, then HELLO) when ANS's CPU runs, and its COLD path
 * otherwise. Only WAKE has been seen to work on T8142 (the 2026-11-06 J813 run, iBoot's session).
 *
 * A host-launched resident does not get iBoot's session when an earlier aura stage used the
 * drive: a 1.0.0b20 Stage 1 that read its ESP (aura-proxy, aura-try, Stage 2) powered ANS off
 * after an RTKit idle (nvme_ans_power_off()) and kept the SART entries in its own memory, which
 * a host chainload does not pass on. ANS then reaches Mu with its CPU stopped, the I2A mailbox
 * disabled by the idle, ST0_AUS5/ST0_AUS5_AON off, and only ANS/APCIE_ST/APCIE_SYS_ST back on
 * (pmgr_init() re-enables those as parents of APCIE_PHY_SW). Mu's cold start got no HELLO there.
 *
 * Start it again here the way an aura Stage 2 does after that power-off: the SART still holds
 * the entries (read them back as nvme.sart= would have passed them), power the storage gates in
 * order, warm-start the firmware (with nvme_ans_power_on()'s reset and cold fallbacks), bring the
 * controller up, then hand it on as iBoot does: normal shutdown, disable, RTKit quiesced, CPU
 * left running. A running ANS (iBoot's session) is left exactly as it is. Returns 0 when ANS's
 * CPU runs for the next owner.
 */
/* 1: T8142's storage PHY gate ST0_AUS5 is not active (an earlier stage powered ANS off), 0: it
 * is, -1: unknown. */
static int nvme_t8142_storage_gate_off(void)
{
    if (chip_id == T8132 || chip_id == T8140) {
        if (nvme_sart_saved_cnt)
            return 1;
        int st = pmgr_name_is_powered(0, "APCIE_ST");
        int sys_st = pmgr_name_is_powered(0, "APCIE_SYS_ST");
        if (st == 0 || sys_st == 0)
            return 1;
        if (st == 1 && sys_st == 1)
            return 0;
        return -1;
    }

    int count = pmgr_device_count();

    for (int i = 0; i < count; i++) {
        struct pmgr_gate g;
        if (pmgr_device_at(i, &g) || g.virt || !g.psreg ||
            (strncmp(g.name, "ST0_AUS5", 16) && strncmp(g.name, "APHY_ST0_AUS5", 16)))
            continue;
        return FIELD_GET(GENMASK(7, 4), read32(g.psreg)) != PMGR_PS_ACTIVE;
    }
    return -1;
}

int nvme_prepare_wake_handoff(void)
{
    if ((chip_id != T8132 && chip_id != T8140 && chip_id != T8142 && chip_id != T6050 &&
         chip_id != T6051 && chip_id != T8152) ||
        !nvme_post_m4())
        return 0;
    if (nvme_reboot_required) {
        printf("nvme: wake handoff: an earlier setup failure holds ANS; not touching it\n");
        return -1;
    }
    if (nvme_initialized) {
        nvme_quiesce_for_next = true;
        nvme_request_normal_shutdown();
        return nvme_shutdown() ? 0 : -1;
    }

    /*
     * Capture the storage PHY gate state before touching ANS power. On T6050, pmgr_init() can
     * leave ANS itself powered off after Stage 1's pcie_ans_power_off(), and reading ASC status
     * on an unpowered ANS aborts at EL2h.
     */
    int gate_off = nvme_t8142_storage_gate_off();
    int ans_powered = pmgr_name_is_powered(0, "ANS");
    if (ans_powered < 0)
        ans_powered = pmgr_name_is_powered(0, "ANS2");
    if (ans_powered == 0) {
        printf("nvme: wake handoff: ANS power domain is off; powering storage gates on\n");
        if (pcie_ans_power_on()) {
            printf("nvme: wake handoff: couldn't power ANS back on\n");
            return -1;
        }
        gate_off = 1;
    }

    asc_dev_t *asc = asc_init("/arm-io/ans");
    if (!asc)
        return -1;
    bool running = asc_cpu_running(asc);
    u32 status = asc_cpu_status(asc);
    asc_free(asc);
    if (running) {
        printf("nvme: wake handoff: ANS running (CPU status 0x%x); left as it is\n", status);
        return 0;
    }
    /*
     * Stopped with its storage power on: a stage handed it on reset for a cold start (the winmu
     * ESP Stage 2's nvme_cold_handoff()). Its firmware isn't resuming a power-off; leave it.
     */
    if (gate_off != 1) {
        printf("nvme: wake handoff: ANS stopped (CPU status 0x%x), ST0_AUS5 %s; left for a cold "
               "start\n",
               status, gate_off ? "state unknown" : "on");
        return 0;
    }

    sart_dev_t *sart = sart_init("/arm-io/sart-ans");
    if (!sart)
        return -1;
    if (!nvme_sart_saved_cnt)
        nvme_sart_saved_cnt =
            sart_get_entries(sart, nvme_sart_saved, ARRAY_SIZE(nvme_sart_saved));
    sart_release(sart);
    printf("nvme: wake handoff: ANS stopped (CPU status 0x%x) and ST0_AUS5 off: an earlier stage "
           "powered it off; starting it again with the %d SART entries it kept\n",
           status, nvme_sart_saved_cnt);
    if (!nvme_sart_saved_cnt) {
        printf("nvme: wake handoff: no SART entries to start ANS with\n");
        return -1;
    }

    nvme_quiesce_for_next = true;
    if (!nvme_init()) {
        nvme_quiesce_for_next = false;
        printf("nvme: wake handoff: ANS didn't start\n");
        return -1;
    }
    nvme_request_normal_shutdown();
    if (!nvme_shutdown()) {
        printf("nvme: wake handoff: ANS couldn't be quiesced\n");
        return -1;
    }
    running = nvme_asc && asc_cpu_running(nvme_asc);
    printf("nvme: wake handoff: ANS %s, RTKit quiesced, controller shut down and disabled\n",
           running ? "running" : "NOT running");
    return running ? 0 : -1;
}

bool nvme_flush(u32 nsid)
{
    struct nvme_command cmd;

    if (nvme_reboot_required || !nvme_initialized)
        return false;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_CMD_FLUSH;
    cmd.nsid = nsid;
    nvme_wrote = true;

    return nvme_exec_io_write(&cmd, "flush");
}

static bool nvme_submit_read(u32 nsid, u64 lba, void *buffer, u32 count, u64 prp2)
{
    struct nvme_command cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_CMD_READ;
    cmd.nsid = nsid;
    cmd.prp1 = (u64)buffer;
    cmd.prp2 = prp2;
    cmd.cdw10 = lba;
    cmd.cdw11 = lba >> 32;
    cmd.cdw12 = count - 1;

    return nvme_exec_command(&ioq, &cmd, NULL);
}

bool nvme_read_blocks(u32 nsid, u64 lba, void *buffer, u32 count)
{
    if (nvme_reboot_required || !nvme_initialized || ioq.failed || !count ||
        count > NVME_MAX_READ_BLOCKS || ((u64)buffer & (SZ_4K - 1)) ||
        lba > UINT64_MAX - (count - 1) || !nvme_fence_allows(nsid, lba, count))
        return false;

    if (count > 1 && nvme_multi_enabled) {
        if (!nvme_verify_bounce)
            nvme_verify_bounce = memalign(SZ_16K, SZ_4K);
        if (count > 2 && !nvme_prp_list)
            nvme_prp_list = memalign(SZ_16K, SZ_4K);
        if (nvme_verify_bounce && (count <= 2 || nvme_prp_list)) {
            /* NVMe 2.0 4.1.1: PRP1 is the first page; PRP2 the second, or a PRP list. */
            u64 prp2 = (u64)buffer + SZ_4K;
            if (count > 2) {
                for (u32 i = 1; i < count; i++)
                    nvme_prp_list[i - 1] = (u64)buffer + (u64)i * SZ_4K;
                prp2 = (u64)nvme_prp_list;
            }
            if (!nvme_multi_verified)
                memset(buffer, 0xa5, (size_t)count * SZ_4K);
            if (!nvme_submit_read(nsid, lba, buffer, count, prp2)) {
                /* The failed command's status is printed by nvme_exec_command(). */
                printf("nvme: %u-block read at LBA 0x%lx failed%s\n", count, lba,
                       nvme_multi_verified ? " after earlier reads verified" : "");
            } else {
                if (nvme_multi_verified)
                    return true;

                u8 *bytes = buffer;
                bool verified = true;
                for (u32 i = 0; i < 2; i++) {
                    u32 block = i ? count - 1 : 0;
                    memset(nvme_verify_bounce, 0x5a, SZ_4K);
                    if (!nvme_submit_read(nsid, lba + block, nvme_verify_bounce, 1, 0)) {
                        printf("nvme: single-block read of LBA 0x%lx for the check failed\n",
                               lba + block);
                        verified = false;
                        break;
                    }
                    const u8 *got = bytes + (size_t)block * SZ_4K;
                    if (memcmp(nvme_verify_bounce, got, SZ_4K)) {
                        u32 off = 0;
                        while (got[off] == nvme_verify_bounce[off])
                            off++;
                        printf("nvme: %u-block read at LBA 0x%lx: block %u (LBA 0x%lx) differs "
                               "from a single-block read at byte 0x%x (0x%02x, want 0x%02x)\n",
                               count, lba, block, lba + block, off, got[off],
                               nvme_verify_bounce[off]);
                        verified = false;
                        break;
                    }
                }
                if (verified) {
                    nvme_multi_verified = true;
                    printf("nvme: %u-block reads verified\n", count);
                    return true;
                }
            }
            if (nvme_cmd_timed_out)
                return false;
            printf("nvme: multi-block reads OFF for this boot; reading one block per command\n");
            nvme_multi_enabled = false;
        } else {
            printf("nvme: no memory for the PRP list; reading one block per command\n");
            nvme_multi_enabled = false;
        }
    }
    if (count > 1 && !nvme_multi_enabled)
        nvme_multi_fallback_reads++;

    u8 *bytes = buffer;
    for (u32 i = 0; i < count; i++) {
        if (!nvme_submit_read(nsid, lba + i, bytes + (size_t)i * SZ_4K, 1, 0))
            return false;
    }
    return true;
}

/* After a lost I/O completion the controller may still write into the destination. */
bool nvme_dma_uncertain(void)
{
    return ioq.failed;
}

bool nvme_read(u32 nsid, u64 lba, void *buffer)
{
    return nvme_read_blocks(nsid, lba, buffer, 1);
}

bool nvme_write(u32 nsid, u64 lba, const void *buffer)
{
    struct nvme_command cmd;

    if (nvme_reboot_required || !nvme_initialized || ioq.failed || ((u64)buffer & (SZ_4K - 1)) ||
        !nvme_fence_allows(nsid, lba, 1))
        return false;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_CMD_WRITE;
    cmd.nsid = nsid;
    cmd.prp1 = (u64)buffer;
    cmd.cdw10 = lba;
    cmd.cdw11 = lba >> 32;
    cmd.cdw12 = 0;
    /* Shut the controller down normally so it writes back its cache. */
    nvme_wrote = true;

    return nvme_exec_io_write(&cmd, "write");
}

#ifdef SPTM_VIRT
/*
 * What an aura stage gave ANS: its RTKit buffers, in the OS's DRAM (cur_boot_args), outside the
 * firmware's own segments. iBoot's entries (MMIO pages, its carve-outs) stay for XNU.
 */
static bool nvme_aura_memory(int nub, u64 pa, u64 size)
{
    u32 len = 0;
    const u8 *seg = adt_getprop(adt, nub, "segment-ranges", &len);
    struct adt_segment_ranges r;

    if (pa < cur_boot_args.phys_base ||
        pa + size > cur_boot_args.phys_base + cur_boot_args.mem_size)
        return false;
    for (u32 off = 0; seg && off + sizeof(r) <= len; off += sizeof(r)) {
        memcpy(&r, seg + off, sizeof(r));
        if (pa < r.phys + r.size && r.phys < pa + size)
            return false;
    }
    return true;
}

#define NVME_SART_ENTRIES 16

/* A reset of ANS's own gate (on T8140 its ADT gate is APCIE_SYS_ST-V); SART entries put back. */
static int nvme_cold_reset(int die, asc_dev_t *asc, sart_dev_t *sart, const u64 *pa,
                           const size_t *sz)
{
    u32 before = asc_cpu_status(asc);
    int ret = pmgr_reset_held(die, "ANS");

    /* 0x6a on the J700 right after a reset (bit 3 with the CPU stopped and idle). */
    printf("nvme: cold handoff: CPU status 0x%x before the reset, 0x%x after\n", before,
           asc_cpu_status(asc));

    for (int i = 0; sart && i < NVME_SART_ENTRIES; i++) {
        u64 now_pa;
        size_t now_sz;
        if (!sz[i] ||
            (sart_get_allowed(sart, i, &now_pa, &now_sz) && now_pa == pa[i] && now_sz == sz[i]))
            continue;
        printf("nvme: cold handoff: SART entry %d lost in the reset: put back\n", i);
        sart_set_allowed(sart, i, pa[i], sz[i]);
    }
    return ret;
}

/*
 * For an OS that starts ANS itself, as XNU does from an iop-ans-nub without "quiesced": end the
 * session an earlier stage left (iBoot's, or one an aura stage negotiated and kept), with the
 * controller off first. The firmware goes to SLEEP (with idle, IDLE as before macOS's own sleep),
 * its CPU stops, the aura stage's SART entries go, and ANS is reset with its power and iBoot's
 * entries kept, so that XNU registers those as at a normal boot. Unless no_probe, ANS is started
 * once to check that it says HELLO from cold, then stopped and reset again. XNU then maps the
 * firmware and sets RUN, and the firmware boots with no earlier session. Returns 0 when ready.
 */
int nvme_cold_handoff(bool idle, bool no_probe)
{
    const char *path = "/arm-io/ans";
    int node = adt_path_offset(adt, path);
    int nub = adt_path_offset(adt, "/arm-io/ans/iop-ans-nub");
    u64 pa[NVME_SART_ENTRIES] = {0};
    size_t sz[NVME_SART_ENTRIES] = {0};
    int ret = -1, die = 0;
    u32 cg;

    if (nvme_initialized && !nvme_shutdown())
        return -1;
    if (node < 0 || nub < 0) {
        printf("nvme: cold handoff: no %s or its iop-ans-nub\n", path);
        return -1;
    }
    if (ADT_GETPROP(adt, node, "clock-gates", &cg) >= 0)
        die = FIELD_GET(PMGR_DIE_ID, cg);

    int adt_path[8];
    u64 base = 0;
    bool split = adt_get_property(adt, node, "nvme-secure-bar");
    if (adt_path_offset_trace(adt, path, adt_path) < 0 ||
        adt_get_reg(adt, adt_path, "reg", split ? 9 : 3, &base, NULL) < 0 || !base) {
        printf("nvme: cold handoff: no NVMe registers\n");
        return -1;
    }

    asc_dev_t *asc = asc_init(path);
    if (!asc)
        return -1;
    rtkit_dev_t *rtk = NULL;
    u64 saved_base = nvme_base;
    rtkit_dev_t *saved_rtkit = nvme_rtkit;
    bool running = asc_cpu_running(asc);
    u32 cc = read32(base + NVME_CC), csts = read32(base + NVME_CSTS);

    printf("nvme: cold handoff: ANS %s, CC 0x%x CSTS 0x%x\n", running ? "running" : "stopped", cc,
           csts);
    if (running) {
        /*
         * A session whose controller an earlier stage shut down (CC.SHN set) was quiesced
         * with it, and answers nothing until it's woken: wake it as XNU does (INIT, then
         * the handshake, its buffers through the SART), then put it to sleep. A firmware
         * stopped without an acknowledged sleep doesn't start again from the run bit.
         */
        bool wake = FIELD_GET(NVME_CC_SHN, cc) != NVME_CC_SHN_NONE;
        bool done = false;
        sart_dev_t *wsart = sart_init("/arm-io/sart-ans");

        for (int attempt = 0; attempt < 2 && !done; attempt++) {
            if (rtk)
                rtkit_free(rtk);
            rtk = rtkit_init("nvme-cold", asc, NULL, NULL, wake ? wsart : NULL, false);
            if (!rtk)
                break;
            /* The controller helpers serve the firmware's log through nvme_rtkit meanwhile. */
            nvme_base = base;
            nvme_rtkit = rtk;
            if (wake) {
                bool up = rtkit_boot(rtk);
                printf("nvme: cold handoff: woke the quiesced session: %s\n",
                       up ? "HELLO, handshake done" : "no HELLO");
                if (!up)
                    break;
            }
            if (read32(base + NVME_CC) & NVME_CC_EN) {
                if (!nvme_ctrl_shutdown())
                    printf("nvme: cold handoff: controller shutdown timed out\n");
                if (!nvme_ctrl_disable())
                    printf("nvme: cold handoff: controller disable timed out\n");
            }
            done = idle ? rtkit_idle(rtk) : rtkit_sleep(rtk);
            if (!done && !wake) {
                printf("nvme: cold handoff: ANS didn't acknowledge %s; waking it first\n",
                       idle ? "IDLE" : "SLEEP");
                wake = true;
            }
        }
        if (!done) {
            printf("nvme: cold handoff: ANS didn't acknowledge %s; stopping it\n",
                   idle ? "IDLE" : "SLEEP");
            if (rtk)
                rtkit_stop(rtk);
            else
                asc_cpu_stop(asc);
        } else {
            printf("nvme: cold handoff: ANS acknowledged %s\n", idle ? "IDLE" : "SLEEP");
        }
        nvme_base = saved_base;
        nvme_rtkit = saved_rtkit;
        /* Stopped: its buffers and their SART entries go now, before the entries are sorted. */
        if (rtk) {
            rtkit_free(rtk);
            rtk = NULL;
        }
        if (wsart)
            sart_release(wsart);
    }

    u64 timeout = timeout_calculate(100000);
    while (!asc_cpu_idle(asc) && !timeout_expired(timeout))
        ;
    printf("nvme: cold handoff: CPU %s\n", asc_cpu_idle(asc) ? "idle" : "NOT idle");

    sart_dev_t *sart = sart_init("/arm-io/sart-ans");
    for (int i = 0; sart && i < NVME_SART_ENTRIES; i++) {
        if (!sart_get_allowed(sart, i, &pa[i], &sz[i]))
            continue;
        if (!nvme_aura_memory(nub, pa[i], sz[i])) {
            printf("nvme: cold handoff: SART entry %d 0x%lx+0x%lx kept\n", i, pa[i], sz[i]);
            continue;
        }
        printf("nvme: cold handoff: SART entry %d 0x%lx+0x%lx is an aura stage's: cleared\n", i,
               pa[i], sz[i]);
        sart_clear_entry(sart, i);
        sz[i] = 0;
    }

    if (nvme_cold_reset(die, asc, sart, pa, sz)) {
        printf("nvme: cold handoff: ANS didn't reset\n");
        goto out_sart;
    }
    if (!no_probe) {
        int hello = rtkit_probe_hello(asc);
        printf("nvme: cold handoff: probe: %s\n", hello == 1   ? "HELLO unprompted"
                                                  : hello == 2 ? "HELLO after INIT"
                                                               : "NO HELLO");
        asc_cpu_stop(asc);
        timeout = timeout_calculate(100000);
        while (!asc_cpu_idle(asc) && !timeout_expired(timeout))
            ;
        if (nvme_cold_reset(die, asc, sart, pa, sz) || !hello) {
            printf("nvme: cold handoff: ANS not ready for a cold start\n");
            goto out_sart;
        }
    }
    printf("nvme: cold handoff: ANS stopped (%s), reset, iBoot's SART entries kept\n",
           idle ? "IDLE" : "SLEEP");
    ret = 0;

out_sart:
    if (sart)
        sart_release(sart);
    if (rtk)
        rtkit_free(rtk);
    asc_free(asc);
    return ret;
}
#endif /* SPTM_VIRT */

/* ---- D5: the Windows carrier's AHCI-on-NVMe backend (nvme.h) ---------------------------- */

static bool nvme_submit_write(u32 nsid, u64 lba, const void *buffer, u32 count, u64 prp2)
{
    struct nvme_command cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_CMD_WRITE;
    cmd.nsid = nsid;
    cmd.prp1 = (u64)buffer;
    cmd.prp2 = prp2;
    cmd.cdw10 = lba;
    cmd.cdw11 = lba >> 32;
    cmd.cdw12 = count - 1;
    /* Shut the controller down normally so it writes back its cache. */
    nvme_wrote = true;

    return nvme_exec_command(&ioq, &cmd, NULL);
}

bool nvme_write_blocks(u32 nsid, u64 lba, const void *buffer, u32 count)
{
    if (nvme_reboot_required || !nvme_initialized || ioq.failed || !count ||
        count > NVME_MAX_WRITE_BLOCKS || ((u64)buffer & (SZ_4K - 1)) ||
        lba > UINT64_MAX - (count - 1) || !nvme_fence_allows(nsid, lba, count))
        return false;

    /*
     * Multi-block (PRP2 / PRP list) transfers only once this session's multi-block reads were
     * verified (nvme_read_blocks); otherwise, or after that check failed, one command per block.
     */
    if (count > 1 && (!nvme_multi_enabled || !nvme_multi_verified)) {
        const u8 *bytes = buffer;
        for (u32 i = 0; i < count; i++)
            if (!nvme_submit_write(nsid, lba + i, bytes + (size_t)i * SZ_4K, 1, 0))
                return false;
        return true;
    }

    u64 prp2 = 0;
    if (count == 2) {
        prp2 = (u64)buffer + SZ_4K;
    } else if (count > 2) {
        /* Allocated by nvme_prepare_io() before a guest session; never under one. */
        if (!nvme_prp_list)
            return false;
        for (u32 i = 1; i < count; i++)
            nvme_prp_list[i - 1] = (u64)buffer + (u64)i * SZ_4K;
        prp2 = (u64)nvme_prp_list;
    }
    return nvme_submit_write(nsid, lba, buffer, count, prp2);
}

bool nvme_identify_ns(u32 nsid, void *buffer)
{
    struct nvme_command cmd;

    if (nvme_reboot_required || !nvme_initialized || adminq.failed || ((u64)buffer & (SZ_4K - 1)))
        return false;

    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = NVME_ADMIN_CMD_IDENTIFY;
    cmd.nsid = nsid;
    cmd.prp1 = (u64)buffer;
    cmd.cdw10 = 0; /* CNS 0: Identify Namespace */

    return nvme_exec_command(&adminq, &cmd, NULL);
}

void nvme_set_fence(u32 nsid, u64 first, u64 last)
{
    nvme_fence_nsid = nsid;
    nvme_fence_first = first;
    nvme_fence_last = last;
    nvme_fence_on = true;
}

void nvme_clear_fence(void)
{
    nvme_fence_on = false;
    nvme_xart_fence_on = false;
    nvme_xart_writable = false;
}

bool nvme_fence_active(void)
{
    return nvme_fence_on;
}

u64 nvme_fence_refusals(void)
{
    return nvme_fence_hits;
}

void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{
    nvme_xart_nsid = nsid;
    nvme_xart_first = first;
    nvme_xart_last = last;
    nvme_xart_writable = writable;
    nvme_xart_fence_on = (first <= last);
}

void nvme_xart_set_writable(bool writable)
{
    if (!nvme_xart_fence_on)
        return;
    nvme_xart_writable = writable;
}

bool nvme_xart_read_block(u64 lba, void *buffer)
{
    if (nvme_reboot_required || !nvme_initialized || ioq.failed || !nvme_xart_fence_on ||
        !buffer || ((u64)buffer & (SZ_4K - 1)) || lba < nvme_xart_first || lba > nvme_xart_last)
        return false;
    return nvme_submit_read(nvme_xart_nsid, lba, buffer, 1, 0);
}

bool nvme_xart_write_block(u64 lba, const void *buffer)
{
    if (nvme_reboot_required || !nvme_initialized || ioq.failed || !nvme_xart_fence_on ||
        !nvme_xart_writable || !buffer || ((u64)buffer & (SZ_4K - 1)) || lba < nvme_xart_first ||
        lba > nvme_xart_last)
        return false;
    return nvme_submit_write(nvme_xart_nsid, lba, buffer, 1, 0);
}

bool nvme_prepare_io(void)
{
    if (nvme_reboot_required || !nvme_initialized)
        return false;
    if (!nvme_prp_list)
        nvme_prp_list = memalign(SZ_16K, SZ_4K);
    if (!nvme_verify_bounce)
        nvme_verify_bounce = memalign(SZ_16K, SZ_4K);
    return nvme_prp_list && nvme_verify_bounce;
}

unsigned int nvme_dma_ranges(u64 (*ranges)[2], unsigned int max)
{
    const struct {
        const void *p;
        u64 size;
    } all[] = {
        {adminq.tcbs, NVME_QUEUE_SIZE * sizeof(*adminq.tcbs)},
        {adminq.cmds, NVME_QUEUE_SIZE * sizeof(*adminq.cmds)},
        {adminq.cqes, NVME_QUEUE_SIZE * sizeof(*adminq.cqes)},
        {ioq.tcbs, NVME_QUEUE_SIZE * sizeof(*ioq.tcbs)},
        {ioq.cmds, NVME_QUEUE_SIZE * sizeof(*ioq.cmds)},
        {ioq.cqes, NVME_QUEUE_SIZE * sizeof(*ioq.cqes)},
        {nvme_prp_list, SZ_4K},
        {nvme_verify_bounce, SZ_4K},
    };
    unsigned int n = 0;
    for (unsigned int i = 0; i < sizeof(all) / sizeof(all[0]) && n < max; i++) {
        if (!all[i].p)
            continue;
        ranges[n][0] = (u64)all[i].p;
        ranges[n][1] = (u64)all[i].p + all[i].size;
        n++;
    }
    return n;
}

void nvme_request_normal_shutdown(void)
{
    nvme_force_normal_shutdown = true;
}

bool nvme_session_live(void)
{
    return nvme_initialized && !nvme_reboot_required;
}

bool nvme_needs_reboot(void)
{
    return nvme_reboot_required;
}

bool nvme_has_written(void)
{
    return nvme_wrote;
}

bool nvme_multi_io_verified(void)
{
    return nvme_multi_enabled && nvme_multi_verified;
}

void nvme_abort_io(bool on)
{
    __atomic_store_n(&nvme_io_abort, on, __ATOMIC_RELEASE);
}
