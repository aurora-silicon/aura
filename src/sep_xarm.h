/* SPDX-License-Identifier: MIT */

#ifndef SEP_XARM_H
#define SEP_XARM_H

#include "sep_csr.h"

#define SEP_XARM_BLOCK_SIZE 4096u
#define SEP_XARM_SLOT_SIZE  0x9000u
#define SEP_XARM_STORE_SIZE 0x600000u
#define SEP_XARM_MAX_SLOTS  (SEP_XARM_STORE_SIZE / SEP_XARM_SLOT_SIZE)
#define SEP_XARM_MAX_VALUE  0x8000u
#define SEP_XARM_POISON_OUT 0x5au

#define SEP_XARM_OP_ROOT_READ       0x00u
#define SEP_XARM_OP_ROOT_WRITE      0x01u
#define SEP_XARM_OP_SESSION_READ    0x05u
#define SEP_XARM_OP_SESSION_WRITE   0x06u
#define SEP_XARM_OP_SESSION_DELETE  0x07u
#define SEP_XARM_OP_QUERY_PROTECTED 0x0eu
#define SEP_XARM_OP_GET_OS_UUID     0x13u
#define SEP_XARM_OP_NOTIFY_FIRST    0x1du
#define SEP_XARM_OP_NOTIFY_LAST     0x1fu

#define SEP_XARM_STATUS_OK          0x00u
#define SEP_XARM_STATUS_UNAVAILABLE 0x02u
#define SEP_XARM_STATUS_FAILED      0x16u

typedef int (*sep_xarm_read_fn)(void *ctx, u64 lba, void *buf, u32 count);

struct sep_xarm_record {
    u8 kind;
    u8 uuid[16];
    u32 len;
    u64 revision;
    u8 *data;
};

struct sep_xarm_store {
    struct sep_xarm_record records[SEP_XARM_MAX_SLOTS];
    u64 max_revision;
    u32 count;
};

/* Every request answered before Linux takes over, for /chosen/aurora,sep-csr-xarm-log. */
#define SEP_XARM_LOG_MAX 64u

struct sep_xarm_ctx {
    const struct sep_xarm_store *store;
    void *xarm_in;
    void *xarm_out;
    u8 os_uuid[16];
    bool has_os_uuid;
    /*
     * QUERY_PROTECTED waits for the xARM buffers, as in Linux. Like Linux's deferred_query, one
     * query is held: a second before registration replaces the first, whose tag goes unanswered.
     */
    bool query_deferred;
    u64 query_req;
    u32 refused;
    u32 log_count;
    u64 log[SEP_XARM_LOG_MAX][2];
};

struct sep_xarm_nvme_ops {
    bool (*init)(void);
    bool (*shutdown)(void);
    bool (*post_m4)(void);
    u64 (*high_water)(void);
    int (*load)(struct sep_xarm_store *store);
    /* Optional: runs once NVMe is up and before the xART load; its result is the caller's. */
    void (*while_up)(void *arg);
    void *while_up_arg;
};

int sep_xarm_parse_uuid(const char *text, int len, u8 out[16]);
#ifdef SEP_CSR_HOST
int sep_xarm_load(sep_xarm_read_fn read_blocks, void *read_ctx, struct sep_xarm_store *store);
#endif
void sep_xarm_free(struct sep_xarm_store *store);
u64 sep_xarm_kind1_revision(const struct sep_xarm_store *store);
u64 sep_xarm_max_revision(const struct sep_xarm_store *store);
int sep_xarm_service(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h, u64 msg0,
                     u32 msg1);
int sep_xarm_release_query(const struct sep_csr_transport *tp, const struct sep_csr_handoff *h);
int sep_xarm_load_nvme_with_ops(const struct sep_xarm_nvme_ops *ops, bool *keep_running,
                                u64 *retained_hi, struct sep_xarm_store *store);

#if defined(ESP_STAGE2) && !defined(SEP_CSR_HOST)
int sep_xarm_load_nvme(struct sep_xarm_store *store, void (*while_up)(void *arg), void *arg);
/* The same store from an NVMe that is up and stays up. */
int sep_xarm_load_default(struct sep_xarm_store *store);
u64 sep_xarm_nvme_retained_hi(void);
#endif

#endif
