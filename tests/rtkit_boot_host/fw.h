/* SPDX-License-Identifier: MIT */
#ifndef RTKIT_BOOT_HOST_FW_H
#define RTKIT_BOOT_HOST_FW_H

#include "stubs.h"

#define FW_MAX_LOG 64

enum {
    FW_OSLOG_REQUEST = BIT(1), /* asks for an OSLog buffer, powers on once it is answered */
    FW_OSLOG_COUNTER = BIT(2), /* sends a log counter, takes no AP quiesce until it is echoed */
    FW_V8_MAILBOX = BIT(3),
    FW_OSLOG_OTHER_CHANNEL = BIT(4), /* the counter it sends is not channel zero's */
};

struct fw_sent {
    u32 ep;
    u64 msg;
};

struct fw {
    u32 mode;
    u32 epmap;
    u32 started_eps;
    bool cpu_running, iop_on, oslog_answered, counter_echoed;
    u32 ap_state;
    u64 oslog_counter_msg;
    struct fw_sent sent[FW_MAX_LOG];
    unsigned n_sent;
    char log[8192];
    size_t log_len;
};

extern struct fw fw;
void fw_reset(void);
u64 fw_now_us(void);

#endif
