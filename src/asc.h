/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef ASC_H
#define ASC_H

#include "types.h"

struct asc_message {
    u64 msg0;
    u32 msg1;
};

typedef struct asc_dev asc_dev_t;

asc_dev_t *asc_init(const char *path);
void asc_free(asc_dev_t *asc);

int asc_get_iop_node(asc_dev_t *asc);
bool asc_is_v8(asc_dev_t *asc);
/* Cleans the handle to memory, for a user that reads it after the caches were lost. */
void asc_clean(asc_dev_t *asc);

void asc_cpu_start(asc_dev_t *asc);
void asc_cpu_stop(asc_dev_t *asc);
bool asc_cpu_running(asc_dev_t *asc);
bool asc_cpu_idle(asc_dev_t *asc);
void asc_i2a_enable(asc_dev_t *asc, bool on);
u32 asc_cpu_status(asc_dev_t *asc);
/* Inherited display coprocessor states accepted for a handoff. */
enum asc_inherited_state {
    ASC_INHERITED_RUNNING, /* started and not stopped */
    ASC_INHERITED_IDLE,    /* started, stopped and idle */
};

bool asc_validate_inherited_dcp(asc_dev_t *asc, const char *name, enum asc_inherited_state state);

bool asc_can_recv(asc_dev_t *asc);
bool asc_can_send(asc_dev_t *asc);

bool asc_recv(asc_dev_t *asc, struct asc_message *msg);
bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 delay_usec);
bool asc_send(asc_dev_t *asc, const struct asc_message *msg);

#endif
