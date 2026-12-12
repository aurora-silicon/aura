/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef DCP_AFK_H
#define DCP_AFK_H

#include "rtkit.h"
#include "types.h"

enum EPICMessage {
    SUBTYPE_ANNOUNCE = 0x30,
    SUBTYPE_STD_SERVICE = 0xc0,
};

typedef struct afk_epic afk_epic_t;
typedef struct afk_epic_ep afk_epic_ep_t;

typedef struct afk_epic_service_ops afk_epic_service_ops_t;

typedef struct afk_epic_service {
    void *cookie;
    const afk_epic_service_ops_t *ops;
    afk_epic_ep_t *epic;
    void *intf;
    u32 channel;
    u16 seq;
    bool enabled;

} afk_epic_service_t;

typedef struct afk_epic_service_ops {
    const char name[32];

    void (*init)(afk_epic_service_t *service, const char *name, const char *eclass, s64 unit);
    int (*call)(afk_epic_service_t *service, u32 idx, const void *data, size_t data_size,
                void *reply, size_t reply_size);
    /* Native DCPAV callbacks use a 64-byte header, unlike legacy EPIC. Opt in
     * separately so new firmware cannot enter an older hardware callback. */
    u32 (*call_v2)(afk_epic_service_t *service, u16 group, u32 command, const void *data,
                   size_t data_size, void *reply, size_t reply_size);
} afk_epic_service_ops_t;

afk_epic_t *afk_epic_init(rtkit_dev_t *rtkit);
int afk_epic_shutdown(afk_epic_t *afk);

afk_epic_ep_t *afk_epic_start_ep(afk_epic_t *afk, int endpoint, const afk_epic_service_ops_t *ops,
                                 bool notify);
int afk_epic_shutdown_ep(afk_epic_ep_t *epic);
u32 afk_epic_live_endpoints(const afk_epic_t *afk);

int afk_epic_work(afk_epic_t *afk, int endpoint);
bool afk_epic_is_v2(const afk_epic_ep_t *epic);
void afk_epic_set_notify(afk_epic_ep_t *epic);
int afk_epic_select_interface(afk_epic_ep_t *const *eps, int n);
int afk_epic_start_interface(afk_epic_ep_t *epic, void *intf, int expected, size_t insize,
                             size_t outsize);
int afk_epic_command(afk_epic_ep_t *epic, int channel, u16 sub_type, void *txbuf, size_t txsize,
                     void *rxbuf, size_t *rxsize);

#endif
