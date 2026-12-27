// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2022 Sven Peter <sven@svenpeter.dev> */

#include <stdbool.h>
#include <string.h>

#include "dptx_port_ep.h"
#include "dptx_phy.h"
#include "malloc.h"

#include "../afk.h"
#include "../dcp.h"
#include "../soc.h"
#include "../types.h"
#include "../utils.h"

#define DCP_DPTX_PORT_ENDPOINT 0x2a
/*
 * Firmware 27 can serve the dptx-port service on 0x2c instead, and speaks a later message
 * layout there: connection and hotplug replies carry no status word, the requested display comes
 * back without one, and the firmware's own calls include its link record calls (group 1), drive
 * settings in a longer record and single-pipe tiling hints. The endpoint that announces the
 * service is what selects it.
 *
 * Such firmware can advertise both endpoints and serve the service on either: the J775c dcpext0's
 * firmware 27 serves its DCPDPService on 0x2a, which announces nothing while the AP starts the
 * ports, and the RemotePort service on 0x2c. So where both are advertised, both are started and
 * the one that announces the RemotePort service is kept.
 */
#define DCP_DPTX_PORT_ENDPOINT_V27 0x2c

#define TXBUF_LEN 0x4000
#define RXBUF_LEN 0x4000

struct dcpdptx_connection_cmd {
    u32 unk;
    u32 target;
} __attribute__((packed));

struct dcpdptx_connection_reply {
    u32 unk;
    u32 target;
    u64 reserved;
    u32 status;
    u8 padding[12];
} __attribute__((packed));

struct dcpdptx_hotplug_cmd {
    u8 _pad0[16];
    u32 unk;
} __attribute__((packed));

struct dptxport_apcall_link_rate {
    u32 retcode;
    u8 _unk0[12];
    u32 link_rate;
    u8 _unk1[12];
} __attribute__((packed));

struct dptxport_apcall_lane_count {
    u32 retcode;
    u8 _unk0[12];
    u64 lane_count;
    u8 _unk1[8];
} __attribute__((packed));

struct dptxport_apcall_set_active_lane_count {
    u32 retcode;
    u8 _unk0[12];
    u64 lane_count;
    u8 _unk1[8];
} __attribute__((packed));

struct dptxport_apcall_get_support {
    u32 retcode;
    u8 _unk0[12];
    u32 supported;
    u8 _unk1[12];
} __attribute__((packed));

struct dptxport_apcall_max_drive_settings {
    u32 retcode;
    u8 _unk0[12];
    u32 max_drive_settings[2];
    u8 _unk1[8];
} __attribute__((packed));

struct dptxport_apcall_set_tiled {
    u32 retcode;
};

struct epic_service_call {
    u8 _pad0[2];
    u16 group;
    u32 command;
    u32 data_len;
#define EPIC_SERVICE_CALL_MAGIC 0x69706378
    u32 magic;
    u8 _pad1[48];
} __attribute__((packed));

typedef struct dptx_port {
    bool enabled;
    u32 unit;
    afk_epic_service_t *service;
    dptx_phy_t *phy;
    u32 link_rate, pending_link_rate;
    dptx_drive_settings_t drive[4]; /* v27: the lanes' settings as last set */
} dptx_port_t;

typedef struct dcp_dptx_if {
    afk_epic_ep_t *epic;
    dcp_dev_t *dcp;
    dptx_phy_t *phy;
    bool v27; /* the service runs on DCP_DPTX_PORT_ENDPOINT_V27 */

    struct dptx_port port[2];
} dcp_dptx_if_t;

static bool dptx_v27(afk_epic_service_t *service)
{
    return ((dcp_dptx_if_t *)service->intf)->v27;
}

static int afk_service_call(afk_epic_service_t *service, u16 group, u32 command, const void *data,
                            size_t data_len, size_t data_pad, void *output, size_t output_len,
                            size_t output_pad)
{
    struct epic_service_call *call;
    void *bfr;
    size_t bfr_len = max(data_len + data_pad, output_len + output_pad) + sizeof(*call);
    int ret;
    u32 retlen;
    size_t rx_len = bfr_len;

    bfr = calloc(bfr_len, 1);
    if (!bfr)
        return -1;

    call = bfr;
    call->group = group;
    call->command = command;
    call->data_len = data_len + data_pad;
    call->magic = EPIC_SERVICE_CALL_MAGIC;

    memcpy(bfr + sizeof(*call), data, data_len);

    ret = afk_epic_command(service->epic, service->channel, SUBTYPE_STD_SERVICE, bfr, bfr_len, bfr,
                           &rx_len);
    if (ret)
        goto out;

    if (rx_len < sizeof(*call) || call->magic != EPIC_SERVICE_CALL_MAGIC || call->group != group ||
        call->command != command || call->data_len > rx_len - sizeof(*call) ||
        call->data_len < output_len) {
        ret = -1;
        goto out;
    }

    retlen = call->data_len;
    if (output_len < retlen)
        retlen = output_len;
    if (output && output_len) {
        memset(output, 0, output_len);
        memcpy(output, bfr + sizeof(*call), retlen);
    }

out:
    free(bfr);
    return ret;
}

int dptxport_validate_connection(afk_epic_service_t *service, u8 core, u8 atc, u8 die)
{
    struct dcpdptx_connection_cmd cmd;
    struct dcpdptx_connection_reply resp;
    int ret;
    u32 target = FIELD_PREP(DCPDPTX_REMOTE_PORT_CORE, core) |
                 FIELD_PREP(DCPDPTX_REMOTE_PORT_DFP, atc) |
                 FIELD_PREP(DCPDPTX_REMOTE_PORT_DIE, die) | DCPDPTX_REMOTE_PORT_CONNECTED;

    cmd.target = target;
    cmd.unk = 0x100;
    if (dptx_v27(service))
        ret = afk_service_call(service, 0, 12, &cmd, sizeof(cmd), 40, &resp, 8, 40);
    else
        ret = afk_service_call(service, 0, 12, &cmd, sizeof(cmd), 40, &resp, sizeof(resp), 16);
    if (ret)
        return ret;
    if (afk_epic_is_v2(service->epic) && !dptx_v27(service) && resp.status)
        return (s32)resp.status;

    if (resp.target != target)
        return -1;
    if (resp.unk != 0x100)
        return -1;

    return 0;
}

int dptxport_connect(afk_epic_service_t *service, u8 core, u8 atc, u8 die)
{
    struct dcpdptx_connection_cmd cmd = {0};
    struct dcpdptx_connection_reply resp = {0};
    int ret;
    u32 target = FIELD_PREP(DCPDPTX_REMOTE_PORT_CORE, core) |
                 FIELD_PREP(DCPDPTX_REMOTE_PORT_DFP, atc) |
                 FIELD_PREP(DCPDPTX_REMOTE_PORT_DIE, die) | DCPDPTX_REMOTE_PORT_CONNECTED;

    cmd.target = target;
    /* IODPTXPortAttributes supportsHPD. On v27 a port behind a DP-to-HDMI converter does not
     * claim it: the AP reports the converter's HPD (dcp_dptx_needs_ap_hpd()). */
    if (afk_epic_is_v2(service->epic) &&
        !(dptx_v27(service) && ((dcp_dptx_if_t *)service->intf)->dcp->dp2hdmi))
        cmd.unk = 0x100;
    if (dptx_v27(service))
        ret = afk_service_call(service, 0, 11, &cmd, sizeof(cmd), 24, &resp, 8, 24);
    else
        ret = afk_service_call(service, 0, 11, &cmd, sizeof(cmd), 24, &resp, sizeof(resp), 0);
    if (ret)
        return ret;
    if (afk_epic_is_v2(service->epic) && !dptx_v27(service) && resp.status)
        return (s32)resp.status;

    if (resp.target != target)
        return -1;
    /* the firmware echoes the attributes it took */
    if (resp.unk != (afk_epic_is_v2(service->epic) ? cmd.unk : 0x100))
        return -1;

    return 0;
}

int dptxport_request_display(afk_epic_service_t *service)
{
    if (afk_epic_is_v2(service->epic) && !dptx_v27(service)) {
        u32 status = 0;
        int ret = afk_service_call(service, 0, 6, NULL, 0, 16, &status, sizeof(status), 12);
        return ret ? ret : (s32)status;
    }
    return afk_service_call(service, 0, 6, NULL, 0, 16, NULL, 0, 16);
}

int dptxport_release_display(afk_epic_service_t *service)
{
    if (afk_epic_is_v2(service->epic)) {
        u32 status = 0;
        int ret = afk_service_call(service, 8, 7, NULL, 0, 16, &status, sizeof(status), 12);
        return ret ? ret : (s32)status;
    }
    return afk_service_call(service, 0, 7, NULL, 0, 16, NULL, 0, 16);
}

int dptxport_set_hpd(afk_epic_service_t *service, bool hpd)
{
    struct dcpdptx_hotplug_cmd cmd, resp;
    int ret;

    memset(&cmd, 0, sizeof(cmd));

    if (hpd)
        cmd.unk = 1;

    ret = afk_service_call(service, 8, 8, &cmd, sizeof(cmd), 12, &resp, sizeof(resp), 12);
    if (ret)
        return ret;
    /* v27 echoes the state it took, with no status word */
    if (dptx_v27(service))
        return resp.unk == cmd.unk ? 0 : -1;
    if (afk_epic_is_v2(service->epic)) {
        u32 status;
        memcpy(&status, resp._pad0, sizeof(status));
        return (s32)status;
    }
    if (resp.unk != 1)
        return -1;
    return 0;
}

static int dptxport_call_get_max_drive_settings(afk_epic_service_t *service, void *reply_,
                                                size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_max_drive_settings *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->max_drive_settings[0] = 0x3;
    reply->max_drive_settings[1] = 0x3;

    return 0;
}

static int dptxport_call_get_max_link_rate(afk_epic_service_t *service, void *reply_,
                                           size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_link_rate *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->link_rate = LINK_RATE_HBR3;

    return 0;
}

static int dptxport_call_get_max_lane_count(afk_epic_service_t *service, void *reply_,
                                            size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_lane_count *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->lane_count = 4;

    return 0;
}

static int dptxport_call_set_active_lane_count(afk_epic_service_t *service, const void *data,
                                               size_t data_size, void *reply_, size_t reply_size)
{
    struct dptx_port *port = service->cookie;
    const struct dptxport_apcall_set_active_lane_count *request = data;
    struct dptxport_apcall_set_active_lane_count *reply = reply_;
    int ret = 0;
    int retcode = 0;

    if (reply_size < sizeof(*reply))
        return -1;
    if (data_size < sizeof(*request))
        return -1;

    u64 lane_count = request->lane_count;

    switch (lane_count) {
        case 0 ... 2:
        case 4:
            ret = dptx_phy_set_active_lane_count(port->phy, lane_count);
            break;
        default:
            printf("DPTX-PORT: set_active_lane_count: invalid lane count:%lu\n", lane_count);
            retcode = 1;
            lane_count = 0;
            break;
    }

    reply->retcode = retcode;
    reply->lane_count = lane_count;

    return ret;
}

static int dptxport_call_get_link_rate(afk_epic_service_t *service, void *reply_, size_t reply_size)
{
    struct dptx_port *port = service->cookie;
    struct dptxport_apcall_link_rate *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->link_rate = port->link_rate;

    return 0;
}

static int dptxport_call_will_change_link_config(afk_epic_service_t *service)
{
    UNUSED(service);
    return 0;
}

static int dptxport_call_did_change_link_config(afk_epic_service_t *service)
{
    UNUSED(service);
    // struct dptx_port *dptx = service->intf;
    // int ret = 0;

    mdelay(100);
    // dispext0,0 -> atcph1,dpphy
    // mux_control_select(dptx->mux, 0);

    return 0;
}

static int dptxport_call_set_link_rate(afk_epic_service_t *service, const void *data,
                                       size_t data_size, void *reply_, size_t reply_size)
{
    dptx_port_t *port = service->cookie;
    const struct dptxport_apcall_link_rate *request = data;
    struct dptxport_apcall_link_rate *reply = reply_;
    u32 link_rate, phy_link_rate;
    bool phy_set_rate = false;

    if (reply_size < sizeof(*reply))
        return -1;
    if (data_size < sizeof(*request))
        return -1;

    link_rate = request->link_rate;

    switch (link_rate) {
        case LINK_RATE_RBR:
            phy_link_rate = 1620;
            phy_set_rate = true;
            break;
        case LINK_RATE_HBR:
            phy_link_rate = 2700;
            phy_set_rate = true;
            break;
        case LINK_RATE_HBR2:
            phy_link_rate = 5400;
            phy_set_rate = true;
            break;
        case LINK_RATE_HBR3:
            phy_link_rate = 8100;
            phy_set_rate = true;
            break;
        case 0:
            phy_link_rate = 0;
            phy_set_rate = true;
            break;
        default:
            printf("DPTXPort: Unsupported link rate 0x%x requested\n", link_rate);
            link_rate = 0;
            phy_set_rate = false;
            break;
    }

    if (phy_set_rate) {
        dptx_phy_set_link_rate(port->phy, phy_link_rate);

        port->link_rate = port->pending_link_rate = link_rate;
    }

    // dptx->pending_link_rate = link_rate;
    reply->retcode = 0;
    reply->link_rate = link_rate;

    return 0;
}

static int dptxport_call_get_supports_hpd(afk_epic_service_t *service, void *reply_,
                                          size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_get_support *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->supported = 0;
    return 0;
}

static int dptxport_call_get_supports_downspread(afk_epic_service_t *service, void *reply_,
                                                 size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_get_support *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 0;
    reply->supported = 0;
    return 0;
}

static int dptxport_call_set_tiled_display_hint(afk_epic_service_t *service, void *reply_,
                                                size_t reply_size)
{
    UNUSED(service);
    struct dptxport_apcall_set_tiled *reply = reply_;

    if (reply_size < sizeof(*reply))
        return -1;

    reply->retcode = 1;
    return 0;
}

static int dptxport_call(afk_epic_service_t *service, u32 idx, const void *data, size_t data_size,
                         void *reply, size_t reply_size)
{
    dcp_dptx_if_t *dptx = (dcp_dptx_if_t *)service->intf;

    switch (idx) {
        case DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG:
            return dptxport_call_will_change_link_config(service);
        case DPTX_APCALL_DID_CHANGE_LINK_CONFIG:
            return dptxport_call_did_change_link_config(service);
        case DPTX_APCALL_GET_MAX_LINK_RATE:
            return dptxport_call_get_max_link_rate(service, reply, reply_size);
        case DPTX_APCALL_GET_LINK_RATE:
            return dptxport_call_get_link_rate(service, reply, reply_size);
        case DPTX_APCALL_SET_LINK_RATE:
            return dptxport_call_set_link_rate(service, data, data_size, reply, reply_size);
        case DPTX_APCALL_GET_MAX_LANE_COUNT:
            return dptxport_call_get_max_lane_count(service, reply, reply_size);
        case DPTX_APCALL_SET_ACTIVE_LANE_COUNT:
            return dptxport_call_set_active_lane_count(service, data, data_size, reply, reply_size);
        case DPTX_APCALL_GET_SUPPORTS_HPD:
            return dptxport_call_get_supports_hpd(service, reply, reply_size);
        case DPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD:
            return dptxport_call_get_supports_downspread(service, reply, reply_size);
        case DPTX_APCALL_GET_MAX_DRIVE_SETTINGS:
            return dptxport_call_get_max_drive_settings(service, reply, reply_size);
        case DPTX_APCALL_SET_TILED_DISPLAY_HINTS:
            memcpy(reply, data, min(reply_size, data_size));
            return dptxport_call_set_tiled_display_hint(service, reply, reply_size);
        case DPTX_APCALL_ACTIVATE:
            dptx_phy_activate(dptx->phy);
            memcpy(reply, data, min(reply_size, data_size));
            if (reply_size > 4)
                memset(reply, 0, 4);
            return 0;
        default:
            /* just try to ACK and hope for the best... */
            dprintf("DPTXPort: unhandled call %d\n", idx);
            // fallthrough
        /* we can silently ignore and just ACK these calls */
        case DPTX_APCALL_DEACTIVATE:
        case DPTX_APCALL_SET_DRIVE_SETTINGS:
        case DPTX_APCALL_GET_DRIVE_SETTINGS:
            memcpy(reply, data, min(reply_size, data_size));
            if (reply_size > 4)
                memset(reply, 0, 4);
            return 0;
    }
}

static void dptxport_init(afk_epic_service_t *service, const char *name, const char *eclass,
                          s64 unit)
{
    dcp_dptx_if_t *dptx = (dcp_dptx_if_t *)service->intf;

    if (strcmp(name, "dcpdptx-port-epic"))
        return;
    if (strcmp(eclass, "AppleDCPDPTXRemotePort"))
        return;

    switch (unit) {
        case 0:
        case 1:
            if (dptx->port[unit].enabled) {
                printf("DPTXPort: unit %ld already exists\n", unit);
                return;
            }
            dptx->port[unit].unit = unit;
            dptx->port[unit].service = service;
            dptx->port[unit].enabled = true;
            service->cookie = (void *)&dptx->port[unit];
            break;
        default:
            printf("DPTXPort: invalid unit %ld\n", unit);
            return;
    }
}

/*
 * The v27 firmware's calls whose layout differs (DCP_DPTX_PORT_ENDPOINT_V27). Returns 1 for a
 * call this does not take, which the common handler then answers.
 */
static u64 dptxport_call_v27(afk_epic_service_t *service, u16 group, u32 command, const void *data,
                             size_t data_size, void *reply, size_t reply_size)
{
    dptx_port_t *port = service->cookie;

    /* Group 1, commands 3 and 4: link records that carry the firmware's own pointers, not lane
     * settings. Returned as given, with their result word (at 0 and at 16) and everything past
     * the first 32 bytes cleared. */
    if (group == 1 && (command == 3 || command == 4)) {
        size_t n = min(data_size, reply_size);
        size_t result = command == 3 ? 0 : 16;
        if (n < result + 4)
            return 0xe00002c2; /* kIOReturnBadArgument */
        memcpy(reply, data, n);
        memset(reply + result, 0, 4);
        if (n > 32)
            memset(reply + 32, 0, n - 32);
        return 0;
    }
    if (group)
        return 1;

    switch (command) {
        case DPTX_APCALL_SET_TILED_DISPLAY_HINTS:
            /* A 160-byte record: the hint flags at 0, the status at 0x90. One pipe, no tiling. */
            if (data_size != 160 || reply_size < 160)
                return 0xe00002c2;
            memcpy(reply, data, 160);
            memset(reply + 0x90, 0, 4);
            return 0;
        case DPTX_APCALL_SET_DRIVE_SETTINGS:
        case DPTX_APCALL_GET_DRIVE_SETTINGS: {
            /* The lane count at 16 (set) or 0 (get), the lanes' settings from 32. */
            bool set = command == DPTX_APCALL_SET_DRIVE_SETTINGS;
            u32 count;
            if (!port || !port->phy || data_size < 32 || reply_size < 32)
                return 0xe00002c2;
            memcpy(&count, data + (set ? 16 : 0), sizeof(count));
            if (count > ARRAY_SIZE(port->drive) ||
                (set && data_size < 32 + count * sizeof(*port->drive)) ||
                reply_size < 32 + count * sizeof(*port->drive))
                return 0xe00002c2;
            if (set) {
                dptx_drive_settings_t settings[ARRAY_SIZE(port->drive)];
                memcpy(settings, data + 32, count * sizeof(*settings));
                /* DisplayPort levels: voltage swing and pre-emphasis 0..3, their sum at most 3 */
                for (u32 i = 0; i < count; i++)
                    if (settings[i].format || settings[i].voltage > 3 ||
                        settings[i].pre_emphasis > 3 ||
                        settings[i].voltage + settings[i].pre_emphasis > 3)
                        return 0xe00002c2;
                if (count && dptx_phy_set_drive_settings(port->phy, settings, count))
                    return 0xe00002bc; /* kIOReturnError */
                memcpy(port->drive, settings, count * sizeof(*settings));
            }
            memset(reply, 0, reply_size);
            memcpy(reply + (set ? 16 : 0), &count, sizeof(count));
            memcpy(reply + 32, port->drive, count * sizeof(*port->drive));
            return 0;
        }
        default:
            return 1;
    }
}

static u32 dptxport_call_v2(afk_epic_service_t *service, u16 group, u32 command, const void *data,
                            size_t data_size, void *reply, size_t reply_size)
{
    if (dptx_v27(service)) {
        u64 ret = dptxport_call_v27(service, group, command, data, data_size, reply, reply_size);
        if (ret != 1)
            return ret;
    }
    if (group && !(group == 1 && (command == DPTX_APCALL_SET_DRIVE_SETTINGS ||
                                  command == DPTX_APCALL_GET_DRIVE_SETTINGS)))
        return 0xe00002c7; /* kIOReturnUnsupported */

    dptx_port_t *port = service->cookie;
    dprintf("DPTXV2: port %d group %u cmd %u size %zu\n", port ? (int)port->unit : -1, group,
            command, data_size);
    if ((!port || !port->phy) &&
        (command == DPTX_APCALL_ACTIVATE || command == DPTX_APCALL_DEACTIVATE ||
         command == DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG ||
         command == DPTX_APCALL_DID_CHANGE_LINK_CONFIG || command == DPTX_APCALL_SET_LINK_RATE ||
         command == DPTX_APCALL_SET_DOWN_SPREAD || command == DPTX_APCALL_SET_ACTIVE_LANE_COUNT ||
         command == DPTX_APCALL_SET_DRIVE_SETTINGS || command == DPTX_APCALL_GET_LINK_RATE ||
         command == DPTX_APCALL_GET_ACTIVE_LANE_COUNT))
        return 0xe00002d8; /* kIOReturnNotReady */
    /* Only the hardware-qualified HBR/four-lane configuration is exposed.
     * Training changes still require their own implementation. */
    u64 value;
    switch (command) {
        case DPTX_APCALL_ACTIVATE:
            if (dptx_phy_activate(port->phy))
                return 0xe00002bc; /* kIOReturnError */
            memset(port->drive, 0, sizeof(port->drive));
            port->link_rate = port->pending_link_rate =
                dptx_phy_single_rate(port->phy) ? dptx_phy_max_link_rate(port->phy) / 270
                                                : (chip_id == T8103 ? 0 : LINK_RATE_HBR);
            return 0;
        case DPTX_APCALL_DEACTIVATE:
            if (dptx_phy_deactivate(port->phy))
                return 0xe00002bc;
            memset(port->drive, 0, sizeof(port->drive));
            port->link_rate = port->pending_link_rate = 0;
            return 0;
        case DPTX_APCALL_WILL_CHANGE_LINKG_CONFIG:
            memset(reply, 0, reply_size);
            return dptx_phy_set_route(port->phy, false) ? 0xe00002bc : 0;
        case DPTX_APCALL_DID_CHANGE_LINK_CONFIG:
            memset(reply, 0, reply_size);
            if (!port->link_rate)
                return 0;
            return dptx_phy_set_route(port->phy, true) ? 0xe00002bc : 0;
        case DPTX_APCALL_GET_MAX_LINK_RATE:
            value = port->phy ? dptx_phy_max_link_rate(port->phy) / 270 : LINK_RATE_HBR;
            break;
        case DPTX_APCALL_GET_LINK_RATE:
            value = port->link_rate;
            break;
        case DPTX_APCALL_SET_LINK_RATE: {
            u8 rate;
            if (!data || data_size < 17)
                return 0xe00002c2;
            rate = ((const u8 *)data)[16];
            if (rate * 270 > dptx_phy_max_link_rate(port->phy))
                return 0xe00002c7;
            /* A phy qualified at a single rate keeps it. */
            if (dptx_phy_single_rate(port->phy) &&
                (rate * 270 != dptx_phy_max_link_rate(port->phy) || port->link_rate != rate))
                return 0xe00002c7;
            if (dptx_phy_set_link_rate(port->phy, rate * 270))
                return 0xe00002bc;
            port->link_rate = rate;
            return 0;
        }
        case DPTX_APCALL_GET_MAX_LANE_COUNT:
            value = port->phy ? dptx_phy_max_lane_count(port->phy) : 4;
            break;
        case DPTX_APCALL_GET_ACTIVE_LANE_COUNT:
            value = dptx_phy_get_active_lane_count(port->phy);
            break;
        case DPTX_APCALL_SET_ACTIVE_LANE_COUNT: {
            u32 count;
            if (!data || data_size < 20)
                return 0xe00002c2;
            memcpy(&count, data + 16, sizeof(count));
            printf("DPTXV2: active lane count %u\n", count);
            return dptx_phy_set_active_lane_count(port->phy, count) ? 0xe00002c2 : 0;
        }
        case DPTX_APCALL_GET_MAX_DRIVE_SETTINGS: {
            const dptx_drive_settings_t maximum = {0, 3, 3};
            if (reply_size < 32)
                return 0xe00002c2;
            memset(reply, 0, reply_size);
            memcpy(reply + 16, &maximum, sizeof(maximum));
            return 0;
        }
        case DPTX_APCALL_SET_DRIVE_SETTINGS: {
            u32 count;
            dptx_drive_settings_t settings[4];
            if (group != 1)
                return 0xe00002c7;
            if (!data || data_size < 32 || reply_size < 32)
                return 0xe00002c2;
            memcpy(&count, data + 16, sizeof(count));
            if (count > 4 || data_size < 32 + count * sizeof(*settings) ||
                reply_size < 32 + count * sizeof(*settings))
                return 0xe00002c2;
            memcpy(settings, data + 32, count * sizeof(*settings));
            for (u32 i = 0; i < count; i++) {
                if (settings[i].format || settings[i].voltage > 3 || settings[i].pre_emphasis > 3 ||
                    settings[i].voltage + settings[i].pre_emphasis > 3)
                    return 0xe00002c2;
            }
            if (dptx_phy_set_drive_settings(port->phy, settings, count))
                return 0xe00002bc;
            memcpy(port->drive, settings, count * sizeof(*settings));
            memset(reply, 0, reply_size);
            memcpy(reply + 16, &count, sizeof(count));
            memcpy(reply + 32, port->drive, count * sizeof(*settings));
            return 0;
        }
        case DPTX_APCALL_GET_DRIVE_SETTINGS: {
            u32 count;
            if (group != 1)
                return 0xe00002c7;
            if (!data || data_size < 32 || reply_size < 32)
                return 0xe00002c2;
            memcpy(&count, data, sizeof(count));
            if (count > 4 || reply_size < 32 + count * sizeof(port->drive[0]))
                return 0xe00002c2;
            memset(reply, 0, reply_size);
            memcpy(reply, &count, sizeof(count));
            memcpy(reply + 32, port->drive, count * sizeof(port->drive[0]));
            return 0;
        }
        case DPTX_APCALL_SET_DOWN_SPREAD:
            if (!data || data_size < 17)
                return 0xe00002c2;
            /* Matching ATC port code records this request for the following
             * rate setup. The qualified setup uses downspread disabled. */
            return ((const u8 *)data)[16] ? 0xe00002c7 : 0;
        case DPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD:
        case DPTX_APCALL_GET_DOWN_SPREAD:
        case DPTX_APCALL_GET_SUPPORTS_LANE_MAPPING:
        case 26: /* GetVirtualDeviceMode: this is a physical display path. */
            value = 0;
            break;
        case DPTX_APCALL_GET_SUPPORTS_HPD:
            value = 1;
            break;
        case DPTX_APCALL_INACTIVE_SINK_DETECTED:
        case DPTX_APCALL_DEVICE_NOT_RESPONDING:
        case DPTX_APCALL_DEVICE_BUSY_TIMEOUT:
        case DPTX_APCALL_DEVICE_NOT_STARTED:
            /* Link fault reports: acknowledged with a zeroed retcode, as the
             * AFKv1 handler (dptxport_call()) acknowledges them on every
             * machine; they are not requests we can answer. */
            dprintf("DPTXPort: firmware reports link fault %u\n", command);
            memcpy(reply, data, min(reply_size, data_size));
            if (reply_size > 4)
                memset(reply, 0, 4);
            return 0;
        case DPTX_APCALL_SET_TILED_DISPLAY_HINTS: {
            /* The AFKv1 answer (dptxport_call_set_tiled_display_hint()): retcode 1. */
            u32 retcode = 1;
            memcpy(reply, data, min(reply_size, data_size));
            memcpy(reply, &retcode, min(reply_size, sizeof(retcode)));
            return 0;
        }
        default:
            printf("DPTXV2: unhandled group %u cmd %u size %zu\n", group, command, data_size);
            return 0xe00002c7;
    }
    if (reply_size < 32)
        return 0xe00002c2; /* kIOReturnBadArgument */
    memset(reply, 0, reply_size);
    memcpy(reply + 16, &value, sizeof(value));
    return 0;
}

static const afk_epic_service_ops_t dcp_dptx_ops[] = {
    {
        .name = "AppleDCPDPTXRemotePort",
        .init = dptxport_init,
        .call = dptxport_call,
        .call_v2 = dptxport_call_v2,
    },
    {},
};

int dcp_dptx_connect(dcp_dptx_if_t *dptx, dptx_phy_t *phy, u32 die, u32 port)
{
    if (port > 1)
        return -1;
    if (!dptx->port[port].service) {
        printf("DPTXPort: port %u not initialized. enabled:%d\n", port, dptx->port[port].enabled);
        return -1;
    }

    dptx->port[port].phy = dptx->phy = phy;

    int ret;
    /* v27 checks the route before it takes the connection */
    if (dptx->v27) {
        ret = dptxport_validate_connection(dptx->port[port].service, 0, dptx_phy_dcp_output(phy),
                                           die);
        if (ret) {
            printf("DPTXPort: v27 route to output %u refused: %d\n", dptx_phy_dcp_output(phy), ret);
            return ret;
        }
    }
    ret = dptxport_connect(dptx->port[port].service, 0, dptx_phy_dcp_output(phy), die);
    if (ret)
        return ret;
    return dptxport_request_display(dptx->port[port].service);
}

int dcp_dptx_hpd(dcp_dptx_if_t *dptx, u32 port, bool hpd)
{
    if (port > 1 || !dptx->port[port].service)
        return -1;

    return dptxport_set_hpd(dptx->port[port].service, hpd);
}

int dcp_dptx_sink_irq(dcp_dptx_if_t *dptx, u32 port)
{
    u32 status = 0;

    if (port > 1 || !dptx->port[port].service)
        return -1;
    /* Only a link at HBR3 can carry what an FRL link is for. */
    if (dptx->port[port].link_rate != LINK_RATE_HBR3)
        return 0;
    int ret =
        afk_service_call(dptx->port[port].service, 8, 9, NULL, 0, 16, &status, sizeof(status), 12);
    return ret ? ret : (s32)status;
}

int dcp_dptx_disconnect(dcp_dptx_if_t *dptx, u32 port)
{
    if (port > 1 || !dptx->port[port].service)
        return -1;
    /* HPD first, as Linux does: released first, the firmware ends the link with the sink still
     * reported as there. */
    int ret = dptxport_set_hpd(dptx->port[port].service, false);
    if (ret)
        return ret;
    return dptxport_release_display(dptx->port[port].service);
}

bool dcp_dptx_is_afkv2(const dcp_dptx_if_t *dptx)
{
    return dptx && afk_epic_is_v2(dptx->epic);
}

#define DCP_DPTX_MAX_ENDPOINTS 2

/*
 * The endpoints the dptx-port service can be on, from the endpoint map the IOP sent: 0x2a, 0x2c
 * or both. Without either (or without a map), 0x2a.
 */
static int dcp_dptx_endpoints(rtkit_dev_t *rtk, u32 eps[DCP_DPTX_MAX_ENDPOINTS])
{
    int n = 0;

    if (rtkit_has_endpoint(rtk, DCP_DPTX_PORT_ENDPOINT))
        eps[n++] = DCP_DPTX_PORT_ENDPOINT;
    if (rtkit_has_endpoint(rtk, DCP_DPTX_PORT_ENDPOINT_V27))
        eps[n++] = DCP_DPTX_PORT_ENDPOINT_V27;
    if (!n)
        eps[n++] = DCP_DPTX_PORT_ENDPOINT;
    return n;
}

/* Stop the started endpoints in @epics; false if one did not stop. */
static bool dcp_dptx_stop(afk_epic_ep_t **epics, int n)
{
    bool stopped = true;

    for (int i = 0; i < n; i++) {
        /* One that did not stop keeps its rings, and the AFK context reports it live. */
        if (epics[i] && afk_epic_shutdown_ep(epics[i]) < 0)
            stopped = false;
        epics[i] = NULL;
    }
    return stopped;
}

dcp_dptx_if_t *dcp_dptx_init(dcp_dev_t *dcp, u32 num_dptxports)
{
    u32 eps[DCP_DPTX_MAX_ENDPOINTS];
    afk_epic_ep_t *epics[DCP_DPTX_MAX_ENDPOINTS] = {NULL};
    int n, sel = 0;

    dcp_dptx_if_t *dptx = calloc(1, sizeof(dcp_dptx_if_t));
    if (!dptx)
        return NULL;

    dptx->dcp = dcp;
    n = dcp_dptx_endpoints(dcp->rtkit, eps);
    if (n > 1)
        printf("dcp-dptx: firmware advertises endpoints %#x and %#x; starting both\n", eps[0],
               eps[1]);
    /* Notification handlers would take the announcements: they go on once the ports are open. */
    for (int i = 0; i < n; i++) {
        epics[i] = afk_epic_start_ep(dcp->afk, eps[i], dcp_dptx_ops, false);
        if (!epics[i]) {
            printf("dcp-dptx: EPIC init failed (%#x)\n", eps[i]);
            goto err_stop;
        }
    }

    if (n > 1) {
        sel = afk_epic_select_interface(epics, n);
        if (sel < 0) {
            printf("dcp-dptx: no dptx-port service\n");
            goto err_stop;
        }
        printf("dcp-dptx: endpoint %#x announces the dptx-port service\n", eps[sel]);
    }

    dptx->epic = epics[sel];
    epics[sel] = NULL;
    dptx->v27 = eps[sel] == DCP_DPTX_PORT_ENDPOINT_V27;
    if (dptx->v27)
        printf("dcp-dptx: dptx-port on endpoint %#x (v27 layout)\n", eps[sel]);

    /* The endpoints that do not serve it */
    if (!dcp_dptx_stop(epics, n)) {
        printf("dcp-dptx: unused ep did not stop\n");
        goto err_shutdown;
    }

    int err = afk_epic_start_interface(dptx->epic, dptx, num_dptxports, TXBUF_LEN, RXBUF_LEN);
    if (err < 0) {
        printf("dcp-dptx: DPTXRemotePort init failed\n");
        goto err_shutdown;
    }
    afk_epic_set_notify(dptx->epic);

    return dptx;

err_shutdown:
    /* Callbacks from an endpoint that did not stop can still reach this. */
    if (afk_epic_shutdown_ep(dptx->epic) < 0)
        return NULL;
    free(dptx);
    return NULL;

err_stop:
    if (!dcp_dptx_stop(epics, n))
        return NULL;
    free(dptx);
    return NULL;
}

int dcp_dptx_shutdown(dcp_dptx_if_t *dptx)
{
    if (!dptx)
        return 0;
    /* An endpoint that did not stop can still call back into this interface. */
    if (afk_epic_shutdown_ep(dptx->epic) < 0)
        return -1;
    free(dptx);
    return 0;
}
