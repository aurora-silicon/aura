/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef TPS6598X_H
#define TPS6598X_H

#include "i2c.h"
#include "spmi.h"
#include "types.h"

typedef struct tps6598x_dev tps6598x_dev_t;

tps6598x_dev_t *tps6598x_init_i2c(const char *adt_path, i2c_dev_t *i2c);
tps6598x_dev_t *tps6598x_init_spmi(const char *adt_path, spmi_dev_t *spmi);
void tps6598x_shutdown(tps6598x_dev_t *dev);

int tps6598x_command(tps6598x_dev_t *dev, const char *cmd, const u8 *data_in, size_t len_in,
                     u8 *data_out, size_t len_out);
int tps6598x_cold_reset(tps6598x_dev_t *dev);
int tps6598x_wait_app(tps6598x_dev_t *dev, unsigned timeout_ms);
int tps6598x_powerup(tps6598x_dev_t *dev);
void tps6598x_keep_awake(tps6598x_dev_t *dev);
int tps6598x_ensure_ufp(tps6598x_dev_t *dev);
int tps6598x_ensure_dfp(tps6598x_dev_t *dev);
int tps6598x_exit_dbma(tps6598x_dev_t *dev);
int tps6598x_clear_irqs(tps6598x_dev_t *dev);
/* The system power state: 0 is S0. iBoot hands a port controller over in its boot power state (7),
 * which is also where a cold reset leaves it. */
int tps6598x_power_state(tps6598x_dev_t *dev, u8 *state);
/* STATUS (plug) and DATA_STATUS (connection, data role) as little-endian words */
int tps6598x_read_status(tps6598x_dev_t *dev, u32 *status, u32 *data_status);
/* MODE as its four characters: "APP " is the application firmware outside any debug mode. */
int tps6598x_read_mode(tps6598x_dev_t *dev, u8 mode[4]);
/* Whether a command is still running: 1, 0 once CMD1 is idle, negative if it cannot be read. */
int tps6598x_command_busy(tps6598x_dev_t *dev);

typedef bool(hpm_match_t)(char *hpm_path, void *data);
// Return codes for hpm_action_t
#define HPM_ACTION_ERROR    -1
#define HPM_ACTION_CONTINUE 0
#define HPM_ACTION_STOP     1
typedef int(hpm_action_t)(char *hpm_path, tps6598x_dev_t *tps, void *data);
// Return codes for tps6598x_foreach_hpm
#define HPM_FOREACH_MATCH    0
#define HPM_FOREACH_NO_MATCH -1
int tps6598x_foreach_hpm(hpm_match_t *match, hpm_action_t *action, void *data);

int tps6598x_enter_kis(tps6598x_dev_t *dev);
int tps6598x_route_ap_usb2(tps6598x_dev_t *dev);
int tps6598x_enable_debugusb(void);

#define CD3218B12_IRQ_WIDTH 9

typedef struct tps6598x_irq_state {
    u8 int_mask1[CD3218B12_IRQ_WIDTH];
    bool valid;
} tps6598x_irq_state_t;

int tps6598x_disable_irqs(tps6598x_dev_t *dev, tps6598x_irq_state_t *state);
int tps6598x_restore_irqs(tps6598x_dev_t *dev, tps6598x_irq_state_t *state);

/* Shared TI logical-register fields used by the ACE3 SPMI transport. */
#define TPS6598X_REG_DATA_STATUS         0x5f
#define TPS6598X_STATUS_PLUG_PRESENT     BIT(0)
#define TPS6598X_STATUS_PLUG_UPSIDE_DOWN BIT(4)
/* Power role: set when this port is the source, clear when its partner is. */
#define TPS6598X_STATUS_PORT_ROLE_SOURCE BIT(5)
#define TPS6598X_STATUS_PORT_ROLE_SRC    TPS6598X_STATUS_PORT_ROLE_SOURCE
#define TPS6598X_STATUS_DATA_ROLE_DFP    BIT(6)
#define TPS6598X_DATA_CONNECTION         BIT(0)
#define TPS6598X_DATA_USB2_CONNECTION    BIT(4)
#define TPS6598X_DATA_USB3_CONNECTION    BIT(5)
#define TPS6598X_DATA_ROLE_UFP           BIT(7)
#define TPS6598X_DATA_DP_CONNECTION      BIT(8)
#define TPS6598X_DATA_DP_SINK            BIT(9)
#define TPS6598X_DATA_HPD_LEVEL          BIT(15)
#define TPS6598X_DATA_TBT_CONNECTION     BIT(16)
#define TPS6598X_DATA_USB4_CONNECTION    BIT(23)

/* A DisplayPort monitor that asserts hot plug, alone on the cable or next to USB3, and not behind
 * USB4 or Thunderbolt: the partner the T8152 USB-C boot display route takes
 * (atc_data_is_dp_sink() in dcp/atc_phy.c; tests/python/test_bringup_t8152_adt_keyed.py holds the
 * two to the same answer). */
static inline bool tps6598x_dp_display(u32 data_status)
{
    return (data_status & TPS6598X_DATA_DP_CONNECTION) && (data_status & TPS6598X_DATA_HPD_LEVEL) &&
           !(data_status & (TPS6598X_DATA_USB4_CONNECTION | TPS6598X_DATA_TBT_CONNECTION |
                            TPS6598X_DATA_DP_SINK));
}

#endif
