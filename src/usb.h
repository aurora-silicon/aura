/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef USB_H
#define USB_H

#include "iodev.h"
#include "types.h"
#include "usb_dwc3.h"

dwc3_dev_t *usb_bringup(u32 idx);
/* Bring one port's PHY and dwc3 back up and hand it to the iodev layer (S2R wake). */
int usb_phy_bringup(u32 idx);
dwc3_dev_t *usb_iodev_bringup(u32 idx);
extern struct iodev_ops iodev_usb_ops;

void usb_init(void);
void usb_hpm_restore_irqs(bool force);
void usb_hpm_fresh_attach(void);
void usb_iodev_init(void);
bool usb_iodev_shutdown(void);
bool usb_iodev_shutdown_except(iodev_id_t keep);
void usb_release_non_proxy_for_guest(iodev_id_t keep);
void usb_iodev_vuart_setup(iodev_id_t iodev);
int usb_cdc_link_start(void (*set_step)(unsigned step), bool force_swapped);
bool usb_cdc_deferred_usb2(void);
bool usb_cdc_t6040_usb2(void);
bool usb_cdc_t8142_usb2(void);
bool usb_cdc_t8152_usb2(void);

dwc3_dev_t *usb_t8152_init(void (*set_step)(unsigned step));
void usb_t8152_handoff(void);

#ifdef AURA_WINDOWS
bool usb_proxy_phy_supported(void);
void usb_proxy_phy_power_off(void);
void usb_proxy_phy_power_on_begin(void);
void usb_proxy_phy_power_on_finish(void);
u64 usb_proxy_ctl_request(u64 action);
void usb_proxy_ctl_service(iodev_id_t iodev);
#endif

#endif
