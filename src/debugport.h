/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef DEBUGPORT_H
#define DEBUGPORT_H

/* Mac mini only: warn on the boot console when a USB host (the debug cable)
 * is plugged into a USB-C port other than the debug (DFU) port.
 * debugport_powerup() puts the ports in S0, which powers their partners;
 * debugport_check() reads them once they had time to see those partners. */
void debugport_powerup(void);
void debugport_check(void);

#endif
