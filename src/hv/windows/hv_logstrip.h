/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_LOGSTRIP_H
#define HV_WINDOWS_LOGSTRIP_H

#include "../../types.h"

/*
 * On-screen log strip for machines without a serial cable (ESP Stage 2-W).
 *
 * The guest's uart0 page is emulated (TX always ready, bytes kept in a small
 * line ring) and the hypervisor's own console output is copied into a second
 * ring. hv_fb_shadow draws the last lines of both, plus a heartbeat line, at
 * the bottom of the scanout for HV_LOGSTRIP_SECONDS after the guest starts, so
 * a hang in firmware or the boot loader leaves its last lines on the panel.
 */
#define HV_LOGSTRIP_DEFAULT_SECONDS 300
#define HV_LOGSTRIP_DELAY_SECONDS   60

#ifndef HV_LOGSTRIP_SECONDS
#define HV_LOGSTRIP_SECONDS HV_LOGSTRIP_DEFAULT_SECONDS
#endif

/*
 * Runtime override from Stage 2 config (winlogstrip= in payload.c).
 *   DEFAULT: follow the SoC default (caps->standalone_hide_logstrip) and HV_LOGSTRIP_SECONDS.
 *   OFF:     hide the normal boot window and clean-exit strip; fatal paths still force it.
 *   ON:      show the normal boot window and clean-exit strip even when hidden by default.
 */
enum hv_logstrip_mode {
    HV_LOGSTRIP_DEFAULT = 0,
    HV_LOGSTRIP_OFF = 1,
    HV_LOGSTRIP_ON = 2,
};

/* Parse winlogstrip= (ended by NUL or newline): 0/off -> OFF, 1/on -> ON, else DEFAULT. */
static inline enum hv_logstrip_mode hv_logstrip_parse_mode(const char *val)
{
    if (!val)
        return HV_LOGSTRIP_DEFAULT;
    if ((val[0] == '0' && (val[1] == '\0' || val[1] == '\n')) ||
        (val[0] == 'o' && val[1] == 'f' && val[2] == 'f' &&
         (val[3] == '\0' || val[3] == '\n')))
        return HV_LOGSTRIP_OFF;
    if ((val[0] == '1' && (val[1] == '\0' || val[1] == '\n')) ||
        (val[0] == 'o' && val[1] == 'n' && (val[2] == '\0' || val[2] == '\n')))
        return HV_LOGSTRIP_ON;
    return HV_LOGSTRIP_DEFAULT;
}

/* Set runtime policy from Stage 2 config (winlogstrip=). */
void hv_logstrip_set_mode(enum hv_logstrip_mode mode);
/* True when the normal boot window and clean-exit strip should stay hidden. */
bool hv_logstrip_normal_hidden(bool soc_hide);

/* Feed a single guest UART byte (used when another hook already owns uart0). */
void hv_logstrip_guest_putc(u8 c);
/* Start the visibility window (call right before the guest starts). */
void hv_logstrip_start(void);
/* The hypervisor's own console bytes. */
void hv_logstrip_host_write(const void *buf, size_t length);
/* True while the strip should be drawn. */
bool hv_logstrip_visible(void);
/* Keep the strip up for good (a fatal path is about to reset or park). */
void hv_logstrip_force(void);
/* The guest asked for its own reset or power-off: the reset path needs no hold. */
void hv_logstrip_clean_exit(void);
bool hv_logstrip_exit_was_clean(void);
/* hv_fb_shadow.c: force the strip and draw it now, then hold it for `seconds` (fatal paths). */
void hv_fb_logstrip_fatal(u32 seconds);
/* Redraw the strip now (it is drawn only while visible: started, or forced). */
void hv_fb_logstrip_refresh(void);

#define HV_LOGSTRIP_GUEST_LINES 8
#define HV_LOGSTRIP_HOST_LINES  12
#define HV_LOGSTRIP_MAX_LINES   12
#define HV_LOGSTRIP_COLS        172

/*
 * Copy the strip for drawing: status line, then host lines, then guest lines,
 * oldest first. Returns the number of rows written into rows[].
 */
u32 hv_logstrip_snapshot(char rows[][HV_LOGSTRIP_COLS + 1], u32 max_rows);

#endif
