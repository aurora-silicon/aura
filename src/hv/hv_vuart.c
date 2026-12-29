/* SPDX-License-Identifier: MIT */

#include "hv.h"
#include "aic.h"
#include "iodev.h"
#include "soc.h"
#include "sptm_virt.h"
#include "uart.h"
#include "uart_regs.h"
#include "usb.h"
#ifdef AURA_WINDOWS
#include "windows/guest_diag.h"
#include "windows/hv_platform.h"
#include "windows/serial_capture.h"
#endif

bool active = false;
static bool vuart_irq_asserted = false;
static bool vuart_force_poll = false;
#ifdef AURA_WINDOWS
static u64 vuart_base_ipa = 0;
static u64 vuart_last_usb_poll = 0;
static bool vuart_cdc_attached = true;
static bool vuart_fast_discard = false;
#endif

u32 ucon = 0;
u32 utrstat = 0;
u32 ufstat = 0;

int vuart_irq = 0;
#ifdef AURA_WINDOWS
/*
 * T8152 (J804) carrier: guest serial goes only to the USB CDC vUART interface
 * (IODEV_USB_VUART) and, when enabled, the framed capture. The emulation never
 * writes the physical uart0 or the AIC there: no uart0 interrupt line is kept
 * (hv_map_vuart), so update_irq(), which runs on every trapped access and every
 * poll tick, neither clears UTRSTAT on uart0 nor drives an AIC software line,
 * and the HVLOG passthrough (a console printf, which reaches uart0) is off. Nothing
 * shows uart0 is clocked when a guest runs on this route. The guest still reads
 * the emulated UTRSTAT/UFSTAT and polls them.
 */
static bool vuart_physical_uart(void)
{
    return !hv_soc_caps_get()->vuart_no_physical_uart;
}
/* Rejected raw-CDC TX bytes when a guest ignores an attached full FIFO.
 * Independent from framed-capture loss accounting; inspect via the ELF symbol. */
u64 vuart_tx_overruns;
#endif

/* Over KIS the proxy rides the DockChannel, not a DWC3 CDC pair: mirror guest TX onto that iodev
 * and keep RX off (reading the shared channel would steal the proxy's framed replies). */
static iodev_id_t vuart_tx_iodev = IODEV_USB_VUART;
static bool vuart_tx_only = false;
#ifdef AURA_WINDOWS
/*
 * Publish whether lock-free UART0 discard is safe (active, secondary CDC
 * enabled, no framed capture, no host currently attached to CDC pipe 1, no
 * UART IRQ enabled or asserted, and RX FIFO empty). Called strictly under bhl.
 */
static void vuart_refresh_fast_discard(ssize_t rx_queued)
{
    bool ok = active && vuart_base_ipa && !vuart_tx_only && !vuart_cdc_attached &&
              !hv_windows_serial_capture_enabled() && hv_windows_serial_cdc_enabled() &&
              !(ucon & (UCON_RXTO_ENA | UCON_TXTHRESH_ENA)) &&
              !(utrstat & UTRSTAT_RXD) && !vuart_irq_asserted && rx_queued == 0;
    __atomic_store_n(&vuart_fast_discard, ok, __ATOMIC_RELEASE);
}
#endif
/* Set at a suspend-to-RAM commit: the real UART powers off with the SoC and is clock-gated when the
 * AP wakes, so from then on the vuart never touches it. */
static bool vuart_hw_off = false;
/* With the proxy on CDC, XNU's TX is also copied to DockChannel (always-on, bounded writes): if
 * the CDC link goes away, `macvdmtool debugusb` brings XNU's console back on KIS. */
static iodev_id_t vuart_tx_mirror = IODEV_MAX;

/* Bytes the guest may read from the vUART. */
static ssize_t vuart_rx_queued(void)
{
    if (vuart_tx_only)
        return 0;
    return iodev_can_read(IODEV_USB_VUART);
}

static void update_irq(void)
{
    bool force_poll = vuart_force_poll;
    vuart_force_poll = false;
    ssize_t rx_queued;

    if (!vuart_tx_only) {
#ifdef AURA_WINDOWS
        bool need_poll = force_poll || !iodev_can_write(IODEV_USB_VUART);
        if (!need_poll) {
            u64 now = get_ticks();
            u64 min_gap = mrs(CNTFRQ_EL0) / 1000;
            if (!vuart_last_usb_poll || (now - vuart_last_usb_poll) >= min_gap)
                need_poll = true;
        }
        if (need_poll) {
            /* Generic I/O event dispatch also flushes every console, which can block
             * on an unrelated transport. Poll only the guest debug controller here.
             * G6 r3: iodev_lock() on the vUART also takes console_lock, because the controller
             * is the proxy console's DWC3 and printf reaches it from unlocked CPUs (iodev.c). */
            vuart_last_usb_poll = get_ticks();
            iodev_lock(IODEV_USB_VUART);
            void *opaque = iodev_get_opaque(IODEV_USB_VUART);
            usb_dwc3_vuart_poll(opaque);
            vuart_cdc_attached = (usb_dwc3_vuart_capacity(opaque) >= 0);
            iodev_unlock(IODEV_USB_VUART);
        }
#else
        iodev_handle_events(IODEV_USB_VUART);
#endif
    }

    bool tx_ready = true;
#ifdef AURA_WINDOWS
    if (!vuart_tx_only)
        tx_ready = iodev_can_write(IODEV_USB_VUART);
#endif
#if defined(AURA_WINDOWS) && !defined(RELEASE)
    /* Edges only; the 1 Hz report prints them (never print from here). */
    if (tx_ready == hv_vuart_diag.full) {
        if (tx_ready) {
            hv_vuart_diag.recover_at = mrs(CNTPCT_EL0);
            hv_vuart_diag.recover_edges++;
        } else {
            hv_vuart_diag.full_at = mrs(CNTPCT_EL0);
            hv_vuart_diag.full_edges++;
        }
        hv_vuart_diag.full = !tx_ready;
    }
#endif
    if (tx_ready)
        utrstat |= UTRSTAT_TXBE | UTRSTAT_TXE;
    else
        utrstat &= ~(UTRSTAT_TXBE | UTRSTAT_TXE | UTRSTAT_TXTHRESH);
    utrstat &= ~UTRSTAT_RXD;

    u32 tx_status = tx_ready ? 0 : UFSTAT_TXFULL | FIELD_PREP(UFSTAT_TXCNT, 15);
    ufstat = tx_status;
    if ((rx_queued = vuart_rx_queued())) {
        utrstat |= UTRSTAT_RXD;
        if (rx_queued > 15)
            ufstat = tx_status | FIELD_PREP(UFSTAT_RXCNT, 15) | UFSTAT_RXFULL;
        else
            ufstat = tx_status | FIELD_PREP(UFSTAT_RXCNT, rx_queued);

        if (FIELD_GET(UCON_RXMODE, ucon) == UCON_MODE_IRQ && ucon & UCON_RXTO_ENA) {
            utrstat |= UTRSTAT_RXTO;
        }
    }

    if (tx_ready && FIELD_GET(UCON_TXMODE, ucon) == UCON_MODE_IRQ && ucon & UCON_TXTHRESH_ENA) {
        utrstat |= UTRSTAT_TXTHRESH;
    }

    if (vuart_irq) {
        bool want_irq = (utrstat & (UTRSTAT_TXTHRESH | UTRSTAT_RXTHRESH | UTRSTAT_RXTO)) != 0;
        if (!vuart_hw_off && (force_poll || want_irq || want_irq != vuart_irq_asserted))
            uart_clear_irqs();
        if (force_poll || want_irq || want_irq != vuart_irq_asserted) {
            aic_set_sw(vuart_irq, want_irq);
            vuart_irq_asserted = want_irq;
        }
    }

#ifdef AURA_WINDOWS
    vuart_refresh_fast_discard(rx_queued);
#endif

    //     printf("HV: vuart UTRSTAT=0x%x UFSTAT=0x%x UCON=0x%x\n", utrstat, ufstat, ucon);
}

static void handle_vuart_passthrough(uint8_t b)
{
    const char PREFIX[] = "HVLOG: ";
    static int state = 0;

    if (!PREFIX[state]) {
        if (b == '\r' || b == '\n') {
            printf("\n");
            state = 0;
            return;
        }
        printf("%c", b);
        return;
    }

    if (b == PREFIX[state])
        state++;
    else
        state = 0;

    if (!PREFIX[state])
        printf("%s", PREFIX);
}

static bool handle_vuart(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    sptm_virt_s2r_uart_tick();
    UNUSED(ctx);
    UNUSED(width);

    addr &= 0xfff;

    vuart_force_poll = (!write && addr == URXH);
    update_irq();

#ifdef AURA_WINDOWS
    if (write)
        HV_GUEST_DIAG_INC(vuart_wr);
    else
        HV_GUEST_DIAG_INC(vuart_rd);
#endif

    if (write) {
        //         printf("HV: vuart W 0x%lx <- 0x%lx (%d)\n", addr, *val, width);
        switch (addr) {
            case UCON:
                ucon = *val;
#ifdef AURA_WINDOWS
                vuart_refresh_fast_discard(vuart_rx_queued());
#endif
                break;
            case UTXH: {
                uint8_t b = *val;
#ifdef AURA_WINDOWS
                HV_GUEST_DIAG_INC(vuart_tx);
                hv_windows_serial_putc(b);
                /* The Windows secondary CDC callback only enqueues once.
                 * Unbound/closed consoles consume and discard, as before.
                 * Windows keeps its qualified routing: no S2R ring, no DockChannel
                 * mirror (the guest agent channel rides this pipe). */
                if (iodev_write(IODEV_USB_VUART, &b, 1) != 1 && vuart_tx_overruns != ~0ULL)
                    vuart_tx_overruns++;
#else
                /* After a sleep with the link re-taken, the S2R ring feeds the CDC pipe. */
                bool ringed = sptm_virt_s2r_uart_byte(b);
                if (!(ringed && vuart_tx_iodev == IODEV_USB_VUART) &&
                    iodev_can_write(vuart_tx_iodev))
                    iodev_write(vuart_tx_iodev, &b, 1);
                if (vuart_tx_mirror != IODEV_MAX && vuart_tx_mirror != vuart_tx_iodev &&
                    iodev_can_write(vuart_tx_mirror))
                    iodev_write(vuart_tx_mirror, &b, 1);
#endif
#ifdef AURA_WINDOWS
                if (!hv_windows_serial_capture_enabled() && !hv_windows_serial_cdc_enabled() &&
                    vuart_physical_uart())
#endif
                    handle_vuart_passthrough(b);
                break;
            }
            case UTRSTAT:
                utrstat &= ~(*val & (UTRSTAT_TXTHRESH | UTRSTAT_RXTHRESH | UTRSTAT_RXTO));
                break;
        }
    } else {
        switch (addr) {
            case UCON:
                *val = ucon;
                break;
            case URXH:
                if (vuart_rx_queued()) {
                    uint8_t c;
                    iodev_read(IODEV_USB_VUART, &c, 1);
                    *val = c;
                } else {
                    *val = 0;
                }
                break;
            case UTRSTAT:
                *val = utrstat;
#ifdef AURA_WINDOWS
                if (!(utrstat & UTRSTAT_TXBE))
                    HV_GUEST_DIAG_INC(vuart_txfull);
#endif
                break;
            case UFSTAT:
                *val = ufstat;
#ifdef AURA_WINDOWS
                if (ufstat & UFSTAT_TXFULL)
                    HV_GUEST_DIAG_INC(vuart_txfull);
#endif
                break;
            default:
                *val = 0;
                break;
        }
        //         printf("HV: vuart R 0x%lx -> 0x%lx (%d)\n", addr, *val, width);
    }

    return true;
}

#ifdef AURA_WINDOWS
/*
 * Lock-free fast path for high-frequency polled UART0 accesses (UTRSTAT status
 * checks and UTXH writes) when no secondary USB CDC host or framed serial
 * capture is attached. Reads only the atomic vuart_fast_discard state published
 * under bhl + iodev_lock() by update_irq(), avoiding bhl, console_lock, and
 * DWC3/UART0/AIC MMIO while preserving exact behavior as soon as a host opens
 * the secondary CDC port (detected by hv_vuart_poll() on the host tick).
 */
bool hv_vuart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)
{
    if (!__atomic_load_n(&vuart_fast_discard, __ATOMIC_ACQUIRE))
        return false;
    if ((ipa & ~0xfffULL) != vuart_base_ipa)
        return false;
    /* Only intercept Stage-2 translation faults (DFSC 0x04..0x07) from our
     * unmapped vUART hook page; reject external aborts (DFSC=0x10 / EA=1) and
     * other non-translation faults where HPFAR_EL2 may be stale. */
    if ((FIELD_GET(ESR_ISS_DABORT_DFSC, esr) & 0x3c) != 0x04)
        return false;
    if (!(esr & ESR_ISS_DABORT_ISV) ||
        (esr & (ESR_ISS_DABORT_S1PTR | ESR_ISS_DABORT_CM | ESR_ISS_DABORT_EA |
                ESR_ISS_DABORT_FnV)))
        return false;
    if (hv_windows_serial_capture_enabled())
        return false;

    u64 off = ipa & 0xfffULL;
    bool is_write = (esr & ESR_ISS_DABORT_WnR) != 0;
    if (is_write) {
        if (off != UTXH)
            return false;
        HV_GUEST_DIAG_INC(vuart_wr);
        HV_GUEST_DIAG_INC(vuart_tx);
        return true;
    }
    if (off != UTRSTAT)
        return false;
    u32 srt = FIELD_GET(ESR_ISS_DABORT_SRT, esr);
    if (srt < 31)
        ctx->regs[srt] = UTRSTAT_TXBE | UTRSTAT_TXE;
    HV_GUEST_DIAG_INC(vuart_rd);
    return true;
}
#endif

void hv_vuart_poll(void)
{
    if (!active)
        return;

    vuart_force_poll = true;
    update_irq();
}

void hv_map_vuart(u64 base, int irq, iodev_id_t iodev)
{
    vuart_irq_asserted = false;
    vuart_force_poll = false;
#ifdef AURA_WINDOWS
    __atomic_store_n(&vuart_fast_discard, false, __ATOMIC_RELEASE);
    vuart_base_ipa = base & ~0xfffULL;
    vuart_last_usb_poll = 0;
    vuart_cdc_attached = true;
    vuart_tx_overruns = 0;
#endif
    hv_map_hook(base, handle_vuart, 0x1000);
#ifdef AURA_WINDOWS
    /* Windows keeps its qualified secondary-CDC routing: no DockChannel mirror,
     * no tx-only proxy fallback, and no console printf that would reach uart0 on T8152. */
    usb_iodev_vuart_setup(iodev);
    vuart_tx_iodev = IODEV_USB_VUART;
    vuart_tx_only = false;
    vuart_tx_mirror = IODEV_MAX;
#else
    if (iodev >= IODEV_USB0 && iodev < IODEV_USB0 + USB_IODEV_COUNT) {
        usb_iodev_vuart_setup(iodev);
        vuart_tx_iodev = IODEV_USB_VUART;
        vuart_tx_only = false;
        vuart_tx_mirror = IODEV_DOCKCHANNEL_UART;
    } else {
        vuart_tx_iodev = iodev;
        vuart_tx_only = true;
        printf("HV: VUART TX mirrored to iodev %d (RX reserved for proxy)\n", iodev);
    }
#endif
    vuart_irq = irq;
#ifdef AURA_WINDOWS
    if (!vuart_physical_uart())
        vuart_irq = 0;
#endif
    active = true;
}

/*
 * Suspend-to-RAM commit (sptm_virt_s2r.c): the guest's TX goes to an always-on iodev (DockChannel)
 * from now on, and the real UART is left alone. A DWC3 CDC pair is a SoC-domain device too, so the
 * mirror leaves it as well.
 */
void hv_vuart_sleep_commit(iodev_id_t tx)
{
#ifdef AURA_WINDOWS
    __atomic_store_n(&vuart_fast_discard, false, __ATOMIC_RELEASE);
#endif
    vuart_hw_off = true;
    vuart_tx_iodev = tx;
    vuart_tx_only = true;
}

/* The CDC link is back after a wake (sptm_virt_s2r.c): undo the routing above. The real UART stays
 * untouched. */
void hv_vuart_usb_back(iodev_id_t iodev)
{
    usb_iodev_vuart_setup(iodev);
    sysop("dmb ish");
    vuart_tx_only = false;
    vuart_tx_iodev = IODEV_USB_VUART;
#ifdef AURA_WINDOWS
    vuart_cdc_attached = true;
    vuart_last_usb_poll = 0;
    __atomic_store_n(&vuart_fast_discard, false, __ATOMIC_RELEASE);
#endif
}
