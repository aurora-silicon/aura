# SPDX-License-Identifier: MIT
import io, sys, traceback, struct, array, bisect, os, plistlib, signal, runpy
from construct import *

from ..asm import ARMAsm
from ..tgtypes import *
from ..proxy import (IODEV, START, EVENT, EXC, EXC_RET, ExcInfo, UartTimeout, UartError,
                     ProxyReplyError)
from ..utils import *
from ..sysreg import *
from ..macho import MachO
from ..adt import load_adt
from .. import xnutools, shell

from .gdbserver import *
from .types import *
from .virtutils import *
from .virtio import *
from .sprr import patch_text_sprr_emu


def pmgr_hook_devs(iodev):
    """PMGR devices whose power state the hypervisor keeps alive for the proxy session."""
    devs = ["UART0"]
    if iodev >= IODEV.USB0:
        idx = iodev - IODEV.USB0
        devs += [f"ATC{idx}_USB", f"ATC{idx}_USB_AON"]
    return devs

# Offset of the CPU-start block from PMGR0 reg 0. Keep in step with smp.c (tests/python/test_hv_cpustart_offsets.py).
CPU_START_OFFSETS = {
    **dict.fromkeys((0x8103, 0x6000, 0x6001, 0x6002), 0x54000),
    **dict.fromkeys((0x8112, 0x8122, 0x8132, 0x8140, 0x8142, 0x6030), 0x34000),
    **dict.fromkeys((0x6020, 0x6021, 0x6022), 0x28000),
    **dict.fromkeys((0x6031, 0x6032, 0x6034, 0x6040, 0x6041, 0x6050, 0x6051), 0x88000),
}

__all__ = ["HV"]

class WindowsGuestAborted(RuntimeError):
    """hv.start() of a Windows guest that ended on a forwarded exception (a guest SError, an
    unhandled guest exception, ^C): the carrier exited the guest and hv_start() returned."""


class WindowsGuestExitTimeout(RuntimeError):
    """The host asked the carrier to exit the guest (EXC_RET.EXIT_GUEST) and the carrier then
    stayed silent through every bounded wait and break: its state, the disk's included, is
    unknown."""


class HV(Reloadable):
    PAC_MASK = 0xfffff00000000000

    PTE_VALID               = 1 << 0

    PTE_MEMATTR_UNCHANGED   = 0b1111 << 2
    PTE_S2AP_RW             = 0b11 << 6
    PTE_SH_NS               = 0b11 << 8
    PTE_ACCESS              = 1 << 10
    PTE_ATTRIBUTES          = PTE_ACCESS | PTE_SH_NS | PTE_S2AP_RW | PTE_MEMATTR_UNCHANGED

    SPTE_TRACE_READ         = 1 << 63
    SPTE_TRACE_WRITE        = 1 << 62
    SPTE_TRACE_UNBUF        = 1 << 61
    SPTE_MAP                = 0 << 50
    SPTE_HOOK               = 1 << 50
    SPTE_PROXY_HOOK_R       = 2 << 50
    SPTE_PROXY_HOOK_W       = 3 << 50
    SPTE_PROXY_HOOK_RW      = 4 << 50

    MSR_REDIRECTS = {
        SCTLR_EL1: SCTLR_EL12,
        TTBR0_EL1: TTBR0_EL12,
        TTBR1_EL1: TTBR1_EL12,
        TCR_EL1: TCR_EL12,
        ESR_EL1: ESR_EL12,
        FAR_EL1: FAR_EL12,
        AFSR0_EL1: AFSR0_EL12,
        AFSR1_EL1: AFSR1_EL12,
        MAIR_EL1: MAIR_EL12,
        AMAIR_EL1: AMAIR_EL12,
        CONTEXTIDR_EL1: CONTEXTIDR_EL12,
        # ACTLR_EL1: ACTLR_EL12, # Handled in hv_exc.c, depends on CPU version
        AMX_CONFIG_EL1: AMX_CONFIG_EL12,
        SPRR_CONFIG_EL1: SPRR_CONFIG_EL12,
        SPRR_PPERM_EL1: SPRR_PPERM_EL12,
        SPRR_UPERM_EL0: SPRR_UPERM_EL02,
        SPRR_AMRANGE_EL1: SPRR_AMRANGE_EL12,
        SPRR_UMPRR_EL1: SPRR_UMPRR_EL12,
        APCTL_EL1: APCTL_EL12,
        APSTS_EL1: APSTS_EL12,
        KERNKEYLO_EL1: KERNKEYLO_EL12,
        KERNKEYHI_EL1: KERNKEYHI_EL12,
        GXF_CONFIG_EL1: GXF_CONFIG_EL12,
        GXF_PABENTRY_EL1: GXF_PABENTRY_EL12,
        GXF_ENTRY_EL1: GXF_ENTRY_EL12,
        VBAR_GL1: VBAR_GL12,
        SPSR_GL1: SPSR_GL12,
        ASPSR_GL1: ASPSR_GL12,
        ESR_GL1: ESR_GL12,
        ELR_GL1: ELR_GL12,
    }

    AIC_EVT_TYPE_HW = 1
    IRQTRACE_IRQ = 1

    def __init__(self, iface, proxy, utils, *, windows=False):
        self.iface = iface
        self.p = proxy
        self.u = utils
        self.windows = windows
        self.windows_framebuffer = "native"
        self.windows_guest_compatibility = "none"
        self.windows_abort_reason = None
        # Lower-EL SError policy (run_guest --windows-serror): "abort" exits the guest (the
        # default, as before); "continue" logs the frame and resumes the guest, at most
        # WINDOWS_SERROR_CONTINUE_MAX times per session, then aborts.
        self.windows_serror = "abort"
        self.windows_serrors_continued = 0
        # The carrier's "HV: fatal:" console lines of this session (its guest SError report
        # among them), kept for run_guest's summary after an abort; and the breaks sent while
        # waiting for the guest exit (_windows_wait_guest_exit).
        self.windows_fatal_lines = []
        self.windows_exit_breaks = 0
        # The carrier's last NVMe close/reset verdict line on its console (CLEAN, FAILED, or
        # the park of flush_and_reboot), for a launcher that can no longer ask it.
        self.windows_nvme_console = None
        self.windows_usb = "disabled"
        self.windows_gpu = "off"
        self.windows_usb_removed = []
        self.windows_n1 = "disabled"
        self.windows_mtp = "disabled"
        self.windows_cpufreq = "disabled"
        self.windows_ecpu_boot_state = 0
        self.windows_unified_display = "disabled"
        self.windows_tso = False
        self.windows_winsleep = False
        self.windows_winhib = False
        self.windows_mtp_ready = False
        self.windows_mtp_attempted = False
        self.windows_initialized = False
        self.windows_n1_attempted = False
        self.windows_n1_ready = False
        self.windows_n1_handoff = None
        self.windows_pcie = "disabled"
        self.windows_pcie_handoff = None
        self.windows_memory_guard = None
        self.windows_serial = "disabled"
        self.windows_serial_recorder = None
        self.windows_xfer = False
        self.xfer_dev = None
        self.xfer_transport = None
        self.xfer_info = None
        self.windows_guest_ram = None    # T8152: (base, top) of the only guest RAM
        self.windows_ipi = "poll"        # T8152: "fast" only after Phase 3 measurement (c)
        # T8152: "software" (required since measurement (f)); None picks it there, "carrier" elsewhere
        self.windows_gic_cpuif = None
        self.windows_wfi = "poll"        # T8152: "wfi" refused (measurement (a): WFI_WIPES)
        self.windows_nested_el2 = False
        # T8152 D1: {"plan": windows.AhciPlan, "boot": "disk"|"ramdisk"} when the carrier
        # emulates the AHCI disk; windows_guest_ram must then end at plan.store_base.
        self.windows_ahci = None
        # T8152 I0: "off" or the --windows-input sources ("host"); the carrier's input device.
        self.windows_input = "off"
        # T8152 G6-S: the scanout service's refresh in mHz (0 = off); --windows-scanout.
        self.windows_scanout = 0
        self.windows_hidden = []
        self.pac_mask = self.PAC_MASK
        self.user_pac_mask = self.PAC_MASK
        self.vbar_el1 = None
        self.want_vbar = None
        self.vectors = [None]
        self._bps = [None, None, None, None, None]
        self._bp_hooks = dict()
        self._wps = [None, None, None, None]
        self._wpcs = [0, 0, 0, 0]
        self.sym_offset = 0
        self.symbols = []
        self.symbol_dict = {}
        self.sysreg = {}
        self.novm = False
        self._in_handler = False
        self._sigint_pending = False
        self._in_shell = False
        self._gdbserver = None
        self.vm_hooks = [None]
        self.interrupt_map = {}
        self.mmio_maps = DictRangeMap()
        self.dirty_maps = BoolRangeMap()
        self.tracer_caches = {}
        self.shell_locals = {}
        self.xnu_mode = False
        self._update_shell_locals()
        self.wdt_cpu = None
        self.smp = True
        self.hook_exceptions = False
        self.emulate_sprr = None
        self.started_cpus = {}
        self.started = False
        self.ctx = None
        self.hvcall_handlers = {}
        self.switching_context = False
        self.show_timestamps = False
        self.virtio_devs = {}

    def _reloadme(self):
        super()._reloadme()
        self._update_shell_locals()

    def _update_shell_locals(self):
        self.shell_locals.update({
            "hv": self,
            "iface": self.iface,
            "p": self.p,
            "u": self.u,
            "trace": trace,
            "TraceMode": TraceMode,
        })

        for attr in dir(self):
            a = getattr(self, attr)
            if callable(a):
                self.shell_locals[attr] = getattr(self, attr)

        self.shell_locals["ctx"] = self.context

    def log(self, s, *args, show_cpu=True, **kwargs):
        if self.ctx is not None and show_cpu:
            ts=""
            if self.show_timestamps:
                ts = f"[{self.u.mrs(CNTPCT_EL0):#x}]"
            print(ts+f"[cpu{self.ctx.cpu_id}] " + s, *args, **kwargs)
            if self.print_tracer.log_file:
                print(f"# {ts}[cpu{self.ctx.cpu_id}] " + s, *args, file=self.print_tracer.log_file, **kwargs)
        else:
            print(s, *args, **kwargs)
            if self.print_tracer.log_file:
                print("# " + s, *args, file=self.print_tracer.log_file, **kwargs)

    def unmap(self, ipa, size):
        assert self.p.hv_map(ipa, 0, size, 0) >= 0

    def map_hw(self, ipa, pa, size):
        '''map IPA (Intermediate Physical Address) to actual PA'''
        #print(f"map_hw {ipa:#x} -> {pa:#x} [{size:#x}]")
        if (ipa & 0x3fff) != (pa & 0x3fff):
            self.map_sw(ipa, pa, size)
            return

        ipa_p = align_up(ipa)
        if ipa_p != ipa:
            self.map_sw(ipa, pa, min(ipa_p - ipa, size))
            pa += ipa_p - ipa
            size -= ipa_p - ipa

        if size <= 0:
            return

        size_p = align_down(size)
        if size_p > 0:
            #print(f"map_hw real {ipa_p:#x} -> {pa:#x} [{size_p:#x}]")
            assert self.p.hv_map(ipa_p, pa | self.PTE_ATTRIBUTES | self.PTE_VALID, size_p, 1) >= 0

        if size_p != size:
            self.map_sw(ipa_p + size_p, pa + size_p, size - size_p)

    def map_sw(self, ipa, pa, size):
        #print(f"map_sw {ipa:#x} -> {pa:#x} [{size:#x}]")
        assert self.p.hv_map(ipa, pa | self.SPTE_MAP, size, 1) >= 0

    def map_hook(self, ipa, size, read=None, write=None, **kwargs):
        index = len(self.vm_hooks)
        self.vm_hooks.append((read, write, ipa, kwargs))
        self.map_hook_idx(ipa, size, index, read is not None, write is not None)

    def map_hook_idx(self, ipa, size, index, read=False, write=False, flags=0):
        if read:
            if write:
                t = self.SPTE_PROXY_HOOK_RW
            else:
                t = self.SPTE_PROXY_HOOK_R
        elif write:
            t = self.SPTE_PROXY_HOOK_W
        else:
            assert False

        assert self.p.hv_map(ipa, (index << 2) | flags | t, size, 0) >= 0

    def readmem(self, va, size):
        '''read from virtual memory'''
        with io.BytesIO() as buffer:
            while size > 0:
                pa = self.p.hv_translate(va, False, False)
                if pa == 0:
                    break

                size_in_page = 4096 - (va % 4096)
                if size < size_in_page:
                    buffer.write(self.iface.readmem(pa, size))
                    break

                buffer.write(self.iface.readmem(pa, size_in_page))
                va += size_in_page
                size -= size_in_page

            return buffer.getvalue()

    def writemem(self, va, data):
        '''write to virtual memory'''
        written = 0
        while written < len(data):
            pa = self.p.hv_translate(va, False, True)
            if pa == 0:
                break

            size_in_page = 4096 - (va % 4096)
            if len(data) - written < size_in_page:
                self.iface.writemem(pa, data[written:])
                written = len(data)
                break

            self.iface.writemem(pa, data[written:written + size_in_page])
            va += size_in_page
            written += size_in_page

        return written

    def trace_irq(self, device, num, count, flags):
        for n in range(num, num + count):
            if flags & self.IRQTRACE_IRQ:
                self.interrupt_map[n] = device
            else:
                self.interrupt_map.pop(n, None)

        start, size = self.adt["/arm-io/aic"].get_reg(0)
        zone = irange(start, size)
        if len(self.interrupt_map):
            self.add_tracer(zone, "AIC_IRQ", TraceMode.RESERVED)
        else:
            self.del_tracer(zone, "AIC_IRQ")

        assert self.p.hv_trace_irq(self.AIC_EVT_TYPE_HW, num, count, flags) > 0

    def add_tracer(self, zone, ident, mode=TraceMode.ASYNC, read=None, write=None, **kwargs):
        assert mode in (TraceMode.RESERVED, TraceMode.OFF, TraceMode.BYPASS) or read or write
        self.mmio_maps[zone, ident] = (mode, ident, read, write, kwargs)
        self.dirty_maps.set(zone)

    def del_tracer(self, zone, ident):
        del self.mmio_maps[zone, ident]
        self.dirty_maps.set(zone)

    def clear_tracers(self, ident):
        for r, v in self.mmio_maps.items():
            if ident in v:
                v.pop(ident)
                self.dirty_maps.set(r)

    def trace_device(self, path, mode=TraceMode.ASYNC, ranges=None):
        node = self.adt[path]
        for index in range(len(node.reg)):
            if ranges is not None and index not in ranges:
                continue
            addr, size = node.get_reg(index)
            self.trace_range(irange(addr, size), mode)

    def trace_range(self, zone, mode=TraceMode.ASYNC, read=True, write=True, name=None):
        if mode is True:
            mode = TraceMode.ASYNC
        if mode and mode != TraceMode.OFF:
            self.add_tracer(zone, "PrintTracer", mode,
                            self.print_tracer.event_mmio if read else None,
                            self.print_tracer.event_mmio if write else None,
                            start=zone.start,
                            name=name)
        else:
            self.del_tracer(zone, "PrintTracer")

    def pt_update(self):
        if not self.dirty_maps:
            return

        self.dirty_maps.compact()
        self.mmio_maps.compact()

        top = 0

        for zone in self.dirty_maps:
            if zone.stop <= top:
                continue
            top = max(top, zone.start)

            for mzone, maps in self.mmio_maps.overlaps(zone):
                if mzone.stop <= top:
                    continue
                if top < mzone.start:
                    self.unmap(top, mzone.start - top)
                    self.log(f"PT[{top:09x}:{mzone.start:09x}] -> *UNMAPPED*")

                top = mzone.stop
                if not maps:
                    continue
                maps = sorted(maps.values(), reverse=True)
                mode, ident, read, write, kwargs = maps[0]

                need_read = any(m[2] for m in maps)
                need_write = any(m[3] for m in maps)

                if mode == TraceMode.RESERVED:
                    self.log(f"PT[{mzone.start:09x}:{mzone.stop:09x}] -> RESERVED {ident}")
                    continue
                elif mode in (TraceMode.HOOK, TraceMode.SYNC):
                    self.map_hook_idx(mzone.start, mzone.stop - mzone.start, 0,
                                      need_read, need_write)
                    if mode == TraceMode.HOOK:
                        for m2, i2, r2, w2, k2 in maps[1:]:
                            if m2 == TraceMode.HOOK:
                                self.log(f"!! Conflict: HOOK {i2}")
                elif mode == TraceMode.WSYNC:
                    flags = self.SPTE_TRACE_READ if need_read else 0
                    self.map_hook_idx(mzone.start, mzone.stop - mzone.start, 0,
                                      False, need_write, flags=flags)
                elif mode in (TraceMode.UNBUF, TraceMode.ASYNC, TraceMode.BYPASS):
                    pa = mzone.start
                    if mode == TraceMode.UNBUF:
                        pa |= self.SPTE_TRACE_UNBUF
                    if need_read:
                        pa |= self.SPTE_TRACE_READ
                    if need_write:
                        pa |= self.SPTE_TRACE_WRITE
                    self.map_sw(mzone.start, pa, mzone.stop - mzone.start)
                elif mode == TraceMode.OFF:
                    self.map_hw(mzone.start, mzone.start, mzone.stop - mzone.start)
                    self.log(f"PT[{mzone.start:09x}:{mzone.stop:09x}] -> HW:{ident}")
                    continue

                rest = [m[1] for m in maps[1:] if m[0] != TraceMode.OFF]
                if rest:
                    rest = " (+ " + ", ".join(rest) + ")"
                else:
                    rest = ""

                self.log(f"PT[{mzone.start:09x}:{mzone.stop:09x}] -> {mode.name}.{'R' if read else ''}{'W' if read else ''} {ident}{rest}")

            if top < zone.stop:
                self.unmap(top, zone.stop - top)
                self.log(f"PT[{top:09x}:{zone.stop:09x}] -> *UNMAPPED*")

        self.u.inst(0xd50c83df) # tlbi vmalls12e1is
        self.dirty_maps.clear()

    def shellwrap(self, func, description, update=None, needs_ret=False):

        while True:
            try:
                return func()
            except Exception:
                print(f"Exception in {description}")
                traceback.print_exc()

            if not self.ctx:
                print("Running in asynchronous context. Target operations are not available.")

            def do_exit(i):
                raise shell.ExitConsole(i)

            self.shell_locals["skip"] = lambda: do_exit(1)
            self.shell_locals["cont"] = lambda: do_exit(0)
            ret = self.run_shell("Entering debug shell", "Returning to tracer")
            self.shell_locals["skip"] = self.skip
            self.shell_locals["cont"] = self.cont

            if self.ctx:
                self.cpu() # Return to the original CPU to avoid confusing things

            if ret == 1:
                if needs_ret:
                    print("Cannot skip, return value required.")
                else:
                    return

            if update:
                update()

    def run_shell(self, entry_msg="Entering shell", exit_msg="Continuing"):
        def handle_sigusr1(signal, stack):
            raise shell.ExitConsole(EXC_RET.HANDLED)

        def handle_sigusr2(signal, stack):
            raise shell.ExitConsole(EXC_RET.EXIT_GUEST)

        default_sigusr1 = signal.signal(signal.SIGUSR1, handle_sigusr1)
        try:
            default_sigusr2 = signal.signal(signal.SIGUSR2, handle_sigusr2)
            try:
                self._in_shell = True
                try:
                    if not self._gdbserver is None:
                        self._gdbserver.notify_in_shell()
                    return shell.run_shell(self.shell_locals, entry_msg, exit_msg)
                finally:
                    self._in_shell = False
            finally:
                signal.signal(signal.SIGUSR2, default_sigusr2)
        finally:
            signal.signal(signal.SIGUSR1, default_sigusr1)

    @property
    def in_shell(self):
        return self._in_shell

    def gdbserver(self, address="/tmp/.aura-unix", log=None):
        '''activate gdbserver'''
        if not self._gdbserver is None:
            raise Exception("gdbserver is already running")

        self._gdbserver = GDBServer(self, address, log)
        self._gdbserver.activate()

    def shutdown_gdbserver(self):
        '''shutdown gdbserver'''
        self._gdbserver.shutdown()
        self._gdbserver = None

    def handle_mmiotrace(self, data):
        evt = EvtMMIOTrace.parse(data)

        def do_update():
            nonlocal mode, ident, read, write, kwargs
            read = lambda *args, **kwargs: None
            write = lambda *args, **kwargs: None

            m = self.mmio_maps[evt.addr].get(ident, None)
            if not m:
                return

            mode, ident, read_, write_, kwargs = m
            read = read_ or read
            write = write_ or write

        maps = sorted(self.mmio_maps[evt.addr].values(), reverse=True)
        for mode, ident, read, write, kwargs in maps:
            if mode > TraceMode.WSYNC or (evt.flags.WRITE and mode > TraceMode.UNBUF):
                print(f"ERROR: mmiotrace event but expected {mode.name} mapping")
                continue
            if mode == TraceMode.OFF:
                continue
            if evt.flags.WRITE:
                if write:
                    self.shellwrap(lambda: write(evt, **kwargs),
                                   f"Tracer {ident}:write ({mode.name})", update=do_update)
            else:
                if read:
                    self.shellwrap(lambda: read(evt, **kwargs),
                                   f"Tracer {ident}:read ({mode.name})", update=do_update)

    def handle_vm_hook_mapped(self, ctx, data):
        maps = sorted(self.mmio_maps[data.addr].values(), reverse=True)

        if not maps:
            raise Exception(f"VM hook without a mapping at {data.addr:#x}")

        def do_update():
            nonlocal mode, ident, read, write, kwargs
            read = lambda *args, **kwargs: None
            write = lambda *args, **kwargs: None

            m = self.mmio_maps[data.addr].get(ident, None)
            if not m:
                return

            mode, ident, read_, write_, kwargs = m
            read = read_ or read
            write = write_ or write

        mode, ident, read, write, kwargs = maps[0]

        first = 0

        val = data.data

        if mode not in (TraceMode.HOOK, TraceMode.SYNC, TraceMode.WSYNC):
            raise Exception(f"VM hook with unexpected mapping at {data.addr:#x}: {maps[0][0].name}")

        if not data.flags.WRITE:
            if mode == TraceMode.HOOK and not read:
                mode = TraceMode.SYNC
                first += 1

            if mode == TraceMode.HOOK:
                val = self.shellwrap(lambda: read(data.addr, 8 << data.flags.WIDTH, **kwargs),
                                     f"Tracer {ident}:read (HOOK)", update=do_update, needs_ret=True)

                if not isinstance(val, list) and not isinstance(val, tuple):
                    val = [val]
                first += 1
            elif mode == TraceMode.SYNC:
                try:
                    val = self.u.read(data.addr, 8 << data.flags.WIDTH)
                except:
                    self.log(f"MMIO read failed: {data.addr:#x} (w={data.flags.WIDTH})")
                    raise
                if not isinstance(val, list) and not isinstance(val, tuple):
                    val = [val]
            elif mode == TraceMode.WSYNC:
                raise Exception(f"VM hook with unexpected mapping at {data.addr:#x}: {maps[0][0].name}")

            for i in range(1 << max(0, data.flags.WIDTH - 3)):
                self.p.write64(ctx.data + 16 + 8 * i, val[i])

        elif mode == TraceMode.HOOK:
            first += 1

        flags = data.flags.copy()
        flags.CPU = self.ctx.cpu_id
        width = data.flags.WIDTH

        if width > 3:
            flags.WIDTH = 3
            flags.MULTI = 1

        for i in range(1 << max(0, width - 3)):
            evt = Container(
                flags = flags,
                reserved = 0,
                pc = ctx.elr,
                addr = data.addr + 8 * i,
                data = val[i]
            )

            for mode, ident, read, write, kwargs in maps[first:]:
                if flags.WRITE:
                    if write:
                        self.shellwrap(lambda: write(evt, **kwargs),
                                       f"Tracer {ident}:write ({mode.name})", update=do_update)
                else:
                    if read:
                        self.shellwrap(lambda: read(evt, **kwargs),
                                       f"Tracer {ident}:read ({mode.name})", update=do_update)

        if data.flags.WRITE:
            mode, ident, read, write, kwargs = maps[0]

            if data.flags.WIDTH <= 3:
                wval = val[0]
            else:
                wval = val

            if mode == TraceMode.HOOK and not write:
                mode = TraceMode.SYNC

            if mode == TraceMode.HOOK:
                self.shellwrap(lambda: write(data.addr, wval, 8 << data.flags.WIDTH, **kwargs),
                            f"Tracer {ident}:write (HOOK)", update=do_update)
            elif mode in (TraceMode.SYNC, TraceMode.WSYNC):
                try:
                    self.u.write(data.addr, wval, 8 << data.flags.WIDTH)
                except:
                    if data.flags.WIDTH > 3:
                        wval = wval[0]
                    self.log(f"MMIO write failed: {data.addr:#x} = {wval} (w={data.flags.WIDTH})")
                    raise

        return True

    def handle_vm_hook(self, ctx):
        data = self.iface.readstruct(ctx.data, VMProxyHookData)

        if data.id == 0:
            return self.handle_vm_hook_mapped(ctx, data)

        rfunc, wfunc, base, kwargs = self.vm_hooks[data.id]

        d = data.data
        if data.flags.WIDTH < 3:
            d = d[0]

        if data.flags.WRITE:
            wfunc(base, data.addr - base, d, 8 << data.flags.WIDTH, **kwargs)
        else:
            val = rfunc(base, data.addr - base, 8 << data.flags.WIDTH, **kwargs)
            if not isinstance(val, list) and not isinstance(val, tuple):
                val = [val]
            for i in range(1 << max(0, data.flags.WIDTH - 3)):
                self.p.write64(ctx.data + 16 + 8 * i, val[i])

        return True

    def handle_irqtrace(self, data):
        evt = EvtIRQTrace.parse(data)

        if evt.type == self.AIC_EVT_TYPE_HW and evt.flags & self.IRQTRACE_IRQ:
            dev = self.interrupt_map[int(evt.num)]
            print(f"IRQ: {dev}: {evt.num}")

    def addr(self, addr):
        unslid_addr = addr + self.sym_offset
        if self.xnu_mode and (addr < self.tba.virt_base or unslid_addr < self.macho.vmin):
            return f"0x{addr:x}"

        saddr, name = self.sym(addr)

        if name is None:
            return f"0x{addr:x} (0x{unslid_addr:x})"

        return f"0x{addr:x} ({name}+0x{unslid_addr - saddr:x})"

    def resolve_symbol(self, name):
        return self.symbol_dict[name] - self.sym_offset

    def sym(self, addr):
        unslid_addr = addr + self.sym_offset

        if self.xnu_mode and (addr < self.tba.virt_base or unslid_addr < self.macho.vmin):
            return None, None

        idx = bisect.bisect_left(self.symbols, (unslid_addr + 1, "")) - 1
        if idx < 0 or idx >= len(self.symbols):
            return None, None

        return self.symbols[idx]

    def get_sym(self, addr):
        a, name = self.sym(addr)
        if addr == a:
            return name
        else:
            return None

    def handle_msr(self, ctx, iss=None):
        if iss is None:
            iss = ctx.esr.ISS
        iss = ESR_ISS_MSR(iss)
        enc = iss.Op0, iss.Op1, iss.CRn, iss.CRm, iss.Op2

        name = sysreg_name(enc)

        skip = set()
        shadow = {
            #SPRR_CONFIG_EL1,
            #SPRR_PERM_EL0,
            #SPRR_PERM_EL1,
            VMSA_LOCK_EL1,
            #SPRR_UNK1_EL1,
            #SPRR_UNK2_EL1,
        }
        ro = {
            ACC_CFG_EL1,
            ACC_OVRD_EL1,
        }
        xlate = {
            DC_CIVAC,
        }
        for i in range(len(self._bps)):
            shadow.add(DBGBCRn_EL1(i))
            shadow.add(DBGBVRn_EL1(i))
        for i in range(len(self._wps)):
            shadow.add(DBGWCRn_EL1(i))
            shadow.add(DBGWVRn_EL1(i))

        value = 0
        if enc == CYC_OVRD_EL1 and iss.DIR == MSR_DIR.WRITE:
            if iss.Rt != 31:
                value = ctx.regs[iss.Rt]
            self.log(f"Skip: msr {name}, x{iss.Rt} = {value:x}")
            if value & 1:
                self.log("Guest is shutting down CPU")
                self.p.hv_exit_cpu()
                del self.started_cpus[self.ctx.cpu_id]
        elif enc in shadow:
            if iss.DIR == MSR_DIR.READ:
                value = self.sysreg[self.ctx.cpu_id].setdefault(enc, 0)
                self.log(f"Shadow: mrs x{iss.Rt}, {name} = {value:x}")
                if iss.Rt != 31:
                    ctx.regs[iss.Rt] = value
            else:
                if iss.Rt != 31:
                    value = ctx.regs[iss.Rt]
                self.log(f"Shadow: msr {name}, x{iss.Rt} = {value:x}")
                self.sysreg[self.ctx.cpu_id][enc] = value
        elif enc in skip or (enc in ro and iss.DIR == MSR_DIR.WRITE):
            if iss.DIR == MSR_DIR.READ:
                self.log(f"Skip: mrs x{iss.Rt}, {name} = 0")
                if iss.Rt != 31:
                    ctx.regs[iss.Rt] = 0
            else:
                if iss.Rt != 31:
                    value = ctx.regs[iss.Rt]
                self.log(f"Skip: msr {name}, x{iss.Rt} = {value:x}")
        else:
            if iss.DIR == MSR_DIR.READ:
                enc2 = self.MSR_REDIRECTS.get(enc, enc)
                value = self.u.mrs(enc2)
                self.log(f"Pass: mrs x{iss.Rt}, {name} = {value:x} ({sysreg_name(enc2)})")
                if iss.Rt != 31:
                    ctx.regs[iss.Rt] = value
            else:
                if iss.Rt != 31:
                    value = ctx.regs[iss.Rt]
                enc2 = self.MSR_REDIRECTS.get(enc, enc)
                sys.stdout.flush()
                if enc in xlate:
                    value = self.p.hv_translate(value, True, False)
                call=None
                if self.u.cpu_features.apple_sysregs_unlocked:
                    call=self.p.gl2_call
                self.u.msr(enc2, value, call=call)
                self.log(f"Pass: msr {name}, x{iss.Rt} = {value:x} (OK) ({sysreg_name(enc2)})")

        ctx.elr += 4

        if self.hook_exceptions:
            self.patch_exception_handling()

        return True

    def handle_impdef(self, ctx):
        if ctx.esr.ISS == 0x20:
            return self.handle_msr(ctx, ctx.afsr1)

        code = struct.unpack("<I", self.iface.readmem(ctx.elr_phys, 4))
        c = ARMAsm(".inst " + ",".join(str(i) for i in code), ctx.elr_phys)
        insn = "; ".join(c.disassemble())

        self.log(f"IMPDEF exception on: {insn}")

        return False

    def handle_hvc(self, ctx):
        idx = ctx.esr.ISS
        if idx == 0:
            return False

        vector, target = self.vectors[idx]
        if target is None:
            self.log(f"EL1: Exception #{vector} with no target")
            target = 0
            ok = False
        else:
            ctx.elr = target
            ctx.elr_phys = self.p.hv_translate(target, False, False)
            ok = True

        if (vector & 3) == EXC.SYNC:
            spsr = SPSR(self.u.mrs(SPSR_EL12))
            esr = ESR(self.u.mrs(ESR_EL12))
            elr = self.u.mrs(ELR_EL12)
            elr_phys = self.p.hv_translate(elr, False, False)
            sp_el1 = self.u.mrs(SP_EL1)
            sp_el0 = self.u.mrs(SP_EL0)
            far = None
            if esr.EC == ESR_EC.DABORT or esr.EC == ESR_EC.IABORT:
                far = self.u.mrs(FAR_EL12)
                if self.sym(elr)[1] != "com.apple.kernel:_panic_trap_to_debugger":
                    self.log("Page fault")
                    return ok

            self.log(f"EL1: Exception #{vector} ({esr.EC!s}) to {self.addr(target)} from {spsr.M.name}")
            self.log(f"     ELR={self.addr(elr)} (0x{elr_phys:x})")
            self.log(f"     SP_EL1=0x{sp_el1:x} SP_EL0=0x{sp_el0:x}")
            if far is not None:
                self.log(f"     FAR={self.addr(far)}")
            if elr_phys:
                self.u.disassemble_at(elr_phys - 4 * 4, 9 * 4, elr - 4 * 4, elr, sym=self.get_sym)
            if self.sym(elr)[1] == "com.apple.kernel:_panic_trap_to_debugger":
                self.log("Panic! Trying to decode panic...")
                try:
                    self.decode_panic_call()
                except:
                    self.log("Error decoding panic.")
                try:
                    self.bt()
                except:
                    pass
                return False
            if esr.EC == ESR_EC.UNKNOWN:
                instr = self.p.read32(elr_phys)
                if instr == 0xe7ffdeff:
                    self.log("Debugger break! Trying to decode panic...")
                    try:
                        self.decode_dbg_panic()
                    except:
                        self.log("Error decoding panic.")
                    try:
                        self.bt()
                    except:
                        pass
                    return False
                return False
        else:
            elr = self.u.mrs(ELR_EL12)
            self.log(f"Guest: {str(EXC(vector & 3))} at {self.addr(elr)}")

        return ok

    def handle_step(self, ctx):
        # not sure why MDSCR_EL1.SS needs to be disabled here but otherwise
        # if also SPSR.SS=0 no instruction will be executed after eret
        # and instead a debug exception is generated again
        self.u.msr(MDSCR_EL1, MDSCR(MDE=1).value)

        # enable all breakpoints again
        for i, vaddr in enumerate(self._bps):
            if vaddr is None:
                continue
            self.u.msr(DBGBCRn_EL1(i), DBGBCR(E=1, PMC=0b11, BAS=0xf).value)

        # enable all watchpoints again
        for i, wpc in enumerate(self._wpcs):
            self.u.msr(DBGWCRn_EL1(i), wpc)

        return True

    def handle_break(self, ctx):
        # disable all breakpoints so that we don't get stuck
        for i in range(5):
            self.u.msr(DBGBCRn_EL1(i), 0)

        # we'll need to single step to enable these breakpoints again
        self.u.msr(MDSCR_EL1, MDSCR(SS=1, MDE=1).value)
        self.ctx.spsr.SS = 1

        if ctx.elr in self._bp_hooks:
            if self._bp_hooks[ctx.elr](ctx):
                return True

    def handle_watch(self, ctx):
        # disable all watchpoints so that we don't get stuck
        for i in range(len(self._wps)):
            self.u.msr(DBGWCRn_EL1(i), 0)

        # we'll need to single step to enable these watchpoints again
        self.u.msr(MDSCR_EL1, MDSCR(SS=1, MDE=1).value)
        self.ctx.spsr.SS = 1

    def add_hvcall(self, callid, handler):
        self.hvcall_handlers[callid] = handler

    def handle_brk(self, ctx):
        iss = ctx.esr.ISS
        if iss != 0x4242:
            return self._lower()

        # HV call from EL0/1
        callid = ctx.regs[0]
        handler = self.hvcall_handlers.get(callid, None)
        if handler is None:
            self.log(f"Undefined HV call #{callid}")
            return False

        ok = handler(ctx)
        if ok:
            ctx.elr += 4
        return ok

    def handle_dabort(self, ctx):
        insn = self.p.read32(ctx.elr_phys)
        far_phys = self.p.hv_translate(ctx.far, True, False)

        if insn & 0x3b200c00 == 0x38200000:
            page = far_phys & ~0x3fff

            before = self.p.read32(far_phys)
            self.map_hw(page, page, 0x4000)
            r0b = self.ctx.regs[0]
            self.log(f"-ELR={self.ctx.elr:#x} LR={self.ctx.regs[30]:#x}")
            self.step()
            self.log(f"+ELR={self.ctx.elr:#x}")
            r0a = self.ctx.regs[0]
            self.dirty_maps.set(irange(page, 0x4000))
            self.pt_update()
            after = self.p.read32(far_phys)
            self.log(f"Unhandled atomic: @{far_phys:#x} {before:#x} -> {after:#x} | r0={r0b:#x} -> {r0a:#x}")
            return True

        if insn & 0x3f000000 == 0x08000000:
            page = far_phys & ~0x3fff
            before = self.p.read32(far_phys)
            self.map_hw(page, page, 0x4000)
            r0b = self.ctx.regs[0]
            self.log(f"-ELR={self.ctx.elr:#x} LR={self.ctx.regs[30]:#x}")
            self.step()
            self.log(f"+ELR={self.ctx.elr:#x}")
            r0a = self.ctx.regs[0]
            self.dirty_maps.set(irange(page, 0x4000))
            self.pt_update()
            after = self.p.read32(far_phys)
            self.log(f"Unhandled exclusive: @{far_phys:#x} {before:#x} -> {after:#x} | r0={r0b:#x} -> {r0a:#x}")
            return True

    def handle_sync(self, ctx):
        if ctx.esr.EC == ESR_EC.MSR:
            return self.handle_msr(ctx)

        if ctx.esr.EC == ESR_EC.IMPDEF:
            return self.handle_impdef(ctx)

        if ctx.esr.EC == ESR_EC.HVC:
            return self.handle_hvc(ctx)

        if ctx.esr.EC == ESR_EC.SSTEP_LOWER:
            return self.handle_step(ctx)

        if ctx.esr.EC == ESR_EC.BKPT_LOWER:
            return self.handle_break(ctx)

        if ctx.esr.EC == ESR_EC.WATCH_LOWER:
            return self.handle_watch(ctx)

        if ctx.esr.EC == ESR_EC.BRK:
            return self.handle_brk(ctx)

        if ctx.esr.EC == ESR_EC.DABORT_LOWER:
            return self.handle_dabort(ctx)

    def _load_context(self):
        self._info_data = self.iface.readmem(self.exc_info, ExcInfo.sizeof())
        self.ctx = ExcInfo.parse(self._info_data)
        return self.ctx

    def _commit_context(self):
        new_info = ExcInfo.build(self.ctx)
        if new_info != self._info_data:
            self.iface.writemem(self.exc_info, new_info)
            self._info_data = new_info

    WINDOWS_SERROR_CONTINUE_MAX = 8
    # After EXC_RET.EXIT_GUEST the carrier joins the CPUs, tears USB down and closes the disks
    # (the NVMe close waits at most 12 s for the controller lock, then a 10 s flush and the
    # shutdown), printing as it goes.  This long with no byte from it means it is stuck
    # (2026-11-17, carrier 353b3cf5: 13 min after a forwarded guest SError, until ^C).  Then
    # the launcher sends the break ^C sends, at most WINDOWS_EXIT_BREAKS times, and gives up.
    WINDOWS_EXIT_QUIET_S = 60
    WINDOWS_EXIT_BREAKS = 2
    WINDOWS_FATAL_LINES_MAX = 600

    def handle_exception(self, reason, code, info):
        if self.windows:
            if self._windows_serror_continue(reason, code, info):
                return
            self._abort_windows_guest(reason, code, info)
            return
        self.exc_info = info
        self.exc_reason = reason
        if reason in (START.EXCEPTION_LOWER, START.EXCEPTION):
            code = EXC(code)
        elif reason == START.HV:
            code = HV_EVENT(code)
        self.exc_code = code
        self.is_fault = reason == START.EXCEPTION_LOWER and code in (EXC.SYNC, EXC.SERROR)

        # Nested context switch is handled by the caller
        if self.switching_context:
            self.switching_context = False
            return

        self._in_handler = True

        ctx = self._load_context()
        self.exc_orig_cpu = self.ctx.cpu_id

        handled = False
        user_interrupt = False

        try:
            if reason == START.EXCEPTION_LOWER:
                if code == EXC.SYNC:
                    handled = self.handle_sync(ctx)
                elif code == EXC.FIQ:
                    self.u.msr(CNTV_CTL_EL0, 0)
                    self.u.print_context(ctx, False, sym=self.get_sym)
                    handled = True
            elif reason == START.HV:
                code = HV_EVENT(code)
                if code == HV_EVENT.HOOK_VM:
                    handled = self.handle_vm_hook(ctx)
                elif code == HV_EVENT.USER_INTERRUPT:
                    handled = True
                    user_interrupt = True
        except Exception as e:
            self.log(f"Python exception while handling guest exception:")
            traceback.print_exc()

        if handled:
            ret = EXC_RET.HANDLED
            if self._sigint_pending:
                self.update_pac_mask()
                self.log("User interrupt")
        else:
            self.log(f"Guest exception: {reason.name}/{code.name}")
            self.update_pac_mask()
            self.u.print_context(ctx, self.is_fault, sym=self.get_sym)

        if self._sigint_pending or not handled or user_interrupt:
            self._sigint_pending = False

            signal.signal(signal.SIGINT, self.default_sigint)
            ret = self.run_shell("Entering hypervisor shell", "Returning from exception")
            signal.signal(signal.SIGINT, self._handle_sigint)

            if ret is None:
                ret = EXC_RET.HANDLED

        self.pt_update()

        self._commit_context()
        self.ctx = None
        self.exc_orig_cpu = None
        self.p.exit(ret)

        self._in_handler = False
        if self._sigint_pending:
            self._handle_sigint()

    def handle_bark(self, reason, code, info):
        if self.windows:
            self._abort_windows_guest(reason, code, info)
            return
        self._in_handler = True
        self._sigint_pending = False

        signal.signal(signal.SIGINT, self.default_sigint)
        ret = self.run_shell("Entering panic shell", "Exiting")
        signal.signal(signal.SIGINT, self._handle_sigint)

        self.p.exit(0)

    def _abort_windows_guest(self, reason, code, info):
        event = {"reason": int(reason), "code": int(code), "info": hex(info)}
        if self.windows_abort_reason is None:
            self.windows_abort_reason = event
        # Bounded from here: the frame read below and the EXIT are the first requests the
        # carrier may leave unanswered.
        self._windows_bound_exit_wait()
        self.log(f"Windows guest forwarded an exception to Python: {event}")
        if info and reason in (START.EXCEPTION_LOWER, START.EXCEPTION):
            self._log_windows_exc_info(info)
        self.p.exit(EXC_RET.EXIT_GUEST)

    def _windows_bound_exit_wait(self):
        """From the EXIT_GUEST on, the carrier owes the reply to hv_start (and to this exit);
        a finite link timeout turns its silence into UartTimeout, which start() answers
        (_windows_wait_guest_exit) instead of waiting forever with the timeout None."""
        dev = getattr(self.iface, "dev", None)
        if dev is not None:
            dev.timeout = self.WINDOWS_EXIT_QUIET_S

    def _windows_hv_start(self):
        try:
            return self.p.hv_start(self.entry, self.guest_base + self.bootargs_off)
        except (UartError, ProxyReplyError) as exc:
            if self.windows_abort_reason is None:
                raise
            stale = None if isinstance(exc, UartTimeout) else exc
        except OSError as exc:
            # pyserial's SerialException: the USB link went away, e.g. with a carrier reset
            # (flush_and_reboot after the NVMe close, a watchdog bark).
            if self.windows_abort_reason is None:
                raise
            raise WindowsGuestExitTimeout(
                f"the link to the carrier failed after the guest exit request: {exc!r}")
        return self._windows_wait_guest_exit(stale)

    def _windows_wait_guest_exit(self, stale=None):
        """The carrier went silent after the host asked it to exit the guest.  Send the break
        ^C sends ('!', the proxy's user interrupt; it ended the 2026-11-17 hang) and go on
        waiting for hv_start's reply; a late reply to the EXIT itself is dropped.  A carrier
        still silent after WINDOWS_EXIT_BREAKS breaks raises WindowsGuestExitTimeout: the
        launcher then reports the disk as unknown instead of hanging."""
        n = 0
        timed_out = stale is None
        if stale is not None:
            self.log(f"Windows guest exit: dropped a stale reply ({stale})")
        while True:
            if timed_out:
                if n == self.WINDOWS_EXIT_BREAKS:
                    break
                n += 1
                self.windows_exit_breaks = n
                self.log(f"Windows guest exit: no output from the carrier for "
                         f"{self.WINDOWS_EXIT_QUIET_S} s after the host asked it to exit the "
                         f"guest; sending the proxy break ('!', as ^C does) "
                         f"{n}/{self.WINDOWS_EXIT_BREAKS}")
            try:
                if timed_out:
                    self.iface.dev.write(b"!")
                return self.p.resume_reply(self.p.P_HV_START, skip=(self.p.P_EXIT,))
            except UartTimeout:
                timed_out = True
            except (UartError, ProxyReplyError) as exc:
                # A late answer to a request whose wait timed out (the frame read): dropped.
                self.log(f"Windows guest exit: dropped a stale reply ({exc})")
                timed_out = False
            except OSError as exc:
                raise WindowsGuestExitTimeout(
                    f"the link to the carrier failed while waiting for the guest exit: "
                    f"{exc!r}")
        raise WindowsGuestExitTimeout(
            f"the carrier did not finish the guest exit: silent for "
            f"{self.WINDOWS_EXIT_QUIET_S} s after the exit request and after each of "
            f"{self.WINDOWS_EXIT_BREAKS} breaks (abort reason {self.windows_abort_reason})")

    def _windows_tty_line(self, line):
        """iface.tty_line_hook during a Windows hv.start(): keep the carrier's fatal report."""
        text = line.decode("utf-8", "replace").rstrip("\r")
        at = text.find("HV: fatal:")
        if at >= 0 and len(self.windows_fatal_lines) < self.WINDOWS_FATAL_LINES_MAX:
            self.windows_fatal_lines.append(text[at:])
        elif ("AHCI NVMe:" in text and ("CLEAN" in text or "FAILED" in text)) or \
                "NVMe shutdown not confirmed" in text:
            self.windows_nvme_console = text.split("] ", 1)[-1]

    def windows_fatal_summary(self):
        """The lines of the carrier's fatal report that say what happened: the SError line,
        the verdict, the NVMe/AHCI activity record and the attribution's conclusion and
        CANDIDATEs.  Empty when the carrier printed no fatal report this session."""
        keys = ("guest SError on cpu", "SError vs previous exit", "AHCI NVMe",
                "attribution: CANDIDATE", "candidate(s) reach", "no guest address near",
                "the host decides", "not contained")
        return [l for l in self.windows_fatal_lines if any(k in l for k in keys)]

    def _windows_serror_continue(self, reason, code, info):
        """--windows-serror continue: a guest SError (the carrier has already printed its
        report) is logged with its frame and the guest resumed where it was taken.  The SError
        is consumed by being taken; what the failed access did is unknown, so this is for
        collecting more reports, not for a usable session.  Bounded: after
        WINDOWS_SERROR_CONTINUE_MAX the next one aborts as usual.  Any other exception aborts."""
        if (self.windows_serror != "continue" or int(reason) != int(START.EXCEPTION_LOWER)
                or int(code) != int(EXC.SERROR)):
            return False
        if self.windows_serrors_continued >= self.WINDOWS_SERROR_CONTINUE_MAX:
            self.log(f"Guest SError: {self.windows_serrors_continued} already continued this "
                     f"session (limit {self.WINDOWS_SERROR_CONTINUE_MAX}); aborting")
            return False
        self.windows_serrors_continued += 1
        self.log(f"Guest SError {self.windows_serrors_continued}/"
                 f"{self.WINDOWS_SERROR_CONTINUE_MAX} at {info:#x}: --windows-serror continue, "
                 f"resuming the guest")
        self._log_windows_exc_info(info)
        self.p.exit(EXC_RET.HANDLED)
        return True

    def _log_windows_exc_info(self, info):
        """For a guest exception, `info` is the carrier's struct exc_info on the trapping CPU's
        EL2 stack (proxy.ExcInfo).  i0 session 2 ended on a guest SError with only the pointer
        printed; this reads the frame before the guest is exited.  Best effort: a failed read
        is logged and the exit goes ahead."""
        try:
            ctx = ExcInfo.parse(self.iface.readmem(info, ExcInfo.sizeof()))
            esr = int(ctx.esr.value) if hasattr(ctx.esr, "value") else int(ctx.esr)
            spsr = int(ctx.spsr.value) if hasattr(ctx.spsr, "value") else int(ctx.spsr)
            ec = (esr >> 26) & 0x3f
            iss = esr & 0x1ffffff
            sysreg = ""
            if ec == 0x18:
                op0 = (iss >> 20) & 3
                op2 = (iss >> 17) & 7
                op1 = (iss >> 14) & 7
                crn = (iss >> 10) & 0xf
                rt = (iss >> 5) & 0x1f
                crm = (iss >> 1) & 0xf
                rw = iss & 1
                sysreg = f" ({'MRS' if rw else 'MSR'} S{op0}_{op1}_C{crn}_C{crm}_{op2} x{rt})"
            self.log(f"Guest exception context: cpu {ctx.cpu_id} MPIDR {ctx.mpidr:#x} "
                     f"ESR_EL2 {esr:#x} (EC {ec:#x} ISS {iss:#x}){sysreg} "
                     f"ELR {ctx.elr:#x} (PA {ctx.elr_phys:#x}) SPSR {spsr:#x} (M {spsr & 0xf:#x}) "
                     f"FAR {ctx.far:#x} (PA {ctx.far_phys:#x}) AFSR1 {ctx.afsr1:#x} "
                     f"SP_EL0 {ctx.sp[0]:#x} SP_EL1 {ctx.sp[1]:#x}")
            for i in range(0, 31, 4):
                regs = " ".join(f"{ctx.regs[j]:016x}" for j in range(i, min(i + 4, 31)))
                self.log(f"Guest exception context: x{i}-x{min(i + 3, 30)}: {regs}")
            if ctx.elr_phys:
                base = (ctx.elr_phys & ~3) - 8
                words = struct.unpack("<5I", self.iface.readmem(base, 20))
                text = " ".join(("[%08x]" if base + 4 * i == ctx.elr_phys else "%08x") % w
                                for i, w in enumerate(words))
                self.log(f"Guest exception context: code at PA {base:#x}: {text}")
        except Exception as e:
            self.log(f"Guest exception context: could not read the frame at {info:#x}: {e!r}")

    def attach_virtio(self, dev, base=None, irq=None, verbose=False):
        if base is None:
            base = alloc_mmio_base(self.adt, 0x1000)
        if irq is None:
            irq = alloc_aic_irq(self.adt)

        data = dev.config_data
        data_base = self.u.heap.malloc(len(data))
        self.iface.writemem(data_base, data)

        config = VirtioConfig.build({
            "irq": irq,
            "devid": dev.devid,
            "feats": dev.feats,
            "num_qus": dev.num_qus,
            "data": data_base,
            "data_len": len(data),
            "verbose": verbose,
        })

        config_base = self.u.heap.malloc(len(config))
        self.iface.writemem(config_base, config)

        name = None
        for i in range(16):
            n = "/arm-io/virtio%d" % i
            if n not in self.adt:
                name = n
                break
        if name is None:
            raise ValueError("Too many virtios in ADT")

        print(f"Adding {n} @ 0x{base:x}, irq {irq}")

        node = self.adt.create_node(name)
        node.reg = [Container(addr=node.to_bus_addr(base), size=0x1000)]
        node.interrupt_parent = getattr(self.adt["/arm-io/aic"], "AAPL,phandle")
        node.interrupts = (irq,)
        node.compatible = ["virtio,mmio"]

        self.p.hv_map_virtio(base, config_base)
        self.add_tracer(irange(base, 0x1000), "VIRTIO", TraceMode.RESERVED)

        dev.base = base
        dev.hv = self
        self.virtio_devs[base] = dev

    def handle_virtio(self, reason, code, info):
        ctx = self.iface.readstruct(info, ExcInfo)
        self.virtio_ctx = info = self.iface.readstruct(ctx.data, VirtioExcInfo)

        try:
            handled = self.virtio_devs[info.devbase].handle_exc(info)
        except:
            self.log(f"Python exception from within virtio handler")
            traceback.print_exc()
            handled = False

        if not handled:
            signal.signal(signal.SIGINT, self.default_sigint)
            self.run_shell("Entering hypervisor shell", "Returning")
            signal.signal(signal.SIGINT, self._handle_sigint)

        self.p.exit(EXC_RET.HANDLED)

    # ------------------------------------------------------------------
    # HvXfer bulk host<->guest channel (src/hv/windows/hv_xfer.c, .xfer)
    # ------------------------------------------------------------------

    def _xfer_dram(self):
        """DRAM as hv_xfer.c sees it: ram_base is boot_args phys_base rounded
        down to 4 GiB, and mem_size_actual is all of physical memory."""
        ram_base = self.u.ba.phys_base & ~0xffffffff
        return ram_base, ram_base + self.u.ba.mem_size_actual

    def xfer_doorbell_conflicts(self, base):
        """Reasons `base` cannot host the doorbell (empty list = usable).

        The /arm-io "HW" passthrough is the one mapping the doorbell may sit
        inside: its RESERVED tracer outranks it, exactly as the vUART's does.
        Anything else -- DRAM, an ADT register range, another tracer or hook --
        is a conflict. hv_map_xfer() separately refuses IPAs that already have
        a stage-2 entry, which also covers hooks only the C side knows about.
        """
        from ..windows import doorbell_conflicts
        from .xfer import HV_XFER_REGS_SIZE
        zone = irange(base, HV_XFER_REGS_SIZE)
        devices = [(name, r.start, r.stop)
                   for _, values in self.adt.build_addr_lookup().overlaps(zone)
                   for name, r in values]
        hooks = [(ident, mzone.start, mzone.stop)
                 for mzone, maps in self.mmio_maps.overlaps(zone)
                 for ident, entry in maps.items()
                 if not (ident == "HW" and entry[0] == TraceMode.OFF)]
        return doorbell_conflicts(base, dram=self._xfer_dram(), devices=devices, hooks=hooks)

    def xfer_pick_doorbell(self):
        """First conflict-free 16 KiB page in an unclaimed /arm-io gap."""
        from .xfer import HV_XFER_REGS_SIZE
        lookup = self.adt.build_addr_lookup()
        for zone, devs in lookup.populate(usable_mmio_range(self.adt)):
            if devs:
                continue
            base = align_up(zone.start, HV_XFER_REGS_SIZE)
            for _ in range(64):
                if base + HV_XFER_REGS_SIZE > zone.stop:
                    break
                if not self.xfer_doorbell_conflicts(base):
                    return base
                base += HV_XFER_REGS_SIZE
        return None

    def attach_xfer(self, base, size, engine, compress=True):
        """Map the HvXfer channel: a hooked doorbell page plus an Aura window.

        Must run before start(): the RESERVED tracers added here are what keep
        pt_update() from replacing the doorbell hook with the /arm-io HW
        passthrough and from unmapping the window. The window comes from the
        proxy heap, which lies below the guest's RAM and is absent from its
        memory map; hv_map_xfer() maps it identity, HW. Raises on any refusal,
        leaving nothing mapped.
        """
        from ..windows import XFER
        from .xfer import HV_XFER_MAX_WINDOW, HV_XFER_PAGE_SIZE, HV_XFER_REGS_SIZE, ProxyTransport
        if not self.windows:
            raise ValueError("HvXfer is implemented only by the Windows personality")
        if self.xfer_info is not None:
            raise RuntimeError("an HvXfer channel is already attached")
        if not isinstance(size, int) or not (0 < size <= HV_XFER_MAX_WINDOW) or size % HV_XFER_PAGE_SIZE:
            raise ValueError(f"xfer window size {size!r} must be a 16 KiB multiple up to 64 MiB")
        if not self.p.hv_windows_capabilities() & XFER:
            raise RuntimeError("resident lacks the HvXfer capability")
        if base == "auto":
            base = self.xfer_pick_doorbell()
            if base is None:
                raise RuntimeError("no conflict-free /arm-io gap for the HvXfer doorbell")
        conflicts = self.xfer_doorbell_conflicts(base)
        if conflicts:
            raise ValueError("HvXfer doorbell refused: " + "; ".join(conflicts))

        win = self.u.heap.memalign(HV_XFER_PAGE_SIZE, size)
        rc = self.p.hv_map_xfer(base, win, size)
        if rc != 0:
            self.u.heap.free(win)
            raise RuntimeError(f"resident refused hv_map_xfer({base:#x}, {win:#x}, {size:#x}): {rc}")

        # RESERVED, not a tracer: the EL2 hook owns every doorbell access and
        # the window keeps the HW mapping hv_map_xfer() just made.
        self.add_tracer(irange(base, HV_XFER_REGS_SIZE), "HVXFER", TraceMode.RESERVED)
        self.add_tracer(irange(win, size), "HVXFER-WIN", TraceMode.RESERVED)

        self.xfer_dev = engine
        self.xfer_transport = ProxyTransport(self.iface, self.p, self.u.heap, compress=compress)
        self.xfer_info = {"doorbell": base, "window": win, "window_bytes": size,
                          "compress": bool(compress)}
        print(f"HvXfer: doorbell {base:#x} (pass this to IOCTL_APPLE_HVXFER_ATTACH), "
              f"Aura window {win:#x}+{size:#x} ({size >> 10} KiB)", flush=True)
        return dict(self.xfer_info)

    def handle_xfer(self, reason, code, info):
        """One HV_XFER event per doorbell command (the handle_virtio pattern).

        The guest vCPU -- and, with time stealing, every other vCPU -- is held
        in EL2 until this returns. Every path writes an explicit status back;
        EL2 poisons it with NODEV, so a missing engine reads as a refusal.
        """
        from .xfer import ST_NODEV, XferExcInfo
        ctx = self.iface.readstruct(info, ExcInfo)
        xinfo = self.iface.readstruct(ctx.data, XferExcInfo)

        if self.xfer_dev is None:
            status, result, file_size = ST_NODEV, 0, 0
        else:
            status, result, file_size = self.xfer_dev.dispatch_ex(
                self.xfer_transport, xinfo.cmd, xinfo.tag, xinfo.off, xinfo.length,
                xinfo.win_phys, xinfo.win_size, xinfo.name_phys, xinfo.foff)

        xinfo.status = status
        xinfo.result = result
        xinfo.file_size = file_size
        self.iface.writemem(ctx.data, XferExcInfo.build(xinfo))
        self.p.exit(EXC_RET.HANDLED)

    def skip(self):
        self.ctx.elr += 4
        self.cont()

    def cont(self):
        os.kill(os.getpid(), signal.SIGUSR1)

    def _lower(self):
        if not self.is_fault:
            print("Cannot lower non-fault exception")
            return False

        self.u.msr(ELR_EL12, self.ctx.elr)
        self.u.msr(SPSR_EL12, self.ctx.spsr.value)
        self.u.msr(ESR_EL12, self.ctx.esr.value)
        self.u.msr(FAR_EL12, self.ctx.far)

        exc_off = 0x80 * self.exc_code

        if self.ctx.spsr.M == SPSR_M.EL0t:
            exc_off += 0x400
        elif self.ctx.spsr.M == SPSR_M.EL1t:
            pass
        elif self.ctx.spsr.M == SPSR_M.EL1h:
            exc_off += 0x200
        else:
            print(f"Unknown exception level {self.ctx.spsr.M}")
            return False

        self.ctx.spsr.M = SPSR_M.EL1h
        self.ctx.spsr.D = 1
        self.ctx.spsr.A = 1
        self.ctx.spsr.I = 1
        self.ctx.spsr.F = 1
        self.ctx.elr = self.u.mrs(VBAR_EL12) + exc_off

        return True

    def lower(self, step=False):
        self.cpu() # Return to exception CPU

        if not self._lower():
            return
        elif step:
            self.step()
        else:
            self.cont()

    def step(self):
        self.u.msr(MDSCR_EL1, MDSCR(SS=1, MDE=1).value)
        self.ctx.spsr.SS = 1
        self.p.hv_pin_cpu(self.ctx.cpu_id)
        self._switch_context()
        self.p.hv_pin_cpu(0xffffffffffffffff)

    def _switch_context(self, exit=EXC_RET.HANDLED):
        # Flush current CPU context out to HV
        self._commit_context()
        self.exc_info = None
        self.ctx = None

        self.switching_context = True
        # Exit out of the proxy
        self.p.exit(exit)
        # Wait for next proxy entry
        self.iface.wait_and_handle_boot()
        if self.switching_context:
            raise Exception(f"Failed to switch context")

        # Fetch new context
        self._load_context()

    def cpu(self, cpu=None):
        if cpu is None:
            cpu = self.exc_orig_cpu
        if cpu == self.ctx.cpu_id:
            return

        if not self.p.hv_switch_cpu(cpu):
            raise ValueError(f"Invalid or inactive CPU #{cpu}")

        self._switch_context()
        if self.ctx.cpu_id != cpu:
            raise Exception(f"Switching to CPU #{cpu} but ended on #{self.ctx.cpu_id}")

    def add_hw_bp(self, vaddr, hook=None):
        if None not in self._bps:
            raise ValueError("Cannot add more HW breakpoints")

        i = self._bps.index(None)
        cpu_id = self.ctx.cpu_id
        try:
            for cpu in self.cpus():
                self.u.msr(DBGBCRn_EL1(i), DBGBCR(E=1, PMC=0b11, BAS=0xf).value)
                self.u.msr(DBGBVRn_EL1(i), vaddr)
        finally:
            self.cpu(cpu_id)
        self._bps[i] = vaddr
        if hook is not None:
            self._bp_hooks[vaddr] = hook

    def remove_hw_bp(self, vaddr):
        idx = self._bps.index(vaddr)
        self._bps[idx] = None
        cpu_id = self.ctx.cpu_id
        try:
            for cpu in self.cpus():
                self.u.msr(DBGBCRn_EL1(idx), 0)
                self.u.msr(DBGBVRn_EL1(idx), 0)
        finally:
            self.cpu(cpu_id)
        if vaddr in self._bp_hooks:
            del self._bp_hooks[vaddr]

    def add_sym_bp(self, name, hook=None):
        return self.add_hw_bp(self.resolve_symbol(name), hook=hook)

    def remove_sym_bp(self, name):
        return self.remove_hw_bp(self.resolve_symbol(name))

    def clear_hw_bps(self):
        for vaddr in self._bps:
            self.remove_hw_bp(vaddr)

    def add_hw_wp(self, vaddr, bas, lsc):
        for i, i_vaddr in enumerate(self._wps):
            if i_vaddr is None:
                self._wps[i] = vaddr
                self._wpcs[i] = DBGWCR(E=1, PAC=0b11, BAS=bas, LSC=lsc).value
                cpu_id = self.ctx.cpu_id
                try:
                    for cpu in self.cpus():
                        self.u.msr(DBGWCRn_EL1(i), self._wpcs[i])
                        self.u.msr(DBGWVRn_EL1(i), vaddr)
                finally:
                    self.cpu(cpu_id)
                return
        raise ValueError("Cannot add more HW watchpoints")

    def get_wp_bas(self, vaddr):
        for i, i_vaddr in enumerate(self._wps):
            if i_vaddr == vaddr:
                return self._wpcs[i].BAS

    def remove_hw_wp(self, vaddr):
        idx = self._wps.index(vaddr)
        self._wps[idx] = None
        self._wpcs[idx] = 0
        cpu_id = self.ctx.cpu_id
        try:
            for cpu in self.cpus():
                self.u.msr(DBGWCRn_EL1(idx), 0)
                self.u.msr(DBGWVRn_EL1(idx), 0)
        finally:
            self.cpu(cpu_id)

    def exit(self):
        os.kill(os.getpid(), signal.SIGUSR2)

    def reboot(self):
        print("Hard rebooting the system")
        self.p.reboot()
        sys.exit(0)

    def hvc(self, arg):
        assert 0 <= arg <= 0xffff
        return 0xd4000002 | (arg << 5)

    def decode_dbg_panic(self):
        xnutools.decode_debugger_state(self.u, self.ctx)

    def decode_panic_call(self):
        xnutools.decode_panic_call(self.u, self.ctx)

    def context(self):
        f = f" (orig: #{self.exc_orig_cpu})" if self.ctx.cpu_id != self.exc_orig_cpu else ""
        print(f"  == On CPU #{self.ctx.cpu_id}{f} ==")
        print(f"  Reason: {self.exc_reason.name}/{self.exc_code.name}")
        self.u.print_context(self.ctx, self.is_fault, sym=self.get_sym)

    def bt(self, frame=None, lr=None):
        if frame is None:
            frame = self.ctx.regs[29]
        if lr is None:
            lr = self.unpac(self.ctx.elr) + 4

        print("Stack trace:")
        frames = set()
        while frame:
            if frame in frames:
                print("Stack loop detected!")
                break
            frames.add(frame)
            print(f" - {self.addr(lr - 4)}")
            lrp = self.p.hv_translate(frame + 8)
            fpp = self.p.hv_translate(frame)
            if not fpp:
                break
            lr = self.unpac(self.p.read64(lrp))
            frame = self.p.read64(fpp)

    def cpus(self):
        for i in sorted(self.started_cpus):
            self.cpu(i)
            yield i

    def patch_exception_handling(self):
        if self.ctx.cpu_id != 0:
            return

        if self.want_vbar is not None:
            vbar = self.want_vbar
        else:
            vbar = self.u.mrs(VBAR_EL12)

        if vbar == self.vbar_el1:
            return

        if vbar == 0:
            return

        if self.u.mrs(SCTLR_EL12) & 1:
            vbar_phys = self.p.hv_translate(vbar, False, False)
            if vbar_phys == 0:
                self.log(f"VBAR vaddr 0x{vbar:x} translation failed!")
                if self.vbar_el1 is not None:
                    self.want_vbar = vbar
                    self.u.msr(VBAR_EL12, self.vbar_el1)
                return
        else:
            if vbar & (1 << 63):
                self.log(f"VBAR vaddr 0x{vbar:x} without translation enabled")
                if self.vbar_el1 is not None:
                    self.want_vbar = vbar
                    self.u.msr(VBAR_EL12, self.vbar_el1)
                return

            vbar_phys = vbar

        if self.want_vbar is not None:
            self.want_vbar = None
            self.u.msr(VBAR_EL12, vbar)

        self.log(f"New VBAR paddr: 0x{vbar_phys:x}")

        #for i in range(16):
        for i in [0, 3, 4, 7, 8, 11, 12, 15]:
            idx = 0
            addr = vbar_phys + 0x80 * i
            orig = self.p.read32(addr)
            if (orig & 0xfc000000) != 0x14000000:
                self.log(f"Unknown vector #{i}:\n")
                self.u.disassemble_at(addr, 16)
            else:
                idx = len(self.vectors)
                delta = orig & 0x3ffffff
                if delta == 0:
                    target = None
                    self.log(f"Vector #{i}: Loop\n")
                else:
                    target = (delta << 2) + vbar + 0x80 * i
                    self.log(f"Vector #{i}: 0x{target:x}\n")
                self.vectors.append((i, target))
                self.u.disassemble_at(addr, 16)
            self.p.write32(addr, self.hvc(idx))

        self.p.dc_cvau(vbar_phys, 0x800)
        self.p.ic_ivau(vbar_phys, 0x800)

        self.vbar_el1 = vbar

    def set_logfile(self, fd):
        self.print_tracer.log_file = fd
        self.iface.tty_log = fd

    def _windows_adt_blob(self):
        blob = self.adt.build()
        capacity = align(self.u.ba.devtree_size)
        if capacity <= 0 or len(blob) > capacity:
            raise ValueError(f"Windows ADT needs {len(blob)} bytes, reserved capacity is {capacity}")
        return blob

    def handle_windows_serial(self, data):
        if not self.windows or self.windows_serial != "capture" or self.windows_serial_recorder is None:
            raise RuntimeError("unsolicited Windows serial event")
        self.windows_serial_recorder.receive(data)

    def init(self):
        self.adt = load_adt(self.u.get_adt())
        if self.windows:
            from ..windows import (CONFIGURATION, CONFIG_FRAMEBUFFER_SHADOW,
                                   CONFIG_T8142_EXPERIMENTAL, CONFIG_GUEST_COMPAT,
                                   CONFIG_SERIAL_CAPTURE, CONFIG_SERIAL_CDC, CONFIG_MTP,
                                   CONFIG_CPUFREQ, CONFIG_TSO, CONFIG_NESTED_EL2,
                                   CONFIG_SOFT_GIC_TRAPALL, MTP_DISABLED_PROPERTY,
                                   MTP_PROFILES, ecpu_boot_state_khz,
                                   mtp_reserved_base, mtp_reserved_size, CONFIG_T8152_FAST_IPI, CONFIG_T8152_SOFT_GIC,
                                   CONFIG_T8152_WFI, T8152_CHIP, T8152_CPUS, T8152_PMU_UNDEF,
                                   USB_ADT_PROFILES, NV2_CHIPS, CPUFREQ_BOOT_PROFILES,
                                   WindowsLaunchRefused, validate_capabilities)
            self.windows_t8152 = self.adt["/chosen"].chip_id == T8152_CHIP
            if self.windows_nested_el2:
                self.windows_gic_cpuif = "software"
            if self.windows_gic_cpuif is None:
                self.windows_gic_cpuif = "software" if self.windows_t8152 else "carrier"
            if self.windows_t8152:
                if self.windows_guest_ram is None:
                    raise ValueError("T8152 needs an explicit guest RAM window")
                if self.windows_framebuffer != "bgra-shadow":
                    raise ValueError("T8152 needs framebuffer bgra-shadow")
                if self.windows_guest_compatibility not in ("none", T8152_PMU_UNDEF):
                    raise ValueError("T8152 takes guest compatibility none or t8152-pmu-undef")
            elif self.windows_guest_compatibility == T8152_PMU_UNDEF:
                raise ValueError("t8152-pmu-undef is a T8152 guest compatibility")
            elif (self.windows_guest_ram is not None or self.windows_ipi != "poll" or
                  (self.windows_gic_cpuif != "carrier" and
                   self.adt["/chosen"].chip_id not in NV2_CHIPS) or
                  self.windows_wfi != "poll" or
                  self.windows_ahci is not None or
                  self.windows_usb not in ("disabled", "passthrough-adt", *USB_ADT_PROFILES) or
                  self.windows_input != "off" or self.windows_scanout):
                raise ValueError("guest RAM window, IPI mode, GIC cpuif, the AHCI disk, USB "
                                 "passthrough and the input device are T8152 options")
            if self.windows_input != "off":
                from ..windows import parse_windows_input
                if not parse_windows_input(self.windows_input):
                    raise ValueError("windows_input must be off, host, host+kbd or host+kbd+tp")
                if self.windows_gic_cpuif != "software":
                    raise ValueError("T8152 input: the input interrupt needs the software GIC "
                                     "CPU interface")
                if self.windows_serial != "cdc":
                    raise ValueError("T8152 input: the host feed needs --windows-serial cdc")
            if self.windows_scanout:
                from ..windows import SCANOUT_MIN_MHZ, SCANOUT_MAX_MHZ
                if not SCANOUT_MIN_MHZ <= self.windows_scanout <= SCANOUT_MAX_MHZ:
                    raise ValueError("windows_scanout is a refresh in mHz, 1000..240000")
                if self.windows_gic_cpuif != "software":
                    raise ValueError("T8152 scanout: the vblank interrupt needs the software GIC "
                                     "CPU interface")
                if self.windows_framebuffer != "bgra-shadow":
                    raise ValueError("T8152 scanout: flips need the BGRA shadow framebuffer")
            if self.windows_usb not in ("disabled", "passthrough-adt", *USB_ADT_PROFILES):
                from ..windows import parse_windows_usb
                if not parse_windows_usb(self.windows_usb):
                    raise ValueError("windows_usb must be disabled or name drd1/drd3")
                if self.windows_gic_cpuif != "software":
                    raise ValueError("T8152 USB: the xHCI interrupt needs the software GIC CPU "
                                     "interface")
            if self.windows_ahci is not None:
                plan = self.windows_ahci["plan"]
                if self.windows_guest_ram != (plan.window_base, plan.store_base):
                    raise ValueError("T8152 AHCI: guest RAM must be [window base, store base)")
                if self.windows_gic_cpuif != "software":
                    raise ValueError("T8152 AHCI: the disk interrupt needs the software GIC "
                                     "CPU interface")
            need_caps2 = (self.windows_t8152 or self.windows_nested_el2 or
                          self.windows_gic_cpuif != "carrier")
            caps = validate_capabilities(self.p.hv_windows_capabilities(), self.windows_framebuffer,
                                         self.windows_guest_compatibility, self.windows_n1,
                                         self.windows_memory_guard is not None, self.windows_serial,
                                         self.windows_mtp, self.windows_cpufreq,
                                         xfer=self.windows_xfer,
                                         ecpu_boot_state=self.windows_ecpu_boot_state,
                                         tso=self.windows_tso,
                                         t8152=self.windows_t8152, ipi=self.windows_ipi,
                                         gic_cpuif=self.windows_gic_cpuif,
                                         caps2=(self.p.hv_windows_capabilities2()
                                                if need_caps2 else None),
                                         nested_el2=self.windows_nested_el2)
            if self.windows_t8152:
                if self.windows_wfi != "poll":
                    raise ValueError("T8152: WFI does not preserve state (measurement (a): "
                                     "WFI_WIPES); use --windows-wfi poll")
                # The resident refuses too (hv_t8152_preflight); this only says it earlier.
                # Read-only: P_SMP_IS_ALIVE reads the spin table and starts nothing.
                dead = [cpu for cpu in range(T8152_CPUS) if not self.p.smp_is_alive(cpu)]
                if dead:
                    raise WindowsLaunchRefused(
                        f"T8152: only {T8152_CPUS - len(dead)} of {T8152_CPUS} CPUs are live in "
                        f"the resident's dispatch loop (not live: {dead}); the guest needs all "
                        "12. Start the secondaries once in a fresh carrier session; after a "
                        "failed start a second start does nothing, so reload the carrier")
            if self.windows_mtp != "disabled":
                guard = self.windows_memory_guard
                chosen_chip = self.adt["/chosen"].chip_id
                mtp_base = mtp_reserved_base(self.windows_mtp, chosen_chip)
                mtp_size = mtp_reserved_size(self.windows_mtp, chosen_chip)
                if not guard or not any(r["base"] == mtp_base and
                                        r["size"] == mtp_size
                                        for r in guard["reservations"]):
                    raise ValueError("MTP requires its complete guarded physical reservation")
            if self.windows_serial == "capture" and self.windows_serial_recorder is None:
                raise ValueError("Windows serial capture requires an artifact recorder")
            # The Windows C personality owns these architectural features.
            self.emulate_sprr = False
            if self.novm:
                raise ValueError("Windows requires stage-2 translation")
        if self.emulate_sprr is None:
            self.emulate_sprr = not self.u.cpu_features.apple_sysregs_unlocked
        if self.emulate_sprr:
            print("SPRR/GXF: emulating in EL2 (guest image will be patched)")

        self.iodev = self.p.iodev_whoami()
        self.tba = self.u.ba.copy()
        self.device_addr_tbl = self.adt.build_addr_lookup()
        self.print_tracer = trace.PrintTracer(self, self.device_addr_tbl)
        if self.windows:
            self.setup_adt()
            self._windows_adt_blob()
            if caps & CONFIGURATION:
                flags = (CONFIG_FRAMEBUFFER_SHADOW if self.windows_framebuffer == "bgra-shadow" else 0)
                if self.windows_guest_compatibility in ("t8142-experimental", T8152_PMU_UNDEF):
                    flags |= CONFIG_GUEST_COMPAT
                if self.windows_serial == "capture":
                    flags |= CONFIG_SERIAL_CAPTURE
                elif self.windows_serial == "cdc":
                    flags |= CONFIG_SERIAL_CDC
                if self.windows_mtp in MTP_PROFILES or self.windows_mtp == "rtkit-handoff":
                    flags |= CONFIG_MTP
                if self.windows_cpufreq in ("boot-dvfs", "j813-manual-v1", "j815-manual-v1",
                                            "j704-manual-v1", "j804-manual-v1",
                                            *CPUFREQ_BOOT_PROFILES):
                    flags |= CONFIG_CPUFREQ
                if self.windows_tso:
                    flags |= CONFIG_TSO
                khz = None
                if self.windows_ecpu_boot_state:
                    # Before any mutation: the C side re-checks this ADT entry.
                    chosen = self.adt["/chosen"]
                    khz = ecpu_boot_state_khz(self.windows_ecpu_boot_state, chosen.chip_id,
                                              getattr(chosen, "board_id", None), self.adt.model,
                                              self.adt["/arm-io/pmgr"].getprop("voltage-states1-sram"))
                if self.windows_ipi == "fast":
                    flags |= CONFIG_T8152_FAST_IPI
                if self.windows_nested_el2:
                    flags |= CONFIG_NESTED_EL2
                if self.windows_t8152 and (self.windows_gic_cpuif == "software" or
                                           self.windows_nested_el2):
                    flags |= CONFIG_T8152_SOFT_GIC
                elif not self.windows_nested_el2 and self.windows_gic_cpuif == "software":
                    flags |= CONFIG_SOFT_GIC_TRAPALL
                if self.windows_wfi == "wfi":
                    flags |= CONFIG_T8152_WFI
                if self.windows_ahci is not None:
                    from ..windows import CONFIG_T8152_AHCI
                    flags |= CONFIG_T8152_AHCI
                if self.windows_usb not in ("disabled", "passthrough-adt", *USB_ADT_PROFILES):
                    from ..windows import CONFIG_T8152_USB
                    flags |= CONFIG_T8152_USB
                if self.windows_input != "off":
                    from ..windows import CONFIG_T8152_INPUT
                    flags |= CONFIG_T8152_INPUT
                if self.windows_scanout:
                    from ..windows import CONFIG_T8152_SCANOUT
                    flags |= CONFIG_T8152_SCANOUT
                if self.p.hv_windows_configure(flags) != 0:
                    raise WindowsLaunchRefused("Windows hypervisor configuration rejected")
                # Applied once by hv_start() before guest entry; never retried on this resident.
                if khz is not None and self.p.hv_windows_configure_ecpu(
                        self.windows_ecpu_boot_state, khz) != 0:
                    raise RuntimeError("Windows E boot state rejected")

        # disable unused USB iodev early so interrupts can be reenabled in hv_init()
        for iodev in IODEV:
            if iodev >= IODEV.USB0 and iodev != self.iodev:
                print(f"Disable iodev {iodev!s}")
                self.p.iodev_set_usage(iodev, 0)

        print("Initializing hypervisor over iodev %s" % self.iodev)
        if self.windows and self.windows_mtp != "disabled":
            self.windows_mtp_attempted = True
            previous_timeout = self.iface.dev.timeout
            self.iface.dev.timeout = max(previous_timeout or 0, 12)
            try:
                result = self.p.hv_init()
            finally:
                self.iface.dev.timeout = previous_timeout
        else:
            result = self.p.hv_init()
        # A failing hv_init() replies S_ERROR, which p.hv_init() raises as ProxyRemoteError;
        # a nonzero value here would be an unexpected reply.
        if self.windows and result != 0:
            raise RuntimeError(f"Windows hypervisor initialization returned {result}")
        if self.windows and (self.windows_mtp in MTP_PROFILES or
                             self.windows_mtp == "rtkit-handoff"):
            # The producer returns success only after preparation and initial
            # stage-2 mapping. Its final remap is also required before entry.
            self.windows_mtp_ready = True
            self.adt["/chosen"]._properties[MTP_DISABLED_PROPERTY] = 0

        self.iface.set_handler(START.EXCEPTION_LOWER, EXC.SYNC, self.handle_exception)
        self.iface.set_handler(START.EXCEPTION_LOWER, EXC.IRQ, self.handle_exception)
        self.iface.set_handler(START.EXCEPTION_LOWER, EXC.FIQ, self.handle_exception)
        self.iface.set_handler(START.EXCEPTION_LOWER, EXC.SERROR, self.handle_exception)
        self.iface.set_handler(START.EXCEPTION, EXC.FIQ, self.handle_exception)
        self.iface.set_handler(START.HV, HV_EVENT.USER_INTERRUPT, self.handle_exception)
        self.iface.set_handler(START.HV, HV_EVENT.HOOK_VM, self.handle_exception)
        self.iface.set_handler(START.HV, HV_EVENT.VTIMER, self.handle_exception)
        self.iface.set_handler(START.HV, HV_EVENT.WDT_BARK, self.handle_bark)
        self.iface.set_handler(START.HV, HV_EVENT.CPU_SWITCH, self.handle_exception)
        self.iface.set_handler(START.HV, HV_EVENT.VIRTIO, self.handle_virtio)
        self.iface.set_handler(START.HV, HV_EVENT.PANIC, self.handle_bark)
        # Always registered: an HV_XFER event with no handler would leave the
        # resident inside uartproxy_run() waiting for an exit that never comes.
        self.iface.set_handler(START.HV, HV_EVENT.XFER, self.handle_xfer)
        self.iface.set_event_handler(EVENT.MMIOTRACE, self.handle_mmiotrace)
        self.iface.set_event_handler(EVENT.IRQTRACE, self.handle_irqtrace)
        if self.windows and self.windows_serial == "capture":
            self.iface.set_event_handler(EVENT.WINDOWS_SERIAL, self.handle_windows_serial)

        if self.windows and self.windows_t8152:
            # T8152 stage 2 is an allowlist: no /arm-io range is passed through,
            # except the AIC for the native-AIC carrier.  The resident maps it
            # Device-nGnRnE and refuses anything on its denylist (hv_t8152.c).
            aic_base, aic_size = self.adt["/arm-io/aic"].get_reg(0)
            print(f"T8152: passing through only the AIC {aic_base:#x} .. {aic_base + aic_size:#x}")
            self.add_tracer(irange(aic_base, aic_size), "HW", TraceMode.OFF)
        else:
            # Map MMIO ranges as HW by default. This is not an isolating mode: the guest gets
            # every /arm-io device, ANS and every DART (USB, PCIe, MTP) included, so it can
            # read and write the whole internal disk, macOS's container included, and DMA
            # wherever its DARTs reach, Aura's own memory included. Only T8152 above denies
            # devices. Where the guest drives ANS itself (J514s), the resident's reset path
            # shuts that controller down first (hv_soc_caps guest_owns_ans).
            for r in self.adt["/arm-io"].ranges:
                print(f"Mapping MMIO range: {r.parent_addr:#x} .. {r.parent_addr + r.size:#x}")
                self.add_tracer(irange(r.parent_addr, r.size), "HW", TraceMode.OFF)

        if self.windows:
            # Preserve C-owned HCR/HACR/MDCR and timer/PMU policy. The generic
            # host setup below is for the ordinary Aura guest personality.
            self.map_vuart()
            self.windows_initialized = True
            return

        hcr = HCR(self.u.mrs(HCR_EL2))
        if self.novm:
            hcr.VM = 0
            hcr.AMO = 0
        else:
            hcr.TACR = 1
        hcr.TIDCP = 0
        hcr.TVM = 0
        hcr.FMO = 1
        hcr.IMO = 0
        hcr.TTLBOS = 1
        self.u.msr(HCR_EL2, hcr.value)

        # Trap dangerous things
        hacr = HACR(0)
        if not self.novm:
            #hacr.TRAP_CPU_EXT = 1
            #hacr.TRAP_SPRR = 1
            #hacr.TRAP_GXF = 1
            hacr.TRAP_CTRR = 1
            hacr.TRAP_EHID = 1
            hacr.TRAP_HID = 1
            hacr.TRAP_ACC = 1
            hacr.TRAP_IPI = 1
            hacr.TRAP_SERROR_INFO = 1 # M1RACLES mitigation
            hacr.TRAP_PM = 1
        self.u.msr(HACR_EL2, hacr.value)

        # enable and route debug exceptions to EL2
        mdcr = MDCR(0)
        mdcr.TDE = 1
        mdcr.TDA = 1
        mdcr.TDOSA = 1
        mdcr.TDRA = 1
        self.u.msr(MDCR_EL2, mdcr.value)
        self.u.msr(MDSCR_EL1, MDSCR(MDE=1).value)

        if self.u.cpu_features.apple_sysregs_unlocked:
            # Enable AMX
            amx_ctl = AMX_CONFIG(self.u.mrs(AMX_CONFIG_EL1))
            amx_ctl.EN_EL1 = 1
            self.u.msr(AMX_CONFIG_EL1, amx_ctl.value)

            # Set guest AP keys
            self.u.msr(VMKEYLO_EL2, 0x4E7672476F6E6147)
            self.u.msr(VMKEYHI_EL2, 0x697665596F755570)
            self.u.msr(APSTS_EL12, 1)

        self.map_vuart()

        # ACTLR depends on the CPU part
        part = MIDR(self.u.mrs(MIDR_EL1)).PART
        actlr_el12 = ACTLR_EL12 if part >= MIDR_PART.T8110_BLIZZARD else ACTLR_EL12_PRE

        actlr = ACTLR(self.u.mrs(actlr_el12))
        actlr.EnMDSB = 1
        self.u.msr(actlr_el12, actlr.value)

        self.setup_adt()

    def map_vuart(self):
        node = base = self.adt["/arm-io/uart0"]
        base = node.get_reg(0)[0]

        zone = irange(base, 0x4000)
        irq = node.interrupts[0]
        if self.windows and getattr(self, "windows_t8152", False):
            # T8152: the guest's serial goes only to the USB CDC vUART; the resident must not
            # clear uart0's interrupt status or drive its AIC line, so pass no interrupt.
            irq = 0
        self.p.hv_map_vuart(base, irq, self.iodev)
        self.add_tracer(zone, "VUART", TraceMode.RESERVED)

    def map_essential(self):
        # Things we always map/take over, for the hypervisor to work
        _pmgr = {}

        def wh(base, off, data, width):
            self.log(f"PMGR W {base:x}+{off:x}:{width} = 0x{data:x}: Dangerous write")
            self.p.mask32(base + off, 0x3ff, (data | 0xf) & ~(0x80000400))
            _pmgr[base + off] = (data & 0xfffffc0f) | ((data & 0xf) << 4)

        def rh(base, off, width):
            data = self.p.read32(base + off)
            ret = _pmgr.setdefault(base + off, data)
            self.log(f"PMGR R {base:x}+{off:x}:{width} = 0x{data:x} -> 0x{ret:x}")
            return ret

        hook_devs = pmgr_hook_devs(self.iodev)

        pmgr = self.adt["/arm-io/pmgr"]
        dev_by_name = {dev.name: dev for dev in pmgr.devices}
        dev_by_id = {self.adt.pmgr_dev_get_id(dev): dev for dev in pmgr.devices}

        pmgr_hooks = []

        def hook_pmgr_dev(dev):
            addr = self.adt.pmgr_dev_get_addr(dev)
            pmgr_hooks.append(addr)
            for idx in self.adt.pmgr_dev_get_parents(dev):
                if idx in dev_by_id:
                    hook_pmgr_dev(dev_by_id[idx])

        for name in hook_devs:
            dev = dev_by_name[name]
            hook_pmgr_dev(dev)

        pmgr0_start = pmgr.get_reg(0)[0]

        for addr in pmgr_hooks:
            self.map_hook(addr, 4, write=wh, read=rh)
            #TODO : turn into a real tracer
            self.add_tracer(irange(addr, 4), "PMGR HACK", TraceMode.RESERVED)

        pg_overrides = {
            0x23d29c05c: 0xc000000,
            0x23d29c044: 0xc000000,
        }

        for addr in pg_overrides:
            self.map_hook(addr, 4, read=lambda base, off, width: pg_overrides[base + off])
            self.add_tracer(irange(addr, 4), "PMGR HACK", TraceMode.RESERVED)

        cpu_hack = [
            # 0x210e20020,
            # 0x211e20020,
            # 0x212e20020,
        ]

        def wh(base, off, data, width):
            if isinstance(data, list):
                data = data[0]
            self.log(f"CPU W {base:x}+{off:x}:{width} = 0x{data:x}: Dangerous write")

        for addr in cpu_hack:
            self.map_hook(addr, 8, write=wh)
            self.add_tracer(irange(addr, 8), "CPU HACK", TraceMode.RESERVED)

        # These are installed by aura in hv.c, just reserve them here to prevent anyone
        # from overwriting these later
        for node in self.adt["cpus"]:
            self.add_tracer(irange(node.cpu_impl_reg[0] + 0x100, 8),
                            "CPU STATE HACK", TraceMode.RESERVED)

        def cpustart_wh(base, off, data, width):
            self.log(f"CPUSTART W {base:x}+{off:x}:{width} = 0x{data:x}")
            if off >= 8:
                assert width == 32
                die = base // 0x20_0000_0000
                cluster = (off - 8) // 4
                for i in range(32):
                    if data & (1 << i):
                        self.start_secondary(die, cluster, i)

        die_count = self.adt["/arm-io"].die_count if hasattr(self.adt["/arm-io"], "die-count") else 1

        for die in range(0, die_count):
            chip_id = self.u.adt["/chosen"].chip_id
            if chip_id not in CPU_START_OFFSETS:
                self.log("CPUSTART unknown for this SoC!")
                break
            cpu_start = CPU_START_OFFSETS[chip_id] + die * 0x20_0000_0000

            zone = irange(pmgr0_start + cpu_start, 0x20)
            self.map_hook(pmgr0_start + cpu_start, 0x20, write=cpustart_wh)
            self.add_tracer(zone, "CPU_START", TraceMode.RESERVED)

        if not self.u.cpu_features.apple_sysregs_unlocked:

            def rvbar_rh(base, off, width):
                ret = self.entry & ~0xfff | 1
                self.log(f"RVBAR R {base:x}+{off:x}:{width} -> 0x{ret:x}")
                return ret

            for cpu in self.adt["cpus"]:
                addr, _ = cpu.cpu_impl_reg
                zone = irange(addr, 4)
                self.map_hook(addr, 4, read=rvbar_rh)
                self.add_tracer(zone, "RVBAR", TraceMode.RESERVED)

    def start_secondary(self, die, cluster, cpu):
        self.log(f"Starting guest secondary {die}:{cluster}:{cpu}")

        for node in list(self.adt["cpus"]):
            if ((die << 11) | (cluster << 8) | cpu) == node.reg:
                break
        else:
            self.log("CPU not found!")
            return

        if self.u.cpu_features.apple_sysregs_unlocked:
            entry = self.p.read64(node.cpu_impl_reg[0]) & 0xfffffffffff
        else:
            entry = self.entry & ~0xfff
        index = node.cpu_id
        self.log(f" CPU #{index}: RVBAR = {entry:#x}")

        self.sysreg[index] = {}
        self.started_cpus[index] = (die, cluster, cpu)
        self.p.hv_start_secondary(index, entry)

    def _strip_windows_usb_nodes(self):
        """Remove every usb-drd*/dart-usb* node from the guest ADT (Mu needs none; Windows sees
        only ACPI).  /chosen says whether the carrier passes a port through (D4):
        aura,windows-usb-disabled = 1 when off, aura,windows-usb = the port mask (diagnostic)
        when on.  The handshake Mu acts on, aura,windows-usb-v1, is never written here: only
        set_windows_usb_handshake() after ATTACH succeeded adds it."""
        import re
        from ..windows import (USB_ADT_PROFILES, USB_DISABLED_PROPERTY,
                               USB_HANDSHAKE_PROPERTY, USB_PROPERTY,
                               parse_windows_usb, usb_port_mask)
        if self.windows_usb in USB_ADT_PROFILES or self.windows_usb == "passthrough-adt":
            # These keep all non-proxy usb-drd*/dart-usb*/atc-phy*/acio*/apciec* nodes
            # (the proxy port itself is stripped below in setup_adt() via self.iodev - IODEV.USB0).
            chosen = self.adt["/chosen"]
            for marker in (USB_DISABLED_PROPERTY, USB_PROPERTY, USB_HANDSHAKE_PROPERTY):
                chosen._properties.pop(marker, None)
                chosen._types.pop(marker, None)
            prop_name = ("aura,windows-usb-passthrough-adt"
                         if self.windows_usb == "passthrough-adt"
                         else f"aura,windows-usb-{self.windows_usb}")
            chosen._properties[prop_name] = 1
            chosen._types[prop_name] = (Int32ul, False)
            self.windows_usb_removed = []
            print(f"Windows USB {self.windows_usb}: preserving non-proxy USB-C/USB4 ADT nodes for guest")
            return
        mask = usb_port_mask(parse_windows_usb(self.windows_usb))
        removed = set()
        for node in list(self.adt["/arm-io"]):
            if re.fullmatch(r"(?:usb-drd|dart-usb)\d+", node.name):
                path = "/arm-io/" + node.name
                del self.adt[path]
                removed.add(path)

        def reference(value):
            if isinstance(value, bytes):
                try:
                    value = value.rstrip(b"\0").decode("ascii")
                except UnicodeDecodeError:
                    return None
            if not isinstance(value, str):
                return None
            if value.startswith("IODeviceTree:"):
                value = value[len("IODeviceTree:"):]
            value = value.split(":", 1)[0].rstrip("/")
            if value.startswith("/device-tree/"):
                value = value[len("/device-tree"):]
            return value

        aliases_removed = set()
        def removed_reference(value):
            value = reference(value)
            return value is not None and (value in aliases_removed or any(
                value == path or value.startswith(path + "/") for path in removed))

        if "/aliases" in self.adt:
            aliases = self.adt["/aliases"]
            # Alias chains are bounded by the number of alias properties.
            for _ in range(len(aliases._properties)):
                stale = [key for key, value in aliases._properties.items()
                         if key != "name" and removed_reference(value)]
                if not stale:
                    break
                for key in stale:
                    del aliases._properties[key]
                    aliases_removed.add(key)
        chosen = self.adt["/chosen"]
        for key in ("stdout-path", "stdin-path", "linux,stdout-path"):
            if key in chosen._properties and removed_reference(chosen._properties[key]):
                del chosen._properties[key]
        for marker in (USB_DISABLED_PROPERTY, USB_PROPERTY, USB_HANDSHAKE_PROPERTY):
            chosen._properties.pop(marker, None)
            chosen._types.pop(marker, None)
        marker = USB_PROPERTY if mask else USB_DISABLED_PROPERTY
        chosen._properties[marker] = mask if mask else 1
        chosen._types[marker] = (Int32ul, False)
        self.windows_usb_removed = sorted(removed) + ["/aliases/" + key for key in sorted(aliases_removed)]
        for path in self.windows_usb_removed:
            print(f"Windows guest ADT: removed {path}" if mask else
                  f"Windows USB disabled: removed {path}")

    def set_windows_usb_handshake(self, value):
        """D4: after the resident's ATTACH returned 0, add /chosen/aura,windows-usb-v1 (40
        bytes, aura.windows.usb_handshake) so Mu publishes XHC1.  The guest sees it when
        start() uploads the ADT; the capacity is re-checked here, before entry."""
        from ..windows import USB_HANDSHAKE_PROPERTY, USB_HANDSHAKE_SIZE
        if not self.windows or self.windows_usb == "disabled":
            raise ValueError("the USB handshake needs a Windows launch with --windows-usb")
        if not isinstance(value, bytes) or len(value) != USB_HANDSHAKE_SIZE:
            raise ValueError("the USB handshake is 40 bytes")
        chosen = self.adt["/chosen"]
        chosen._properties[USB_HANDSHAKE_PROPERTY] = value
        chosen._types[USB_HANDSHAKE_PROPERTY] = (Bytes(len(value)), False)
        try:
            self._windows_adt_blob()
        except ValueError:
            chosen._properties.pop(USB_HANDSHAKE_PROPERTY, None)
            chosen._types.pop(USB_HANDSHAKE_PROPERTY, None)
            raise

    def set_windows_gpu_handshake(self, value):
        """G0: after the resident's ADMIT returned 0, add /chosen/aura,windows-gpu-v1 (16 bytes,
        aura.windows.gpu_handshake: handoff page IPA and size) so Mu publishes GPU0."""
        from ..windows import GPU_HANDSHAKE_PROPERTY, GPU_HANDSHAKE_SIZE
        if not self.windows or self.windows_gpu == "off":
            raise ValueError("the GPU handshake needs a Windows launch with --windows-gpu")
        if not isinstance(value, bytes) or len(value) != GPU_HANDSHAKE_SIZE:
            raise ValueError("the GPU handshake is 16 bytes")
        chosen = self.adt["/chosen"]
        chosen._properties[GPU_HANDSHAKE_PROPERTY] = value
        chosen._types[GPU_HANDSHAKE_PROPERTY] = (Bytes(len(value)), False)
        try:
            self._windows_adt_blob()
        except ValueError:
            chosen._properties.pop(GPU_HANDSHAKE_PROPERTY, None)
            chosen._types.pop(GPU_HANDSHAKE_PROPERTY, None)
            raise

    def set_windows_input_handshake(self, value):
        """I0: after the resident's ATTACH returned 0, add /chosen/aura,windows-input-v1 (24
        bytes, aura.windows.input_handshake) so Mu publishes INP0.  The guest sees it when
        start() uploads the ADT; the capacity is re-checked here, before entry."""
        from ..windows import INPUT_HANDSHAKE_PROPERTY, INPUT_HANDSHAKE_SIZE
        if not self.windows or self.windows_input == "off":
            raise ValueError("the input handshake needs a Windows launch with --windows-input")
        if not isinstance(value, bytes) or len(value) != INPUT_HANDSHAKE_SIZE:
            raise ValueError("the input handshake is 24 bytes")
        chosen = self.adt["/chosen"]
        chosen._properties[INPUT_HANDSHAKE_PROPERTY] = value
        chosen._types[INPUT_HANDSHAKE_PROPERTY] = (Bytes(len(value)), False)
        try:
            self._windows_adt_blob()
        except ValueError:
            chosen._properties.pop(INPUT_HANDSHAKE_PROPERTY, None)
            chosen._types.pop(INPUT_HANDSHAKE_PROPERTY, None)
            raise

    def set_windows_n1_handshake(self, value):
        """J804 N1: after P_HV_WINDOWS_N1_PREPARE returned 0, add /chosen/aura,windows-n1-v1
        (128 bytes, NW1H v1) so Mu publishes ACPI\\AURA8040.  The guest sees it when start()
        uploads the ADT; the capacity is re-checked here, before entry."""
        from ..windows import N1_BYTES, N1_PROPERTY
        if not self.windows:
            raise ValueError("the N1 handshake needs a Windows launch")
        if not isinstance(value, bytes) or len(value) != N1_BYTES:
            raise ValueError("the N1 handshake is 128 bytes")
        chosen = self.adt["/chosen"]
        chosen._properties[N1_PROPERTY] = value
        chosen._types[N1_PROPERTY] = (Bytes(len(value)), False)
        try:
            self._windows_adt_blob()
        except ValueError:
            chosen._properties.pop(N1_PROPERTY, None)
            chosen._types.pop(N1_PROPERTY, None)
            raise

    def windows_scanout_attach(self):
        """G6-S, after hv.init() and before start(): QUERY the contract, ATTACH at the refresh
        asked for, and only then write /chosen/aura,windows-scanout-v1 (32 bytes) so Mu gives
        GPU0 the page and SPI 992.  Raises ValueError on any refusal (the resident then refuses
        guest entry: reload the carrier)."""
        from ..windows import (SCANOUT_HANDSHAKE_PROPERTY, SCANOUT_OP_ATTACH, SCANOUT_OP_QUERY,
                               SCANOUT_Q, describe_scanout_attach, scanout_handshake,
                               validate_scanout_contract)
        if not self.windows or not self.windows_scanout:
            raise ValueError("the scanout service needs a Windows launch with --windows-scanout")
        validate_scanout_contract(
            lambda name: self.p.hv_windows_scanout(SCANOUT_OP_QUERY, SCANOUT_Q[name]))
        ret = self.p.hv_windows_scanout(SCANOUT_OP_ATTACH, self.windows_scanout)
        if ret != 0:
            raise ValueError(f"the resident refused the scanout service: "
                             f"{describe_scanout_attach(ret)} (its console says why)")
        value = scanout_handshake(self.windows_scanout)
        chosen = self.adt["/chosen"]
        chosen._properties[SCANOUT_HANDSHAKE_PROPERTY] = value
        chosen._types[SCANOUT_HANDSHAKE_PROPERTY] = (Bytes(len(value)), False)
        try:
            self._windows_adt_blob()
        except ValueError:
            chosen._properties.pop(SCANOUT_HANDSHAKE_PROPERTY, None)
            chosen._types.pop(SCANOUT_HANDSHAKE_PROPERTY, None)
            raise

    def _hide_windows_t8152_nodes(self):
        from ..windows import t8152_hidden_nodes
        self.windows_hidden = t8152_hidden_nodes(self.adt)
        for path in sorted(self.windows_hidden, key=len, reverse=True):
            if path in self.adt:
                del self.adt[path]
                print(f"T8152: hidden from the guest: {path}")
        chosen = self.adt["/chosen"]
        marker = "aura,windows-nvram-hidden"
        chosen._properties[marker] = 1
        chosen._types[marker] = (Int32ul, False)

    def _windows_t8152_ahci_property(self):
        """D1: /chosen/aura,windows-ahci-v1 tells Mu's J804AhciDxe that the carrier emulates the
        AHCI disk (ABAR, GSIV, boot preference, store range).  Without it Mu never touches the
        ABAR.  The guest sees this ADT only after the store is attached (HV.start)."""
        from ..windows import AHCI_PROPERTY, ahci_handshake
        chosen = self.adt["/chosen"]
        if self.windows_ahci is None:
            chosen._properties.pop(AHCI_PROPERTY, None)
            chosen._types.pop(AHCI_PROPERTY, None)
            return
        if self.windows_ahci.get("backend") == "nvme":
            # D5: no DRAM store, so the 24-byte form (ABAR, size, GSIV, boot) Mu accepts.
            from ..windows import ahci_nvme_handshake
            value = ahci_nvme_handshake(self.windows_ahci["boot"])
        else:
            value = ahci_handshake(self.windows_ahci["plan"], self.windows_ahci["boot"])
        chosen._properties[AHCI_PROPERTY] = value
        chosen._types[AHCI_PROPERTY] = (Bytes(len(value)), False)

    def _publish_windows_gpu_fw(self, chosen):
        """Measure M5 gfx-asc + gfx1-asc __TEXT and publish /chosen/aura,windows-gpu-fw-v1."""
        from ..windows import GPU_FW_BYTES, GPU_FW_PROPERTY, measure_t8142_gpu_fw
        chosen._properties.pop(GPU_FW_PROPERTY, None)
        chosen._types.pop(GPU_FW_PROPERTY, None)
        self.windows_gpu_fw = None
        if chosen.chip_id not in (0x8142, 0x6050, 0x6051):
            return
        readmem = getattr(self.iface, "readmem", None)
        if not callable(readmem):
            return
        cached = getattr(self.iface, "_aura_windows_gpu_fw", None)
        if cached is None:
            try:
                cached = measure_t8142_gpu_fw(self.adt, readmem)
            except Exception as err:
                print(f"HV: GPU firmware measurement skipped: {err}")
                return
            if cached is None:
                return
            try:
                setattr(self.iface, "_aura_windows_gpu_fw", cached)
            except AttributeError:
                pass
            blob, receipt = cached
            print(f"HV: GPU firmware __TEXT {receipt['text_phys']:#x}+{receipt['text_size']:#x} "
                  f"build {receipt['build']:#x}, digest {receipt['sha256']}")
        else:
            blob, receipt = cached
        chosen._properties[GPU_FW_PROPERTY] = blob
        chosen._types[GPU_FW_PROPERTY] = (Bytes(GPU_FW_BYTES), False)
        self.windows_gpu_fw = receipt

    def setup_adt(self):
        if self.windows:
            self._strip_windows_usb_nodes()
            if self.adt["/chosen"].chip_id == 0x8152:
                self._hide_windows_t8152_nodes()
                self._windows_t8152_ahci_property()
            from ..windows import (N1_BYTES, N1_PROPERTY, MTP_DISABLED_PROPERTY, MTP_PROFILES,
                                   PSCI_SUSPEND_PROPERTY, S0IX_PROPERTY, HIBER_WRITE_PROPERTY,
                                   CPUFREQ_PROPERTY, cpufreq_handoff_marker,
                                   UNIFIED_DISPLAY_PROPERTY, unified_display_marker)
            chosen = self.adt["/chosen"]
            opp_tables = None
            if self.windows_cpufreq in ("j813-manual-v1", "j815-manual-v1",
                                        "j704-manual-v1", "j804-manual-v1"):
                pmgr_path = "/arm-io/pmgr" if "/arm-io/pmgr" in self.adt else "/arm-io/pmgr-child"
                if pmgr_path not in self.adt:
                    raise ValueError("CPU frequency handoff requires the PMGR ADT node")
                pmgr = self.adt[pmgr_path]
                e_prop = "voltage-states1-sram" if "voltage-states1-sram" in pmgr._properties else "voltage-states1"
                p_prop = "voltage-states5-sram" if "voltage-states5-sram" in pmgr._properties else "voltage-states5"
                opp_tables = [pmgr.getprop(e_prop), pmgr.getprop(p_prop)]
            marker = cpufreq_handoff_marker(self.windows_cpufreq, chosen.chip_id,
                                           getattr(chosen, "board_id", None), self.adt.model,
                                           opp_tables)
            # Never inherit an ownership grant from a previous boot policy.
            chosen._properties.pop(CPUFREQ_PROPERTY, None)
            chosen._types.pop(CPUFREQ_PROPERTY, None)
            if marker is not None:
                chosen._properties[CPUFREQ_PROPERTY] = marker
                chosen._types[CPUFREQ_PROPERTY] = (Bytes(4), False)
            unified = unified_display_marker(self.windows_unified_display, chosen.chip_id,
                                             getattr(chosen, "board_id", None), self.adt.model)
            # Never inherit a device selection from a previous boot policy.
            chosen._properties.pop(UNIFIED_DISPLAY_PROPERTY, None)
            chosen._types.pop(UNIFIED_DISPLAY_PROPERTY, None)
            if unified is not None:
                chosen._properties[UNIFIED_DISPLAY_PROPERTY] = unified
                chosen._types[UNIFIED_DISPLAY_PROPERTY] = (Bytes(4), False)
            if self.windows_mtp != "disabled":
                if self.windows_mtp == "rtkit-handoff":
                    if "/arm-io/mtp" not in self.adt:
                        raise ValueError("MTP handoff rtkit-handoff requires /arm-io/mtp in ADT")
                else:
                    expected_mtp = MTP_PROFILES.get(self.windows_mtp)
                    if not expected_mtp or (
                            chosen.chip_id != expected_mtp["chip_id"] or
                            self.adt.model != expected_mtp["model"]):
                        raise ValueError(f"MTP handoff profile {self.windows_mtp!r} does not match target")
            chosen._properties[MTP_DISABLED_PROPERTY] = 1
            chosen._types[MTP_DISABLED_PROPERTY] = (Int32ul, False)
            # Unified sleep & hibernation contract (matches hv_boot_windows_mu_standalone).
            chosen._properties[PSCI_SUSPEND_PROPERTY] = 1
            chosen._types[PSCI_SUSPEND_PROPERTY] = (Int32ul, False)
            chosen._properties.pop(S0IX_PROPERTY, None)
            chosen._types.pop(S0IX_PROPERTY, None)
            if getattr(self, "windows_winsleep", False):
                chosen._properties[S0IX_PROPERTY] = 1
                chosen._types[S0IX_PROPERTY] = (Int32ul, False)
            chosen._properties.pop(HIBER_WRITE_PROPERTY, None)
            chosen._types.pop(HIBER_WRITE_PROPERTY, None)
            if getattr(self, "windows_winhib", False):
                chosen._properties[HIBER_WRITE_PROPERTY] = 1
                chosen._types[HIBER_WRITE_PROPERTY] = (Int32ul, False)
            if self.windows_n1 in ("j813-v1", "j813-acquire-v1"):
                if chosen.chip_id != 0x8142 or self.adt.model != "Mac17,3":
                    raise ValueError("N1 handoff requires the J813 target")
                chosen._properties[N1_PROPERTY] = bytes(N1_BYTES)
                chosen._types[N1_PROPERTY] = (Bytes(N1_BYTES), False)
            elif self.windows_n1 == "j804-v1":
                if chosen.chip_id != 0x8152 or getattr(chosen, "board_id", None) != 0x22:
                    raise ValueError("N1 handoff profile j804-v1 requires the J804 target")
                chosen._properties[N1_PROPERTY] = bytes(N1_BYTES)
                chosen._types[N1_PROPERTY] = (Bytes(N1_BYTES), False)
            elif self.windows_n1 in ("j815-v1", "j815-acquire-v1"):
                if chosen.chip_id != 0x8142 or self.adt.model != "Mac17,4":
                    raise ValueError("N1 handoff requires the J815 target")
                chosen._properties[N1_PROPERTY] = bytes(N1_BYTES)
                chosen._types[N1_PROPERTY] = (Bytes(N1_BYTES), False)
            elif self.windows_n1 == "disabled":
                chosen._properties.pop(N1_PROPERTY, None)
                chosen._types.pop(N1_PROPERTY, None)
            else:
                raise ValueError("Unsupported N1 handoff profile")
            self._publish_windows_gpu_fw(chosen)
        self.adt["product"].product_name += " on aura hypervisor"
        self.adt["product"].product_description += " on aura hypervisor"
        if self.emulate_sprr:
            soc_name = "Virtual " + self.adt["product"].product_soc_name + " on cursed aura hypervisor"
        else:
            soc_name = "Virtual " + self.adt["product"].product_soc_name + " on aura hypervisor"
        self.adt["product"].product_soc_name = soc_name

        # change default serial to uart0 instead of UART-via-dockchannel
        # to re-enable XNU serial output for newer macOS versions
        self.adt["defaults"].serial_device = getattr(self.adt["/arm-io/uart0"], "AAPL,phandle")

        if self.iodev >= IODEV.USB0:
            idx = self.iodev - IODEV.USB0
            shared_proxy_usb4 = False
            if self.windows:
                from ..windows import USB_ADT_PROFILES
                usb_mode = getattr(self, "windows_usb", None)
                usb_adt_enabled = (usb_mode == "passthrough-adt" or usb_mode in USB_ADT_PROFILES)
                shared_proxy_usb4 = (
                    usb_adt_enabled
                    and f"/arm-io/acio{idx}" in self.adt
                    and f"/arm-io/atc-phy{idx}" in self.adt
                )
            if shared_proxy_usb4:
                # Same-port Aura USB2 proxy + guest USB4/Thunderbolt split:
                # Keep usb-drd%d and dart-usb%d hidden/owned by Aura for the live USB2 CDC proxy,
                # while preserving atc-phy%d, acio%d, acio-cpu%d, dart-acio%d, apciec%d, and hpm%d
                # so Mu + AppleTypeC + AppleUsb4 can run 40 Gbps USB4/XDomain on the high-speed
                # lanes without touching USB2PHY or PIPEHANDLER.
                chosen = self.adt["/chosen"]
                chosen._properties["aura,proxy-usb4-port-mask"] = 1 << idx
                chosen._types["aura,proxy-usb4-port-mask"] = (Int32ul, False)
                print(f"Windows USB {self.windows_usb}: sharing proxy port {idx} "
                      f"(Aura owns USB2/usb-drd{idx}, guest gets USB4/acio{idx})")
                prefixes = ("/arm-io/dart-usb%d",
                            "/arm-io/usb-drd%d",
                            "/arm-io/atc%d-dpxbar",
                            "/arm-io/atc%d-dpphy",
                            "/arm-io/atc%d-dpin0",
                            "/arm-io/atc%d-dpin1",
                           )
            else:
                prefixes = ("/arm-io/dart-usb%d",
                            "/arm-io/atc-phy%d",
                            "/arm-io/usb-drd%d",
                            "/arm-io/acio%d",
                            "/arm-io/acio-cpu%d",
                            "/arm-io/dart-acio%d",
                            "/arm-io/apciec%d",
                            "/arm-io/dart-apciec%d",
                            "/arm-io/apciec%d-piodma",
                            "/arm-io/i2c0/hpmBusManager/hpm%d",
                            "/arm-io/i2c0/hpmBusManager1/hpm%d",
                            "/arm-io/i2c3/hpmBusManager0/hpm%d",
                            "/arm-io/nub-spmi-a0/hpm%d",
                            "/arm-io/nub-spmi-a1/hpm%d",
                            "/arm-io/atc%d-dpxbar",
                            "/arm-io/atc%d-dpphy",
                            "/arm-io/atc%d-dpin0",
                            "/arm-io/atc%d-dpin1",
                            "/arm-io/atc-phy%d",
                           )
            for prefix in prefixes:
                name = prefix % idx
                print(f"Removing ADT node {name}")
                try:
                    del self.adt[name]
                except KeyError:
                    pass

            target = f"atc{idx}"
            for node in self.adt["/arm-io"]:
                if not node.name.startswith("display-crossbar"):
                    continue
                endpoints = node.getprop("dfp-endpoints", [])
                if target in endpoints:
                    node.dfp_endpoints = [name for name in endpoints if name != target]
                    print(f"Removing display endpoint {target} from {node._path}")

        if self.wdt_cpu is not None:
            name = f"/cpus/cpu{self.wdt_cpu}"
            print(f"Removing ADT node {name}")
            try:
                del self.adt[name]
            except KeyError:
                pass

        if not self.smp:
            for cpu in list(self.adt["cpus"]):
                if cpu.state != "running":
                    print(f"Removing ADT node {cpu._path}")
                    try:
                        del self.adt["cpus"][cpu.name]
                    except KeyError:
                        pass

    def set_bootargs(self, boot_args):
        if "-v" in boot_args.split():
            self.tba.video.display = 0
        else:
            self.tba.video.display = 1
        print(f"Setting boot arguments to {boot_args!r}")
        self.tba.cmdline = boot_args

    def unmap_carveouts(self):
        print(f"Unmapping TZ carveouts...")
        carveout_p = self.p.mcc_get_carveouts()
        while True:
            base = self.p.read64(carveout_p)
            size = self.p.read64(carveout_p + 8)
            if not base:
                break
            print(f"  Unmap [{base:#x}..{base + size - 1:#x}]")
            self.del_tracer(irange(base, size), "RAM-LOW")
            self.del_tracer(irange(base, size), "RAM-HIGH")
            carveout_p += 16

    def enable_time_stealing(self):
        self.p.hv_set_time_stealing(True)

    def disable_time_stealing(self):
        self.p.hv_set_time_stealing(False)


    def load_raw(self, image, entryoffset=0x800, use_xnu_symbols=False, vmin=0):
        if self.windows:
            self._validate_windows_n1_ready()
            self._windows_adt_blob()
        sepfw_start, sepfw_length = self.u.adt["chosen"]["memory-map"].SEPFW
        tc_start, tc_size = self.u.adt["chosen"]["memory-map"].TrustCache
        if hasattr(self.u.adt["chosen"]["memory-map"], "preoslog"):
            preoslog_start, preoslog_size = self.u.adt["chosen"]["memory-map"].preoslog
        else:
            preoslog_size = 0

        image_size = align(len(image))
        sepfw_off = image_size
        image_size += align(sepfw_length)
        preoslog_off = image_size
        image_size += preoslog_size
        self.bootargs_off = image_size
        bootargs_size = 0x4000
        image_size += bootargs_size
        self.windows_nvstore_pa = 0
        self.windows_nvstore_size = 0
        nvstore_off = 0
        nvstore_size = 0
        if self.windows:
            nvstore_off = align_up(image_size, 0x10000)
            nvstore_size = 0x80000
            image_size = nvstore_off + nvstore_size

        print(f"Total region size: 0x{image_size:x} bytes")

        t8152 = self.windows and getattr(self, "windows_t8152", False)
        if t8152:
            # The guest owns exactly its window; nothing of aura's heap (region-id-353).
            ram_lo, ram_hi = self.windows_guest_ram
            if self.p.hv_windows_guest_ram(ram_lo, ram_hi - ram_lo, self.u.heap_top) != 0:
                raise RuntimeError("resident refused the T8152 guest RAM window (see its console)")
            self.phys_base = phys_base = guest_base = ram_lo
        else:
            self.phys_base = phys_base = guest_base = self.u.heap_top
        self.ram_base = self.phys_base & ~0xffffffff
        self.ram_size = self.u.ba.mem_size_actual
        guest_base += 16 << 20 # ensure guest starts within a 16MB aligned region of mapped RAM
        self.adt_base = guest_base
        guest_base += align(self.u.ba.devtree_size)
        tc_base = guest_base
        guest_base += align(tc_size)
        if self.windows:
            # Arm UEFI runtime regions require 64-KiB alignment.
            guest_base = align_up(guest_base, 0x10000)
        self.guest_base = guest_base
        if self.windows and nvstore_size:
            self.windows_nvstore_pa = guest_base + nvstore_off
            self.windows_nvstore_size = nvstore_size
        mem_top = ram_hi if t8152 else self.u.ba.phys_base + self.u.ba.mem_size
        mem_size = mem_top - phys_base
        if self.windows and (entryoffset < 0 or entryoffset >= len(image) or entryoffset % 4 or
                             guest_base + image_size > mem_top or mem_size <= 0):
            raise ValueError("Mu payload/entry does not fit the guest memory range")
        if self.windows and self.windows_memory_guard is not None:
            from ..windows import validate_reserved_layout
            validate_reserved_layout(self.windows_memory_guard, {
                "heap_top": phys_base, "adt_base": self.adt_base, "trust_base": tc_base,
                "guest_base": guest_base, "bootargs": guest_base + self.bootargs_off,
                "image_end": guest_base + image_size})

        print(f"Physical memory: 0x{phys_base:x} .. 0x{mem_top:x}")
        print(f"Guest region start: 0x{guest_base:x}")
        
        self.entry = guest_base + entryoffset

        print(f"Adjusting addresses in ADT...")
        self.adt["chosen"]["memory-map"].SEPFW = (guest_base + sepfw_off, sepfw_length)
        self.adt["chosen"]["memory-map"].TrustCache = (tc_base, tc_size)
        self.adt["chosen"]["memory-map"].DeviceTree = (self.adt_base, align(self.u.ba.devtree_size))
        self.adt["chosen"]["memory-map"].BootArgs = (guest_base + self.bootargs_off, bootargs_size)
        if hasattr(self.u.adt["chosen"]["memory-map"], "preoslog"):
            self.adt["chosen"]["memory-map"].preoslog = (guest_base + preoslog_off, preoslog_size)
        if hasattr(self.u.adt["chosen"]["memory-map"], "Kernel_mach__header"):
            self.adt["chosen"]["memory-map"].Kernel_mach__header = (guest_base, 0)

        def remove_oslog(node):
            names = node.segment_names.split(";")
            try:
                idx = names.index("__OS_LOG")
            except ValueError:
                return
            print(f"Removing __OS_LOG from {node.name}")
            names = names[:idx] + names[idx + 1:]
            node.segment_names = ";".join(names)
            node.segment_ranges = node.segment_ranges[:idx * 32] + node.segment_ranges[32 + idx * 32: ]

        for node in self.adt["/arm-io"]:
            if hasattr(node, "segment_names"):
                remove_oslog(node)
            for nub in node:
                if hasattr(nub, "segment_names"):
                    remove_oslog(nub)

        if self.windows:
            self._windows_adt_blob()

        print(f"Mapping guest physical memory...")
        if t8152:
            # Exactly the window: no RAM-LOW, nothing above it, no carve-out to unmap.
            self.add_tracer(irange(ram_lo, ram_hi - ram_lo), "RAM-HIGH", TraceMode.OFF)
        else:
            self.add_tracer(irange(self.ram_base, self.u.ba.phys_base - self.ram_base), "RAM-LOW", TraceMode.OFF)
            self.add_tracer(irange(phys_base, self.u.ba.mem_size_actual - phys_base + self.ram_base), "RAM-HIGH", TraceMode.OFF)
            self.unmap_carveouts()

        print(f"Loading kernel image (0x{len(image):x} bytes)...")
        if self.windows:
            # A WinPE RAM disk can exceed the whole proxy heap and is commonly
            # already compressed. Bound both staging memory and each transfer.
            chunk_size = 16 * 1024 * 1024
            for offset in range(0, len(image), chunk_size):
                self.u.compressed_writemem(guest_base + offset, image[offset:offset + chunk_size], True)
        else:
            self.u.compressed_writemem(guest_base, image, True)
        self.p.dc_cvau(guest_base, len(image))
        self.p.ic_ivau(guest_base, len(image))

        print(f"Copying SEPFW (0x{sepfw_length:x} bytes)...")
        self.p.memcpy8(guest_base + sepfw_off, sepfw_start, sepfw_length)

        print(f"Copying TrustCache (0x{tc_size:x} bytes)...")
        self.p.memcpy8(tc_base, tc_start, tc_size)

        if hasattr(self.u.adt["chosen"]["memory-map"], "preoslog"):
            print(f"Copying preoslog (0x{preoslog_size:x} bytes)...")
            self.p.memcpy8(guest_base + preoslog_off, preoslog_start, preoslog_size)

        print(f"Setting up bootargs at 0x{guest_base + self.bootargs_off:x}...")

        self.tba.mem_size = mem_size
        self.tba.phys_base = phys_base
        self.tba.virt_base = 0xfffffe0010000000 + (phys_base & (32 * 1024 * 1024 - 1))
        self.tba.devtree = self.adt_base - phys_base + self.tba.virt_base
        self.tba.top_of_kernel_data = guest_base + image_size

        if use_xnu_symbols == True:
            self.sym_offset = vmin - guest_base + self.tba.phys_base - self.tba.virt_base

        if self.tba.revision <= 1:
            self.iface.writemem(guest_base + self.bootargs_off, BootArgs_r1.build(self.tba))
        elif self.tba.revision == 2:
            self.iface.writemem(guest_base + self.bootargs_off, BootArgs_r2.build(self.tba))
        elif self.tba.revision == 3:
            self.iface.writemem(guest_base + self.bootargs_off, BootArgs_r3.build(self.tba))

        if self.u.cpu_features.apple_sysregs_unlocked:
            print("Setting secondary CPU RVBARs...")
            rvbar = self.entry & ~0xfff
            for cpu in self.adt["cpus"]:
                if cpu.state == "running":
                    continue
                addr, size = cpu.cpu_impl_reg
                print(f"  {cpu.name}: [0x{addr:x}] = 0x{rvbar:x}")
                self.p.write64(addr, rvbar)

    def _load_macho_symbols(self):
        self.symbol_dict = self.macho.symbols
        self.symbols = [(v, k) for k, v in self.macho.symbols.items()]
        self.symbols.sort()

    def load_macho(self, data, symfile=None):
        if isinstance(data, str):
            data = open(data, "rb")

        self.xnu_mode = True

        self.macho = macho = MachO(data)
        if symfile is not None:
            if isinstance(symfile, str):
                symfile = open(symfile, "rb")
            syms = MachO(symfile)
            macho.add_symbols("com.apple.kernel", syms)

        self._load_macho_symbols()

        def patch_m3_regs(data, fileoff):
            inst = 0xd503201f # noop

            a = array.array("I", data)

            # search for msr instructons with following system regs:
            # - AGTCNTRDIR_EL12 (s3_4_c15_c14_6)
            # - AHCR_EL2 (s3_4_c15_c12_1)
            p = 0
            while (p := data.find(b"\x1c\xd5", p)) != -1:
                if (p & 3) != 2:
                    p += 1
                    continue

                # mask source register from msr opcode
                opcode = a[p // 4] & ~0x1f
                if opcode == 0xd51cfec0 or opcode == 0xd51cfc20:
                    off = fileoff + (p & ~3)
                    if off >= 0xbfcfc0:
                        print(f"  0x{off:x}: 0x{opcode:04x} -> noop(0x{inst:x})")
                        a[p // 4] = inst
                p += 4

            # search for mrs instructons with following system regs:
            # - AHCR_EL2 (s3_4_c15_c12_1)
            p = 0
            while (p := data.find(b"\x3c\xd5", p)) != -1:
                if (p & 3) != 2:
                    p += 1
                    continue

                # mask source register from msr opcode
                opcode = a[p // 4] & ~0x1f
                if opcode == 0xd53cfc20:
                    off = fileoff + (p & ~3)
                    if off >= 0xbfcfc0:
                        print(f"  0x{off:x}: 0x{opcode:04x} -> noop(0x{inst:x})")
                        a[p // 4] = inst
                p += 4

            return a.tobytes()

        chip_id = self.u.adt["/chosen"].chip_id
        do_patch_m3_regs = chip_id in (0x8122, 0x6030, 0x6031, 0x6032, 0x6034)

        def load_hook(data, segname, size, fileoff, dest):
            if segname != "__TEXT_EXEC":
                return data

            print(f"Patching segment {segname}...")
            if self.emulate_sprr:
                data = patch_text_sprr_emu(data, log=print)
            if do_patch_m3_regs:
                data = patch_m3_regs(data, fileoff)
            print("Done.")
            return data

        if self.emulate_sprr or do_patch_m3_regs:
            image = macho.prepare_image(load_hook)
        else:
            image = macho.prepare_image()
        self.load_raw(image, entryoffset=(macho.entry - macho.vmin), use_xnu_symbols=self.xnu_mode and symfile is not None, vmin=macho.vmin)

    def update_pac_mask(self):
        tcr = TCR(self.u.mrs(TCR_EL12))
        valid_bits = (1 << (64 - tcr.T1SZ)) - 1
        self.pac_mask = 0xffffffffffffffff & ~valid_bits
        valid_bits = (1 << (64 - tcr.T0SZ)) - 1
        self.user_pac_mask = 0xffffffffffffffff & ~valid_bits

    def unpac(self, v):
        if v & (1 << 55):
            return v | self.pac_mask
        else:
            return v & ~self.user_pac_mask

    def load_system_map(self, path):
        # Assume Linux
        self.sym_offset = 0
        self.xnu_mode = False
        self.symbols = []
        self.symbol_dict = {}
        with open(path) as fd:
            for line in fd.readlines():
                addr, t, name = line.split()
                addr = int(addr, 16)
                self.symbols.append((addr, name))
                self.symbol_dict[name] = addr
        self.symbols.sort()

    def add_kext_symbols(self, kext, demangle=False):
        info_plist = plistlib.load(open(f"{kext}/Contents/Info.plist", "rb"))
        identifier = info_plist["CFBundleIdentifier"]
        name = info_plist["CFBundleName"]
        macho = MachO(open(f"{kext}/Contents/MacOS/{name}", "rb"))
        self.macho.add_symbols(identifier, macho, demangle=demangle)
        self._load_macho_symbols()

    def _handle_sigint(self, signal=None, stack=None):
        self._sigint_pending = True
        self.interrupt()

    def interrupt(self):
        if self._in_handler:
            return

        # Kick the proxy to break out of the hypervisor
        self.iface.dev.write(b"!")

    def run_script(self, path):
        new_locals = runpy.run_path(path, init_globals=self.shell_locals, run_name="<hv_script>")
        self.shell_locals.clear()
        self.shell_locals.update(new_locals)

    def run_code(self, code):
        exec(code, self.shell_locals)

    def _validate_windows_n1_ready(self):
        if (self.windows_mtp != "disabled" or self.windows_mtp_attempted) and not self.windows_mtp_ready:
            raise RuntimeError("MTP handoff is incomplete; guest loading/entry is forbidden")
        if (self.windows_n1 != "disabled" or self.windows_n1_attempted) and not self.windows_n1_ready:
            raise RuntimeError("N1 handoff is incomplete; guest loading/entry is forbidden")

    def start(self):
        if self.windows:
            self._validate_windows_n1_ready()
            # Validate the final tree before device or page-table mutations.
            adt_blob = self._windows_adt_blob()
        print("Disabling other iodevs...")
        for iodev in IODEV:
            if iodev != self.iodev:
                print(f" - {iodev!s}")
                self.p.iodev_set_usage(iodev, 0)

        print("Doing essential MMIO remaps...")
        if not self.windows:
            self.map_essential()

        print("Updating page tables...")
        self.pt_update()

        if not self.windows:
            adt_blob = self.adt.build()
        print(f"Uploading ADT (0x{len(adt_blob):x} bytes)...")
        assert len(adt_blob) <= align(self.u.ba.devtree_size)
        self.iface.writemem(self.adt_base, adt_blob)

        print("Improving logo...")
        self.p.fb_improve_logo()

        print("Shutting down framebuffer...")
        self.p.fb_shutdown(True)

        if self.windows:
            pass  # Windows C entry owns SPRR/GXF and register routing.
        elif self.emulate_sprr:
            print("Enabling emulated SPRR/GXF...")
            self.p.hv_sprr_set_active(True)
        elif self.u.cpu_features.apple_sysregs_unlocked:
            print("Enabling SPRR...")
            self.u.msr(SPRR_CONFIG_EL1, 1)

            print("Enabling GXF...")
            self.u.msr(GXF_CONFIG_EL1, 1)

        # Flush redirected stdout before hv_start waits for the guest.
        print(f"Jumping to entrypoint at 0x{self.entry:x}", flush=True)

        restore = None
        if self.windows:
            restore = (self.iface.dev.timeout, signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGQUIT))
        try:
            self.iface.dev.timeout = None
            self.default_sigint = signal.signal(signal.SIGINT, self._handle_sigint)
            set_sigquit_stackdump_handler()
            if self.wdt_cpu is not None:
                result = self.p.hv_wdt_start(self.wdt_cpu)
                if self.windows and result != 0:
                    raise RuntimeError(f"Windows watchdog startup failed: {result}")
            self.started = True
            for cpu_node in list(self.adt["cpus"]):
                if cpu_node.state == "running":
                    break
            self.started_cpus[cpu_node.cpu_id] = (getattr(cpu_node, "die_id", 0), cpu_node.cluster_id, cpu_node.cpu_id)
            self.sysreg[cpu_node.cpu_id] = {}
            if self.windows:
                self.windows_fatal_lines = []
                self.windows_exit_breaks = 0
                self.windows_nvme_console = None
                self.iface.tty_line_hook = self._windows_tty_line
                result = self._windows_hv_start()
            else:
                result = self.p.hv_start(self.entry, self.guest_base + self.bootargs_off)
            if self.windows and self.windows_abort_reason is not None:
                raise WindowsGuestAborted(f"Windows guest aborted: {self.windows_abort_reason}")
            return result
        finally:
            if restore is not None:
                self._windows_start_finish(restore)

    def _windows_start_finish(self, restore):
        """start()'s cleanup for a Windows guest.  It never raises: on a link that went away
        (a carrier reset, a cable pull) pyserial's timeout setter reconfigures the dead port and
        raises SerialException, which would replace start()'s own exception (the exit timeout
        run_guest turns into the NVMe verdict)."""
        self.iface.tty_line_hook = None
        self.started = False
        signal.signal(signal.SIGINT, restore[1])
        signal.signal(signal.SIGQUIT, restore[2])
        try:
            self.iface.dev.timeout = restore[0]
        except OSError as exc:
            self.log(f"Windows guest exit: could not restore the link timeout ({exc!r}); the "
                     "link to the carrier is probably gone")

from .. import trace
