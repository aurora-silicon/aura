# Startup and recovery options

Configured Stage 1 images boot their selected Stage 2 immediately by default.
`tools/fill_stage1_config.py` sets the proxy window to zero unless
`--window-ms` explicitly requests a development interception window.
Changing this default does not modify an already enrolled boot object:
configure and enroll a new Stage 1 to replace an older 15-second window.

The boot-argument tokens are matched exactly:

- `aura-debug` selects DebugUSB early and prevents CDC from taking its carrier.
- `aura-proxy` makes Stage 1 wait up to 15 seconds for a host. A host that
  connects gets the proxy; otherwise Stage 1 boots its Stage 2 as normal. An
  ESP-loaded Stage 2 ignores it.
- An `aura-proxy` file at the root of the ESP Stage 1 boots from does the same,
  so a development Mac can be switched from Linux without touching Stage 1 or
  NVRAM: `touch <esp>/aura-proxy` to turn it on, `rm <esp>/aura-proxy` to turn
  it off. Without either, Stage 1 boots straight through.

- `aura-console` keeps the debug UART as the OS console (see below) without
  the rest of `aura-debug`. `aura-debug` keeps it too.

The options may be combined. `aura-debug` alone does not request a proxy pause.
When no payload starts, a Stage 1 reboots; one built with `LAB_PROXY=1` falls
back to the proxy instead, and also opens a 10 second window for a host after
a boot that stopped before an OS (see `docs/secure-boot.md`).

The `tso=` payload setting controls the Mach-O handoff's TSO setup.

## Which Stage 2 boots

Stage 1 looks for its Stage 2 in one session with the SSD. `aura-try`, at the root of the
ESP, names an image to boot once, and is marked as spent before that image is read. If it is
armed and its image can be read, Stage 1 boots that image. Otherwise it reads the configured
file.

Unless that was a trial, the spare comes next: `<configured path>.prev`, where updaters
keep the image from before the last update.

| the file read | the spare | what boots |
|---|---|---|
| has an image | not read | this file |
| has no image | has an image | the spare |
| is missing, empty, over 256 MiB or ends early | has no image | nothing |
| is damaged in another way | has no image | this file, as it is |
| SSD error, or two files fit the name | not read | nothing |

A file has an image if it starts like one of aura or m1n1 and is not shorter than the
footprint in its load header. A Mach-O has to be well-formed. Stage 1 cannot see more than
that: wrong bytes in the middle go unnoticed, and so does a cut in what follows the image: the
device trees, the U-Boot or Linux. A trial image is not judged, since the next boot is a normal
one.

After an SSD timeout, Stage 1 restarts the SSD once and reads again, without a trial. On M4
and later it cannot do that: nothing boots, and the Mac restarts after 10 s. What it has read
must then pass the signature check, if there is one, and fit into memory. If a trial image
does not, the table applies. Any other image is not replaced: nothing boots.

When the spare boots, `/chosen/aurora,stage2-spare` holds its path, and Stage 1's log says
`no whole image in the configured file`. Stage 1 repairs nothing: put a good image back
under the configured name.

## CTXR execute window

There is no option for this. On a machine whose secondaries are confined, aura
runs the OS inside the armed window and publishes the same base and size in
`/chosen/aurora,ctxr-exec-window` and `/chosen/linux,exec-window`.
With no usable window it does not start the OS. Elsewhere nothing changes.
[The boot object notes](macho-boot-object.md#running-the-os) say what it needs.

## Sleep and CPU power-off for an OS at EL2

There is no option for this. An OS that aura starts at EL2 has no monitor below
it, so it powers cores off and suspends the system itself. From M4 on, the Neo's
A18 Pro included, iBoot locks every core's reset vector to the boot object, so each
core then restarts inside aura. On those chips kboot publishes
`/chosen/aurora,s2r-mailbox`, the physical address of a 32-byte mailbox in aura's
image:

- a secondary comes back through its spin-table release address, which still holds
  the OS's;
- the boot core jumps to the resume address the OS left in the mailbox, at EL2 with
  the MMU and caches off and interrupts masked, or reboots if the OS left none.

The CPUs keep `spin-table`. The property says they can power off and come back:
Linux with the T8140 sleep series gives them its parking spin table then, and an OS
that doesn't know the property ignores it. Whether to deep-sleep is the OS's choice.
Once the mailbox is published, reset paths don't print, since the OS owns the UART
and the display. The mailbox sits in aura's image, which kboot reserves anyway, so it
takes no memory of its own. On A7 to M3 RVBAR isn't locked, so nothing is published,
and a guest at EL1 gets nothing.

## Hibernation layout (`hib=1`, T6040, T8103, T8112, T8142, and opt-in T6041 and T8132)

A hibernation image restores every page the OS saved to the frame it came from, so the
boot that resumes it must give the OS the same RAM and keep the same ranges from it.
On T6040 and T8142, the hibernation layout is on by default on a production Stage 2, so
Linux can hibernate without a test payload line. On T8103 and T8112, a production Stage 2
preserves the existing default (no reservation) unless the target device tree declares
hibernation support (`apple,wd1-hibernation-backstop` on an enabled watchdog node) or
`hib=1` is set explicitly. On T6041 and T8132, the layout remains opt-in via `hib=1` in ESP Stage 2
(an ordinary Stage 2 boot with no `hib=` line, or with `hib=0`, does not request it, and
non-Stage 2 builds leave both off). `hib=0` always turns it off. In Stage 2's own lines
(Stage 1 does not hand it on), `hib=1` asks kboot for the fixed layout on T6040, T6041
and T8132 (ESP Stage 2), T8103, T8112, and T8142 and also keeps the boot watchdog armed across the
hand-off of a resume boot:

- on CTXR-confined chips (T6040, T6041 and T8132 in ESP Stage 2, and T8142), the CTXR exec window is
  the part of CTXR_D that every placement of the boot object arms above aura's slot, at
  the same address on every boot (on the J616s, J616c, and J815 with the installer's
  padding: 96 MiB at 0x10008200000); T8103 and T8112 have no CTXR exec window;
- everything from the start of RAM up to a fixed end is kept from the OS, except any
  CTXR exec window;
- the device tree the OS is started with is copied, last, into a 2 MiB slot 320 MiB
  above the 32 MiB aligned start of RAM on T6040, T6041 and T8132 (128 MiB slot-and-heap span,
  ending at +448 MiB), 192 MiB above it on T8103 and T8112 (64 MiB slot-and-heap span,
  ending at +256 MiB), or 432 MiB above it on T8142 (80 MiB slot-and-heap span, ending at
  +512 MiB at the upper bound of ADT `region-id-45`), and the heap restarts right above
  the slot;
- `/chosen/aura,hibernate-layout` holds the start of RAM and the fixed end,
  `/chosen/aura,hibernate-dt` the slot.

iBoot loads the boot object at a different address on every boot, anywhere from 16 to
48 MiB above the 32 MiB aligned start of RAM, and the window above aura's slot moves
with it. The fixed window does not: a kernel that a loader places at its lowest free
2 MiB lands at the same address on every boot. Each boot checks the fixed window
against what CTXR_D arms; when it does not fit, the OS gets the window above aura's
slot and kboot gives no layout. aura's own image, with its spin tables and its S2R
mailbox, still moves with the object, inside the kept range: Linux uses the release
addresses only when it starts, and a restored kernel reads this boot's mailbox from the
tree in the slot.

The fixed layout targets the standard Stage 2 to U-Boot chain, where Stage 2's heap
before `kboot_prepare_dt()` is only a few MiB and stays well below the +320 MiB slot
across all KASLR placements (iBoot's `region-id-46` ceiling sits at +496 MiB, 48 MiB
above the +448 MiB end of the fixed 128 MiB slot-and-heap range). Direct `boot=` loads
the compressed kernel, inflated kernel image, and initramfs into `heapblock` before
`kboot_prepare_dt()`, so a large kernel/initrd pair can push the heap past the fixed
slot and cause kboot to refuse the layout (`the heap reaches the fixed slot`).

kboot refuses the layout, says why, and boots without it when the window is not the
fixed one or is not below the slot, or when aura, the boot arguments, what iBoot and
Stage 1 placed, or the heap reach the slot, or when the fixed range meets a carveout or
a firmware range. Without the properties Linux refuses to hibernate. `hib=0` turns the
layout off (and on T6041 and T8132 omitting `hib=` leaves it off) and leaves the window as it was
without a fixed layout.

## DebugUSB interception (development builds)

A build made with `DEBUGUSB_PROXY=1` also opens the 15 second `aura-proxy`
window when the boot was started by a VDM `macvdmtool reboot debugusb` and a
host is reading the DockChannel console (kisd, for example). That gives a way
back into a Mac whose Stage 2 or kernel hangs, without the ESP file or NVRAM.
It logs `aura: debugusb boot, opening proxy window`.

The signal is the DockChannel TX FIFO. Nothing on the SoC drains it: without a
reader on the dock side it only fills, so its free space plus every byte this
stage has written stays at the free space it had when the stage started. A
debugusb host reads the console out, which breaks that sum by the size of the
log. A byte waiting on the RX side (a catcher sending NOPs) counts as well. The
check is two register reads, so a normal boot does not wait for it. A Mac
without a DockChannel UART never sees it.

The window opens after the payload scan and before NVMe is touched, in Stage 1
and in a Stage 2 built with the flag. It runs once per chain: a Stage 1 that
offered any window passes `aura.host-window=done` to the next stage, and a
Stage 2 started with a live ANS session from Stage 1 skips it too. A debugusb
boot with a reader attached therefore takes 15 seconds longer when no host
claims the window. Without the flag nothing changes.

This is for lab Macs only. Nobody authenticates the host: anyone with a USB-C
cable and a second Mac can send the VDM, read the console and take the proxy,
which can read and write memory and the internal disk before the OS starts.
A Stage 2 built with the flag opens the window behind any Stage 1 that did not
offer one, a release Stage 1 included, as long as no stage enforces. No
distribution builds with it. Leave it out of any Stage 2 for a Mac other people
can reach.

## The debug UART is the OS console on debug boots only

The Apple device trees set `/chosen/stdout-path = "serial0"`: the Samsung UART
on M1 and M2 laptops, the DockChannel UART on the MacBook Neo. Both are
reachable only from a debug host over a VDM `debugusb` link. Linux makes the
`stdout-path` UART a console when its command line has no `console=`, and
Plymouth, finding a serial console, drops to text mode (ttyDC0 on the Neo,
ttySAC0 on M1/M2).

kboot therefore removes `stdout-path` and `linux,stdout-path` when they name an
`apple,s5l-uart` or `apple,dockchannel-uart` node, unless this is a debug boot:

- `aura-debug` or `aura-console` in the boot arguments;
- a Stage 1 built with `DEBUGUSB_PROXY=1` saw a debugusb host reading the
  DockChannel console (see below). It passes `aura-console` to the next stage
  and logs `chainload: debugusb host, the OS keeps the debug console`;
- `chosen.aura,serial-console=1` in the aura configuration, or a config line
  that sets `chosen.stdout-path` itself.

`chosen.aura,serial-console=0` removes it on every boot. The UART node stays,
so `console=ttyDC0` (or `console=ttySAC0`) on the kernel command line still
works. kboot logs `FDT: removed chosen.stdout-path (debug UART, not a debug
boot)` or `FDT: keeping chosen.stdout-path on the debug UART (<reason>)`. A
`stdout-path` to any other node is left alone. The J616s and J614s device trees
set none.

## External displays on the M4 (T8132)

On the J713, iBoot starts both external display coprocessors, dcpext0 and
dcpext1, and leaves them quiesced with their DARTs set up. A kernel that drives
external displays adopts them as they are. kboot hands each controller over by
default, on any T8132 machine, when it passes the checks below; the board is not
checked (`chosen.aurora,t8132-dcpext=0` in the aura configuration turns that off;
the option's older name, `aurora,j713-dcpext`, still works where the new one is not
set). The option is for firmware older than 27. With firmware 27 the controllers are
handed over another way, which does not read it, so `=0` changes nothing there.
On a T8132 other than the J713, the internal display handoff it needs is itself
limited (firmware 26.6.2 and an internal panel). To hand a controller over, kboot
reserves its firmware memory (the OS log segment by physical address, as for the
internal DCP), publishes the firmware UUID and marks the node
`apple,t8132-dcpext-firmware-ready`. The node's status is left as the kernel's
tree has it (current J713 trees mark it `okay`).

The marker is meant for a kernel that has the T8132 external display driver
(`CONFIG_DRM_APPLE_DCP_T8132`). A kernel with the Apple display gate but without
that driver still enables the controllers' Type-C routes from the marker, and
nothing then adopts them, so its USB-C port controller can wait for them; turn the
handoff off with `=0` for such a kernel.

A controller is handed over only when:

- the internal display was handed over too, so an external display never costs
  the panel;
- its device-tree node is an `apple,t8132-dcpext` with status absent, `okay`,
  `ok` or `disabled`;
- iBoot left it powered: DISPEXTn SYS and FE on, and its CPU domain on or
  targeted on with hardware gating it while idle.

PMGR is only read. The CPU domain and the controller are left to the kernel.
With the line present the value must be exactly `1`; any other value turns the
handoff off. Without the line, the handoff is on. When it is off, or when
any check fails, nothing is reserved for that controller and a marker already
in the tree is removed. When a config line was lost (for example, the config had
too many `chosen` lines), the default does not apply, since an owner's `=0` may have
been the line lost.

kboot logs `FDT: 'dcpext0' firmware reserved, left to the kernel`, or the
reason followed by `kernel gate remains closed`.

## Common build profiles

Stage 1: `make RELEASE=1 CHAINLOADING=1 BUILTIN_LOGO=aurora`.
Stage 2: add `ESP_STAGE2=1` to that command. Preserve each stage before rebuilding.
A lab Stage 1 adds `LAB_PROXY=1`.
These profiles are shared across boards. The embedded ESP configuration is
consumed on every supported chip, and normal boot attempts its payload before
initializing the USB proxy. An explicit proxy request, or in a lab Stage 1 a
missing payload, starts the platform's USB transport; `aura-debug` retains DebugUSB instead.

The former Neo CDC/KIS make switches and Neo Stage 2 alias have been removed.
The raw image links both USB protocol engines; the PHY chooses the engine at
runtime. The native Aura image retains its native USB/DART implementation.
Physical register and firmware handoff differences remain runtime driver logic.

Cross-platform hardware qualification is required before replacing installed
boot objects; host tests and successful links do not establish that qualification.
