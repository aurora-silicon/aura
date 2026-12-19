# macOS under SPTM virtualization from the ESP

`SPTM_VIRT_ESP=1` adds an ESP loader for the M5 Pro (T6050). It reads stock
firmware files supplied by the machine's owner, checks the manifest's sizes and
SHA-256 hashes, lays them out using the same plan as `run_guest_sptm.py`, and
enters the virtualized SPTM. No firmware binaries belong in this repository.

This series depends on the public T6050 Linux/storage series for the shared
ANS, RTKit, SART, PCIe and boot-window infrastructure. Apply that dependency
when building the combined ESP path; do not replay duplicate shared helpers.

## Build

```sh
CARGO_PROFILE_RELEASE_OPT_LEVEL=z make USE_CLANG=1 BUILDSTD=1 CHAINLOADING=1 ESP_STAGE2=1 DEBUGUSB_PROXY=1 SPTM_VIRT=1 SPTM_VIRT_ESP=1 EXTRA_CFLAGS=-Oz
```

For a plain boot using an existing trace manifest, set these build overrides:
`EXTRA_CFLAGS="-Oz -DSPTM_VIRT_ESP_TRACE=0 -DSPTM_VIRT_ESP_WAKE_S=0 -DSPTM_VIRT_ESP_GO_COUNT=0"`.
This suppresses instrumentation and aura's timed-wake/stop settings. It does not
establish that full macOS sleep or wake works.

### GPU trace settings

An ESP boot takes its trace settings from `EXTRA_CFLAGS`. For example,
`-DSPTM_VIRT_ESP_TRACE=0x40 -DSPTM_VIRT_GPU_STOP_SECS=260 -DSPTM_VIRT_GPU_PRINT_MAX=200`
parks on the first GPU access at least 260 seconds after the initial access.
`SPTM_VIRT_GPU_STOP_BOOT_SECS`, `_STOP_MSG`, `_RING_MIB` and `_PMP` correspond
to the host's `AURA_GPU_*` settings. The default GPU ring is 64 MiB and falls
back to 16 MiB if the allocation fails. The bounded ANE trace retains its own
16 MiB setting.

The full GPU window can include DART setup traffic and fault XNU at boot.
To trace selected pages, pass a comma-separated list of 16 KiB-aligned
offsets from `sgx` reg 0 in `SPTM_VIRT_GPU_HOP_PAGES`. An optional
`SPTM_VIRT_GPU_ASC_PAGE` names the offset from each GPU ASC's reg 0.
PMP hooks default off in this mode. The limit is ten ranges, including
both ASCs when requested and three PMP ranges if enabled.

Queue decoding is opt-in. Only the T6050 host-port format has been tested.
`SPTM_VIRT_GPU_HOST_PORT` gives the offset of the tag in `sgx` reg 0.
The tag and the following payload must both lie in a hooked window.
Without this option the tracer records raw accesses and skips queue decoding.
These extra flags select the pages and port observed on the T6050 workload.

```text
-DSPTM_VIRT_GPU_HOP_PAGES=0x4000,0x20000,0xd04000,0xd10000,0xe80000
-DSPTM_VIRT_GPU_ASC_PAGE=0x8000
-DSPTM_VIRT_GPU_HOST_PORT=0x4090
```

With that decoder enabled, `-DSPTM_VIRT_GPU_PARK_ARM_SECS=170` counts
kicks on rings configured at least 170 seconds after the first GPU access.
Add `-DSPTM_VIRT_GPU_PARK_KICKS=170` to park on their 170th kick. With
`-DSPTM_VIRT_GPU_PARK_BURST=2`, the same count applies within the second
large burst. A quiet gap of `SPTM_VIRT_GPU_PARK_GAP_MS` (1500 ms) ends
a burst. The trigger must be at least `SPTM_VIRT_GPU_PARK_BIG` (100), the
minimum number of kicks in a large burst. The time park remains a fallback.

After the park, check the held-core mask before reading memory.
`proxyclient/tools/sptm_guest_session.sh` dumps the raw ring in slot
order with the record count, write head and retained prefix in the metadata.
The record layout and wrap calculation are next to `struct gpu_rec` in
`src/sptm_virt_gpu.c`. The separate queue table holds up to 768 distinct
tag and payload pairs, in the order first seen.

## Bundle

`tools/esp-macos/make_bundle.py` takes the stock images, their BuildIdentity,
and a live ADT for the debug port's nodes and PHYs. Supply the target ESP's
PARTUUID explicitly with `--esp-partuuid`; there is no machine-specific default.
The tool writes a staging directory, leaving the disk untouched:

```text
aurora/stage2-macos.bin     aura + macos=<PARTUUID>;aurora/macos;<manifest SHA-256>
aurora/macos/manifest.txt   sizes, hashes, segments, patches, hidden nodes, S2R settings
aurora/macos/              stock SPTM, TXM, kernelcache, trustcache and exclave files
```

The manifest's trace and S2R flags are explicit capture settings. Instrumentation
can affect the guest; successful plain boots do not qualify every hook set.
`tests/python/test_esp_macos.py` contains the C/Python planner comparison.

On a Mac whose Stage 1 lives in a separate stub volume group, pass `--root-from <file>`
with the target volume group's `/chosen` root properties (`boot-uuid`,
`apfs-preboot-uuid`, `boot-objects-path`, `root-snapshot-name`, `boot-manifest-hash`, and
optional `asmb/lp-spih`). On a Mac without ExclaveOS, or when the stub's boot credentials
do not cover the target's exclave image, pass `--no-exclave` (which omits cL4 and hides
exclave ADT nodes discovered from the supplied ADT).

## Select and boot

Installation is separate from selection. On the target Linux system, the
installer takes `--esp <mountpoint> --partuuid <uuid> [--dry-run] <staging>`.
It checks the partition, manifest and copied files. It never writes APFS.

The enrolled M5 Stage 1 used during validation did **not** consume `aura-try`.
Do not rely on `arm_trial.sh` for an unattended M5 boot. The validated entry
route is a host chainload caught in the existing Stage 2's DebugUSB window,
with `nvme.adopt=live-rtkit-v1` and `aura.host-window=done`. It leaves the ESP
unchanged and returns to the recorded default Linux boot after the session.
A different enrolled Stage 1 needs its own selection-path qualification.

The loader stages files below MTE tag storage, preserves iBoot's end of RAM
from ADT region-id-24, and reads that value without assuming 8-byte alignment.
After using NVMe it disables the controller and quiesces both sides of RTKit
for XNU's ANS handoff. Failure before entry returns to the proxy. The tested
T6050 watchdog layout does not support the trial watchdog, so a host-controlled
reset is required for a stalled session.

macOS reaches loginwindow and SSH on qualified ESP images. A timer commit/wake
capture is distinct from full macOS wake: sleep-entry ACC rail-gating timeouts
and full wake remain under investigation. No full-wake claim is made here.
