# Windows CSM ProMotion 120 Hz Display — Failure Modes (FM-01..FM-25)

This document enumerates the failure modes of the Aura EL2 standalone Glass7 CSM ProMotion 120 Hz display subsystem (`hv_csm_display`, `hv_csm_pmp`, `hv_csm_dcp_v14`, `hv_csm_dcp_v27`, and the `HV_CSM_CTL_OP_DISPLAY_*` HVC ABI) prior to implementation. Every failure mode listed below is guarded in production code and verified end-to-end by `tests/e2e/windows_csm_display_host.c`.

## Scope and Safety Invariants

- **Zero regression outside standalone CSM ProMotion**: `display_configure()` and `kboot` are untouched. Non-Windows builds, non-standalone boots, non-ProMotion SoCs (e.g. T8122), and external-only displays never advertise `HV_CSM_CTL_CAP_PROMOTION_120` and never touch PMP/DCP hardware.
- **Zero-copy GOP preservation**: `dart-disp0` SID 0 is walked strictly read-only to extract the existing `/vram` IOVA; SID 0 page tables are never mutated and no duplicate framebuffer is allocated.
- **Permanent retention**: Once PMP or DCP RTKit/DCPLink starts, neither coprocessor CPU is ever halted and no DMA buffer handed to PMP, DCP, or PIODMA is ever freed or unmapped until platform reset.
- **Fail-closed latch**: Any initialization or runtime protocol/watchdog failure latches the display subsystem into `FAILED`, stops all further RPCs, and leaves the active GOP framebuffer untouched.

---

## Enumerated Failure Modes

### FM-01: Caller / Platform Gate Rejection
- **Hazard**: Invoking `HV_CSM_CTL_OP_DISPLAY_INIT` (11), `HV_CSM_CTL_OP_DISPLAY_PRESENT` (12), or `HV_CSM_CTL_OP_DISPLAY_STATS` (13) on a non-ProMotion SoC (e.g. T8122), outside standalone Mu (`!hv_standalone_mu_active()`), before `HV_CSM_CTL_OP_PREPARE`, or from a secondary AP (`smp_id() != boot_cpu_idx`).
- **Required behavior**:
  - `HV_CSM_CTL_OP_QUERY` sets `HV_CSM_CTL_CAP_PROMOTION_120` (`BIT(7)`) **only** when `hv_standalone_mu_active() && hv_csm_display_available()`.
  - Ops 11..13 enforce `hv_csm_display_prepared()` (standalone Mu + CSM prepared + BSP + `hv_csm_power_prepared()` when `AURA_CSM_SMC` is enabled).
  - Rejected calls touch zero MMIO/DART/RTKit state, return `-EPERM` (ops 11..12) or disabled stats (op 13), and do **not** latch permanent failure for subsequent valid BSP calls.

### FM-02: PMGR Domain Inactive or `ps_disp_cpu` MIN Floor Readback Failure
- **Hazard**: One of the required PMGR domains (`ps_disp_sys`, `ps_disp_fe`, `ps_disp_cpu`, `ps_ans`, `ps_pmp`, `ps_pms_sram`) does not report `ACTUAL [7:4] == 0xf`, or writing `MIN [19:16] = 0xf` to `ps_disp_cpu` fails readback verification. Starting PMP without `ps_disp_cpu` MIN floor active causes PMP firmware to halt the live DCP CPU and blank the panel.
- **Required behavior**:
  - Verify `ACTUAL [7:4] == 0xf` on all 6 PMGR domains before any write.
  - Write `MIN [19:16] = 0xf` (preserving all other bits) on `ps_disp_cpu` and read back confirming `MIN [19:16] == 0xf` before touching PTD or PMP ASC.
  - Fail closed on mismatch without touching PMP SRAM, PTD, or PMP ASC.

### FM-03: PMP Already Running or Invalid PMP SRAM Header / UUID
- **Hazard**: PMP ASC already has `CPU_CONTROL_RUN` (`BIT(4)`) asserted, or PMP SRAM has wrong magic (`+0x204 != "uuid"`), wrong version (`+0x208 != 5`), or an unqualified firmware UUID at `+0x214` (expected `07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB` on T6031/T6034, `2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7` on T6030).
- **Required behavior**:
  - Abort before modifying SRAM or starting ASC; fail closed leaving GOP untouched.

### FM-04: Malformed, Truncated, Out-of-Bounds, or Bad-Width PMP TLV Bootargs
- **Hazard**: Bootargs region (`+0x22c` offset, `+0x230` size) is zero, exceeds 16 KiB, or overflows SRAM size; or the TLV stream has a truncated 8-byte header, a record whose length overruns the region, or a matched integer key (`BDID`, `DVID`, `DCAP`, `DCHD`, `PMC_`, `PMCX`, `CVAR`, `PMCV`, `PMCB`) with payload width `0` or `> 8`. Partial writes would corrupt PMP SRAM before aborting.
- **Required behavior**:
  - Two-pass pure validation and patching: Pass 1 checks the entire TLV stream without modifying a single byte; Pass 2 patches matched records (zero-extended LE `u64` truncated to record width) only when Pass 1 succeeds completely, preserving unknown records and duplicate keys.
  - Any Pass 1 failure leaves SRAM completely unmodified and fails closed.

### FM-05: PTD Seed Readback Mismatch, PMP Timeout, or Invalid ANS ACK Wait
- **Hazard**: Seeding `BIT_ULL(disp_bit) | BIT_ULL(ans_bit)` (`BIT_ULL(0x10) | BIT_ULL(0x21)` on T6031/T6034; `BIT_ULL(0x07) | BIT_ULL(0x10)` on T6030) into PTD target-write fails readback at PTD target-read before setting PMP `CPU_CONTROL_RUN`; or PMP EP `0x20` RPC handling fails (including `0x36` requiring exact `0x37ULL << 48` reply); or `PMP-STATUS & 1` times out (3 s); or `SOC-DEV-PS-ACK & BIT_ULL(disp_bit)` times out (1 s). Waiting on `ans_bit` (`0x21` on T6031) in ACK would falsely fail a healthy display boot.
- **Required behavior**:
  - Write and verify PTD seed readback before setting PMP `CPU_CONTROL_RUN`.
  - Serve EP `0x20` opcodes `0x10`, `0x12`, `0x14`, `0x30`, `0x32`, `0x34`, `0x36` (`0x36` -> `0x37ULL << 48`).
  - Wait bounded for `PMP-STATUS & 1` (3 s) and `SOC-DEV-PS-ACK & BIT_ULL(disp_bit)` (1 s) **only** — never wait on `ans_bit` in ACK.
  - If failure occurs after PMP ASC start, never halt PMP CPU and never free/unmap PMP buffers.

### FM-06: Stopped DCP CPU, Wrong DCP Firmware UUID, or Non-Internal Panel
- **Hazard**: Internal DCP CPU is halted (`CPU_CONTROL_RUN == 0`), `/arm-io/dcp/iop-dcp-nub` `uuid` does not match the qualified 14.7 firmware image (`F493F03E-CC40-3D89-9A08-5F259BA2B246` on T6031/T6034; `DDF38191-93B3-324A-BC8F-643006F5AC82` on T6030), or the machine lacks an internal ProMotion panel.
- **Required behavior**:
  - Strict read-only `probe()` rejects the device before advertising `HV_CSM_CTL_CAP_PROMOTION_120` or touching hardware.

### FM-07: Unsupported Pixel Depth, Invalid Geometry, or Non-Contiguous `/vram` in `dart-disp0` SID 0
- **Hazard**: Framebuffer depth is neither `30` (`l10r`) nor `32` (`BGRA`), geometry/stride is invalid, or `cur_boot_args.video.base` (`stride * height` bytes) is not contiguously mapped in `dart-disp0` SID 0 (e.g., missing page, discontiguous physical mapping, bypassed/unlocked stream, or bad TTBR).
- **Required behavior**:
  - Read-only walk of `dart-disp0` SID 0 (zero writes to SID 0 registers or page tables) confirming full contiguous physical coverage of `[fb_base, fb_base + fb_size)` and producing `fb_iova = vm_base | raw_iova`.
  - Reject with `-EINVAL` / `-ENODEV` on any gap, mismatch, or unsupported depth.

### FM-08: DCP RTKit Boot Failure or Physical `__OS_LOG` Carveout Handling
- **Hazard**: DCP RTKit fails to wake/boot within bounded retries, or DCP issues `RTKIT_EP_OSLOG` `OSLOG_TYPE_BUFFER_REQUEST` with the physical address of its `__OS_LOG` carveout (which is outside `dart-dcp` and would be rejected by plain `dart_translate_range()`), or requests an out-of-window physical address.
- **Required behavior**:
  - Register the ADT `/arm-io/dcp/iop-dcp-nub` `__OS_LOG` physical window via `rtkit_set_oslog_phys()` without enabling `windows_mode`.
  - Accept only physical `__OS_LOG` requests fully inside the registered window (`owned = false`, no reply); reject out-of-window requests and fail closed on RTKit wake timeout.

### FM-09: DCPLink Handshake Timeout, Unexpected `READY` Word, or Wire Framing Error
- **Hazard**: DCPLink EP `0x37` times out waiting for `READY` (3 s), receives a `READY` message other than `((64ULL << 16) | 0x101)`, receives an unknown message type, an RPC packet whose offset/size overflows the 32 KiB stream buffer or wraps 32-bit length, a non-`'D'` callback tag, or a mismatched reply header.
- **Required behavior**:
  - Allocate `0xc0000`-byte 16 KiB-aligned RPC buffer with `version = 64`; perform `dc_cvac`/`dc_civac` + memory barriers around every doorbell/read.
  - Ignore `FIRMWARE_INIT` (type 0), require exact `READY == ((64ULL << 16) | 0x101)`, validate every RPC frame's bounds and headers, and latch `FAILED` on any protocol error.

### FM-10: `A401`/`A455` Failure, Forbidden `A411`, or `D*` Callback Errors (`D121`, `D451`, `D201`, `D408`)
- **Hazard**: `A401` (`start_signal`) returns != 1 or `A455` (`first_client_open`) fails; calling `A411` (`set_digital_out_mode`) on an internal panel wedges DCP; nested `D121` calls (`A444`/`A029`/`A466`/`A000`/`A463`) fail; `D451` passes invalid flags (`!= 0x703`), bad alignment (not power-of-2 or `> 16 KiB`), non-zero reserved bytes, or exceeds buffer count/byte caps (`64` buffers / `64 MiB`); `D201` passes invalid/retired ID or fails exact same-IOVA mapping/verification in `dart-disp0` SID 4; `D408` sends invalid tag (`!= "VORP"`) or index `> 1`; or an unhandled callback arrives.
- **Required behavior**:
  - Never invoke `A411` on internal panels; call only `A401` then `A455`.
  - Validate every `D*` callback's `(in_size, out_size)` shape and parameters; verify `dart-disp0` SID 4 translation after `D201`; latch `FAILED` on any callback/start error.

### FM-11: `A406`/`A407` Swap Errors, Bad Timestamps, Async Coalescing, and 500 ms Swap Watchdog
- **Hazard**: Supplying `CNTPCT_EL0` or `0` in `A407` timestamps causes swap timeout or 60 Hz cap; `A406` returns non-zero status or `swap_id == 0`; `A407` returns non-zero status at reply byte `+5`; concurrent `PRESENT` while an earlier swap is still awaiting `D589` could double-submit; or `D589` never arrives within 500 ms.
- **Required behavior**:
  - Always encode `0x1b58`-byte `A407` with constant `120` at `+0x00`, `+0x08`, `+0x30` (never `CNTPCT_EL0`), FourCC `0x6c313072` (`l10r`) for 30bpp or `0x42475241` (`BGRA`) for 32bpp, `fb_iova` at `+0xdb8`, `0x80000007` at `+0x14c`/`+0x150`, `0xff000000` at `+0x154`, `surf_null[0] = 0`, `surf_null[1..9] = 1`.
  - Enforce 1-in-flight async pipeline: drain callbacks first, trigger 500 ms watchdog -> latch `FAILED` (`-ETIMEDOUT`); if still in-flight without `SYNC_WAIT`, increment `coalesced_count` and return `x1 = 1`; with `POLL_ONLY`, drain/check watchdog without submitting; with `SYNC_WAIT`, wait bounded up to watchdog for `D589`.

### FM-12: Permanent Buffer Retention, Idempotent Init, Best-Effort GOP Restore, and Post-Failure Fail-Closed Latch
- **Hazard**: Freeing/unmapping PMP allocations (`0x14` FREE), DCP `D451` buffers (`D454`), or DCPLink/DCPEP RPC memory, or halting PMP/DCP CPUs after errors risks live coprocessor DMA faults / SErrors. Re-running `DISPLAY_INIT` after success could re-initialize running coprocessors. Calling `DISPLAY_PRESENT` after a latched failure could poke a dead link. Moreover, once zero-copy guest arena scanout (`OP_DISPLAY_COMMIT`) is active, a guest crash/exit or a recoverable DCP swap fault would leave a stale guest arena on screen instead of firmware GOP output, while attempting a restore on a dead DCP link could hang or recurse.
- **Required behavior**:
  - `0x14` (PMP FREE), `D202` (PIODMA unmap), and `D454` (DCP release) mark buffers retired without freeing/unmapping; no error path ever halts PMP/DCP CPUs or unmaps/frees live DMA buffers.
  - `DISPLAY_INIT` is idempotent: once `ACTIVE`, returns `0` and cached `(hz << 32) | (w << 16) | h` with zero extra RPCs; once `FAILED`, returns the latched negative errno immediately.
  - **GOP-only mode (`OP_DISPLAY_PRESENT`)**: once `FAILED`, `DISPLAY_PRESENT` returns the latched negative errno immediately with zero RPCs, leaving firmware GOP scanout intact.
  - **Guest exit & recoverable swap faults while a guest arena or HW cursor is active**:
    - On standalone CSM guest exit, abort, reset, or shutdown, EL2 calls `hv_csm_display_restore_gop()` before enabling EL2 framebuffer output so the firmware GOP framebuffer is restored to screen even if the guest exited or crashed without calling `COMMIT_RESTORE_GOP`.
    - On a recoverable DCP swap fault whose transport link remains intact (e.g., bad swap reply status from `A456`/`A458`/`A406`/`A407` or TX channel full), the backend performs at most ONE bounded best-effort synchronous restore back to the firmware GOP surface (guarded against recursion via `restoring_gop`) before latching permanent failure. An explicit `OP_DISPLAY_COMMIT` with `HV_CSM_DISP_COMMIT_RESTORE_GOP` is also permitted after a non-link-dead latched failure.
  - **Unrecoverable DCP transport / link-dead hangs while a guest arena is active** (e.g., 500 ms watchdog timeout, RTKit send/recv error, or DCPLink/DCPEP framing fault): DCP cannot accept a restore swap, so EL2 marks `link_dead`, performs zero restore RPCs, latches permanent failure without hanging or recursing, and the last scanned guest arena remains on screen until reboot.
  - **Hardware qualification gate**: until additional Apple Silicon generations are verified on silicon, `HV_CSM_CTL_CAP_DISPLAY_ZEROCOPY` (and `CURSOR` / `OP_DISPLAY_MAP_ARENA` / arena-backed `OP_DISPLAY_COMMIT`) is gated to hardware-verified `T6031` (M3 Max / J516c) so unverified SoCs never risk losing the picture on a first zero-copy transport fault while still keeping GOP-backed 120 Hz ProMotion (`CAP_PROMOTION_120`).

---

## V27.2 Firmware Extension Failure Modes (FM-13..FM-16)

### FM-13: V27.2 Probe Qualification, PMP 27.2 Dual-UUID Acceptance, and `REMOTE_ALLOC_ENDPOINT` (`0x2d`)
- **Hazard**: Live J516c hardware runs macOS 27.2 (`26B123`) firmware whose DCP `iop-dcp-nub` `uuid` is `0C885956-0484-36CA-97D6-0255FA2D4F9E` (T6031/T6034; `94D7C96F-63F6-3D8A-B208-B3D8E2D3621E` on T6030), whose PMP SRAM / `iop-pmp0-nub` UUID may be either `07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB` (pinned SRAM) or `5135AF78-00F4-3217-9DA3-B33A2B9CCA70` (27.2 tunable image), and whose DCP RTKit application endpoint map may advertise `REMOTE_ALLOC_ENDPOINT` (`0x2d`) which must be started before `IOMFB_ENDPOINT` (`0x37`) to avoid display DART faults — whereas starting an unadvertised `0x2d` fails.
- **Required behavior**:
  - `hv_csm_pmp` accepts both `pmp_uuid` (`07FF4C5B-...`) and `pmp_uuid_alt` (`5135AF78-...`) on T6031/T6034 while still rejecting unknown or cross-SoC UUIDs.
  - `hv_csm_dcp_v27` `probe()` strictly validates running DCP CPU, qualified V27.2 UUID, internal ProMotion panel, depth `30` or `32`, read-only `dart-disp0` SID 0 `/vram` contiguity, and valid `disp-0..disp-N` + `bw-scratch` aperture (`0x2903d1208` on T6031/T6034, `0x3503d0988` on T6030), leaving V14.7 (`F493F03E-...` / `DDF38191-...`) unaffected.
  - During `init()`, check `rtkit_has_endpoint(0x2d)`: start EP `0x2d` before EP `0x37` if and only if advertised; fail closed if starting an advertised `0x2d` or `0x37` fails; never start external/S2R panel endpoints `0x24..0x2b` on T6031.

### FM-14: V27.2 Classic DCPEP `SetShmem`/`InitComplete` Timeout, Channel Bounds, and Context Routing Errors
- **Hazard**: Unlike V14.7 DCPLink (`0xc0000`, `version=64`, `READY == (64 << 16) | 0x101`), V27.2 uses classic DCPEP (`0x100000` 16 KiB-aligned shmem, 6 x `0x8000` channels, `SetShmem = (shmem_dva << 16) | (4 << 4) | 0`, `InitComplete` `(msg & 0xf) == 1` with version/hash in high bits). A timeout waiting for `InitComplete`, an unknown message type (`> 2`), an invalid context ID, a packet overrunning its `0x8000` channel, `12 + in_len + out_len != len`, a non-`'D'` callback tag, an ACK on an idle channel, or a nested call colliding with an enclosing TX frame in `0x00000` corrupts shared memory or wedges DCP.
- **Required behavior**:
  - Allocate `0x100000` bytes 16 KiB-aligned in `dart-dcp` SID 5, send `SetShmem(FLAG=4)`, wait bounded (3 s) for `InitComplete` (`type == 1`), prefill call outputs with `0xff` and callback outputs with `0x00`, maintain non-overlapping per-TX-region offset stacks across nested `CB`/`OOBCB`/`ASYNC_CB`/`OOBASYNC_CB` calls, perform cache maintenance + barriers around every doorbell, validate every RX envelope strictly, and latch `FAILED` on any violation.

### FM-15: V27.2 Boot Chain (`A451`/`A477`/Client-Open/`A462`, Forbidden `A463`) and V27.2 Callback Errors (`D003`, `D411`, `D451`, `D201`, `D120`, `D113`, `D129`)
- **Hazard**: V27.2 firmware panics (`link_rpc_lookup callback not found`) on unrenumbered 14.7/27.0 tags, panics on `A463` (`set_digital_out_mode`) teardown away from boot timing, crashes if `D113` CoreAnalytics dictionary is zeroed instead of echoed, faults if `D003` omits `bw-scratch` (`0x2903d1208` / offset `0x1208` / size `8`) or `D411` returns wrong `disp-0..disp-4` physical windows, or DMAs to bogus addresses if `D451` uses 28B instead of 20B or `D201` uses 20B instead of 16B (`{u32 buffer, u64 dva, u32 unk}`).
- **Required behavior**:
  - Execute exact V27.2 boot chain: `A451` (`start_signal`) -> `A477` (`get_color_remap_mode`, `mode=6`) -> `dcp_client_open_seq` (`A503`, `A461(0)`, `A503`, `A465`, `A508(0)`, `A033` x9 cumulative states, `A464(0)`, `A539`, `A516`, `A535`, `A539`, `A537(1)`, `A539`) -> `A462` (`is_main_display`), NEVER calling `A463`.
  - Serve nested callbacks (`D000`->`A035`, `D120`->`A390`/`A504`/`A037`/`A036`/`A103`/`A503`/`A104`/`A105`/`A027`/`A528`/`A035`/`A000`/`A385`/`A525`, `D100`->`A391`, `D206`->`A136`, `D207`->`A137`, `D133`->`A375`, `D586`->`A533`), `D003` short (`0x14` B) and extended (`0x2c` B) with verified `bw-scratch`, `D411` `disp-0..disp-N` with `dva == addr` (and `ret = 1` on out-of-range index), `D451` (20B), `D452`/`D453` (8B->4B, `0` valid / `14` invalid), `D201` (16B + same-IOVA SID 4 verify), `D202`/`D454` permanent retention, `D113` dictionary passthrough (`0x1044`->`0x1004`), and `D129` bandwidth echo (`0x1c`->`0x14`). Fail closed on invalid sizes/parameters or unhandled tags.

### FM-16: V27.2 `A456`/`A458` (`0xff4` B) Swap Errors, 24 MHz Timestamp Pacing/Clamp, `D594` (`0x730` B) Completion, `D597` Abort, and 500 ms Watchdog
- **Hazard**: Supplying raw 1 GHz counter ticks or zero timestamps causes V27.2 DCP to hold swaps far in the future or stall pacing; sending `0x80000007` after the first swap without surfaces in slots 1/2 stalls completion; malformed `D594` (`!= 0x730` B or `swap_data_null > 1` or `swap_info_count > 8`) or `D597` (`abort_swap_ap_gated`) leaves a swap permanently hung; or `D594` never arrives within 500 ms.
- **Required behavior**:
  - Encode `A456` (`swap_start`, 16B zero -> 8B `[swap_id, status]`, rejecting `status != 0 || swap_id == 0`) and `A458` (`swap_submit`, `0xff4` B -> 12B `[out_bool, out_u32, ret, pad]`, checking `out[0] <= 1 && le32(out + 5) == 0`).
  - Scale continuous time to 24 MHz (`DCP_V27_TIMEBASE_HZ = 24000000`): write `now_24mhz` at `+0x00` and `+0x30`, and `prev_24mhz` at `+0x08` clamped to `now_24mhz` whenever `prev == 0`, `prev > now`, or `now - prev > 24000000`; update `prev_24mhz` only after `A458` succeeds.
  - Encode swap #1 with `swap_enabled = swap_completed = 0x80000007`, `bg_color = 0xff000000` (startup clear of inherited boot scanout), and subsequent swaps with `swap_enabled = swap_completed = 0x00000001` (`BIT(0)`), `surf[0]` at `+0x6e0` using fw27 element geometry (`pix_size = 4`, `tile_size = 4`, `has_compr_info = 0`, `colorspace = 2` BT.709 SDR, `xfer = 13` sRGB, `l10r` for 30bpp or `BGRA` for 32bpp), `fb_iova` at `+0xf90`, `surf_null = {0, 1, 1, 1}` at `+0xfeb`, `unkoutbool_null = 0`, `unknown_pointer_null = 1`, `unknown_output_null = 1`.
  - Complete swaps on validated `D594` (`0x730` B, reading `swap_id = le32(in + 0)` without touching uninitialized `swap_info` slots), fail closed on `D597` abort of the active swap or 500 ms watchdog expiration (`-ETIMEDOUT`), and preserve 1-in-flight coalescing (`x1 = 1`), `POLL_ONLY`, and `SYNC_WAIT`.

### FM-17: DCP V27.2 `SYSTEM_ENDPOINT` (`EP 0x20`) AFKv2 Bring-Up & Idle-Gap Watchdog Grace
- **Trigger**:
  1. `EP 0x20` (`SYSTEM_ENDPOINT`) start failure, `RBEP_START_ACK` timeout, malformed/duplicate/oversized `RBEP_GETBUF`, bad ring tag/stride/bounds on `RBEP_INIT_TX`/`RBEP_INIT_RX`, corrupt `RBEP_RECV` pointers or `QE_MAGIC`, TX ring wraparound or full (`-ENOSPC`), H17P lower-case / classic EPIC / `afk_name_fallback` service announcements for `"system"` & `"powerlog-service"`, `AFKV2_CLOSE` + reopen, inbound `AFKV2_COMMAND` (inline & OOB), or asynchronous `EP 0x20` traffic mid-`A451`/mid-`PRESENT`.
  2. Idle gap `> 500 ms` between UEFI presents where `D589` (`swap_info`) sits queued waiting for AP ACK before firmware can emit `D594` (`swap_complete`).
- **Expected behavior**:
  - Start `EP 0x20` before `EP 0x2d`/`EP 0x37`, validate all RBEP/ring bounds with explicit cache maintenance (`dma_inval`/`dma_clean`), open `"system"` & `"powerlog-service"` with `AFKV2_OPEN`, reply `0xe00002c7` to any `AFKV2_COMMAND`, consume reports cleanly, and fail closed with `V27_DIAG_STAGE_EP20_SYSTEM` on any transport/framing violation.
  - When `v27_present()` drains progress while a swap is in flight, grant a bounded 20 ms grace window for `D594` before tripping `v27_check_watchdog()`, while still latching `-ETIMEDOUT` if `D594` never arrives.

### FM-18: DCP V27.2 `A463` Non-Zero Status, Confirmed 120 Hz `TimingElements`, & 3-Table DART Teardown
- **Trigger**:
  1. `A463` (`set_digital_out_mode`) returns a non-zero 32-bit status code.
  2. `TimingElements` is absent (`!sel.valid`) or its selected timing has a `PreciseSyncRate` outside ~120 Hz (`< 119 Hz` or `> 121 Hz`, e.g., single-timing or multi-timing 60 Hz panel).
  3. Unlocked `dart->keep` T8110 three-table display stream allocates new L1/L2 tables, or an unlocked cold T8110 stream upgraded via `dart_t8110_enable_four_level()` is collected (`dart_collect_tables`) or torn down (`dart_shutdown_checked`).
- **Expected behavior**:
  - Non-zero `A463` status fails closed immediately (`-EIO`, `V27_DIAG_STAGE_A463_MODESET`), leaves `active == false`, skips `A473`/`A478`, and latches `-EIO`.
  - Missing or non-120 Hz `TimingElements` fails closed (`-ENODEV` / `-EOPNOTSUPP`, `V27_DIAG_STAGE_TIMING_MODE`), never advertises `120 Hz`, and valid ~120 Hz modes (exact `120 << 16`, NTSC `119.88 Hz`, or single-timing `120 << 16`) store derived `refresh_hz` for both initial and cached `DISPLAY_INIT` calls.
  - `dart_l1_at()` and `dart_get_l2()` record heap L1/L2 tables allocated for unlocked `dart->keep` streams in `legacy_l2_pages[]`, and `dart_shutdown_checked()` / `dart_collect_tables()` walk all three levels (`L0 -> L1 -> L2`) cleanly without leaking or double-freeing tables.

---

## Direct Zero-Copy Scanout, Hardware Scaling, Hardware Cursor & Async State Machine Failure Modes (FM-19..FM-25)

### FM-19: 4-State Async Swap Pipeline, Zero-Spin `COMMIT`/`PRESENT`, Coalesced 1-Deep Auto-Kick, Lockless `VSYNC_INFO`, & Off-`bhl` Fast Path
- **Hazard**: Blocking inside `OP_DISPLAY_COMMIT` or `OP_DISPLAY_PRESENT` (250 µs harvest spin or synchronous `A456`/`A458` RPC waits), acquiring the global `bhl` spinlock on hot-path frames (stalling all AP vCPUs), dropping a coalesced `COMMIT` without re-submitting on the next vblank, or letting an AP vCPU mutate display hardware state.
- **Required behavior**:
  - 4-state non-blocking async state machine (`SWAP_IDLE -> SWAP_A456_SENT -> SWAP_A458_SENT -> SWAP_INFLIGHT -> SWAP_IDLE`) on both V27.2 (`A456`/`A458`/`D594`) and V14.7 (`A406`/`A407`/`D589`) with **0 `udelay` calls** on all non-`SYNC_WAIT` `COMMIT`, `PRESENT`, and `hv_csm_display_poll()` invocations.
  - `COMMIT` while `SWAP_IDLE` transmits `A456`/`A406`, enters `SWAP_A456_SENT`, and returns `0` immediately; `COMMIT` while `state != SWAP_IDLE` (and `!SYNC_WAIT`) validates and latches the latest primary/cursor plane config, cleans dirty/cursor CPU cache lines if flagged, sets `pending_commit = true`, increments `coalesced_count`, and returns `1` immediately.
  - `hv_csm_display_poll()` (hooked into Aura's BSP host tick without `bhl`, with rapid BSP poll pacing during `SWAP_A456_SENT`/`SWAP_A458_SENT`) drives `A456_ACK -> A458`, `A458_ACK -> SWAP_INFLIGHT`, and `D594`/`D589 -> SWAP_IDLE`; on completion it increments `vblank_seq`, records `last_d594_24mhz` (24 MHz counter), and immediately auto-kicks `A456`/`A406` if `pending_commit == true`.
  - Non-`SYNC_WAIT` `COMMIT`/`PRESENT` execute through `hv_csm_display_unlocked_call()` under a dedicated lightweight `display_lock` (BSP-only, **zero `bhl` acquisition**); `INIT`, `MAP_ARENA`, and `SYNC_WAIT` defer to `bhl` (`hv_csm_display_hvc()`), with `SYNC_WAIT` polling tightened to `2 µs`.
  - `OP_DISPLAY_VSYNC_INFO` (op 17) performs a strictly lockless atomic read callable from any vCPU (BSP or AP) returning `x1 = vblank_seq`, `x2 = last_d594_24mhz`, and `x3 = state_flags` (`bits[3:0]` display state `0=OFF, 1=INIT, 2=ACTIVE, 3=FAILED`, `BIT(4) = swap_inflight`, `BIT(5) = pending_commit`).
  - Mutating ops (`INIT`, `PRESENT`, `MAP_ARENA`, `COMMIT`) from an AP vCPU or non-`HVC #0` (SMC / non-zero immediate) return `-EPERM` without touching hardware or poisoning BSP.

### FM-20: V27.2 80 Hz ProMotion Downshift Timestamp Clamp (`192000` ticks @ 24 MHz) & 20 ms Grace Spin Regression Guard
- **Hazard**:
  1. Allowing `timestamp[0] - timestamp[1] > 192000` ticks (8.0 ms @ 24 MHz) on V27.2 causes ProMotion firmware to downshift the panel from 120 Hz to 80 Hz or lower on frame-pacing gaps.
  2. Entering the 20 ms watchdog grace spin whenever any intermediate callback (`D589`, `D208`, `D590`, or EP `0x20` report) arrives during a normal `< 500 ms` flip freezes the BSP for up to 20 ms per frame.
- **Required behavior**:
  - `hv_csm_dcp_v27_clamp_prev_time(now_24, prev_24)` clamps `prev_24 == 0` or `prev_24 > now_24` to `now_24`, and clamps `now_24 - prev_24 > 192000ULL` to `now_24 - 192000ULL` (8.0 ms @ 24 MHz), while V14.7 continues to encode constant `timestamp[0,1,6] = 120`.
  - The 20 ms grace spin in `hv_csm_dcp_v27.c` is strictly gated on `now - swap_submit_us >= DCP_V27_SWAP_WATCHDOG_US` (500 ms): normal flips (`< 500 ms`) with intermediate callbacks execute **0 `udelay` calls** and `0 µs` spin, while genuine `>= 500 ms` idle gaps (FM-17g) still complete cleanly within the bounded 20 ms grace window.

### FM-21: Direct `'BGRA'`/`'l10r'` Scanout, Hardware Scaling (`0.5x..4.0x`), Colorspace, Dirty Cache Cleaning, & Primary Crash Guards
- **Hazard**: Submitting an unvalidated guest `commit_desc` (misaligned/out-of-RAM `desc_pa`, bad version/flags/reserved fields, unmapped `pri_arena_id`, non-64B-aligned stride or IOVA, `stride < surf_w * 4`, surface overflowing arena size, `dst < 32x32`, `src`/`dst` out of bounds, scaling outside `0.5x..4.0x`, or invalid `dirty_y0..y1`) can trigger an immediate DCP firmware panic or DART fault.
- **Required behavior**:
  - Validate `desc_pa` (64 B aligned, within standalone guest RAM and disjoint from Aura/reserve), copy the 128-byte descriptor atomically, and enforce every hardware crash guard BEFORE touching DCP state: `(stride & 63) == 0 && stride >= surf_w * 4`, `(surf_iova & 63) == 0`, `offset + (u64)stride * surf_h <= arena.size`, `dst.w >= 32 && dst.h >= 32`, `dst` inside panel, `src` inside surface, and overflow-safe scaling `src.w <= dst.w * 2 && dst.w <= src.w * 4 && src.h <= dst.h * 2 && dst.h <= src.h * 4`.
  - Any violation returns `-EINVAL` with zero DCP RPCs and **without** latching `HV_CSM_DISP_STATE_FAILED` so subsequent valid commits succeed.
  - Valid commits encode exact surface records (V27.2: `pix_size=4`, `surface_id=0`, `has_compr_info=0`, `xfer_func=13`, `colorspace = pri_colorspace ? pri_colorspace : 12`; V14.7: `pix_size=1`, `surface_id = slot + 1`, `timestamp = 120`) and on `CPU_DIRTY_CLEAN` invoke `dc_cvac_range` + `dsb sy` on `[arena.phys + pri_offset + y0 * pitch, arena.phys + pri_offset + y1 * pitch)`.

### FM-22: Layer-1/3 Hardware Cursor Bounds, `>= 32x32` Guard, Alpha Mode, Visibility Transitions, & `RESTORE_GOP`
- **Hazard**: Submitting a cursor plane `< 32x32`, extending past any edge of `primary_dst`, shrinking `primary_dst` so an already-visible cursor falls outside `primary_dst`, using an invalid alpha mode or unmapped cursor arena, omitting `BIT(cursor_slot)` when hiding a previously visible cursor (leaving a ghost cursor frozen on screen), or failing to cleanly restore iBoot GOP scanout on fallback/shutdown.
- **Required behavior**:
  - Reject invalid cursor descriptors with `-EINVAL` (zero DCP RPCs, no fatal latch); accept only visible cursors `>= 32x32` strictly contained within `primary_dst` with valid `0.5x..4.0x` scaling, 64 B aligned pitch/IOVA, and `alpha_mode` in `{STRAIGHT (0), PREMULT (1)}` mapped to `is_premultiplied = (alpha_mode == PREMULT ? 1 : 0)`.
  - Clean `cur_surf_h * cur_pitch` bytes at `cur_arena.phys + cur_offset` on `CURSOR_CLEAN`.
  - Always set `BIT(primary_slot)` in `swap_enabled`; set `BIT(cursor_slot)` whenever cursor is visible (`surf_null[cursor_slot] = 0`) OR transitioning visible -> hidden (`surf_null[cursor_slot] = 1`), clearing `BIT(cursor_slot)` once hidden.
  - `HV_CSM_DISP_COMMIT_RESTORE_GOP` atomically restores `primary_slot` to the saved iBoot `/vram` full-panel configuration and hides `cursor_slot` in one swap.

### FM-23: Multi-M-Series Slot Table (M1–M3 `0/1` vs M4–M6 `2/3`), `XRGB_IS_ALPHA_QUIRK`, Universal Notch Geometry, & `GET_CAPS`/`QUERY` ABI
- **Hazard**: Using layer slots `0/1` on M4–M6 hardware (which requires `primary_slot = 2, cursor_slot = 3`), omitting `XRGB_IS_ALPHA_QUIRK` on `T6041` / `T8142` (H17G), miscomputing notch rows on notched vs non-notched panels, or mispacking `GET_CAPS` / `QUERY` registers.
- **Required behavior**:
  - Multi-M-series slot table maps M1–M3 (`T8103`, `T600x`, `T8112`, `T602x`, `T8122`, `T603x`) to `(primary=0, cursor=1)` and M4–M6 (`T8132`, `T604x`, `T8140`, `T8142`, `T605x`, `T8152`) to `(primary=2, cursor=3)`, setting `HV_CSM_DISP_CAP_XRGB_IS_ALPHA` on `T6041` and `T8142` (H17G).
  - Universal notch calculation computes `below_16_10 = (panel_w / 16) * 10` and returns `panel_h - below_16_10` iff in `[32, 96]` and even, else `0`.
  - `OP_DISPLAY_GET_CAPS` (op 16, requiring `x2 == 0`) packs `x2 = (panel_w << 48) | (panel_h << 32) | (notch_rows << 16) | refresh_hz` and `x3 = primary_slot | (cursor_slot << 4) | (0x80 << 8) | (0x0400 << 16) | (disp_caps << 32)`; `OP_QUERY` advertises `HV_CSM_CTL_CAP_DISPLAY_{ZEROCOPY,CURSOR,ASYNC}` (`BIT(8..10)`) alongside `BIT(7)`.

### FM-24: `OP_DISPLAY_MAP_ARENA` 16 KiB Alignment, Guest RAM/Aura/Carveout Bounds, L1 Slot 8 Placement, Idempotency, & `LEGACY_L2_MAX_PAGES`
- **Hazard**: Mapping unaligned, zero-sized, oversized (`> 128 MiB`), overflowing, non-RAM, or Aura/carveout-overlapping physical memory into `dart-disp0` SID 0; colliding with iBoot's `/vram` IOVA; running out of `legacy_l2_pages[]` when mapping 3 static display arenas (128 MiB LFB + 128 MiB G72D + 128 KiB cursor = 9 L2 tables) alongside `dart-dcp` and `dart-piodma`; or unmapping/remapping a live arena while DCP is scanning it out.
- **Required behavior**:
  - Under `#ifdef AURA_WINDOWS`, `src/dart.c` bumps `LEGACY_L2_MAX_PAGES` from `32` to `64` (zero byte delta for non-Windows builds).
  - `OP_DISPLAY_MAP_ARENA` (op 14) validates `arena_id < 4`, `flags == 0`, 16 KiB alignment of `phys_pa` and `size_bytes`, `0 < size_bytes <= 128 MiB`, no address overflow, and strict guest RAM membership disjoint from Aura image, heap, and `/chosen/carveout-memory-map` (returning `-EINVAL` without DART mutation or fatal latch).
  - Maps once into unused `dart-disp0` SID 0 L1/L2 slots (starting at L1 slot 8 = `vm_base + 0x10000000` on T8110, or free slot above `/vram` on T8020) with one-time TLBI; identical repeat calls are idempotent (`0`, same `mapped_iova`, zero extra TLBI); conflicting remap of an active `arena_id` returns `-EBUSY` preserving permanent retention.

### FM-25: DCP V14.7 Layer-1 Cursor Fail-Closed Probe (Without Fatal Primary Latch)
- **Hazard**: On DCP v14.7 firmware images that reject a Layer-1 cursor surface in `A407` with a non-zero reply status, treating the first visible cursor rejection as a fatal swap error would permanently wedge primary scanout in `FAILED`.
- **Required behavior**:
  - When `A407` returns a non-zero status on the first unprobed visible cursor swap on V14.7, clear `cursor_supported` (clearing `HV_CSM_DISP_CAP_CURSOR` in `GET_CAPS` and `HV_CSM_CTL_CAP_DISPLAY_CURSOR` in `OP_QUERY`), hide the cursor, reset swap state to `SWAP_IDLE`, and return `-EOPNOTSUPP` **without** latching `HV_CSM_DISP_STATE_FAILED`.
  - Subsequent primary-only `COMMIT`/`PRESENT` calls continue operating normally at 120 Hz, while subsequent visible cursor commits immediately return `-EOPNOTSUPP` with zero DCP RPCs.
