# GL2 Page-Table Monitor Firmware Interface Specification (ABI v1.14)

This document is the normative specification for the AArch64 Guarded Level 2
(GL2) page-table and system-register monitor interface defined in
`gl2_ptmon_abi.h`.

The interface is OS-neutral and hardware-neutral: it speaks strictly in
physical frame addresses, AArch64 Stage-1 and Stage-2 translation levels
(0–3), raw 64-bit descriptor values, and architecture-defined control and
permission fields. It does not accept OS virtual addresses for RAM or
frame-table access and does not depend on OS-private PTE encodings.

---

## Register-level bring-up: kernel contract

> **NO SECURITY GUARANTEE IN `REGS` MODE:** The register-level bring-up mode
> (`GL2_PT_MODE_REGS = 1`, selected by boot option `aura-ptmon=regs`) provides
> **no security isolation against a hostile kernel**. It does not take
> ownership of kernel page tables, does not make page tables read-only, and
> does not validate user roots, Stage-2 roots, or executable frames. It exists
> solely to prove hardware arming, register mediation, secondary-CPU start,
> sleep/wake, and call rates before page-table mediation is enabled. A kernel
> backend **must** query `GL2_PT_OP_GET_CAPS(GL2_PT_CAP_MODE)` (or check
> `GL2_PT_FEAT_REGS_MODE` from `GL2_PT_OP_VERSION`) and refuse to claim
> protection when `mode == GL2_PT_MODE_REGS`.

### Boot selection, discovery, and mode levels

Mode may be selected on the iBoot command line (`aura-ptmon[=off|regs|on|full]`),
via a payload variable (`ptmon=off|regs|on|full`, built only when `GL2_PTMON=1`),
or via the build-time default `GL2_PTMON_DEFAULT=off|regs|full` (default `off`).
The command line and payload variable share the same value parser
(`aura_ptmon_parse_value()`); precedence is iBoot command line > payload variable >
build-time default, so an explicit `aura-ptmon=off` on the iBoot command line
always disables the monitor even on a `GL2_PTMON_DEFAULT=full` build. An unknown
value in either runtime source is treated as `off` and logged.

| Boot option / payload variable | `GL2_PT_CAP_MODE` | DT `aurora,mode` | `GL2_PT_FEAT_REGS_MODE` | Semantics |
| --- | ---: | --- | :---: | --- |
| *(absent)*, `aura-ptmon=off`, or `ptmon=off` | `0` (`OFF`) | *(no node)* | `0` | Default: page-table/register monitor off; fTPM unchanged |
| `aura-ptmon=regs` or `ptmon=regs` | `1` (`REGS`) | `"regs"` | `1` | Register-level bring-up: GXF + SPRR arming, register/KVM/lifecycle ops, structural checks only, no frame table |
| `aura-ptmon=on`/`full`/`aura-ptmon`, or `ptmon=on`/`full` | `2` (`FULL`) | `"full"` | `0` | Full enforcement: frame table, `ADOPT`, kernel-RO page tables, root/Stage-2 validation, W^X, instruction scanning & `PATCH_EXEC` |

Mode is fixed once at boot by the bootloader before OS hand-off; there is **no**
runtime operation to downgrade `GL2_PT_MODE_FULL` to `GL2_PT_MODE_REGS` or
`GL2_PT_MODE_OFF`.

### Shared layout and future TPM revisions

The fTPM v2 layout stays fixed across off, fallback, register and full modes.
Both blobs use the same 464 KiB reservation and stack geometry. Offsets below
are relative to the base of that reservation. The end is exclusive.

| Range | Owner and use |
| --- | --- |
| `0x00000–0x20000` | One resident image, selected at boot |
| `0x20000–0x23000` | Private fTPM state, including command scratch |
| `0x23000–0x40000` | Private page-table monitor state |
| `0x40000–0x44000` | Read-only fTPM view and event log |
| `0x44000–0x48000` | Monitor diagnostics and reset milestones |
| `0x48000–0x4C000` | 128-byte crash record followed by reserved space |
| `0x4C000–0x4D000` | Sealed boot-time DMA inventory (`gl2_pt_dma_inv_view`, 3088 bytes) |
| `0x4D000–0x50000` | Sealed merged DART leaf allowlist (`gl2_pt_dma_leaf_view`, 2064 bytes) and reserved space |
| `0x50000–0x54000` | Shared fTPM mailbox |
| `0x54000–0x74000` | 32 private CPU stacks of 4 KiB each |

The auxiliary frame table and monitor translation tables stay in their own
reservation. The Linux driver and assembly entry points depend on this layout
before the first capability query. A larger TPM log, more private state or
larger CPU stacks that exceed these ranges require a new **layout version**
advertised in the handoff tree before Linux maps the monitor. Update both
resident images, the loader and the Linux consumer together. An older client
must be able to identify an unsupported layout before using v1 offsets.
Changing the page-table operation version alone cannot signal that change.

### fTPM attestation and boot log

The first 16 KiB of RO_VIEW holds the original PCR mirror, the event array
and an append-only ABI extension. All offsets here are relative to RO_VIEW.
At `0x2348`, three little-endian 32-bit fields give the magic `0x474c3241`,
extension version `1` and boot log length in bytes. Check both magic and
version before use. The TCG log starts at `0x2354` and holds up to 6144 bytes.
An older image leaves the extension zeroed. The fTPM layout version stays 1.

The loader serializes the boot events after measuring the selected image,
requested mode and any fallback. PCR 7 measures the ASCII Stage 2 policy
(`secboot=off`, `secboot=audit` or `secboot=enforce`, without a NUL). The log
begins with a Spec ID Event03 record for SHA-256. Each EV_EVENT_TAG contains
the Aura event type and up to 36 description bytes. Replay the recorded
digests. Descriptions label measurements and generally differ from the
measured bytes. This snapshot ends at Stage 2, so prefer a complete EFI log
when available. Runtime PCR extensions still update the live PCR mirror.

For a quote, serialize access to the shared mailbox, put a nonzero 32-byte
challenge in `cmd_buf` and invoke opcode 6 with zero flags. Opcode 3 is
retired. The 348-byte reply contains the same magic and version followed by
a 32-byte binding digest, 91-byte DER SubjectPublicKeyInfo, 145-byte
TPMS_ATTEST and 72-byte TPMT_SIGNATURE, with no padding. The TPM structures
are big-endian. The attestation key at handle `0x80000000` is regenerated on
each boot. Its SPKI SHA-256 is the public `ak_id`. ReadPublic and the quote
derive the key name from the same TPMT_PUBLIC encoding.

The quote signs the challenge and the SHA-256 composite of PCRs 0–7, 9–12
and 14. The binding is SHA-256 over the NUL-terminated ASCII domain
`Aurora/EL2/AK-Binding/v1`, challenge, SPKI hash and PCR composite, in that
order. Verify the signature, challenge, selected PCRs, key name and binding
independently. This interface supplies no device certificate or proof of SEP
endorsement. The clock is boot-relative and its safe bit is clear.

Run `sh tests/run-gl2-ftpm.sh` with Python cryptography installed to exercise
the mailbox, signature verification and log replay.

### Bring-up lifecycle (`GL2_PT_MODE_REGS`)

1. **Discovery:** Read `/firmware/gl2-ptmon` (`compatible = "aurora,gl2-ptmon-v2"`,
   `memory-region-names = "monitor", "mon-ttbr0"`, `aurora,mode = "regs"`).
   Map the 464 KiB `monitor` carveout into the kernel's upper-half VA window
   with the standard SPRR slots (`CODE` G:RX N:--, `STATE` G:RW N:--,
   `RO_VIEW` G:RW N:RO, `MAILBOX` G:RW N:RW, `STACKS` G:RW N:--).
2. **Per-CPU setup on boot CPU (before arming):** Program `SPRR_UMASK0`
   (`s3_6_c15_c3_0`, e.g. `0x800` on `FEAT_TIDCP1` CPUs, `0` otherwise) and
   `SPRR_PERM_EL0`/`SPRR_PERM_EL1`, then call `gl2_ftpm_setup(stack_top, 2)`
   at offset `0x0000` (installs GL2 vectors and locks `SPRR_CONFIG_EL1` with
   `EN | LOCK_CONFIG | LOCK_USER_PERM | LOCK_KERNEL_PERM`).
3. **Probe version & mode:** Call `GL2_PT_OP_VERSION` (`0x0100`) — verify
   `version >= 0x00010004`, `READY == 1`, `REGS_MODE == 1`, `DIAG == 1` — and
   `GL2_PT_OP_GET_CAPS(GL2_PT_CAP_MODE)` -> `1` (`GL2_PT_MODE_REGS`).
4. **Layout hand-over (no `ADOPT`):** Call `GL2_PT_OP_SET_LAYOUT(layout_flags)`
   (`0x0102`) with `user_root_level`, `kernel_root_level`, and optional
   `ASID_IN_TTBR1` (default `0`: ASID in `TTBR0_EL1`). In `REGS` mode,
   `SET_LAYOUT` records `monitor_va_base` and activates the monitor immediately
   (do **not** call `GL2_PT_OP_ADOPT`; it returns `-EOPNOTSUPP`).
5. **Arm boot CPU:** Call `GL2_PT_OP_ARM_CPU(0)` (`0x010C`). Captures host
   baseline (`TTBR1_EL1` root + `CnP`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`,
   `HCR_EL2`, `HCRX_EL2`, `SPRR_PERM_EL0`, `SPRR_UMASK0`), cleans baseline to
   PoC for MMU-off reset paths, and sets `GXF_CONFIG_EL1` bit 3. From this
   point on, any direct EL2 write to `HCR_EL2`, `HCRX_EL2`, `TTBR0_EL1`,
   `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`, `VTTBR_EL2`, or `VTCR_EL2`
   traps at EL2.
6. **Secondary CPU start:** Populate a 64-byte `struct gl2_pt_cpu_start_req` in
   RAM and call `GL2_PT_OP_SET_CPU_START(target_cpu, req_pa, 0)` (`0x0115`).
   The bootloader's locked-RVBAR reset stub wakes from `WFE`, enables
   `SPRR_CONFIG_EL1.EN`, programs `SPRR_UMASK0`/`SPRR_PERM_EL0`/`SPRR_PERM_EL1`,
   locks `SPRR_CONFIG_EL1` (`0x35`), initializes clean VHE EL2 defaults, and
   branches to `gl2_ptmon_reset_trampoline` (which enables the MMU on
   `mon_ttbr0` + `kernel_root_pa`, sets `GXF_CONFIG_EL1 = 1`, sets
   `GXF_ENTER_EL1 = mon_va + 0x0500`, and executes `genter`). Inside GL2,
   `gl2_ftpm_reset_entry` (`0x0500`) installs `VBAR_GL1` and `GXF_ABORT_EL1`,
   switches `GXF_ENTER_EL1` to `0x0100`, locks `GXF_CONFIG_EL1` bit 3, marks
   the CPU `ARMED`, installs the validated start request, and `gexit`s to
   `req.entry_va` in `EL2h` with `x0 = req.context_arg`. Any failure before
   hand-off records `diag->cpu_reset[slot]` and `crash_record` (with the core's
   `MPIDR_EL1`) to PoC and parks the failing core in `WFE` without rebooting so
   the boot CPU can poll `RO_VIEW` and report the exact failure.
7. **Sleep entry & deep-sleep wake:** On power-down, register the wake request
   via `GL2_PT_OP_SET_CPU_START`, then call `GL2_PT_OP_PREPARE_SLEEP(0)`
   (`0x0116`) to clear `SCTLR_EL1.C` and transition to `PARKED_SLEEP` before
   final cache clean and `wfi`. On wake, the bootloader reset stub re-runs step
   6 and transitions the CPU to `REARMED`.

### Complete opcode table (ABI v1.14, `0x0100..0x0142`, `0x0150`)

Calling convention: `x0 = opcode`, `x1..x5 = arg0..arg4` (unused arguments must
be `0`); returns `x0 = status` (`>= 0` on success, negative `GL2_PT_ERR_*` on
failure), `x1 = aux` (`0` unless noted); preserves `x19..x30`, scrubs `x2..x18`.
Every `0x0100..0x011F` call updates the calling CPU's liveness breadcrumb
(`last_op_entered` on entry, `last_op_completed` on exit) and increments its
per-op counter in `RO_VIEW + 0x4000`; every negative return (except
`GET_LAST_ERR` itself) records `(rc, op, arg0, arg1, ++seq)` for that CPU.

| Op | Name | Arguments (`x1..x5`) | Return (`x0`, `x1`) | Behavior in `REGS` mode | Behavior in `FULL` mode |
| --- | --- | --- | --- | --- | --- |
| `0x0100` | `VERSION` | `0..0` | `x0 = 0x0001000E`, `x1 = features` | Sets `REGS_MODE`, `DIAG`, `CRASH_REC`, `READY`, `REG_OPS`, `ARM_GXF`, `STAGE2`, `CPU_LIFECYCLE`, `HCRX`, `ALT_GRANULES`, `AT_EXEC`, `MON_TTBR0`, `GUEST_VBAR` (PT/scanner/DMA bits clear) | All supported feature bits including `EXEC_APPROVE`, `DMA_DART` (bit 22), `DMA_SART` (bit 23), `PATCH_EXEC` (bit 24), `ADOPT_DIAG` (bit 25), and `GUEST_VBAR` (bit 26) (`REGS_MODE = 0`) |
| `0x0101` | `GET_CAPS` | `x1 = cap_id (0..31)` | `x0 = 0`, `x1 = val` | `CAP_MODE = 1`, `FT_PA/SIZE = 0`, `DIAG_RO_OFF = 0x4000`, `DIAG_RO_SIZE = 11264`, `CRASH_RO_OFF = 0x8000`, `CRASH_RO_SIZE = 128`, `DMA_INV_RO_OFF (28) = 0xC000`, `DMA_INV_RO_SIZE (29) = 3088`, `DMA_LEAF_RO_OFF (30) = 0xD000`, `DMA_LEAF_RO_SIZE (31) = 2064`, `MAX_DMA_MMIO (22) = 128`, `DMA_MMIO_COUNT (23) = 0`, `MAX_DMA_TTBR_PINS (24) = 256`, `MAX_PATCH_WORDS (25) = 64`, `GUEST_VBAR_SLOTS (26) = 4`, `MAX_DMA_TLBI_PINS (27) = 256` (64 per DART; coalesced range records), `TCR_SET_ONLY = HD\|E0PD1`, `SCTLR_CLR_ONLY = UCT\|SPAN`, masks & RAM bounds | `CAP_MODE = 2`, `FT_PA/SIZE` populated, `DIAG_RO_OFF = 0x4000`, `DIAG_RO_SIZE = 11264`, `CRASH_RO_OFF = 0x8000`, `CRASH_RO_SIZE = 128`, `DMA_INV_RO_OFF (28) = 0xC000`, `DMA_INV_RO_SIZE (29) = 3088`, `DMA_LEAF_RO_OFF (30) = 0xD000`, `DMA_LEAF_RO_SIZE (31) = 2064`, `MAX_DMA_MMIO (22) = 128`, `DMA_MMIO_COUNT (23)`, `MAX_DMA_TTBR_PINS (24) = 256`, `MAX_PATCH_WORDS (25) = 64`, `GUEST_VBAR_SLOTS (26) = 4`, `MAX_DMA_TLBI_PINS (27) = 256` (64 per DART; coalesced range records), `TCR_SET_ONLY = E0PD1` (`HD` refused), `SCTLR_CLR_ONLY = UCT\|SPAN` |
| `0x0102` | `SET_LAYOUT` | `x1 = layout_flags` (`user_lvl[1:0] \| kern_lvl[3:2] \| ASID_IN_TTBR1[4]`) | `x0 = 0`, `x1 = 0` | Latches layout, `monitor_va_base`, `SPRR_PERM_EL1`; sets `active = 1` (no `ADOPT`) | Latches layout + `SPRR_PERM_EL1`; awaits `ADOPT` |
| `0x0103` | `ADOPT` | `x1 = root_pa`, `x2 = flags` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | One-shot activation walk, monitor-window freeze, and initial kernel-text scan + promotion (`ORDINARY -> KERNEL_EXEC`) |
| `0x0104` | `RETYPE` | `x1 = pa`, `x2 = type`, `x3 = lvl`, `x4 = flags` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Frame type transitions + TLBI |
| `0x0105` | `WRITE_ENTRY` | `x1 = tbl_pa`, `x2 = idx`, `x3 = pte`, `x4 = lvl` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Validated single PTE write |
| `0x0106` | `WRITE_BATCH` | `x1 = batch_pa`, `x2 = cnt`, `x3 = flags` | `x0 = -95` (`REGS`) / `0`, `x1 = fail_idx` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | All-or-nothing batch PTE write |
| `0x0107` | `XCHG_ENTRY` | `x1 = tbl_pa`, `x2 = idx`, `x3 = pte`, `x4 = lvl` | `x0 = -95` (`REGS`) / `0`, `x1 = old` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Validated atomic PTE exchange |
| `0x0108` | `CMPXCHG_ENTRY` | `x1 = tbl_pa`, `x2 = idx`, `x3 = old`, `x4 = new`, `x5 = lvl` | `x0 = -95` (`REGS`) / `0`, `x1 = actual` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Validated atomic PTE CAS |
| `0x0109` | `SWITCH_USER_ROOT` | v1.3: `x1=root_pa, x2=asid[15:0], x3=gran_cfg, x4=0`<br>v1.4 (`x2` bit 17 set): `x1=root_pa, x2=asid[15:0] \| CNP[16] \| TCR_MASK[17], x3=tcr_clear, x4=tcr_set` | `x0 = 0`, `x1 = 0` | Structural checks: refuses `mon_asid`, validates `new_tcr` mutable/one-way bits & `TG0 != 11`, accepts **any** architecturally aligned `root_pa` (incl. `0`/reserved and 16-byte-aligned 16 KiB `T0SZ=16` L0 slab roots); BBM + local TLBI on exit if TCR changed | Plus requires whole-frame alignment (`16K`/`4K`/`64K`), pins typed `USER` root, and bounds `T0SZ` to root level |
| `0x010A` | `APPROVE_EXEC` | `x1 = start_pa`, `x2 = pages`, `x3 = flags` | `x0 = -95` (`REGS`) / `0`, `x1 = fail_idx` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Scanner-gated `ORDINARY -> KERNEL_EXEC` |
| `0x010B` | `PARK` | `0..0` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Secondary-CPU barrier during `ADOPT` |
| `0x010C` | `ARM_CPU` | `x1 = arm_flags` (`0` = initial, `BIT(0)` = rearm) | `x0 = 0`, `x1 = 0` | Verifies VHE + SPRR EL1/EL0 locks + `SPRR_PERM_EL0` kernel slots zero + `TCR` invariants + `ASID != mon_asid` + canonical 2 KiB-aligned upper-half `VBAR_EL1`; captures `kernel_root_pa`, `host_vbar_el1`, & baseline (no `TTBR0` pin); arms GXF bit 3 | Same, plus verifies `TTBR1 == adopted kernel_root_pa`, verifies & pins `VBAR_EL1` as `KERNEL_EXEC`, and pins active `TTBR0` root |
| `0x010D` | `SET_TCR` | `x1 = tcr_el1` | `x0 = 0`, `x1 = 0` | Structural check: mutable `T0SZ[5:0] \| EPD0[7] \| TG0[15:14]` + one-way `0->1` `HD[40] \| E0PD1[56]` (latched per CPU, never cleared); `TG0 != 11`; `T0SZ` in `16..48` | Same, except `HD[40]` is **refused** (`E0PD1[56]` only), plus `TG0`/`T0SZ` must match active pinned user root when `EPD0 == 0` |
| `0x010E` | `SET_SCTLR` | `x1 = sctlr_el1` | `x0 = 0`, `x1 = 0` | Mutable `GL2_PT_SCTLR_MUTABLE_MASK` (`0x980417D8C8002000`) + one-way `1->0` `UCT[15]` and `SPAN[23]` (latched per CPU, never reverted to `1`) | Identical |
| `0x010F` | `SET_MAIR` | `x1 = mair_el1` | `x0 = 0`, `x1 = 0` | Must equal `host_mair_el1` baseline | Identical |
| `0x0110` | `SET_HCR` | `x1 = hcr_el2` | `x0 = 0`, `x1 = 0` | Exact `host_hcr_el2` (restores `host_vbar_el1` if guest VBAR active), or guest class (`E2H\|VM\|SWIO\|TIDCP` set, `TGE` clear) with `active_s2_root_pa != 0` (installs slot-0 guest `VBAR_EL1` if registered) | Same, plus fails closed (`-EACCES`) on guest class if slot-0 guest `VBAR_EL1` was not registered before arming |
| `0x0111` | `SET_STAGE2` | `x1 = s2_root_pa` (`0` = clear), `x2 = vttbr_meta`, `x3 = vtcr_el2` | `x0 = 0`, `x1 = 0` | Validates `vttbr_meta` and `vtcr_el2` (`TG0=16K, DS=0, SL2=0, PS<=48b`, concatenated `N` in `{1,2,4,8,16}`); accepts **any** `N * 16 KiB`-aligned `s2_root_pa` | Same, plus pins all `N` contiguous typed `S2_PT` root pages matching `VTCR.SL0` |
| `0x0112` | `ENTER_GUEST_CTX` | `x1 = s2_root_pa` (`0` = reuse), `x2 = vttbr_meta \| (vbar_slot << 1)`, `x3 = vtcr`, `x4 = hcr`, `x5 = hcrx` | `x0 = 0`, `x1 = 0` | Structural checks on `hcr` (guest class), `hcrx`, `vtcr`, `vttbr_meta`; accepts **any** aligned `s2_root_pa`; writes `VTCR`/`VTTBR`/`HCRX`/`HCR` + registered `guest_vbar[slot]` (slot 0 optional if unregistered) | Same, plus pins typed `S2_PT` root and **requires** `guest_vbar[slot]` registered pre-arming (`-EACCES` otherwise), atomically swapping `VBAR_EL1` |
| `0x0113` | `LEAVE_GUEST_CTX` | `x1 = flags` (`BIT(0)` unpin S2, `BIT(1)` skip HCRX) | `x0 = 0`, `x1 = 0` | Restores `host_hcrx_el2` (unless `SKIP_HCRX`), `host_hcr_el2`, and per-CPU `host_vbar_el1`; clears `VTTBR_EL2` if `UNPIN_S2` | Same, plus unpins `S2_PT` root |
| `0x0114` | `STAGE2_TLBI` | `x1 = s2_root_pa`, `x2 = vttbr_meta`, `x3 = tlbi_op [| HAS_VTCR | (vtcr32 << 32)]`, `x4 = arg0`, `x5 = arg1` | `x0 = 0`, `x1 = 0` | Validates `tlbi_op`/`args`/`vttbr_meta` (and optional `VTCR_EL2[31:0]` when `HAS_VTCR` set); accepts aligned `s2_root_pa`; runs `TGE=0` TLBI in GL2 and restores `host_hcr_el2`/`VTTBR_EL2`/`VTCR_EL2` | Same, plus pins all validated `S2_PT` root pages |
| `0x0115` | `SET_CPU_START` | `x1 = target_cpu` (dense FDT logical slot), `x2 = req_pa`, `x3 = flags (0)` | `x0 = 0`, `x1 = 0` | Copies 64-byte `gl2_pt_cpu_start_req` via `mon_ttbr0`; validates `kernel_root_pa`, `mair`, `tcr` (`EPD0=1` + one-way policy), `sctlr` (one-way policy), `vbar` (canonical 2 KiB-aligned upper-half VA), `entry_va` (4 B aligned, non-zero); **skips** `KERNEL_EXEC` walk; cleans to PoC + `sev` | Same (refusing `HD`), plus refuses `MONITOR` `req_pa` and walks `kernel_root_pa` to verify both `vbar_el1` and `entry_va` map to `KERNEL_EXEC` |
| `0x0116` | `PREPARE_SLEEP` | `x1 = flags (0 \| DISABLE_DCACHE \| ABORT)` | `x0 = 0`, `x1 = 0` | Clears `VTTBR = 0`, sets `TCR.EPD0 = 1` (baseline 16 KiB `TG0`/`T0SZ`), clears `TTBR0 = 0`, flushes local TLB, transitions to `PARKED_SLEEP` (keeping `SCTLR.C = 1` unless `DISABLE_DCACHE` is set, which cleans-and-invalidates the GL2 stack + CPU state to PoC first); `ABORT` returns `PARKED_SLEEP -> REARMED` with `EPD0 = 1`/`TTBR0 = 0` and restores `SCTLR.C` if cleared | Same, and drops active `USER` and `S2_PT` root pins only after walks are disabled and local TLB is flushed |
| `0x0117`..`0x0118` | `DEV_TLBI` / `_BATCH` | *(reserved)* | `x0 = -38` (`ENOSYS`) | Reserved for planned DART Gen3 TLBI | Reserved |
| `0x0119` | `SET_USER_PERM` | `x1 = sprr_perm_el0` | `x0 = 0`, `x1 = 0` | Enforces kernel slots `0..3, 8, 10, 11` (`0x0000FF0F0000FFFF`) stay `0` and slot 9 is `0` or `9` (EL0 execute-only when EL1 slot 9 is `0`); writes `SPRR_PERM_EL0` | Identical |
| `0x011A` | `WRITE_RANGE` | `x1..x5` | `x0 = -95` (`REGS`) / `0`, `x1 = acc/fail` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Compact range SET/CLEAR/CHPROT |
| `0x011B` | `AT_EXEC` | `x1 = req_pa`, `x2 = flags (0)` | `x0 = 0`, `x1 = PAR_EL1` | Copies `gl2_pt_at_req` via `mon_ttbr0`; validates `at_op`, `hcr` (`E2H\|VM`, `!TGE`), `vtcr`; accepts **any** aligned `s2_root_pa`; runs `AT` in GL2 and restores host state | Same, plus refuses `MONITOR` `req_pa` and pins typed `S2_PT` root |
| `0x011C` | `GET_STATS` | `x1 = target_cpu` (or `0xFFFFFFFF` = self), `x2 = op (0x0100..0x011F)` / `0` (total calls) / `1` (total errors), `x3 = flags` (`BIT(0)` = reset CPU counters) | `x0 = 0`, `x1 = count` | Reads (or resets) per-CPU per-op counter | Identical |
| `0x011D` | `GET_LAST_ERR` | `x1 = target_cpu` (or `0xFFFFFFFF` = self), `x2 = field` (`0`=summary, `1`=arg0, `2`=arg1, `3`=seq, `4`=code, `5`=op; ABI v1.12: `6`=adopt_pa, `7`=adopt_va, `8`=adopt_rule, `9`=adopt_insn, `10`=adopt_pte), `x3 = flags` (`BIT(0)` = clear, fields `0..5` only) | `x0 = 0`, `x1 = val` | Returns last refusal details (`field=0`: `err32 \| op16<<32 \| seq16<<48`) or structured `ADOPT` refusal fields (`6..10`) without debugger | Identical |
| `0x011E` | `SET_PANIC_ENTRY` | `x1 = entry_va` (`0` = clear before arming), `x2 = panic_arg`, `x3..x5 = 0` | `x0 = 0`, `x1 = 0` | Registers kernel upper-half panic entry for non-intact GL2 aborts (`GXF_ABORT_EL1`, bad SP); 4-byte aligned upper-half VA | Same, plus walks `kernel_root_pa` to verify `entry_va` maps to `KERNEL_EXEC` |
| `0x011F` | `PATCH_EXEC` | `x1 = target_va`, `x2 = insn \| buf_pa \| u64`, `x3 = word_count`, `x4 = flags`, `x5 = 0` | `x0 = -95` (`REGS`) / `0`, `x1 = fail_idx` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Mediated write to a `KERNEL_EXEC` frame (single word, 1..64 word range/fill, or 64-bit literal) via `mon_ttbr0` after instruction scanning + D-cache/I-cache maintenance |
| `0x0120` | `DART_REGISTER_MMIO` | `x1 = pa_base`, `x2 = size`, `x3 = flags` (`BIT(0)` = T8110 layout, `BIT(1)` = DART2 PTE format, `BIT(2)` = T8020 USB4 64-stream layout) | `x0 = -95` (`REGS` or unmediated) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Claim-only after `ADOPT`: matches an exact entry in the loader-built sealed DART/SART inventory (up to `GL2_PT_MAX_DMA_MMIO` = 128). Returns `-EOPNOTSUPP (-95)` if the loader marked the entry `UNMEDIATED`, `-EACCES (-13)` if absent or kind/flags mismatch. Flushes kernel TLBs, scans Stage-1/Stage-2 tables to reject writable or Stage-2 aliases, probes live TTBR/TCR/remap state, and maps the window into `mon_ttbr0` (idempotent once ready) |
| `0x0121` | `DART_WRITE_MMIO32` | `x1 = mmio_va`, `x2 = val32`, `x3 = 0` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Walks `kernel_root_pa` to verify `mmio_va` is EL2-RO / GL2-RO (SPRR slot 11, `G:R, N:RO`) inside a claimed DART window, then accesses hardware strictly through `mon_ttbr0` (never dereferencing `mmio_va`). Enforces per-layout offset, TCR bit, and exact `TLB_CMD` allowlists; rejects bypass bits and T8110 remap+translate/4L; pins valid `TTBR` `DART_PT` roots at matching depth; defers old-root and live-PTE unpins until a verified flush completes (requiring `CTC_FLUSH` `0x600` for non-leaf pins on `PARAMS2.CTC` DARTs) |
| `0x0122` | `DART_WRITE_ENTRY` | `x1 = tbl_pa`, `x2 = idx`, `x3 = new_pte`, `x4 = lvl[1:0] \| F_MMIO[8]` | `x0 = -95` (`REGS`) / `0` or `-11` (`AGAIN`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Writes a validated DART branch (`lvl 1..2 ->` unlinked `DART_PT` child at `lvl+1` with matching format, strict tree) or leaf (`lvl 3 -> ORDINARY` RAM pinned against retype, or non-sensitive MMIO when `F_MMIO` set); displaced pins on live-TTBR tables remain held until matching DART TLB flush completes |
| `0x0123` | `DART_CMPXCHG_ENTRY` | `x1 = tbl_pa`, `x2 = idx`, `x3 = old`, `x4 = new`, `x5 = lvl[1:0] \| F_MMIO[8]` | `x0 = -95` (`REGS`) / `0` or `-11`, `x1 = actual` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Atomic validated CAS on a `GL2_PT_FRAME_DART_PT` slot (rolls back acquired ref on `-EAGAIN`; defers displaced pin release on live tables until TLB flush) |
| `0x0124` | `DART_WRITE_RANGE` | `x1 = tbl_pa`, `x2 = idx \| cnt<<32`, `x3 = first_pte`, `x4 = pa_step`, `x5 = mode[7:0] \| F_MMIO[8]` | `x0 = -95` (`REGS`) / `0` or `-11`, `x1 = fail_idx` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | All-or-nothing leaf `SET` (mode 0) or `CLEAR` (mode 1) for up to `GL2_PT_MAX_RANGE` (512) contiguous entries; returns `-EAGAIN` before mutating if deferred TLBI quarantine lacks capacity for live-table releases |
| `0x0140` | `SART_REGISTER_MMIO` | `x1 = pa_base`, `x2 = size`, `x3 = flags` (`0`=v0, `BIT(0)`=v2, `BIT(1)`=v3, `BIT(2)`=v4) | `x0 = -95` (`REGS` or unmediated) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Claim-only after `ADOPT`: matches an exact entry in the loader-built sealed inventory (`-EOPNOTSUPP` if unmediated, `-EACCES` if absent or mismatch). Non-unmediated SART windows have their boot entries snapshotted and pinned at `ADOPT`; claim verifies no Stage-1 writable or Stage-2 aliases exist |
| `0x0141` | `SART_WRITE_MMIO32` | `x1 = mmio_va`, `x2 = val32`, `x3 = 0` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Walks `kernel_root_pa` to verify `mmio_va` is EL2-RO / GL2-RO (SPRR slot 11, `G:R, N:RO`) inside a claimed SART window, then accesses hardware strictly through `mon_ttbr0`. Allows only per-version `CONFIG`/`PADDR`/`SIZE` offsets, rejects unknown `CONFIG` bits and active zero-size entries (`flags != 0 && size == 0`), and validates/pins every enabled SARTv0/v2/v3/v4 region against `GL2_PT_FRAME_ORDINARY` RAM (or pre-existing non-RAM boot regions) |
| `0x0142` | `DMA_CHECK_PA` | `x1 = pa`, `x2 = size`, `x3 = 0` | `x0 = -95` (`REGS`) / `0` (`FULL`) | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Returns `0` iff `[pa, pa + size)` lies wholly in tracked non-frozen `GL2_PT_FRAME_ORDINARY` RAM |
| `0x0150` | `SET_GUEST_VBAR` | `x1 = vbar_va`, `x2 = slot (0..3)`, `x3 = flags (0)` | `x0 = 0`, `x1 = 0` | Pre-arming write-once registration of canonical 2 KiB-aligned upper-half guest `VBAR_EL1` (`-EACCES` once any CPU is armed, `-EBUSY` if slot already set) | Same, plus walks `kernel_root_pa` to verify `KERNEL_EXEC` (`k_exec && !writable`) and pins the frame (`ref_cnt += 1`) against demotion |
| `0x0151` | `PRE_ADOPT_WRITE` | `x1 = tbl_pa`, `x2 = idx (0..2047)`, `x3 = pte` | `x0 = 0`, `x1 = 0` | **Returns `GL2_PT_ERR_OPNOTSUPP (-95)`** | Before `ADOPT` succeeds only: stores one entry in an `ORDINARY` page outside monitor memory so the kernel can undo its pre-`ADOPT` preparation after a refusal (`-EBUSY` once active) |

### Direct read-only diagnostics, liveness breadcrumbs, and crash record (`RO_VIEW`)

In addition to `GET_STATS` (`0x011C`) and `GET_LAST_ERR` (`0x011D`), the monitor
publishes four structures inside the `RO_VIEW` carveout (`carveout_base + 0x40000`,
SPRR slot 8 `G:RW, N:RO`) that the kernel can read directly at native memory
speed without making `genter` calls:

1. **Per-CPU diagnostics, liveness breadcrumbs, reset-path status, `ADOPT` refusal record, and GPU UAT scan refusal records (`RO_VIEW + 0x4000`, `11264` bytes):**
   `struct gl2_pt_diag_view` (`magic = 0x474c3244` `"GL2D"`, discoverable via
   `GL2_PT_CAP_DIAG_RO_OFF` and `GL2_PT_CAP_DIAG_RO_SIZE = 11264`) holds each
   CPU's 32 per-opcode 64-bit call counters, last-error record (`last_err`,
   `last_err_op`, `last_err_arg0`, `last_err_arg1`, `last_err_seq`,
   `total_calls`), two always-on 64-bit liveness breadcrumbs, (appended at
   offset `GL2_PT_DIAG_RESET_OFF = 10304` in ABI v1.8) `struct gl2_pt_cpu_reset_diag cpu_reset[32]`,
   and (appended at offset `GL2_PT_DIAG_ADOPT_OFF = 10816` in ABI v1.12,
   preserving all v1.4–v1.11 offsets) `struct gl2_pt_adopt_diag adopt_fail`
   (64 bytes: `seq`, `err`, `fail_pa`, `fail_va`, `pte`, `rule_id`, `insn`,
   `reason`, `level`, `reserved`):
   * `last_op_entered` (`+304`): written in `gl2_ftpm_entry` immediately after
     the entry frame is live as `(++seq << 16) | (op & 0xFFFF)`.
   * `last_op_completed` (`+312`): written in `.Lgl2_return` immediately before
     restoring caller context with the same `(seq << 16) | (op & 0xFFFF)`.
   * `cpu_reset[slot]` (`+10304 + slot * 16`, 16 bytes per slot: `uint64_t status`,
     `uint64_t mpidr`): updated by each secondary/waking core across the reset
     hand-off and cleaned to PoC while the MMU is off so an armed boot CPU can
     poll progress after `SET_CPU_START` without `genter` calls:
     * Healthy milestones (bit 7 clear): `0 = NONE`, `1 = WAITING` (parked in
       reset `WFE` loop), `2 = PREP_MMU` (woke on `start_req`, configuring
       SPRR/EL2), `3 = TRAMPOLINE` (entering `gl2_ptmon_reset_trampoline` to
       enable MMU + GXF), `4 = IN_GL2` (entered `gl2_ftpm_reset_entry`),
       `5 = ARMED` (`gl2_pt_cpu_reset_enter` succeeded; entering kernel text).
     * Failure encoding (bit 7 `GL2_PT_RESET_ST_FAILED = 0x80` set):
       `0x80 | (stage & 0x7F) | ((reason & 0xFF) << 8) | ((uint64_t)(uint32_t)detail << 16)`,
       where `reason` is one of `GL2_PT_ABORT_RESET_FAIL (4)` (with negative
       `rc` in `detail`), `GL2_PT_ABORT_RESET_BAD_MPIDR (5)`,
       `GL2_PT_ABORT_RESET_BAD_STATE (6)` (bad `start_req` / baseline /
       mon_ttbr0), or `GL2_PT_ABORT_RESET_EXC (7)` (EL2 sync/SError exception
       during reset, with `ESR_EL2` in `detail`).
   * **Cost:** two cached L1 stores on the CPU's own cache line (~2–4 ns total);
     always enabled. If a CPU hangs inside GL2, another CPU (or a panic handler)
     sees `last_op_entered != last_op_completed` and immediately identifies the
     stuck opcode and sequence number.
2. **GL2 abort/exception crash record (`RO_VIEW + 0x8000`, `128` bytes):**
   `struct gl2_pt_crash_record` (`magic = 0x474c3243` `"GL2C"`, `version = 1`,
   discoverable via `GL2_PT_CAP_CRASH_RO_OFF = 0x8000` and
   `GL2_PT_CAP_CRASH_RO_SIZE = 128`, advertised by `GL2_PT_FEAT_CRASH_REC`).
   Written by the GL2 abort/vector entry (`gl2_ftpm_entry.S`) using **registers
   only** before touching or trusting the GL2 stack, and also populated by the
   non-rebooting secondary reset failure handler (cleaned to PoC before parking
   in `WFE`):
   * Records `magic`, `version`, monotonic `seq`, `cpu_slot` (`0..31` or
     `0xFFFFFFFF`), `check_failed` (`0`=intact frame `-EFAULT`, `1`=SP below
     `STACKS`, `2`=SP above `STACKS`, `3`=no `GL2_FRAME_LIVE` sentinel,
     `4`=reset-entry `gl2_pt_cpu_reset_enter` failure, `5`=reset unmapped
     MPIDR, `6`=reset invalid state/baseline/carveout, `7`=reset-path EL2
     exception), `vector_slot` (`0..15` for `VBAR_GL1`, `0x10` for direct
     `GXF_ABORT_EL1`, `0x11` for reset-entry failure), `flags`
     (`PANIC_REDIRECT`, `FROM_GUARDED`, `INTACT_FRAME`), `op`, `arg0` (holds
     the failing core's `MPIDR_EL1` for all `GL2_PT_VEC_RESET_FAIL` records),
     `arg1` (stage/detail on reset failure), `esr_gl1` (or `ESR_EL2` on EL2
     reset exception), `elr_gl1` (or `ELR_EL2`), `far_gl1` (or `FAR_EL2`),
     `spsr_gl1` (or `SPSR_EL2`), `aspsr_gl1`, `sp_at_abort`, `orig_elr_gl1`,
     `orig_spsr_gl1`, and `tcr_at_abort`, published with `stlr` + `dsb ishst`
     (plus `dc civac` + `dsb sy` when written with MMU off).
   * **Intact entry frame (`check_failed == 0`):** preserves the existing
     `-EFAULT` unwind path so the kernel can also inspect the crash record right
     after observing `-14`.
   * **Non-intact frame (`check_failed != 0`, e.g., `GXF_ABORT_EL1` from EL2 or
     EL0, or corrupted stack):** instead of silently looping forever, if the
     kernel registered `panic_entry_va` via `GL2_PT_OP_SET_PANIC_ENTRY`, the
     abort stub sets `GL2_PT_CRASH_F_PANIC_REDIRECT`, clears `ASPSR_GL1` to `0`
     (normal world), sets `ELR_GL1 = panic_entry_va` and `SPSR_GL1 = 0x3c9`
     (`EL2h`, DAIF masked), places `x0 = &crash_record` (RO_VIEW VA) and
     `x1 = panic_arg`, scrubs `x2..x18`, and executes `gexit` so Linux can log
     every field to console/pstore and `panic()`. Falls back to `wfe` halt only
     if no panic entry was registered.
   * **No cross-reset RAM persistence:** On Apple Silicon, hardware watchdog
     reset re-runs iBoot, which re-initializes DRAM/MCC and randomizes the CTXR
     execution window on every boot; neither Aura nor Linux provides a reliable
     warm-RAM region across WDT cold reset. Crash diagnostics therefore rely on
     immediate `gexit` redirection into the kernel panic path rather than
     post-reset RAM scavenging.
3. **Sealed boot-time DMA inventory (`RO_VIEW + 0xC000`, `3088` bytes):**
   `struct gl2_pt_dma_inv_view` (`magic = 0x474c3249` `"GL2I"`, `version = 1`,
   discoverable via `GL2_PT_CAP_DMA_INV_RO_OFF = 0xC000` (28) and
   `GL2_PT_CAP_DMA_INV_RO_SIZE = 3088` (29)). Populated by Stage 2 in `FULL`
   mode immediately after sealing `pt->dma.mmio[]` (zeroed in `REGS` mode; no
   new monitor opcode required). Holds a 16-byte header (`magic`, `version` =
   `2` (`GL2_PT_DMA_INV_VERSION`, bumped for the `pre_ps` sentinel `0x0F`),
   `count`, `tunable_total`, `tunable_overflow`) followed by up to 128 24-byte
   `struct gl2_pt_dma_inv_entry` records (`pa_base`, `size`, `kind`, `flags`,
   `state`, `tun_count`, `reason`, `probe_flags`, `pre_ps`, `pd_count`).
   `probe_flags` (`GL2_DMA_PROBE_F_*`) records loader and `ADOPT`-time deferred
   USB probe decisions (`did_power`, `deferred`, `adopt_ran`,
   `adopt_promoted`, `adopt_gated` (all PDs `PWRGATE` at `ADOPT`),
   `usb_retained`, `adopt_saw_tcr`, `adopt_saw_ttbr`); `pre_ps` packs
   `min[3:0] | (max[3:0] << 4)` of pre-probe PMGR `ACTUAL` (`0x0F` =
   `GL2_DMA_PRE_PS_NONE` when none recorded, since `min > max` cannot occur for
   a valid range). State bit `GL2_DMA_INV_S_ADOPTED` (`BIT(9)`) marks entries
   processed by `ADOPT` finalize; `GL2_DMA_INV_S_FAULTED` (`BIT(10)`) marks an
   IOMMU latched faulted after an unrecoverable T8110 `TTBR` readback mismatch
   (all subsequent `WRITE_MMIO32` calls to it return `-EACCES`);
   `GL2_DMA_INV_S_RO_ONLY` (`BIT(11)`) marks a disabled compatible address
   range (`apple,dart-smmu` or `*-dart-smmu`, explicit `status = "disabled"`,
   page-aligned `reg[0] >= 1` page) sealed read-only (never probed, no
   tunables/power domains recorded, never contributes leaf-allowlist entries,
   skipped by `ADOPT` without MMIO access, claim returns `-EOPNOTSUPP` without
   changing state, writes refused, and protected against writable stage-1,
   stage-2, and IOMMU leaf mappings). Sealing blocks register writes only; if
   firmware runs the hardware behind a disabled node, its translation state is
   not controlled or read by the monitor. Reason codes
   (`GL2_DMA_INV_REASON_*`): `0 = mediated`, `1 = quiesced`, `2 = compat`,
   `3 = geometry`, `4 = dt-prop`, `5 = exempt-consumer`, `6 = hw-locked`,
   `7 = live-usb`, `8 = power-fail`, `9 = fault`, `10 = hw-locked-claim`,
   `11 = ro-sealed`, `12 = missing-oas`, `13 = reset-vector` (additive; no ABI
   version bump because existing kernels already map every non-`UNMEDIATED`
   entry read-only via SPRR slot 11). Kind `GL2_DMA_INV_KIND_CPU_RESET = 4`
   with reason `13` is a CPU reset-vector register page sealed in place of a
   missing hardware lock (see the reset-vector check below); it is always
   `RO_ONLY`, and after `ADOPT` also `MON_MAPPED`. On
   `ACTIVATE_AND_ADOPT` success, `DART_REGISTER_MMIO`, `SART_REGISTER_MMIO`, and
   `DART_WRITE_MMIO32` `-EACCES`, the monitor updates the matching entry's
   `state`, `reason`, and `probe_flags` in place with a release store.
4. **Sealed merged DART leaf MMIO allowlist (`RO_VIEW + 0xD000`, `2064` bytes):**
   `struct gl2_pt_dma_leaf_view` (`magic = 0x474c324c` `"GL2L"`, `version = 1`,
   discoverable via `GL2_PT_CAP_DMA_LEAF_RO_OFF = 0xD000` (30) and
   `GL2_PT_CAP_DMA_LEAF_RO_SIZE = 2064` (31)). Holds a 16-byte header
   (`magic`, `version`, `count`, `pad`) followed by up to 128 16-byte
   `struct gl2_pt_dma_leaf_entry` records (`pa_base`, `size`, 16 KiB-aligned).
   Zeroed in `REGS` mode and on init failure.

---

## 1. Transport, Calling Convention, and Versioning

### 1.1 Entry mechanism and monitor address-space isolation

Calls enter GL2 through the monitor's fixed `genter` entry point (offset
`0x0100` in the monitor `CODE` region) after per-CPU setup (`0x0000`) has
installed the CPU's GL2 stack slot, registered the CPU in `setup_cpu_mask`,
and installed the GL2 exception vectors.

* **Input registers:**
  * `x0`: 64-bit opcode
  * `x1`..`x5`: operation arguments `arg0`..`arg4` (unused arguments must be `0`)
* **Output registers:**
  * `x0`: signed 64-bit status (`>= 0` on success, negative `GL2_PT_ERR_*` on error)
  * `x1`: 64-bit auxiliary output (`0` unless explicitly specified by the op)
* **Register preservation:**
  * Callee-saved registers `x19`..`x30`, the caller's GL1 exception context, and
    caller `TTBR0_EL1` / `TCR_EL1` are preserved across the call (except that a
    successful `GL2_PT_OP_SWITCH_USER_ROOT` updates the restored `TTBR0_EL1`
    and, on granule/`T0SZ` change, the restored `TCR_EL1`; and a successful
    `GL2_PT_OP_SET_TCR` updates the restored `TCR_EL1`).
  * Scratch registers `x2`..`x18` are zeroed before `gexit`.
  * The exit path executes `gexit` directly and **never clears `GXF_CONFIG_EL1`**
    or disables GXF after arming.
* **Monitor-private `TTBR0` isolation:**
  * The monitor never dereferences RAM, page tables, caller batch buffers, or
    its frame table through any kernel-controlled translation.
  * When `mon_ttbr0` is configured by the bootloader, the GL2 entry stub saves
    caller `TTBR0_EL1`, `TCR_EL1`, and `TTBR1_EL1` on the GL2 stack and loads
    the monitor's own immutable `TTBR0` root (built in monitor-owned
    `GL2_PT_FRAME_MONITOR` pages, mapping RAM and the frame table with `nG=1`
    and SPRR slot 1 `G:RW, N:--` under reserved `mon_asid`, with `TCR_EL1`
    configured for `EPD0=0`, `TG0=16 KiB`, `T0SZ=16`, Inner Shareable WB-WA,
    and **`A1` preserved unchanged** from the caller), restoring caller
    `TTBR1_EL1`, `TTBR0_EL1`, and `TCR_EL1` on exit (including on abort).
  * **Flush-free entry and exit for both `A1=0` and `A1=1`:**
    * When `caller_tcr.A1 == 0` (ASID in `TTBR0_EL1`) and lower-half geometry
      matches `16 KiB / T0SZ=16`, `msr ttbr0_el1, mon_ttbr0; isb` atomically
      switches both `BADDR` and `ASID` to `mon_asid` with zero `TLBI` (and zero
      `MSR TCR_EL1` when `EPD0=0`).
    * When `caller_tcr.A1 == 1` (ASID in `TTBR1_EL1`, stock Linux arm64), the
      entry stub preserves `A1=1`, disables `TTBR0` walks (`TCR_EL1.EPD0=1; isb`)
      if not already set so neither `(user_pgd, mon_asid)` nor
      `(mon_ttbr0, user_asid)` can be speculatively walked into the TLB,
      switches `TTBR1_EL1[63:48]` to `mon_asid` (keeping `TTBR1_EL1[47:0]`
      kernel root `BADDR` identical) and `TTBR0_EL1` to `mon_ttbr0`, then clears
      `EPD0=0`. Exit symmetrically sets `EPD0=1; isb`, restores `TTBR1_EL1`
      (updated in the frame slot by `SWITCH_USER_ROOT` when `asid_in_ttbr1=1`)
      and `TTBR0_EL1`, then restores `TCR_EL1`. Because `A1` and all geometry
      bits stay unchanged, **zero `TLBI` is issued on entry or exit** for
      16 KiB calls.
    * Whenever a non-`EPD0` geometry bit actually differs (e.g., 4 KiB or
      64 KiB user granules or a `TG0`/`T0SZ` transition), entry and exit issue
      a local `TLBI ALLE2` while `EPD0=1` so old- and new-granule TLB entries
      never coexist.
  * The entry stub immediately masks all asynchronous exceptions
    (`msr daifset, #0xf`) on entry so `SError` or `Debug` cannot interrupt the
    prologue or epilogue outside `GL2_FRAME_LIVE`.
* **Frozen monitor upper-half window:**
  * At activation (`GL2_PT_OP_ADOPT`), the monitor verifies that every 16 KiB
    page of its own running upper-half window `[code_base, code_base + 0x74000)`
    translates at L3 to `[carveout_pa, carveout_pa + 0x74000)` with the exact
    required SPRR permissions (`CODE`: `G:RX N:--`; `STATE`: `G:RW N:--`;
    `RO_VIEW`: `G:RW N:RO`; `MAILBOX`: `G:RW N:RW`; `STACKS`: `G:RW N:--`).
  * It then permanently freezes every L3 table page mapping that window
    (`GL2_FR_FROZEN`) and **only** the specific ancestor table slots
    `(table_pa, index)` on the path from `kernel_root_pa` down to those L3
    pages (`frozen_path[]`). Sibling slots in shared L0/L1/L2 parent tables
    remain writable for ordinary kernel mappings. No subsequent `WRITE_ENTRY`,
    `WRITE_BATCH`, `WRITE_RANGE`, `XCHG_ENTRY`, `CMPXCHG_ENTRY`, or `RETYPE`
    may alter any frozen L3 page or frozen ancestor slot (`-EACCES`).
* **Faults:**
  * Every `VBAR_GL1` vector (`0..15`) and direct `GXF_ABORT_EL1` (`0x10`)
    records `struct gl2_pt_crash_record` in `RO_VIEW + 0x8000` using registers
    only before touching or trusting the GL2 stack.
  * If the `GL2_FRAME_LIVE` entry frame is intact (`check_failed == 0`), the
    abort handler unwinds to the entry frame, runs `gl2_pt_abort_cleanup`
    (rolling back any in-progress `ADOPT`, releasing all per-CPU held
    `PT_LOCK`/`TYPE_LOCK` bits, clearing any `PARK` bit, and dropping
    `adopt_lock`), restores the original caller `TTBR0_EL1`/`TCR_EL1`, scrubs
    `x2`..`x18`, and returns `x0 = GL2_PT_ERR_FAULT (-14)`, `x1 = 0`.
  * If the entry frame is not intact (`check_failed != 0`, including normal
    EL2/EL0 permission faults on guarded-accessible pages delivered to
    `GXF_ABORT_EL1`), the handler redirects via `gexit` to the kernel's
    registered `panic_entry_va` (`GL2_PT_OP_SET_PANIC_ENTRY`) in `EL2h` with
    `x0 = &crash_record`, `x1 = panic_arg`, or halts if unregistered.

### 1.2 Opcode namespaces

| Range | Service |
| --- | --- |
| `0x0000`..`0x00FF` | Firmware TPM (`gl2_ftpm_abi.h`, unchanged) |
| `0x0100`..`0x01FF` | Page-table & register monitor (`gl2_ptmon_abi.h`, this spec) |

Existing opcode numbers and their argument/return contracts are never
renumbered or changed incompatibly within a major ABI version.

### 1.3 Status codes

| Symbol | Value | Meaning |
| --- | ---: | --- |
| `GL2_PT_OK` | `0` | Operation succeeded |
| `GL2_PT_ERR_PERM` | `-1` | Not in GL2, `HCR_EL2.E2H == 0`, SPRR EL1 not locked, or CPU not armed |
| `GL2_PT_ERR_IO` | `-5` | Monitor state uninitialized, layout not set, or monitor not active |
| `GL2_PT_ERR_AGAIN` | `-11` | `CMPXCHG_ENTRY` observed slot value != expected, or `PARK` aborted |
| `GL2_PT_ERR_ACCES` | `-13` | Validation rule violation, policy mismatch, frozen slot, or scanner rejection |
| `GL2_PT_ERR_FAULT` | `-14` | Hardware abort or physical address outside managed RAM |
| `GL2_PT_ERR_BUSY` | `-16` | Frame referenced/non-empty/already typed, CPUs unparked, already active/armed, or in guest ctx |
| `GL2_PT_ERR_INVAL` | `-22` | Bad argument, alignment, level, index, flags, table attrs, `VTCR_EL2`, or non-zero page |
| `GL2_PT_ERR_NOSYS` | `-38` | Unsupported opcode, monitor `OFF`, or unattached scanner |
| `GL2_PT_ERR_OVERFLOW` | `-75` | Mapping, parent, or root-pin reference count overflow |
| `GL2_PT_ERR_OPNOTSUPP` | `-95` | Operation unavailable in active mode (e.g. page-table ops in `GL2_PT_MODE_REGS`) |

---

## 2. Empirical Hardware Observations & Probe Checklist

### 2.1 Single-machine probe observations (not a hardware specification)

The ABI v1.2–v1.4 arming, register-mediation, and DMA-boundary model is
motivated by test-image probe runs on **one M4 MacBook Air (J713)** on
secondary CPUs (sets 1–3 and DMA probes, 2026-12-15). These are empirical
observations on that single machine, not an architectural specification, and
must not be assumed to hold across other SoCs or revisions until verified:

* **A. EL2 system-register write blocking under GXF:** While GXF is enabled on
  a CPU (with SPRR configuration locked), EL2 writes to `HCR_EL2`, `HCRX_EL2`,
  `TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`, `VTTBR_EL2`,
  and `VTCR_EL2` take an undefined-instruction exception at EL2 (even writing
  back the same value). With GXF disabled they succeed. Not blocked in either
  state: `VBAR_EL1`, `ELR_EL1`, `TPIDR_EL1`, `CPACR_EL1`, `MDCR_EL2`,
  `CONTEXTIDR_EL1`, `VNCR_EL2`, fine-grained trap registers (`HFG*`),
  `CPTR_EL2`, `CNTHCTL_EL2`, `VMPIDR_EL2`, `VPIDR_EL2`, `HSTR_EL2`, and tested
  guest `_EL12` registers (`SCTLR_EL12`, `TTBR0_EL12`, `TTBR1_EL12`,
  `TCR_EL12`, `MAIR_EL12`, `VBAR_EL12`, `CPACR_EL12`, `ESR_EL12`, `FAR_EL12`,
  `ELR_EL12`, `SPSR_EL12`). `TCR2_EL1`, `SCTLR2_EL1`, PIE, and POE are not
  implemented on that CPU.
* **A2. GL2 writes to blocked registers (probe sets 2 & 3):** From GL2 with GXF
  enabled and `GXF_CONFIG_EL1` bit 3 set, writes to `HCR_EL2`, `HCRX_EL2`,
  `TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`, `VTTBR_EL2`,
  and `VTCR_EL2` all succeed, and changed values (`TTBR0_EL1`, `HCRX_EL2`)
  written from GL2 are observed by EL2 after `gexit`.
* **B. `GXF_CONFIG_EL1` (`s3_6_c15_c1_2`) bits (written from GL2):**
  * Bit 0 (`GL2_GXF_CONFIG_EN`): enables GXF.
  * Bit 3 (`GL2_GXF_CONFIG_LOCK_EL2`): traps EL2 writes to `GXF_ENTER_EL1`,
    `GXF_ABORT_EL1`, and `GXF_CONFIG_EL1`; GL2 can clear bit 3 again.
  * Bit 5 (`GL2_GXF_CONFIG_LOCK_STICKY`): same EL2 trapping, plus sticky — GL2
    cannot clear bit 5 and subsequent GL2 writes to `GXF_CONFIG_EL1` trap.
  * Bits 1, 2, 4, and 6 (tested individually on fresh CPUs in probe set 2):
    read back and clear cleanly when cleared by GL2, and do not block kernel
    writes to the GL registers (with bit 4 set, an EL2 read of `VBAR_GL1`
    succeeded where it otherwise traps). An earlier note describing bits 1, 2,
    and 4 as sticky was an ordering artifact of probe set 1.
  * Bits 7..63: did not read back when tested one at a time from GL2.
* **C. `SPRR_CONFIG_EL1` (`s3_6_c15_c1_0`) bits (probe sets 2 & 3):**
  * Bit 0 (`GL2_SPRR_CONFIG_EN`): enables SPRR.
  * Bit 2 (`GL2_SPRR_CONFIG_LOCK_CONFIG`): sticky lock on `SPRR_CONFIG_EL1`
    itself (a subsequent clearing write faulted).
  * Bit 4 (`GL2_SPRR_CONFIG_LOCK_USER_PERM`): EL2 writes to `SPRR_PERM_EL0` are
    silently ignored and EL2 writes to `SPRR_UMASK0` trap; **GL2 writes to
    `SPRR_PERM_EL0` succeed and EL2 sees the new value**; **EL0 can still read
    and write `SPRR_UPERM_EL0` and toggle a JIT page between writable and
    executable identically to when bit 4 is clear**, provided `SPRR_UMASK0` is
    programmed before bit 4 is locked.
  * Bit 5 (`GL2_SPRR_CONFIG_LOCK_KERNEL_PERM`): causes EL2 writes to
    `SPRR_PERM_EL1` (`SPRR_KERNEL`) to be silently ignored.
  * Bits 1, 3, 6, and 7: read back and clear with no observed effect.
  * Bits 8..63: did not read back.
  * With `GXF_CONFIG_EL1` bit 3 alone (without `SPRR_CONFIG_EL1` bit 4),
    `SPRR_PERM_EL0` and `SPRR_UMASK0` remain writable from EL2.
* **D. Guest entry and guest Stage-1 writes:** `eret` from GL2 with saved
  state `EL1h` was an illegal return (stayed in GL2). Guests are therefore
  entered from EL2 (`eret`) and exit back to EL2; the monitor mediates only
  the blocked control-register writes around the world switch. A guest writing
  its own Stage-1 registers with host GXF enabled and locked is not trapped
  and causes no exit.
* **E. Guest `genter`:** A guest executing `genter` at guest EL1 or EL0 takes
  an undefined-instruction exception inside the guest; the monitor is not
  entered.
* **F. Call latency:** An empty `genter`/`gexit` round trip measured ~76 ns on
  one core type and ~134 ns on the other on that machine.
* **G. GL2 `TLBI`, `AT`, and `gexit` redirection (probe set 3):**
  * From GL2, `TLBI ALLE1IS`, `VMALLS12E1IS`, `IPAS2E1IS`, `VALE1IS`, `ALLE2`,
    and `AT S1E1R` all execute both with `HCR_EL2.TGE == 1` and with `TGE`
    cleared inside GL2 (and `HCR_EL2` restored cleanly).
  * `gexit` to a different kernel address works in `EL2h`, and in `EL2t` with
    a new stack pointer (validating the secondary/wake reset-entry handoff).
* **H. EL2 `LDTR`/`STTR` against `AP[1]==0` pages (probe set 3):** The probe
  crashed the machine immediately with no output or log and was not rerun. This
  question remains **unanswered**; with `SPRR_CONFIG_EL1` bit 4 locked, it no
  longer decides anything.
* **I. DART and SART DMA probes (`dart_scaler0`, 2026-12-15):**
  * DART `PROTECT_LOCK` is sticky from EL2 and blocks `TCR` (including bypass
    and remap), while `TTBR`, stream enable/disable, and `TLB_CMD` remain
    writable.
  * Read-only EL2 mapping of DART register pages works cleanly: reads succeed,
    stores take a clean permission fault, and the register is unchanged.
  * Therefore the planned DMA mediation design maps DART register pages
    read-only to EL2 and mediates DART register writes through the monitor.
  * SART: no hardware lock register was found.
* **J. Linux pass-through call rates (measured on M4 Air):** With user-root
  `CnP` dropped (`ARM64_VMSA_CAP_NO_USER_CNP`), every address-space switch is
  a single `SWITCH_USER_ROOT` call (carrying `root_pa`, `asid`, `cnp`, and
  optional `tcr_clear`/`tcr_set` for granule switches), and `SCTLR_EL1` is
  written ~a dozen times per workload rather than per context switch.

### 2.2 Remaining hardware probes before trusting full enforcement

Items resolved by probe set 3 (GL2 writes to `SPRR_PERM_EL0` under bit 4, EL0
JIT toggling under bit 4, GL2 `HCRX_EL2` writes, GL2 `TLBI`/`AT` execution, and
`gexit` target redirection) have been moved to §2.1. Remaining open probes:

1. **Nested-virt `VNCR_EL2` permission domain:** Confirm that `NV2` memory
   redirections via `VNCR_EL2` are checked against normal EL2 SPRR permissions
   (never GL2 permissions) and therefore cannot reach `N:--` or `N:RO` monitor
   or page-table frames.
2. **DART Gen3 `TLBI VALE1OS` from GL2:** On Gen3 DART hardware, confirm
   whether `TLBI VALE1OS, xzr` from GL2 still requires clearing `HCR_EL2.TGE`
   around the command pair write and `tlbi`.
3. **Cross-SoC and full-lifecycle verification:** Repeat probes A–G on all
   target Apple Silicon generations (M1/J313, M4/J713, M5/J716c) across both
   P-cores and E-cores, and prove the `aura-ptmon=regs` boot hand-over,
   secondary-CPU start, `PREPARE_SLEEP`, and locked-RVBAR deep-sleep wake path
   end-to-end on hardware.
4. **Host EL0 execution & guarded-slot abort routing under `GXF_CONFIG_EL1.EN=1`:**
   Confirm on hardware that normal EL0 execution, `SVC`, copy-on-write page
   faults, SPRR slot 9 execute-only (`G:R, N:X`), and JIT-RX (`G:RW, N:RX`)
   pages route exceptions to `VBAR_EL1` as expected and do not spuriously enter
   `GXF_ABORT_EL1`, and confirm whether `GXF_ABORT_EL1` fires on every normal
   EL2/EL0 permission fault where `G > N` (as observed in `sprr_test_permissions`
   for `G:RX, N:--` / `G:RW, N:--` / `G:RW, N:RO`).
5. **`genter` automatic `DAIF` masking:** Whether hardware `genter` masks
   `DAIF.A`/`D`/`I`/`F` automatically is unmeasured; the monitor entry stub
   executes `msr daifset, #0xf` unconditionally as its first instruction so
   correctness does not rely on hardware masking.

---

## 3. Trust Model, Activation, Arming, and CPU Lifecycle

### 3.1 Activation trust boundary

* The OS kernel is **trusted until `GL2_PT_OP_ADOPT` completes activation and
  every online CPU completes `GL2_PT_OP_ARM_CPU`**.
* Prior to `ADOPT`, the kernel still holds direct write access to its page
  tables. If multiple CPUs have completed `gl2_ftpm_setup` (`setup_cpu_mask`
  has other CPUs set), every other registered CPU **must** enter
  `GL2_PT_OP_PARK` (`0x010B`) before the boot CPU calls `GL2_PT_OP_ADOPT`
  (`-EBUSY` otherwise).
* Any CPU that has never entered `gl2_ftpm_setup` cannot be observed by the
  monitor; the OS must either activate before bringing secondary CPUs online or
  register every online CPU via `gl2_ftpm_setup` and park them in
  `GL2_PT_OP_PARK`.
* **Post-activation `ADOPT` is forbidden (`-EBUSY`).** After activation, all
  new Stage-1 and Stage-2 address spaces and table pages are created from
  zeroed pages via `GL2_PT_OP_RETYPE` and populated via `WRITE_ENTRY` /
  `WRITE_BATCH`.

### 3.2 Bootloader-owned arming order and per-CPU state machine

A CPU that executes kernel code while un-armed can write translation control
registers freely and (if `SPRR_CONFIG_EL1` is not yet locked) bypass SPRR
`N:--` isolation. **Arming therefore belongs to the bootloader's reset path,
not to the kernel**: the bootloader owns the reset vector for the boot CPU,
for every secondary CPU start, and for every wake from deep sleep, and must
arm and lock each CPU **before** handing control to the kernel, every time.

Each CPU tracks an explicit lifecycle state in monitor-private memory:

```
GL2_PT_CPU_NEVER_STARTED (0)
   ├── boot CPU initial arm / secondary reset start ──► GL2_PT_CPU_ARMED (1)
   │                                                          │
   │                                             GL2_PT_OP_PREPARE_SLEEP
   │                                                          ▼
   │                                            GL2_PT_CPU_PARKED_SLEEP (2)
   │                                                          │
   │                                              reset-vector wake re-arm
   │                                                          ▼
   │                                             GL2_PT_CPU_REARMED (3) ──┐
   │                                                          ▲           │
   │                                                          │  PREPARE_SLEEP
   │                                                          └───────────┘
```

A CPU is considered **armed** iff its state is `GL2_PT_CPU_ARMED` or
`GL2_PT_CPU_REARMED`. All mediated register operations (`SWITCH_USER_ROOT`,
`SET_TCR`, `SET_SCTLR`, `SET_MAIR`, `SET_HCR`, `SET_STAGE2`,
`ENTER_GUEST_CTX`, `LEAVE_GUEST_CTX`, `STAGE2_TLBI`, `SET_CPU_START`,
`PREPARE_SLEEP`) require the calling CPU to be armed (`-EPERM` otherwise).

#### Boot CPU single hand-over moment (`SET_LAYOUT -> ADOPT -> ARM_CPU`)

Before the boot CPU is armed (while the early kernel is still trusted to bring
up its own initial page tables, `TTBR1_EL1`, `TCR_EL1`, `MAIR_EL1`, and
`SCTLR_EL1`, and while all secondary CPUs remain parked in the bootloader's
monitor-owned reset wait loop), hand-over occurs in a single linear sequence on
the boot CPU:

1. `gl2_ftpm_setup` (`0x0000`) installs the boot CPU's GL2 stack and vectors.
2. `GL2_PT_OP_SET_LAYOUT` fixes `user_root_level`, `kernel_root_level`,
   `asid_in_ttbr1`, `SPRR_PERM_EL1`, and the register policy masks.
3. `GL2_PT_OP_ADOPT` walks and types the live kernel page-table tree, freezes
   the monitor's upper-half L3 table page(s) and parent path slots, issues
   `TLBI ALLE2IS + ALLE1IS`, and sets `active = 1`.
4. `GL2_PT_OP_ARM_CPU(0)` captures the host baseline (`host_tcr_el1`,
   `host_sctlr_el1`, `host_mair_el1`, `host_hcr_el2`, `host_hcrx_el2`,
   `host_sprr_perm_el0`), verifies:
   * `SPRR_CONFIG_EL1` has `EN | LOCK_CONFIG | LOCK_KERNEL_PERM | LOCK_USER_PERM`
     (bits 0, 2, 4, 5) permanently locked.
   * `SPRR_PERM_EL1 == pt->sprr_perm_el1` and
     `(SPRR_PERM_EL0 & 0x0000FF0F0000FFFF) == 0`. As in §4.1, EL0 slot 9
     must be zero or execute-only (`9`). Execute-only requires EL1 slot 9
     to be zero.
   * `TTBR1_EL1[47:14] == kernel_root_pa`, `SCTLR_EL1.M == 1`, `HCR_EL2` has
     `E2H=1, TGE=1, VM=0`, `TCR_EL1` has 16 KiB `TG0`/`TG1`, `EPD1=0`, `DS=0`,
     `A1 == asid_in_ttbr1`, valid `T0SZ`/`T1SZ`, and (if `EPD0 == 0`)
     `TTBR0_EL1` is a typed `USER` root with `ASID != mon_asid`.
   It then clears `VTTBR_EL2 = 0`, installs `VBAR_GL1`/`GXF_ABORT_EL1`/
   `GXF_ENTER_EL1`, sets `GXF_CONFIG_EL1 = GL2_GXF_CONFIG_EN | GL2_GXF_CONFIG_LOCK_EL2`
   (bit 0 | bit 3; build-time opt-in `GL2_PT_USE_STICKY_GXF_LOCK` selects bit 5
   instead, which is off by default because it also locks out GL2 writes to
   `GXF_CONFIG_EL1`), transitions the boot CPU to `GL2_PT_CPU_ARMED`, and sets
   its bit in `armed_cpu_mask`. Calling `ARM_CPU(0)` again returns `-EBUSY`.

**What the monitor verifies vs. what measured boot covers:**
* **Verified by the monitor at hand-over:** Every live kernel page-table page,
  leaf permission, W^X invariant, monitor carveout exclusion, frozen upper-half
  monitor window, forbidden-instruction scan and `ORDINARY -> KERNEL_EXEC`
  promotion of every initial kernel-executable frame during `ADOPT`, hardware
  `SPRR_CONFIG_EL1` locks, `SPRR_PERM_EL1`/`EL0` invariants, and the
  architectural host baseline registers above.
* **Not verifiable by the monitor (covered by measured boot):** That the early
  kernel image and init code executing before `ARM_CPU(0)` were untampered,
  that the initial `KERNEL_EXEC` text pages contain the expected signed code
  (beyond passing the monitor's forbidden-instruction scan), and that early
  boot did not configure unmonitored DMA/IOMMU engines maliciously. Aura's fTPM
  measured boot closes this gap by extending the bootloader binary (PCR 0),
  handoff FDT and command line (PCR 1), kernel image (PCR 4), and boot
  configuration / initramfs (PCRs 8–9) before transferring control to the
  kernel.

### 3.3 Secondary-CPU start, sleep entry, and deep-sleep wake sequences

Because every secondary CPU and every waking CPU enters the kernel **already
armed** (with GXF locked), the kernel's early per-CPU assembly cannot write
`TTBR1_EL1`, `TCR_EL1`, `MAIR_EL1`, or `SCTLR_EL1` to enable the MMU, and its
sleep-entry code cannot clear `SCTLR_EL1.C` directly. The monitor mediates
both transitions:

#### Registering a start/wake request (`GL2_PT_OP_SET_CPU_START`)
From an already-armed CPU, the kernel calls
`GL2_PT_OP_SET_CPU_START(target_cpu_id, req_pa, 0)` pointing at a 64-byte
`struct gl2_pt_cpu_start_req` in RAM. `target_cpu_id` is the **dense logical
CPU slot** (`0..N-1`), where slot `0` is the boot CPU and slots `1..N-1` follow
the exact order of remaining enabled `/cpus/cpu@*` nodes in the handoff FDT
(matching Linux `of_parse_and_init_cpus()`, independent of any ADT `cpu-id`
gaps). At boot, the bootloader records each slot's hardware MPIDR
(`Aff3|Aff2|Aff1|Aff0`, `MPIDR_EL1 & 0xFF00FFFFFF`) in monitor-owned
`.bss.smp_shared` memory (`GL2_PT_FRAME_MONITOR`); on reset/wake, each core
looks up its own hardware `MPIDR_EL1` in that table to locate its dense slot
(if unmapped, it records `GL2_PT_ABORT_RESET_BAD_MPIDR` with its `MPIDR_EL1`
in `RO_VIEW` and parks in `WFE` without rebooting).

The monitor reads `req_pa` via monitor-owned `TTBR0` (refusing `MONITOR`
frames in `FULL` mode) and validates every field against the same policy as
runtime register ops:
* `kernel_root_pa`: upper bits and OA `[47:14]` must equal `pt->kernel_root_pa`,
  bit `0` (`CnP`) is rejected when `pt->host_ttbr1_cnp == 0`, and stored
  `kernel_root_pa` is normalized to `pt->kernel_root_pa | pt->host_ttbr1_cnp`
  (no runtime op replaces `TTBR1_EL1`'s root PA or `CnP` after `ARM_CPU`)
* `mair_el1 == pt->host_mair_el1`
* `tcr_el1` satisfies the `TCR_EL1` policy (§5.1: `tcr_mutable_mask`,
  `tcr_set_only_mask`, `tcr_clr_only_mask`, and `target_cpu`'s already-latched
  one-way bits), satisfies `T0SZ` bounds, and has `EPD0 == 1` (lower-half walks
  disabled at entry until the kernel switches to a typed user root)
* `sctlr_el1` satisfies the `SCTLR_EL1` policy (§5.2: `sctlr_mutable_mask`,
  `sctlr_set_only_mask`, `sctlr_clr_only_mask`, and `target_cpu`'s
  already-latched one-way bits)
* `vbar_el1` is 2 KiB aligned
* `entry_va` is 4-byte aligned, non-zero, and (in `FULL` mode) translates in
  `kernel_root_pa` to a RAM frame typed `GL2_PT_FRAME_KERNEL_EXEC` with
  `k_exec == 1` and `!writable`
* `flags == 0`

#### Reset-vector secondary-start and deep-sleep wake sequence (bootloader owned)
When a secondary CPU starts for the first time (`NEVER_STARTED`) or any CPU
wakes from deep sleep / offline (`PARKED_SLEEP`), hardware resets the core into
the bootloader's reset vector (which must live in `GL2_PT_FRAME_MONITOR`-typed
memory, never writable by the kernel):

1. With MMU off and interrupts masked (`DAIF = 0xf`), the reset stub runs
   per-core hardware init (`init_cpu`), resolves the core's dense logical slot
   `0..N-1` from its own hardware `MPIDR_EL1 & 0xFF00FFFFFF` via the
   bootloader's monitor-owned MPIDR table (parking in `WFE` with a
   `GL2_PT_ABORT_RESET_BAD_MPIDR` crash record if unmapped), publishes
   `GL2_PT_RESET_ST_WAITING` in `RO_VIEW` `diag->cpu_reset[slot]`, and waits
   for `start_req_valid == 1` (cleaning the core's state to PoC). Once woken:
   * Publishes `GL2_PT_RESET_ST_PREP_MMU`.
   * Enables `SPRR_CONFIG_EL1 = GL2_SPRR_CONFIG_EN` (`0x1`) + `isb` **first**,
     then writes `SPRR_UMASK0 = host_sprr_umask0`,
     `SPRR_PERM_EL0 = host_sprr_perm_el0`, and `SPRR_PERM_EL1 = pt->sprr_perm_el1`
     + `isb`, then permanently locks `SPRR_CONFIG_EL1` (`0x35`,
     `EN | LOCK_CONFIG | LOCK_USER_PERM | LOCK_KERNEL_PERM`) + `isb`.
   * Initializes clean VHE EL2 reset defaults (`CNTVOFF_EL2 = 0`,
     `CNTHCTL_EL2 = 0xc00` (`3 << 10`), `HSTR_EL2 = 0`, `VPIDR_EL2 = MIDR_EL1`,
     `VMPIDR_EL2 = MPIDR_EL1`), `VTTBR_EL2 = 0`, `HCR_EL2 = host_hcr_el2`,
     `HCRX_EL2 = host_hcrx_el2` (if `FEAT_HCX`), `MAIR_EL1`, `TCR_EL1`
     (with `EPD0 = 0`, `TG0 = 16 KiB`, `T0SZ = 16`, `A1 = 0`), `TTBR0_EL1 = mon_ttbr0`,
     and `TTBR1_EL1 = kernel_root_pa`.
   * Publishes `GL2_PT_RESET_ST_TRAMPOLINE` and branches to the identity-mapped
     `gl2_ptmon_reset_trampoline` page: enables `SCTLR_EL1` (MMU + caches ON) +
     `isb`, sets `GXF_CONFIG_EL1 = GL2_GXF_CONFIG_EN` (`1`) + `isb`, sets
     `GXF_ENTER_EL1 = monitor_va_base + GL2_FTPM_RESET_OFF` (`0x0500`) + `isb`,
     and executes `genter` (never writing GL2-only registers such as `VBAR_GL1`
     or `GXF_ABORT_EL1` from normal EL2).
2. Inside GL2, `gl2_ftpm_reset_entry` (`0x0500`):
   * Immediately installs `VBAR_GL1` (`monitor_va_base + 0x0800`),
     `GXF_ABORT_EL1` (`monitor_va_base + 0x0700`), and switches `GXF_ENTER_EL1`
     to `monitor_va_base + 0x0100`, then sets
     `GXF_CONFIG_EL1 = GL2_GXF_CONFIG_EN | GL2_GXF_CONFIG_LOCK_EL2` (`0x9`, or
     sticky bit 5 when built with `GL2_PT_USE_STICKY_GXF_LOCK`) + `isb` —
     arming and locking GXF before any kernel instruction can execute.
   * Publishes `GL2_PT_RESET_ST_IN_GL2` in `diag->cpu_reset[slot]` and calls
     `gl2_pt_cpu_reset_enter(pt, cpu_id, ...)`, which:
     * Verifies `cpu_state` is `NEVER_STARTED` or `PARKED_SLEEP` (rejecting
       already-armed CPUs) and `start_req_valid == 1`.
     * Re-validates the stored `start_req` against `kernel_root_pa`, the host
       baseline, and this CPU's latched one-way register bits, latches any newly
       tightened one-way `TCR_EL1`/`SCTLR_EL1` bits from `start_req` onto this
       CPU, and (in `FULL` mode) re-walks `kernel_root_pa` to confirm `entry_va`
       still translates to a `GL2_PT_FRAME_KERNEL_EXEC` frame with `k_exec == 1`.
     * Transitions `NEVER_STARTED -> GL2_PT_CPU_ARMED` or
       `PARKED_SLEEP -> GL2_PT_CPU_REARMED` and sets `cpu_id` in `armed_cpu_mask`.
     * Issues `TLBI ALLE2IS + ALLE1IS`.
3. Still inside GL2, the reset stub publishes `GL2_PT_RESET_ST_ARMED` in
   `diag->cpu_reset[slot]` and installs the validated registers:
   * `VTTBR_EL2 = 0`, `HCR_EL2 = pt->host_hcr_el2`
   * `MAIR_EL1 = req.mair_el1`, `TCR_EL1 = req.tcr_el1` (`EPD0 == 1`) + `isb`,
     `TTBR0_EL1 = 0`, `TTBR1_EL1 = req.kernel_root_pa`, `VBAR_EL1 = req.vbar_el1`
   * `SCTLR_EL1 = req.sctlr_el1` + `isb`
4. Sets `ELR_GL1 = req.entry_va`, `SPSR_GL1 = EL2h (DAIF masked)`,
   `x0 = req.context_arg`, scrubs all other scratch registers, and executes
   `gexit` directly into approved kernel text at `req.entry_va` — already
   armed, MMU on, and GXF locked.
5. **Non-rebooting failure path:** If any pre-GL2 check, EL2 synchronous/SError
   exception, or `gl2_pt_cpu_reset_enter()` check fails, the failing core
   writes `GL2_PT_RESET_ST_FAILED | stage | (reason << 8) | (detail << 16)` to
   `diag->cpu_reset[slot]`, writes a `GL2_PT_VEC_RESET_FAIL` crash record to
   `RO_VIEW + 0x8000` (with its `MPIDR_EL1` in `arg0`), cleans both lines to
   PoC, and parks in an infinite `WFE` loop rather than triggering `reboot()`.
   The boot CPU's `SET_CPU_START` caller can poll `diag->cpu_reset[target_cpu]`
   and read `crash_record` to diagnose the failure without resetting the host.

#### Sleep / power-down entry and abort recovery (`GL2_PT_OP_PREPARE_SLEEP`)
Before powering off a core or entering deep sleep:
1. The CPU must leave any guest context (`GL2_PT_OP_LEAVE_GUEST_CTX`) and
   register its wake target via `GL2_PT_OP_SET_CPU_START`.
2. The CPU calls `GL2_PT_OP_PREPARE_SLEEP(flags)` (`0` or
   `GL2_PT_SLEEP_F_DISABLE_DCACHE = BIT(0)`). The monitor:
   * Clears `VTTBR_EL2 = 0`, disables `TTBR0` walks (`EPD0 = 1`, `TTBR0_EL1 = 0`),
     and unpins any active `USER` and `S2_PT` roots (including all concatenated
     Stage-2 root pages) on this CPU.
   * Transitions `cpu_state` to `GL2_PT_CPU_PARKED_SLEEP`, clears `cpu_id`
     from `armed_cpu_mask`, retains the CPU's latched one-way `TCR_EL1` /
     `SCTLR_EL1` state, and cleans the per-CPU monitor state to PoC so a
     subsequent MMU-off wake observes coherent DRAM.
   * By default (`flags == 0`), **keeps `SCTLR_EL1.C == 1`** so platforms that
     clean caches and execute final `wfi` with D-cache enabled never expose the
     GL2 return epilogue to `C == 0` cache bypasses. When
     `GL2_PT_SLEEP_F_DISABLE_DCACHE` is explicitly requested, the monitor
     cleans-and-invalidates the CPU's GL2 stack slot and monitor state to PoC
     first, then writes `SCTLR_EL1 = ((host_sctlr | latched_set) & ~latched_clr) & ~SCTLR_C`.
   * **Leaves `GXF_CONFIG_EL1` locked** so nothing can alter translation
     control on the way down to `wfi`/power-off; hardware reset clears
     `GXF_CONFIG_EL1` only upon actual power-off, and wake returns through the
     bootloader reset vector above.
3. **Aborted suspend (`GL2_PT_SLEEP_F_ABORT = BIT(1)`):** If suspend is aborted
   after `PREPARE_SLEEP` without the core losing power, the CPU calls
   `GL2_PT_OP_PREPARE_SLEEP(GL2_PT_SLEEP_F_ABORT)`. The monitor transitions
   `PARKED_SLEEP -> REARMED`, restores `SCTLR_EL1.C = 1` if `DISABLE_DCACHE`
   had cleared it, clears `start_req_valid = 0` so no stale wake request
   lingers, and re-adds `cpu_id` to `armed_cpu_mask` (with `EPD0 = 1` /
   `TTBR0 = 0` until the caller restores its user address space).
4. **Reset consumption and wake-before-sleep race:** Each reset/wake through
   `gl2_ftpm_reset_entry` consumes `start_req_valid = 0` after validation so
   subsequent wakes always require a fresh `SET_CPU_START`. Because
   `gl2_ftpm_reset_entry` is reachable only after a hardware reset clears the
   locked GXF state, if a CPU resets with a freshly registered
   `start_req_valid == 1` before `PREPARE_SLEEP` completed (still `ARMED` or
   `REARMED`), the reset handler unpins any leftover user and Stage-2 roots,
   clears `in_guest_ctx`, consumes `start_req_valid`, and transitions to
   `REARMED`. Reset entry without a registered start request is always refused
   (`-EBUSY` if armed, `-EIO` otherwise).

#### Reset-vector protection and boot-time loader memory layout

For the arming order to hold against a hostile kernel, Aura gates page-table
monitor activation behind BOTH a build-time flag (`GL2_PTMON=1`, default OFF)
and a runtime boot option (`aura-ptmon`, default OFF), plus a **reset-vector
check** (no chip-name table). A core that resets must come back into the
loader's image and nowhere else, or the kernel could restart a core at code of
its choosing with the monitor's protections off. One of two things has to hold:

* **Hardware lock.** Every valid CPU's `RVBAR_LOCK` bit (bit 0 of
  `cpu->impl_reg`) was set by earlier boot stages (`smp_all_rvbars_locked()`).
  `regs` retains the sleep path's reset check. In `full` mode the loader checks
  each CPU separately, including cores that share a relay. The address must
  be this image's `_vectors_start` or contain an exact direct branch or
  absolute veneer (`ldr x16`, `br x16`, target literal) to that entry. The
  loader checks RAM bounds and a readable identity mapping before reading
  relay bytes, including those at a previous image base. A bad entry names
  the CPU and address and selects the `rvbar` fallback without trying a seal.
* **Monitor seal (`full` mode only).** Where earlier boot stages leave any
  core's `RVBAR` unlocked, the lock bit cannot be set from EL2 in a way that
  holds (a later write clears it), so the monitor takes the lock's place with a
  page-table rule. This needs every valid core running in the loader and
  already resetting into this image (`smp_reset_vectors_sealable()`). The
  loader then records each core's register address and the value it holds,
  under the mask `bits [47:12] | bit 0`
  (`gl2_pt_dma_reset_vector_add()`), and puts each register's 16 KiB page in
  the sealed DMA MMIO inventory as kind `GL2_DMA_INV_KIND_CPU_RESET = 4`,
  state `BOOT_INV | RO_ONLY`, reason `GL2_DMA_INV_REASON_RESET_VECTOR = 13`.
  Such a range gets every protection of a read-only sealed range: writable
  stage-1 mappings (any mapping EL0 can reach counts as writable), all
  stage-2 mappings, and leaves of mediated IOMMU and GPU tables that point at
  it are refused, it cannot be claimed, and the leaf allowlist
  never contains it. A read-only stage-1 mapping is allowed. Because the kernel
  could write the registers until `ADOPT`, `ADOPT` reads each one back through
  a monitor mapping and fails with `GL2_PT_ADOPT_REASON_DMA`, subcode
  `GL2_DMA_ADOPT_ERR_RESET_VECTOR = 10` (`fail_pa` = the register) if a masked
  value differs from the loader's, or if a sealed page has no register
  recorded. This is the last step of `ADOPT`: the stage-1 scan has already
  refused any writable mapping of the pages and the mediated IOMMU and GPU
  tables are settled, so the kernel cannot change the values afterwards. A
  sealed boot extends PCR 0 with `aura:gl2-ptmon-reset-vector:sealed` after
  the mode event, so a verifier can tell it from a boot with hardware-locked
  vectors. The event is recorded when the loader sets the seal up; unlike a
  hardware lock, the seal is in force only once `ADOPT` has succeeded. The seal says
  nothing about a register's value across a power state that loses it: the OS
  sleeps only where the loader's wake path was tested to bring every core back
  through this image.

  `regs` mode has no page-table rule to seal with. There, and in `full` mode
  when the conditions above do not hold, the loader refuses to enable
  page-table features with an explicit diagnostic and leaves only the fTPM
  active (fallback event `rvbar`).
* **Dual-blob Stage 2 image layout and SHA-256 verification:**
  * The Stage 2 linker script (`aura-raw.ld`) keeps the `_file_limit = 0x120000`
    vital ceiling unchanged (protecting vital code/data from the panel DCP
    `__OS_LOG` buffer on unlocked-RVBAR machines).
  * **Vital blob (`gl2_ftpm_blob.bin.gz` in `.rodata`, below `_file_vital_end`):**
    A strictly fTPM-only resident monitor compiled identically whether
    `GL2_PTMON` is enabled or disabled. Used on every machine when
    `aura-ptmon` is off or refused.
  * **Non-vital blob (`gl2_ptmon_blob.bin` in `.nonvital.ptmon`, after
    `_file_vital_end` and before `_file_end`):** Present only when
    `GL2_PTMON=1`. Stored uncompressed alongside the fonts and logos; its
    32-byte SHA-256 digest and exact byte length are generated at build time
    (`build/gl2_ptmon_blob_hash.h`) and kept inside vital `.rodata`.
  * **Stage-then-verify (verify what will execute):** On machines where
    `aura-ptmon` / `ptmon=` is requested and the reset-vector check passes
    (hardware-locked `RVBAR` on all CPUs, or the `full`-mode seal), the loader
    copies the candidate bytes from `.nonvital.ptmon` into
    the monitor `CODE` region first, zeroes any trailing bytes in `CODE`, and
    verifies the exact length (`<= GL2_FTPM_CODE_SIZE`) and SHA-256 digest over
    the **staged `CODE` copy** in constant time (`gl2_ptmon_stage_and_verify()`
    in `src/gl2_ptmon_select.h`) **before** initializing page-table state. The
    verified digest, the PCR 0 measurement, and the executing bytes are
    therefore identical (with no second copy). Unverified bytes past
    `_file_vital_end` are never decompressed or executed; on hash/size mismatch
    or `gl2_pt_loader_init()` failure, the loader wipes the full 64 KiB `CODE`
    region (`gl2_ptmon_wipe_code()`), logs the reason, decompresses the vital
    fTPM-only blob into `CODE`, leaves `/firmware/gl2-ptmon` unadvertised, and
    records a fallback event in PCR 0.
  * **Device-tree handoff.** The loader starts from the packed fTPM-only tree.
    It stages the auxiliary reservation, monitor node, CPU enable methods and
    sleep handoff together in temporary space. Only a successful final pack
    commits those changes and the CPU map. A failed initialization preserves
    the original CPU release addresses and sleep mailbox, and PCR 1 measures
    that same fTPM-only tree.
  * **Relocation and appended payloads:** Both `start.S` relocation paths copy
    the full non-vital file range (`[_base, _end)` for the staged `run_base`
    path on M4/M5 and `[_base, _file_end)` for `stage2_relocates`), and
    `payload_start()` (`src/payload.c`) locates appended payloads at
    `(relocated_from ? relocated_from : _base) + (_payload_start - _base)`
    where `_payload_start == _end == _base + _image_footprint`. Growing the
    non-vital blob shifts `_file_end`, `_end`, `_payload_start`, and
    `_image_footprint` uniformly in 16 KiB steps without affecting vital room.
* **Measured-boot consequences (PCRs and `RO_VIEW` event log):**

  | Boot mode / outcome | PCR 0 events (in order) | PCR 1 (`aura:handoff-fdt`) | PCR 4 / 8 / 9 |
  | --- | --- | --- | --- |
  | Default (`off` or `GL2_PTMON=0`) | 1. `aura:gl2-ftpm-code` (vital fTPM-only blob)<br>2. `aura:version` | FDT without `/firmware/gl2-ptmon` | Next-stage image / bootargs / initrd |
  | `regs` (verified; via `aura-ptmon=regs` or `ptmon=regs`) | 1. `aura:gl2-ptmon-code` (verified ptmon blob)<br>2. `aura:version`<br>3. `aura:gl2-ptmon-mode:regs` | FDT with `/firmware/gl2-ptmon`, `aurora,mode = "regs"` | Same (PCR 8 reflects `/chosen/bootargs` only) |
  | `full` (verified; via `aura-ptmon=on`/`full` or `ptmon=on`/`full`) | 1. `aura:gl2-ptmon-code` (verified ptmon blob)<br>2. `aura:version`<br>3. `aura:gl2-ptmon-mode:full`<br>4. `aura:gl2-ptmon-reset-vector:sealed` (only when the monitor seals unlocked reset vectors) | FDT with `/firmware/gl2-ptmon`, `aurora,mode = "full"` | Same (PCR 8 reflects `/chosen/bootargs` only) |
  | Fallback (`regs`/`full` requested, refused or failed) | 1. `aura:gl2-ftpm-code` (vital fTPM-only blob)<br>2. `aura:version`<br>3. `aura:gl2-ptmon-mode:<regs\|full>`<br>4. `aura:gl2-ptmon-fallback:<reason>` (`hash`, `rvbar`, `init`, or `dma-serror`) | FDT without `/firmware/gl2-ptmon` | Same |

  * **Default-boot identity preserved:** When the effective mode is `off`
    (absent, explicit `off`, or unknown value treated as `off`), `GL2_PTMON=1`
    installs the exact same vital fTPM-only blob and extends only
    `aura:gl2-ftpm-code` + `aura:version` into PCR 0 — bit-for-bit identical to
    a `GL2_PTMON=0` build.
  * **Effective mode and fallback visibility:** Whenever the effective request
    is non-off (`regs` or `full`, whether from the iBoot command line or from
    the `ptmon=` payload variable, which is not in `/chosen/bootargs` / PCR 8),
    PCR 0 and the `RO_VIEW` event log record `aura:gl2-ptmon-mode:<regs|full>`.
    Any fallback then additionally extends PCR 0 with
    `aura:gl2-ptmon-fallback:<hash|rvbar|init|dma-serror>`, making both the
    requested mode and any downgrade visible in the event log and
    cryptographically distinct in PCR 0.
* **Frame-table sizing and placement:** One 8-byte record per 16 KiB frame of
  total DRAM (`dram-base`/`dram-size`), allocated via `heapblock_alloc_aligned()`
  as pure data outside the CTXR executable window, together with `mon_ttbr0`:

  | Machine RAM | 16 KiB Frames | Frame Table Size | `mon_ttbr0` Tables |
  | ---: | ---: | ---: | ---: |
  | 16 GiB | 1,048,576 | 8 MiB | 48–80 KiB (3–5 pages) |
  | 24 GiB | 1,572,864 | 12 MiB | 48–80 KiB (3–5 pages) |
  | 32 GiB | 2,097,152 | 16 MiB | 48–80 KiB (3–5 pages) |
  | 64 GiB | 4,194,304 | 32 MiB | 48–80 KiB (3–5 pages) |
  | 128 GiB | 8,388,608 | 64 MiB | 64–96 KiB (4–6 pages) |

* **Monitor-owned regions (`GL2_PT_FRAME_MONITOR` at boot):**
  * Monitor carveout `CODE` (`0x00000..0x20000`), `STATE` (`0x20000..0x40000`),
    `RO_VIEW` (`0x40000..0x50000`), and `STACKS` (`0x54000..0x74000`). The
    16 KiB fTPM `MAILBOX` (`0x50000..0x54000`) stays `ORDINARY` so the fTPM
    driver can write commands while the monitor's upper-half frozen window
    enforces its exact mapping.
  * The frame table and `mon_ttbr0` page-table pages.
  * The resident Stage 2 bootloader image `[_base, _end)` (which includes
    `.bss.smp_shared`, `spin_table`, `s2r_mailbox`, `kernel_park`, and the
    16 KiB `gl2_ptmon_reset_trampoline` page), any locked-RVBAR relay page,
    `relocated_from`, the page at every other address a locked reset vector
    enters at (a branch an earlier stage left there is accepted without Stage 2
    writing a relay), and all secondary CPU reset stacks.
  * In `full` mode, Stage 2 marks each monitor-owned address range and records
    it through one helper (`gl2_pt_mark_and_record_monitor()`), rounding outward
    to `GL2_PT_PAGE_SIZE`. `gl2_pt_publish_dt_tx_ex()` publishes a `no-map`
    `/reserved-memory/aurora-gl2-ptmon-mon@<start>` node for every sub-range not
    already covered by an existing enabled `no-map` `/reserved-memory` node
    (such as `aura-gl2-ftpm@` or `aurora-gl2-ptmon-ft@`), failing closed if a
    monitor-owned address range overlaps an existing enabled non-`no-map` node
    so direct-boot kernels do not map monitor frames in the linear map.
* **Removal of kernel-writable start addresses:** When `GL2_PTMON` is active,
  the loader strips `cpu-release-addr` from `/cpus/cpu@*` and deletes
  `/chosen/aurora,s2r-mailbox` from the handoff FDT before PCR 1 measurement.
  Secondary start and deep-sleep wake run exclusively through
  `GL2_PT_OP_SET_CPU_START` -> `gl2_ptmon_reset_wait_and_enter()` ->
  `gl2_ptmon_reset_trampoline` -> `gl2_ftpm_reset_entry` (blob offset
  `0x0500`), which locks `SPRR_CONFIG_EL1` (bits `{0, 2, 4, 5}`), switches
  `GXF_ENTER_EL1` to `0x0100`, locks `GXF_CONFIG_EL1` bit 3, installs the
  validated start request, and `gexit`s directly into `KERNEL_EXEC` text.

### 3.4 TLB invalidation and out-of-scope hardware

* **Full TLB invalidation (`TLBI ALLE2IS` + `TLBI ALLE1IS`):** On `ADOPT`,
  `RETYPE`, `APPROVE_EXEC`, and `REARM`, the monitor verifies `HCR_EL2.E2H == 1`
  and executes `dsb ish; tlbi alle2is; tlbi alle1is; dsb ish; isb`. Under VHE
  (`E2H=1`), `TLBI ALLE2IS` invalidates all EL2&0 host Stage-1 entries (all
  ASIDs) and `TLBI ALLE1IS` invalidates all EL1&0 guest Stage-1+2 entries (all
  VMIDs) across the Inner Shareable domain **regardless of `HCR_EL2.TGE`**.
* **Non-RAM (MMIO) and DMA/IOMMU scope:**
  * Physical addresses wholly outside `[ram_base, ram_base + ram_size)` are
    assumed to be device MMIO space. Non-executable mappings are permitted so
    device drivers function, provided they do not overlap the monitor carveout,
    frame table, or monitor `TTBR0` tables.
  * **Device registers and IOMMU/DART configuration are out of scope** of this
    CPU page-table and register validator; preventing hostile DMA over RAM or
    monitor memory requires separate IOMMU/DART mediation.

---

## 4. Architectural Model, Permission Decoding, and Validation Rules

### 4.1 Stage-1 SPRR permission decoding and `SPRR_PERM_EL0` locking decision

Under Apple SPRR, a Stage-1 leaf descriptor's 4-bit slot index (`0..15`) is
formed from four architecture-defined Stage-1 PTE bits:

```
slot = (AP[2] << 3) | (AP[1] << 2) | (UXN << 1) | (PXN << 0)
```

where `AP[2]` = bit 7 (`PTE_AP_RO`), `AP[1]` = bit 6 (`PTE_AP_EL0`),
`PXN` = bit 53, `UXN` = bit 54.

The validator decodes privileged permissions **solely from hardware-locked
`SPRR_PERM_EL1`** (`s3_6_c15_c1_6`):

* `nib_el1 = (SPRR_PERM_EL1 >> (slot * 4)) & 0xF` -> normal privileged (`k_rwx`)
  and guarded (`g_rwx`) permissions.
* **Why `SPRR_PERM_EL0` is locked (conservative lock, confirmed compatible with
  EL0 JIT):** Under VHE (`E2H=1`), unprivileged load/store instructions
  (`LDTR`/`STTR`) executed at EL2 can target upper-half (`TTBR1`) `AP[1] == 0`
  slots; a hardware probe of `LDTR`/`STTR` against `AP[1] == 0` pages with
  modified `SPRR_PERM_EL0` crashed the test machine immediately with no output
  and remains unanswered (§2.1 H). Locking `SPRR_CONFIG_EL1` bit 4
  (`LOCK_USER_PERM`) eliminates that question regardless of hardware behavior,
  and probe set 3 (§2.1 C) confirmed that with bit 4 set, GL2 can still write
  `SPRR_PERM_EL0` and EL0 can still read/write `SPRR_UPERM_EL0` to toggle JIT
  pages between writable and executable at zero runtime overhead.
* **Lock and `SPRR_UMASK0` ordering:** `SPRR_CONFIG_EL1` is locked with all
  four bits `EN | LOCK_CONFIG | LOCK_USER_PERM | LOCK_KERNEL_PERM` (`0x35`,
  bits `{0, 2, 4, 5}`). Because EL2 writes to `SPRR_UMASK0` (`s3_6_c15_c3_0`)
  trap once bit 4 is set, `SPRR_UMASK0` **must** be programmed before locking:
  on the boot CPU by early kernel init before `gl2_ftpm_setup(..., 2)`, and on
  every secondary CPU start and deep-sleep wake by the bootloader reset path
  from the `host_sprr_umask0` value captured at boot-CPU `ARM_CPU`. `ARM_CPU`
  verifies bit 4 is set, that all seven kernel/monitor nibbles (slots `0..3`,
  `8`, `10`, and `11`, mask `0x0000FF0F0000FFFF`) are `0` (`EL0:---`), and
  that slot `9` (`AP[2]=1, AP[1]=0, UXN=0, PXN=1`, used for user execute-only
  `PAGE_EXECONLY`) is either `0` or `9` (`EL0:X`, zero read/write, permitted
  only when `SPRR_PERM_EL1` slot 9 is `0`). Runtime EL0 permission updates use
  `GL2_PT_OP_SET_USER_PERM` (`0x0119`), which enforces the same rule while
  allowing arbitrary EL0 permissions on user slots `4..7` and `12..15`.

Architectural `DBM` (PTE bit 51) and user slots (`AP[1] == 1`) are always
treated as potentially writable:

* `writable = (k_rwx & W) || (g_rwx & W) || (pte & PTE_AP_EL0) || (pte & PTE_DBM)`
* `k_exec   = (k_rwx & X)`
* `g_exec   = (g_rwx & X)`

### 4.2 Stage-2 permission decoding

Stage-2 (`GL2_PT_FRAME_S2_PT`) descriptors govern guest IPA -> PA translation
and use standard AArch64 Stage-2 attributes (not SPRR slots):

* `s2_writable = (pte & BIT(7)) || (pte & BIT(51))` (`S2AP[2]` Write or `DBM`).
* Stage-2 execute permissions (`XN[54:53]`) apply only to guest execution and
  have **no host meaning**; they are passed through untouched.
* Non-permission architectural fields (`MemAttr[5:2]`, `S2AP[1]` Read bit 6,
  `SH[9:8]`, `AF[10]`, `XN[54:53]`) and software bits `[58:55]` are passed
  through untouched.

### 4.3 Descriptor bits validated vs. passed through untouched

* **Invalid descriptors (`bit[0] == 0`):** Bits `[63:1]` are software-defined
  and **passed through untouched**.
* **Table descriptors (`bit[0] == 1, bit[1] == 1`, levels 0..2, Stage-1 & Stage-2):**
  * Validated: output address `[47:14]`, `[49:48] == 0`, AND **`[63:59] == 0`**
    (Stage-1 hierarchical attributes `PXNTable`/`UXNTable`/`APTable`/`NSTable`
    and Stage-2 RES0 `[63:59]`). Under Apple SPRR, hierarchical table overrides
    cannot be shown to only restrict permissions; the OS kernel must emit table
    descriptors with `[63:59] == 0`.
  * **Passed through untouched:** software bits `[11:2]` and `[58:52]`.
* **Stage-1 leaf descriptors (L3 page `0b11`; L2 32 MiB block `0b01`):**
  * Validated: `[1:0]`, `AP[2:1]` (`[7:6]`), output address (`[47:14]` at L3;
    `[47:25]` with `[24:14] == 0` at L2), `[49:48] == 0`, `DBM[51]`,
    `Contiguous[52] == 0`, `PXN[53]`, `UXN[54]`.
  * **Passed through untouched:** software bits **`[58:55]`** and **`[63]`**,
    plus `AttrIndx[4:2]`, `NS[5]`, `SH[9:8]`, `AF[10]`, `nG[11]`, `GP[50]`,
    `PBHA[62:59]`.
* **Stage-2 leaf descriptors (L3 page `0b11`; L2 32 MiB block `0b01`):**
  * Validated: `[1:0]`, `S2AP[2]` (`[7]`), output address (`[47:14]` at L3;
    `[47:25]` with `[24:14] == 0` at L2), `[49:48] == 0`, `DBM[51]`,
    `Contiguous[52] == 0`.
  * **Passed through untouched:** `MemAttr[5:2]`, `S2AP[1]` (`[6]`), `SH[9:8]`,
    `AF[10]`, `XN[54:53]`, and software bits **`[58:55]`**.

### 4.4 Exact page-table validation rules and alternate user granules

#### Declared OS-side contract (ABI requirements)
* **Whole-frame 16 KiB roots:** Every 16 KiB Stage-1 (`PT`) or Stage-2 (`S2_PT`)
  root table must occupy one dedicated 16 KiB physical frame (no sub-page slab
  sharing of 16-byte L0 roots). A 4 KiB user root occupies one 4 KiB sub-table
  inside a `USER_4K_PT` frame; a 64 KiB user root occupies one 64 KiB-aligned
  4-frame `USER_64K_PT` table.
* **Zero-filled pages on retype:** Freshly allocated table pages (16 KiB,
  4 KiB, or 64 KiB) must arrive zero-filled before `GL2_PT_OP_RETYPE`; the
  monitor verifies zero-fill via `mon_ttbr0`.
* **Strict table attributes and contiguous hint:** Early kernel mappings omit
  hierarchical table attributes `[63:59]` and `Contiguous` bit 52, so both
  `ADOPT` and runtime validation strictly require `[63:59] == 0` on table
  descriptors and `bit[52] == 0` on leaf descriptors.

#### Alternate user translation granules (4 KiB and 64 KiB — ZERO extra memory)
On a 16 KiB host kernel, user processes (`TTBR0_EL1`) may use 4 KiB (for
example, x86 emulation) or 64 KiB translation granules. Both fit inside the
existing 8-byte-per-16-KiB-frame record with **0 bytes of additional RAM**:

* **`GL2_PT_FRAME_USER_4K_PT` (`type = 5`, 4 KiB user granule):**
  * One 16 KiB frame holds up to **4 × 4 KiB user sub-tables** (offsets
    `0x0000`, `0x1000`, `0x2000`, `0x3000`, 512 entries per level at L0..L3).
  * Frame record bit layout: `[2:0]=5`, `[3]=PT_LOCK`, `[4]=TYPE_LOCK`,
    `[20:5]` = 4 × 4-bit sub-table descriptors (`[1:0]=level`, `[2]=is_root`,
    `[3]=typed`), `[35:21]` = 15-bit frame-wide sum of `parent_ref_cnt`,
    `[47:36]` = 12-bit frame-wide sum of `valid_cnt` (`<= 2048`), `[63:48]` =
    16-bit frame-wide sum of `root_pin_cnt`.
  * **Tradeoff documented:** Because `parent_ref_cnt` is frame-wide, a 4 KiB
    sub-table can be reused at the same level as soon as its 512 entries are
    cleared, while changing a sub-slot's level or returning the 16 KiB frame to
    `ORDINARY` requires all 4 sub-tables in that frame to drain to
    `ref_cnt == 0 && valid_cnt == 0 && aux_cnt == 0` (matching per-level 4 KiB
    slab caches; storing per-sub-table refcounts independently would require a
    +2 B/frame = +16 MiB side array on 128 GiB).
  * **Leaf geometry:** L3 maps a 4 KiB page (`OA[47:12]`) whose type check and
    `ref_cnt` apply to the containing 16 KiB frame (up to 4 leaves from one
    table cleanly increment `ref_cnt` by 4); L2 maps a 2 MiB block (`128` 16 KiB
    frames, `OA[47:21]`, `[20:12] == 0`); L1 1 GiB blocks (`65,536` frames) are
    refused (`-EINVAL`) to bound non-preemptible GL2 latency.
  * **Architectural assumptions (pending final Linux 4K geometry write-up):**
    Standard ARMv8-A `DS=0` 48-bit VA/PA starting levels (`T0SZ` in `16..24`
    for L0, `25..33` for L1, `34..39` for L2) and 4 KiB-aligned `TTBR0_EL1.BADDR`.
* **`GL2_PT_FRAME_USER_64K_PT` (`type = 6`, 64 KiB user granule):**
  * Spans **4 contiguous 16 KiB frames** (64 KiB aligned). Head frame 0 carries
    `PT_LOCK`, `parent_ref_cnt`, `root_pin_cnt`, `is_root`, and `valid_cnt` for
    slots `0..2047`; tail frames 1..3 set `GL2_FR_64K_TAIL` (`bit[7]`) and hold
    `valid_cnt` for slots `2048..4095`, `4096..6143`, and `6144..8191`.
  * **Geometry (`DS=0`, levels 1..3):** L1 has 64 entries (`T0SZ` `16..21`,
    tables only), L2 has 8192 entries (`T0SZ` `22..34`, tables or 512 MiB blocks
    = `32,768` frames), L3 has 8192 entries (`T0SZ` `35..39`, 64 KiB pages = 4
    frames, `[15:12] == 0`).

#### Validation rules
1. **Target table slot:** `table_pa` must be aligned to its table granule
   (16 KiB for `PT`/`S2_PT`, 4 KiB for `USER_4K_PT`, 64 KiB head frame for
   `USER_64K_PT`), in managed RAM, NOT frozen (`GL2_FR_FROZEN == 0`), NOT a
   frozen monitor-window path slot (`frozen_path[]`), with matching level and
   `index < max_entries`.
2. **Table entries (L0..L2, `Valid=1, Type=1`):** `[49:48] == 0` and `[63:59] == 0`
   (and `[15:12] == 0` for 64 KiB); target PA must be in RAM and typed with the
   **same table type** (`PT -> PT` with matching `root_kind`; `S2_PT -> S2_PT`;
   `USER_4K_PT -> typed USER_4K_PT sub-table`; `USER_64K_PT -> head USER_64K_PT`),
   with `child.level == parent.level + 1`. Increments `child.parent_ref_cnt`.
3. **Architectural descriptor legality:** L0/L1 block descriptors, L3 reserved
   descriptors (`Valid=1, Type=0`), and `Contiguous` (bit 52) are rejected
   (`-EINVAL`).
4. **Stage-1 W^X:** No Stage-1 leaf (16 KiB, 4 KiB, or 64 KiB) may have both
   `k_exec` and `writable` (`-EACCES`).
5. **Monitor-owned frames (`MONITOR`):**
   * Stage-1 (post-activation, any granule): never mappable at all (`-EACCES`).
   * Stage-2: **never mappable at all**, even read-only (`-EACCES`).
   * Initial activation `ADOPT` with `ALLOW_MONITOR_GL`: permits pre-existing
     `N:--` mappings (and `G:RW, N:RO` for `RO_VIEW`) inside the frozen window.
6. **Page-table frames (`PT`, `S2_PT`, `USER_4K_PT`, `USER_64K_PT`):**
   * Stage-1: never `writable`, `k_exec`, or `g_exec` (`-EACCES`).
   * Stage-2: never `s2_writable` (`-EACCES`).
7. **Privileged-executable frames (`KERNEL_EXEC`):**
   * Stage-1: `k_exec` permitted only on `KERNEL_EXEC`; never `writable` (`-EACCES`).
   * Stage-2: never `s2_writable` (`-EACCES`).
   * `APPROVE_EXEC` requires `w_map_cnt == 0` + `TLBI ALLE2IS + ALLE1IS` before
     scanning; `RETYPE(KERNEL_EXEC -> ORDINARY)` requires `x_map_cnt == 0` +
     `TLBI ALLE2IS + ALLE1IS`.
8. **Ordinary frames (`ORDINARY`):**
   * Stage-1: `k_exec` and `g_exec` forbidden (`-EACCES`); `writable` increments `w_map_cnt`.
   * Stage-2: allowed; `s2_writable` increments `w_map_cnt` (preventing retype
     to any PT type or `KERNEL_EXEC` while a guest holds a writable mapping).
9. **Non-RAM (MMIO) leaves:** Must not partially overlap RAM (`-EINVAL`), must
   not overlap monitor carveout / frame table / monitor `TTBR0` tables
   (`-EACCES`), and (for Stage-1) must not set `k_exec` or `g_exec` (`-EACCES`).
10. **Multi-frame leaves (64 KiB pages; 16K/32 MiB, 4K/2 MiB, 64K/512 MiB L2
    blocks):** Validated and reference-counted across every covered 16 KiB
    frame, with full rollback on failure.

---

## 5. System-Register Policy Masks (Fixed at Layout Time)

The two-way mutable and HCR policy masks are fixed at `GL2_PT_OP_SET_LAYOUT`
and exposed via `GL2_PT_OP_GET_CAPS` (`8..11`); one-way set-only (`0 -> 1`)
and clear-only (`1 -> 0`) masks are exposed separately via `GL2_PT_OP_GET_CAPS`
(`16..19`), keeping the existing mutable-mask semantics unchanged.

For any bit outside `(mutable | set_only | clr_only)`, the value must equal the
baseline captured when the boot CPU runs `GL2_PT_OP_ARM_CPU`. For one-way bits:
* **`set_only` (`0 -> 1`):** if `0` in baseline and not yet latched on this CPU,
  may be written as `0` or `1`; once observed as `1` (at baseline, via
  `SET_TCR`/`SET_SCTLR`, via `SWITCH_USER_ROOT(TCR_MASK)`, via `ARM_CPU`, or
  upon entering via `gl2_pt_cpu_reset_enter()`), the bit is latched per CPU and
  any later write with `0` (including via `SET_CPU_START` or `ARM_CPU(REARM)`
  after sleep) is refused with `-EACCES`.
* **`clr_only` (`1 -> 0`):** symmetric — may transition `1 -> 0` once per CPU,
  and once `0` (at baseline or after transition) can never be set back to `1`.

### 5.1 `TCR_EL1` (`MUTABLE = 0xBF`, `SET_ONLY = E0PD1` in `FULL` / `HD|E0PD1` in `REGS`, `CLR_ONLY = 0`)

| Bits | Field | Policy | Rationale & invariant |
| --- | --- | --- | --- |
| `[5:0]` | `T0SZ` | Mutable | Lower-half VA size adjustments. When `EPD0 == 0`, bounded to the active `(user_granule, user_root_level)`; when `EPD0 == 1`, `[16, 48]`. |
| `[7]` | `EPD0` | Mutable | Lower-half walk disable used by `TTBR0` PAN / uaccess paths. When `EPD0 == 0`, requires an active validated user root (`active_user_root_pa != 0`). |
| `[15:14]` | `TG0` | Mutable (guarded) | Alternate user granule (`16K` / `4K` / `64K`). Changed atomically by `SWITCH_USER_ROOT`; `SET_TCR` permits `TG0` only when matching the granule the CPU's pinned user root was validated at (or `16K` while `EPD0 == 1`). |
| `[40]` | `HD` | **Set-only (`0 -> 1`) in `REGS` mode ONLY; REFUSED in `FULL` mode** | Late enable (`cpu_enable_hw_dbm()`). `HA` (`[39]`) is already set in `__cpu_setup` before `ARM_CPU` (and hardware `AF` updates only set PTE bit 10, outside Apple SPRR slot bits). With `HD = 1`, hardware dirty-bit updates atomically clear `AP[2]` (bit 7) on `DBM = 1` leaves without monitor mediation. Because Apple SPRR indexes slots using `(AP[2]<<3) \| (AP[1]<<2) \| (UXN<<1) \| PXN`, clearing `AP[2]` shifts slots `8..15` down to `0..7` — e.g. slot 8 (`G:RW, N:RO`) becomes slot 0 (`G:RX, N:--`, guarded-executable!) on an `ORDINARY` frame. **Open item for `FULL` mode:** `HD` remains refused in `FULL` mode until `gl2_pt_decode_leaf_perm()` validates the union of `slot` and `slot & ~8` permissions whenever `DBM = 1` and concurrent `AP[2]` clearing is audited across `WRITE_RANGE(CHPROT)` / `WRITE_BATCH`. |
| `[56]` | `E0PD1` | **Set-only (`0 -> 1`) in `FULL` and `REGS`** | Late enable (`cpu_enable_e0pd()`). Forces constant-time translation faults for EL0 accesses to `TTBR1_EL1` (strictly strengthens kernel isolation; never reverted to `0`). |

All other bits (`TG1`, `T1SZ`, `A1`, `EPD1`, `IRGN*`/`ORGN*`/`SH*`, `IPS`,
`AS`, `TBI*`, `HA`, `HPD*`, `DS`, etc.) are **immutable** after arming.

### 5.2 `SCTLR_EL1` (`MUTABLE = 0x980417D8C8002000`, `SET_ONLY = 0`, `CLR_ONLY = 0x0000000000808000`)

| Bits | Field | Policy | Why allowed on a VHE host |
| --- | --- | --- | --- |
| `[13]` | `EnDB` | Mutable | Per-task Pointer Authentication (data key B) |
| `[15]` | `UCT` | **Clear-only (`1 -> 0`)** | CPU feature and erratum handling (`cpu_enable_trap_ctr_access()`): clearing `UCT` traps EL0 reads of `CTR_EL0` so the kernel can return one value on machines whose core types report different cache types (only removes an EL0 privilege; never reverted to `1`). |
| `[23]` | `SPAN` | **Clear-only (`1 -> 0`)** | Late enable (`cpu_enable_pan()`): clearing `SPAN` enables automatic `PSTATE.PAN = 1` on exception entry to EL2 (strictly strengthens kernel privilege separation; never reverted to `1`). |
| `[27]` | `EnDA` | Mutable | Per-task Pointer Authentication (data key A) |
| `[30]` | `EnIB` | Mutable | Per-task Pointer Authentication (instruction key B) |
| `[31]` | `EnIA` | Mutable | Per-task Pointer Authentication (instruction key A) |
| `[35]` | `BT0` | Mutable | Per-task Branch Target Identification for EL0 |
| `[36]` | `BT1` | Mutable | Late feature enable (`setup_system_features()`): EL1/EL2 BTI `PACIASP`/`PACIBSP` landing-pad rule (no translation/monitor effect) |
| `[39:38]` | `TCF0` | Mutable | Per-task MTE Tag Check Fault mode for EL0 |
| `[41:40]` | `TCF` | Mutable | Runtime MTE Tag Check Fault mode for EL1/EL2 |
| `[42]` | `ATA0` | Mutable | Per-task MTE Allocation Tag Access for EL0 |
| `[44]` | `DSSBS` | Mutable | Per-task Speculative Store Bypass Safe toggle |
| `[50]` | `EnFPM` | Mutable | Late feature enable (`FEAT_FPMR`): EL0 `FPMR` access gate (no translation/monitor effect) |
| `[59]` | `MSCEn` | Mutable | Late feature enable (`FEAT_MOPS`): EL0 `CPY*`/`SET*` enable under normal EL0 Stage-1 permissions (no translation/monitor effect) |
| `[60]` | `EnTP2` | Mutable | Late feature enable (`FEAT_SME`): EL0 `TPIDR2_EL0` access gate (no translation/monitor effect) |
| `[63]` | `TIDCP` | Mutable | Late feature enable (`FEAT_TIDCP1`): EL0 IMPDEF trap control |

All other bits (`M` MMU enable, `C`/`I` caches, `WXN`, `E0E`/`EE`, `UCI`,
`UCT`, `EPAN`, etc.) are **immutable** after arming.

### 5.3 `MAIR_EL1`

Zero mutable bits. `GL2_PT_OP_SET_MAIR` accepts **only** `mair_el1 == host_mair_el1`.

### 5.4 `HCR_EL2` (`MUST_SET = 0x0000000400100003`, `MUST_CLR = 0x0000000008000000`) and `HCRX_EL2`

The `HCR_EL2` policy enforces **only** what is required for monitor safety —
aligned with the exact table of `HCR_EL2` values KVM installs on VHE Apple
Silicon (ordinary guests, nested vEL2 with `E2H=1` or `E2H=0` + `NV1`, nested
L2 with optional `DC=1`, TLB maintenance windows, and vEL2 `AT` fast paths):

| Class | `HCR_EL2` Shape | Permitted Via | Safety Argument |
| --- | --- | --- | --- |
| **Host constant** | `RW\|TGE\|E2H\|AMO\|IMO\|FMO` (`TIDCP=0`, `VM=0`) | `SET_HCR`, `LEAVE_GUEST_CTX` | Exact boot baseline; `TGE=1` keeps EL2&0 under monitor-validated host tables. |
| **Guest (ordinary, vEL2, nested L2)** | `E2H=1, TGE=0, VM=1, SWIO=1, TIDCP=1` (`TACR=0` allowed; `NV`, `NV1`, `NV2`, `DC`, `AT`, `TTLB`, `FMO`/`IMO`/`AMO`/`TSC`/`RW` unconstrained) | `SET_HCR`, `ENTER_GUEST_CTX` (with `active_s2_root_pa != 0`) | `E2H=1` preserves host regime; `VM=1` enforces validated Stage-2; `SWIO=1` prevents dirty cache discard; `TIDCP=1` traps EL1/EL0 impdef regs. `TACR` (bit 21) is intentionally cleared for guests on this hardware when ACTLR virtualization is active. |
| **TLB maintenance window** | `host_hcr & ~TGE` (`TGE=0, VM=0, TIDCP=0`) | **`GL2_PT_OP_STAGE2_TLBI` ONLY** (never free-standing `SET_HCR`) | Cannot safely be returned to EL2 (EL1 could execute without Stage-2); executes wholly inside non-preemptible GL2 and unconditionally restores `host_hcr_el2` before `gexit` and on abort. |
| **vEL2 `AT` fast path** | `(host_hcr & ~TGE) \| VM` `[ \| NV \| NV1 ]` (`TIDCP=0`) | **`GL2_PT_OP_AT_EXEC` ONLY** (never free-standing `SET_HCR`) | Cannot safely be returned to EL2 (`TIDCP=0`); executes a single `AT` instruction wholly inside GL2 with zero guest execution and unconditionally restores `host_hcr_el2` before `gexit` and on abort. |

* **Explicitly unconstrained bits in Guest class:**
  * `NV[42]`, `NV1[43]`, `NV2[45]`, `DC[12]`, `AT`, `TTLB`: affect only guest
    EL1 behavior under an enforced Stage-2 (`VM=1`). With `NV2`, guest EL1
    register accesses redirect to memory at `VNCR_EL2`, which is a **host
    EL2&0 virtual address** translated through the host kernel's
    monitor-validated tables (and `VNCR_EL2` was observed unblocked at EL2 in
    probe run 2). `VNCR_EL2` therefore needs no monitor value check; probe
    item 4 in §2.2 confirms hardware applies normal EL2 (never GL2) SPRR
    permissions to `VNCR_EL2` memory accesses.
  * `TACR[21]`: cleared for guests on purpose on this hardware; impdef
    protection is enforced via `TIDCP` (bit 20), not `TACR`.
  * `FMO[3]`, `IMO[4]`, `AMO[5]`, `TSC[19]`, `RW[31]`: host/KVM choices that
    do not weaken monitor isolation.
* **`HCRX_EL2` (`s3_4_c1_c2_2`, mediated when `FEAT_HCX` is implemented):**
  Observed blocked at EL2 under GXF in probe run 2. Host baseline is boot-time
  (`MSCEn|TCR2En|EnFPM` + feature bits); guests get per-vCPU values; nothing
  in KVM writes `HCRX_EL2` outside enter/leave. Mediated in a single call
  alongside `HCR_EL2` via `ENTER_GUEST_CTX` (`x5 = guest_hcrx_el2`) and
  `LEAVE_GUEST_CTX` (restores `host_hcrx_el2` unless `GL2_PT_LEAVE_SKIP_HCRX`
  is set). All guest `HCRX_EL2` bits are accepted once `active_s2_root_pa != 0`.

### 5.6 Observed call rates (M4 MacBook Air pass-through measurements)

To size batching and keep hot-path mediation overhead minimal:
* **KVM selftest suite:** ~7.08 M guest entries, ~3.2 M `load_stage2`, ~2.6 M
  `tlb_exec`, and ~10.3 M Stage-2 entry operations. This motivates single-call
  `ENTER_GUEST_CTX` (both combined and split-`SET_STAGE2` reuse),
  `LEAVE_GUEST_CTX`, `STAGE2_TLBI`, `AT_EXEC`, and `WRITE_RANGE` (512 entries/call).
* **Host kernel:** ~170 k/s `SCTLR_EL1` writes under a pipe benchmark (~1.1 k/s
  idle desktop) before funnel reduction — `GL2_PT_OP_SET_SCTLR` stays lock-free
  and zero-walk (~15 instructions inside GL2). User-granule switches combine
  root + ASID + `TCR_EL1.TG0`/`T0SZ` + local TLBI into one `SWITCH_USER_ROOT`
  call instead of three separate blocked register writes.

### 5.5 `VTCR_EL2` invariants and concatenated Stage-2 roots (ABI v1.5 / fixed 16 KiB `SL0` in v1.8)

Every `VTCR_EL2` passed to `SET_STAGE2`, `ENTER_GUEST_CTX`, `STAGE2_TLBI`
(`GL2_PT_S2_TLBI_OP_HAS_VTCR`), or `AT_EXEC` (`GL2_PT_AT_F_SWITCH_S2`) must
satisfy:
* **Strict allowlist (`GL2_VTCR_ALLOWED_MASK = 0x802FFFFF`):** only the
  following bits may be non-zero; any other bit (including `HD[22]`,
  `HWU59..62[28:25]`, `NSW/NSA[30:29]`, `DS[32]`, `SL2[33]`, `S2PIE`, `S2POE`,
  `D128`, `TL0`/`TL1`/`AssuredOnly`/`GCSH`/`HAFT`/`HDBSS`, and all RES0 bits)
  is refused with `-EINVAL`:
  * `T0SZ[5:0]` (validated per `SL0` window below)
  * `SL0[7:6]` (validated below; `0b11` rejected while `DS = 0`)
  * `IRGN0[9:8]`, `ORGN0[11:10]`, `SH0[13:12]` (walk cacheability/shareability)
  * `TG0[15:14]` (must equal `0b10`, 16 KiB Stage-2 granule)
  * `PS[18:16]` (must be `<= 0b101`, at most 48-bit physical output address)
  * `VS[19]` (8-bit or 16-bit VMID size)
  * `HA[21]` (hardware Access Flag update)
  * `RES1[31]` (architectural RES1 bit)
* Under ARMv8-A (`DDI 0487`, `VTCR_EL2.SL0` for 16 KiB granule with `DS = 0, SL2 = 0`),
  `SL0[7:6]` encodes `start_level = 3 - SL0` (`0b10 -> L1`, `0b01 -> L2`,
  `0b00 -> L3`; `0b11` is **reserved** without `FEAT_LPA2`/`DS = 1` and is
  refused with `-EINVAL`), and `T0SZ[5:0]` (`IA = 64 - T0SZ`) lies in the
  architectural 16 KiB Stage-2 window (allowing up to 16 concatenated initial
  lookup tables, `N = 2^k` contiguous pages, `N * 16 KiB`-aligned):

  | `SL0` | Start level `L` | Single-table `IA` | Valid `T0SZ` window | Concatenated root pages `N` | Required `s2_root_pa` alignment |
  | :---: | :---: | :---: | :---: | --- | --- |
  | `0b11` | *(reserved)* | — | *(rejected while `DS=0`)* | — | — |
  | `0b10` | `L1` | `37..47` | `16..27` | `T0SZ=16 -> 2`; `17..27 -> 1` | `N * 16 KiB` (`32 KiB` / `16 KiB`) |
  | `0b01` | `L2` | `26..36` | `24..38` | `24 -> 16`, `25 -> 8`, `26 -> 4`, `27 -> 2`, `28..38 -> 1` | `N * 16 KiB` (`256 KiB`..`16 KiB`) |
  | `0b00` | `L3` | `16..25` | `35..48` | `35 -> 16`, `36 -> 8`, `37 -> 4`, `38 -> 2`, `39..48 -> 1` | `N * 16 KiB` (`256 KiB`..`16 KiB`) |

* **Linux KVM 16 KiB selection table (`kvm_get_vtcr()`, `IPA = 32..48`):**

  | Guest `IPA` bits | `T0SZ` | `SL0` (`start_level`) | Root pages `N` | Required `s2_root_pa` alignment |
  | :---: | :---: | :---: | :---: | :---: |
  | `32..36` | `32..28` | `0b01` (`L2`) | `1` | `16 KiB` (`0x4000`) |
  | `37` | `27` | `0b01` (`L2`) | `2` | `32 KiB` (`0x8000`) |
  | `38` | `26` | `0b01` (`L2`) | `4` | `64 KiB` (`0x10000`) |
  | `39` | `25` | `0b01` (`L2`) | `8` | `128 KiB` (`0x20000`) |
  | `40` | `24` | `0b01` (`L2`) | `16` | `256 KiB` (`0x40000`) |
  | `41..47` | `23..17` | `0b10` (`L1`) | `1` | `16 KiB` (`0x4000`) |
  | `48` | `16` | `0b10` (`L1`) | `2` | `32 KiB` (`0x8000`) |

* In `FULL` mode, **every one of the `N` contiguous pages**
  `[s2_root_pa, s2_root_pa + N * 16 KiB)` must be typed `GL2_PT_FRAME_S2_PT`
  with `is_root == 1` and `pt_level == L`; all `N` pages are pinned and
  unpinned together (rolling back earlier pages if any page fails). In `REGS`
  mode, `N * 16 KiB` alignment and 48-bit range/overflow are checked
  structurally.

---

## 6. Operations

### `0x0100` — `GL2_PT_OP_VERSION`
* **Arguments:** none
* **Returns:** `x0 = GL2_PT_ABI_VERSION` (`0x0001000E` for v1.14; backwards-compatible with v1.4–v1.13 callers), `x1 = feature_flags`
  (`L2_BLOCKS`..`CRASH_REC` on bits `0..21`; `DMA_DART` bit 22, `DMA_SART` bit 23;
  `PATCH_EXEC` bit 24, `ADOPT_DIAG` bit 25, `GUEST_VBAR` bit 26).

### `0x0101` — `GL2_PT_OP_GET_CAPS`
* **Arguments:** `x1 = cap_id` (`0..21`: `MAX_BATCH`, `GRANULE_SHIFT`,
  `RAM_BASE`, `RAM_SIZE`, `FRAME_TABLE_PA`, `FRAME_TABLE_SIZE`, `MAX_CPUS`,
  `MON_ASID`, `TCR_MUTABLE_MASK`, `SCTLR_MUTABLE_MASK`, `HCR_GUEST_MUST_SET`,
  `HCR_GUEST_MUST_CLR`, `MAX_RANGE`, `MODE`, `DIAG_RO_OFF`, `DIAG_RO_SIZE`,
  `TCR_SET_ONLY_MASK`, `TCR_CLR_ONLY_MASK`, `SCTLR_SET_ONLY_MASK`,
  `SCTLR_CLR_ONLY_MASK`, `CRASH_RO_OFF`, `CRASH_RO_SIZE`, `22`: `MAX_DMA_MMIO`,
  `23`: `DMA_MMIO_COUNT`, `24`: `MAX_DMA_TTBR_PINS`, `25`: `MAX_PATCH_WORDS`,
  `26`: `GUEST_VBAR_SLOTS`, `27`: `MAX_DMA_TLBI_PINS` (`256` total, `64` per
  DART))
* **Returns:** `x0 = 0, x1 = value`; or `x0 = -EINVAL, x1 = 0`.

### `0x0102` — `GL2_PT_OP_SET_LAYOUT`
* **Arguments:** `x1 = layout_flags` (`user_root_level[1:0]`,
  `kernel_root_level[3:2]`, `GL2_PT_LAYOUT_ASID_IN_TTBR1[4]`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `FEAT_READY`, `FEAT_LOCKED_EL1`, `HCR_EL2.E2H == 1`, and
  `!active` (`-EBUSY` once active). Fixes the layout parameters and register
  policy masks.

### `0x0103` — `GL2_PT_OP_ADOPT` (one-shot activation)
* **Arguments:** `x1 = root_pa`, `x2 = flags` (`LEVEL_MASK | KERNEL | PIN_ROOT | ALLOW_MONITOR_GL`)
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `SET_LAYOUT` completed, `!active` (`-EBUSY` after
  activation), `GL2_PT_ADOPT_KERNEL` set, all other CPUs in `setup_cpu_mask`
  parked in `GL2_PT_OP_PARK` (`-EBUSY` otherwise), `root_level == kernel_root_level`.
* **Semantics:** Verifies and freezes the monitor's upper-half window L3
  page(s) and ancestor path slots, adopts all kernel Stage-1 table pages and
  leaf references iteratively (with full fault rollback), records
  `kernel_root_pa`, issues `TLBI ALLE2IS + ALLE1IS`, and commits `active = 1`.
* **Initial kernel-text promotion (ABI v1.11):** During Pass 2 of `ADOPT`,
  any `GL2_PT_FRAME_ORDINARY` frame mapped by a kernel-executable leaf
  (`k_exec == 1 && !writable`, including both `G:--, N:RX` and `G:RX, N:RX`
  kernel RX slots; GL2-only executable mappings with `k_exec == 0 && g_exec == 1`
  are always refused with `-EACCES`) that has no writable alias
  (`ref_cnt == 0`) is scanned via `mon_ttbr0` by the monitor's built-in
  forbidden-instruction scanner (same rules as `APPROVE_EXEC`) and promoted
  atomically to `GL2_PT_FRAME_KERNEL_EXEC` with `x_map_cnt = 1`. Both L3 page
  leaves and 32 MiB L2 block leaves are supported. Any writable alias (seen
  either before or after the executable leaf) or any forbidden instruction
  aborts `ADOPT` with `-EACCES`, rolling back every promoted `KERNEL_EXEC`
  frame to `GL2_PT_FRAME_ORDINARY` and releasing all table claims. Once `ADOPT`
  succeeds, `SET_PANIC_ENTRY`, `SET_CPU_START`, and `PATCH_EXEC` accept targets
  in the adopted initial kernel text, and `RETYPE(pa, ORDINARY, 0, 0)` can
  later reclaim `init` text frames (`free_initmem()`) once all executable
  mappings are cleared (`x_map_cnt == 0`).
* **Self-describing refusal diagnostics and zero-partial-state rollback (ABI v1.12, `GL2_PT_FEAT_ADOPT_DIAG`):**
  Whenever `ADOPT` returns a negative error, the monitor leaves **zero partial
  state**: the entire frame table is restored byte-for-byte (all Pass-1 table
  claims, `GL2_FR_FROZEN` bits, Pass-2 refcounts, and promoted `KERNEL_EXEC`
  frames reverted), `active` remains `0`, `kernel_root_pa` remains `0`,
  `frozen_path_count` is reset to `0`, and the calling CPU's adopt cursor is
  cleared so the kernel may continue unmediated or retry after correcting the
  offending page/mapping. Before returning, the monitor populates
  `struct gl2_pt_adopt_diag` in both private state and `RO_VIEW`
  (`diag_view.adopt_fail` at offset `GL2_PT_DIAG_ADOPT_OFF = 10816`), readable
  directly from `RO_VIEW` or via `GL2_PT_OP_GET_LAST_ERR` (`0x011D`) with
  `field` in `6..10` (`ADOPT_PA`, `ADOPT_VA`, `ADOPT_RULE` =
  `rule_id[15:0] | reason[23:16] | level[31:24] | seq[63:32]`, `ADOPT_INSN`,
  `ADOPT_PTE`; `flags` must be `0`):
  * On a forbidden-instruction hit (`reason = GL2_PT_ADOPT_REASON_FORBID_INSN = 8`),
    `fail_pa` is the exact 4-byte-aligned physical address of the offending
    instruction, `fail_va` is its mapped canonical upper-half VA (for both L3
    16 KiB leaves and 32 MiB L2 block leaves), `rule_id` is the `GL2_IR_*` rule
    ID, `insn` is the offending 32-bit A64 word, `pte` is the leaf descriptor,
    and `level` is `2` or `3`.
  * On non-scanner refusals (`PRECOND = 1`, `MONITOR_WIN = 2`, `TABLE_ATTR = 3`,
    `TABLE_CLAIM = 4`, `LEAF_GEOM = 5`, `LEAF_WX = 6`, `LEAF_FRAME = 7`),
    `fail_pa`, `fail_va` (if known, else `0`), `pte`, `reason`, and `level`
    (or `0xFFFFFFFF` if N/A) identify the failing table or leaf while `rule_id`
    and `insn` are `0`.

### `0x0104` — `GL2_PT_OP_RETYPE`
* **Arguments:** `x1 = page_pa`, `x2 = new_type` (`PT`, `S2_PT`, `USER_4K_PT`,
  `USER_64K_PT`, or `ORDINARY`), `x3 = pt_level`, `x4 = pt_flags`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Transitions:**
  * `ORDINARY -> PT`: 16 KiB aligned; requires `w_map_cnt == 0`, issues
    `TLBI ALLE2IS + ALLE1IS`, verifies all 2048 words are zero via `mon_ttbr0`,
    commits `PT`.
  * `ORDINARY -> S2_PT`: 16 KiB aligned; `pt_flags` may set only
    `GL2_PT_RETYPE_IS_ROOT`; requires `w_map_cnt == 0`, issues
    `TLBI ALLE2IS + ALLE1IS`, verifies all-zero, commits `S2_PT`.
  * `ORDINARY/USER_4K_PT -> USER_4K_PT`: 4 KiB aligned `sub_pa`, `pt_level` in
    `0..3`, `pt_flags` only `0` or `GL2_PT_RETYPE_IS_ROOT`. First sub-table in
    an `ORDINARY` 16 KiB frame requires `w_map_cnt == 0`, flushes TLBs, and
    verifies the full 16 KiB frame is zeroed; activating an untyped sibling
    4 KiB slot in an existing `USER_4K_PT` frame verifies its 512 words are
    zeroed without needing a TLBI.
  * `ORDINARY -> USER_64K_PT`: 64 KiB aligned, `pt_level` in `1..3`, `pt_flags`
    only `0` or `GL2_PT_RETYPE_IS_ROOT`. Locks all 4 contiguous 16 KiB frames
    in ascending order, requires all 4 `ORDINARY` with `w_map_cnt == 0`,
    flushes TLBs, verifies all 8192 words are zeroed, marks head + 3 tails.
  * `PT / S2_PT / USER_4K_PT / USER_64K_PT -> ORDINARY`: requires `!GL2_FR_FROZEN`,
    `parent_ref_cnt == 0`, `root_pin_cnt == 0`, `valid_cnt == 0` (across all 4
    frames for `USER_64K_PT`); issues `TLBI ALLE2IS + ALLE1IS`, commits `ORDINARY`.
  * `KERNEL_EXEC -> ORDINARY`: requires `x_map_cnt == 0` (every executable
    mapping to the frame has been cleared via `WRITE_ENTRY`/`WRITE_RANGE` or
    equivalent; `-EBUSY` if any executable mapping remains); issues
    `TLBI ALLE2IS + ALLE1IS` and commits `ORDINARY`. Covers `free_initmem()`,
    kernel module unload, and BPF JIT program reclamation without a separate
    opcode.

### `0x0105` — `GL2_PT_OP_WRITE_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Semantics:** Works on both `GL2_PT_FRAME_PT` (Stage-1 rules) and
  `GL2_PT_FRAME_S2_PT` (Stage-2 rules).

### `0x0106` — `GL2_PT_OP_WRITE_BATCH`
* **Arguments:** `x1 = batch_pa`, `x2 = count` (`1..32`), `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on commit; `x0 = -err, x1 = failed_index` on error
* **Semantics:** Copies descriptors via monitor `TTBR0` into per-CPU `STATE`
  scratch (refusing `MONITOR` frames). All-or-nothing across Stage-1 and/or
  Stage-2 tables.

### `0x0107` — `GL2_PT_OP_XCHG_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0, x1 = old_pte` on success; `x0 = -err, x1 = 0` on error

### `0x0108` — `GL2_PT_OP_CMPXCHG_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = expected_old`, `x4 = new_pte`, `x5 = expected_level`
* **Returns:** `0, expected_old` on swap; `-EAGAIN, actual_old` on mismatch;
  `-err, 0` on validation error.

### `0x0109` — `GL2_PT_OP_SWITCH_USER_ROOT`
* **Arguments:**
  * v1.3 form (`x2` bit 17 clear): `x1 = root_pa`, `x2 = asid[15:0] | CNP[16]`,
    `x3 = granule_cfg` (`0` = **preserve** the calling CPU's current `TCR_EL1`
    `TG0`/`T0SZ` unchanged for same-granule switches, including 4 KiB -> 4 KiB;
    or `GL2_PT_SWITCH_USE_GRANULE | (granule << 8) | t0sz` to switch granule or
    `T0SZ` explicitly), `x4 = 0`, `x5 = 0`.
  * v1.4 form (`x2` bit 17 `GL2_PT_SWITCH_F_TCR_MASK` set): `x1 = root_pa`,
    `x2 = asid[15:0] | CNP[16] | TCR_MASK[17]`, `x3 = tcr_clear`, `x4 = tcr_set`,
    `x5 = 0`.
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, calling CPU is armed (`ARMED` or `REARMED`; `-EPERM` before arming).
* **Semantics:** Rejects reserved `x2` bits (`-EINVAL`) and `asid == mon_asid`
  (`-EACCES`).
  * **Alignment (`FULL` vs `REGS`):** In `FULL` mode, `root_pa` must be aligned
    to a full table page (`16 KiB` / `4 KiB` / `64 KiB`) and is validated and
    pinned as a typed user root. In `REGS` mode, `root_pa` accepts `0`
    (reserved/empty) and natural architectural alignment for the active granule
    and `T0SZ` — in particular, **16-byte alignment (`BADDR[47:4]`) for 16 KiB
    granule `T0SZ == 16`** (2-entry 16-byte L0 PGD slab allocations in stock
    16 KiB / 48-bit VA kernels), while preserving bits `[47:4]` in `TTBR0_EL1`.
  * **Default (`asid_in_ttbr1 == 0`, one register written on same-granule switch):**
    sets restored `TTBR0_EL1 = (asid << 48) | (root_pa & baddr_mask) | cnp`.
    `TTBR1_EL1` never changes at run time.
  * **Optional (`asid_in_ttbr1 == 1`):** writes `TTBR1_EL1 = (asid << 48) | kernel_root_pa | host_ttbr1_cnp`
    and sets restored `TTBR0_EL1 = (root_pa & baddr_mask) | cnp`.
  * **Granule or `T0SZ` change:** updates the restored `TCR_EL1` (`TG0`, `T0SZ`,
    `EPD0`, and any permitted one-way bits); `.Lgl2_return` performs
    break-before-make (`EPD0=1` -> local `TLBI ALLE2` while `EPD0=1` if any
    non-`EPD0` bit changed -> `TTBR0_EL1` -> `TCR_EL1`). Same-granule switches
    (`16K -> 16K` or `4K -> 4K` with `granule_cfg = 0`) leave `TCR_EL1` untouched.
  * Unpins the previous `active_user_root_pa` on this CPU in `FULL` mode.

### `0x010A` — `GL2_PT_OP_APPROVE_EXEC`
* **Arguments:** `x1 = start_pa`, `x2 = page_count`, `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on success; `x0 = -err, x1 = failed_page_idx` on error
* **Semantics:** Backed in `FULL` mode by the monitor's built-in freestanding
  AArch64 forbidden-instruction scanner (`GL2_PT_FEAT_EXEC_APPROVE` set in
  `VERSION`; returns `-EOPNOTSUPP` in `REGS` mode). Acquires `TYPE_LOCK` in
  ascending PFN order, verifies every frame is `ORDINARY` with `w_map_cnt == 0`,
  issues `TLBI ALLE2IS + ALLE1IS`, scans every 16 KiB frame via monitor
  `TTBR0`, and commits `GL2_PT_FRAME_KERNEL_EXEC` all-or-nothing.
* **Built-in instruction scanner semantics (`APPROVE_EXEC`, `ADOPT`, `PATCH_EXEC`):**
  * **Rule policy (79 rules total: 68 enforced `FORBID`, 11 non-blocking `REPORT`):**
    * All three paths (`APPROVE_EXEC`, `ADOPT`, and `PATCH_EXEC`) enforce the
      same monitor instruction policy: reject writes (`MSR`/`MSRR` with `op0=3`)
      to GL-banked, GXF, SPRR, lockdown, and unblocked architectural VHE
      translation/vector registers, plus unpermissioned set/way cache
      invalidates (`SYS` with `op0=1`). A coarse pre-filter
      `(word & 0xFFA80000) == 0xD5080000` checks `MSR`/`MSRR`/`SYS` with
      `Rt[4:0]` masked out so writes from any register match; `NOP`/`BTI`/
      `PACIASP`/`DSB`/`ISB`/`MSR DAIF*` (`op0=0`), `MRS`/`MRRS` reads,
      `genter`, standard architectural `_EL12` guest banks, and all non-system
      instructions pass in a single mask/compare.
    * **Enforced (`FORBID`, 68 rules -> rejected with `-EACCES`, write-only `MSR`/`MSRR` and `SYS`):**
      * Unblocked / security-critical writes: `SPRR_PERM_EL0` (3,6,15,1,5),
        `SPRR_UMASK0` (3,6,15,3,0), `VBAR_EL1` (3,0,12,0,0),
        `VBAR_EL2` (3,4,12,0,0).
      * GL2 / GXF control registers (defence in depth alongside GXF lock):
        `GXF_CONFIG_EL1` (3,6,15,1,2), `GXF_STATUS_EL1` (3,6,15,8,0),
        `GXF_ENTER_EL1` (3,6,15,8,1), `GXF_ABORT_EL1` (3,6,15,8,2),
        `VBAR_GL1` (3,6,15,10,2).
      * GL1 / GL12-banked stack pointer and exception/fault registers (prevents
        EL2 writes from redirecting the persistent GL stack pointer or
        corrupting GL exception state): `SP_GL12` (3,6,15,10,0),
        `TPIDR_GL1` (3,6,15,10,1), `SPSR_GL1` (3,6,15,10,3),
        `ASPSR_GL1` (3,6,15,10,4), `ESR_GL1` (3,6,15,10,5),
        `ELR_GL1` (3,6,15,10,6), `FAR_GL1` (3,6,15,10,7),
        `VBAR_GL12` (3,6,15,9,2), `SPSR_GL12` (3,6,15,9,3),
        `ASPSR_GL12` (3,6,15,9,4), `ESR_GL12` (3,6,15,9,5),
        `ELR_GL12` (3,6,15,9,6), `FAR_GL12` (3,6,15,9,7),
        `AFSR1_GL1` (3,6,15,0,1), `AFSR1_GL12` (3,6,15,0,3).
      * GXF/SPRR `_EL12`/`_EL02` aliases and SPR/hypervisor lockdown controls:
        `GXF_ENTER_EL12` (3,6,15,15,2), `GXF_ABORT_EL12` (3,6,15,15,3),
        `SPRR_PERM_EL12` (3,6,15,15,7), `SPRR_PERM_EL02` (3,4,15,5,2),
        `SPR_LOCKDOWN_EL2` (3,4,15,0,5), `SPR_LOCKDOWN_EL1` (3,4,15,0,6),
        `AHCR_EL2` (3,4,15,12,1), `VMSA_LOCK_EL1` (3,4,15,1,2),
        `VMSA_LOCK_EL12` (3,4,15,2,6).
      * Architectural VHE aliases and extensions: `PIRE0_EL1/2`, `PIR_EL1/2`,
        `TTBR0/1_EL2`, `MSRR TTBR0/1_EL1`, `MSRR TTBR0/1_EL2`, `TCR_EL2`,
        `TCR2_EL1/2`, `TCRALIAS_EL1`, `TCR2ALIAS_EL1`, `SCTLR_EL2`,
        `SCTLR2_EL1/2`, `SCTLRALIAS_EL1`, `SCTLR2ALIAS_EL1`, `MAIR_EL2`,
        `MAIR2_EL1/2`, `AMAIR_EL1/2`, `AMAIR2_EL1/2`, `MSRR VTTBR_EL2`,
        `VSTTBR_EL2`, `MSRR VSTTBR_EL2`, `VSTCR_EL2`, `S2PIR_EL2`.
      * Unpermissioned set/way data-cache invalidate-only: `DC ISW` (1,0,7,6,2),
        `DC IGSW` (1,0,7,6,4), `DC IGDSW` (1,0,7,6,6).
    * **Non-blocking (`REPORT`, 11 rules):** `SPRR_CONFIG_EL1`,
      `SPRR_PERM_EL1`, `TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`,
      `MAIR_EL1`, `VTTBR_EL2`, `VTCR_EL2`, `HCR_EL2`, `HCRX_EL2`.
      **Security precondition:** leaving the EL1/EL2 translation and control
      encodings (`TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`,
      `VTTBR_EL2`, `VTCR_EL2`, `HCR_EL2`, `HCRX_EL2`, `SPRR_CONFIG_EL1`,
      `SPRR_PERM_EL1`) as `REPORT`-only rather than `FORBID` is safe **only**
      because of the hardware lock/block behaviour recorded in §3.1 (each of
      these writes is hardware-blocked or locked once `SPRR_CONFIG_EL1` and
      `GXF_CONFIG_EL1` are armed on the CPU). On any hardware lacking that
      block, these encodings would have to move to `FORBID`.
  * **Alignment and straddling:** AArch64 A64 instructions have fixed 32-bit
    width and mandatory 4-byte PC alignment; an instruction cannot straddle a
    4-byte boundary or a 16 KiB frame boundary. Every 16 KiB frame is scanned
    strictly as 4096 aligned little-endian 32-bit words (`offsets 0, 4, ..., 16380`).
  * **Literal pools and embedded data in executable pages:** Executable frames
    are **not** exempted for embedded literal pools, jump tables, or constants:
    because any 4-byte-aligned word inside a `KERNEL_EXEC` frame is fetchable
    if control flow reaches it, every 4-byte word in the frame is scanned
    uniformly. A literal pool word whose 32-bit encoding matches a `FORBID`
    rule is refused (`-EACCES`); read-only data that may hold arbitrary bit
    patterns must live in non-executable `ORDINARY` RO frames.
  * **16 KiB frame boundary:** Because A64 instructions are fixed 4-byte words
    and `16384` is an exact multiple of 4, instructions never span across a
    16 KiB frame boundary, so each 16 KiB frame is validated completely and
    independently.
  * **Scan cost per 16 KiB frame:** One linear pass over 4096 `uint32_t` words
    with a single `(word & 0xFFA80000) == 0xD5080000` branch on the fast path
    (skipping `NOP`/`BTI`/`PACIASP`/`DSB`/`ISB`/`MRS` and non-system
    instructions in one mask/compare; only `MSR(op0=3)`/`MSRR`/`SYS` hits
    check the 68 `FORBID` rules). At 16 KiB per frame this touches 256 cache
    lines (L1/L2 hit ~2–4 µs on Apple M4/M5 at ~3–4 GHz; ~8–12 µs cold from
    DRAM).

### `0x010B` — `GL2_PT_OP_PARK`
* **Arguments:** none (`x1..x5 = 0`)
* **Returns:** `x0 = 0, x1 = 0` once activation completes; `-EBUSY` if active;
  `-EAGAIN` if activation aborted.

### `0x010C` — `GL2_PT_OP_ARM_CPU`
* **Arguments:** `x1 = arm_flags` (`0` = initial arm from `NEVER_STARTED`,
  `GL2_PT_ARM_REARM` = re-arm from `PARKED_SLEEP`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Semantics:** See §3.2. Rejects double arm (`-EBUSY`), invalid flags or
  state transition (`-EINVAL`), and register baseline mismatches (`-EACCES`).

### `0x010D` — `GL2_PT_OP_SET_TCR`
* **Arguments:** `x1 = tcr_el1`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1` (`-EPERM` before arming).
* **Semantics:** Enforces `tcr_mutable_mask | GL2_TCR_TG0_MASK`, mode-specific
  `tcr_set_only_mask` (`E0PD1` in `FULL`, `HD|E0PD1` in `REGS`),
  `tcr_clr_only_mask`, per-CPU latched one-way state, and `T0SZ`/`TG0` bounds
  (§5.1). Updates the caller's restored `TCR_EL1` and latches any newly set
  one-way bits on this CPU.

### `0x010E` — `GL2_PT_OP_SET_SCTLR`
* **Arguments:** `x1 = sctlr_el1`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Enforces `sctlr_mutable_mask`, `sctlr_set_only_mask`,
  `sctlr_clr_only_mask` (`UCT`, `SPAN` `1 -> 0`), and per-CPU latched one-way state
  (§5.2). Writes `SCTLR_EL1` + `isb` and latches any newly transitioned one-way
  bits on this CPU.

### `0x010F` — `GL2_PT_OP_SET_MAIR`
* **Arguments:** `x1 = mair_el1`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Enforces `mair_el1 == host_mair_el1` (`-EACCES` otherwise) and
  writes `MAIR_EL1` + `isb`.

### `0x0110` — `GL2_PT_OP_SET_HCR`
* **Arguments:** `x1 = hcr_el2`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Permits **only** the exact host baseline (`hcr_el2 == host_hcr_el2`,
  clears `in_guest_ctx`) OR the Guest class (`VM|SWIO|TIDCP|E2H` set, `TGE=0`,
  `active_s2_root_pa != 0`, sets `in_guest_ctx = 1`). Refuses transient
  `VM=0`/`TIDCP=0` windows (which run exclusively inside `STAGE2_TLBI` and
  `AT_EXEC`). Writes `HCR_EL2` + `isb`.

### `0x0111` — `GL2_PT_OP_SET_STAGE2`
* **Arguments:** `x1 = s2_root_pa`, `x2 = vttbr_meta` (`VMID[63:48] | CnP[0]`),
  `x3 = vtcr_el2`, `x4..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Maps directly to KVM's `load_stage2(vtcr, vttbr)`. If
  `s2_root_pa == 0` (requires `vttbr_meta == 0`, `vtcr_el2 == 0`, and
  `!in_guest_ctx`), writes `VTTBR_EL2 = 0` and unpins `active_s2_root_pa`.
  Otherwise validates `vtcr_el2` (§5.5) to derive `(L, N)`, validates `N * 16 KiB`
  alignment, pins all `N` contiguous pages `[s2_root_pa, +N*16 KiB)` (`S2_PT`,
  `is_root`, level `L`, all-or-nothing), writes `VTCR_EL2` and `VTTBR_EL2` +
  `isb`, and unpins all pages of the previous Stage-2 root.

### `0x0112` — `GL2_PT_OP_ENTER_GUEST_CTX`
* **Arguments:** `x1 = s2_root_pa` (or `0` to reuse the already-loaded
  `active_s2_root_pa` from `SET_STAGE2`), `x2 = vttbr_meta | (vbar_slot << 1)`
  (`VMID[63:48] | vbar_slot[2:1] | CnP[0]`; bits `[2:1]` select registered guest
  `VBAR_EL1` slot `0..3`, ABI v1.13; pass `0` for slot 0), `x3 = vtcr_el2`,
  `x4 = guest_hcr_el2`, `x5 = guest_hcrx_el2`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`. In `FULL` mode, `guest_vbar_el1[vbar_slot]`
  must have been registered via `GL2_PT_OP_SET_GUEST_VBAR` before any CPU was armed
  (`-EACCES` otherwise). In `REGS` mode, slot `0` is optional for backward compatibility,
  while slots `1..3` require prior registration.
* **Semantics:** Combined single-call world-switch entry (also supports KVM's
  split `load_stage2` + `enter_guest` by passing `x1=0, x2=(vbar_slot << 1), x3=0`).
  Validates `guest_hcr_el2` (Guest class §5.4), `guest_vbar_el1[vbar_slot]`, and
  (when `s2_root_pa != 0`) `vtcr_el2` and `s2_root_pa` all-or-nothing, writes
  `VTCR_EL2`/`VTTBR_EL2` (if `s2_root_pa != 0`), `HCRX_EL2` (when `FEAT_HCX` is
  implemented), `HCR_EL2` + `isb`, and `VBAR_EL1 = guest_vbar_el1[vbar_slot]` +
  `isb` (atomically inside GL2 before `gexit`), and sets `in_guest_ctx = 1` and
  `guest_vbar_active = 1`. The host kernel then executes `eret` at EL2 to enter
  the guest (Fact D).

### `0x0113` — `GL2_PT_OP_LEAVE_GUEST_CTX`
* **Arguments:** `x1 = leave_flags` (`GL2_PT_LEAVE_UNPIN_S2` | `GL2_PT_LEAVE_SKIP_HCRX`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Combined single-call world-switch exit. Restores
  `HCRX_EL2 = host_hcrx_el2` (unless `SKIP_HCRX` is set),
  `HCR_EL2 = host_hcr_el2` + `isb`, and `VBAR_EL1 = cpu->host_vbar_el1` + `isb`
  (when `guest_vbar_active == 1`), and clears `in_guest_ctx = 0` and
  `guest_vbar_active = 0`. When `GL2_PT_LEAVE_UNPIN_S2` is set, also writes
  `VTTBR_EL2 = 0` + `isb` and unpins `active_s2_root_pa`. Non-intact GL2 fatal
  aborts (`.Labort_fatal`) also restore `pt->host_hcr_el2` and `pt->host_vbar_el1`
  before `gexit`ing to `panic_entry_va`, and intact-frame abort cleanup restores
  `cpu->host_vbar_el1` if `!in_guest_ctx`.

### `0x0114` — `GL2_PT_OP_STAGE2_TLBI`
* **Arguments:** `x1 = s2_root_pa` (required except for `CPU_CTX`, where `0` is
  allowed), `x2 = vttbr_meta`, `x3 = tlbi_op [| GL2_PT_S2_TLBI_OP_HAS_VTCR | (vtcr_el2[31:0] << 32)]`,
  `x4 = arg0`, `x5 = arg1`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`. In `FULL` mode, when
  `s2_root_pa != 0` and `s2_root_pa != cpu->active_s2_root_pa` (or no Stage-2
  root is active on this CPU), `GL2_PT_S2_TLBI_OP_HAS_VTCR` is **required**
  (`-EINVAL` otherwise) so the monitor derives and pins all `N` concatenated
  root pages and installs the matching `VTCR_EL2`. In `REGS` mode, omitting
  `HAS_VTCR` remains accepted for compatibility with `v1.4`–`v1.8` callers.
* **Semantics:** Combined Stage-2 context switch + monitor-internal `TGE=0`
  TLB maintenance window + restore in a single call (covers all 6 KVM
  `tlb_exec` sequences). When `GL2_PT_S2_TLBI_OP_HAS_VTCR` (bit 31 of `x3`,
  added in ABI v1.10) is set, `x3[63:32]` carries `VTCR_EL2[31:0]` (validated
  via the same 16 KiB `VTCR_EL2` rules, pinning all `N` concatenated Stage-2
  root pages in `FULL` mode and temporarily installing `VTCR_EL2` around the
  TLBI so cross-VM or post-wake maintenance never runs with stale `VS`/`TG0`
  geometry). Temporarily installs `VTCR_EL2` (if `HAS_VTCR`), `VTTBR_EL2`
  (when `s2_root_pa != 0`), and clears `HCR_EL2.TGE` strictly inside GL2,
  executes the requested operation, and unconditionally restores `host_hcr_el2`,
  `VTTBR_EL2`, and `VTCR_EL2` + `isb` before returning:
  * `GL2_PT_S2_TLBI_VMALLS12` (`0`, `arg0 = 0, arg1 = 0`): `tlbi vmalls12e1is`.
  * `GL2_PT_S2_TLBI_IPA` (`1`, `arg0 = IPA[55:12]`, `arg1 = flags`):
    `tlbi ipas2e1is`/`ipas2le1is` + guest `tlbi vmalle1is` (unless `F_SKIP_S1`).
  * `GL2_PT_S2_TLBI_IPA_RANGE` (`2`, `arg0 = start_ipa >> 12`,
    `arg1 = (flags << 32) | count`, `1 <= count <= 512`): 16 KiB-stepped
    `ipas2e1is`/`ipas2le1is` + guest `tlbi vmalle1is` (unless `F_SKIP_S1`).
  * `GL2_PT_S2_TLBI_IPA_NSH` (`3`, `arg0 = IPA[55:12]`, `arg1 = flags`):
    local `tlbi ipas2e1`/`ipas2le1` + `dsb nsh` + `tlbi vmalle1` (unless `F_SKIP_S1`).
  * `GL2_PT_S2_TLBI_CPU_CTX` (`4`, `arg0 = 0, arg1 = 0`): local `tlbi vmalle1`
    + `ic iallu` + `dsb nsh` + `isb`.
  * `GL2_PT_S2_TLBI_S1E2` (`5`, `arg0 = va_operand`, `arg1 = GL2_PT_S1E2_TLBI_*`
    `0..9`): emulated nested guest S1E2 invalidation (`vmalle1is`, `vae1is`,
    `vale1is`, `aside1is`, `vaae1is`, `vaale1is`, `rvae1is`, `rvale1is`,
    `rvaae1is`, `rvaale1is`) + `dsb ish` + `isb`.

### `0x0115` — `GL2_PT_OP_SET_CPU_START`
* **Arguments:** `x1 = target_cpu_id` (dense logical CPU slot `0..N-1` matching
  handoff FDT `/cpus/cpu@*` order with boot CPU at slot `0`), `x2 = req_pa`
  (8-byte aligned physical address of `struct gl2_pt_cpu_start_req` in RAM),
  `x3 = flags` (`0`), `x4..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `host_baseline_captured`, calling CPU is armed
  (`-EPERM` before arming).
* **Semantics:** Copies `struct gl2_pt_cpu_start_req` through monitor-owned
  `TTBR0` (refusing `MONITOR` frames in `FULL` mode), validates
  `kernel_root_pa` (including `CnP` consistency with `host_ttbr1_cnp`),
  `mair_el1`, `tcr_el1` (requiring `EPD0 == 1` and obeying one-way policy +
  `target_cpu`'s latched bits), `sctlr_el1` (obeying one-way policy +
  `target_cpu`'s latched bits), `vbar_el1` (canonical 2 KiB-aligned upper-half
  VA), and (in `FULL` mode) walks `kernel_root_pa` to verify both `vbar_el1`
  and `entry_va` translate to `GL2_PT_FRAME_KERNEL_EXEC` frames with
  `k_exec == 1` and `!writable`. Stores
  the validated request in monitor-private per-CPU state for the bootloader's
  MPIDR-indexed reset-vector secondary-start and wake paths (§3.3). After
  returning `0`, the caller may poll `RO_VIEW + 0x4000 + 10304 + target_cpu*16`
  (`diag->cpu_reset[target_cpu].status`) to observe bring-up milestones
  (`WAITING -> PREP_MMU -> TRAMPOLINE -> IN_GL2 -> ARMED`) or a non-rebooting
  failure (`status & GL2_PT_RESET_ST_FAILED`, with full details in `RO_VIEW + 0x8000`).

### `0x0116` — `GL2_PT_OP_PREPARE_SLEEP`
* **Arguments:** `x1 = flags` (`0`, `GL2_PT_SLEEP_F_DISABLE_DCACHE = BIT(0)`,
  or `GL2_PT_SLEEP_F_ABORT = BIT(1)`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:**
  * Sleep entry (`0` or `DISABLE_DCACHE`): `active`, `host_baseline_captured`,
    calling CPU is armed (`-EPERM`), and `!in_guest_ctx` (`-EBUSY`).
  * Sleep abort (`ABORT`, mutually exclusive with `DISABLE_DCACHE`): `active`,
    `host_baseline_captured`, calling CPU is `PARKED_SLEEP` (`-EPERM` otherwise).
* **Semantics:**
  * Sleep entry clears `VTTBR_EL2 = 0` (`isb`), sets `TCR_EL1.EPD0 = 1`
    (resetting `TG0`/`T0SZ` to the 16 KiB host baseline), clears
    `TTBR0_EL1 = 0`, issues a local EL2&0 TLB invalidation, and only then
    unpins active `USER` and `S2_PT` roots (including all concatenated
    Stage-2 root pages), transitions `cpu_state` to `GL2_PT_CPU_PARKED_SLEEP`
    (retaining latched one-way state), cleans per-CPU monitor state to PoC,
    and leaves `GXF_CONFIG_EL1` locked. With `flags == 0`, `SCTLR_EL1.C`
    remains `1`. With `GL2_PT_SLEEP_F_DISABLE_DCACHE`, the monitor
    cleans-and-invalidates the CPU's GL2 stack slot and state to PoC before
    writing `SCTLR_EL1 = ((host_sctlr_el1 | latched_set) & ~latched_clr) & ~SCTLR_C`.
    Callers must execute strictly from upper-half kernel text (`TTBR1_EL1`)
    after `PREPARE_SLEEP` returns.
  * Sleep abort (`GL2_PT_SLEEP_F_ABORT`) restores `SCTLR_EL1.C = 1` if
    `DISABLE_DCACHE` had cleared it, clears `start_req_valid = 0`, enforces
    the lower-half disabled state (`VTTBR = 0`, `EPD0 = 1`, 16 KiB baseline
    `TG0`/`T0SZ`, `TTBR0 = 0`, `pinned_user_root_granule = 16K`), transitions
    `PARKED_SLEEP -> REARMED`, re-sets `cpu_id` in `armed_cpu_mask`, and
    cleans per-CPU state to PoC. The caller must install a user root via
    `SWITCH_USER_ROOT` before re-enabling lower-half walks.

### `0x0117` — `GL2_PT_OP_DART_GEN3_TLBI` / `0x0118` — `GL2_PT_OP_DART_GEN3_TLBI_BATCH` *(Specified, Not Yet Built)*
* **Status:** Reserved opcode numbers (`GL2_PT_OP_DEV_TLBI` / `GL2_PT_OP_DEV_TLBI_BATCH`);
  return `GL2_PT_ERR_NOSYS (-38)` in v1.3.
* **Specification (DART Gen3 TLB flush):**
  * **Why in GL2:** On DART Gen3 hardware, flushing a DART TLB requires clearing
    `HCR_EL2.TGE`, writing a 128-bit command pair `(lo, hi)` via `stp` to the
    DART's shared TLBI MMIO aperture, issuing `dsb ish; tlbi vale1os, xzr; dsb osh`,
    and restoring `HCR_EL2`. Because EL2 writes to `HCR_EL2` trap under GXF
    while GL2 writes to `HCR_EL2` succeed (probe run 2), this sequence lives in
    the monitor as a single validated call.
  * **Arguments (`0x0117` single):** `x1 = dart_id` (registered from boot DT;
    maps in monitor-private state to the DART's fixed TLBI aperture PA, stream
    count, and firmware-locked L1 range), `x2 = op | (sid << 16)` (`op = 1`
    `OP_SID` or `op = 3` `OP_RANGE`; `OP_ALL` forbidden on firmware-shared
    locked DARTs), `x3 = start_iova` (16 KiB aligned, `< 2^42`), `x4 = end_iova`
    (`start <= end < 2^42`, 0 for `OP_SID`).
  * **Arguments (`0x0118` batch):** `x1 = req_pa` (array of `(dart_id, op, sid,
    start, end)` descriptors copied via `mon_ttbr0`, refusing `MONITOR` frames),
    `x2 = count` (bounded `1..MAX_BATCH`).
  * **Execution inside GL2:** Validates `dart_id`, admitted `sid < num_streams`,
    and (for locked/firmware-shared DARTs) that `[start, end]` does not overlap
    firmware-owned L1 slots; acquires a monitor-private Gen3 TLBI spinlock
    (replacing the kernel spinlock across DARTs sharing the aperture); clears
    `HCR_EL2.TGE` (`isb`); executes `stp lo, hi, [dart_tlbi_va]`, `dsb ish`,
    `tlbi vale1os, xzr`, `dsb osh` for every entry; restores `HCR_EL2 = host_hcr_el2`
    + `isb`; releases the spinlock; returns `0`.

### `0x0119` — `GL2_PT_OP_SET_USER_PERM`
* **Arguments:** `x1 = sprr_perm_el0`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, calling CPU is armed (`-EPERM` before arming).
* **Semantics:** Enforces `(sprr_perm_el0 & 0x0000FF0F0000FFFF) == 0` (every
  kernel/monitor slot `0..3`, `8`, `10`, `11` must remain `EL0:---`) and slot
  `9` in `{0, 9}` (execute-only permitted only when `SPRR_PERM_EL1` slot 9 is
  `0`; `-EACCES` otherwise), allowing arbitrary EL0 permissions on user slots
  `4..7` and `12..15` (such as fast JIT RW/RX toggles). Writes `SPRR_PERM_EL0`
  + `isb`.

### `0x011A` — `GL2_PT_OP_WRITE_RANGE`
* **Arguments:**
  * `x1 = table_pa` (aligned to table granule: 16 KiB `PT`/`S2_PT`, 4 KiB
    `USER_4K_PT`, or 64 KiB `USER_64K_PT`)
  * `x2 = start_idx | (count << 32)` (`1 <= count <= GL2_PT_MAX_RANGE = 512`,
    `start_idx + count <= max_entries`)
  * `x3 = arg0`, `x4 = arg1` (mode-specific below)
  * `x5 = expected_level[1:0] | (mode[7:0] << 8)`
* **Returns:**
  * On success: `x0 = 0`, `x1 = accum_bits | (modified_valid_leaves << 32)`
    where `accum_bits` is the bitwise OR across all modified valid leaves of:
    `GL2_PT_RANGE_ACC_AF` (`bit[0]`, old `AF`), `GL2_PT_RANGE_ACC_DIRTY`
    (`bit[1]`, Stage-1 `!AP_RO` or Stage-2 `S2AP_WRITE`), and
    `GL2_PT_RANGE_ACC_DBM` (`bit[2]`, old `DBM`).
  * On failure: `x0 = -err`, `x1 = failing relative index (0..count-1)`; the
    table is **completely unchanged** (all-or-nothing via two-phase acquire
    under `PT_LOCK`, using zero caller buffer copies and zero scratch memory).
* **Modes (`x5[15:8]`):**
  * `GL2_PT_RANGE_SET` (`0`): `arg0 = first_pte`, `arg1 = pa_stride` (OA-aligned
    stride, checked against 48-bit OA overflow). Writes `first_pte + i * pa_stride`
    to `tbl[start_idx + i]`.
  * `GL2_PT_RANGE_CLEAR` (`1`): `arg0 = 0`, `arg1 = 0`. Clears
    `tbl[start_idx .. start_idx + count - 1]` to `0`, releasing all old
    references and returning accumulated old `AF`/`DIRTY`/`DBM`.
  * `GL2_PT_RANGE_CHPROT` (`2`, covers both write-protect and general protection
    changes): `arg0 = clear_mask`, `arg1 = set_mask` (neither may touch `VALID`,
    `TYPE`, or OA bits `[49:12]`). Skips invalid slots, rejects table
    descriptors (`-EINVAL`), updates every valid leaf to
    `(old_pte & ~clear_mask) | set_mask` after full validation, and returns
    accumulated old `AF`/`DIRTY`/`DBM`.
* **Execution-time bound and splitting (2048-entry table analysis):**
  * GL2 executes with interrupts masked (`DAIF = 0xf`) and holds per-frame
    `PT_LOCK`, so calls are **not preemptible** and must be bounded by splitting
    in the caller.
  * Each L3 leaf entry performs ~1 atomic CAS in Phase 1 + 1 atomic exchange +
    1 atomic CAS in Phase 2 (~30–50 ns on L1/L2-hit frame table, ~100–150 ns on
    DRAM miss). An unsplit full 16 KiB L3 table (2048 entries) would take
    ~100–300 µs non-preemptibly. Capping `GL2_PT_MAX_RANGE = 512` (1 full 4 KiB
    table per call; 4 calls for a full 16 KiB table) bounds worst-case L3
    non-preemptible time to **~25–75 µs** per call, letting the kernel take
    interrupts between chunks.
  * For L2 block entries, each 4 KiB L2 block touches 128 frames and each
    16 KiB L2 block touches 2048 frames, so block range calls are capped at
    `GL2_PT_MAX_RANGE_BLOCK_4K = 16` (at most 2048 frames) for 4 KiB L2 blocks
    and `1` entry for 16 KiB / 64 KiB / Stage-2 L2 blocks.

### `0x011B` — `GL2_PT_OP_AT_EXEC`
* **Arguments:** `x1 = req_pa` (8-byte aligned PA of 64-byte `struct gl2_pt_at_req`
  in RAM), `x2 = flags` (`0`), `x3..x5 = 0`
* **Returns:** `x0 = 0`, `x1 = PAR_EL1` (or `PAR_EL1.F = 1` on translation fault);
  negative `GL2_PT_ERR_*` and `x1 = 1` on validation failure.
* **Preconditions:** `active`, `host_baseline_captured`, calling CPU armed.
* **Semantics:** Copies `struct gl2_pt_at_req` via `mon_ttbr0` (refusing
  `MONITOR` frames), validates `at_op` (`S1E1R/W/A/RP/WP`, `S1E0R/W`),
  validates `hcr_el2` (`E2H=1, TGE=0, VM=1`; permits `TIDCP=0` and `NV|NV1`
  exclusively inside `AT_EXEC` for KVM's vEL2 AT fast path), optionally pins
  and switches `VTCR_EL2`/`VTTBR_EL2` (`GL2_PT_AT_F_SWITCH_S2`; else requires
  `active_s2_root_pa != 0`), switches `HCR_EL2` (and `PSTATE.PAN` for
  `S1E1RP`/`S1E1WP`), executes the single `AT` instruction, reads `PAR_EL1`,
  and unconditionally restores `host_hcr_el2` (and previous `VTCR`/`VTTBR`
  and `PAN`) before returning.

### `0x011E` — `GL2_PT_OP_SET_PANIC_ENTRY`
* **Arguments:** `x1 = entry_va` (4-byte-aligned upper-half kernel VA, or `0` to
  clear before any CPU is armed), `x2 = panic_arg` (opaque value delivered in
  `x1` on panic redirect; must be `0` when `entry_va == 0`), `x3..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active` (`-EIO` before `SET_LAYOUT`/`ADOPT`). Clearing
  (`entry_va == 0`) is rejected with `-EACCES` once any CPU has been armed.
* **Semantics:** Registers the kernel panic entry point invoked by the GL2 abort
  stub when a fault occurs without an intact `GL2_FRAME_LIVE` entry frame (such
  as a `GXF_ABORT_EL1` fault from normal EL2 or EL0, a prologue/epilogue fault,
  or a corrupted GL2 stack pointer).
  * In `FULL` mode, walks `kernel_root_pa` to verify `entry_va` maps to a
    `GL2_PT_FRAME_KERNEL_EXEC` frame (`k_exec == 1 && !writable`, `-EACCES`
    otherwise). In `REGS` mode, enforces 4-byte alignment and canonical
    upper-half VA (`(entry_va >> 48) == 0xFFFF`, `-EINVAL` otherwise).
  * **Entry contract when redirected:** entered via `gexit` in normal `EL2h`
    (`ASPSR_GL1 = 0`, `SPSR_GL1 = 0x3c9`, `DAIF` masked), `x0` = RO_VIEW virtual
    address of `const struct gl2_pt_crash_record`, `x1 = panic_arg`, `x2..x18 = 0`,
    and `SP` = `SP_EL2` (the kernel's EL2 stack pointer). Note that if the fault
    originated in EL0 (`(crash->spsr_gl1 & 0xF) == 0`), `SP_EL0` holds the user
    stack pointer rather than the kernel's `current` task pointer, so a Linux
    panic stub must account for that before calling helpers that read `current`.

### `0x011F` — `GL2_PT_OP_PATCH_EXEC` *(ABI v1.11)*
* **Arguments:**
  * `x1 = target_va`: upper-half kernel VA (`(target_va >> 48) == 0xFFFF`),
    4-byte aligned (8-byte aligned when `GL2_PT_PATCH_F_LITERAL64` is set).
  * `x2 = insn_or_buf_pa`:
    * `flags == 0` (single-word form): 32-bit little-endian A64 instruction in
      `x2[31:0]` (`x2[63:32]` must be `0`).
    * `GL2_PT_PATCH_F_RANGE`: 4-byte-aligned physical address in managed RAM
      holding `word_count` little-endian `uint32_t` instruction words.
    * `GL2_PT_PATCH_F_FILL`: 32-bit little-endian A64 fill word in `x2[31:0]`
      (`x2[63:32]` must be `0`).
    * `GL2_PT_PATCH_F_LITERAL64`: full 64-bit little-endian literal value.
  * `x3 = word_count`: number of 32-bit words to write (`1` for single-word
    form, `2` for `LITERAL64`, `1..GL2_PT_MAX_PATCH_WORDS` (`64`, 256 bytes)
    for `RANGE` and `FILL`).
  * `x4 = flags`: `0` or exactly one of `GL2_PT_PATCH_F_RANGE` (`BIT(0)`),
    `GL2_PT_PATCH_F_FILL` (`BIT(1)`), or `GL2_PT_PATCH_F_LITERAL64` (`BIT(2)`).
  * `x5 = 0`.
* **Returns:**
  * On success: `x0 = 0`, `x1 = 0`.
  * On failure: `x0 = negative GL2_PT_ERR_*`, `x1 = failing word index`
    (`0..word_count-1` on scanner rejection; `0` otherwise); target memory is
    **completely unchanged** (all words are validated before any byte is written).
* **Distinguishable refusal codes:**
  * `GL2_PT_ERR_OPNOTSUPP (-95)`: monitor is in `REGS` mode.
  * `GL2_PT_ERR_IO (-5)`: monitor not initialized or not yet active (`!active`).
  * `GL2_PT_ERR_INVAL (-22)` (**bad range / arguments**): non-zero `x5`,
    unknown or mutually conflicting `flags`, `word_count == 0` or
    `word_count > GL2_PT_MAX_PATCH_WORDS` (or `!= 1` for single-word, `!= 2`
    for `LITERAL64`), misaligned `target_va` (or non-8-byte-aligned for
    `LITERAL64`), non-upper-half `target_va`, non-zero `x2[63:32]` for
    single-word/`FILL`, misaligned `buf_pa` for `RANGE`, or target range
    crosses a 16 KiB frame boundary
    (`(target_va & 0x3FFF) + word_count * 4 > 0x4000`; callers split multi-page
    copies at 16 KiB boundaries).
  * `GL2_PT_ERR_FAULT (-14)`: `target_va` is unmapped in `kernel_root_pa` or
    maps outside managed RAM, or `RANGE` `buf_pa` range lies outside managed RAM.
  * `GL2_PT_ERR_PERM (-1)` (**bad frame type / non-executable target**):
    `target_va` does not map a `GL2_PT_FRAME_KERNEL_EXEC` frame with
    `k_exec == 1 && !writable`, or `RANGE` `buf_pa` overlaps a
    `GL2_PT_FRAME_MONITOR` frame (also returned if VHE `HCR_EL2.E2H == 0`).
  * `GL2_PT_ERR_ACCES (-13)` (**forbidden instruction**): the built-in
    instruction scanner rejected word `x1` (`0..word_count-1`).
* **Semantics and concurrency:**
  1. Validates arguments, copies `RANGE` words into a monitor-private stack
     buffer via `mon_ttbr0` (refusing `MONITOR` frames so a concurrent EL2
     writer cannot TOCTOU the buffer after scanning), and runs the exact same
     forbidden-instruction scanner as `APPROVE_EXEC` / `ADOPT` over every
     32-bit word before touching target memory.
  2. Walks `pt->kernel_root_pa` to resolve `target_va` (L3 page or 32 MiB L2
     block) to physical address `target_pa`, verifying `k_exec == 1 && !writable`.
  3. Acquires `GL2_FR_TYPE_LOCK` on `target_pfn` (recorded in `cpu->held_pfns`
     for abort unwind), re-verifies `type == GL2_PT_FRAME_KERNEL_EXEC` and
     `x_map_cnt > 0` (serializing against concurrent `RETYPE(KERNEL_EXEC -> ORDINARY)`
     and concurrent `PATCH_EXEC` calls on the same frame).
  4. Writes through the monitor's own writable view (`mon_ttbr0`): single-copy
     atomic 32-bit release stores (`stlr wN`) for instruction words, or a
     single-copy atomic 64-bit release store (`stlr xN`) for `LITERAL64` so
     concurrent readers of a trampoline pointer never observe a torn 64-bit
     value.
  5. Performs cache maintenance to Point of Unification across the Inner
     Shareable domain (`dc cvau` on each cache line of the `mon_ttbr0` write
     address, `dsb ish`, `ic ialluis`, `dsb ish`, `isb`) and releases
     `TYPE_LOCK`.
  6. **Max-range justification (`GL2_PT_MAX_PATCH_WORDS = 64`, 256 bytes):**
     Covers single-word static-branch/kprobe/ftrace updates inline, 64-bit
     trampoline literals inline, and every arm64 alternative sequence in a
     single call while keeping monitor stack usage (256 B) and non-preemptible
     GL2 latency (~1–2 µs) tightly bounded; larger JIT copies (`aarch64_insn_copy`
     / `aarch64_insn_set`) chunk at 256 bytes and split at 16 KiB page
     boundaries.
  7. **Multi-CPU execution safety:** Single-word patches of ARMv8 concurrently
     modifiable instructions (`B`, `BL`, `BRK`, `NOP`, `ISB`, `SVC`, `HVC`,
     `SMC`) are single-copy atomic; for multi-word patches (`apply_alternatives_all()`,
     `aarch64_insn_patch_text()`, kprobes) the kernel retains its existing
     `stop_machine()` / BRK-trap quiescence protocols while the monitor
     handles the privileged write and I-cache broadcast.
     *Concurrent-modification residual:* because A64 instructions are fixed
     32-bit aligned words and every replacement word is scanned before it is
     written with an atomic 32-bit store (or 64-bit store for `LITERAL64`),
     even if another CPU executes concurrently across an unquiesced multi-word
     patch without stopping, every intermediate instruction state observable
     in memory consists solely of previously approved words and newly scanned
     words — no forbidden instruction encoding can be transiently synthesized;
     no extra cross-CPU barrier is added in the monitor.
  8. **Literal / data patching inside executable pages (`aarch64_insn_write_literal_u64`):**
     Literals inside `KERNEL_EXEC` pages (e.g. ftrace, static-call, and BPF PLT
     64-bit function pointers) are **not** exempted from scanning:
     `GL2_PT_PATCH_F_LITERAL64` splits the 64-bit value into its two 32-bit
     little-endian halves, scans both through the forbidden-instruction scanner
     (refusing with `-EACCES` and `x1 = 0` or `1` if either 32-bit half matches
     a `FORBID` rule; canonical upper-half kernel addresses have `0xFFFF....`
     in the high half and never match `0xD5......`), and writes the 8 bytes
     atomically. Any data value that must hold arbitrary uncontrolled bit
     patterns belongs in a non-executable `ORDINARY` RO frame rather than in a
     `KERNEL_EXEC` frame.

### `0x0150` — `GL2_PT_OP_SET_GUEST_VBAR` *(ABI v1.13, `GL2_PT_FEAT_GUEST_VBAR`)*
* **Arguments:** `x1 = vbar_va`, `x2 = slot` (`0..GL2_PT_MAX_GUEST_VBAR_SLOTS - 1`,
  i.e. `0..3`), `x3 = flags` (`0`), `x4..x5 = 0`
* **Returns:** `x0 = 0, x1 = 0` on success, or negative `GL2_PT_ERR_*`:
  * `GL2_PT_ERR_IO (-5)`: monitor not initialized or not yet active (`ADOPT` in
    `FULL` mode or `SET_LAYOUT` in `REGS` mode has not completed).
  * `GL2_PT_ERR_PERM (-1)`: caller not in VHE (`HCR_EL2.E2H == 0`).
  * `GL2_PT_ERR_INVAL (-22)`: `slot >= 4`, `flags != 0`, `x4 != 0`, `x5 != 0`,
    or `vbar_va` is zero, not 2 KiB-aligned (`(vbar_va & 0x7FF) != 0`), or not
    a canonical upper-half VA (`(vbar_va >> 48) != 0xFFFF`).
  * `GL2_PT_ERR_ACCES (-13)`: any CPU is already armed (`armed_cpu_mask != 0`),
    or (in `FULL` mode) `vbar_va` does not translate through `kernel_root_pa`
    to a non-writable, kernel-executable `GL2_PT_FRAME_KERNEL_EXEC` frame.
  * `GL2_PT_ERR_BUSY (-16)`: `slot` was already registered (write-once).
* **Security rationale & lifecycle:** Direct `msr vbar_el1, xN` is forbidden by
  the instruction scanner (`GL2_IR_VBAR_EL1`), so KVM VHE cannot switch
  `VBAR_EL1` between the host kernel vectors and `__kvm_hyp_vector` directly in
  `FULL` mode. Registering up to 4 guest vector bases (`__kvm_hyp_vector` in
  slot 0, plus optional hardened-vector slots in 1..3) strictly between `ADOPT`
  and `ARM_CPU(0)` — and pinning each frame in `KERNEL_EXEC` (`ref_cnt += 1`,
  preventing demotion to `ORDINARY`) — eliminates any free-standing `SET_VBAR`
  gadget while adding **zero extra `genter`/`gexit` calls** to the KVM world
  switch: `ENTER_GUEST_CTX` atomically installs `VBAR_EL1 = guest_vbar_el1[slot]`
  alongside `HCR_EL2` (`TGE=0`), and `LEAVE_GUEST_CTX` / `SET_HCR(host)` /
  abort recovery unconditionally restore the CPU's validated `host_vbar_el1`.

### `0x0151` — `GL2_PT_OP_PRE_ADOPT_WRITE` *(ABI v1.17, `GL2_PT_FEAT_PRE_ADOPT_WRITE`)*
* **Arguments:** `x1 = tbl_pa` (16 KiB-aligned page in managed RAM), `x2 = idx`
  (`0..2047`), `x3 = pte` (stored as given), `x4..x5 = 0`
* **Returns:** `x0 = 0, x1 = 0` on success, or negative `GL2_PT_ERR_*`:
  * `GL2_PT_ERR_IO (-5)`: monitor state not initialized.
  * `GL2_PT_ERR_BUSY (-16)`: the monitor is active (`ADOPT` has succeeded).
  * `GL2_PT_ERR_OPNOTSUPP (-95)`: `REGS` mode.
  * `GL2_PT_ERR_NOSYS (-38)`: frame table not reserved.
  * `GL2_PT_ERR_INVAL (-22)`: `tbl_pa` not page-aligned, `idx >= 2048`,
    `x4 != 0` or `x5 != 0`.
  * `GL2_PT_ERR_FAULT (-14)`: `tbl_pa` outside managed RAM.
  * `GL2_PT_ERR_ACCES (-13)`: `tbl_pa` is inside the monitor carveout, the
    frame table or the monitor's own translation tables, or the frame is not
    `GL2_PT_FRAME_ORDINARY`.
* **Purpose:** before `ADOPT`, the kernel makes every kernel-space mapping of
  its page tables read-only and holds `GXF_CONFIG_EL1.EN`, which stops it from
  writing its own translation registers. If `ADOPT` then refuses, the kernel
  has no writable mapping of any table left and cannot switch to another root
  to make one. This call stores one entry through the monitor's mapping of
  RAM, which is enough for the kernel to restore one writable table mapping
  and undo the rest itself. The kernel does its own TLB invalidation.
* **Security rationale:** the call grants nothing. Until `ADOPT` succeeds no
  rule is enforced and the kernel owns its page tables; the call is refused
  from the moment the monitor is active, takes the same lock as `ADOPT`, and
  never touches memory the monitor owns. A refused `ADOPT` returns every frame
  it typed to its earlier type, so the call works after a refusal.

### `0x0120..0x014F` — Device DMA Mediation Opcodes & Frame Types (DART/SART Active in v1.14; NVMMU Active in v1.15; GPU UAT Active in v1.16)
* **Frame types (4-bit `type` field in the existing 8-byte frame record; leaf validator treats them as kernel-RO / non-executable):**
  * `GL2_PT_FRAME_DART_PT` (`7`): Apple DART IOMMU page-table page (active).
  * `GL2_PT_FRAME_GPU_UAT_PT` (`8`): Apple GPU UAT page-table (`level` 0=L3 leaf, 1=L2 branch, 2=L1 root) and permanently pinned reserved TTBAT / firmware table pages (`GL2_FR_UAT_RESERVED`; active in v1.16).
  * `GL2_PT_FRAME_NVMMU_TCB` (`9`): ANS2 NVMe NVMMU queue-table (TCB) or kernel-RO shadow PRP list page (`role`: `GL2_PT_NVMMU_ROLE_TCB = 0`, `GL2_PT_NVMMU_ROLE_PRP = 1`; active in v1.15).
* **Opcode blocks:**
  * `0x0120..0x0124`: Apple DART IOMMU claim, mediated MMIO write, and validated single/CAS/range PTE updates (active in v1.14; `0x0125..0x012F` reserved).
  * `0x0130..0x0134`: GPU UAT mediation (`GL2_PT_FEAT_DMA_GPU_UAT`, `GL2_PT_CAP_MAX_DMA_UAT = 33`, active in v1.16; `0x0135..0x013F` reserved):
    * `0x0130 GPU_UAT_REGISTER(pa_base, size, role, flags)`: pure claim of a bootloader-reserved GPU UAT address range (`GL2_PT_UAT_ROLE_TTBAT = 0`, `FW_ROOT = 1`, `RES_TABLE = 2`) that was already typed `GL2_PT_FRAME_GPU_UAT_PT` and strictly scanned during `ADOPT`. The loader collects enabled `apple,agx-*` `memory-region` entries (`ttbs`, `pagetables`, `l2-pagetables`/`shared-l2`/`pagetables-l2` as reserved tables; all remaining enabled RAM `memory-region` entries as never-protectable GPU firmware memory, `GL2_PT_MAX_DMA_UAT_FW_MEM = 16`, refused on every retype to a page-table, DMA-table, or executable type and on freezing), fixed OAS width (`apple,uat-oas`; if absent, the loader does not guess and marks GPU UAT unmediated with `GL2_DMA_INV_REASON_UNMED_MISSING_OAS = 12`, causing `GPU_UAT_REGISTER` to return `-EOPNOTSUPP`), optional secondary L1 root byte offset (`apple,uat-secondary-root-offset`, 16 KiB-aligned inside `pagetables`), and allowed GPU MMIO address ranges (`reg`, `apple,fw-mmio-ranges`, and matching `apple,asc-mmio`, up to `GL2_PT_MAX_DMA_UAT_MMIO = 64` merged ranges; any unaligned entry or entry overlapping RAM, monitor memory, or an inventoried IOMMU register range is refused loudly at seal time) into the sealed boot inventory before `ADOPT`. Refuses un-adopted ranges (`-EACCES`) and any caller-supplied OAS width (`flags[15:8]`) or secondary-root index (`flags[23:16]`) that differs from the sealed inventory (`-EINVAL`). The kernel must downgrade any linear-map aliases of ordinary-RAM UAT ranges to RO before `ADOPT` (otherwise `ADOPT` fails closed).
    * `0x0131 GPU_UAT_SET_TTB(ttbat_pa, slot, ttb0, ttb1, flags)`: validates TTBR valid bit, alignment, zero high bits `[47:oas]`, ASID tag, and L1-root `GPU_UAT_PT` ownership, pins root `aux_cnt`, updates TTBAT atomically with optional PoC clean, and quarantines replaced/cleared roots until outer-shareable GPU TLBI (unpinning strictly from monitor-private `ttbat_pins`, never from reading the TTBAT page).
    * `0x0132 GPU_UAT_WRITE_ENTRY(table_pa, idx, pte, level|flags) -> x1=queued`: enforces strict level hierarchy (`L1->L2`, `L2->L3`), rejects non-zero high bits `[51:oas]`, refuses level-0 writes on reserved pages and refuses linking a reserved child from a non-reserved parent. On reserved L1/L2 pages, keeps a monitor-private record of each entry it wrote (reserved page, index, and the child frame that entry holds a reference on; up to `GL2_PT_UAT_MAX_OWNED_SLOTS = 1024` entries, `-EOVERFLOW` beyond). The old child of such an entry is always taken from that record and never from the table word, which GPU firmware can rewrite; clearing or replacing an entry the monitor did not write releases nothing. On non-reserved L3 pages, pins `ORDINARY` RAM leaf targets (or explicitly flagged MMIO strictly contained in the sealed DT GPU MMIO allowlist and disjoint from RAM, monitor memory, and all inventoried DMA MMIO ranges). Quarantines unlinked frames until TLBI and returns `x1 = 1` when a pin was queued (`0` on pure install or unpinned replacement).
    * `0x0133 GPU_UAT_WRITE_RANGE(table_pa, idx|cnt<<16|flags<<32, arg2, arg3)`: batched L3 leaf `SET` (rejecting high bits `[51:oas]`, contiguous or single-page repeat with mid-range rollback), `CLEAR`, and `REPROT` (strictly limited to `UAT_PROT_BITS`) on non-reserved L3 tables only (refused on reserved pages).
    * `0x0134 GPU_UAT_TLBI(op, arg1, 0)`: executes outer-shareable GPU TLBI (`TLBI_ALL` / `TLBI_ASID` via `tlbi vmalle1os` / `aside1os`) and drains quarantined pins, or (`TLBI_INVAL_RESERVED`) cleans+invalidates registered RO reserved tables via `mon_ttbr0` (`dc civac`), runs the bounded deduplicated `L1 -> L2 -> L3` scan over firmware-reserved tables only (never descending into kernel-made children, requiring each kernel-made child to be the exact frame the monitor recorded for that entry, `<= 256` pages / `524,288` entries worst case). Firmware-reserved L3 leaves are never reference-counted; a leaf is accepted only if it targets (i) a declared never-protectable GPU firmware memory region (ordinary, unfrozen), (ii) the sealed MMIO allowlist, or (iii) a same-GPU sealed reserved-table frame (`FW_ROOT`, `RES_TABLE`, or `TTBAT`) currently typed `GL2_PT_FRAME_GPU_UAT_PT`, marked reserved, and not frozen (firmware self-map), and only when the leaf denies GPU-side (shader) write: AP 0 with UXN set, or AP 2 with UXN != PXN, is refused. Reserved page levels are latched only while unlinked (`ref_cnt == 0`, `aux_cnt <= 1`, `valid_cnt == 0`, and not a root). On any scan refusal, Pass 1 continues in diagnostic-only mode without following invalid children or running Pass 2 level latching, records the first failure in the 48-byte `struct gl2_pt_uat_scan_diag` at `GL2_PT_DIAG_UAT_SCAN_OFF` (`10880`) plus up to 8 distinct failures and per-reason counts in the 336-byte `struct gl2_pt_uat_scan_log` at `GL2_PT_DIAG_UAT_SCAN_LOG_OFF` (`10928`), and returns `-EACCES`.
  * `0x0140..0x0142`: ANS2 SART claim, mediated MMIO write, and `DMA_CHECK_PA` (active in v1.14).
  * `0x0143..0x0147`: ANS2 NVMMU mediation (`GL2_PT_FEAT_DMA_NVMMU`, `GL2_PT_CAP_MAX_DMA_NVMMU = 32`, `GL2_DMA_INV_KIND_NVMMU = 3`, active in v1.15; `0x0148..0x014F` reserved):
    * `0x0143 NVMMU_REGISTER_MMIO(pa_base, size=16K, flags, ctrl_status_pa)`: claim-only after `ADOPT` against the loader-built sealed NVMMU inventory (the 16 KiB register page at `+0x28000` of the controller's `nvmmu` or `nvme` address range). Rejects pre-existing writable Stage-1 or any Stage-2 aliases; downgrades future Stage-1 mappings to RO. Maps optional `ctrl_status_pa` (validated against the loader-recorded `nvme` base page when non-zero) read-only (SPRR slot 11) in `mon_ttbr0` so `RESET_CTRL(FORCE_STOPPED)` can verify hardware `CC.EN == 0 && CSTS.RDY == 0`. Returns `-EOPNOTSUPP` if the loader marked the controller unmediated (e.g. `apple,t8015-nvme-ans2` or undersized/unaligned address range).
    * `0x0144 NVMMU_CONFIG_QUEUE(pa_base, qid|(num_tcbs<<8)|(flags<<16), tcb_pa, 0)`: pins `GL2_PT_FRAME_NVMMU_TCB` (`ROLE_TCB`) base pages exclusively (`aux_cnt == 0` required; no sharing across queues or controllers), programs `NUM_TCBS`, `ASQ/IOSQ_TCB_BASE` (with optional `WRITEQ_32` split), and optional `SECURE_LSQ_CTRL`.
    * `0x0145 NVMMU_SET_TCB(pa_base, qid|(tag<<8)|(nprps<<16), req_pa, shadow_prp_pa)`: snapshots the 128-byte `struct gl2_pt_nvmmu_tcb_req` once into GL2 stack (zero TOCTOU), enforces tight lower and upper transfer-length bounds against `nprps` and `(prp1 & 0xFFF)` (`span = ((length + 1) * 4096) + (prp1 & 0xFFF)`: `<= 4096` for `nprps == 1`, `(4096, 8192]` for `nprps == 2`, `((nprps - 1) * 4096, nprps * 4096]` for `nprps >= 3`), pins `prp1` and all `prp2` / PRP-list target pages in `GL2_PT_FRAME_ORDINARY` (deduplicating adjacent 16 KiB PFNs), records `prp1`/`prp2` in monitor-private per-slot state (unpinning strictly from that record, never from the TCB page), copies and chains multi-page PRP lists (`nprps >= 3`, up to 2,046 entries) into a kernel-RO `ROLE_PRP` shadow page with full mid-list rollback on error, writes the validated TCB, and performs PoC cache maintenance only when the controller is not `dma-coherent` in DT.
    * `0x0146 NVMMU_INVAL_TCB(pa_base, qid|(tag<<8), 0, 0) -> val = TCB_STAT`: writes `TCB_INVAL`, reads `TCB_STAT`; only unpins data frames and scrubs the TCB (including AES key material) and shadow PRP list when `TCB_STAT == 0`.
    * `0x0147 NVMMU_RESET_CTRL(pa_base, flags, 0, 0)`: invalidates active tags (or releases all pins after hardware-verifying `CC.EN == 0 && CSTS.RDY == 0` when `GL2_PT_NVMMU_RESET_F_STOPPED` is set) and zeroes both TCB tables.
* **Loader-built sealed inventory & DART/SART boundary:** Stage 2 walks the final kernel device tree at monitor install time and seals the `reg[0]` MMIO address range of each matching DART and SART node before handing control to the kernel (including `disabled` nodes). Any DART/SART node with an untranslatable `reg[0]` fails the inventory closed, and any mediated DART with a malformed, non-`apple,t8103-pmgr-pwrstate`/`apple,pmgr-pwrstate`, or untranslatable `power-domains` entry fails the inventory closed (using the same `gl2_dt_read_pmgr_psreg()` address helper as the loader probe). Only `reg[0]` is inventoried: companion register address ranges (such as an ISP DART's `dapf` filter address range, `gapf`, or `ps-wr-dis`) and any hardware DART/SART bank absent from the handoff device tree are outside the inventory. Outside the USB fabric case below, Stage 2 checks each candidate mediated DART's `power-domains` (if any), including their ancestor `power-domains` chains: if any domain reports `PMGR_PS_ACTUAL != PMGR_PS_ACTIVE` (`0xf`) — including `PMGR_PS_CLKGATE` (`0x4`), where the power rail stays on and registers remain retained, as well as `PMGR_PS_PWRGATE` (`0x0`) — Stage 2 temporarily powers the domain on via `pmgr_psreg_power_enable_saved()` (parents first, skipping words already `TARGET=ACTUAL=ACTIVE`), probes the lock word and live per-stream TCR/TTBR state, quiesces (`TCR=0`, `TTBR=0`, TLB/CTC flushed) if unlocked and non-inherited, and restores the prior target mode and `PMGR_AUTO_ENABLE` via `pmgr_restore_modes()`. Because `PMGR_PS_CLKGATE` (`0x4`) retains register state (and sibling/auto-PM domains can likewise remain rail-powered while reporting non-active), powering on and probing/quiescing non-active DARTs at install time is required for **safety**, not only coverage. Firmware-owned (`apple,firmware-owned`), consumer-switched (`apple,consumer-switched`), protected (`pmgr_protected_device()`), and non-active `apple,inherited-on` domains (or ancestors) are never transitioned. An enabled USB DART with a single driver-owned power domain under a firmware-owned ancestor may use the deferred USB path described below. Otherwise the protected chain yields `UNMEDIATED` (`power-fail`). Guarded MMIO faults or stuck quiesces become `UNMEDIATED` (`fault`); locked DARTs become `UNMEDIATED` (`hw-locked`). A `disabled` DART node with no (or empty) `power-domains` property is never probed and becomes `UNMEDIATED` (`power-fail`), because Stage 2 has neither evidence the block is clocked nor a PMGR domain to inspect or enable. During a guarded probe with `exc_guard_serr_limit > 0` (leaving all other guard users unchanged), `exc_serr()` clears `SYS_IMP_APL_L2C_ERR_STS` (write-1-to-clear) when `apple_sysregs_unlocked` is true and counts consecutive SErrors taken at the same return address (`ELR`) up to `GL2_PT_PROBE_SERR_LIMIT` (`2`; a different `ELR` resets the count). If the same-`ELR` SError repeats to the limit, `exc_serr()` sets `SPSR.A` on return, Stage 2 abandons remaining probes, marks the entry `UNMEDIATED` (`fault`), records `/chosen/aurora,gl2-ptmon-error = "dma-serror"`, closes and drains the guard, and reads architectural `ISR_EL1`. If `ISR_EL1.A` (bit 8) is clear, no SError remains pending: Stage 2 restores `DAIF.A` to its pre-guard state (clearing it if SError was unmasked on entry) and falls back to the fTPM-only monitor while measuring `aura:gl2-ptmon-fallback:dma-serror` in PCR 0. If `ISR_EL1.A` is set, Stage 2 leaves `DAIF.A` masked and refuses to hand off: on a trial boot (`aura_trial_enabled()`) it calls `flush_and_reboot()` to return immediately to the configured image, and on a plain boot it activates the framebuffer and enters `proxy_fallback()` (or `flush_and_reboot()` when unrequested proxy is disallowed). Active USB DARTs at install time are deferred (`GL2_DMA_INV_S_DEFER_USB | GL2_DMA_INV_S_UNMEDIATED`) and remain unmediated through U-Boot; `gl2_ptmon_note_usb_retained()` only records `GL2_DMA_PROBE_F_USB_RETAINED` if `usb_iodev_shutdown()` left a controller retaining DMA buffers. At `ADOPT` (after UEFI `ExitBootServices`), `gl2_pt_dma_adopt_finalize_ex()` quiesces (`TCR=0`, `TTBR=0`, TLB/CTC flushed; security rests on `TCR=0` blocking DMA) and promotes each deferred USB DART to mediated (verifying no pre-existing writable page-table alias exists), syncing both `RO_VIEW` inventory and `leaf_mmio` views. Any failure on a deferred USB DART (retained DMA, no recorded power domain `pd_count == 0`, `CLKGATE`/transitional or unsafe mixed PD, locked, stuck `TCR`/`TTBR`, flush timeout, or pre-existing writable alias) leaves the entry `UNMEDIATED` with a reason code and never fails `ADOPT`. For the USB fabric case below, this decision covers the controller's other fabric banks as well. The monitor has no per-access fault recovery at `ADOPT` and relies on the PMGR power-state check before touching a deferred USB IOMMU. Only the USB fabric case below repeats the check at claim and write time. Conditional leaf MMIO ranges owned solely by deferred USB DARTs are held in a staging table and merged into `leaf_mmio[]` only for entries promoted at `ADOPT`. Each entry, its reason code, its `probe_flags` decision bits (`did_power`, `deferred`, `adopt_ran`, `adopt_promoted`, `adopt_gated`, `usb_retained`, `adopt_saw_tcr`, `adopt_saw_ttbr`), its packed pre-probe PMGR `ACTUAL` min/max (`pre_ps`, `0x0F` when none), and `pd_count` are logged by Stage 2 and published read-only at `RO_VIEW + 0xC000`. The final merged `leaf_mmio[]` list is logged once at install and published read-only at `RO_VIEW + 0xD000` (discoverable via `GL2_PT_CAP_DMA_LEAF_RO_OFF = 30` and `GL2_PT_CAP_DMA_LEAF_RO_SIZE = 31`). On inventory failure (overflow, conflict, or untranslatable `reg[0]`), Stage 2 records `/chosen/aurora,gl2-ptmon-error = "dma-inventory-failed"` and boots without the monitor (on a latched DMA probe SError with `ISR_EL1.A` clear, it records `/chosen/aurora,gl2-ptmon-error = "dma-serror"`). From `ADOPT` onward, every non-unmediated inventoried address range is protected against Stage-1 writable (must use SPRR slot 11 `G:R, N:RO`) and Stage-2 mappings; all non-unmediated SART boot entries are snapshotted and pinned at `ADOPT` (refusing any entry that partially straddles tracked RAM); and `gl2_pt_dma_adopt_finalize()` inspects each non-unmediated, unclaimed, non-`RO_ONLY` DART's loader-recorded PMGR PS registers read-only (skipping `GL2_DMA_MMIO_S_RO_ONLY` entries without touching MMIO), skipping ordinary lists only when **all** recorded domains are `PWRGATE` (`0x0`), failing `ADOPT` on mixed `PWRGATE`/`ACTIVE` or non-active (`CLKGATE`/transitional) states, and quiescing active DARTs (failing `ADOPT` if locked or stuck) to cover the interval between Stage 2 install and `ADOPT` (including intermediate loaders such as U-Boot). `DART_REGISTER_MMIO` / `SART_REGISTER_MMIO` are strictly claim-only against that inventory (and return packed failure diagnostics in `x1`). A failed claim preserves any DART or SART pins installed at `ADOPT` only while the entry stays mediated (`GL2_DMA_MMIO_S_ADOPTED` set and not downgraded to `UNMEDIATED`). A DART already probed unlocked (`GL2_DMA_INV_S_PROBED`) that appears locked at claim returns `GL2_PT_ERR_ACCES (-13)` with reason `hw-locked-claim` (10) while keeping `UNMEDIATED` clear so its address range stays read-only to the kernel and Linux does not treat it as unmediated; only an unprobed DART outside the USB fabric case below downgrades to `UNMEDIATED` (`-EOPNOTSUPP`, releasing any `ADOPT`-installed pins). That downgrade makes the bank unmediated and allows direct kernel writes. On T8110 DARTs, `DART_WRITE_MMIO32` rejects reserved `TTBR` bits (bit 1), reads back the written `TTBR` masked to `[31:2] | VALID(0)` before retiring any previous root pin, and on mismatch returns `-EACCES` (releasing the new pin only if the readback equals the pre-write value; on any partial latch both pins are kept). On T8020/T6000 DARTs, the monitor assumes the `CONFIG` lock (`0x60` bit 15) cannot become latched after a successful claim because `WRITE_MMIO32` refuses `0x60` and the address range is mapped read-only (slot 11) from `ADOPT` onward; T8020 `TTBR` writes are therefore not read back after write. On `ADOPT` DMA finalize failure, `adopt_fail` records `GL2_PT_ADOPT_REASON_DMA` (9) with `fail_pa` set to the failing IOMMU base, `rule_id` set to `GL2_DMA_ADOPT_ERR_*`, and `fail_va` packing up to 8 PMGR `ACTUAL` nibbles (`[31:0]`) and `pd_count` (`[39:32]`). Non-RAM DART leaf PTEs are gated strictly on the sealed, DT-derived `leaf_mmio[]` allowlist (collected from `apple,asc-mmio` reserved-memory regions and `apple,dapf-ranges` belonging to mediated-DART devices, and from the `reg` address ranges of an enabled `apple,pmp` coprocessor node behind a mediated DART, whose firmware reaches the blocks it manages by DMA; merged to 16 KiB pages and excluding RAM, monitor carveouts, and mediated DMA MMIO — a coprocessor address range that overlaps one of those is left out rather than failing the inventory); `GL2_PT_DART_PTE_F_MMIO` is accepted on level-3 calls for ABI compatibility but never bypasses the allowlist. Because DART page tables can be populated before `TTBR` attach or shared across multiple DARTs, `leaf_mmio[]` is monitor-wide across mediated-DART DT address ranges rather than per-DART. On T8110 `TLB_CMD` (`0x80`), subject to the stricter USB checks below, the monitor reads each IOMMU's hardware version from `PARAMS3[15:0]` (offset `0x08`) at `ADOPT` and at claim (never from the caller; `0` and `0xFFFFFFFF` are treated as unknown, and once a non-zero version is recorded, a differing valid read at claim is refused with `-EACCES`, while `0`/`0xFFFFFFFF` retains the recorded version). Writes to `TLB_CMD` are gated on that version and any disallowed encoding returns `GL2_PT_ERR_ACCES (-13)`: when the version is **unknown**, only `0x0000` (`FLUSH_ALL`, drains all) and `0x0400` (`FLUSH_UNLOCK`, non-drain) are accepted; for **known versions `< 0x0202`**, `0x0000` (drains all), `0x0100..0x01FF` (`FLUSH_SID`, drains `sid`), `0x2000` (pre-V2 `STT | FLUSH_ALL` powerdown, non-drain), and `0x0400` (non-drain) are accepted; for **versions `>= 0x0202`**, `0x0000` (drains all), `0x8000` (`V2 | FLUSH_ALL`, drains all), `0x8100..0x81FF` (`V2 | FLUSH_SID`, drains `sid`), `0xA000` (`V2 | STT | FLUSH_ALL` powerdown, non-drain), and `0x0400` (non-drain) are accepted. Every allowed `TLB_CMD` encoding as well as `CTC_FLUSH` (`0x600`) is rejected with `-EAGAIN` while `BUSY` is set; `0x2000`, `0xA000`, and `0x0400` never release quarantined pins. Non-allowlisted DART tunable writes are permitted only when the value matches an exact RMW of a loader-captured `(offset, mask, value)` entry from that node's `apple,tunable` or `apple,resume-tunable` property (excluding translation, lock, TLB, TZ, and CTC registers).
* **USB behind a firmware-owned power domain:** For an enabled DWC3 DART with a
  firmware-owned ancestor, Stage 2 requires a complete tree of enabled PMGR
  domains (at most eight status words including repeated parents). The direct
  domain and one of its parents must be driver-owned. All other dependencies
  must be firmware-owned or always-on. Consumer-switched, inherited-on,
  externally clocked and explicitly auto-managed domains are ineligible.
  The sealed `pd_count` includes all dependencies in breadth-first order,
  starting with the direct domain. Private masks identify the firmware-owned
  and always-on words. Stage 2 and GL2 leave power transitions and Linux
  power policy alone.

  On the tested machine under Linux, the direct and common domains reported
  PWRGATE while idle, ACTIVE while the controller and its DARTs were in use,
  then PWRGATE again. The always-on domain stayed ACTIVE. The shared fabric
  used automatic gating throughout. One firmware-owned parent reported
  ACTUAL=PWRGATE even while Linux was using the powered child. Its status
  word cannot distinguish a working path from a powered-down one. Linux
  also treats power votes on firmware-owned domains as successful without
  changing their state.

  Stage 2 and GL2 therefore read the firmware-owned words for diagnostics
  at install and `ADOPT` only. Neither their ACTUAL nor their automatic
  gating bit affects the decision. On the other words, check ACTUAL
  (bits 7:4) and refuse reset, disable, busy, CLKGATE and intermediate
  states. The busy bit (bit 11) is the one Stage 2's own power code reads
  as a powered-down parent, so refusing it on the common domain also
  covers a fabric that reports itself off through its child. The always-on dependency must be ACTIVE. Register access requires
  both driver-owned domains ACTIVE. If the direct domain is at PWRGATE it
  has lost register state, so the common parent may be ACTIVE or PWRGATE.
  Both stages skip DART MMIO in that case.

  Linux must hold power throughout each operation. The monitor cannot
  interlock a PMGR read with a DART access. If a shared fabric really
  powers down under an ACTIVE child, the access could fault or silently
  return invalid data. There is no independent fabric liveness signal
  available to GL2, and a test read would itself be an unsafe access.

  The Stage 2 console log prints the full install words for each bank
  in dependency order. GL2 retains the corresponding `ADOPT` samples in
  private state. The inventory exposes only the install ACTUAL minimum
  and maximum, the word count and the handoff flags. GL2 has no console
  or inventory field for the full samples.

  At install, idle and gated banks carry `DEFER_USB | UNMEDIATED` with
  reason zero (pending handoff). Only a live translation gets `live-usb`.
  `PROBED` records a successful unlocked probe. A gated bank at `ADOPT`
  follows the existing gated promotion and alias scan, with
  `ADOPT_PROMOTED | ADOPT_GATED` on success. Retained DMA still prevents
  promotion. The fabric banks of a DWC3 controller must share a Linux
  IOMMU domain. A failed install or handoff check on either bank leaves
  both unmediated, before any conditional leaf address ranges are added.
  The first bank in inventory order owns the group's conditional leaves.

  GL2 checks the driver-owned and always-on words through read-only
  mappings before and after claim-time register access and before each
  mediated write. A failed check returns `-EACCES` and keeps the address
  range protected. GL2 accepts a later claim made with power held, but
  the Linux DART driver does not retry a refused claim, so that controller
  stays unused until the next boot. The first
  claim runs the usual alias, lock and live stream checks, including TTBR
  pinning or quiescing unsafe state. Zero or all-ones reads of T8110
  PARAMS1 through PARAMS4 are refused. Even on a previously unprobed bank,
  a hardware lock at claim returns `-EACCES` with reason `hw-locked-claim`
  and leaves the address range protected.

  The existing claim failure detail in `x1` uses bits 63:56 for the
  reason. For power failure before (10) or after (12) register access,
  bits 55:48 give the zero-based dependency index, bits 47:32 the PMGR
  offset within its 16 KiB page and bits 31:0 the observed word.
  For invalid parameters (11) the index is zero and the offset is
  relative to the DART base.
* **Unmediated DART boundary (residual exposure):** An `UNMEDIATED` DART (display/DCP, USB4 NHI/ACIO internal DARTs, firmware-locked, bypass-stream, retained-translation, managed-SID, clock-protected, live coprocessor, Gen3/SMMU, ANE/unrecognized layout, or undersized/unaligned window) is **not** tracked by the monitor. Its `io-pgtable-dart` page-table frames remain plain kernel memory (never typed as `GL2_PT_FRAME_DART_PT`, never written through `DART_WRITE_*`, and never added to `leaf_mmio[]`), and its MMIO registers remain outside mediation. Because an unmediated DART's `TCR`/`TTBR` registers are unmediated, a compromised kernel can point it at arbitrary RAM tables or enable bypass, and keeping its tables out of the monitor avoids widening the monitor-wide `leaf_mmio[]` allowlist. Accordingly, a device behind an unmediated DART (or a compromised kernel programming that DART's tables or registers) can map any RAM or MMIO reachable on its fabric — including protected monitor/kernel frames, a mediated DART's page-table frames, or a mediated DART's register window — while mediated DARTs remain isolated from unmediated DARTs' `leaf_mmio[]` ranges and cannot share an IOMMU domain with an unmediated DART. Similarly, Gen3 TLBI (`0x0117..0x0118`) and PCIe `PORT_RID2SID` / DAPF / GAPF / PMGR power-domain control are not yet mediated.
* **GPU UAT and NVMMU residual exposure & assumptions (v1.16):** GPU UAT mediation in this version protects the CPU side only: a hostile kernel cannot write any GPU page table, TTBAT entry, or kernel-made table link from the CPU except through the checked calls above, and cannot drop a reference the monitor holds for the GPU. It does **not** yet confine the GPU firmware processor, and a hostile kernel must be assumed to control that processor:
  * After ADOPT the reserved-table scan (`INVAL_RESERVED`) only detects. A refusal returns `-EACCES` and fills the scan diagnostics; it changes no frame state and stops nothing. A hostile kernel can also simply not request the scan.
  * GPU firmware text and data (the declared never-protectable firmware memory regions) are ordinary kernel-writable RAM. The kernel can map them writable and change them, and the firmware start control (`CPU_CONTROL`) is not mediated.
  * The kernel may replace a firmware-written L1/L2 entry in a reserved table with a link to its own tables through `GPU_UAT_WRITE_ENTRY`, which redirects firmware addresses to kernel-chosen pages.
  * Firmware-reserved tables contain firmware-writable self-maps. Code running on the firmware processor can use them to write reserved L3 leaves or TTBAT entries that name any physical frame, including monitor memory and CPU or IOMMU page tables. A self-map that grants GPU-side (shader) write is refused at ADOPT and reported by later scans; that does not confine the firmware itself, which can install one after ADOPT.

  Reserved-table contents are therefore only as trustworthy as the GPU firmware, and the GPU firmware is only as trustworthy as the kernel, until all of the following exist: (1) monitor-mediated GPU firmware start; (2) GPU firmware text not writable by the kernel; (3) kernel writes into reserved roots limited to a devicetree-declared index range; and (4) self-maps limited to firmware-only permissions and enforced, not only detected. None of these is implemented in v1.16.

  What does hold today against a hostile kernel acting from the CPU: it cannot change the frame type or freeze state of GPU firmware memory; cannot write leaves into reserved L3 pages or use `WRITE_RANGE` on reserved pages; cannot link a reserved page from a kernel-made table or change the level of a linked reserved page; cannot untype a kernel-made GPU table that a monitor-written entry still links; and cannot make the monitor release a reference on any frame other than the one the monitor itself pinned. For TTBAT and firmware-reserved tables the last point also holds when GPU firmware rewrites table words: `GPU_UAT_SET_TTB` unpins only from the monitor-private `ttbat_pins`, `GPU_UAT_WRITE_ENTRY` on reserved pages releases only the child frame in the monitor's own entry record, reserved L3 leaves are never reference-counted, reserved-page level latching uses monitor-private frame counters, and a failed scan changes nothing. Words in kernel-made tables are trusted: `GPU_UAT_WRITE_ENTRY` and `GPU_UAT_WRITE_RANGE` read the old target from the table, so code on the firmware processor that maps and rewrites a kernel-made table can redirect a later release (which adds nothing to what that code can already do). `RETYPE` refused with `-EBUSY` returns a diagnostic cause word in `x1` (reference count in `[15:0]`, frame type in `[23:16]`, `GL2_PT_BUSY_CAUSE_*` flags, GPU release-queue length in `[47:32]`, IOMMU release-queue length in `[63:48]`). For ANS2 NVMMU (`0x0143..0x0147`), TCB transfer length bounds assume the `length` field counts 4 KiB units (minus one), and the monitor trusts the devicetree `dma-coherent` property when deciding whether to skip PoC cache maintenance on TCB/PRP writes.

---

## 7. Device-Tree Discovery Binding (Hardware-Neutral)

Properties describe what the monitor provides — never a SoC or machine model.

### 7.1 Reserved memory regions (`/reserved-memory`, all `no-map`)
1. `monitor`: fixed 464 KiB region (`CODE`, `STATE`, `RO_VIEW`, `MAILBOX`, `STACKS`).
2. In `FULL` mode (`aura-ptmon=on`): `frame-table`: dynamically sized
   `ALIGN_UP((ram_size / granule_size) * 8, granule_size)` pure-data region
   outside the CTXR executable window, plus the small monitor-owned `TTBR0`
   table pages (`~64 KiB` for 128 GiB RAM, marked `GL2_PT_FRAME_MONITOR`).
   In `REGS` mode (`aura-ptmon=regs`): `mon-ttbr0`: only the small monitor-owned
   `TTBR0` table pages (`~48–64 KiB`; no frame table is allocated).

### 7.2 Service node (`/firmware/gl2-ptmon`)
* `compatible = "aurora,gl2-ptmon-v2"`
* `aurora,mode = "regs"` *(bring-up only, NO security guarantee)* or `"full"`
* `memory-region = <&gl2_monitor>, <&gl2_ptmon_ft>` *(or `<&gl2_monitor>, <&gl2_ptmon_ttbr0>` in `regs` mode)*
* `memory-region-names = "monitor", "frame-table"` *(or `"monitor", "mon-ttbr0"` in `regs` mode)*
* `aurora,granule-size = <0x4000>`
* `aurora,frame-record-size = <8>` *(present in `full` mode)*
* `aurora,entry-offsets = <0x0 0x100>`
* `aurora,max-cpus = <32>`
* `status = "okay"`

#### Pre-OS direct-call entry (`/aura-gl2-ftpm`)

Both the standalone fTPM blob and the page-table monitor blob expose an
optional pre-OS entry point at `GL2_FTPM_PREOS_OFF` (`0x0600`) for boot
firmware (such as U-Boot) running before the OS enables SPRR/GXF.

* **Discovery:** Read the single-cell `u32` property
  `aurora,gl2-ftpm-preos-entry` (value `<0x600>`) on the `/aura-gl2-ftpm` node
  (`compatible = "aurora,gl2-ftpm-v2"`). `GL2_FTPM_ABI_VERSION` remains `1`.
  Older ABI v1 blobs omit this property and leave offset `0x0600` as zero
  padding; firmware must not branch to `0x0600` unless the property is present.
* **Signature:** `int64_t fn(uint64_t op, uint64_t arg0, uint64_t arg1, uint64_t arg2)`
  called via ordinary `bl`/`blr` at `carveout_va + offset` (not `genter`).
* **Allowed ops & gate:** Only `GL2_FTPM_OP_PING` (`0`),
  `GL2_FTPM_OP_SUBMIT_TPM2` (`1`), and `GL2_FTPM_OP_INFO` (`2`) are accepted.
  All other opcodes (including `SEAL`, `UNSEAL`, `ATTEST_QUOTE`, and `0x0100..0x01FF`)
  and any call with `SPRR_CONFIG_EL1 != 0` return `-1` (`-EPERM`). The entry
  calls a dedicated `gl2_ftpm_preos_dispatch()` helper; `gl2_ftpm_dispatch()`
  remains unconditional on hardware GL2.
* **Calling contract:** Boot CPU only; one caller at a time (no concurrent
  calls or re-entry); MMU must be on with the entire 336 KiB carveout mapped as
  normal cacheable memory at contiguous VAs. The entry masks `DAIF` for the
  duration of the call, switches to the slot-0 private stack, restores the
  caller's `DAIF`, `SP`, `x18`, and `x19..x30`, and scrubs `x1..x17` on return.
* **Fault semantics:** No GL2 abort handler or exception frame is active during
  a pre-OS call. If a call faults (for example, while `SUBMIT_TPM2` holds
  `st->lock`), the lock remains held and later OS calls that acquire it will
  hang permanently.

---

## 8. Authenticated S4 Hibernation (`0x0152..0x0156`, ABI v1.18)

Advertised via `GL2_PT_FEAT_HIBERNATE` (bit 30) and enabled **only** in `FULL`
mode when a hardware-locked UID1 root key (`GL2_FTPM_HW_FLAG_UID1_LOCKED` in
`GL2_PT_CAP_HW_ROOT_FLAGS`, cap `34`) and the 4-page monitor scratch `TTBR1`
table (`mon_hib_ttbr1`) are both ready. Without `GL2_FTPM_HW_FLAG_UID1_LOCKED`,
`GL2_PT_FEAT_HIBERNATE` is cleared and `0x0152..0x0156` return
`GL2_PT_ERR_OPNOTSUPP` (`-95`).

* `GL2_PT_OP_HIBERNATE_BEGIN` (`0x0152`, `x1 = begin_req_pa, x2 = 0 -> x1 = snap_bytes`):
  CPU 0 only, serialized under `st->lock`. Pins caller-supplied `snap_pages[]`
  (`1..128`, cap `35` `GL2_PT_CAP_HIB_SNAP_MAX_PAGES`) as unlocked
  `GL2_PT_FRAME_ORDINARY` frames so they cannot be retyped while owned by the
  snapshot, RLE-encodes the frame table and mediated DMA state plus encrypted
  `os_uuid`-bound fTPM state into `snap_pages[]`, counts expected monitor-tracked
  RAM frames, and freezes page-table/frame-table/DMA state until
  `GL2_PT_OP_HIBERNATE_FINALIZE` completes (permitting only CPU 0's single
  temporary read-only non-executable kernel L3 fixmap copy slot while
  `HIBERNATE_HASH` is active).
* `GL2_PT_OP_HIBERNATE_HASH` (`0x0153`, `x1 = hash_desc_pa, x2 = count -> x1 = total_pages`):
  CPU 0 only, serialized under `st->lock`. Streams ascending-PA `(orig_pa, data_pa)`
  batches (`<= 2048`). For monitor-tracked RAM frames, verifies `data_pa`
  matches the immutable live frame at `orig_pa` (or zero page) and hashes
  `orig_pa` directly.
* `GL2_PT_OP_HIBERNATE_FINALIZE` (`0x0154`, `x1 = hib_hdr_pa, x2 = 0`):
  CPU 0 only, serialized under `st->lock`. Verifies all expected tracked frames
  were hashed and `reenter_va` resolves to an instruction-aligned executable
  kernel mapping in the frozen T0 snapshot, builds and HMAC-SHA256-tags
  `struct gl2_pt_hib_header` inside monitor-private `STATE` under the
  mode- and `os_uuid`-bound `hib_key`, copies the completed header to an
  unlocked `GL2_PT_FRAME_ORDINARY` frame at `hib_hdr_pa`, and resets/unpins
  `snap_pages[]` (aborting and unpinning on any failure).
* `GL2_PT_OP_HIBERNATE_PARK` (`0x0156`, `x1 = 0`):
  Secondary CPUs (`cpu_id > 0`) only. Switches the calling secondary CPU onto
  `mon_hib_ttbr1`, unpins user/Stage-2 roots, sets its bit in
  `GL2_PT_CAP_HIB_PARKED_MASK` (cap `36`), and parks inside GL2 WFE until
  `GL2_PT_OP_SET_CPU_START` releases it under `adopt_lock`.
* `GL2_PT_OP_HIBERNATE_RESTORE` (`0x0155`, `x1 = restore_req_pa, x2 = 0`):
  CPU 0 only, holding both `st->lock` and `adopt_lock`. Requires every started
  secondary CPU to be inside `GL2_PT_OP_HIBERNATE_PARK` (not merely
  `PARKED_SLEEP`), verifies the header HMAC, quiesces all live mediated DART
  TTBRs/TCRs, non-boot SART entries, active NVMMU controllers, and kernel GPU
  UAT contexts, and verifies all sorted PBEs, saved ranges, image digest, and
  snapshot RLE (including coverage of every restored tracked RAM frame) read-only
  before Phase 2 switches to `mon_hib_ttbr1`, re-validates and copies PBEs,
  restores frame-table/DMA/fTPM state, re-freezes the monitor window (halting
  closed on any Phase 2 invariant failure), and `gexit`s to `reenter_va`.
