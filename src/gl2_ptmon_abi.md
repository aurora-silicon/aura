# GL2 Page-Table Monitor Firmware Interface Specification (ABI v1.2)

This document is the normative specification for the AArch64 Guarded Level 2
(GL2) page-table and system-register monitor interface defined in
`gl2_ptmon_abi.h`.

The interface is OS-neutral and hardware-neutral: it speaks strictly in
physical frame addresses, AArch64 Stage-1 and Stage-2 translation levels
(0–3), raw 64-bit descriptor values, and architecture-defined control and
permission fields. It does not accept OS virtual addresses for RAM or
frame-table access and does not depend on OS-private PTE encodings.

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
    and a successful `GL2_PT_OP_SET_TCR` updates the restored `TCR_EL1`).
  * Scratch registers `x2`..`x18` are zeroed before `gexit`.
  * The exit path executes `gexit` directly and **never clears `GXF_CONFIG_EL1`**
    or disables GXF after arming.
* **Monitor-private `TTBR0` isolation:**
  * The monitor never dereferences RAM, page tables, caller batch buffers, or
    its frame table through any kernel-controlled translation.
  * When `mon_ttbr0` is configured by the bootloader, the GL2 entry stub saves
    caller `TTBR0_EL1` and `TCR_EL1` on the GL2 stack, loads the monitor's own
    immutable `TTBR0` root (built in monitor-owned `GL2_PT_FRAME_MONITOR` pages,
    mapping RAM and the frame table with `nG=1` and SPRR slot 1 `G:RW, N:--`
    under a reserved ASID `mon_asid` with `TCR_EL1` configured for `EPD0=0`,
    `A1=0`, `TG0=16 KiB`, `T0SZ=16`, Inner Shareable WB-WA), and restores
    caller `TTBR0_EL1` and `TCR_EL1` on exit (including on abort).
  * Because `mon_ttbr0` entries are non-global (`nG=1`) under reserved
    `mon_asid` and carry `N:--`, no `TLBI` is needed on monitor entry or exit.
* **Frozen monitor upper-half window:**
  * At activation (`GL2_PT_OP_ADOPT`), the monitor verifies that every 16 KiB
    page of its own running upper-half window `[code_base, code_base + 0x54000)`
    translates at L3 to `[carveout_pa, carveout_pa + 0x54000)` with the exact
    required SPRR permissions (`CODE`: `G:RX N:--`; `STATE`: `G:RW N:--`;
    `RO_VIEW`: `G:RW N:RO`; `MAILBOX`: `G:RW N:RW`; `STACKS`: `G:RW N:--`).
  * It then permanently freezes every L3 table page mapping that window
    (`GL2_FR_FROZEN`) and every ancestor table slot `(table_pa, index)` on the
    path from `kernel_root_pa` down to those L3 pages (`frozen_path[]`). No
    subsequent `WRITE_ENTRY`, `WRITE_BATCH`, `XCHG_ENTRY`, `CMPXCHG_ENTRY`, or
    `RETYPE` may alter any frozen L3 page or frozen ancestor slot (`-EACCES`).
* **Faults:**
  * Any synchronous exception taken inside the monitor unwinds to the entry
    frame, runs `gl2_pt_abort_cleanup` (rolling back any in-progress `ADOPT`,
    releasing all per-CPU held `PT_LOCK`/`TYPE_LOCK` bits, clearing any
    `PARK` bit, and dropping `adopt_lock`), restores the original caller
    `TTBR0_EL1`/`TCR_EL1`, scrubs `x2`..`x18`, and returns
    `x0 = GL2_PT_ERR_FAULT (-14)`, `x1 = 0`.
  * With monitor-owned `TTBR0` and frozen upper-half monitor mappings, normal
    kernel calls cannot induce translation faults inside the monitor; remaining
    fault sources are hardware memory errors (ECC/SError) or a bootloader
    misconfiguration of `ram_size` / `mon_ttbr0`.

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
| `GL2_PT_ERR_NOSYS` | `-38` | Unsupported opcode, unreserved frame table, or unattached scanner |
| `GL2_PT_ERR_OVERFLOW` | `-75` | Mapping, parent, or root-pin reference count overflow |

---

## 2. Empirical Hardware Observations & Probe Checklist

### 2.1 Single-machine probe observations (not a hardware specification)

The ABI v1.2 arming and register-mediation model is motivated by a single set
of test-image probes run on **one M4 MacBook Air on one secondary CPU**. These
are empirical observations on that single machine, not an architectural
specification, and must not be assumed to hold across other SoCs or revisions
until verified:

* **A. EL2 system-register write blocking under GXF:** While GXF is enabled on
  a CPU (with SPRR configuration locked as today), EL2 writes to `HCR_EL2`,
  `TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`, `VTTBR_EL2`,
  and `VTCR_EL2` take an undefined-instruction exception at EL2 (even writing
  back the same value). With GXF disabled they succeed. Not blocked in either
  state: `VBAR_EL1`, `ELR_EL1`, `TPIDR_EL1`, `CPACR_EL1`, `MDCR_EL2`,
  `CONTEXTIDR_EL1`, `SCTLR_EL12`, `TTBR0_EL12`.
* **B. `GXF_CONFIG_EL1` lock bits (written from GL2):**
  * Bit 3 (`GL2_GXF_CONFIG_LOCK_EL2`): traps EL2 writes to `GXF_ENTER_EL1`,
    `GXF_ABORT_EL1`, and `GXF_CONFIG_EL1`; GL2 can clear bit 3 again.
  * Bit 5 (`GL2_GXF_CONFIG_LOCK_STICKY`): same EL2 trapping, plus sticky — GL2
    cannot clear bit 5 and subsequent GL2 writes to `GXF_CONFIG_EL1` trap.
  * Bits 1, 2, and 4 stick when set and showed no observed effect; bits 6+ were
    not tested.
* **C. SPRR registers from EL2 with GXF enabled:** `SPRR_PERM_EL0` and
  `SPRR_UMASK0` remain writable from EL2; `SPRR_CONFIG_EL1` writes trap once
  locked; `SPRR_PERM_EL1` (`SPRR_KERNEL`) writes are ignored.
* **D. Guest entry:** `eret` from GL2 with saved state `EL1h` was an illegal
  return (stayed in GL2). Guests are therefore entered from EL2 (`eret`) and
  exit back to EL2; the monitor mediates only the blocked control-register
  writes around the world switch.
* **E. Guest `genter`:** A guest executing `genter` at guest EL1 or EL0 takes
  an undefined-instruction exception inside the guest; the monitor is not
  entered.
* **F. Call latency:** An empty `genter`/`gexit` round trip measured ~76 ns on
  one core type and ~134 ns on the other on that machine.

### 2.2 Required hardware probes before trusting enforcement

Before relying on this monitor for security on any target machine, probe and
confirm:

1. **GL2 writes of every blocked register:** Confirm that GL2 itself can write
   `HCR_EL2`, `TTBR0_EL1`, `TTBR1_EL1`, `TCR_EL1`, `SCTLR_EL1`, `MAIR_EL1`,
   `VTTBR_EL2`, and `VTCR_EL2` while GXF is enabled and bit 3 is set, and that
   VHE redirection of `TTBR0_EL1`/`TTBR1_EL1`/`TCR_EL1`/`SCTLR_EL1`/`MAIR_EL1`
   applies from GL2 under `HCR_EL2.E2H == 1`.
2. **GL2 Stage-2 TLBI sequence:** Confirm `TLBI ALLE1IS`, `TLBI VMALLS12E1IS`,
   `TLBI IPAS2E1IS`/`IPAS2LE1IS`, and temporary `HCR_EL2.TGE=0` + `TLBI VMALLE1IS`
   from GL2 behave as architecturally specified while `E2H=1` and GXF is active.
3. **Untested `GXF_CONFIG_EL1` bits:** Probe bits 6 and above of `GXF_CONFIG_EL1`
   for side effects or sticky behavior.
4. **Untested system registers from Fact A:** Check EL2 writability under GXF
   for remaining translation/hypervisor/debug registers (`TTBR1_EL12`,
   `TCR_EL12`, `MAIR_EL12`, `VBAR_EL12`, `VBAR_EL2`, `AMAIR_EL1`, `SCTLR_EL2`,
   `TTBR0_EL2`, `TTBR1_EL2`, `TCR_EL2`, `MAIR_EL2`, `HACR_EL2`, `HSTR_EL2`,
   `CPTR_EL2`, `CNTHCTL_EL2`, `SPRR_PERM_EL0` effect on `AP[1]==0` slots).
5. **Cross-SoC verification:** Repeat probes A–E on all target Apple Silicon
   generations (e.g. M1/J313, M4/J713, M5/J716c) and across both P-cores and
   E-cores, including deep-sleep / CPU-offline resume behavior.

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

#### Boot CPU arming (`GL2_PT_OP_ARM_CPU(0)`)

Once `GL2_PT_OP_SET_LAYOUT` and `GL2_PT_OP_ADOPT` have completed (`active == 1`),
arming captures the host baseline (`host_tcr_el1`, `host_sctlr_el1`,
`host_mair_el1`, `host_hcr_el2`), validates `SPRR_CONFIG_EL1` lock,
`SPRR_PERM_EL1`, `TTBR1_EL1[47:0] == kernel_root_pa`, `HCR_EL2` (`E2H=1`,
`TGE=1`, `VM=0`), `SCTLR_EL1.M == 1`, `TCR_EL1` (16 KiB `TG0`/`TG1`, `EPD1=0`,
`DS=0`, `A1 == asid_in_ttbr1`, valid `T0SZ`/`T1SZ`), and `TTBR0_EL1` (must be
a typed `USER` root if `EPD0 == 0`; `ASID != mon_asid`). It then:

1. Clears `VTTBR_EL2 = 0`.
2. Installs `VBAR_GL1`, `GXF_ABORT_EL1`, and `GXF_ENTER_EL1` to the monitor's
   fixed handlers.
3. Sets `GXF_CONFIG_EL1` to `GL2_GXF_CONFIG_EN | GL2_GXF_CONFIG_LOCK_EL2`
   (bit 0 | bit 3).
   * Build-time opt-in `GL2_PT_USE_STICKY_GXF_LOCK` selects bit 5
     (`GL2_GXF_CONFIG_LOCK_STICKY`) instead of bit 3. Bit 5 is **not** enabled
     by default because it permanently locks out GL2 writes to `GXF_CONFIG_EL1`
     as well.
4. Transitions the CPU to `GL2_PT_CPU_ARMED` and sets its bit in
   `armed_cpu_mask`. Calling `ARM_CPU(0)` again returns `-EBUSY`.

### 3.3 Secondary-CPU start, sleep entry, and deep-sleep wake sequences

Because every secondary CPU and every waking CPU enters the kernel **already
armed** (with GXF locked), the kernel's early per-CPU assembly cannot write
`TTBR1_EL1`, `TCR_EL1`, `MAIR_EL1`, or `SCTLR_EL1` to enable the MMU, and its
sleep-entry code cannot clear `SCTLR_EL1.C` directly. The monitor mediates
both transitions:

#### Registering a start/wake request (`GL2_PT_OP_SET_CPU_START`)
From an already-armed CPU, the kernel calls
`GL2_PT_OP_SET_CPU_START(target_cpu_id, req_pa, 0)` pointing at a 64-byte
`struct gl2_pt_cpu_start_req` in RAM. The monitor reads it via monitor-owned
`TTBR0` (refusing `MONITOR` frames) and validates every field against the same
policy as runtime register ops:
* `kernel_root_pa == pt->kernel_root_pa`
* `mair_el1 == pt->host_mair_el1`
* `tcr_el1` matches `pt->host_tcr_el1` outside `tcr_mutable_mask`, satisfies
  `T0SZ` bounds, and has `EPD0 == 1` (lower-half walks disabled at entry until
  the kernel switches to a typed user root)
* `sctlr_el1` matches `pt->host_sctlr_el1` outside `sctlr_mutable_mask`
* `vbar_el1` is 2 KiB aligned
* `entry_va` is 4-byte aligned and translates in `kernel_root_pa` to a RAM
  frame typed `GL2_PT_FRAME_KERNEL_EXEC` with `k_exec == 1` and `!writable`
* `flags == 0`

#### Reset-vector secondary-start and deep-sleep wake sequence (bootloader owned)
When a secondary CPU starts for the first time (`NEVER_STARTED`) or any CPU
wakes from deep sleep / offline (`PARKED_SLEEP`), hardware resets the core into
the bootloader's reset vector (which must live in `GL2_PT_FRAME_MONITOR`-typed
memory, never writable by the kernel):

1. With MMU off and interrupts masked (`DAIF = 0xf`), the reset stub runs
   per-core hardware init (`init_cpu`), locates the CPU's monitor-private
   slot and GL2 stack, and enters GL2 setup **before touching any kernel code
   or mapping kernel tables**:
   * Programs `SPRR_PERM_EL1 = pt->sprr_perm_el1` and locks
     `SPRR_CONFIG_EL1` (`EN | LOCK_CONFIG | LOCK_KERNEL_PERM`).
   * Sets `VBAR_GL1`, `GXF_ABORT_EL1`, and `GXF_ENTER_EL1`.
   * Sets `GXF_CONFIG_EL1 = GL2_GXF_CONFIG_EN | GL2_GXF_CONFIG_LOCK_EL2`
     (arming and locking GXF before any kernel instruction can execute).
2. Calls the monitor core's `gl2_pt_cpu_reset_enter(pt, cpu_id, ...)` which:
   * Verifies `cpu_state` is `NEVER_STARTED` or `PARKED_SLEEP` (rejecting
     already-armed CPUs) and `start_req_valid == 1`.
   * Re-validates the stored `start_req` against `kernel_root_pa` and the
     host baseline, and re-walks `kernel_root_pa` to confirm `entry_va` still
     translates to a `GL2_PT_FRAME_KERNEL_EXEC` frame with `k_exec == 1`.
   * Transitions `NEVER_STARTED -> GL2_PT_CPU_ARMED` or
     `PARKED_SLEEP -> GL2_PT_CPU_REARMED` and sets `cpu_id` in `armed_cpu_mask`.
   * Issues `TLBI ALLE2IS + ALLE1IS`.
3. Still inside GL2, the reset stub installs the validated registers:
   * `VTTBR_EL2 = 0`, `HCR_EL2 = pt->host_hcr_el2`
   * `MAIR_EL1 = req.mair_el1`, `TCR_EL1 = req.tcr_el1`,
     `TTBR0_EL1 = 0`, `TTBR1_EL1 = pt->kernel_root_pa`,
     `VBAR_EL1 = req.vbar_el1`
   * `SCTLR_EL1 = req.sctlr_el1` (turning the MMU and caches ON with the
     adopted kernel root) + `isb`
4. Sets `ELR_GL1 = req.entry_va`, `SPSR_GL1 = EL2h (DAIF masked)`,
   `x0 = req.context_arg`, scrubs all other scratch registers, and executes
   `gexit` directly into approved kernel text at `req.entry_va` — already
   armed, MMU on, and GXF locked.

#### Sleep / power-down entry (`GL2_PT_OP_PREPARE_SLEEP`)
Before powering off a core or entering deep sleep:
1. The CPU must leave any guest context (`GL2_PT_OP_LEAVE_GUEST_CTX`) and
   register its wake target via `GL2_PT_OP_SET_CPU_START`.
2. The CPU calls `GL2_PT_OP_PREPARE_SLEEP(0)`. The monitor:
   * Writes `SCTLR_EL1 = pt->host_sctlr_el1 & ~SCTLR_C` (disabling the data
     cache so the kernel can execute its final cache clean/invalidate and
     `wfi` without writing `SCTLR_EL1` directly).
   * Clears `VTTBR_EL2 = 0` and unpins any active `USER` and `S2_PT` roots on
     this CPU.
   * Transitions `cpu_state` to `GL2_PT_CPU_PARKED_SLEEP` and clears `cpu_id`
     from `armed_cpu_mask`.
   * **Leaves `GXF_CONFIG_EL1` locked** so nothing can alter translation
     control on the way down to `wfi`/power-off; hardware reset clears
     `GXF_CONFIG_EL1` only upon actual power-off, and wake returns through the
     bootloader reset vector above.

#### Reset-vector protection prerequisites
For this arming order to hold against a hostile kernel:
* The bootloader's reset image, any locked-RVBAR relay page, and its reset
  stack/shared pages must be typed `GL2_PT_FRAME_MONITOR` (never kernel
  writable), and kernel-writable `spin_table` / `s2r_mailbox` handoffs must be
  replaced by `GL2_PT_OP_SET_CPU_START`.
* On M4/M5+ SoCs (`apple_sysregs_unlocked == false`), iBoot locks `RVBAR_LOCK`
  on every core's `cpu->impl_reg`. On A7–M3 SoCs (`apple_sysregs_unlocked ==
  true`), `cpu->impl_reg` (`RVBAR` MMIO) is unlocked and PMGR `CPU_START` is
  reachable via MMIO; closing reset redirection on A7–M3 requires verifying
  whether `RVBAR_LOCK` can be latched permanently or blocking kernel mappings
  of the per-CPU `RVBAR` and PMGR `CPU_START` MMIO pages.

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

### 4.1 Stage-1 SPRR permission decoding and `SPRR_PERM_EL0` independence

Under Apple SPRR, a Stage-1 leaf descriptor's 4-bit slot index (`0..15`) is
formed from four architecture-defined Stage-1 PTE bits:

```
slot = (AP[2] << 3) | (AP[1] << 2) | (UXN << 1) | (PXN << 0)
```

where `AP[2]` = bit 7 (`PTE_AP_RO`), `AP[1]` = bit 6 (`PTE_AP_EL0`),
`PXN` = bit 53, `UXN` = bit 54.

The validator decodes privileged permissions **solely from hardware-locked
`SPRR_PERM_EL1`** (`s3_6_c15_c1_6`, verified locked via `SPRR_CONFIG_EL1`
`EN | LOCK_CONFIG | LOCK_KERNEL_PERM`):

* `nib_el1 = (SPRR_PERM_EL1 >> (slot * 4)) & 0xF` -> normal privileged (`k_rwx`)
  and guarded (`g_rwx`) permissions.
* **Independence from unlocked `SPRR_PERM_EL0`:** Any Stage-1 leaf with
  `AP[1] == 1` (`PTE_AP_EL0`) is conservatively treated as **always potentially
  user-writable**, regardless of `SPRR_PERM_EL0`.
* **Remaining `SPRR_PERM_EL0` exposure (Fact C):** `SPRR_PERM_EL0` and
  `SPRR_UMASK0` remain writable from EL2 with GXF on. Closing this completely
  requires verifying on hardware that `SPRR_PERM_EL0` cannot grant access on
  `AP[1] == 0` slots (or locking/mediating `SPRR_PERM_EL0`).

Architectural `DBM` (PTE bit 51) is also treated as potentially writable:

* `writable = (k_rwx & W) || (pte & PTE_AP_EL0) || (pte & PTE_DBM)`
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

### 4.4 Exact page-table validation rules

1. **Target table slot:** `table_pa` must be 16 KiB aligned, in managed RAM,
   typed `GL2_PT_FRAME_PT` or `GL2_PT_FRAME_S2_PT`, NOT frozen (`GL2_FR_FROZEN == 0`),
   NOT a frozen monitor-window path slot (`frozen_path[]`), with
   `frame.pt_level == expected_level` and `index < max_entries(expected_level)`
   (`2` at L0, `2048` at L1..L3).
2. **Table entries (L0..L2, `Valid=1, Type=1`):** `[49:48] == 0` and `[63:59] == 0`;
   target PA must be in RAM and typed with the **same table type** (`PT -> PT`
   with matching `root_kind`; `S2_PT -> S2_PT`), with
   `child.pt_level == parent.pt_level + 1`. Increments `child.parent_ref_cnt`.
3. **Architectural descriptor legality:** L0/L1 block descriptors, L3 reserved
   descriptors (`Valid=1, Type=0`), and `Contiguous` (bit 52) are rejected
   (`-EINVAL`).
4. **Stage-1 W^X:** No Stage-1 leaf may have both `k_exec` and `writable` (`-EACCES`).
5. **Monitor-owned frames (`MONITOR`):**
   * Stage-1 (post-activation): never mappable at all (`-EACCES`).
   * Stage-2: **never mappable at all**, even read-only (`-EACCES`).
   * Initial activation `ADOPT` with `ALLOW_MONITOR_GL`: permits pre-existing
     `N:--` mappings (and `G:RW, N:RO` for `RO_VIEW`) inside the frozen window.
6. **Page-table frames (`PT` and `S2_PT`, including frozen frames):**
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
     to `PT`/`S2_PT`/`KERNEL_EXEC` while a guest holds a writable mapping).
9. **Non-RAM (MMIO) leaves:** Must not partially overlap RAM (`-EINVAL`), must
   not overlap monitor carveout / frame table / monitor `TTBR0` tables
   (`-EACCES`), and (for Stage-1) must not set `k_exec` or `g_exec` (`-EACCES`).
10. **L2 32 MiB block leaves (Stage-1 and Stage-2):** Validated and
    reference-counted across all 2048 covered 16 KiB frames (32 MiB aligned,
    `[24:14] == 0`), with full rollback on failure.

---

## 5. System-Register Policy Masks (Fixed at Layout Time)

The four policy masks below are fixed at `GL2_PT_OP_SET_LAYOUT` and exposed via
`GL2_PT_OP_GET_CAPS` (`8..11`). Any bit outside the mutable masks must equal
the value captured when the first CPU arms (`GL2_PT_OP_ARM_CPU`).

### 5.1 `TCR_EL1` (`GL2_PT_TCR_MUTABLE_MASK = 0x00000000000000BF`)

| Bits | Field | Why mutable on a VHE host | Additional invariant |
| --- | --- | --- | --- |
| `[5:0]` | `T0SZ` | Identity-map and lower-half VA size adjustments | When `EPD0 == 0`, must stay within the single starting-level range for `user_root_level` (`[16,16]` L0, `[17,27]` L1, `[28,38]` L2, `[39,48]` L3) to prevent level-confusion attacks; when `EPD0 == 1`, `[16,48]`. |
| `[7]` | `EPD0` | Lower-half walk disable used by `TTBR0` PAN / uaccess paths | None (disables lower-half walks when `1`). |

All other bits (`TG0`, `TG1`, `T1SZ`, `A1`, `EPD1`, `IRGN*`/`ORGN*`/`SH*`,
`IPS`, `AS`, `TBI*`, `HA`, `HD`, `HPD*`, `DS`, etc.) are **immutable** after
arming.

### 5.2 `SCTLR_EL1` (`GL2_PT_SCTLR_MUTABLE_MASK = 0x000017C8C8002000`)

| Bits | Field | Why mutable on a VHE host |
| --- | --- | --- |
| `[13]` | `EnDB` | Per-task Pointer Authentication (data key B) |
| `[27]` | `EnDA` | Per-task Pointer Authentication (data key A) |
| `[30]` | `EnIB` | Per-task Pointer Authentication (instruction key B) |
| `[31]` | `EnIA` | Per-task Pointer Authentication (instruction key A) |
| `[35]` | `BT0` | Per-task Branch Target Identification for EL0 |
| `[39:38]` | `TCF0` | Per-task MTE Tag Check Fault mode for EL0 |
| `[41:40]` | `TCF` | Runtime MTE Tag Check Fault mode for EL1/EL2 |
| `[42]` | `ATA0` | Per-task MTE Allocation Tag Access for EL0 |
| `[44]` | `DSSBS` | Per-task Speculative Store Bypass Safe toggle |

All other bits (`M` MMU enable, `C`/`I` caches, `WXN`, `SPAN`, `EE`, `UCI`,
`UCT`, `EPAN`, `BT`, etc.) are **immutable** after arming.

### 5.3 `MAIR_EL1`

Zero mutable bits. `GL2_PT_OP_SET_MAIR` accepts **only** `mair_el1 == host_mair_el1`.

### 5.4 `HCR_EL2` (`MUST_SET = 0x000000048038003B`, `MUST_CLR = 0x00002C0008001000`)

`GL2_PT_OP_SET_HCR` permits only two classes:
1. **Host class:** exact match `hcr_el2 == host_hcr_el2`.
2. **Guest class:** requires an active validated Stage-2 root on the calling
   CPU (`active_s2_root_pa != 0`), all `MUST_SET` bits = `1`, and all
   `MUST_CLR` bits = `0`:

| Bit | Field | Class | Justification |
| ---: | --- | --- | --- |
| `0` | `VM` | `MUST_SET` | Enables Stage-2 translation for guest EL1&0 so all guest accesses pass through validated `S2_PT` tables. |
| `1` | `SWIO` | `MUST_SET` | Promotes guest set/way cache invalidations to clean+invalidate so a guest cannot discard host dirty lines. |
| `3` | `FMO` | `MUST_SET` | Routes physical FIQs to host EL2, never directly to the guest. |
| `4` | `IMO` | `MUST_SET` | Routes physical IRQs to host EL2. |
| `5` | `AMO` | `MUST_SET` | Routes physical SErrors to host EL2. |
| `19` | `TSC` | `MUST_SET` | Traps guest `SMC` instructions to host EL2. |
| `20` | `TIDCP` | `MUST_SET` | Traps guest IMPLEMENTATION DEFINED system-register accesses (including Apple SPRR/GXF impdef space) to host EL2. |
| `21` | `TACR` | `MUST_SET` | Traps guest writes to `ACTLR_EL1` (implementation-defined auxiliary controls). |
| `31` | `RW` | `MUST_SET` | Keeps guest EL1 in AArch64 execution state. |
| `34` | `E2H` | `MUST_SET` | Preserves VHE host translation regime across guest exits and monitor calls. |
| `12` | `DC` | `MUST_CLR` | Prevents default-cacheable mode from bypassing Stage-1/Stage-2 semantics. |
| `27` | `TGE` | `MUST_CLR` | Must be clear in guest context so EL1&0 uses Stage-2 rather than host EL2&0. |
| `42` | `NV` | `MUST_CLR` | Disables nested virtualization in guest EL1. |
| `43` | `NV1` | `MUST_CLR` | Disables nested virtualization EL1 trap redirection. |
| `45` | `NV2` | `MUST_CLR` | Disables nested virtualization VNCR redirection. |

### 5.5 `VTCR_EL2` invariants

Every `VTCR_EL2` passed to `SET_STAGE2` or `ENTER_GUEST_CTX` must satisfy:
* `TG0[15:14] == 0b10` (16 KiB Stage-2 granule).
* `PS[18:16] <= 0b101` (at most 48-bit physical output address).
* `DS[32] == 0` and `SL2[33] == 0` (48-bit OA, no level -1).
* `SL0[7:6]` maps to starting level `L` (`0b10 -> L0`, `0b01 -> L1`,
  `0b00 -> L2`, `0b11 -> L3`), `s2_root.pt_level == L`, and `T0SZ[5:0]` lies
  within the **non-concatenated single-page root range** for level `L`
  (`L0: [16,16]`, `L1: [17,27]`, `L2: [28,38]`, `L3: [39,48]`). Concatenated
  Stage-2 roots are rejected (`-EINVAL`) in ABI v1.2 so one pinned 16 KiB frame
  fully defines the root.

---

## 6. Operations

### `0x0100` — `GL2_PT_OP_VERSION`
* **Arguments:** none
* **Returns:** `x0 = GL2_PT_ABI_VERSION` (`0x00010002` for v1.2), `x1 = feature_flags`
  (`L2_BLOCKS`, `BATCH`, `XCHG`, `EXEC_APPROVE`, `READY`, `ACTIVE`,
  `LOCKED_EL1`, `EXEC_REVOKE`, `MON_TTBR0`, `PARK`, `ARM_GXF`, `REG_OPS`,
  `STAGE2`, `CPU_LIFECYCLE`).

### `0x0101` — `GL2_PT_OP_GET_CAPS`
* **Arguments:** `x1 = cap_id` (`0..11`: `MAX_BATCH`, `GRANULE_SHIFT`,
  `RAM_BASE`, `RAM_SIZE`, `FRAME_TABLE_PA`, `FRAME_TABLE_SIZE`, `MAX_CPUS`,
  `MON_ASID`, `TCR_MUTABLE_MASK`, `SCTLR_MUTABLE_MASK`, `HCR_GUEST_MUST_SET`,
  `HCR_GUEST_MUST_CLR`)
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

### `0x0104` — `GL2_PT_OP_RETYPE`
* **Arguments:** `x1 = page_pa`, `x2 = new_type` (`PT`, `S2_PT`, or `ORDINARY`),
  `x3 = pt_level`, `x4 = pt_flags`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Transitions:**
  * `ORDINARY -> PT`: requires `w_map_cnt == 0`, issues `TLBI ALLE2IS + ALLE1IS`,
    verifies page is all-zero via monitor `TTBR0`, commits `PT`.
  * `ORDINARY -> S2_PT`: `pt_flags` may set only `GL2_PT_RETYPE_IS_ROOT`
    (`RETYPE_KERNEL` rejected with `-EINVAL`); requires `w_map_cnt == 0`,
    issues `TLBI ALLE2IS + ALLE1IS`, verifies all-zero, commits `S2_PT`.
  * `PT -> ORDINARY` / `S2_PT -> ORDINARY`: requires `!GL2_FR_FROZEN`,
    `parent_ref_cnt == 0`, `root_pin_cnt == 0`, `valid_cnt == 0`; issues
    `TLBI ALLE2IS + ALLE1IS`, commits `ORDINARY`.
  * `KERNEL_EXEC -> ORDINARY`: requires `x_map_cnt == 0`; issues
    `TLBI ALLE2IS + ALLE1IS`, commits `ORDINARY`.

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
* **Arguments:** `x1 = root_pa`, `x2 = asid` (16-bit ASID in `[15:0]`; `[63:16]` must be `0`; `CnP` is always `0`)
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, calling CPU is armed (`ARMED` or `REARMED`; `-EPERM` before arming).
* **Semantics:** Rejects `asid > 0xFFFF` (`-EINVAL`) and `asid == mon_asid`
  (`-EACCES`). Validates and pins `root_pa` as a `USER` root at `user_root_level`.
  * **Default (`asid_in_ttbr1 == 0`, one register written):** sets restored
    `TTBR0_EL1 = (asid << 48) | root_pa` (`CnP = 0`). `TTBR1_EL1` never changes
    at run time.
  * **Optional (`asid_in_ttbr1 == 1` via `GL2_PT_LAYOUT_ASID_IN_TTBR1`):**
    writes `TTBR1_EL1 = (asid << 48) | kernel_root_pa` and sets restored
    `TTBR0_EL1 = root_pa` (`CnP = 0`).
  * Unpins the previous `active_user_root_pa` on this CPU.

### `0x010A` — `GL2_PT_OP_APPROVE_EXEC`
* **Arguments:** `x1 = start_pa`, `x2 = page_count`, `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on success; `x0 = -err, x1 = failed_page_idx` on error
* **Semantics:** Fails closed (`-ENOSYS`) without a scanner. Acquires
  `TYPE_LOCK` in ascending PFN order, verifies `ORDINARY` + `w_map_cnt == 0`,
  issues `TLBI ALLE2IS + ALLE1IS`, scans via monitor `TTBR0`, commits
  `KERNEL_EXEC` all-or-nothing.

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
* **Semantics:** Enforces `((tcr_el1 ^ host_tcr_el1) & ~tcr_mutable_mask) == 0`
  and `T0SZ` bounds (§5.1). Updates the caller's restored `TCR_EL1`.

### `0x010E` — `GL2_PT_OP_SET_SCTLR`
* **Arguments:** `x1 = sctlr_el1`, `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Enforces `((sctlr_el1 ^ host_sctlr_el1) & ~sctlr_mutable_mask) == 0`
  (§5.2) and writes `SCTLR_EL1` + `isb`.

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
* **Semantics:** Permits `hcr_el2 == host_hcr_el2` (sets `in_guest_ctx = 0`) OR
  a guest-class value satisfying `MUST_SET`/`MUST_CLR` (§5.4) while
  `active_s2_root_pa != 0` (sets `in_guest_ctx = 1`). Writes `HCR_EL2` + `isb`.

### `0x0111` — `GL2_PT_OP_SET_STAGE2`
* **Arguments:** `x1 = s2_root_pa`, `x2 = vttbr_meta` (`VMID[63:48] | CnP[0]`),
  `x3 = vtcr_el2`, `x4..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** If `s2_root_pa == 0` (requires `vttbr_meta == 0`, `vtcr_el2 == 0`,
  and `!in_guest_ctx`), writes `VTTBR_EL2 = 0` and unpins `active_s2_root_pa`.
  Otherwise validates `vtcr_el2` (§5.5), validates and pins `s2_root_pa`
  (`S2_PT`, `is_root`, level matching `VTCR_EL2.SL0`), writes `VTCR_EL2` and
  `VTTBR_EL2` + `isb`, and unpins the previous Stage-2 root.

### `0x0112` — `GL2_PT_OP_ENTER_GUEST_CTX`
* **Arguments:** `x1 = s2_root_pa`, `x2 = vttbr_meta`, `x3 = vtcr_el2`,
  `x4 = guest_hcr_el2`, `x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Combined single-call world-switch entry. Validates `vtcr_el2`,
  `guest_hcr_el2` (guest class §5.4), and `s2_root_pa` all-or-nothing, pins
  `s2_root_pa`, writes `VTCR_EL2`, `VTTBR_EL2`, and `HCR_EL2` + `isb`, sets
  `in_guest_ctx = 1`, and unpins any previous Stage-2 root. The host kernel
  then executes `eret` at EL2 to enter the guest (Fact D).

### `0x0113` — `GL2_PT_OP_LEAVE_GUEST_CTX`
* **Arguments:** `x1 = leave_flags` (`0` or `GL2_PT_LEAVE_UNPIN_S2`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Combined single-call world-switch exit. Restores
  `HCR_EL2 = host_hcr_el2` + `isb` and clears `in_guest_ctx = 0`. When
  `GL2_PT_LEAVE_UNPIN_S2` is set, also writes `VTTBR_EL2 = 0` + `isb` and
  unpins `active_s2_root_pa`.

### `0x0114` — `GL2_PT_OP_STAGE2_TLBI`
* **Arguments:** `x1 = s2_root_pa`, `x2 = vttbr_meta`, `x3 = tlbi_op`,
  `x4 = arg0`, `x5 = arg1`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `cpu->armed == 1`.
* **Semantics:** Combined Stage-2 context switch + TLB invalidation + restore
  in a single monitor call. Transiently validates and pins `s2_root_pa` (`S2_PT`,
  `is_root`), temporarily loads `VTTBR_EL2 = (vttbr_meta & GL2_VTTBR_META_MASK)
  | s2_root_pa`, performs the requested invalidation, restores `VTTBR_EL2` (and
  `HCR_EL2` if `TGE` was temporarily cleared), and unpins `s2_root_pa`:
  * `GL2_PT_S2_TLBI_VMALLS12` (`0`, `arg0 = 0, arg1 = 0`): `tlbi vmalls12e1is`.
  * `GL2_PT_S2_TLBI_IPA` (`1`, `arg0 = IPA[55:12]`, `arg1 = flags`):
    `tlbi ipas2e1is` (or `ipas2le1is` if `F_LEAF`), followed by guest
    `tlbi vmalle1is` (with `TGE` cleared around it) unless `F_SKIP_S1` is set.
  * `GL2_PT_S2_TLBI_IPA_RANGE` (`2`, `arg0 = start_ipa >> 12`,
    `arg1 = (flags << 32) | count` with `1 <= count <= 512`, 16 KiB steps):
    issues `ipas2e1is` / `ipas2le1is` for each 16 KiB page in the range,
    followed by a single guest `tlbi vmalle1is` unless `F_SKIP_S1` is set.

### `0x0115` — `GL2_PT_OP_SET_CPU_START`
* **Arguments:** `x1 = target_cpu_id`, `x2 = req_pa` (8-byte aligned physical
  address of `struct gl2_pt_cpu_start_req` in RAM), `x3 = flags` (`0`), `x4..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `host_baseline_captured`, calling CPU is armed
  (`-EPERM` before arming).
* **Semantics:** Copies `struct gl2_pt_cpu_start_req` through monitor-owned
  `TTBR0` (refusing `MONITOR` frames), validates `kernel_root_pa`, `mair_el1`,
  `tcr_el1` (requiring `EPD0 == 1`), `sctlr_el1`, `vbar_el1` (2 KiB aligned),
  and walks `kernel_root_pa` to verify `entry_va` translates to a
  `GL2_PT_FRAME_KERNEL_EXEC` frame with `k_exec == 1` and `!writable`. Stores
  the validated request in monitor-private per-CPU state for the bootloader's
  reset-vector secondary-start and wake paths (§3.3).

### `0x0116` — `GL2_PT_OP_PREPARE_SLEEP`
* **Arguments:** `x1 = flags` (`0`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `active`, `host_baseline_captured`, calling CPU is armed
  (`-EPERM`), and `!in_guest_ctx` (`-EBUSY`).
* **Semantics:** Writes `SCTLR_EL1 = host_sctlr_el1 & ~SCTLR_C` (disables data
  cache for the kernel's final cache clean and `wfi`), clears `VTTBR_EL2 = 0`,
  unpins active `USER` and `S2_PT` roots on this CPU, transitions `cpu_state`
  to `GL2_PT_CPU_PARKED_SLEEP`, and leaves `GXF_CONFIG_EL1` locked (§3.3).

### `0x0117` — `GL2_PT_OP_DEV_TLBI` *(Reserved / Planned)*
* **Status:** Reserved opcode number; returns `GL2_PT_ERR_NOSYS (-38)` in v1.2.
* **Planned semantics:** On behalf of the kernel, clears `HCR_EL2.TGE`, writes
  two command words to a fixed device register address registered at layout
  time, issues one specific TLB invalidation instruction, and restores
  `HCR_EL2`.

### `0x0118` — `GL2_PT_OP_DEV_TLBI_BATCH` *(Reserved / Planned)*
* **Status:** Reserved opcode number; returns `GL2_PT_ERR_NOSYS (-38)` in v1.2.
* **Planned semantics:** Batched form of `GL2_PT_OP_DEV_TLBI`.

---

## 7. Device-Tree Discovery Binding (Hardware-Neutral)

Properties describe what the monitor provides — never a SoC or machine model.

### 7.1 Reserved memory regions (`/reserved-memory`, all `no-map`)
1. `monitor`: fixed 336 KiB region (`CODE`, `STATE`, `RO_VIEW`, `MAILBOX`, `STACKS`).
2. `frame-table`: dynamically sized `ALIGN_UP((ram_size / granule_size) * 8, granule_size)`
   pure-data region outside the CTXR executable window, plus the small
   monitor-owned `TTBR0` table pages (`~64 KiB` for 128 GiB RAM, marked
   `GL2_PT_FRAME_MONITOR`; does not need to be mapped by the OS).

### 7.2 Service node (`/firmware/gl2-ptmon`)
* `compatible = "aurora,gl2-ptmon-v1"`
* `memory-region = <&gl2_monitor>, <&gl2_ptmon_ft>`
* `memory-region-names = "monitor", "frame-table"`
* `aurora,granule-size = <0x4000>`
* `aurora,frame-record-size = <8>`
* `aurora,entry-offsets = <0x0 0x100>`
* `aurora,max-cpus = <32>`
* `status = "okay"`
