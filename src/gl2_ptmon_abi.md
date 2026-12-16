# GL2 Page-Table Monitor Firmware Interface Specification (ABI v1.1)

This document is the normative specification for the AArch64 Guarded Level 2
(GL2) page-table monitor interface defined in `gl2_ptmon_abi.h`.

The interface is OS-neutral and hardware-neutral: it speaks strictly in
physical frame addresses, AArch64 Stage-1 translation levels (0–3), raw
64-bit descriptor values, and architecture-defined permission fields. It does
not accept OS virtual addresses for RAM or frame-table access and does not
depend on OS-private PTE encodings.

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
    successful `GL2_PT_OP_SWITCH_USER_ROOT` updates the restored `TTBR0_EL1`).
  * Scratch registers `x2`..`x18` are zeroed before `gexit`.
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
| `0x0100`..`0x01FF` | Page-table monitor (`gl2_ptmon_abi.h`, this spec) |

Existing opcode numbers and their argument/return contracts are never
renumbered or changed incompatibly within a major ABI version.

### 1.3 Status codes

| Symbol | Value | Meaning |
| --- | ---: | --- |
| `GL2_PT_OK` | `0` | Operation succeeded |
| `GL2_PT_ERR_PERM` | `-1` | Not in GL2, `HCR_EL2.E2H == 0`, or `SPRR_CONFIG_EL1` not locked |
| `GL2_PT_ERR_IO` | `-5` | Monitor state uninitialized, layout not set, or monitor not active |
| `GL2_PT_ERR_AGAIN` | `-11` | `CMPXCHG_ENTRY` observed slot value != expected |
| `GL2_PT_ERR_ACCES` | `-13` | Validation rule violation, frozen table/slot, or scanner rejection |
| `GL2_PT_ERR_FAULT` | `-14` | Hardware abort or physical address outside managed RAM |
| `GL2_PT_ERR_BUSY` | `-16` | Frame referenced/non-empty/already typed, CPUs unparked, or already active |
| `GL2_PT_ERR_INVAL` | `-22` | Bad argument, alignment, level, index, flags, table attrs, or non-zero page |
| `GL2_PT_ERR_NOSYS` | `-38` | Unsupported opcode, unreserved frame table, or unattached scanner |
| `GL2_PT_ERR_OVERFLOW` | `-75` | Mapping, parent, or root-pin reference count overflow |

---

## 2. Trust Model, Activation Assumptions, and System-Register Scope

### 2.1 Activation trust boundary

* The OS kernel is **trusted until `GL2_PT_OP_ADOPT` completes activation**.
  Prior to activation, the kernel still holds direct write access to its own
  page tables.
* If multiple CPUs have completed `gl2_ftpm_setup` (`setup_cpu_mask` has other
  CPUs set), every other registered CPU **must** enter `GL2_PT_OP_PARK`
  (`0x010B`) before the boot CPU calls `GL2_PT_OP_ADOPT`. The monitor enforces
  that all other CPUs in `setup_cpu_mask` are present in `parked_cpu_mask`
  before starting activation (`-EBUSY` otherwise) and releases them only once
  activation commits `active = 1`.
* Any CPU that has never entered `gl2_ftpm_setup` cannot be observed by the
  monitor; the OS must either activate before bringing secondary CPUs online
  or register every online CPU via `gl2_ftpm_setup` and park them in
  `GL2_PT_OP_PARK`.
* **Post-activation `ADOPT` is forbidden (`-EBUSY`).** After activation, all
  new address spaces and table pages are created from zeroed pages via
  `GL2_PT_OP_RETYPE` and populated via `WRITE_ENTRY` / `WRITE_BATCH`.

### 2.2 TLB invalidation and system-register assumptions

* **TLB invalidation (`TLBI ALLE2IS`):** The monitor verifies `HCR_EL2.E2H == 1`
  (VHE) on entry and executes `dsb ish; tlbi alle2is; dsb ish; isb`. Under
  AArch64 VHE (`E2H=1`), `TLBI ALLE2IS` invalidates all stage-1 translations
  and walk caches in the EL2&0 regime (both EL2 and EL0, all ASIDs) across the
  Inner Shareable domain **regardless of `HCR_EL2.TGE`** (avoiding the
  `TLBI VMALLE1IS` bug where `TGE=0` flushes the EL1&0 guest regime instead).
* **System registers assumed to be closed by register-write mediation:**
  Until privileged system-register writes from normal EL2 are mediated or
  blocked, monitor soundness relies on the following registers not being
  reprogrammed maliciously after activation:
  * `SCTLR_EL1` / `SCTLR_EL2` (`M` must stay enabled; `WXN`/`EE` consistent)
  * `TTBR0_EL1` / `TTBR1_EL1` (kernel must not load an untyped root or the
    monitor's reserved `mon_asid` directly)
  * `TCR_EL1` (`T0SZ`, `T1SZ`, `TG0`, `TG1`, `EPD0`, `EPD1`, `A1`, `IPS`, `HA`,
    `HD` must match the configured translation regime)
  * `MAIR_EL1` (memory attribute indirection must remain coherent)
  * `SPRR_PERM_EL0` (remains unlocked by current `gl2_ftpm_setup`; see §3.1)
  * `HCR_EL2` (hardware-protected to GL2 once GXF is enabled; monitor checks
    `E2H == 1` on entry)
  * `TTBR0_EL1` / `TTBR1_EL1` / `TCR_EL1` VHE redirection from GL2: assumed to
    target the EL2&0 registers under `HCR_EL2.E2H == 1`; **must be verified on
    real hardware**.
* **Non-RAM (MMIO) and DMA/IOMMU scope:**
  * Physical addresses wholly outside `[ram_base, ram_base + ram_size)` are
    assumed to be device MMIO space. Non-executable mappings are permitted so
    device drivers function, provided they do not overlap the monitor carveout,
    frame table, or monitor `TTBR0` tables.
  * **Device registers and IOMMU/DART configuration are out of scope** of this
    CPU stage-1 validator; preventing hostile DMA over RAM or monitor memory
    requires separate IOMMU/DART mediation.

---

## 3. Architectural Model, SPRR Decoding, and Validation Rules

### 3.1 SPRR permission decoding and `SPRR_PERM_EL0` independence

Under Apple SPRR, a leaf descriptor's 4-bit slot index (`0..15`) is formed from
four architecture-defined Stage-1 PTE bits:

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
* **Independence from unlocked `SPRR_PERM_EL0`:** The validator does **not**
  rely on a latched value of `SPRR_PERM_EL0`. Any leaf with `AP[1] == 1`
  (`PTE_AP_EL0`, user-accessible slots) is conservatively treated as **always
  potentially user-writable**, regardless of `SPRR_PERM_EL0`. Consequently:
  * `PT` and `KERNEL_EXEC` frames can never be mapped with `AP[1] == 1`.
  * No leaf can combine `k_exec` with `AP[1] == 1` (W^X).
  * Any `ORDINARY` frame mapped with `AP[1] == 1` increments `w_map_cnt` and
    cannot be retyped to `PT` or `KERNEL_EXEC` until unmapped from userspace.
* **Remaining `SPRR_PERM_EL0` exposure:** If `SPRR_PERM_EL0` remains unlocked
  AND hardware honors `SPRR_PERM_EL0` nibbles even for `AP[1] == 0` slots, a
  hostile kernel could write `ELrw` into a kernel-only slot of `SPRR_PERM_EL0`
  and use `STTR` (or EL0) to write a `PT` or `KERNEL_EXEC` frame. Closing this
  completely requires either locking `SPRR_PERM_EL0` (`LOCK_USER_PERM`),
  mediating writes to `SPRR_PERM_EL0`, or verifying on hardware that
  `SPRR_PERM_EL0` cannot grant access when `AP[1] == 0`.

Architectural `DBM` (PTE bit 51) is also treated as potentially writable:

* `writable = (k_rwx & W) || (pte & PTE_AP_EL0) || (pte & PTE_DBM)`
* `k_exec   = (k_rwx & X)`
* `g_exec   = (g_rwx & X)`

### 3.2 Descriptor bits validated vs. passed through untouched

* **Invalid descriptors (`bit[0] == 0`):**
  * Bits `[63:1]` are software-defined and **passed through untouched**.
* **Table descriptors (`bit[0] == 1`, `bit[1] == 1`, levels 0..2):**
  * Validated: output address `[47:14]`, `[49:48] == 0`, AND **`[63:59] == 0`**
    (`PXNTable[59]`, `UXNTable[60]`, `APTable[62:61]`, `NSTable[63]`).
    *Rationale:* Under Apple SPRR, leaf `(AP[2:1], UXN, PXN)` bits index an
    arbitrary non-monotonic permission table rather than monotonic ARMv8-A
    permissions; hierarchical table overrides cannot be shown to only restrict
    (for example, setting `UXN` on an RO slot could index a kernel-RX slot).
    Non-zero bits `[63:59]` are therefore rejected (`-EINVAL`). The OS kernel
    must emit table descriptors with bits `[63:59] == 0` (relying on leaf
    permissions rather than `PMD_TABLE_PXN` / `PMD_TABLE_UXN` / `APTable`).
  * **Passed through untouched:** software-defined bits `[11:2]` and `[58:52]`.
* **Leaf descriptors (L3 page `bit[1:0] == 0b11`; L2 32 MiB block `bit[1:0] == 0b01`):**
  * Validated: `[1:0]`, `AP[2:1]` (`[7:6]`), output address (`[47:14]` at L3;
    `[47:25]` with `[24:14] == 0` at L2), `[49:48] == 0`, `DBM[51]`,
    `Contiguous[52] == 0`, `PXN[53]`, `UXN[54]`.
  * **Passed through untouched:** software-defined bits **`[58:55]`** and
    **`[63]`**, plus non-permission architectural attributes `AttrIndx[4:2]`,
    `NS[5]`, `SH[9:8]`, `AF[10]`, `nG[11]`, `GP[50]`, and `PBHA[62:59]`.

### 3.3 Exact rule set enforced on every write

1. **Target table slot:** `table_pa` must be 16 KiB aligned, in managed RAM,
   typed `GL2_PT_FRAME_PT`, NOT frozen (`GL2_FR_FROZEN == 0`), NOT a frozen
   monitor-window path slot (`frozen_path[]`), with `frame.pt_level == expected_level`
   and `index < max_entries(expected_level)` (`2` at L0, `2048` at L1..L3).
2. **Table entries (L0..L2, `Valid=1, Type=1`):** `[49:48] == 0` and `[63:59] == 0`;
   target PA must be in RAM and typed `GL2_PT_FRAME_PT` with
   `child.pt_level == parent.pt_level + 1` and `child.pt_root_kind == parent.pt_root_kind`.
   Increments `child.parent_ref_cnt`.
3. **Architectural descriptor legality:** L0/L1 block descriptors and L3
   reserved descriptors (`Valid=1, Type=0`) are rejected (`-EINVAL`).
   `Contiguous` (bit 52) is rejected (`-EINVAL`).
4. **W^X:** No leaf may have both `k_exec` and `writable` (`-EACCES`).
5. **Monitor-owned frames:** No post-activation leaf may map a
   `GL2_PT_FRAME_MONITOR` frame at all (`-EACCES`). During initial activation
   `ADOPT` with `GL2_PT_ADOPT_ALLOW_MONITOR_GL`, pre-existing `N:--` mappings
   of `MONITOR` frames (and `G:RW, N:RO` mappings of the verified `RO_VIEW`
   sub-region) are permitted inside the frozen monitor window.
6. **Page-table frames:** No leaf may map a `GL2_PT_FRAME_PT` frame with
   `writable`, `k_exec`, or `g_exec` (`-EACCES`).
7. **Privileged-executable frames (`KERNEL_EXEC`):**
   * `k_exec` is permitted **only** when the target frame is typed
     `GL2_PT_FRAME_KERNEL_EXEC`.
   * A `KERNEL_EXEC` frame may never have a `writable` mapping (`-EACCES`).
   * `APPROVE_EXEC` requires `w_map_cnt == 0` + `TLBI ALLE2IS` before scanning;
     demotion via `RETYPE(KERNEL_EXEC -> ORDINARY)` requires `x_map_cnt == 0` +
     `TLBI ALLE2IS`.
8. **Ordinary frames:** `k_exec` and `g_exec` are forbidden (`-EACCES`).
   Writable leaves increment `w_map_cnt`.
9. **Non-RAM (MMIO) leaves:** Must not partially overlap RAM (`-EINVAL`), must
   not overlap monitor carveout / frame table / monitor `TTBR0` tables
   (`-EACCES`), and must not set `k_exec` or `g_exec` (`-EACCES`).
10. **L2 32 MiB block leaves:** Validated and reference-counted across all 2048
    covered 16 KiB frames (32 MiB aligned, bits `[24:14] == 0`), with full
    rollback on failure.

---

## 4. Operations

### `0x0100` — `GL2_PT_OP_VERSION`
* **Arguments:** none
* **Returns:** `x0 = GL2_PT_ABI_VERSION` (`0x00010001` for v1.1), `x1 = feature_flags`
  (`L2_BLOCKS`, `BATCH`, `XCHG`, `EXEC_APPROVE`, `READY`, `ACTIVE`,
  `LOCKED_EL1`, `EXEC_REVOKE`, `MON_TTBR0`, `PARK`).

### `0x0101` — `GL2_PT_OP_GET_CAPS`
* **Arguments:** `x1 = cap_id` (`0..7`: `MAX_BATCH`, `GRANULE_SHIFT`,
  `RAM_BASE`, `RAM_SIZE`, `FRAME_TABLE_PA`, `FRAME_TABLE_SIZE`, `MAX_CPUS`,
  `MON_ASID`)
* **Returns:** `x0 = 0, x1 = value`; or `x0 = -EINVAL, x1 = 0`.

### `0x0102` — `GL2_PT_OP_SET_LAYOUT`
* **Arguments:** `x1 = layout_flags` (`user_root_level[1:0]`,
  `kernel_root_level[3:2]`, `GL2_PT_LAYOUT_ASID_IN_TTBR1[4]`), `x2..x5 = 0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `FEAT_READY`, `FEAT_LOCKED_EL1`, `HCR_EL2.E2H == 1`, and
  `!active` (`-EBUSY` once active). Takes no virtual addresses; physical RAM
  and frame-table addresses come exclusively from bootloader-populated `boot`
  info and monitor-owned `TTBR0`.

### `0x0103` — `GL2_PT_OP_ADOPT` (one-shot activation)
* **Arguments:** `x1 = root_pa`, `x2 = flags` (`LEVEL_MASK | KERNEL | PIN_ROOT | ALLOW_MONITOR_GL`)
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:** `SET_LAYOUT` completed, `!active` (returns `-EBUSY` after
  activation), `GL2_PT_ADOPT_KERNEL` set, all other CPUs in `setup_cpu_mask`
  parked in `GL2_PT_OP_PARK` (`-EBUSY` otherwise), `root_level == kernel_root_level`.
* **Semantics:** Verifies the monitor's own upper-half running window
  `[code_base, code_base + carveout_size)` translates at L3 with exact expected
  permissions. Runs 2-pass iterative adopt (Pass 1 holds `PT_LOCK | TYPE_LOCK`
  on every claimed table; per-CPU progress recorded for fault rollback). Freezes
  the monitor window's L3 table page(s) (`GL2_FR_FROZEN`) and ancestor path
  slots (`frozen_path[]`), records `kernel_root_pa`, issues `TLBI ALLE2IS`,
  and commits `active = 1` (waking parked CPUs). All-or-nothing on error or abort.

### `0x0104` — `GL2_PT_OP_RETYPE`
* **Arguments:** `x1 = page_pa`, `x2 = new_type` (`PT` or `ORDINARY`), `x3 = pt_level`, `x4 = pt_flags`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Transitions:**
  * `ORDINARY -> PT`: requires `w_map_cnt == 0`, issues `TLBI ALLE2IS`,
    verifies page is all-zero (read via monitor `TTBR0`), commits `PT`.
  * `PT -> ORDINARY`: requires `!GL2_FR_FROZEN`, `parent_ref_cnt == 0`,
    `root_pin_cnt == 0`, `valid_cnt == 0`; issues `TLBI ALLE2IS`, commits `ORDINARY`.
  * `KERNEL_EXEC -> ORDINARY`: requires `x_map_cnt == 0`; issues
    `TLBI ALLE2IS`, commits `ORDINARY`.

### `0x0105` — `GL2_PT_OP_WRITE_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`

### `0x0106` — `GL2_PT_OP_WRITE_BATCH`
* **Arguments:** `x1 = batch_pa`, `x2 = count` (`1..32`), `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on commit; `x0 = -err, x1 = failed_index` on error
* **Caller buffer access:** Reads `[batch_pa, batch_pa + count * 24)` through
  the monitor's own immutable `TTBR0` physical map after checking every spanned
  frame is in managed RAM and not `GL2_PT_FRAME_MONITOR`, copying into per-CPU
  private `STATE` scratch before validation (anti-TOCTOU). All-or-nothing.

### `0x0107` — `GL2_PT_OP_XCHG_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0, x1 = old_pte` on success; `x0 = -err, x1 = 0` on error

### `0x0108` — `GL2_PT_OP_CMPXCHG_ENTRY`
* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = expected_old`, `x4 = new_pte`, `x5 = expected_level`
* **Returns:** `0, expected_old` on swap; `-EAGAIN, actual_old` on mismatch;
  `-err, 0` on validation error.

### `0x0109` — `GL2_PT_OP_SWITCH_USER_ROOT`
* **Arguments:** `x1 = root_pa`, `x2 = ttbr0_meta` (`ASID[63:48] | CnP[0]`)
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **ASID handling:** Rejects `asid == mon_asid` (`-EACCES`). Supports both
  ASID-in-`TTBR0` (`asid_in_ttbr1 == 0`: loads `ASID | CnP | root_pa` as
  restored `TTBR0_EL1`) and ASID-in-`TTBR1` (`asid_in_ttbr1 == 1`: loads
  `CnP | root_pa` as restored `TTBR0_EL1`, and when `ASID != 0` updates
  `TTBR1_EL1[63:48]` while keeping `TTBR1_EL1[47:0]` locked to `kernel_root_pa`).

### `0x010A` — `GL2_PT_OP_APPROVE_EXEC`
* **Arguments:** `x1 = start_pa`, `x2 = page_count`, `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on success; `x0 = -err, x1 = failed_page_idx` on error
* **Semantics:** Fails closed (`-ENOSYS`) without a scanner. Acquires
  `TYPE_LOCK` in ascending PFN order, verifies `ORDINARY` + `w_map_cnt == 0`,
  issues `TLBI ALLE2IS`, scans each page via monitor `TTBR0`, commits
  `KERNEL_EXEC` all-or-nothing.

### `0x010B` — `GL2_PT_OP_PARK`
* **Arguments:** none (`x1..x5 = 0`)
* **Returns:** `x0 = 0, x1 = 0` once activation completes; `-EBUSY` if already active.
* **Semantics:** Records the calling CPU in `parked_cpu_mask` and waits inside
  GL2 until the boot CPU finishes `GL2_PT_OP_ADOPT` and sets `active = 1`.

---

## 5. Device-Tree Discovery Binding (Hardware-Neutral)

Properties describe what the monitor provides — never a SoC or machine model.

### 5.1 Reserved memory regions (`/reserved-memory`, all `no-map`)
1. `monitor`: fixed 336 KiB region (`CODE`, `STATE`, `RO_VIEW`, `MAILBOX`, `STACKS`).
2. `frame-table`: dynamically sized `ALIGN_UP((ram_size / granule_size) * 8, granule_size)`
   pure-data region outside the CTXR executable window, plus the small
   monitor-owned `TTBR0` table pages (`~64 KiB` for 128 GiB RAM, marked
   `GL2_PT_FRAME_MONITOR`; does not need to be mapped by the OS).

### 5.2 Service node (`/firmware/gl2-ptmon`)
* `compatible = "aurora,gl2-ptmon-v1"`
* `memory-region = <&gl2_monitor>, <&gl2_ptmon_ft>`
* `memory-region-names = "monitor", "frame-table"`
* `aurora,granule-size = <0x4000>`
* `aurora,frame-record-size = <8>`
* `aurora,entry-offsets = <0x0 0x100>`
* `aurora,max-cpus = <32>`
* `status = "okay"`
