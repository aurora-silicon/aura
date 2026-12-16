# GL2 Page-Table Monitor Firmware Interface Specification (ABI v1.0)

This document is the normative specification for the AArch64 Guarded Level 2
(GL2) page-table monitor interface defined in `gl2_ptmon_abi.h`.

The interface is designed to be OS-neutral and hardware-neutral: it speaks only
in physical frame addresses, AArch64 Stage-1 translation levels (0–3), raw
64-bit descriptor values, and architecture-defined permission fields. It does
not expose OS virtual-memory structures or OS-private PTE encodings.

---

## 1. Transport, Calling Convention, and Versioning

### 1.1 Entry mechanism

Calls enter GL2 through the monitor's fixed `genter` entry point (offset
`0x0100` in the monitor `CODE` region) after per-CPU setup (`0x0000`) has
installed the CPU's GL2 stack slot and exception vectors.

* **Input registers:**
  * `x0`: 64-bit opcode
  * `x1`..`x5`: operation arguments `arg0`..`arg4` (unused arguments must be `0`)
* **Output registers:**
  * `x0`: signed 64-bit status (`>= 0` on success, negative `GL2_PT_ERR_*` on error)
  * `x1`: 64-bit auxiliary output (`0` unless explicitly specified by the op)
* **Register preservation:**
  * Callee-saved registers `x19`..`x30` and the caller's GL1 exception context
    are preserved across the call.
  * Scratch registers `x2`..`x18` are zeroed before `gexit`.
* **Faults:**
  * Any synchronous exception taken inside the monitor unwinds to the entry
    frame, releases any locks held by the calling CPU, scrubs `x2`..`x18`, and
    returns `x0 = GL2_PT_ERR_FAULT (-14)`, `x1 = 0`.

### 1.2 Opcode namespaces

The `genter` opcode space is partitioned by service so services evolve
independently without renumbering:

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
| `GL2_PT_ERR_PERM` | `-1` | Caller not in GL2, or `SPRR_CONFIG_EL1` not enabled/locked |
| `GL2_PT_ERR_IO` | `-5` | Monitor state uninitialized or `SET_LAYOUT` not called |
| `GL2_PT_ERR_AGAIN` | `-11` | `CMPXCHG_ENTRY` observed slot value != expected |
| `GL2_PT_ERR_ACCES` | `-13` | Security/validation rule violation or code scanner rejection |
| `GL2_PT_ERR_FAULT` | `-14` | Hardware abort or physical address outside managed RAM |
| `GL2_PT_ERR_BUSY` | `-16` | Frame still referenced/non-empty/already typed, or layout locked |
| `GL2_PT_ERR_INVAL` | `-22` | Bad argument, alignment, level, index, flags, or non-zero page |
| `GL2_PT_ERR_NOSYS` | `-38` | Unsupported opcode, unreserved frame table, or unattached scanner |
| `GL2_PT_ERR_OVERFLOW` | `-75` | Mapping, parent, or root-pin reference count overflow |

---

## 2. Architectural Model and Frame Types

The monitor enforces invariants over a 16 KiB translation granule
(`GL2_PT_PAGE_SHIFT = 14`) and 48-bit physical/virtual addresses:

* Level 0: up to 2 entries (`index` in `[0, 1]`, 128 TiB per entry)
* Level 1: 2048 entries (`index` in `[0, 2047]`, 64 GiB per entry)
* Level 2: 2048 entries (`index` in `[0, 2047]`, 32 MiB per entry; table or 32 MiB block)
* Level 3: 2048 entries (`index` in `[0, 2047]`, 16 KiB page leaf)

Every 16 KiB physical frame in `[ram_base, ram_base + ram_size)` has one
64-bit record in the monitor-private frame table:

| Type | Value | Meaning |
| --- | ---: | --- |
| `GL2_PT_FRAME_ORDINARY` | `0` | Regular RAM; tracks writable leaf mapping count (`w_map_cnt`). |
| `GL2_PT_FRAME_PT` | `1` | Page-table page; carries `level` (0..3), `root_kind` (`USER`/`KERNEL`), `is_root`, `parent_ref_cnt`, `valid_cnt`, and `root_pin_cnt`. |
| `GL2_PT_FRAME_KERNEL_EXEC` | `2` | Scanner-approved privileged code; tracks privileged-executable mapping count (`x_map_cnt`). |
| `GL2_PT_FRAME_MONITOR` | `3` | Monitor-owned carveout (`CODE`, `STATE`, `STACKS`, frame table); never mappable by the OS. |

---

## 3. SPRR Permission Decoding and Validation Rules

### 3.1 SPRR slot index

Under Apple SPRR, a leaf descriptor's 4-bit permission slot index `slot`
(`0..15`) is formed from four architecture-defined Stage-1 PTE permission bits:

```
slot = (AP[2] << 3) | (AP[1] << 2) | (UXN << 1) | (PXN << 0)
```

where `AP[2]` is bit 7 (`PTE_AP_RO`), `AP[1]` is bit 6 (`PTE_AP_EL0`), `PXN` is
bit 53, and `UXN` is bit 54.

The monitor decodes effective permissions directly from the hardware-locked
`SPRR_PERM_EL1` (`s3_6_c15_c1_6`) and `SPRR_PERM_EL0` (`s3_6_c15_c1_5`)
registers (latched at `SET_LAYOUT` after verifying `SPRR_CONFIG_EL1` has
`EN | LOCK_CONFIG | LOCK_KERNEL_PERM` set):

* `nib_el1 = (SPRR_PERM_EL1 >> (slot * 4)) & 0xF` -> privileged normal (`k_rwx`) and guarded (`g_rwx`) permissions
* `nib_el0 = (SPRR_PERM_EL0 >> (slot * 4)) & 0xF` -> unprivileged (`u_rwx`) permissions

The architectural Hardware Dirty Bit Modifier (`DBM`, PTE bit 51) is treated as
potentially writable because hardware with `TCR.HD=1` may clear `AP[2]` on a
write. Effective leaf predicates are:

* `writable = (k_rwx & W) || (u_rwx & W) || (pte & DBM)`
* `k_exec   = (k_rwx & X)`
* `g_exec   = (g_rwx & X)`

### 3.2 Descriptor bits validated vs. passed through untouched

* **Invalid descriptors (`bit[0] == 0`):**
  * Bits `[63:1]` are completely software-defined and **passed through untouched**.
* **Table descriptors (`bit[0] == 1`, `bit[1] == 1`, levels 0..2):**
  * Validated: output address bits `[47:14]` (must be in RAM and typed `PT` of
    `level + 1` and matching `root_kind`), bits `[49:48]` (must be `0`).
  * **Passed through untouched:** software-defined bits `[11:2]` and `[58:52]`,
    and hierarchical restriction attributes (`PXNTable[59]`, `UXNTable[60]`,
    `APTable[62:61]`, `NSTable[63]`). Hierarchical table attributes are never
    relied upon to relax leaf validation.
* **Leaf descriptors (L3 page: `bit[1:0] == 0b11`; L2 32 MiB block: `bit[1:0] == 0b01`):**
  * Validated: `bit[1:0]`, `AP[2:1]` (`[7:6]`), output address (`[47:14]` at L3;
    `[47:25]` with `[24:14] == 0` at L2), `[49:48] == 0`, `DBM[51]`,
    `Contiguous[52] == 0`, `PXN[53]`, `UXN[54]`.
  * **Passed through untouched:** software-defined bits **`[58:55]`** and
    **`[63]`**, and non-permission architectural attributes `AttrIndx[4:2]`,
    `NS[5]`, `SH[9:8]`, `AF[10]`, `nG[11]`, `GP[50]`, and `PBHA[62:59]`.

### 3.3 Exact rule set enforced on every write

1. **Target table slot:** `table_pa` must be 16 KiB aligned, in managed RAM,
   typed `GL2_PT_FRAME_PT`, with `frame.pt_level == expected_level`, and
   `index < max_entries(expected_level)` (`2` at L0, `2048` at L1..L3).
2. **Table entries (L0..L2, `Valid=1, Type=1`):** `[49:48] == 0`; target PA must
   be in RAM and typed `GL2_PT_FRAME_PT` with `child.pt_level == parent.pt_level + 1`
   and `child.pt_root_kind == parent.pt_root_kind`. Increments `child.parent_ref_cnt`.
3. **Architectural descriptor legality:** L0/L1 block descriptors (`Valid=1, Type=0`)
   and L3 reserved descriptors (`Valid=1, Type=0`) are rejected (`-EINVAL`).
   `Contiguous` (bit 52) is rejected (`-EINVAL`) so a single leaf cannot
   extrapolate permissions across adjacent frames via TLB coalescing.
4. **W^X:** No leaf may have both `k_exec` and `writable` (`-EACCES`).
5. **Monitor-owned frames:** No leaf may map a `GL2_PT_FRAME_MONITOR` frame at
   all (`-EACCES`), regardless of permissions. The sole exception is during
   `ADOPT` of a `KERNEL` root with `GL2_PT_ADOPT_ALLOW_MONITOR_GL`, which
   permits pre-existing `N:--` (`k_rwx == 0 && u_rwx == 0 && !dbm`) mappings of
   the monitor's own GL2 window.
6. **Page-table frames:** No leaf may map a `GL2_PT_FRAME_PT` frame with
   `writable`, `k_exec`, or `g_exec` (`-EACCES`). Read-only normal mappings
   (e.g. `G:RW, N:RO`) are allowed.
7. **Privileged-executable frames (`KERNEL_EXEC`):**
   * `k_exec` is permitted **only** when the target frame is typed
     `GL2_PT_FRAME_KERNEL_EXEC` (never `ORDINARY`, `PT`, `MONITOR`, or non-RAM).
   * A `GL2_PT_FRAME_KERNEL_EXEC` frame may never have a `writable` mapping
     (`-EACCES`), and `APPROVE_EXEC` requires `w_map_cnt == 0` plus TLB
     invalidation prior to scanning.
8. **Ordinary frames:** `k_exec` and `g_exec` are forbidden (`-EACCES`).
   Writable leaves increment `w_map_cnt`; non-writable leaves are permitted.
9. **Non-RAM (MMIO) leaves:** Must not overlap managed RAM partially
   (`-EINVAL`), must not overlap the monitor carveout or frame table
   (`-EACCES`), and must not set `k_exec` or `g_exec` (`-EACCES`).
10. **L2 32 MiB block leaves:** Validated and reference-counted across **all
    2048 covered 16 KiB frames** (32 MiB aligned, bits `[24:14] == 0`), with
    all-or-nothing rollback if any covered frame fails validation.

---

## 4. Operations

### `0x0100` — `GL2_PT_OP_VERSION`

* **Arguments:** none
* **Returns:** `x0 = GL2_PT_ABI_VERSION` (`(major << 16) | minor`), `x1 = feature_flags`
* **Preconditions:** Called in GL2. Always callable (even before `SET_LAYOUT` or
  when no frame table is reserved) so the OS can discover support and degrade
  cleanly.
* **Feature bits (`x1`):**
  * `BIT(0)` `GL2_PT_FEAT_L2_BLOCKS`: 32 MiB L2 blocks validated per-frame
  * `BIT(1)` `GL2_PT_FEAT_BATCH`: all-or-nothing `WRITE_BATCH`
  * `BIT(2)` `GL2_PT_FEAT_XCHG`: `XCHG_ENTRY` and `CMPXCHG_ENTRY`
  * `BIT(3)` `GL2_PT_FEAT_EXEC_APPROVE`: `APPROVE_EXEC` has a live code scanner
  * `BIT(4)` `GL2_PT_FEAT_READY`: frame table reserved by loader
  * `BIT(5)` `GL2_PT_FEAT_ACTIVE`: kernel root adopted; enforcement active
  * `BIT(6)` `GL2_PT_FEAT_LOCKED_EL1`: `SPRR_CONFIG_EL1` has `EN | LOCK_CONFIG | LOCK_KERNEL_PERM`

### `0x0101` — `GL2_PT_OP_GET_CAPS`

* **Arguments:** `x1 = cap_id` (`GL2_PT_CAP_*`, `0..6`)
* **Returns:** `x0 = 0`, `x1 = capability_value`; or `x0 = GL2_PT_ERR_INVAL`, `x1 = 0`
* **Preconditions:** Monitor state initialized (`GL2_PT_STATE_MAGIC`). Callable
  before activation to verify physical geometry against device tree.

### `0x0102` — `GL2_PT_OP_SET_LAYOUT`

Explicit one-time layout registration from the OS to the monitor prior to
activation.

* **Arguments:**
  * `x1 = phys_map_va_base`: virtual address at which the OS linear/direct map
    maps `ram_base` (16 KiB aligned, non-zero)
  * `x2 = frame_table_va`: virtual address at which the OS mapped the reserved
    frame-table carveout with `G:RW, N:--` (16 KiB aligned, non-zero)
  * `x3 = layout_flags`: bits `[1:0]` = `user_root_level` (0..3), bits `[3:2]`
    = `kernel_root_level` (0..3), bits `[63:4]` = `0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:**
  * `GL2_PT_FEAT_READY` (frame table reserved) — else `-ENOSYS`.
  * `GL2_PT_FEAT_LOCKED_EL1` (`SPRR_CONFIG_EL1` locked) — else `-EPERM`.
  * Monitor not yet active (`!active`) — else `-EBUSY` (layout is immutable
    once the kernel root has been adopted).
* **Postconditions:** Latches `phys_map_va_base`, `frame_table_va`, root
  levels, and hardware `SPRR_PERM_EL1`/`SPRR_PERM_EL0`.

### `0x0103` — `GL2_PT_OP_ADOPT`

Adopt an existing page-table tree rooted at `root_pa`.

* **Arguments:**
  * `x1 = root_pa`: physical address of the root table (16 KiB aligned, in RAM)
  * `x2 = flags`: `GL2_PT_ADOPT_LEVEL_MASK | GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT | GL2_PT_ADOPT_ALLOW_MONITOR_GL`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions:**
  * `SET_LAYOUT` completed (`layout_set == 1`) — else `-EIO`.
  * If `!active` (first adoption / activation): `GL2_PT_ADOPT_KERNEL` must be
    set, and the monitor first walks `root_pa` at `frame_table_va` to verify
    every page translates to `[frame_table_pa, +frame_table_size)` with `G:RW`
    and `N:--` (`k_rwx == 0 && u_rwx == 0 && !dbm`).
  * `root_level` must match configured `kernel_root_level` / `user_root_level`.
  * `GL2_PT_ADOPT_ALLOW_MONITOR_GL` is only valid with `GL2_PT_ADOPT_KERNEL`.
* **Semantics:** Two-pass iterative walk (bounded 4-level cursor, ~96 B stack):
  Pass 1 discovers and types every table page (`ORDINARY` with `w_map_cnt == 0`
  -> `PT`), preventing shared/cyclic tables and ensuring any leaf mapping a PT
  page writable is caught in Pass 2 regardless of VA order. Pass 2 validates
  all leaves (L3 pages and L2 32 MiB blocks) and populates reference counts and
  `valid_cnt`. **All-or-nothing:** any violation rolls back every leaf
  refcount and reverts every table page to `ORDINARY`. On success, flushes
  TLBs and marks `active = 1`.

### `0x0104` — `GL2_PT_OP_RETYPE`

Transition a single 16 KiB RAM frame between `ORDINARY` and `PT`.

* **Arguments:**
  * `x1 = page_pa` (16 KiB aligned, in RAM)
  * `x2 = new_type` (`GL2_PT_FRAME_PT` or `GL2_PT_FRAME_ORDINARY`)
  * `x3 = pt_level` (`0..3` when `new_type == PT`; `0` when `ORDINARY`)
  * `x4 = pt_flags` (`GL2_PT_RETYPE_KERNEL | GL2_PT_RETYPE_IS_ROOT` when `PT`; `0` when `ORDINARY`)
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Preconditions & rules:**
  * `ORDINARY -> PT`: frame must be `ORDINARY` with `w_map_cnt == 0`; if
    `IS_ROOT`, `pt_level` must match the configured root level. Monitor issues
    broadcast TLB invalidation, verifies all 2048 64-bit words are zero, then
    commits `PT`.
  * `PT -> ORDINARY`: frame must be `PT` with `parent_ref_cnt == 0`,
    `root_pin_cnt == 0`, and `valid_cnt == 0`. Monitor issues broadcast TLB
    invalidation (flushing stale walk-cache entries), then commits `ORDINARY`.
  * Cannot retype `MONITOR` or `KERNEL_EXEC`, nor transition directly to
    `KERNEL_EXEC` (must use `APPROVE_EXEC`).

### `0x0105` — `GL2_PT_OP_WRITE_ENTRY`

Validate and write a single 64-bit descriptor into a typed page-table page.

* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Semantics:** Acquires `PT_LOCK` on `table_pa`, validates `new_pte` and
  acquires target refs per §3.3, atomically stores `new_pte`, updates
  `valid_cnt`, releases displaced `old_pte` refs, unlocks `table_pa`.

### `0x0106` — `GL2_PT_OP_WRITE_BATCH`

Validate and apply up to `GL2_PT_MAX_BATCH` (`32`) descriptor writes
**all-or-nothing**.

* **Arguments:** `x1 = batch_pa`, `x2 = count` (`1..32`), `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on commit; `x0 = -err, x1 = failed_index` on error
* **Semantics:** Rejects `batch_pa` overlapping any `MONITOR` frame. Copies
  descriptors into per-CPU private `STATE` scratch (anti-TOCTOU). Acquires
  `PT_LOCK` on every unique touched table page in strictly ascending PFN order
  (deadlock-free). Validates and applies entries `0..count-1`; if entry `i`
  fails, restores slots `i-1..0` in strict reverse order, releases acquired
  refs, and unlocks. Only after all `count` entries succeed are displaced
  `old_pte` refs released.

### `0x0107` — `GL2_PT_OP_XCHG_ENTRY`

Atomically validate and exchange one descriptor, returning the previous value.

* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = new_pte`, `x4 = expected_level`
* **Returns:** `x0 = 0, x1 = old_pte` on success; `x0 = -err, x1 = 0` on error

### `0x0108` — `GL2_PT_OP_CMPXCHG_ENTRY`

Atomically compare-and-exchange one descriptor (used e.g. for AF/dirty updates).

* **Arguments:** `x1 = table_pa`, `x2 = index`, `x3 = expected_old_pte`, `x4 = new_pte`, `x5 = expected_level`
* **Returns:**
  * Match + valid `new_pte`: `x0 = 0`, `x1 = expected_old_pte`
  * Mismatch: `x0 = GL2_PT_ERR_AGAIN (-11)`, `x1 = actual_observed_pte` (slot untouched)
  * Validation/argument error: `x0 = -err`, `x1 = 0` (slot untouched)

### `0x0109` — `GL2_PT_OP_SWITCH_USER_ROOT`

Validate and load a new lower-VA (`TTBR0_EL1`) table root.

* **Arguments:**
  * `x1 = root_pa` (16 KiB aligned, in RAM)
  * `x2 = ttbr0_meta`: ASID in bits `[63:48]`, `CnP` in bit `0`; bits `[47:1]` must be `0`
* **Returns:** `x0 = 0` or negative error, `x1 = 0`
* **Semantics:** Lock-free CAS verifies `root_pa` is typed `PT` with
  `root_kind == USER`, `is_root == 1`, `pt_level == user_root_level`, and
  increments `root_pin_cnt`. Writes `TTBR0_EL1` + `ISB`, then decrements
  `root_pin_cnt` on this CPU's previous user root.

### `0x010A` — `GL2_PT_OP_APPROVE_EXEC`

Scan and promote a contiguous physical range from `ORDINARY` to `KERNEL_EXEC`.

* **Arguments:** `x1 = start_pa` (16 KiB aligned), `x2 = page_count` (`>= 1`), `x3 = flags` (`0`)
* **Returns:** `x0 = 0, x1 = 0` on success; `x0 = -err, x1 = failed_page_index` on error
* **Semantics:** Fails closed (`-ENOSYS`) if no instruction scanner is wired.
  Acquires `TYPE_LOCK` across `[base_pfn, base_pfn + page_count)` in ascending
  PFN order, verifying every page is `ORDINARY` with `w_map_cnt == 0`. Issues
  broadcast TLB invalidation before scanning (eliminates TOCTOU). Invokes the
  instruction scanner on every page; **all-or-nothing** — if any page fails,
  all frames remain `ORDINARY`. Otherwise commits `KERNEL_EXEC` across the range.

---

## 5. Concurrency Contract

* Each 64-bit frame record carries two independent lock bits:
  `PT_LOCK` (bit 3, PTE edits in a `PT` page) and `TYPE_LOCK` (bit 4, frame
  type transitions).
* Lock ordering is a strict DAG (`PT_LOCK` in ascending PFN order -> wait for
  `TYPE_LOCK` on target frame; `TYPE_LOCK` holders never acquire `PT_LOCK`
  except single-frame `PT -> ORDINARY` holding no other lock), so concurrent
  calls across CPUs cannot deadlock.
* Writes to disjoint PT pages and `SWITCH_USER_ROOT` run fully in parallel
  without a global lock.
* `SET_LAYOUT` and `ADOPT` serialize against each other; all other operations
  require `active == 1`.

---

## 6. Device-Tree Discovery Binding (Hardware-Neutral)

This section describes the device-tree representation in a form suitable for a
mainline DT schema binding (`Documentation/devicetree/bindings/firmware/`).
Properties describe what the firmware monitor provides — never a SoC or
machine model.

### 6.1 Reserved memory regions

Two `no-map` regions under `/reserved-memory`:

1. **Monitor core carveout** (`monitor`): fixed-layout 336 KiB region holding
   `CODE` (64 KiB, `G:RX N:--`), `STATE` (64 KiB, `G:RW N:--`), `RO_VIEW`
   (64 KiB, `G:RW N:RO`), `MAILBOX` (16 KiB, `G:RW N:RW`), and `STACKS`
   (128 KiB, `G:RW N:--`).
2. **Frame-table carveout** (`frame-table`): dynamically sized at boot to
   `ALIGN_UP((ram_size / granule_size) * frame_record_size, granule_size)` in
   regular RAM (pure data, mapped by the OS with `G:RW N:--`).

### 6.2 Firmware service node

Placed under `/firmware`:

* `compatible`: `"aurora,gl2-ptmon-v1"` (protocol version; no chip/board ID)
* `memory-region`: two phandles referencing the `no-map` reserved-memory nodes
* `memory-region-names`: `"monitor"`, `"frame-table"`
* `aurora,granule-size`: `<0x4000>` — translation granule in bytes enforced by
  the monitor
* `aurora,frame-record-size`: `<8>` — size in bytes of each frame-table entry
* `aurora,entry-offsets`: `<0x0 0x100>` — byte offsets of `[setup, call]`
  entries inside the `"monitor"` region
* `aurora,max-cpus`: `<32>` — maximum CPU stack slots provided by `"monitor"`
* `status`: `"okay"`

### 6.3 Example DTS

```dts
/ {
	reserved-memory {
		#address-cells = <2>;
		#size-cells = <2>;
		ranges;

		gl2_monitor: gl2-monitor@1000000000 {
			reg = <0x10 0x00000000 0x0 0x00054000>;
			no-map;
		};

		gl2_ptmon_ft: gl2-ptmon-frame-table@1004000000 {
			reg = <0x10 0x04000000 0x0 0x04000000>;
			no-map;
		};
	};

	firmware {
		gl2-ptmon {
			compatible = "aurora,gl2-ptmon-v1";
			memory-region = <&gl2_monitor>, <&gl2_ptmon_ft>;
			memory-region-names = "monitor", "frame-table";
			aurora,granule-size = <0x4000>;
			aurora,frame-record-size = <8>;
			aurora,entry-offsets = <0x0 0x100>;
			aurora,max-cpus = <32>;
			status = "okay";
		};
	};
};
```

### 6.4 OS Discovery and Activation Sequence

1. Match `/firmware/gl2-ptmon` via `compatible = "aurora,gl2-ptmon-v1"`.
2. Resolve `"monitor"` and `"frame-table"` via `memory-region-names` and check
   that both regions are `no-map` and aligned to `aurora,granule-size`.
3. Map `"monitor"` and `"frame-table"` (`G:RW, N:--`), initialize each CPU's
   GL2 stack slot via the `setup` entry, and lock `SPRR_CONFIG_EL1`
   (`EN | LOCK_CONFIG | LOCK_KERNEL_PERM`).
4. Invoke `GL2_PT_OP_VERSION` (`0x0100`); verify major version `1` and check
   `GL2_PT_FEAT_READY` and `GL2_PT_FEAT_LOCKED_EL1` (degrade cleanly if absent).
5. Invoke `GL2_PT_OP_GET_CAPS` (`0x0101`) to cross-check `ram_base`, `ram_size`,
   `frame_table_pa`, `frame_table_size`, `granule_shift`, `max_batch`, and
   `max_cpus` against DT and hardware state.
6. Invoke `GL2_PT_OP_SET_LAYOUT` (`0x0102`) with the OS direct physical-map VA
   base, `frame_table_va`, and root table levels.
7. Invoke `GL2_PT_OP_ADOPT` (`0x0103`) on the kernel table root with
   `GL2_PT_ADOPT_KERNEL | GL2_PT_ADOPT_PIN_ROOT | GL2_PT_ADOPT_ALLOW_MONITOR_GL`
   to verify the frame-table mapping and activate enforcement.
