# SPRR and GL2 host checks

Run `sh tests/run-gl2-lean.sh` from the Aura root with Lean 4.37.1 (including
CaDiCaL), a Linux host C compiler with POSIX threads and barriers, curl and
sha256sum. Elan can select the toolchain from this directory. Lean uses
only its standard library. The default run keeps build products in a
temporary directory. Set `LEAN` to an absolute Lean executable path if the
toolchain bundles a Clang that would shadow the system compiler.

By default the script downloads just the Linux SPRR header at
`a0eb3957533040655a301da61d3b9896b6d1b7a1` and verifies its SHA-256.
To test an updated Linux checkout or run offline, use an absolute path.

```sh
LINUX_SPRR_HEADER="$linux/arch/arm64/include/asm/apple_sprr.h" sh tests/run-gl2-lean.sh
```

## What is proved

* **Registers** proves the masked 64-bit validator equivalent to the individual
  slot rules in the [ABI](../../src/gl2_ptmon_abi.md). It checks the Linux
  defaults and shows that any finite sequence of modeled user writes from
  either JIT mode stays within those modes.
* **Leaves** proves the Stage-1 slot layout, lookup arithmetic and permission
  gates for page-table and kernel-executable frames. **Protection** combines
  those gates with the user register policy. For any permitted user table, an
  admitted leaf has no user, kernel or guarded write permission and DBM is
  clear. Slot 9 may still give EL0 execute-only access.
* **RefCounts** proves that replacing a packed count preserves metadata in
  all three frame layouts and that a bounded increment can be undone.
* **Frames** proves exact ordinary-frame writable reference counts across
  arbitrary finite sequences of single-slot exchanges from an exact state.
  Failed operations preserve the state. **Reuse** connects the Stage-1 L3
  fast path to this accounting model. With exchange outcomes fixed, disabling
  reuse gives the same final accounting. Equal return status also requires
  room for the slow path's temporary reference.
* **Retype** characterizes success and refusal of standard 16 KiB PT and
  S2_PT promotions and demotions, including KERNEL_EXEC reclamation.
  A protected record stays unchanged across any sequence of these RETYPE
  requests. The requests cannot themselves remove references or pins.
* **AdoptTables** proves that the postorder cleanup visits exactly the
  successfully claimed preorder prefix, even if a table is encountered twice.
  Publishing drops both locks and preserves other metadata. Exact rollback
  requires that eligible ordinary records initially have zero reserved bits.
* **AdoptLeaves** proves that replay in forward order restores the initial
  leaf types and counts, including repeated aliases and the acquired part
  of a failing block. The rollback budget counts completed descriptors
  before expanding their frames.
* **Lifecycle** connects the alias counts to RETYPE and combines both
  ADOPT passes for single-frame leaves. A writable alias prevents promotion.
  Refusal restores the modeled table and data records. Activation requires
  unique eligible table frames, a complete leaf walk and a successful final
  check. An active walk cannot contain both writable and kernel-executable
  aliases of one data frame.

## Concurrent operations

* **FrameCAS** models one iteration of a packed frame-word compare-exchange
  loop. A stale CAS cannot overwrite a newer word. Releases can still
  decrement a locked count. Unlock on refusal preserves those decrements.
* **ConcurrentRefs** counts reserved, installed and retiring writable
  references over arbitrary finite interleavings on one ordinary frame.
  A zero count captured by TYPE_LOCK excludes all three until unlock.
* **Translations** keeps pending walks, cached writable translations and
  outstanding stores separate from reference counts. The `drain_boundary`
  example reaches zero references with a pending store. Under the global
  invalidation contract below, the frame stays clear of these accesses from
  synchronization through inspection and successful publication. Aborting
  and unlocking requires a fresh synchronization for the next attempt.
* **Handoff** tracks each removed PTE by its position in coherence order.
  A successful release decrement publishes the preceding store. An acquiring
  lock imports that lower bound across any number of intervening atomic
  read-modify-write operations on the same frame word. A plain store of the
  same bits need not preserve the bound. These are release-sequence and
  ordinary coherence rules assumed by the model.
* **Invalidation** replaces the single global synchronization step with
  per-CPU histories. A racing walk can refill a translation after delivery
  of an invalidation. Settling that walk still leaves stores to drain.
  `run_refines` proves that the completion and coverage obligations suffice
  for the earlier trace theorem, including failed attempts and retries.
* **Barriers** proves the decoder accepts exactly the required instruction
  words in order and distinguishes local from broadcast scope.
  **Completion** combines the broadcast classifier, one handoff per removed
  PTE and the hardware contract. With a zero count under the lock,
  `drained` establishes the precondition for inspecting the frame.
* **RootPins** tracks active, pending and retiring 16 KiB user roots across
  CPUs, including exact-root reuse and rejection after pin acquisition.
  Each CPU's held roots stay pinned through any steps of other CPUs.
* **Ordering** connects these invariants to packed counts and the RETYPE
  decision. For the two-call race below, `serializable` proves that every
  completed schedule yields one of the two serial results. `both_orders`
  exhibits a schedule for each. Scheduling and CAS retries need not be fair.

## AArch64 checks

Run these independently from the Aura root. CI runs all three.

```sh
sh tests/run-gl2-lean.sh --monitor
sh tests/run-gl2-herd.sh
sh tests/run-gl2-isla.sh
```

The first command adds a forced rebuild of `build/gl2_ptmon_blob.bin` with
the Makefile's Clang settings. It requires Clang, LLVM, LLD and Python 3.
[Blob.lean](Blob.lean) uses the zero-based linker layout and symbol bounds
from `llvm-nm` to read instruction words directly from the linked image.
It checks all TLBI windows in nine named functions, including RETYPE and
APPROVE_EXEC. The broadcast form requires `DSB ISH`, `TLBI ALLE2IS`,
`TLBI ALLE1IS`, `DSB ISH`, `ISB`. The local form requires `DSB NSH`,
`TLBI ALLE2`, `DSB NSH`, `ISB`. The four-site minimum in RETYPE is a
regression check for Clang 18 and 23. Recheck the call paths if a compiler
merges sites or outlines a helper. The checker also looks for the expected
64-bit LSE operations and DMB ISH in selected functions. Opcode presence
does not establish operand identity, control flow or which sites execute.

[Blob.lean](Blob.lean) then calls [BinVerify.lean](BinVerify.lean), which
decodes and runs the linked AArch64 instructions directly under the
semantics in [AArch64.lean](AArch64.lean), independent of compiler
register allocation or instruction scheduling:

* **`gl2_pt_do_at_exec`** (assembly not compiled in the host build):
  all-paths symbolic exploration plus 32 concrete runs check that every
  `MSR` to `VTCR_EL2`, `VTTBR_EL2`, `HCR_EL2` and `PAN` is followed by
  `ISB` before any `AT`, every `AT` is followed by `ISB` before reading
  `PAR_EL1`, and every return path restores `HCR_EL2`, `PAN`, `VTTBR_EL2`
  and `VTCR_EL2` to their entry values with a trailing `ISB`.
* **`gl2_pt_set_user_perm` and `gl2_pt_set_hcr`**: symbolic path checks
  (314 guard and policy negations for `SET_USER_PERM`; 264 guard and
  guest-policy negations for `SET_HCR`, forbidding both `HCR_EL2` and
  `VBAR_EL1` writes on every rejected path, plus positive value runs
  checking that `SPRR_PERM_EL0` and `HCR_EL2` write `x2`) and concrete
  binary runs (852 and 4,276, including `VBAR_EL1` value and guest-VBAR
  checks).
* **`gl2_pt_t0sz_valid_for_level`, `gl2_pt_t0sz_valid_for_granule`,
  `gl2_pt_validate_vtcr` and `gl2_pt_decode_leaf_geom`**: concrete AArch64
  execution of the linked machine code (including `.rodata` table loads
  for VTCR) checks 3,250 T0SZ, 16,576 VTCR and 15,925 leaf-geometry inputs
  against the proved specifications in [TCR.lean](TCR.lean) and
  [VTCR.lean](VTCR.lean).
* **Entry, return and abort stubs (`gl2_ftpm_entry`, `gl2_ftpm_abort` and
  the exit path)**: all-paths symbolic exploration verifies `DAIFSet #0xf`
  first on entry, frame-live sentinel setup and clearing (`[sp, #8] = 0`),
  GL1 exception register save/restore, scrubbing of scratch registers
  `x2`–`x18` on normal return (`x1` is the auxiliary return value) and
  `x1`–`x18` on abort return, `ISB` before `GEXIT`, and stack-bounds checks
  on abort. It also scans every sized C function in the image (all sized
  text symbols in `llvm-nm`) for unexpected writes to GL1 return registers.

The second command requires [herdtools7 7.59](https://github.com/herd/herdtools7/tree/7.59)
(`opam install herdtools7.7.59`). It uses the bundled
[Arm application memory model](https://github.com/herd/herdtools7/blob/7.59/herd/libdir/aarch64.cat).
The first three [litmus tests](litmus) ask whether an ordinary load can still read
the old PTE after a successful handoff. The frame starts with one reference
(bit 11). CASL drops it and CASA acquires the type lock (bit 5).

* `direct` isolates the release/acquire pair. The runner also relaxes each
  operation separately and requires a stale observation to become possible.
* `relay` inserts a relaxed CAS on another bit of the same frame word.
* `exchange` includes the SWPAL used by XCHG_ENTRY and the DMB ISH after
  the APPROVE_EXEC lock. The final load is an observation probe.

All three unmodified tests require the stale observation to be forbidden.
These ordinary-memory probes use no translation events.

### Translation ordering

The other three tests enable [VMSA simulation](https://diy.inria.fr/vmsa/description.html)
with fatal synchronous faults. Each runs with an unmap and with a change
from writable to read-only. The inspection alias `z` maps the same physical
page as `x` and stays read-only. Each filter must leave witnesses.

* `inspect` removes write permission, issues the two broadcast TLBIs between
  full barriers, then reads through `z`. When a remote store through `x`
  takes effect, the inspection must see it.
* `remote` splits removal and inspection across CPUs. The displacing CPU
  exchanges the PTE and releases the last reference. The inspecting CPU
  acquires the type lock and invalidates. A third CPU stores through `x`.
  Both CAS operations and the store must succeed for the case to count.
* `walk` publishes a flag after invalidation. A remote CPU observes it,
  executes DSB and ISB, then attempts a store through `x`. The store must
  take a translation fault after unmapping or a permission fault after
  write protection.

Each local-TLBI control leaves the barriers in place and must admit the
previously forbidden outcome. Removing either DSB in the two-CPU unmap
inspection must also admit it. These 14 checks plus the five ordinary
memory checks give 19 observations. The model flags the shareability
argument of DMB ISH in the exchange and remote tests as deprecated.
They retain the instruction emitted by the monitor.

[TranslationOrder.lean](TranslationOrder.lean) formalizes the relevant
[TLBI pair enumeration](https://github.com/herd/herdtools7/blob/7.59/herd/libdir/enumerations.cat)
and [ordered-before rules](https://github.com/herd/herdtools7/blob/7.59/herd/libdir/aarch64.cat).
If an implicit descriptor read uses a write older than the PTE removal,
putting the covered TLBI first in the pair would form a cycle. The other
orientation orders the translated remote store before the subsequent
inspection or flag publication. Reading a coherence predecessor of that
store would also form a cycle. A later overwrite can have the same data
bits, so the proof distinguishes write events by their identity.

[ReleaseOrder.lean](ReleaseOrder.lean) derives the removal-to-TLBI order
through a CASL, zero or more successful intervening read-modify-write
operations and a CASA followed by a full DSB. Every reads-from hop in
this proof crosses CPUs. The graph, including the actual reads-from
edges, translation scope and program order, is an input. The proofs
assume the model's external visibility condition. The subset of rules
was transcribed by hand. The tests run the published model separately.

Herdtools7 7.59 uses [one translation context](https://github.com/herd/herdtools7/blob/7.59/herd/libdir/aarch64util.cat)
and [matches both all-address operations to every symbolic PTE](https://github.com/herd/herdtools7/blob/7.59/herd/machAction.ml#L594-L623).
It [groups ISH and NSH full barriers together](https://github.com/herd/herdtools7/blob/7.59/herd/libdir/aarch64fences.cat).
The tests distinguish broadcast from local TLBI. They cannot check which
EL1 or EL2 entries a VHE system covers, actual shareability domains,
multilevel walks, or combined guest Stage 1 and Stage 2 translation.
The binary check independently requires both broadcast instructions.

### Multilevel walks and VHE

The third command requires [Isla](https://github.com/rems-project/isla) at
`e9b5d945`, Z3 4.12.6, the `armv9p4.ir`
[snapshot](https://github.com/rems-project/isla-snapshots/tree/d8b31014643035a3b11071e56ef30001de3f52ab)
and the [Arm system models](https://github.com/rems-project/system-semantics-arm-axiomatic-models)
at `b8832959`. Set `ISLA_DIR`, `ISLA_IR` and `ISLA_MODELS` to these, and
`ISLA` to the `isla-axiomatic` binary if it is not on `PATH`. The
[workflow](../../.github/workflows/gl2-lean.yml) lists the exact steps.
Isla executes the instructions against the Sail Armv9.4-A specification,
including the full four-level walk, and checks the candidate executions
against `aarch64_mmu_strong_ETS.cat`.

In each [test](isla) CPU 0 runs at EL2, clears one descriptor, issues
the monitor's broadcast window and then publishes a flag. CPU 1 runs at
EL2, or at EL1 in the guest test. It reads the flag, executes DSB and ISB, and loads through the removed
mapping. Reading the old data after seeing the flag must be forbidden.

* `host` clears the level-3 descriptor with HCR_EL2.E2H and TGE set, so
  the walk uses the VHE host regime.
* `parent` clears the level-2 table descriptor instead and leaves the old
  level-3 descriptor in memory. The solver chooses addresses that keep the
  flag in a different 2 MiB region.
* `guest` runs CPU 1 at EL1 with E2H and VM set and clears the level-3
  Stage-2 descriptor. It takes several minutes and runs only with
  `--guest`, without controls. In one manual run the local-TLBI control
  admitted the stale read after 28 minutes. The fault control did not
  finish in that time, so reachability of the guest fault is unchecked.

For the other two tests the runner derives three controls. A local TLBI and no TLBI
must each admit the stale read. With the broadcast in place, the load must
be able to reach the fault handler, which shows the forbidden verdict is
not vacuous. The runner fails on an error, a missing verdict or a timeout.

Isla supports only a 4 KiB granule, so these tests use a different walk
geometry from the monitor. [Walk.lean](Walk.lean) covers the 16 KiB
geometry separately. The model records the regime of each TLBI but its
ordering rules do not use it. With ALLE2IS removed and ALLE1IS kept, the
host test is still forbidden. These tests therefore cannot show that
either instruction alone is needed or sufficient for a regime.
[Regimes.lean](Regimes.lean) states that scope from the Arm register
descriptions instead.

### Walks, regimes and HCR_EL2

* **Walk** models the standard 16 KiB Stage-1 walk, including the
  two-entry L0, table checks, L3 pages and 32 MiB L2 blocks. A walk is a
  list of descriptor reads that need not come from one memory state. If a
  walk reached a writable frame and the descriptor image after revocation
  no longer maps it, at least one descriptor the walk read differs from
  the image in its translation effect. A change to another bit, such as
  the access flag, does not count.
* **Regimes** states which cached entries each decoded TLBI must cover in
  the VHE host and guest regimes. With E2H set, the broadcast window covers
  every entry in the issuing CPU's shareable domain and security state.
  The stated scope does not select by ASID, VMID, level or TGE. Each entry is matched
  by exactly one of the two instructions, so dropping either loses the
  host or the guest entries. The local window covers only host entries on
  the issuing CPU.
* **HCR** models the monitor's HCR_EL2 policy for one CPU: the host
  baseline captured by ARM_CPU, SET_HCR, guest entry and exit, the
  Stage-2 maintenance window and AT_EXEC. From an accepted baseline, E2H
  stays set in the current register value after any sequence of these
  events, including the temporary values, and each internal window
  restores the saved value.
* **Revocation** combines these with the ordering proofs for host
  Stage-1 walks. Guest walks are not covered. Take a remote
  store that used a writable walk the post-revocation image no longer
  permits. For each differing descriptor, the caller supplies the removing
  write, ordered before the leading DSB directly or through the frame-word
  handoff, and an executed broadcast TLBI whose scope includes the walk's
  read. Then the inspection after the trailing DSB cannot read a value
  older than that store. The E2H premise comes from the HCR schedule and
  the choice of instruction from the regime proof.

### 16 KiB translation controls and multi-level walks

* **VTCR** models `gl2_pt_validate_vtcr` for the 16 KiB Stage-2 granule
  (`TG0 = 0b10`, `PS ≤ 48`-bit, `SL0 ≠ 0b11`, `T0SZ ∈ [16, 48]`). It proves
  the exact acceptance conditions, the complete `(SL0, T0SZ) → (level, pages)`
  table (`pages ∈ {1, 2, 4, 8, 16}` at L1–L3, never L0), and that the
  validated concatenated root span covers the full `2^(64 - T0SZ)` IPA space.
* **TCR** models `TG0` granule encoding/decoding, `gl2_pt_t0sz_valid_for_level`
  and `gl2_pt_t0sz_valid_for_granule` across 16 KiB, 4 KiB and 64 KiB user
  tables, `gl2_pt_decode_leaf_geom`, and the FULL-mode `gl2_pt_set_tcr`
  granule/EPD0 gate. It proves unique start-level partitioning (including
  16 KiB L0 2-entry walks at `T0SZ = 16` and 3-level L1 walks at
  `T0SZ ∈ [17, 27]`), unconditional rejection of `GL2_PTE_CONT` (bit 52),
  high OA bits `[49:48]` and L0/L1 leaves (including L1 1 GiB blocks),
  16 KiB output alignment and frame counts, and that in the model clearing
  `EPD0` always matches the pinned user root's granule even after an
  intervening `EPD0 = 1` update changes the live `TG0` (the model leaves
  the pinned granule and root unchanged across calls).
* **MultiWalk** extends 16 KiB Stage-1 walks to variable start levels
  `0..3` (covering 3-level 47-bit Apple Silicon walks as well as 4-level
  walks) and models 16 KiB Stage-2 concatenated-root walks (`1..16` root
  pages at L1–L3). It proves root index bounds stay inside the pinned
  concatenated span for every in-range IPA, excludes L0/L1 blocks and
  bit-52 leaves, and proves the descriptor-change lemma for both Stage-1
  variable-start walks and Stage-2 walks.

## What is tested

[Vectors.lean](Vectors.lean), [LifecycleVectors.lean](LifecycleVectors.lean),
[OrderingVectors.lean](OrderingVectors.lean) and [GranuleVectors.lean](GranuleVectors.lean)
supply inputs and expected outputs to
[compare.c](compare.c). The host build includes the monitor source directly
to exercise its static functions. The Linux header supplies the actual
constants and sanitizer. The adapter stubs the unrelated system register
read and dependent architecture includes. No hardware registers are read.

The first 2,677 rows cover Linux defaults, 512 register cases, 512 leaf cases
(all slots, selected permission nibbles and DBM values), 1,216 reuse cases,
240 packed counter cases and 196 consecutive calls to `gl2_pt_xchg_entry`.
The last trace checks old descriptors, counts for both data frames and
reuse decisions after each exchange.

The next 6,419 rows call the C entry points directly.

* 1,230 RETYPE cases compare status, packed frame state and lock cleanup.
  They vary levels, flags, count and metadata bits, a nonzero final page
  word, SART overlap and GPU firmware reservations.
* 5,189 ADOPT cases compare status, activation, root address, progress flag
  and frame records. Five stop at successive table claims. The others
  enumerate every four-leaf combination of read, write and execute on two
  data frames in two sibling L3 tables, with and without root pinning and
  a forced late refusal. An oversized synthetic power-domain inventory
  requests that refusal during DMA finalization. Earlier leaf conflicts
  still stop the walk first. The fixture has no monitor window or devices.

The next 267 rows use [ordering.h](ordering.h).

* 216 root switches across two logical CPUs check counts at the TTBR0 write
  callback and after return, including reuse, invalid roots and invalid T0SZ.
* Six releases exercise a live type lock. Twelve promotions check the
  locked frame at global invalidation. For a dirty case the callback makes
  a write visible to the subsequent zero-page scan.
* 32 three-frame APPROVE_EXEC cases check lock coverage, global invalidation,
  scanner order, failure index and cleanup. The scanner is a test callback.
* One row gives both allowed outcomes for 512 two-thread trials. CPU 0
  installs a writable mapping while CPU 1 tries to promote the same initially
  zero frame to a user L3 table. The test checks both return values, the PTE
  and the frame word. The scheduler need not exercise both orders.

The next 96 rows check the HCR gates. Each row calls `gl2_pt_set_hcr`
and `gl2_pt_at_exec` with two words and compares acceptance with the Lean
predicates. The fixture checks that only an accepted call reaches the
register or translation callback and that SET_HCR back to the host
baseline is accepted. The save and restore around the maintenance and
AT_EXEC windows is assembly that the host build does not compile, so
these rows do not exercise it (that save/restore is checked directly on
the linked AArch64 image by [BinVerify.lean](BinVerify.lean)).
The words cover all combinations of the five policy bits on two
backgrounds, then every single-bit change to the sparsest and densest
accepted guest values.

The final 33,838 rows from [GranuleVectors.lean](GranuleVectors.lean) check
the 16 KiB and alternate-granule helpers directly against compiled C:

* 8,448 `V` rows check `gl2_pt_validate_vtcr` across all 8,192
  `SL0 × T0SZ × TG0 × PS` combinations plus single-bit flips across four
  accepted values.
* 1,300 `G` rows check `gl2_pt_t0sz_valid_for_granule` (and
  `gl2_pt_t0sz_valid_for_level` for 16 KiB) across granules 0–3, levels
  0–4 and `T0SZ` 0–64.
* 5,850 `B` rows check `gl2_pt_decode_leaf_geom` across 16 KiB, 4 KiB and
  64 KiB table types, levels 0–4, six base leaves and every single-bit flip.
* 18,240 `C` rows call `gl2_pt_set_tcr` in FULL mode across pinned and live
  granules, root levels, root presence, `EPD0`, all four `TG0` values and
  `T0SZ` boundaries.

Run `sh tests/run-gl2-ptmon.sh` for the separate monitor host suite.

## Limits

The Lean definitions model selected C operations. Differential tests check
their correspondence on specific inputs, and [BinVerify.lean](BinVerify.lean)
checks the linked AArch64 machine code of seven selected functions and the
entry/return/abort stubs directly. No proof connects arbitrary C execution or the rest of the compiled
monitor to the models. The AArch64 decoder and operational semantics in
[AArch64.lean](AArch64.lean) are trusted code spot-checked by 22 theorems,
not a proved-complete Arm ISA model. Within [BinVerify.lean](BinVerify.lean),
Lean proves soundness of address/aliasing primitives, constant folding,
abstract loads, comparison relations and postcondition checks
(`Check.ok_sound`), but does not prove single-step abstract-to-concrete
preservation or soundness of the branch decider, so the symbolic explorer
is not end-to-end verified. Its binary checks also assume standard calling
conventions across `gl2_ftpm_dispatch` and `gl2_ftpm_abort_cleanup`, link
address zero, non-aliasing between the GL2 entry frame and non-stack stores
in the entry stub (gate and `AT_EXEC` checks require zero aliasing
assumptions), and a flat memory model without hardware exceptions or
concurrent observers. The bit-vector proofs using `bv_decide` rely on
Lean's native evaluation of the LRAT certificate checker. The leaf,
sequential accounting, VTCR, TCR, MultiWalk, AArch64 and BinVerify proofs
use only Lean's standard axioms.

The proofs assume the specified register encodings and masking behavior,
a stable privileged table and validated descriptor geometry. The sequential
models assume exclusive access during each operation. Exchange traces assume
stable frame types and complete initial alias accounting. RETYPE assumes a valid CPU,
aligned RAM and stable page and DMA observations. ADOPT assumes stable walks,
disjoint table and data targets, a successful scan for promoted code, and
progress recorded at acquisition boundaries. Table metadata additions and
the final validation outcome are inputs. Rollback covers the projected frame
records and activation state, excluding diagnostic and device state.

The interleaving models assume atomic frame-word updates and program order
at the indicated points, table serialization, and ownership of references
and locks. The identification of a packed counter with its abstract value
is a premise. Root publication means updating the logical context. The
assembly path that restores the caller's translation registers is outside
this model.

The caller must identify every displaced writable PTE and supply histories
that end at the same lock acquisition. `Completion.Implements` is the
remaining hardware premise. With the preceding removals ordered, the
broadcast must reach all relevant CPUs and translation regimes, settle
old walks and racing fills, and complete outstanding stores through those
translations before inspection. Later walks must see the removals. The
completion milestones describe required effects and can coincide. They
do not represent software messages. The VMSA proofs exclude particular
stale observations for covered remote accesses. They do not establish
physical completion of every walk or store, local CPU behavior, or the
full `Completion.Implements` premise on hardware.

The walk and regime proofs take the trace of descriptor reads, the
translation tags, the shareable domain map and delivery of each executed
broadcast as inputs. No executable model here checks 16 KiB walks or
separates the EL2 and EL1 invalidation regimes. The HCR model assumes the
configured masks, accurate register access and no other writer. It does
not cover entry assembly, traps or abort handling.

Hardware exceptions, DMA enforcement, KVM, Stage-2 table management,
alternate-granule retyping, the monitor window, reset and sleep also
remain outside the proofs.
