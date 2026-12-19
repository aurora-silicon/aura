# SPRR and GL2 host checks

Run `sh tests/run-gl2-lean.sh` from the Aura root with Lean 4.37.1 (including
CaDiCaL), a host C compiler, curl and sha256sum. Elan can select the toolchain
from this directory. Lean uses only its standard library. Build products live
in a temporary directory.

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

## What is tested

[Vectors.lean](Vectors.lean) and [LifecycleVectors.lean](LifecycleVectors.lean)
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

The remaining 6,419 rows call the C entry points directly.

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

Run `sh tests/run-gl2-ptmon.sh` for the separate monitor host suite.

## Limits

The Lean definitions model selected C operations. Differential tests check
their correspondence on specific inputs. No proof connects arbitrary C
execution or the compiled monitor to the model. The bit-vector proofs using
`bv_decide` rely on Lean's native evaluation of the LRAT certificate checker.
The leaf and sequential accounting proofs use ordinary kernel reduction and
proof terms.

The proofs assume the specified register encodings and masking behavior,
a stable privileged table, validated descriptor geometry and exclusive
access during each modeled operation. Exchange traces assume stable frame
types and complete initial alias accounting. RETYPE assumes a valid CPU,
aligned RAM and stable page and DMA observations. ADOPT assumes stable walks,
disjoint table and data targets, a successful scan for promoted code, and
progress recorded at acquisition boundaries. Table metadata additions and
the final validation outcome are inputs. Rollback covers the projected frame
records and activation state, excluding diagnostic and device state.

Concurrency, hardware exceptions inside an operation, TLB ordering, DMA
enforcement, KVM, Stage-2 translations, alternate-granule retyping, the
monitor window, reset and sleep are outside the proofs.
