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

## What is tested

[Vectors.lean](Vectors.lean) supplies inputs and expected outputs to
[compare.c](compare.c). The host build includes the monitor source directly
to exercise its static functions. The Linux header supplies the actual
constants and sanitizer. The adapter stubs the unrelated system register
read and dependent architecture includes. No hardware registers are read.

The 2,677 rows cover Linux defaults, 512 register cases, 512 leaf cases
(all slots, selected permission nibbles and DBM values), 1,216 reuse cases,
240 packed counter cases and 196 consecutive calls to `gl2_pt_xchg_entry`.
The last trace checks old descriptors, counts for both data frames and
reuse decisions after each exchange. Run `sh tests/run-gl2-ptmon.sh` for
the separate monitor host suite.

## Limits

The Lean definitions model selected C operations. Differential tests check
their correspondence on specific inputs. No proof connects arbitrary C
execution or the compiled monitor to the model. The bit-vector proofs using
`bv_decide` rely on Lean's native evaluation of the LRAT certificate checker.
The leaf and sequential accounting proofs use ordinary kernel reduction and
proof terms.

The model assumes the specified register encodings and masking behavior,
a stable privileged table, validated descriptor geometry, stable frame types
and a complete initial accounting of aliases. It abstracts the table lock
and hardware updates as preserving the installed reference during an exchange.
It does not cover boot or ADOPT, frame retyping, concurrent updates, TLB
ordering, DMA, KVM, Stage-2 or sleep and reset transitions.
