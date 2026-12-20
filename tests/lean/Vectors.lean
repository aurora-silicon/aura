-- SPDX-License-Identifier: GPL-2.0-only
import Registers
import Reuse
import LifecycleVectors
import OrderingVectors
import HCR
import GranuleVectors

/-! Each row contains a tag, two inputs and the expected results.
    The host adapter checks the results against the monitor compiled as C. -/
open Sprr

def descriptor (slot dbm : Nat) : BitVec 64 :=
  BitVec.ofNat 64 (3 ||| ((slot &&& 12) <<< 4) ||| ((slot &&& 3) <<< 53) ||| (dbm <<< 51))

def main : IO Unit := do
  let k := Registers.linuxKernel
  IO.println s!"K {k.toNat} {Registers.linuxRW.toNat} {Registers.linuxRX.toNat} {Registers.jitUmask.toNat}"
  -- Cover all 256 slot-9 pairs, then each user table nibble against the Linux default.
  for i in [:16] do
    for j in [:16] do
      let el1 := k ||| (BitVec.ofNat 64 i <<< 36)
      let el0 := BitVec.ofNat 64 j <<< 36
      IO.println s!"R {el1.toNat} {el0.toNat} {(Registers.valid el1 el0).toNat} {(Registers.sanitize el0).toNat}"
      let u := Registers.linuxRW ^^^ (BitVec.ofNat 64 j <<< (4*i))
      IO.println s!"R {k.toNat} {u.toNat} {(Registers.valid k u).toNat} {(Registers.sanitize u).toNat}"
      for dbm in [:2] do
        let pte := descriptor i dbm
        let table := (k &&& ~~~(15#64 <<< (4*i))) ||| (BitVec.ofNat 64 j <<< (4*i))
        let p := Leaves.decode table pte
        IO.println (s!"L {table.toNat} {pte.toNat} {(Leaves.slot pte).toNat} " ++
          s!"{p.kernel.toNat} {p.guarded.toNat} {p.userSlot.toNat} {p.dbm.toNat} " ++
          s!"{p.writable.toNat} {p.kExec.toNat} {(Leaves.allowPT p).toNat} {(Leaves.allowExec p).toNat}")
      for a in [:2] do
        for b in [:2] do
          let old := descriptor i a
          let new := descriptor j b
          IO.println s!"W {old.toNat} {new.toNat} {(Reuse.eligible k 0 0x8000 old new).toNat}"
  -- Vary every bit individually on each side of an eligible pair.
  let rw := descriptor 3 0
  for i in [:64] do
    let other := rw ^^^ (1#64 <<< i)
    for (old, new) in [(rw, other), (other, rw), (other, other)] do
      IO.println s!"W {old.toNat} {new.toNat} {(Reuse.eligible k 0 0x8000 old new).toNat}"
  for tag in [:16] do
    for pattern in [0#64, 0xaaaaaaaaaaaaaaa0, 0xfffffffffffffff0] do
      let fr := pattern ||| BitVec.ofNat 64 tag
      let maxRef := RefCounts.limit fr
      for n in [0, 1, maxRef - 1, maxRef, maxRef + 1] do
        IO.println s!"F {fr.toNat} {n.toNat} {maxRef.toNat} {(RefCounts.read fr).toNat} {(RefCounts.write fr n).toNat}"
  -- One continuous trace on two L3 slots and two ordinary data frames.
  -- Include aliases, read-only replacements, AF changes and unmaps.
  let ro := descriptor 11 0
  let pages := [0#64, rw ||| 0x4000, rw ||| 0x4400, ro ||| 0x4000,
                rw ||| 0x8000, rw ||| 0x8400, ro ||| 0x8000]
  let mut state : Frames.State := ⟨[none, none], fun _ => 0⟩
  let mut table := #[0#64, 0#64]
  for a in pages do
    for b in pages do
      for (idx, pte) in [(0, a), (1, b), (0, b), (1, a)] do
        let old := table[idx]!
        let reuse := Reuse.eligible k 0 0xc000 old pte
        let target := if pte == 0 then none else Reuse.reference k pte
        let (next, outcome) := Frames.step state ⟨idx, target, true, reuse⟩
        let .ok := outcome | throw (IO.userError "unexpected model failure")
        state := next
        table := table.set! idx pte
        IO.println s!"T {idx} {pte.toNat} {old.toNat} {state.refs 1} {state.refs 2} {reuse.toNat}"
  LifecycleVectors.retypes
  LifecycleVectors.adoptions
  OrderingVectors.switches
  OrderingVectors.frames
  HCR.vectors
  GranuleVectors.all
