-- SPDX-License-Identifier: GPL-2.0-only
import Lifecycle

namespace Sprr.LifecycleVectors
open AdoptLeaves

private def retype (fr target level flags : BitVec 64)
    (dirty sart gpu : Bool) : IO Unit := do
  let (next, errno) := Retype.step fr target level flags 1 2 dirty sart gpu
  IO.println (s!"Y {fr.toNat} {target.toNat} {level.toNat} {flags.toNat} " ++
    s!"{dirty.toNat} {sart.toNat} {gpu.toNat} {errno} {next.toNat} 0")

def retypes : IO Unit := do
  let max := 0xffffffffffffffff#64
  for target in [0#64, 1, 4] do
    for level in [0#64, 1, 2, 3, 4, max] do
      for flags in [0#64, 1, 2, 3, 4, max] do
        for fr in [0#64, 1, 2, 3, 4] do
          retype fr target level flags false false false
  -- Vary individual bits of wide counts, table metadata and counters.
  for target in [0#64, 1, 4] do
    for tag in [0#64, 1, 2, 4] do
      for i in [6:64] do
        if i ≥ 11 || Retype.table tag then
          retype (tag ||| (1#64 <<< i)) target 0 0 false false false
    for dirty in [false, true] do
      for sart in [false, true] do
        for gpu in [false, true] do
          retype 0 target 0 0 dirty sart gpu

-- PFNs 1, 2, 3 form the common path to L3 tables 4 and 5.
private def tree : AdoptTables.Walk :=
  .node ⟨1, 0, true⟩
    (.node ⟨2, 1, false⟩
      (.node ⟨3, 2, false⟩
        (.node ⟨4, 3, false⟩ .endWalk (.node ⟨5, 3, false⟩ .endWalk .endWalk))
        .endWalk) .endWalk) .endWalk

private def metadata (pin : Bool) (p : Nat) : BitVec 64 :=
  let valid := if p ≤ 2 then 1#64 else 2
  (valid <<< 36) ||| (if pin && p == 1 then 1#64 <<< 48 else 0)

private def packed : Frame → Nat
  | .ordinary refs => refs <<< 11
  | .executable refs => (refs <<< 11) ||| 2

-- Linux slots 11, 3 and 10 respectively. Each descriptor is a valid L3 page.
private def descriptor (l : Leaf) : Nat :=
  let bits := match l.access with
    | .read => (3 <<< 53) ||| 128
    | .write => 3 <<< 53
    | .exec => (2 <<< 53) ||| 128
  (l.pfn <<< 14) ||| bits ||| 3

private def attempt (xs : List Leaf) (busy : Nat) (pin late : Bool) : IO Unit := do
  let start : AdoptTables.State := fun p => if busy == p && p != 0 then 1 <<< 11 else 0
  let r := Lifecycle.adopt start tree xs (metadata pin) (!late)
  let errno := if r.active then 0 else if busy != 0 then 16 else 13
  let inputs := xs.map descriptor
  let tables := [1,2,3,4,5].map fun p => (r.tables p).toNat
  let outputs := [errno, r.active.toNat, if r.active then 16384 else 0, 0] ++
    tables ++ [packed (r.data 6), packed (r.data 7)]
  IO.println ("A " ++ String.intercalate " " (([busy, pin.toNat, late.toNat] ++
    inputs ++ outputs).map toString))

def adoptions : IO Unit := do
  let choices : List Leaf := [6, 7].flatMap fun p =>
    [⟨p, .read⟩, ⟨p, .write⟩, ⟨p, .exec⟩]
  for busy in [1:6] do
    attempt (choices.take 4) busy true false
  for a in choices do
    for b in choices do
      for c in choices do
        for d in choices do
          for pin in [false, true] do
            for late in [false, true] do
              attempt [a,b,c,d] 0 pin late

end Sprr.LifecycleVectors
