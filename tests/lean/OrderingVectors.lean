-- SPDX-License-Identifier: GPL-2.0-only
import Ordering

namespace Sprr.OrderingVectors

/-- Exercise the TTBR0 write callback at the point where both roots
    have pins. Rollback and rejected switches do not write the register. -/
def switches : IO Unit := do
  let mut state : RootPins.State :=
    ⟨[.idle none, .idle none], fun _ => 0, fun p => p == 1 || p == 2⟩
  for a in [1, 2, 3] do
    for b in [1, 2, 3] do
      for c in [1, 2, 3] do
        for ok in [false, true] do
          for (cpu, target, valid) in [(0, a, true), (1, b, true), (0, c, ok), (1, c, ok)] do
            let mid := (RootPins.perform state cpu (.pin target valid)).1
            let (next, rc) := RootPins.switchRoot state cpu target valid
            let root := fun i => (RootPins.active next.cpus[i]!).getD 0
            let atWrite := fun p => if rc == 0 then mid.pins p else 0
            IO.println (s!"U {cpu} {target} {valid.toNat} {rc} {root 0} {root 1} " ++
              s!"{next.pins 1} {next.pins 2} {(rc == 0).toNat} {atWrite 1} {atWrite 2}")
            state := next

def frames : IO Unit := do
  for n in [0, 1, 2, 0x1ffffff, 0x2000000, 0x1fffffffffffff] do
    let start := BitVec.ofNat 64 (n <<< 11)
    let held := (FrameCAS.lock start start).1
    let live := (FrameCAS.release held held).1
    IO.println s!"D {start.toNat} {held.toNat} {live.toNat} {(FrameCAS.unlock live).toNat}"
    for dirty in [false, true] do
      let (final, rc) := FrameCAS.finish held held (!dirty)
      IO.println s!"P {start.toNat} {dirty.toNat} {rc} {final.toNat} {(n == 0).toNat}"
  -- Three-frame APPROVE_EXEC. A busy frame stops the lock pass. The
  -- scanner can refuse any individual page after the shared invalidation.
  for busy in [:8] do
    for bad in [:4] do
      let firstBusy := [0, 1, 2].find? fun i => busy.testBit i
      let rc := if firstBusy.isSome then 16 else if bad < 3 then 13 else 0
      let failed := firstBusy.getD (if bad < 3 then bad else 0)
      let scans := if firstBusy.isSome then 0 else min 3 (bad + 1)
      let frame := fun i => if rc == 0 then 2 else if busy.testBit i then 2048 else 0
      IO.println (s!"E {busy} {bad} {rc} {failed} {firstBusy.isNone.toNat} {scans} " ++
        s!"{frame 0} {frame 1} {frame 2}")
  let (ma, ra, a) := Ordering.race true
  let (mb, rb, b) := Ordering.race false
  IO.println s!"M {ma} {ra} {a.toNat} {mb} {rb} {b.toNat}"

end Sprr.OrderingVectors
