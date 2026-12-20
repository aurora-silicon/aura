-- SPDX-License-Identifier: GPL-2.0-only
import Leaves
import Frames
import RefCounts

/-! Stage-1 case of gl2_pt_can_reuse_l3_wref at level 3 for PT and USER_4K_PT.
    As in the monitor, the old descriptor is already installed and validated.
    The caller supplies the RAM range. PFNs here are absolute 16 KiB frame
    numbers, even for sub-pages, rather than indices relative to ram_base. -/
namespace Sprr.Reuse
open Leaves

abbrev Word := BitVec 64

def oa (pte : Word) : Word := pte &&& 0x0000ffffffffc000

def ordinary (el1 pte : Word) : Bool :=
  let p := decode el1 pte
  p.writable && !p.kExec && p.guarded &&& 1 == 0

def eligible (el1 base size old new : Word) : Bool :=
  let pa := oa new
  (old ||| new) &&& 0x0013000000000000 == 0 &&
  old &&& 3 == 3 && new &&& 3 == 3 &&
  oa old == pa && pa ≥ base && pa - base < size &&
  ordinary el1 old && ordinary el1 new

/-- Project a previously checked, ordinary L3 RAM leaf to the accounting model. -/
def reference (el1 pte : Word) : Frames.Slot :=
  if (decode el1 pte).writable then some (pte.extractLsb 47 14).toNat else none

theorem same_reference (el1 base size old new : Word)
    (h : eligible el1 base size old new) :
    reference el1 old = reference el1 new ∧ (reference el1 old).isSome = true := by
  simp only [eligible, ordinary, Bool.and_eq_true, beq_iff_eq] at h
  have eq : oa old = oa new := by grind only
  have pfn : old.extractLsb 47 14 = new.extractLsb 47 14 := by
    unfold oa at eq
    bv_decide
  have ow : (decode el1 old).writable = true := by grind only
  have nw : (decode el1 new).writable = true := by grind only
  simp [reference, ow, nw, pfn]

theorem reuse_accounting (el1 base size old new : Word)
    (h : eligible el1 base size old new)
    (s : Frames.State) (i : Nat) (hi : i < s.slots.length)
    (installed : s.slots[i] = reference el1 old) (success : Bool) :
    let next := reference el1 new
    let result := Frames.slow s i s.slots[i] next success
    result.1 = s ∧
      (Frames.fits s.refs next → result.2 = if success then .ok else .retry) := by
  rw [← (same_reference _ _ _ _ _ h).1, ← installed]
  exact Frames.reuse_equivalent s i hi success

theorem ordinary_capacity (fr : Word) (h : fr &&& 15 = 0) :
    (RefCounts.limit fr).toNat = Frames.limit := by
  have wide : RefCounts.wide fr = true := by unfold RefCounts.wide; bv_decide
  rw [RefCounts.limit, ite_eq_left wide]
  decide

end Sprr.Reuse
