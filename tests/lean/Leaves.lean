/- SPDX-License-Identifier: GPL-2.0-only -/
import Std

/-!
Stage-1 leaf permissions in gl2_pt_core.{h,c}. These checks start after
descriptor geometry validation. They model the permission gates of
gl2_pt_acquire_single_leaf_frame, excluding locks and reference capacity.
The permission table is the latched SPRR_PERM_EL1, never the user table.
-/
namespace Sprr.Leaves

structure Perm where
  kernel : BitVec 4
  guarded : BitVec 4
  userSlot : Bool
  dbm : Bool
  writable : Bool
  kExec : Bool

private def packSlot (ap2 ap1 uxn pxn : Bool) : BitVec 4 :=
  (if ap2 then 8 else 0) ||| (if ap1 then 4 else 0) |||
  (if uxn then 2 else 0) ||| (if pxn then 1 else 0)

def slot (pte : BitVec 64) : BitVec 4 :=
  packSlot pte[7] pte[6] pte[54] pte[53]

/-- Select one of sixteen packed entries. Widen before multiplying by four. -/
def lookup (table : BitVec 64) (index : BitVec 4) : BitVec 4 :=
  (table >>> (index.zeroExtend 6 <<< 2)).truncate 4

def kernelRWX (n : BitVec 4) : BitVec 4 := lookup 0x6450641004506450 n

def guardedRWX (n : BitVec 4) : BitVec 4 :=
  (0x6450#32 >>> (n &&& 12)).truncate 4

private def decodeFields (n : BitVec 4) (user dbm : Bool) : Perm :=
  let k := kernelRWX n
  let g := guardedRWX n
  let writable := k &&& 2 != 0 || g &&& 2 != 0 || user || dbm
  ⟨k, g, user, dbm, writable, k &&& 1 != 0⟩

def decode (el1 pte : BitVec 64) : Perm :=
  decodeFields (lookup el1 (slot pte)) pte[6] pte[51]

def allowPT (p : Perm) : Bool :=
  !(p.writable || p.kExec || p.guarded &&& 1 != 0)

def allowExec (p : Perm) : Bool := !p.writable

/-- ABI section 4.1 orders AP[2:1] above UXN and PXN. -/
theorem slot_layout (pte : BitVec 64) :
    slot pte = pte.extractLsb 7 6 ++ pte.extractLsb 54 53 := by
  have bits : ∀ a b c d : Bool, packSlot a b c d =
      (BitVec.ofBool a ++ BitVec.ofBool b) ++ (BitVec.ofBool c ++ BitVec.ofBool d) := by
    decide +kernel
  rw [slot, bits]
  congr 1 <;> ext i hi <;> have : i = 0 ∨ i = 1 := by omega
  all_goals rcases this with rfl | rfl <;> rw [BitVec.getElem_append] <;> simp

theorem lookup_spec (table : BitVec 64) (i : BitVec 4) :
    lookup table i = table.extractLsb' (4 * i.toNat) 4 := by
  have shiftCorrect : ∀ k : BitVec 4, (k.zeroExtend 6 <<< 2).toNat = 4 * k.toNat := by
    decide +kernel
  change (table >>> (i.zeroExtend 6 <<< 2).toNat).truncate 4 = _
  rw [shiftCorrect]
  rfl

/- An independent reading of SPRR_val_t in src/memory.c. Rights use
   R=4, W=2 and X=1. Nibbles 7 and 9 have special normal permissions. -/
def normalSpec (n : BitVec 4) : BitVec 4 :=
  if n = 7 then 0
  else if n = 9 then 1
  else if n &&& 3 = 1 then 5
  else if n &&& 3 = 2 then 4
  else if n &&& 3 = 3 then 6
  else 0

def guardedSpec (n : BitVec 4) : BitVec 4 :=
  if n < 4 then 0 else if n < 8 then 5 else if n < 12 then 4 else 6

theorem tables_match : ∀ n : BitVec 4,
    kernelRWX n = normalSpec n ∧ guardedRWX n = guardedSpec n := by
  decide +kernel

/-- Passing the PT gate is equivalent to both views being inaccessible or
    read-only, with no user access bit or dirty-bit modifier. -/
theorem pt_admission (el1 pte : BitVec 64) :
    let n := lookup el1 (slot pte)
    allowPT (decode el1 pte) = true ↔
      pte[6] = false ∧ pte[51] = false ∧
      (normalSpec n = 0 ∨ normalSpec n = 4) ∧
      (guardedSpec n = 0 ∨ guardedSpec n = 4) := by
  simp only [decode]
  generalize lookup el1 (slot pte) = n, pte[6] = user, pte[51] = dbm
  revert n user dbm
  decide +kernel

/-- KERNEL_EXEC excludes writes in either view, even when the kernel
    view alone would allow execution. -/
theorem exec_admission (el1 pte : BitVec 64) :
    let n := lookup el1 (slot pte)
    allowExec (decode el1 pte) = true ↔
      pte[6] = false ∧ pte[51] = false ∧
      (normalSpec n)[1] = false ∧ (guardedSpec n)[1] = false := by
  simp only [decode]
  generalize lookup el1 (slot pte) = n, pte[6] = user, pte[51] = dbm
  revert n user dbm
  decide +kernel

end Sprr.Leaves
