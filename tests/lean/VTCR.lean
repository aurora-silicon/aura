-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
VTCR_EL2 validation in gl2_pt_validate_vtcr (gl2_pt_core.c) for the 16 KiB
Stage-2 granule without LPA2 (DS=0, SL2=0). This is the value check alone:
the VTTBR root span, pins and the Stage-2 walk are modeled elsewhere or
assumed. A result `some (level, pages)` is the start level and the number
of concatenated 16 KiB root tables the monitor pins for this VTCR.

The bounds are architectural: each 16 KiB level resolves 11 bits, a start
level may concatenate up to 16 root tables (4 extra IA bits), and the input
address is capped at 48 bits because PS is capped at 48 bits.
-/
namespace Sprr.VTCR

abbrev Word := BitVec 64

-- GL2_VTCR_* in gl2_pt_core.h.
def t0szMask : Word := 0x3f
def sl0Shift : Nat := 6
def sl0Mask : Word := 0xc0
def irgn0Mask : Word := 0x300
def orgn0Mask : Word := 0xc00
def sh0Mask : Word := 0x3000
def tg0Mask : Word := 0xc000
def tg016K : Word := 0x8000
def psShift : Nat := 16
def psMask : Word := 0x70000
def psMax48 : Nat := 5
def vs : Word := 0x80000
def ha : Word := 0x200000
def res1 : Word := 0x80000000

/-- GL2_VTCR_ALLOWED_MASK. HD, the HWU bits, NSW/NSA, DS, SL2 and every
    other reserved or unsupported field are outside the mask. -/
def allowedMask : Word :=
  t0szMask ||| sl0Mask ||| irgn0Mask ||| orgn0Mask ||| sh0Mask ||| tg0Mask |||
  psMask ||| vs ||| ha ||| res1

theorem allowedMask_eq : allowedMask = 0x802fffff := by decide

def t0sz (v : Word) : Nat := (v &&& t0szMask).toNat
def sl0 (v : Word) : Nat := ((v &&& sl0Mask) >>> sl0Shift).toNat
def ps (v : Word) : Nat := ((v &&& psMask) >>> psShift).toNat

/-- sl0_to_lvl, indexed only by SL0 values 0 through 2. -/
def sl0ToLevel : Nat → Nat
  | 0 => 3
  | 1 => 2
  | _ => 1

/-- single_ia_bits: the input size one root table resolves at each level. -/
def singleIA : Nat → Nat
  | 1 => 47
  | 2 => 36
  | 3 => 25
  | _ => 0

/-- min_ia_bits: the smallest input size admitted at each start level. -/
def minIA : Nat → Nat
  | 1 => 37
  | 2 => 26
  | 3 => 16
  | _ => 0

/-- The lowest IA bit that indexes a 16 KiB table at each level. -/
def levelShift : Nat → Nat
  | 0 => 47
  | 1 => 36
  | 2 => 25
  | _ => 14

/-- The checks after PS, in the order of the C function. -/
def geometry (sl0 t0sz : Nat) : Option (Nat × Nat) :=
  if sl0 = 3 then none else
  let lvl := sl0ToLevel sl0
  if t0sz < 16 ∨ t0sz > 48 then none else
  let ia := 64 - t0sz
  let maxIA := if singleIA lvl + 4 > 48 then 48 else singleIA lvl + 4
  if ia < minIA lvl ∨ ia > maxIA then none else
  some (lvl, if ia > singleIA lvl then 2 ^ (ia - singleIA lvl) else 1)

def validate (v : Word) : Option (Nat × Nat) :=
  if v &&& ~~~allowedMask ≠ 0 then none
  else if v &&& tg0Mask ≠ tg016K then none
  else if ps v > psMax48 then none
  else geometry (sl0 v) (t0sz v)

theorem t0sz_lt (v : Word) : t0sz v < 64 := by
  have := Nat.and_le_right (n := v.toNat) (m := 63)
  simp only [t0sz, t0szMask, BitVec.toNat_and]
  exact Nat.lt_of_le_of_lt this (by decide)

theorem sl0_lt (v : Word) : sl0 v < 4 := by
  have := Nat.and_le_right (n := v.toNat) (m := 192)
  simp only [sl0, sl0Mask, sl0Shift, BitVec.toNat_ushiftRight, BitVec.toNat_and,
    Nat.shiftRight_eq_div_pow]
  exact Nat.lt_of_le_of_lt (Nat.div_le_div_right this) (by decide)

private theorem pages_eq (a b : Nat) : (if a > b then 2 ^ (a - b) else 1) = 2 ^ (a - b) := by
  split
  · rfl
  · rw [Nat.sub_eq_zero_of_le (by omega)]

theorem geometry_iff (s t lvl pages : Nat) :
    geometry s t = some (lvl, pages) ↔
      s ≠ 3 ∧ 16 ≤ t ∧ t ≤ 48 ∧ lvl = sl0ToLevel s ∧
      minIA lvl ≤ 64 - t ∧ 64 - t ≤ min 48 (singleIA lvl + 4) ∧
      pages = 2 ^ (64 - t - singleIA lvl) := by
  have cap : ∀ n : Nat, (if n + 4 > 48 then 48 else n + 4) = min 48 (n + 4) := by
    intro n
    split <;> omega
  unfold geometry
  simp only [pages_eq, cap]
  by_cases h3 : s = 3
  · simp [h3]
  by_cases hr : t < 16 ∨ t > 48
  · simp only [h3, hr, ↓reduceIte, reduceCtorEq, false_iff]
    omega
  by_cases hw : 64 - t < minIA (sl0ToLevel s) ∨ 64 - t > min 48 (singleIA (sl0ToLevel s) + 4)
  · simp only [h3, hr, hw, ↓reduceIte, reduceCtorEq, false_iff]
    rintro ⟨-, -, -, rfl, lo, hi, -⟩
    omega
  simp only [h3, hr, hw, ↓reduceIte, Option.some.injEq, Prod.mk.injEq]
  constructor
  · rintro ⟨rfl, rfl⟩
    exact ⟨h3, by omega, by omega, rfl, by omega, by omega, rfl⟩
  · rintro ⟨-, -, -, rfl, -, -, rfl⟩
    exact ⟨rfl, rfl⟩

/-- The exact bit-level acceptance condition. The IA window is
    [minIA, min 48 (singleIA + 4)] at the level selected by SL0. -/
theorem validate_iff (v : Word) (lvl pages : Nat) :
    validate v = some (lvl, pages) ↔
      v &&& ~~~allowedMask = 0 ∧ v &&& tg0Mask = tg016K ∧ ps v ≤ psMax48 ∧
      sl0 v ≠ 3 ∧ 16 ≤ t0sz v ∧ t0sz v ≤ 48 ∧ lvl = sl0ToLevel (sl0 v) ∧
      minIA lvl ≤ 64 - t0sz v ∧ 64 - t0sz v ≤ min 48 (singleIA lvl + 4) ∧
      pages = 2 ^ (64 - t0sz v - singleIA lvl) := by
  unfold validate
  rw [← geometry_iff]
  by_cases a : v &&& ~~~allowedMask = 0 <;> by_cases g : v &&& tg0Mask = tg016K <;>
    by_cases p : ps v > psMax48 <;> simp [a, g, p] <;> omega

private theorem rejected {v : Word}
    (h : ∀ lvl pages, ¬ (v &&& ~~~allowedMask = 0 ∧ v &&& tg0Mask = tg016K ∧ ps v ≤ psMax48 ∧
      sl0 v ≠ 3 ∧ 16 ≤ t0sz v ∧ t0sz v ≤ 48 ∧ lvl = sl0ToLevel (sl0 v) ∧
      minIA lvl ≤ 64 - t0sz v ∧ 64 - t0sz v ≤ min 48 (singleIA lvl + 4) ∧
      pages = 2 ^ (64 - t0sz v - singleIA lvl))) : validate v = none := by
  cases e : validate v with
  | none => rfl
  | some r => exact absurd ((validate_iff v r.1 r.2).mp e) (h r.1 r.2)

theorem disallowed_rejected (v : Word) (h : v &&& ~~~allowedMask ≠ 0) : validate v = none :=
  rejected fun _ _ ok => h ok.1

theorem non_16k_tg0_rejected (v : Word) (h : v &&& tg0Mask ≠ tg016K) : validate v = none :=
  rejected fun _ _ ok => h ok.2.1

theorem ps_gt_48b_rejected (v : Word) (h : ps v > psMax48) : validate v = none :=
  rejected fun _ _ ok => by omega

theorem sl0_reserved_rejected (v : Word) (h : sl0 v = 3) : validate v = none :=
  rejected fun _ _ ok => ok.2.2.2.1 h

theorem t0sz_out_of_range_rejected (v : Word) (h : t0sz v < 16 ∨ t0sz v > 48) :
    validate v = none :=
  rejected fun _ _ ok => by omega
/-- A predicate on the result that holds for every one of the 256 SL0 and
    T0SZ field values also holds for every accepted register. -/
def Holds (P : Nat → Nat → Prop) : Option (Nat × Nat) → Prop
  | none => True
  | some x => P x.1 x.2

instance (P : Nat → Nat → Prop) [∀ l p, Decidable (P l p)] : ∀ o, Decidable (Holds P o)
  | none => isTrue trivial
  | some x => inferInstanceAs (Decidable (P x.1 x.2))

theorem finite {P : Nat → Nat → Nat → Nat → Prop}
    (all : ∀ s < 4, ∀ t < 64, Holds (P s t) (geometry s t))
    {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    P (sl0 v) (t0sz v) lvl pages := by
  have g : geometry (sl0 v) (t0sz v) = some (lvl, pages) := by
    unfold validate at h
    split at h
    · contradiction
    split at h
    · contradiction
    split at h
    · contradiction
    exact h
  have := all _ (sl0_lt v) _ (t0sz_lt v)
  rw [g] at this
  exact this

/-- No Stage-2 walk starts at L0 with the 16 KiB granule and DS=0. -/
theorem rootLevel_bounds {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    lvl = 1 ∨ lvl = 2 ∨ lvl = 3 :=
  finite (P := fun _ _ l _ => l = 1 ∨ l = 2 ∨ l = 3) (by decide +kernel) h

/-- SL0 selects the level directly: 0b10 is L1, 0b01 is L2, 0b00 is L3. -/
theorem rootLevel_sl0 {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    (sl0 v = 2 ∧ lvl = 1) ∨ (sl0 v = 1 ∧ lvl = 2) ∨ (sl0 v = 0 ∧ lvl = 3) :=
  finite (P := fun s _ l _ => (s = 2 ∧ l = 1) ∨ (s = 1 ∧ l = 2) ∨ (s = 0 ∧ l = 3))
    (by decide +kernel) h

set_option synthInstance.maxSize 8192 in
/-- The architectural concatenation table, entry by entry. -/
theorem rootPages_table {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    (lvl = 1 ∧ ((t0sz v = 16 ∧ pages = 2) ∨ (17 ≤ t0sz v ∧ t0sz v ≤ 27 ∧ pages = 1))) ∨
    (lvl = 2 ∧ ((t0sz v = 24 ∧ pages = 16) ∨ (t0sz v = 25 ∧ pages = 8) ∨
      (t0sz v = 26 ∧ pages = 4) ∨ (t0sz v = 27 ∧ pages = 2) ∨
      (28 ≤ t0sz v ∧ t0sz v ≤ 38 ∧ pages = 1))) ∨
    (lvl = 3 ∧ ((t0sz v = 35 ∧ pages = 16) ∨ (t0sz v = 36 ∧ pages = 8) ∨
      (t0sz v = 37 ∧ pages = 4) ∨ (t0sz v = 38 ∧ pages = 2) ∨
      (39 ≤ t0sz v ∧ t0sz v ≤ 48 ∧ pages = 1))) :=
  finite (P := fun _ t l p =>
    (l = 1 ∧ ((t = 16 ∧ p = 2) ∨ (17 ≤ t ∧ t ≤ 27 ∧ p = 1))) ∨
    (l = 2 ∧ ((t = 24 ∧ p = 16) ∨ (t = 25 ∧ p = 8) ∨ (t = 26 ∧ p = 4) ∨
      (t = 27 ∧ p = 2) ∨ (28 ≤ t ∧ t ≤ 38 ∧ p = 1))) ∨
    (l = 3 ∧ ((t = 35 ∧ p = 16) ∨ (t = 36 ∧ p = 8) ∨ (t = 37 ∧ p = 4) ∨
      (t = 38 ∧ p = 2) ∨ (39 ≤ t ∧ t ≤ 48 ∧ p = 1)))) (by decide +kernel) h

theorem rootPages_pow2 {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    pages = 1 ∨ pages = 2 ∨ pages = 4 ∨ pages = 8 ∨ pages = 16 := by
  have := rootPages_table h
  omega

/-- Every table entry is reachable: the T0SZ windows above are exact. -/
theorem rootPages_complete (s t : Nat) (hs : s < 3) (lo : 16 ≤ t) (hi : t ≤ 48)
    (window : minIA (sl0ToLevel s) ≤ 64 - t ∧ 64 - t ≤ min 48 (singleIA (sl0ToLevel s) + 4)) :
    geometry s t = some (sl0ToLevel s, 2 ^ (64 - t - singleIA (sl0ToLevel s))) :=
  (geometry_iff _ _ _ _).mpr ⟨by omega, lo, hi, rfl, window.1, window.2, rfl⟩

/-- The pinned root span covers the whole IPA space. Its 2048 * pages
    descriptors at the start level index every IPA below 2^IA. -/
theorem root_span_covers_ipa {v : Word} {lvl pages : Nat} (h : validate v = some (lvl, pages)) :
    2 ^ (64 - t0sz v) ≤ pages * 2 ^ singleIA lvl ∧
    ∀ ipa < 2 ^ (64 - t0sz v), ipa / 2 ^ levelShift lvl < pages * 2048 := by
  have spec := (validate_iff v lvl pages).mp h
  have span : 2 ^ (64 - t0sz v) ≤ pages * 2 ^ singleIA lvl := by
    rw [spec.2.2.2.2.2.2.2.2.2, ← Nat.pow_add]
    exact Nat.pow_le_pow_right (by decide) (by omega)
  refine ⟨span, fun ipa lt => ?_⟩
  have shift : singleIA lvl = levelShift lvl + 11 := by
    rcases rootLevel_bounds h with rfl | rfl | rfl <;> rfl
  rw [Nat.div_lt_iff_lt_mul (Nat.two_pow_pos _)]
  rw [shift, Nat.pow_add] at span
  calc ipa < 2 ^ (64 - t0sz v) := lt
    _ ≤ pages * (2 ^ levelShift lvl * 2 ^ 11) := span
    _ = pages * 2048 * 2 ^ levelShift lvl := by rw [Nat.mul_comm (2 ^ _), ← Nat.mul_assoc]

/-- A 48-bit IPA space (T0SZ=16, SL0=L1, PS=5, inner shareable write-back),
    a 40-bit space starting at L2 with 16 root pages, a reserved SL0,
    then the DS, HD and SL2 bits on the first value. -/
theorem examples :
    validate 0x8005b590 = some (1, 2) ∧
    validate 0x8005b558 = some (2, 16) ∧
    validate 0x8005b5d0 = none ∧
    validate (0x8005b590 ||| (1 <<< 32)) = none ∧
    validate (0x8005b590 ||| (1 <<< 22)) = none ∧
    validate (0x8005b590 ||| (1 <<< 33)) = none := by
  decide +kernel

end Sprr.VTCR
