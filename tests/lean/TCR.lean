-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Stage-1 granule handling in gl2_pt_core.c: the TCR_EL1 TG0 encoding, the
T0SZ windows that fix a root table's start level, the leaf geometry of
gl2_pt_decode_leaf_geom for the 16, 4 and 64 KiB user table types, and the
FULL-mode granule gate of gl2_pt_set_tcr.

For SET_TCR assume the CPU is armed, the host baseline is captured and
gl2_pt_reg_policy_check accepted the value: we model only the TG0, EPD0
and T0SZ checks that follow it and the two fields they update. The REGS
mode branch is not modeled. The pinned granule changes only when a new
user root is pinned, which is outside this file.
-/
namespace Sprr.TCR

abbrev Word := BitVec 64

-- GL2_PT_GRANULE_* in gl2_ptmon_abi.h.
def granule16K : Nat := 0
def granule4K : Nat := 1
def granule64K : Nat := 2

-- GL2_TCR_* in gl2_pt_core.h.
def t0szMask : Word := 0x3f
def epd0 : Word := 0x80
def tg0Mask : Word := 0xc000
def tg04K : Word := 0
def tg064K : Word := 0x4000
def tg016K : Word := 0x8000

/-- gl2_pt_tg0_for_granule. Unknown granules select 16 KiB. -/
def tg0ForGranule (g : Nat) : Word :=
  if g = granule4K then tg04K
  else if g = granule64K then tg064K
  else tg016K

/-- gl2_pt_granule_from_tg0, applied to the masked TG0 field. -/
def granuleFromTG0 (tg0 : Word) : Option Nat :=
  if tg0 = tg04K then some granule4K
  else if tg0 = tg064K then some granule64K
  else if tg0 = tg016K then some granule16K
  else none

/-- gl2_pt_t0sz_valid_for_level: the 16 KiB windows. -/
def t0szValidForLevel : Nat → Nat → Bool
  | 0, t => t == 16
  | 1, t => 17 ≤ t && t ≤ 27
  | 2, t => 28 ≤ t && t ≤ 38
  | 3, t => 39 ≤ t && t ≤ 48
  | _, _ => false

/-- gl2_pt_t0sz_valid_for_granule. -/
def t0szValidForGranule (g level t : Nat) : Bool :=
  if g = granule4K then
    match level with
    | 0 => 16 ≤ t && t ≤ 24
    | 1 => 25 ≤ t && t ≤ 33
    | 2 => 34 ≤ t && t ≤ 39
    | _ => false
  else if g = granule64K then
    match level with
    | 1 => 16 ≤ t && t ≤ 21
    | 2 => 22 ≤ t && t ≤ 34
    | 3 => 35 ≤ t && t ≤ 39
    | _ => false
  else
    match level with
    | 0 => t == 16
    | 1 => 17 ≤ t && t ≤ 27
    | 2 => 28 ≤ t && t ≤ 38
    | 3 => 39 ≤ t && t ≤ 48
    | _ => false

private theorem isolate (h : Word) (i : Nat) (lt : i < 64) :
    h &&& (1#64 <<< i) = if h[i] then (1#64 <<< i) else 0 := by
  change h &&& BitVec.twoPow 64 i = _
  rw [BitVec.and_twoPow, BitVec.getLsbD_eq_getElem lt]
  rfl

/-- The masked TG0 field takes exactly one of four values. -/
theorem tg0_field (tcr : Word) :
    tcr &&& tg0Mask = (if tcr[15] then 0x8000 else 0) ||| (if tcr[14] then 0x4000 else 0) := by
  rw [show tg0Mask = (1#64 <<< 15) ||| (1#64 <<< 14) by decide, BitVec.and_or_distrib_left,
    isolate tcr 15 (by decide), isolate tcr 14 (by decide)]
  cases tcr[15] <;> cases tcr[14] <;> decide

theorem tg0_roundtrip :
    (∀ g, g ≤ 2 → granuleFromTG0 (tg0ForGranule g) = some g) ∧
    (∀ tg0 g, granuleFromTG0 tg0 = some g → g ≤ 2 ∧ tg0ForGranule g = tg0) := by
  constructor
  · intro g le
    have : g = 0 ∨ g = 1 ∨ g = 2 := by omega
    rcases this with rfl | rfl | rfl <;> decide
  · intro tg0 g h
    unfold granuleFromTG0 at h
    repeat' split at h
    all_goals first
      | contradiction
      | (simp only [Option.some.injEq] at h; subst h; constructor
         · decide
         · simp_all [tg0ForGranule, granule4K, granule64K, granule16K])

/-- TG0 = 0b11 is reserved and the only field value that is refused. -/
theorem tg0_reserved_rejected (tcr : Word) :
    granuleFromTG0 (tcr &&& tg0Mask) = none ↔ tcr &&& tg0Mask = 0xc000 := by
  rw [tg0_field]
  cases tcr[15] <;> cases tcr[14] <;> decide

theorem t0sz_16k_matches_granule (l t : Nat) :
    t0szValidForLevel l t = t0szValidForGranule granule16K l t := by
  simp only [t0szValidForGranule, granule16K, granule4K, granule64K]
  rcases l with _ | _ | _ | _ | l <;> rfl

/-- The unique 16 KiB start level for a T0SZ: 16 is a four-level walk,
    17..27 the three-level Apple layout, 28..38 two levels and 39..48 one. -/
def level16K (t : Nat) : Nat :=
  if t = 16 then 0 else if t ≤ 27 then 1 else if t ≤ 38 then 2 else 3

def level4K (t : Nat) : Nat :=
  if t ≤ 24 then 0 else if t ≤ 33 then 1 else 2

def level64K (t : Nat) : Nat :=
  if t ≤ 21 then 1 else if t ≤ 34 then 2 else 3

/-- Exactly one value satisfies `P`. -/
def Unique (P : Nat → Prop) : Prop := ∃ l, P l ∧ ∀ l', P l' → l' = l

theorem t0sz_16k_iff (l t : Nat) :
    t0szValidForLevel l t = true ↔ 16 ≤ t ∧ t ≤ 48 ∧ l = level16K t := by
  unfold level16K
  rcases l with _ | _ | _ | _ | l <;>
    simp only [t0szValidForLevel, beq_iff_eq, Bool.and_eq_true, decide_eq_true_eq,
      Bool.false_eq_true, false_iff] <;> (repeat' split) <;> omega

theorem t0sz_4k_iff (l t : Nat) :
    t0szValidForGranule granule4K l t = true ↔ 16 ≤ t ∧ t ≤ 39 ∧ l = level4K t := by
  unfold level4K
  rcases l with _ | _ | _ | l <;>
    simp only [t0szValidForGranule, granule4K, ↓reduceIte, Bool.and_eq_true,
      decide_eq_true_eq, Bool.false_eq_true, false_iff] <;> (repeat' split) <;> omega

theorem t0sz_64k_iff (l t : Nat) :
    t0szValidForGranule granule64K l t = true ↔ 16 ≤ t ∧ t ≤ 39 ∧ l = level64K t := by
  unfold level64K
  rcases l with _ | _ | _ | _ | l <;>
    simp only [t0szValidForGranule, granule4K, granule64K, ↓reduceIte, Bool.and_eq_true,
      decide_eq_true_eq, Bool.false_eq_true, false_iff, Nat.reduceEqDiff] <;>
    (repeat' split) <;> omega

theorem t0sz_16k_unique_level (t : Nat) (lo : 16 ≤ t) (hi : t ≤ 48) :
    Unique (fun l => t0szValidForLevel l t = true) :=
  ⟨level16K t, (t0sz_16k_iff _ _).mpr ⟨lo, hi, rfl⟩,
    fun _ h => ((t0sz_16k_iff _ _).mp h).2.2⟩

theorem t0sz_16k_levels (t : Nat) (lo : 16 ≤ t) (hi : t ≤ 48) :
    (t = 16 ∧ level16K t = 0) ∨ (17 ≤ t ∧ t ≤ 27 ∧ level16K t = 1) ∨
    (28 ≤ t ∧ t ≤ 38 ∧ level16K t = 2) ∨ (39 ≤ t ∧ level16K t = 3) := by
  unfold level16K
  repeat' split
  all_goals omega

/-- 4 KiB: 16..24 start at L0, 25..33 at L1, 34..39 at L2, never at L3. -/
theorem t0sz_4k_unique_level (t : Nat) (lo : 16 ≤ t) (hi : t ≤ 39) :
    Unique (fun l => t0szValidForGranule granule4K l t = true) ∧ level4K t ≤ 2 :=
  ⟨⟨level4K t, (t0sz_4k_iff _ _).mpr ⟨lo, hi, rfl⟩,
    fun _ h => ((t0sz_4k_iff _ _).mp h).2.2⟩, by unfold level4K; (repeat' split) <;> omega⟩

/-- 64 KiB: 16..21 start at L1, 22..34 at L2, 35..39 at L3, never at L0. -/
theorem t0sz_64k_unique_level (t : Nat) (lo : 16 ≤ t) (hi : t ≤ 39) :
    Unique (fun l => t0szValidForGranule granule64K l t = true) ∧
      1 ≤ level64K t ∧ level64K t ≤ 3 :=
  ⟨⟨level64K t, (t0sz_64k_iff _ _).mpr ⟨lo, hi, rfl⟩,
    fun _ h => ((t0sz_64k_iff _ _).mp h).2.2⟩, by unfold level64K; (repeat' split) <;> omega⟩

-- GL2_PTE_* and frame types. Every other table type takes the 16 KiB path.
def frameUser4K : Nat := 5
def frameUser64K : Nat := 6
def typeBit : Word := 0x2
def cont : Word := 0x0010000000000000
def highOA : Word := 0x0003000000000000
def oaMask : Word := 0x0000ffffffffc000
def l2BlockOA : Word := 0x0000fffffe000000
def l2BlockLowOA : Word := 0x0000000001ffc000
def oa4K : Word := 0x0000fffffffff000
def l2BlockOA4K : Word := 0x0000ffffffe00000
def l2BlockLowOA4K : Word := 0x00000000001ff000
def oa64K : Word := 0x0000ffffffff0000
def lowOA64K : Word := 0x000000000000f000
def l2BlockOA64K : Word := 0x0000ffffe0000000
def l2BlockLowOA64K : Word := 0x000000001ffff000
def pageMask : Word := 0x3fff

/-- gl2_pt_decode_leaf_geom: `some (pa, size, nframes)`. A 4 KiB page
    reports its containing 16 KiB frame. L0 and L1 blocks are refused,
    including 4 KiB L1 1 GiB blocks. -/
def decodeLeafGeom (tableType level : Nat) (pte : Word) : Option (Word × Word × Word) :=
  if pte &&& highOA ≠ 0 then none
  else if pte &&& cont ≠ 0 then none
  else if tableType = frameUser4K then
    if level = 3 then
      if pte &&& typeBit = 0 then none
      else some ((pte &&& oa4K) &&& ~~~pageMask, 0x4000, 1)
    else if level = 2 then
      if pte &&& typeBit ≠ 0 then none
      else if pte &&& l2BlockLowOA4K ≠ 0 then none
      else some (pte &&& l2BlockOA4K, 0x200000, 128)
    else none
  else if tableType = frameUser64K then
    if level = 3 then
      if pte &&& typeBit = 0 then none
      else if pte &&& lowOA64K ≠ 0 then none
      else some (pte &&& oa64K, 0x10000, 4)
    else if level = 2 then
      if pte &&& typeBit ≠ 0 then none
      else if pte &&& l2BlockLowOA64K ≠ 0 then none
      else some (pte &&& l2BlockOA64K, 0x20000000, 32768)
    else none
  else if level = 3 then
    if pte &&& typeBit = 0 then none
    else some (pte &&& oaMask, 0x4000, 1)
  else if level = 2 then
    if pte &&& typeBit ≠ 0 then none
    else if pte &&& l2BlockLowOA ≠ 0 then none
    else some (pte &&& l2BlockOA, 0x2000000, 2048)
  else none

theorem decodeLeafGeom_rejects_contig (tableType level : Nat) (pte : Word) (h : pte[52] = true) :
    decodeLeafGeom tableType level pte = none := by
  have c : pte &&& cont ≠ 0 := by
    rw [show cont = 1#64 <<< 52 by decide, isolate pte 52 (by decide), h]
    decide
  simp only [decodeLeafGeom, ne_eq, c, not_false_eq_true, ↓reduceIte, ite_self]

theorem decodeLeafGeom_rejects_high_oa (tableType level : Nat) (pte : Word)
    (h : pte &&& highOA ≠ 0) : decodeLeafGeom tableType level pte = none := by
  simp only [decodeLeafGeom, ne_eq, h, not_false_eq_true, ↓reduceIte]

theorem decodeLeafGeom_rejects_high_oa_bits (tableType level : Nat) (pte : Word)
    (h : pte[48] = true ∨ pte[49] = true) : decodeLeafGeom tableType level pte = none := by
  apply decodeLeafGeom_rejects_high_oa
  rw [show highOA = (1#64 <<< 49) ||| (1#64 <<< 48) by decide, BitVec.and_or_distrib_left,
    isolate pte 49 (by decide), isolate pte 48 (by decide)]
  rcases h with h | h <;> rw [h] <;> cases pte[48] <;> cases pte[49] <;> decide

theorem decodeLeafGeom_no_l0_l1_leaves (tableType level : Nat) (pte : Word)
    (h : level = 0 ∨ level = 1) : decodeLeafGeom tableType level pte = none := by
  have h3 : level ≠ 3 := by omega
  have h2 : level ≠ 2 := by omega
  unfold decodeLeafGeom
  simp only [h3, h2, ↓reduceIte, ite_self]

private theorem and_mask {x m : Word} (h : m &&& pageMask = 0) : (x &&& m) &&& pageMask = 0 := by
  rw [BitVec.and_assoc, h]
  exact BitVec.and_zero

/-- Every accepted leaf names a 16 KiB-aligned base and a whole number of
    16 KiB frames, with the exact frame count of each granule and level. -/
theorem decodeLeafGeom_pa_aligned {tableType level : Nat} {pte pa size nframes : Word}
    (h : decodeLeafGeom tableType level pte = some (pa, size, nframes)) :
    pa &&& pageMask = 0 ∧ size = nframes * 0x4000 ∧ (level = 2 ∨ level = 3) ∧
    ((tableType = frameUser4K ∧
        ((level = 3 ∧ nframes = 1) ∨ (level = 2 ∧ nframes = 128))) ∨
     (tableType = frameUser64K ∧
        ((level = 3 ∧ nframes = 4) ∨ (level = 2 ∧ nframes = 32768))) ∨
     (tableType ≠ frameUser4K ∧ tableType ≠ frameUser64K ∧
        ((level = 3 ∧ nframes = 1) ∨ (level = 2 ∧ nframes = 2048)))) := by
  unfold decodeLeafGeom at h
  repeat' split at h
  all_goals first
    | contradiction
    | (cases h
       simp only [frameUser4K, frameUser64K] at *
       refine ⟨?_, by decide, by omega, by simp_all⟩
       first
         | exact and_mask (by decide)
         | (rw [BitVec.and_assoc]; exact and_mask (m := ~~~pageMask) (by decide)))

/-- The per-CPU fields read or written by gl2_pt_set_tcr in FULL mode. -/
structure Cpu where
  pinnedGranule : Nat
  activeGranule : Nat
  activeUserRoot : Word
  activeRootLevel : Nat
  activeT0sz : Nat
  deriving DecidableEq, Repr

def t0sz (tcr : Word) : Nat := (tcr &&& t0szMask).toNat

/-- The FULL-mode gate. TG0 and T0SZ are checked against the granule the
    current user root was pinned as, never against the live TG0, which an
    accepted EPD0=1 request may have changed to 16 KiB. -/
def setTcrFullGate (cpu : Cpu) (tcr : Word) : Option Cpu :=
  match granuleFromTG0 (tcr &&& tg0Mask) with
  | none => none
  | some newGranule =>
    if tcr &&& epd0 ≠ 0 then
      if tcr &&& tg0Mask ≠ tg0ForGranule cpu.pinnedGranule ∧ tcr &&& tg0Mask ≠ tg016K then none
      else if t0sz tcr < 16 ∨ t0sz tcr > 48 then none
      else some { cpu with activeGranule := newGranule, activeT0sz := t0sz tcr }
    else if cpu.activeUserRoot = 0 ∨ tcr &&& tg0Mask ≠ tg0ForGranule cpu.pinnedGranule then none
    else if !t0szValidForGranule cpu.pinnedGranule cpu.activeRootLevel (t0sz tcr) then none
    else some { cpu with activeGranule := newGranule, activeT0sz := t0sz tcr }

/-- The gate's exact acceptance condition. -/
theorem setTcrFullGate_iff (cpu cpu' : Cpu) (tcr : Word) :
    setTcrFullGate cpu tcr = some cpu' ↔
      ∃ g, granuleFromTG0 (tcr &&& tg0Mask) = some g ∧
        cpu' = { cpu with activeGranule := g, activeT0sz := t0sz tcr } ∧
        (if tcr &&& epd0 ≠ 0 then
          (tcr &&& tg0Mask = tg0ForGranule cpu.pinnedGranule ∨ tcr &&& tg0Mask = tg016K) ∧
            16 ≤ t0sz tcr ∧ t0sz tcr ≤ 48
        else
          cpu.activeUserRoot ≠ 0 ∧ tcr &&& tg0Mask = tg0ForGranule cpu.pinnedGranule ∧
            t0szValidForGranule cpu.pinnedGranule cpu.activeRootLevel (t0sz tcr) = true) := by
  unfold setTcrFullGate
  cases granuleFromTG0 (tcr &&& tg0Mask) with
  | none => simp
  | some g =>
    by_cases e : tcr &&& epd0 ≠ 0
    · simp only [ite_eq_left e]
      by_cases a : tcr &&& tg0Mask ≠ tg0ForGranule cpu.pinnedGranule ∧ tcr &&& tg0Mask ≠ tg016K
      · simp only [ite_eq_left a]
        simp only [reduceCtorEq, false_iff]
        rintro ⟨-, -, -, b, -⟩
        exact b.elim a.1 a.2
      simp only [ite_eq_right a]
      by_cases r : t0sz tcr < 16 ∨ t0sz tcr > 48
      · simp only [ite_eq_left r]
        simp only [reduceCtorEq, false_iff]
        rintro ⟨-, -, -, -, lo, hi⟩
        omega
      simp only [ite_eq_right r, Option.some.injEq]
      constructor
      · rintro rfl
        refine ⟨g, rfl, rfl, ?_, by omega, by omega⟩
        exact Classical.byContradiction fun n => a (not_or.mp n)
      · rintro ⟨_, ⟨⟩, rfl, -⟩
        rfl
    · simp only [ite_eq_right e]
      by_cases a : cpu.activeUserRoot = 0 ∨ tcr &&& tg0Mask ≠ tg0ForGranule cpu.pinnedGranule
      · simp only [ite_eq_left a]
        simp only [reduceCtorEq, false_iff]
        rintro ⟨-, -, -, b, c, -⟩
        exact a.elim b fun n => n c
      simp only [ite_eq_right a]
      generalize valid : t0szValidForGranule cpu.pinnedGranule cpu.activeRootLevel (t0sz tcr) = ok
      cases ok with
      | true =>
        simp only [Bool.not_true, Bool.false_eq_true, ↓reduceIte, Option.some.injEq]
        constructor
        · rintro rfl
          simp only [not_or, Decidable.not_not] at a
          exact ⟨g, rfl, rfl, a.1, a.2, trivial⟩
        · rintro ⟨_, ⟨⟩, rfl, -⟩
          rfl
      | false =>
        simp only [Bool.not_false, ↓reduceIte, reduceCtorEq, false_iff]
        rintro ⟨-, -, -, -, -, w⟩
        contradiction

/-- Enabling lower-half walks requires a pinned root, its granule in TG0
    and a T0SZ that starts the walk at that root's level. -/
theorem setTcrFullGate_epd0_clear_matches_pinned {cpu cpu' : Cpu} {tcr : Word}
    (h : setTcrFullGate cpu tcr = some cpu') (enable : tcr &&& epd0 = 0) :
    cpu.activeUserRoot ≠ 0 ∧ tcr &&& tg0Mask = tg0ForGranule cpu.pinnedGranule ∧
    t0szValidForGranule cpu.pinnedGranule cpu.activeRootLevel (t0sz tcr) = true ∧
    (cpu.pinnedGranule ≤ 2 → cpu'.activeGranule = cpu.pinnedGranule) := by
  obtain ⟨g, dec, rfl, ok⟩ := (setTcrFullGate_iff _ _ _).mp h
  simp only [enable, ne_eq, not_true_eq_false, ↓reduceIte] at ok
  refine ⟨ok.1, ok.2.1, ok.2.2, fun le => ?_⟩
  rw [ok.2.1, tg0_roundtrip.1 _ le] at dec
  exact (Option.some.inj dec).symm

/-- Any accepted request leaves the pin and the root untouched, and the
    granule it records is the one TG0 encodes. -/
theorem setTcrFullGate_preserves {cpu cpu' : Cpu} {tcr : Word}
    (h : setTcrFullGate cpu tcr = some cpu') :
    cpu'.pinnedGranule = cpu.pinnedGranule ∧ cpu'.activeUserRoot = cpu.activeUserRoot ∧
    cpu'.activeRootLevel = cpu.activeRootLevel ∧
    granuleFromTG0 (tcr &&& tg0Mask) = some cpu'.activeGranule := by
  obtain ⟨g, dec, rfl, -⟩ := (setTcrFullGate_iff _ _ _).mp h
  exact ⟨rfl, rfl, rfl, dec⟩

/-- Over any sequence of accepted requests the pin, the root and its level
    stay fixed, so each EPD0=0 request is checked against the same pinned
    granule however the live granule drifted in between. -/
theorem setTcrFullGate_sequence (cpu : Cpu) (tcrs : List Word) (final : Cpu)
    (run : tcrs.foldlM setTcrFullGate cpu = some final) :
    final.pinnedGranule = cpu.pinnedGranule ∧ final.activeUserRoot = cpu.activeUserRoot ∧
    final.activeRootLevel = cpu.activeRootLevel := by
  induction tcrs generalizing cpu with
  | nil =>
    simp only [List.foldlM, pure, Option.some.injEq] at run
    subst run
    exact ⟨rfl, rfl, rfl⟩
  | cons tcr rest ih =>
    simp only [List.foldlM, bind, Option.bind] at run
    split at run
    · contradiction
    rename_i next step
    obtain ⟨a, b, c, -⟩ := setTcrFullGate_preserves step
    obtain ⟨d, e, f⟩ := ih next run
    exact ⟨d.trans a, e.trans b, f.trans c⟩

/-- A 4 KiB root pinned at L1 with T0SZ=25. After an accepted EPD0=1
    request with TG0=16K, the live granule is 16 KiB, but EPD0=0 still
    requires TG0=4K: the 16 KiB value is refused and the 4 KiB one admitted. -/
theorem drift_example :
    let cpu : Cpu := ⟨granule4K, granule4K, 0x40000, 1, 25⟩
    let hide : Word := 0x8000 ||| 0x80 ||| 25
    setTcrFullGate cpu hide = some ⟨granule4K, granule16K, 0x40000, 1, 25⟩ ∧
    setTcrFullGate ⟨granule4K, granule16K, 0x40000, 1, 25⟩ (0x8000 ||| 25) = none ∧
    setTcrFullGate ⟨granule4K, granule16K, 0x40000, 1, 25⟩ 25 =
      some ⟨granule4K, granule4K, 0x40000, 1, 25⟩ := by
  decide +kernel

end Sprr.TCR
