-- SPDX-License-Identifier: GPL-2.0-only
import Barriers

/-!
Scope assumptions for the two decoded TLBI windows, following Arm DDI0601
(2023-09), TLBI ALLE2IS, ALLE1IS and ALLE2. Assume the operations execute
at enabled EL2 without a trap and select the same effective security state
for EL2 and EL1. Model the VHE host EL2&0 and guest EL1&0 regimes only.

Targets describes the required scope. An implementation may invalidate
more entries. This file does not prove delivery, completion, ordering or
the behavior of GL2 hardware. The domain map and tags come from the caller.
-/
namespace Sprr.Regimes
open Barriers

structure Context where
  issuer : Nat
  domain : Nat → Nat
  security : Nat
  e2h : Bool
  tge : Bool

inductive Regime where
  | hostS1 | guestS1 | guestS2 | guestCombined
  deriving DecidableEq, Repr

/-- ASID is immaterial for global entries, as is VMID for host entries.
    No entry is excluded by either identifier or by its walk level. -/
structure Tag where
  cpu : Nat
  security : Nat
  asid : Nat
  vmid : Nat
  level : Nat
  regime : Regime

def Relevant (c : Context) (t : Tag) : Prop :=
  c.domain t.cpu = c.domain c.issuer ∧ t.security = c.security

/-- ALLE2 covers host Stage 1 locally or across the shareable domain.
    ALLE1IS covers both guest stages, including cached combinations that
    depend on those translations. Neither operation selects by TGE. -/
def Targets (c : Context) (t : Tag) (op : Op) : Prop :=
  Relevant c t ∧
    match op with
    | .alle2 scope => c.e2h = true ∧ t.regime = .hostS1 ∧
        (scope = .broadcast ∨ t.cpu = c.issuer)
    | .alle1is => t.regime = .guestS1 ∨ t.regime = .guestS2 ∨ t.regime = .guestCombined
    | .dsb _ | .isb => False

def Covers (words : List Nat) (c : Context) (t : Tag) : Prop :=
  ∃ op, some op ∈ words.map decode ∧ Targets c t op

/-- The required broadcast operation for a tag. -/
def requiredOp : Regime → Op
  | .hostS1 => .alle2 .broadcast
  | .guestS1 | .guestS2 | .guestCombined => .alle1is

variable {words : List Nat} {c : Context} {t : Tag}

theorem broadcast (code : classify words = some .broadcast)
    (vhe : c.e2h = true) (relevant : Relevant c t) :
    ∃ op, some op ∈ words.map decode ∧ Targets c t op := by
  refine ⟨requiredOp t.regime, ?_, relevant, ?_⟩
  · rw [(classify_iff _ _).mp code]
    cases t.regime <;> decide
  · cases t.regime <;> simp [requiredOp, vhe]

/-- Each tag has a unique matching operation in this particular window.
    Removing ALLE2IS loses host coverage. Removing ALLE1IS loses guest
    coverage, including a Stage-2-only entry. -/
theorem necessary (code : classify words = some .broadcast)
    {op : Op} (mem : some op ∈ words.map decode) (hit : Targets c t op) :
    op = requiredOp t.regime := by
  rw [(classify_iff _ _).mp code] at mem
  simp [required] at mem
  rcases mem with rfl | rfl | rfl | rfl | rfl <;>
    cases h : t.regime <;> simp [Targets, h, requiredOp] at hit ⊢

theorem matching_operation (code : classify words = some .broadcast)
    (vhe : c.e2h = true) (relevant : Relevant c t) :
    some (requiredOp t.regime) ∈ words.map decode ∧ Targets c t (requiredOp t.regime) := by
  obtain ⟨op, mem, hit⟩ := broadcast code vhe relevant
  rw [← necessary code mem hit]
  exact ⟨mem, hit⟩

/-- Test coverage of the surviving operations directly, without requiring
    that the shorter sequence still pass the exact-window classifier. -/
theorem missing_operation (code : classify words = some .broadcast) (c : Context) (t : Tag) :
    ¬Covers (words.filter (fun w => w != encode (requiredOp t.regime))) c t := by
  rintro ⟨op, mem, hit⟩
  obtain ⟨w, kept, dec⟩ := List.mem_map.mp mem
  obtain ⟨old, different⟩ := List.mem_filter.mp kept
  have member : some op ∈ words.map decode := List.mem_map.mpr ⟨w, old, dec⟩
  rw [(decode_iff w op).mp dec, necessary code member hit] at different
  simp at different

theorem broadcast_iff (code : classify words = some .broadcast)
    (vhe : c.e2h = true) : Covers words c t ↔ Relevant c t := by
  constructor
  · rintro ⟨_, _, hit⟩
    exact hit.1
  · exact broadcast code vhe

theorem local_iff (code : classify words = some .localOnly)
    (vhe : c.e2h = true) :
    Covers words c t ↔ t.cpu = c.issuer ∧ t.security = c.security ∧ t.regime = .hostS1 := by
  unfold Covers
  rw [(classify_iff _ _).mp code]
  simp [required, Targets, Relevant, vhe]
  grind

theorem local_exclusion (code : classify words = some .localOnly)
    (vhe : c.e2h = true) (outside : t.cpu ≠ c.issuer ∨ t.regime ≠ .hostS1) :
    ¬Covers words c t := by
  rw [local_iff code vhe]
  grind

/-- The two TGE modes and changes of level, ASID or VMID have identical
    scope for every operation understood by the decoder. -/
theorem independent (c : Context) (t : Tag) (op : Op) (mode : Bool)
    (asid vmid level : Nat) :
    Targets { c with tge := mode } { t with asid, vmid, level } op ↔ Targets c t op := by
  cases op <;> rfl

end Sprr.Regimes
