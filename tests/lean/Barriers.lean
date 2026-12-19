-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Instruction windows for gl2_pt_tlbi_all and gl2_pt_tlbi_local in
gl2_pt_core.c. Each Nat is one instruction word in CPU bit order.
This checks the encodings, order and scope of the entire supplied window.
Execution, reachability and the hardware effects of TLBI remain separate.
-/
namespace Sprr.Barriers

inductive Scope where
  | broadcast | localOnly
  deriving DecidableEq, Repr

inductive Op where
  | dsb (scope : Scope)
  | alle2 (scope : Scope)
  | alle1is
  | isb
  deriving DecidableEq, Repr

/-- AArch64 system instruction fields with Rt = 31. -/
private def system (op0 op1 crn crm op2 : Nat) : Nat :=
  0xd500001f ||| (op0 <<< 19) ||| (op1 <<< 16) ||| (crn <<< 12) |||
    (crm <<< 8) ||| (op2 <<< 5)

def encode : Op → Nat
  | .dsb .broadcast   => system 0 3 3 11 4
  | .dsb .localOnly   => system 0 3 3 7 4
  | .alle2 .broadcast => system 1 4 8 3 0
  | .alle2 .localOnly => system 1 4 8 7 0
  | .alle1is          => system 1 4 8 3 4
  | .isb              => system 0 3 3 15 6

def decode (word : Nat) : Option Op :=
  if word = 0xd5033b9f then some (.dsb .broadcast)
  else if word = 0xd503379f then some (.dsb .localOnly)
  else if word = 0xd50c831f then some (.alle2 .broadcast)
  else if word = 0xd50c871f then some (.alle2 .localOnly)
  else if word = 0xd50c839f then some .alle1is
  else if word = 0xd5033fdf then some .isb
  else none

theorem decode_iff (word : Nat) (op : Op) :
    decode word = some op ↔ word = encode op := by
  constructor
  · unfold decode
    intro h
    repeat' split at h
    all_goals cases h <;> subst word <;> decide
  · rintro rfl
    cases op with
    | dsb scope | alle2 scope => cases scope <;> decide
    | alle1is | isb => decide

def required : Scope → List Op
  | .broadcast => [.dsb .broadcast, .alle2 .broadcast, .alle1is, .dsb .broadcast, .isb]
  | .localOnly => [.dsb .localOnly, .alle2 .localOnly, .dsb .localOnly, .isb]

def encoding (s : Scope) : List Nat := (required s).map encode

/-- Unrecognized words stay in the list as none, so an extra instruction
    cannot be skipped, even when surrounded by the required instructions. -/
def classify (words : List Nat) : Option Scope :=
  let ops := words.map decode
  if ops = (required .broadcast).map some then some .broadcast
  else if ops = (required .localOnly).map some then some .localOnly
  else none

theorem classify_iff (words : List Nat) (s : Scope) :
    classify words = some s ↔ words.map decode = (required s).map some := by
  have distinct : (required .broadcast).map some ≠ (required .localOnly).map some := by decide
  unfold classify
  cases s <;> grind

private theorem list_decode_iff (words : List Nat) (ops : List Op) :
    words.map decode = ops.map some ↔ words = ops.map encode := by
  induction words generalizing ops with
  | nil => cases ops <;> simp
  | cons w ws ih => cases ops <;> simp [decode_iff, ih]

theorem exact_window (words : List Nat) (s : Scope) :
    classify words = some s ↔ words = encoding s := by
  rw [classify_iff, list_decode_iff]
  rfl

theorem scopes_disjoint (words : List Nat) (s t : Scope)
    (accepted : classify words = some s) (other : s ≠ t) :
    words ≠ encoding t := by
  intro eq
  have also := (exact_window words t).mpr eq
  exact other (Option.some.inj (accepted.symm.trans also))

/-- A classified sequence uses matching DSB and EL2 invalidation scopes.
    Only the broadcast form includes guest EL1 invalidation. -/
theorem matching_scopes (words : List Nat) (s t : Scope)
    (accepted : classify words = some s) :
    (some (.dsb t) ∈ words.map decode ↔ t = s) ∧
    (some (.alle2 t) ∈ words.map decode ↔ t = s) ∧
    (some .alle1is ∈ words.map decode ↔ s = .broadcast) := by
  rw [(classify_iff words s).mp accepted]
  cases s <;> cases t <;> decide

end Sprr.Barriers
