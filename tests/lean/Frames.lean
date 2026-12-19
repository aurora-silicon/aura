-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Sequential accounting for ordinary frames in gl2_pt_core.c, after table and
permission checks. Each slot records only the PFN of a writable reference
(`none` for no such reference). The list includes all contributing slots, even
aliases in different tables. Frames keep their type throughout. We assume the
table lock and any hardware updates preserve the old slot's reference until
the exchange. We do not model concurrent writers, the descriptor checks,
valid-entry counters, ADOPT, or multi-frame leaves.

The invariant is at operation boundaries. A successful acquisition temporarily
owns one extra reference until the exchange commits or rolls back.
-/

namespace Sprr.Frames

/-- GL2_FR_WIDE_REF_MAX, the ordinary-frame count in bits 63:11. -/
def limit : Nat := 0x001fffffffffffff

abbrev Slot := Option Nat
abbrev Counts := Nat → Nat

structure State where
  slots : List Slot
  refs : Counts

def Exact (s : State) : Prop :=
  ∀ p, s.refs p = s.slots.count (some p) ∧ s.refs p ≤ limit

def weight (slot : Slot) (p : Nat) : Nat := if slot == some p then 1 else 0

def fits (refs : Counts) : Slot → Bool
  | none => true
  | some p => decide (refs p < limit)

def acquire (refs : Counts) (slot : Slot) : Counts := fun p => refs p + weight slot p

/-- Nat subtraction also models the zero guard in gl2_pt_release_frame_ref. -/
def release (refs : Counts) (slot : Slot) : Counts := fun p => refs p - weight slot p

inductive Outcome where
  | ok | retry | overflow | invalid

/-- After the initial compare in gl2_pt_cmpxchg_entry. The exchange itself
may still fail. gl2_pt_xchg_entry corresponds to a guaranteed success. -/
def slow (s : State) (i : Nat) (old new : Slot) (success : Bool) : State × Outcome :=
  if fits s.refs new then
    let held := acquire s.refs new
    if success then
      (⟨s.slots.set i new, release held old⟩, .ok)
    else
      (⟨s.slots, release held new⟩, .retry)
  else (s, .overflow)

structure Update where
  index : Nat
  new : Slot
  success : Bool
  /-- Eligibility from the remaining gl2_pt_can_reuse_l3_wref checks. -/
  reuse : Bool

def step (s : State) (u : Update) : State × Outcome :=
  if h : u.index < s.slots.length then
    let old := s.slots[u.index]
    if u.reuse && old.isSome && old == u.new then
      (s, if u.success then .ok else .retry)
    else slow s u.index old u.new u.success
  else (s, .invalid)

theorem rollback (refs : Counts) (slot : Slot) :
    release (acquire refs slot) slot = refs := by
  funext p
  simp [release, acquire]

/-- Reusing an existing reference has the same accounting even at saturation.
Only claim equal status when a temporary increment fits. -/
theorem reuse_equivalent (s : State) (i : Nat) (h : i < s.slots.length)
    (success : Bool) :
    let old := s.slots[i]
    let result := slow s i old old success
    result.1 = s ∧ (fits s.refs old → result.2 = if success then .ok else .retry) := by
  cases room : fits s.refs s.slots[i] <;> cases success <;> simp [slow, room, rollback]

theorem failed_unchanged (s : State) (u : Update) (failed : (step s u).2 ≠ .ok) :
    (step s u).1 = s := by
  revert failed
  unfold step
  split
  · dsimp only
    split
    · exact fun _ => rfl
    · unfold slow
      split
      · cases u.success <;> simp [rollback]
      · exact fun _ => rfl
  · exact fun _ => rfl

theorem committed_slots (s : State) (u : Update) (ok : (step s u).2 = .ok) :
    (step s u).1.slots = s.slots.set u.index u.new := by
  revert ok
  unfold step
  split
  · rename_i h
    dsimp only
    split
    · rename_i eligible
      simp only [Bool.and_eq_true, beq_iff_eq] at eligible
      rw [← eligible.2, List.set_getElem_self h]
      exact fun _ => rfl
    · unfold slow
      split
      · cases u.success <;> simp
      · simp
  · simp

private theorem count_set (slots : List Slot) (i : Nat) (h : i < slots.length)
    (new : Slot) (p : Nat) :
    (slots.set i new).count (some p) + weight slots[i] p =
      slots.count (some p) + weight new p := by
  induction slots generalizing i with
  | nil => simp at h
  | cons x xs ih =>
    cases i with
    | zero => simp [List.count_cons, weight, Nat.add_right_comm]
    | succ i =>
      have ihset := ih i (by simpa using h)
      simp only [List.set_cons_succ, List.count_cons, List.getElem_cons_succ]
      omega

/-- The old reference is present before the exchange, so dropping it cannot
silently encounter zero in gl2_pt_release_frame_ref. -/
theorem old_held {s : State} (inv : Exact s) (i : Nat) (h : i < s.slots.length)
    (p : Nat) (old : s.slots[i] = some p) : 0 < s.refs p := by
  rw [(inv p).1, List.count_pos_iff, ← old]
  exact List.getElem_mem h

theorem held_bounded {s : State} (inv : Exact s) (new : Slot)
    (room : fits s.refs new) (p : Nat) : acquire s.refs new p ≤ limit := by
  have bound := (inv p).2
  cases new with
  | none => simpa [acquire, weight]
  | some q =>
    by_cases eq : q = p
    · subst q
      simp [fits] at room
      simp [acquire, weight]
      omega
    · simpa [acquire, weight, eq]

theorem step_exact {s : State} (inv : Exact s) (u : Update) : Exact (step s u).1 := by
  unfold step
  split
  · rename_i h
    simp only
    split
    · exact inv
    · unfold slow
      split
      · rename_i room
        cases u.success
        · simpa only [Bool.false_eq_true, ↓reduceIte, rollback] using inv
        · intro p
          have count := count_set s.slots u.index h u.new p
          have before := (inv p).1
          have bound := held_bounded inv u.new room p
          simp only [acquire] at bound
          simp only [↓reduceIte, release, acquire]
          omega
      · exact inv
  · exact inv

def run (s : State) (updates : List Update) : State :=
  updates.foldl (fun acc u => (step acc u).1) s

theorem run_exact {s : State} (inv : Exact s) (updates : List Update) :
    Exact (run s updates) := by
  induction updates generalizing s with
  | nil => exact inv
  | cons u us ih => exact ih (step_exact inv u)

/-- As in the host differential test, disable the same-frame optimization. -/
def disableReuse (u : Update) : Update := { u with reuse := false }

theorem step_without_reuse (s : State) (u : Update) :
    (step s (disableReuse u)).1 = (step s u).1 := by
  by_cases h : u.index < s.slots.length
  · simp [step, disableReuse, h]
    split
    · rename_i eligible
      rw [← eligible.2]
      exact (reuse_equivalent s u.index h u.success).1
    · rfl
  · simp [step, disableReuse, h]

/-- For any fixed trace, the accounting projection is independent of reuse.
The trace fixes the exchange outcomes and ignores status-dependent callers. -/
theorem run_without_reuse (s : State) (updates : List Update) :
    run s (updates.map disableReuse) = run s updates := by
  induction updates generalizing s with
  | nil => rfl
  | cons u us ih =>
    simp only [List.map_cons, run, List.foldl_cons, step_without_reuse]
    exact ih _

end Sprr.Frames
