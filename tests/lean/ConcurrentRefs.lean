-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Interleavings on one ORDINARY frame in gl2_pt_core.c, up to retyping.
The frame word and PTE exchanges are treated as atomic at their respective
linearization points. A successful compare-exchange checks the whole frame
word, including TYPE_LOCK. A retry or blocked action leaves the state alone.

The three populations count writable references across all participating
tables. Assume operations own their references, each PTE update is serialized
by its table lock, and only the type lock owner unlocks. We forget identities
and permit any ordering that can consume the required population. Same-frame
reuse is a stutter. A slow replacement of one writable alias by another on
this frame can be represented by adjacent publish and remove actions.

This models reference exclusion. It assumes the indicated program order and
does not establish weak-memory ordering, translation invalidation, progress,
DMA exclusion or permissions after a type change.
-/
namespace Sprr.ConcurrentRefs

def limit : Nat := 0x001fffffffffffff

structure State where
  refs : Nat
  reserved : Nat
  installed : Nat
  retiring : Nat
  /-- Count captured by the type lock CAS, retained by its owner. -/
  snapshot : Option Nat
  deriving DecidableEq, Repr

def initial : State := ⟨0, 0, 0, 0, none⟩

inductive Event where
  | reserve | publish | rollback | remove | release | lock | unlock
  deriving DecidableEq, Repr

/-- reserve is the increment in gl2_pt_acquire_single_leaf_frame.
    publish and remove are PTE updates. rollback drops the new reference
    after a failed update, release drops the displaced reference after
    removal. gl2_pt_release_frame_ref preserves the live TYPE_LOCK bit.
    lock captures the count in gl2_pt_lock_type_frame even when nonzero. -/
def step (s : State) : Event → State
  | .reserve =>
    if s.snapshot = none ∧ s.refs < limit then
      { s with refs := s.refs + 1, reserved := s.reserved + 1 }
    else s
  | .publish =>
    if s.reserved > 0 then
      { s with reserved := s.reserved - 1, installed := s.installed + 1 }
    else s
  | .rollback =>
    if s.reserved > 0 then
      { s with reserved := s.reserved - 1, refs := s.refs - 1 }
    else s
  | .remove =>
    if s.installed > 0 then
      { s with installed := s.installed - 1, retiring := s.retiring + 1 }
    else s
  | .release =>
    if s.retiring > 0 then
      { s with retiring := s.retiring - 1, refs := s.refs - 1 }
    else s
  | .lock =>
    if s.snapshot = none then { s with snapshot := some s.refs } else s
  | .unlock => { s with snapshot := none }

def run (s : State) (es : List Event) : State := es.foldl step s

/-- A nonzero snapshot may be stale after releases, but remains an upper bound. -/
def Valid (s : State) : Prop :=
  s.refs = s.reserved + s.installed + s.retiring ∧
  s.refs ≤ s.snapshot.getD limit ∧ s.snapshot.getD limit ≤ limit

theorem initial_valid : Valid initial := by
  simp [Valid, initial]

theorem step_valid {s : State} (h : Valid s) (e : Event) : Valid (step s e) := by
  unfold Valid at *
  cases e <;> simp only [step]
  case unlock => simp; omega
  all_goals split
  case reserve.isTrue =>
    rename_i room
    simp [room.1]
    omega
  all_goals first | exact h | (simp only [Option.getD_some]; omega)

theorem run_valid {s : State} (h : Valid s) (es : List Event) : Valid (run s es) := by
  induction es generalizing s with
  | nil => exact h
  | cons e es ih => exact ih (step_valid h e)

theorem zero_snapshot {s : State} (h : Valid s) (hz : s.snapshot = some 0) :
    s.refs = 0 ∧ s.reserved = 0 ∧ s.installed = 0 ∧ s.retiring = 0 := by
  simp [Valid, hz] at h
  omega

theorem held_zero {s : State} (h : Valid s) (hz : s.snapshot = some 0)
    {e : Event} (hne : e ≠ .unlock) : step s e = s := by
  obtain ⟨_, r, i, t⟩ := zero_snapshot h hz
  cases e <;> simp [step, hz, r, i, t] at *

theorem lock_captures {s : State} (free : s.snapshot = none) :
    step s .lock = { s with snapshot := some s.refs } := by
  simp [step, free]

/-- The two paths to gl2_pt_release_frame_ref can still make progress under
    TYPE_LOCK. The lock owner's original observation is unchanged. -/
theorem drop_ref {s : State} (h : Valid s) {e : Event}
    (drop : (e = .rollback ∧ s.reserved > 0) ∨ (e = .release ∧ s.retiring > 0)) :
    (step s e).refs + 1 = s.refs ∧ (step s e).snapshot = s.snapshot := by
  have counts := h.1
  rcases drop with ⟨rfl, live⟩ | ⟨rfl, live⟩ <;> simp [step, live] <;> omega

theorem locked_step {s : State} {n : Nat} (held : s.snapshot = some n)
    {e : Event} (hne : e ≠ .unlock) :
    (step s e).snapshot = some n ∧ (step s e).refs ≤ s.refs := by
  cases e <;> simp [step, held] at hne ⊢
  all_goals split <;> simp [held]

/-- No new count can be acquired under a held lock, even when previously
    reserved references are published or retired during the interval. -/
theorem locked_run {s : State} {n : Nat} (held : s.snapshot = some n)
    (es : List Event) (keep : .unlock ∉ es) :
    (run s es).snapshot = some n ∧ (run s es).refs ≤ s.refs := by
  induction es generalizing s with
  | nil => exact ⟨held, Nat.le_refl _⟩
  | cons e es ih =>
    simp only [List.mem_cons, not_or] at keep
    have one := locked_step held (Ne.symm keep.1)
    obtain ⟨last, bound⟩ := ih one.1 keep.2
    exact ⟨last, Nat.le_trans bound one.2⟩

theorem held_zero_run {s : State} (h : Valid s) (hz : s.snapshot = some 0)
    (es : List Event) (keep : .unlock ∉ es) : run s es = s := by
  induction es with
  | nil => rfl
  | cons e es ih =>
    simp only [List.mem_cons, not_or] at keep
    change run (step s e) es = s
    rw [held_zero h hz (Ne.symm keep.1)]
    exact ih keep.2

end Sprr.ConcurrentRefs
