-- SPDX-License-Identifier: GPL-2.0-only
import ConcurrentRefs

/-!
One ordinary frame until the first successful RETYPE or APPROVE_EXEC.
Allow a writable walk to finish after removal, a cached translation to
survive reference release, and a previously issued store to remain pending.
CPU identifiers are unbounded. Each bit means one or more such operations.

The hardware contract is explicit. Completion of gl2_pt_tlbi_all drains
earlier walks, cached translations and outstanding accesses on all relevant
CPUs. Later walks observe the preceding PTE removals. This assumption
includes the ordering from removal through release to the acquiring CAS.
The model does not derive this contract from the AArch64 memory model.
-/
namespace Sprr.Translations

structure Exposure where
  walk : Bool
  cached : Bool
  store : Bool
  deriving DecidableEq

def clear : Exposure := ⟨false, false, false⟩

inductive Access where
  | beginWalk | fill | issueStore | completeStore | evict

def access (x : Exposure) (installed : Nat) : Access → Exposure
  | .beginWalk => { x with walk := x.walk || installed > 0 }
  | .fill => { x with cached := x.cached || x.walk }
  | .issueStore => { x with store := x.store || x.cached }
  | .completeStore => { x with store := false }
  | .evict => { x with cached := false }

inductive Phase where
  | ordinary | drained | checked | published
  deriving DecidableEq

structure State where
  refs : ConcurrentRefs.State
  cpu : Nat → Exposure
  phase : Phase

def initial : State := ⟨ConcurrentRefs.initial, fun _ => clear, .ordinary⟩

inductive Event where
  | mapping (e : ConcurrentRefs.Event)
  | memory (cpu : Nat) (op : Access)
  | sync
  | check (passed : Bool)
  | publish

/-- Unlocking without publication abandons the promotion. A later attempt
    must synchronize again. Memory events remain possible in every phase. -/
def step (s : State) : Event → State
  | .mapping e =>
    if s.phase = .published then s else
      { s with refs := ConcurrentRefs.step s.refs e
               phase := if e = .unlock then .ordinary else s.phase }
  | .memory c op =>
    { s with cpu := fun i => if i = c then access (s.cpu i) s.refs.installed op else s.cpu i }
  | .sync =>
    if s.phase = .ordinary ∧ s.refs.snapshot = some 0 then
      { s with cpu := fun _ => clear, phase := .drained }
    else s
  | .check passed =>
    if s.phase = .drained then
      if passed then { s with phase := .checked }
      else { s with phase := .ordinary, refs := ConcurrentRefs.step s.refs .unlock }
    else s
  | .publish =>
    if s.phase = .checked then
      { s with phase := .published, refs := ConcurrentRefs.initial }
    else s

def run (s : State) (es : List Event) := es.foldl step s

def Safe (s : State) : Prop :=
  ConcurrentRefs.Valid s.refs ∧
  (s.phase ≠ .ordinary → (∀ c, s.cpu c = clear) ∧
    if s.phase = .published then s.refs = ConcurrentRefs.initial
    else s.refs.snapshot = some 0)

theorem initial_safe : Safe initial :=
  ⟨ConcurrentRefs.initial_valid, fun h => (h rfl).elim⟩

theorem quiet {s : State} (h : Safe s) (started : s.phase ≠ .ordinary) :
    s.refs.installed = 0 ∧ ∀ c, s.cpu c = clear := by
  obtain ⟨cpu, refs⟩ := h.2 started
  refine ⟨?_, cpu⟩
  split at refs
  · rw [refs]; rfl
  · exact (ConcurrentRefs.zero_snapshot h.1 refs).2.2.1

theorem step_safe {s : State} (h : Safe s) (e : Event) : Safe (step s e) := by
  cases e with
  | mapping m =>
    simp only [step]
    split
    · exact h
    · rename_i unpub
      refine ⟨ConcurrentRefs.step_valid h.1 m, ?_⟩
      by_cases unlock : m = .unlock
      · simp [unlock]
      simp only [ite_eq_right unlock]
      intro active
      obtain ⟨cpu, held⟩ := h.2 active
      rw [ite_eq_right unpub] at held ⊢
      exact ⟨cpu, by rw [ConcurrentRefs.held_zero h.1 held unlock, held]⟩
  | memory c op =>
    refine ⟨h.1, fun active => ⟨?_, (h.2 active).2⟩⟩
    obtain ⟨zero, cpu⟩ := quiet h active
    intro i
    cases op <;> simp [step, zero, cpu, access, clear]
  | sync =>
    simp only [step]
    split
    · rename_i guard
      exact ⟨h.1, fun _ => ⟨fun _ => rfl, guard.2⟩⟩
    · exact h
  | check passed =>
    simp only [step]
    split
    · rename_i phase
      have held := h.2 (by simp [phase])
      simp [phase] at held
      cases passed
      · exact ⟨ConcurrentRefs.step_valid h.1 .unlock, fun a => (a rfl).elim⟩
      · exact ⟨h.1, fun _ => held⟩
    · exact h
  | publish =>
    simp only [step]
    split
    · rename_i phase
      exact ⟨ConcurrentRefs.initial_valid, fun _ => ⟨(h.2 (by simp [phase])).1, rfl⟩⟩
    · exact h

theorem run_safe (es : List Event) : Safe (run initial es) := by
  suffices ∀ s, Safe s → Safe (run s es) from this initial initial_safe
  induction es with
  | nil => exact fun _ h => h
  | cons e es ih => exact fun s h => ih _ (step_safe h e)

theorem published_quiet (es : List Event) (cpu : Nat)
    (h : (run initial es).phase = .published) :
    (run initial es).cpu cpu = clear ∧ (run initial es).refs.installed = 0 := by
  have q := quiet (run_safe es) (by simp [h])
  exact ⟨q.2 cpu, q.1⟩

/-- Once the type is published this one-promotion model admits no more
    ordinary mappings. Even a late completion cannot reintroduce writes. -/
theorem published_stable {s : State} (h : Safe s) (pub : s.phase = .published)
    (e : Event) : step s e = s := by
  obtain ⟨zero, cpu⟩ := quiet h (by simp [pub])
  cases e with
  | memory c op =>
    have same : (fun i => if i = c then access (s.cpu i) s.refs.installed op
                           else s.cpu i) = s.cpu := by
      funext i
      cases op <;> simp [zero, cpu, access, clear]
    simp only [step, same]
  | _ => simp [step, pub]

/-- The completion of the global invalidation is what makes the frame
    quiet. No reference-count operation by itself clears a pending store. -/
theorem drain_boundary :
    let before := run initial [.mapping .reserve, .mapping .publish,
      .memory 0 .beginWalk, .mapping .remove, .mapping .release,
      .memory 0 .fill, .memory 0 .issueStore, .mapping .lock]
    before.refs.snapshot = some 0 ∧ (before.cpu 0).store = true ∧
    ((step before .sync).cpu 0).store = false ∧
    (run before [.sync, .check true, .publish]).phase = .published := by
  decide +kernel

end Sprr.Translations
