-- SPDX-License-Identifier: GPL-2.0-only
import Translations

/-!
Refine gl2_pt_tlbi_all in Translations into per-CPU completion
obligations for the same ordinary frame. History is a projection of the
interval from ordering prior PTE removals to return of the trailing DSB.
Other CPUs can still walk, fill and issue accesses during this interval.
The promoter holds the zero-count type lock throughout. Reference events
other than unlock stutter under that lock (ConcurrentRefs.held_zero_run).

The milestones below describe effects required of the hardware, not extra
instructions, software acknowledgments or a proof of AArch64 semantics.
They may coincide. Effective scope must cover the relevant translation
regimes and tags on each participating CPU. The DSB may return only after
old walk results are unusable and accesses through them have completed.
Later walks must observe the removals. The model tracks writable exposure
and outstanding stores, not reads, DMA or instruction visibility.
-/
namespace Sprr.Invalidation

open Translations (State Exposure clear)

inductive LocalEvent where
  | access (op : Translations.Access)
  /-- An overlapping walk that can still observe a removed PTE. -/
  | race
  /-- Invalidation reaches the CPU. A stale walk may still fill. -/
  | invalidate
  /-- No old walk or racing fill can supply a translation any longer. -/
  | settleWalks
  /-- Stores through invalidated translations have completed. -/
  | drainStores

structure Local where
  x : Exposure
  received : Bool

def tick (scope : Bool) (installed : Nat) (l : Local) : LocalEvent → Local
  | .access op => { l with x := Translations.access l.x installed op }
  | .race => { l with x.walk := true }
  | .invalidate =>
    if scope then { l with x.cached := false, received := true } else l
  | .settleWalks =>
    if l.received then { l with x.walk := false, x.cached := false } else l
  | .drainStores => if scope then { l with x.store := false } else l

def execute (scope : Bool) (installed : Nat) (l : Local) (es : List LocalEvent) :=
  es.foldl (tick scope installed) l

/-- The final stale walk may overlap delivery. After settlement no new
    stale walk may appear, even between settlement and store completion. -/
def Fenced (es : List LocalEvent) : Prop :=
  ∃ before racing pending after : List LocalEvent,
    es = before ++ .invalidate :: (racing ++ .settleWalks :: (pending ++ .drainStores :: after)) ∧
    .race ∉ pending ∧ .race ∉ after

structure Round where
  scope : Nat → Bool
  history : Nat → List LocalEvent

/-- Include every CPU that could contribute a hazard, even if its only
    exposure is a late walk absent from the initial snapshot. -/
def Covered (s : State) (r : Round) : Prop :=
  ∀ c, s.cpu c ≠ clear ∨ .race ∈ r.history c → r.scope c = true

def Complete (r : Round) : Prop :=
  ∀ c, r.scope c = true → Fenced (r.history c)

private theorem received (l : Local) (h : l.received = true) (es : List LocalEvent) :
    (execute true 0 l es).received = true := by
  induction es generalizing l with
  | nil => exact h
  | cons e es ih =>
    apply ih (tick true 0 l e)
    cases e <;> simp [tick, h]

private theorem no_source (scope : Bool) (l : Local)
    (h : l.x.walk = false ∧ l.x.cached = false)
    (es : List LocalEvent) (ordered : .race ∉ es) :
    let last := execute scope 0 l es
    last.x.walk = false ∧ last.x.cached = false := by
  induction es generalizing l with
  | nil => exact h
  | cons e es ih =>
    simp only [List.mem_cons, not_or] at ordered
    apply ih (tick scope 0 l e) _ ordered.2
    cases e with
    | access op => cases op <;> simp [tick, Translations.access, h.1, h.2]
    | race => exact (ordered.1 rfl).elim
    | settleWalks => cases hr : l.received <;> simp [tick, hr, h.1, h.2]
    | _ => cases scope <;> simp [tick, h.1, h.2]

private theorem stays_clear (scope : Bool) (l : Local) (h : l.x = clear)
    (es : List LocalEvent) (ordered : .race ∉ es) :
    (execute scope 0 l es).x = clear := by
  induction es generalizing l with
  | nil => exact h
  | cons e es ih =>
    simp only [List.mem_cons, not_or] at ordered
    apply ih (tick scope 0 l e) _ ordered.2
    cases e with
    | access op => cases op <;> simp [tick, Translations.access, h, clear]
    | race => exact (ordered.1 rfl).elim
    | settleWalks => cases hr : l.received <;> simp [tick, hr, h, clear]
    | _ => cases scope <;> simp [tick, h, clear]

theorem local_completion (x : Exposure) (es : List LocalEvent) (done : Fenced es) :
    (execute true 0 ⟨x, false⟩ es).x = clear := by
  obtain ⟨a, b, c, d, rfl, early, late⟩ := done
  let delivered := tick true 0 (execute true 0 ⟨x, false⟩ a) .invalidate
  let raced := execute true 0 delivered b
  let sealed := tick true 0 raced .settleWalks
  let rest := execute true 0 sealed c
  have ack : raced.received = true := received delivered rfl b
  have settled : sealed.x.walk = false ∧ sealed.x.cached = false := by
    simp [sealed, tick, ack]
  have empty : rest.x.walk = false ∧ rest.x.cached = false := no_source true sealed settled c early
  simp only [execute, List.foldl_append, List.foldl_cons]
  apply stays_clear true (tick true 0 rest .drainStores) _ d late
  simp [tick, empty.1, empty.2, clear]

abbrev ready (s : State) : Prop := s.phase = .ordinary ∧ s.refs.snapshot = some 0

/-- No global clearing operation. Each CPU returns its local result. -/
def finish (s : State) (r : Round) : State :=
  if ready s then
    { s with
      cpu := fun c => (execute (r.scope c) s.refs.installed ⟨s.cpu c, false⟩ (r.history c)).x
      phase := .drained }
  else s

theorem refines {s : State} (valid : ConcurrentRefs.Valid s.refs) (r : Round)
    (contract : ready s → Covered s r ∧ Complete r) :
    finish s r = Translations.step s .sync := by
  unfold finish
  simp only [Translations.step, ready]
  split
  · rename_i guard
    obtain ⟨coverage, done⟩ := contract guard
    have zero := (ConcurrentRefs.zero_snapshot valid guard.2).2.2.1
    rw [zero]
    congr 1
    funext c
    cases reach : r.scope c with
    | true => exact local_completion _ _ (done c reach)
    | false =>
      have clean : s.cpu c = clear ∧ .race ∉ r.history c := by
        have none : ¬(s.cpu c ≠ clear ∨ .race ∈ r.history c) :=
          fun exposed => Bool.false_ne_true (reach.symm.trans (coverage c exposed))
        simpa using none
      exact stays_clear false _ clean.1 _ clean.2
  · rfl

inductive Event where
  | mapping (e : ConcurrentRefs.Event)
  | memory (cpu : Nat) (op : Translations.Access)
  | sync (r : Round)
  | check (passed : Bool)
  | publish

def erase : Event → Translations.Event
  | .mapping e => .mapping e
  | .memory c op => .memory c op
  | .sync _ => .sync
  | .check ok => .check ok
  | .publish => .publish

def step (s : State) (e : Event) : State :=
  match e with
  | .sync r => finish s r
  | _ => Translations.step s (erase e)

def run (s : State) (es : List Event) := es.foldl step s

def obligation (s : State) : Event → Prop
  | .sync r => ready s → Covered s r ∧ Complete r
  | _ => True

/-- A fresh completion witness is required for each promoted attempt,
    including one after an earlier failed check and unlock. -/
def Admitted (s : State) : List Event → Prop
  | [] => True
  | e :: es => obligation s e ∧ Admitted (step s e) es

theorem run_refines {s : State} (safe : Translations.Safe s) (es : List Event)
    (validTrace : Admitted s es) :
    run s es = Translations.run s (es.map erase) := by
  induction es generalizing s with
  | nil => rfl
  | cons e es ih =>
    have one : step s e = Translations.step s (erase e) := by
      cases e with
      | sync r => exact refines safe.1 r validTrace.1
      | _ => rfl
    have next := Translations.step_safe safe (erase e)
    rw [← one] at next
    exact (ih next validTrace.2).trans (by rw [one]; rfl)

theorem published_quiet (es : List Event) (cpu : Nat)
    (validTrace : Admitted Translations.initial es)
    (pub : (run Translations.initial es).phase = .published) :
    (run Translations.initial es).cpu cpu = clear ∧
      (run Translations.initial es).refs.installed = 0 := by
  rw [run_refines Translations.initial_safe es validTrace] at pub ⊢
  exact Translations.published_quiet _ cpu pub

/-- A racing fill can issue a store after the initial eviction. Settlement
    drops its translation, while the store still needs to complete. -/
private def racing : List LocalEvent :=
  [.invalidate, .race, .access .fill, .access .issueStore]

theorem boundaries :
    let start : Local := ⟨clear, false⟩
    let settled := racing ++ [.settleWalks]
    let full := settled ++ [.drainStores]
    (execute true 0 start (racing ++ [.drainStores])).x.cached = true ∧
    (execute true 0 start settled).x = ⟨false, false, true⟩ ∧
    (execute true 0 start full).x = clear ∧
    (execute false 0 start full).x.store = true ∧
    (execute true 0 start (full ++ [.race, .access .fill])).x.cached = true := by
  decide +kernel

/-- A nonempty admitted example with a stale walk during delivery and a
    subsequent successful publication. -/
theorem example_publication :
    let round : Round := ⟨fun _ => true, fun _ => racing ++ [.settleWalks, .drainStores]⟩
    let es := [Event.mapping .reserve, .mapping .publish, .mapping .remove,
      .mapping .release, .mapping .lock, .sync round, .check true, .publish]
    Admitted Translations.initial es ∧ (run Translations.initial es).phase = .published := by
  have witness : Fenced (racing ++ [.settleWalks, .drainStores]) := by
    exact ⟨[], [.race, .access .fill, .access .issueStore], [], [], rfl,
      List.not_mem_nil, List.not_mem_nil⟩
  constructor
  · simp [Admitted, obligation, Covered, Complete, witness]
  · decide +kernel

end Sprr.Invalidation
