-- SPDX-License-Identifier: GPL-2.0-only
import Barriers
import Handoff
import Invalidation

/-!
Interface between the packed frame lock, the emitted broadcast window and
the translation model. Every displaced PTE has its own coherence order.
The histories below are projections onto those locations. They must all
end at the same physical frame word and the same successful lock attempt.
The caller supplies that correspondence, the complete set of removals and
the hardware contract. This file does not define Arm instruction semantics.
-/
namespace Sprr.Completion

open Barriers Handoff Invalidation
open RefCounts (Word)

/-- Per-PTE view of the release that retired a writable reference. -/
structure Removal where
  start : Cell
  seen : Word
  store : Nat
  writer : Nat
  intervening : List RMW

def atLock (p : Removal) : Cell :=
  chain (drop p.start p.seen p.writer) p.intervening

def Retired (fr : Word) (p : Removal) : Prop :=
  p.store ≤ p.writer ∧ FrameCAS.ordinary p.start.word ∧ RefCounts.read p.seen ≠ 0 ∧
  (FrameCAS.release p.seen p.start.word).2 = 0 ∧ (atLock p).word = fr

/-- Start with no prior knowledge on the locking CPU. -/
def Imported (seen : Word) (ps : List Removal) : Prop :=
  ∀ p ∈ ps, p.store ≤ acquireView (atLock p) seen 0

theorem all_imported (fr seen : Word) (ps : List Removal)
    (retired : ∀ p ∈ ps, Retired fr p) (locked : (FrameCAS.lock seen fr).2 = 0) :
    Imported seen ps := by
  intro p mem
  obtain ⟨before, ord, pos, ok, last⟩ := retired p mem
  rw [← last] at locked
  exact handoff p.start p.seen seen p.intervening p.store p.writer 0 before ord pos ok locked

/-- Hardware obligation at this execution of the window. Once the acquiring
    CPU has imported the removals, executing the specified operations must
    reach each exposed CPU and settle its stale walks and stores. Scope
    includes translation regimes and shareability. A local invalidation
    supplies no such guarantee. -/
def Implements (s : Translations.State) (r : Round) (ops : List (Option Op))
    (seen : Word) (ps : List Removal) : Prop :=
  Imported seen ps → ops = (required .broadcast).map some → Covered s r ∧ Complete r

theorem drained (s : Translations.State) (r : Round) (words : List Nat)
    (fr seen : Word) (ps : List Removal)
    (valid : ConcurrentRefs.Valid s.refs) (ordinary : s.phase = .ordinary)
    (snapshot : s.refs.snapshot = some (RefCounts.read fr).toNat)
    (zero : RefCounts.read fr = 0)
    (retired : ∀ p ∈ ps, Retired fr p) (locked : (FrameCAS.lock seen fr).2 = 0)
    (code : classify words = some .broadcast)
    (hardware : Implements s r (words.map decode) seen ps) :
    (finish s r).phase = .drained ∧ (∀ cpu, (finish s r).cpu cpu = Translations.clear) ∧
    (finish s r).refs.installed = 0 := by
  have done := hardware (all_imported fr seen ps retired locked)
    ((classify_iff words .broadcast).mp code)
  rw [zero] at snapshot
  have guard : ready s := ⟨ordinary, snapshot⟩
  rw [refines valid r (fun _ => done), Translations.step, ite_eq_left guard]
  exact ⟨rfl, fun _ => rfl, (ConcurrentRefs.zero_snapshot valid snapshot).2.2.1⟩

/-- Two different PTEs retire in succession. The second decrement is an
    intervening RMW for the first PTE. Even an initially pending store
    and a racing fill may occur in this admitted example. -/
theorem two_removals (cpu : Nat) :
    let s : Translations.State :=
      ⟨⟨0, 0, 0, 0, some 0⟩, fun _ => ⟨false, false, true⟩, .ordinary⟩
    let r : Round := ⟨fun _ => true, fun _ =>
      [.invalidate, .race, .access .fill, .settleWalks, .drainStores]⟩
    let ps : List Removal :=
      [⟨⟨0x1000, 0⟩, 0x1000, 1, 1, [⟨0, 0⟩]⟩, ⟨⟨0x800, 0⟩, 0x800, 2, 2, []⟩]
    Imported 0 ps ∧ (finish s r).cpu cpu = Translations.clear := by
  intro s r ps
  have retired : ∀ p ∈ ps, Retired 0 p := by
    simp only [ps, List.forall_mem_cons]
    unfold Retired FrameCAS.ordinary
    decide +kernel
  refine ⟨all_imported 0 0 ps retired rfl, ?_⟩
  have valid : ConcurrentRefs.Valid s.refs := by simp [s, ConcurrentRefs.Valid]
  have hardware : Implements s r ((encoding .broadcast).map decode) 0 ps := by
    intro _ _
    refine ⟨fun _ _ => rfl, fun _ _ => ?_⟩
    exact ⟨[], [.race, .access .fill], [], [], rfl, List.not_mem_nil, List.not_mem_nil⟩
  exact (drained s r (encoding .broadcast) 0 0 ps valid rfl rfl rfl retired rfl rfl hardware).2.1 cpu

end Sprr.Completion
