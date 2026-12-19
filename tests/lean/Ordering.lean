-- SPDX-License-Identifier: GPL-2.0-only
import Translations
import FrameCAS
import RootPins
import Retype

/-! Connect a packed frame observation to its abstract counters at the
    same linearization point. The equality premises are simulation
    obligations for the caller. They are not extracted from C. -/
namespace Sprr.Ordering

theorem protected_root {base : RootPins.Counts} {s : RootPins.State}
    (inv : RootPins.Exact base s) {c : RootPins.Phase} (mem : c ∈ s.cpus) (p : Nat)
    (held : RootPins.active c = some p ∨ RootPins.extra c = some p)
    (fr : BitVec 64) (tag : Retype.tag fr = 1)
    (pins : (Retype.pins fr).toNat = s.pins p) (q : Retype.Request) :
    Retype.status fr q ≠ 0 := by
  have pos := (RootPins.protected_root inv mem p held).1
  apply Retype.protected_rejected
  refine Or.inr (Or.inr ⟨by simp [Retype.table, tag], Or.inr (Or.inl ?_)⟩)
  intro zero
  rw [zero] at pins
  simp at pins
  omega

/-- A successful packed lock and promotion imply exclusion across
    intervening reference operations, including releases under TYPE_LOCK. -/
theorem promotion_excludes {s : ConcurrentRefs.State} (inv : ConcurrentRefs.Valid s)
    (free : s.snapshot = none) (seen current live : BitVec 64)
    (count : (RefCounts.read current).toNat = s.refs)
    (locked : (FrameCAS.lock seen current).2 = 0)
    (held : FrameCAS.Held (FrameCAS.lock seen current).1 live)
    (pageOK : Bool) (ok : (FrameCAS.finish (FrameCAS.lock seen current).1 live pageOK).2 = 0)
    (events : List ConcurrentRefs.Event) (keep : .unlock ∉ events) :
    let final := ConcurrentRefs.run (ConcurrentRefs.step s .lock) events
    final.reserved = 0 ∧ final.installed = 0 ∧ final.retiring = 0 := by
  have zero := (FrameCAS.publish _ _ pageOK held ok).2.1
  rw [(FrameCAS.lock_success _ _ locked).2.2.2.1] at zero
  rw [zero] at count
  have snap : (ConcurrentRefs.step s .lock).snapshot = some 0 := by
    rw [ConcurrentRefs.lock_captures free]
    simp [← count]
  have valid := ConcurrentRefs.step_valid inv .lock
  dsimp only
  rw [ConcurrentRefs.held_zero_run valid snap events keep]
  exact (ConcurrentRefs.zero_snapshot valid snap).2

/-- The two serial outcomes when a writable map races the promotion of
    an initially zero ordinary frame. Retries are internal to each call. -/
def race (mapFirst : Bool) : Nat × Nat × BitVec 64 :=
  let start := if mapFirst then FrameCAS.acquire 0 0 else (0, 0)
  let captured := (FrameCAS.lock start.1 start.1).1
  let (word, rc) := FrameCAS.finish captured captured true
  if mapFirst then (start.2, rc, word) else
    let mapping := FrameCAS.acquire word word
    (mapping.2, rc, mapping.1)

theorem race_outcomes : race true = (0, 16, 0x800) ∧ race false = (13, 0, 0xc1) := by
  decide +kernel

/- In the two-call host fixture only one CPU changes the PTE. The other
   tries to retype its target. These events separate the successful CAS
   from the subsequent store on each CPU. Failed CAS iterations stutter.
   A type-lock holder can finish only after its checks, which always pass
   for a zero-count frame in this particular fixture. -/
structure Trial where
  frame : BitVec 64
  mapping : Option Nat
  installed : Bool
  captured : Option (BitVec 64)
  promotion : Option Nat
  deriving DecidableEq

inductive Action where
  | acquire | install | lock | finish

def advance (s : Trial) : Action → Trial
  | .acquire =>
    if s.mapping.isSome then s else
      let (fr, rc) := FrameCAS.acquire s.frame s.frame
      if rc = 1 then s else { s with frame := fr, mapping := some rc }
  | .install =>
    if s.mapping = some 0 then { s with installed := true } else s
  | .lock =>
    if s.captured.isSome || s.promotion.isSome then s else
      let (fr, rc) := FrameCAS.lock s.frame s.frame
      if rc = 1 then s else { s with frame := fr, captured := some fr }
  | .finish =>
    match s.captured with
    | none => s
    | some saved =>
      let (fr, rc) := FrameCAS.finish saved s.frame true
      { s with frame := fr, captured := none, promotion := some rc }

def start : Trial := ⟨0, none, false, none, none⟩

/-- Candidate inductive invariant for the finite race. -/
private def states : List Trial :=
  [start, ⟨0x20, none, false, some 0x20, none⟩,
   ⟨0xc1, none, false, none, some 0⟩, ⟨0xc1, some 13, false, none, some 0⟩] ++
  [false, true].flatMap fun installed =>
    [⟨0x800, some 0, installed, none, none⟩,
     ⟨0x820, some 0, installed, some 0x820, none⟩,
     ⟨0x800, some 0, installed, none, some 16⟩]

private theorem closed (s : Trial) (h : s ∈ states) (a : Action) :
    advance s a ∈ states := by
  cases a <;> revert s <;> decide +kernel

def result (s : Trial) : Option (Nat × Nat × BitVec 64) := do
  let m ← s.mapping
  let r ← s.promotion
  if m = 0 ∧ !s.installed then none else some (m, r, s.frame)

/-- Every completed finite schedule agrees with one of the serial calls,
    including the final PTE. No fairness assumption or claim of progress. -/
theorem serializable (schedule : List Action) :
    let s := schedule.foldl advance start
    result s = none ∨ (result s = some (race true) ∧ s.installed) ∨
      (result s = some (race false) ∧ !s.installed) := by
  have stable : ∀ s ∈ states, schedule.foldl advance s ∈ states := by
    induction schedule with
    | nil => exact fun _ h => h
    | cons a as ih => exact fun s h => ih _ (closed s h a)
  have check : ∀ s ∈ states,
      result s = none ∨ (result s = some (race true) ∧ s.installed) ∨
      (result s = some (race false) ∧ !s.installed) := by decide +kernel
  exact check _ (stable start (by decide))

theorem both_orders :
    result ([.acquire, .lock, .finish, .install].foldl advance start) = some (race true) ∧
    result ([.lock, .acquire, .finish, .acquire].foldl advance start) = some (race false) := by
  decide +kernel

end Sprr.Ordering
