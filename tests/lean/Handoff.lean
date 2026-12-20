-- SPDX-License-Identifier: GPL-2.0-only
import FrameCAS

/-!
One ordinary-memory PTE location and its target's atomic frame word.
gl2_pt_xchg_entry replaces the PTE before gl2_pt_release_frame_ref drops
the displaced reference. gl2_pt_lock_type_frame uses an acquiring CAS.
We track a lower bound on visible PTE modifications, numbered in coherence
order from zero. Equal bits at different positions remain distinct.

The source-level ordering rules are assumptions of this model.

* A release publishes the writer's view, including earlier PTE stores in
  program order. Each successful frame-word RMW reads the immediately prior
  modification and continues its release sequences, even for a relaxed RMW.
* An acquiring CAS imports the view of the modification it reads. Subsequent
  ordinary coherent loads of that PTE cannot read below the imported bound.

No non-RMW frame store may intervene. The frame word is a single atomic object.
The PTE observation is a coherent load in the acquiring thread, not a hardware
walk. This does not establish compiler or ISA semantics, TLBI completion,
or ordering of unrelated stores through a formerly writable translation.
-/
namespace Sprr.Handoff
open RefCounts

structure Cell where
  word : Word
  /-- Highest PTE version published by a release sequence reaching this word. -/
  view : Nat
  deriving DecidableEq

/-- One successful frame RMW in modification order. Its written bits are
    arbitrary. The local contribution is zero for a non-release operation.
    Failed CAS retries and loads do not enter the modification order. -/
structure RMW where
  word : Word
  published : Nat

def extend (s : Cell) (r : RMW) : Cell :=
  ⟨r.word, max s.view r.published⟩

def chain (s : Cell) (rs : List RMW) : Cell := rs.foldl extend s

/-- Project one release attempt. The zero-count return is a no-op even
    though the helper returns success in the packed model. -/
def drop (s : Cell) (seen : Word) (writer : Nat) : Cell :=
  let (next, rc) := FrameCAS.release seen s.word
  if rc = 0 ∧ read seen ≠ 0 then extend s ⟨next, writer⟩ else s

def acquireView (s : Cell) (seen : Word) (prior : Nat) : Nat :=
  if (FrameCAS.lock seen s.word).2 = 0 then max prior s.view else prior

/-- Write-read coherence for an ordinary atomic load after the acquire.
    The source is an index into the same PTE's modification order. -/
def Coherent (view source : Nat) : Prop := view ≤ source

theorem drop_noop (s : Cell) (seen : Word) (writer : Nat)
    (skip : seen ≠ s.word ∨ read seen = 0) : drop s seen writer = s := by
  rcases skip with stale | zero
  · simp [drop, FrameCAS.release, FrameCAS.cas, stale]
    split <;> simp_all
  · simp [drop, zero]

theorem drop_publishes (s : Cell) (seen : Word) (writer : Nat)
    (ord : FrameCAS.ordinary s.word) (pos : read seen ≠ 0)
    (ok : (FrameCAS.release seen s.word).2 = 0) :
    (read (drop s seen writer).word).toNat + 1 = (read s.word).toNat ∧
    writer ≤ (drop s seen writer).view := by
  have eq : seen = s.word := by
    apply Classical.byContradiction
    intro stale
    rw [FrameCAS.stale_release seen s.word stale pos] at ok
    contradiction
  subst seen
  obtain ⟨_, down, _⟩ := FrameCAS.release_success s.word ord pos
  simp only [drop, ok, pos, ne_eq, not_false_eq_true, and_self, ↓reduceIte, extend]
  exact ⟨down, Nat.le_max_right _ _⟩

theorem chain_preserves (s : Cell) (rs : List RMW) : s.view ≤ (chain s rs).view := by
  induction rs generalizing s with
  | nil => exact Nat.le_refl _
  | cons r rs ih => exact Nat.le_trans (Nat.le_max_left _ _) (ih (extend s r))

/-- The ordered-before bound holds for every intervening successful RMW
    sequence, including changes that restore identical frame bits. -/
theorem handoff (s : Cell) (seen lockSeen : Word) (rs : List RMW)
    (store writer prior : Nat) (before : store ≤ writer)
    (ord : FrameCAS.ordinary s.word) (pos : read seen ≠ 0)
    (released : (FrameCAS.release seen s.word).2 = 0)
    (locked : (FrameCAS.lock lockSeen (chain (drop s seen writer) rs).word).2 = 0) :
    store ≤ acquireView (chain (drop s seen writer) rs) lockSeen prior := by
  have pub := (drop_publishes s seen writer ord pos released).2
  rw [acquireView, ite_eq_left locked]
  exact Nat.le_trans before (Nat.le_trans pub
    (Nat.le_trans (chain_preserves _ rs) (Nat.le_max_right _ _)))

/-- A coherent load after a successful lock cannot read a PTE version
    older than the preceding store. If there was no later PTE write, this
    identifies the exact source, independently of the stored bit pattern. -/
theorem no_stale (s : Cell) (seen lockSeen : Word) (rs : List RMW)
    (store writer prior source : Nat) (before : store ≤ writer)
    (ord : FrameCAS.ordinary s.word) (pos : read seen ≠ 0)
    (released : (FrameCAS.release seen s.word).2 = 0)
    (locked : (FrameCAS.lock lockSeen (chain (drop s seen writer) rs).word).2 = 0)
    (load : Coherent (acquireView (chain (drop s seen writer) rs) lockSeen prior) source) :
    store ≤ source ∧ (source ≤ store → source = store) := by
  have fresh := Nat.le_trans
    (handoff s seen lockSeen rs store writer prior before ord pos released locked) load
  exact ⟨fresh, fun last => Nat.le_antisymm last fresh⟩

/-- A successful promotion has both a zero snapshot at lock acquisition
    and the ordering bound. The count alone does not carry the latter. -/
theorem promotion (s : Cell) (seen lockSeen live : Word) (rs : List RMW)
    (store writer prior : Nat) (before : store ≤ writer)
    (ord : FrameCAS.ordinary s.word) (pos : read seen ≠ 0)
    (released : (FrameCAS.release seen s.word).2 = 0)
    (current : Cell) (atLock : chain (drop s seen writer) rs = current)
    (locked : (FrameCAS.lock lockSeen current.word).2 = 0)
    (held : FrameCAS.Held (FrameCAS.lock lockSeen current.word).1 live)
    (pageOK : Bool) (ok : (FrameCAS.finish (FrameCAS.lock lockSeen current.word).1 live pageOK).2 = 0) :
    read current.word = 0 ∧ store ≤ acquireView current lockSeen prior := by
  have zero := (FrameCAS.publish _ _ pageOK held ok).2.1
  rw [(FrameCAS.lock_success _ _ locked).2.2.2.1] at zero
  subst current
  exact ⟨zero, handoff s seen lockSeen rs store writer prior before ord pos released locked⟩

/-- A same-value non-release plain store can break the release sequence.
    This is a boundary of the model, not a claim of a store in this path.
    In both executions the lock sees word zero. Only the uninterrupted
    sequence excludes a read from PTE version zero by these rules. -/
theorem plain_store_boundary :
    let released := drop ⟨0x800, 0⟩ 0x800 1
    let continued := extend released ⟨released.word, 0⟩
    let replaced : Cell := ⟨released.word, 0⟩
    continued.word = 0 ∧ replaced.word = 0 ∧
    (FrameCAS.lock 0 continued.word).2 = 0 ∧ (FrameCAS.lock 0 replaced.word).2 = 0 ∧
    ¬ Coherent (acquireView continued 0 0) 0 ∧ Coherent (acquireView replaced 0 0) 0 := by
  unfold Coherent
  decide +kernel

end Sprr.Handoff
