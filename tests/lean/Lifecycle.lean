-- SPDX-License-Identifier: GPL-2.0-only
import AdoptLeaves
import AdoptTables
import Retype
import Frames

/-! Connect sequential accounting and ownership at operation boundaries.
During ADOPT, tables and initially ordinary data frames are separate
projections over disjoint PFNs. Both walks are stable. Each leaf here
covers a single 16 KiB frame. A final flag summarizes late validation. -/
namespace Sprr.Lifecycle

/-- An ordinary frame with a writable alias cannot be promoted, even
    after any finite sequence of single-slot updates. -/
theorem no_live_promotion (s : Frames.State) (inv : Frames.Exact s)
    (updates : List Frames.Update) (p : Nat) (fr : BitVec 64) (q : Retype.Request)
    (count : (fr >>> 11).toNat = (Frames.run s updates).refs p)
    (live : some p ∈ (Frames.run s updates).slots) (target : Retype.table q.target) :
    Retype.status fr q ≠ 0 := by
  intro ok
  have zero := ((Retype.promotion_iff fr q target).mp ok).2.2.1
  rw [zero, (Frames.run_exact inv updates p).1] at count
  have pos := List.count_pos_iff.mpr live
  simp at count
  omega

open AdoptLeaves

/-- The failing leaf does not contribute to the rollback budget. -/
def progress (t : Table) : List Leaf → Table × Nat
  | [] => (t, 0)
  | l :: ls =>
    match acquire (t l.pfn) l.access with
    | none => (t, 0)
    | some f =>
      let (next, done) := progress (put t l.pfn f) ls
      (next, done + 1)

theorem progress_spec (t : Table) (xs : List Leaf) :
    walk t (xs.take (progress t xs).2) = some (progress t xs).1 ∧
    (walk t xs = some (progress t xs).1 ↔ (progress t xs).2 = xs.length) := by
  induction xs generalizing t with
  | nil => simp [progress, walk]
  | cons l ls ih =>
    cases h : acquire (t l.pfn) l.access with
    | none => simp [progress, h, walk]
    | some f => simpa [progress, walk, h] using ih (put t l.pfn f)

structure Result where
  active : Bool
  tables : AdoptTables.State
  data : Table

/-- The caller supplies valid-entry counts and root pins for claimed tables. -/
def decorate (s : AdoptTables.State) (w : AdoptTables.Walk) (n : Nat)
    (extra : AdoptTables.State) : AdoptTables.State :=
  fun p => if p ∈ ((AdoptTables.pre w).take n).map AdoptTables.Table.pfn
           then s p ||| extra p else s p

def adopt (s : AdoptTables.State) (w : AdoptTables.Walk) (xs : List Leaf)
    (extra : AdoptTables.State) (finalOK : Bool) : Result :=
  let ts := AdoptTables.pre w
  let (claimed, n) := AdoptTables.claim s ts
  if n ≠ ts.length then
    ⟨false, AdoptTables.finishWalk claimed w n true, initial⟩
  else
    let (data, done) := progress initial xs
    let mid := decorate claimed w n extra
    if done = xs.length ∧ finalOK then
      ⟨true, AdoptTables.finishWalk mid w n false, data⟩
    else
      ⟨false, AdoptTables.finishWalk mid w n true, replay data (xs.take done)⟩

theorem refusal_restores (s : AdoptTables.State) (w : AdoptTables.Walk)
    (xs : List Leaf) (extra : AdoptTables.State) (finalOK : Bool)
    (canonical : AdoptTables.Canonical s)
    (failure : (adopt s w xs extra finalOK).active = false) :
    adopt s w xs extra finalOK = ⟨false, s, initial⟩ := by
  unfold adopt at *
  dsimp only at *
  by_cases short : (AdoptTables.claim s (AdoptTables.pre w)).2 ≠ (AdoptTables.pre w).length
  · rw [ite_eq_left short, AdoptTables.rollback s w canonical]
  rw [ite_eq_right short] at failure ⊢
  split
  · rename_i committed
    rw [ite_eq_left committed] at failure
    contradiction
  · rw [rollback_prefix (progress_spec initial xs).1]
    congr 1
    apply AdoptTables.restored s w canonical
    intro p outside
    rw [decorate, ite_eq_right outside]
    exact (AdoptTables.claim_spec s _).outside p outside

def writes : Frame → Nat
  | .ordinary n => n
  | .executable _ => 0

def execs : Frame → Nat
  | .ordinary _ => 0
  | .executable n => n

private theorem acquired_counts (f g : Frame) (a : Access) (ok : acquire f a = some g) :
    writes g = writes f + (if a = .write then 1 else 0) ∧
    execs g = execs f + (if a = .exec then 1 else 0) := by
  cases f <;> cases a <;> simp [acquire] at ok
  all_goals
    first | subst g | obtain ⟨h, rfl⟩ := ok
    simp_all [writes, execs]

/-- The two kinds of counted alias are accounted for independently. -/
theorem walk_counts (t after : Table) (xs : List Leaf) (p : Nat)
    (ok : walk t xs = some after) :
    writes (after p) = writes (t p) + xs.count ⟨p, .write⟩ ∧
    execs (after p) = execs (t p) + xs.count ⟨p, .exec⟩ := by
  induction xs generalizing t with
  | nil => simp [walk] at ok; simp [ok]
  | cons l ls ih =>
    simp only [walk] at ok
    split at ok
    · contradiction
    · rename_i f got
      obtain ⟨w, x⟩ := ih _ ok
      obtain ⟨wa, xa⟩ := acquired_counts _ _ _ got
      rcases l with ⟨q, a⟩
      by_cases eq : p = q
      · subst q
        simp [put, List.count_cons, w, x, wa, xa, Nat.add_assoc, Nat.add_comm, Nat.add_left_comm] at *
      · simp [put, eq, Ne.symm eq] at w x ⊢
        exact ⟨w, x⟩

theorem completed_iff (t : Table) (xs : List Leaf) :
    (progress t xs).2 = xs.length ↔ (walk t xs).isSome := by
  induction xs generalizing t with
  | nil => simp [progress, walk]
  | cons l ls ih =>
    cases h : acquire (t l.pfn) l.access with
    | none => simp [progress, h, walk]
    | some f => simpa [progress, walk, h] using ih (put t l.pfn f)

/-- Exact activation conditions for the modeled passes. -/
theorem active_iff (s : AdoptTables.State) (w : AdoptTables.Walk)
    (xs : List Leaf) (extra : AdoptTables.State) (finalOK : Bool) :
    let pfns := (AdoptTables.pre w).map AdoptTables.Table.pfn
    (adopt s w xs extra finalOK).active = true ↔
      pfns.Nodup ∧ (∀ p ∈ pfns, AdoptTables.claimable (s p) = true) ∧
      (walk initial xs).isSome ∧ finalOK := by
  dsimp only
  rw [← and_assoc, ← AdoptTables.complete, ← completed_iff]
  unfold adopt
  dsimp only
  split
  · simp_all
  · split <;> simp_all

theorem active_walk (s : AdoptTables.State) (w : AdoptTables.Walk)
    (xs : List Leaf) (extra : AdoptTables.State) (finalOK : Bool)
    (ok : (adopt s w xs extra finalOK).active = true) :
    walk initial xs = some (adopt s w xs extra finalOK).data := by
  unfold adopt at *
  dsimp only at *
  split
  · rename_i short
    rw [ite_eq_left short] at ok
    contradiction
  · split
    · rename_i passed
      exact (progress_spec initial xs).2.mpr passed.1
    · grind

/-- Successful activation excludes a writable and a kernel-executable
    alias of the same data frame in either order, even across tables. -/
theorem no_mixed_aliases (s : AdoptTables.State) (w : AdoptTables.Walk)
    (xs : List Leaf) (extra : AdoptTables.State) (finalOK : Bool)
    (ok : (adopt s w xs extra finalOK).active = true) (p : Nat) :
    ¬ (⟨p, .write⟩ ∈ xs ∧ ⟨p, .exec⟩ ∈ xs) := by
  have counts := walk_counts _ _ xs p (active_walk _ _ _ _ _ ok)
  rintro ⟨hw, hx⟩
  have pw := List.count_pos_iff.mpr hw
  have px := List.count_pos_iff.mpr hx
  cases h : (adopt s w xs extra finalOK).data p <;>
    simp only [h, writes, execs, initial] at counts <;> omega

end Sprr.Lifecycle
