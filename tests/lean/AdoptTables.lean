-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Table-frame changes in gl2_pt_activate_and_adopt, gl2_pt_adopt_claim_table
and gl2_pt_adopt_finish_tables. The walk is a stable, finite unfolding of
table descriptors in slot order. Leaves and invalid entries are omitted.
The caller supplies levels and the root flag, with no children at level 3.
An address, attribute or GPU-memory rejection stops before the next claim.

We assume exclusive access, a recorded count at a claim boundary and no
counter wrap. TLBI, activation and the separate leaf rollback are outside
this model. A repeated PFN is permitted in the input walk.
-/
namespace Sprr.AdoptTables

abbrev Word := BitVec 64
abbrev State := Nat → Word

structure Table where
  pfn : Nat
  level : BitVec 2
  root : Bool

inductive Walk where
  | endWalk
  | node (t : Table) (children siblings : Walk)

/-- Pass 1 claims on entry, before descending. -/
def pre : Walk → List Table
  | .endWalk => []
  | .node t children siblings => t :: (pre children ++ pre siblings)

/-- Finish consumes a unit of the typed_count budget on entry but writes
    the frame on exit. Even after exhausting the budget it unwinds ancestors. -/
def post : Walk → Nat → List Table
  | .endWalk, _ | _, 0 => []
  | .node t children siblings, n + 1 =>
    let done := post children n
    done ++ t :: post siblings (n - done.length)

/-- At every cutoff the finish writes are a permutation of exactly the
    claimed preorder prefix, including ancestors of the last claim. -/
theorem post_perm (w : Walk) (n : Nat) : (post w n).Perm ((pre w).take n) := by
  induction w generalizing n with
  | endWalk => simp [pre, post]
  | node t children siblings ih isib =>
    cases n with
    | zero => simp [post]
    | succ n =>
      have left := ih n
      have remaining : n - (post children n).length = n - (pre children).length := by
        rw [left.length_eq, List.length_take]
        omega
      simp only [pre, post, remaining, List.take_succ_cons, List.take_append]
      exact List.perm_middle.trans (.cons t (left.append (isib _)))

def locks : Word := (1 <<< 4) ||| (1 <<< 5)

/-- Unlocked ORDINARY with a zero wide refcount. Bits 6–10 are ignored. -/
def claimable (fr : Word) : Bool :=
  (fr &&& locks) == 0 && (fr &&& 15) == 0 && (fr >>> 11) == 0

/-- Kernel PT with both locks, level, and either the root bit or one
    parent reference. Valid count and pins start at zero. -/
def claimed (t : Table) : Word :=
  1 ||| locks ||| (t.level.zeroExtend 64 <<< 6) ||| (1 <<< 8) |||
    (if t.root then 1 <<< 9 else 1 <<< 11)

def finish (reset : Bool) (fr : Word) : Word :=
  if reset then 0 else fr &&& ~~~locks

/-- Rollback stores zero, so byte-for-byte restoration requires canonical
    ordinary frame records before ADOPT. -/
def Canonical (s : State) : Prop := ∀ p, claimable (s p) = true → s p = 0

private def put (s : State) (p : Nat) (v : Word) : State :=
  fun q => if q = p then v else s q

def claim (s : State) : List Table → State × Nat
  | [] => (s, 0)
  | t :: ts =>
    if claimable (s t.pfn) then
      let (next, count) := claim (put s t.pfn (claimed t)) ts
      (next, count + 1)
    else (s, 0)

def finishWalk (s : State) (w : Walk) (typed : Nat) (reset : Bool) : State :=
  (post w typed).foldl (fun a t => put a t.pfn (finish reset (a t.pfn))) s

theorem claimed_locked (t : Table) :
    claimed t &&& locks = locks ∧ claimable (claimed t) = false := by
  unfold claimed
  generalize t.level = level, t.root = root
  revert level root
  decide +kernel

/-- The PT tag, both locks, level, kernel kind, root flag and frozen bit
    match the frame layout. Above bit 10 only a child has a parent reference. -/
theorem claimed_layout (t : Table) :
    let fr := claimed t
    fr.extractLsb 3 0 = 1 ∧ fr[4] = true ∧ fr[5] = true ∧
    fr.extractLsb 7 6 = t.level ∧ fr[8] = true ∧ fr[9] = t.root ∧
    fr[10] = false ∧ (fr >>> 11) = (if t.root then 0 else 1) := by
  unfold claimed
  generalize t.level = level, t.root = root
  revert level root
  decide +kernel

theorem unlock (fr : Word) :
    finish false fr &&& locks = 0 ∧
    finish false fr &&& ~~~locks = fr &&& ~~~locks := by
  simp only [finish, Bool.false_eq_true, ↓reduceIte, BitVec.and_assoc,
    BitVec.not_and_self, BitVec.and_self, and_true]
  exact BitVec.and_zero

structure Prefix (s : State) (ts : List Table) (next : State) (n : Nat) : Prop where
  bounded : n ≤ ts.length
  unique : ((ts.take n).map Table.pfn).Nodup
  eligible : ∀ p ∈ (ts.take n).map Table.pfn, claimable (s p) = true
  held : ∀ t ∈ ts.take n, next t.pfn = claimed t
  outside : ∀ p ∉ (ts.take n).map Table.pfn, next p = s p

theorem claim_spec (s : State) (ts : List Table) :
    Prefix s ts (claim s ts).1 (claim s ts).2 := by
  induction ts generalizing s with
  | nil => constructor <;> simp [claim]
  | cons t ts ih =>
    cases ok : claimable (s t.pfn) with
    | false => constructor <;> simp [claim, ok]
    | true =>
      let start := put s t.pfn (claimed t)
      have tail := ih start
      have fresh : t.pfn ∉ (ts.take (claim start ts).2).map Table.pfn := by
        intro mem
        have bad := tail.eligible _ mem
        simp [start, put, (claimed_locked t).2] at bad
      simp only [claim, ok, ↓reduceIte]
      constructor
      · exact Nat.succ_le_succ tail.bounded
      · exact List.nodup_cons.mpr ⟨fresh, tail.unique⟩
      · intro p mem
        rcases List.mem_cons.mp mem with rfl | m
        · exact ok
        · have ne : p ≠ t.pfn := fun e => fresh (e ▸ m)
          simpa [start, put, ne] using tail.eligible p m
      · intro u mem
        rcases List.mem_cons.mp mem with rfl | m
        · simpa [start, put] using tail.outside _ fresh
        · exact tail.held _ m
      · intro p miss
        have ne : p ≠ t.pfn := fun e => miss (List.mem_cons.mpr (.inl e))
        have rest : p ∉ (ts.take (claim start ts).2).map Table.pfn :=
          fun m => miss (.tail _ m)
        simpa [start, put, ne] using tail.outside p rest

/-- A table is fully claimed exactly when all PFNs are distinct and
    initially eligible. -/
theorem complete (s : State) (ts : List Table) :
    (claim s ts).2 = ts.length ↔
      (ts.map Table.pfn).Nodup ∧ ∀ p ∈ ts.map Table.pfn, claimable (s p) = true := by
  constructor
  · intro ok
    have spec := claim_spec s ts
    simpa only [ok, List.take_length] using And.intro spec.unique spec.eligible
  · induction ts generalizing s with
    | nil => simp [claim]
    | cons t ts ih =>
      rintro ⟨unique, eligible⟩
      have fresh := List.nodup_cons.mp unique
      simp only [claim, eligible _ (.head _), ↓reduceIte, List.length_cons]
      congr 1
      apply ih
      refine ⟨fresh.2, ?_⟩
      intro p m
      have ne : p ≠ t.pfn := fun e => fresh.1 (e ▸ m)
      simpa [put, ne] using eligible p (.tail _ m)

private theorem finish_list (s : State) (ts : List Table) (reset : Bool) (p : Nat) :
    ts.foldl (fun a t => put a t.pfn (finish reset (a t.pfn))) s p =
      if p ∈ ts.map Table.pfn then finish reset (s p) else s p := by
  induction ts generalizing s with
  | nil => simp
  | cons t ts ih =>
    rw [List.foldl_cons, ih]
    by_cases eq : p = t.pfn
    · subst p
      have idem : finish reset (finish reset (s t.pfn)) = finish reset (s t.pfn) := by
        cases reset
        · exact (unlock _).2
        · rfl
      simp [put, idem]
    · simp [put, eq]

/-- A later pass may have updated table metadata, e.g. valid counts,
    freeze bits or a root pin. Finish acts on the current words. -/
theorem finish_spec (s : State) (w : Walk) (typed : Nat) (reset : Bool) (p : Nat) :
    finishWalk s w typed reset p =
      if p ∈ ((pre w).take typed).map Table.pfn then finish reset (s p) else s p := by
  unfold finishWalk
  simp only [finish_list, ((post_perm w typed).map Table.pfn).mem_iff]

theorem publish (s : State) (w : Walk) (p : Nat) :
    finishWalk s w (pre w).length false p =
      if p ∈ (pre w).map Table.pfn then s p &&& ~~~locks else s p := by
  rw [finish_spec, List.take_length]
  rfl

/-- After leaf rollback, non-table frames must already be restored. Any
    changes inside the claimed prefix are discarded by the reset stores. -/
theorem restored (s : State) (w : Walk) (h : Canonical s) (mid : State)
    (outside : ∀ p, p ∉ ((pre w).take (claim s (pre w)).2).map Table.pfn → mid p = s p) :
    finishWalk mid w (claim s (pre w)).2 true = s := by
  funext p
  rw [finish_spec]
  split
  · rename_i mem
    exact (h p ((claim_spec s (pre w)).eligible p mem)).symm
  · exact outside p ‹_›

theorem rollback (s : State) (w : Walk) (h : Canonical s) :
    finishWalk (claim s (pre w)).1 w (claim s (pre w)).2 true = s :=
  restored s w h _ (claim_spec s (pre w)).outside

/-- An external check may abort at any prefix. Finish still rewalks the
    original tree, stopping at the actual number of successful claims. -/
theorem rollback_prefix (s : State) (w : Walk) (h : Canonical s) (k : Nat) :
    let result := claim s ((pre w).take k)
    finishWalk result.1 w result.2 true = s := by
  dsimp only
  have spec := claim_spec s ((pre w).take k)
  have bound := Nat.le_trans spec.bounded (List.length_take_le k (pre w))
  have eligible := spec.eligible
  have outside := spec.outside
  rw [List.take_take, Nat.min_eq_left bound] at eligible outside
  funext p
  rw [finish_spec]
  split
  · exact (h p (eligible p ‹_›)).symm
  · exact outside p ‹_›

end Sprr.AdoptTables
