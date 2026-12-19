-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
ADOPT pass 2 in gl2_pt_core.c. Project each initially ordinary RAM frame
onto its type and reference count. Each Leaf represents one frame touched
by a validated kernel leaf. A block expands in increasing PFN order.

Assume stable descriptors and walk order, no intervening writers, and no
interruption within a single acquisition or its accounting. The access class
comes after the W^X and permission checks. Promotion assumes the instruction
scan and GPU firmware exclusion checks pass. A refusal by checks outside
this model can stop the walk at any completed prefix. Page table ownership,
monitor mappings and DMA state are outside this projection.
-/
namespace Sprr.AdoptLeaves

inductive Frame where
  | ordinary (refs : Nat)
  | executable (refs : Nat)
  deriving DecidableEq, Repr

inductive Access where
  | read | write | exec
  deriving DecidableEq, Repr

structure Leaf where
  pfn : Nat
  access : Access
  deriving DecidableEq, Repr

abbrev Table := Nat → Frame

def limit : Nat := 0x001fffffffffffff

/-- gl2_pt_acquire_single_leaf_frame, in_adopt with kernel root.
    read denotes any admitted mapping with no writable or k_exec reference. -/
def acquire (f : Frame) (a : Access) : Option Frame :=
  match f, a with
  | _, .read => some f
  | .ordinary n, .write => if n < limit then some (.ordinary (n+1)) else none
  | .ordinary n, .exec => if n = 0 then some (.executable 1) else none
  | .executable _, .write => none
  | .executable n, .exec => if n < limit then some (.executable (n+1)) else none

/-- gl2_pt_adopt_release_leaf, including the last-reference demotion in
    gl2_pt_adopt_release_exec_frame. Natural subtraction saturates at zero. -/
def release (f : Frame) (a : Access) : Frame :=
  match f, a with
  | .ordinary n, .write => .ordinary (n-1)
  | .executable n, .exec => if n = 1 then .ordinary 0 else .executable (n-1)
  | _, _ => f

def put (t : Table) (p : Nat) (f : Frame) : Table :=
  fun q => if q = p then f else t q

def undo (t : Table) (l : Leaf) : Table :=
  put t l.pfn (release (t l.pfn) l.access)

def walk (t : Table) (xs : List Leaf) : Option Table :=
  match xs with
  | [] => some t
  | l :: ls => match acquire (t l.pfn) l.access with
    | none => none
    | some f => walk (put t l.pfn f) ls

/-- gl2_pt_adopt_rollback_leaves revisits leaves in forward order. -/
def replay (t : Table) (xs : List Leaf) : Table := xs.foldl undo t

def Valid : Frame → Prop
  | .ordinary n => n ≤ limit
  | .executable n => 0 < n ∧ n ≤ limit

theorem acquire_valid {f g : Frame} {a : Access} (valid : Valid f)
    (ok : acquire f a = some g) : Valid g ∧ release g a = f := by
  cases f <;> cases a <;> simp [acquire, Valid] at ok valid
  all_goals
    first | subst g | obtain ⟨h, rfl⟩ := ok
    simp [Valid, release, limit] at *
    omega

/-- Even when the two leaves alias, their releases commute. An executable
    frame demoted by one release has zero writable references. -/
theorem release_commutes (f : Frame) (a b : Access) :
    release (release f a) b = release (release f b) a := by
  cases f with
  | ordinary => cases a <;> cases b <;> rfl
  | executable n =>
    by_cases h : n = 1 <;> cases a <;> cases b <;> simp [release, h]

theorem undo_commutes (t : Table) (x y : Leaf) :
    undo (undo t x) y = undo (undo t y) x := by
  funext p
  by_cases same : x.pfn = y.pfn
  · by_cases hy : p = y.pfn <;> simp [undo, put, same, hy, release_commutes]
  · have ne := Ne.symm same
    by_cases hx : p = x.pfn
    · simp [undo, put, hx, same]
    · simp [undo, put, hx, ne]

theorem undo_replay (t : Table) (x : Leaf) (xs : List Leaf) :
    replay (undo t x) xs = undo (replay t xs) x := by
  induction xs generalizing t with
  | nil => rfl
  | cons y ys ih =>
    simp only [replay, List.foldl_cons]
    rw [undo_commutes t x y]
    exact ih _

theorem walk_invariant {t after : Table} {xs : List Leaf} (valid : ∀ p, Valid (t p))
    (ok : walk t xs = some after) : (∀ p, Valid (after p)) ∧ replay after xs = t := by
  induction xs generalizing t with
  | nil =>
    simp [walk] at ok
    exact ⟨ok ▸ valid, ok.symm⟩
  | cons l ls ih =>
    simp only [walk] at ok
    split at ok
    · contradiction
    · rename_i f got
      obtain ⟨vf, inverse⟩ := acquire_valid (valid l.pfn) got
      have next : ∀ p, Valid (put t l.pfn f p) := by
        intro p
        unfold put
        split
        · exact vf
        · exact valid p
      obtain ⟨finish, back⟩ := ih next ok
      refine ⟨finish, ?_⟩
      change replay (undo after l) ls = t
      rw [undo_replay, back]
      funext p
      simp [undo, put, inverse]
      split
      · subst p
        rfl
      · rfl

theorem walk_replay {t after : Table} {xs : List Leaf} (valid : ∀ p, Valid (t p))
    (ok : walk t xs = some after) : replay after xs = t :=
  (walk_invariant valid ok).2

def initial : Table := fun _ => .ordinary 0

theorem rollback_prefix {xs : List Leaf} {n : Nat} {after : Table}
    (ok : walk initial (xs.take n) = some after) :
    replay after (xs.take n) = initial :=
  walk_replay (fun _ => Nat.zero_le limit) ok

/-- The monitor increments adopt_leaves_done once per complete leaf,
    even when that leaf maps multiple frames. Take before flattening. -/
theorem rollback_blocks {blocks : List (List Leaf)} {done : Nat} {after : Table}
    (ok : walk initial (blocks.take done).flatten = some after) :
    replay after (blocks.take done).flatten = initial :=
  walk_replay (fun _ => Nat.zero_le limit) ok

/-- gl2_pt_validate_and_acquire_leaf_gran unwinds the acquired part of a
    failing block first. gl2_pt_adopt_rollback_leaves then undoes only the
    previously completed leaves. The two walks can share target frames. -/
theorem rollback_partial_block {blocks : List (List Leaf)} {done : Nat}
    {block : List Leaf} {n : Nat} {before after : Table}
    (complete : walk initial (blocks.take done).flatten = some before)
    (part : walk before (block.take n) = some after) :
    replay (replay after (block.take n)) (blocks.take done).flatten = initial := by
  obtain ⟨valid, back⟩ := walk_invariant (t := initial) (fun _ => Nat.zero_le limit) complete
  rw [walk_replay valid part]
  exact back

end Sprr.AdoptLeaves
