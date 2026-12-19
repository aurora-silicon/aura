-- SPDX-License-Identifier: GPL-2.0-only
import Leaves

/-!
Standard 16 KiB Stage-1 translation in gl2_pt_core.c. Assume a valid root
and VA for the selected address size, stable translation controls and SPRR
table, and RAM tables with validated levels and root kinds. We model the
geometry of gl2_pt_resolve_kernel_exec_va with the table and leaf checks
of gl2_pt_validate_and_acquire_entry. A hit denotes a potentially writable
frame according to the monitor, not a guarantee that a CPU store succeeds.

The trace supplies an independent observation at each level, including
the sources of cached entries. It need not match any single memory state.
The post-removal view is used only to decide whether this VA still has a
potentially writable mapping of the target frame. A difference in descriptor
values does not by itself establish the order of the corresponding writes.
-/
namespace Sprr.Walk

abbrev Word := BitVec 64

structure Query where
  root : Word
  level : Nat
  va : Word
  el1 : Word

structure Read (E : Type) where
  event : E
  addr : Word
  word : Word
  level : Nat

/-- L0 has two descriptors. L1 through L3 each have 2048. -/
def index (va : Word) : Nat → Word
  | 0 => (va >>> 47) &&& 1
  | 1 => (va >>> 36) &&& 0x7ff
  | 2 => (va >>> 25) &&& 0x7ff
  | _ => (va >>> 14) &&& 0x7ff

def address (q : Query) : Word := q.root + (index q.va q.level <<< 3)

def child (q : Query) (table : Word) : Query :=
  { q with root := table, level := q.level + 1 }

inductive Effect where
  | blocked
  | descend (table : Word)
  | writable (frame : Word)
  deriving DecidableEq, Repr

/-- A 32 MiB L2 block selects its 16 KiB subframe using VA bits 24:14.
    At L3 the descriptor itself supplies all of PA bits 47:14. -/
def effect (el1 va : Word) (level : Nat) (pte : Word) : Effect :=
  if !pte[0] || pte &&& 0x0003000000000000 != 0 then .blocked
  else if level < 3 && pte[1] then
    if pte &&& 0xf800000000000000 != 0 then .blocked
    else .descend (pte &&& 0x0000ffffffffc000)
  else if pte[52] || !(Leaves.decode el1 pte).writable then .blocked
  else if level = 3 && pte[1] then .writable (pte &&& 0x0000ffffffffc000)
  else if level = 2 && !pte[1] && pte &&& 0x1ffc000 == 0 then
    .writable ((pte &&& 0x0000fffffe000000) + (va &&& 0x1ffc000))
  else .blocked

variable {E : Type}

/-- Check each observed descriptor address against the table selected by
    the preceding read. No table may be skipped and a leaf ends the walk. -/
def trace : Nat → Query → List (Read E) → Option Word
  | 0, _, _ => none
  | _ + 1, _, [] => none
  | n + 1, q, r :: rs =>
    if r.addr = address q ∧ r.level = q.level then
      match effect q.el1 q.va q.level r.word with
      | .blocked => none
      | .descend table => trace n (child q table) rs
      | .writable frame => if rs.isEmpty then some frame else none
    else none

/-- Independently resolve a VA against a fixed descriptor image. -/
def resolve (post : Word → Word) : Nat → Query → Option Word
  | 0, _ => none
  | n + 1, q =>
    match effect q.el1 q.va q.level (post (address q)) with
    | .blocked => none
    | .descend table => resolve post n (child q table)
    | .writable frame => some frame

def Writable (q : Query) (reads : List (Read E)) (target : Word) : Prop :=
  trace 4 q reads = some target

def Maps (q : Query) (post : Word → Word) (target : Word) : Prop :=
  resolve post 4 q = some target

variable {q : Query} {reads : List (Read E)} {target : Word} {post : Word → Word}

/-- Matching only the translation effect suffices. An AF update, for
    example, cannot by itself account for a different resolution. -/
theorem replay {fuel : Nat} (walk : trace fuel q reads = some target)
    (agree : ∀ r ∈ reads, effect q.el1 q.va r.level r.word =
      effect q.el1 q.va r.level (post r.addr)) :
    resolve post fuel q = some target := by
  induction fuel generalizing q reads with
  | zero => contradiction
  | succ n ih =>
    cases reads with
    | nil => contradiction
    | cons r rs =>
      simp only [trace] at walk
      split at walk
      · rename_i valid
        have same := agree r List.mem_cons_self
        rw [valid.1, valid.2] at same
        rw [resolve, ← same]
        cases e : effect q.el1 q.va q.level r.word with
        | blocked => simp [e] at walk
        | descend table =>
          apply ih (reads := rs) (by simpa [e] using walk)
          exact fun x hx => agree x (List.mem_cons_of_mem _ hx)
        | writable frame =>
          simp [e] at walk
          simp [walk.2]
      · contradiction

theorem changed_effect (walk : Writable q reads target) (revoked : ¬ Maps q post target) :
    ∃ r ∈ reads, effect q.el1 q.va r.level r.word ≠ effect q.el1 q.va r.level (post r.addr) := by
  apply Classical.byContradiction
  intro none
  apply revoked
  apply replay walk
  exact fun r mem => Classical.byContradiction fun diff => none ⟨r, mem, diff⟩

theorem changed_descriptor (walk : Writable q reads target) (revoked : ¬ Maps q post target) :
    ∃ r ∈ reads, r.word ≠ post r.addr := by
  obtain ⟨r, mem, diff⟩ := changed_effect walk revoked
  exact ⟨r, mem, fun eq => diff (congrArg _ eq)⟩

/-- All reported frames are aligned. An L2 hit selects exactly the
    subframe indexed by the L3 field, leaving the upper block bits intact. -/
theorem geometry {el1 va pte : Word} {level : Nat}
    (hit : effect el1 va level pte = .writable target) :
    target &&& 0x3fff = 0 ∧
      ((level = 3 ∧ target = pte &&& 0x0000ffffffffc000) ∨
       (level = 2 ∧ target &&& 0x0000fffffe000000 = pte &&& 0x0000fffffe000000 ∧
        index target 3 = index va 3)) := by
  unfold effect at hit
  split at hit
  · contradiction
  split at hit
  · split at hit <;> contradiction
  split at hit
  · contradiction
  split at hit
  · rename_i page
    simp at page hit
    subst target
    exact ⟨by bv_decide, .inl ⟨page.1, rfl⟩⟩
  split at hit
  · rename_i block
    simp at block hit
    subst target
    rw [block.1.1]
    simp [index]
    bv_decide
  · contradiction

/-- VA indices 1, 7, 11, 23 and the Linux privileged table. Replacing an
    ancestor can revoke the mapping without changing the old L3 word.
    Changing only the L3 permission to read-only also revokes this hit.
    A 32 MiB block at L2 reaches the same frame without a fourth read. -/
theorem page_and_block :
    let q : Query := ⟨0x4000, 0, 0x80701605d234, 0xa0a0a50ef0f0f5c4⟩
    let top : List (Read Nat) := [⟨0, 0x4008, 0x8003, 0⟩, ⟨1, 0x8038, 0xc003, 1⟩]
    let leaf : Word := 0x006000000205c403
    let image := fun (l2 l3 a : Word) =>
      if a = 0x4008 then 0x8003 else if a = 0x8038 then 0xc003
      else if a = 0xc058 then l2 else if a = 0x100b8 then l3 else 0
    trace 4 q (top ++ [⟨2, 0xc058, 0x10003, 2⟩, ⟨3, 0x100b8, leaf, 3⟩]) = some 0x205c000 ∧
    resolve (image 0x10003 leaf) 4 q = some 0x205c000 ∧
    resolve (image 0 leaf) 4 q = none ∧
    resolve (image 0x10003 (leaf ||| 0x80)) 4 q = none ∧
    trace 4 q (top ++ [⟨2, 0xc058, 0x0060000002000401, 2⟩]) = some 0x205c000 := by
  decide +kernel

end Sprr.Walk
