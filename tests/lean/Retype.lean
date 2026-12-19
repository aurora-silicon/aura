-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
Sequential projection of gl2_pt_retype in gl2_pt_core.c for one aligned
16 KiB frame in RAM, an active FULL monitor and a valid CPU. Source tags
are ORDINARY, PT, KERNEL_EXEC, MONITOR and S2_PT. Targets are ORDINARY,
PT or S2_PT. We observe the unlocked frame record and the return code.

The flags for a nonzero word, SART overlap and GPU firmware memory summarize
the page scan and DMA queries. We assume stable observations and exclusive
ownership during each call. A rejected promotion can still issue a TLBI.
We make no claim about side effects outside the record, hardware ordering,
or operations on other granules and devices.
-/
namespace Sprr.Retype

abbrev Word := BitVec 64

structure Request where
  target : Word
  level : Word
  flags : Word
  userLevel : Word
  kernelLevel : Word
  nonzero : Bool
  sart : Bool
  gpu : Bool

def tag (fr : Word) := fr &&& 15
def table (t : Word) : Bool := t == 1 || t == 4
def frozen (fr : Word) : Bool := (fr &&& 0x400) != 0
def refs (fr : Word) := (fr >>> 11) &&& 0x1ffffff
def entries (fr : Word) := (fr >>> 36) &&& 0xfff
def pins (fr : Word) := fr >>> 48

/-- In S1, root levels depend on the boot layout. S2 permits only IS_ROOT. -/
def layout (q : Request) : Bool :=
  q.level ≤ 3 &&
    (if q.target = 1 then
       (q.flags &&& ~~~3#64) == 0 &&
       ((q.flags &&& 2) == 0 ||
        q.level == (if (q.flags &&& 1) = 0 then q.userLevel else q.kernelLevel))
     else (q.flags &&& ~~~2#64) == 0)

/-- Positive errno. ORDINARY and KERNEL_EXEC use the entire high 53 bits
    as one reference count. Only the PT paths read pins and valid entries. -/
def status (fr : Word) (q : Request) : Nat :=
  if table q.target then
    if !layout q then 22
    else if tag fr != 0 then (if table (tag fr) then 16 else 13)
    else if fr >>> 11 != 0 || q.sart || q.gpu then 16
    else if q.nonzero then 22 else 0
  else if q.target != 0 || q.level != 0 || q.flags != 0 then 22
  else if tag fr == 2 then (if fr >>> 11 != 0 then 16 else 0)
  else if !table (tag fr) then (if tag fr == 3 then 13 else 22)
  else if frozen fr then 13
  else if refs fr != 0 || pins fr != 0 || entries fr != 0 then 16 else 0

/-- gl2_fr_make with no locks, references, valid entries or pins. -/
def fresh (q : Request) : Word :=
  if q.target = 0 then 0
  else q.target ||| ((q.level &&& 3) <<< 6) ||| ((q.flags &&& 3) <<< 8)

def transition (fr : Word) (q : Request) : Word :=
  if status fr q = 0 then fresh q else fr

def step (fr target level flags userLevel kernelLevel : Word) (nonzero sart gpu : Bool) :
    Word × Nat :=
  let q : Request := ⟨target, level, flags, userLevel, kernelLevel, nonzero, sart, gpu⟩
  (transition fr q, status fr q)

theorem failed_unchanged (fr : Word) (q : Request) (h : status fr q ≠ 0) :
    transition fr q = fr := by simp [transition, h]

theorem promotion_iff (fr : Word) (q : Request) (target : table q.target) :
    status fr q = 0 ↔ layout q ∧ tag fr = 0 ∧ fr >>> 11 = 0 ∧
      q.sart = false ∧ q.gpu = false ∧ q.nonzero = false := by
  simp [status, target]
  grind

theorem demotion_iff (fr : Word) (q : Request) (target : q.target = 0) :
    status fr q = 0 ↔ q.level = 0 ∧ q.flags = 0 ∧
      ((tag fr = 2 ∧ fr >>> 11 = 0) ∨
       (table (tag fr) ∧ frozen fr = false ∧ refs fr = 0 ∧ pins fr = 0 ∧ entries fr = 0)) := by
  simp [status, target, table]
  grind

/-- Independent enumeration of the legal flag combinations. -/
theorem layout_iff (q : Request) (target : table q.target) :
    layout q ↔ q.level ≤ 3 ∧
      ((q.target = 1 ∧ (q.flags = 0 ∨ q.flags = 1 ∨
        (q.flags = 2 ∧ q.level = q.userLevel) ∨
        (q.flags = 3 ∧ q.level = q.kernelLevel))) ∨
       (q.target = 4 ∧ (q.flags = 0 ∨ q.flags = 2))) := by
  unfold layout table at *
  bv_decide

/-- A successful promotion installs precisely the requested metadata.
    All bits outside the type, level and two root bits are zero. -/
theorem promoted (fr : Word) (q : Request) (target : table q.target)
    (ok : status fr q = 0) :
    let next := transition fr q
    tag next = q.target ∧ (next >>> 6) &&& 3 = q.level ∧
    (next >>> 8) &&& 3 = q.flags ∧ next &&& ~~~0x3cf#64 = 0 := by
  have legal := (layout_iff q target).mp ((promotion_iff fr q target).mp ok).1
  simp only [transition, ok, ↓reduceIte]
  unfold tag fresh
  bv_decide

theorem succeeded_target (fr : Word) (q : Request) (ok : status fr q = 0) :
    table q.target ∨ q.target = 0 := by
  simp [status] at ok
  grind

/-- Either a wide count is held, or a table has a parent, a root pin,
    a valid entry or a frozen mapping. MONITOR is never retyped here. -/
def protectedFrame (fr : Word) : Prop :=
  tag fr = 3 ∨ ((tag fr = 0 ∨ tag fr = 2) ∧ fr >>> 11 ≠ 0) ∨
  (table (tag fr) ∧
    (refs fr ≠ 0 ∨ pins fr ≠ 0 ∨ entries fr ≠ 0 ∨ frozen fr))

theorem protected_rejected (fr : Word) (q : Request) (h : protectedFrame fr) :
    status fr q ≠ 0 := by
  intro ok
  unfold protectedFrame table at h
  rcases succeeded_target fr q ok with target | target
  · have pre := (promotion_iff fr q target).mp ok
    grind
  · have pre := (demotion_iff fr q target).mp ok
    unfold table at pre
    grind

def run (fr : Word) (qs : List Request) : Word :=
  qs.foldl transition fr

/-- The exclusion survives any number of RETYPE calls. Operations that
    release references or unfreeze mappings are outside this trace. -/
theorem protected_run (fr : Word) (h : protectedFrame fr) (qs : List Request) :
    run fr qs = fr := by
  induction qs with
  | nil => rfl
  | cons q qs ih =>
    simp only [run, List.foldl_cons, failed_unchanged fr q (protected_rejected fr q h)]
    exact ih

/-- A trace ending in a changed table record must have gone through an
    ordinary frame and a successful promotion. This also covers an initial
    KERNEL_EXEC frame, which must be demoted before it can become a table. -/
theorem table_origin (fr : Word) (qs : List Request)
    (changed : run fr qs ≠ fr) (final : table (tag (run fr qs))) :
    ∃ before q after, qs = before ++ q :: after ∧
      tag (run fr before) = 0 ∧ table q.target ∧
      status (run fr before) q = 0 ∧ run fr qs = fresh q := by
  induction qs generalizing fr with
  | nil => exact False.elim (changed rfl)
  | cons q qs ih =>
    by_cases later : run (transition fr q) qs = transition fr q
    · change run fr (q :: qs) = transition fr q at later
      have ok : status fr q = 0 := by
        apply Classical.byContradiction
        intro failed
        exact changed (later.trans (failed_unchanged fr q failed))
      have installed : run fr (q :: qs) = fresh q := by
        simp only [later, transition, ok, ↓reduceIte]
      rcases succeeded_target fr q ok with target | target
      · exact ⟨[], q, qs, rfl, ((promotion_iff fr q target).mp ok).2.1, target, ok, installed⟩
      · simp [installed, fresh, target, table, tag] at final
    · obtain ⟨before, r, after, eq, ordinary, target, ok, installed⟩ := ih _ later final
      exact ⟨q :: before, r, after, by rw [eq]; rfl, ordinary, target, ok, installed⟩

end Sprr.Retype
