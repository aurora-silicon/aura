-- SPDX-License-Identifier: GPL-2.0-only
import RefCounts

/-!
One iteration of the packed-frame loops in gl2_pt_core.c. The load returns
`seen`, and `current` is the actual word at the attempted CAS (or when the
iteration returns without writing). The result gives the new word and
positive errno, with 1 denoting a loop retry. We assume a strong, atomic
64-bit CAS. Equality compares the entire word, even after an intervening
change and restoration. No memory ordering or progress claim is made.
-/
namespace Sprr.FrameCAS
open RefCounts

def locked (fr : Word) : Bool := fr &&& 0x20 != 0
def ordinary (fr : Word) : Prop := fr &&& 15 = 0

def cas (seen current desired : Word) : Word × Nat :=
  if seen = current then (desired, 0) else (current, 1)

def lock (seen current : Word) : Word × Nat :=
  if locked seen then (current, 1)
  else cas seen current (seen ||| 0x20)

/-- gl2_pt_acquire_single_leaf_frame with a writable, non-executable
    Stage-1 leaf outside ADOPT. -/
def acquire (seen current : Word) : Word × Nat :=
  if locked seen then (current, 1)
  else if seen &&& 15 != 0 then (current, 13)
  else if read seen ≥ limit seen then (current, 75)
  else cas seen current (write seen (read seen + 1))

/-- gl2_pt_release_frame_ref deliberately allows a locked word. -/
def release (seen current : Word) : Word × Nat :=
  if read seen = 0 then (current, 0)
  else cas seen current (write seen (read seen - 1))

def unlock (current : Word) : Word := current &&& ~~~0x20#64

/-- After locking an ordinary frame for promotion to a non-root user PT
    at level 3, with DMA checks passing. The count comes from the locked
    snapshot. A refusal clears TYPE_LOCK on the *live* word. -/
def finish (captured current : Word) (pageOK : Bool) : Word × Nat :=
  if read captured != 0 then (unlock current, 16)
  else if !pageOK then (unlock current, 22)
  else (0xc1, 0)

/-- An outdated observation cannot overwrite a newer frame record. -/
theorem stale (seen current : Word) (h : seen ≠ current) :
    lock seen current = (current, 1) ∧
    (acquire seen current).1 = current ∧
    (release seen current).1 = current := by
  simp [lock, acquire, release, cas, h]
  grind

theorem stale_acquire (seen current : Word) (ord : ordinary seen)
    (room : read seen < limit seen) (h : seen ≠ current) :
    acquire seen current = (current, 1) := by
  simp [acquire, cas, h, BitVec.not_le.mpr room]
  exact fun _ => ord

theorem stale_release (seen current : Word) (h : seen ≠ current) (pos : read seen ≠ 0) :
    release seen current = (current, 1) := by
  simp [release, cas, h]
  exact pos

theorem lock_success (seen current : Word) (ok : (lock seen current).2 = 0) :
    let next := (lock seen current).1
    seen = current ∧ locked current = false ∧ locked next = true ∧
    read next = read current ∧ unlock next = current := by
  unfold lock cas at *
  split at ok <;> simp_all
  split at ok <;> simp_all
  unfold locked unlock RefCounts.read offset limit wide at *
  bv_decide

private theorem keep_low (fr n : Word) (ord : ordinary fr) :
    write fr n &&& 0x7ff = fr &&& 0x7ff := by
  unfold write offset limit wide ordinary at *
  bv_decide

/-- A successful increment refines addition on naturals, with no wrap or
    change to any of the eleven metadata bits. -/
theorem acquire_success (seen current : Word) (ok : (acquire seen current).2 = 0) :
    let next := (acquire seen current).1
    seen = current ∧ ordinary current ∧ locked current = false ∧
    (read next).toNat = (read current).toNat + 1 ∧
    next &&& 0x7ff = current &&& 0x7ff := by
  unfold acquire cas at *
  split at ok <;> simp_all
  split at ok <;> simp_all
  split at ok <;> simp_all
  split at ok <;> simp_all
  rename_i _ ord room _
  rw [ite_eq_right (BitVec.not_le.mpr room)]
  refine ⟨ord, ?_, keep_low _ _ ord⟩
  rw [bounded _ _ (by bv_decide), BitVec.toNat_add_of_lt (by rw [BitVec.lt_def] at room; simp; omega)]
  rfl

theorem release_success (current : Word) (ord : ordinary current) (pos : read current ≠ 0) :
    let next := (release current current).1
    (release current current).2 = 0 ∧
    (read next).toNat + 1 = (read current).toNat ∧
    next &&& 0x7ff = current &&& 0x7ff := by
  simp only [release, pos, ↓reduceIte, cas]
  refine ⟨trivial, ?_, keep_low _ _ ord⟩
  have le : read current ≤ limit current := by
    unfold RefCounts.read limit offset wide
    bv_decide
  rw [bounded _ _ (by bv_decide), BitVec.toNat_sub_of_le (by bv_decide)]
  have positive : 1#64 ≤ read current := by bv_decide
  rw [BitVec.le_def] at positive
  simp at positive ⊢
  omega

/-- A saturated count rejects before the CAS. A locked snapshot retries. -/
theorem saturated (seen current : Word) (ord : ordinary seen)
    (full : read seen = 0x001fffffffffffff) :
    acquire seen current = (current, if locked seen then 1 else 75) := by
  unfold ordinary at ord
  have max : limit seen = 0x001fffffffffffff := by
    unfold limit wide
    bv_decide
  cases h : locked seen <;> simp [acquire, h, full, max]
  exact ord

/-- Invariant from acquisition of TYPE_LOCK until the owner's final store
    or unlock. Other threads may release references in this interval. -/
def Held (captured current : Word) : Prop :=
  ordinary current ∧ locked current ∧ current &&& 0x7ff = captured &&& 0x7ff ∧
    read current ≤ read captured

theorem held_start (seen current : Word) (ord : ordinary current)
    (ok : (lock seen current).2 = 0) :
    Held (lock seen current).1 (lock seen current).1 := by
  obtain ⟨_, _, lockedNow, _, clear⟩ := lock_success seen current ok
  refine ⟨?_, lockedNow, rfl, BitVec.le_refl _⟩
  rw [← clear] at ord
  unfold ordinary unlock at *
  bv_decide

theorem held_lock (captured current seen : Word) (h : Held captured current) :
    lock seen current = (current, 1) := by
  by_cases eq : seen = current
  · simp [lock, eq, h.2.1]
  exact (stale _ _ eq).1

theorem held_acquire (captured current seen : Word) (h : Held captured current) :
    (acquire seen current).1 = current ∧ (acquire seen current).2 ≠ 0 := by
  constructor
  · by_cases eq : seen = current
    · simp [acquire, eq, h.2.1]
    exact (stale _ _ eq).2.1
  · intro ok
    have clear := (acquire_success seen current ok).2.2.1
    rw [h.2.1] at clear
    contradiction

theorem held_release (captured current seen : Word) (h : Held captured current) :
    Held captured (release seen current).1 := by
  by_cases eq : seen = current
  · subst seen
    by_cases zero : read current = 0
    · simpa [release, zero] using h
    obtain ⟨_, down, same⟩ := release_success current h.1 zero
    obtain ⟨ord, busy, low, le⟩ := h
    refine ⟨?_, ?_, same.trans low, ?_⟩
    · unfold ordinary at *
      bv_decide
    · unfold locked at *
      bv_decide
    · rw [BitVec.le_def] at le ⊢
      omega
  rw [(stale _ _ eq).2.2]
  exact h

/-- Only a zero count at TYPE_LOCK acquisition permits publication.
    The live count must also be zero. The new PT has no locks or refs. -/
theorem publish (captured current : Word) (pageOK : Bool) (h : Held captured current)
    (ok : (finish captured current pageOK).2 = 0) :
    let next := (finish captured current pageOK).1
    pageOK ∧ read captured = 0 ∧ read current = 0 ∧
      next &&& 0x3f = 1 ∧ locked next = false ∧ read next = 0 := by
  simp [finish] at ok
  have zero : read captured = 0 := by grind
  have valid : pageOK = true := by grind
  have le := h.2.2.2
  have now : read current = 0 := by bv_decide
  simp [finish, valid, zero, now]
  decide

/-- A writable mapping cannot acquire a freshly published table, even
    with an ordinary-frame snapshot taken before the promotion. -/
theorem after_publish (captured current seen : Word) (pageOK : Bool)
    (ok : (finish captured current pageOK).2 = 0) :
    let next := (finish captured current pageOK).1
    (acquire seen next).1 = next ∧ (acquire seen next).2 ≠ 0 := by
  simp [finish] at ok
  have zero : read captured = 0 := by grind
  have valid : pageOK = true := by grind
  simp [finish, valid, zero]
  by_cases eq : seen = 0xc1
  · subst seen
    decide
  refine ⟨(stale _ _ eq).2.1, fun success => ?_⟩
  exact eq (acquire_success _ _ success).1

/-- A refusal never restores the stale count saved by the locker. -/
theorem refused (captured current : Word) (pageOK : Bool)
    (deny : read captured ≠ 0 ∨ pageOK = false) :
    let next := (finish captured current pageOK).1
    (finish captured current pageOK).2 ≠ 0 ∧ locked next = false ∧
      read next = read current ∧ next = unlock current := by
  have clear : locked (unlock current) = false ∧ read (unlock current) = read current := by
    unfold locked unlock RefCounts.read offset limit wide
    bv_decide
  simp [finish]
  grind

end Sprr.FrameCAS
