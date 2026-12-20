-- SPDX-License-Identifier: GPL-2.0-only
import Walk
import VTCR
import TCR

/-!
16 KiB walks that start below L0. Stage 1 reuses the descriptor rules and
the trace of Walk.lean with a start level chosen by T0SZ and fuel
4 - start level: Apple's usual three-level layout (T0SZ 17..27) starts at
L1, the four-level layout (T0SZ 16) at L0, and two and one-level layouts at
L2 and L3.

Stage 2 starts at the level VTCR_EL2 selects and indexes a span of up to 16
concatenated root tables, as gl2_pt_validate_vtcr admits them. Its leaf
rules follow gl2_pt_s2_validate_and_acquire_leaf and its table rules
gl2_pt_validate_and_acquire_table. As in Walk.lean, a hit denotes a frame
the monitor treats as potentially writable, the reads are independent
observations, and the post-removal image only decides whether the IPA
still reaches the target frame.
-/
namespace Sprr.MultiWalk

abbrev Word := BitVec 64

theorem toNat_field (x : Word) (s w : Nat) (hw : w ≤ 64) :
    ((x >>> s) &&& BitVec.ofNat 64 (2 ^ w - 1)).toNat = x.toNat / 2 ^ s % 2 ^ w := by
  have lt : 2 ^ w - 1 < 2 ^ 64 := by
    have := Nat.pow_le_pow_right (by decide : 0 < 2) hw
    have := Nat.two_pow_pos w
    omega
  rw [BitVec.toNat_and, BitVec.toNat_ushiftRight, BitVec.toNat_ofNat, Nat.mod_eq_of_lt lt,
    Nat.shiftRight_eq_div_pow, Nat.and_two_pow_sub_one_eq_mod]

/-- The number of index bits each Stage-1 level resolves. -/
def width : Nat → Nat
  | 0 => 1
  | _ + 1 => 11

theorem index_toNat (va : Word) (l : Nat) :
    (Walk.index va l).toNat = va.toNat / 2 ^ VTCR.levelShift l % 2 ^ width l := by
  rcases l with _ | _ | _ | _ | l
  · exact toNat_field va 47 1 (by decide)
  all_goals
    rw [show Walk.index va _ = (va >>> _) &&& BitVec.ofNat 64 (2 ^ 11 - 1) from rfl]
    exact toNat_field _ _ 11 (by decide)

/-- L0 has two descriptors. -/
theorem l0_index_two_entries (va : Word) : (Walk.index va 0).toNat < 2 := by
  rw [index_toNat]
  exact Nat.mod_lt _ (by decide)

/-- L1 through L3 have 2048. -/
theorem l1_l3_index_bound (va : Word) (l : Nat) (h : 1 ≤ l) : (Walk.index va l).toNat < 2048 := by
  rw [index_toNat]
  rcases l with _ | l
  · contradiction
  · exact Nat.mod_lt _ (Nat.two_pow_pos _)

private theorem field_exact {n s k w : Nat} (hn : n < 2 ^ k) (hs : s ≤ k) (hw : k - s ≤ w) :
    n / 2 ^ s % 2 ^ w = n / 2 ^ s ∧ n / 2 ^ s < 2 ^ (k - s) ∧ 2 ^ (k - s) ≤ 2 ^ w := by
  have h1 : n / 2 ^ s < 2 ^ (k - s) := by
    rw [Nat.div_lt_iff_lt_mul (Nat.two_pow_pos s), ← Nat.pow_add, Nat.sub_add_cancel hs]
    exact hn
  have h2 : 2 ^ (k - s) ≤ 2 ^ w := Nat.pow_le_pow_right (by decide) hw
  exact ⟨Nat.mod_eq_of_lt (Nat.lt_of_lt_of_le h1 h2), h1, h2⟩

/-- For a VA inside the T0SZ input range, the root index drops no VA bit:
    it is the whole VA above the level shift, and it fits a root table of
    2^(64 - T0SZ - shift) descriptors, at most 2 at L0 and 2048 below. -/
theorem va_in_range_root_index_bound {startLevel t0sz : Nat} {va : Word}
    (valid : TCR.t0szValidForLevel startLevel t0sz = true) (range : va.toNat < 2 ^ (64 - t0sz)) :
    (Walk.index va startLevel).toNat = va.toNat / 2 ^ VTCR.levelShift startLevel ∧
    (Walk.index va startLevel).toNat < 2 ^ (64 - t0sz - VTCR.levelShift startLevel) ∧
    2 ^ (64 - t0sz - VTCR.levelShift startLevel) ≤ 2 ^ width startLevel := by
  have win : VTCR.levelShift startLevel ≤ 64 - t0sz ∧
      64 - t0sz - VTCR.levelShift startLevel ≤ width startLevel := by
    rcases startLevel with _ | _ | _ | _ | l <;> simp [TCR.t0szValidForLevel] at valid <;>
      simp only [VTCR.levelShift, width] <;> omega
  obtain ⟨eq, lt, le⟩ := field_exact range win.1 win.2
  rw [index_toNat, eq]
  exact ⟨rfl, lt, le⟩

/-- Neither L0 nor L1 ever yields a writable frame: no 512 GiB or 64 GiB
    blocks, whatever the start level. -/
theorem no_l0_l1_leaf {el1 va pte frame : Word} {level : Nat}
    (hit : Walk.effect el1 va level pte = .writable frame) : 2 ≤ level := by
  unfold Walk.effect at hit
  repeat' split at hit
  all_goals first
    | contradiction
    | (simp only [Bool.and_eq_true, decide_eq_true_eq] at *
       omega)

variable {E : Type}

/-- Each observed read lies at or below the start level and above the
    level the fuel allows: with fuel 4 - start, never below L3. -/
theorem trace_levels {n : Nat} {q : Walk.Query} {reads : List (Walk.Read E)} {target : Word}
    (walk : Walk.trace n q reads = some target) :
    ∀ r ∈ reads, q.level ≤ r.level ∧ r.level < q.level + n := by
  induction n generalizing q reads with
  | zero => simp [Walk.trace] at walk
  | succ n ih =>
    cases reads with
    | nil => simp [Walk.trace] at walk
    | cons r rs =>
      simp only [Walk.trace] at walk
      split at walk
      · rename_i valid
        have rest : ∀ x ∈ rs, q.level + 1 ≤ x.level ∧ x.level < q.level + 1 + n := by
          cases e : Walk.effect q.el1 q.va q.level r.word with
          | blocked => simp [e] at walk
          | descend table =>
            simp only [e] at walk
            exact ih walk
          | writable frame =>
            simp only [e] at walk
            split at walk
            · rename_i empty
              rw [List.isEmpty_iff] at empty
              simp [empty]
            · contradiction
        intro x mem
        rcases List.mem_cons.mp mem with rfl | mem
        · omega
        · have := rest x mem
          omega
      · contradiction

/-- Walk.changed_effect at any start level. If a cached walk from the
    start level reached the target and the post image no longer maps it,
    some read on the walk, at a level between the start level and L3,
    changed its translation effect. -/
theorem changed_effect_any_start {startLevel : Nat} {q : Walk.Query}
    {reads : List (Walk.Read E)} {target : Word} {post : Word → Word}
    (start : q.level = startLevel) (le : startLevel ≤ 3)
    (walk : Walk.trace (4 - startLevel) q reads = some target)
    (revoked : Walk.resolve post (4 - startLevel) q ≠ some target) :
    ∃ r ∈ reads, startLevel ≤ r.level ∧ r.level ≤ 3 ∧
      Walk.effect q.el1 q.va r.level r.word ≠ Walk.effect q.el1 q.va r.level (post r.addr) := by
  apply Classical.byContradiction
  intro none
  apply revoked
  apply Walk.replay walk
  intro r mem
  apply Classical.byContradiction
  intro diff
  have := trace_levels walk r mem
  exact none ⟨r, mem, by omega, by omega, diff⟩

/-- A three-level walk (T0SZ=25, start L1) with VA indices 7, 11 and 23
    and the Linux privileged table. Replacing the L2 descriptor revokes the
    hit without changing the L3 word, and a 32 MiB block at L2 reaches the
    same frame in two reads. A fourth read is never accepted. -/
theorem three_level :
    let q : Walk.Query := ⟨0x4000, 1, 0x701605d234, 0xa0a0a50ef0f0f5c4⟩
    let leaf : Word := 0x006000000205c403
    let image := fun (l2 l3 a : Word) =>
      if a = 0x4038 then 0x8003 else if a = 0x8058 then l2 else if a = 0xc0b8 then l3 else 0
    let reads : List (Walk.Read Nat) := [⟨0, 0x4038, 0x8003, 1⟩, ⟨1, 0x8058, 0xc003, 2⟩,
      ⟨2, 0xc0b8, leaf, 3⟩]
    TCR.t0szValidForLevel 1 25 = true ∧ q.va.toNat < 2 ^ (64 - 25) ∧
    Walk.trace 3 q reads = some 0x205c000 ∧
    Walk.resolve (image 0xc003 leaf) 3 q = some 0x205c000 ∧
    Walk.resolve (image 0 leaf) 3 q = none ∧
    Walk.trace 3 q [⟨0, 0x4038, 0x8003, 1⟩, ⟨1, 0x8058, 0x0060000002000401, 2⟩] =
      some 0x205c000 ∧
    Walk.trace 3 q (reads ++ [⟨3, 0, 0, 4⟩]) = none := by
  decide +kernel

/-! ### Stage 2 with a concatenated root -/

structure S2Query where
  root : Word
  level : Nat
  rootLevel : Nat
  t0sz : Nat
  ipa : Word

/-- The root index uses IPA bits [63 - T0SZ : shift] and so spans up to
    16 concatenated tables. Lower levels use the 11-bit Stage-1 indices. -/
def s2RootIndex (ipa : Word) (lvl t0sz : Nat) : Word :=
  (ipa >>> VTCR.levelShift lvl) &&& BitVec.ofNat 64 (2 ^ (64 - t0sz - VTCR.levelShift lvl) - 1)

def s2Index (q : S2Query) : Word :=
  if q.level = q.rootLevel then s2RootIndex q.ipa q.rootLevel q.t0sz
  else Walk.index q.ipa q.level

def s2Address (q : S2Query) : Word := q.root + (s2Index q <<< 3)

def s2Child (q : S2Query) (table : Word) : S2Query :=
  { q with root := table, level := q.level + 1 }

/-- Table descriptors follow gl2_pt_validate_and_acquire_table (Stage-2
    RES0 bits [63:59]). Leaves follow gl2_pt_s2_validate_and_acquire_leaf:
    no CONTIG, no OA bits [49:48], only L3 pages and 32 MiB L2 blocks, and
    the frame is writable iff S2AP[2] (bit 7) or DBM (bit 51) is set. -/
def s2Effect (ipa : Word) (level : Nat) (pte : Word) : Walk.Effect :=
  if !pte[0] || pte &&& 0x0003000000000000 != 0 then .blocked
  else if level < 3 && pte[1] then
    if pte &&& 0xf800000000000000 != 0 then .blocked
    else .descend (pte &&& 0x0000ffffffffc000)
  else if pte[52] then .blocked
  else if pte &&& 0x0008000000000080 == 0 then .blocked
  else if level = 3 && pte[1] then .writable (pte &&& 0x0000ffffffffc000)
  else if level = 2 && !pte[1] && pte &&& 0x1ffc000 == 0 then
    .writable ((pte &&& 0x0000fffffe000000) + (ipa &&& 0x1ffc000))
  else .blocked

def s2Trace : Nat → S2Query → List (Walk.Read E) → Option Word
  | 0, _, _ => none
  | _ + 1, _, [] => none
  | n + 1, q, r :: rs =>
    if r.addr = s2Address q ∧ r.level = q.level then
      match s2Effect q.ipa q.level r.word with
      | .blocked => none
      | .descend table => s2Trace n (s2Child q table) rs
      | .writable frame => if rs.isEmpty then some frame else none
    else none

def s2Resolve (post : Word → Word) : Nat → S2Query → Option Word
  | 0, _ => none
  | n + 1, q =>
    match s2Effect q.ipa q.level (post (s2Address q)) with
    | .blocked => none
    | .descend table => s2Resolve post n (s2Child q table)
    | .writable frame => some frame

theorem s2_replay {n : Nat} {q : S2Query} {reads : List (Walk.Read E)} {target : Word}
    {post : Word → Word} (walk : s2Trace n q reads = some target)
    (agree : ∀ r ∈ reads, s2Effect q.ipa r.level r.word = s2Effect q.ipa r.level (post r.addr)) :
    s2Resolve post n q = some target := by
  induction n generalizing q reads with
  | zero => contradiction
  | succ n ih =>
    cases reads with
    | nil => contradiction
    | cons r rs =>
      simp only [s2Trace] at walk
      split at walk
      · rename_i valid
        have same := agree r List.mem_cons_self
        rw [valid.1, valid.2] at same
        rw [s2Resolve, ← same]
        cases e : s2Effect q.ipa q.level r.word with
        | blocked => simp [e] at walk
        | descend table =>
          apply ih (reads := rs) (by simpa [e] using walk)
          exact fun x hx => agree x (List.mem_cons_of_mem _ hx)
        | writable frame =>
          simp [e] at walk
          simp [walk.2]
      · contradiction

/-- A cached Stage-2 walk that resolved the IPA to a writable target, and
    a post image that no longer maps it there, differ in the effect of some
    observed descriptor along the walk. -/
theorem s2_changed_effect {n : Nat} {q : S2Query} {reads : List (Walk.Read E)} {target : Word}
    {post : Word → Word} (walk : s2Trace n q reads = some target)
    (revoked : s2Resolve post n q ≠ some target) :
    ∃ r ∈ reads, s2Effect q.ipa r.level r.word ≠ s2Effect q.ipa r.level (post r.addr) := by
  apply Classical.byContradiction
  intro none
  apply revoked
  apply s2_replay walk
  exact fun r mem => Classical.byContradiction fun diff => none ⟨r, mem, diff⟩

theorem s2_changed_descriptor {n : Nat} {q : S2Query} {reads : List (Walk.Read E)}
    {target : Word} {post : Word → Word} (walk : s2Trace n q reads = some target)
    (revoked : s2Resolve post n q ≠ some target) :
    ∃ r ∈ reads, r.word ≠ post r.addr := by
  obtain ⟨r, mem, diff⟩ := s2_changed_effect walk revoked
  exact ⟨r, mem, fun eq => diff (congrArg _ eq)⟩

private theorem isolate (h : Word) (i : Nat) (lt : i < 64) :
    h &&& (1#64 <<< i) = if h[i] then (1#64 <<< i) else 0 := by
  change h &&& BitVec.twoPow 64 i = _
  rw [BitVec.and_twoPow, BitVec.getLsbD_eq_getElem lt]
  rfl

/-- CONTIG descriptors and L0 or L1 levels never yield a writable frame. -/
theorem s2_no_contig_or_l1_block {ipa pte frame : Word} {level : Nat}
    (h : pte[52] = true ∨ level < 2) : s2Effect ipa level pte ≠ .writable frame := by
  intro hit
  unfold s2Effect at hit
  repeat' split at hit
  all_goals first
    | contradiction
    | simp_all
    | omega

/-- Every Stage-2 hit carries S2AP[2] or DBM. -/
theorem s2_writable_requires_write {ipa pte frame : Word} {level : Nat}
    (hit : s2Effect ipa level pte = .writable frame) : pte[7] = true ∨ pte[51] = true := by
  have mask : pte &&& (0x0008000000000080 : Word) =
      (if pte[51] then 1#64 <<< 51 else 0) ||| (if pte[7] then 1#64 <<< 7 else 0) := by
    rw [show (0x0008000000000080 : Word) = (1#64 <<< 51) ||| (1#64 <<< 7) by decide,
      BitVec.and_or_distrib_left, isolate pte 51 (by decide), isolate pte 7 (by decide)]
  unfold s2Effect at hit
  split at hit
  · contradiction
  split at hit
  · split at hit <;> contradiction
  split at hit
  · contradiction
  split at hit
  · contradiction
  rename_i write
  rw [mask] at write
  cases a : pte[51] <;> cases b : pte[7] <;> simp_all

private theorem levelShift_window {vtcr : Word} {lvl pages : Nat}
    (h : VTCR.validate vtcr = some (lvl, pages)) :
    VTCR.singleIA lvl = VTCR.levelShift lvl + 11 ∧ VTCR.levelShift lvl < VTCR.minIA lvl := by
  rcases VTCR.rootLevel_bounds h with rfl | rfl | rfl <;> decide

/-- The root descriptor offset never leaves the pinned span of `pages`
    concatenated 16 KiB tables, for any IPA, and for an IPA inside the
    input range the root index drops no IPA bit above the level shift. -/
theorem s2_root_offset_in_span {vtcr : Word} {lvl pages : Nat}
    (h : VTCR.validate vtcr = some (lvl, pages)) (ipa : Word) :
    (s2RootIndex ipa lvl (VTCR.t0sz vtcr)).toNat * 8 < pages * 0x4000 ∧
    (s2RootIndex ipa lvl (VTCR.t0sz vtcr) <<< 3).toNat < pages * 0x4000 ∧
    (ipa.toNat < 2 ^ (64 - VTCR.t0sz vtcr) →
      (s2RootIndex ipa lvl (VTCR.t0sz vtcr)).toNat = ipa.toNat / 2 ^ VTCR.levelShift lvl) := by
  have spec := (VTCR.validate_iff vtcr lvl pages).mp h
  obtain ⟨single, below⟩ := levelShift_window h
  have pages16 : pages ≤ 16 := by have := VTCR.rootPages_pow2 h; omega
  generalize VTCR.t0sz vtcr = t at spec ⊢
  generalize ws : 64 - t - VTCR.levelShift lvl = w
  have idx : (s2RootIndex ipa lvl t).toNat = ipa.toNat / 2 ^ VTCR.levelShift lvl % 2 ^ w := by
    rw [s2RootIndex, ws]
    exact toNat_field _ _ _ (by omega)
  have span : 2 ^ w * 8 ≤ pages * 0x4000 := by
    rw [spec.2.2.2.2.2.2.2.2.2, show (0x4000 : Nat) = 2 ^ 11 * 8 from rfl, ← Nat.mul_assoc,
      ← Nat.pow_add]
    exact Nat.mul_le_mul_right _ (Nat.pow_le_pow_right (by decide) (by omega))
  have lt : (s2RootIndex ipa lvl t).toNat * 8 < pages * 0x4000 := by
    rw [idx]
    exact Nat.lt_of_lt_of_le (Nat.mul_lt_mul_of_pos_right (Nat.mod_lt _ (Nat.two_pow_pos w))
      (by decide)) span
  refine ⟨lt, ?_, fun range => ?_⟩
  · rw [BitVec.toNat_shiftLeft, Nat.shiftLeft_eq, Nat.mod_eq_of_lt (by omega)]
    exact lt
  · rw [idx]
    exact (field_exact range (by omega) (by omega)).1

/-- With the root span validated not to wrap (gl2_pt_s2_root_span_valid),
    the first descriptor read of any accepted walk lies inside the span. -/
theorem s2_root_read_in_span {vtcr : Word} {lvl pages : Nat} {q : S2Query}
    {r : Walk.Read E} {rs : List (Walk.Read E)} {target : Word}
    (h : VTCR.validate vtcr = some (lvl, pages)) (level : q.level = lvl)
    (root : q.rootLevel = lvl) (t0sz : q.t0sz = VTCR.t0sz vtcr)
    (nowrap : q.root.toNat + pages * 0x4000 ≤ 2 ^ 64)
    (walk : s2Trace (4 - lvl) q (r :: rs) = some target) :
    q.root.toNat ≤ r.addr.toNat ∧ r.addr.toNat < q.root.toNat + pages * 0x4000 := by
  have lvl3 : lvl ≤ 3 := by have := VTCR.rootLevel_bounds h; omega
  obtain ⟨n, hn⟩ : ∃ n, 4 - lvl = n + 1 := ⟨3 - lvl, by omega⟩
  rw [hn] at walk
  simp only [s2Trace] at walk
  split at walk
  · rename_i valid
    have off := (s2_root_offset_in_span h q.ipa).2.1
    rw [valid.1, s2Address, s2Index, ite_eq_left (level.trans root.symm), root, t0sz,
      BitVec.toNat_add, Nat.mod_eq_of_lt (by omega)]
    omega
  · contradiction

/-- VTCR T0SZ=24, SL0=L2: a 40-bit IPA space with 16 root tables. The IPA
    with root index 32767 reads the last descriptor of the 16th table, then
    L3 index 23. S2AP[2] or DBM makes the leaf writable; read-only and
    CONTIG leaves do not. -/
theorem concatenated :
    let q : S2Query := ⟨0x100000, 2, 2, 24, 0xfffe05d234⟩
    let leaf : Word := 0x000000000205c4c3
    let reads := fun (l3 : Word) =>
      ([⟨0, 0x13fff8, 0x200003, 2⟩, ⟨1, 0x2000b8, l3, 3⟩] : List (Walk.Read Nat))
    let image := fun (l3 a : Word) =>
      if a = 0x13fff8 then 0x200003 else if a = 0x2000b8 then l3 else 0
    VTCR.validate 0x8005b558 = some (2, 16) ∧ VTCR.t0sz 0x8005b558 = 24 ∧
    s2RootIndex q.ipa 2 24 = 32767 ∧
    s2Trace 2 q (reads leaf) = some 0x205c000 ∧
    s2Resolve (image leaf) 2 q = some 0x205c000 ∧
    s2Resolve (image (leaf &&& ~~~(0x80 : Word))) 2 q = none ∧
    s2Trace 2 q (reads ((leaf &&& ~~~(0x80 : Word)) ||| (1#64 <<< 51))) = some 0x205c000 ∧
    s2Trace 2 q (reads (leaf ||| (1#64 <<< 52))) = none := by
  decide +kernel

end Sprr.MultiWalk
