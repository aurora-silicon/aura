-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
FULL gl2_pt_switch_user_root_ctx for armed CPUs and 16 KiB user roots.
A root ID names a nonzero aligned physical address in RAM. All eligible
roots have the expected level. The pinned granule always matches. We start
after the ASID and configuration checks. t0szOK summarizes the subsequent
T0SZ test, including EPD0. We observe only roots, pins and return status.

One CPU can have one switch in progress. Pin and unpin represent successful
frame-word CAS operations, and the demotion gate represents the locked AUX
test with all other requirements met. These steps may interleave across CPUs.
Publication is the change of logical active_user_root_pa after writing the
TTBR/TCR or caller slots. This does not model the time at which a hardware
walk stops, assembly return, memory ordering or TLB invalidation.
-/
namespace Sprr.RootPins

def limit : Nat := 0xffff

inductive Phase where
  | idle (current : Option Nat)
  | pending (old : Option Nat) (target : Nat) (t0szOK : Bool)
  | retiring (old : Option Nat) (current : Nat)
  deriving Inhabited, DecidableEq

def active : Phase → Option Nat
  | .idle r | .pending r _ _ => r
  | .retiring _ r => some r

def extra : Phase → Option Nat
  | .idle _ => none
  | .pending _ p _ => some p
  | .retiring old _ => old

abbrev Counts := Nat → Nat

structure State where
  cpus : List Phase
  pins : Counts
  root : Nat → Bool

def hit (r : Option Nat) (p : Nat) : Nat := if r = some p then 1 else 0

private theorem hit_none (p : Nat) : hit none p = 0 := by simp [hit]

def weight (c : Phase) (p : Nat) := hit (active c) p + hit (extra c) p

def owners (p : Nat) : List Phase → Nat
  | [] => 0
  | c :: cs => weight c p + owners p cs

/-- base accounts for fixed pins held outside these CPUs. -/
def Exact (base : Counts) (s : State) : Prop :=
  ∀ p, s.pins p = base p + owners p s.cpus ∧ s.pins p ≤ limit ∧
    (0 < s.pins p → s.root p = true)

inductive Action where
  | pin (target : Nat) (t0szOK : Bool)
  | resolve
  | retire

inductive Event where
  | cpu (i : Nat) (a : Action)
  | demote (p : Nat)

def acquire (pins : Counts) (target : Nat) : Counts :=
  fun p => pins p + hit (some target) p

def release (pins : Counts) (old : Option Nat) : Counts :=
  fun p => pins p - hit old p

def move (s : State) (i : Nat) (next : Phase) (pins : Counts) : State :=
  { s with cpus := s.cpus.set i next, pins }

/-- Positive errno. Reuse does not increment, even at saturation. Invalid
    scheduling attempts (e.g. reentry on one CPU) stutter with 22. -/
def perform (s : State) (i : Nat) (a : Action) : State × Nat :=
  match s.cpus[i]?, a with
  | some (.idle old), .pin target ok =>
    if old = some target then (s, if ok then 0 else 13)
    else if !s.root target then (s, 13)
    else if s.pins target ≥ limit then (s, 75)
    else (move s i (.pending old target ok) (acquire s.pins target), 0)
  | some (.pending old target ok), .resolve =>
    if ok then (move s i (.retiring old target) s.pins, 0)
    else (move s i (.idle old) (release s.pins (some target)), 13)
  | some (.retiring old target), .retire =>
    (move s i (.idle (some target)) (release s.pins old), 0)
  | _, _ => (s, 22)

def step (s : State) : Event → State × Nat
  | .cpu i a => perform s i a
  | .demote p =>
    if !s.root p then (s, 22)
    else if s.pins p ≠ 0 then (s, 16)
    else ({ s with root := fun q => if q = p then false else s.root q }, 0)

/-- One uninterrupted call for comparison with the host implementation. -/
def switchRoot (s : State) (cpu target : Nat) (t0szOK : Bool) : State × Nat :=
  let start := perform s cpu (.pin target t0szOK)
  if start.2 ≠ 0 ∨ s.cpus[cpu]? = some (.idle (some target)) then start
  else
    let next := perform start.1 cpu .resolve
    if next.2 ≠ 0 then next else perform next.1 cpu .retire

private theorem weight_le (p : Nat) (cs : List Phase) (c : Phase) (mem : c ∈ cs) :
    weight c p ≤ owners p cs := by
  induction cs with
  | nil => simp at mem
  | cons d ds ih =>
    rw [owners]
    rcases List.mem_cons.mp mem with rfl | m
    · omega
    · have := ih m
      omega

private theorem owners_set (p : Nat) (cs : List Phase) (i : Nat) (old next : Phase)
    (atCPU : cs[i]? = some old) :
    owners p (cs.set i next) + weight old p = owners p cs + weight next p := by
  induction cs generalizing i with
  | nil => simp at atCPU
  | cons c cs ih =>
    cases i with
    | zero =>
      simp at atCPU
      subst c
      simp only [List.set_cons_zero, owners]
      omega
    | succ i =>
      have tail := ih i (by simpa using atCPU)
      simp only [List.set_cons_succ, owners]
      omega

private theorem transfer {base : Counts} {s : State} {i : Nat} {old : Phase}
    (inv : Exact base s) (atCPU : s.cpus[i]? = some old) (next : Phase) (pins : Counts)
    (delta : ∀ p, weight old p ≤ s.pins p →
      pins p + weight old p = s.pins p + weight next p)
    (safe : ∀ p, pins p ≤ s.pins p ∨ (pins p ≤ limit ∧ s.root p = true)) :
    Exact base (move s i next pins) := by
  intro p
  obtain ⟨account, bound, typed⟩ := inv p
  obtain ⟨hi, eq⟩ := List.getElem?_eq_some_iff.mp atCPU
  have prev := weight_le p s.cpus old (List.mem_of_getElem eq)
  have changed := delta p (by omega)
  have count := owners_set p s.cpus i old next atCPU
  simp only [move]
  refine ⟨by omega, ?_⟩
  rcases safe p with le | ⟨room, root⟩
  · exact ⟨by omega, fun pos => typed (by omega)⟩
  · exact ⟨room, fun _ => root⟩

theorem perform_exact {base : Counts} {s : State} (inv : Exact base s)
    (i : Nat) (a : Action) : Exact base (perform s i a).1 := by
  unfold perform
  split
  · rename_i old target ok atCPU
    split
    · exact inv
    split
    · exact inv
    · rename_i eligible
      split
      · exact inv
      · rename_i room
        refine transfer inv atCPU _ _ ?_ ?_
        · intro p _
          simp only [weight, active, extra, acquire, hit_none]
          omega
        · intro p
          by_cases eq : target = p
          · subst p
            right
            simp [acquire, hit]
            simp at eligible
            exact ⟨by omega, eligible⟩
          · left
            simp [acquire, hit, eq]
  · rename_i old target ok atCPU
    split
    · refine transfer inv atCPU _ _ ?_ (fun _ => .inl (Nat.le_refl _))
      intro p _
      simp only [weight, active, extra]
      omega
    · refine transfer inv atCPU _ _ ?_ (fun _ => .inl (Nat.sub_le _ _))
      intro p held
      simp only [weight, active, extra, release, hit_none] at held ⊢
      omega
  · rename_i old target atCPU
    refine transfer inv atCPU _ _ ?_ (fun _ => .inl (Nat.sub_le _ _))
    intro p held
    simp only [weight, active, extra, release, hit_none] at held ⊢
    omega
  · exact inv

theorem step_exact {base : Counts} {s : State} (inv : Exact base s)
    (e : Event) : Exact base (step s e).1 := by
  cases e with
  | cpu i a => exact perform_exact inv i a
  | demote r =>
    simp only [step]
    split
    · exact inv
    split
    · exact inv
    · rename_i unpinned
      intro p
      obtain ⟨count, bound, typed⟩ := inv p
      refine ⟨count, bound, fun pos => ?_⟩
      change 0 < s.pins p at pos
      have ne : p ≠ r := by rintro rfl; omega
      simpa [ne] using typed pos

theorem interleavings {base : Counts} {s : State} (inv : Exact base s)
    (events : List Event) : Exact base (events.foldl (fun st e => (step st e).1) s) := by
  induction events generalizing s with
  | nil => exact inv
  | cons e es ih => exact ih (step_exact inv e)

/-- Applies both to an active root and to the extra pin held before
    publication or during retirement. Hence an unpin cannot underflow. -/
theorem protected_root {base : Counts} {s : State} (inv : Exact base s)
    {c : Phase} (mem : c ∈ s.cpus) (p : Nat)
    (held : active c = some p ∨ extra c = some p) :
    0 < s.pins p ∧ s.root p = true ∧ step s (.demote p) = (s, 16) := by
  obtain ⟨account, _, typed⟩ := inv p
  have le := weight_le p s.cpus c mem
  have pos : 0 < s.pins p := by
    rcases held with a | b
    · simp [weight, hit, a] at le
      omega
    · simp [weight, hit, b] at le
      omega
  exact ⟨pos, typed pos, by simp [step, typed pos, Nat.ne_of_gt pos]⟩

def issuer : Event → Option Nat
  | .cpu i _ => some i
  | .demote _ => none

private theorem other_step (s : State) (i : Nat) (e : Event) (other : issuer e ≠ some i) :
    (step s e).1.cpus[i]? = s.cpus[i]? := by
  cases e with
  | demote p =>
    simp only [step]
    split
    · rfl
    split <;> rfl
  | cpu j a =>
    simp [issuer] at other
    simp only [step, perform]
    split <;> repeat' first | rfl | split | simp [move, other]

/-- Other CPUs may switch to or away from this root or try to demote it
    arbitrarily often. The local pin remains until this CPU takes a step. -/
theorem interference {base : Counts} {s : State} (inv : Exact base s) {i p : Nat}
    {c : Phase} (cpu : s.cpus[i]? = some c)
    (held : active c = some p ∨ extra c = some p) (events : List Event)
    (other : ∀ e ∈ events, issuer e ≠ some i) :
    let next := events.foldl (fun st e => (step st e).1) s
    next.cpus[i]? = some c ∧ 0 < next.pins p ∧ next.root p = true ∧
      step next (.demote p) = (next, 16) := by
  induction events generalizing s with
  | nil =>
    obtain ⟨_, eq⟩ := List.getElem?_eq_some_iff.mp cpu
    exact ⟨cpu, protected_root inv (List.mem_of_getElem eq) p held⟩
  | cons e es ih =>
    exact ih (step_exact inv e) ((other_step s i e (other _ (.head _))).trans cpu)
      (fun x m => other x (.tail _ m))

/-- The old root stays active and the new pin is already visible before
    checking T0SZ. Publication changes no counters. -/
theorem publication (s : State) (i target : Nat) (old : Option Nat)
    (pending : s.cpus[i]? = some (.pending old target true)) :
    perform s i .resolve = (move s i (.retiring old target) s.pins, 0) := by
  simp [perform, pending]

theorem reuse (s : State) (i target : Nat) (ok : Bool)
    (same : s.cpus[i]? = some (.idle (some target))) :
    switchRoot s i target ok = (s, if ok then 0 else 13) := by
  simp [switchRoot, perform, same]

private theorem undo (pins : Counts) (target : Nat) :
    release (acquire pins target) (some target) = pins := by
  funext p
  simp [release, acquire]

/-- Includes acquisition failure (wrong type or overflow) and T0SZ
    failure after a successful pin. Only the modeled state is observed. -/
theorem rollback (s : State) (i target : Nat) (ok : Bool)
    (failed : (switchRoot s i target ok).2 ≠ 0) :
    (switchRoot s i target ok).1 = s := by
  cases cpu : s.cpus[i]? with
  | none => simp [switchRoot, perform, cpu]
  | some phase =>
    obtain ⟨hi, eq⟩ := List.getElem?_eq_some_iff.mp cpu
    cases phase with
    | pending | retiring => simp [switchRoot, perform, cpu]
    | idle old =>
      by_cases same : old = some target
      · subst old
        rw [reuse _ _ _ _ cpu]
      by_cases eligible : s.root target = true
      · by_cases full : s.pins target ≥ limit
        · simp [switchRoot, perform, cpu, same, eligible, full]
        · have back : s.cpus.set i (.idle old) = s.cpus := by
            rw [← eq, List.set_getElem_self hi]
          cases ok <;>
            simp [switchRoot, perform, cpu, same, eligible, full, move,
              List.getElem?_set_self hi, List.set_set, back, undo] at failed ⊢
      · simp [switchRoot, perform, cpu, same, eligible]

theorem switch_exact {base : Counts} {s : State} (inv : Exact base s)
    (i target : Nat) (ok : Bool) : Exact base (switchRoot s i target ok).1 := by
  have start := perform_exact inv i (.pin target ok)
  have next := perform_exact start i .resolve
  unfold switchRoot
  dsimp only
  split
  · exact start
  split
  · exact next
  · exact perform_exact next i .retire

/-- With no interleaved events, success installs the requested root and
    transfers precisely one pin from the previous root, if any. The same
    expression gives the identity on reuse without requiring headroom. -/
theorem committed (s : State) (i target : Nat) (ok : Bool) (old : Option Nat)
    (before : s.cpus[i]? = some (.idle old))
    (success : (switchRoot s i target ok).2 = 0) :
    ok = true ∧ (old = some target ∨ (s.root target = true ∧ s.pins target < limit)) ∧
    (switchRoot s i target ok).1 = move s i (.idle (some target))
        (release (acquire s.pins target) old) := by
  obtain ⟨hi, eq⟩ := List.getElem?_eq_some_iff.mp before
  by_cases same : old = some target
  · subst old
    have back : s.cpus.set i (.idle (some target)) = s.cpus := by
      rw [← eq, List.set_getElem_self hi]
    rw [reuse _ _ _ _ before] at success ⊢
    cases ok <;> simp [move, undo, back] at success ⊢
  by_cases eligible : s.root target = true
  · by_cases full : s.pins target ≥ limit
    · simp [switchRoot, perform, before, same, eligible, full] at success
    · have room : s.pins target < limit := by omega
      cases ok <;>
        simp [switchRoot, perform, before, same, eligible, full, move,
          List.getElem?_set_self hi, List.set_set, room] at success ⊢
  · simp [switchRoot, perform, before, same, eligible] at success

end Sprr.RootPins
