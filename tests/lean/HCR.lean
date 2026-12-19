-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
HCR_EL2 value policy for one CPU in gl2_pt_core.c. Assume the configured
ABI masks, a stable baseline after ARM_CPU, accurate register reads and
writes, and no other writer. We project normal operation onto HCR. Other
checks (including VBAR, request shape, Stage-2 root validation and pins)
are assumed successful or summarized by a Boolean. This is not a proof
of entry assembly, traps, abort handling, reset, sleep or TLBI effects.
-/
namespace Sprr.HCR

abbrev Word := BitVec 64

def vm : Word := 1
def tge : Word := 1#64 <<< 27
def e2h : Word := 1#64 <<< 34

/-- gl2_pt_arm_cpu does not test host TIDCP. -/
def hostValid (h : Word) : Bool :=
  h &&& e2h != 0 && h &&& tge != 0 && h &&& vm == 0

/-- gl2_pt_init_policy_masks and gl2_pt_hcr_guest_valid. -/
def mustSet : Word := 0x0000000400100003
def mustClear : Word := 0x0000000008000000

def guestValid (h : Word) : Bool :=
  h &&& mustSet == mustSet && h &&& mustClear == 0

/-- HCR gate in gl2_pt_at_exec, after copying the request. -/
def atValid (h : Word) : Bool :=
  h &&& (e2h ||| vm) == (e2h ||| vm) && h &&& tge == 0

def maintenance (saved : Word) : Word :=
  if saved &&& tge != 0 then saved &&& ~~~tge else saved

private theorem isolate (h : Word) (i : Nat) (lt : i < 64) :
    h &&& (1#64 <<< i) = if h[i] then (1#64 <<< i) else 0 := by
  change h &&& BitVec.twoPow 64 i = _
  rw [BitVec.and_twoPow, BitVec.getLsbD_eq_getElem lt]
  rfl

theorem host_iff (h : Word) :
    hostValid h = true ↔ h[34] = true ∧ h[27] = true ∧ h[0] = false := by
  unfold hostValid e2h tge
  rw [show vm = (1#64 <<< 0) by decide, isolate h 34 (by decide),
      isolate h 27 (by decide), isolate h 0 (by decide)]
  generalize h[34] = a, h[27] = b, h[0] = c
  revert a b c
  decide +kernel

theorem guest_iff (h : Word) :
    guestValid h = true ↔ h[34] = true ∧ h[27] = false ∧ h[0] = true ∧
      h[1] = true ∧ h[20] = true := by
  have mask : mustSet = (1#64 <<< 34) ||| (1#64 <<< 20) ||| (1#64 <<< 1) ||| (1#64 <<< 0) :=
    by decide
  unfold guestValid
  rw [mask, show mustClear = (1#64 <<< 27) by decide]
  simp only [BitVec.and_or_distrib_left]
  rw [isolate h 34 (by decide), isolate h 27 (by decide), isolate h 0 (by decide),
      isolate h 1 (by decide), isolate h 20 (by decide)]
  generalize h[34] = a, h[27] = b, h[0] = c, h[1] = d, h[20] = e
  revert a b c d e
  decide +kernel

theorem at_iff (h : Word) :
    atValid h = true ↔ h[34] = true ∧ h[27] = false ∧ h[0] = true := by
  unfold atValid e2h tge
  rw [show vm = (1#64 <<< 0) by decide, BitVec.and_or_distrib_left,
      isolate h 34 (by decide), isolate h 27 (by decide), isolate h 0 (by decide)]
  generalize h[34] = a, h[27] = b, h[0] = c
  revert a b c
  decide +kernel

theorem maintenance_bits (h : Word) :
    (maintenance h)[34] = h[34] ∧ (maintenance h)[27] = false ∧
    (maintenance h)[0] = h[0] := by
  unfold maintenance tge
  rw [isolate h 27 (by decide)]
  cases bit : h[27] <;> simp [BitVec.getElem_and, bit]

/-- Capture on the first ARM_CPU. Secondary CPUs and rearm must agree
    with every bit of the captured value, even bits outside the mask. -/
def arm (baseline : Option Word) (observed : Word) : Option Word :=
  if hostValid observed && baseline.all (· == observed) then some observed else none

theorem arm_iff (baseline : Option Word) (observed host : Word) :
    arm baseline observed = some host ↔
      observed = host ∧ hostValid host = true ∧ (baseline = none ∨ baseline = some host) := by
  cases baseline <;> simp [arm] <;> grind

inductive State where
  | returned (h : Word)
  | internal (saved temporary : Word)

def State.current : State → Word
  | .returned h => h
  | .internal _ h => h

inductive Event where
  | setHCR (h : Word) (activeS2 : Bool)
  | enterGuest (h : Word) (readyS2 : Bool)
  | leaveGuest
  | stage2TLBI
  | atExec (h : Word) (readyS2 : Bool)
  | finish

/-- Successful guest entry includes both reusing a Stage-2 root and
    loading a new one. SET_HCR has a separate exact host path. An internal
    window admits no other operation before the saved value is restored.
    Rejected requests and out-of-phase events leave HCR unchanged. -/
def step (host : Word) (s : State) (e : Event) : State :=
  match s, e with
  | .returned _, .setHCR h activeS2 =>
    if h == host || (activeS2 && guestValid h) then .returned h else s
  | .returned _, .enterGuest h readyS2 =>
    if readyS2 && guestValid h then .returned h else s
  | .returned _, .leaveGuest => .returned host
  | .returned h, .stage2TLBI => .internal h (maintenance h)
  | .returned h, .atExec req readyS2 =>
    if readyS2 && atValid req then .internal h req else s
  | .internal saved _, .finish => .returned saved
  | _, _ => s

def run (host : Word) (events : List Event) : State :=
  events.foldl (step host) (.returned host)

def Visible (host h : Word) : Prop := h = host ∨ guestValid h = true

def Safe (host : Word) : State → Prop
  | .returned h => Visible host h
  | .internal saved h => Visible host saved ∧ h[34] = true ∧ h[27] = false

theorem safe_e2h {host : Word} {s : State} (ok : hostValid host = true)
    (safe : Safe host s) : s.current[34] = true := by
  cases s with
  | returned h =>
    rcases safe with rfl | guest
    · exact ((host_iff _).mp ok).1
    · exact ((guest_iff _).mp guest).1
  | internal => exact safe.2.1

theorem step_safe {host : Word} {s : State} (ok : hostValid host = true)
    (safe : Safe host s) (e : Event) : Safe host (step host s e) := by
  have e2 := safe_e2h ok safe
  cases s with
  | internal saved temp =>
    cases e <;> first | exact safe | exact safe.1
  | returned old =>
    cases e with
    | setHCR h active =>
      simp only [step, Bool.or_eq_true, beq_iff_eq, Bool.and_eq_true]
      split
      · rename_i pass
        exact pass.imp_right And.right
      · exact safe
    | enterGuest h ready =>
      simp only [step, Bool.and_eq_true]
      split
      · rename_i pass
        exact Or.inr pass.2
      · exact safe
    | leaveGuest => exact Or.inl rfl
    | stage2TLBI =>
      have bits := maintenance_bits old
      exact ⟨safe, bits.1.trans e2, bits.2.1⟩
    | atExec h ready =>
      simp only [step, Bool.and_eq_true]
      split
      · rename_i pass
        have bits := (at_iff h).mp pass.2
        exact ⟨safe, bits.1, bits.2.1⟩
      · exact safe
    | finish => exact safe

theorem schedule_safe (host : Word) (events : List Event) (ok : hostValid host = true) :
    Safe host (run host events) := by
  suffices ∀ s, Safe host s → Safe host (events.foldl (step host) s) from
    this (.returned host) (Or.inl rfl)
  induction events with
  | nil => exact fun _ safe => safe
  | cons e es ih => exact fun _ safe => ih _ (step_safe ok safe e)

/-- Every finite prefix, even inside a temporary TGE=0 window. -/
theorem schedule_e2h (host : Word) (events : List Event) (ok : hostValid host = true) :
    (run host events).current[34] = true :=
  safe_e2h ok (schedule_safe host events ok)

/-- The projected ARM_CPU guard therefore suffices for the dispatcher's
    ftpm_vhe_enabled bit test in gl2_ftpm_core.c throughout the schedule. -/
theorem armed_vhe {baseline : Option Word} {observed host : Word}
    (accepted : arm baseline observed = some host) (events : List Event) :
    (run host events).current &&& e2h ≠ 0 := by
  have ok := ((arm_iff _ _ _).mp accepted).2.1
  unfold e2h
  rw [isolate _ 34 (by decide), schedule_e2h host events ok]
  decide +kernel

/-- The ordinary completion path restores the actual saved value, which
    equals the host baseline on host entry. A saved guest HCR is restored as well. -/
theorem restored (host saved req : Word) (ready : Bool) :
    step host (step host (.returned saved) .stage2TLBI) .finish = .returned saved ∧
    step host (step host (.returned saved) (.atExec req ready)) .finish = .returned saved ∧
    step host (.returned saved) .leaveGuest = .returned host ∧
    step host (.returned saved) (.setHCR host false) = .returned host := by
  cases ready <;> cases pass : atValid req <;> simp [step, pass]

/-- AT_EXEC can temporarily use a word that is invalid for guest entry. -/
theorem at_only :
    atValid (e2h ||| vm) = true ∧ guestValid (e2h ||| vm) = false := by
  decide +kernel

private def emit (a b : Word) : IO Unit :=
  IO.println (s!"H {a.toNat} {b.toNat} {(guestValid a).toNat} {(guestValid b).toNat} " ++
    s!"{(atValid a).toNat} {(atValid b).toNat}")

/-- All five policy bits on two opposite backgrounds, then every single
    bit flipped in the sparsest and densest accepted guest values. -/
def vectors : IO Unit := do
  for i in [:32] do
    let bits := BitVec.ofNat 64 i
    let a := (bits &&& 3) ||| ((bits &&& 4) <<< 18) |||
      ((bits &&& 8) <<< 24) ||| ((bits &&& 16) <<< 30)
    emit a (a ||| ~~~(mustSet ||| mustClear))
  for i in [:64] do
    let bit := 1#64 <<< i
    emit (mustSet ^^^ bit) (~~~mustClear ^^^ bit)

end Sprr.HCR
