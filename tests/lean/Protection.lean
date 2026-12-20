-- SPDX-License-Identifier: GPL-2.0-only
import Registers
import Leaves

/-! Combine the independent slot policy and leaf gates. Interpret user
    permissions with the same normal SPRR encoding as the privileged table.
    EL0 slot 9 can be execute-only. We claim absence of writes, not absence
    of instruction fetches. -/
namespace Sprr.Protection
open Leaves

def userRights (el0 pte : BitVec 64) : BitVec 4 :=
  kernelRWX (lookup el0 (slot pte))

theorem restricted_user (el1 el0 pte : BitVec 64)
    (policy : Registers.policy el1 el0) (h : pte[6] = false) :
    userRights el0 pte = 0 ∨ userRights el0 pte = 1 := by
  unfold userRights
  rw [slot_layout]
  have nibble : ∀ n : BitVec 4, n = 0 ∨ n = 9 → kernelRWX n = 0 ∨ kernelRWX n = 1 := by
    decide +kernel
  apply nibble
  unfold Registers.policy Registers.slot at policy
  unfold lookup
  bv_decide

/-- Any accepted user table, including a replacement installed *after* the
    leaf, leaves all three views without write access. DBM is also clear. -/
theorem protected_leaf (el1 el0 pte : BitVec 64)
    (policy : Registers.policy el1 el0)
    (accepted : allowPT (decode el1 pte) ∨ allowExec (decode el1 pte)) :
    (userRights el0 pte &&& 2) = 0 ∧
    ((decode el1 pte).kernel &&& 2) = 0 ∧
    ((decode el1 pte).guarded &&& 2) = 0 ∧ pte[51] = false := by
  have execGate : allowExec (decode el1 pte) = true := by
    unfold allowPT allowExec at *
    simp only [Bool.not_eq_true', Bool.or_eq_false_iff] at *
    grind
  have fields := (exec_admission _ _).mp execGate
  have u := restricted_user el1 el0 pte policy fields.1
  have rights : ∀ n : BitVec 4, (normalSpec n)[1] = false ∧ (guardedSpec n)[1] = false →
      kernelRWX n &&& 2 = 0 ∧ guardedRWX n &&& 2 = 0 := by decide +kernel
  have kg := rights _ fields.2.2
  exact ⟨by rcases u with h | h <;> rw [h] <;> decide, kg.1, kg.2, fields.2.1⟩

end Sprr.Protection
