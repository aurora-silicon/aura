-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-! SPRR register policy shared by ARM_CPU and SET_USER_PERM. The register
    values here are the inputs to the permission check. CPU state, lock
    installation and the hardware semantics of user writes are assumptions. -/

namespace Sprr.Registers

-- gl2_ptmon_abi.h and gl2_pt_sprr_el0_valid in gl2_pt_core.c.
def kernelSlotsMask : BitVec 64 := 0x0000ff0f0000ffff
def slot9Shift : Nat := 36
def execOnly : BitVec 64 := 9

def valid (el1 el0 : BitVec 64) : Bool :=
  let user9 := (el0 >>> slot9Shift) &&& 0xf
  (el0 &&& kernelSlotsMask) == 0 &&
    (user9 == 0 || (user9 == execOnly && ((el1 >>> slot9Shift) &&& 0xf) == 0))

def slot (word : BitVec 64) (i : Nat) : BitVec 4 :=
  word.extractLsb' (4 * i) 4

/-- ABI §4.1. User slots 4–7 and 12–15 are unrestricted. -/
def policy (el1 el0 : BitVec 64) : Prop :=
  slot el0 0 = 0 ∧ slot el0 1 = 0 ∧ slot el0 2 = 0 ∧ slot el0 3 = 0 ∧
  slot el0 8 = 0 ∧ slot el0 10 = 0 ∧ slot el0 11 = 0 ∧
  (slot el0 9 = 0 ∨ (slot el0 9 = 9 ∧ slot el1 9 = 0))

theorem valid_iff_policy (el1 el0 : BitVec 64) :
    valid el1 el0 = true ↔ policy el1 el0 := by
  unfold valid policy slot kernelSlotsMask slot9Shift execOnly
  bv_decide

-- Linux arch/arm64/include/asm/apple_sprr.h.
def linuxKernel : BitVec 64 := 0xa0a0a50ef0f0f5c4
def linuxRW : BitVec 64 := 0xa0500090f0f00000
def jitSlot : Nat := 5
def jitUmask : BitVec 64 := 2 <<< (2 * jitSlot)
def linuxRX : BitVec 64 :=
  (linuxRW &&& ~~~(3#64 <<< (4 * jitSlot))) ||| (1#64 <<< (4 * jitSlot))

theorem linux_defaults :
    valid linuxKernel linuxRW = true ∧ valid linuxKernel linuxRX = true ∧
    slot linuxKernel 9 = 0 ∧ slot linuxRW 9 = 9 ∧ slot linuxRX 9 = 9 ∧
    slot linuxRW 5 = 0xf ∧ slot linuxRX 5 = 0xd := by decide

/-- Model the hardware contract of UMASK0. Each pair of mask bits controls
    the low two bits of the corresponding four-bit permission slot. -/
def expandUmask (mask : BitVec 64) : BitVec 64 :=
  (List.range 16).foldl (fun acc i =>
    acc ||| (((mask >>> (2 * i)) &&& 3) <<< (4 * i))) 0

theorem jit_mask : expandUmask jitUmask = 0x200000 := by decide

def jitWrite (old requested : BitVec 64) : BitVec 64 :=
  let mask := expandUmask jitUmask
  (old &&& ~~~mask) ||| (requested &&& mask)

/-- For any initial tables, a masked EL0 write cannot change the monitor's
    decision or any bit other than bit 1 of slot 5. -/
theorem jit_preserves (el1 old requested : BitVec 64) :
    valid el1 (jitWrite old requested) = valid el1 old ∧
    ((jitWrite old requested ^^^ old) &&& ~~~(2#64 <<< 20)) = 0 := by
  unfold jitWrite valid kernelSlotsMask slot9Shift execOnly
  rw [jit_mask]
  bv_decide

def sanitize (el0 : BitVec 64) : BitVec 64 :=
  if ((el0 >>> (4 * jitSlot)) &&& 3) == 3 then linuxRW else linuxRX

/-- Context-switch sanitization always produces an accepted register. -/
theorem sanitize_valid (el0 : BitVec 64) :
    valid linuxKernel (sanitize el0) = true := by
  unfold sanitize
  split
  · exact linux_defaults.1
  · exact linux_defaults.2.1

/-- From either Linux mode, every requested write yields the same canonical
    value Linux would save on a context switch. -/
theorem jit_canonical (old requested : BitVec 64)
    (h : old = linuxRW ∨ old = linuxRX) :
    jitWrite old requested = sanitize (jitWrite old requested) := by
  unfold sanitize jitWrite
  rw [jit_mask]
  unfold linuxRX linuxRW jitSlot at *
  bv_decide

/-- The Linux reset value and any finite sequence of masked user writes
    stay in the two canonical modes and satisfy the monitor's policy. -/
theorem jit_sequence (requests : List (BitVec 64)) (initial : BitVec 64)
    (h : initial = linuxRW ∨ initial = linuxRX) :
    let final := requests.foldl jitWrite initial
    (final = linuxRW ∨ final = linuxRX) ∧ policy linuxKernel final := by
  induction requests generalizing initial with
  | nil =>
    refine ⟨h, (valid_iff_policy _ _).mp ?_⟩
    rcases h with rfl | rfl
    · exact linux_defaults.1
    · exact linux_defaults.2.1
  | cons request rest ih =>
    apply ih (jitWrite initial request)
    rw [jit_canonical initial request h]
    unfold sanitize
    split <;> simp

end Sprr.Registers
