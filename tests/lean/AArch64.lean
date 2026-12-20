-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
A little-endian AArch64 instruction decoder and a concrete operational
semantics for the instruction classes used by the GL2 monitor stubs and
gate functions in `gl2_pt_core.c` and `gl2_ftpm_entry.S`.

The semantics follows the Arm ARM pseudocode for the integer, load/store,
branch and system instructions it decodes. It does not model exceptions,
the memory model (acquire and release forms behave as plain accesses),
translation, caches or TLBs. System registers are a total map from the
packed `op0:op1:CRn:CRm:op2` encoding to 64-bit values. `AT` writes PAR_EL1
from an oracle fixed in the initial state, so its result is arbitrary but
deterministic. The ghost list `dirty` records the system registers written
by `MSR` or `AT` since the last `ISB`; context synchronization is modelled
only through this list.

`step` writes exactly the registers in `dsts`, the flags only for
`setsFlags`, the system register in `sysDst`, memory only for `isStore`
and a PC other than `pc + 4` only for `isBranch`. These frame properties
hold by construction and are stated below. Data-processing results depend
only on the registers in `srcs`, the flags and the PC (`exec_pure`).
-/
namespace Sprr.AArch64

abbrev W := BitVec 64

/-! ## Registers, flags and conditions -/

inductive Rg where
  | x (i : Fin 31)
  | sp
  | zr
  deriving DecidableEq, Repr, Inhabited, Hashable

/-- Register field where 31 encodes XZR/WZR. -/
def gpr (n : Nat) : Rg := if h : n < 31 then .x ⟨n, h⟩ else .zr
/-- Register field where 31 encodes SP/WSP. -/
def gprSp (n : Nat) : Rg := if h : n < 31 then .x ⟨n, h⟩ else .sp

def xr (n : Nat) : Rg := gpr n

structure NZCV where
  n : Bool
  z : Bool
  c : Bool
  v : Bool
  deriving DecidableEq, Repr, Inhabited

def NZCV.ofBits (b : Nat) : NZCV := ⟨b.testBit 3, b.testBit 2, b.testBit 1, b.testBit 0⟩

/-- ConditionHolds from the Arm ARM. -/
def condHolds (c : BitVec 4) (f : NZCV) : Bool :=
  let base := match c.toNat >>> 1 with
    | 0 => f.z
    | 1 => f.c
    | 2 => f.n
    | 3 => f.v
    | 4 => f.c && !f.z
    | 5 => f.n == f.v
    | 6 => f.n == f.v && !f.z
    | _ => true
  if c.toNat % 2 == 1 && c.toNat != 15 then !base else base

/-! ## Bit-level helpers on naturals of width `M` -/

def width (sf : Bool) : Nat := if sf then 64 else 32

/-- Point update of a function (Mathlib's `upd` is not available). -/
def upd {α β : Type} [DecidableEq α] (f : α → β) (a : α) (v : β) : α → β :=
  fun x => if x = a then v else f x
def ones (n : Nat) : Nat := 2 ^ n - 1
def trunc (M v : Nat) : Nat := v % 2 ^ M
def toW (v : Nat) : W := BitVec.ofNat 64 v
def toIntN (M v : Nat) : Int := if v % 2 ^ M < 2 ^ (M - 1) then (v % 2 ^ M : Nat) else (v % 2 ^ M : Nat) - (2 ^ M : Nat)
def ofIntN (M : Nat) (i : Int) : Nat := (i % ((2 ^ M : Nat) : Int)).toNat
def sextN (bits M v : Nat) : Nat := ofIntN M (toIntN bits v)
def notN (M v : Nat) : Nat := ones M - trunc M v
def rorN (M x r : Nat) : Nat :=
  let r := r % M
  trunc M ((trunc M x >>> r) ||| (trunc M x <<< (M - r)))
def replicate (e esize M : Nat) : Nat :=
  (List.range (M / esize)).foldl (fun acc i => acc ||| (e <<< (i * esize))) 0

/-- AddWithCarry from the Arm ARM, on `M`-bit operands. -/
def addWithCarry (M x y : Nat) (carry : Bool) : Nat × NZCV :=
  let cin := if carry then 1 else 0
  let usum := trunc M x + trunc M y + cin
  let ssum := toIntN M x + toIntN M y + cin
  let r := trunc M usum
  (r, ⟨r.testBit (M - 1), r == 0, usum != r, toIntN M r != ssum⟩)

/-- DecodeBitMasks from the Arm ARM: (wmask, tmask), or none if reserved. -/
def decodeBitMasks (immN imms immr : Nat) (immediate : Bool) (M : Nat) :
    Option (Nat × Nat) :=
  let comb := immN % 2 * 64 + (63 - imms % 64)
  if comb = 0 then none else
  let len := Nat.log2 comb
  if len < 1 then none else
  let levels := ones len
  if immediate && (imms &&& levels) == levels then none else
  let s := imms &&& levels
  let r := immr &&& levels
  let esize := 2 ^ len
  if esize > M then none else
  let d := ((s + 64 - r) % 64) % esize
  let welem := ones (s + 1)
  let telem := ones (d + 1)
  some (replicate (rorN esize welem r) esize M, replicate telem esize M)

/-! ## Instructions -/

inductive Shift | lsl | lsr | asr | ror
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive Ext | uxtb | uxth | uxtw | uxtx | sxtb | sxth | sxtw | sxtx
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive LogOp | and | orr | eor | ands
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive MovOp | movn | movz | movk
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive BfmOp | sbfm | bfm | ubfm
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive CselOp | csel | csinc | csinv | csneg
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive WB | none | pre | post
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive LdExt | zero | sign32 | sign64
  deriving DecidableEq, Repr, Inhabited, Hashable
inductive AtOp | s1e1r | s1e1w | s1e0r | s1e0w | s1e1rp | s1e1wp | s1e1a
  deriving DecidableEq, Repr, Inhabited, Hashable

inductive Addr where
  | imm (n : Rg) (off : Int) (wb : WB)
  | reg (n m : Rg) (ext : Ext) (amt : Nat)
  deriving DecidableEq, Repr, Inhabited, Hashable

inductive CcOp where
  | imm (v : Nat)
  | reg (m : Rg)
  deriving DecidableEq, Repr, Inhabited, Hashable

inductive Insn where
  | addSubImm (sf sub setf : Bool) (d n : Rg) (imm : Nat)
  | addSubShift (sf sub setf : Bool) (d n m : Rg) (sh : Shift) (amt : Nat)
  | addSubExt (sf sub setf : Bool) (d n m : Rg) (ext : Ext) (amt : Nat)
  | logImm (sf : Bool) (op : LogOp) (d n : Rg) (imm : Nat)
  | logShift (sf : Bool) (op : LogOp) (inv : Bool) (d n m : Rg) (sh : Shift) (amt : Nat)
  | movWide (sf : Bool) (op : MovOp) (d : Rg) (imm16 hw : Nat)
  | bfm (sf : Bool) (op : BfmOp) (d n : Rg) (immr imms : Nat)
  | adr (page : Bool) (d : Rg) (off : Int)
  | shiftV (sf : Bool) (sh : Shift) (d n m : Rg)
  | madd (sf sub : Bool) (d n m a : Rg)
  | maddl (uns sub : Bool) (d n m a : Rg)
  | csel (sf : Bool) (op : CselOp) (d n m : Rg) (c : BitVec 4)
  | ccmp (sf cmn : Bool) (n : Rg) (y : CcOp) (nzcv : Nat) (c : BitVec 4)
  | ldst (load : Bool) (size : Nat) (ext : LdExt) (t : Rg) (a : Addr)
  | ldstPair (load : Bool) (size : Nat) (signed : Bool) (t1 t2 n : Rg) (off : Int) (wb : WB)
  | ldar (size : Nat) (t n : Rg)
  | stlr (size : Nat) (t n : Rg)
  | b (off : Int)
  | bl (off : Int)
  | bcond (c : BitVec 4) (off : Int)
  | cbz (sf nz : Bool) (t : Rg) (off : Int)
  | tbz (nz : Bool) (t : Rg) (bit : Nat) (off : Int)
  | ret (n : Rg)
  | br (n : Rg)
  | blr (n : Rg)
  | mrs (t : Rg) (r : Nat)
  | msr (r : Nat) (t : Rg)
  | msrImm (op1 crm op2 : Nat)
  | at (op : AtOp) (t : Rg)
  | tlbi (op1 crm op2 : Nat) (t : Rg)
  | sys (op1 crn crm op2 : Nat) (t : Rg)
  | isb
  | dsb (opt : Nat)
  | dmb (opt : Nat)
  | hint (n : Nat)
  | clrex
  | gexit
  deriving DecidableEq, Repr, Inhabited, Hashable

/-! ## System register encodings (`op0:op1:CRn:CRm:op2`) -/

def sysEnc (op0 op1 crn crm op2 : Nat) : Nat :=
  op0 * 2 ^ 14 + op1 * 2 ^ 11 + crn * 2 ^ 7 + crm * 2 ^ 3 + op2

def hcrEl2 := sysEnc 3 4 1 1 0
def vttbrEl2 := sysEnc 3 4 2 1 0
def vtcrEl2 := sysEnc 3 4 2 1 2
def pan := sysEnc 3 0 4 2 3
def parEl1 := sysEnc 3 0 7 4 0
def sprrPermEl0 := sysEnc 3 6 15 1 5
def vbarEl1 := sysEnc 3 0 12 0 0
def spsrGl1 := sysEnc 3 6 15 10 3
def aspsrGl1 := sysEnc 3 6 15 10 4
def esrGl1 := sysEnc 3 6 15 10 5
def elrGl1 := sysEnc 3 6 15 10 6
def farGl1 := sysEnc 3 6 15 10 7
def daif := sysEnc 3 3 4 2 1
def ttbr0El1 := sysEnc 3 0 2 0 0
def ttbr1El1 := sysEnc 3 0 2 0 1
def tcrEl1 := sysEnc 3 0 2 0 2

/-! ## Decoder -/

def fld (w : BitVec 32) (lo len : Nat) : Nat := (w.toNat >>> lo) % 2 ^ len
def bit (w : BitVec 32) (i : Nat) : Bool := w.toNat.testBit i
def sext (bits v : Nat) : Int := toIntN bits v

def decodeShift : Nat → Shift
  | 0 => .lsl | 1 => .lsr | 2 => .asr | _ => .ror

def decodeExt : Nat → Ext
  | 0 => .uxtb | 1 => .uxth | 2 => .uxtw | 3 => .uxtx
  | 4 => .sxtb | 5 => .sxth | 6 => .sxtw | _ => .sxtx

def decodeAt (op1 crm op2 : Nat) : Option AtOp :=
  match op1, crm, op2 with
  | 0, 8, 0 => some .s1e1r
  | 0, 8, 1 => some .s1e1w
  | 0, 8, 2 => some .s1e0r
  | 0, 8, 3 => some .s1e0w
  | 0, 9, 0 => some .s1e1rp
  | 0, 9, 1 => some .s1e1wp
  | 0, 9, 2 => some .s1e1a
  | _, _, _ => none

def decodeSystem (w : BitVec 32) : Option Insn :=
  let rt := fld w 0 5
  let op2 := fld w 5 3
  let crm := fld w 8 4
  let crn := fld w 12 4
  let op1 := fld w 16 3
  if w.toNat &&& 0xfffff01f == 0xd503201f then some (.hint (crm * 8 + op2))
  else if w.toNat &&& 0xfffff01f == 0xd503301f then
    match op2 with
    | 2 => some .clrex
    | 4 => some (.dsb crm)
    | 5 => some (.dmb crm)
    | 6 => if crm == 15 then some .isb else none
    | _ => none
  else if w.toNat &&& 0xfff8f01f == 0xd500401f then some (.msrImm op1 crm op2)
  else if w.toNat &&& 0xfff80000 == 0xd5080000 then
    if crn == 7 then
      match decodeAt op1 crm op2 with
      | some op => some (.at op (gpr rt))
      | none => some (.sys op1 crn crm op2 (gpr rt))
    else if crn == 8 then some (.tlbi op1 crm op2 (gpr rt))
    else some (.sys op1 crn crm op2 (gpr rt))
  else if w.toNat &&& 0xfff00000 == 0xd5100000 then
    some (.msr (sysEnc (2 + fld w 19 1) op1 crn crm op2) (gpr rt))
  else if w.toNat &&& 0xfff00000 == 0xd5300000 then
    some (.mrs (gpr rt) (sysEnc (2 + fld w 19 1) op1 crn crm op2))
  else none

def decodeBranch (w : BitVec 32) : Option Insn :=
  let rt := fld w 0 5
  if w.toNat &&& 0x7c000000 == 0x14000000 then
    let off := sext 26 (fld w 0 26) * 4
    some (if bit w 31 then .bl off else .b off)
  else if w.toNat &&& 0xff000010 == 0x54000000 then
    some (.bcond (BitVec.ofNat 4 (fld w 0 4)) (sext 19 (fld w 5 19) * 4))
  else if w.toNat &&& 0x7e000000 == 0x34000000 then
    some (.cbz (bit w 31) (bit w 24) (gpr rt) (sext 19 (fld w 5 19) * 4))
  else if w.toNat &&& 0x7e000000 == 0x36000000 then
    some (.tbz (bit w 24) (gpr rt) (fld w 31 1 * 32 + fld w 19 5) (sext 14 (fld w 5 14) * 4))
  else if w.toNat &&& 0xfffffc1f == 0xd65f0000 then some (.ret (gpr (fld w 5 5)))
  else if w.toNat &&& 0xfffffc1f == 0xd61f0000 then some (.br (gpr (fld w 5 5)))
  else if w.toNat &&& 0xfffffc1f == 0xd63f0000 then some (.blr (gpr (fld w 5 5)))
  else none

def decodeDPImm (w : BitVec 32) : Option Insn :=
  let sf := bit w 31
  let rd := fld w 0 5
  let rn := fld w 5 5
  if w.toNat &&& 0x1f000000 == 0x10000000 then
    let imm := sext 21 (fld w 5 19 * 4 + fld w 29 2)
    some (if sf then .adr true (gpr rd) (imm * 4096) else .adr false (gpr rd) imm)
  else if w.toNat &&& 0x1f800000 == 0x11000000 then
    let setf := bit w 29
    let imm := fld w 10 12 * (if bit w 22 then 4096 else 1)
    some (.addSubImm sf (bit w 30) setf (if setf then gpr rd else gprSp rd) (gprSp rn) imm)
  else if w.toNat &&& 0x1f800000 == 0x12000000 then
    if !sf && bit w 22 then none else
    let op := match fld w 29 2 with | 0 => LogOp.and | 1 => .orr | 2 => .eor | _ => .ands
    match decodeBitMasks (fld w 22 1) (fld w 10 6) (fld w 16 6) true (width sf) with
    | none => none
    | some (wmask, _) =>
      some (.logImm sf op (if op == .ands then gpr rd else gprSp rd) (gpr rn) wmask)
  else if w.toNat &&& 0x1f800000 == 0x12800000 then
    let hw := fld w 21 2
    if !sf && hw ≥ 2 then none else
    match fld w 29 2 with
    | 0 => some (.movWide sf .movn (gpr rd) (fld w 5 16) hw)
    | 2 => some (.movWide sf .movz (gpr rd) (fld w 5 16) hw)
    | 3 => some (.movWide sf .movk (gpr rd) (fld w 5 16) hw)
    | _ => none
  else if w.toNat &&& 0x1f800000 == 0x13000000 then
    let immr := fld w 16 6
    let imms := fld w 10 6
    if bit w 22 != sf then none
    else if !sf && (immr ≥ 32 || imms ≥ 32) then none else
    match fld w 29 2 with
    | 0 => some (.bfm sf .sbfm (gpr rd) (gpr rn) immr imms)
    | 1 => some (.bfm sf .bfm (gpr rd) (gpr rn) immr imms)
    | 2 => some (.bfm sf .ubfm (gpr rd) (gpr rn) immr imms)
    | _ => none
  else none

def decodeDPReg (w : BitVec 32) : Option Insn :=
  let sf := bit w 31
  let rd := fld w 0 5
  let rn := fld w 5 5
  let rm := fld w 16 5
  let imm6 := fld w 10 6
  if w.toNat &&& 0x1f000000 == 0x0a000000 then
    if !sf && imm6 ≥ 32 then none else
    let op := match fld w 29 2 with | 0 => LogOp.and | 1 => .orr | 2 => .eor | _ => .ands
    some (.logShift sf op (bit w 21) (gpr rd) (gpr rn) (gpr rm) (decodeShift (fld w 22 2)) imm6)
  else if w.toNat &&& 0x1f200000 == 0x0b000000 then
    if fld w 22 2 == 3 || (!sf && imm6 ≥ 32) then none else
    some (.addSubShift sf (bit w 30) (bit w 29) (gpr rd) (gpr rn) (gpr rm)
      (decodeShift (fld w 22 2)) imm6)
  else if w.toNat &&& 0x1f200000 == 0x0b200000 then
    let setf := bit w 29
    if fld w 22 2 != 0 || fld w 10 3 > 4 then none else
    some (.addSubExt sf (bit w 30) setf (if setf then gpr rd else gprSp rd) (gprSp rn) (gpr rm)
      (decodeExt (fld w 13 3)) (fld w 10 3))
  else if w.toNat &&& 0x3fe00410 == 0x3a400000 then
    let y := if bit w 11 then CcOp.imm rm else .reg (gpr rm)
    some (.ccmp sf (!bit w 30) (gpr rn) y (fld w 0 4) (BitVec.ofNat 4 (fld w 12 4)))
  else if w.toNat &&& 0x3fe00800 == 0x1a800000 then
    let op := match fld w 30 1, fld w 10 1 with
      | 0, 0 => CselOp.csel | 0, _ => .csinc | _, 0 => .csinv | _, _ => .csneg
    some (.csel sf op (gpr rd) (gpr rn) (gpr rm) (BitVec.ofNat 4 (fld w 12 4)))
  else if w.toNat &&& 0x7fe00000 == 0x1ac00000 then
    match fld w 10 6 with
    | 8 => some (.shiftV sf .lsl (gpr rd) (gpr rn) (gpr rm))
    | 9 => some (.shiftV sf .lsr (gpr rd) (gpr rn) (gpr rm))
    | 10 => some (.shiftV sf .asr (gpr rd) (gpr rn) (gpr rm))
    | 11 => some (.shiftV sf .ror (gpr rd) (gpr rn) (gpr rm))
    | _ => none
  else if w.toNat &&& 0x7f000000 == 0x1b000000 then
    let ra := fld w 10 5
    let sub := bit w 15
    match fld w 21 3 with
    | 0 => some (.madd sf sub (gpr rd) (gpr rn) (gpr rm) (gpr ra))
    | 1 => if sf then some (.maddl false sub (gpr rd) (gpr rn) (gpr rm) (gpr ra)) else none
    | 5 => if sf then some (.maddl true sub (gpr rd) (gpr rn) (gpr rm) (gpr ra)) else none
    | _ => none
  else none

def decodeLdSt (w : BitVec 32) : Option Insn :=
  let size := fld w 30 2
  let rt := fld w 0 5
  let rn := fld w 5 5
  let opc := fld w 22 2
  -- Integer single-register forms: opc 00 store, 01 load, 10/11 signed load.
  let single (a : Addr) : Option Insn :=
    match opc with
    | 0 => some (.ldst false (2 ^ size) .zero (gpr rt) a)
    | 1 => some (.ldst true (2 ^ size) .zero (gpr rt) a)
    | 2 => if size < 3 then some (.ldst true (2 ^ size) .sign64 (gpr rt) a) else none
    | _ => if size < 2 then some (.ldst true (2 ^ size) .sign32 (gpr rt) a) else none
  if bit w 26 then none
  else if w.toNat &&& 0x3b000000 == 0x39000000 then
    single (.imm (gprSp rn) (fld w 10 12 * 2 ^ size) .none)
  else if w.toNat &&& 0x3b200000 == 0x38000000 then
    let off := sext 9 (fld w 12 9)
    match fld w 10 2 with
    | 0 => single (.imm (gprSp rn) off .none)
    | 1 => single (.imm (gprSp rn) off .post)
    | 3 => single (.imm (gprSp rn) off .pre)
    | _ => none
  else if w.toNat &&& 0x3b200c00 == 0x38200800 then
    let opt := fld w 13 3
    if opt != 2 && opt != 3 && opt != 6 && opt != 7 then none else
    single (.reg (gprSp rn) (gpr (fld w 16 5)) (decodeExt opt) (if bit w 12 then size else 0))
  else if w.toNat &&& 0x3a000000 == 0x28000000 then
    let opc2 := fld w 30 2
    let sz : Nat := if opc2 == 2 then 8 else 4
    let off := sext 7 (fld w 15 7) * (sz : Int)
    let load := bit w 22
    if opc2 == 3 || (opc2 == 1 && !load) then none else
    let wb := match fld w 23 2 with | 1 => WB.post | 3 => .pre | _ => .none
    some (.ldstPair load sz (opc2 == 1) (gpr rt) (gpr (fld w 10 5)) (gprSp rn) off wb)
  else if w.toNat &&& 0x3ffffc00 == 0x08dffc00 then some (.ldar (2 ^ size) (gpr rt) (gprSp rn))
  else if w.toNat &&& 0x3ffffc00 == 0x089ffc00 then some (.stlr (2 ^ size) (gpr rt) (gprSp rn))
  else none

/-- GEXIT, `.long 0x00201400` in gl2_ftpm_entry.S. -/
def gexitWord : BitVec 32 := 0x00201400

def decode (w : BitVec 32) : Option Insn :=
  if w = gexitWord then some .gexit else
  match fld w 25 4 with
  | 8 | 9 => decodeDPImm w
  | 10 | 11 => (decodeBranch w).orElse fun _ => decodeSystem w
  | 5 | 13 => decodeDPReg w
  | 4 | 6 | 12 | 14 => decodeLdSt w
  | _ => none

/-! ## Operand roles -/

def Addr.srcs : Addr → List Rg
  | .imm n _ _ => [n]
  | .reg n m _ _ => [n, m]

def Addr.wbDst : Addr → List Rg
  | .imm n _ .pre | .imm n _ .post => [n]
  | _ => []

def srcs : Insn → List Rg
  | .addSubImm _ _ _ _ n _ => [n]
  | .addSubShift _ _ _ _ n m _ _ => [n, m]
  | .addSubExt _ _ _ _ n m _ _ => [n, m]
  | .logImm _ _ _ n _ => [n]
  | .logShift _ _ _ _ n m _ _ => [n, m]
  | .movWide _ .movk d _ _ => [d]
  | .movWide _ _ _ _ _ => []
  | .bfm _ .bfm d n _ _ => [n, d]
  | .bfm _ _ _ n _ _ => [n]
  | .adr .. => []
  | .shiftV _ _ _ n m => [n, m]
  | .madd _ _ _ n m a => [n, m, a]
  | .maddl _ _ _ n m a => [n, m, a]
  | .csel _ _ _ n m _ => [n, m]
  | .ccmp _ _ n (.reg m) _ _ => [n, m]
  | .ccmp _ _ n (.imm _) _ _ => [n]
  | .ldst true _ _ _ a => a.srcs
  | .ldst false _ _ t a => t :: a.srcs
  | .ldstPair true _ _ _ _ n _ _ => [n]
  | .ldstPair false _ _ t1 t2 n _ _ => [t1, t2, n]
  | .ldar _ _ n => [n]
  | .stlr _ t n => [t, n]
  | .cbz _ _ t _ => [t]
  | .tbz _ t _ _ => [t]
  | .ret n | .br n | .blr n => [n]
  | .msr _ t => [t]
  | .at _ t | .tlbi _ _ _ t | .sys _ _ _ _ t => [t]
  | _ => []

def dsts : Insn → List Rg
  | .addSubImm _ _ _ d _ _ | .addSubShift _ _ _ d _ _ _ _ | .addSubExt _ _ _ d _ _ _ _ => [d]
  | .logImm _ _ d _ _ | .logShift _ _ _ d _ _ _ _ | .movWide _ _ d _ _ => [d]
  | .bfm _ _ d _ _ _ | .adr _ d _ | .shiftV _ _ d _ _ => [d]
  | .madd _ _ d _ _ _ | .maddl _ _ d _ _ _ | .csel _ _ d _ _ _ => [d]
  | .ldst true _ _ t a => t :: a.wbDst
  | .ldst false _ _ _ a => a.wbDst
  | .ldstPair true _ _ t1 t2 n _ wb => if wb == .none then [t1, t2] else [t1, t2, n]
  | .ldstPair false _ _ _ _ n _ wb => if wb == .none then [] else [n]
  | .ldar _ t _ => [t]
  | .bl _ | .blr _ => [.x 30]
  | .mrs t _ => [t]
  | _ => []

def setsFlags : Insn → Bool
  | .addSubImm _ _ s .. | .addSubShift _ _ s .. | .addSubExt _ _ s .. => s
  | .logImm _ .ands .. | .logShift _ .ands .. => true
  | .ccmp .. => true
  | _ => false

/-- Pure data processing: reads only `srcs`, the flags and the PC. -/
def isPure : Insn → Bool
  | .addSubImm .. | .addSubShift .. | .addSubExt .. | .logImm .. | .logShift ..
  | .movWide .. | .bfm .. | .adr .. | .shiftV .. | .madd .. | .maddl ..
  | .csel .. | .ccmp .. => true
  | _ => false

def isBranch : Insn → Bool
  | .b _ | .bl _ | .bcond .. | .cbz .. | .tbz .. | .ret _ | .br _ | .blr _ => true
  | _ => false

def isStore : Insn → Bool
  | .ldst false .. | .ldstPair false .. | .stlr .. => true
  | _ => false

def isAt : Insn → Bool
  | .at .. => true
  | _ => false

def isIsb : Insn → Bool
  | .isb => true
  | _ => false

/-- DAIFSet and DAIFClr write PSTATE.DAIF, visible through the DAIF register. -/
def isDaifImm (op1 op2 : Nat) : Bool := op1 == 3 && (op2 == 6 || op2 == 7)

/-- MSR PAN, #imm writes PSTATE.PAN (bit 22 of the PAN system register). -/
def isPanImm (op1 op2 : Nat) : Bool := op1 == 0 && op2 == 4

def sysDst : Insn → Option Nat
  | .msr r _ => some r
  | .at .. => some parEl1
  | .msrImm op1 _ op2 =>
    if isDaifImm op1 op2 then some daif
    else if isPanImm op1 op2 then some pan
    else none
  | _ => none

/-- Writes that need a context synchronization event before they are
    guaranteed visible to later instructions. PSTATE writes are self-synchronizing. -/
def dirtyAdd : Insn → Option Nat
  | .msr r _ => some r
  | .at .. => some parEl1
  | _ => none

/-! ## Execution of one instruction -/

structure Inp where
  rd : Rg → W
  flags : NZCV
  pc : W
  sys : Nat → W
  mem : W → BitVec 8
  mapped : W → Bool
  par : W

structure Out where
  vals : List W := []
  flags : Option NZCV := none
  sysVal : W := 0
  stores : List (W × Nat × W) := []
  pc : W := 0

def shiftN (M x : Nat) : Shift → Nat → Nat
  | .lsl, a => trunc M (trunc M x <<< a)
  | .lsr, a => trunc M x >>> a
  | .asr, a => ofIntN M (toIntN M x >>> a)
  | .ror, a => rorN M x a

def extendN (M x : Nat) (e : Ext) (amt : Nat) : Nat :=
  let v := match e with
    | .uxtb => trunc 8 x | .uxth => trunc 16 x | .uxtw => trunc 32 x | .uxtx => trunc 64 x
    | .sxtb => sextN 8 M x | .sxth => sextN 16 M x | .sxtw => sextN 32 M x | .sxtx => sextN 64 M x
  trunc M (v <<< amt)

def addSub (M x y : Nat) (sub : Bool) : Nat × NZCV :=
  if sub then addWithCarry M x (notN M y) true else addWithCarry M x y false

def logFlags (M r : Nat) : NZCV := ⟨r.testBit (M - 1), r == 0, false, false⟩

def logOp (M x y : Nat) : LogOp → Nat
  | .and | .ands => trunc M x &&& trunc M y
  | .orr => trunc M x ||| trunc M y
  | .eor => trunc M x ^^^ trunc M y

def bfmN (M : Nat) (op : BfmOp) (dst src immr imms : Nat) : Option Nat :=
  match decodeBitMasks (if M == 64 then 1 else 0) imms immr false M with
  | none => none
  | some (wmask, tmask) =>
    let rot := rorN M src immr
    match op with
    | .ubfm => some (rot &&& wmask &&& tmask)
    | .sbfm =>
      let top := if (trunc M src).testBit imms then ones M else 0
      some ((top &&& notN M tmask) ||| (rot &&& wmask &&& tmask))
    | .bfm =>
      let bot := (trunc M dst &&& notN M wmask) ||| (rot &&& wmask)
      some ((trunc M dst &&& notN M tmask) ||| (bot &&& tmask))

def execPure (i : Insn) (rd : Rg → W) (fl : NZCV) (pc : W) : Option (List W × Option NZCV) :=
  let r := fun g => (rd g).toNat
  match i with
  | .addSubImm sf sub _ _ n imm =>
    let (v, f) := addSub (width sf) (r n) imm sub
    some ([toW v], some f)
  | .addSubShift sf sub _ _ n m sh amt =>
    let M := width sf
    let (v, f) := addSub M (r n) (shiftN M (r m) sh amt) sub
    some ([toW v], some f)
  | .addSubExt sf sub _ _ n m e amt =>
    let M := width sf
    let (v, f) := addSub M (r n) (extendN M (r m) e amt) sub
    some ([toW v], some f)
  | .logImm sf op _ n imm =>
    let M := width sf
    let v := logOp M (r n) imm op
    some ([toW v], some (logFlags M v))
  | .logShift sf op inv _ n m sh amt =>
    let M := width sf
    let y := shiftN M (r m) sh amt
    let v := logOp M (r n) (if inv then notN M y else y) op
    some ([toW v], some (logFlags M v))
  | .movWide sf op d imm16 hw =>
    let M := width sf
    let sh := imm16 <<< (16 * hw)
    match op with
    | .movz => some ([toW (trunc M sh)], none)
    | .movn => some ([toW (notN M sh)], none)
    | .movk => some ([toW (trunc M ((r d &&& notN 64 (0xffff <<< (16 * hw))) ||| sh))], none)
  | .bfm sf op d n immr imms =>
    (bfmN (width sf) op (r d) (r n) immr imms).map fun v => ([toW v], none)
  | .adr page _ off =>
    let base := if page then pc &&& ~~~0xfff else pc
    some ([base + BitVec.ofInt 64 off], none)
  | .shiftV sf sh _ n m =>
    let M := width sf
    some ([toW (shiftN M (r n) sh (r m % M))], none)
  | .madd sf sub _ n m a =>
    let M := width sf
    let p := trunc M (r n) * trunc M (r m)
    some ([toW (ofIntN M (if sub then (r a : Int) - p else (r a : Int) + p))], none)
  | .maddl uns sub _ n m a =>
    let ext := fun v => if uns then (trunc 32 v : Int) else toIntN 32 v
    let p := ext (r n) * ext (r m)
    some ([toW (ofIntN 64 (if sub then (r a : Int) - p else (r a : Int) + p))], none)
  | .csel sf op _ n m c =>
    let M := width sf
    let v := if condHolds c fl then trunc M (r n) else
      match op with
      | .csel => trunc M (r m)
      | .csinc => trunc M (r m + 1)
      | .csinv => notN M (r m)
      | .csneg => ofIntN M (-(toIntN M (r m)))
    some ([toW v], none)
  | .ccmp sf cmn n y nzcv c =>
    let M := width sf
    let yv := match y with | .imm v => v | .reg m => r m
    let f := if condHolds c fl then (addSub M (r n) yv (!cmn)).2 else NZCV.ofBits nzcv
    some ([], some f)
  | _ => none

/-- Little-endian load of `n` bytes, zero-extended. -/
def readN (mem : W → BitVec 8) (a : W) : Nat → Nat
  | 0 => 0
  | n + 1 => (mem a).toNat ||| (readN mem (a + 1) n <<< 8)

def allMapped (mapped : W → Bool) (a : W) (n : Nat) : Bool :=
  (List.range n).all fun k => mapped (a + toW k)

def writeN (mem : W → BitVec 8) (a : W) (n v : Nat) : W → BitVec 8 :=
  fun x => if (x - a).toNat < n then BitVec.ofNat 8 (v >>> (8 * (x - a).toNat)) else mem x

def applyStores (mem : W → BitVec 8) (st : List (W × Nat × W)) : W → BitVec 8 :=
  st.foldl (fun m e => writeN m e.1 e.2.1 e.2.2.toNat) mem

def extendLoad (n : Nat) (e : LdExt) (v : Nat) : Nat :=
  match e with
  | .zero => v
  | .sign32 => sextN (8 * n) 32 v
  | .sign64 => sextN (8 * n) 64 v

/-- Effective address and write-back value. -/
def addrOf (rd : Rg → W) (n : Nat) : Addr → W × W
  | .imm b off wb =>
    let base := rd b
    let ea := base + BitVec.ofInt 64 off
    match wb with
    | .post => (base, ea)
    | _ => (ea, ea)
  | .reg b m e amt =>
    let ea := rd b + toW (extendN 64 (rd m).toNat e amt)
    let _ := n
    (ea, ea)

def branchTo (pc : W) (off : Int) : W := pc + BitVec.ofInt 64 off

def execImpure (i : Insn) (inp : Inp) : Option Out :=
  let r := fun g => (inp.rd g).toNat
  match i with
  | .ldst true n e _ a =>
    let (ea, wbv) := addrOf inp.rd n a
    if !allMapped inp.mapped ea n then none else
    let v := toW (extendLoad n e (readN inp.mem ea n))
    some { vals := v :: (a.wbDst.map fun _ => wbv) }
  | .ldst false n _ t a =>
    let (ea, wbv) := addrOf inp.rd n a
    if !allMapped inp.mapped ea n then none else
    some { vals := a.wbDst.map (fun _ => wbv), stores := [(ea, n, toW (trunc (8 * n) (r t)))] }
  | .ldstPair true n sg _ _ b off wb =>
    let base := inp.rd b
    let ea := if wb == .post then base else base + BitVec.ofInt 64 off
    let wbv := base + BitVec.ofInt 64 off
    if !allMapped inp.mapped ea (2 * n) then none else
    let e := if sg then LdExt.sign64 else .zero
    let v1 := toW (extendLoad n e (readN inp.mem ea n))
    let v2 := toW (extendLoad n e (readN inp.mem (ea + toW n) n))
    some { vals := if wb == .none then [v1, v2] else [v1, v2, wbv] }
  | .ldstPair false n _ t1 t2 b off wb =>
    let base := inp.rd b
    let ea := if wb == .post then base else base + BitVec.ofInt 64 off
    let wbv := base + BitVec.ofInt 64 off
    if !allMapped inp.mapped ea (2 * n) then none else
    some { vals := if wb == .none then [] else [wbv],
           stores := [(ea, n, toW (trunc (8 * n) (r t1))),
                      (ea + toW n, n, toW (trunc (8 * n) (r t2)))] }
  | .ldar n _ b =>
    let ea := inp.rd b
    if !allMapped inp.mapped ea n then none else
    some { vals := [toW (readN inp.mem ea n)] }
  | .stlr n t b =>
    let ea := inp.rd b
    if !allMapped inp.mapped ea n then none else
    some { stores := [(ea, n, toW (trunc (8 * n) (r t)))] }
  | .b off => some { pc := branchTo inp.pc off }
  | .bl off => some { vals := [inp.pc + 4], pc := branchTo inp.pc off }
  | .bcond c off =>
    some { pc := if condHolds c inp.flags then branchTo inp.pc off else inp.pc + 4 }
  | .cbz sf nz t off =>
    let zero := trunc (width sf) (r t) == 0
    some { pc := if zero != nz then branchTo inp.pc off else inp.pc + 4 }
  | .tbz nz t b off =>
    some { pc := if (r t).testBit b == nz then branchTo inp.pc off else inp.pc + 4 }
  | .ret n | .br n => some { pc := inp.rd n }
  | .blr n => some { vals := [inp.pc + 4], pc := inp.rd n }
  | .mrs _ s => some { vals := [inp.sys s] }
  | .msr _ t => some { sysVal := inp.rd t }
  | .msrImm op1 crm op2 =>
    if op1 == 3 && op2 == 6 then some { sysVal := inp.sys daif ||| toW (crm <<< 6) }
    else if op1 == 3 && op2 == 7 then some { sysVal := inp.sys daif &&& ~~~toW (crm <<< 6) }
    else if op1 == 0 && op2 == 4 then some { sysVal := toW ((crm &&& 1) <<< 22) }
    else none
  | .at _ _ => some { sysVal := inp.par }
  | .tlbi .. | .isb | .dsb _ | .dmb _ | .clrex => some {}
  | .hint n => if n == 0 || n == 2 then some {} else none
  | _ => none

def exec (i : Insn) (inp : Inp) : Option Out :=
  if isPure i then (execPure i inp.rd inp.flags inp.pc).map fun p => { vals := p.1, flags := p.2 }
  else execImpure i inp

/-! ## Machine state and steps -/

structure AtRec where
  op : AtOp
  va : W
  hcr : W
  vttbr : W
  vtcr : W
  pan : W
  deriving DecidableEq, Repr

structure State where
  xs : Fin 31 → W
  sp : W
  pc : W
  flags : NZCV
  sys : Nat → W
  mem : W → BitVec 8
  mapped : W → Bool
  dirty : List Nat
  oracle : Nat → W
  atCount : Nat
  atLog : List AtRec

def State.read (s : State) : Rg → W
  | .x i => s.xs i
  | .sp => s.sp
  | .zr => 0

def State.write (s : State) : Rg → W → State
  | .x i, v => { s with xs := upd s.xs i v }
  | .sp, v => { s with sp := v }
  | .zr, _ => s

def State.writeAll (s : State) (l : List (Rg × W)) : State :=
  l.foldl (fun s p => s.write p.1 p.2) s

def restrict (s : State) (l : List Rg) : Rg → W :=
  fun g => if g ∈ l then s.read g else 0

def State.input (s : State) (i : Insn) : Inp :=
  { rd := restrict s (srcs i), flags := s.flags, pc := s.pc, sys := s.sys, mem := s.mem,
    mapped := s.mapped, par := s.oracle s.atCount }

def atRecOf (s : State) (i : Insn) : List AtRec :=
  match i with
  | .at op t => [⟨op, restrict s (srcs i) t, s.sys hcrEl2, s.sys vttbrEl2, s.sys vtcrEl2, s.sys pan⟩]
  | _ => []

def State.apply (s : State) (i : Insn) (o : Out) : State :=
  let s1 := s.writeAll ((dsts i).zip o.vals)
  { s1 with
    flags := if setsFlags i then o.flags.getD s.flags else s.flags
    sys := match sysDst i with
      | some r => upd s.sys r o.sysVal
      | none => s.sys
    mem := if isStore i then applyStores s.mem o.stores else s.mem
    pc := if isBranch i then o.pc else s.pc + 4
    dirty := if isIsb i then [] else
      match dirtyAdd i with
      | some r => r :: s.dirty
      | none => s.dirty
    atCount := if isAt i then s.atCount + 1 else s.atCount
    atLog := s.atLog ++ atRecOf s i }

def stepI (i : Insn) (s : State) : Option State :=
  match exec i (s.input i) with
  | none => none
  | some o => if o.vals.length = (dsts i).length then some (s.apply i o) else none

abbrev Prog := W → Option Insn

def step (p : Prog) (s : State) : Option State :=
  match p s.pc with
  | none => none
  | some i => stepI i s

/-- Run until the PC reaches `stop`, a GEXIT, or the fuel runs out. -/
inductive Halt where
  | returned (s : State)
  | gexit (s : State)
  | fault (pc : W) (insn : Option Insn)
  | fuel

def run (p : Prog) (stop : W) : Nat → State → Halt
  | 0, _ => .fuel
  | fuel + 1, s =>
    if s.pc = stop then .returned s else
    match p s.pc with
    | some .gexit => .gexit s
    | i =>
      match step p s with
      | some s' => run p stop fuel s'
      | none => .fault s.pc i

/-! ## Images -/

def word (img : ByteArray) (i : Nat) : BitVec 32 :=
  BitVec.ofNat 32 (img[i]!.toNat ||| (img[i+1]!.toNat <<< 8) ||| (img[i+2]!.toNat <<< 16) |||
    (img[i+3]!.toNat <<< 24))

/-- The flat image is linked at address zero (gl2_ftpm.ld). -/
def progOf (img : ByteArray) : Prog := fun pc =>
  if pc.toNat % 4 == 0 && pc.toNat + 4 ≤ img.size then decode (word img pc.toNat) else none

/-! ## Decoder facts -/

theorem decode_gexit : decode 0x00201400 = some .gexit := by decide

/-- Encodings emitted for the AT_EXEC sequence (gl2_pt_do_at_exec). -/
theorem decode_sysregs :
    decode 0xd51c1108 = some (.msr hcrEl2 (xr 8)) ∧
    decode 0xd53c110b = some (.mrs (xr 11) hcrEl2) ∧
    decode 0xd51c2101 = some (.msr vttbrEl2 (xr 1)) ∧
    decode 0xd51c2148 = some (.msr vtcrEl2 (xr 8)) ∧
    decode 0xd5184268 = some (.msr pan (xr 8)) ∧
    decode 0xd538426c = some (.mrs (xr 12) pan) ∧
    decode 0xd5387408 = some (.mrs (xr 8) parEl1) ∧
    decode 0xd51ef1a2 = some (.msr sprrPermEl0 (xr 2)) ∧
    decode 0xd518c00a = some (.msr vbarEl1 (xr 10)) ∧
    decode 0xd51efaca = some (.msr elrGl1 (xr 10)) ∧
    decode 0xd51efa6b = some (.msr spsrGl1 (xr 11)) ∧
    decode 0xd51efa8c = some (.msr aspsrGl1 (xr 12)) := by
  decide

theorem decode_at :
    decode 0xd5087808 = some (.at .s1e1r (xr 8)) ∧
    decode 0xd5087828 = some (.at .s1e1w (xr 8)) ∧
    decode 0xd5087848 = some (.at .s1e0r (xr 8)) ∧
    decode 0xd5087868 = some (.at .s1e0w (xr 8)) ∧
    decode 0xd5087908 = some (.at .s1e1rp (xr 8)) ∧
    decode 0xd5087928 = some (.at .s1e1wp (xr 8)) ∧
    decode 0xd5087948 = some (.at .s1e1a (xr 8)) := by
  decide

theorem decode_barriers :
    decode 0xd5033fdf = some .isb ∧
    decode 0xd5034fdf = some (.msrImm 3 15 6) ∧
    decode 0xd50c871f = some (.tlbi 4 7 0 .zr) ∧
    decode 0xd503379f = some (.dsb 7) := by
  decide

/-- The SET_USER_PERM sequence: LDAR, LDARB, CCMP, UMADDL and the mask AND. -/
theorem decode_gate :
    decode 0x88dffd29 = some (.ldar 4 (xr 9) (xr 9)) ∧
    decode 0x08dffd29 = some (.ldar 1 (xr 9) (xr 9)) ∧
    decode 0x7a5f1822 = some (.ccmp false false (xr 1) (.imm 31) 2 1) ∧
    decode 0x9ba92029 = some (.maddl true false (xr 9) (xr 1) (xr 9) (xr 8)) ∧
    decode 0x121e7929 = some (.logImm false .and (xr 9) (xr 9) 0xfffffffd) := by
  decide

/-! ## DecodeBitMasks and condition facts -/

/-- Logical immediates in the stubs decode to the masks llvm-objdump prints. -/
theorem bitmasks_examples :
    decode 0x121e7929 = some (.logImm false .and (xr 9) (xr 9) 0xfffffffd) ∧
    decode 0x9278f9ef = some (.logImm true .and (xr 15) (xr 15) 0xffffffffffffff7f) ∧
    decode 0x9274cdad = some (.logImm true .and (xr 13) (xr 13) 0xfffffffffffff000) ∧
    decode 0xf26f053f = some (.logImm true .ands .zr (xr 9) 0x60000) ∧
    decode 0x927f4c48 = some (.logImm true .and (xr 8) (xr 2) 0x1ffffe) ∧
    decode 0xf274d51f = some (.logImm true .ands .zr (xr 8) 0xfffffffffffff003) ∧
    decode 0xfa491100 = some (.ccmp true false (xr 8) (.reg (xr 9)) 0 1) := by
  decide

private def allMasks : List (Nat × Nat × Nat) :=
  (List.range 2).flatMap fun n => (List.range 64).flatMap fun r =>
    (List.range 64).map fun s => (n, r, s)

/-- No logical immediate decodes to all zeros or all ones of its width,
    and every immediate fits the register width. -/
theorem logical_imm_nontrivial :
    allMasks.all (fun (n, r, s) =>
      match decodeBitMasks n s r true 64 with
      | some (w, _) => w != 0 && w != ones 64 && w < 2 ^ 64
      | none => true) ∧
    allMasks.all (fun (n, r, s) =>
      match decodeBitMasks n s r true 32 with
      | some (w, _) => w != 0 && w != ones 32 && w < 2 ^ 32
      | none => true) := by
  decide +kernel

theorem condHolds_dual (c : BitVec 4) (f : NZCV) (h : c.toNat < 14) :
    condHolds (c ^^^ 1) f = !condHolds c f := by
  obtain ⟨n, z, cc, v⟩ := f
  revert c
  decide +revert

theorem condHolds_always (f : NZCV) : condHolds 14 f = true ∧ condHolds 15 f = true := by
  obtain ⟨n, z, c, v⟩ := f
  revert n z c v
  decide

/-- Unsigned comparisons through SUBS: carry is "no borrow" and Z is equality. -/
theorem sub_flags (M x y : Nat) (hx : x < 2 ^ M) (hy : y < 2 ^ M) :
    (addSub M x y true).2.c = decide (y ≤ x) ∧ (addSub M x y true).2.z = decide (x = y) := by
  have hp : 0 < 2 ^ M := Nat.two_pow_pos M
  have hn : notN M y = 2 ^ M - 1 - y := by
    unfold notN ones trunc
    rw [Nat.mod_eq_of_lt hy]
  simp only [addSub, addWithCarry, ↓reduceIte, hn, trunc]
  rw [Nat.mod_eq_of_lt hx, Nat.mod_eq_of_lt (by omega : 2 ^ M - 1 - y < 2 ^ M)]
  generalize hP : 2 ^ M = P at *
  by_cases hle : y ≤ x
  · have e : x + (P - 1 - y) + 1 = (x - y) + P := by omega
    rw [e, Nat.add_mod_right, Nat.mod_eq_of_lt (by omega : x - y < P)]
    constructor <;> rw [Bool.eq_iff_iff] <;>
      simp only [bne_iff_ne, beq_iff_eq, decide_eq_true_eq, ne_eq] <;>
      constructor <;> intro h <;> omega
  · have e : x + (P - 1 - y) + 1 < P := by omega
    rw [Nat.mod_eq_of_lt e]
    constructor <;> rw [Bool.eq_iff_iff] <;>
      simp only [bne_iff_ne, beq_iff_eq, decide_eq_true_eq, ne_eq, not_true_eq_false, false_iff] <;>
      (try constructor) <;> (try intro h) <;> omega

/-! ## Step facts -/

theorem step_deterministic {p : Prog} {s a b : State}
    (ha : step p s = some a) (hb : step p s = some b) : a = b :=
  Option.some.inj (ha.symm.trans hb)

theorem read_write (s : State) (g h : Rg) (v : W) :
    (s.write g v).read h = if h = g ∧ g ≠ .zr then v else s.read h := by
  cases g <;> cases h <;> simp [State.write, State.read, upd]

theorem read_writeAll (s : State) (l : List (Rg × W)) (h : Rg) (hn : h ∉ l.map Prod.fst) :
    (s.writeAll l).read h = s.read h := by
  induction l generalizing s with
  | nil => rfl
  | cons p ps ih =>
    simp only [List.map_cons, List.mem_cons, not_or] at hn
    simp only [State.writeAll, List.foldl_cons] at ih ⊢
    rw [ih _ hn.2, read_write]
    simp [hn.1]

theorem writeAll_other (s : State) (l : List (Rg × W)) :
    (s.writeAll l).pc = s.pc ∧ (s.writeAll l).sys = s.sys ∧ (s.writeAll l).mem = s.mem ∧
    (s.writeAll l).flags = s.flags ∧ (s.writeAll l).dirty = s.dirty ∧
    (s.writeAll l).atCount = s.atCount ∧ (s.writeAll l).mapped = s.mapped ∧
    (s.writeAll l).oracle = s.oracle := by
  induction l generalizing s with
  | nil => simp [State.writeAll]
  | cons p ps ih =>
    simp only [State.writeAll, List.foldl_cons] at ih ⊢
    obtain ⟨g, v⟩ := p
    have := ih (s.write g v)
    cases g <;> simpa [State.write] using this

theorem stepI_some {i : Insn} {s s' : State} (h : stepI i s = some s') :
    ∃ o, exec i (s.input i) = some o ∧ o.vals.length = (dsts i).length ∧ s' = s.apply i o := by
  unfold stepI at h
  split at h
  · cases h
  · rename_i o ho
    split at h
    · exact ⟨o, ho, by assumption, (Option.some.inj h).symm⟩
    · cases h

/-- Registers outside `dsts` are preserved. -/
theorem stepI_frame_reg {i : Insn} {s s' : State} (h : stepI i s = some s') (g : Rg)
    (hg : g ∉ dsts i) : s'.read g = s.read g := by
  obtain ⟨o, _, _, rfl⟩ := stepI_some h
  have : g ∉ ((dsts i).zip o.vals).map Prod.fst := by
    intro hm
    obtain ⟨⟨a, b⟩, hab, he⟩ := List.mem_map.mp hm
    exact hg (he ▸ (List.of_mem_zip hab).1)
  have e := read_writeAll s ((dsts i).zip o.vals) g this
  cases g <;> simp_all [State.apply, State.read]

theorem stepI_fields {i : Insn} {s s' : State} (h : stepI i s = some s') :
    ∃ o, exec i (s.input i) = some o ∧
    s'.pc = (if isBranch i then o.pc else s.pc + 4) ∧
    s'.flags = (if setsFlags i then o.flags.getD s.flags else s.flags) ∧
    s'.sys = (match sysDst i with | some r => upd s.sys r o.sysVal | none => s.sys) ∧
    s'.mem = (if isStore i then applyStores s.mem o.stores else s.mem) ∧
    s'.dirty = (if isIsb i then [] else
      match dirtyAdd i with | some r => r :: s.dirty | none => s.dirty) ∧
    s'.atCount = (if isAt i then s.atCount + 1 else s.atCount) ∧
    s'.mapped = s.mapped ∧ s'.oracle = s.oracle := by
  obtain ⟨o, ho, _, rfl⟩ := stepI_some h
  exact ⟨o, ho, rfl, rfl, rfl, rfl, rfl, rfl, (writeAll_other _ _).2.2.2.2.2.2.1,
    (writeAll_other _ _).2.2.2.2.2.2.2⟩

theorem stepI_pc {i : Insn} {s s' : State} (h : stepI i s = some s') (hb : isBranch i = false) :
    s'.pc = s.pc + 4 := by
  obtain ⟨_, _, hp, _⟩ := stepI_fields h
  simpa [hb] using hp

theorem stepI_isb {s s' : State} (h : stepI .isb s = some s') : s'.dirty = [] := by
  obtain ⟨_, _, _, _, _, _, hd, _⟩ := stepI_fields h
  simpa [isIsb] using hd

theorem stepI_msr {r : Nat} {t : Rg} {s s' : State} (h : stepI (.msr r t) s = some s') :
    s'.sys r = s.read t ∧ s'.dirty = r :: s.dirty := by
  obtain ⟨o, ho, _, _, hs, _, hd, _⟩ := stepI_fields h
  simp [exec, isPure, execImpure, State.input] at ho
  subst ho
  simp [sysDst, hs, dirtyAdd, isIsb, hd, restrict, srcs, upd]

/-- Pure instructions see only their source registers, the flags and the PC. -/
theorem exec_pure (i : Insn) (hp : isPure i = true) (a b : Inp)
    (hr : ∀ g ∈ srcs i, a.rd g = b.rd g) (hf : a.flags = b.flags) (hpc : a.pc = b.pc)
    (ha : ∀ g, g ∉ srcs i → a.rd g = 0) (hb : ∀ g, g ∉ srcs i → b.rd g = 0) :
    exec i a = exec i b := by
  have : a.rd = b.rd := by
    funext g
    by_cases hg : g ∈ srcs i
    · exact hr g hg
    · rw [ha g hg, hb g hg]
  simp [exec, hp, this, hf, hpc]

theorem input_rd_outside (s : State) (i : Insn) (g : Rg) (hg : g ∉ srcs i) :
    (s.input i).rd g = 0 := by
  simp [State.input, restrict, hg]

end Sprr.AArch64
