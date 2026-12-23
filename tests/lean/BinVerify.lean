-- SPDX-License-Identifier: GPL-2.0-only
import AArch64
import Registers
import HCR
import Barriers
import VTCR
import TCR

/-!
Checks of the linked monitor image (`build/gl2_ptmon_blob.bin`) against the
AArch64 semantics in `AArch64.lean`, at the symbol offsets reported by
llvm-nm. Nothing here depends on the compiler's register allocation or
instruction order.

* A symbolic all-paths explorer runs the decoded machine code of a function or
  stub from an abstract state and checks the requested properties at every `MSR`
  and terminal instruction (`RET`, `GEXIT`, `BL`, halt loop). On every path it
  rejects an `AT` before an `ISB` has synchronized every earlier `MSR` and `AT`,
  a read of PAR_EL1 before an `ISB` that follows the last `AT`, and a `GEXIT`
  with an unsynchronized system register write. The section *Soundness* lists
  which parts of the explorer are proved against the concrete semantics and
  which are not.
* Concrete execution of the same bytes checks the pure gate functions against
  specifications written from the C source and the architecture.

Limits. The image is checked at link address zero, as gl2_ftpm.ld places it.
Calls end a path: the entry stub is checked in segments around the call to
`gl2_ftpm_dispatch` and `gl2_ftpm_abort_cleanup`, and the AAPCS64 contract
(callee-saved registers, SP and the caller's frame preserved) is assumed between
them. Memory is a flat byte map: no translation, no other observers, no
exceptions. The hardware result of `AT` is an arbitrary oracle value.
-/
namespace Sprr.BinVerify
open Sprr.AArch64

/-! ## Symbolic values -/

/-- `reg`, `sys`, `load` and `flags0` denote the initial state of a path;
    `par k` is the PAR_EL1 result of the `k`-th `AT` after it. `app` is the
    `k`-th result of a pure instruction applied to the values of its source
    registers (in `srcs` order) and flags; `appF` is its NZCV output. -/
inductive Sym where
  | reg (g : Rg)
  | sys (r : Nat)
  | const (v : W)
  | par (k : Nat)
  | load (n : Nat) (a : Sym)
  | flags0
  | app (i : Insn) (pc : W) (a b c f : Sym) (k : Nat)
  | appF (i : Insn) (pc : W) (a b c f : Sym)
  deriving DecidableEq, Repr, Inhabited

def c0 : Sym := .const 0

def encF (f : NZCV) : W :=
  toW ((if f.n then 8 else 0) + (if f.z then 4 else 0) + (if f.c then 2 else 0) +
    (if f.v then 1 else 0))
def decF (w : W) : NZCV := NZCV.ofBits w.toNat

structure Env where
  regs : Rg → W
  sys : Nat → W
  mem : W → BitVec 8
  flags : NZCV
  oracle : Nat → W
  at0 : Nat

def envOf (s : State) : Env := ⟨s.read, s.sys, s.mem, s.flags, s.oracle, s.atCount⟩

/-- Register file seen by a pure instruction whose sources hold `vs`. -/
def lookup : List Rg → List W → Rg → W
  | [], _, _ => 0
  | r :: rs, vs, g => if r = g then vs.headD 0 else lookup rs vs.tail g

def Sym.eval (e : Env) : Sym → W
  | .reg g => e.regs g
  | .sys r => e.sys r
  | .const v => v
  | .par k => e.oracle (e.at0 + k)
  | .load n a => toW (readN e.mem (a.eval e) n)
  | .flags0 => encF e.flags
  | .app i pc a b c f k =>
    match execPure i (lookup (srcs i) [a.eval e, b.eval e, c.eval e]) (decF (f.eval e)) pc with
    | some (vs, _) => vs.getD k 0
    | none => 0
  | .appF i pc a b c f =>
    match execPure i (lookup (srcs i) [a.eval e, b.eval e, c.eval e]) (decF (f.eval e)) pc with
    | some (_, fl) => encF (fl.getD (decF (f.eval e)))
    | none => 0

/-- Synthetic instructions used to name addresses and zero-extensions. -/
def synAdd (sub : Bool) (k : Nat) : Insn := .addSubImm true sub false (.x 0) (.x 0) k
def synExt (e : Ext) (amt : Nat) : Insn := .addSubExt true false false (.x 0) (.x 0) (.x 1) e amt
def synMov32 : Insn := .logShift false .orr false (.x 0) .zr (.x 0) .lsl 0

def offK (x : Sym) (off : Int) : Sym :=
  if off ≥ 0 then .app (synAdd false off.toNat) 0 x c0 c0 c0 0
  else .app (synAdd true (-off).toNat) 0 x c0 c0 c0 0

def mov32 (x : Sym) : Sym := .app synMov32 0 c0 x c0 c0 0

def readsFlags : Insn → Bool
  | .csel .. | .ccmp .. => true
  | _ => false

/-- The operand a `lookup` selects, symbolically. -/
def symLookup : List Rg → List Sym → Rg → Sym
  | [], _, _ => c0
  | r :: rs, vs, g => if r = g then vs.headD c0 else symLookup rs vs.tail g

/-! ## Path constraints and assumptions -/

inductive Cons where
  | cond (c : BitVec 4) (f : Sym) (h : Bool)
  | zero (M : Nat) (v : Sym) (h : Bool)
  | bit (v : Sym) (b : Nat) (h : Bool)
  deriving DecidableEq, Repr, Inhabited

def Cons.val (e : Env) : Cons → Bool
  | .cond c f _ => condHolds c (decF (f.eval e))
  | .zero M v _ => trunc M (v.eval e).toNat == 0
  | .bit v b _ => (v.eval e).toNat.testBit b

def Cons.pol : Cons → Bool
  | .cond _ _ h | .zero _ _ h | .bit _ _ h => h

def Cons.holds (e : Env) (c : Cons) : Prop := c.val e = c.pol

def Cons.flip : Cons → Cons
  | .cond c f h => .cond c f !h
  | .zero M v h => .zero M v !h
  | .bit v b h => .bit v b !h

/-- Known bits of a natural number. -/
def KBok (mask val x : Nat) : Prop := ∀ i, mask.testBit i = true → x.testBit i = val.testBit i

structure KBReg where
  g : Rg
  mask : Nat
  val : Nat
  deriving Repr

structure KBByte where
  addr : Sym
  mask : Nat
  val : Nat
  deriving Repr

structure Range where
  leaf : Sym
  M : Nat
  lo : Nat
  hi : Nat
  deriving Repr

structure Disj where
  a : Sym
  n : Nat
  b : Sym
  m : Nat
  deriving DecidableEq, Repr

/-- Hypotheses about the initial state of a path. -/
structure Ctx where
  regs : List KBReg := []
  bytes : List KBByte := []
  ranges : List Range := []
  disj : List Disj := []

def Ctx.holds (c : Ctx) (e : Env) : Prop :=
  (∀ k ∈ c.regs, KBok k.mask k.val (e.regs k.g).toNat) ∧
  (∀ k ∈ c.bytes, KBok k.mask k.val (e.mem (k.addr.eval e)).toNat) ∧
  (∀ r ∈ c.ranges, r.lo ≤ trunc r.M (r.leaf.eval e).toNat ∧ trunc r.M (r.leaf.eval e).toNat ≤ r.hi) ∧
  (∀ d ∈ c.disj, ∀ i < d.n, ∀ j < d.m, d.a.eval e + toW i ≠ d.b.eval e + toW j)

def env0 : Env := ⟨fun _ => 0, fun _ => 0, fun _ => 0, ⟨false, false, false, false⟩, fun _ => 0, 0⟩

/-! ## Linear forms of addresses -/

structure Lin where
  terms : List (Sym × W)
  c : W
  deriving DecidableEq, Repr

def Lin.eval (e : Env) (l : Lin) : W := l.terms.foldr (fun p acc => p.2 * p.1.eval e + acc) l.c

def key (s : Sym) : String := toString (repr s)

def insertT (t : Sym) (k : W) : List (Sym × W) → List (Sym × W)
  | [] => if k = 0 then [] else [(t, k)]
  | (u, j) :: rest =>
    if u = t then (if j + k = 0 then rest else (u, j + k) :: rest)
    else if k = 0 then (u, j) :: rest
    else if key t < key u then (t, k) :: (u, j) :: rest
    else (u, j) :: insertT t k rest

def Lin.add (l1 l2 : Lin) : Lin :=
  ⟨l2.terms.foldr (fun p acc => insertT p.1 p.2 acc) l1.terms, l1.c + l2.c⟩

def Lin.scale (k : W) (l : Lin) : Lin :=
  ⟨l.terms.foldr (fun p acc => insertT p.1 (k * p.2) acc) [], k * l.c⟩

def Lin.atom (s : Sym) : Lin := ⟨insertT s 1 [], 0⟩
def Lin.const (v : W) : Lin := ⟨[], v⟩

def linLookup : List Rg → List Lin → Rg → Lin
  | [], _, _ => .const 0
  | r :: rs, vs, g => if r = g then vs.headD (.const 0) else linLookup rs vs.tail g

/-- `zext32 x` with nested 32-bit moves removed. -/
def strip32 : Sym → Sym
  | s@(.app (.logShift false .orr false _ .zr m .lsl 0) _ a b _ _ 0) =>
    if a = c0 ∧ m ≠ .zr then b else s
  | s => s

def linApp (i : Insn) (la lb lc : Lin) (a b c : Sym) (s : Sym) : Lin :=
  let L := linLookup (srcs i) [la, lb, lc]
  let S := symLookup (srcs i) [a, b, c]
  match i with
  | .addSubImm true sub false _ n imm =>
    (L n).add (.const (if sub then -toW imm else toW imm))
  | .addSubShift true sub false _ n m .lsl amt =>
    if amt < 64 then (L n).add ((L m).scale (if sub then -toW (2 ^ amt) else toW (2 ^ amt)))
    else .atom s
  | .addSubExt true sub false _ n m .uxtx amt =>
    (L n).add ((L m).scale (if sub then -toW (2 ^ amt) else toW (2 ^ amt)))
  | .addSubExt true sub false _ n m .uxtw amt =>
    (L n).add ((Lin.atom (mov32 (strip32 (S m)))).scale (if sub then -toW (2 ^ amt) else toW (2 ^ amt)))
  | .maddl true false _ n m ra =>
    match S n, S m with
    | .const kn, _ => ((Lin.atom (mov32 (strip32 (S m)))).scale (toW (trunc 32 kn.toNat))).add (L ra)
    | _, .const km => ((Lin.atom (mov32 (strip32 (S n)))).scale (toW (trunc 32 km.toNat))).add (L ra)
    | _, _ => .atom s
  | .logShift true .orr false _ .zr m .lsl 0 => if S .zr = c0 then L m else .atom s
  | .logShift false .orr false _ .zr m .lsl 0 =>
    if S .zr = c0 then .atom (mov32 (strip32 (S m))) else .atom s
  | _ => .atom s

def lin : Sym → Lin
  | .const v => .const v
  | s@(.app i _ a b c _ k) => if k = 0 then linApp i (lin a) (lin b) (lin c) a b c s else .atom s
  | s => .atom s

def linEq (a b : Sym) : Bool := a == b || lin a == lin b

/-- `A - B` is the constant `d`, and the ranges `[A, A+n)` and `[B, B+m)` do not meet. -/
def disjointLin (a : Sym) (n : Nat) (b : Sym) (m : Nat) : Bool :=
  let d := (lin a).add ((lin b).scale (-1))
  d.terms.isEmpty && n ≤ 16 && m ≤ 16 &&
    (List.range n).all fun i => (List.range m).all fun j => d.c + toW i != toW j

/-! ## Known bits, ranges and flag decisions -/

structure KB where
  mask : Nat
  val : Nat

def full64 : Nat := 2 ^ 64 - 1
def KB.full (k : KB) : Bool := k.mask &&& full64 == full64
def KB.ofConst (v : W) : KB := ⟨full64, v.toNat⟩
def KB.join (a b : KB) : KB := ⟨a.mask ||| b.mask, (a.val &&& a.mask) ||| (b.val &&& b.mask)⟩
def KB.none : KB := ⟨0, 0⟩

/-- Bits `i ≥ 8n` of an `n`-byte load are zero. -/
def highZero (n : Nat) : Nat := full64 ^^^ (2 ^ (8 * n) - 1)

def KB.andC (k : KB) (c : Nat) : KB := ⟨k.mask ||| (full64 ^^^ c), k.val &&& c⟩
def KB.orC (k : KB) (c : Nat) : KB := ⟨k.mask ||| c, k.val ||| c⟩
def KB.not (k : KB) : KB := ⟨k.mask, (full64 ^^^ k.val) &&& k.mask⟩
def KB.and (a b : KB) : KB :=
  ⟨(a.mask &&& b.mask) ||| (a.mask ^^^ (a.mask &&& a.val)) ||| (b.mask ^^^ (b.mask &&& b.val)),
   a.val &&& b.val &&& a.mask &&& b.mask⟩
def KB.ror (M : Nat) (k : KB) (r : Nat) : KB := ⟨rorN M (k.mask) r ||| (full64 ^^^ ones M), rorN M k.val r⟩

def byteKB (ctx : Ctx) (addr : Sym) (k : Nat) : KB :=
  ctx.bytes.foldl (fun acc b =>
    if lin b.addr == (lin addr).add (.const (toW k)) then
      KB.join acc ⟨(b.mask &&& 255) <<< (8 * k), (b.val &&& 255) <<< (8 * k)⟩
    else acc) KB.none

def kbOf (ctx : Ctx) : Sym → KB
  | .const v => .ofConst v
  | .reg g => ctx.regs.foldl (fun acc k => if k.g = g then KB.join acc ⟨k.mask, k.val⟩ else acc) KB.none
  | .load n a =>
    if n ≤ 8 then (List.range n).foldl (fun acc k => KB.join acc (byteKB ctx a k)) ⟨highZero n, 0⟩
    else KB.none
  | .app i pc a b c _ k =>
    let ka := kbOf ctx a
    let kb := kbOf ctx b
    let kc := kbOf ctx c
    if k = 0 && ka.full && kb.full && kc.full && !readsFlags i then
      .ofConst ((Sym.app i pc (.const (toW ka.val)) (.const (toW kb.val)) (.const (toW kc.val)) c0 0).eval env0)
    else if k ≠ 0 then KB.none else
    let K := fun g => if (srcs i).head? = some g then ka else if (srcs i).tail.head? = some g then kb else kc
    match i with
    | .logImm false .and _ n imm | .logImm false .ands _ n imm => (KB.andC (K n) imm).andC (ones 32)
    | .logImm true .and _ n imm | .logImm true .ands _ n imm => KB.andC (K n) imm
    | .logImm sf .orr _ n imm => (KB.orC (K n) imm).andC (ones (width sf))
    | .logShift sf .and inv _ n m .lsl 0 | .logShift sf .ands inv _ n m .lsl 0 =>
      if (srcs i).length = 2 && (srcs i).head? ≠ (srcs i).tail.head? then
        let km := if inv then KB.not (K m) else K m
        (KB.and (K n) km).andC (ones (width sf)) else KB.none
    | .bfm sf .ubfm _ n immr imms =>
      match decodeBitMasks (if sf then 1 else 0) imms immr false (width sf) with
      | some (wm, tm) => ((KB.ror (width sf) (K n) immr).andC wm).andC tm
      | none => KB.none
    | _ => KB.none
  | _ => KB.none

/-- Unsigned range of the low `M` bits. -/
def rangeOf (ctx : Ctx) (M : Nat) (s : Sym) : Option (Nat × Nat) :=
  let k := kbOf ctx s
  if k.full then some (trunc M k.val, trunc M k.val) else
  let target := if M == 32 then strip32 s else s
  match ctx.ranges.find? (fun r => r.M = M && r.leaf == target) with
  | some r => some (r.lo, r.hi)
  | none => none

/-- Partially known flags. -/
structure PF where
  n : Option Bool := none
  z : Option Bool := none
  c : Option Bool := none
  v : Option Bool := none

def PF.ok (p : PF) (f : NZCV) : Prop :=
  (∀ b, p.n = some b → f.n = b) ∧ (∀ b, p.z = some b → f.z = b) ∧
  (∀ b, p.c = some b → f.c = b) ∧ (∀ b, p.v = some b → f.v = b)

def PF.exact (f : NZCV) : PF := ⟨some f.n, some f.z, some f.c, some f.v⟩

def agree (a b : Option Bool) : Option Bool := if a = b then a else none
def PF.merge (p q : PF) : PF := ⟨agree p.n q.n, agree p.z q.z, agree p.c q.c, agree p.v q.v⟩

/-- Flags of `x - y` from unsigned ranges of the operands. -/
def subPF (M : Nat) (xr yr : Option (Nat × Nat)) : PF :=
  match xr, yr with
  | some (xlo, xhi), some (ylo, yhi) =>
    if xlo = xhi && ylo = yhi then PF.exact (addSub M xlo ylo true).2 else
    { c := if yhi ≤ xlo then some true else if xhi < ylo then some false else none,
      z := if xhi < ylo || yhi < xlo then some false else none }
  | _, _ => {}

def resultKB (ctx : Ctx) (s : Sym) : KB := kbOf ctx s

def pfOf (ctx : Ctx) : Sym → PF
  | .appF i pc a b c f =>
    let S := symLookup (srcs i) [a, b, c]
    let exactF : Option PF :=
      if (kbOf ctx a).full && (kbOf ctx b).full && (kbOf ctx c).full && !readsFlags i then
        some (PF.exact (decF ((Sym.appF i pc (.const (toW (kbOf ctx a).val)) (.const (toW (kbOf ctx b).val))
          (.const (toW (kbOf ctx c).val)) c0).eval env0)))
      else none
    match exactF with
    | some p => p
    | none =>
    match i with
    | .addSubImm sf true true _ n imm =>
      subPF (width sf) (rangeOf ctx (width sf) (S n)) (some (trunc (width sf) imm, trunc (width sf) imm))
    | .addSubShift sf true true _ n m .lsl 0 =>
      let M := width sf
      let p := subPF M (rangeOf ctx M (S n)) (rangeOf ctx M (S m))
      let kn := kbOf ctx (S n)
      let km := kbOf ctx (S m)
      if p.z.isNone && trunc M ((kn.mask &&& km.mask) &&& (kn.val ^^^ km.val)) ≠ 0 then
        { p with z := some false }
      else p
    | .logImm sf .ands _ _ _ | .logShift sf .ands _ _ _ _ _ _ =>
      let k := resultKB ctx (.app i pc a b c f 0)
      let M := width sf
      { c := some false, v := some false,
        n := if k.mask.testBit (M - 1) then some (k.val.testBit (M - 1)) else none,
        z := if trunc M (k.val &&& k.mask) ≠ 0 then some false
             else if trunc M k.mask = ones M then some true else none }
    | .ccmp sf cmn n y nzcv cc =>
      let M := width sf
      let yr := match y with
        | .imm v => some (v, v)
        | .reg m => rangeOf ctx M (S m)
      let cmp := if cmn then {} else subPF M (rangeOf ctx M (S n)) yr
      let alt := PF.exact (NZCV.ofBits nzcv)
      match decidePF cc (pfOf ctx f) with
      | some true => cmp
      | some false => alt
      | none => cmp.merge alt
    | _ => {}
  | _ => {}
where
  /-- Decide a condition from partial flags by enumerating the unknown ones. -/
  decidePF (c : BitVec 4) (p : PF) : Option Bool :=
    let opts := fun (o : Option Bool) => match o with | some b => [b] | none => [false, true]
    let vals := (opts p.n).flatMap fun n => (opts p.z).flatMap fun z =>
      (opts p.c).flatMap fun cc => (opts p.v).map fun v => condHolds c ⟨n, z, cc, v⟩
    if vals.all (· == true) then some true else if vals.all (· == false) then some false else none

/-! ## Abstract states -/

abbrev Stores := List (Sym × Nat × Sym)

structure AState where
  pc : W
  regs : Rg → Option Sym
  sys : Nat → Option Sym
  flags : Option Sym
  dirty : Option (List Nat)
  atCount : Nat
  stores : Option Stores
  cons : List Cons
  daif : Bool
  fx : Bool

def AState.get (a : AState) : Rg → Option Sym
  | .zr => some c0
  | g => a.regs g

def AState.set (a : AState) (g : Rg) (v : Option Sym) : AState :=
  match g with
  | .zr => a
  | g => { a with regs := upd a.regs g v }

def initA (pc : W) : AState :=
  { pc, regs := fun g => some (.reg g), sys := fun r => some (.sys r), flags := some .flags0,
    dirty := none, atCount := 0, stores := some [], cons := [], daif := false, fx := false }

def memOf (e : Env) : Stores → (W → BitVec 8)
  | [] => e.mem
  | (b, m, v) :: rest => writeN (memOf e rest) (b.eval e) m (v.eval e).toNat

/-- Abstract load: forward a matching 8-byte store, skip stores proved or
    assumed disjoint, and otherwise read the initial memory. -/
def disjMatch (A : Sym) (n : Nat) (B : Sym) (m : Nat) (d : Disj) : Bool :=
  linEq d.a A && d.n == n && linEq d.b B && d.m == m

def loadFrom (ctx : Ctx) (A : Sym) (n : Nat) : Stores → Option Sym
  | [] => some (.load n A)
  | (B, m, V) :: rest =>
    if linEq A B && m == n && n == 8 then some V
    else if linEq A B && m == n && n == 4 then some (mov32 V)
    else if disjointLin A n B m || ctx.disj.any (disjMatch A n B m) then loadFrom ctx A n rest
    else none

/-- Disjointness facts a load would need; reported as assumptions to confirm. -/
def needDisj (A : Sym) (n : Nat) : Stores → List Disj
  | [] => []
  | (B, m, _) :: rest =>
    if linEq A B && m == n && (n == 8 || n == 4) then []
    else if disjointLin A n B m then needDisj A n rest
    else ⟨A, n, B, m⟩ :: needDisj A n rest

def AState.load (ctx : Ctx) (a : AState) (A : Sym) (n : Nat) : Option Sym :=
  match a.stores with
  | some l => loadFrom ctx A n l
  | none => none

def addrSym (a : AState) : Addr → Option Sym
  | .imm n off .none => (a.get n).map (offK · off)
  | .reg n m e amt =>
    match a.get n, a.get m with
    | some x, some y => some (.app (synExt e amt) 0 x y c0 c0 0)
    | _, _ => none
  | _ => none

/-! ### Simplification and decisions -/



/-- Fold closed pure terms and 64-bit register copies. -/
def simp (s : Sym) : Sym :=
  match s with
  | .app (.logShift true .orr false _ .zr m .lsl 0) _ a b _ _ 0 => if a = c0 ∧ m ≠ .zr then b else s
  | .app (.addSubImm true false false _ _ 0) _ a _ _ _ 0 => a
  | .app i pc (.const a) (.const b) (.const c) _ k =>
    if readsFlags i then s else .const ((Sym.app i pc (.const a) (.const b) (.const c) c0 k).eval env0)
  | _ => s

def symEq (a b : Sym) : Bool := linEq a b || (match a, b with
  | .load n x, .load m y => n == m && linEq x y
  | _, _ => false)

/-- A 64-bit `x - y` comparison, recovered from a flags term. -/
def cmpOf : Sym → Option (Sym × Sym)
  | .appF (.addSubShift true true true _ n m .lsl 0) _ a b c _ =>
    some (symLookup [n, m] [a, b, c] n, symLookup [n, m] [a, b, c] m)
  | .appF (.addSubImm true true true _ n imm) _ a b c _ =>
    if imm < 2 ^ 64 then some (symLookup [n] [a, b, c] n, .const (toW imm)) else none
  | _ => none

inductive Rel2 | eq | lt | le
  deriving DecidableEq, Repr

/-- Relations `x R y` implied by a constraint on a 64-bit comparison. -/
def consRel : Cons → Option (Rel2 × Sym × Sym)
  | .cond c f h =>
    match cmpOf f with
    | none => none
    | some (x, y) =>
      match c.toNat, h with
      | 0, true | 1, false => some (.eq, x, y)
      | 2, true | 3, false => some (.le, y, x)
      | 3, true | 2, false => some (.lt, x, y)
      | 8, true | 9, false => some (.lt, y, x)
      | 9, true | 8, false => some (.le, x, y)
      | _, _ => none
  | _ => none

def entailRel (a : AState) (r : Rel2) (x y : Sym) : Bool :=
  a.cons.any fun c => match consRel c with
    | some (r', x', y') => r' == r && symEq x' x && symEq y' y ||
        (r == .eq && r' == .eq && symEq x' y && symEq y' x)
    | none => false

def provEq (a : AState) (x y : Sym) : Bool := symEq x y || entailRel a .eq x y

def consMatch (c d : Cons) : Bool :=
  match c, d with
  | .cond c1 f1 _, .cond c2 f2 _ => c1 == c2 && symEq f1 f2
  | .zero M1 v1 _, .zero M2 v2 _ => M1 == M2 && symEq v1 v2
  | .bit v1 b1 _, .bit v2 b2 _ => b1 == b2 && symEq v1 v2
  | _, _ => false

/-- The value of a constraint's predicate, if the path or the context fixes it. -/
def decideCons (ctx : Ctx) (a : AState) (q : Cons) : Option Bool :=
  match a.cons.find? (consMatch q) with
  | some c => some c.pol
  | none =>
  match q with
  | .cond c f _ =>
    match a.cons.find? (fun d => match d with
        | .cond c' f' _ => c.toNat < 14 && c' == c ^^^ 1 && symEq f f' | _ => false) with
    | some d => some !d.pol
    | none => pfOf.decidePF c (pfOf ctx f)
  | .zero M v _ =>
    let k := kbOf ctx v
    if trunc M (k.val &&& k.mask) ≠ 0 then some false
    else if trunc M k.mask = ones M then some (trunc M k.val == 0) else none
  | .bit v b _ =>
    let k := kbOf ctx v
    if k.mask.testBit b then some (k.val.testBit b) else none

/-! ## Checks -/

inductive Check where
  | regIs (g : Rg) (v : Sym)
  | sysIs (r : Nat) (v : Sym)
  | regSys (g : Rg) (r : Nat)
  | memIs (addr v : Sym)
  | synced
  | daifMasked
  | rel (r : Rel2) (x y : Sym)
  | spLoadEq (off : Int) (v : W)
  | never
  | unless (c : Cons) (ch : Check)
  deriving Repr, Inhabited

def Check.sem (e : Env) (s : State) : Check → Prop
  | .regIs g v => s.read g = v.eval e
  | .sysIs r v => s.sys r = v.eval e
  | .regSys g r => s.read g = s.sys r
  | .memIs addr v => toW (readN s.mem (addr.eval e) 8) = v.eval e
  | .synced => s.dirty = []
  | .daifMasked => s.sys daif &&& 0x3c0 = 0x3c0
  | .rel .eq x y => x.eval e = y.eval e
  | .rel .lt x y => (x.eval e).toNat < (y.eval e).toNat
  | .rel .le x y => (x.eval e).toNat ≤ (y.eval e).toNat
  | .spLoadEq off v => toW (readN e.mem (s.sp + BitVec.ofInt 64 off) 8) = v
  | .never => False
  | .unless c ch => c.holds e → ch.sem e s

def Check.ok (ctx : Ctx) (a : AState) : Check → Bool
  | .regIs g v => match a.get g with | some w => provEq a w v | none => false
  | .sysIs r v => match a.sys r with | some w => provEq a w v | none => false
  | .regSys g r => match a.get g, a.sys r with
    | some w, some x => provEq a w x
    | _, _ => false
  | .memIs addr v => match a.load ctx addr 8 with | some w => provEq a w v | none => false
  | .synced => a.dirty == some []
  | .daifMasked => a.daif
  | .rel r x y => entailRel a r x y || (r == .eq && symEq x y)
  | .spLoadEq off v => match a.get .sp with
    | some x => provEq a (.load 8 (offK x off)) (.const v)
    | none => false
  | .never => false
  | .unless c ch => decideCons ctx a c == some (!c.pol) || ch.ok ctx a

/-! ## Symbolic step -/

inductive Term
  | ret
  | gexit
  | call (target : W)
  | halt
  deriving DecidableEq, Repr

structure Spec where
  post : Term → List Check
  onMsr : Nat → Rg → List Check := fun _ _ => []
  /-- Report a path on which an instruction with memory or system effects
      runs before `MSR DAIFSet, #0xf`. -/
  daifFirst : Bool := false

def termOf (p : Prog) (pc : W) : Insn → Option Term
  | .ret _ => some .ret
  | .gexit => some .gexit
  | .bl off => some (.call (branchTo pc off))
  | .hint 2 => if p (pc + 4) == some (.b (-4)) then some .halt else none
  | _ => none

def checkAll (ctx : Ctx) (a : AState) (what : String) (l : List Check) : Except String Unit :=
  match l.find? (fun ch => !ch.ok ctx a) with
  | some ch => .error s!"{what}: check failed: {repr ch}"
  | none => .ok ()

/-- Synchronization obligations, checked before the instruction runs. -/
def syncOk (a : AState) : Insn → Bool
  | .at .. => a.dirty == some []
  | .mrs _ r => r != parEl1 || (match a.dirty with | some l => !l.contains parEl1 | none => false)
  | .gexit => a.dirty == some []
  | _ => true

def argsOf (a : AState) (i : Insn) : Option (Sym × Sym × Sym) :=
  let vs := (srcs i).map a.get
  if vs.all Option.isSome then
    let l := vs.map (·.getD c0)
    some (l.getD 0 c0, l.getD 1 c0, l.getD 2 c0)
  else none

def havoc (a : AState) (i : Insn) : AState :=
  let a := (dsts i).foldl (fun a g => a.set g none) a
  let a := if setsFlags i then { a with flags := none } else a
  let a := match sysDst i with
    | some r => { a with sys := upd a.sys r none, daif := if r == daif then false else a.daif }
    | none => a
  let a := if isStore i then { a with stores := none } else a
  { a with dirty := if isIsb i then some [] else
      match dirtyAdd i, a.dirty with
      | some r, some l => some (r :: l)
      | _, d => d }

def next (a : AState) : AState := { a with pc := a.pc + 4 }


def effectful (i : Insn) : Bool :=
  !(isPure i || (match i with | .b _ => true | _ => false))

def branch (ctx : Ctx) (a : AState) (q : Cons) (target : W) : List AState :=
  let taken := { a with pc := target, cons := q :: a.cons }
  let fall := { a with pc := a.pc + 4, cons := q.flip :: a.cons }
  match decideCons ctx a q with
  | some b => if b == q.pol then [{ a with pc := target }] else [next a]
  | none => [taken, fall]

def stepA (ctx : Ctx) (sp : Spec) (p : Prog) (a : AState) (i : Insn) :
    Except String (List AState) := do
  unless syncOk a i do throw s!"{a.pc}: {repr i} without a synchronizing ISB"
  if sp.daifFirst && !a.daif && effectful i &&
      !(match i with | .msrImm 3 15 6 => true | _ => false) then
    throw s!"{a.pc}: {repr i} before MSR DAIFSet, #0xf"
  if let .msr r t := i then checkAll ctx a s!"{a.pc}: MSR" (sp.onMsr r t)
  if let .msrImm op1 _ op2 := i then
    if isPanImm op1 op2 then checkAll ctx a s!"{a.pc}: MSR PAN, #imm" (sp.onMsr pan .zr)
  match termOf p a.pc i with
  | some k =>
    checkAll ctx a s!"{a.pc}: {repr k}" (sp.post k)
    return []
  | none =>
  match i with
  | .b off => return [{ a with pc := branchTo a.pc off }]
  | .bcond c off =>
    match a.flags with
    | some f => return branch ctx a (.cond c f true) (branchTo a.pc off)
    | none => return [{ a with pc := branchTo a.pc off }, next a]
  | .cbz sf nz t off =>
    match a.get t with
    | some v => return branch ctx a (.zero (width sf) v (!nz)) (branchTo a.pc off)
    | none => return [{ a with pc := branchTo a.pc off }, next a]
  | .tbz nz t b off =>
    match a.get t with
    | some v => return branch ctx a (.bit v b nz) (branchTo a.pc off)
    | none => return [{ a with pc := branchTo a.pc off }, next a]
  | .ret _ | .br _ | .blr _ | .bl _ | .gexit => throw s!"{a.pc}: unsupported control flow {repr i}"
  | .mrs t r => return [next (a.set t (a.sys r))]
  | .msr r t =>
    return [next { a with sys := upd a.sys r (a.get t),
                          dirty := a.dirty.map (r :: ·),
                          daif := if r == daif then false else a.daif }]
  | .msrImm 3 15 6 =>
    return [next { havoc a i with daif := true, fx := a.fx }]
  | .msrImm 3 _ 6 =>
    return [next { havoc a i with fx := a.fx }]
  | .msrImm 3 _ 7 =>
    return [next { havoc a i with daif := false, fx := a.fx }]
  | .msrImm 0 crm 4 =>
    return [next { a with sys := upd a.sys pan (some (.const (toW ((crm &&& 1) <<< 22)))) }]
  | .dsb _ | .dmb _ | .tlbi .. | .clrex =>
    return [next a]
  | .hint 0 | .hint 2 =>
    return [next a]
  | .at _ _ =>
    return [next { a with sys := upd a.sys parEl1 (some (.par a.atCount)),
                          atCount := a.atCount + 1,
                          dirty := a.dirty.map (parEl1 :: ·) }]
  | .isb => return [next { a with dirty := some [] }]
  | .ldst true n .zero t ad@(.imm _ _ .none) | .ldst true n .zero t ad@(.reg ..) =>
    match addrSym a ad with
    | some A => return [next (a.set t (a.load ctx A n))]
    | none => return [next (havoc a i)]
  | .ldar n t b =>
    match a.get b with
    | some A => return [next (a.set t (a.load ctx A n))]
    | none => return [next (havoc a i)]
  | .ldstPair true n false t1 t2 b off .none =>
    match a.get b with
    | some B =>
      let A := offK B off
      let a1 := a.set t1 (a.load ctx A n)
      return [next (a1.set t2 (a.load ctx (offK A n) n))]
    | none => return [next (havoc a i)]
  | .ldst false n _ t ad@(.imm _ _ .none) | .ldst false n _ t ad@(.reg ..) =>
    match addrSym a ad, a.get t, a.stores with
    | some A, some v, some l => return [next { a with stores := some ((A, n, v) :: l) }]
    | _, _, _ => return [next (havoc a i)]
  | .stlr n t b =>
    match a.get b, a.get t, a.stores with
    | some A, some v, some l => return [next { a with stores := some ((A, n, v) :: l) }]
    | _, _, _ => return [next (havoc a i)]
  | .ldstPair false n _ t1 t2 b off .none =>
    match a.get b, a.get t1, a.get t2, a.stores with
    | some B, some v1, some v2, some l =>
      let A := offK B off
      return [next { a with stores := some ((offK A n, n, v2) :: (A, n, v1) :: l) }]
    | _, _, _, _ => return [next (havoc a i)]
  | _ =>
    if isPure i then
      let pc := match i with | .adr .. => a.pc | _ => 0
      match argsOf a i with
      | some (x, y, z) =>
        let fl := a.flags.getD .flags0
        let known := a.flags.isSome
        let ok := known || !readsFlags i
        let vals := (dsts i).zipIdx.foldl (fun b (g, k) =>
          b.set g (if ok then some (simp (.app i pc x y z fl k)) else none)) a
        let vals := if setsFlags i then
          { vals with flags := if ok then some (.appF i pc x y z fl) else none } else vals
        return [next vals]
      | none => return [next (havoc a i)]
    else throw s!"{a.pc}: unhandled impure instruction {repr i}"

/-- Explore every path from the worklist, depth-first. -/
def explore (ctx : Ctx) (sp : Spec) (p : Prog) : Nat → List AState → Except String Unit
  | _, [] => .ok ()
  | 0, _ :: _ => .error "path budget exhausted"
  | fuel + 1, a :: rest =>
    match p a.pc with
    | none => .error s!"{a.pc}: undecodable instruction"
    | some i =>
      match stepA ctx sp p a i with
      | .error m => .error m
      | .ok succs => explore ctx sp p fuel (succs ++ rest)

/-- Disjointness facts each load on any path would need. -/
def collectDisj (sp : Spec) (p : Prog) (fuel : Nat) (work : List AState)
    (acc : List Disj) : List Disj :=
  match fuel, work with
  | _, [] => acc
  | 0, _ => acc
  | fuel + 1, a :: rest =>
    match p a.pc with
    | none => acc
    | some i =>
      let need := match i, a.stores with
        | .ldst true n .zero _ ad@(.imm _ _ .none), some l | .ldst true n .zero _ ad@(.reg ..), some l =>
          match addrSym a ad with | some A => needDisj A n l | none => []
        | .ldar n _ b, some l => match a.get b with | some A => needDisj A n l | none => []
        | .ldstPair true n false _ _ b off .none, some l =>
          match a.get b with
          | some B => needDisj (offK B off) n l ++ needDisj (offK (offK B off) n) n l
          | none => []
        | _, _ => []
      let need := need ++ match termOf p a.pc i, a.stores with
        | some k, some l => (sp.post k).flatMap fun ch => match ch with
          | .memIs addr _ => needDisj addr 8 l
          | _ => []
        | _, _ => []
      -- Only frame-versus-non-stack pairs become assumptions; any other unresolved
      -- pair leaves the loaded value unknown.
      let spBased (x : Sym) : Bool := (lin x).terms.any (·.1 == .reg .sp)
      let need := need.filter fun d => spBased d.a != spBased d.b
      let acc := need.foldl (fun acc d => if acc.contains d then acc else acc ++ [d]) acc
      let ctx : Ctx := { disj := acc }
      match stepA ctx sp p a i with
      | .ok succs => collectDisj sp p fuel (succs ++ rest) acc
      | .error _ => acc

/-! ## The linked image -/

structure Image where
  bytes : ByteArray
  syms : List (String × Nat × Nat)
  cache : Std.HashMap Nat Insn

/-- Lines of `llvm-nm --radix=d --print-size --defined-only`, as Blob.lean reads them. -/
def parseSyms (lines : List String) : List (String × Nat × Nat) :=
  lines.filterMap fun line =>
    match (line.splitOn " ").filter (· ≠ "") with
    | [addr, size, _, name] =>
      match addr.toNat?, size.toNat? with
      | some a, some z => some (name, a, z)
      | _, _ => none
    | _ => none

/-- Named address ranges of code symbols (`t`/`T`) in the same `llvm-nm` output. -/
def codeRanges (lines : List String) : List (String × Nat × Nat) :=
  lines.filterMap fun line =>
    match (line.splitOn " ").filter (· ≠ "") with
    | [addr, size, ty, name] =>
      if ty == "t" || ty == "T" then
        match addr.toNat?, size.toNat? with
        | some a, some z => some (name, a, z)
        | _, _ => none
      else none
    | _ => none

def Image.lookup (img : Image) (name : String) : Except String (Nat × Nat) :=
  match img.syms.find? (·.1 == name) with
  | some (_, a, z) =>
    if a % 4 == 0 && a + z ≤ img.bytes.size then .ok (a, z)
    else .error s!"invalid monitor symbol {name}"
  | none => .error s!"missing monitor symbol {name}"

def Image.prog (img : Image) : Prog := fun pc =>
  match img.cache.get? pc.toNat with
  | some i => some i
  | none => progOf img.bytes pc

def Image.mk' (bytes : ByteArray) (syms : List (String × Nat × Nat)) : Image :=
  let cache := (List.range (bytes.size / 4)).foldl (fun m k =>
    match decode (word bytes (4 * k)) with
    | some i => m.insert (4 * k) i
    | none => m) {}
  ⟨bytes, syms, cache⟩

/-! ## Concrete calls -/

def ramBase : Nat := 0x4000_0000
def ramSize : Nat := 0x10000
def retAddr : W := 0xdead_0000

/-- Initial little-endian RAM fields: (address, size, value). -/
abbrev Fields := List (Nat × Nat × Nat)

def fieldByte (fs : Fields) (a : Nat) : Option (BitVec 8) :=
  fs.foldl (fun acc (b, n, v) =>
    if b ≤ a && a < b + n then some (BitVec.ofNat 8 (v >>> (8 * (a - b)))) else acc) none

def callState (img : Image) (entry : Nat) (args : List W) (fs : Fields) (sys : Nat → W)
    (oracle : Nat → W := fun k => 0x0bad_0000_0000 + toW k) : State :=
  let mem := fun (a : W) =>
    match fieldByte fs a.toNat with
    | some b => b
    | none => if a.toNat < img.bytes.size then BitVec.ofNat 8 (img.bytes[a.toNat]!).toNat else 0
  { xs := fun i => if i.val = 30 then retAddr else args.getD i.val (toW (0x5a5a_0000 + i.val)),
    sp := toW (ramBase + ramSize), pc := toW entry, flags := ⟨false, false, false, false⟩,
    sys, mem,
    mapped := fun a => a.toNat < img.bytes.size || (ramBase ≤ a.toNat && a.toNat < ramBase + ramSize),
    dirty := [], oracle, atCount := 0, atLog := [] }

def call (img : Image) (entry : Nat) (args : List W) (fs : Fields) (sys : Nat → W)
    (oracle : Nat → W := fun k => 0x0bad_0000_0000 + toW k) : Except String State :=
  match run img.prog retAddr 4096 (callState img entry args fs sys oracle) with
  | .returned s => .ok s
  | .gexit _ => .error "unexpected GEXIT"
  | .fault pc i => .error s!"fault at {pc.toNat} executing {repr i}"
  | .fuel => .error "no return"

def rd (s : State) (a n : Nat) : Nat := readN s.mem (toW a) n
def neg (k : Nat) : W := 0 - toW k

def expect (ok : Bool) (msg : String) : Except String Unit :=
  if ok then .ok () else .error msg

/-! ### T0SZ ranges -/

/-- Check the linked AArch64 T0SZ validators against the proved TCR model. -/
def checkT0sz (img : Image) : Except String Nat := do
  let (gran, _) ← img.lookup "gl2_pt_t0sz_valid_for_granule"
  let (lvl, _) ← img.lookup "gl2_pt_t0sz_valid_for_level"
  let mut n := 0
  for hi in [0, 0xdeadbeef00000000] do
    for level in [0:5] do
      for t0sz in [0:65] do
        for granule in [0:4] do
          let s ← call img gran [toW (granule ||| hi), toW (level ||| hi), toW (t0sz ||| hi)] [] (fun _ => 0)
          expect (trunc 32 (s.read (xr 0)).toNat == (Sprr.TCR.t0szValidForGranule granule level t0sz).toNat)
            s!"gl2_pt_t0sz_valid_for_granule({granule}, {level}, {t0sz})"
          n := n + 1
        let s ← call img lvl [toW (level ||| hi), toW (t0sz ||| hi)] [] (fun _ => 0)
        expect (trunc 32 (s.read (xr 0)).toNat == (Sprr.TCR.t0szValidForLevel level t0sz).toNat)
          s!"gl2_pt_t0sz_valid_for_level({level}, {t0sz})"
        n := n + 1
  return n

/-! ### VTCR_EL2 -/

def checkVtcr (img : Image) : Except String Nat := do
  let (f, _) ← img.lookup "gl2_pt_validate_vtcr"
  let lo := ramBase + 0x100
  let pg := ramBase + 0x108
  let one (v : Nat) : Except String Unit := do
    let s ← call img f [toW v, toW lo, toW pg] [(lo, 4, 0xaaaaaaaa), (pg, 4, 0xaaaaaaaa)] (fun _ => 0)
    let rc := trunc 32 (s.read (xr 0)).toNat
    match Sprr.VTCR.validate (BitVec.ofNat 64 v) with
    | some (l, n) =>
      expect (rc == 0 && rd s lo 4 == l && rd s pg 4 == n)
        s!"gl2_pt_validate_vtcr({v}) = {rc}, {rd s lo 4}, {rd s pg 4}; expected 0, {l}, {n}"
    | none =>
      expect (rc == trunc 32 (neg 22).toNat && rd s lo 4 == 0xaaaaaaaa && rd s pg 4 == 0xaaaaaaaa)
        s!"gl2_pt_validate_vtcr({v}) accepted or wrote a result"
  let mut n := 0
  for sl0 in [0:4] do
    for t0sz in [0:64] do
      for tg0 in [0:4] do
        for ps in [0:8] do
          let v := t0sz ||| (sl0 <<< 6) ||| (tg0 <<< 14) ||| (ps <<< 16) ||| (1 <<< 31)
          one v
          one (v ||| 0x3f00 ||| (1 <<< 19) ||| (1 <<< 21))
          n := n + 2
  -- Every bit of an accepted value, flipped.
  for base in [0x80028090, 0x8002a058, 0x80008018] do
    for b in [0:64] do
      one (base ^^^ (1 <<< b))
      n := n + 1
  return n

/-! ### Leaf geometry -/

def checkLeaf (img : Image) : Except String Nat := do
  let (f, _) ← img.lookup "gl2_pt_decode_leaf_geom"
  let o := ramBase + 0x200
  let sent := 0x5555555555555555
  let mut n := 0
  -- Frame types 0..7 excluding 3 (GL2_PT_FRAME_MONITOR); non-4K/64K types take the 16K branch.
  for tt in [0, 1, 2, 4, 5, 6, 7] do
    for level in [0:5] do
      for base in [0, 0x0013ffffffffffff, 0x0000123456789002,
                   0x0000000000200001, 0x0000000040000003, 0x0000000002000001, 0x0000000000013003] do
        for b in [0:65] do
          let pte := if b == 64 then base else base ^^^ (1 <<< b)
          let s ← call img f [toW tt, toW level, toW pte, toW o, toW (o + 8), toW (o + 16)]
            [(o, 8, sent), (o + 8, 8, sent), (o + 16, 8, sent)] (fun _ => 0)
          let rc := trunc 32 (s.read (xr 0)).toNat
          match Sprr.TCR.decodeLeafGeom tt level (BitVec.ofNat 64 pte) with
          | some (pa, sz, nf) =>
            expect (rc == 0 && rd s o 8 == pa.toNat && rd s (o + 8) 8 == sz.toNat && rd s (o + 16) 8 == nf.toNat)
              s!"gl2_pt_decode_leaf_geom({tt}, {level}, {pte})"
          | none =>
            expect (rc == trunc 32 (neg 22).toNat && rd s o 8 == sent && rd s (o + 8) 8 == sent &&
                rd s (o + 16) 8 == sent)
              s!"gl2_pt_decode_leaf_geom({tt}, {level}, {pte}) accepted"
          n := n + 1
  return n

/-! ### SET_USER_PERM and SET_HCR -/

def ptBase : Nat := ramBase
def cpuOff (cpu : Nat) : Nat := 0x278 + cpu * 0x618

/-- Monitor state fields (struct gl2_pt_state and gl2_pt_cpu_state offsets). -/
structure PtCfg where
  null : Bool := false
  active : Nat := 1
  cpu : Nat := 3
  cpuArg : Nat := 3
  cpuState : Nat := 1
  el1 : Nat := Sprr.Registers.linuxKernel.toNat
  baseline : Nat := 1
  hostHcr : Nat := 0x0000000488000000
  guestVbar : Nat := 0
  mode : Nat := 2
  activeS2 : Nat := 0
  inGuest : Nat := 0x5a
  gva : Nat := 0
  hostVbar : Nat := 0

def PtCfg.fields (c : PtCfg) : Fields :=
  let cb := ptBase + cpuOff (c.cpu % 32)
  [(ptBase + 4, 4, c.active), (ptBase + 0x5c, 4, c.baseline), (ptBase + 0x78, 8, c.hostHcr),
   (ptBase + 0x90, 8, c.guestVbar), (ptBase + 0xc0, 4, c.mode),
   (ptBase + 0xf8, 8, Sprr.HCR.mustSet.toNat), (ptBase + 0x100, 8, Sprr.HCR.mustClear.toNat),
   (ptBase + 0x190, 8, c.el1), (cb + 8, 8, c.activeS2), (cb + 0x2a, 1, c.cpuState),
   (cb + 0x2b, 1, c.inGuest), (cb + 0x33, 1, c.gva), (cb + 0x38, 8, c.hostVbar)]

def PtCfg.ptArg (c : PtCfg) : W := if c.null then 0 else toW ptBase

def armed (st : Nat) : Bool := st == 1 || st == 3

/-- gl2_pt_set_user_perm: return code, and whether SPRR_PERM_EL0 is written. -/
def userPermSpec (c : PtCfg) (el0 : W) : W × Bool :=
  if c.null || c.active == 0 then (neg 5, false)
  else if trunc 32 c.cpuArg ≥ 32 then (neg 22, false)
  else if !armed c.cpuState then (neg 1, false)
  else if !Sprr.Registers.valid (toW c.el1) el0 then (neg 13, false)
  else (0, true)

def checkUserPerm (img : Image) : Except String Nat := do
  let (f, _) ← img.lookup "gl2_pt_set_user_perm"
  let sent : W := 0x1234567812345678
  let one (c : PtCfg) (el0 : W) : Except String Unit := do
    let s ← call img f [c.ptArg, toW c.cpuArg, el0] c.fields (fun r => if r == sprrPermEl0 then sent else 0)
    let (rc, w) := userPermSpec c el0
    expect (s.read (xr 0) == rc) s!"gl2_pt_set_user_perm rc {s.read (xr 0)} expected {rc} ({el0})"
    if w then
      expect (s.sys sprrPermEl0 == el0 && s.dirty.contains sprrPermEl0)
        s!"gl2_pt_set_user_perm did not write {el0}"
    else
      expect (s.sys sprrPermEl0 == sent && !s.dirty.contains sprrPermEl0)
        s!"gl2_pt_set_user_perm wrote SPRR_PERM_EL0 for {el0}"
  let rw := Sprr.Registers.linuxRW
  let mut n := 0
  -- All 256 slot-9 pairs (EL1 slot 9, EL0 slot 9).
  for e1 in [0:16] do
    for e0 in [0:16] do
      let el1 := (Sprr.Registers.linuxKernel.toNat &&& (full64 ^^^ (0xf <<< 36))) ||| (e1 <<< 36)
      let el0 := (rw &&& ~~~(0xf#64 <<< 36)) ||| (toW e0 <<< 36)
      one { el1 } el0
      n := n + 1
  -- Every slot of the Linux user value set to every nibble.
  for slot in [0:16] do
    for v in [0:16] do
      one {} ((rw &&& ~~~(0xf#64 <<< (4 * slot))) ||| (toW v <<< (4 * slot)))
      n := n + 1
  for b in [0:64] do
    one {} (rw ^^^ (1#64 <<< b))
    n := n + 1
  for st in [0:256] do
    one { cpuState := st } rw
    n := n + 1
  for c in [{ null := true }, { active := 0 }, { active := 0x80000000 }, { cpu := 32, cpuArg := 32 },
            { cpu := 33, cpuArg := 33 }, { cpu := 0, cpuArg := 0xffffffff },
            { cpu := 31, cpuArg := 31 }, { cpu := 0, cpuArg := 0 },
            { cpu := 3, cpuArg := 0x700000003 }, ({} : PtCfg)] do
    one c rw
    one c 0
    n := n + 2
  return n

/-- gl2_pt_set_hcr: return code, HCR write, VBAR write, in_guest_ctx, guest_vbar_active. -/
def setHcrSpec (c : PtCfg) (h : W) : W × Option W × Option W × Nat × Nat :=
  if c.null || c.active == 0 then (neg 5, none, none, c.inGuest, c.gva)
  else if trunc 32 c.cpuArg ≥ 32 then (neg 22, none, none, c.inGuest, c.gva)
  else if !armed c.cpuState then (neg 1, none, none, c.inGuest, c.gva)
  else if c.baseline == 0 then (neg 5, none, none, c.inGuest, c.gva)
  else if h == toW c.hostHcr then
    if c.gva != 0 && c.hostVbar != 0 then (0, some h, some (toW c.hostVbar), 0, 0)
    else (0, some h, none, 0, c.gva)
  else if c.activeS2 == 0 || !Sprr.HCR.guestValid h then (neg 13, none, none, c.inGuest, c.gva)
  else if c.guestVbar == 0 && c.mode != 1 then (neg 13, none, none, c.inGuest, c.gva)
  else if c.guestVbar != 0 && c.hostVbar == 0 then (neg 5, none, none, c.inGuest, c.gva)
  else if c.guestVbar != 0 then (0, some h, some (toW c.guestVbar), 1, 1)
  else (0, some h, none, 1, c.gva)

def checkSetHcr (img : Image) : Except String Nat := do
  let (f, _) ← img.lookup "gl2_pt_set_hcr"
  let sh : W := 0x1111222233334444
  let sv : W := 0x5555666677778888
  let one (c : PtCfg) (h : W) : Except String Unit := do
    let s ← call img f [c.ptArg, toW c.cpuArg, h] c.fields
      (fun r => if r == hcrEl2 then sh else if r == vbarEl1 then sv else 0)
    let (rc, wh, wv, ig, gva) := setHcrSpec c h
    let cb := ptBase + cpuOff (c.cpu % 32)
    expect (s.read (xr 0) == rc) s!"gl2_pt_set_hcr rc {s.read (xr 0)} expected {rc} for {h}"
    expect (s.sys hcrEl2 == wh.getD sh && s.sys vbarEl1 == wv.getD sv)
      s!"gl2_pt_set_hcr register writes for {h}"
    expect (rd s (cb + 0x2b) 1 == ig && rd s (cb + 0x33) 1 == gva)
      s!"gl2_pt_set_hcr in_guest_ctx/guest_vbar_active for {h}"
  let host := (({} : PtCfg).hostHcr)
  let hcrs : List W := [toW host, toW (host ^^^ 1), Sprr.HCR.mustSet, Sprr.HCR.mustSet ||| 0x80000000,
    ~~~Sprr.HCR.mustClear] ++ (List.range 64).map (fun b => Sprr.HCR.mustSet ^^^ (1#64 <<< b)) ++
    (List.range 64).map (fun b => toW host ^^^ (1#64 <<< b))
  let mut n := 0
  for gva in [0, 1] do
    for hostVbar in [0, 0xffff800010000800] do
      for activeS2 in [0, 0x800004000] do
        for guestVbar in [0, 0xffff800020000000] do
          for mode in [1, 2] do
            for h in hcrs do
              one { gva, hostVbar, activeS2, guestVbar, mode } h
              n := n + 1
  for c in [{ null := true }, { active := 0 }, { cpu := 32, cpuArg := 32 },
            { cpu := 0, cpuArg := 0xffffffff }, { baseline := 0 }, { cpuState := 0 },
            { cpuState := 2 }, { cpuState := 3, activeS2 := 1, mode := 1 },
            { cpu := 3, cpuArg := 0x500000003, activeS2 := 1, mode := 1 }, ({} : PtCfg)] do
    for h in [toW host, Sprr.HCR.mustSet] do
      one c h
      n := n + 1
  return n

/-! ### AT_EXEC -/

def checkAtExec (img : Image) : Except String Nat := do
  let (f, _) ← img.lookup "gl2_pt_do_at_exec"
  let req := ramBase + 0x400
  let cpu := ramBase + 0x1000
  let sys0 := fun (r : Nat) => toW (0x7000 + r) <<< 16
  let vttbr : W := 0x0001000080004000
  let run1 (args : List W) (op fl : Nat) : Except String State :=
    call img f args [(req + 0x10, 8, 0x80023558), (req + 0x18, 8, 0x40008003f),
                     (req + 0x20, 8, 0xffff800012345000), (req + 0x28, 4, op), (req + 0x2c, 4, fl),
                     (cpu + 0x5e8, 8, 0), (cpu + 0x5f0, 8, 0), (cpu + 0x5f8, 8, 0),
                     (cpu + 0x600, 8, 0), (cpu + 0x614, 4, 0)] sys0
  let mut n := 0
  for op in [0:8] do
    for fl in [0:4] do
      -- The static function's arguments after clang's argument pruning:
      -- (cpu, req, vttbr), or the C prototype (pt, cpu, req, vttbr).
      let ok (s : State) : Bool :=
        let restored := [hcrEl2, vttbrEl2, vtcrEl2, pan].all fun r => s.sys r == sys0 r
        let maskCleared := rd s (cpu + 0x614) 4 == 0
        let atOk := if op < 7 then
          match s.atLog with
          | [a] =>
            let ops := [AtOp.s1e1r, .s1e1w, .s1e0r, .s1e0w, .s1e1rp, .s1e1wp, .s1e1a]
            let sw := fl &&& 2 != 0
            a.op == ops.getD op .s1e1r && a.va == 0xffff800012345000 && a.hcr == 0x40008003f &&
            a.vttbr == (if sw then vttbr else sys0 vttbrEl2) &&
            a.vtcr == (if sw then 0x80023558 else sys0 vtcrEl2) &&
            a.pan == (if op == 4 || op == 5 then (if fl &&& 1 != 0 then 0x400000 else 0) else sys0 pan) &&
            s.read (xr 0) == 0x0bad_0000_0000
          | _ => false
          else s.atLog.isEmpty && s.read (xr 0) == sys0 parEl1
        restored && maskCleared && atOk && s.dirty.isEmpty
      let a := (run1 [toW cpu, toW req, vttbr] op fl).toOption
      let b := (run1 [0, toW cpu, toW req, vttbr] op fl).toOption
      expect (a.any ok || b.any ok) s!"gl2_pt_do_at_exec at_op {op} flags {fl}"
      n := n + 1
  return n

/-! ## Symbolic checks of the linked code -/

def x (n : Nat) : Rg := xr n

def runSpec (img : Image) (name : String) (start : Nat) (ctx : Ctx) (sp : Spec) :
    Except String (List Disj) := do
  let a := initA (toW start)
  let need := collectDisj sp img.prog 200000 [a] []
  let ctx := { ctx with disj := ctx.disj ++ need }
  match explore ctx sp img.prog 200000 [a] with
  | .ok () => return need
  | .error m => throw s!"{name}: {m}"

def onlyMsr (allowed : List (Nat × List Check)) : Nat → Rg → List Check := fun r _ =>
  match allowed.find? (·.1 == r) with
  | some (_, l) => l
  | none => [.never]

/-- AT_EXEC restores HCR_EL2, PAN, VTTBR_EL2 and VTCR_EL2, synchronized, and
    returns PAR_EL1. Only those registers are written. -/
def atExecSpec : Spec where
  post | .ret => [.regSys (x 0) parEl1, .sysIs hcrEl2 (.sys hcrEl2), .sysIs pan (.sys pan),
                  .sysIs vttbrEl2 (.sys vttbrEl2), .sysIs vtcrEl2 (.sys vtcrEl2), .synced]
       | _ => [.never]
  onMsr := onlyMsr [(hcrEl2, []), (pan, []), (vttbrEl2, []), (vtcrEl2, [])]

def gateSpec (reg : Nat) (others : List Nat) (reach : Bool) : Spec where
  post | .ret => []
       | _ => [.never]
  onMsr := onlyMsr ((reg, if reach then [.regIs (x 2) (.reg (x 2))] else [.never]) ::
    others.map (·, []))

/-- The MSR also takes its value from x2 itself: no other register. -/
def gateSpecValue (reg : Nat) (others : List Nat) : Spec where
  post | .ret => []
       | _ => [.never]
  onMsr := fun r t => if r == reg then [.regIs t (.reg (x 2))]
    else if others.contains r then [] else [.never]

def ptByte (off : Nat) (mask val : Nat) : KBByte := ⟨offK (.reg (x 0)) off, mask, val⟩

def cpuStateAddr (off : Nat) : Sym :=
  offK (.app (.maddl true false (x 0) (x 0) (x 1) (x 2)) 0 (.reg (x 1)) (.const 1560) (.reg (x 0))
    c0 0) (0x278 + off)

/-- Contexts in which the guarded MSR must be unreachable. -/
def guardNegations (extra : List (String × Ctx)) : List (String × Ctx) :=
  [("pt == NULL", { regs := [⟨x 0, full64, 0⟩] }),
   ("pt->active == 0", { bytes := (List.range 4).map fun k => ptByte (4 + k) 255 0 }),
   ("cpu_id > 31", { ranges := [⟨.reg (x 1), 32, 32, 2 ^ 32 - 1⟩] })] ++
  ((List.range 256).filter (fun v => v != 1 && v != 3)).map (fun v =>
    (s!"cpu_state == {v}", { bytes := [⟨cpuStateAddr 0x2a, 255, v⟩] })) ++ extra

def kernelBits : List Nat :=
  (List.range 64).filter fun b => Sprr.Registers.kernelSlotsMask.toNat.testBit b

/-- Partition of the SPRR_PERM_EL0 values that `Registers.valid` rejects. -/
def policyNegations : List (String × Ctx) :=
  kernelBits.map (fun b => (s!"x2 bit {b}", { regs := [⟨x 2, 2 ^ b, 2 ^ b⟩] })) ++
  ((List.range 16).filter (fun v => v != 0 && v != 9)).map (fun v =>
    (s!"x2 slot 9 = {v}", { regs := [⟨x 2, 0xf <<< 36, v <<< 36⟩] })) ++
  ((List.range 16).filter (· != 0)).map (fun e =>
    (s!"x2 slot 9 = 9, EL1 slot 9 = {e}",
     { regs := [⟨x 2, 0xf <<< 36, 9 <<< 36⟩], bytes := [ptByte 0x194 0xf0 (e <<< 4)] }))

/-- Guest-policy negations for gl2_pt_set_hcr under any valid host baseline
    (host_hcr_el2.TGE == 1, VM == 0, and configured mustSet/mustClear masks):
    x2 differs from host_hcr_el2, so the guest branch runs and must refuse
    an inactive Stage-2 root, any missing mustSet bit, or TGE=1. -/
def hcrGuestNegations : List (String × Ctx) :=
  let mustSetBytes := (List.range 8).map fun k =>
    ptByte (0xf8 + k) 255 ((Sprr.HCR.mustSet.toNat >>> (8 * k)) % 256)
  let mustClrBytes := (List.range 8).map fun k =>
    ptByte (0x100 + k) 255 ((Sprr.HCR.mustClear.toNat >>> (8 * k)) % 256)
  let hostTge1 := ptByte 0x7b 0x08 0x08
  let hostVm0 := ptByte 0x78 0x01 0x00
  let s2Zero := (List.range 8).map fun k => ⟨cpuStateAddr (8 + k), 255, 0⟩
  [("guest active_s2_root_pa == 0",
    { regs := [⟨x 2, 1 <<< 27, 0⟩], bytes := hostTge1 :: s2Zero })] ++
  ([0, 1, 20, 34].map fun b =>
    (s!"guest missing mustSet bit {b}",
     { regs := [⟨x 2, (1 <<< 27) ||| (1 <<< b), 0⟩], bytes := hostTge1 :: mustSetBytes })) ++
  [("guest TGE=1 with VM=1 (mustClear)",
    { regs := [⟨x 2, (1 <<< 27) ||| 1, (1 <<< 27) ||| 1⟩], bytes := hostVm0 :: mustClrBytes })]

def checkGate (img : Image) (name : String) (reg : Nat) (others : List Nat)
    (negs : List (String × Ctx)) : Except String Nat := do
  let (f, _) ← img.lookup name
  let ds0 ← runSpec img name f {} (gateSpecValue reg others)
  unless ds0.isEmpty do throw s!"{name}: unexpected aliasing assumptions ({ds0.length})"
  for (what, ctx) in negs do
    -- On every guard-negation run, forbid both the primary MSR and every secondary MSR (e.g. VBAR_EL1).
    let ds ← runSpec img s!"{name} [{what}]" f ctx (gateSpec reg [] false)
    unless ds.isEmpty do throw s!"{name} [{what}]: unexpected aliasing assumptions ({ds.length})"
  return negs.length

def atOpsPresent (img : Image) (f len : Nat) : List AtOp :=
  (List.range (len / 4)).filterMap fun k =>
    match img.prog (toW (f + 4 * k)) with
    | some (.at op _) => some op
    | _ => none

/-- Caller precondition for gl2_pt_do_at_exec: `req` is a local stack copy in
    gl2_pt_at_exec and does not alias `cpu`'s per-CPU temp-restore slots. -/
def atExecDisj (cpuReg reqReg : Rg) : List Disj :=
  let cpuSlots : List (Int × Nat) :=
    [(0x5e8, 8), (0x5f0, 8), (0x5f8, 8), (0x600, 8), (0x614, 4)]
  let reqSlots : List (Int × Nat) :=
    [(0x10, 8), (0x18, 8), (0x20, 8), (0x28, 4), (0x2c, 1), (0x2c, 4)]
  reqSlots.flatMap fun (ro, rn) =>
    cpuSlots.map fun (co, cn) =>
      ⟨offK (.reg reqReg) ro, rn, offK (.reg cpuReg) co, cn⟩

def checkAtExecSym (img : Image) : Except String Unit := do
  let (f, len) ← img.lookup "gl2_pt_do_at_exec"
  let r1 := runSpec img "gl2_pt_do_at_exec" f { disj := atExecDisj (x 0) (x 1) } atExecSpec
  let ds ← match r1 with
    | .ok ds => .ok ds
    | .error _ => runSpec img "gl2_pt_do_at_exec" f { disj := atExecDisj (x 1) (x 2) } atExecSpec
  unless ds.isEmpty do throw s!"gl2_pt_do_at_exec: unexpected aliasing assumptions ({ds.length})"
  let ops := atOpsPresent img f len
  for op in [AtOp.s1e1r, .s1e1w, .s1e0r, .s1e0w, .s1e1rp, .s1e1wp, .s1e1a] do
    expect (ops.contains op) s!"gl2_pt_do_at_exec: AT {repr op} missing"

/-! ### Entry, return and abort stubs -/

def frameLive : W := 0x474c3246
def stacksBase : W := 0x54000
def stacksEnd : W := 0x74000

def branchTarget (img : Image) (pc : Nat) : Except String Nat :=
  match img.prog (toW pc) with
  | some (.b off) => .ok (branchTo (toW pc) off).toNat
  | _ => .error s!"expected a branch at {pc}"

def findCall (img : Image) (start target : Nat) : Except String Nat := do
  for k in [0:1024] do
    let pc := start + 4 * k
    if let some (.bl off) := img.prog (toW pc) then
      if (branchTo (toW pc) off).toNat == target then return pc
  throw s!"no call to {target} after {start}"

def spOff (k : Int) : Sym := offK (.reg .sp) k
def scrubbed : List Check := (List.range 17).map fun k => .regIs (x (k + 2)) c0
def restored (frame : Int → Sym) : List Check :=
  (List.range 12).map fun k => .regIs (x (19 + k)) (.load 8 (frame (0x70 + 8 * k)))

def checkEntry (img : Image) : Except String (List Disj) := do
  let (entry, _) ← img.lookup "gl2_ftpm_entry"
  let (abort, _) ← img.lookup "gl2_ftpm_abort"
  let (dispatch, _) ← img.lookup "gl2_ftpm_dispatch"
  let (cleanup, _) ← img.lookup "gl2_ftpm_abort_cleanup"
  let body ← branchTarget img entry
  let callD ← findCall img body dispatch
  let common ← branchTarget img (abort + 4)
  let callC ← findCall img common cleanup
  let frame := fun (k : Int) => spOff (k - 0xd0)
  -- Prologue: DAIF masked first; x19-x30 and the GL1 return state saved in a live frame.
  let pro : Spec := {
    daifFirst := true
    post := fun
      | .call t => if t.toNat != dispatch then [.never] else
          [.daifMasked, .regIs .sp (frame 0), .regIs (x 7) (frame 0x10),
           .memIs (frame 8) (.const frameLive), .memIs (frame 0x38) (.sys elrGl1),
           .memIs (frame 0x40) (.sys spsrGl1), .memIs (frame 0x48) (.sys aspsrGl1)] ++
          (List.range 12).map (fun k => .memIs (frame (0x70 + 8 * k)) (.reg (x (19 + k))))
      | _ => [.never]
    onMsr := onlyMsr [(ttbr0El1, []), (ttbr1El1, []), (tcrEl1, [])] }
  let d1 ← runSpec img "gl2_ftpm_entry" entry {} pro
  -- Normal return after gl2_ftpm_dispatch.
  let x22z : Cons := .zero 64 (.reg (x 22)) true
  let epi : Spec := {
    post := fun
      | .gexit =>
        [.regIs (x 0) (.reg (x 0)), .regIs (x 1) (.reg (x 1)), .regIs .sp (spOff 0xd0), .synced,
         .memIs (spOff 8) c0,
         .sysIs elrGl1 (.sys elrGl1), .sysIs spsrGl1 (.sys spsrGl1), .sysIs aspsrGl1 (.sys aspsrGl1),
         .unless x22z.flip (.sysIs ttbr0El1 (.load 8 (spOff 0x10))),
         .unless x22z.flip (.sysIs tcrEl1 (.load 8 (spOff 0x18))),
         .unless x22z (.sysIs ttbr0El1 (.sys ttbr0El1)),
         .unless x22z (.sysIs tcrEl1 (.sys tcrEl1))] ++ scrubbed ++ restored spOff
      | _ => [.never]
    onMsr := onlyMsr [(ttbr0El1, []), (ttbr1El1, []), (tcrEl1, [])] }
  let d2 ← runSpec img ".Lgl2_return" (callD + 4) {} epi
  -- Abort: bounds and sentinel checked before cleanup; otherwise panic GEXIT or halt.
  let ab : Spec := {
    daifFirst := true
    post := fun
      | .call t => if t.toNat != cleanup then [.never] else
          [.daifMasked, .rel .lt (.const stacksBase) (.reg .sp), .rel .le (.reg .sp) (.const stacksEnd),
           .spLoadEq 8 frameLive]
      | .gexit => [.daifMasked, .synced, .sysIs spsrGl1 (.const 0x3c9), .sysIs aspsrGl1 c0] ++ scrubbed
      | .halt => [.daifMasked]
      | _ => [.never]
    onMsr := onlyMsr [(hcrEl2, []), (vbarEl1, []), (elrGl1, []), (spsrGl1, []), (aspsrGl1, [])] }
  let d3 ← runSpec img "gl2_ftpm_abort" abort {} ab
  -- After gl2_ftpm_abort_cleanup: GL1 state from the frame, -EFAULT through the common exit.
  let ar : Spec := {
    post := fun
      | .gexit =>
        [.regIs (x 0) (.const (neg 14)), .regIs (x 1) c0, .regIs .sp (spOff 0xd0), .synced,
         .memIs (spOff 8) c0,
         .sysIs elrGl1 (.load 8 (spOff 0x38)), .sysIs spsrGl1 (.load 8 (spOff 0x40)),
         .sysIs aspsrGl1 (.load 8 (spOff 0x48))] ++ scrubbed ++ restored spOff
      | _ => [.never]
    onMsr := onlyMsr [(ttbr0El1, []), (ttbr1El1, []), (tcrEl1, []), (elrGl1, []), (spsrGl1, []),
                      (aspsrGl1, [])] }
  let d4 ← runSpec img "abort return" (callC + 4) {} ar
  return d1 ++ d2 ++ d3 ++ d4

private def relBranchTarget (pc : Nat) : Insn → Option Int
  | .b off | .bl off | .bcond _ off | .cbz _ _ _ off | .tbz _ _ _ off =>
    some ((pc : Int) + off)
  | _ => none

private def checkGl1ReentryWindow (img : Image) (name : String) (lo hi k : Nat) :
    Except String Unit := do
  if k == lo || k + 3 ≥ hi then
    throw s!"{name}: truncated GL1 re-entry window at {4 * k}"
  let (rElr, rSpsr) ← match img.prog (toW (4 * (k - 1))),
      img.prog (toW (4 * k)), img.prog (toW (4 * (k + 1))),
      img.prog (toW (4 * (k + 2))), img.prog (toW (4 * (k + 3))) with
    | some .isb, some (.msr r0 re), some (.msr r1 rs), some (.msr r2 .zr), some .isb =>
      if r0 == elrGl1 && r1 == spsrGl1 && r2 == aspsrGl1 && re != .zr && rs != .zr then
        pure (re, rs)
      else
        throw s!"{name}: malformed GL1 re-entry MSR triple at {4 * k}"
    | _, _, _, _, _ =>
      throw s!"{name}: GL1 write at {4 * k} outside ISB-bracketed ELR/SPSR/ASPSR sequence"
  let _ := rElr
  let mut defIdx : Option Nat := none
  let mut cur := k - 1
  while cur > lo && defIdx.isNone do
    cur := cur - 1
    match img.prog (toW (4 * cur)) with
    | none => throw s!"{name}: undecoded instruction at {4 * cur}"
    | some i =>
      if isBranch i then
        throw s!"{name}: branch at {4 * cur} before SPSR_GL1 constant load"
      if (dsts i).contains rSpsr then
        match i with
        | .movWide _ .movz d 0x3c9 0 =>
          if d == rSpsr then defIdx := some cur
          else throw s!"{name}: unexpected SPSR_GL1 writer at {4 * cur}"
        | _ => throw s!"{name}: SPSR_GL1 source at {4 * cur} is not movz #0x3c9"
  let some j := defIdx
    | throw s!"{name}: missing movz #0x3c9 load for SPSR_GL1 before {4 * k}"
  for m in [lo : hi] do
    match img.prog (toW (4 * m)) with
    | some (.br _) | some (.blr _) =>
      throw s!"{name}: indirect branch at {4 * m}"
    | some i =>
      if let some tgt := relBranchTarget (4 * m) i then
        if (4 * j : Int) < tgt && tgt ≤ (4 * (k + 3) : Int) then
          throw s!"{name}: branch at {4 * m} jumps into GL1 re-entry sequence"
    | none => pure ()

/-- No sized code symbol outside the entry stubs writes the GL1 return registers,
    except the single ISB-bracketed normal-world EL2h (`SPSR_GL1 = 0x3c9`,
    `ASPSR_GL1 = 0`) re-entry window in `gl2_pt_hib_restore` and `gl2_pt_hib_park`.
    Assembly stubs in `gl2_ftpm_entry.S` have size 0 in llvm-nm and are verified
    separately above. -/
def checkGl1Writers (img : Image) (code : List (String × Nat × Nat)) : Except String Nat := do
  let mut n := 0
  for (name, a, z) in code do
    let lo := a / 4
    let hi := (a + z + 3) / 4
    let allowReentry := name == "gl2_pt_hib_restore" || name == "gl2_pt_hib_park"
    let mut windows := 0
    for k in [lo : hi] do
      if let some (.msr r _) := img.prog (toW (4 * k)) then
        if [elrGl1, spsrGl1, aspsrGl1].contains r then
          if !allowReentry then
            throw s!"GL1 return register written at {4 * k}, inside C function {name}"
          if r == elrGl1 then
            checkGl1ReentryWindow img name lo hi k
            windows := windows + 1
          else if r == spsrGl1 then
            if k == lo || (match img.prog (toW (4 * (k - 1))) with
                | some (.msr r0 _) => r0 != elrGl1 | _ => true) then
              throw s!"{name}: standalone SPSR_GL1 write at {4 * k}"
          else
            if k < lo + 2 || (match img.prog (toW (4 * (k - 2))) with
                | some (.msr r0 _) => r0 != elrGl1 | _ => true) then
              throw s!"{name}: standalone ASPSR_GL1 write at {4 * k}"
    if allowReentry then
      if windows != 1 then
        throw s!"{name}: expected 1 GL1 re-entry window, found {windows}"
    else
      n := n + 1
  if n == 0 then throw "no C monitor code symbols"
  return n

/-! ## Soundness

Proved here, for every environment (initial state) `e`:

* `lin_eval`: the linear normal form of an address term has the term's value, so
  `linEq_sound`, `symEq_sound` and `disjointLin_sound` (address equality and
  disjointness) and `simp_eval` (constant folding) are sound.
* `loadFrom_sound`: an abstract load returns the value a concrete load reads from the
  initial memory updated by the path's stores, under the context's disjointness facts.
* `consRel_sound`, `entailRel_sound`, `provEq_sound`: relations read off path
  constraints on 64-bit comparisons hold.
* `Check.ok_sound`: a check the explorer accepts holds in every concrete state that
  `Agrees` with the abstract state, given that `decideCons` is sound for it.
* `policy_partition` with `kbok_bit`, `kbok_nibble`, `kbok_el1_nibble`: the negation
  runs of `policyNegations` cover every value `Registers.valid` rejects.

Not proved: that `stepA` preserves `Agrees` across one concrete `step`, the
soundness of `decideCons` (known bits, ranges and partial flags), and therefore the
end-to-end statement that `explore` accepting implies every concrete path meets the spec.
-/

theorem symLookup_eval (e : Env) : ∀ (rs : List Rg) (ss : List Sym) (g : Rg),
    (symLookup rs ss g).eval e = lookup rs (ss.map (·.eval e)) g
  | [], _, _ => rfl
  | r :: rs, ss, g => by
    simp only [symLookup, lookup]
    split
    · cases ss <;> rfl
    · rw [symLookup_eval e rs ss.tail g]; cases ss <;> rfl

theorem linLookup_eval (e : Env) : ∀ (rs : List Rg) (ls : List Lin) (g : Rg),
    (linLookup rs ls g).eval e = lookup rs (ls.map (·.eval e)) g
  | [], _, _ => rfl
  | r :: rs, ls, g => by
    simp only [linLookup, lookup]
    split
    · cases ls <;> rfl
    · rw [linLookup_eval e rs ls.tail g]; cases ls <;> rfl

theorem toW_toNat (x : W) : toW x.toNat = x := by simp [toW]

theorem toW_addSub64 (x y : Nat) (sub : Bool) :
    toW (addSub 64 x y sub).1 = if sub then toW x - toW y else toW x + toW y := by
  cases sub <;> simp only [addSub, addWithCarry, notN, ones, trunc, toW] <;> apply BitVec.eq_of_toNat_eq <;>
    simp [BitVec.toNat_add, BitVec.toNat_sub] <;> omega

theorem toW_shl64 (y amt : Nat) : toW (trunc 64 (y <<< amt)) = toW y * toW (2 ^ amt) := by
  apply BitVec.eq_of_toNat_eq
  simp [toW, trunc, BitVec.toNat_mul, Nat.shiftLeft_eq, Nat.mul_mod]

theorem toW_maddl (a n m : Nat) :
    toW (ofIntN 64 ((a : Int) + (trunc 32 n : Int) * (trunc 32 m : Int))) =
      toW (trunc 32 n) * toW (trunc 32 m) + toW a := by
  apply BitVec.eq_of_toNat_eq
  simp only [ofIntN, toW, BitVec.toNat_ofNat, BitVec.toNat_add, BitVec.toNat_mul]
  have : ((a : Int) + (trunc 32 n : Int) * (trunc 32 m : Int)) = ((a + trunc 32 n * trunc 32 m : Nat) : Int) := by
    push_cast; rfl
  rw [this]
  rw [← Int.natCast_emod, Int.toNat_natCast]
  simp [Nat.add_mod, Nat.mul_mod]; omega

theorem mov32_eval (e : Env) (x : Sym) : (mov32 x).eval e = toW (trunc 32 (x.eval e).toNat) := by
  simp [mov32, Sym.eval, synMov32, execPure, srcs, lookup, logOp, shiftN, c0, trunc, width]

theorem strip32_eval (e : Env) (s : Sym) :
    trunc 32 ((strip32 s).eval e).toNat = trunc 32 (s.eval e).toNat := by
  unfold strip32
  split
  · rename_i m a b
    split
    · rename_i h
      obtain ⟨rfl, hm⟩ := h
      simp [Sym.eval, execPure, srcs, lookup, logOp, shiftN, c0, trunc, Ne.symm hm, toW, width]
    · rfl
  · rfl

/-- Sum of a term list, as `Lin.eval` folds it. -/
abbrev tsum (e : Env) (l : List (Sym × W)) (acc : W) : W :=
  l.foldr (fun p acc => p.2 * p.1.eval e + acc) acc

theorem tsum_acc (e : Env) (l : List (Sym × W)) (acc : W) : tsum e l acc = tsum e l 0 + acc := by
  induction l with
  | nil => simp [tsum]
  | cons hd rest ih => simp only [tsum, List.foldr] at *; rw [ih]; grind

theorem insertT_eval (e : Env) (t : Sym) (k : W) (l : List (Sym × W)) (acc : W) :
    tsum e (insertT t k l) acc = k * t.eval e + tsum e l acc := by
  induction l with
  | nil => simp only [insertT]; split <;> simp_all
  | cons hd rest ih =>
    obtain ⟨u, j⟩ := hd
    simp only [insertT]
    split
    · subst_vars; split
      · rename_i h; simp only [List.foldr]
        have : j * u.eval e + k * u.eval e = 0 := by rw [← BitVec.add_mul, h]; simp
        grind
      · simp only [List.foldr]; grind
    · split
      · subst_vars; simp
      · split <;> simp only [tsum, List.foldr] at ih ⊢ <;> (try rw [ih]) <;> grind

theorem foldInsert_eval (e : Env) (l T : List (Sym × W)) (k : W → W) (c : W) :
    tsum e (l.foldr (fun p acc => insertT p.1 (k p.2) acc) T) c =
      l.foldr (fun p acc => k p.2 * p.1.eval e + acc) 0 + tsum e T c := by
  induction l with
  | nil => simp
  | cons hd rest ih => simp only [List.foldr]; rw [insertT_eval, ih]; grind

theorem Lin.add_eval (e : Env) (l1 l2 : Lin) : (l1.add l2).eval e = l1.eval e + l2.eval e := by
  simp only [Lin.add, Lin.eval]
  have h := foldInsert_eval e l2.terms l1.terms id (l1.c + l2.c)
  simp only [id] at h
  change tsum e _ _ = tsum e _ _ + tsum e _ _
  rw [h, tsum_acc e l1.terms, tsum_acc e l1.terms l1.c, tsum_acc e l2.terms]
  simp only [tsum]; grind

theorem Lin.scale_eval (e : Env) (k : W) (l : Lin) : (l.scale k).eval e = k * l.eval e := by
  simp only [Lin.scale, Lin.eval]
  have h := foldInsert_eval e l.terms [] (k * ·) (k * l.c)
  change tsum e _ _ = k * tsum e _ _
  rw [h, tsum_acc e l.terms]
  simp only [tsum, List.foldr]
  have : ∀ m : List (Sym × W), m.foldr (fun p acc => k * p.2 * p.1.eval e + acc) 0 =
      k * m.foldr (fun p acc => p.2 * p.1.eval e + acc) 0 := by
    intro m; induction m with
    | nil => simp
    | cons hd rest ih => simp only [List.foldr, ih]; grind
  rw [this, BitVec.mul_add]

theorem Lin.atom_eval (e : Env) (s : Sym) : (Lin.atom s).eval e = s.eval e := by
  simp [Lin.atom, Lin.eval, insertT]

theorem Lin.const_eval (e : Env) (v : W) : (Lin.const v).eval e = v := rfl

theorem trunc64_toNat (X : W) : trunc 64 X.toNat = X.toNat := Nat.mod_eq_of_lt X.isLt

theorem addImm_eval (X : W) (imm : Nat) (sub : Bool) :
    (X + if sub = true then -toW imm else toW imm) = toW (addSub 64 X.toNat imm sub).1 := by
  rw [toW_addSub64, toW_toNat]; cases sub <;> simp [BitVec.sub_eq_add_neg]

theorem addScaled_eval (X : W) (y : Nat) (Y : W) (amt : Nat) (sub : Bool)
    (hy : toW y = Y * toW (2 ^ amt)) :
    (X + (if sub = true then -toW (2 ^ amt) else toW (2 ^ amt)) * Y) =
      toW (addSub 64 X.toNat y sub).1 := by
  rw [toW_addSub64, toW_toNat, hy]; cases sub <;> simp [BitVec.sub_eq_add_neg] <;> grind

theorem linApp_eval (e : Env) (i : Insn) (pc : W) (a b c f : Sym) (la lb lc : Lin)
    (ha : la.eval e = a.eval e) (hb : lb.eval e = b.eval e) (hc : lc.eval e = c.eval e) :
    (linApp i la lb lc a b c (.app i pc a b c f 0)).eval e = (Sym.app i pc a b c f 0).eval e := by
  have hL : ∀ g, (linLookup (srcs i) [la, lb, lc] g).eval e =
      lookup (srcs i) [a.eval e, b.eval e, c.eval e] g := by
    intro g; rw [linLookup_eval]; simp [ha, hb, hc]
  have hS : ∀ g, (symLookup (srcs i) [a, b, c] g).eval e =
      lookup (srcs i) [a.eval e, b.eval e, c.eval e] g := by
    intro g; rw [symLookup_eval]; simp
  unfold linApp
  split
  all_goals first
    | (simp only [Lin.atom_eval]; done)
    | skip
  all_goals simp only [Lin.add_eval, Lin.scale_eval, Lin.atom_eval, Lin.const_eval, hL, Sym.eval, execPure, width,
    List.getD_cons_zero, ite_true]
  case h_1 => exact addImm_eval _ _ _
  case h_2 =>
    split
    · simp only [Lin.add_eval, Lin.scale_eval, hL]
      exact addScaled_eval _ _ _ _ _ (by simp only [shiftN, trunc64_toNat]; rw [toW_shl64, toW_toNat])
    · simp only [Lin.atom_eval, Sym.eval, execPure, width, ite_true, List.getD_cons_zero]
  case h_3 => exact addScaled_eval _ _ _ _ _ (by simp only [extendN, trunc64_toNat]; rw [toW_shl64, toW_toNat])
  case h_4 =>
    rw [mov32_eval, strip32_eval, hS]
    exact addScaled_eval _ _ _ _ _ (by simp only [extendN]; rw [toW_shl64])
  case h_5 i d n m ra =>
    have hn := hS n
    have hm := hS m
    simp only [Bool.false_eq_true, ite_false]
    generalize symLookup (srcs (Insn.maddl true false d n m ra)) [a, b, c] n = SN at hn ⊢
    generalize symLookup (srcs (Insn.maddl true false d n m ra)) [a, b, c] m = SM at hm ⊢
    split
    · simp only [Sym.eval] at hn
      simp only [Lin.add_eval, Lin.scale_eval, Lin.atom_eval, hL, mov32_eval, strip32_eval, hm, ← hn]
      rw [toW_maddl, toW_toNat]
    · simp only [Sym.eval] at hm
      simp only [Lin.add_eval, Lin.scale_eval, Lin.atom_eval, hL, mov32_eval, strip32_eval, hn, ← hm]
      rw [toW_maddl, toW_toNat, BitVec.mul_comm]
    · simp only [Lin.atom_eval, Sym.eval, execPure, List.getD_cons_zero, Bool.false_eq_true, ite_false,
        ite_true]
  case h_6 i d m =>
    have hz := hS .zr
    split
    · rename_i h
      rw [h] at hz
      simp only [c0, Sym.eval] at hz
      simp only [hL, ← hz]
      simp only [logOp, shiftN, trunc64_toNat, Nat.shiftLeft_zero]
      simp only [trunc, Bool.false_eq_true, ite_false, Nat.mod_eq_of_lt (BitVec.isLt _)]
      rw [show BitVec.toNat (0 : W) = 0 from rfl, Nat.zero_or]
      exact (toW_toNat _).symm
    · simp only [Lin.atom_eval, Sym.eval, execPure, List.getD_cons_zero, width, ite_true]
  case h_7 i d m =>
    have hz := hS .zr
    have hm := hS m
    split
    · rename_i h
      rw [h] at hz
      simp only [c0, Sym.eval] at hz
      simp only [Lin.atom_eval, mov32_eval, strip32_eval, hm, ← hz]
      simp [logOp, shiftN, trunc, toW]
    · simp only [Lin.atom_eval, Sym.eval, execPure, List.getD_cons_zero, width]


theorem lin_eval (e : Env) : ∀ s : Sym, (lin s).eval e = s.eval e
  | .const _ => rfl
  | .reg _ | .sys _ | .par _ | .load _ _ | .flags0 | .appF .. => Lin.atom_eval e _
  | .app i pc a b c f k => by
    unfold lin; split
    · subst_vars; exact linApp_eval e i pc a b c f _ _ _ (lin_eval e a) (lin_eval e b) (lin_eval e c)
    · exact Lin.atom_eval e _

theorem linEq_sound (e : Env) (a b : Sym) (h : linEq a b = true) : a.eval e = b.eval e := by
  simp only [linEq, Bool.or_eq_true, beq_iff_eq] at h
  rcases h with rfl | h
  · rfl
  · rw [← lin_eval e a, ← lin_eval e b, h]

theorem symEq_sound (e : Env) (a b : Sym) (h : symEq a b = true) : a.eval e = b.eval e := by
  unfold symEq at h
  simp only [Bool.or_eq_true] at h
  rcases h with h | h
  · exact linEq_sound e a b h
  · split at h
    · simp only [Bool.and_eq_true, beq_iff_eq] at h
      obtain ⟨rfl, h⟩ := h
      simp only [Sym.eval, linEq_sound e _ _ h]
    · exact absurd h (by simp)

theorem disjointLin_sound (e : Env) (a : Sym) (n : Nat) (b : Sym) (m : Nat)
    (h : disjointLin a n b m = true) : ∀ i < n, ∀ j < m, a.eval e + toW i ≠ b.eval e + toW j := by
  intro i hi j hj heq
  simp only [disjointLin, Bool.and_eq_true, List.all_eq_true, List.mem_range, decide_eq_true_eq,
    bne_iff_ne, ne_eq] at h
  obtain ⟨⟨⟨ht, -⟩, -⟩, hall⟩ := h
  have hd := Lin.add_eval e (lin a) ((lin b).scale (-1))
  rw [Lin.scale_eval, lin_eval, lin_eval] at hd
  have hc : ((lin a).add ((lin b).scale (-1))).eval e = ((lin a).add ((lin b).scale (-1))).c := by
    simp only [Lin.eval, List.isEmpty_iff] at ht ⊢; rw [ht]; rfl
  apply hall i hi j hj
  rw [← hc, hd]
  grind

theorem Cons.flip_holds (e : Env) (c : Cons) : (c.flip).holds e ↔ ¬ c.holds e := by
  cases c <;> simp only [Cons.flip, Cons.holds, Cons.val, Cons.pol] <;> rename_i h <;> cases h <;> simp

theorem execPure_flags (i : Insn) (rd : Rg → W) (fl fl' : NZCV) (pc : W) (h : readsFlags i = false) :
    execPure i rd fl pc = execPure i rd fl' pc := by
  cases i <;> first | rfl | simp [readsFlags] at h

theorem simp_eval (e : Env) (s : Sym) : (simp s).eval e = s.eval e := by
  unfold simp
  split
  · rename_i m pc a b c f
    split
    · rename_i h
      obtain ⟨rfl, hm⟩ := h
      simp [Sym.eval, execPure, srcs, lookup, logOp, shiftN, c0, trunc, Ne.symm hm, width,
        Nat.mod_eq_of_lt (BitVec.isLt _)]
      exact (toW_toNat _).symm
    · rfl
  · simp [Sym.eval, execPure, srcs, lookup, addSub, addWithCarry, trunc, width, toW,
      Nat.mod_eq_of_lt (BitVec.isLt _)]
  · split
    · rfl
    · rename_i i pc a b c f k _ _ h
      simp only [Sym.eval]
      rw [execPure_flags i _ (decF (c0.eval env0)) (decF (f.eval e)) pc (by simpa using h)]
  · rfl


theorem toW_succ (i : Nat) : toW (i + 1) = toW i + 1 := by
  apply BitVec.eq_of_toNat_eq; simp [toW, BitVec.toNat_add]

theorem readN_writeN_disjoint (mem : W → BitVec 8) (B : W) (m v : Nat) :
    ∀ (n : Nat) (A : W), (∀ i < n, ∀ j < m, A + toW i ≠ B + toW j) →
      readN (writeN mem B m v) A n = readN mem A n
  | 0, _, _ => rfl
  | n + 1, A, h => by
    simp only [readN]
    have hA : writeN mem B m v A = mem A := by
      simp only [writeN]
      split
      · rename_i hlt
        exact absurd (by rw [toW_toNat, show toW 0 = 0 from rfl]; grind) (h 0 (by omega) _ hlt)
      · rfl
    rw [hA, readN_writeN_disjoint mem B m v n (A + 1) (fun i hi j hj heq =>
      h (i + 1) (by omega) j hj (by rw [toW_succ]; grind))]

theorem mod_byte_split (x n : Nat) :
    x % 256 ||| ((x >>> 8) % 2 ^ (8 * n)) <<< 8 = x % 2 ^ (8 * (n + 1)) := by
  apply Nat.eq_of_testBit_eq
  intro i
  simp only [Nat.testBit_or, Nat.testBit_shiftLeft, Nat.testBit_mod_two_pow, Nat.testBit_shiftRight]
  rw [show (256 : Nat) = 2 ^ 8 from rfl, Nat.testBit_mod_two_pow]
  by_cases h : i < 8
  · simp [h, show ¬ (i ≥ 8) by omega, show i < 8 * (n + 1) by omega]
  · have e : 8 + (i - 8) = i := by omega
    have hi : (i - 8 < 8 * n) ↔ (i < 8 * (n + 1)) := by omega
    simp [h, show i ≥ 8 by omega, e, hi]

theorem readN_writeN_self_gen (mem : W → BitVec 8) (B : W) (m v : Nat) (hm : m ≤ 8) :
    ∀ (n k : Nat), k + n ≤ m →
      readN (writeN mem B m v) (B + toW k) n = (v >>> (8 * k)) % 2 ^ (8 * n)
  | 0, _, _ => by simp [readN, Nat.mod_one]
  | n + 1, k, h => by
    simp only [readN]
    have hk : (B + toW k - B).toNat = k := by
      rw [show B + toW k - B = toW k by grind]; simp only [toW, BitVec.toNat_ofNat]; omega
    have hb : (writeN mem B m v (B + toW k)).toNat = (v >>> (8 * k)) % 256 := by
      simp only [writeN, hk, show k < m by omega, ↓reduceIte, BitVec.toNat_ofNat]
    rw [hb, show B + toW k + 1 = B + toW (k + 1) by rw [toW_succ]; grind,
      readN_writeN_self_gen mem B m v hm n (k + 1) (by omega),
      show 8 * (k + 1) = 8 * k + 8 by omega, Nat.shiftRight_add, mod_byte_split]

theorem readN_writeN_self (mem : W → BitVec 8) (B : W) (v : W) :
    toW (readN (writeN mem B 8 v.toNat) B 8) = v := by
  have h := readN_writeN_self_gen mem B 8 v.toNat (by omega) 8 0 (by omega)
  simp only [toW, BitVec.add_zero, Nat.mul_zero, Nat.shiftRight_zero] at h
  rw [h, Nat.mod_eq_of_lt v.isLt]; exact toW_toNat v

theorem readN_writeN_self4 (mem : W → BitVec 8) (B : W) (v : W) :
    toW (readN (writeN mem B 4 v.toNat) B 4) = toW (trunc 32 v.toNat) := by
  have h := readN_writeN_self_gen mem B 4 v.toNat (by omega) 4 0 (by omega)
  simp only [toW, BitVec.add_zero, Nat.mul_zero, Nat.shiftRight_zero] at h
  rw [h]; rfl

theorem loadFrom_sound (ctx : Ctx) (e : Env) (hc : ctx.holds e) (A : Sym) (n : Nat) :
    ∀ (l : Stores) (V : Sym), loadFrom ctx A n l = some V →
      V.eval e = toW (readN (memOf e l) (A.eval e) n)
  | [], V, h => by
    simp only [loadFrom, Option.some.injEq] at h; subst h; rfl
  | (B, m, W') :: rest, V, h => by
    simp only [loadFrom] at h
    split at h
    · rename_i hf
      simp only [Bool.and_eq_true, beq_iff_eq] at hf
      obtain ⟨⟨hab, rfl⟩, rfl⟩ := hf
      simp only [Option.some.injEq] at h; subst h
      simp only [memOf, linEq_sound e A B hab, readN_writeN_self]
    · split at h
      · rename_i hf
        simp only [Bool.and_eq_true, beq_iff_eq] at hf
        obtain ⟨⟨hab, rfl⟩, rfl⟩ := hf
        simp only [Option.some.injEq] at h; subst h
        simp only [memOf, linEq_sound e A B hab, readN_writeN_self4, mov32_eval]
      · split at h
        · rename_i hd
          simp only [memOf]
          rw [readN_writeN_disjoint _ _ _ _ _ _ ?_]
          · exact loadFrom_sound ctx e hc A n rest V h
          · simp only [Bool.or_eq_true] at hd
            rcases hd with hd | hd
            · exact disjointLin_sound e A n B m hd
            · obtain ⟨d, hmem, hmatch⟩ := List.any_eq_true.mp hd
              simp only [disjMatch, Bool.and_eq_true, beq_iff_eq] at hmatch
              obtain ⟨⟨⟨ha, rfl⟩, hb⟩, rfl⟩ := hmatch
              rw [← linEq_sound e d.a A ha, ← linEq_sound e d.b B hb]
              exact hc.2.2.2 d hmem
        · exact absurd h (by simp)


theorem decF_encF (f : NZCV) : decF (encF f) = f := by
  obtain ⟨n, z, c, v⟩ := f
  cases n <;> cases z <;> cases c <;> cases v <;> rfl

theorem cmpOf_sound (e : Env) (f x y : Sym) (h : cmpOf f = some (x, y)) :
    (decF (f.eval e)).z = decide (x.eval e = y.eval e) ∧
      (decF (f.eval e)).c = decide ((y.eval e).toNat ≤ (x.eval e).toNat) := by
  unfold cmpOf at h
  split at h
  · rename_i n m pc a b c _
    simp only [Option.some.injEq, Prod.mk.injEq] at h
    obtain ⟨rfl, rfl⟩ := h
    simp only [Sym.eval, execPure, srcs, width, ite_true, Option.getD_some,
      decF_encF, symLookup_eval, List.map]
    have := sub_flags 64 _ _ (BitVec.isLt (lookup [n, m] [a.eval e, b.eval e, c.eval e] n))
      (BitVec.isLt (lookup [n, m] [a.eval e, b.eval e, c.eval e] m))
    simp only [shiftN, trunc64_toNat, Nat.shiftLeft_zero]
    refine ⟨?_, ?_⟩
    · rw [this.2]; simp [BitVec.toNat_inj]
    · rw [this.1]
  · rename_i n imm pc a b c _
    split at h
    · rename_i himm
      simp only [Option.some.injEq, Prod.mk.injEq] at h
      obtain ⟨rfl, rfl⟩ := h
      simp only [Sym.eval, execPure, srcs, width, ite_true, Option.getD_some,
        decF_encF, symLookup_eval, List.map]
      have := sub_flags 64 _ _ (BitVec.isLt (lookup [n] [a.eval e, b.eval e, c.eval e] n)) himm
      have hi : (toW imm).toNat = imm := by simp [toW]; omega
      refine ⟨?_, ?_⟩
      · rw [this.2]; simp only [decide_eq_decide]
        constructor
        · intro h; apply BitVec.eq_of_toNat_eq; rw [hi, h]
        · intro h; rw [h, hi]
      · rw [this.1, hi]
    · exact absurd h (by simp)
  · exact absurd h (by simp)

def Rel2.sem (r : Rel2) (x y : W) : Prop :=
  match r with
  | .eq => x = y
  | .lt => x.toNat < y.toNat
  | .le => x.toNat ≤ y.toNat

theorem consRel_sound (e : Env) (q : Cons) (hq : q.holds e) (r : Rel2) (x y : Sym)
    (h : consRel q = some (r, x, y)) : r.sem (x.eval e) (y.eval e) := by
  cases q with
  | zero => simp [consRel] at h
  | bit => simp [consRel] at h
  | cond c f pol =>
    simp only [consRel] at h
    split at h
    · exact absurd h (by simp)
    · rename_i x0 y0 hcmp
      obtain ⟨hz, hc⟩ := cmpOf_sound e f x0 y0 hcmp
      simp only [Cons.holds, Cons.val, Cons.pol] at hq
      unfold condHolds at hq
      split at h
      all_goals first
        | (simp only [Option.some.injEq, Prod.mk.injEq] at h
           obtain ⟨rfl, rfl, rfl⟩ := h
           rename_i hk
           simp only [hk] at hq
           simp only [Rel2.sem]
           simp [hz, hc] at hq
           first | exact hq | omega | (rw [← BitVec.toNat_inj] at hq; omega))
        | simp at h


theorem entailRel_sound (e : Env) (a : AState) (hcons : ∀ c ∈ a.cons, c.holds e) (r : Rel2)
    (x y : Sym) (h : entailRel a r x y = true) : r.sem (x.eval e) (y.eval e) := by
  simp only [entailRel, List.any_eq_true] at h
  obtain ⟨c, hc, h⟩ := h
  split at h
  · rename_i r' x' y' hr
    have hs := consRel_sound e c (hcons c hc) r' x' y' hr
    simp only [Bool.or_eq_true, Bool.and_eq_true, beq_iff_eq] at h
    rcases h with ⟨⟨rfl, h1⟩, h2⟩ | ⟨⟨⟨rfl, rfl⟩, h1⟩, h2⟩
    · rwa [← symEq_sound e _ _ h1, ← symEq_sound e _ _ h2]
    · simp only [Rel2.sem] at hs ⊢
      rw [← symEq_sound e _ _ h1, ← symEq_sound e _ _ h2, hs]
  · exact absurd h (by simp)

theorem provEq_sound (e : Env) (a : AState) (hcons : ∀ c ∈ a.cons, c.holds e) (x y : Sym)
    (h : provEq a x y = true) : x.eval e = y.eval e := by
  simp only [provEq, Bool.or_eq_true] at h
  rcases h with h | h
  · exact symEq_sound e x y h
  · exact entailRel_sound e a hcons .eq x y h

theorem offK_eval (e : Env) (x : Sym) (off : Int) :
    (offK x off).eval e = x.eval e + BitVec.ofInt 64 off := by
  unfold offK
  split
  · rename_i h
    simp only [Sym.eval, execPure, synAdd, srcs, lookup, width, List.getD_cons_zero,
      ↓reduceIte, List.headD_cons]
    rw [toW_addSub64, toW_toNat]
    simp only [Bool.false_eq_true, ↓reduceIte, toW]
    congr 1
    rw [show off = ((off.toNat : Nat) : Int) by omega, BitVec.ofInt_natCast, Int.toNat_natCast]
  · rename_i h
    simp only [Sym.eval, execPure, synAdd, srcs, lookup, width, List.getD_cons_zero,
      ↓reduceIte, List.headD_cons]
    rw [toW_addSub64, toW_toNat]
    simp only [↓reduceIte, toW, BitVec.sub_eq_add_neg]
    congr 1
    rw [show off = -(((-off).toNat : Nat) : Int) by omega, BitVec.ofInt_neg, BitVec.ofInt_natCast]
    simp only [Int.neg_neg, Int.toNat_natCast]

/-- A concrete state agrees with an abstract state over the initial environment `e`. -/
structure Agrees (e : Env) (a : AState) (s : State) : Prop where
  regs : ∀ g v, a.get g = some v → s.read g = v.eval e
  sys : ∀ r v, a.sys r = some v → s.sys r = v.eval e
  mem : ∀ l, a.stores = some l → s.mem = memOf e l
  cons : ∀ c ∈ a.cons, c.holds e
  dirty : a.dirty = some [] → s.dirty = []
  daif : a.daif = true → s.sys daif &&& 0x3c0 = 0x3c0

/-- Every check the explorer accepts holds in every agreeing concrete state, given that
    `decideCons` is sound for that state (`decideCons` reads known bits, ranges and partial
    flags; its soundness is a hypothesis here). -/
theorem Check.ok_sound (ctx : Ctx) (e : Env) (a : AState) (s : State) (hc : ctx.holds e)
    (ha : Agrees e a s) (hdc : ∀ q b, decideCons ctx a q = some b → q.val e = b) :
    ∀ ch : Check, ch.ok ctx a = true → ch.sem e s
  | .regIs g v, h => by
    simp only [Check.ok] at h; split at h
    · rename_i w hw; rw [Check.sem, ha.regs g w hw]; exact provEq_sound e a ha.cons w v h
    · exact absurd h (by simp)
  | .sysIs r v, h => by
    simp only [Check.ok] at h; split at h
    · rename_i w hw; rw [Check.sem, ha.sys r w hw]; exact provEq_sound e a ha.cons w v h
    · exact absurd h (by simp)
  | .regSys g r, h => by
    simp only [Check.ok] at h; split at h
    · rename_i w x hw hx
      rw [Check.sem, ha.regs g w hw, ha.sys r x hx]; exact provEq_sound e a ha.cons w x h
    · exact absurd h (by simp)
  | .memIs addr v, h => by
    simp only [Check.ok] at h; split at h
    · rename_i w hw
      simp only [AState.load] at hw
      split at hw
      · rename_i l hl
        rw [Check.sem, ha.mem l hl, ← loadFrom_sound ctx e hc addr 8 l w hw]
        exact provEq_sound e a ha.cons w v h
      · exact absurd hw (by simp)
    · exact absurd h (by simp)
  | .synced, h => by
    simp only [Check.ok, beq_iff_eq] at h; exact ha.dirty h
  | .daifMasked, h => by
    simp only [Check.ok] at h; exact ha.daif h
  | .rel r x y, h => by
    simp only [Check.ok, Bool.or_eq_true, Bool.and_eq_true, beq_iff_eq] at h
    rcases h with h | ⟨rfl, h⟩
    · have := entailRel_sound e a ha.cons r x y h
      cases r <;> exact this
    · exact symEq_sound e x y h
  | .spLoadEq off v, h => by
    simp only [Check.ok] at h; split at h
    · rename_i x hx
      have hsp := ha.regs .sp x hx
      have := provEq_sound e a ha.cons _ _ h
      simp only [Sym.eval, offK_eval] at this
      simp only [Check.sem]
      rw [show s.sp = s.read .sp from rfl, hsp]; exact this
    · exact absurd h (by simp)
  | .never, h => by simp [Check.ok] at h
  | .unless c ch, h => by
    simp only [Check.ok, Bool.or_eq_true, beq_iff_eq] at h
    intro hcs
    rcases h with h | h
    · have := hdc c _ h
      simp only [Cons.holds] at hcs
      rw [hcs] at this; exact absurd this (by cases c.pol <;> decide)
    · exact Check.ok_sound ctx e a s hc ha hdc ch h


theorem valid_false_cases (el1 el0 : W) (h : Sprr.Registers.valid el1 el0 = false) :
    el0 &&& Sprr.Registers.kernelSlotsMask ≠ 0 ∨
    (((el0 >>> 36) &&& 0xf) ≠ 0 ∧ ((el0 >>> 36) &&& 0xf) ≠ 9) ∨
    (((el0 >>> 36) &&& 0xf) = 9 ∧ ((el1 >>> 36) &&& 0xf) ≠ 0) := by
  simp only [Sprr.Registers.valid, Sprr.Registers.slot9Shift, Sprr.Registers.execOnly] at h
  revert h
  generalize el0 &&& Sprr.Registers.kernelSlotsMask = K
  generalize (el0 >>> 36) &&& 0xf = U
  generalize (el1 >>> 36) &&& 0xf = E
  intro h
  by_cases hK : K = 0 <;> by_cases hU0 : U = 0 <;> by_cases hU9 : U = 9 <;> by_cases hE : E = 0 <;>
    simp_all

theorem nib_toNat (x : W) : ((x >>> 36) &&& 0xf).toNat = (x.toNat >>> 36) % 16 := by
  simp [BitVec.toNat_and, BitVec.toNat_ushiftRight]
  exact Nat.and_two_pow_sub_one_eq_mod _ 4

theorem kernel_bit_of (x : W) (h : x &&& Sprr.Registers.kernelSlotsMask ≠ 0) :
    ∃ b ∈ kernelBits, x.toNat.testBit b = true := by
  apply Classical.byContradiction
  intro hn
  apply h
  apply BitVec.eq_of_getLsbD_eq
  intro i hi
  simp only [BitVec.getLsbD_and]
  cases hm : Sprr.Registers.kernelSlotsMask.getLsbD i
  · simp
  · have hk : i ∈ kernelBits := by
      simp only [kernelBits, List.mem_filter, List.mem_range]
      exact ⟨hi, by simpa [BitVec.getLsbD] using hm⟩
    have := fun h => hn ⟨i, hk, h⟩
    simp only [BitVec.getLsbD, Bool.and_true]
    cases hb : x.toNat.testBit i
    · simp
    · exact absurd hb this

/-- The values `Registers.valid` rejects are exactly covered by the negation runs of
    `policyNegations`: a kernel-slot bit of SPRR_PERM_EL0 set, or user slot 9 neither 0 nor
    execute-only, or execute-only with a nonzero EL1 slot 9. -/
theorem policy_partition (el1 el0 : W) (h : Sprr.Registers.valid el1 el0 = false) :
    (∃ b ∈ kernelBits, el0.toNat.testBit b = true) ∨
    (∃ v ∈ (List.range 16).filter (fun v => v != 0 && v != 9), (el0.toNat >>> 36) % 16 = v) ∨
    (∃ n ∈ (List.range 16).filter (· != 0),
      (el0.toNat >>> 36) % 16 = 9 ∧ (el1.toNat >>> 36) % 16 = n) := by
  rcases valid_false_cases el1 el0 h with hk | ⟨h0, h9⟩ | ⟨h9, he⟩
  · exact .inl (kernel_bit_of el0 hk)
  · refine .inr (.inl ⟨_, ?_, rfl⟩)
    have h0' : (el0.toNat >>> 36) % 16 ≠ 0 := by
      rw [← nib_toNat]; intro hc; exact h0 (BitVec.eq_of_toNat_eq (by simpa using hc))
    have h9' : (el0.toNat >>> 36) % 16 ≠ 9 := by
      rw [← nib_toNat]; intro hc; exact h9 (BitVec.eq_of_toNat_eq (by simpa using hc))
    simp only [List.mem_filter, List.mem_range, Bool.and_eq_true, bne_iff_ne, ne_eq]
    exact ⟨Nat.mod_lt _ (by omega), h0', h9'⟩
  · refine .inr (.inr ⟨_, ?_, ?_, rfl⟩)
    · have he' : (el1.toNat >>> 36) % 16 ≠ 0 := by
        rw [← nib_toNat]; intro hc; exact he (BitVec.eq_of_toNat_eq (by simpa using hc))
      simp only [List.mem_filter, List.mem_range, bne_iff_ne, ne_eq]
      exact ⟨Nat.mod_lt _ (by omega), he'⟩
    · rw [← nib_toNat, h9]; rfl

/-- Each case of `policy_partition` meets the known-bits hypothesis its run assumes. -/
theorem kbok_bit (x b : Nat) (h : x.testBit b = true) : KBok (2 ^ b) (2 ^ b) x := by
  intro i hi
  rw [Nat.testBit_two_pow] at hi ⊢
  simp at hi; subst hi; simpa using h

theorem kbok_nibble (x v : Nat) (h : (x >>> 36) % 16 = v) :
    KBok (0xf <<< 36) (v <<< 36) x := by
  intro i hi
  rw [show (0xf : Nat) = 2 ^ 4 - 1 from rfl, Nat.testBit_shiftLeft, Nat.testBit_two_pow_sub_one] at hi
  simp only [Bool.and_eq_true, decide_eq_true_eq] at hi
  rw [← h, Nat.testBit_shiftLeft, show (16 : Nat) = 2 ^ 4 from rfl, Nat.testBit_mod_two_pow,
    Nat.testBit_shiftRight]
  simp only [hi.1, hi.2, decide_true, Bool.true_and]
  congr 1; omega

theorem kbok_el1_nibble (y n : Nat) (h : (y >>> 36) % 16 = n) :
    KBok 0xf0 (n <<< 4) ((y >>> 32) % 256) := by
  intro i hi
  rw [show (0xf0 : Nat) = (2 ^ 4 - 1) <<< 4 from rfl, Nat.testBit_shiftLeft,
    Nat.testBit_two_pow_sub_one] at hi
  simp only [Bool.and_eq_true, decide_eq_true_eq] at hi
  rw [← h, Nat.testBit_shiftLeft, show (256 : Nat) = 2 ^ 8 from rfl, Nat.testBit_mod_two_pow,
    Nat.testBit_shiftRight, show (16 : Nat) = 2 ^ 4 from rfl, Nat.testBit_mod_two_pow,
    Nat.testBit_shiftRight]
  simp only [hi.1, hi.2, decide_true, Bool.true_and, show i < 8 by omega]
  congr 1; omega

/-! ## Report -/

def showLin (l : Lin) : String :=
  let ts := l.terms.map fun (t, k) =>
    let a := match t with
      | .reg r => s!"{repr r}"
      | .sys r => s!"sys {r}"
      | .load n _ => s!"load{n}"
      | _ => "expr"
    s!"{k.toNat}*{a}"
  String.intercalate " + " (ts ++ [s!"{l.c.toNat}"])

def describe (d : Disj) : String :=
  s!"[{showLin (lin d.a)}] ({d.n} bytes) vs [{showLin (lin d.b)}] ({d.m} bytes)"

def verifyMonitor (image : ByteArray) (symbols : List String) : IO Unit := do
  let img := Image.mk' image (parseSyms symbols)
  let step {α} (what : String) (r : Except String α) : IO α :=
    match r with
    | .ok v => pure v
    | .error m => throw (IO.userError s!"{what}: {m}")
  step "AT_EXEC paths" (checkAtExecSym img)
  let n1 ← step "AT_EXEC execution" (checkAtExec img)
  let g1 ← step "SET_USER_PERM paths" (checkGate img "gl2_pt_set_user_perm" sprrPermEl0 []
    (guardNegations policyNegations))
  let n2 ← step "SET_USER_PERM execution" (checkUserPerm img)
  let g2 ← step "SET_HCR paths" (checkGate img "gl2_pt_set_hcr" hcrEl2 [vbarEl1]
    (guardNegations ([("host_baseline_captured == 0",
      { bytes := (List.range 4).map fun k => ptByte (0x5c + k) 255 0 })] ++ hcrGuestNegations)))
  let n3 ← step "SET_HCR execution" (checkSetHcr img)
  let n4 ← step "T0SZ execution" (checkT0sz img)
  let n5 ← step "VTCR execution" (checkVtcr img)
  let n6 ← step "leaf geometry execution" (checkLeaf img)
  let ds ← step "entry stubs" (checkEntry img)
  let nf ← step "GL1 writers" (checkGl1Writers img (codeRanges symbols))
  IO.println s!"Monitor: AT_EXEC all paths + {n1} runs; SET_USER_PERM {g1} negations + {n2} runs; SET_HCR {g2} negations + {n3} runs"
  IO.println s!"Monitor: T0SZ {n4}, VTCR {n5}, leaf geometry {n6} runs; entry/return/abort stubs on all paths; {nf} C functions free of GL1 return-register writes (+ 2 verified hibernation re-entry windows)"
  IO.println s!"Monitor: entry stub assumed {ds.length} non-stack stores do not alias the GL2 frame (0 in gate/AT_EXEC checks)"

def main (args : List String) : IO Unit := do
  let [bin, nm] := args | throw (IO.userError "expected flat monitor binary and llvm-nm output")
  verifyMonitor (← IO.FS.readBinFile bin) ((← IO.FS.readFile nm).splitOn "\n")

end Sprr.BinVerify
