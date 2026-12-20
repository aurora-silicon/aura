-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-!
A relation fragment of the herdtools7 7.59 AArch64 VMSA model, following
enumerations.cat, aarch64hwreqs.cat and aarch64.cat. Event identifiers are
arbitrary. The graph supplies a candidate execution, including instruction
semantics, translation scope, reads-from and per-location coherence. This
file does not construct these relations from a binary or run herd.

The fragment retains the disjuncts needed for an explicit remote store and
a subsequent explicit inspection or publication. The external visibility
test is a premise on the resulting relation. Irreflexivity of the full
model implies irreflexivity of any subset of its ordered-before edges.
No inference is made about local stores, physical completion of walks,
or the coverage of any concrete TLBI instruction on Apple hardware.
-/
namespace Sprr.TranslationOrder

inductive Kind where
  | read | write | ttdRead | tlbi | fullDSB | other

structure Graph (E : Type) where
  kind : E → Kind
  cpu : E → Nat
  po : E → E → Prop
  rf : E → E → Prop
  co : E → E → Prop
  /-- Translation-intrinsically-before, supplied by instruction semantics. -/
  trIB : E → E → Prop
  invScope : E → E → Prop
  tlbiIS : E → Prop
  nXS : E → Prop
  pteXS : E → Prop
  /-- local-hw-reqs used for pairs whose direction is already fixed. -/
  localReq : E → E → Prop
  /-- True selects TLBI first for an otherwise unordered (TLBI, TTD) pair. -/
  choice : E → E → Bool
  rmw : E → E → Prop
  acq : E → Prop
  rel : E → Prop

variable {E : Type} {g : Graph E} {t removal inv dsb store inspect : E}

def Po (g : Graph E) (x y : E) := g.cpu x = g.cpu y ∧ g.po x y

def ExpMem (g : Graph E) (x : E) := g.kind x = .read ∨ g.kind x = .write

/-- Coherence-after from cos.cat. A read is before a write if its source
    is earlier in coherence order. Comparing loaded bits is insufficient. -/
def Ca (g : Graph E) (x y : E) :=
  (x ≠ y ∧ ∃ w, g.rf w x ∧ g.co w y) ∨ g.co x y

/-- First DSB-ob arm, restricted to explicit accesses and TLBIs. -/
def DsbOb (g : Graph E) (x y : E) :=
  (ExpMem g x ∨ g.kind x = .tlbi) ∧
  (∃ d, Po g x d ∧ g.kind d = .fullDSB ∧ Po g d y) ∧
  (ExpMem g y ∨ g.kind y = .tlbi)

/-- The remote, inner-shareable part of TLBI-Imp_TTD_R-pairs. A full
    DSB follows the TLBI. Exclude nXS operations on XS descriptors. -/
def Pair (g : Graph E) (i r : E) :=
  g.kind i = .tlbi ∧ (∃ d, Po g i d ∧ g.kind d = .fullDSB) ∧
  g.kind r = .ttdRead ∧ g.invScope i r ∧ g.cpu i ≠ g.cpu r ∧
  g.tlbiIS i ∧ ¬(g.nXS i ∧ g.pteXS r)

/-- enumerate-ordered-pairs retains any imposed local direction. Only when
    neither direction is imposed does the enumeration choose one. -/
def After (g : Graph E) (x y : E) :=
  ((Pair g x y ∨ Pair g y x) ∧ g.localReq x y) ∨
  (¬g.localReq x y ∧ ¬g.localReq y x ∧
    ((Pair g x y ∧ g.choice x y = true) ∨ (Pair g y x ∧ g.choice y x = false)))

theorem orientation (pair : Pair g inv t) : After g inv t ∨ After g t inv := by
  by_cases forward : g.localReq inv t
  · exact .inl (.inl ⟨.inl pair, forward⟩)
  by_cases back : g.localReq t inv
  · exact .inr (.inl ⟨.inr pair, back⟩)
  cases pick : g.choice inv t with
  | true => exact .inl (.inr ⟨forward, back, .inl ⟨pair, pick⟩⟩)
  | false => exact .inr (.inr ⟨back, forward, .inr ⟨pair, pick⟩⟩)

/-- TLBI-ca contributes to TTD-obs. -/
def TlbiCa (g : Graph E) (i w : E) :=
  g.kind i = .tlbi ∧
  (∃ r, After g i r ∧ g.kind r = .ttdRead ∧ Ca g r w) ∧ g.kind w = .write

def TtdReadOb (g : Graph E) (r y : E) :=
  ∃ i, After g r i ∧ g.kind i = .tlbi ∧ DsbOb g i y

/-- The remote tr-ib inverse arm of TLBI-ob. -/
def TlbiOb (g : Graph E) (x y : E) :=
  g.cpu x ≠ g.cpu y ∧ ∃ r, g.trIB r x ∧ TtdReadOb g r y

/-- Explicit observation with the identity choice of sca-class?. -/
def ExpObs (g : Graph E) (x y : E) :=
  ExpMem g x ∧ g.cpu x ≠ g.cpu y ∧ (g.rf x y ∨ Ca g x y) ∧ ExpMem g y

inductive Ob (g : Graph E) : E → E → Prop
  | dsb {a b} : DsbOb g a b → Ob g a b
  | tlbiCa {a b} : TlbiCa g a b → Ob g a b
  | tlbiOb {a b} : TlbiOb g a b → Ob g a b
  | expObs {a b} : ExpObs g a b → Ob g a b
  -- Atomic and barrier ordering in aarch64hwreqs.cat.
  | aob {a b} : ExpMem g a → g.rmw a b → ExpMem g b → Ob g a b
  | release {a b} : ExpMem g a → Po g a b → g.kind b = .write → g.rel b → Ob g a b
  | acquire {a b} : g.kind a = .read → g.acq a → Po g a b → ExpMem g b → Ob g a b
  | trans {a b c} : Ob g a b → Ob g b c → Ob g a c

def External (g : Graph E) : Prop := ∀ x, ¬Ob g x x

/-- The old descriptor supplied a writable translation for the store.
    inv is in scope for that read. inspect is an explicit access on the
    invalidating CPU after a full DSB, remote from the store. -/
structure Scenario (g : Graph E) (t removal inv dsb store inspect : E) : Prop where
  descriptor : g.kind t = .ttdRead
  removed : g.kind removal = .write
  oldDescriptor : ∃ src, g.rf src t ∧ g.co src removal
  translates : g.trIB t store
  sameCPU : g.cpu t = g.cpu store
  writes : g.kind store = .write
  remote : g.cpu store ≠ g.cpu inspect
  invalidates : g.kind inv = .tlbi
  covers : g.invScope inv t
  broadcast : g.tlbiIS inv
  xs : ¬(g.nXS inv ∧ g.pteXS t)
  issued : Po g inv dsb
  full : g.kind dsb = .fullDSB
  later : Po g dsb inspect
  access : ExpMem g inspect

theorem in_scope (facts : Scenario g t removal inv dsb store inspect) :
    Pair g inv t := by
  have remote : g.cpu inv ≠ g.cpu t := by
    rw [facts.issued.1, facts.later.1, facts.sameCPU]
    exact Ne.symm facts.remote
  exact ⟨facts.invalidates, ⟨dsb, facts.issued, facts.full⟩, facts.descriptor,
    facts.covers, remote, facts.broadcast, facts.xs⟩

/-- Unmapping and write protection both replace a writable descriptor.
    Derive the from-read edge from the source of the implicit read. -/
theorem descriptor_before_removal (facts : Scenario g t removal inv dsb store inspect) :
    Ca g t removal := by
  have distinct : t ≠ removal := by
    intro same
    have tag := facts.descriptor
    rw [same, facts.removed] at tag
    contradiction
  exact .inl ⟨distinct, facts.oldDescriptor⟩

/-- If the TLBI came first in the chosen pair, TLBI-ca would point
    back to the PTE write that is already ordered before it. -/
theorem read_first (valid : External g)
    (facts : Scenario g t removal inv dsb store inspect) (ordered : Ob g removal inv) :
    After g t inv := by
  rcases orientation (in_scope facts) with first | first
  · have back : TlbiCa g inv removal :=
      ⟨facts.invalidates, ⟨t, first, facts.descriptor, descriptor_before_removal facts⟩,
        facts.removed⟩
    exact (valid removal (ordered.trans (.tlbiCa back))).elim
  · exact first

/-- The removal path may include any number of edges and CPU handoffs. -/
theorem store_before_inspection (valid : External g)
    (facts : Scenario g t removal inv dsb store inspect) (ordered : Ob g removal inv) :
    Ob g store inspect := by
  have fence : DsbOb g inv inspect :=
    ⟨.inr facts.invalidates, ⟨dsb, facts.issued, facts.full, facts.later⟩, .inl facts.access⟩
  have ttd : TtdReadOb g t inspect :=
    ⟨inv, read_first valid facts ordered, facts.invalidates, fence⟩
  exact .tlbiOb ⟨facts.remote, t, facts.translates, ttd⟩

theorem no_stale (valid : External g)
    (facts : Scenario g t removal inv dsb store inspect) (ordered : Ob g removal inv) :
    ¬Ca g inspect store := by
  intro stale
  have back : ExpObs g inspect store :=
    ⟨facts.access, Ne.symm facts.remote, .inr stale, .inr facts.writes⟩
  exact valid store ((store_before_inspection valid facts ordered).trans (.expObs back))

/-- If the inspection read an older write at the same data location, its
    reads-from source followed by coherence order would yield the forbidden
    from-read edge. A later write with the same bits is a different source. -/
theorem no_older_source (valid : External g)
    (facts : Scenario g t removal inv dsb store inspect) (ordered : Ob g removal inv)
    {source : E} (read : g.rf source inspect) : ¬g.co source store := by
  intro older
  have distinct : inspect ≠ store :=
    fun eq => facts.remote (congrArg g.cpu eq.symm)
  exact no_stale valid facts ordered (.inl ⟨distinct, source, read, older⟩)

/-- The local path from removal through a leading full DSB to the TLBI. -/
theorem direct (facts : Scenario g t removal inv dsb store inspect)
    {leading : E} (before : Po g removal leading) (full : g.kind leading = .fullDSB)
    (after : Po g leading inv) : Ob g removal inv :=
  .dsb ⟨.inl (.inr facts.removed), ⟨leading, before, full, after⟩, .inr facts.invalidates⟩

/-- GL2Walk. The post-invalidation access publishes a flag. A remote
    observer reads that flag and executes a full DSB before the attempted
    store. A successful store through the old descriptor would close an
    ordered-before cycle. The fault type is checked separately in herd. -/
theorem no_store_after_publication (valid : External g)
    {publish observed barrier : E}
    (facts : Scenario g t removal inv dsb store publish) (ordered : Ob g removal inv)
    (flag : g.kind publish = .write) (read : g.kind observed = .read)
    (seen : g.rf publish observed) (before : Po g observed barrier)
    (full : g.kind barrier = .fullDSB) (after : Po g barrier store) : False := by
  have remote : g.cpu publish ≠ g.cpu observed := by
    rw [before.1, after.1]
    exact Ne.symm facts.remote
  have rf : Ob g publish observed := .expObs ⟨.inr flag, remote, .inl seen, .inl read⟩
  have fence : Ob g observed store :=
    .dsb ⟨.inl (.inl read), ⟨barrier, before, full, after⟩, .inl (.inr facts.writes)⟩
  exact valid store ((store_before_inspection valid facts ordered).trans (rf.trans fence))

end Sprr.TranslationOrder
