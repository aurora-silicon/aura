-- SPDX-License-Identifier: GPL-2.0-only
import HCR
import Walk
import Regimes
import ReleaseOrder

/-!
Compose the 16 KiB walk with the AArch64 remote-observation theorem.
The execution supplies the register baseline and history, descriptor
provenance, actual instruction events and their program order. It must
also implement the specified tag scope. The post image is a reference
view at revocation, not a claim of an atomic snapshot by the walker.
-/
namespace Sprr.Revocation

open Barriers TranslationOrder

variable {E : Type} {g : Graph E}

/-- The descriptor writes under consideration must precede the leading
    DSB on the issuing CPU, directly or via the frame-word handoff. -/
inductive Prior (g : Graph E) (write leading : E) : Prop
  | direct : Po g write leading → Prior g write leading
  | handoff {r w} : ReleaseOrder.Transfer g write r w → Po g w leading → Prior g write leading

/-- Actual execution of the two full barriers and the relevant TLBI.
    This is a correspondence obligation for an executed instruction
    window. Merely finding the bytes in the binary cannot establish it. -/
structure Issued (g : Graph E) (leading inv trailing : E) : Prop where
  leadingFull : g.kind leading = .fullDSB
  before : Po g leading inv
  invalidate : g.kind inv = .tlbi
  broadcast : g.tlbiIS inv
  fullAttr : ¬ g.nXS inv
  after : Po g inv trailing
  trailingFull : g.kind trailing = .fullDSB

theorem ordered {leading inv trailing write : E} (issued : Issued g leading inv trailing)
    (removed : g.kind write = .write) (prior : Prior g write leading) : Ob g write inv := by
  cases prior with
  | direct po =>
    exact .dsb ⟨.inl (.inr removed), ⟨leading, po, issued.leadingFull, issued.before⟩,
      .inr issued.invalidate⟩
  | handoff t po =>
    exact ReleaseOrder.removal_tlbi t po issued.leadingFull issued.before issued.invalidate

/-- A descriptor supplied by a cached walk may be older than the image.
    A translation-relevant difference must be accounted for by a write
    in coherence order. An arbitrary later change does not suffice. -/
structure Displaced (g : Graph E) (r : Walk.Read E) (leading store : E) : Prop where
  implicitRead : g.kind r.event = .ttdRead
  sameCPU : g.cpu r.event = g.cpu store
  used : g.trIB r.event store
  source : ∃ old write, g.rf old r.event ∧ g.co old write ∧
    g.kind write = .write ∧ Prior g write leading

/-- Both TGE settings are possible during a schedule. Use the actual
    E2H bit of the modeled current register, including temporary values. -/
def context (issuer security : Nat) (domain : Nat → Nat) (h : HCR.Word) : Regimes.Context :=
  ⟨issuer, domain, security, h[34], h[27]⟩

/-- Scope and delivery are separate. The first two premises identify the
    tag on the issuing CPU's domain. The last is the required implementation
    of the architectural scope for an executed broadcast. -/
structure Delivery (g : Graph E) (c : Regimes.Context) (words : List Nat)
    (leading trailing : E) (r : Walk.Read E) : Prop where
  tag : ∃ t : Regimes.Tag, t.cpu = g.cpu r.event ∧ t.level = r.level ∧
    t.regime = .hostS1 ∧ Regimes.Relevant c t ∧
    ∀ op, some op ∈ words.map decode → Regimes.Targets c t op →
      ∃ inv, g.cpu inv = c.issuer ∧ Issued g leading inv trailing ∧ g.invScope inv r.event

/-- A remote store using a revoked writable walk cannot be missed by
    inspection at the same data location. More precisely, its inspection
    source cannot be a coherence predecessor of the store. -/
theorem inspect {q : Walk.Query} {reads : List (Walk.Read E)}
    {target : Walk.Word} {post : Walk.Word → Walk.Word}
    {baseline : Option HCR.Word} {observed host : HCR.Word} (events : List HCR.Event)
    {words : List Nat} {leading trailing store probe src : E}
    {security : Nat} {domain : Nat → Nat}
    (valid : External g) (armed : HCR.arm baseline observed = some host)
    (code : classify words = some .broadcast)
    (walk : Walk.Writable q reads target) (revoked : ¬Walk.Maps q post target)
    (accounted : ∀ r ∈ reads,
      Walk.effect q.el1 q.va r.level r.word ≠ Walk.effect q.el1 q.va r.level (post r.addr) →
      Displaced g r leading store ∧
      Delivery g (context (g.cpu probe) security domain (HCR.run host events).current)
        words leading trailing r)
    (remote : g.cpu store ≠ g.cpu probe) (writes : g.kind store = .write)
    (later : Po g trailing probe) (readsData : g.kind probe = .read) (read : g.rf src probe) :
    ¬g.co src store := by
  obtain ⟨r, mem, diff⟩ := Walk.changed_effect walk revoked
  obtain ⟨d, delivery⟩ := accounted r mem diff
  obtain ⟨tag, _, _, _, relevant, execute⟩ := delivery.tag
  have vhe := HCR.schedule_e2h host events ((HCR.arm_iff _ _ _).mp armed).2.1
  obtain ⟨op, member, hit⟩ := Regimes.broadcast code vhe relevant
  obtain ⟨inv, _, issued, scope⟩ := execute op member hit
  obtain ⟨old, write, rf, co, removed, prior⟩ := d.source
  have facts : Scenario g r.event write inv trailing store probe :=
    ⟨d.implicitRead, removed, ⟨old, rf, co⟩, d.used, d.sameCPU, writes, remote,
     issued.invalidate, scope, issued.broadcast, fun xs => issued.fullAttr xs.1,
     issued.after, issued.trailingFull, later, .inl readsData⟩
  exact no_older_source valid facts (ordered issued removed prior) read

end Sprr.Revocation
