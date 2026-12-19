-- SPDX-License-Identifier: GPL-2.0-only
import TranslationOrder

/-!
External frame handoff in the same AArch64 execution graph as the
translation proof. A successful CAS contributes separate read and write
events. The execution must supply the actual RMW and external reads-from
edges. Equality of values alone does not identify the source of a read.
-/
namespace Sprr.ReleaseOrder

open TranslationOrder

variable {E : Type} {g : Graph E}

structure AtomicPair (g : Graph E) (r w : E) : Prop where
  input : g.kind r = .read
  output : g.kind w = .write
  rmw : g.rmw r w

/-- Concrete external reads-from edges interleaved with successful RMW
    pairs. Intermediate CAS operations may be relaxed. -/
inductive Relay (g : Graph E) : E → E → Prop
  | direct {w r} : g.rf w r → g.cpu w ≠ g.cpu r → Relay g w r
  | via {w r next last} : g.rf w r → g.cpu w ≠ g.cpu r → AtomicPair g r next →
      Relay g next last → Relay g w last

theorem relay_order {w r : E} (path : Relay g w r)
    (src : g.kind w = .write) (dst : g.kind r = .read) : Ob g w r := by
  induction path with
  | direct rf ext => exact .expObs ⟨.inr src, ext, .inl rf, .inl dst⟩
  | via rf ext pair _ ih =>
    have first := Ob.expObs (g := g) ⟨.inr src, ext, .inl rf, .inl pair.input⟩
    have through := Ob.aob (.inl pair.input) pair.rmw (.inr pair.output)
    exact first.trans (through.trans (ih pair.output dst))

/-- PTE write by SWPAL or STR, producer CASL, frame communication,
    and consumer CASA. Each reads-from hop here crosses CPUs. -/
structure Transfer (g : Graph E) (removal lockR lockW : E) : Prop where
  write : g.kind removal = .write
  producer : ∃ r w, AtomicPair g r w ∧ g.rel w ∧ Po g removal w ∧ Relay g w lockR
  consumer : AtomicPair g lockR lockW
  acquire : g.acq lockR

theorem removal_lock {removal r w : E}
    (t : Transfer g removal r w) : Ob g removal r := by
  obtain ⟨_, out, pair, rel, po, path⟩ := t.producer
  have first : Ob g removal out := .release (.inr t.write) po pair.output rel
  exact first.trans (relay_order path pair.output t.consumer.input)

/-- The CASA read-to-write edge is atomic-ordered-before. The leading
    DSB then orders its write before the TLBI. This path does not need
    the acquire annotation on the lock read. -/
theorem removal_tlbi {removal inv r w leading : E}
    (t : Transfer g removal r w) (before : Po g w leading)
    (full : g.kind leading = .fullDSB) (after : Po g leading inv)
    (invalidate : g.kind inv = .tlbi) : Ob g removal inv := by
  have paired : Ob g r w := .aob (.inl t.consumer.input) t.consumer.rmw (.inr t.consumer.output)
  have fence : Ob g w inv :=
    .dsb ⟨.inl (.inr t.consumer.output), ⟨leading, before, full, after⟩, .inr invalidate⟩
  exact (removal_lock t).trans (paired.trans fence)

/-- The ordinary-memory probe uses the acquire arm of barrier ordering. -/
theorem no_stale_load (valid : External g) {removal r w load : E}
    (t : Transfer g removal r w) (po : Po g r load)
    (read : g.kind load = .read) (ext : g.cpu load ≠ g.cpu removal) :
    ¬ Ca g load removal := by
  intro stale
  have access : Ob g r load := .acquire t.consumer.input t.acquire po (.inl read)
  have back : Ob g load removal := .expObs ⟨.inl read, ext, .inr stale, .inr t.write⟩
  exact valid removal ((removal_lock t).trans (access.trans back))

/-- GL2Remote. An inspection after a cross-CPU release, type lock and
    broadcast cannot read a coherence predecessor of the translated store. -/
theorem remote_inspection (valid : External g)
    {ttd removal inv dsb store inspect r w leading source : E}
    (t : Transfer g removal r w) (before : Po g w leading)
    (full : g.kind leading = .fullDSB) (after : Po g leading inv)
    (facts : Scenario g ttd removal inv dsb store inspect) (read : g.rf source inspect) :
    ¬ g.co source store :=
  no_older_source valid facts (removal_tlbi t before full after facts.invalidates) read

end Sprr.ReleaseOrder
