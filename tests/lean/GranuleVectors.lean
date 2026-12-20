-- SPDX-License-Identifier: GPL-2.0-only
import VTCR
import TCR

/-! Rows for the host adapter, one tag per helper. Each row holds the
    inputs and the expected results in decimal; a rejected value reports
    zero for every derived field.

    V vtcr ok level pages                  gl2_pt_validate_vtcr
    G granule level t0sz valid             gl2_pt_t0sz_valid_for_granule
    B tableType level pte ok pa size nframes  gl2_pt_decode_leaf_geom
    C pinned active rootLevel hasRoot tcr ok  gl2_pt_set_tcr, FULL mode -/
namespace Sprr.GranuleVectors

abbrev Word := BitVec 64

private def emitV (v : Word) : IO Unit :=
  match VTCR.validate v with
  | some (l, p) => IO.println s!"V {v.toNat} 1 {l} {p}"
  | none => IO.println s!"V {v.toNat} 0 0 0"

/-- Every SL0, T0SZ, TG0 and PS combination on inner shareable write-back
    attributes, then every single bit flipped in four accepted values:
    the 48-bit L1 layout, 16 L2 root pages, the smallest L3 space and a
    value without RES1 or attributes. -/
def vtcrVectors : IO Unit := do
  for sl0 in [:4] do
    for t0sz in [:64] do
      for tg0 in [:4] do
        for ps in [:8] do
          emitV (0x80003500 ||| BitVec.ofNat 64 t0sz ||| (BitVec.ofNat 64 sl0 <<< 6) |||
            (BitVec.ofNat 64 tg0 <<< 14) ||| (BitVec.ofNat 64 ps <<< 16))
  for base in [0x8005b590#64, 0x8005b558, 0x8005b530, 0x8090] do
    for i in [:64] do
      emitV (base ^^^ (1#64 <<< i))

def t0szVectors : IO Unit := do
  for g in [:4] do
    for l in [:5] do
      for t in [:65] do
        IO.println s!"G {g} {l} {t} {(TCR.t0szValidForGranule g l t).toNat}"

private def emitB (tableType level : Nat) (pte : Word) : IO Unit :=
  match TCR.decodeLeafGeom tableType level pte with
  | some (pa, size, n) =>
    IO.println s!"B {tableType} {level} {pte.toNat} 1 {pa.toNat} {size.toNat} {n.toNat}"
  | none => IO.println s!"B {tableType} {level} {pte.toNat} 0 0 0 0"

/-- L3 pages and L2 blocks of each granule, each unchanged and with every
    single bit flipped: the type bit, CONTIG, OA bits [49:48] and the low
    OA bits that misalign a block are all among the flips. Every value is
    tried as each table type and at every level. -/
def leafGeomVectors : IO Unit := do
  let leaves : List Word := [
    0x006000000205c403,  -- 16 KiB page
    0x0060000002000401,  -- 16 KiB L2 32 MiB block
    0x006000000205d403,  -- 4 KiB page, not 16 KiB aligned
    0x0060000000200401,  -- 4 KiB L2 2 MiB block
    0x0060000002050403,  -- 64 KiB page
    0x0060000020000401]  -- 64 KiB L2 512 MiB block
  for tableType in [1, TCR.frameUser4K, TCR.frameUser64K] do
    for level in [:5] do
      for pte in leaves do
        emitB tableType level pte
        for i in [:64] do
          emitB tableType level (pte ^^^ (1#64 <<< i))

/-- Pinned granules 0..3 (3 is unknown and selects 16 KiB), each live
    granule, so that a 16 KiB live TG0 after an EPD0=1 request meets a 4 or
    64 KiB pin, every root level, with and without a root, both EPD0
    values, all four TG0 values and the T0SZ boundaries of each granule. -/
def tcrGateVectors : IO Unit := do
  let t0szs := [0, 15, 16, 17, 21, 22, 24, 25, 27, 28, 33, 34, 35, 38, 39, 40, 48, 49, 63]
  for pinned in [:4] do
    for active in [:3] do
      for level in [:5] do
        for hasRoot in [false, true] do
          let cpu : TCR.Cpu := ⟨pinned, active, if hasRoot then 0x40000 else 0, level, 0⟩
          for epd0 in [0#64, TCR.epd0] do
            for tg0 in [:4] do
              for t in t0szs do
                let tcr := epd0 ||| (BitVec.ofNat 64 tg0 <<< 14) ||| BitVec.ofNat 64 t
                let ok := (TCR.setTcrFullGate cpu tcr).isSome
                IO.println s!"C {pinned} {active} {level} {hasRoot.toNat} {tcr.toNat} {ok.toNat}"

def all : IO Unit := do
  vtcrVectors
  t0szVectors
  leafGeomVectors
  tcrGateVectors

end Sprr.GranuleVectors
