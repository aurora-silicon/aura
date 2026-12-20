-- SPDX-License-Identifier: GPL-2.0-only
import Std

/-! Packed frame records in gl2_pt_core.h. Types 0 and 2 have wide counts.
    Type 5 shares one count between four sub-tables. All other tags use
    the standard layout. No assumption about the contents of other fields. -/
namespace Sprr.RefCounts

abbrev Word := BitVec 64

def wide (fr : Word) : Bool := (fr &&& 15) == 0 || (fr &&& 15) == 2

def limit (fr : Word) : Word :=
  if wide fr then 0x001fffffffffffff
  else if fr &&& 15 = 5 then 0x3fff else 0x1ffffff

def offset (fr : Word) : BitVec 6 := if fr &&& 15 = 5 then 22 else 11

def read (fr : Word) : Word :=
  (fr &&& (limit fr <<< offset fr)) >>> offset fr

def write (fr n : Word) : Word :=
  (fr &&& ~~~(limit fr <<< offset fr)) ||| ((n &&& limit fr) <<< offset fr)

-- Independent description of the bits outside the counter, including locks.
def metadata (fr : Word) : Word :=
  if wide fr then fr &&& 0x7ff
  else if fr &&& 15 = 5 then fr &&& 0xfffffff0003fffff
  else fr &&& 0xfffffff0000007ff

theorem update (fr n : Word) :
    metadata (write fr n) = metadata fr ∧
    limit (write fr n) = limit fr ∧
    read (write fr n) = n &&& limit fr ∧
    write fr (read fr) = fr := by
  unfold metadata read write limit offset wide
  bv_decide

theorem bounded (fr n : Word) (h : n ≤ limit fr) :
    read (write fr n) = n := by
  rw [(update fr n).2.2.1]
  unfold limit wide at *
  bv_decide

theorem rollback (fr : Word) (h : read fr < limit fr) :
    let acquired := write fr (read fr + 1)
    read acquired = read fr + 1 ∧ write acquired (read acquired - 1) = fr := by
  dsimp only
  have inc := bounded fr (read fr + 1) (by bv_decide)
  rw [inc, BitVec.add_sub_cancel]
  refine ⟨rfl, ?_⟩
  unfold write read limit offset wide
  bv_decide

end Sprr.RefCounts
