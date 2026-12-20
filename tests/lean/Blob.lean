-- SPDX-License-Identifier: GPL-2.0-only
import Barriers
import BinVerify

/-!
Check the linked little-endian monitor at the symbol offsets reported by
llvm-nm. gl2_ftpm.ld starts the flat image at zero. No disassembly text or
source-level instruction names are used. The first pass checks TLBI windows
and LSE handoff opcodes statically across selected functions; the second
calls `BinVerify.verifyMonitor` to run AArch64 symbolic path checks and
concrete binary execution on the critical stubs and pure gate functions.
-/
open Sprr.Barriers

private def readWord (b : ByteArray) (i : Nat) : Nat :=
  b[i]!.toNat + (b[i+1]!.toNat <<< 8) + (b[i+2]!.toNat <<< 16) + (b[i+3]!.toNat <<< 24)

private def body (image : ByteArray) (symbols : List String) (name : String) :
    IO (Array Nat) := do
  for line in symbols do
    let [addr, size, kind, sym] := line.splitOn " " | continue
    unless sym == name && (kind == "t" || kind == "T") do continue
    let some base := addr.toNat? | break
    let some len := size.toNat? | break
    unless base % 4 == 0 && len % 4 == 0 && len > 0 && base + len ≤ image.size do break
    return (Array.range (len / 4)).map fun i => readWord image (base + 4 * i)
  throw (IO.userError s!"Missing or invalid monitor symbol {name}")

/-- Check each ALLE2, ALLE2IS and ALLE1IS, including orphan second halves.
    Reject any other TLBI in these functions (SYS with CRn = 8). -/
private def windows (name : String) (words : Array Nat) (scope : Scope) : IO Nat := do
  let mut count := 0
  for i in [:words.size] do
    let w := words[i]!
    unless w &&& 0xfff8f000 == 0xd5088000 do continue
    let offset := if decode w == some .alle1is then 2 else 1
    let start := i - offset
    let block := (words.extract start (start + (required scope).length)).toList
    unless i ≥ offset && classify block == some scope do
      throw (IO.userError s!"{name} instruction {i}: invalid {repr scope} TLBI window {block}")
    if offset == 1 then count := count + 1
  if count == 0 then throw (IO.userError s!"{name}: missing {repr scope} TLBI")
  return count

-- Mask only Rs, Rn and Rt. Require an actual read destination for acquire.
private def atom (words : Array Nat) (opcode : Nat) (destShift : Nat) : Bool :=
  words.any fun w => w &&& 0xffe0fc00 == opcode && (w >>> destShift) &&& 31 != 31

def main (args : List String) : IO Unit := do
  let [bin, nm] := args | throw (IO.userError "expected flat monitor binary and llvm-nm output")
  let image ← IO.FS.readBinFile bin
  let symbols := (← IO.FS.readFile nm).splitOn "\n"
  let get := body image symbols
  let mut globalCount := 0
  for name in ["gl2_pt_activate_and_adopt", "gl2_pt_retype", "gl2_pt_retype_to_user_4k",
               "gl2_pt_retype_to_user_64k", "gl2_pt_approve_exec", "gl2_pt_arm_cpu",
               "gl2_pt_cpu_reset_enter"] do
    let words ← get name
    let count ← windows name words .broadcast
    -- Clang 18 and 23 emit four distinct RETYPE windows.
    -- Fail closed if a whole site disappears, even with no orphan TLBI.
    if name == "gl2_pt_retype" && count < 4 then
      throw (IO.userError s!"{name}: expected at least four broadcast sites, got {count}")
    globalCount := globalCount + count
    if name == "gl2_pt_retype" || name == "gl2_pt_approve_exec" then
      unless atom words 0xc8e07c00 16 && words.contains 0xd5033bbf do
        throw (IO.userError s!"{name}: expected CASA X and DMB ISH")
  let mut localCount := 0
  for name in ["gl2_pt_switch_user_root_ctx", "gl2_pt_prepare_sleep_ex"] do
    localCount := localCount + (← windows name (← get name) .localOnly)
  unless atom (← get "gl2_pt_xchg_entry") 0xf8e08000 0 do
    throw (IO.userError "gl2_pt_xchg_entry: expected SWPAL X")
  unless atom (← get "gl2_pt_release_frame_ref") 0xc8a0fc00 16 do
    throw (IO.userError "gl2_pt_release_frame_ref: expected CASL X")
  IO.println s!"Monitor: {globalCount} broadcast and {localCount} local TLBI windows, LSE handoff opcodes present"
  Sprr.BinVerify.verifyMonitor image symbols
