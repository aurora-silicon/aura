#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
Build-time worst-case stack-depth checker for the GL2 page-table monitor blob.

Reads compiler-emitted -fstack-usage (.su) files and disassembly of
build/gl2_ptmon_blob.elf, rejects any dynamic/unbounded stack frames, computes
worst-case call-chain stack depth from gl2_ftpm_entry, gl2_ftpm_reset_entry,
and gl2_ftpm_abort (including known indirect callback edges), and fails the
build if any entry exceeds --max-bytes (default: 3072 B out of the 4096 B
un-guarded per-CPU GL2 stack).
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

# Known indirect function-pointer edges inside gl2_ptmon_blob.elf that do not
# appear as direct `bl <sym>` instructions in disassembly.
KNOWN_INDIRECT_EDGES = {
    "gl2_pt_approve_exec": ["ftpm_scan_exec_page"],
    "gl2_pt_arm_cpu": ["ftpm_arm_gxf_hw"],
    "gl2_pt_cpu_reset_enter": ["ftpm_arm_gxf_hw"],
}

# Fixed assembly entry-frame bytes pushed before calling C dispatch/handlers.
ENTRY_FRAMES = {
    "gl2_ftpm_dispatch": ("gl2_ftpm_entry", 208),
    "gl2_ftpm_preos_dispatch": ("gl2_ftpm_preos_entry", 128),
    "gl2_ftpm_ak_init_dispatch": ("gl2_ftpm_ak_init_entry", 128),
    "gl2_ftpm_reset_dispatch": ("gl2_ftpm_reset_entry", 128),
    "gl2_ftpm_abort_cleanup": ("gl2_ftpm_abort", 208),
}


def parse_su_files(su_paths):
    frames = {}
    dynamic = []
    for p in su_paths:
        text = Path(p).read_text(encoding="utf-8")
        for line in text.splitlines():
            line = line.strip()
            if not line:
                continue
            parts = line.split("\t")
            if len(parts) < 3:
                continue
            loc_sym, size_s, kind = parts[0], parts[1], parts[2]
            sym = loc_sym.rsplit(":", 1)[-1]
            size = int(size_s)
            if kind != "static":
                dynamic.append((sym, size, kind, str(p)))
            # Keep max if a static symbol name appears in multiple TUs.
            if sym not in frames or size > frames[sym]:
                frames[sym] = size
    return frames, dynamic


def parse_call_graph(objdump_bin, elf_path):
    out = subprocess.check_output(
        [objdump_bin, "-d", str(elf_path)],
        text=True,
        stderr=subprocess.STDOUT,
    )
    func_re = re.compile(r"^([0-9a-fA-F]+)\s+<([^>]+)>:")
    # Match direct calls (`bl`) and cross-function tail jumps (`b`, `b.<cc>`,
    # `cbz`, `cbnz`, `tbz`, `tbnz`) with exact target address and `<sym>`.
    call_re = re.compile(
        r"\t(?:bl|b(?:\.[a-z]{2})?|cbn?z|tbn?z)\t.*?\b(?:0x)?([0-9a-fA-F]+)\s+<([^>+]+)>$"
    )
    # Match any indirect call or branch (including pointer-authenticated forms).
    indirect_re = re.compile(r"\t(blr|br)(?:a[ab]z?)?\t([xw]\d+|lr|xzr)\b")
    # Track compiler intra-function switch jump tables (`adr xR, <cur+...>`
    # followed by `add xR, xR, ...` then `br xR`) so genuine switch tables are
    # distinguished from indirect tail-calls.
    adr_jt_re = re.compile(r"\tadr\t(x\d+),\s*0x[0-9a-fA-F]+\s+<([^>+]+)\+0x[0-9a-fA-F]+>")
    add_jt_re = re.compile(r"\tadd\t(x\d+),\s*(x\d+),")
    dst_reg_re = re.compile(r"\t[a-z][a-z0-9.]*\t([xw]\d+),")
    # Track stack allocations in asm / OUTLINED_FUNCTION_* helpers without .su:
    # both `sub sp, sp, #N` and pre-index `stp/str ..., [sp, #-N]!`, balanced
    # against `add sp, sp, #N` and post-index `ldp/ldr ..., [sp], #N`.
    sub_sp_re = re.compile(r"\tsub\tsp,\s*sp,\s*#(0x[0-9a-fA-F]+|\d+)")
    pre_sp_re = re.compile(r"\t(?:stp|str[bh]?)\t.*\[sp,\s*#-(0x[0-9a-fA-F]+|\d+)\]!")
    add_sp_re = re.compile(r"\tadd\tsp,\s*sp,\s*#(0x[0-9a-fA-F]+|\d+)")
    post_sp_re = re.compile(r"\t(?:ldp|ldr[bh]?)\t.*\[sp\],\s*#(0x[0-9a-fA-F]+|\d+)")

    lines = out.splitlines()
    # Disambiguate local symbols that share a name across TUs (for example
    # Clang's per-object OUTLINED_FUNCTION_* stubs) by keying them by address.
    name_addrs = {}
    for line in lines:
        m = func_re.match(line)
        if m:
            addr = int(m.group(1), 16)
            name = m.group(2)
            name_addrs.setdefault(name, set()).add(addr)
    dup_names = {name for name, addrs in name_addrs.items() if len(addrs) > 1}

    def sym_key(addr, name):
        return f"{name}@0x{addr:x}" if name in dup_names else name

    cur = None
    cur_name = None
    edges = {}
    asm_frames = {}
    unknown_indirect = []
    sp_depth = 0
    adr_regs = set()
    jt_regs = set()

    for line in lines:
        m = func_re.match(line)
        if m:
            cur_name = m.group(2)
            cur = sym_key(int(m.group(1), 16), cur_name)
            edges.setdefault(cur, set())
            asm_frames.setdefault(cur, 0)
            sp_depth = 0
            adr_regs = set()
            jt_regs = set()
            continue
        if cur is None:
            continue

        sm = sub_sp_re.search(line)
        if sm:
            sp_depth += int(sm.group(1), 0)
            if sp_depth > asm_frames[cur]:
                asm_frames[cur] = sp_depth
        pm = pre_sp_re.search(line)
        if pm:
            sp_depth += int(pm.group(1), 0)
            if sp_depth > asm_frames[cur]:
                asm_frames[cur] = sp_depth
        am = add_sp_re.search(line)
        if am:
            sp_depth = max(0, sp_depth - int(am.group(1), 0))
        lm = post_sp_re.search(line)
        if lm:
            sp_depth = max(0, sp_depth - int(lm.group(1), 0))

        im = indirect_re.search(line)
        if im:
            op, reg = im.group(1), im.group(2)
            if op == "blr":
                if cur not in KNOWN_INDIRECT_EDGES:
                    unknown_indirect.append((cur, line.strip()))
                adr_regs.clear()
                jt_regs.clear()
            else:
                if reg not in jt_regs and cur not in KNOWN_INDIRECT_EDGES:
                    unknown_indirect.append((cur, line.strip()))
            continue

        # Update intra-function jump-table register tracking.
        am_jt = adr_jt_re.search(line)
        if am_jt and am_jt.group(2) == cur_name:
            adr_regs.add(am_jt.group(1))
            jt_regs.discard(am_jt.group(1))
        else:
            add_jt = add_jt_re.search(line)
            if add_jt and add_jt.group(1) == add_jt.group(2) and add_jt.group(1) in adr_regs:
                jt_regs.add(add_jt.group(1))
            else:
                dm = dst_reg_re.search(line)
                if dm:
                    dreg = "x" + dm.group(1)[1:]
                    adr_regs.discard(dreg)
                    jt_regs.discard(dreg)

        cm = call_re.search(line)
        if cm:
            tgt_addr = int(cm.group(1), 16)
            tgt_name = cm.group(2)
            tgt = sym_key(tgt_addr, tgt_name)
            if "\tbl\t" in line:
                adr_regs.clear()
                jt_regs.clear()
            if tgt != cur and not tgt_name.startswith(".L"):
                edges[cur].add(tgt)

    for src, tgts in KNOWN_INDIRECT_EDGES.items():
        if src in edges:
            for t in tgts:
                if t in edges:
                    edges[src].add(t)

    return edges, asm_frames, unknown_indirect


def compute_worst_depth(start, frames, asm_frames, edges, memo, visiting):
    if start in memo:
        return memo[start]
    if start in visiting:
        # Recursion is forbidden in the monitor; treat cycle as fatal.
        raise RuntimeError(f"recursion detected in monitor call graph at {start}")
    visiting.add(start)
    own = frames.get(start, asm_frames.get(start, 0))
    best_child = 0
    best_chain = []
    for callee in sorted(edges.get(start, ())):
        if callee not in frames and callee not in asm_frames:
            continue
        c_depth, c_chain = compute_worst_depth(
            callee, frames, asm_frames, edges, memo, visiting
        )
        if c_depth > best_child:
            best_child = c_depth
            best_chain = c_chain
    visiting.remove(start)
    res = (own + best_child, [(start, own)] + best_chain)
    memo[start] = res
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", required=True, help="Path to resident ELF")
    ap.add_argument("--objdump", default="llvm-objdump", help="Disassembler binary")
    ap.add_argument("--max-bytes", type=int, default=3072, help="Global max stack depth")
    ap.add_argument("--max-pt-bytes", type=int, default=2048, help="Max PT-op stack depth")
    ap.add_argument("--report", action="store_true", help="Print full per-op breakdown")
    ap.add_argument("su_files", nargs="+", help=".su stack-usage files")
    ap.add_argument("--standalone", action="store_true", help="Check the fTPM-only entry frames")
    args = ap.parse_args()

    entries = ENTRY_FRAMES.copy()
    if args.standalone:
        del entries["gl2_ftpm_reset_dispatch"]
        entries["gl2_ftpm_dispatch"] = ("gl2_ftpm_entry", 144)
        entries["gl2_ftpm_abort_cleanup"] = ("gl2_ftpm_abort", 144)
    dispatch_bytes = entries["gl2_ftpm_dispatch"][1]

    frames, dynamic = parse_su_files(args.su_files)
    if dynamic:
        for sym, size, kind, path in dynamic:
            print(
                f"ERROR: non-static stack frame in {sym} ({size} B, {kind}) from {path}",
                file=sys.stderr,
            )
        return 1

    edges, asm_frames, unknown_indirect = parse_call_graph(args.objdump, args.elf)
    if unknown_indirect:
        for fn, insn in unknown_indirect:
            print(
                f"ERROR: unknown indirect call/branch in {fn} (not in KNOWN_INDIRECT_EDGES): {insn}",
                file=sys.stderr,
            )
        return 1
    memo = {}
    visiting = set()

    overall_max = 0
    overall_chain = []
    pt_max = 0
    pt_chain = []

    for root_fn, (entry_name, entry_bytes) in entries.items():
        if root_fn not in edges:
            print(f"ERROR: entry symbol {root_fn} missing from {args.elf}", file=sys.stderr)
            return 1
        depth, chain = compute_worst_depth(root_fn, frames, asm_frames, edges, memo, visiting)
        total = entry_bytes + depth
        full_chain = [(entry_name, entry_bytes)] + chain
        if total > overall_max:
            overall_max = total
            overall_chain = full_chain

    # Also compute per-op breakdown for every direct callee of gl2_ftpm_dispatch
    # (and gl2_pt_dispatch_service if not inlined).
    disp_own = frames.get("gl2_ftpm_dispatch", 0)
    per_op = []
    op_sources = set(edges.get("gl2_ftpm_dispatch", ()))
    if "gl2_pt_dispatch_service" in op_sources:
        svc_own = frames.get("gl2_pt_dispatch_service", 0)
        for callee in edges.get("gl2_pt_dispatch_service", ()):
            d, c = compute_worst_depth(callee, frames, asm_frames, edges, memo, visiting)
            total = dispatch_bytes + disp_own + svc_own + d
            per_op.append((total, callee, [("gl2_ftpm_entry", dispatch_bytes), ("gl2_ftpm_dispatch", disp_own), ("gl2_pt_dispatch_service", svc_own)] + c))
    for callee in sorted(op_sources):
        if callee == "gl2_pt_dispatch_service":
            continue
        if callee not in frames and callee not in asm_frames:
            continue
        d, c = compute_worst_depth(callee, frames, asm_frames, edges, memo, visiting)
        total = dispatch_bytes + disp_own + d
        per_op.append((total, callee, [("gl2_ftpm_entry", dispatch_bytes), ("gl2_ftpm_dispatch", disp_own)] + c))

    per_op.sort(key=lambda x: (-x[0], x[1]))
    for total, callee, chain in per_op:
        if callee.startswith("gl2_pt_") and total > pt_max:
            pt_max = total
            pt_chain = chain

    def fmt_chain(ch):
        return " -> ".join(f"{n}({b})" for n, b in ch)

    if args.report:
        print(f"GL2 monitor stack depth report (limit: {args.max_bytes} B total, {args.max_pt_bytes} B PT ops / 4096 B stack):")
        for total, callee, chain in per_op:
            if callee.startswith("gl2_pt_") or callee.startswith("ftpm_"):
                print(f"  {total:4d} B  {callee:34s}  {fmt_chain(chain)}")
        for root_fn in ("gl2_ftpm_preos_dispatch", "gl2_ftpm_reset_dispatch", "gl2_ftpm_abort_cleanup"):
            if root_fn not in entries:
                continue
            entry_name, entry_bytes = entries[root_fn]
            d, c = memo[root_fn]
            print(f"  {entry_bytes + d:4d} B  {root_fn:34s}  {fmt_chain([(entry_name, entry_bytes)] + c)}")

    if overall_max > args.max_bytes:
        print(
            f"ERROR: GL2 monitor worst-case stack depth {overall_max} B exceeds limit {args.max_bytes} B:\n"
            f"  {fmt_chain(overall_chain)}",
            file=sys.stderr,
        )
        return 1

    if pt_max > args.max_pt_bytes:
        print(
            f"ERROR: GL2 PT-op worst-case stack depth {pt_max} B exceeds limit {args.max_pt_bytes} B:\n"
            f"  {fmt_chain(pt_chain)}",
            file=sys.stderr,
        )
        return 1

    print(
        f"  STACK {args.elf}: max {overall_max} B / 4096 B "
        f"(PT max {pt_max} B, limit {args.max_bytes} B; 0 dynamic frames)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
