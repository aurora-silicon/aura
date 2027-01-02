# SPDX-License-Identifier: GPL-2.0-only
"""Differential equivalence and proxy-invalidation tests for the lazy ADT end-offset index."""

from pathlib import Path
import platform
import subprocess
import pytest


@pytest.mark.parametrize("opt", [[], ["-O"]], ids=["debug", "release"])
def test_adt_index_equivalence_and_invalidation(tmp_path, opt):
    repo = Path(__file__).resolve().parents[2]
    adt_rs = str(repo / "rust/src/adt.rs")
    initdata = (repo / "rust/src/gpu/initdata.rs").read_text()
    gpu_policy = initdata[initdata.index("fn is_studio("):initdata.index("fn chip_hwcfg(")]
    harness = f'''
#![allow(non_camel_case_types)]

use std::ffi::{{c_void, CString}};
use std::alloc::{{GlobalAlloc, Layout, System}};
use std::cell::Cell;

thread_local! {{ static ALLOCATIONS: Cell<usize> = const {{ Cell::new(0) }}; }}
struct CountingAllocator;
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;
unsafe impl GlobalAlloc for CountingAllocator {{
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {{
        ALLOCATIONS.with(|n| n.set(n.get() + 1));
        System.alloc(layout)
    }}
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {{
        System.dealloc(ptr, layout)
    }}
}}

type c_size_t = usize;

#[path = "{adt_rs}"]
mod parser;
use parser::ADTNode;
{gpu_policy}

#[no_mangle]
static mut adt: *const c_void = std::ptr::null();
static mut ADT_SIZE: u32 = 0;
static NESTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
static PROBE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[no_mangle]
extern "C" fn adt_get_size() -> u32 {{
    if NESTED.swap(false, std::sync::atomic::Ordering::Relaxed) {{
        assert!(parser::adt_index_proxy_enter(), "outer proxy must still exclude the index");
        unsafe {{ parser::adt_index_proxy_exit(); }}
    }}
    if PROBE.swap(false, std::sync::atomic::Ordering::Relaxed) {{
        assert!(!parser::adt_index_proxy_enter(), "proxy admitted during index build");
        assert_eq!(parser::adt_proxy_write_begin(), -1);
    }}
    unsafe {{ ADT_SIZE }}
}}

static REMOTE_BUSY: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
extern "C" fn pending_remote_call() -> bool {{
    REMOTE_BUSY.load(std::sync::atomic::Ordering::Acquire)
}}

struct Node {{
    props: Vec<(&'static str, Vec<u8>)>,
    children: Vec<Node>,
}}

fn node(name: &str, mut props: Vec<(&'static str, Vec<u8>)>, children: Vec<Node>) -> Node {{
    let mut v = name.as_bytes().to_vec();
    v.push(0);
    props.insert(0, ("name", v));
    Node {{ props, children }}
}}

fn emit(blob: &mut Vec<u8>, n: &Node, offsets: &mut Vec<i32>) {{
    offsets.push(blob.len() as i32);
    blob.extend_from_slice(&(n.props.len() as u32).to_le_bytes());
    blob.extend_from_slice(&(n.children.len() as u32).to_le_bytes());
    for (name, val) in &n.props {{
        let start = blob.len();
        blob.resize(start + 36, 0);
        blob[start..start + name.len()].copy_from_slice(name.as_bytes());
        blob[start + 32..start + 36].copy_from_slice(&(val.len() as u32).to_le_bytes());
        blob.extend_from_slice(val);
        while blob.len() % 4 != 0 {{
            blob.push(0);
        }}
    }}
    for c in &n.children {{
        emit(blob, c, offsets);
    }}
}}

fn build_blob(root: &Node) -> (Vec<u8>, Vec<i32>) {{
    let mut bytes = Vec::new();
    let mut offsets = Vec::new();
    emit(&mut bytes, root, &mut offsets);
    (bytes, offsets)
}}

fn install_in(buf: &mut [u32], bytes: &[u8]) {{
    assert!(buf.len() * 4 >= bytes.len());
    unsafe {{
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf.as_mut_ptr() as *mut u8, bytes.len());
        adt = buf.as_ptr().cast();
        ADT_SIZE = bytes.len() as u32;
    }}
}}

fn c(s: &str) -> CString {{
    CString::new(s).unwrap()
}}

fn main() {{
    // 1. Multi-branch tree with prefix/unit-address siblings and last-node boundary.
    let tree_a = node("device-tree", vec![("compatible", b"J274AP\\0test-board\\0test-boats\\0".to_vec())], vec![
        node("cpus", vec![], vec![
            node("cpu0", vec![("reg", vec![0, 0, 0, 0])], vec![]),
            node("cpu1", vec![("reg", vec![1, 0, 0, 0])], vec![]),
        ]),
        node("arm-io", vec![], vec![
            node("dcp@0", vec![("pad", vec![0xaa; 64])], vec![
                node("iop-dcp-nub", vec![("flag", vec![1, 0, 0, 0])], vec![]),
            ]),
            node("dcpext0", vec![], vec![]),
            node("avd0", vec![("id", vec![7, 0, 0, 0])], vec![]),
        ]),
        node("chosen", vec![("tag", b"aaaa\\0".to_vec())], vec![]),
    ]);
    let (bytes_a, offs_a) = build_blob(&tree_a);
    let mut backing_a = vec![0u32; bytes_a.len().div_ceil(4) + 64];
    install_in(&mut backing_a, &bytes_a);

    let queries = [
        "/", "/cpus", "/cpus/cpu0", "/cpus/cpu1", "/arm-io",
        "/arm-io/dcp", "/arm-io/dcp@0", "/arm-io/dcp/iop-dcp-nub",
        "/arm-io/dcpext0", "/arm-io/avd0", "/chosen",
        "/missing", "/arm-io/missing", "/chosen/missing",
    ];

    unsafe {{
        assert!(parser::adt_index_proxy_enter());
        let walk_sibs: Vec<i32> = offs_a.iter().map(|&o| parser::adt_next_sibling_offset(adt, o)).collect();
        let walk_paths: Vec<i32> = queries.iter().map(|q| parser::adt_path_offset(adt, c(q).as_ptr())).collect();
        let walk_traces: Vec<(i32, [i32; 8])> = queries.iter().map(|q| {{
            let mut tr = [0i32; 8];
            let r = parser::adt_path_offset_trace(adt, c(q).as_ptr(), tr.as_mut_ptr());
            (r, tr)
        }}).collect();

        parser::adt_index_proxy_exit();
        PROBE.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = parser::adt_path_offset(adt, c("/chosen").as_ptr());
        let idx_sibs: Vec<i32> = offs_a.iter().map(|&o| parser::adt_next_sibling_offset(adt, o)).collect();
        let idx_paths: Vec<i32> = queries.iter().map(|q| parser::adt_path_offset(adt, c(q).as_ptr())).collect();
        let idx_traces: Vec<(i32, [i32; 8])> = queries.iter().map(|q| {{
            let mut tr = [0i32; 8];
            let r = parser::adt_path_offset_trace(adt, c(q).as_ptr(), tr.as_mut_ptr());
            (r, tr)
        }}).collect();

        std::thread::scope(|scope| {{
            for _ in 0..4 {{
                scope.spawn(|| {{
                    for _ in 0..500 {{
                        assert_eq!(parser::adt_path_offset(adt, c("/chosen").as_ptr()), *offs_a.last().unwrap());
                    }}
                }});
            }}
        }});
        assert_eq!(walk_sibs, idx_sibs);
        assert_eq!(walk_paths, idx_paths);
        assert_eq!(walk_traces, idx_traces);
        // Root and last node both return BadOffset (-4) for next_sibling.
        assert_eq!(idx_sibs[0], -4);
        assert_eq!(*idx_sibs.last().unwrap(), -4);

        // The UUID reader holds its node across both property accesses. The GPU
        // retains its trace separately and obtains registers after path lookup.
        let mut trace = [None; 8];
        let chosen = parser::ADTNode::from_path_trace("/chosen", Some(&mut trace)).unwrap();
        assert!(parser::adt_index_proxy_enter());
        let tag = chosen.named_prop("tag").unwrap();
        assert_eq!(parser::adt_proxy_write_begin(), -1);
        assert_eq!(tag.str().unwrap(), "aaaa");
        drop(chosen);
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        assert!(parser::ADTNode::root().is_err());
        assert!(parser::get_reg_container(&trace, "reg", 0).is_err());
        parser::adt_proxy_memwrite_end();
        parser::adt_index_proxy_exit();

        // Force concurrent first lookups through the native API, counting only
        // allocations made by compatible() itself on each calling thread.
        let rendezvous = std::sync::Barrier::new(12);
        std::thread::scope(|scope| {{
            for i in 0..12 {{
                let barrier = &rendezvous;
                scope.spawn(move || {{
                    let root = parser::ADTNode::root().unwrap();
                    barrier.wait();
                    let before = ALLOCATIONS.with(Cell::get);
                    let model = root.compatible(1 + i % 2);
                    let after = ALLOCATIONS.with(Cell::get);
                    assert_eq!(model, Some(if i % 2 == 0 {{ "test-board" }} else {{ "test-boats" }}));
                    assert_eq!(after, before, "native model lookup entered the allocator");
                }});
            }}
        }});
        let root = ADTNode::root().unwrap();
        let model = root.compatible(1).unwrap();
        assert_eq!(parser::adt_proxy_write_begin(), -1);
        assert_eq!(model, "test-board");
        let captured = gpu_base_pstate(&root);
        assert_eq!(captured, 3);
        drop(root);
        assert_eq!(parser::adt_proxy_dispatch_begin(), 2);
        assert_eq!(parser::adt_proxy_dispatch_begin(), 3);
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        assert!(parser::ADTNode::root().is_err());
        parser::adt_proxy_memwrite_end();
        let retained = parser::ADTNode::from_path("/chosen").unwrap();
        assert!(std::thread::spawn(|| parser::ADTNode::root().is_err()).join().unwrap());
        assert_eq!(parser::adt_proxy_write_begin(), -1);
        parser::adt_proxy_dispatch_end();
        assert_eq!(parser::adt_proxy_write_begin(), -1);
        drop(retained);
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        parser::adt_proxy_memwrite_end();
        // An ACK or wait timeout can precede a late write on the remote CPU.
        assert_eq!(parser::adt_proxy_dispatch_begin(), 2);
        REMOTE_BUSY.store(true, std::sync::atomic::Ordering::Release);
        parser::adt_proxy_track_smp(pending_remote_call);
        parser::adt_proxy_dispatch_end();
        assert!(parser::ADTNode::root().is_err());
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        parser::adt_proxy_memwrite_end();
        assert_eq!(parser::adt_proxy_dispatch_begin(), -1);
        REMOTE_BUSY.store(false, std::sync::atomic::Ordering::Release);
        assert!(parser::ADTNode::root().is_ok());
        let start = adt as usize;
        assert!(parser::adt_proxy_dma_allowed(start - 4096, 4096));
        assert!(!parser::adt_proxy_dma_allowed(start - 4095, 4096));
        assert!(!parser::adt_proxy_dma_allowed(start + bytes_a.len() - 1, 4096));
        assert!(parser::adt_proxy_dma_allowed(start + bytes_a.len(), 4096));
        assert!(!parser::adt_proxy_dma_allowed(usize::MAX - 4, 4096));
        assert!(!parser::adt_proxy_dma_allowed(start ^ (1usize << 40), 4096));

        // 2. Same-size in-place setprop preserves index validity and updates live reads.
        let chosen_off = parser::adt_path_offset(adt, c("/chosen").as_ptr());
        assert!(chosen_off > 0);
        let new_tag = b"bbbb\\0";
        assert_eq!(
            parser::adt_setprop(adt, chosen_off, c("tag").as_ptr(), new_tag.as_ptr().cast(), 5),
            5
        );
        let mut out = [0u8; 5];
        assert_eq!(
            parser::adt_getprop_copy(adt, chosen_off, c("tag").as_ptr(), out.as_mut_ptr().cast(), 5),
            5
        );
        assert_eq!(&out, new_tag);

        // 3. Equal-length structural replacement at the SAME base address & size
        //    under proxy-disable/invalidate discipline must never use stale offsets.
        let tree_b = node("device-tree", vec![("compatible", b"J474AP\\0next-board\\0next-boats\\0".to_vec())], vec![
            node("chosen", vec![("tag", b"zzzz\\0".to_vec())], vec![]),
            node("arm-io", vec![], vec![
                node("avd0", vec![("id", vec![9, 0, 0, 0])], vec![]),
                node("dcp@0", vec![("pad", vec![0xbb; 64])], vec![
                    node("iop-dcp-nub", vec![("flag", vec![2, 0, 0, 0])], vec![]),
                ]),
                node("dcpext0", vec![], vec![]),
            ]),
            node("cpus", vec![], vec![
                node("cpu0", vec![("reg", vec![0, 0, 0, 0])], vec![]),
                node("cpu1", vec![("reg", vec![1, 0, 0, 0])], vec![]),
            ]),
        ]);
        let (bytes_b, _) = build_blob(&tree_b);
        assert_eq!(bytes_a.len(), bytes_b.len());

        assert!(parser::adt_index_proxy_enter());
        assert!(parser::adt_index_proxy_enter());
        parser::adt_index_proxy_exit();
        NESTED.store(true, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(parser::adt_path_offset(adt, c("/chosen").as_ptr()), chosen_off);
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        assert_eq!(parser::adt_check_header(adt), -15);
        assert_eq!(parser::adt_path_offset(adt, c("/chosen").as_ptr()), -15);
        install_in(&mut backing_a, &bytes_b);
        parser::adt_proxy_memwrite_end();

        assert_eq!(captured, 3);
        assert_eq!(gpu_base_pstate(&ADTNode::root().unwrap()), 1);
        assert_eq!(parser::ADTNode::root().unwrap().compatible(1), Some("next-board"));
        assert_eq!(parser::ADTNode::root().unwrap().compatible(0), Some("J474AP"));
        // Lookups during proxy control (index disabled) see tree_b.
        let b_chosen_proxy = parser::adt_path_offset(adt, c("/chosen").as_ptr());
        assert!(b_chosen_proxy > 0 && b_chosen_proxy != chosen_off);
        parser::adt_index_proxy_exit();
        // Lookups after proxy exits rebuild the index for tree_b.
        assert_eq!(parser::adt_path_offset(adt, c("/chosen").as_ptr()), b_chosen_proxy);
        assert_eq!(
            parser::adt_path_offset(adt, c("/arm-io/avd0").as_ptr()),
            {{
                assert!(parser::adt_index_proxy_enter());
                let w = parser::adt_path_offset(adt, c("/arm-io/avd0").as_ptr());
                parser::adt_index_proxy_exit();
                w
            }}
        );

        // 4. Relocating the tree to a new base address automatically invalidates & rebuilds.
        let mut backing_reloc = vec![0u32; bytes_a.len().div_ceil(4) + 64];
        install_in(&mut backing_reloc, &bytes_a);
        assert_eq!(parser::adt_path_offset(adt, c("/chosen").as_ptr()), chosen_off);

        // 4b. Hiding a node's "name" property key in place (as host harnesses do)
        //     must immediately hide the node instead of returning a stale cached name.
        let avd_off = parser::adt_path_offset(adt, c("/arm-io/avd0").as_ptr());
        assert!(avd_off > 0);
        let name_prop = parser::adt_get_property(adt, avd_off, c("name").as_ptr()) as *mut u8;
        assert!(!name_prop.is_null());
        *name_prop = b'_';
        assert_eq!(parser::adt_path_offset(adt, c("/arm-io/avd0").as_ptr()), -1);
        *name_prop = b'n';
        assert_eq!(parser::adt_path_offset(adt, c("/arm-io/avd0").as_ptr()), avd_off);

        // 5. Partial-error discard: valid early sibling precedes a template-bit/malformed sibling.
        let (mut bad_bytes, _) = build_blob(&node("device-tree", vec![], vec![
            node("good", vec![("v", vec![1, 2, 3, 4])], vec![]),
            node("bad", vec![("tpl", vec![0, 0, 0, 0])], vec![]),
            node("after", vec![], vec![]),
        ]));
        // Set bit 31 (template marker) on "tpl" property size to mimic raw restore blobs.
        let tpl_pos = bad_bytes.windows(4).position(|w| w == b"tpl\\0").unwrap();
        let sz_word = u32::from_le_bytes(bad_bytes[tpl_pos + 32..tpl_pos + 36].try_into().unwrap());
        bad_bytes[tpl_pos + 32..tpl_pos + 36].copy_from_slice(&(sz_word | 0x8000_0000).to_le_bytes());

        let mut backing_bad = vec![0u32; bad_bytes.len().div_ceil(4) + 16];
        install_in(&mut backing_bad, &bad_bytes);
        assert!(parser::adt_index_proxy_enter());
        let w_good = parser::adt_path_offset(adt, c("/good").as_ptr());
        let w_after = parser::adt_path_offset(adt, c("/after").as_ptr());
        parser::adt_index_proxy_exit();
        let i_good = parser::adt_path_offset(adt, c("/good").as_ptr());
        let i_after = parser::adt_path_offset(adt, c("/after").as_ptr());
        assert!(w_good > 0);
        assert_eq!(w_good, i_good);
        assert_eq!(w_after, -4);
        assert_eq!(i_after, w_after);

        // Replace the tree at the same address with more distinct models than
        // the old 384-byte pool could retain. Only the first compatible counts.
        for i in 0..128 {{
            let other = format!("test-{{i:03}}");
            for (model, studio, state) in [
                (other.as_str(), false, 5), ("J274AP", false, 3), ("J474sAP", false, 3),
                ("J375cAP", true, 5), ("J475cAP", true, 5),
            ] {{
                let compatible = format!("{{model}}\\0J375cAP\\0J274AP\\0").into_bytes();
                let (bytes, _) = build_blob(&node("device-tree", vec![("compatible", compatible)],
                    vec![node("sgx", vec![("gpu-perf-base-pstate", 5u32.to_le_bytes().to_vec())],
                              vec![])]));
                assert!(parser::adt_index_proxy_enter());
                assert_eq!(parser::adt_proxy_write_begin(), 1);
                install_in(&mut backing_a, &bytes);
                parser::adt_proxy_memwrite_end();
                parser::adt_index_proxy_exit();
                let sgx = ADTNode::from_path("/sgx").unwrap();
                let before = ALLOCATIONS.with(Cell::get);
                assert_eq!(ADTNode::root().unwrap().compatible(0), Some(model));
                assert_eq!(is_studio(), studio);
                assert_eq!(gpu_base_pstate(&sgx), state);
                assert_eq!(ALLOCATIONS.with(Cell::get), before);
            }}
        }}
    }}
}}
'''
    src = tmp_path / "adt_index_equiv.rs"
    src.write_text(harness)
    binary = tmp_path / "adt_index_equiv"
    subprocess.run(
        ["rustc", "--edition=2021", *opt, "-A", "warnings", str(src), "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)


def lease_enum(repo):
    header = (repo / "src/adt.h").read_text()
    start = header.index("enum adt_proxy_lease {")
    return header[start:header.index("};", start) + 2] + "\n"


def test_proxy_exception_read_error_releases_session(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    src = (repo / "src/uartproxy.c").read_text()
    # Compile the entire request loop, using a device whose first read fails.
    wire = src[src.index("#define REQ_SIZE"):src.index("static bool uartproxy_sync_iodev")]
    loop = src[src.index("#define CHECKSUM_INIT"):src.index("void uartproxy_send_event")]
    harness = lease_enum(repo) + r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* macOS <stdio.h> makes snprintf a fortify macro, which breaks utils.h's prototype. */
#undef snprintf
#include "proxy.h"
#include "uartproxy.h"
#undef printf
#ifndef SZ_4K
#define SZ_4K 4096
#endif
static unsigned sessions, reads;
#ifndef MAX_CPUS
#define MAX_CPUS 32
#endif
static bool smp_has_pending_calls(void) { return false; }
static bool mmu_coherent(void) { return true; }
static int smp_id(void) { return 0; }
#define is_boot_cpu() 1
static void adt_proxy_track_smp(bool (*probe)(void)) { assert(!probe()); }
static int adt_proxy_call_begin(bool (*probe)(void)) { (void)probe; abort(); }
static int adt_proxy_dispatch_begin(void) { abort(); }
static int adt_proxy_guest_begin(void) { abort(); }
static int adt_proxy_submit_begin(void) { abort(); }
static void adt_proxy_guest_resume(void) { __builtin_abort(); }
static void adt_proxy_submit_end(void) { abort(); }
static void adt_proxy_dispatch_end(void) { abort(); }
static bool adt_proxy_dma_allowed(u64 addr, u64 len) { return false; }
static int adt_proxy_write_begin(void) { abort(); }
static void adt_proxy_memwrite_end(void) { abort(); }
static bool adt_index_proxy_enter(void) { ++sessions; return true; }
static void adt_index_proxy_exit(void) { assert(sessions); --sessions; }
static int exc_guard, exc_count;
enum { GUARD_RETURN, GUARD_OFF, GUARD_SKIP };
#define usb_cdc_poll() ((void)0)
#define usb_cdc_owns_carrier() false
#define iodev_get_usage(x) 0
#define iodev_can_read(x) 0
#define iodev_handle_events(x) ((void)0)
#define iodev_read(...) (++reads, 0)
#define iodev_write(...) ((void)0)
#define iodev_write_atomic(...) ((void)0)
#define iodev_queue(...) ((void)0)
#define iodev_flush(x) ((void)0)
#define iodev_lock(x) ((void)0)
#define iodev_unlock(x) ((void)0)
#define wdt_host_attached() ((void)0)
#define proxy_process(...) 0
#undef write8
#define write8(a,v) ((void)0)
#undef sysop
#define sysop(x) ((void)0)
''' + wire + loop + r'''
int main(void) {
    struct uartproxy_msg_start start = {0};
    assert(adt_index_proxy_enter());
    assert(uartproxy_run(&start) == -1 && reads == 1 && sessions == 1);
    adt_index_proxy_exit();
    assert(sessions == 0);
}
'''
    binary = tmp_path / "proxy-read-error"
    subprocess.run(["cc", "-std=gnu11", "-I", str(repo / "src"), "-x", "c", "-", "-o", str(binary)],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_proxy_memory_commands_take_exclusive_lease(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    src = (repo / "src/uartproxy.c").read_text()
    dispatch = src[src.index("static int proxy_request_write_lease("):src.index("int uartproxy_run(struct")]
    branch = src[src.index("case REQ_PROXY:", src.index("int uartproxy_run(struct")):src.index("case REQ_MEMREAD:")]
    cleanup = src[src.index("if (adt_write == ADT_PROXY_WRITE)"):src.index('sysop("dsb sy");', src.index("if (adt_write == ADT_PROXY_WRITE)"))]
    harness = lease_enum(repo) + r'''
#include <assert.h>
#include <stdio.h>
#include "proxy.h"
#undef printf
#ifndef SZ_4K
#define SZ_4K 4096
#endif
enum { REQ_PROXY = 1, ST_XFRERR = -3 };
static int held, busy, calls;
#ifndef MAX_CPUS
#define MAX_CPUS 32
#endif
static bool smp_has_pending_calls(void) { return false; }
static void adt_proxy_track_smp(bool (*probe)(void)) { assert(!probe()); }
static int adt_proxy_dispatch_begin(void) { if (busy) return -1; assert(!held); return held = 2; }
static int adt_proxy_call_begin(bool (*probe)(void)) { assert(probe == smp_has_pending_calls); return adt_proxy_dispatch_begin(); }
static int adt_proxy_guest_begin(void) { return adt_proxy_dispatch_begin(); }
static int adt_proxy_submit_begin(void) { if (busy) return -1; assert(!held); return held = 4; }
static void adt_proxy_guest_resume(void) { __builtin_abort(); }
static void adt_proxy_submit_end(void) { assert(held == 4); held = 0; }
static void adt_proxy_dispatch_end(void) { assert(held == 2); held = 0; }
static bool adt_proxy_dma_allowed(u64 addr, u64 len) { assert(held); return addr != 0; }
static int adt_proxy_write_begin(void) { if (busy) return -1; assert(!held); return held = 1; }
static void adt_proxy_memwrite_end(void) { assert(held); held = 0; }
static int proxy_process_stub(ProxyRequest *p, ProxyReply *r) { assert(held); calls++; return 1; }
#define proxy_process proxy_process_stub
''' + dispatch + r'''
static void check(unsigned op) {
    struct { ProxyRequest prequest; unsigned type; } request = {.prequest.opcode = op, .type = REQ_PROXY};
    struct { ProxyReply preply; int status; } reply = {0};
    int ret = 0, running = 1, adt_write = 0;
    request.prequest.args[2] = 4096;
    request.prequest.args[3] = 4096;
    int previous = calls;
    switch (request.type) {
''' + branch + r'''
    }
''' + cleanup + r'''
    assert(!held);
    if (busy) assert(calls == previous && running && (reply.status == ST_XFRERR || reply.preply.status == S_ERROR));
    else assert(calls == previous + 1 && !running);
}
int main(void) {
    unsigned ops[] = {
        P_WRITE64, P_WRITE32, P_WRITE16, P_WRITE8, P_SET64, P_SET32, P_SET16, P_SET8,
        P_CLEAR64, P_CLEAR32, P_CLEAR16, P_CLEAR8, P_MASK64, P_MASK32, P_MASK16, P_MASK8,
        P_WRITEREAD64, P_WRITEREAD32, P_WRITEREAD16, P_WRITEREAD8,
        P_MEMCPY64, P_MEMCPY32, P_MEMCPY16, P_MEMCPY8, P_MEMSET64, P_MEMSET32, P_MEMSET16, P_MEMSET8,
        P_DC_ZVA, P_GET_SIMD_STATE, P_XZDEC, P_GZDEC, P_IODEV_READ, P_FB_UNBLIT, P_HV_TRANSLATE, P_READ_GIGALOCKER,
        P_TUNABLES_APPLY_LOCAL_ADDR, P_TUNABLES_APPLY_GLOBAL, P_KBOOT_PREPARE_DT, P_NVME_READ,
        P_DART_MAP, P_CALL, P_SMP_CALL, P_SMP_CALL_SYNC, 0xdeadbeef
    };
    for (busy = 0; busy <= 1; ++busy)
        for (unsigned i = 0; i < sizeof(ops) / sizeof(*ops); ++i) check(ops[i]);
}
'''
    binary = tmp_path / "proxy-write-lease"
    subprocess.run(["cc", "-std=gnu11", "-I", str(repo / "src"), "-x", "c", "-", "-o", str(binary)],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_native_property_cannot_escape_its_node(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    src = tmp_path / "escaped.rs"
    src.write_text(f'''#![allow(non_camel_case_types)]
type c_size_t = usize;
#[path = "{repo}/rust/src/adt.rs"] mod parser;
fn escaped() -> Result<&'static str, parser::AdtError> {{
    let node = parser::ADTNode::from_path("/chosen")?;
    node.named_prop("tag")?.str()
}}
''')
    proc = subprocess.run(["rustc", "--edition=2021", "--crate-type=lib", "--emit=metadata",
                           "-A", "warnings", str(src), "-o", str(tmp_path / "escape.rmeta")],
                          text=True, capture_output=True)
    assert proc.returncode and "E0515" in proc.stderr and "node" in proc.stderr


def test_bulk_write_holds_lease_through_transfer_errors(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    src = (repo / "src/uartproxy.c").read_text()
    case = src[src.index("case REQ_MEMWRITE:"):src.index("default:", src.index("case REQ_MEMWRITE:"))]
    cleanup = src[src.index("if (adt_write == ADT_PROXY_WRITE)"):src.index('sysop("dsb sy");', src.index("if (adt_write == ADT_PROXY_WRITE)"))]
    harness = lease_enum(repo) + r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
typedef uint32_t u32;
enum { REQ_MEMWRITE, ST_XFRERR = -3, GUARD_SKIP, GUARD_OFF, DATA_END_SENTINEL = 99 };
enum { SUCCESS, BUSY, PROBE, SHORT, CHECKSUM, SENTINEL };
static int mode, held, probes, reads, exc_count, exc_guard, disable_data_csums = 1;
static int adt_proxy_write_begin(void) { assert(!held); return mode == BUSY ? -1 : (held = 1); }
static void adt_proxy_memwrite_end(void) { assert(held); held = 0; }
static void adt_proxy_dispatch_end(void) { assert(0); }
static void adt_proxy_guest_resume(void) { __builtin_abort(); }
static void adt_proxy_submit_end(void) { assert(0); }
static void write8(uintptr_t addr, int v) { assert(held); ++probes; exc_count = mode == PROBE; }
static size_t iodev_read(int dev, void *out, size_t len) {
    assert(held); ++reads;
    if (reads == 2) *(u32 *)out = mode == SENTINEL ? 0 : DATA_END_SENTINEL;
    return mode == SHORT ? len - 1 : len;
}
static u32 data_checksum(void *ptr, size_t size) { assert(held); return mode == CHECKSUM ? 1 : 0; }
static void run(void) {
    char target[8];
    struct { struct { uintptr_t addr; size_t size; u32 dchecksum; } mrequest; } request = {
        .mrequest = {(uintptr_t)target, sizeof(target), 0}
    };
    struct { int status; struct { u32 dchecksum; } mreply; } reply = {0};
    int iodev = 0, adt_write = 0; size_t bytes; u32 checksum_val;
    reads = probes = 0;
    switch (REQ_MEMWRITE) {
''' + case + r'''
    }
''' + cleanup + r'''
    assert(!held && reply.status == (mode == SUCCESS ? 0 : ST_XFRERR));
    assert(probes == (mode == BUSY ? 0 : 2));
    assert(reads == ((mode == BUSY || mode == PROBE) ? 0 :
                     (mode == SUCCESS || mode == SENTINEL) ? 2 : 1));
}
int main(void) { for (mode = SUCCESS; mode <= SENTINEL; ++mode) run(); }
'''
    binary = tmp_path / "bulk-write-lease"
    subprocess.run(["cc", "-std=gnu11", "-x", "c", "-", "-o", str(binary)],
                   input=harness, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_parallel_cpu_submissions_hold_readers_until_last_completion(tmp_path):
    run_parallel_requests(tmp_path, "submissions")


@pytest.mark.parametrize("sequence", ["framebuffer", "boot-cpu", "local-call", "watchdog"])
def test_proxy_dispatch_with_smp_workers(tmp_path, sequence):
    run_parallel_requests(tmp_path, sequence)


def run_parallel_requests(tmp_path, sequence):
    repo = Path(__file__).resolve().parents[2]
    src = (repo / "src/uartproxy.c").read_text()
    classifier = src[src.index("static int proxy_request_write_lease("):src.index("int uartproxy_run(struct")]
    branch = src[src.index("case REQ_PROXY:", src.index("int uartproxy_run(struct")):src.index("case REQ_MEMREAD:")]
    cleanup = src[src.index("if (adt_write == ADT_PROXY_WRITE)"):src.index('sysop("dsb sy");', src.index("if (adt_write == ADT_PROXY_WRITE)"))]
    harness = r'''
#include <assert.h>
#include <stdatomic.h>
#include "adt.h"
#include "iodev.h"
#include "proxy.h"
#undef printf
#define printf(...) ((void)0)
#ifndef MAX_CPUS
#define MAX_CPUS 32
#endif
#ifndef SZ_4K
#define SZ_4K 4096
#endif
enum { REQ_PROXY, ST_XFRERR = -3 };
static atomic_uint workers;
static bool smp_has_pending_calls(void) { return atomic_load(&workers) != 0; }
void spawn_worker(unsigned cpu) { atomic_fetch_or(&workers, 1u << cpu); }
void complete(unsigned cpu) { atomic_fetch_and(&workers, ~(1u << cpu)); }
extern void guest_exceptions(void);
extern void synchronous_exception(void);
extern void boot_callback(unsigned mode);
static unsigned framebuffer_usage = 1;
static unsigned guest_entries;
static int submit(ProxyRequest *p, ProxyReply *r) {
    switch (p->opcode) {
        case P_IODEV_SET_USAGE:
            assert(p->args[0] == IODEV_FB);
            framebuffer_usage = p->args[1];
            break;
        case P_CALL: boot_callback((unsigned)p->args[0]); break;
        case P_SMP_WAIT:
            if (atomic_load(&workers) & (1u << p->args[0])) r->status = S_ERROR;
            break;
        case P_HV_WDT_START: atomic_fetch_or(&workers, 1u << p->args[0]); break;
        case P_HV_START:
            guest_entries++;
            if (p->args[0] == 0) guest_exceptions();
            break;
        case P_SMP_CALL_SYNC: synchronous_exception(); break;
        case P_SMP_CALL:
        case P_HV_START_SECONDARY:
            atomic_fetch_or(&workers, 1u << p->args[0]);
            if (p->args[0] == 7 && p->args[1]) r->status = S_ERROR; /* ACK timeout */
            break;
    }
    return 0;
}
#define proxy_process submit
''' + classifier + r'''
static int request_args(unsigned op, unsigned cpu, unsigned arg1) {
    struct { ProxyRequest prequest; unsigned type; } request = {.prequest.opcode = op, .type = REQ_PROXY};
    struct { ProxyReply preply; int status; } reply = {0};
    request.prequest.args[0] = cpu;
    request.prequest.args[1] = arg1;
    int ret = 0, running = 1, adt_write = 0;
    switch (request.type) {
''' + branch + r'''
    }
''' + cleanup + r'''
    return reply.preply.status;
}
static int request_cpu(unsigned op, unsigned cpu) { return request_args(op, cpu, 0); }
int ack_timeout(void) { return request_args(P_SMP_CALL, 7, 1); }
int set_fb_usage(void) { return request_cpu(P_IODEV_SET_USAGE, IODEV_FB); }
int usage(void) { return framebuffer_usage; }
int boot_call(void) { return request_cpu(P_CALL, 0); }
int boot_call_mode(unsigned mode) { return request_cpu(P_CALL, mode); }
int wait_cpu(unsigned cpu) { return request_cpu(P_SMP_WAIT, cpu); }
int watchdog(void) { return request_cpu(P_HV_WDT_START, 2); }
int primary_guest(void) { return request_cpu(P_HV_START, 1); }
int entries(void) { return guest_entries; }
int worker(unsigned cpu) { return request_cpu(P_SMP_CALL, cpu); }
int call_sync(void) { return request_cpu(P_SMP_CALL_SYNC, 1); }
int guest(void) { return request_cpu(P_HV_START, 0); }
int secondary(unsigned cpu) { return request_cpu(P_HV_START_SECONDARY, cpu); }
int chip(void) { return request_cpu(P_GET_CHIPID, 0); }
int rvbar(void) { return request_cpu(P_READ64, 0); }
'''
    obj = tmp_path / "requests.o"
    # GCC's outline atomics call helpers in libgcc, which rustc does not link.
    no_outline = ["-mno-outline-atomics"] if platform.machine() in ("aarch64", "arm64") else []
    subprocess.run(["cc", "-std=gnu11", "-I", str(repo / "src"), "-x", "c", "-", "-c", *no_outline, "-o", str(obj)],
                   input=harness, text=True, check=True)
    rust = tmp_path / "parallel.rs"
    rust.write_text(f'''#![allow(non_camel_case_types)]
type c_size_t = usize;
#[path = "{repo}/rust/src/adt.rs"] mod parser;
#[repr(align(4))] struct Header([u8; 48]);
static TREE: Header = {{ let mut bytes = [0; 48]; bytes[0] = 1; bytes[8] = 110; bytes[9] = 97; bytes[10] = 109; bytes[11] = 101; bytes[40] = 2; bytes[44] = b'r'; Header(bytes) }};
#[no_mangle] static mut adt: *const u8 = TREE.0.as_ptr();
#[no_mangle] extern "C" fn adt_get_size() -> u32 {{ 48 }}
extern "C" {{
    fn worker(cpu: u32) -> i32; fn call_sync() -> i32;
    fn ack_timeout() -> i32; fn set_fb_usage() -> i32; fn usage() -> i32;
    fn boot_call() -> i32; fn boot_call_mode(mode: u32) -> i32; fn wait_cpu(cpu: u32) -> i32; fn watchdog() -> i32;
    fn primary_guest() -> i32; fn entries() -> i32;
    fn guest() -> i32; fn secondary(cpu: u32) -> i32;
    fn chip() -> i32; fn rvbar() -> i32; fn spawn_worker(cpu: u32); fn complete(cpu: u32);
}}
#[no_mangle] extern "C" fn guest_exceptions() {{
    assert!(parser::ADTNode::root().is_ok()); // primary guest setup reads /cpus
    // An ordinary nested service may retain a C property pointer between
    // its ADT calls. A different CPU must not submit until the service exits.
    assert_eq!(parser::adt_proxy_dispatch_begin(), 5);
    assert_ne!(std::thread::spawn(|| unsafe {{ worker(4) }}).join().unwrap(), 0);
    unsafe {{ parser::adt_proxy_guest_resume() }};
    assert_eq!(unsafe {{ secondary(1) }}, 0);
    std::thread::spawn(|| unsafe {{
        assert!(parser::ADTNode::root().is_err());
        assert_eq!(rvbar(), 0);
        assert_eq!(secondary(2), 0);
        // The exception proxy writes back the guest context before resuming.
        assert_eq!(parser::adt_proxy_write_begin(), 1);
        parser::adt_proxy_memwrite_end();
    }}).join().unwrap();
    unsafe {{ complete(2); complete(1); }}
    // Nested P_CALL inside a guest upgrades GUEST -> DISPATCH, tracks
    // in-callback worker submission immediately, and keeps reads refused after
    // resuming GUEST until the worker completes.
    assert_eq!(unsafe {{ boot_call_mode(2) }}, 0);
    assert!(parser::ADTNode::root().is_err());
    unsafe {{ complete(3); }}
    assert!(parser::ADTNode::root().is_ok());
}}
#[no_mangle] extern "C" fn synchronous_exception() {{
    assert!(parser::ADTNode::root().is_err());
    assert_eq!(std::thread::spawn(|| unsafe {{ worker(6) }}).join().unwrap(), 0);
}}
static BOOT_ENTRIES: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
#[no_mangle] extern "C" fn boot_callback(mode: u32) {{
    BOOT_ENTRIES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    match mode {{
        0 => {{
            assert!(parser::ADTNode::root().is_err());
            for cpu in (0..12).filter(|&cpu| cpu != 6) {{ unsafe {{ complete(cpu) }} }}
            // Once remote workers finish, synchronous reads on the owning CPU
            // succeed while concurrent readers and writers on other CPUs stay blocked.
            let live = parser::ADTNode::root().unwrap();
            assert_eq!(parser::adt_proxy_write_begin(), -1);
            assert!(std::thread::spawn(|| parser::ADTNode::root().is_err()).join().unwrap());
            assert_eq!(std::thread::spawn(|| parser::adt_proxy_write_begin()).join().unwrap(), -1);
            assert_ne!(std::thread::spawn(|| unsafe {{ worker(1) }}).join().unwrap(), 0);
            drop(live);
            assert!(std::thread::spawn(|| parser::ADTNode::root().is_err()).join().unwrap());
            assert_eq!(std::thread::spawn(|| parser::adt_proxy_write_begin()).join().unwrap(), -1);
            assert_ne!(std::thread::spawn(|| unsafe {{ worker(1) }}).join().unwrap(), 0);
        }}
        1 => {{
            // Synchronous P_CALL read path (e.g. asc_init() via boot_j873.py).
            let live = parser::ADTNode::root().unwrap();
            let root_path = std::ffi::CString::new("/").unwrap();
            assert_eq!(unsafe {{ parser::adt_path_offset(adt.cast(), root_path.as_ptr()) }}, 0);
            assert_eq!(parser::adt_proxy_write_begin(), -1);
            assert_ne!(unsafe {{ boot_call_mode(3) }}, 0);
            assert!(std::thread::spawn(|| parser::ADTNode::root().is_err()).join().unwrap());
            assert_eq!(std::thread::spawn(|| parser::adt_proxy_write_begin()).join().unwrap(), -1);
            assert_ne!(std::thread::spawn(|| unsafe {{ worker(3) }}).join().unwrap(), 0);
            drop(live);
            assert_eq!(unsafe {{ boot_call_mode(3) }}, 0);
            assert_eq!(std::thread::spawn(|| parser::adt_proxy_write_begin()).join().unwrap(), -1);
        }}
        2 => {{
            // Local callback launches a remote SMP worker directly: reads
            // succeed before launch, fail immediately inside the callback once
            // the worker is published (before proxy_process() returns), and
            // stay refused after return until the worker completes.
            assert!(parser::ADTNode::root().is_ok());
            unsafe {{ spawn_worker(3) }};
            assert!(parser::ADTNode::root().is_err());
            assert_eq!(parser::adt_proxy_dispatch_begin(), -1);
            assert_eq!(unsafe {{ boot_call_mode(4) }}, 0);
        }}
        3 => {{
            // Nested local callback on the owning CPU sees the same synchronous read access.
            assert!(parser::ADTNode::root().is_ok());
        }}
        4 => {{
            // Nested local callback while a remote worker is active must refuse reads too.
            assert!(parser::ADTNode::root().is_err());
        }}
        _ => unreachable!(),
    }}
}}
fn main() {{ unsafe {{
    match std::env::args().nth(1).as_deref() {{
        Some("framebuffer") => {{
            for cpu in 2..=7 {{ assert_eq!(worker(cpu), 0); }}
            assert_eq!(set_fb_usage(), 0);
            assert_eq!(usage(), 0);
            for cpu in 2..=7 {{
                assert!(parser::ADTNode::root().is_err());
                complete(cpu);
            }}
            assert!(parser::ADTNode::root().is_ok());
            return;
        }}
        Some("boot-cpu") => {{
            let live = parser::ADTNode::root().unwrap();
            assert_ne!(boot_call(), 0);
            drop(live);
            for cpu in (0..12).filter(|&cpu| cpu != 6) {{ assert_eq!(worker(cpu), 0); }}
            assert_eq!(boot_call(), 0);
            assert_eq!(BOOT_ENTRIES.load(std::sync::atomic::Ordering::Relaxed), 1);
            assert!(parser::ADTNode::root().is_ok());
            return;
        }}
        Some("local-call") => {{
            assert!(parser::adt_index_proxy_enter());
            assert_eq!(boot_call_mode(1), 0);
            assert_eq!(BOOT_ENTRIES.load(std::sync::atomic::Ordering::Relaxed), 2);
            assert_eq!(boot_call_mode(2), 0);
            assert_eq!(BOOT_ENTRIES.load(std::sync::atomic::Ordering::Relaxed), 4);
            // Post-return interval: native reads stay refused until worker completes.
            assert!(parser::ADTNode::root().is_err());
            complete(3);
            assert!(parser::ADTNode::root().is_ok());
            parser::adt_index_proxy_exit();
            return;
        }}
        Some("watchdog") => {{
            assert_eq!(worker(1), 0);
            assert_ne!(primary_guest(), 0);
            complete(1);
            assert_eq!(wait_cpu(1), 0);
            assert_eq!(watchdog(), 0);
            assert_eq!(primary_guest(), 0);
            assert_eq!(entries(), 1);
            return;
        }}
        Some("submissions") => {{}}
        _ => unreachable!(),
    }}
    let live = parser::ADTNode::root().unwrap();
    assert_ne!(worker(1), 0);
    drop(live);
    for cpu in 1..6 {{ assert_eq!(worker(cpu), 0); }}
    assert_eq!(call_sync(), 0);
    assert_ne!(ack_timeout(), 0);
    assert_eq!(chip(), 0);
    for cpu in (1..7).rev() {{ complete(cpu); assert!(parser::ADTNode::root().is_err()); }}
    complete(7);
    assert!(parser::ADTNode::root().is_ok());
    assert_eq!(guest(), 0);
    assert!(parser::ADTNode::root().is_ok());
}} }}
''')
    binary = tmp_path / "parallel"
    subprocess.run(["rustc", "--edition=2021", "-A", "warnings", str(rust),
                    "-C", f"link-arg={obj}", "-o", str(binary)], check=True)
    subprocess.run([str(binary), sequence], check=True)
