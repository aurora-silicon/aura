// SPDX-License-Identifier: MIT AND GPL-2.0-only
use core::cell::UnsafeCell;
use core::ffi::*;
use core::mem::size_of;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};

use crate::c_size_t;

#[derive(Debug)]
pub enum AdtError {
    NotFound = -1,
    BadOffset = -4,
    BadPath = -5,
    BadNCells = -14,
    BadValue = -15,
    BadLength = -20,
}

const ADT_ALIGN: usize = 4;
const ADT_MAX_DEPTH: usize = 8;
const ADT_INDEX_MAX_NODES: usize = 2048;
// Paths through root children and their buses account for most skipped subtrees.
// Keep this table inside the existing raw-image BSS alignment allowance.
const ADT_INDEX_SLOTS: usize = 224;
const ADT_INDEX_MAX_DEPTH: usize = 32;

#[derive(Copy, Clone, PartialEq, Eq)]
enum IndexState {
    Empty,
    Ready,
    Failed,
}

#[derive(Copy, Clone)]
struct AdtIndexEntry {
    node_off: u32,
    end_off: u32,
    name_prop_off: u32,
}

impl AdtIndexEntry {
    const EMPTY: Self = Self {
        node_off: 0,
        end_off: 0,
        name_prop_off: 0,
    };
}

/// Lazily constructed flat table mapping shallow ADT node offsets to the byte
/// offset immediately after its subtree and to its live `"name"` property
/// offset (if any). Stores only validated u32 offsets (never persistent
/// references or copied strings) in BSS so early boot needs no heap.
struct AdtIndex {
    state: IndexState,
    base: usize,
    size: u32,
    len: usize,
    entries: [AdtIndexEntry; ADT_INDEX_SLOTS],
}

impl AdtIndex {
    const fn new() -> Self {
        Self {
            state: IndexState::Empty,
            base: 0,
            size: 0,
            len: 0,
            entries: [AdtIndexEntry::EMPTY; ADT_INDEX_SLOTS],
        }
    }

    fn clear(&mut self) {
        self.state = IndexState::Empty;
        self.base = 0;
        self.size = 0;
        self.len = 0;
    }

    fn try_build(&mut self, base: usize, size: u32) -> Option<()> {
        if base == 0 || size == 0 {
            return None;
        }
        check_ptr(base).ok()?;
        let size_usize = size as usize;
        base.checked_add(size_usize)?;

        let mut frames = [(0usize, 0u32); ADT_INDEX_MAX_DEPTH];
        let mut depth = 0usize;
        let mut cursor = 0usize;
        let mut count = 0usize;
        let mut slots = 0;

        loop {
            if count >= ADT_INDEX_MAX_NODES {
                return None;
            }
            let node_ptr = base.checked_add(cursor)?;
            let node = NodeHeader::from_ptr(node_ptr as *const NodeHeader).ok()?;
            let mut prop_cursor = cursor.checked_add(size_of::<NodeHeader>())?;
            let mut name_prop_off = 0;
            for _ in 0..node.property_count {
                let prop_ptr = base.checked_add(prop_cursor)?;
                let prop = ADTProperty::from_ptr(prop_ptr).ok()?;
                if name_prop_off == 0 && prop.name() == "name" {
                    name_prop_off = u32::try_from(prop_cursor).ok()?;
                }
                let aligned_val =
                    (prop.size as usize).checked_add(ADT_ALIGN - 1)? & !(ADT_ALIGN - 1);
                prop_cursor = prop_cursor.checked_add(36)?.checked_add(aligned_val)?;
                if prop_cursor > size_usize {
                    return None;
                }
            }

            // Validate the entire tree even when only its upper levels fit.
            let entry_idx = if depth <= 2 && slots < ADT_INDEX_SLOTS {
                let idx = slots;
                self.entries[idx] = AdtIndexEntry {
                    node_off: u32::try_from(cursor).ok()?,
                    end_off: u32::try_from(prop_cursor).ok()?,
                    name_prop_off,
                };
                slots += 1;
                idx
            } else {
                ADT_INDEX_SLOTS
            };
            count += 1;
            cursor = prop_cursor;

            if node.child_count > 0 {
                if depth >= ADT_INDEX_MAX_DEPTH {
                    return None;
                }
                frames[depth] = (entry_idx, node.child_count);
                depth += 1;
            } else {
                let end_off = u32::try_from(cursor).ok()?;
                while depth > 0 {
                    let top = depth - 1;
                    frames[top].1 -= 1;
                    if frames[top].1 == 0 {
                        let parent_idx = frames[top].0;
                        if let Some(entry) = self.entries.get_mut(parent_idx) {
                            entry.end_off = end_off;
                        }
                        depth = top;
                    } else {
                        break;
                    }
                }
                if depth == 0 {
                    break;
                }
            }
        }

        if depth != 0 || count == 0 {
            return None;
        }
        self.len = slots;
        Some(())
    }

    fn build(&mut self, base: usize, size: u32) {
        self.base = base;
        self.size = size;
        self.len = 0;
        self.state = IndexState::Failed;
        if self.try_build(base, size).is_some() {
            self.state = IndexState::Ready;
        } else {
            // Discard any partial entries on error; callers fall back to walking.
            self.len = 0;
            self.state = IndexState::Failed;
        }
    }
}

// The C API exposes borrowed pointers. Their callers own synchronization
// after return. Protect the parser itself, including fallback walks, while a
// proxy receives replacement bytes directly into the installed ADT.
// Low bits count native borrows. The middle field counts submitting handlers
// (including a synchronous call that has not returned). A guest reservation
// permits its exception proxy to submit from a different guest CPU. Primary
// guest setup reads /cpus with copied properties and offset-only iteration.
const SUBMIT: usize = 1 << (usize::BITS / 2);
const READERS: usize = SUBMIT - 1;
const DISPATCH: usize = 1 << (usize::BITS - 1);
const GUEST: usize = DISPATCH >> 1;
const WRITING: usize = GUEST >> 1;
const SUBMITTERS: usize = (WRITING - 1) & !READERS;
const RESERVATION: usize = DISPATCH | GUEST;
static ADT_ACCESS: AtomicUsize = AtomicUsize::new(0);
static DISPATCH_CPU: AtomicUsize = AtomicUsize::new(0);
static SMP_PROBE: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
static CALL_SMP_PROBE: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

// Check under ADT_ACCESS ownership. A new proxy submission cannot race a
// completed probe back to idle. The firmware probe signals actual CPU
// completion, including a late callback after an acknowledgement timeout.
// While a local synchronous callback owns DISPATCH, CALL_SMP_PROBE stays armed
// across idle checks so any remote worker launched before proxy_process()
// returns is observed immediately.
fn remote_writer_pending(retire_idle: bool) -> bool {
    let probe = SMP_PROBE.load(Ordering::Acquire);
    if !probe.is_null() {
        let check: extern "C" fn() -> bool = unsafe { core::mem::transmute(probe) };
        if check() {
            return true;
        }
        // A live native read or write excludes all submissions. A guest
        // dispatch can overlap a submission publishing a fresh probe.
        if retire_idle {
            SMP_PROBE.store(core::ptr::null_mut(), Ordering::Release);
        }
    }
    let call_probe = CALL_SMP_PROBE.load(Ordering::Acquire);
    if !call_probe.is_null() {
        let check: extern "C" fn() -> bool = unsafe { core::mem::transmute(call_probe) };
        if check() {
            return true;
        }
    }
    false
}

#[no_mangle]
pub extern "C" fn adt_proxy_track_smp(probe: extern "C" fn() -> bool) {
    if probe() {
        SMP_PROBE.store(probe as *mut (), Ordering::Release);
    }
}

// ADT-dependent services run synchronously on the dispatching CPU. During
// their reservation only that CPU may borrow the tree. A raw transfer admits
// no borrows, even from an exception on its own CPU.
fn cpu_cookie() -> usize {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    {
        let mpidr: usize;
        unsafe { core::arch::asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nostack, nomem)) };
        (mpidr & 0xff00_ffffff) + 1
    }
    #[cfg(unix)]
    {
        unsafe extern "C" {
            fn pthread_self() -> usize;
        }
        unsafe { pthread_self() }
    }
    #[cfg(not(any(unix, all(target_arch = "aarch64", target_os = "none"))))]
    {
        0
    }
}

fn dispatch_owner() -> bool {
    let owner = DISPATCH_CPU.load(Ordering::Acquire);
    owner != 0 && owner == cpu_cookie()
}

// On Apple Silicon, load/store-exclusive atomics (ldaxr/stlxr) cannot
// complete on Device-nGnRnE memory before mmu_init() turns on SCTLR_EL1.M
// and SCTLR_EL1.C. Before the MMU and D-cache are active, only the boot CPU
// is running and neither SMP nor the UART proxy has started.
#[inline(always)]
fn mmu_enabled() -> bool {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    {
        let sctlr: usize;
        unsafe {
            core::arch::asm!(
                "mrs {}, sctlr_el1",
                out(reg) sctlr,
                options(nostack, nomem, preserves_flags)
            );
        }
        (sctlr & 0x5) == 0x5
    }
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    {
        true
    }
}

/// `fetch_update` that also works with the MMU off (see mmu_enabled()): then the boot CPU
/// runs alone, with no SMP peer, proxy peer or guest, so a plain read-modify-write is exclusive.
/// At runtime P_MMU_DISABLE/P_MMU_SHUTDOWN refuse while a secondary runs a call, and
/// P_MMU_RESTORE to a state without M and C refuses while a secondary runs a call or
/// while M and C are active (so transitions out of M+C must clean caches via P_MMU_DISABLE);
/// smp_call4() refuses to start one until the caller has M and C (mmu_coherent());
/// uartproxy_run() refuses a secondary without them directly without touching console_lock.
fn update(
    cell: &AtomicUsize,
    set: Ordering,
    fetch: Ordering,
    mut f: impl FnMut(usize) -> Option<usize>,
) -> Result<usize, usize> {
    if mmu_enabled() {
        return cell.fetch_update(set, fetch, f);
    }
    let old = cell.load(Ordering::Relaxed);
    let new = f(old).ok_or(old)?;
    cell.store(new, Ordering::Relaxed);
    Ok(old)
}

struct AdtRead(bool);
impl AdtRead {
    fn acquire() -> Option<Self> {
        if !mmu_enabled() {
            return Some(Self(false));
        }
        ADT_ACCESS
            .fetch_update(Ordering::Acquire, Ordering::Relaxed, |n| {
                if n & (WRITING | SUBMITTERS) != 0
                    || n & READERS == READERS
                    || (n & RESERVATION != 0 && !dispatch_owner())
                {
                    None
                } else {
                    Some(n + 1)
                }
            })
            .ok()?;
        let read = Self(true);
        (!remote_writer_pending(true)).then_some(read)
    }
}
impl Drop for AdtRead {
    fn drop(&mut self) {
        if self.0 {
            ADT_ACCESS.fetch_sub(1, Ordering::Release);
        }
    }
}

struct AdtWrite(bool);
impl AdtWrite {
    fn acquire() -> Option<Self> {
        if !mmu_enabled() {
            return Some(Self(false));
        }
        ADT_ACCESS
            .fetch_update(Ordering::Acquire, Ordering::Relaxed, |n| {
                (n == 0 || (n & !RESERVATION == 0 && dispatch_owner())).then_some(n | WRITING)
            })
            .ok()
            .map(|_| Self(true))
            .filter(|_| !remote_writer_pending(true))
    }
}
impl Drop for AdtWrite {
    fn drop(&mut self) {
        if self.0 {
            ADT_ACCESS.fetch_and(!WRITING, Ordering::Release);
        }
    }
}

// Zero means idle, usize::MAX means a traversal owns the table, and all other
// values count active proxy sessions. An interrupt must never wait for the
// traversal it interrupted. Competing lookups use the ordinary walker.
const TRAVERSING: usize = usize::MAX;
static INDEX_OWNER: AtomicUsize = AtomicUsize::new(0);
static INDEX_DIRTY: AtomicBool = AtomicBool::new(false);

struct AdtIndexCell(UnsafeCell<AdtIndex>);
// SAFETY: only an IndexGuard may access the cell. It is unique until Drop.
unsafe impl Sync for AdtIndexCell {}
static ADT_INDEX: AdtIndexCell = AdtIndexCell(UnsafeCell::new(AdtIndex::new()));

struct IndexGuard;
impl IndexGuard {
    fn acquire() -> Option<Self> {
        if !mmu_enabled() {
            return None;
        }
        INDEX_OWNER
            .compare_exchange(0, TRAVERSING, Ordering::Acquire, Ordering::Relaxed)
            .ok()?;
        Some(Self)
    }

    fn table(&mut self) -> Option<&AdtIndex> {
        // SAFETY: the borrow cannot outlive the exclusive traversal guard.
        let idx = unsafe { &mut *ADT_INDEX.0.get() };
        if INDEX_DIRTY.swap(false, Ordering::Relaxed) {
            idx.clear();
        }
        let base = unsafe { adt } as usize;
        let size = unsafe { adt_get_size() };
        if idx.state == IndexState::Empty || idx.base != base || idx.size != size {
            idx.build(base, size);
        }
        (idx.state == IndexState::Ready).then_some(idx)
    }
}
impl Drop for IndexGuard {
    fn drop(&mut self) {
        INDEX_OWNER.store(0, Ordering::Release);
    }
}

fn with_index<T>(
    walk: impl FnOnce(Option<&AdtIndex>) -> Result<T, AdtError>,
) -> Result<T, AdtError> {
    let mut guard = IndexGuard::acquire();
    walk(guard.as_mut().and_then(IndexGuard::table))
}

impl AdtIndex {
    fn lookup(&self, node_off: usize) -> Option<AdtIndexEntry> {
        let key = u32::try_from(node_off).ok()?;
        let pos = self.entries[..self.len]
            .binary_search_by_key(&key, |e| e.node_off)
            .ok()?;
        Some(self.entries[pos])
    }
}

/// A native node holds the read lease until its last property borrow ends.
/// Traces contain byte offsets, so copying a trace cannot extend a borrow.
pub struct ADTNode {
    node: *const NodeHeader,
    _read: AdtRead,
}

impl ADTNode {
    pub fn root() -> Result<Self, AdtError> {
        let read = AdtRead::acquire().ok_or(AdtError::BadValue)?;
        Ok(Self {
            node: NodeHeader::root()?,
            _read: read,
        })
    }

    pub fn from_path_trace(
        path: &str,
        breadcrumbs: Option<&mut [Option<usize>]>,
    ) -> Result<Self, AdtError> {
        let read = AdtRead::acquire().ok_or(AdtError::BadValue)?;
        Ok(Self {
            node: NodeHeader::from_path_trace(path, breadcrumbs)?,
            _read: read,
        })
    }

    pub fn from_path(path: &str) -> Result<Self, AdtError> {
        Self::from_path_trace(path, None)
    }

    pub fn named_prop(&self, name: &str) -> Result<&ADTProperty, AdtError> {
        // The guard covers the backing bytes for the lifetime of this borrow.
        unsafe { &*self.node }.named_prop(name)
    }

    // As with named_prop, the node's read lease protects the borrowed bytes.
    pub fn compatible(&self, index: usize) -> Option<&str> {
        unsafe { &*self.node }.compatible(index)
    }
}

pub fn get_reg_container(
    offsets: &[Option<usize>],
    pname: &str,
    i: i32,
) -> Result<(u64, u64), AdtError> {
    let _read = AdtRead::acquire().ok_or(AdtError::BadValue)?;
    if offsets.len() > ADT_MAX_DEPTH {
        return Err(AdtError::BadPath);
    }
    let mut nodes = [None; ADT_MAX_DEPTH];
    for (node, &offset) in nodes.iter_mut().zip(offsets) {
        let Some(offset) = offset else { break };
        *node = Some(NodeHeader::from_ptr(
            unsafe { adt }.wrapping_byte_add(offset).cast(),
        )?);
    }
    reg_from_nodes(&nodes, pname, i)
}

/// An ADT node consists of a header (the part described by the struct), packed
/// key:value properties, and subnodes. Properties are always before subnodes
/// in memory.
#[repr(C)]
#[derive(Debug, Copy, Clone)]
struct NodeHeader {
    property_count: u32,
    child_count: u32,
}

/// An ADT property is simply a collection of bytes preceded by a header which
/// denotes its name and size in bytes (exclusive of the header).
#[repr(C)]
#[derive(Debug)]
pub struct ADTProperty {
    name: [c_char; 32],
    size: u32,
    value: [u8],
}

/// ADTPropertyStringIterator
#[derive(Debug)]
pub struct ADTPropertyStringIterator<'a> {
    value: &'a [u8],
}

impl<'a> Iterator for ADTPropertyStringIterator<'a> {
    type Item = &'a str;

    fn next(&mut self) -> Option<&'a str> {
        match CStr::from_bytes_until_nul(self.value) {
            Ok(cs) => match cs.to_str() {
                Ok(s) => {
                    match self.value.iter().position(|&x| x == 0) {
                        Some(nul) => self.value = &self.value[(nul + 1)..],
                        None => self.value = &[],
                    }
                    Some(s)
                }
                Err(_) => {
                    self.value = &[];
                    None
                }
            },
            Err(_) => {
                self.value = &[];
                None
            }
        }
    }
}

/// ADTPropertiesIterator
#[derive(Debug)]
struct ADTPropertiesIterator {
    next_property_res: Option<Result<&'static ADTProperty, AdtError>>,
    remaining: usize,
}

impl Iterator for ADTPropertiesIterator {
    type Item = Result<&'static ADTProperty, AdtError>;

    fn next(&mut self) -> Option<Result<&'static ADTProperty, AdtError>> {
        let Some(property_res) = self.next_property_res.take() else {
            return None;
        };
        let remaining = core::mem::take(&mut self.remaining);
        let property = match property_res {
            Err(e) => return Some(Err(e)),
            Ok(v) => v,
        };

        if remaining > 1 {
            self.next_property_res = Some(property.next_property());
            self.remaining = remaining - 1;
        }

        Some(Ok(property))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

impl ExactSizeIterator for ADTPropertiesIterator {}

/// ADTPropertiesIteratorMut
#[derive(Debug)]
struct ADTPropertiesIteratorMut {
    next_property_res: Option<Result<&'static mut ADTProperty, AdtError>>,
    remaining: usize,
}

impl Iterator for ADTPropertiesIteratorMut {
    type Item = Result<&'static mut ADTProperty, AdtError>;

    fn next(&mut self) -> Option<Result<&'static mut ADTProperty, AdtError>> {
        let Some(property_res) = self.next_property_res.take() else {
            return None;
        };
        let remaining = core::mem::take(&mut self.remaining);
        let property = match property_res {
            Err(e) => return Some(Err(e)),
            Ok(v) => v,
        };

        if remaining > 1 {
            self.next_property_res = Some(property.next_property_mut());
            self.remaining = remaining - 1;
        }

        Some(Ok(property))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

impl ExactSizeIterator for ADTPropertiesIteratorMut {}

#[repr(C, packed(1))]
pub struct ADTSegmentRanges {
    phys: u64,
    iova: u64,
    remap: u64,
    size: u32,
    unk: u32,
}

/// Check that our address is properly aligned
fn check_ptr(ptr: usize) -> Result<(), AdtError> {
    if ptr % ADT_ALIGN != 0 {
        Err(AdtError::BadOffset)
    } else {
        Ok(())
    }
}

/// Determine if an ADT node's name matches one element of a lookup path.
///
/// The names must be equal, except that a path element without a unit
/// address ("dcp") also matches a node name that carries one ("dcp@0").
/// Lookups take the first matching child in ADT order, so if a node has
/// both "dcp" and "dcp@0" children, "dcp" resolves to whichever comes first.
fn node_names_equal(name: &str, query: &str) -> bool {
    match name.strip_prefix(query) {
        Some("") => true,
        Some(rest) => !query.contains('@') && rest.starts_with('@'),
        None => false,
    }
}

fn get_cells(src: &[u32]) -> u64 {
    let mut val: u64 = 0;

    src.iter()
        .enumerate()
        .for_each(|(i, &x)| val |= (x as u64) << (32 * i));

    val
}

fn get_cells_u8(src: &[u8]) -> u64 {
    let mut val: u64 = 0;

    for chunk in src.rchunks_exact(4) {
        val = (val << 32) | (u32::from_le_bytes(chunk.try_into().unwrap()) as u64)
    }

    val
}

/// Retrieve the register container (addr, size) of a given node at the end of
/// a node path trace.
///
/// Each addr and size is a contiguous array of u32s with `#address-cells` or
/// `#size-cells` elements. The entire `reg` property is similarly a contiguous
/// array of these containers [(addr, size), (addr, size), ...]. The `i` argument
/// is an index into this array.
fn reg_from_nodes(
    nodes: &[Option<&'static NodeHeader>],
    pname: &str,
    i: i32,
) -> Result<(u64, u64), AdtError> {
    let head = unsafe { NodeHeader::from_ptr(adt as *const NodeHeader)? };

    // Sanity check to make sure we have at least one node in the path
    if nodes[0].is_none() {
        return Err(AdtError::BadPath);
    }

    if nodes[0].unwrap().as_ptr() == unsafe { adt as *const u8 } {
        return Err(AdtError::BadOffset);
    }

    let mut cursor: usize = nodes.len() - 1;

    while nodes[cursor].is_none() {
        cursor -= 1;
    }

    let mut node = nodes[cursor].unwrap();

    let mut parent = {
        if cursor > 0 {
            nodes[cursor - 1].unwrap()
        } else {
            head
        }
    };

    let mut addr_cells = parent.named_prop("#address-cells")?.u32()?;

    let mut size_cells = parent.named_prop("#size-cells")?.u32()?;

    if addr_cells < 1 || addr_cells > 2 || size_cells > 2 {
        return Err(AdtError::BadNCells);
    }

    let reg = node.named_prop(pname)?;

    if reg.size == 0 {
        return Err(AdtError::NotFound);
    }

    // Check that the reg property is big enough to contain a reg
    // container at index i. A huge index must not wrap the check.
    let cells = addr_cells + size_cells;
    let first_cell = u32::try_from(i)
        .ok()
        .and_then(|i| i.checked_mul(cells))
        .ok_or(AdtError::BadValue)?;
    let end = first_cell
        .checked_add(cells)
        .and_then(|n| n.checked_mul(4))
        .ok_or(AdtError::BadValue)?;
    if reg.size < end {
        return Err(AdtError::BadValue);
    }

    let addr_elems: &[u32];
    let size_elems: &[u32];

    // SAFETY: For a reg property, this pointer arithmetic is always true,
    // as we check above that i is within bounds.
    unsafe {
        let aref_ptr: *const u32 = (reg.value.as_ptr() as *const u32).add(first_cell as usize);

        let sref_ptr = aref_ptr.add((addr_cells) as usize);

        addr_elems = core::slice::from_raw_parts(aref_ptr, addr_cells as usize);

        size_elems = core::slice::from_raw_parts(sref_ptr, size_cells as usize);
    }

    let mut addr = get_cells(addr_elems);
    let size = get_cells(size_elems);

    while parent.as_ptr() != head.as_ptr() {
        cursor -= 1;
        node = parent;
        parent = {
            if cursor > 0 {
                nodes[cursor - 1].unwrap()
            } else {
                head
            }
        };

        let ranges = match node.named_prop("ranges") {
            Ok(r) => r,
            Err(AdtError::NotFound) => break,
            Err(e) => return Err(e),
        };

        let paddr_cells = parent.named_prop("#address-cells")?.u32()?;

        if paddr_cells < 1 || paddr_cells > 2 || size_cells > 2 {
            return Err(AdtError::BadNCells);
        }

        let entry_size = (4 * (paddr_cells + addr_cells + size_cells)) as usize;
        let slice = unsafe { core::slice::from_raw_parts(ranges.value.as_ptr(), ranges.size as _) };

        if slice.len() % entry_size != 0 {
            return Err(AdtError::BadValue);
        }
        for range in slice.chunks_exact(entry_size) {
            let (ca_ref, remainder) = range.split_at(4 * addr_cells as usize);
            let (pa_ref, cs_ref) = remainder.split_at(4 * paddr_cells as usize);

            let child_addr = get_cells_u8(ca_ref);
            let parent_addr = get_cells_u8(pa_ref);
            let child_size = get_cells_u8(cs_ref);

            // The entry must hold all of [addr, addr + size). Compare offsets
            // into it rather than end addresses, which can pass 2^64.
            let Some(offset) = addr.checked_sub(child_addr) else {
                continue;
            };
            if offset < child_size && size <= child_size - offset {
                addr = parent_addr.checked_add(offset).ok_or(AdtError::BadValue)?;
                break;
            }
        }

        size_cells = parent.named_prop("#size-cells")?.u32()?;

        addr_cells = paddr_cells;
    }

    Ok((addr, size))
}

impl NodeHeader {
    /// Check that the node pointed to is within the bounds of the ADT and
    /// has a valid property and child count
    fn check(ptr: *const NodeHeader) -> Result<(), AdtError> {
        unsafe {
            let start = adt as usize;
            let end = start
                .checked_add(adt_get_size() as usize)
                .ok_or(AdtError::BadOffset)?;
            if (ptr as usize) < start
                || (ptr as usize)
                    .checked_add(size_of::<NodeHeader>())
                    .ok_or(AdtError::BadOffset)?
                    > end
                || (*ptr).property_count > 2048
                || (*ptr).property_count == 0
                || (*ptr).child_count > 2048
            {
                Err(AdtError::BadOffset)
            } else {
                Ok(())
            }
        }
    }

    /// Returns a static reference to the NodeHeader at the given address
    fn from_ptr(ptr: *const NodeHeader) -> Result<&'static NodeHeader, AdtError> {
        check_ptr(ptr as usize)?;

        // SAFETY: The Rust API will only ever use this function to get the
        // head of the ADT, which is given to us by iBoot and assumed valid.
        // We use check_ptr() above to sanity-check any relocated offsets
        // given to us by C code as best we can.
        unsafe {
            match NodeHeader::check(ptr) {
                Ok(()) => Ok(&*ptr),
                Err(e) => Err(e),
            }
        }
    }

    /// Get a reference to the root node
    pub fn root() -> Result<&'static NodeHeader, AdtError> {
        let ptr: *const NodeHeader = unsafe { adt as *const NodeHeader };
        NodeHeader::from_ptr(ptr)
    }

    /// Get a reference to a node at a specified path, tracing the path to the
    /// desired node
    pub fn from_path_trace(
        path: &str,
        mut breadcrumbs: Option<&mut [Option<usize>]>,
    ) -> Result<&'static NodeHeader, AdtError> {
        let mut guard = IndexGuard::acquire();
        let index = guard.as_mut().and_then(IndexGuard::table);
        let mut p = path;
        let mut bc_idx: usize = 0;

        let head = NodeHeader::root()?;
        let mut n = head;

        while !p.is_empty() {
            p = p.trim_start_matches('/');

            if p.is_empty() {
                break;
            }

            let (cursor, rest) = match p.find('/') {
                Some(pos) => p.split_at(pos),
                None => (p, ""),
            };

            match n.subnode_indexed(cursor, index) {
                Ok(sn) => {
                    n = sn;
                }
                Err(e) => {
                    if let Some(b) = breadcrumbs.as_mut() {
                        if bc_idx < b.len() {
                            b[bc_idx] = Some(0);
                        } else {
                            return Err(AdtError::BadPath);
                        }
                    }
                    return Err(e);
                }
            };

            if let Some(b) = breadcrumbs.as_mut() {
                if bc_idx < b.len() {
                    b[bc_idx] = Some((n.as_ptr() as usize).wrapping_sub(unsafe { adt } as usize));
                    bc_idx += 1;
                } else {
                    return Err(AdtError::BadPath);
                }
            }

            p = rest;
        }

        Ok(n)
    }

    pub fn from_path(path: &str) -> Result<&'static NodeHeader, AdtError> {
        NodeHeader::from_path_trace(path, None)
    }

    pub fn as_ptr(&self) -> *const u8 {
        self as *const NodeHeader as *const u8
    }

    pub fn first_property(&self) -> Result<&'static ADTProperty, AdtError> {
        // SAFETY: We can never have a node that does not have at least one
        // property, and that property is always at the byte immediately following
        // the node header.
        unsafe { ADTProperty::from_ptr(self.as_ptr().add(size_of::<NodeHeader>()) as usize) }
    }

    pub fn first_property_mut(&self) -> Result<&'static mut ADTProperty, AdtError> {
        // SAFETY: We know we are a valid node, and our header never changes size
        unsafe { ADTProperty::from_ptr_mut(self.as_ptr().add(size_of::<NodeHeader>()) as usize) }
    }

    pub fn properties(&self) -> ADTPropertiesIterator {
        ADTPropertiesIterator {
            next_property_res: Some(self.first_property()),
            remaining: self.property_count as usize,
        }
    }

    pub fn properties_mut(&self) -> ADTPropertiesIteratorMut {
        ADTPropertiesIteratorMut {
            next_property_res: Some(self.first_property_mut()),
            remaining: self.property_count as usize,
        }
    }

    /// Walk the properties at the top of the curret node's memory to arrive at
    /// the node immediately following it. This could be a child node or a sibling.
    /// Use the relevant wrappers for additional safety.
    fn next_node(&self) -> Result<&'static NodeHeader, AdtError> {
        let p = self.properties()
            .last()
            .unwrap() // There is always at least the first property, or an error
            ?;

        // SAFETY: We will only ever reach this code when we can guarantee that
        // p is a reference to the very last property of the node, meaning that
        // the next byte after it must be a node.
        unsafe {
            NodeHeader::from_ptr(
                p.as_ptr()
                    .add(size_of::<[c_char; 32]>())
                    .add(size_of::<u32>())
                    .add((p.size as usize + (ADT_ALIGN - 1)) & !(ADT_ALIGN - 1))
                    as *const NodeHeader,
            )
        }
    }

    /// Walk the properties at the top of the curret node's memory to arrive at
    /// the first child node of the current node
    pub fn first_child(&self) -> Result<&'static NodeHeader, AdtError> {
        if self.child_count < 1 {
            return Err(AdtError::NotFound);
        }

        self.next_node()
    }

    /// Searches the node for a property with the given name, and returns it if
    /// found.
    pub fn named_prop(&self, name: &str) -> Result<&'static ADTProperty, AdtError> {
        /*
         * As next_sibling_walk(): two loads for each property that does not begin like the name,
         * instead of a copy and a check of its whole 32-byte name. The first word holds the
         * name's first four bytes, or all of a shorter name with its NUL.
         */
        let start = unsafe { adt } as usize;
        let end = start
            .checked_add(unsafe { adt_get_size() } as usize)
            .ok_or(AdtError::BadOffset)?;
        let mut head = [0u8; 4];
        for (h, b) in head.iter_mut().zip(name.bytes()) {
            *h = b;
        }
        let head = u32::from_le_bytes(head);
        let mask = u32::MAX >> (8 * (4 - core::cmp::min(name.len() + 1, 4)));
        let mut p = self.first_property()?.as_ptr() as usize;
        let mut left = self.property_count;

        loop {
            // SAFETY: from_ptr() or the checks below cover this property's header
            let (first, size) = unsafe { (*(p as *const u32), *((p + 32) as *const u32) as usize) };
            if first & mask == head {
                let prop = ADTProperty::from_ptr(p)?;
                if prop.name() == name {
                    return Ok(prop);
                }
            }
            left -= 1;
            if left == 0 {
                return Err(AdtError::NotFound);
            }
            if size > 0xfffff || size > end - 36 - p {
                return Err(AdtError::BadOffset);
            }
            p += 36 + ((size + (ADT_ALIGN - 1)) & !(ADT_ALIGN - 1));
            if p > end - 36 {
                return Err(AdtError::BadOffset);
            }
        }
    }

    pub fn name(&self) -> Result<&str, AdtError> {
        with_index(|index| self.name_indexed(index))
    }

    fn name_indexed(&self, index: Option<&AdtIndex>) -> Result<&str, AdtError> {
        let node_off = (self.as_ptr() as usize).wrapping_sub(unsafe { adt } as usize);
        if let Some(entry) = index.and_then(|idx| idx.lookup(node_off)) {
            if entry.name_prop_off != 0 {
                let ptr = (unsafe { adt } as usize).wrapping_add(entry.name_prop_off as usize);
                let prop = ADTProperty::from_ptr(ptr)?;
                if prop.name() == "name" {
                    return prop.str();
                }
            }
        }
        self.named_prop("name")?.str()
    }

    /// Searches the node for a property with the given name, and returns a mutable
    /// reference to it if found.
    pub fn named_prop_mut(&self, name: &str) -> Result<&'static mut ADTProperty, AdtError> {
        for p in self.properties_mut() {
            let p = p?;
            if p.name() == name {
                return Ok(p);
            }
        }
        Err(AdtError::NotFound)
    }

    /// Fallback walk to the current node's next sibling: skip this node and all below it.
    ///
    /// It runs before mmu_init(), when every load and store, the stack's included, is an uncached
    /// access. So it is one loop that keeps its state in registers and reads one word per property
    /// and two per node; the checks are those of NodeHeader::check() and ADTProperty::check_span().
    fn next_sibling_walk(&self) -> Result<&'static NodeHeader, AdtError> {
        let start = unsafe { adt } as usize;
        let end = start
            .checked_add(unsafe { adt_get_size() } as usize)
            .ok_or(AdtError::BadOffset)?;
        let mut p = self.as_ptr() as usize;
        let mut left = 1usize;

        if p < start || p % ADT_ALIGN != 0 {
            return Err(AdtError::BadOffset);
        }
        while left != 0 {
            if end < 8 || p > end - 8 {
                return Err(AdtError::BadOffset);
            }
            // SAFETY: p is aligned and the header lies inside the tree
            let (props, children) =
                unsafe { (*(p as *const u32), *((p + 4) as *const u32) as usize) };
            if props == 0 || props > 2048 || children > 2048 {
                return Err(AdtError::BadOffset);
            }
            p += 8;
            for _ in 0..props {
                if end < 36 || p > end - 36 {
                    return Err(AdtError::BadOffset);
                }
                // SAFETY: as above, for the property's size field
                let size = unsafe { *((p + 32) as *const u32) } as usize;
                if size > 0xfffff || size > end - 36 - p {
                    return Err(AdtError::BadOffset);
                }
                p += 36 + ((size + (ADT_ALIGN - 1)) & !(ADT_ALIGN - 1));
            }
            left = left - 1 + children;
        }
        NodeHeader::from_ptr(p as *const NodeHeader)
    }

    /// Returns a reference to the current node's closest sibling
    pub fn next_sibling(&self) -> Result<&'static NodeHeader, AdtError> {
        with_index(|index| self.next_sibling_indexed(index))
    }

    fn next_sibling_indexed(
        &self,
        index: Option<&AdtIndex>,
    ) -> Result<&'static NodeHeader, AdtError> {
        let node_off = (self.as_ptr() as usize).wrapping_sub(unsafe { adt } as usize);
        if let Some(entry) = index.and_then(|idx| idx.lookup(node_off)) {
            return NodeHeader::from_ptr(
                unsafe { adt }.wrapping_byte_add(entry.end_off as usize) as *const NodeHeader
            );
        }
        self.next_sibling_walk()
    }

    /// Walks the node's subnodes and searches for one with the specified name
    pub fn subnode_by_name(&self, name: &str) -> Result<&'static NodeHeader, AdtError> {
        with_index(|index| self.subnode_indexed(name, index))
    }

    fn subnode_indexed(
        &self,
        name: &str,
        index: Option<&AdtIndex>,
    ) -> Result<&'static NodeHeader, AdtError> {
        let mut c = self.first_child()?;

        for idx in 0..self.child_count {
            // A child without a readable name cannot match; skip it as the C walkers do
            // (adt_get_name() is NULL for it), so that later siblings stay reachable.
            if let Ok(child_name) = c.name_indexed(index) {
                if node_names_equal(child_name, name) {
                    return Ok(c);
                }
            }
            // Do not step past the last child: for the last node in the ADT
            // there is nothing after it, and a miss must stay NotFound.
            if idx + 1 < self.child_count {
                c = c.next_sibling_indexed(index)?;
            }
        }
        Err(AdtError::NotFound)
    }

    pub fn is_compatible(&self, compatible: &str) -> Result<bool, AdtError> {
        match self.named_prop("compatible") {
            Ok(prop) => Ok(prop.str_iter().any(|c| c == compatible)),
            Err(AdtError::NotFound) => Ok(false),
            Err(e) => Err(e),
        }
    }

    pub fn compatible(&self, index: usize) -> Option<&str> {
        let prop = self.named_prop("compatible").ok()?;
        prop.str_iter().nth(index)
    }
}

impl ADTProperty {
    fn check_span(ptr: usize) -> Result<(), AdtError> {
        let start = unsafe { adt as usize };
        let end = start
            .checked_add(unsafe { adt_get_size() } as usize)
            .ok_or(AdtError::BadOffset)?;
        if ptr < start || ptr.checked_add(36).ok_or(AdtError::BadOffset)? > end {
            return Err(AdtError::BadOffset);
        }
        let size = unsafe { core::ptr::read_unaligned((ptr + 32) as *const u32) } as usize;
        if size > 0xfffff || ptr.checked_add(36 + size).ok_or(AdtError::BadOffset)? > end {
            return Err(AdtError::BadOffset);
        }
        Ok(())
    }

    /// Create a Rust fat pointer to the ADTProperty at ptr.
    ///
    /// We need to do this manually since we do not know the size of
    /// ADTProperty.value beforehand. The metadata of a pointer to a struct
    /// whose last field is a slice is the length of that slice, so it is the
    /// size of the value alone, not of the whole property.
    fn fat_ptr(ptr: *const u8) -> *mut ADTProperty {
        // SAFETY: This function is only ever called when we can guarantee that
        // ptr points to a valid ADTProperty.
        unsafe {
            let sp: *const [u8] = core::ptr::slice_from_raw_parts(
                ptr,
                core::ptr::read_unaligned(ptr.add(32) as *const u32) as usize,
            );

            sp as *mut ADTProperty
        }
    }

    /// Check that our property is no bigger than 1 MB
    fn check(ptr: *const ADTProperty) -> Result<(), AdtError> {
        if ptr.is_null() {
            return Err(AdtError::BadOffset);
        }

        unsafe {
            if (*ptr).size & 0x7ff00000 != 0 {
                Err(AdtError::BadOffset)
            } else {
                Ok(())
            }
        }
    }

    /// Returns a static reference to the ADTProperty at the given address
    fn from_ptr(ptr: usize) -> Result<&'static ADTProperty, AdtError> {
        check_ptr(ptr)?;
        Self::check_span(ptr)?;

        // SAFETY: By the time we reach this code, we can be certain that ptr
        // points to an ADTProperty. This function is only used for FFI, and
        // the pointer passed to it is a priori valid as we are simply recreating
        // a pointer we would have calculated and passed to the foreign side
        // as an offset relative to the ADT head.
        unsafe {
            let prop = ADTProperty::fat_ptr(ptr as *const u8);
            match ADTProperty::check(prop) {
                Ok(()) => Ok(&*prop),
                Err(e) => Err(e),
            }
        }
    }

    fn from_ptr_mut(ptr: usize) -> Result<&'static mut ADTProperty, AdtError> {
        check_ptr(ptr)?;
        Self::check_span(ptr)?;

        // SAFETY: Refer to the immutable function
        unsafe {
            let prop = ADTProperty::fat_ptr(ptr as *const u8);
            match ADTProperty::check(prop) {
                Ok(()) => Ok(&mut *prop),
                Err(e) => Err(e),
            }
        }
    }

    pub fn as_ptr(&self) -> *const u8 {
        self as *const ADTProperty as *const u8
    }

    fn next_property(&self) -> Result<&'static ADTProperty, AdtError> {
        // SAFETY: We know we are a valid property, and if the calculated pointer
        // does not also point to one, ADTProperty::from_ptr() will catch it.
        let ptr: usize = unsafe {
            self.as_ptr()
                .add(size_of::<[c_char; 32]>())
                .add(size_of::<u32>())
                .add((self.size as usize + (ADT_ALIGN - 1)) & !(ADT_ALIGN - 1)) as usize
        };
        ADTProperty::from_ptr(ptr)
    }

    fn next_property_mut(&self) -> Result<&'static mut ADTProperty, AdtError> {
        // SAFETY: We know we are a valid property
        let ptr: usize = unsafe {
            self.as_ptr()
                .add(32)
                .add(4)
                .add((self.size as usize + (ADT_ALIGN - 1)) & !(ADT_ALIGN - 1)) as usize
        };
        ADTProperty::from_ptr_mut(ptr)
    }

    pub fn name(&self) -> &str {
        let bytes = unsafe { core::slice::from_raw_parts(self.name.as_ptr() as *const u8, 32) };
        CStr::from_bytes_until_nul(bytes)
            .ok()
            .and_then(|name| name.to_str().ok())
            .unwrap_or("")
    }

    pub fn str(&self) -> Result<&str, AdtError> {
        match CStr::from_bytes_until_nul(&self.value) {
            Ok(cs) => match cs.to_str() {
                Ok(s) => Ok(s),
                Err(_e) => Err(AdtError::BadValue),
            },
            Err(_e) => Err(AdtError::BadValue),
        }
    }

    pub fn str_iter<'a>(&'a self) -> ADTPropertyStringIterator<'a> {
        ADTPropertyStringIterator {
            value: unsafe { core::slice::from_raw_parts(self.value.as_ptr(), self.size as usize) },
        }
    }

    pub fn set(&mut self, val: &[u8]) -> Result<usize, AdtError> {
        if val.len() != self.size as usize {
            return Err(AdtError::BadLength);
        }

        unsafe {
            core::ptr::copy_nonoverlapping(
                val.as_ptr(),
                self.value.as_mut_ptr(),
                self.size as usize,
            );
        }

        Ok(self.size as usize)
    }

    /// Copy an ADTProperty's value to a preallocated buffer
    fn copy_raw(&self, ptr: usize) -> Result<usize, AdtError> {
        // SAFETY: Callers are reponsible for allocating self.size bytes at ptr,
        // and we never reach this code if we aren't already certain that we are
        // a valid property
        unsafe {
            core::ptr::copy_nonoverlapping(self.value.as_ptr(), ptr as *mut u8, self.size as usize);
        }

        Ok(self.size as usize)
    }

    pub fn u32(&self) -> Result<u32, AdtError> {
        if self.size != 4 {
            return Err(AdtError::BadLength);
        }

        Ok(u32::from_ne_bytes(self.value[..4].try_into().unwrap()))
    }

    pub fn u64(&self) -> Result<u64, AdtError> {
        if self.size != 8 {
            return Err(AdtError::BadLength);
        }

        Ok(u64::from_ne_bytes(self.value[..8].try_into().unwrap()))
    }
}

extern "C" {
    static adt: *const c_void; // Global, immutable
}

unsafe extern "C" {
    unsafe fn adt_get_size() -> c_uint;
}

/// The node at an offset the C API hands in.
///
/// Offsets come from C callers and may be error codes or point anywhere, so the
/// pointer is formed with wrapping arithmetic and checked by NodeHeader::from_ptr().
fn node_at(offset: c_int) -> Result<&'static NodeHeader, AdtError> {
    let offset = usize::try_from(offset).map_err(|_| AdtError::BadOffset)?;
    NodeHeader::from_ptr(unsafe { adt }.wrapping_byte_add(offset) as *const NodeHeader)
}

/// The property at an offset the C API hands in; see node_at().
fn property_at(offset: c_int) -> Result<&'static ADTProperty, AdtError> {
    let offset = usize::try_from(offset).map_err(|_| AdtError::BadOffset)?;
    ADTProperty::from_ptr((unsafe { adt } as usize).wrapping_add(offset))
}

/// The C API offset of something inside the ADT.
fn offset_of(ptr: *const u8) -> c_int {
    (ptr as usize).wrapping_sub(unsafe { adt } as usize) as c_int
}

fn offset_or_error(res: Result<*const u8, AdtError>) -> c_int {
    match res {
        Ok(ptr) => offset_of(ptr),
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub extern "C" fn adt_index_proxy_enter() -> bool {
    update(&INDEX_OWNER, Ordering::AcqRel, Ordering::Relaxed, |depth| {
        (depth < TRAVERSING - 1).then(|| depth + 1)
    })
    .is_ok()
}

/// # Safety
/// The caller owns one successful proxy entry and releases it exactly once.
#[no_mangle]
pub unsafe extern "C" fn adt_index_proxy_exit() {
    // Invalidate before the last release can admit a new reader. Each
    // successful enter has exactly one exit, including device read errors.
    INDEX_DIRTY.store(true, Ordering::Relaxed);
    let _ = update(&INDEX_OWNER, Ordering::AcqRel, Ordering::Relaxed, |d| {
        Some(d.wrapping_sub(1))
    });
}

/// Serialize raw writes even through virtual aliases or indirect destinations.
#[no_mangle]
pub extern "C" fn adt_proxy_write_begin() -> c_int {
    // Raw proxy stores never borrow the ADT. They may run while a remote
    // callback is pending, including guest exception context writeback.
    if update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Relaxed, |n| {
        (n & (READERS | WRITING) == 0 && (n & DISPATCH == 0 || dispatch_owner()))
            .then_some(n | WRITING)
    })
    .is_ok()
    {
        1
    } else {
        -1
    }
}

/// No submitter may enter with a native borrow or an active raw transfer.
/// Other submitters can enter, including from a synchronous guest trap.
/// Publish the completion probe before dropping this count.
#[no_mangle]
pub extern "C" fn adt_proxy_submit_begin() -> c_int {
    if update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Relaxed, |n| {
        (n & (READERS | WRITING) == 0
            && n & SUBMITTERS != SUBMITTERS
            && (n & DISPATCH == 0 || dispatch_owner()))
        .then(|| n + SUBMIT)
    })
    .is_ok()
    {
        4
    } else {
        -1
    }
}

/// # Safety
/// Release one successful submission after registering outstanding callbacks.
#[no_mangle]
pub unsafe extern "C" fn adt_proxy_submit_end() {
    INDEX_DIRTY.store(true, Ordering::Relaxed);
    let _ = update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Relaxed, |n| {
        Some(n.wrapping_sub(SUBMIT))
    });
}

/// Reserve the ADT for a local synchronous proxy callback (`P_CALL` and
/// exception-level call variants). Unlike `adt_proxy_dispatch_begin()`, a
/// callback may still start while remote SMP workers are pending; reads and
/// writes on this CPU are admitted only once no concurrent writer is active,
/// while other CPUs remain excluded for the duration of the callback.
/// `pending` stays armed for the callback so any remote worker launched before
/// `proxy_process()` returns is observed immediately.
#[no_mangle]
pub extern "C" fn adt_proxy_call_begin(pending: Option<extern "C" fn() -> bool>) -> c_int {
    let probe = pending.map_or(core::ptr::null_mut(), |f| f as *mut ());
    if update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Relaxed, |n| {
        (n == 0).then_some(DISPATCH)
    })
    .is_ok()
    {
        let _ = remote_writer_pending(true);
        CALL_SMP_PROBE.store(probe, Ordering::Release);
        DISPATCH_CPU.store(cpu_cookie(), Ordering::Release);
        return 2;
    }
    if dispatch_owner() {
        match update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Acquire, |n| {
            (n == GUEST).then_some(DISPATCH)
        }) {
            Ok(_) => {
                CALL_SMP_PROBE.store(probe, Ordering::Release);
                return 5;
            }
            Err(DISPATCH) => {
                if !probe.is_null() {
                    CALL_SMP_PROBE.store(probe, Ordering::Release);
                }
                return 3;
            }
            Err(_) => {}
        }
    }
    adt_proxy_submit_begin()
}

/// Reserve the ADT for an ordinary proxy command, including its internal ADT
/// lookups. A reader on any CPU prevents entry. Retained native handles still
/// count as readers after the command returns.
#[no_mangle]
pub extern "C" fn adt_proxy_dispatch_begin() -> c_int {
    reserve_dispatch(DISPATCH)
}

#[no_mangle]
pub extern "C" fn adt_proxy_guest_begin() -> c_int {
    reserve_dispatch(GUEST)
}

fn reserve_dispatch(mode: usize) -> c_int {
    if update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Relaxed, |n| {
        (n == 0).then_some(DISPATCH)
    })
    .is_err()
    {
        // A synchronous service can enter the exception proxy on its own
        // CPU. A live borrowed node or an interrupted raw transfer refuses entry.
        if mode != DISPATCH || !dispatch_owner() {
            return -1;
        }
        // Nested ADT-dependent services need ordinary dispatch exclusion for
        // their full C pointer lifetime, even inside the primary guest.
        match update(&ADT_ACCESS, Ordering::AcqRel, Ordering::Acquire, |n| {
            (n == GUEST).then_some(DISPATCH)
        }) {
            Ok(_) => {
                if remote_writer_pending(false) {
                    let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
                        Some(n ^ RESERVATION)
                    });
                    return -1;
                }
                return 5;
            }
            Err(DISPATCH) if !remote_writer_pending(false) => return 3,
            Err(_) => return -1,
        }
    }
    // DISPATCH is exclusive and its owner has not been published yet. Retire
    // idle callbacks before the handler can reuse a spin slot for a watchdog.
    if remote_writer_pending(true) {
        let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
            Some(n & !RESERVATION)
        });
        return -1;
    }
    DISPATCH_CPU.store(cpu_cookie(), Ordering::Release);
    if mode == GUEST {
        let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
            Some(n ^ (DISPATCH | GUEST))
        });
    }
    2
}

/// # Safety
/// Return a completed nested service's reservation to the outer guest.
#[no_mangle]
pub unsafe extern "C" fn adt_proxy_guest_resume() {
    INDEX_DIRTY.store(true, Ordering::Relaxed);
    CALL_SMP_PROBE.store(core::ptr::null_mut(), Ordering::Release);
    let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
        Some(n ^ RESERVATION)
    });
}

/// # Safety
/// Release exactly one successful dispatch reservation on the owning CPU.
#[no_mangle]
pub unsafe extern "C" fn adt_proxy_dispatch_end() {
    INDEX_DIRTY.store(true, Ordering::Relaxed);
    CALL_SMP_PROBE.store(core::ptr::null_mut(), Ordering::Release);
    DISPATCH_CPU.store(0, Ordering::Release);
    let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
        Some(n & !RESERVATION)
    });
}

/// DMA or a persistent device mapping can outlast its request (including a
/// timeout). Exclude the installed tree from these physical destinations.
#[no_mangle]
pub extern "C" fn adt_proxy_dma_allowed(addr: usize, len: usize) -> bool {
    let base = unsafe { adt } as usize;
    let size = unsafe { adt_get_size() } as usize;
    if len == 0 || size == 0 {
        return true;
    }
    // All supported DART PTEs encode at least 40 physical address bits.
    // Compare modulo the narrowest format to cover aliases created by PTE
    // truncation, including an interval that crosses the encoding boundary.
    const PA_MASK: usize = ((1u64 << 40) - 1) as usize;
    addr.checked_add(len).is_some()
        && (addr.wrapping_sub(base) & PA_MASK) >= size
        && (base.wrapping_sub(addr) & PA_MASK) >= len
}

/// # Safety
/// The caller owns an exclusive write lease returned by adt_proxy_write_begin.
#[no_mangle]
pub unsafe extern "C" fn adt_proxy_memwrite_end() {
    INDEX_DIRTY.store(true, Ordering::Relaxed);
    let _ = update(&ADT_ACCESS, Ordering::Release, Ordering::Relaxed, |n| {
        Some(n & !WRITING)
    });
}

#[no_mangle]
pub unsafe extern "C" fn adt_check_header(_dt: *const c_void) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    match NodeHeader::root() {
        Ok(_) => 0,
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_first_property_offset(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    offset_or_error(
        node_at(offset)
            .and_then(|n| n.first_property())
            .map(|p| p.as_ptr()),
    )
}

/// The property after the one at `offset`. Past a node's last property this
/// reads whatever follows (a child node header) as a property, and returns an
/// error if that does not look like one; ADT_FOREACH_PROPERTY calls it there but
/// does not use what it returns.
#[no_mangle]
pub unsafe extern "C" fn adt_next_property_offset(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    offset_or_error(
        property_at(offset)
            .and_then(|p| p.next_property())
            .map(|p| p.as_ptr()),
    )
}

#[no_mangle]
pub unsafe extern "C" fn adt_first_child_offset(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    offset_or_error(
        node_at(offset)
            .and_then(|n| n.first_child())
            .map(|c| c.as_ptr()),
    )
}

#[no_mangle]
pub unsafe extern "C" fn adt_next_sibling_offset(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    offset_or_error(
        node_at(offset)
            .and_then(|n| n.next_sibling())
            .map(|s| s.as_ptr()),
    )
}

#[no_mangle]
pub unsafe extern "C" fn adt_get_child_count(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    match node_at(offset) {
        Ok(n) => n.child_count as c_int,
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_get_property_count(_dt: *const c_void, offset: c_int) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    match node_at(offset) {
        Ok(n) => n.property_count as c_int,
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_get_property_by_offset(
    _dt: *const c_void,
    offset: c_int,
) -> *const c_void {
    let Some(_access) = AdtRead::acquire() else {
        return core::ptr::null();
    };
    match property_at(offset) {
        Ok(p) => p as *const ADTProperty as *const c_void,
        Err(_) => core::ptr::null(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_get_property(
    _dt: *const c_void,
    offset: c_int,
    name: *const c_char,
) -> *const c_void {
    let Some(_access) = AdtRead::acquire() else {
        return core::ptr::null();
    };
    let strname: &str = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    match node_at(offset).and_then(|n| n.named_prop(strname)) {
        Ok(p) => p.as_ptr() as *const c_void,
        Err(_) => core::ptr::null(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_getprop(
    _dt: *const c_void,
    offset: c_int,
    name: *const c_char,
    lenp: *mut c_uint,
) -> *const c_void {
    let Some(_access) = AdtRead::acquire() else {
        return core::ptr::null();
    };
    let strname: &str = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    let p = match node_at(offset).and_then(|n| n.named_prop(strname)) {
        Ok(prop) => prop,
        Err(_) => return core::ptr::null(),
    };

    if !lenp.is_null() {
        unsafe { *lenp = p.size as u32 }
    }

    p.value.as_ptr() as *const c_void
}

#[no_mangle]
pub unsafe extern "C" fn adt_getprop_by_offset(
    _dt: *const c_void,
    offset: c_int,
    namep: *mut *const c_char,
    lenp: *mut c_uint,
) -> *const c_void {
    let Some(_access) = AdtRead::acquire() else {
        return core::ptr::null();
    };
    let p = match property_at(offset) {
        Ok(prop) => prop,
        Err(_) => return core::ptr::null(),
    };

    if !namep.is_null() {
        unsafe { *namep = p.name.as_ptr() }
    }

    if !lenp.is_null() {
        unsafe { *lenp = p.size as u32 }
    }

    p.value.as_ptr() as *const c_void
}

#[no_mangle]
pub unsafe extern "C" fn adt_setprop(
    _dt: *const c_void,
    offset: c_int,
    name: *const c_char,
    val: *const c_void,
    len: c_size_t,
) -> c_int {
    let Some(_access) = AdtWrite::acquire() else {
        return AdtError::BadValue as c_int;
    };
    let buf: &[u8];
    let strname: &str;
    unsafe {
        buf = core::slice::from_raw_parts(val as *const u8, len as usize);
        strname = CStr::from_ptr(name).to_str().unwrap();
    };

    let p = match node_at(offset).and_then(|n| n.named_prop_mut(strname)) {
        Ok(prop) => prop,
        Err(e) => return e as c_int,
    };

    match p.set(buf) {
        Ok(sz) => sz.try_into().unwrap(),
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_subnode_offset(
    _dt: *const c_void,
    offset: c_int,
    name: *const c_char,
) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    let strname: &str = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    offset_or_error(
        node_at(offset)
            .and_then(|n| n.subnode_by_name(strname))
            .map(|s| s.as_ptr()),
    )
}

/// A node that cannot be read, or whose compatible list cannot, is not compatible.
#[no_mangle]
pub unsafe extern "C" fn adt_is_compatible(
    _dt: *const c_void,
    offset: c_int,
    compat: *const c_char,
) -> bool {
    let Some(_access) = AdtRead::acquire() else {
        return false;
    };
    let strcompat: &str = unsafe { CStr::from_ptr(compat).to_str().unwrap() };
    node_at(offset)
        .and_then(|n| n.is_compatible(strcompat))
        .unwrap_or(false)
}

#[no_mangle]
pub unsafe extern "C" fn adt_is_compatible_at(
    _dt: *const c_void,
    offset: c_int,
    compat: *const c_char,
    index: usize,
) -> bool {
    let Some(_access) = AdtRead::acquire() else {
        return false;
    };
    let strcompat: &str = unsafe { CStr::from_ptr(compat).to_str().unwrap() };
    // A node without that many compatible entries is simply not compatible.
    node_at(offset).ok().and_then(|n| n.compatible(index)) == Some(strcompat)
}

/// NULL for a node that cannot be read or has no valid "name", as libfdt's fdt_get_name().
#[no_mangle]
pub unsafe extern "C" fn adt_get_name(_dt: *const c_void, offset: c_int) -> *const c_char {
    let Some(_access) = AdtRead::acquire() else {
        return core::ptr::null();
    };
    match node_at(offset).and_then(|n| n.name()) {
        Ok(name) => name.as_ptr() as *const c_char,
        Err(_) => core::ptr::null(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_getprop_copy(
    _dt: *const c_void,
    offset: c_int,
    name: *const c_char,
    out: *mut c_void,
    len: c_size_t,
) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    let strname: &str = unsafe { CStr::from_ptr(name).to_str().unwrap() };

    let p = match node_at(offset).and_then(|n| n.named_prop(strname)) {
        Ok(prop) => prop,
        Err(e) => return e as c_int,
    };

    if p.size as usize != len {
        return AdtError::BadLength as c_int;
    }
    if len == 0 {
        return 0;
    }

    match p.copy_raw(out as usize) {
        Ok(l) => {
            if l != len {
                return AdtError::BadLength as c_int;
            } else {
                return len as c_int;
            }
        }
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_path_offset_trace(
    _dt: *const c_void,
    path: *const c_char,
    offsets: *mut i32,
) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    let strpath: &str = unsafe { CStr::from_ptr(path).to_str().unwrap() };

    // We don't know how deep the path will be, but we do know that it can't be
    // deeper than 8 nodes
    let mut trace = [None; ADT_MAX_DEPTH];
    match NodeHeader::from_path_trace(strpath, Some(&mut trace)) {
        Ok(n) => {
            if !offsets.is_null() {
                for (i, entry) in trace.into_iter().enumerate() {
                    let offset = entry.unwrap_or_default() as i32;
                    unsafe { *offsets.add(i) = offset };
                    if offset == 0 {
                        break;
                    }
                }
            }
            offset_of(n.as_ptr())
        }
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_path_offset(_dt: *const c_void, path: *const c_char) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    let strpath: &str = unsafe { CStr::from_ptr(path).to_str().unwrap() };

    match NodeHeader::from_path(strpath) {
        Ok(n) => offset_of(n.as_ptr()),
        Err(e) => e as c_int,
    }
}

#[no_mangle]
pub unsafe extern "C" fn adt_get_reg(
    _dt: *const c_void,
    offsets: *mut i32,
    prop: *const c_char,
    i: c_int,
    paddr: *mut u64,
    psize: *mut u64,
) -> c_int {
    let Some(_access) = AdtRead::acquire() else {
        return AdtError::BadValue as c_int;
    };
    if offsets.is_null() || prop.is_null() || i < 0 {
        return AdtError::BadValue as c_int;
    }
    let strname = match unsafe { CStr::from_ptr(prop) }.to_str() {
        Ok(name) => name,
        Err(_) => return AdtError::BadValue as c_int,
    };
    let mut refs: [Option<&'static NodeHeader>; ADT_MAX_DEPTH] = [None; ADT_MAX_DEPTH];

    unsafe {
        // Unlike adt_path_offset_trace(), we need to know
        // the exact number of nodes in the path.
        if *offsets == 0 {
            return AdtError::BadOffset as c_int;
        }

        // The C path ABI has at most eight entries; shorter paths end in zero.
        // Bound the scan; an unbounded i32 sentinel scan can also be lowered
        // to libc wcslen by LLVM, which is unavailable in this freestanding image.
        for (depth, slot) in refs.iter_mut().enumerate() {
            let offset = *offsets.add(depth);
            if offset == 0 {
                break;
            }
            if offset < 0 {
                return AdtError::BadOffset as c_int;
            }
            *slot = match NodeHeader::from_ptr(
                adt.wrapping_add(offset as usize) as *const NodeHeader
            ) {
                Ok(node) => Some(node),
                Err(e) => return e as c_int,
            };
        }
    }

    match reg_from_nodes(&refs, strname, i) {
        Ok((a, s)) => {
            if !paddr.is_null() {
                unsafe {
                    *paddr = a;
                }
            }

            if !psize.is_null() {
                unsafe {
                    *psize = s;
                }
            }

            return 0;
        }
        Err(e) => {
            return e as c_int;
        }
    }
}
