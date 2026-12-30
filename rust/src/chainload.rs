// SPDX-License-Identifier: MIT AND GPL-2.0-only
#![deny(unsafe_op_in_unsafe_fn)]

use crate::c_size_t;
use crate::gpt;
use crate::nvme;
use crate::println;
use crate::trial;
use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;
use core::ffi::{c_char, c_int, c_void, CStr};
use fatfs::{FileSystem, FsOptions, Read};
use uuid::Uuid;

#[derive(Debug)]
pub enum Error {
    FATError(fatfs::Error<nvme::Error>),
    GPTError(gpt::Error<nvme::Error>),
    BadArgs,
    PartitionNotFound,
    FileNotFound,
    AmbiguousFile,
    InvalidFile,
    OutOfMemory,
    UnexpectedEof,
}

impl From<fatfs::Error<nvme::Error>> for Error {
    fn from(err: fatfs::Error<nvme::Error>) -> Error {
        Error::FATError(err)
    }
}

fn valid_fat_path(path: &str) -> bool {
    !path.is_empty()
        && path
            .bytes()
            .all(|byte| (0x20..0x7f).contains(&byte) && byte != b';' && byte != b'\\')
        && path
            .split('/')
            .all(|component| !component.is_empty() && component != "." && component != "..")
}

#[cfg(test)]
mod path_tests {
    use super::valid_fat_path;

    #[test]
    fn stage1_path_grammar() {
        assert!(valid_fat_path("aurora/stage2.bin"));
        for path in [
            "aurora/a\0b",
            "aurora/a\x1fb",
            "aurora//b",
            "aurora/./b",
            "aurora/../b",
        ] {
            assert!(!valid_fat_path(path), "accepted {path:?}");
        }
    }
}

/// rust_load_image() on a whole disk, read through nvme.rs: a GPT with a FAT32 volume.
#[cfg(test)]
mod disk_tests {
    use super::{rust_free_image, rust_load_image, NO_IMAGE};
    use crate::nvme::tests::{set_bad_block, with_image};
    use crate::nvme::SECTOR_SIZE;
    use fatfs::{FileSystem, FsOptions, IoBase, Read, Seek, SeekFrom, Write};
    use std::{cell::RefCell, ffi::CString, ptr::null_mut, rc::Rc};
    use uuid::Uuid;

    const ESP: &str = "5a1e0f2b-3c4d-4e5f-8a9b-0c1d2e3f4051";
    const FIRST: usize = 3;

    /// A volume in memory. Clones share it, so it survives its FileSystem.
    #[derive(Clone)]
    struct Mem(Rc<RefCell<Vec<u8>>>, usize);

    impl IoBase for Mem {
        type Error = ();
    }
    impl Read for Mem {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, ()> {
            let data = self.0.borrow();
            let n = buf.len().min(data.len() - self.1);
            buf[..n].copy_from_slice(&data[self.1..self.1 + n]);
            self.1 += n;
            Ok(n)
        }
    }
    impl Write for Mem {
        fn write(&mut self, buf: &[u8]) -> Result<usize, ()> {
            self.0.borrow_mut()[self.1..self.1 + buf.len()].copy_from_slice(buf);
            self.1 += buf.len();
            Ok(buf.len())
        }
        fn flush(&mut self) -> Result<(), ()> {
            Ok(())
        }
    }
    impl Seek for Mem {
        fn seek(&mut self, pos: SeekFrom) -> Result<u64, ()> {
            self.1 = match pos {
                SeekFrom::Start(n) => n as usize,
                SeekFrom::Current(n) => (self.1 as i64 + n) as usize,
                SeekFrom::End(n) => (self.0.borrow().len() as i64 + n) as usize,
            };
            Ok(self.1 as u64)
        }
    }

    fn put(to: &mut [u8], at: usize, bytes: &[u8]) {
        to[at..at + bytes.len()].copy_from_slice(bytes);
    }

    fn crc32(bytes: &[u8]) -> [u8; 4] {
        let crc = bytes.iter().fold(!0u32, |crc, &b| {
            (0..8).fold(crc ^ b as u32, |c, _| {
                (c >> 1) ^ (0xedb8_8320 & (c & 1).wrapping_neg())
            })
        });
        (!crc).to_le_bytes()
    }

    /// 64 blocks of FAT32 (marked as such: far below its usual cluster count) with `files`.
    fn volume(files: &[(&str, &[u8])]) -> Vec<u8> {
        let mut v = vec![0u8; 64 * SECTOR_SIZE];
        put(&mut v, 0, &[0xeb, 0x58, 0x90]);
        put(&mut v, 11, &(SECTOR_SIZE as u16).to_le_bytes());
        // blocks per cluster, reserved blocks, FATs
        put(&mut v, 13, &[1, 8, 0, 2]);
        v[21] = 0xf8;
        put(&mut v, 32, &64u32.to_le_bytes());
        // blocks per FAT; the root directory's cluster, FSInfo, backup boot sector
        put(&mut v, 36, &[1]);
        put(&mut v, 44, &[2, 0, 0, 0, 1, 0, 6]);
        put(&mut v, 64, &[0x80, 0, 0x29]);
        put(&mut v, 71, b"EFI        FAT32   ");
        put(&mut v, 510, &[0x55, 0xaa]);
        v.copy_within(..SECTOR_SIZE, 6 * SECTOR_SIZE);
        put(&mut v, SECTOR_SIZE, b"RRaA");
        put(&mut v, SECTOR_SIZE + 484, b"rrAa");
        put(&mut v, SECTOR_SIZE + 488, &[0xff; 8]);
        put(&mut v, SECTOR_SIZE + 510, &[0x55, 0xaa]);
        for fat in [8, 9] {
            let entries = [0x0fff_fff8u32, 0x0fff_ffff, 0x0fff_ffff];
            for (i, entry) in entries.iter().enumerate() {
                put(&mut v, fat * SECTOR_SIZE + 4 * i, &entry.to_le_bytes());
            }
        }

        let mem = Mem(Rc::new(RefCell::new(v)), 0);
        let fs = FileSystem::new(mem.clone(), FsOptions::new()).unwrap();
        for (path, data) in files {
            for (i, _) in path.match_indices('/') {
                fs.root_dir().create_dir(&path[..i]).unwrap();
            }
            let mut file = fs.root_dir().create_file(path).unwrap();
            file.write_all(data).unwrap();
        }
        fs.unmount().unwrap();
        let v = mem.0.borrow().clone();
        v
    }

    fn disk(volume: &[u8]) -> Vec<u8> {
        let last = FIRST + volume.len() / SECTOR_SIZE - 1;
        let mut d = vec![0u8; FIRST * SECTOR_SIZE];
        let entry = 2 * SECTOR_SIZE;
        d[entry] = 1; // any type
        let uuid = Uuid::parse_str(ESP).unwrap().to_bytes_le();
        put(&mut d, entry + 16, &uuid);
        put(&mut d, entry + 32, &(FIRST as u64).to_le_bytes());
        put(&mut d, entry + 40, &(last as u64).to_le_bytes());
        let header = &mut [0u8; 92];
        put(header, 0, b"EFI PART");
        put(header, 8, &[0, 0, 1, 0, 92]);
        put(header, 24, &1u64.to_le_bytes());
        put(header, 32, &(last as u64 + 1).to_le_bytes());
        put(header, 40, &(FIRST as u64).to_le_bytes());
        put(header, 48, &(last as u64).to_le_bytes());
        put(header, 72, &2u64.to_le_bytes());
        put(header, 80, &[1, 0, 0, 0, 128]);
        put(header, 88, &crc32(&d[entry..entry + 128]));
        let crc = crc32(header);
        put(header, 16, &crc);
        put(&mut d, SECTOR_SIZE, header);
        d.extend_from_slice(volume);
        d
    }

    /// What rust_load_image() returns for m1n1/boot-ctxr.bin, with a block that cannot be read.
    fn code(volume: &[u8], bad: Option<usize>) -> i32 {
        let spec = CString::new(format!("{ESP};m1n1/boot-ctxr.bin")).unwrap();
        let (mut image, mut size) = (null_mut(), 0);
        with_image(0, &disk(volume), || unsafe {
            if let Some(bad) = bad {
                set_bad_block(bad as u64);
            }
            let (spec, none) = (spec.as_ptr(), null_mut());
            let ret = rust_load_image(spec, &mut image, &mut size, null_mut(), none, 0);
            if ret == 0 {
                rust_free_image(image, size);
            }
            ret
        })
    }

    fn find(volume: &[u8], bytes: &[u8]) -> usize {
        let mut found = (0..volume.len()).filter(|&i| volume[i..].starts_with(bytes));
        let at = found.next().unwrap();
        assert!(found.next().is_none());
        at
    }

    /// chainload.c takes the spare for NO_IMAGE only.
    #[test]
    fn a_file_without_an_image_is_told_from_an_ssd_error() {
        let two_blocks = [7; SECTOR_SIZE + 1];
        let good = volume(&[("m1n1/boot-ctxr.bin", &two_blocks)]);
        assert_eq!(code(&good, None), 0);

        for files in [
            &[("m1n1/boot-ctxr.bin.prev", &two_blocks[..])][..],
            &[("m1n1/boot-ctxr.bin", b"")],
            &[("m1n1/boot-ctxr.bin/a", b"a folder")],
        ] {
            assert_eq!(code(&volume(files), None), NO_IMAGE);
        }
        let entry = find(&good, b"BOOT-C~1BIN");
        // The directory promises a third block, but the FAT has only two for the file.
        let mut cut = good.clone();
        put(
            &mut cut,
            entry + 28,
            &(2 * SECTOR_SIZE as u32 + 1).to_le_bytes(),
        );
        assert_eq!(code(&cut, None), NO_IMAGE);
        // The long name does not belong to the entry any more: only BOOT-C~1.BIN is left.
        let mut renamed = good.clone();
        renamed[entry - 32 + 13] ^= 1;
        assert_eq!(code(&renamed, None), NO_IMAGE);

        // Two files that fit the name: which one is right?
        let mut two = volume(&[
            ("m1n1/boot-ctxr.bin", &two_blocks),
            ("m1n1/boot-ctxr.biX", &two_blocks),
        ]);
        let last = find(&two, b"i\0X\0") + 2;
        two[last] = b'n';
        assert_eq!(code(&two, None), -1);

        // One bad block, wherever it is, never makes a good file look like a missing one.
        let failed = (0..FIRST + 64).filter(|&bad| match code(&good, Some(bad)) {
            0 => false,
            ret => {
                assert_eq!(ret, -1, "block {bad}");
                true
            }
        });
        // GPT (2), boot sector, FSInfo, FAT, root directory, m1n1, the file's two blocks
        assert!(failed.count() >= 9);
    }
}

impl From<gpt::Error<nvme::Error>> for Error {
    fn from(err: gpt::Error<nvme::Error>) -> Error {
        Error::GPTError(err)
    }
}

type Root<'a> =
    fatfs::Dir<'a, nvme::NVMEStorage, fatfs::NullTimeProvider, fatfs::LossyOemCpConverter>;

/// The largest file any path here loads.
const MAX_FILE_SIZE: usize = 256 * 1024 * 1024;

/// Read `path`. One of more than `max_size` bytes is refused before anything is allocated for it.
fn read_file(root: &Root, path: &str, max_size: usize) -> Result<Vec<u8>, Error> {
    let (parent, file_name) = path.rsplit_once('/').unwrap_or(("", path));
    let dir = if parent.is_empty() {
        root.clone()
    } else {
        root.open_dir(parent)?
    };
    let mut matched = None;
    for result in dir.iter() {
        let entry = result?;
        if entry.eq_name(file_name) {
            if matched.is_some() {
                return Err(Error::AmbiguousFile);
            }
            matched = Some(entry);
        }
    }
    let entry = matched.ok_or(Error::FileNotFound)?;
    if !entry.is_file() {
        return Err(Error::InvalidFile);
    }
    let size = entry.len() as usize;
    if size == 0 || size > max_size {
        return Err(Error::InvalidFile);
    }
    let mut file = entry.to_file();

    println!("File size: {}", size);

    let mut buf = Vec::new();
    buf.try_reserve_exact(size)
        .map_err(|_| Error::OutOfMemory)?;
    buf.resize(size, 0);
    let mut slice = &mut buf[..];
    while !slice.is_empty() {
        let read = file.read(slice)?;
        if read == 0 {
            return Err(Error::UnexpectedEof);
        }
        slice = &mut slice[read..];
    }
    println!("File read successfully");

    Ok(buf)
}

/// Spend an armed aura-try marker at the ESP root and return the path it names (trial.rs), if
/// `valid` accepts it.
fn take_trial(root: &Root, offset: u64, sectors: u64, valid: fn(&str) -> bool) -> Option<String> {
    let entry = root
        .iter()
        .filter_map(|r| r.ok())
        .find(|e| e.is_file() && e.eq_name(trial::MARKER))?;
    let len = entry.len() as usize;
    if len < trial::ARMED.len() + 2 || len > nvme::SECTOR_SIZE {
        println!("aura-try: ignoring a marker of {} bytes", len);
        return None;
    }
    let mut contents = vec![0u8; len];
    let mut file = entry.to_file();
    let mut slice = &mut contents[..];
    while !slice.is_empty() {
        match file.read(slice) {
            Ok(0) | Err(_) => return None,
            Ok(n) => slice = &mut slice[n..],
        }
    }
    let Some(path) = trial::armed_path(&contents) else {
        println!("aura-try: marker is spent");
        return None;
    };
    if !valid(path) {
        println!("aura-try: ignoring an invalid path");
        return None;
    }
    let first = file.extents().next()?.ok()?;
    let block = first.offset / nvme::SECTOR_SIZE as u64;
    if first.offset % nvme::SECTOR_SIZE as u64 != 0 || block >= sectors {
        println!("aura-try: marker data is not block aligned");
        return None;
    }
    if !trial::spend(&mut trial::Nvme(1), offset + block, &contents) {
        println!("aura-try: could not spend the marker, booting the configured image");
        return None;
    }
    println!("aura-try: marker spent, trying {}", path);
    Some(String::from(path))
}

/// Open the FAT file system of the partition `uuid`; also its first block and length.
fn open_esp(uuid: Uuid) -> Result<(FileSystem<nvme::NVMEStorage>, u64, u64), Error> {
    let part = {
        let storage = nvme::NVMEStorage::new(1, 0);
        let mut pt = gpt::GPT::new(storage)?;

        println!("Searching for the requested partition");
        pt.find_by_partuuid(uuid)?.ok_or(Error::PartitionNotFound)?
    };

    let offset = part.get_starting_lba();
    let sectors = part
        .get_ending_lba()
        .checked_sub(offset)
        .and_then(|n| n.checked_add(1))
        .ok_or(Error::BadArgs)?;

    println!("Partition offset: {}", offset);

    let storage = nvme::NVMEStorage::new(1, offset)
        .with_extent(sectors)
        .map_err(|_| Error::BadArgs)?
        .with_read_budget(512 * 1024 * 1024 / 4096);
    let opts = FsOptions::new().update_accessed_date(false);

    Ok((FileSystem::new(storage, opts)?, offset, sectors))
}

/// A boot= trial names "<kernel>;<dtb>;<initramfs>[;<initramfs>...]", the initramfs `-` for none
/// (a lone field only), with at most BOOT_INITRD_MAX (boot_spec.h) initramfs pieces.
fn valid_boot_trial(line: &str) -> bool {
    const BOOT_INITRD_MAX: usize = 8;
    let fields: Vec<&str> = line.split(';').collect();
    if fields.len() < 3 || fields.len() > 2 + BOOT_INITRD_MAX {
        return false;
    }
    if fields.len() == 3 && fields[2] == "-" {
        return valid_fat_path(fields[0]) && valid_fat_path(fields[1]);
    }
    if fields[2..].iter().any(|&f| f == "-") {
        return false;
    }
    fields.iter().all(|f| valid_fat_path(f))
}

/*
 * trial: None to leave any aura-try marker alone. Otherwise a NUL-terminated buffer: empty to
 * take an armed marker (and receive the path it names), or the path of a trial already taken.
 */
fn load_image(
    spec: &str,
    proxy_request: Option<&mut bool>,
    trial: Option<&mut [u8]>,
) -> Result<Vec<u8>, Error> {
    println!("Chainloading from the ESP");

    let mut args = spec.split(';');

    let uuid = Uuid::parse_str(args.next().ok_or(Error::BadArgs)?).or(Err(Error::BadArgs))?;
    let path = args.next().ok_or(Error::BadArgs)?;
    if args.next().is_some() || !valid_fat_path(path) {
        return Err(Error::BadArgs);
    }

    let (fs, offset, sectors) = open_esp(uuid)?;
    let root = fs.root_dir();
    // An "aura-proxy" file at the ESP root asks Stage 1 to wait for a host before booting.
    if let Some(marker) = proxy_request {
        *marker = false;
        for result in root.iter() {
            let entry = result?;
            if entry.is_file() && entry.eq_name("aura-proxy") {
                *marker = true;
            }
        }
    }

    if let Some(buf) = trial {
        let taken = match buf.iter().position(|&b| b == 0) {
            Some(0) => take_trial(&root, offset, sectors, valid_fat_path),
            Some(end) => core::str::from_utf8(&buf[..end]).ok().map(String::from),
            None => None,
        };
        buf[0] = 0;
        if let Some(try_path) = taken {
            if try_path.len() < buf.len() {
                match read_file(&root, &try_path, MAX_FILE_SIZE) {
                    Ok(image) => {
                        buf[..try_path.len()].copy_from_slice(try_path.as_bytes());
                        buf[try_path.len()] = 0;
                        return Ok(image);
                    }
                    Err(err) => {
                        println!("aura-try: {:?}, booting the configured image", err);
                    }
                }
            }
        }
    }

    read_file(&root, path, MAX_FILE_SIZE)
}

/// The SSD could be read, but the file is missing, empty, too large or shorter than its size says
/// (chainload.c: LOAD_NO_IMAGE).
const NO_IMAGE: c_int = -2;

#[no_mangle]
pub unsafe extern "C" fn rust_load_image(
    raw_spec: *const c_char,
    image: *mut *mut c_void,
    size: *mut c_size_t,
    proxy_request: *mut bool,
    trial: *mut c_char,
    trial_capacity: c_size_t,
) -> c_int {
    if raw_spec.is_null() || image.is_null() || size.is_null() {
        return -1;
    }
    let Ok(spec) = (unsafe { CStr::from_ptr(raw_spec).to_str() }) else {
        return -1;
    };

    let marker = unsafe { proxy_request.as_mut() };
    let trial = if trial.is_null() || trial_capacity == 0 {
        None
    } else {
        Some(unsafe { core::slice::from_raw_parts_mut(trial as *mut u8, trial_capacity) })
    };
    match load_image(spec, marker, trial) {
        Ok(buf) => {
            let buf = Box::leak(buf.into_boxed_slice());
            unsafe {
                *size = buf.len();
                *image = buf.as_mut_ptr() as *mut c_void;
            }
            0
        }
        Err(err) => {
            println!("Chainload failed: {:?}", err);
            match err {
                Error::FileNotFound | Error::InvalidFile | Error::UnexpectedEof => NO_IMAGE,
                _ => -1,
            }
        }
    }
}

/// Read the file spec names (PARTUUID;path) into dst, at most cap bytes, with nothing allocated:
/// for files larger than aura's heap. In .rodata, which aura maps executable, as .text is full.
#[cfg(feature = "sptm_virt_esp")]
#[no_mangle]
#[link_section = ".rodata.xtext"]
pub unsafe extern "C" fn rust_read_into(
    raw_spec: *const c_char,
    dst: *mut c_void,
    cap: c_size_t,
    size: *mut c_size_t,
) -> c_int {
    if raw_spec.is_null() || dst.is_null() || size.is_null() {
        return -1;
    }
    let Ok(spec) = (unsafe { CStr::from_ptr(raw_spec).to_str() }) else {
        return -1;
    };
    let dst = unsafe { core::slice::from_raw_parts_mut(dst as *mut u8, cap) };
    match read_into(spec, dst) {
        Ok(n) => {
            unsafe { *size = n };
            0
        }
        Err(err) => {
            println!("Read failed: {:?}", err);
            -1
        }
    }
}

#[cfg(feature = "sptm_virt_esp")]
#[link_section = ".rodata.xtext"]
fn read_into(spec: &str, dst: &mut [u8]) -> Result<usize, Error> {
    let (uuid, path) = spec.split_once(';').ok_or(Error::BadArgs)?;
    let uuid = Uuid::parse_str(uuid).or(Err(Error::BadArgs))?;
    if !valid_fat_path(path) {
        return Err(Error::BadArgs);
    }
    let part = {
        let mut pt = gpt::GPT::new(nvme::NVMEStorage::new(1, 0))?;
        pt.find_by_partuuid(uuid)?.ok_or(Error::PartitionNotFound)?
    };
    let offset = part.get_starting_lba();
    let sectors = part
        .get_ending_lba()
        .checked_sub(offset)
        .and_then(|n| n.checked_add(1))
        .ok_or(Error::BadArgs)?;
    let storage = nvme::NVMEStorage::new(1, offset)
        .with_extent(sectors)
        .map_err(|_| Error::BadArgs)?
        .with_read_budget(512 * 1024 * 1024 / 4096);
    let fs = FileSystem::new(storage, FsOptions::new().update_accessed_date(false))?;
    let root = fs.root_dir();
    let (parent, name) = path.rsplit_once('/').unwrap_or(("", path));
    let dir = if parent.is_empty() {
        root.clone()
    } else {
        root.open_dir(parent)?
    };
    let mut found = None;
    for result in dir.iter() {
        let entry = result?;
        if entry.is_file() && entry.eq_name(name) {
            found = Some(entry);
            break;
        }
    }
    let entry = found.ok_or(Error::FileNotFound)?;
    let size = entry.len() as usize;
    if size > dst.len() {
        return Err(Error::OutOfMemory);
    }
    let mut file = entry.to_file();
    let mut slice = &mut dst[..size];
    while !slice.is_empty() {
        let read = file.read(slice)?;
        if read == 0 {
            return Err(Error::UnexpectedEof);
        }
        slice = &mut slice[read..];
    }
    Ok(size)
}

/// boot= trials (boot_storage.c): spend an armed aura-try marker on the ESP `raw_uuid` and copy
/// the "<kernel>;<dtb>;<initramfs>[;...]" line it names, NUL-terminated, into `buf`. 0 once one is taken.
#[no_mangle]
pub unsafe extern "C" fn rust_take_boot_trial(
    raw_uuid: *const c_char,
    buf: *mut c_char,
    capacity: c_size_t,
) -> c_int {
    if raw_uuid.is_null() || buf.is_null() || capacity == 0 {
        return -1;
    }
    let Some(uuid) = (unsafe { CStr::from_ptr(raw_uuid).to_str() })
        .ok()
        .and_then(|s| Uuid::parse_str(s).ok())
    else {
        return -1;
    };
    let (fs, offset, sectors) = match open_esp(uuid) {
        Ok(esp) => esp,
        Err(err) => {
            println!("aura-try: {:?}", err);
            return -1;
        }
    };
    let Some(line) = take_trial(&fs.root_dir(), offset, sectors, valid_boot_trial) else {
        return -1;
    };
    if line.len() >= capacity {
        return -1;
    }
    let out = unsafe { core::slice::from_raw_parts_mut(buf as *mut u8, capacity) };
    out[..line.len()].copy_from_slice(line.as_bytes());
    out[line.len()] = 0;
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_free_image(image: *mut c_void, size: c_size_t) {
    if !image.is_null() {
        let slice = core::ptr::slice_from_raw_parts_mut(image as *mut u8, size);
        drop(unsafe { Box::from_raw(slice) });
    }
}

#[cfg(feature = "esp_log")]
const ESP_LOG_PATH: &str = "headless/aura.log";
#[cfg(feature = "esp_log")]
const ESP_LOG_MAX_BYTES: usize = 64 * 1024;

#[cfg(feature = "esp_log")]
fn write_extents_padded(
    dev: &mut impl crate::trial::Blocks,
    base_lba: u64,
    part_sectors: u64,
    extents: &[(u64, u64)],
    data: &[u8],
) -> Result<(), ()> {
    use crate::nvme::SECTOR_SIZE;
    if extents.is_empty() {
        return Err(());
    }
    let mut total_blocks: usize = 0;
    for &(off, size) in extents {
        if off % SECTOR_SIZE as u64 != 0 || size < SECTOR_SIZE as u64 {
            return Err(());
        }
        let start_rel = off / SECTOR_SIZE as u64;
        let blocks = size / SECTOR_SIZE as u64;
        if start_rel
            .checked_add(blocks)
            .is_none_or(|end| end > part_sectors)
        {
            return Err(());
        }
        total_blocks = total_blocks.saturating_add(blocks as usize);
    }
    let max_blocks = (ESP_LOG_MAX_BYTES / SECTOR_SIZE).min(total_blocks);
    if max_blocks == 0 {
        return Err(());
    }
    let max_bytes = max_blocks * SECTOR_SIZE;
    let payload = if data.len() > max_bytes {
        &data[data.len() - max_bytes..]
    } else {
        data
    };

    let mut written = 0usize;
    let mut emitted_blocks = 0usize;
    let mut buf = crate::nvme::alloc_sector_buf();
    'outer: for &(off, size) in extents {
        let start_lba = base_lba.checked_add(off / SECTOR_SIZE as u64).ok_or(())?;
        let blocks = size / SECTOR_SIZE as u64;
        for blk in 0..blocks {
            if emitted_blocks >= max_blocks {
                break 'outer;
            }
            buf.0.fill(0);
            if written < payload.len() {
                let n = (payload.len() - written).min(SECTOR_SIZE);
                buf.0[..n].copy_from_slice(&payload[written..written + n]);
                written += n;
            }
            if !dev.write(start_lba + blk, &buf) {
                return Err(());
            }
            emitted_blocks += 1;
        }
    }
    if !dev.flush() {
        return Err(());
    }
    Ok(())
}

/// Best-effort pre-handoff console checkpoint to an existing preallocated `headless/aura.log` on the
/// ESP `raw_uuid` while NVMe is running. Silent no-op (`-1`) if the file is absent.
#[cfg(feature = "esp_log")]
#[no_mangle]
pub unsafe extern "C" fn rust_dump_esp_log(
    raw_uuid: *const c_char,
    data: *const u8,
    len: c_size_t,
) -> c_int {
    if raw_uuid.is_null() || data.is_null() || len == 0 {
        return -1;
    }
    let Some(uuid) = (unsafe { CStr::from_ptr(raw_uuid).to_str() })
        .ok()
        .and_then(|s| Uuid::parse_str(s).ok())
    else {
        return -1;
    };
    let slice = unsafe { core::slice::from_raw_parts(data, len) };
    let Ok((fs, offset, sectors)) = open_esp(uuid) else {
        return -1;
    };
    let Ok(mut file) = fs.root_dir().open_file(ESP_LOG_PATH) else {
        return -1;
    };
    let mut extents = alloc::vec::Vec::new();
    for ext in file.extents() {
        let Ok(ext) = ext else {
            return -1;
        };
        if ext.size > 0 {
            extents.push((ext.offset, ext.size as u64));
        }
    }
    drop(file);
    drop(fs);
    if write_extents_padded(&mut crate::trial::Nvme(1), offset, sectors, &extents, slice).is_ok() {
        0
    } else {
        -1
    }
}

#[cfg(all(test, feature = "esp_log"))]
mod esp_log_tests {
    use super::*;
    use crate::nvme::{SectorBuffer, SECTOR_SIZE};
    use crate::trial::Blocks;

    struct MemDisk {
        sectors: Vec<[u8; SECTOR_SIZE]>,
        fail_write: bool,
    }

    impl MemDisk {
        fn new(n: usize) -> Self {
            Self {
                sectors: vec![[0xaa; SECTOR_SIZE]; n],
                fail_write: false,
            }
        }
    }

    impl Blocks for MemDisk {
        fn read(&mut self, lba: u64, buf: &mut SectorBuffer) -> bool {
            if let Some(s) = self.sectors.get(lba as usize) {
                buf.0.copy_from_slice(s);
                true
            } else {
                false
            }
        }
        fn write(&mut self, lba: u64, buf: &SectorBuffer) -> bool {
            if self.fail_write || lba as usize >= self.sectors.len() {
                return false;
            }
            self.sectors[lba as usize].copy_from_slice(&buf.0);
            true
        }
        fn flush(&mut self) -> bool {
            true
        }
    }

    #[test]
    fn write_extents_zero_pads_and_keeps_tail_when_oversized() {
        let mut disk = MemDisk::new(8);
        let exts = [(SECTOR_SIZE as u64, (2 * SECTOR_SIZE) as u64)];
        let msg = b"boot-log: ok\n";
        assert!(write_extents_padded(&mut disk, 2, 6, &exts, msg).is_ok());
        // LBA = 2 + 1 = 3 and 4
        assert!(disk.sectors[3].starts_with(msg));
        assert!(disk.sectors[3][msg.len()..].iter().all(|&b| b == 0));
        assert!(disk.sectors[4].iter().all(|&b| b == 0));
        assert!(disk.sectors[2].iter().all(|&b| b == 0xaa));

        // Oversized input keeps the trailing bytes that fit in 2 sectors.
        let mut big = vec![b'A'; 3 * SECTOR_SIZE];
        big[2 * SECTOR_SIZE..].fill(b'Z');
        assert!(write_extents_padded(&mut disk, 2, 6, &exts, &big).is_ok());
        assert!(disk.sectors[3].iter().all(|&b| b == b'A'));
        assert!(disk.sectors[4].iter().all(|&b| b == b'Z'));
    }

    #[test]
    fn write_extents_rejects_unaligned_or_out_of_bounds() {
        let mut disk = MemDisk::new(8);
        assert!(write_extents_padded(&mut disk, 2, 6, &[], b"hi").is_err());
        assert!(write_extents_padded(&mut disk, 2, 6, &[(512, 4096)], b"hi").is_err());
        assert!(write_extents_padded(&mut disk, 2, 2, &[(4096, 8192)], b"hi").is_err());
    }
}

/// Read the file `raw_spec` names (PARTUUID;path), of at most `max_size` bytes, for direct_boot=:
/// a larger one is refused by its directory entry, with no buffer allocated. The caller frees the
/// image with rust_free_image().
#[cfg(feature = "direct_boot")]
#[no_mangle]
pub unsafe extern "C" fn rust_load_file(
    raw_spec: *const c_char,
    max_size: c_size_t,
    image: *mut *mut c_void,
    size: *mut c_size_t,
) -> c_int {
    if raw_spec.is_null() || image.is_null() || size.is_null() {
        return -1;
    }
    let Ok(spec) = (unsafe { CStr::from_ptr(raw_spec).to_str() }) else {
        return -1;
    };
    match load_file(spec, max_size) {
        Ok(buf) => {
            let buf = Box::leak(buf.into_boxed_slice());
            unsafe {
                *size = buf.len();
                *image = buf.as_mut_ptr() as *mut c_void;
            }
            0
        }
        Err(err) => {
            println!("direct-boot: load failed: {:?}", err);
            -1
        }
    }
}

#[cfg(feature = "direct_boot")]
fn load_file(spec: &str, max_size: usize) -> Result<Vec<u8>, Error> {
    let (uuid, path) = spec.split_once(';').ok_or(Error::BadArgs)?;
    let uuid = Uuid::parse_str(uuid).or(Err(Error::BadArgs))?;
    if !valid_fat_path(path) {
        return Err(Error::BadArgs);
    }
    let (fs, _, _) = open_esp(uuid)?;
    let root = fs.root_dir();
    read_file(&root, path, max_size.min(MAX_FILE_SIZE))
}

#[cfg(feature = "direct_boot")]
fn normalize_fat_path(path: &str) -> Option<&str> {
    let stripped = path.strip_prefix('/').unwrap_or(path);
    valid_fat_path(stripped).then_some(stripped)
}

#[cfg(feature = "direct_boot")]
fn open_esp_entry<'a>(
    root: &'a Root<'a>,
    path: &str,
) -> Result<
    Option<
        fatfs::DirEntry<'a, nvme::NVMEStorage, fatfs::NullTimeProvider, fatfs::LossyOemCpConverter>,
    >,
    Error,
> {
    let (parent, file_name) = path.rsplit_once('/').unwrap_or(("", path));
    let dir = if parent.is_empty() {
        root.clone()
    } else {
        match root.open_dir(parent) {
            Ok(d) => d,
            Err(fatfs::Error::NotFound) => return Ok(None),
            Err(e) => return Err(Error::FATError(e)),
        }
    };
    let mut matched = None;
    for result in dir.iter() {
        let entry = result?;
        if entry.eq_name(file_name) {
            if matched.is_some() {
                return Err(Error::AmbiguousFile);
            }
            matched = Some(entry);
        }
    }
    Ok(matched)
}

#[cfg(feature = "direct_boot")]
#[derive(Debug, PartialEq, Eq)]
enum SkipAction {
    Proceed,
    SkipPersistent,
    SkipAndSpend,
}

#[cfg(feature = "direct_boot")]
fn classify_skip_marker(contents: &[u8]) -> SkipAction {
    if contents.starts_with(trial::SPENT) {
        SkipAction::Proceed
    } else if contents.starts_with(trial::ARMED) {
        SkipAction::SkipAndSpend
    } else {
        SkipAction::SkipPersistent
    }
}

#[cfg(feature = "direct_boot")]
fn check_direct_skip(
    root: &Root,
    offset: u64,
    sectors: u64,
    skip_path: &str,
) -> Result<bool, Error> {
    let Some(entry) = open_esp_entry(root, skip_path)? else {
        return Ok(false);
    };
    if !entry.is_file() {
        return Ok(false);
    }
    let len = entry.len() as usize;
    if len == 0 || len > nvme::SECTOR_SIZE {
        println!(
            "direct-boot: persistent skip marker {} ({} bytes)",
            skip_path, len
        );
        return Ok(true);
    }
    let mut contents = vec![0u8; len];
    let mut file = entry.to_file();
    let mut slice = &mut contents[..];
    while !slice.is_empty() {
        let n = file.read(slice)?;
        if n == 0 {
            return Err(Error::UnexpectedEof);
        }
        slice = &mut slice[n..];
    }
    match classify_skip_marker(&contents) {
        SkipAction::Proceed => Ok(false),
        SkipAction::SkipPersistent => {
            println!("direct-boot: persistent skip marker {}", skip_path);
            Ok(true)
        }
        SkipAction::SkipAndSpend => {
            if let Some(Ok(first)) = file.extents().next() {
                let block = first.offset / nvme::SECTOR_SIZE as u64;
                if first.offset % nvme::SECTOR_SIZE as u64 == 0
                    && block < sectors
                    && trial::spend(&mut trial::Nvme(1), offset + block, &contents)
                {
                    println!("direct-boot: spent one-shot skip marker {}", skip_path);
                    return Ok(true);
                }
            }
            println!(
                "direct-boot: could not spend skip marker {}; skipping direct boot anyway",
                skip_path
            );
            Ok(true)
        }
    }
}

/// The config path an armed direct-once marker names, normalized, if it is valid and fits in a
/// buffer of `capacity` bytes with its NUL.
#[cfg(feature = "direct_boot")]
fn direct_once_path(contents: &[u8], capacity: usize) -> Option<&str> {
    let Some(path) = normalize_fat_path(trial::armed_path(contents)?) else {
        println!("direct-once: ignoring an invalid config path");
        return None;
    };
    if path.len() >= capacity {
        println!(
            "direct-once: ignoring a config path of {} bytes",
            path.len()
        );
        return None;
    }
    Some(path)
}

/// Spend an armed direct-once marker and return the config path it names. A marker whose path
/// cannot be used (`direct_once_path`) stays armed.
#[cfg(feature = "direct_boot")]
fn take_direct_once(
    root: &Root,
    offset: u64,
    sectors: u64,
    once_path: &str,
    capacity: usize,
) -> Option<String> {
    let entry = open_esp_entry(root, once_path).ok()??;
    if !entry.is_file() {
        return None;
    }
    let len = entry.len() as usize;
    if len < trial::ARMED.len() + 2 || len > nvme::SECTOR_SIZE {
        println!("direct-once: ignoring a marker of {} bytes", len);
        return None;
    }
    let mut contents = vec![0u8; len];
    let mut file = entry.to_file();
    let mut slice = &mut contents[..];
    while !slice.is_empty() {
        match file.read(slice) {
            Ok(0) | Err(_) => return None,
            Ok(n) => slice = &mut slice[n..],
        }
    }
    let norm = direct_once_path(&contents, capacity)?;
    let first = file.extents().next()?.ok()?;
    let block = first.offset / nvme::SECTOR_SIZE as u64;
    if first.offset % nvme::SECTOR_SIZE as u64 != 0 || block >= sectors {
        println!("direct-once: marker data is not block aligned");
        return None;
    }
    if !trial::spend(&mut trial::Nvme(1), offset + block, &contents) {
        println!("direct-once: could not spend the marker, using configured direct.conf");
        return None;
    }
    println!("direct-once: marker spent, trying {}", norm);
    Some(String::from(norm))
}

/// Check direct-boot ESP markers in a single FAT open:
/// - Returns `1` when `raw_skip_path` requests skipping direct boot (spending an `armed\n`
///   one-shot skip in place, or honoring a persistent skip including a 0-byte file).
/// - Returns `0` to proceed; if `raw_once_path` and `once_buf` are non-null and an armed
///   `direct-once` marker is spent, copies its normalized config path into `once_buf` (otherwise
///   sets `once_buf[0] = 0`).
/// - Returns `-1` on invalid arguments or ESP/FAT error (caller falls back safely).
#[cfg(feature = "direct_boot")]
#[no_mangle]
pub unsafe extern "C" fn rust_direct_prepare(
    raw_uuid: *const c_char,
    raw_skip_path: *const c_char,
    raw_once_path: *const c_char,
    once_buf: *mut c_char,
    once_capacity: c_size_t,
) -> c_int {
    if raw_uuid.is_null() || raw_skip_path.is_null() {
        return -1;
    }
    let Some(uuid) = (unsafe { CStr::from_ptr(raw_uuid).to_str() })
        .ok()
        .and_then(|s| Uuid::parse_str(s).ok())
    else {
        return -1;
    };
    let Ok(skip_path) = (unsafe { CStr::from_ptr(raw_skip_path).to_str() }) else {
        return -1;
    };
    if !valid_fat_path(skip_path) {
        return -1;
    }
    let once_path = if raw_once_path.is_null() {
        None
    } else {
        let Ok(p) = (unsafe { CStr::from_ptr(raw_once_path).to_str() }) else {
            return -1;
        };
        if !valid_fat_path(p) {
            return -1;
        }
        Some(p)
    };
    let out = if once_buf.is_null() || once_capacity == 0 {
        None
    } else {
        let s = unsafe { core::slice::from_raw_parts_mut(once_buf as *mut u8, once_capacity) };
        s[0] = 0;
        Some(s)
    };

    let (fs, offset, sectors) = match open_esp(uuid) {
        Ok(esp) => esp,
        Err(err) => {
            println!("direct-boot: {:?}", err);
            return -1;
        }
    };
    let root = fs.root_dir();

    match check_direct_skip(&root, offset, sectors, skip_path) {
        Ok(true) => return 1,
        Ok(false) => {}
        Err(err) => {
            println!("direct-boot: skip check failed: {:?}", err);
            return -1;
        }
    }

    if let (Some(once_path), Some(out)) = (once_path, out) {
        if let Some(trial_conf) = take_direct_once(&root, offset, sectors, once_path, out.len()) {
            out[..trial_conf.len()].copy_from_slice(trial_conf.as_bytes());
            out[trial_conf.len()] = 0;
        }
    }
    0
}

#[cfg(all(test, feature = "direct_boot"))]
mod direct_boot_tests {
    use super::*;
    use crate::nvme::tests::{take_read_of, with_image, writes};
    use crate::nvme::SECTOR_SIZE;
    use fatfs::{FatType, FormatVolumeOptions, IoBase, Seek, SeekFrom, Write};
    use std::ffi::CString;

    /// A volume in memory.
    struct Mem<'a> {
        buf: &'a mut [u8],
        pos: usize,
    }

    impl IoBase for Mem<'_> {
        type Error = ();
    }

    impl Read for Mem<'_> {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, ()> {
            let n = buf.len().min(self.buf.len() - self.pos);
            buf[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            self.pos += n;
            Ok(n)
        }
    }

    impl Write for Mem<'_> {
        fn write(&mut self, buf: &[u8]) -> Result<usize, ()> {
            let n = buf.len().min(self.buf.len() - self.pos);
            self.buf[self.pos..self.pos + n].copy_from_slice(&buf[..n]);
            self.pos += n;
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), ()> {
            Ok(())
        }
    }

    impl Seek for Mem<'_> {
        fn seek(&mut self, pos: SeekFrom) -> Result<u64, ()> {
            self.pos = match pos {
                SeekFrom::Start(n) => n as usize,
                SeekFrom::End(n) => (self.buf.len() as i64 + n) as usize,
                SeekFrom::Current(n) => (self.pos as i64 + n) as usize,
            };
            Ok(self.pos as u64)
        }
    }

    const ESP: &str = "00112233-4455-6677-8899-aabbccddeeff";
    /// The ESP's first block, after the GPT header at 1 and one block of entries.
    const ESP_START: usize = 3;
    const ESP_BLOCKS: usize = 128;

    fn crc32(bytes: &[u8]) -> u32 {
        !bytes.iter().fold(!0u32, |crc, &b| {
            (0..8).fold(crc ^ b as u32, |c, _| {
                (c >> 1) ^ (0xedb8_8320 & (c & 1).wrapping_neg())
            })
        })
    }

    /// A disk with one partition, an ESP of 4 KiB clusters holding `files` in aurora/.
    fn disk(files: &[(&str, &[u8])]) -> Vec<u8> {
        let mut disk = vec![0u8; (ESP_START + ESP_BLOCKS) * SECTOR_SIZE];
        let (gpt, esp) = disk.split_at_mut(ESP_START * SECTOR_SIZE);
        let last = (ESP_START + ESP_BLOCKS - 1) as u64;

        let entry = &mut gpt[2 * SECTOR_SIZE..][..128];
        entry[..16].fill(0x5a);
        entry[16..32].copy_from_slice(&Uuid::parse_str(ESP).unwrap().to_bytes_le());
        entry[32..40].copy_from_slice(&(ESP_START as u64).to_le_bytes());
        entry[40..48].copy_from_slice(&last.to_le_bytes());
        let table_crc = crc32(entry);

        let header = &mut gpt[SECTOR_SIZE..][..92];
        header[..8].copy_from_slice(b"EFI PART");
        for (at, v) in [
            (8, 0x0001_0000),
            (12, 92),
            (80, 1),
            (84, 128),
            (88, table_crc),
        ] {
            header[at..at + 4].copy_from_slice(&u32::to_le_bytes(v));
        }
        for (at, v) in [
            (24, 1),
            (32, last + 1),
            (40, ESP_START as u64),
            (48, last),
            (72, 2),
        ] {
            header[at..at + 8].copy_from_slice(&u64::to_le_bytes(v));
        }
        let crc = crc32(header);
        header[16..20].copy_from_slice(&crc.to_le_bytes());

        let opts = FormatVolumeOptions::new()
            .bytes_per_sector(SECTOR_SIZE as u16)
            .bytes_per_cluster(SECTOR_SIZE as u32)
            .total_sectors(ESP_BLOCKS as u32)
            .fat_type(FatType::Fat12);
        fatfs::format_volume(&mut Mem { buf: esp, pos: 0 }, opts).unwrap();
        let fs = FileSystem::new(Mem { buf: esp, pos: 0 }, FsOptions::new()).unwrap();
        let dir = fs.root_dir().create_dir("aurora").unwrap();
        for (name, data) in files {
            dir.create_file(name).unwrap().write_all(data).unwrap();
        }
        drop(dir);
        fs.unmount().unwrap();
        disk
    }

    /// The block of `disk` that starts with `start`.
    fn block_of(disk: &[u8], start: &[u8]) -> u64 {
        disk.chunks(SECTOR_SIZE)
            .position(|b| b.starts_with(start))
            .unwrap() as u64
    }

    fn load(path: &str, max_size: usize) -> Option<Vec<u8>> {
        let spec = CString::new(format!("{ESP};{path}")).unwrap();
        let (mut image, mut size) = (core::ptr::null_mut(), 0);
        let ret = unsafe { rust_load_file(spec.as_ptr(), max_size, &mut image, &mut size) };
        if ret != 0 {
            assert!(image.is_null() && size == 0);
            return None;
        }
        let data = unsafe { core::slice::from_raw_parts(image as *const u8, size) }.to_vec();
        unsafe { rust_free_image(image, size) };
        Some(data)
    }

    #[test]
    fn a_file_over_the_callers_limit_is_refused_unread() {
        let fits = vec![b'#'; 4096];
        let over = [b"over", &[b'#'; 4093][..]].concat();
        // The directories' read-ahead (nvme.rs, 64 blocks) must not reach the file by itself.
        let gap = vec![b'.'; 70 * SECTOR_SIZE];
        let mut disk = disk(&[("fits", &fits), ("gap", &gap), ("OVER", &over)]);
        let data = block_of(&disk, b"over");
        with_image(0, &disk, || {
            assert_eq!(load("aurora/fits", 4096), Some(fits.clone()));
            assert_eq!(load("aurora/fits", 4095), None);
            take_read_of(data);
            assert_eq!(load("aurora/OVER", 4096), None);
            assert!(!take_read_of(data));
            assert_eq!(load("aurora/OVER", 4097), Some(over.clone()));
            assert!(take_read_of(data));
            assert_eq!(load("aurora/fits", 0), None);
            assert_eq!(load("aurora/absent", 4096), None);
        });

        // A damaged directory entry: just under and over what any load takes. Refused for its
        // size, where a load that began would run off the end of the cluster chain instead.
        let entry = disk.windows(11).position(|w| w == b"OVER       ").unwrap();
        let spec = format!("{ESP};aurora/OVER");
        for (size, limit) in [
            (256 * 1024 * 1024, 4096),
            (256 * 1024 * 1024 + 1, usize::MAX),
            (u32::MAX, usize::MAX),
        ] {
            disk[entry + 28..entry + 32].copy_from_slice(&u32::to_le_bytes(size));
            with_image(0, &disk, || {
                assert!(matches!(load_file(&spec, limit), Err(Error::InvalidFile)));
                assert!(!take_read_of(data));
            });
        }
    }

    /// rust_direct_prepare() with a `capacity`-byte buffer: its result and the config path given.
    fn prepare(capacity: usize) -> (c_int, String) {
        let [uuid, skip, once] =
            [ESP, "aurora/direct-skip", "aurora/direct-once"].map(|s| CString::new(s).unwrap());
        let mut buf = vec![0x55u8; capacity];
        let ret = unsafe {
            rust_direct_prepare(
                uuid.as_ptr(),
                skip.as_ptr(),
                once.as_ptr(),
                buf.as_mut_ptr().cast(),
                capacity,
            )
        };
        let path = CStr::from_bytes_until_nul(&buf).unwrap().to_str().unwrap();
        (ret, String::from(path))
    }

    #[test]
    fn direct_once_is_spent_only_when_its_path_fits() {
        // boot_storage.c's buffer: BOOT_SPEC_MAX + 1
        const CAPACITY: usize = 1025;
        let path = |len: usize| format!("aurora/{}", "x".repeat(len - 7));

        for len in [CAPACITY, CAPACITY + 1, SECTOR_SIZE - 7] {
            let marker = format!("armed\n{}\n", path(len));
            let disk = disk(&[("direct-once", marker.as_bytes())]);
            with_image(0, &disk, || {
                assert_eq!(prepare(CAPACITY), (0, String::new()));
                assert!(writes().is_empty(), "spent a marker of {len} bytes");
            });
        }

        // The longest that fits, with the one leading slash that is dropped.
        let marker = format!("armed\n/{}\n", path(CAPACITY - 1));
        let disk = disk(&[("direct-once", marker.as_bytes())]);
        let block = block_of(&disk, b"armed\n");
        with_image(0, &disk, || {
            assert_eq!(prepare(CAPACITY), (0, path(CAPACITY - 1)));
            assert_eq!(writes(), [block]);
            // Spent on the disk: not taken again.
            assert_eq!(prepare(CAPACITY), (0, String::new()));
            assert_eq!(writes(), [block]);
        });
    }

    #[test]
    fn a_skip_marker_leaves_direct_once_armed() {
        let disk = disk(&[
            ("direct-skip", b"armed\n"),
            ("direct-once", b"armed\naurora/trial.conf\n"),
        ]);
        with_image(0, &disk, || {
            assert_eq!(prepare(64), (1, String::new()));
            assert_eq!(writes().len(), 1);
            assert_eq!(prepare(64), (0, String::from("aurora/trial.conf")));
            assert_eq!(writes().len(), 2);
        });
    }

    #[test]
    fn normalize_fat_path_allows_single_leading_slash_and_rejects_traversal() {
        assert_eq!(
            normalize_fat_path("/aurora/direct.conf"),
            Some("aurora/direct.conf")
        );
        assert_eq!(
            normalize_fat_path("aurora/direct.conf"),
            Some("aurora/direct.conf")
        );
        for bad in [
            "",
            "/",
            "//aurora/direct.conf",
            "/aurora//direct.conf",
            "/aurora/../direct.conf",
            "/aurora/./direct.conf",
            "aurora/direct.conf/",
            "/aurora\\direct.conf",
            "/aurora;direct.conf",
        ] {
            assert_eq!(normalize_fat_path(bad), None, "accepted {bad:?}");
        }
    }

    #[test]
    fn skip_marker_classification() {
        assert_eq!(classify_skip_marker(b"spent\n"), SkipAction::Proceed);
        assert_eq!(classify_skip_marker(b"spent\nmenu\n"), SkipAction::Proceed);
        assert_eq!(classify_skip_marker(b"armed\n"), SkipAction::SkipAndSpend);
        assert_eq!(
            classify_skip_marker(b"armed\nmenu\n"),
            SkipAction::SkipAndSpend
        );
        assert_eq!(classify_skip_marker(b""), SkipAction::SkipPersistent);
        assert_eq!(classify_skip_marker(b"1\n"), SkipAction::SkipPersistent);
        assert_eq!(classify_skip_marker(b"armed"), SkipAction::SkipPersistent);
    }
}
