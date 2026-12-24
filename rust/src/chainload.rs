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

fn read_file(root: &Root, path: &str) -> Result<Vec<u8>, Error> {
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
    if size == 0 || size > 256 * 1024 * 1024 {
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
                match read_file(&root, &try_path) {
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

    read_file(&root, path)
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
