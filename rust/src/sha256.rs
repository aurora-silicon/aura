// SPDX-License-Identifier: MIT
use sha2::{Digest, Sha256};

#[cfg(all(target_arch = "aarch64", target_os = "none"))]
const SHA256_IV: [u32; 8] = [
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
];

#[cfg(all(target_arch = "aarch64", target_os = "none"))]
extern "C" {
    fn aura_sha256_hw_ready() -> i32;
    fn aura_sha256_blocks_ce(state: *mut u32, data: *const u8, blocks: usize);
}

#[cfg(all(target_arch = "aarch64", target_os = "none"))]
fn digest_hw(data: &[u8]) -> [u8; 32] {
    let mut state = SHA256_IV;
    let full_blocks = data.len() / 64;
    if full_blocks > 0 {
        // SAFETY: `state` is 8 x u32 (4-byte aligned) and `data` has at least `full_blocks * 64`
        // readable bytes. Caller verified FEAT_SHA256 and FP/SIMD availability.
        unsafe { aura_sha256_blocks_ce(state.as_mut_ptr(), data.as_ptr(), full_blocks) };
    }

    let rem = &data[full_blocks * 64..];
    let mut tail = [0u8; 128];
    tail[..rem.len()].copy_from_slice(rem);
    tail[rem.len()] = 0x80;
    let tail_blocks = if rem.len() < 56 { 1 } else { 2 };
    let len_off = tail_blocks * 64 - 8;
    let bit_len = (data.len() as u64).wrapping_mul(8);
    tail[len_off..len_off + 8].copy_from_slice(&bit_len.to_be_bytes());
    // SAFETY: `tail` holds `tail_blocks * 64` initialized bytes.
    unsafe { aura_sha256_blocks_ce(state.as_mut_ptr(), tail.as_ptr(), tail_blocks) };

    let mut out = [0u8; 32];
    for (dst, &word) in out.chunks_exact_mut(4).zip(state.iter()) {
        dst.copy_from_slice(&word.to_be_bytes());
    }
    out
}

/// Compute the SHA-256 digest of `data`, using ARMv8 SHA-256 instructions when available.
pub fn digest(data: &[u8]) -> [u8; 32] {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    if unsafe { aura_sha256_hw_ready() } != 0 {
        return digest_hw(data);
    }

    let mut out = [0u8; 32];
    out.copy_from_slice(&Sha256::digest(data));
    out
}

/// Hash a validated, readable byte range into a caller-owned 32-byte buffer.
///
/// # Safety
/// `data` must be readable for `size` bytes; `out` must be writable for 32.
#[no_mangle]
pub unsafe extern "C" fn aura_sha256(data: *const u8, size: usize, out: *mut u8) {
    let bytes = if size == 0 {
        &[]
    } else {
        unsafe { core::slice::from_raw_parts(data, size) }
    };
    let hash = digest(bytes);
    unsafe { core::ptr::copy_nonoverlapping(hash.as_ptr(), out, 32) };
}
