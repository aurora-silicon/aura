// SPDX-License-Identifier: MIT AND GPL-2.0-only
//! Pure `no_std`, zero-allocation FIPS 204 ML-DSA-65 (NIST Level 3) signature verification.
//!
//! Used by Stage 1 / Stage 2 hybrid verified boot (`AURSIG02`: Ed25519 + ML-DSA-65).
//! Implements FIPS 204 Algorithms 3 (`ML-DSA.Verify`), 8 (`ML-DSA.Verify_internal`),
//! 19/21 (`BitUnpack`/`HintBitUnpack`), 29 (`SampleInBall`), 30/32 (`RejNTTPoly`/`ExpandA`),
//! 36/37 (`Decompose`/`UseHint`), and 41/42 (`NTT`/`NTT^-1`) using a streaming row-by-row
//! matrix-vector product so neither the 6x5 matrix A nor full vectors need heap allocation.

pub const PK_LEN: usize = 1952;
pub const SIG_LEN: usize = 3309;

const N: usize = 256;
const K: usize = 6;
const L: usize = 5;
const Q: i32 = 8_380_417;
const Q64: i64 = Q as i64;
const D: u32 = 13;
const TAU: usize = 49;
const C_TILDE_LEN: usize = 48;
const GAMMA1: i32 = 1 << 19; // 524288
const GAMMA2: i32 = (Q - 1) / 32; // 261888
const BETA: i32 = (TAU as i32) * 4; // 196 (eta = 4)
const OMEGA: usize = 55;
const Z_POLY_BYTES: usize = 640; // 256 * 20 / 8
const T1_POLY_BYTES: usize = 320; // 256 * 10 / 8
const W1_POLY_BYTES: usize = 128; // 256 * 4 / 8
const ZETA: u64 = 1753;
const INV_N: i64 = 8_347_681; // 256^-1 mod Q

const fn bitrev8(mut x: usize) -> usize {
    let mut r = 0usize;
    let mut i = 0;
    while i < 8 {
        r = (r << 1) | (x & 1);
        x >>= 1;
        i += 1;
    }
    r
}

const fn pow_mod(mut base: u64, mut exp: usize) -> u32 {
    let mut acc = 1u64;
    while exp > 0 {
        if (exp & 1) != 0 {
            acc = (acc * base) % (Q as u64);
        }
        base = (base * base) % (Q as u64);
        exp >>= 1;
    }
    acc as u32
}

const fn make_zetas() -> [u32; N] {
    let mut t = [0u32; N];
    let mut i = 0;
    while i < N {
        t[i] = pow_mod(ZETA, bitrev8(i));
        i += 1;
    }
    t
}

static ZETAS: [u32; N] = make_zetas();

#[inline(always)]
fn mod_q(x: i64) -> i32 {
    let r = x % Q64;
    if r < 0 {
        (r + Q64) as i32
    } else {
        r as i32
    }
}

// --- Compact Keccak-f[1600] & SHAKE128 / SHAKE256 ---

static KECCAK_RC: [u64; 24] = [
    0x0000_0000_0000_0001,
    0x0000_0000_0000_8082,
    0x8000_0000_0000_808a,
    0x8000_0000_8000_8000,
    0x0000_0000_0000_808b,
    0x0000_0000_8000_0001,
    0x8000_0000_8000_8081,
    0x8000_0000_0000_8009,
    0x0000_0000_0000_008a,
    0x0000_0000_0000_0088,
    0x0000_0000_8000_8009,
    0x0000_0000_8000_000a,
    0x0000_0000_8000_808b,
    0x8000_0000_0000_008b,
    0x8000_0000_0000_8089,
    0x8000_0000_0000_8003,
    0x8000_0000_0000_8002,
    0x8000_0000_0000_0080,
    0x0000_0000_0000_800a,
    0x8000_0000_8000_000a,
    0x8000_0000_8000_8081,
    0x8000_0000_0000_8080,
    0x0000_0000_8000_0001,
    0x8000_0000_8000_8008,
];

static KECCAK_RHO: [u32; 24] = [
    1, 3, 6, 10, 15, 21, 28, 36, 45, 55, 2, 14, 27, 41, 56, 8, 25, 43, 62, 18, 39, 61, 20, 44,
];

static KECCAK_PI: [u8; 24] = [
    10, 7, 11, 17, 18, 3, 5, 16, 8, 21, 24, 4, 15, 23, 19, 13, 12, 2, 20, 14, 22, 9, 6, 1,
];

#[inline(never)]
fn keccak_f1600(st: &mut [u64; 25]) {
    for &rc in &KECCAK_RC {
        let mut c = [0u64; 5];
        for x in 0..5 {
            c[x] = st[x] ^ st[x + 5] ^ st[x + 10] ^ st[x + 15] ^ st[x + 20];
        }
        for x in 0..5 {
            let d = c[(x + 4) % 5] ^ c[(x + 1) % 5].rotate_left(1);
            for y in 0..5 {
                st[x + 5 * y] ^= d;
            }
        }
        let mut cur = st[1];
        for i in 0..24 {
            let j = KECCAK_PI[i] as usize;
            let next = st[j];
            st[j] = cur.rotate_left(KECCAK_RHO[i]);
            cur = next;
        }
        for y in (0..25).step_by(5) {
            let t = [st[y], st[y + 1], st[y + 2], st[y + 3], st[y + 4]];
            for x in 0..5 {
                st[y + x] = t[x] ^ ((!t[(x + 1) % 5]) & t[(x + 2) % 5]);
            }
        }
        st[0] ^= rc;
    }
}

struct Shake {
    st: [u64; 25],
    pos: usize,
    rate: usize,
}

impl Shake {
    fn new_128() -> Self {
        Self {
            st: [0u64; 25],
            pos: 0,
            rate: 168,
        }
    }

    fn new_256() -> Self {
        Self {
            st: [0u64; 25],
            pos: 0,
            rate: 136,
        }
    }

    fn absorb(&mut self, data: &[u8]) {
        for &b in data {
            self.st[self.pos >> 3] ^= (b as u64) << ((self.pos & 7) << 3);
            self.pos += 1;
            if self.pos == self.rate {
                keccak_f1600(&mut self.st);
                self.pos = 0;
            }
        }
    }

    fn finalize(&mut self) {
        self.st[self.pos >> 3] ^= 0x1fu64 << ((self.pos & 7) << 3);
        let last = self.rate - 1;
        self.st[last >> 3] ^= 0x80u64 << ((last & 7) << 3);
        keccak_f1600(&mut self.st);
        self.pos = 0;
    }

    fn squeeze_byte(&mut self) -> u8 {
        if self.pos == self.rate {
            keccak_f1600(&mut self.st);
            self.pos = 0;
        }
        let b = (self.st[self.pos >> 3] >> ((self.pos & 7) << 3)) as u8;
        self.pos += 1;
        b
    }

    fn squeeze(&mut self, out: &mut [u8]) {
        for b in out.iter_mut() {
            *b = self.squeeze_byte();
        }
    }
}

// --- FIPS 204 Polynomial Arithmetic ---

#[inline(never)]
fn ntt(w: &mut [i32; N]) {
    let mut k = 0usize;
    let mut len = 128usize;
    while len >= 1 {
        let mut start = 0usize;
        while start < N {
            k += 1;
            let zeta = ZETAS[k] as i64;
            for j in start..start + len {
                let t = (zeta * (w[j + len] as i64)) % Q64;
                let a = w[j] as i64;
                w[j + len] = mod_q(a - t);
                w[j] = mod_q(a + t);
            }
            start += 2 * len;
        }
        len >>= 1;
    }
}

#[inline(never)]
fn inv_ntt(w: &mut [i32; N]) {
    let mut k = N;
    let mut len = 1usize;
    while len < N {
        let mut start = 0usize;
        while start < N {
            k -= 1;
            let neg_zeta = Q64 - (ZETAS[k] as i64);
            for j in start..start + len {
                let a = w[j] as i64;
                let b = w[j + len] as i64;
                w[j] = mod_q(a + b);
                w[j + len] = mod_q(neg_zeta * (a - b));
            }
            start += 2 * len;
        }
        len <<= 1;
    }
    for c in w.iter_mut() {
        *c = mod_q((*c as i64) * INV_N);
    }
}

/// FIPS 204 Algorithm 29: SampleInBall(c_tilde), returned in NTT domain.
#[inline(never)]
fn sample_in_ball_ntt(c_tilde: &[u8; C_TILDE_LEN], out: &mut [i32; N]) {
    out.fill(0);
    let mut shake = Shake::new_256();
    shake.absorb(c_tilde);
    shake.finalize();
    let mut sign_bytes = [0u8; 8];
    shake.squeeze(&mut sign_bytes);
    let mut signs = u64::from_le_bytes(sign_bytes);
    for i in (N - TAU)..N {
        let mut j = shake.squeeze_byte() as usize;
        while j > i {
            j = shake.squeeze_byte() as usize;
        }
        out[i] = out[j];
        out[j] = if (signs & 1) != 0 { Q - 1 } else { 1 };
        signs >>= 1;
    }
    ntt(out);
}

/// Unpack one `z` polynomial (20 bits/coeff) and enforce `||z||_inf < gamma1 - beta`.
#[inline(never)]
fn unpack_z_poly(bytes: &[u8], out: &mut [i32; N]) -> bool {
    let bound = GAMMA1 - BETA;
    for m in 0..128 {
        let b = &bytes[5 * m..5 * m + 5];
        let u0 = (b[0] as u32) | ((b[1] as u32) << 8) | (((b[2] & 0x0f) as u32) << 16);
        let u1 = ((b[2] >> 4) as u32) | ((b[3] as u32) << 4) | ((b[4] as u32) << 12);
        let v0 = GAMMA1 - (u0 as i32);
        let v1 = GAMMA1 - (u1 as i32);
        if v0.abs() >= bound || v1.abs() >= bound {
            return false;
        }
        out[2 * m] = if v0 < 0 { v0 + Q } else { v0 };
        out[2 * m + 1] = if v1 < 0 { v1 + Q } else { v1 };
    }
    true
}

/// Unpack one `t1` polynomial (10 bits/coeff), scaled by `2^d`, in NTT domain.
#[inline(never)]
fn unpack_t1_scaled_ntt(bytes: &[u8], out: &mut [i32; N]) {
    for m in 0..64 {
        let b = &bytes[5 * m..5 * m + 5];
        let c0 = ((b[0] as u32) | ((b[1] as u32) << 8)) & 0x3ff;
        let c1 = (((b[1] >> 2) as u32) | ((b[2] as u32) << 6)) & 0x3ff;
        let c2 = (((b[2] >> 4) as u32) | ((b[3] as u32) << 4)) & 0x3ff;
        let c3 = (((b[3] >> 6) as u32) | ((b[4] as u32) << 2)) & 0x3ff;
        out[4 * m] = (c0 << D) as i32;
        out[4 * m + 1] = (c1 << D) as i32;
        out[4 * m + 2] = (c2 << D) as i32;
        out[4 * m + 3] = (c3 << D) as i32;
    }
    ntt(out);
}

/// FIPS 204 Algorithm 21 (`HintBitUnpack`) strict structural validation.
#[inline(never)]
fn validate_hints(h_packed: &[u8]) -> bool {
    if h_packed.len() != OMEGA + K {
        return false;
    }
    let mut idx = 0usize;
    for i in 0..K {
        let limit = h_packed[OMEGA + i] as usize;
        if limit < idx || limit > OMEGA {
            return false;
        }
        let first = idx;
        while idx < limit {
            if idx > first && h_packed[idx - 1] >= h_packed[idx] {
                return false;
            }
            idx += 1;
        }
    }
    for &pad in &h_packed[idx..OMEGA] {
        if pad != 0 {
            return false;
        }
    }
    true
}

/// Stream `A_hat[row][col]` via SHAKE128(rho || col || row) and accumulate `A_hat[row][col] * z_hat` into `acc`.
#[inline(never)]
fn accum_a_times_z(rho: &[u8], row: u8, col: u8, z_hat: &[i32; N], acc: &mut [i32; N]) {
    let mut shake = Shake::new_128();
    shake.absorb(rho);
    shake.absorb(&[col, row]);
    shake.finalize();
    let mut j = 0usize;
    while j < N {
        let b0 = shake.squeeze_byte() as i32;
        let b1 = shake.squeeze_byte() as i32;
        let b2 = (shake.squeeze_byte() & 0x7f) as i32;
        let a = b0 | (b1 << 8) | (b2 << 16);
        if a < Q {
            let prod = ((a as i64) * (z_hat[j] as i64)) % Q64;
            acc[j] = mod_q((acc[j] as i64) + prod);
            j += 1;
        }
    }
}

/// FIPS 204 Algorithms 36 (`Decompose`) + 37 (`UseHint`) for ML-DSA-65 (`gamma2 = (q-1)/32`, `m = 16`).
#[inline(always)]
fn use_hint(hint: bool, r: i32) -> u8 {
    let r_plus = mod_q(r as i64);
    let two_g2 = 2 * GAMMA2;
    let mut r0 = r_plus % two_g2;
    if r0 > GAMMA2 {
        r0 -= two_g2;
    }
    let r1 = if r_plus - r0 == Q - 1 {
        r0 -= 1;
        0i32
    } else {
        (r_plus - r0) / two_g2
    };
    if !hint {
        return r1 as u8;
    }
    if r0 > 0 {
        ((r1 + 1) & 15) as u8
    } else {
        ((r1 - 1) & 15) as u8
    }
}

#[inline(never)]
fn pack_w1_row(w_approx: &[i32; N], h_packed: &[u8], row: usize, out: &mut [u8; W1_POLY_BYTES]) {
    let start = if row == 0 {
        0
    } else {
        h_packed[OMEGA + row - 1] as usize
    };
    let end = h_packed[OMEGA + row] as usize;
    let mut h_idx = start;
    for m in 0..W1_POLY_BYTES {
        let idx0 = 2 * m;
        let hint0 = h_idx < end && h_packed[h_idx] as usize == idx0;
        if hint0 {
            h_idx += 1;
        }
        let idx1 = idx0 + 1;
        let hint1 = h_idx < end && h_packed[h_idx] as usize == idx1;
        if hint1 {
            h_idx += 1;
        }
        let lo = use_hint(hint0, w_approx[idx0]);
        let hi = use_hint(hint1, w_approx[idx1]);
        out[m] = lo | (hi << 4);
    }
}

#[inline(never)]
fn compute_mu(pk: &[u8; PK_LEN], ctx: Option<&[u8]>, msg: &[u8]) -> [u8; 64] {
    let mut tr = [0u8; 64];
    let mut s = Shake::new_256();
    s.absorb(pk);
    s.finalize();
    s.squeeze(&mut tr);

    let mut mu = [0u8; 64];
    let mut m = Shake::new_256();
    m.absorb(&tr);
    if let Some(c) = ctx {
        m.absorb(&[0u8, c.len() as u8]);
        m.absorb(c);
    }
    m.absorb(msg);
    m.finalize();
    m.squeeze(&mut mu);
    mu
}

/// FIPS 204 Algorithm 8 (`ML-DSA.Verify_internal`) when `ctx` is `None`, or
/// FIPS 204 Algorithm 3 (`ML-DSA.Verify`) when `ctx` is `Some(context)` (`context.len() <= 255`).
pub fn verify_with_context(pk: &[u8], msg: &[u8], sig: &[u8], ctx: Option<&[u8]>) -> bool {
    if pk.len() != PK_LEN || sig.len() != SIG_LEN {
        return false;
    }
    if let Some(c) = ctx {
        if c.len() > 255 {
            return false;
        }
    }
    let pk_arr: &[u8; PK_LEN] = pk.try_into().unwrap();
    let c_tilde: &[u8; C_TILDE_LEN] = sig[..C_TILDE_LEN].try_into().unwrap();
    let z_all = &sig[C_TILDE_LEN..C_TILDE_LEN + L * Z_POLY_BYTES];
    let h_packed = &sig[C_TILDE_LEN + L * Z_POLY_BYTES..];

    if !validate_hints(h_packed) {
        return false;
    }

    let mut tmp = [0i32; N];
    for j in 0..L {
        if !unpack_z_poly(&z_all[j * Z_POLY_BYTES..(j + 1) * Z_POLY_BYTES], &mut tmp) {
            return false;
        }
    }

    let mu = compute_mu(pk_arr, ctx, msg);
    let mut c_hat = [0i32; N];
    sample_in_ball_ntt(c_tilde, &mut c_hat);

    let mut c_hasher = Shake::new_256();
    c_hasher.absorb(&mu);

    let rho = &pk[..32];
    let t1_all = &pk[32..];
    let mut acc = [0i32; N];
    let mut w1_buf = [0u8; W1_POLY_BYTES];

    for i in 0..K {
        acc.fill(0);
        for j in 0..L {
            let ok = unpack_z_poly(&z_all[j * Z_POLY_BYTES..(j + 1) * Z_POLY_BYTES], &mut tmp);
            debug_assert!(ok);
            ntt(&mut tmp);
            accum_a_times_z(rho, i as u8, j as u8, &tmp, &mut acc);
        }
        unpack_t1_scaled_ntt(
            &t1_all[i * T1_POLY_BYTES..(i + 1) * T1_POLY_BYTES],
            &mut tmp,
        );
        for m in 0..N {
            let ct1 = ((c_hat[m] as i64) * (tmp[m] as i64)) % Q64;
            acc[m] = mod_q((acc[m] as i64) - ct1);
        }
        inv_ntt(&mut acc);
        pack_w1_row(&acc, h_packed, i, &mut w1_buf);
        c_hasher.absorb(&w1_buf);
    }

    let mut c_tilde_prime = [0u8; C_TILDE_LEN];
    c_hasher.finalize();
    c_hasher.squeeze(&mut c_tilde_prime);

    let mut diff = 0u8;
    for i in 0..C_TILDE_LEN {
        diff |= c_tilde[i] ^ c_tilde_prime[i];
    }
    diff == 0
}

/// FIPS 204 `ML-DSA.Verify` with empty context string (`ctx = b""`), matching
/// OpenSSL 3.5+ `ML-DSA-65` default pure-mode signatures.
pub fn verify(pk: &[u8], msg: &[u8], sig: &[u8]) -> bool {
    verify_with_context(pk, msg, sig, Some(b""))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntt_roundtrip_and_zetas() {
        assert_eq!(ZETAS[0], 1);
        assert_eq!(ZETAS[1], 4_808_194); // 1753^128 mod 8380417
        let mut poly = [0i32; N];
        for i in 0..N {
            poly[i] = ((i * 31337 + 17) % (Q as usize)) as i32;
        }
        let orig = poly;
        ntt(&mut poly);
        assert_ne!(poly, orig);
        inv_ntt(&mut poly);
        assert_eq!(poly, orig);
    }

    #[test]
    fn shake256_empty_vector() {
        let mut s = Shake::new_256();
        s.finalize();
        let mut out = [0u8; 32];
        s.squeeze(&mut out);
        // NIST FIPS 202 SHAKE256("", 256)
        let expected: [u8; 32] = [
            0x46, 0xb9, 0xdd, 0x2b, 0x0b, 0xa8, 0x8d, 0x13, 0x23, 0x3b, 0x3f, 0xeb, 0x74, 0x3e,
            0xeb, 0x24, 0x3f, 0xcd, 0x52, 0xea, 0x62, 0xb8, 0x1b, 0x82, 0xb5, 0x0c, 0x27, 0x64,
            0x6e, 0xd5, 0x76, 0x2f,
        ];
        assert_eq!(out, expected);
    }

    #[test]
    fn reject_malformed_hints() {
        let mut h = [0u8; OMEGA + K];
        // Non-zero trailing padding after 0 hints must fail.
        h[0] = 1;
        assert!(!validate_hints(&h));
        // Valid 1 hint in row 0 at index 7.
        h[0] = 7;
        for i in 0..K {
            h[OMEGA + i] = 1;
        }
        assert!(validate_hints(&h));
        // Non-increasing indices in row 0 must fail.
        h[1] = 7;
        for i in 0..K {
            h[OMEGA + i] = 2;
        }
        assert!(!validate_hints(&h));
        // Exceeding OMEGA must fail.
        h[OMEGA + K - 1] = (OMEGA + 1) as u8;
        assert!(!validate_hints(&h));
    }
}
