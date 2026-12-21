// SPDX-License-Identifier: MIT
//! Signed aura payloads and boot measurements (docs/secure-boot.md).
//!
//! An `aura_sig` record covers the bytes that follow it. Its body is a fixed header, then an
//! Ed25519 signature over `DOMAIN || header || SHA-256(covered bytes)`. The stage that runs the
//! payload checks it before it parses anything else, with a public key built into that stage.

use crate::mldsa65;
use ed25519_compact::{PublicKey, Signature};
use sha2::{Digest, Sha256};

/// Domain separation for every aura signature.
pub const DOMAIN: &[u8; 16] = b"AURA-SIG-V1\0\0\0\0\0";
pub const DOMAIN_V2: &[u8; 16] = b"AURA-SIG-V2\0\0\0\0\0";
pub const KEY_DOMAIN_V2: &[u8; 12] = b"AURA-KEY-V2\0";
pub const BODY_MAGIC: &[u8; 8] = b"AURSIG01";
pub const BODY_MAGIC_V2: &[u8; 8] = b"AURSIG02";
pub const ALG_ED25519: u32 = 1;
pub const ALG_HYBRID_ED25519_MLDSA65: u32 = 2;

/// The signed `flags` word says what the record signs, so one form never verifies as the other.
/// A record without a form (older signers wrote `flags = 0`) is refused: its covered bytes could
/// be taken for either. The other bits are signed too and left for later use.
pub const FORM_MASK: u32 = 0xf;
/// Payloads after an aura head (`secboot_sign.py sign-payloads`).
pub const FORM_PAYLOADS: u32 = 1;
/// A whole image, with the trailer the loading stage cuts off (`secboot_sign.py sign-image`).
pub const FORM_IMAGE: u32 = 2;

/// Signed header, little endian, right after the `aura_sig` tag and its u32 record size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub version: u32,
    pub alg: u32,
    pub security_version: u32,
    pub flags: u32,
    pub covered_len: u64,
    pub key_id: [u8; 8],
}

/// Header bytes: magic(8) version(4) alg(4) security_version(4) flags(4) covered_len(8) key_id(8)
pub const HEADER_LEN: usize = 40;
pub const SIG_LEN: usize = 64;
pub const BODY_LEN: usize = HEADER_LEN + SIG_LEN;
pub const HYBRID_BODY_LEN: usize = HEADER_LEN + SIG_LEN + mldsa65::SIG_LEN;

fn parse_header_with_magic(body: &[u8], magic: &[u8; 8]) -> Option<Header> {
    if body.len() < HEADER_LEN || &body[..8] != magic {
        return None;
    }
    let u32_at = |o: usize| u32::from_le_bytes(body[o..o + 4].try_into().unwrap());
    let mut key_id = [0u8; 8];
    key_id.copy_from_slice(&body[32..40]);
    Some(Header {
        version: u32_at(8),
        alg: u32_at(12),
        security_version: u32_at(16),
        flags: u32_at(20),
        covered_len: u64::from_le_bytes(body[24..32].try_into().unwrap()),
        key_id,
    })
}

pub fn parse_header(body: &[u8]) -> Option<Header> {
    parse_header_with_magic(body, BODY_MAGIC)
}

pub fn parse_header_v2(body: &[u8]) -> Option<Header> {
    parse_header_with_magic(body, BODY_MAGIC_V2)
}

/// The first 8 bytes of SHA-256 over the raw public key.
pub fn key_id(pubkey: &[u8; 32]) -> [u8; 8] {
    let d = Sha256::digest(pubkey);
    let mut id = [0u8; 8];
    id.copy_from_slice(&d[..8]);
    id
}

/// The first 8 bytes of SHA-256 over `AURA-KEY-V2\0 || ed25519_pk || mldsa65_pk`.
pub fn hybrid_key_id(ed25519_pk: &[u8; 32], mldsa65_pk: &[u8; mldsa65::PK_LEN]) -> [u8; 8] {
    let mut h = Sha256::new();
    h.update(KEY_DOMAIN_V2);
    h.update(ed25519_pk);
    h.update(mldsa65_pk);
    let d = h.finalize();
    let mut id = [0u8; 8];
    id.copy_from_slice(&d[..8]);
    id
}

fn build_message(
    domain: &[u8; 16],
    header_bytes: &[u8],
    digest: &[u8; 32],
) -> [u8; 16 + HEADER_LEN + 32] {
    let mut m = [0u8; 16 + HEADER_LEN + 32];
    m[..16].copy_from_slice(domain);
    m[16..16 + HEADER_LEN].copy_from_slice(&header_bytes[..HEADER_LEN]);
    m[16 + HEADER_LEN..].copy_from_slice(digest);
    m
}

pub fn message(header_bytes: &[u8], digest: &[u8; 32]) -> [u8; 16 + HEADER_LEN + 32] {
    build_message(DOMAIN, header_bytes, digest)
}

pub fn message_v2(header_bytes: &[u8], digest: &[u8; 32]) -> [u8; 16 + HEADER_LEN + 32] {
    build_message(DOMAIN_V2, header_bytes, digest)
}

#[derive(Debug, PartialEq, Eq)]
pub enum Verdict {
    Verified = 0,
    BadFormat = 1,
    UnknownKey = 2,
    BadSignature = 3,
    Rollback = 4,
}

/// Check a record body of the given form (`FORM_*`) against the covered bytes. `digest` gets
/// SHA-256 of the covered bytes whenever the body is well formed, so a failed check is still
/// measured.
pub fn verify(
    body: &[u8],
    covered: &[u8],
    pubkey: &[u8; 32],
    min_security_version: u32,
    form: u32,
    digest: &mut [u8; 32],
) -> (Verdict, Option<Header>) {
    let Some(h) = parse_header(body) else {
        return (Verdict::BadFormat, None);
    };
    if body.len() < BODY_LEN || h.version != 1 || h.alg != ALG_ED25519 {
        return (Verdict::BadFormat, Some(h));
    }
    if h.covered_len != covered.len() as u64 {
        return (Verdict::BadFormat, Some(h));
    }
    digest.copy_from_slice(&Sha256::digest(covered));
    if h.flags & FORM_MASK != form {
        return (Verdict::BadFormat, Some(h));
    }
    if h.key_id != key_id(pubkey) {
        return (Verdict::UnknownKey, Some(h));
    }
    let (Ok(pk), Ok(sig)) = (
        PublicKey::from_slice(pubkey),
        Signature::from_slice(&body[HEADER_LEN..BODY_LEN]),
    ) else {
        return (Verdict::BadFormat, Some(h));
    };
    if pk.verify(message(body, digest), &sig).is_err() {
        return (Verdict::BadSignature, Some(h));
    }
    if h.security_version < min_security_version {
        return (Verdict::Rollback, Some(h));
    }
    (Verdict::Verified, Some(h))
}

/// C entry: verify an `aura_sig` body of form `form` (`FORM_*`) over `covered`. Returns a
/// `Verdict` value; fills `digest` (32 bytes), `security_version` and `key_id` (8 bytes) when the
/// body parses.
///
/// # Safety
/// Every pointer must be valid for the length given with it (pubkey 32, digest 32, key_id 8).
#[no_mangle]
pub unsafe extern "C" fn aura_secboot_verify(
    body: *const u8,
    body_len: usize,
    covered: *const u8,
    covered_len: usize,
    pubkey: *const u8,
    min_security_version: u32,
    form: u32,
    digest: *mut u8,
    security_version: *mut u32,
    key_id_out: *mut u8,
) -> u32 {
    if body.is_null() || covered.is_null() || pubkey.is_null() || digest.is_null() {
        return Verdict::BadFormat as u32;
    }
    let body = unsafe { core::slice::from_raw_parts(body, body_len) };
    let covered = unsafe { core::slice::from_raw_parts(covered, covered_len) };
    let pubkey: &[u8; 32] = unsafe { &*(pubkey as *const [u8; 32]) };
    let mut d = [0u8; 32];
    let (v, h) = verify(body, covered, pubkey, min_security_version, form, &mut d);
    unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), digest, 32) };
    if let Some(h) = h {
        if !security_version.is_null() {
            unsafe { *security_version = h.security_version };
        }
        if !key_id_out.is_null() {
            unsafe { core::ptr::copy_nonoverlapping(h.key_id.as_ptr(), key_id_out, 8) };
        }
    }
    v as u32
}

/// Check a hybrid `AURSIG02` (Ed25519 + FIPS 204 ML-DSA-65) record body.
/// Both signatures MUST verify over `DOMAIN_V2 || header || SHA-256(covered)`.
pub fn verify_hybrid(
    body: &[u8],
    covered: &[u8],
    ed25519_pk: &[u8; 32],
    mldsa65_pk: &[u8; mldsa65::PK_LEN],
    min_security_version: u32,
    form: u32,
    digest: &mut [u8; 32],
) -> (Verdict, Option<Header>) {
    let Some(h) = parse_header_v2(body) else {
        return (Verdict::BadFormat, None);
    };
    if body.len() < HYBRID_BODY_LEN || h.version != 2 || h.alg != ALG_HYBRID_ED25519_MLDSA65 {
        return (Verdict::BadFormat, Some(h));
    }
    if h.covered_len != covered.len() as u64 {
        return (Verdict::BadFormat, Some(h));
    }
    digest.copy_from_slice(&Sha256::digest(covered));
    if h.flags & FORM_MASK != form {
        return (Verdict::BadFormat, Some(h));
    }
    if h.key_id != hybrid_key_id(ed25519_pk, mldsa65_pk) {
        return (Verdict::UnknownKey, Some(h));
    }
    let (Ok(pk), Ok(sig)) = (
        PublicKey::from_slice(ed25519_pk),
        Signature::from_slice(&body[HEADER_LEN..BODY_LEN]),
    ) else {
        return (Verdict::BadFormat, Some(h));
    };
    let msg = message_v2(body, digest);
    if pk.verify(msg, &sig).is_err() {
        return (Verdict::BadSignature, Some(h));
    }
    if !mldsa65::verify(mldsa65_pk, &msg, &body[BODY_LEN..HYBRID_BODY_LEN]) {
        return (Verdict::BadSignature, Some(h));
    }
    if h.security_version < min_security_version {
        return (Verdict::Rollback, Some(h));
    }
    (Verdict::Verified, Some(h))
}

/// C entry: compute the 8-byte hybrid key id for `(ed25519_pk[32], mldsa65_pk[1952])`.
///
/// # Safety
/// `ed25519_pk` must be valid for 32 bytes, `mldsa65_pk` for 1952 bytes, and `out` for 8 bytes.
#[no_mangle]
pub unsafe extern "C" fn aura_secboot_hybrid_key_id(
    ed25519_pk: *const u8,
    mldsa65_pk: *const u8,
    out: *mut u8,
) {
    if ed25519_pk.is_null() || mldsa65_pk.is_null() || out.is_null() {
        return;
    }
    let ed: &[u8; 32] = unsafe { &*(ed25519_pk as *const [u8; 32]) };
    let pq: &[u8; mldsa65::PK_LEN] = unsafe { &*(mldsa65_pk as *const [u8; mldsa65::PK_LEN]) };
    let id = hybrid_key_id(ed, pq);
    unsafe { core::ptr::copy_nonoverlapping(id.as_ptr(), out, 8) };
}

/// C entry: verify a hybrid `AURSIG02` body over `covered`.
///
/// # Safety
/// Pointers must be valid for their declared lengths (ed25519_pk 32, mldsa65_pk 1952, digest 32,
/// key_id_out 8).
#[no_mangle]
pub unsafe extern "C" fn aura_secboot_verify_hybrid(
    body: *const u8,
    body_len: usize,
    covered: *const u8,
    covered_len: usize,
    ed25519_pk: *const u8,
    mldsa65_pk: *const u8,
    min_security_version: u32,
    form: u32,
    digest: *mut u8,
    security_version: *mut u32,
    key_id_out: *mut u8,
) -> u32 {
    if body.is_null()
        || covered.is_null()
        || ed25519_pk.is_null()
        || mldsa65_pk.is_null()
        || digest.is_null()
    {
        return Verdict::BadFormat as u32;
    }
    let body = unsafe { core::slice::from_raw_parts(body, body_len) };
    let covered = unsafe { core::slice::from_raw_parts(covered, covered_len) };
    let ed: &[u8; 32] = unsafe { &*(ed25519_pk as *const [u8; 32]) };
    let pq: &[u8; mldsa65::PK_LEN] = unsafe { &*(mldsa65_pk as *const [u8; mldsa65::PK_LEN]) };
    let mut d = [0u8; 32];
    let (v, h) = verify_hybrid(body, covered, ed, pq, min_security_version, form, &mut d);
    unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), digest, 32) };
    if let Some(h) = h {
        if !security_version.is_null() {
            unsafe { *security_version = h.security_version };
        }
        if !key_id_out.is_null() {
            unsafe { core::ptr::copy_nonoverlapping(h.key_id.as_ptr(), key_id_out, 8) };
        }
    }
    v as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_compact::{KeyPair, Seed};

    fn sign(kp: &KeyPair, covered: &[u8], secver: u32) -> Vec<u8> {
        sign_flags(kp, covered, secver, FORM_PAYLOADS)
    }

    fn sign_flags(kp: &KeyPair, covered: &[u8], secver: u32, flags: u32) -> Vec<u8> {
        let mut body = Vec::new();
        body.extend_from_slice(BODY_MAGIC);
        body.extend_from_slice(&1u32.to_le_bytes());
        body.extend_from_slice(&ALG_ED25519.to_le_bytes());
        body.extend_from_slice(&secver.to_le_bytes());
        body.extend_from_slice(&flags.to_le_bytes());
        body.extend_from_slice(&(covered.len() as u64).to_le_bytes());
        body.extend_from_slice(&key_id(&kp.pk));
        let mut d = [0u8; 32];
        d.copy_from_slice(&Sha256::digest(covered));
        let sig = kp.sk.sign(message(&body, &d), None);
        body.extend_from_slice(sig.as_ref());
        body
    }

    #[test]
    fn verdicts() {
        let kp = KeyPair::from_seed(Seed::new([7u8; 32]));
        let other = KeyPair::from_seed(Seed::new([9u8; 32]));
        let data = b"dtb and u-boot bytes";
        let body = sign(&kp, data, 3);
        let pk: [u8; 32] = *kp.pk;
        let mut d = [0u8; 32];
        assert_eq!(
            verify(&body, data, &pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::Verified
        );
        assert_eq!(
            verify(&body, data, &pk, 4, FORM_PAYLOADS, &mut d).0,
            Verdict::Rollback
        );
        assert_eq!(
            verify(
                &body,
                b"dtb and u-boot bytez",
                &pk,
                0,
                FORM_PAYLOADS,
                &mut d
            )
            .0,
            Verdict::BadSignature
        );
        assert_eq!(
            verify(&body, &data[1..], &pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::BadFormat
        );
        let opk: [u8; 32] = *other.pk;
        assert_eq!(
            verify(&body, data, &opk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::UnknownKey
        );
        let mut bad = body.clone();
        bad[21] ^= 1; // the signed flags word, outside the form
        assert_eq!(
            verify(&bad, data, &pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::BadSignature
        );
    }
    /// A record of one form never verifies as the other, and a record without a form verifies
    /// as neither.
    #[test]
    fn forms_are_distinct() {
        let kp = KeyPair::from_seed(Seed::new([7u8; 32]));
        let pk: [u8; 32] = *kp.pk;
        let data = b"dtb and u-boot bytes";
        let mut d = [0u8; 32];
        let payloads = sign_flags(&kp, data, 0, FORM_PAYLOADS);
        let image = sign_flags(&kp, data, 0, FORM_IMAGE);
        let unformed = sign_flags(&kp, data, 0, 0);
        assert_eq!(
            verify(&payloads, data, &pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::Verified
        );
        assert_eq!(
            verify(&payloads, data, &pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::BadFormat
        );
        assert_eq!(
            verify(&image, data, &pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::Verified
        );
        assert_eq!(
            verify(&image, data, &pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::BadFormat
        );
        for form in [FORM_PAYLOADS, FORM_IMAGE] {
            assert_eq!(
                verify(&unformed, data, &pk, 0, form, &mut d).0,
                Verdict::BadFormat
            );
        }
        // Bits outside the form are signed but do not change it.
        let later = sign_flags(&kp, data, 0, FORM_IMAGE | 0x100);
        assert_eq!(
            verify(&later, data, &pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::Verified
        );
    }

    /// A payload record tools/secboot_sign.py made with the published test key over "aura" * 1000.
    #[test]
    fn python_signer_interop() {
        let body: Vec<u8> = (0..VECTOR.len() / 2)
            .map(|i| u8::from_str_radix(&VECTOR[2 * i..2 * i + 2], 16).unwrap())
            .collect();
        let pk: &[u8; 32] = include_bytes!("../../data/secboot/test-ed25519.pub");
        let covered = b"aura".repeat(1000);
        let mut d = [0u8; 32];
        let (v, h) = verify(&body, &covered, pk, 0, FORM_PAYLOADS, &mut d);
        assert_eq!(v, Verdict::Verified);
        assert_eq!(h.unwrap().security_version, 5);
    }

    /// A hybrid AURSIG02 image record tools/secboot_sign.py made (and OpenSSL 3.6.5 verified)
    /// over "aura" * 1000 with test-ed25519 + test-mldsa65 at security version 5.
    #[test]
    fn hybrid_python_signer_interop_and_tamper() {
        let body: &[u8] = include_bytes!("../../data/secboot/test-aursig02-vector.bin");
        let ed_pk: &[u8; 32] = include_bytes!("../../data/secboot/test-ed25519.pub");
        let pq_pk: &[u8; mldsa65::PK_LEN] = include_bytes!("../../data/secboot/test-mldsa65.pub");
        let covered = b"aura".repeat(1000);
        let mut d = [0u8; 32];

        let (v, h) = verify_hybrid(body, &covered, ed_pk, pq_pk, 5, FORM_IMAGE, &mut d);
        assert_eq!(v, Verdict::Verified);
        assert_eq!(h.unwrap().security_version, 5);

        // Downgrade below min_security_version -> Rollback.
        assert_eq!(
            verify_hybrid(body, &covered, ed_pk, pq_pk, 6, FORM_IMAGE, &mut d).0,
            Verdict::Rollback
        );
        // Wrong form -> BadFormat.
        assert_eq!(
            verify_hybrid(body, &covered, ed_pk, pq_pk, 0, FORM_PAYLOADS, &mut d).0,
            Verdict::BadFormat
        );
        // Corrupt Ed25519 signature -> BadSignature.
        let mut bad_ed = body.to_vec();
        bad_ed[HEADER_LEN] ^= 1;
        assert_eq!(
            verify_hybrid(&bad_ed, &covered, ed_pk, pq_pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::BadSignature
        );
        // Corrupt ML-DSA-65 signature (c_tilde, z, and hints) -> BadSignature.
        for &off in &[BODY_LEN, BODY_LEN + 500, HYBRID_BODY_LEN - 1] {
            let mut bad_pq = body.to_vec();
            bad_pq[off] ^= 1;
            assert_eq!(
                verify_hybrid(&bad_pq, &covered, ed_pk, pq_pk, 0, FORM_IMAGE, &mut d).0,
                Verdict::BadSignature
            );
        }
        // Corrupt covered bytes -> BadSignature.
        let mut bad_cov = covered.clone();
        bad_cov[0] ^= 1;
        assert_eq!(
            verify_hybrid(body, &bad_cov, ed_pk, pq_pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::BadSignature
        );
        // Wrong PQ key -> UnknownKey.
        let mut other_pq = *pq_pk;
        other_pq[0] ^= 1;
        assert_eq!(
            verify_hybrid(body, &covered, ed_pk, &other_pq, 0, FORM_IMAGE, &mut d).0,
            Verdict::UnknownKey
        );
        // AURSIG02 must not verify as AURSIG01.
        assert_eq!(
            verify(body, &covered, ed_pk, 0, FORM_IMAGE, &mut d).0,
            Verdict::BadFormat
        );
    }

    const VECTOR: &str = "415552534947303101000000010000000500000001000000a00f0000000000006ef2bae2eee577cbaff3c8b77bdfb4614770d9c48467ce339480f50142501c9d10bf45430ab63c3336c17d2d749553727a6f67e5bf25185256fc9f3a57a97f182229a088b3167f06";
}
