#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Sign aura images and payloads (docs/secure-boot.md).

  secboot_sign.py keygen <prefix> [--pq]          write <prefix>.key/.pub (and with --pq,
        <prefix>.mldsa65.key 32-byte FIPS 204 seed + <prefix>.mldsa65.pub 1952-byte key)
  secboot_sign.py c-header <key.pub> [--test-pub P]   print build/secboot_key.h; with
        --test-pub, also the id of the published test key, so a stage reports what it signed
  secboot_sign.py sign-payloads --key K [--pq-key PK] --head-len N [--secver V] <in> <out>
        insert (or replace) an aura_sig record at offset N (the end of the aura head) that covers
        every byte after it: the DTBs, U-Boot or kernel, initramfs and config lines
  secboot_sign.py sign-image --key K [--pq-key PK] [--secver V] <in> <out>
        append an aura_sig record and the AURSIGT1 footer that cover the whole image, for the
        stage that chainloads it (AURSIG01 Ed25519-only, or AURSIG02 hybrid with --pq-key)
  secboot_sign.py fill-keys --pub P [--pub P2 ...] [--pq-pub Q ...] [--min-secver V]
        [--enforce [--test-key]] [--require-pq] <stage1-in> <stage1-out>
        fill the AURORA-S1-KEY01 (Ed25519) or AURORA-S1-KEY02 (hybrid Ed25519 + ML-DSA-65 when
        --pq-pub is supplied) block of a Stage 1 image (up to 4 slots) before kmutil enrols it
  secboot_sign.py verify [--pub P] [--pq-pub Q] [--min-secver V] <file> [--head-len N]
        check either form (AURSIG01 or AURSIG02) and print the verdict, key id and SHA-256

Ed25519 (RFC 8032) and ML-DSA-65 (FIPS 204) here are pure Python using only the standard library.
Keep production keys off build machines; see the design note.
"""
import argparse
import hashlib
import os
import struct
import sys
import zlib

# --- RFC 8032 Ed25519 (reference) ---------------------------------------------------------------
p = 2**255 - 19
q = 2**252 + 27742317777372353535851937790883648493
d = -121665 * pow(121666, p - 2, p) % p
I = pow(2, (p - 1) // 4, p)


def _inv(x):
    return pow(x, p - 2, p)


def _xrecover(y):
    xx = (y * y - 1) * _inv(d * y * y + 1)
    x = pow(xx, (p + 3) // 8, p)
    if (x * x - xx) % p:
        x = x * I % p
    if x % 2:
        x = p - x
    return x


_By = 4 * _inv(5) % p
B = (_xrecover(_By), _By, 1, _xrecover(_By) * _By % p)


def _add(P, Q):
    A = (P[1] - P[0]) * (Q[1] - Q[0]) % p
    Bv = (P[1] + P[0]) * (Q[1] + Q[0]) % p
    C = 2 * P[3] * Q[3] * d % p
    D = 2 * P[2] * Q[2] % p
    E, F, G, H = Bv - A, D - C, D + C, Bv + A
    return (E * F % p, G * H % p, F * G % p, E * H % p)


def _mul(s, P):
    Q = (0, 1, 1, 0)
    while s:
        if s & 1:
            Q = _add(Q, P)
        P = _add(P, P)
        s >>= 1
    return Q


def _enc(P):
    zi = _inv(P[2])
    x, y = P[0] * zi % p, P[1] * zi % p
    return int.to_bytes(y | ((x & 1) << 255), 32, "little")


def _dec(s):
    y = int.from_bytes(s, "little")
    sign = y >> 255
    y &= (1 << 255) - 1
    x = _xrecover(y)
    if (x & 1) != sign:
        x = p - x
    P = (x, y, 1, x * y % p)
    return P


def _h(m):
    return int.from_bytes(hashlib.sha512(m).digest(), "little")


def _expand(seed):
    h = hashlib.sha512(seed).digest()
    a = int.from_bytes(h[:32], "little")
    a &= (1 << 254) - 8
    a |= 1 << 254
    return a, h[32:]


def pubkey(seed):
    a, _ = _expand(seed)
    return _enc(_mul(a, B))


def sign(seed, msg):
    a, prefix = _expand(seed)
    A = _enc(_mul(a, B))
    r = _h(prefix + msg) % q
    R = _enc(_mul(r, B))
    k = _h(R + A + msg) % q
    return R + int.to_bytes((r + k * a) % q, 32, "little")


def verify_sig(pub, msg, sig):
    if len(sig) != 64:
        return False
    R, s = sig[:32], int.from_bytes(sig[32:], "little")
    if s >= q:
        return False
    A = _dec(pub)
    k = _h(R + pub + msg) % q
    lhs = _enc(_mul(s, B))
    rhs = _enc(_add(_dec(R), _mul(k, A)))
    return lhs == rhs


# --- FIPS 204 ML-DSA-65 (pure Python reference) -------------------------------------------------
_ML_Q = 8380417
_ML_N = 256
_ML_K = 6
_ML_L = 5
_ML_D = 13
_ML_TAU = 49
_ML_CTILDE = 48
_ML_GAMMA1 = 1 << 19
_ML_GAMMA2 = (_ML_Q - 1) // 32
_ML_ETA = 4
_ML_BETA = _ML_TAU * _ML_ETA
_ML_OMEGA = 55
_ML_INV_N = 8347681
MLDSA65_PK_LEN = 1952
MLDSA65_SIG_LEN = 3309


def _bitrev8(x):
    return int(f"{x:08b}"[::-1], 2)


_ML_ZETAS = [pow(1753, _bitrev8(i), _ML_Q) for i in range(_ML_N)]


def _ml_ntt(poly):
    w = list(poly)
    k = 0
    length = 128
    while length >= 1:
        start = 0
        while start < _ML_N:
            k += 1
            zeta = _ML_ZETAS[k]
            for j in range(start, start + length):
                t = (zeta * w[j + length]) % _ML_Q
                a = w[j]
                w[j + length] = (a - t) % _ML_Q
                w[j] = (a + t) % _ML_Q
            start += 2 * length
        length >>= 1
    return w


def _ml_inv_ntt(poly):
    w = list(poly)
    k = _ML_N
    length = 1
    while length < _ML_N:
        start = 0
        while start < _ML_N:
            k -= 1
            neg_zeta = _ML_Q - _ML_ZETAS[k]
            for j in range(start, start + length):
                a, b = w[j], w[j + length]
                w[j] = (a + b) % _ML_Q
                w[j + length] = (neg_zeta * (a - b)) % _ML_Q
            start += 2 * length
        length <<= 1
    return [(c * _ML_INV_N) % _ML_Q for c in w]


def _ml_add(a, b):
    return [(x + y) % _ML_Q for x, y in zip(a, b)]


def _ml_sub(a, b):
    return [(x - y) % _ML_Q for x, y in zip(a, b)]


def _ml_mul_ntt(a, b):
    return [(x * y) % _ML_Q for x, y in zip(a, b)]


def _ml_centered(x):
    x %= _ML_Q
    return x - _ML_Q if x > _ML_Q // 2 else x


def _ml_inf_norm(vec):
    return max(abs(_ml_centered(c)) for poly in vec for c in poly)


def _ml_power2round(r):
    r_plus = r % _ML_Q
    half = 1 << (_ML_D - 1)
    r0 = r_plus & ((1 << _ML_D) - 1)
    if r0 > half:
        r0 -= 1 << _ML_D
    return (r_plus - r0) >> _ML_D, r0


def _ml_decompose(r):
    r_plus = r % _ML_Q
    two_g2 = 2 * _ML_GAMMA2
    r0 = r_plus % two_g2
    if r0 > _ML_GAMMA2:
        r0 -= two_g2
    if r_plus - r0 == _ML_Q - 1:
        return 0, r0 - 1
    return (r_plus - r0) // two_g2, r0


def _ml_make_hint(z, r):
    r1, _ = _ml_decompose(r)
    v1, _ = _ml_decompose(r + z)
    return 1 if r1 != v1 else 0


def _ml_use_hint(h, r):
    r1, r0 = _ml_decompose(r)
    if not h:
        return r1
    return (r1 + 1) & 15 if r0 > 0 else (r1 - 1) & 15


def _ml_rej_ntt_poly(rho, col, row):
    stream = hashlib.shake_128(rho + bytes([col, row])).digest(840)
    out = []
    pos = 0
    while len(out) < _ML_N:
        if pos + 3 > len(stream):
            stream = hashlib.shake_128(rho + bytes([col, row])).digest(len(stream) + 512)
        val = stream[pos] | (stream[pos + 1] << 8) | ((stream[pos + 2] & 0x7F) << 16)
        pos += 3
        if val < _ML_Q:
            out.append(val)
    return out


def _ml_rej_bounded_poly(rho_p, nonce):
    stream = hashlib.shake_256(rho_p + struct.pack("<H", nonce)).digest(512)
    out = []
    pos = 0
    while len(out) < _ML_N:
        if pos >= len(stream):
            stream = hashlib.shake_256(rho_p + struct.pack("<H", nonce)).digest(len(stream) + 512)
        b = stream[pos]
        pos += 1
        z0, z1 = b & 0x0F, b >> 4
        if z0 < 9:
            out.append((_ML_ETA - z0) % _ML_Q)
        if z1 < 9 and len(out) < _ML_N:
            out.append((_ML_ETA - z1) % _ML_Q)
    return out


def _ml_sample_in_ball(c_tilde):
    stream = hashlib.shake_256(c_tilde).digest(256)
    signs = int.from_bytes(stream[:8], "little")
    pos = 8
    c = [0] * _ML_N
    for i in range(_ML_N - _ML_TAU, _ML_N):
        while True:
            if pos >= len(stream):
                stream = hashlib.shake_256(c_tilde).digest(len(stream) + 256)
            j = stream[pos]
            pos += 1
            if j <= i:
                break
        c[i] = c[j]
        c[j] = (_ML_Q - 1) if (signs & 1) else 1
        signs >>= 1
    return c


def _ml_pack_t1(t1):
    out = bytearray()
    for poly in t1:
        for m in range(64):
            a, b, c, d_ = poly[4 * m : 4 * m + 4]
            out.extend([
                a & 0xFF,
                ((a >> 8) | (b << 2)) & 0xFF,
                ((b >> 6) | (c << 4)) & 0xFF,
                ((c >> 4) | (d_ << 6)) & 0xFF,
                (d_ >> 2) & 0xFF,
            ])
    return bytes(out)


def _ml_unpack_t1(raw):
    t1 = []
    for i in range(_ML_K):
        chunk = raw[i * 320 : (i + 1) * 320]
        poly = [0] * _ML_N
        for m in range(64):
            b0, b1, b2, b3, b4 = chunk[5 * m : 5 * m + 5]
            poly[4 * m] = (b0 | (b1 << 8)) & 0x3FF
            poly[4 * m + 1] = ((b1 >> 2) | (b2 << 6)) & 0x3FF
            poly[4 * m + 2] = ((b2 >> 4) | (b3 << 4)) & 0x3FF
            poly[4 * m + 3] = ((b3 >> 6) | (b4 << 2)) & 0x3FF
        t1.append(poly)
    return t1


def _ml_pack_z_poly(poly):
    out = bytearray()
    for m in range(128):
        u0 = _ML_GAMMA1 - _ml_centered(poly[2 * m])
        u1 = _ML_GAMMA1 - _ml_centered(poly[2 * m + 1])
        out.extend([
            u0 & 0xFF,
            (u0 >> 8) & 0xFF,
            ((u0 >> 16) | ((u1 & 0x0F) << 4)) & 0xFF,
            (u1 >> 4) & 0xFF,
            (u1 >> 12) & 0xFF,
        ])
    return bytes(out)


def _ml_unpack_z_poly(chunk):
    poly = [0] * _ML_N
    for m in range(128):
        b0, b1, b2, b3, b4 = chunk[5 * m : 5 * m + 5]
        u0 = b0 | (b1 << 8) | ((b2 & 0x0F) << 16)
        u1 = (b2 >> 4) | (b3 << 4) | (b4 << 12)
        poly[2 * m] = (_ML_GAMMA1 - u0) % _ML_Q
        poly[2 * m + 1] = (_ML_GAMMA1 - u1) % _ML_Q
    return poly


def _ml_pack_w1(w1):
    out = bytearray()
    for poly in w1:
        for m in range(128):
            out.append(poly[2 * m] | (poly[2 * m + 1] << 4))
    return bytes(out)


def _ml_pack_hints(h):
    out = bytearray(_ML_OMEGA + _ML_K)
    idx = 0
    for i in range(_ML_K):
        for j in range(_ML_N):
            if h[i][j]:
                out[idx] = j
                idx += 1
        out[_ML_OMEGA + i] = idx
    return bytes(out)


def _ml_unpack_hints(raw):
    if len(raw) != _ML_OMEGA + _ML_K:
        return None
    h = [[0] * _ML_N for _ in range(_ML_K)]
    idx = 0
    for i in range(_ML_K):
        limit = raw[_ML_OMEGA + i]
        if limit < idx or limit > _ML_OMEGA:
            return None
        first = idx
        while idx < limit:
            if idx > first and raw[idx - 1] >= raw[idx]:
                return None
            h[i][raw[idx]] = 1
            idx += 1
    if any(raw[idx:_ML_OMEGA]):
        return None
    return h


def _ml_expand_key(xi):
    if len(xi) != 32:
        raise ValueError("want a 32-byte FIPS 204 ML-DSA-65 seed")
    h = hashlib.shake_256(xi + bytes([_ML_K, _ML_L])).digest(128)
    rho, rho_p, K_seed = h[:32], h[32:96], h[96:128]
    A_hat = [[_ml_rej_ntt_poly(rho, j, i) for j in range(_ML_L)] for i in range(_ML_K)]
    s1 = [_ml_rej_bounded_poly(rho_p, j) for j in range(_ML_L)]
    s2 = [_ml_rej_bounded_poly(rho_p, _ML_L + i) for i in range(_ML_K)]
    s1_hat = [_ml_ntt(p) for p in s1]
    t = []
    for i in range(_ML_K):
        acc = [0] * _ML_N
        for j in range(_ML_L):
            acc = _ml_add(acc, _ml_mul_ntt(A_hat[i][j], s1_hat[j]))
        t.append(_ml_add(_ml_inv_ntt(acc), s2[i]))
    t1, t0 = [], []
    for poly in t:
        p1, p0 = [], []
        for c in poly:
            r1, r0 = _ml_power2round(c)
            p1.append(r1)
            p0.append(r0 % _ML_Q)
        t1.append(p1)
        t0.append(p0)
    pk = rho + _ml_pack_t1(t1)
    return rho, K_seed, A_hat, s1_hat, [_ml_ntt(p) for p in s2], [_ml_ntt(p) for p in t0], pk


def mldsa65_pubkey(xi):
    return _ml_expand_key(xi)[-1]


def mldsa65_sign(xi, msg, ctx=b""):
    if len(ctx) > 255:
        raise ValueError("context too long")
    _, K_seed, A_hat, s1_hat, s2_hat, t0_hat, pk = _ml_expand_key(xi)
    tr = hashlib.shake_256(pk).digest(64)
    mu = hashlib.shake_256(tr + bytes([0, len(ctx)]) + ctx + msg).digest(64)
    rho_pp = hashlib.shake_256(K_seed + bytes(32) + mu).digest(64)
    kappa = 0
    while True:
        y = [
            _ml_unpack_z_poly(hashlib.shake_256(rho_pp + struct.pack("<H", kappa + j)).digest(640))
            for j in range(_ML_L)
        ]
        kappa += _ML_L
        y_hat = [_ml_ntt(p) for p in y]
        w = []
        for i in range(_ML_K):
            acc = [0] * _ML_N
            for j in range(_ML_L):
                acc = _ml_add(acc, _ml_mul_ntt(A_hat[i][j], y_hat[j]))
            w.append(_ml_inv_ntt(acc))
        w1 = [[_ml_decompose(c)[0] for c in poly] for poly in w]
        c_tilde = hashlib.shake_256(mu + _ml_pack_w1(w1)).digest(_ML_CTILDE)
        c_hat = _ml_ntt(_ml_sample_in_ball(c_tilde))
        z = [_ml_add(y[j], _ml_inv_ntt(_ml_mul_ntt(c_hat, s1_hat[j]))) for j in range(_ML_L)]
        if _ml_inf_norm(z) >= _ML_GAMMA1 - _ML_BETA:
            continue
        w_minus_cs2 = [
            _ml_sub(w[i], _ml_inv_ntt(_ml_mul_ntt(c_hat, s2_hat[i]))) for i in range(_ML_K)
        ]
        if max(abs(_ml_decompose(c)[1]) for poly in w_minus_cs2 for c in poly) >= _ML_GAMMA2 - _ML_BETA:
            continue
        ct0 = [_ml_inv_ntt(_ml_mul_ntt(c_hat, t0_hat[i])) for i in range(_ML_K)]
        if _ml_inf_norm(ct0) >= _ML_GAMMA2:
            continue
        h = [
            [_ml_make_hint(-ct0[i][m], w_minus_cs2[i][m] + ct0[i][m]) for m in range(_ML_N)]
            for i in range(_ML_K)
        ]
        if sum(sum(row) for row in h) > _ML_OMEGA:
            continue
        return c_tilde + b"".join(_ml_pack_z_poly(p) for p in z) + _ml_pack_hints(h)


def mldsa65_verify(pk, msg, sig, ctx=b""):
    if len(pk) != MLDSA65_PK_LEN or len(sig) != MLDSA65_SIG_LEN or len(ctx) > 255:
        return False
    c_tilde = sig[:_ML_CTILDE]
    z_raw = sig[_ML_CTILDE : _ML_CTILDE + _ML_L * 640]
    h = _ml_unpack_hints(sig[_ML_CTILDE + _ML_L * 640 :])
    if h is None:
        return False
    z = [_ml_unpack_z_poly(z_raw[j * 640 : (j + 1) * 640]) for j in range(_ML_L)]
    if _ml_inf_norm(z) >= _ML_GAMMA1 - _ML_BETA:
        return False
    rho = pk[:32]
    t1 = _ml_unpack_t1(pk[32:])
    tr = hashlib.shake_256(pk).digest(64)
    mu = hashlib.shake_256(tr + bytes([0, len(ctx)]) + ctx + msg).digest(64)
    c_hat = _ml_ntt(_ml_sample_in_ball(c_tilde))
    z_hat = [_ml_ntt(p) for p in z]
    w1 = []
    for i in range(_ML_K):
        acc = [0] * _ML_N
        for j in range(_ML_L):
            acc = _ml_add(acc, _ml_mul_ntt(_ml_rej_ntt_poly(rho, j, i), z_hat[j]))
        t1_hat = _ml_ntt([(c << _ML_D) % _ML_Q for c in t1[i]])
        w_approx = _ml_inv_ntt(_ml_sub(acc, _ml_mul_ntt(c_hat, t1_hat)))
        w1.append([_ml_use_hint(h[i][m], w_approx[m]) for m in range(_ML_N)])
    c_tilde_p = hashlib.shake_256(mu + _ml_pack_w1(w1)).digest(_ML_CTILDE)
    return c_tilde_p == c_tilde


# --- aura record format -------------------------------------------------------------------------
DOMAIN = b"AURA-SIG-V1\0\0\0\0\0"
DOMAIN_V2 = b"AURA-SIG-V2\0\0\0\0\0"
KEY_DOMAIN_V2 = b"AURA-KEY-V2\0"
BODY_MAGIC = b"AURSIG01"
BODY_MAGIC_V2 = b"AURSIG02"
TAG = b"aura_sig"
FOOTER = b"AURSIGT1"
RECORD_SIZE = 0x1000  # keeps whatever follows the record 4K-aligned (fits AURSIG01 and AURSIG02)
# The signed flags word names the form (rust/src/secboot.rs FORM_*): a record of one form never
# verifies as the other, and a record without one (flags 0, older signers) as neither.
FORM_MASK = 0xF
FORM_PAYLOADS = 1
FORM_IMAGE = 2
# key_id() of data/secboot/test-ed25519.pub, whose private half is published with it.
TEST_KEY_ID = bytes.fromhex("6ef2bae2eee577cb")


def key_id(pub):
    return hashlib.sha256(pub).digest()[:8]


def hybrid_key_id(ed_pub, pq_pub):
    return hashlib.sha256(KEY_DOMAIN_V2 + ed_pub + pq_pub).digest()[:8]


_UNSET = object()


def make_record(seed, covered, secver, form=_UNSET, flags=_UNSET, pq_seed=None):
    # form defaults to the image trailer for callers from before the form (aurora-secboot
    # stage2 sign imports this to sign a Stage 2 image). Its place was the flags word then, 0 by
    # default and "flags" by name: the name still works, and a value that names no form is an
    # error here, because no stage verifies such a record.
    if form is not _UNSET and flags is not _UNSET:
        raise TypeError("make_record() takes form or its old name flags, not both")
    if form is _UNSET:
        form = FORM_IMAGE if flags is _UNSET else flags
    if form not in (FORM_PAYLOADS, FORM_IMAGE):
        raise ValueError(f"a record needs a form, FORM_PAYLOADS or FORM_IMAGE, not {form!r}")
    pub = pubkey(seed)
    flags = form
    digest = hashlib.sha256(covered).digest()
    if pq_seed is not None:
        pq_pub = mldsa65_pubkey(pq_seed)
        header = (
            BODY_MAGIC_V2
            + struct.pack("<IIIIQ", 2, 2, secver, flags, len(covered))
            + hybrid_key_id(pub, pq_pub)
        )
        msg = DOMAIN_V2 + header + digest
        sig = sign(seed, msg) + mldsa65_sign(pq_seed, msg)
    else:
        header = BODY_MAGIC + struct.pack("<IIIIQ", 1, 1, secver, flags, len(covered)) + key_id(pub)
        sig = sign(seed, DOMAIN + header + digest)
    rec = TAG + struct.pack("<I", RECORD_SIZE) + header + sig
    return rec + b"\0" * (RECORD_SIZE - len(rec)), digest


def check_record(pub, rec, covered, form, pq_pub=None, min_secver=0):
    if rec[:8] not in (TAG, b"m1n1_sig") or len(rec) < 116:
        return "bad-format", None, None
    magic = rec[12:20]
    if magic == BODY_MAGIC_V2:
        if len(rec) < 12 + 40 + 64 + MLDSA65_SIG_LEN:
            return "bad-format", None, None
        version, alg, secver, flags, covered_len = struct.unpack("<IIIIQ", rec[20:44])
        kid = rec[44:52]
        if version != 2 or alg != 2 or covered_len != len(covered) or flags & FORM_MASK != form:
            return "bad-format", secver, kid
        digest = hashlib.sha256(covered).digest()
        if pub is not None or pq_pub is not None:
            if pub is None or pq_pub is None:
                return "unknown-key", secver, kid
            if kid != hybrid_key_id(pub, pq_pub):
                return "unknown-key", secver, kid
            msg = DOMAIN_V2 + rec[12:52] + digest
            if not verify_sig(pub, msg, rec[52:116]):
                return "bad-signature", secver, kid
            if not mldsa65_verify(pq_pub, msg, rec[116 : 116 + MLDSA65_SIG_LEN]):
                return "bad-signature", secver, kid
            if secver < min_secver:
                return "rollback", secver, kid
            return "verified", secver, kid
        return "signed", secver, kid
    if magic != BODY_MAGIC:
        return "bad-format", None, None
    version, alg, secver, flags, covered_len = struct.unpack("<IIIIQ", rec[20:44])
    kid = rec[44:52]
    if version != 1 or alg != 1 or covered_len != len(covered) or flags & FORM_MASK != form:
        return "bad-format", secver, kid
    digest = hashlib.sha256(covered).digest()
    if pub is not None and kid != key_id(pub):
        return "unknown-key", secver, kid
    if pub is not None and not verify_sig(pub, DOMAIN + rec[12:52] + digest, rec[52:116]):
        return "bad-signature", secver, kid
    if pub is not None and secver < min_secver:
        return "rollback", secver, kid
    return ("verified" if pub is not None else "signed"), secver, kid


def read_seed(path):
    seed = open(path, "rb").read()
    if len(seed) != 32:
        sys.exit(f"{path}: want a raw 32-byte Ed25519 seed")
    return seed


LOAD_HEADER = 0x808  # start.S: "AURALOAD", version, flags, _image_footprint


def payload_region(data):
    """The bytes after the aura image, where payloads and config lines are appended.

    An aura image runs from _base to _end, the end of its stack (the "STACKBOT" quad), and
    _payload_start is _end: the load header's footprint is the image's own size. The image itself
    holds the "chosen.aurora,measure-%d=" format string, so only what follows it is searched. Data
    that is not an aura image is searched whole.
    """
    if data[LOAD_HEADER:LOAD_HEADER + 8] == b"AURALOAD" and len(data) >= LOAD_HEADER + 24:
        (footprint,) = struct.unpack_from("<Q", data, LOAD_HEADER + 16)
        if LOAD_HEADER + 24 <= footprint <= len(data) and data[footprint - 8:footprint] == b"STACKBOT":
            return data[footprint:]
    return data


def forbid_measure_lines(data):
    # An image must not carry lines that only an earlier stage may append. A config line starts
    # wherever the payload before it ends (the first one follows the compressed U-Boot with no
    # newline), so the whole appended region is searched, not just line starts.
    if b"chosen.aurora,measure-" in payload_region(data):
        sys.exit("refusing to sign: the image carries chosen.aurora,measure- lines")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    k = sub.add_parser("keygen")
    k.add_argument("prefix")
    k.add_argument("--pq", action="store_true")
    c = sub.add_parser("c-header")
    c.add_argument("pub")
    c.add_argument("--test-pub")
    for name in ("sign-payloads", "sign-image"):
        s = sub.add_parser(name)
        s.add_argument("--key", required=True)
        s.add_argument("--pq-key")
        s.add_argument("--secver", type=int, default=0)
        if name == "sign-payloads":
            s.add_argument("--head-len", type=lambda x: int(x, 0), required=True)
        s.add_argument("inp")
        s.add_argument("out")
    f = sub.add_parser("fill-keys")
    f.add_argument("--pub", action="append", required=True)
    f.add_argument("--pq-pub", action="append")
    f.add_argument("--min-secver", type=int, default=0)
    f.add_argument("--enforce", action="store_true")
    f.add_argument("--require-pq", action="store_true")
    f.add_argument("--test-key", action="store_true")
    f.add_argument("inp")
    f.add_argument("out")
    v = sub.add_parser("verify")
    v.add_argument("--pub")
    v.add_argument("--pq-pub")
    v.add_argument("--min-secver", type=int, default=0)
    v.add_argument("--head-len", type=lambda x: int(x, 0))
    v.add_argument("file")
    a = ap.parse_args()

    if a.cmd == "keygen":
        seed = os.urandom(32)
        fd = os.open(a.prefix + ".key", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        os.write(fd, seed)
        os.close(fd)
        ed_pub = pubkey(seed)
        open(a.prefix + ".pub", "wb").write(ed_pub)
        if a.pq:
            pq_seed = os.urandom(32)
            fd = os.open(a.prefix + ".mldsa65.key", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            os.write(fd, pq_seed)
            os.close(fd)
            pq_pub = mldsa65_pubkey(pq_seed)
            open(a.prefix + ".mldsa65.pub", "wb").write(pq_pub)
            print(f"key id {key_id(ed_pub).hex()} hybrid key id {hybrid_key_id(ed_pub, pq_pub).hex()}")
        else:
            print(f"key id {key_id(ed_pub).hex()}")
    elif a.cmd == "c-header":
        pub = open(a.pub, "rb").read()
        if len(pub) != 32:
            sys.exit(f"{a.pub}: want a raw 32-byte Ed25519 public key")
        print("/* Generated by tools/secboot_sign.py from %s, key id %s */" % (os.path.basename(a.pub), key_id(pub).hex()))
        print("static const u8 secboot_pubkey[32] = {" + ", ".join(f"0x{b:02x}" for b in pub) + "};")
        if a.test_pub:
            test = open(a.test_pub, "rb").read()
            if len(test) != 32:
                sys.exit(f"{a.test_pub}: want a raw 32-byte Ed25519 public key")
            print("/* The published test key: records it verifies are reported as test-key */")
            print("static const u8 secboot_test_key_id[8] = {" + ", ".join(f"0x{b:02x}" for b in key_id(test)) + "};")
            print("#define SECBOOT_HAVE_TEST_KEY_ID 1")
    elif a.cmd == "sign-payloads":
        data = open(a.inp, "rb").read()
        head, tail = data[: a.head_len], data[a.head_len :]
        if tail[:8] in (TAG, b"m1n1_sig"):  # replace an earlier record
            (size,) = struct.unpack("<I", tail[8:12])
            tail = tail[size:]
        forbid_measure_lines(tail)
        seed = read_seed(a.key)
        pq_seed = read_seed(a.pq_key) if a.pq_key else None
        rec, digest = make_record(seed, tail, a.secver, FORM_PAYLOADS, pq_seed=pq_seed)
        open(a.out, "wb").write(head + rec + tail)
        kid = hybrid_key_id(pubkey(seed), mldsa65_pubkey(pq_seed)) if pq_seed else key_id(pubkey(seed))
        print(f"payloads 0x{len(tail):x} bytes sha256 {digest.hex()} key {kid.hex()} secver {a.secver}")
    elif a.cmd == "sign-image":
        data = open(a.inp, "rb").read()
        if data[-8:] == FOOTER:
            sys.exit("already signed")
        forbid_measure_lines(data)
        seed = read_seed(a.key)
        pq_seed = read_seed(a.pq_key) if a.pq_key else None
        rec, digest = make_record(seed, data, a.secver, FORM_IMAGE, pq_seed=pq_seed)
        open(a.out, "wb").write(data + rec + struct.pack("<Q", len(data)) + FOOTER)
        kid = hybrid_key_id(pubkey(seed), mldsa65_pubkey(pq_seed)) if pq_seed else key_id(pubkey(seed))
        print(f"image 0x{len(data):x} bytes sha256 {digest.hex()} key {kid.hex()} secver {a.secver}")
    elif a.cmd == "fill-keys":
        img = open(a.inp, "rb").read()
        keys = [open(k, "rb").read() for k in a.pub]
        if not 1 <= len(keys) <= 4 or any(len(k) != 32 for k in keys):
            sys.exit("want 1..4 raw 32-byte Ed25519 public keys")
        if a.enforce and not a.test_key and any(key_id(k) == TEST_KEY_ID for k in keys):
            sys.exit("refusing --enforce with the published test key: anyone can sign with it (--test-key fills it anyway, for a SECBOOT_TEST_KEY=1 test build)")
        if a.pq_pub:
            pq_keys = [open(k, "rb").read() for k in a.pq_pub]
            if len(pq_keys) != len(keys) or any(len(k) != MLDSA65_PK_LEN for k in pq_keys):
                sys.exit(f"want one {MLDSA65_PK_LEN}-byte ML-DSA-65 public key per --pub")
            magic = b"AURORA-S1-KEY02\0"
            if img.count(magic) != 1:
                sys.exit("the Stage 1 PQ key block magic must occur exactly once (SECBOOT=audit/enforce Stage 1)")
            off = img.index(magic) + 16
            if struct.unpack_from("<I", img, off)[0] != 2:
                sys.exit("unsupported PQ key block version")
            flags = (1 if a.enforce else 0) | (2 if a.require_pq else 0)
            slots = b"".join(ed + pq for ed, pq in zip(keys, pq_keys)).ljust(4 * (32 + MLDSA65_PK_LEN), b"\0")
            body = struct.pack("<IIII", 2, len(keys), a.min_secver, flags) + slots
            out = img[:off] + body + struct.pack("<I", zlib.crc32(body)) + img[off + len(body) + 4:]
            assert len(out) == len(img)
            open(a.out, "wb").write(out)
            kids = " ".join(hybrid_key_id(ed, pq).hex() for ed, pq in zip(keys, pq_keys))
            print(f"keys {kids} min-secver {a.min_secver} policy {'enforce' if a.enforce else 'audit'}{' require-pq' if a.require_pq else ''} sha256 {hashlib.sha256(out).hexdigest()}")
        else:
            if a.require_pq:
                sys.exit("--require-pq requires --pq-pub")
            magic = b"AURORA-S1-KEY01\0"
            if img.count(magic) != 1:
                sys.exit("the Stage 1 key block magic must occur exactly once (SECBOOT=audit/enforce Stage 1)")
            off = img.index(magic) + 16
            if struct.unpack_from("<I", img, off)[0] != 1:
                sys.exit("unsupported key block version")
            flags = 1 if a.enforce else 0  # KEY_FLAG_ENFORCE
            body = struct.pack("<IIII", 1, len(keys), a.min_secver, flags) + b"".join(keys).ljust(128, b"\0")
            out = img[:off] + body + struct.pack("<I", zlib.crc32(body)) + img[off + len(body) + 4:]
            assert len(out) == len(img)
            open(a.out, "wb").write(out)
            print("keys " + " ".join(key_id(k).hex() for k in keys) + f" min-secver {a.min_secver} policy {'enforce' if a.enforce else 'audit'} sha256 {hashlib.sha256(out).hexdigest()}")
    elif a.cmd == "verify":
        data = open(a.file, "rb").read()
        pub = open(a.pub, "rb").read() if a.pub else None
        pq_pub = open(a.pq_pub, "rb").read() if a.pq_pub else None
        if data[-8:] == FOOTER:
            (off,) = struct.unpack("<Q", data[-16:-8])
            verdict, secver, kid = check_record(pub, data[off:-16], data[:off], FORM_IMAGE, pq_pub=pq_pub, min_secver=a.min_secver)
            covered = data[:off]
            form = "image trailer"
        elif a.head_len is not None:
            rec = data[a.head_len :]
            (size,) = struct.unpack("<I", rec[8:12])
            covered = rec[size:]
            verdict, secver, kid = check_record(pub, rec[:size], covered, FORM_PAYLOADS, pq_pub=pq_pub, min_secver=a.min_secver)
            form = "payload record"
        else:
            sys.exit("no trailer; pass --head-len for a payload record")
        print(f"{form}: {verdict} key {kid.hex() if kid else '-'} secver {secver} sha256 {hashlib.sha256(covered).hexdigest()}")
        sys.exit(0 if verdict in ("verified", "signed") else 1)


if __name__ == "__main__":
    main()
