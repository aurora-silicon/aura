/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Self-contained, freestanding, constant-time NIST P-256 (secp256r1) ECC and
 * ECDSA implementation for the resident GL2 fTPM monitor.
 *
 * Uses 4x64-bit Montgomery CIOS modular arithmetic for both F_p and F_n and
 * complete, exception-free projective formulas (Renes-Costello-Batina 2015,
 * Algorithms 4 and 6 for a = -3) with a constant-time 256-bit scalar multiply.
 * Zero heap, zero mutable statics, zero relocations (PIC-clean).
 */
#ifndef __GL2_FTPM_P256_H__
#define __GL2_FTPM_P256_H__

#include <stddef.h>
#include <stdint.h>

#include "gl2_ftpm_sha256.h"

#define FTPM_P256_SPKI_LEN	91U
#define FTPM_P256_SIG_RAW_LEN	64U

struct p256_fe {
	uint64_t v[4];
};

struct p256_pt {
	struct p256_fe x;
	struct p256_fe y;
	struct p256_fe z;
};

struct p256_mod {
	uint64_t m[4];
	uint64_t m_prime;
	uint64_t r1[4];
	uint64_t r2[4];
};

static const struct p256_mod ftpm_p256_mod_p = {
	.m = {
		0xffffffffffffffffULL, 0x00000000ffffffffULL,
		0x0000000000000000ULL, 0xffffffff00000001ULL,
	},
	.m_prime = 0x0000000000000001ULL,
	.r1 = {
		0x0000000000000001ULL, 0xffffffff00000000ULL,
		0xffffffffffffffffULL, 0x00000000fffffffeULL,
	},
	.r2 = {
		0x0000000000000003ULL, 0xfffffffbffffffffULL,
		0xfffffffffffffffeULL, 0x00000004fffffffdULL,
	},
};

static const struct p256_mod ftpm_p256_mod_n = {
	.m = {
		0xf3b9cac2fc632551ULL, 0xbce6faada7179e84ULL,
		0xffffffffffffffffULL, 0xffffffff00000000ULL,
	},
	.m_prime = 0xccd1c8aaee00bc4fULL,
	.r1 = {
		0x0c46353d039cdaafULL, 0x4319055258e8617bULL,
		0x0000000000000000ULL, 0x00000000ffffffffULL,
	},
	.r2 = {
		0x83244c95be79eea2ULL, 0x4699799c49bd6fa6ULL,
		0x2845b2392b6bec59ULL, 0x66e12d94f3d95620ULL,
	},
};

static const struct p256_fe ftpm_p256_b_mont = {
	.v = {
		0xd89cdf6229c4bddfULL, 0xacf005cd78843090ULL,
		0xe5a220abf7212ed6ULL, 0xdc30061d04874834ULL,
	},
};

static const struct p256_fe ftpm_p256_gx_mont = {
	.v = {
		0x79e730d418a9143cULL, 0x75ba95fc5fedb601ULL,
		0x79fb732b77622510ULL, 0x18905f76a53755c6ULL,
	},
};

static const struct p256_fe ftpm_p256_gy_mont = {
	.v = {
		0xddf25357ce95560aULL, 0x8b4ab8e4ba19e45cULL,
		0xd2e88688dd21f325ULL, 0x8571ff1825885d85ULL,
	},
};

static const uint64_t ftpm_p256_p_minus_2[4] = {
	0xfffffffffffffffdULL, 0x00000000ffffffffULL,
	0x0000000000000000ULL, 0xffffffff00000001ULL,
};

static const uint64_t ftpm_p256_n_minus_2[4] = {
	0xf3b9cac2fc63254fULL, 0xbce6faada7179e84ULL,
	0xffffffffffffffffULL, 0xffffffff00000000ULL,
};

static const uint64_t ftpm_p256_n_half[4] = {
	0x79dce5617e3192a8ULL, 0xde737d56d38bcf42ULL,
	0x7fffffffffffffffULL, 0x7fffffff80000000ULL,
};

static inline void p256_wipe(volatile void *p, size_t n)
{
	volatile uint8_t *b = (volatile uint8_t *)p;

	while (n--)
		*b++ = 0;
}

static inline void p256_from_be(struct p256_fe *out, const uint8_t in[32])
{
	for (int i = 0; i < 4; i++) {
		const uint8_t *p = in + (3 - i) * 8;
		uint64_t hi = ftpm_get_be32(p);
		uint64_t lo = ftpm_get_be32(p + 4);

		out->v[i] = (hi << 32) | lo;
	}
}

static inline void p256_to_be(uint8_t out[32], const struct p256_fe *in)
{
	for (int i = 0; i < 4; i++) {
		uint64_t w = in->v[3 - i];

		ftpm_put_be32(out + i * 8, (uint32_t)(w >> 32));
		ftpm_put_be32(out + i * 8 + 4, (uint32_t)w);
	}
}

static inline uint64_t p256_is_zero(const struct p256_fe *a)
{
	uint64_t x = a->v[0] | a->v[1] | a->v[2] | a->v[3];

	x = (x | (uint64_t)(0ULL - x)) >> 63;
	return x ^ 1ULL;
}

static inline uint64_t p256_barrier(uint64_t v)
{
	__asm__ volatile("" : "+r"(v));
	return v;
}

static inline void p256_cmov(struct p256_fe *dst, const struct p256_fe *src,
			     uint64_t cond)
{
	uint64_t mask = p256_barrier(0ULL - (cond & 1ULL));

	for (int i = 0; i < 4; i++)
		dst->v[i] ^= mask & (dst->v[i] ^ src->v[i]);
}

static inline void p256_pt_cmov(struct p256_pt *dst, const struct p256_pt *src,
				uint64_t cond)
{
	p256_cmov(&dst->x, &src->x, cond);
	p256_cmov(&dst->y, &src->y, cond);
	p256_cmov(&dst->z, &src->z, cond);
}

static inline uint64_t p256_sub_raw(uint64_t out[4], const uint64_t a[4],
				    const uint64_t b[4])
{
	uint64_t borrow = 0;

	for (int i = 0; i < 4; i++) {
		unsigned __int128 diff =
			(unsigned __int128)a[i] - b[i] - borrow;
		out[i] = (uint64_t)diff;
		borrow = (uint64_t)(diff >> 127);
	}
	return borrow;
}

static inline uint64_t p256_add_raw(uint64_t out[4], const uint64_t a[4],
				    const uint64_t b[4])
{
	uint64_t carry = 0;

	for (int i = 0; i < 4; i++) {
		unsigned __int128 sum =
			(unsigned __int128)a[i] + b[i] + carry;
		out[i] = (uint64_t)sum;
		carry = (uint64_t)(sum >> 64);
	}
	return carry;
}

/* Constant-time (a + b) mod mod->m for a, b in [0, m). */
static inline void p256_mod_add(struct p256_fe *out, const struct p256_fe *a,
				const struct p256_fe *b,
				const struct p256_mod *mod)
{
	uint64_t sum[4], red[4];
	uint64_t carry = p256_add_raw(sum, a->v, b->v);
	uint64_t borrow = p256_sub_raw(red, sum, mod->m);
	/* Use reduced value iff carry == 1 or borrow == 0 */
	uint64_t use_red = carry | (borrow ^ 1ULL);
	uint64_t mask = p256_barrier(0ULL - use_red);

	for (int i = 0; i < 4; i++)
		out->v[i] = (sum[i] & ~mask) | (red[i] & mask);
}

/* Constant-time (a - b) mod mod->m for a, b in [0, m). */
static inline void p256_mod_sub(struct p256_fe *out, const struct p256_fe *a,
				const struct p256_fe *b,
				const struct p256_mod *mod)
{
	uint64_t diff[4], fixed[4];
	uint64_t borrow = p256_sub_raw(diff, a->v, b->v);
	uint64_t mask = p256_barrier(0ULL - borrow);

	p256_add_raw(fixed, diff, mod->m);
	for (int i = 0; i < 4; i++)
		out->v[i] = (diff[i] & ~mask) | (fixed[i] & mask);
}

/* Constant-time 4-limb Montgomery CIOS multiplication: a * b * R^-1 mod m. */
static void p256_mont_mul(struct p256_fe *out, const struct p256_fe *a,
			  const struct p256_fe *b, const struct p256_mod *mod)
{
	uint64_t t[5] = { 0, 0, 0, 0, 0 };
	uint64_t red[4];

	for (int i = 0; i < 4; i++) {
		uint64_t carry = 0;
		uint64_t ai = a->v[i];

		for (int j = 0; j < 4; j++) {
			unsigned __int128 prod =
				(unsigned __int128)ai * b->v[j] + t[j] + carry;
			t[j] = (uint64_t)prod;
			carry = (uint64_t)(prod >> 64);
		}
		unsigned __int128 top = (unsigned __int128)t[4] + carry;
		t[4] = (uint64_t)top;
		uint64_t t5 = (uint64_t)(top >> 64);

		uint64_t u = t[0] * mod->m_prime;
		unsigned __int128 p0 =
			(unsigned __int128)u * mod->m[0] + t[0];
		carry = (uint64_t)(p0 >> 64);

		for (int j = 1; j < 4; j++) {
			unsigned __int128 prod =
				(unsigned __int128)u * mod->m[j] + t[j] + carry;
			t[j - 1] = (uint64_t)prod;
			carry = (uint64_t)(prod >> 64);
		}
		unsigned __int128 hi = (unsigned __int128)t[4] + carry;
		t[3] = (uint64_t)hi;
		t[4] = t5 + (uint64_t)(hi >> 64);
	}

	uint64_t borrow = p256_sub_raw(red, t, mod->m);
	uint64_t use_red = t[4] | (borrow ^ 1ULL);
	uint64_t mask = p256_barrier(0ULL - use_red);

	for (int i = 0; i < 4; i++)
		out->v[i] = (t[i] & ~mask) | (red[i] & mask);
}

static const struct p256_fe ftpm_p256_one = { .v = { 1ULL, 0ULL, 0ULL, 0ULL } };

static __attribute__((noinline, unused)) void
p256_to_mont(struct p256_fe *out, const struct p256_fe *a,
	     const struct p256_mod *mod)
{
	struct p256_fe r2;

	for (int i = 0; i < 4; i++)
		r2.v[i] = mod->r2[i];
	p256_mont_mul(out, a, &r2, mod);
}

static __attribute__((noinline, unused)) void
p256_from_mont(struct p256_fe *out, const struct p256_fe *a,
	       const struct p256_mod *mod)
{
	p256_mont_mul(out, a, &ftpm_p256_one, mod);
}

static __attribute__((noinline, unused)) void p256_load_g(struct p256_pt *g)
{
	for (int i = 0; i < 4; i++) {
		g->x.v[i] = ftpm_p256_gx_mont.v[i];
		g->y.v[i] = ftpm_p256_gy_mont.v[i];
		g->z.v[i] = ftpm_p256_mod_p.r1[i];
	}
}

/* Constant-time modular exponentiation in Montgomery domain (for Fermat inv). */
static void p256_mont_pow(struct p256_fe *out, const struct p256_fe *base_m,
			  const uint64_t exp[4], const struct p256_mod *mod)
{
	struct p256_fe acc, tmp;

	for (int i = 0; i < 4; i++)
		acc.v[i] = mod->r1[i];

	for (int bit = 255; bit >= 0; bit--) {
		p256_mont_mul(&acc, &acc, &acc, mod);
		p256_mont_mul(&tmp, &acc, base_m, mod);
		uint64_t b = (exp[bit >> 6] >> (bit & 63)) & 1ULL;

		p256_cmov(&acc, &tmp, b);
	}
	*out = acc;
	p256_wipe(&acc, sizeof(acc));
	p256_wipe(&tmp, sizeof(tmp));
}

static __attribute__((noinline, unused)) void
p256_fp_add(struct p256_fe *o, const struct p256_fe *a, const struct p256_fe *b)
{
	p256_mod_add(o, a, b, &ftpm_p256_mod_p);
}

static __attribute__((noinline, unused)) void
p256_fp_sub(struct p256_fe *o, const struct p256_fe *a, const struct p256_fe *b)
{
	p256_mod_sub(o, a, b, &ftpm_p256_mod_p);
}

static __attribute__((noinline, unused)) void
p256_fp_mul(struct p256_fe *o, const struct p256_fe *a, const struct p256_fe *b)
{
	p256_mont_mul(o, a, b, &ftpm_p256_mod_p);
}

/* Renes-Costello-Batina 2015 Algorithm 4: complete projective addition (a=-3). */
static void p256_pt_add(struct p256_pt *out, const struct p256_pt *p,
			const struct p256_pt *q)
{
	struct p256_fe t0, t1, t2, t3, t4, x3, y3, z3;

	p256_fp_mul(&t0, &p->x, &q->x);
	p256_fp_mul(&t1, &p->y, &q->y);
	p256_fp_mul(&t2, &p->z, &q->z);
	p256_fp_add(&t3, &p->x, &p->y);
	p256_fp_add(&t4, &q->x, &q->y);
	p256_fp_mul(&t3, &t3, &t4);
	p256_fp_add(&t4, &t0, &t1);
	p256_fp_sub(&t3, &t3, &t4);
	p256_fp_add(&t4, &p->y, &p->z);
	p256_fp_add(&x3, &q->y, &q->z);
	p256_fp_mul(&t4, &t4, &x3);
	p256_fp_add(&x3, &t1, &t2);
	p256_fp_sub(&t4, &t4, &x3);
	p256_fp_add(&x3, &p->x, &p->z);
	p256_fp_add(&y3, &q->x, &q->z);
	p256_fp_mul(&x3, &x3, &y3);
	p256_fp_add(&y3, &t0, &t2);
	p256_fp_sub(&y3, &x3, &y3);
	p256_fp_mul(&z3, &ftpm_p256_b_mont, &t2);
	p256_fp_sub(&x3, &y3, &z3);
	p256_fp_add(&z3, &x3, &x3);
	p256_fp_add(&x3, &x3, &z3);
	p256_fp_sub(&z3, &t1, &x3);
	p256_fp_add(&x3, &t1, &x3);
	p256_fp_mul(&y3, &ftpm_p256_b_mont, &y3);
	p256_fp_add(&t1, &t2, &t2);
	p256_fp_add(&t2, &t1, &t2);
	p256_fp_sub(&y3, &y3, &t2);
	p256_fp_sub(&y3, &y3, &t0);
	p256_fp_add(&t1, &y3, &y3);
	p256_fp_add(&y3, &t1, &y3);
	p256_fp_add(&t1, &t0, &t0);
	p256_fp_add(&t0, &t1, &t0);
	p256_fp_sub(&t0, &t0, &t2);
	p256_fp_mul(&t1, &t4, &y3);
	p256_fp_mul(&t2, &t0, &y3);
	p256_fp_mul(&y3, &x3, &z3);
	p256_fp_add(&y3, &y3, &t2);
	p256_fp_mul(&x3, &t3, &x3);
	p256_fp_sub(&x3, &x3, &t1);
	p256_fp_mul(&z3, &t4, &z3);
	p256_fp_mul(&t1, &t3, &t0);
	p256_fp_add(&z3, &z3, &t1);

	out->x = x3;
	out->y = y3;
	out->z = z3;
}

/* Renes-Costello-Batina 2015 Algorithm 6: complete projective doubling (a=-3). */
static void p256_pt_dbl(struct p256_pt *out, const struct p256_pt *p)
{
	struct p256_fe t0, t1, t2, t3, x3, y3, z3;

	p256_fp_mul(&t0, &p->x, &p->x);
	p256_fp_mul(&t1, &p->y, &p->y);
	p256_fp_mul(&t2, &p->z, &p->z);
	p256_fp_mul(&t3, &p->x, &p->y);
	p256_fp_add(&t3, &t3, &t3);
	p256_fp_mul(&z3, &p->x, &p->z);
	p256_fp_add(&z3, &z3, &z3);
	p256_fp_mul(&y3, &ftpm_p256_b_mont, &t2);
	p256_fp_sub(&y3, &y3, &z3);
	p256_fp_add(&x3, &y3, &y3);
	p256_fp_add(&y3, &x3, &y3);
	p256_fp_sub(&x3, &t1, &y3);
	p256_fp_add(&y3, &t1, &y3);
	p256_fp_mul(&y3, &x3, &y3);
	p256_fp_mul(&x3, &x3, &t3);
	p256_fp_add(&t3, &t2, &t2);
	p256_fp_add(&t2, &t2, &t3);
	p256_fp_mul(&z3, &ftpm_p256_b_mont, &z3);
	p256_fp_sub(&z3, &z3, &t2);
	p256_fp_sub(&z3, &z3, &t0);
	p256_fp_add(&t3, &z3, &z3);
	p256_fp_add(&z3, &z3, &t3);
	p256_fp_add(&t3, &t0, &t0);
	p256_fp_add(&t0, &t3, &t0);
	p256_fp_sub(&t0, &t0, &t2);
	p256_fp_mul(&t0, &t0, &z3);
	p256_fp_add(&y3, &y3, &t0);
	p256_fp_mul(&t0, &p->y, &p->z);
	p256_fp_add(&t0, &t0, &t0);
	p256_fp_mul(&z3, &t0, &z3);
	p256_fp_sub(&x3, &x3, &z3);
	p256_fp_mul(&z3, &t0, &t1);
	p256_fp_add(&z3, &z3, &z3);
	p256_fp_add(&z3, &z3, &z3);

	out->x = x3;
	out->y = y3;
	out->z = z3;
}

/* Constant-time projective scalar multiply: out = k * base. */
static void p256_scalar_mul(struct p256_pt *out, const struct p256_fe *k,
			    const struct p256_pt *base)
{
	struct p256_pt acc, sum;

	for (int i = 0; i < 4; i++) {
		acc.x.v[i] = 0;
		acc.y.v[i] = ftpm_p256_mod_p.r1[i];
		acc.z.v[i] = 0;
	}

	for (int bit = 255; bit >= 0; bit--) {
		p256_pt_dbl(&acc, &acc);
		p256_pt_add(&sum, &acc, base);
		uint64_t b = (k->v[bit >> 6] >> (bit & 63)) & 1ULL;

		p256_pt_cmov(&acc, &sum, b);
	}
	*out = acc;
	p256_wipe(&acc, sizeof(acc));
	p256_wipe(&sum, sizeof(sum));
}

/* Convert projective Montgomery point to affine big-endian (x, y). Returns 0 on success. */
static int p256_pt_to_affine(uint8_t x_out[32], uint8_t y_out[32],
			     const struct p256_pt *pt)
{
	struct p256_fe zinv, xm, ym, x, y;

	if (p256_is_zero(&pt->z))
		return -1;

	p256_mont_pow(&zinv, &pt->z, ftpm_p256_p_minus_2, &ftpm_p256_mod_p);
	p256_fp_mul(&xm, &pt->x, &zinv);
	p256_fp_mul(&ym, &pt->y, &zinv);
	p256_from_mont(&x, &xm, &ftpm_p256_mod_p);
	p256_from_mont(&y, &ym, &ftpm_p256_mod_p);
	p256_to_be(x_out, &x);
	p256_to_be(y_out, &y);
	p256_wipe(&zinv, sizeof(zinv));
	return 0;
}

static inline int p256_scalar_valid(const struct p256_fe *s)
{
	uint64_t dummy[4];

	if (p256_is_zero(s))
		return 0;
	/* Valid iff s < n (i.e. s - n borrows). */
	return p256_sub_raw(dummy, s->v, ftpm_p256_mod_n.m) == 1ULL;
}

/* Reduce a 256-bit value modulo n (single conditional subtract for values < 2n). */
static inline void p256_reduce_n_once(struct p256_fe *a)
{
	uint64_t red[4];
	uint64_t borrow = p256_sub_raw(red, a->v, ftpm_p256_mod_n.m);
	uint64_t mask = p256_barrier(0ULL - (borrow ^ 1ULL));

	for (int i = 0; i < 4; i++)
		a->v[i] = (a->v[i] & ~mask) | (red[i] & mask);
}

static __attribute__((noinline, unused)) void
p256_copy32(uint8_t *dst, const uint8_t *src)
{
	for (int i = 0; i < 32; i++)
		dst[i] = src[i];
}

/*
 * Derive a valid NIST P-256 private scalar d in [1, n-1] from 32-byte seed and
 * compute its uncompressed public key (pub_x, pub_y).
 */
static int ftpm_p256_keygen(const uint8_t seed[32], uint8_t priv_out[32],
			    uint8_t pub_x[32], uint8_t pub_y[32])
{
	struct p256_fe d;
	struct p256_pt g, q;
	uint8_t ctr_in[36];
	uint8_t cand[32];

	p256_load_g(&g);

	for (uint32_t ctr = 0; ctr < 64; ctr++) {
		p256_copy32(ctr_in, seed);
		ftpm_put_be32(ctr_in + 32, ctr);
		ftpm_hmac_sha256(seed, ctr_in, sizeof(ctr_in), cand);
		p256_from_be(&d, cand);
		if (p256_scalar_valid(&d))
			goto found;
	}
	p256_wipe(ctr_in, sizeof(ctr_in));
	p256_wipe(cand, sizeof(cand));
	return -1;

found:
	p256_to_be(priv_out, &d);
	p256_scalar_mul(&q, &d, &g);
	int rc = p256_pt_to_affine(pub_x, pub_y, &q);

	p256_wipe(&d, sizeof(d));
	p256_wipe(&q, sizeof(q));
	p256_wipe(ctr_in, sizeof(ctr_in));
	p256_wipe(cand, sizeof(cand));
	return rc;
}

/*
 * Encode uncompressed P-256 (x, y) into exact 91-byte DER SubjectPublicKeyInfo
 * matching RFC 5480 / X.509 / aurora-platform#89.
 */
static inline void ftpm_p256_encode_spki(const uint8_t pub_x[32],
					 const uint8_t pub_y[32],
					 uint8_t spki[FTPM_P256_SPKI_LEN])
{
	static const uint8_t hdr[27] = {
		0x30, 0x59,
		0x30, 0x13,
		0x06, 0x07, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01,
		0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07,
		0x03, 0x42, 0x00, 0x04,
	};

	for (size_t i = 0; i < sizeof(hdr); i++)
		spki[i] = hdr[i];
	p256_copy32(spki + 27, pub_x);
	p256_copy32(spki + 59, pub_y);
}

/*
 * RFC 6979 HMAC-SHA256 deterministic ECDSA P-256 signing, optionally hedged
 * with 32 bytes of fresh GL2 DRBG entropy (extra_entropy != NULL).
 * Outputs canonical low-S (r, s) as 32-byte big-endian integers.
 */
static __attribute__((noinline, unused)) int ftpm_p256_ecdsa_sign(const uint8_t priv_bytes[32],
				const uint8_t msg_hash[32],
				const uint8_t extra_entropy[32],
				uint8_t r_out[32], uint8_t s_out[32])
{
	struct p256_fe d, z, k, r, s;
	struct p256_fe dm, zm, km, kinv_m, rm, sm, tmp;
	struct p256_pt g, rpt;
	uint8_t k_mac[32], v_mac[32];
	uint8_t seed_buf[32 + 1 + 32 + 32 + 32];
	uint8_t rx[32], ry[32];
	size_t seed_len;

	p256_from_be(&d, priv_bytes);
	if (!p256_scalar_valid(&d)) {
		p256_wipe(&d, sizeof(d));
		return -1;
	}

	p256_from_be(&z, msg_hash);
	p256_reduce_n_once(&z);

	p256_load_g(&g);

	/* RFC 6979 Section 3.2 (with optional Section 3.6 additional entropy) */
	for (int i = 0; i < 32; i++) {
		v_mac[i] = 0x01;
		k_mac[i] = 0x00;
	}
	uint8_t h1[32];

	p256_to_be(h1, &z);

	p256_copy32(seed_buf, v_mac);
	seed_buf[32] = 0x00;
	p256_copy32(seed_buf + 33, priv_bytes);
	p256_copy32(seed_buf + 65, h1);
	seed_len = 97;
	if (extra_entropy) {
		p256_copy32(seed_buf + 97, extra_entropy);
		seed_len = 129;
	}
	ftpm_hmac_sha256(k_mac, seed_buf, seed_len, k_mac);
	ftpm_hmac_sha256(k_mac, v_mac, 32, v_mac);

	p256_copy32(seed_buf, v_mac);
	seed_buf[32] = 0x01;
	ftpm_hmac_sha256(k_mac, seed_buf, seed_len, k_mac);
	ftpm_hmac_sha256(k_mac, v_mac, 32, v_mac);

	const struct p256_mod *mn = &ftpm_p256_mod_n;

	p256_to_mont(&dm, &d, mn);
	p256_to_mont(&zm, &z, mn);

	int ok = 0;

	for (int attempt = 0; attempt < 32; attempt++) {
		ftpm_hmac_sha256(k_mac, v_mac, 32, v_mac);
		p256_from_be(&k, v_mac);
		if (p256_scalar_valid(&k)) {
			p256_scalar_mul(&rpt, &k, &g);
			if (p256_pt_to_affine(rx, ry, &rpt) == 0) {
				p256_from_be(&r, rx);
				p256_reduce_n_once(&r);
				if (!p256_is_zero(&r)) {
					p256_to_mont(&km, &k, mn);
					p256_mont_pow(&kinv_m, &km,
						      ftpm_p256_n_minus_2, mn);
					p256_to_mont(&rm, &r, mn);
					p256_mont_mul(&tmp, &rm, &dm, mn);
					p256_mod_add(&tmp, &tmp, &zm, mn);
					p256_mont_mul(&sm, &kinv_m, &tmp, mn);
					p256_from_mont(&s, &sm, mn);
					if (!p256_is_zero(&s)) {
						/* Canonical low-S: if s > n/2, s = n - s */
						uint64_t dummy[4];
						uint64_t high_s = p256_sub_raw(dummy,
									       ftpm_p256_n_half,
									       s.v);
						struct p256_fe neg_s;

						p256_sub_raw(neg_s.v, mn->m, s.v);
						p256_cmov(&s, &neg_s, high_s);
						p256_wipe(&neg_s, sizeof(neg_s));
						p256_to_be(r_out, &r);
						p256_to_be(s_out, &s);
						ok = 1;
						break;
					}
				}
			}
		}

		/* RFC 6979 step h.3: ratchet K and V */
		p256_copy32(seed_buf, v_mac);
		seed_buf[32] = 0x00;
		ftpm_hmac_sha256(k_mac, seed_buf, 33, k_mac);
		ftpm_hmac_sha256(k_mac, v_mac, 32, v_mac);
	}

	p256_wipe(&d, sizeof(d));
	p256_wipe(&k, sizeof(k));
	p256_wipe(&dm, sizeof(dm));
	p256_wipe(&km, sizeof(km));
	p256_wipe(&kinv_m, sizeof(kinv_m));
	p256_wipe(&tmp, sizeof(tmp));
	p256_wipe(&sm, sizeof(sm));
	p256_wipe(&rm, sizeof(rm));
	p256_wipe(&zm, sizeof(zm));
	p256_wipe(&z, sizeof(z));
	p256_wipe(&s, sizeof(s));
	p256_wipe(&r, sizeof(r));
	p256_wipe(&rpt, sizeof(rpt));
	p256_wipe(k_mac, sizeof(k_mac));
	p256_wipe(v_mac, sizeof(v_mac));
	p256_wipe(seed_buf, sizeof(seed_buf));
	p256_wipe(rx, sizeof(rx));
	p256_wipe(ry, sizeof(ry));
	p256_wipe(h1, sizeof(h1));
	return ok ? 0 : -1;
}

/* Validate affine (x, y) in F_p and verify y^2 == x^3 - 3x + b (mod p). */
static int p256_point_from_affine(struct p256_pt *out,
				  const uint8_t x_be[32],
				  const uint8_t y_be[32])
{
	struct p256_fe x, y, xm, ym, lhs, rhs, t3x, diff;
	uint64_t dummy[4];

	p256_from_be(&x, x_be);
	p256_from_be(&y, y_be);
	if (p256_sub_raw(dummy, x.v, ftpm_p256_mod_p.m) != 1ULL ||
	    p256_sub_raw(dummy, y.v, ftpm_p256_mod_p.m) != 1ULL)
		return -1;

	p256_to_mont(&xm, &x, &ftpm_p256_mod_p);
	p256_to_mont(&ym, &y, &ftpm_p256_mod_p);
	p256_fp_mul(&lhs, &ym, &ym);
	p256_fp_mul(&rhs, &xm, &xm);
	p256_fp_mul(&rhs, &rhs, &xm);
	p256_fp_add(&t3x, &xm, &xm);
	p256_fp_add(&t3x, &t3x, &xm);
	p256_fp_sub(&rhs, &rhs, &t3x);
	p256_fp_add(&rhs, &rhs, &ftpm_p256_b_mont);
	p256_fp_sub(&diff, &lhs, &rhs);
	if (!p256_is_zero(&diff))
		return -1;

	out->x = xm;
	out->y = ym;
	for (int i = 0; i < 4; i++)
		out->z.v[i] = ftpm_p256_mod_p.r1[i];
	return 0;
}

/* Constant-time NIST P-256 ECDH: (out_x, out_y) = priv * (peer_x, peer_y). */
static __attribute__((noinline, unused)) int
ftpm_p256_ecdh(const uint8_t priv_bytes[32],
	       const uint8_t peer_x[32], const uint8_t peer_y[32],
	       uint8_t out_x[32], uint8_t out_y[32])
{
	struct p256_fe d;
	struct p256_pt peer, res;
	int rc = -1;

	p256_from_be(&d, priv_bytes);
	if (p256_scalar_valid(&d) &&
	    p256_point_from_affine(&peer, peer_x, peer_y) == 0) {
		p256_scalar_mul(&res, &d, &peer);
		rc = p256_pt_to_affine(out_x, out_y, &res);
		p256_wipe(&res, sizeof(res));
	}
	p256_wipe(&d, sizeof(d));
	p256_wipe(&peer, sizeof(peer));
	return rc;
}

/* NIST P-256 ECDSA verification over 32-byte digest and raw (r, s). */
static __attribute__((noinline, unused)) int
ftpm_p256_ecdsa_verify(const uint8_t pub_x[32], const uint8_t pub_y[32],
		       const uint8_t msg_hash[32],
		       const uint8_t r_be[32], const uint8_t s_be[32])
{
	struct p256_fe r, s, z, sm, wm, zm, rm, u1m, u2m, u1, u2, rx_fe;
	struct p256_pt g, q, p1, p2, sum;
	uint8_t rx[32], ry[32];

	p256_from_be(&r, r_be);
	p256_from_be(&s, s_be);
	if (!p256_scalar_valid(&r) || !p256_scalar_valid(&s))
		return -1;
	if (p256_point_from_affine(&q, pub_x, pub_y) != 0)
		return -1;

	p256_load_g(&g);

	p256_from_be(&z, msg_hash);
	p256_reduce_n_once(&z);

	const struct p256_mod *mn = &ftpm_p256_mod_n;

	p256_to_mont(&sm, &s, mn);
	p256_mont_pow(&wm, &sm, ftpm_p256_n_minus_2, mn);
	p256_to_mont(&zm, &z, mn);
	p256_to_mont(&rm, &r, mn);
	p256_mont_mul(&u1m, &zm, &wm, mn);
	p256_mont_mul(&u2m, &rm, &wm, mn);
	p256_from_mont(&u1, &u1m, mn);
	p256_from_mont(&u2, &u2m, mn);

	p256_scalar_mul(&p1, &u1, &g);
	p256_scalar_mul(&p2, &u2, &q);
	p256_pt_add(&sum, &p1, &p2);
	if (p256_pt_to_affine(rx, ry, &sum) != 0)
		return -1;

	p256_from_be(&rx_fe, rx);
	p256_reduce_n_once(&rx_fe);
	uint64_t diff = 0;

	for (int i = 0; i < 4; i++)
		diff |= rx_fe.v[i] ^ r.v[i];
	return diff == 0ULL ? 0 : -1;
}

#endif /* __GL2_FTPM_P256_H__ */
