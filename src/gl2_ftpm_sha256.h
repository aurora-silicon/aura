/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
#ifndef __GL2_FTPM_SHA256_H__
#define __GL2_FTPM_SHA256_H__

#include <stddef.h>
#include <stdint.h>

#ifndef GL2_VCAVE
#if defined(GL2_PTMON_BLOB) && defined(__aarch64__) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
#ifdef __clang__
#define GL2_VCAVE(n) __attribute__((noinline, section(".text.vcave" #n)))
#else
#define GL2_VCAVE(n) __attribute__((noinline, noclone, section(".text.vcave" #n)))
#endif
#else
#define GL2_VCAVE(n) __attribute__((noinline))
#endif
#endif

#ifndef GL2_CLANG_SINGLE
#define GL2_CLANG_SINGLE inline __attribute__((always_inline))
#endif

struct ftpm_sha256_ctx {
	uint32_t h[8];
	uint64_t total_len;
	uint8_t buf[64];
	uint32_t buf_len;
};

static inline uint32_t ftpm_ror32(uint32_t x, uint32_t n)
{
	return (x >> n) | (x << (32 - n));
}

static __attribute__((unused)) GL2_VCAVE(14) uint32_t ftpm_get_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
	       ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static __attribute__((unused)) GL2_VCAVE(13) void ftpm_put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static __attribute__((unused)) GL2_VCAVE(11) uint16_t ftpm_get_be16(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static __attribute__((unused)) GL2_VCAVE(10) void ftpm_put_be16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static const uint32_t ftpm_sha256_k[64] = {
	0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U,
	0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
	0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
	0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
	0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
	0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
	0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
	0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
	0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
	0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
	0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U,
	0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
	0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U,
	0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
	0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
	0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
};

#if defined(GL2_PTMON_BLOB) && defined(__aarch64__) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
struct gl2_simd_abort_save {
	uint8_t q[160] __attribute__((aligned(16)));
	uint64_t saved_cpacr;
	uint64_t active;
	uint64_t non_vhe_el2;
};

void gl2_hib_sha256_hw_blocks(uint32_t state[8], const uint8_t *data,
			      uint64_t blocks, const uint32_t k[64],
			      uint64_t advance_stride, void *simd_save);
void gl2_hib_sha256_simd_restore(void *simd_save);

static GL2_VCAVE(8) void
ftpm_zero_words(volatile uint64_t *p, size_t n)
{
	while (n--)
		*p++ = 0ULL;
}

static __attribute__((noinline)) void
ftpm_sha256_hw_blocks(uint32_t h[8], const void *data, uint64_t blocks, uint64_t stride)
{
	struct gl2_simd_abort_save *sv;
	uintptr_t sp_now;
	uint64_t cpacr, cur_el, hcr = 0ULL;
	bool non_vhe_el2;

	if (!blocks)
		return;
	asm volatile("mov %0, sp" : "=r"(sp_now));
	sv = (struct gl2_simd_abort_save *)(sp_now & ~(uintptr_t)0xFFFU);
	asm volatile("mrs %0, CurrentEL" : "=r"(cur_el));
	if (((cur_el >> 2) & 3ULL) == 2ULL)
		asm volatile("mrs %0, hcr_el2" : "=r"(hcr));
	non_vhe_el2 = (((cur_el >> 2) & 3ULL) == 2ULL) && !(hcr & (1ULL << 34));
	if (non_vhe_el2)
		asm volatile("mrs %0, cptr_el2" : "=r"(cpacr));
	else
		asm volatile("mrs %0, cpacr_el1" : "=r"(cpacr));
	sv->saved_cpacr = cpacr;
	sv->non_vhe_el2 = non_vhe_el2 ? 1ULL : 0ULL;
	sv->active = 0ULL;
	if (non_vhe_el2) {
		if (cpacr & (1ULL << 10))
			asm volatile("msr cptr_el2, %0\n\tisb" :: "r"(cpacr & ~(1ULL << 10)) : "memory");
	} else if ((cpacr & (3ULL << 20)) != (3ULL << 20)) {
		asm volatile("msr cpacr_el1, %0\n\tisb" :: "r"(cpacr | (3ULL << 20)) : "memory");
	}
	gl2_hib_sha256_hw_blocks(h, (const uint8_t *)data, blocks, ftpm_sha256_k, stride, sv);
	ftpm_zero_words((volatile uint64_t *)sv->q, sizeof(sv->q) / sizeof(uint64_t));
	if (non_vhe_el2) {
		if (cpacr & (1ULL << 10))
			asm volatile("msr cptr_el2, %0\n\tisb" :: "r"(cpacr) : "memory");
	} else if ((cpacr & (3ULL << 20)) != (3ULL << 20)) {
		asm volatile("msr cpacr_el1, %0\n\tisb" :: "r"(cpacr) : "memory");
	}
}

static __attribute__((noinline)) void
gl2_ftpm_simd_abort_restore(void)
{
	uintptr_t sp_now;
	struct gl2_simd_abort_save *sv;

	asm volatile("mov %0, sp" : "=r"(sp_now));
	sv = (struct gl2_simd_abort_save *)(sp_now & ~(uintptr_t)0xFFFU);
	if (!sv->active)
		return;
	uint64_t saved = sv->saved_cpacr;
	bool non_vhe = sv->non_vhe_el2 != 0ULL;

	if (non_vhe)
		asm volatile("msr cptr_el2, %0\n\tisb" :: "r"(saved & ~(1ULL << 10)) : "memory");
	else
		asm volatile("msr cpacr_el1, %0\n\tisb" :: "r"(saved | (3ULL << 20)) : "memory");
	gl2_hib_sha256_simd_restore(sv);
	ftpm_zero_words((volatile uint64_t *)sv, sizeof(*sv) / sizeof(uint64_t));
	if (non_vhe)
		asm volatile("msr cptr_el2, %0\n\tisb" :: "r"(saved) : "memory");
	else
		asm volatile("msr cpacr_el1, %0\n\tisb" :: "r"(saved) : "memory");
}

static inline void ftpm_sha256_compress(uint32_t h[8], const uint8_t block[64])
{
	ftpm_sha256_hw_blocks(h, block, 1ULL, 64ULL);
}
#else
static inline void gl2_ftpm_simd_abort_restore(void) {}
static __attribute__((noinline)) void
ftpm_sha256_compress(uint32_t h[8], const uint8_t block[64])
{
	uint32_t w[64];
	int i;

	for (i = 0; i < 16; i++)
		w[i] = ftpm_get_be32(block + 4 * i);
	for (i = 16; i < 64; i++) {
		uint32_t s0 = ftpm_ror32(w[i - 15], 7) ^ ftpm_ror32(w[i - 15], 18) ^
			      (w[i - 15] >> 3);
		uint32_t s1 = ftpm_ror32(w[i - 2], 17) ^ ftpm_ror32(w[i - 2], 19) ^
			      (w[i - 2] >> 10);
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}

	uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
	uint32_t e = h[4], f = h[5], g = h[6], m = h[7];

	for (i = 0; i < 64; i++) {
		uint32_t s1 = ftpm_ror32(e, 6) ^ ftpm_ror32(e, 11) ^ ftpm_ror32(e, 25);
		uint32_t ch = (e & f) ^ (~e & g);
		uint32_t t1 = m + s1 + ch + ftpm_sha256_k[i] + w[i];
		uint32_t s0 = ftpm_ror32(a, 2) ^ ftpm_ror32(a, 13) ^ ftpm_ror32(a, 22);
		uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
		uint32_t t2 = s0 + maj;

		m = g;
		g = f;
		f = e;
		e = d + t1;
		d = c;
		c = b;
		b = a;
		a = t1 + t2;
	}

	h[0] += a;
	h[1] += b;
	h[2] += c;
	h[3] += d;
	h[4] += e;
	h[5] += f;
	h[6] += g;
	h[7] += m;
	/* The schedule can hold a complete HMAC key block. */
	for (i = 0; i < 64; i++)
		((volatile uint32_t *)w)[i] = 0;
}
#endif

static __attribute__((noinline, unused)) void ftpm_sha256_init(struct ftpm_sha256_ctx *ctx)
{
	static const uint32_t iv[8] = {
		0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
		0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
	};

	for (int i = 0; i < 8; i++)
		ctx->h[i] = iv[i];
	ctx->total_len = 0;
	ctx->buf_len = 0;
}

static __attribute__((noinline, unused)) void
ftpm_sha256_update(struct ftpm_sha256_ctx *ctx, const void *data, size_t len)
{
	const uint8_t *p = (const uint8_t *)data;

	ctx->total_len += len;
#if defined(GL2_PTMON_BLOB) && defined(__aarch64__) && !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
	if (ctx->buf_len && ctx->buf_len + len >= 64U) {
		while (ctx->buf_len < 64U) {
			ctx->buf[ctx->buf_len++] = *p++;
			len--;
		}
		ftpm_sha256_hw_blocks(ctx->h, ctx->buf, 1ULL, 64ULL);
		ctx->buf_len = 0;
	}
	if (!ctx->buf_len && len >= 64U) {
		uint64_t blocks = (uint64_t)(len >> 6);

		ftpm_sha256_hw_blocks(ctx->h, p, blocks, 64ULL);
		p += blocks << 6;
		len &= 63U;
	}
	while (len--)
		ctx->buf[ctx->buf_len++] = *p++;
#else
	while (len) {
		if (!ctx->buf_len && len >= 64) {
			ftpm_sha256_compress(ctx->h, p);
			p += 64;
			len -= 64;
		} else {
			ctx->buf[ctx->buf_len++] = *p++;
			len--;
			if (ctx->buf_len == 64) {
				ftpm_sha256_compress(ctx->h, ctx->buf);
				ctx->buf_len = 0;
			}
		}
	}
#endif
}

static __attribute__((noinline, unused)) void
ftpm_sha256_final(struct ftpm_sha256_ctx *ctx, uint8_t out[32])
{
	uint64_t bits = ctx->total_len * 8ULL;
	uint32_t i;

	ctx->buf[ctx->buf_len++] = 0x80;
	if (ctx->buf_len > 56) {
		while (ctx->buf_len < 64)
			ctx->buf[ctx->buf_len++] = 0;
		ftpm_sha256_compress(ctx->h, ctx->buf);
		ctx->buf_len = 0;
	}
	while (ctx->buf_len < 56)
		ctx->buf[ctx->buf_len++] = 0;

	for (i = 0; i < 8; i++)
		ctx->buf[56 + i] = (uint8_t)(bits >> (56 - 8 * i));
	ftpm_sha256_compress(ctx->h, ctx->buf);

	for (i = 0; i < 8; i++)
		ftpm_put_be32(out + 4 * i, ctx->h[i]);
}

#ifdef GL2_FTPM_USE_AURA_SHA256
#include <string.h>

void aura_sha256(const void *data, size_t size, uint8_t digest[32]);
void panic(const char *fmt, ...) __attribute__((noreturn));

static __attribute__((unused)) void
ftpm_sha256_once(const void *data, size_t len, uint8_t out[32])
{
	aura_sha256(data, len, out);
}

static __attribute__((noinline)) void
ftpm_hmac_sha256_var(const uint8_t *key, size_t key_len,
		     const void *msg, size_t msg_len,
		     uint8_t out[32])
{
	static uint8_t hmac_in[64 + 1280];
	uint8_t outer[96];

	if (msg_len > sizeof(hmac_in) - 64)
		panic("GL2-fTPM: HMAC len\n");
	memset(hmac_in, 0, 64);
	if (key_len > 64)
		aura_sha256(key, key_len, hmac_in);
	else
		memcpy(hmac_in, key, key_len);
	for (size_t i = 0; i < 64; i++) {
		outer[i] = (uint8_t)(hmac_in[i] ^ 0x5cU);
		hmac_in[i] ^= 0x36U;
	}
	memcpy(hmac_in + 64, msg, msg_len);
	aura_sha256(hmac_in, 64 + msg_len, outer + 64);
	aura_sha256(outer, sizeof(outer), out);
	for (size_t i = 0; i < 64 + msg_len; i++)
		((volatile uint8_t *)hmac_in)[i] = 0;
	for (size_t i = 0; i < sizeof(outer); i++)
		((volatile uint8_t *)outer)[i] = 0;
}
#else
static GL2_VCAVE(17) __attribute__((unused)) void
ftpm_sha256_once(const void *data, size_t len, uint8_t out[32])
{
	struct ftpm_sha256_ctx ctx;

	ftpm_sha256_init(&ctx);
	ftpm_sha256_update(&ctx, data, len);
	ftpm_sha256_final(&ctx, out);
}

static __attribute__((noinline)) void
ftpm_hmac_sha256_var(const uint8_t *key, size_t key_len,
		     const void *msg, size_t msg_len,
		     uint8_t out[32])
{
	struct {
		struct ftpm_sha256_ctx ctx;
		uint8_t pad[64];
		uint8_t inner[32];
	} w;
	size_t i;

	for (i = 0; i < 64; i++)
		w.pad[i] = 0;
	if (key_len > 64) {
		ftpm_sha256_once(key, key_len, w.pad);
	} else {
		for (i = 0; i < key_len; i++)
			w.pad[i] = key[i];
	}

	for (i = 0; i < 64; i++)
		w.pad[i] ^= 0x36;
	ftpm_sha256_init(&w.ctx);
	ftpm_sha256_update(&w.ctx, w.pad, 64);
	ftpm_sha256_update(&w.ctx, msg, msg_len);
	ftpm_sha256_final(&w.ctx, w.inner);

	/* 0x36 ^ 0x5c == 0x6a flips ipad into opad in place. */
	for (i = 0; i < 64; i++)
		w.pad[i] ^= 0x6a;
	ftpm_sha256_init(&w.ctx);
	ftpm_sha256_update(&w.ctx, w.pad, 64);
	ftpm_sha256_update(&w.ctx, w.inner, 32);
	ftpm_sha256_final(&w.ctx, out);

	for (i = 0; i < sizeof(w); i++)
		((volatile uint8_t *)&w)[i] = 0;
}
#endif

static inline void ftpm_hmac_sha256(const uint8_t key[32], const void *msg, size_t msg_len,
				    uint8_t out[32])
{
	ftpm_hmac_sha256_var(key, 32, msg, msg_len, out);
}

#endif /* __GL2_FTPM_SHA256_H__ */
