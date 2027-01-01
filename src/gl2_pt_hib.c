/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * GL2-mediated authenticated S4 hibernation engine.
 *
 * All cryptographic verification, PBE/range sorting and overlap checks, and
 * snapshot integrity validation execute strictly read-only BEFORE a single
 * byte of the resuming kernel's memory is modified.
 */

#include "gl2_pt_core.h"
#include "gl2_pt_dma.h"
#ifdef GL2_PT_HOST
#include <stdlib.h>
#endif
#if defined(GL2_PT_HOST) && !defined(GL2_PTMON_BLOB)
#include "gl2_ftpm_sha256.h"

_Static_assert(sizeof(struct ftpm_sha256_ctx) == sizeof(struct gl2_pt_hib_sha_state) &&
	       offsetof(struct ftpm_sha256_ctx, h) == offsetof(struct gl2_pt_hib_sha_state, state) &&
	       offsetof(struct ftpm_sha256_ctx, total_len) == offsetof(struct gl2_pt_hib_sha_state, count) &&
	       offsetof(struct ftpm_sha256_ctx, buf) == offsetof(struct gl2_pt_hib_sha_state, buf) &&
	       offsetof(struct ftpm_sha256_ctx, buf_len) == offsetof(struct gl2_pt_hib_sha_state, buf_len),
	       "gl2_pt_hib_sha_state must match ftpm_sha256_ctx");

void gl2_hib_sha256_init(struct gl2_pt_hib_sha_state *ctx)
{
	ftpm_sha256_init((struct ftpm_sha256_ctx *)ctx);
}

void gl2_hib_sha256_update(struct gl2_pt_hib_sha_state *ctx, const void *data, size_t len)
{
	ftpm_sha256_update((struct ftpm_sha256_ctx *)ctx, data, len);
}

void gl2_hib_sha256_final(struct gl2_pt_hib_sha_state *ctx, uint8_t out[32])
{
	ftpm_sha256_final((struct ftpm_sha256_ctx *)ctx, out);
}

void gl2_hib_hmac_sha256(const uint8_t key[32], const void *data, size_t len, uint8_t out[32])
{
	ftpm_hmac_sha256(key, data, len, out);
}
#endif

#define GL2_PT_HIB_FT_MON_SENTINEL	0xFFFFFFFFFFFFFFFFULL
#define GL2_PT_HIB_DMA_MAGIC		0x474c3244U /* "GL2D" */
#define GL2_PT_HIB_DMA_VERSION		3U
#define GL2_PT_HIB_DMA_LAYOUT_COOKIE	((uint32_t)((sizeof(struct gl2_pt_dma_state) << 12) ^ \
						    sizeof(struct gl2_pt_hib_host_snap) ^ 0xA55AU))
#define GL2_PT_HIB_PBES_PER_PAGE	(GL2_PT_PAGE_SIZE / sizeof(struct gl2_pt_hib_pbe))
#define GL2_PT_HIB_RANGES_PER_PAGE	(GL2_PT_PAGE_SIZE / sizeof(struct gl2_pt_hib_range))
#define GL2_PT_HIB_FT_LOCK_MASK		(GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK)

#ifdef __clang__
#define HIB_NOUNROLL _Pragma("clang loop unroll(disable)")
#else
#define HIB_NOUNROLL
#endif

#ifdef GL2_PTMON_UNITY
static GL2_VCAVE(0) __attribute__((noreturn)) void hib_fatal_halt(void)
#else
static __attribute__((noreturn, noinline)) void hib_fatal_halt(void)
#endif
{
#ifdef GL2_PT_HOST
	abort();
#else
	for (;;)
		asm volatile("wfi" ::: "memory");
#endif
}

struct gl2_pt_hib_rle_entry {
	uint64_t val;
	uint64_t count;
};

struct gl2_pt_hib_mmio_snap {
	uint64_t pa_base;
	uint64_t stream_select;
	uint64_t remap_targets;
	uint16_t state;
	uint16_t flags;
	uint16_t tlbi_pending;
	uint16_t version;
	uint8_t reason;
	uint8_t kind;
	uint16_t pad;
	uint32_t size;
};

struct gl2_pt_hib_nvmmu_hdr {
	uint64_t mmio_pa;
	uint64_t tcb_pa[2];
	uint8_t active;
	uint8_t num_tcbs;
	uint8_t pad[6];
};

struct gl2_pt_hib_host_snap {
	uint64_t host_vbar_el1;
	uint64_t panic_entry_va;
	uint64_t panic_arg;
	uint64_t guest_vbar_el1[GL2_PT_MAX_GUEST_VBAR_SLOTS];
	uint64_t cpu0_user_root_pa;
	uint8_t cpu0_user_granule;
	uint8_t cpu0_pinned_granule;
	uint8_t cpu0_user_root_level;
	uint8_t cpu0_user_t0sz;
	uint32_t pad;
	uint8_t os_uuid[16];
};

struct hib_span {
	uint16_t off;
	uint16_t len;
};

static const struct hib_span hib_uat_spans[] = {
	{
		offsetof(struct gl2_pt_dma_uat_state, ttbat_pa),
		offsetof(struct gl2_pt_dma_uat_state, inv_base) -
			offsetof(struct gl2_pt_dma_uat_state, ttbat_pa),
	},
	{
		offsetof(struct gl2_pt_dma_uat_state, tlbi_pin_count),
		sizeof(uint32_t),
	},
	{
		offsetof(struct gl2_pt_dma_uat_state, res_count),
		offsetof(struct gl2_pt_dma_uat_state, scan_fail) -
			offsetof(struct gl2_pt_dma_uat_state, res_count),
	},
};

#ifdef GL2_PTMON_UNITY
#define hib_memcpy ftpm_memcpy
#define hib_memset ftpm_memset
#define hib_ct_eq  ftpm_ct_eq
#define hib_memeq(a, b, n)    ftpm_ct_eq((const uint8_t *)(a), (const uint8_t *)(b), (n))
#define hib_page_is_zero(a)   ftpm_is_all_zero((const uint8_t *)(a), GL2_PT_PAGE_SIZE)
#define hib_sha_init(c)       ftpm_sha256_init((struct ftpm_sha256_ctx *)(c))
#define hib_sha_update(c,d,l) ftpm_sha256_update((struct ftpm_sha256_ctx *)(c), (d), (l))
#define hib_sha_final(c,o)    ftpm_sha256_final((struct ftpm_sha256_ctx *)(c), (o))
#define hib_hmac(k,d,l,o)     ftpm_hmac_sha256((k), (d), (l), (o))
#else
#define hib_sha_init(c)       gl2_hib_sha256_init(c)
#define hib_sha_update(c,d,l) gl2_hib_sha256_update((c), (d), (l))
#define hib_sha_final(c,o)    gl2_hib_sha256_final((c), (o))
#define hib_hmac(k,d,l,o)     gl2_hib_hmac_sha256((k), (d), (l), (o))
static void hib_memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (n >= 8U && (((uintptr_t)d | (uintptr_t)s) & 7U) == 0U) {
		*(uint64_t *)d = *(const uint64_t *)s;
		d += 8U;
		s += 8U;
		n -= 8U;
	}
	while (n--)
		*d++ = *s++;
}

static void hib_memset(void *dst, uint8_t v, size_t n)
{
	uint8_t *d = (uint8_t *)dst;

	while (n--)
		*d++ = v;
}

static bool hib_ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
	uint8_t diff = 0;

	for (size_t i = 0; i < n; i++)
		diff |= (uint8_t)(a[i] ^ b[i]);
	return diff == 0;
}
#endif

static inline void *hib_pa_to_va(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (void *)(pt->phys_map_va_base + (pa - pt->boot.ram_base));
}

static inline uint64_t *hib_frames(const struct gl2_pt_state *pt)
{
	return (uint64_t *)pt->frame_table_va;
}

static inline bool hib_pa_in_ram(const struct gl2_pt_state *pt, uint64_t pa)
{
	return (pa & GL2_PT_PAGE_MASK) == 0ULL &&
#ifdef GL2_PTMON_UNITY
	       gl2_pt_pa_in_ram(pt, pa);
#else
	       pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
#endif
}

static inline bool hib_fr_is_hw_frozen(uint64_t fr)
{
	return gl2_fr_is_frozen(fr) && gl2_fr_type(fr) != GL2_PT_FRAME_PT;
}

static __attribute__((noinline)) bool hib_fr_is_boot_fixed(uint64_t fr)
{
	uint32_t t = gl2_fr_type(fr);

	return t == GL2_PT_FRAME_MONITOR || hib_fr_is_hw_frozen(fr) ||
	       (t == GL2_PT_FRAME_GPU_UAT_PT && gl2_fr_is_uat_reserved(fr));
}

static __attribute__((noinline)) bool
hib_pa_allowed(const struct gl2_pt_state *pt, uint64_t pa, bool reject_hw_frozen)
{
	if (!hib_pa_in_ram(pt, pa))
		return false;
	uint64_t fr = hib_frames(pt)[(pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT];

	return reject_hw_frozen ? !hib_fr_is_boot_fixed(fr) :
				  (gl2_fr_type(fr) != GL2_PT_FRAME_MONITOR);
}
#define hib_pa_non_monitor(pt, pa)           hib_pa_allowed((pt), (pa), false)
#define hib_pa_non_mon_or_hw_frozen(pt, pa)  hib_pa_allowed((pt), (pa), true)

#ifdef GL2_PTMON_UNITY
static inline bool hib_range_in_ram(const struct gl2_pt_state *pt, uint64_t pa, size_t len)
{
	return len != 0U &&
	       gl2_pt_copy_non_mon_ram(pt, pa, len, NULL, GL2_PT_ERR_ACCES) == GL2_PT_OK;
}
#else
static __attribute__((noinline)) bool hib_range_in_ram(const struct gl2_pt_state *pt, uint64_t pa, size_t len)
{
	if (len == 0U || pa < pt->boot.ram_base)
		return false;
	uint64_t off = pa - pt->boot.ram_base;

	if (off >= pt->boot.ram_size || len > pt->boot.ram_size - off)
		return false;
	uint64_t p0 = off >> GL2_PT_PAGE_SHIFT;
	uint64_t p1 = (off + len - 1ULL) >> GL2_PT_PAGE_SHIFT;
	const uint64_t *fr = hib_frames(pt);

	for (uint64_t p = p0; p <= p1; p++) {
		if (gl2_fr_type(fr[p]) == GL2_PT_FRAME_MONITOR)
			return false;
	}
	return true;
}
#endif

static __attribute__((noinline)) int hib_load_pa_list(const struct gl2_pt_state *pt, uint64_t src_pa,
			    uint64_t *dst, uint32_t count)
{
	if (count == 0U)
		return GL2_PT_OK;
	if (!hib_range_in_ram(pt, src_pa, (size_t)count * sizeof(uint64_t)))
		return GL2_PT_ERR_INVAL;
	hib_memcpy(dst, hib_pa_to_va(pt, src_pa), (size_t)count * sizeof(uint64_t));
	for (uint32_t i = 0; i < count; i++) {
		if (!hib_pa_non_monitor(pt, dst[i]))
			return GL2_PT_ERR_ACCES;
	}
	return GL2_PT_OK;
}

static __attribute__((noinline)) const void *hib_pair_at(const struct gl2_pt_state *pt,
							 const uint64_t *pages,
							 uint32_t idx)
{
	return (const uint64_t *)hib_pa_to_va(pt, pages[idx >> 10]) +
	       ((size_t)(idx & 1023U) << 1);
}

#define hib_pbe_at(pt, pbe_pages, idx) \
	((const struct gl2_pt_hib_pbe *)hib_pair_at((pt), (pbe_pages), (idx)))
#define hib_range_at(pt, range_pages, idx) \
	((const struct gl2_pt_hib_range *)hib_pair_at((pt), (range_pages), (idx)))

static __attribute__((noinline)) uint64_t hib_bsearch(const struct gl2_pt_state *pt,
						      const uint64_t *pages,
						      uint32_t count,
						      uint64_t pa,
						      bool is_range)
{
	uint32_t lo = 0U, hi = count;

	while (lo < hi) {
		uint32_t mid = lo + ((hi - lo) >> 1);
		const uint64_t *pair = (const uint64_t *)hib_pair_at(pt, pages, mid);
		uint64_t start = pair[0];
		uint64_t end = is_range ? (start + (pair[1] << GL2_PT_PAGE_SHIFT)) : (start + 1ULL);

		if (pa < start)
			hi = mid;
		else if (pa >= end)
			lo = mid + 1U;
		else
			return is_range ? 1ULL : pair[1];
	}
	return is_range ? 0ULL : pa;
}

#define hib_pa_in_ranges(pt, range_pages, range_count, pa) \
	(hib_bsearch((pt), (range_pages), (range_count), (pa), true) != 0ULL)
#define hib_resolve_pbe_pa(pt, pbe_pages, pbe_count, pa) \
	hib_bsearch((pt), (pbe_pages), (pbe_count), (pa), false)

struct hib_snap_stream {
	const struct gl2_pt_state *pt;
	const uint64_t *pages;
	const uint64_t *pbe_pages;
	struct gl2_pt_hib_sha_state *sha;
	uint64_t pos;
	uint64_t limit;
	uint32_t pbe_count;
	int err;
	uint8_t is_write;
	uint8_t use_pbe;
};

static __attribute__((noinline)) int hib_snap_io(struct hib_snap_stream *s, void *buf, size_t len)
{
	if (s->err)
		return s->err;
	if (len > s->limit - s->pos) {
		s->err = s->is_write ? GL2_PT_ERR_OVERFLOW : GL2_PT_ERR_INVAL;
		return s->err;
	}
	if (!buf) {
		s->pos += len;
		return GL2_PT_OK;
	}
	if (s->is_write && s->sha)
		hib_sha_update(s->sha, buf, len);
	uint8_t *p = (uint8_t *)buf;

	while (len > 0U) {
		uint32_t pg = (uint32_t)(s->pos >> GL2_PT_PAGE_SHIFT);
		uint32_t off = (uint32_t)(s->pos & GL2_PT_PAGE_MASK);
		size_t chunk = GL2_PT_PAGE_SIZE - off;

		if (chunk > len)
			chunk = len;
		uint64_t pa = s->pages[pg];

		if (s->use_pbe)
			pa = hib_resolve_pbe_pa(s->pt, s->pbe_pages, s->pbe_count, pa);
		uint8_t *mem = (uint8_t *)hib_pa_to_va(s->pt, pa) + off;

		if (s->is_write)
			hib_memcpy(mem, p, chunk);
		else
			hib_memcpy(p, mem, chunk);
		p += chunk;
		s->pos += chunk;
		len -= chunk;
	}
	return GL2_PT_OK;
}

static __attribute__((noinline)) bool
hib_uat_check_unpin_pfn(struct hib_snap_stream *s, struct gl2_pt_state *pt,
			uint64_t pfn, bool is_aux, bool apply, bool fail_oob)
{
	if (pfn >= pt->boot.frame_count) {
		if (fail_oob)
			s->err = GL2_PT_ERR_ACCES;
		return !fail_oob;
	}
	if (apply) {
		uint64_t *fr = hib_frames(pt);
		uint64_t cur = fr[pfn];

		if (!hib_fr_is_boot_fixed(cur)) {
			if (is_aux) {
				if (gl2_fr_type(cur) == GL2_PT_FRAME_GPU_UAT_PT &&
				    gl2_fr_aux_cnt(cur) > 0U)
					fr[pfn] = cur - (1ULL << GL2_FR_AUX_SHIFT);
			} else if (gl2_fr_ref_cnt(cur) > 0ULL) {
				fr[pfn] = gl2_fr_with_ref_cnt(cur,
							      gl2_fr_ref_cnt(cur) - 1ULL);
			}
		}
	}
	return true;
}

static __attribute__((noinline)) int
hib_uat_io(struct hib_snap_stream *s, struct gl2_pt_state *pt, bool apply)
{
	struct gl2_pt_dma_uat_state *u = &pt->dma.uat;

	if (s->is_write) {
		HIB_NOUNROLL
		for (uint32_t i = 0; i < (uint32_t)(sizeof(hib_uat_spans) / sizeof(hib_uat_spans[0])); i++)
			(void)hib_snap_io(s, (uint8_t *)u + hib_uat_spans[i].off,
					  hib_uat_spans[i].len);
		return s->err;
	}

	const uint64_t *ref0 = (const uint64_t *)&u->ttbat_pa;
	uint64_t diff0 = 0ULL;
	uint32_t snap_tlbi_cnt = 0U;
	uint8_t hdr2[offsetof(struct gl2_pt_dma_uat_state, mon_slots) -
		     offsetof(struct gl2_pt_dma_uat_state, res_count)];

	HIB_NOUNROLL
	for (uint32_t i = 0U; i < (uint32_t)((offsetof(struct gl2_pt_dma_uat_state, inv_base) -
					      offsetof(struct gl2_pt_dma_uat_state, ttbat_pa)) / 8U); i++) {
		uint64_t w = 0ULL;

		if (hib_snap_io(s, &w, sizeof(w)) != GL2_PT_OK)
			return s->err;
		diff0 |= w ^ ref0[i];
	}
	if (hib_snap_io(s, &snap_tlbi_cnt, sizeof(snap_tlbi_cnt)) != GL2_PT_OK ||
	    hib_snap_io(s, hdr2, sizeof(hdr2)) != GL2_PT_OK)
		return s->err;

	uint16_t snap_mon_cnt = (uint16_t)hdr2[6] | ((uint16_t)hdr2[7] << 8);

	if (snap_tlbi_cnt > GL2_PT_UAT_MAX_TLBI_PINS ||
	    snap_mon_cnt > GL2_PT_UAT_MAX_OWNED_SLOTS)
		return (s->err = GL2_PT_ERR_INVAL);
	if (hdr2[1] != u->adopted || hdr2[4] != u->unmediated ||
	    (hdr2[1] && (hdr2[0] != u->res_count || diff0 != 0ULL)))
		return (s->err = GL2_PT_ERR_ACCES);

	HIB_NOUNROLL
	for (uint32_t i = 0U; i < GL2_PT_UAT_MAX_OWNED_SLOTS + GL2_PT_UAT_MAX_CTX * 2U; i++) {
		uint64_t w = 0ULL;

		if (hib_snap_io(s, &w, sizeof(w)) != GL2_PT_OK)
			return s->err;
		if (i < GL2_PT_UAT_MAX_OWNED_SLOTS) {
			if (apply && i < snap_mon_cnt)
				(void)hib_uat_check_unpin_pfn(
					s, pt, w & 0xFFFFFFFFULL, false, true, false);
		} else if ((w & GL2_UAT_TTB_PIN_VALID) &&
			   !hib_uat_check_unpin_pfn(s, pt, w & GL2_UAT_TTB_PIN_PFN_MASK,
						    true, apply, true)) {
			return s->err;
		}
	}

	HIB_NOUNROLL
	for (uint32_t i = 0U; i < GL2_PT_UAT_MAX_TLBI_PINS; i++) {
		uint32_t tpin = 0U;

		if (hib_snap_io(s, &tpin, sizeof(tpin)) != GL2_PT_OK)
			return s->err;
		if (i < snap_tlbi_cnt &&
		    !hib_uat_check_unpin_pfn(s, pt,
					     (uint64_t)(tpin & GL2_UAT_TLBI_PIN_PFN_MASK),
					     (tpin & GL2_UAT_TLBI_PIN_AUX) != 0U,
					     apply, true))
			return s->err;
	}

	if (apply && hdr2[1]) {
		u->active = hdr2[2];
		u->clean_poc = hdr2[3];
	}
	return GL2_PT_OK;
}

static __attribute__((noinline)) void hib_sha_stream(struct gl2_pt_hib_sha_state *sha,
						     const void *data, size_t len,
						     uint64_t stride)
{
	const uint8_t *p = (const uint8_t *)data;

#ifdef GL2_HIB_USE_HW_ASM
	if (len >= 64U) {
		if (sha->buf_len) {
			size_t fill = 64U - sha->buf_len;

			hib_sha_update(sha, p, fill);
			if (stride)
				p += fill;
			len -= fill;
		}
		uint64_t blocks = (uint64_t)(len >> 6);

		if (blocks) {
			sha->count += blocks << 6;
#ifdef GL2_PTMON_UNITY
			ftpm_sha256_hw_blocks(sha->state, p, blocks, stride);
#elif defined(GL2_HIB_HOST_HW_SHA256)
			{
				uint8_t sv[176] __attribute__((aligned(16)));

				gl2_hib_sha256_hw_blocks(sha->state, p, blocks,
							 ftpm_sha256_k, stride, sv);
			}
#else
			gl2_hib_sha256_blocks(sha->state, p, blocks, stride);
#endif
			if (stride)
				p += blocks << 6;
			len &= 63U;
		}
		if (len)
			hib_sha_update(sha, p, len);
		return;
	}
#endif
	if (stride) {
		hib_sha_update(sha, p, len);
	} else {
		while (len > 0U) {
			size_t chunk = len > 64U ? 64U : len;

			hib_sha_update(sha, p, chunk);
			len -= chunk;
		}
	}
}

static __attribute__((noinline)) void
hib_header_hmac(const uint8_t hib_key[32], const uint8_t os_uuid[16],
		const struct gl2_pt_hib_header *hdr, uint8_t out[32])
{
	uint8_t subkey[32];

	hib_hmac(hib_key, os_uuid, 16U, subkey);
	hib_hmac(subkey, hdr, offsetof(struct gl2_pt_hib_header, tag), out);
#ifdef GL2_PTMON_UNITY
	ftpm_zero(subkey, sizeof(subkey));
#else
	for (size_t i = 0; i < sizeof(subkey); i++)
		((volatile uint8_t *)subkey)[i] = 0U;
#endif
}

static bool hib_sha_verify(struct gl2_pt_hib_sha_state *sha, const uint8_t expect[32])
{
	uint8_t got[32];

	hib_sha_final(sha, got);
	return hib_ct_eq(got, expect, 32U);
}

static __attribute__((noinline)) void hib_sha_page(struct gl2_pt_hib_sha_state *sha,
						   const struct gl2_pt_state *pt,
						   uint64_t orig_pa, uint64_t data_pa)
{
	hib_sha_update(sha, &orig_pa, sizeof(orig_pa));
	if (data_pa == 0ULL) {
		uint64_t z[8] = { 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL };

		hib_sha_stream(sha, z, GL2_PT_PAGE_SIZE, 0ULL);
	} else {
		hib_sha_stream(sha, hib_pa_to_va(pt, data_pa), GL2_PT_PAGE_SIZE, 64ULL);
	}
}

static GL2_VCAVE(12) bool hib_frame_is_tracked_ram(uint64_t fr)
{
	return gl2_fr_type(fr) != GL2_PT_FRAME_ORDINARY && !hib_fr_is_boot_fixed(fr);
}

#ifndef GL2_PTMON_UNITY
static __attribute__((noinline)) bool hib_memeq(const void *a, const void *b, size_t n)
{
	const uint64_t *pa = (const uint64_t *)a;
	const uint64_t *pb = (const uint64_t *)b;
	uint64_t diff = 0ULL;

	for (size_t i = 0; i < (n >> 3); i++)
		diff |= pa[i] ^ pb[i];
	return diff == 0ULL;
}

static __attribute__((noinline)) bool hib_page_is_zero(const void *a)
{
	const uint64_t *pa = (const uint64_t *)a;
	uint64_t acc = 0ULL;

	for (size_t i = 0; i < (GL2_PT_PAGE_SIZE >> 3); i++)
		acc |= pa[i];
	return acc == 0ULL;
}
#endif

static __attribute__((noinline)) int hib_adj_snap_pages(struct gl2_pt_state *pt,
							const uint64_t *pages,
							uint32_t count,
							bool pin)
{
	uint64_t *frames = hib_frames(pt);

	for (uint32_t i = 0; i < count; i++) {
		uint64_t pa = pages[i];

		if (!hib_pa_in_ram(pt, pa)) {
			if (pin) {
				(void)hib_adj_snap_pages(pt, pages, i, false);
				return GL2_PT_ERR_ACCES;
			}
			continue;
		}
		uint64_t pfn = (pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;

		for (;;) {
			uint64_t cur = __atomic_load_n(&frames[pfn], __ATOMIC_ACQUIRE);

			if (cur & GL2_PT_HIB_FT_LOCK_MASK)
				continue;
			if (gl2_fr_type(cur) != GL2_PT_FRAME_ORDINARY || hib_fr_is_hw_frozen(cur)) {
				if (pin) {
					(void)hib_adj_snap_pages(pt, pages, i, false);
					return GL2_PT_ERR_ACCES;
				}
				break;
			}
			uint64_t ref = gl2_fr_ref_cnt(cur);

			if (pin) {
				if (ref >= GL2_FR_WIDE_REF_MAX) {
					(void)hib_adj_snap_pages(pt, pages, i, false);
					return GL2_PT_ERR_OVERFLOW;
				}
			} else if (ref == 0ULL) {
				break;
			}
			uint64_t next = gl2_fr_with_ref_cnt(cur, pin ? (ref + 1ULL) : (ref - 1ULL));

			if (__atomic_compare_exchange_n(&frames[pfn], &cur, next, false,
							__ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
				break;
		}
	}
	return GL2_PT_OK;
}

#define hib_unpin_snap_pages(pt, pages, count) ((void)hib_adj_snap_pages((pt), (pages), (count), false))

GL2_UNITY_HELPER void gl2_pt_hib_abort(struct gl2_pt_state *pt)
{
	if (!pt || __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) == 0U)
		return;
	uint32_t np = pt->hib.snap_page_count;

	pt->hib.snap_page_count = 0U;
	pt->hib.fixmap_slot_active = 0U;
	__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
	if (np > 0U && np <= GL2_PT_HIB_MAX_SNAP_PAGES && pt->frame_table_va) {
#if !defined(GL2_PT_HOST) && !defined(GL2_FTPM_HOST_TEST)
		uint64_t cur_ttbr0 = 0ULL;

		asm volatile("mrs %0, ttbr0_el1" : "=r"(cur_ttbr0));
		if (((cur_ttbr0 ^ pt->mon_ttbr0) & 0x0000FFFFFFFFF000ULL) != 0ULL)
			return;
#endif
		hib_unpin_snap_pages(pt, pt->hib.u.s.snap_pages, np);
	}
}

GL2_UNITY_HELPER void gl2_pt_hib_on_mutation(struct gl2_pt_state *pt)
{
	if (!pt)
		return;
	uint32_t st = __atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE);

	if (st == 3U) {
		__atomic_store_n(&pt->hib.in_progress, 4U, __ATOMIC_RELEASE);
		return;
	}
	if (st == 1U)
		gl2_pt_hib_abort(pt);
}

static __attribute__((noinline)) bool hib_cpus_idle(const struct gl2_pt_state *pt,
						    bool need_penned)
{
	uint32_t pmask = __atomic_load_n(&pt->hib.parked_cpu_mask, __ATOMIC_ACQUIRE);

	if (need_penned) {
		uint32_t sec_mask = pt->setup_cpu_mask & ~1U;

		if ((pmask & sec_mask) != sec_mask)
			return false;
	} else if ((__atomic_load_n(&pt->armed_cpu_mask, __ATOMIC_ACQUIRE) & ~1U) != 0U) {
		return false;
	}
	HIB_NOUNROLL
	for (uint32_t c = 0; c < GL2_PT_MAX_CPUS; c++) {
		if (pt->cpus[c].in_guest_ctx || pt->cpus[c].active_s2_root_pa != 0ULL)
			return false;
		if (c > 0U) {
			uint8_t st = __atomic_load_n(&pt->cpus[c].cpu_state, __ATOMIC_ACQUIRE);

			if (__atomic_load_n(&pt->cpus[c].start_req_valid, __ATOMIC_ACQUIRE))
				return false;
			if (need_penned) {
				if (st != GL2_PT_CPU_NEVER_STARTED && !(pmask & (1U << c)))
					return false;
			} else if (st != GL2_PT_CPU_NEVER_STARTED &&
				   st != GL2_PT_CPU_PARKED_SLEEP) {
				return false;
			}
		}
	}
	return true;
}

#ifdef GL2_PTMON_UNITY
#define hib_clean_inval_poc(va, len) gl2_pt_clean_inval_poc((va), (len))
#else
static __attribute__((noinline)) void hib_clean_inval_poc(void *va, size_t len)
{
#ifdef GL2_PT_HOST
	(void)va;
	(void)len;
#else
	uint64_t ctr;

	asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
	uint64_t line = 4ULL << ((ctr >> 16) & 0xFULL);
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)(line - 1ULL);
	uintptr_t end = (uintptr_t)va + len;

	while (p < end) {
		asm volatile("dc civac, %0" :: "r"(p) : "memory");
		p += line;
	}
#endif
}
#endif

#ifndef GL2_PTMON_UNITY
static inline bool hib_uuid_nonzero(const uint8_t u[16])
{
	uint8_t acc = 0U;

	for (size_t i = 0; i < 16U; i++)
		acc |= u[i];
	return acc != 0U;
}
#endif

static __attribute__((noinline)) int hib_check_ready(const struct gl2_pt_state *pt, uint32_t cpu_id,
						     uint64_t flags, uint64_t req_pa, size_t req_len)
{
#ifdef GL2_PTMON_UNITY
	(void)cpu_id;
#else
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || !pt->active ||
	    pt->mode != GL2_PT_MODE_FULL || !pt->frame_table_va ||
	    !hib_uuid_nonzero(pt->hib.os_uuid))
		return GL2_PT_ERR_OPNOTSUPP;
	if (cpu_id != 0U)
		return GL2_PT_ERR_INVAL;
#endif
	if (flags != 0ULL || (req_len && !hib_range_in_ram(pt, req_pa, req_len)))
		return GL2_PT_ERR_INVAL;
	return GL2_PT_OK;
}

static __attribute__((noinline)) uint64_t hib_ft_norm_snap(const uint64_t *snap_pages,
				 uint32_t npages, uint64_t pa, uint64_t raw)
{
	uint32_t t = gl2_fr_type(raw);

	if (hib_fr_is_boot_fixed(raw))
		return GL2_PT_HIB_FT_MON_SENTINEL;
	raw &= ~GL2_PT_HIB_FT_LOCK_MASK;
	if (t == GL2_PT_FRAME_ORDINARY && raw >= (1ULL << GL2_FR_REF_SHIFT)) {
		for (uint32_t k = 0; k < npages; k++) {
			if (snap_pages[k] == pa) {
				raw -= (1ULL << GL2_FR_REF_SHIFT);
				break;
			}
		}
	}
	return raw;
}

#ifndef GL2_CLANG_SINGLE
#define GL2_CLANG_SINGLE
#endif

GL2_CLANG_HELPER int64_t gl2_pt_hib_begin(struct gl2_pt_state *pt, uint32_t cpu_id,
			 uint64_t req_pa, uint64_t flags,
			 const void *ext_buf, uint32_t ext_len,
			 uint64_t *snap_bytes_out)
{
	int rc = hib_check_ready(pt, cpu_id, flags, req_pa, sizeof(struct gl2_pt_hib_begin_req));

	if (rc != GL2_PT_OK)
		return rc;

	gl2_pt_hib_adopt_lock(pt, cpu_id);
	if (!hib_cpus_idle(pt, false) ||
	    __atomic_load_n(&pt->dma.sep_sks_inflight, __ATOMIC_ACQUIRE) != 0U) {
		gl2_pt_hib_adopt_unlock(pt);
		return GL2_PT_ERR_BUSY;
	}

	gl2_pt_hib_abort(pt);
	__atomic_store_n(&pt->hib.in_progress, 3U, __ATOMIC_RELEASE);

	const struct gl2_pt_hib_begin_req *req =
		(const struct gl2_pt_hib_begin_req *)hib_pa_to_va(pt, req_pa);
	uint32_t npages = __atomic_load_n(&req->snap_page_count, __ATOMIC_RELAXED);

	if (npages == 0U || npages > GL2_PT_HIB_MAX_SNAP_PAGES) {
		rc = GL2_PT_ERR_INVAL;
		goto out_abort;
	}

	uint64_t *pages = pt->hib.u.s.snap_pages;

	rc = hib_load_pa_list(pt, req_pa + offsetof(struct gl2_pt_hib_begin_req, snap_pages),
			      pages, npages);
	if (rc != GL2_PT_OK)
		goto out_abort;
	HIB_NOUNROLL
	for (uint32_t i = 0; i < npages; i++) {
		HIB_NOUNROLL
		for (uint32_t j = 0; j < i; j++) {
			if (pages[j] == pages[i]) {
				rc = GL2_PT_ERR_INVAL;
				goto out_abort;
			}
		}
	}
	rc = hib_adj_snap_pages(pt, pages, npages, true);
	if (rc != GL2_PT_OK)
		goto out_abort;

	struct gl2_pt_hib_sha_state sha;
	struct hib_snap_stream s = {
		.pt = pt,
		.pages = pages,
		.sha = &sha,
		.limit = (uint64_t)npages << GL2_PT_PAGE_SHIFT,
		.is_write = 1U,
	};

	hib_sha_init(&sha);

	const uint64_t *fr = hib_frames(pt);
	uint64_t nframes = pt->boot.frame_count;
	uint64_t runs = 0ULL;
	uint64_t tracked_expect = 0ULL;
	uint64_t i = 0ULL;

	uint64_t base_pa = pt->boot.ram_base;

	while (i < nframes && !s.err) {
		uint64_t val = hib_ft_norm_snap(pages, npages,
						base_pa + (i << GL2_PT_PAGE_SHIFT), fr[i]);
		uint64_t run = 1ULL;

		while (i + run < nframes &&
		       hib_ft_norm_snap(pages, npages,
					base_pa + ((i + run) << GL2_PT_PAGE_SHIFT),
					fr[i + run]) == val)
			run++;

		if (val != GL2_PT_HIB_FT_MON_SENTINEL && hib_frame_is_tracked_ram(val))
			tracked_expect += run;

		struct gl2_pt_hib_rle_entry ent = { val, run };

		(void)hib_snap_io(&s, &ent, sizeof(ent));
		runs++;
		i += run;
	}

	uint32_t hdr_words[8] = {
		GL2_PT_HIB_DMA_MAGIC, GL2_PT_HIB_DMA_VERSION,
		pt->dma.mmio_count, pt->dma.ttbr_pin_count,
		pt->dma.tlbi_pin_count, pt->dma.sart_pin_count,
		pt->dma.nvmmu_count, GL2_PT_HIB_DMA_LAYOUT_COOKIE,
	};
	struct gl2_pt_hib_host_snap hs = {
		.host_vbar_el1 = pt->host_vbar_el1,
		.panic_entry_va = pt->panic_entry_va,
		.panic_arg = pt->panic_arg,
		.cpu0_user_root_pa = pt->cpus[0].active_user_root_pa,
		.cpu0_user_granule = pt->cpus[0].active_user_granule,
		.cpu0_pinned_granule = pt->cpus[0].pinned_user_root_granule,
		.cpu0_user_root_level = pt->cpus[0].active_user_root_level,
		.cpu0_user_t0sz = pt->cpus[0].active_user_t0sz,
	};
	hib_memcpy(hs.guest_vbar_el1, pt->guest_vbar_el1, sizeof(hs.guest_vbar_el1));
	hib_memcpy(hs.os_uuid, pt->hib.os_uuid, sizeof(hs.os_uuid));
	(void)hib_snap_io(&s, hdr_words, sizeof(hdr_words));
	(void)hib_snap_io(&s, &hs, sizeof(hs));

	HIB_NOUNROLL
	for (uint32_t m = 0; m < pt->dma.mmio_count && !s.err; m++) {
		const struct gl2_pt_dma_mmio_range *r = &pt->dma.mmio[m];
		struct gl2_pt_hib_mmio_snap ms = {
			.pa_base = r->pa_base,
			.stream_select = r->stream_select,
			.remap_targets = r->remap_targets,
			.state = r->state,
			.flags = r->flags,
			.tlbi_pending = r->tlbi_pending,
			.version = pt->dma.mmio_version[m],
			.reason = r->reason,
			.kind = (uint8_t)r->kind,
			.size = r->size,
		};

		(void)hib_snap_io(&s, &ms, sizeof(ms));
	}

	HIB_NOUNROLL
	for (uint32_t n = 0; n < pt->dma.nvmmu_count && !s.err; n++) {
		struct gl2_pt_dma_nvmmu_ctrl *nc = &pt->dma.nvmmu[n];
		uint16_t midx = nc->mmio_idx;
		struct gl2_pt_hib_nvmmu_hdr nh = {
			.mmio_pa = (midx < pt->dma.mmio_count) ?
				   pt->dma.mmio[midx].pa_base : 0ULL,
			.tcb_pa = { nc->tcb_pa[0], nc->tcb_pa[1] },
			.active = nc->active,
			.num_tcbs = nc->num_tcbs,
		};

		(void)hib_snap_io(&s, &nh, sizeof(nh));
		if (nh.active) {
			(void)hib_snap_io(&s, nc->slots,
					  sizeof(nc->slots) +
					  sizeof(nc->slot_prp1) +
					  sizeof(nc->slot_prp2));
		}
	}

	(void)hib_snap_io(&s, &pt->dma.tlbi_seq, sizeof(pt->dma.tlbi_seq));
	(void)hib_snap_io(&s, pt->dma.ttbr_pins,
			  offsetof(struct gl2_pt_dma_state, tunables) -
			  offsetof(struct gl2_pt_dma_state, ttbr_pins));
	(void)hib_uat_io(&s, pt, true);
	uint32_t elen = ext_buf ? ext_len : 0U;

	(void)hib_snap_io(&s, &elen, sizeof(elen));
	if (elen)
		(void)hib_snap_io(&s, (void *)ext_buf, elen);
	if (s.err) {
		rc = s.err;
		goto out_unpin;
	}

	hib_sha_final(&sha, pt->hib.u.s.snap_sha);
	pt->hib.snap_bytes = s.pos;
	pt->hib.ft_runs = runs;
	pt->hib.tracked_expect = tracked_expect;
	pt->hib.tracked_hashed = 0ULL;
	pt->hib.fixmap_pa = 0ULL;
	pt->hib.fixmap_idx = 0U;
	pt->hib.fixmap_slot_active = 0U;
	pt->hib.snap_page_count = npages;
	pt->hib.page_count = 0ULL;
	pt->hib.last_orig_pa = 0ULL;
	pt->hib.has_last_orig = 0U;
	pt->hib.u.s.build_hdr.nv_seq_floor = pt->nv_seq_floor;
	pt->hib.u.s.build_hdr.sep_rev_floor = pt->sep_rev_floor;
	hib_memcpy(pt->hib.u.s.begin_os_uuid, pt->hib.os_uuid, 16U);
	hib_sha_init(&pt->hib.sha);
	uint32_t expect_scan = 3U;

	if (!__atomic_compare_exchange_n(&pt->hib.in_progress, &expect_scan, 1U, false,
					 __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		pt->hib.snap_page_count = 0U;
		rc = GL2_PT_ERR_BUSY;
		goto out_unpin;
	}
	gl2_pt_hib_adopt_unlock(pt);

	if (snap_bytes_out)
		*snap_bytes_out = s.pos;
	return GL2_PT_OK;

out_unpin:
	hib_unpin_snap_pages(pt, pages, npages);
out_abort:
	__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
	gl2_pt_hib_adopt_unlock(pt);
	return rc;
}

GL2_UNITY_HELPER int64_t gl2_pt_hib_hash(struct gl2_pt_state *pt, uint32_t cpu_id,
			uint64_t desc_pa, uint64_t count,
			uint64_t *total_pages_out)
{
	if (count == 0ULL || count > GL2_PT_HIB_MAX_HASH_BATCH)
		return GL2_PT_ERR_INVAL;
	int rc = hib_check_ready(pt, cpu_id, 0ULL, desc_pa,
				 (size_t)count * sizeof(struct gl2_pt_hib_hash_entry));

	if (rc != GL2_PT_OK)
		return rc;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 1U ||
	    pt->hib.fixmap_slot_active)
		return GL2_PT_ERR_INVAL;

	const volatile struct gl2_pt_hib_hash_entry *ents =
		(const volatile struct gl2_pt_hib_hash_entry *)hib_pa_to_va(pt, desc_pa);
	struct gl2_pt_hib_sha_state *sha = &pt->hib.sha;
	const uint64_t *fr = hib_frames(pt);

	for (uint64_t i = 0; i < count; i++) {
		uint64_t orig_pa = ents[i].orig_pa;
		uint64_t data_pa = ents[i].data_pa;

		if (!hib_pa_in_ram(pt, orig_pa))
			goto abort_acces;
		uint64_t pfn = (orig_pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
		uint64_t cur_fr = __atomic_load_n(&fr[pfn], __ATOMIC_ACQUIRE);

		if (hib_fr_is_boot_fixed(cur_fr))
			goto abort_acces;
		if (pt->hib.has_last_orig && orig_pa <= pt->hib.last_orig_pa) {
			gl2_pt_hib_abort(pt);
			return GL2_PT_ERR_INVAL;
		}
		if (data_pa != 0ULL && !hib_pa_non_mon_or_hw_frozen(pt, data_pa))
			goto abort_acces;
		if (hib_frame_is_tracked_ram(cur_fr)) {
			const void *orig_va = hib_pa_to_va(pt, orig_pa);
			bool ok = (data_pa == 0ULL) ? hib_page_is_zero(orig_va) :
				  hib_memeq(orig_va, hib_pa_to_va(pt, data_pa),
					    GL2_PT_PAGE_SIZE);
			if (!ok)
				goto abort_acces;
			hib_sha_page(sha, pt, orig_pa, orig_pa);
			pt->hib.tracked_hashed++;
		} else {
			hib_sha_page(sha, pt, orig_pa, data_pa);
		}
		pt->hib.last_orig_pa = orig_pa;
		pt->hib.has_last_orig = 1U;
		pt->hib.page_count++;
	}

	if (total_pages_out)
		*total_pages_out = pt->hib.page_count;
	return GL2_PT_OK;

abort_acces:
	gl2_pt_hib_abort(pt);
	return GL2_PT_ERR_ACCES;
}

GL2_UNITY_HELPER int64_t gl2_pt_hib_finalize(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t hdr_pa, uint64_t flags,
			    const uint8_t hib_key[32],
			    const uint8_t nonce[16])
{
	int rc = hib_check_ready(pt, cpu_id, 0ULL, 0ULL, 0U);

	if (rc != GL2_PT_OK)
		return rc;
	gl2_pt_hib_adopt_lock(pt, cpu_id);
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) != 1U) {
		gl2_pt_hib_adopt_unlock(pt);
		return GL2_PT_ERR_INVAL;
	}
	if (!hib_cpus_idle(pt, false)) {
		rc = GL2_PT_ERR_BUSY;
		goto out_abort;
	}
	if (flags != 0ULL ||
	    !hib_range_in_ram(pt, hdr_pa, sizeof(struct gl2_pt_hib_header)) ||
	    pt->hib.fixmap_slot_active
#ifndef GL2_PTMON_UNITY
	    || !hib_key || !nonce
#endif
	   ) {
		rc = GL2_PT_ERR_INVAL;
		goto out_abort;
	}
	if (pt->hib.page_count == 0ULL ||
	    pt->hib.tracked_hashed != pt->hib.tracked_expect) {
		rc = GL2_PT_ERR_ACCES;
		goto out_abort;
	}

	const volatile struct gl2_pt_hib_header *hdr_in =
		(const volatile struct gl2_pt_hib_header *)hib_pa_to_va(pt, hdr_pa);
	uint64_t target_ttbr1 = hdr_in->target_ttbr1;
	uint64_t reenter_va = hdr_in->reenter_va;
	uint64_t reserved_ttbr0 = hdr_in->reserved_ttbr0;
	uint64_t boot_layout = hdr_in->boot_layout;

	if (target_ttbr1 != pt->kernel_root_pa ||
	    !gl2_pt_hib_va_is_kernel_exec(pt, target_ttbr1, reenter_va) ||
	    (reserved_ttbr0 != 0ULL && !hib_pa_non_monitor(pt, reserved_ttbr0))) {
		rc = GL2_PT_ERR_ACCES;
		goto out_abort;
	}

	rc = gl2_pt_hib_lock_ordinary(pt, hdr_pa);
	if (rc != GL2_PT_OK)
		goto out_abort;

	struct gl2_pt_hib_header *hdr = &pt->hib.u.s.build_hdr;
	uint64_t begin_nv = hdr->nv_seq_floor;
	uint64_t begin_sep = hdr->sep_rev_floor;

	if (pt->nv_seq_floor != begin_nv || pt->sep_rev_floor != begin_sep ||
	    !hib_ct_eq(pt->hib.os_uuid, pt->hib.u.s.begin_os_uuid, 16U)) {
		gl2_pt_hib_unlock_ordinary(pt, hdr_pa);
		rc = GL2_PT_ERR_ACCES;
		goto out_abort;
	}

	uint8_t pages_sha[32];

	hib_sha_final(&pt->hib.sha, pages_sha);

	hib_memset(hdr, 0, sizeof(*hdr));
	hdr->magic = GL2_PT_HIB_MAGIC;
	hdr->version = GL2_PT_HIB_VERSION;
	hdr->target_ttbr1 = target_ttbr1;
	hdr->reenter_va = reenter_va;
	hdr->reserved_ttbr0 = reserved_ttbr0;
	hdr->monitor_va_base = pt->monitor_va_base;
	hdr->carveout_pa = pt->boot.carveout_pa;
	hdr->ram_base = pt->boot.ram_base;
	hdr->ram_size = pt->boot.ram_size;
	hdr->boot_layout = boot_layout;
	hdr->page_count = pt->hib.page_count;
	hdr->snap_bytes = pt->hib.snap_bytes;
	hdr->ft_runs = pt->hib.ft_runs;
	hdr->snap_page_count = pt->hib.snap_page_count;
	hib_memcpy(hdr->snap_pages, pt->hib.u.s.snap_pages,
		   pt->hib.snap_page_count * sizeof(uint64_t));
	hib_memcpy(hdr->pages_sha, pages_sha, 32U);
	hib_memcpy(hdr->snap_sha, pt->hib.u.s.snap_sha, 32U);
	hib_memcpy(hdr->nonce, nonce, 16U);
	hdr->nv_seq_floor = begin_nv;
	hdr->sep_rev_floor = begin_sep;

	hib_header_hmac(hib_key, pt->hib.os_uuid, hdr, hdr->tag);
	hib_memcpy(hib_pa_to_va(pt, hdr_pa), hdr, sizeof(*hdr));
	gl2_pt_hib_unlock_ordinary(pt, hdr_pa);
	hib_memset(hdr, 0, sizeof(*hdr));
	rc = GL2_PT_OK;
out_abort:
	gl2_pt_hib_abort(pt);
	gl2_pt_hib_adopt_unlock(pt);
	return rc;
}

static GL2_CLANG_SINGLE int hib_build_mon_hib_ttbr1(const struct gl2_pt_state *pt)
{
	uint64_t base_pa = pt->boot.mon_hib_ttbr1_pa;
	uint64_t mon_va = pt->monitor_va_base;
	uint64_t pages = pt->boot.carveout_size >> GL2_PT_PAGE_SHIFT;
	uint32_t root_lvl = pt->boot.kernel_root_level;

	if (!base_pa || (base_pa & GL2_PT_PAGE_MASK) != 0ULL)
		return GL2_PT_ERR_OPNOTSUPP;
	if (root_lvl > 1U || pages == 0ULL || pages > GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;

	hib_memset(hib_pa_to_va(pt, base_pa), 0,
		   (size_t)GL2_PT_HIB_TTBR1_PAGES << GL2_PT_PAGE_SHIFT);

	uint64_t cur_pa = pt->kernel_root_pa;
	uint64_t dst_pa = base_pa;
	uint32_t next_pg = 1U;

	for (uint32_t lvl = root_lvl; lvl < 3U; lvl++) {
		uint32_t idx = (uint32_t)((mon_va >> (47U - lvl * 11U)) &
					  ((lvl == 0U ? GL2_PT_L0_ENTRIES :
							GL2_PT_ENTRIES_PER_PAGE) - 1U));
		uint64_t pte = ((const uint64_t *)hib_pa_to_va(pt, cur_pa))[idx];

		if (!(pte & GL2_PTE_VALID) || !(pte & GL2_PTE_TYPE_TABLE_PAGE))
			return GL2_PT_ERR_FAULT;
		cur_pa = pte & GL2_PTE_OA_MASK;
		uint64_t child_pa = base_pa + ((uint64_t)next_pg++ << GL2_PT_PAGE_SHIFT);

		((uint64_t *)hib_pa_to_va(pt, dst_pa))[idx] =
			child_pa | GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
		dst_pa = child_pa;
	}

	uint32_t l3_start = (uint32_t)((mon_va >> 14U) & (GL2_PT_ENTRIES_PER_PAGE - 1U));

	if (l3_start + pages > GL2_PT_ENTRIES_PER_PAGE)
		return GL2_PT_ERR_INVAL;
	hib_memcpy((uint64_t *)hib_pa_to_va(pt, dst_pa) + l3_start,
		   (const uint64_t *)hib_pa_to_va(pt, cur_pa) + l3_start,
		   (size_t)pages * sizeof(uint64_t));
	hib_clean_inval_poc(hib_pa_to_va(pt, base_pa),
			    (size_t)GL2_PT_HIB_TTBR1_PAGES << GL2_PT_PAGE_SHIFT);
#ifndef GL2_PT_HOST
	asm volatile("dsb ish" ::: "memory");
#endif
	return GL2_PT_OK;
}

GL2_UNITY_HELPER int gl2_pt_hib_prepare_ttbr1(struct gl2_pt_state *pt)
{
	if (!pt || !pt->boot.mon_hib_ttbr1_pa)
		return GL2_PT_OK;
	int rc = hib_build_mon_hib_ttbr1(pt);

	if (rc == GL2_PT_OK)
		__atomic_store_n(&pt->hib.mon_hib_ttbr1_ready, 1U, __ATOMIC_RELEASE);
	return rc;
}

static __attribute__((noinline)) uint16_t
hib_find_mmio_idx(const struct gl2_pt_dma_state *d, uint64_t pa,
		  uint16_t kind, uint32_t size)
{
	for (uint32_t j = 0; j < d->mmio_count; j++) {
		if (d->mmio[j].pa_base == pa && d->mmio[j].kind == kind &&
		    (size == 0U || d->mmio[j].size == size))
			return (uint16_t)j;
	}
	return 0xFFFFU;
}

static __attribute__((noinline)) bool
hib_remap_mmio_idx(const struct gl2_pt_dma_state *d, const uint16_t *idx_map,
		   uint32_t snap_mmio_cnt, uint32_t old_m,
		   uint16_t want_kind, uint16_t *new_j_out)
{
	if (old_m >= snap_mmio_cnt)
		return false;
	uint16_t j = idx_map[old_m];

	if (j >= d->mmio_count || d->mmio[j].kind != want_kind)
		return false;
	*new_j_out = j;
	return true;
}

static __attribute__((noinline)) bool
hib_pin_frozen_root(struct gl2_pt_state *pt, uint64_t rpfn, bool apply)
{
	uint64_t *fr = hib_frames(pt);

	if (rpfn >= pt->boot.frame_count ||
	    !hib_fr_is_hw_frozen(fr[rpfn]) ||
	    !gl2_fr_is_root(fr[rpfn]))
		return false;
	if (apply && gl2_fr_aux_cnt(fr[rpfn]) < (uint32_t)GL2_FR_AUX_MAX)
		fr[rpfn] += (1ULL << GL2_FR_AUX_SHIFT);
	return true;
}

static __attribute__((noinline)) int
hib_process_dma_snap(struct gl2_pt_state *pt, struct hib_snap_stream *s,
		     struct gl2_pt_hib_host_snap *hs_out, bool apply)
{
	struct gl2_pt_dma_state *d = &pt->dma;
	uint16_t *idx_map = d->adopt_orig_state;
	uint32_t need_slots = 0U;
	union {
		uint32_t hdr_words[8];
		struct {
			struct {
				uint64_t pa;
				uint32_t off;
			} old_st[GL2_PT_MAX_DMA_NVMMU];
			union {
				struct gl2_pt_hib_mmio_snap ms;
				struct gl2_pt_hib_nvmmu_hdr nh;
			} io;
		} p1;
		struct {
			uint64_t boot_sep_pins[16];
			uint64_t sep_slot_mask[4];
			uint64_t used_slot_mask[4];
			struct gl2_pt_dma_tlbi_pin tmp_tp;
		} p2;
		struct {
			uint8_t boot_idx[GL2_PT_MAX_DMA_SART_PINS];
			struct gl2_pt_dma_sart_pin sp;
		} p3;
	} u;

	if (hib_snap_io(s, u.hdr_words, sizeof(u.hdr_words)) != GL2_PT_OK ||
	    u.hdr_words[0] != GL2_PT_HIB_DMA_MAGIC ||
	    u.hdr_words[1] != GL2_PT_HIB_DMA_VERSION ||
	    u.hdr_words[2] > GL2_PT_MAX_DMA_MMIO ||
	    u.hdr_words[3] > GL2_PT_MAX_DMA_TTBR_PINS ||
	    u.hdr_words[4] > GL2_PT_MAX_DMA_TLBI_PINS ||
	    u.hdr_words[5] > GL2_PT_MAX_DMA_SART_PINS ||
	    u.hdr_words[6] > GL2_PT_MAX_DMA_NVMMU ||
	    u.hdr_words[7] != GL2_PT_HIB_DMA_LAYOUT_COOKIE ||
	    hib_snap_io(s, hs_out, sizeof(*hs_out)) != GL2_PT_OK)
		return GL2_PT_ERR_INVAL;
	uint32_t snap_mmio_cnt = u.hdr_words[2];
	uint32_t snap_tlbi_cnt = u.hdr_words[4];
	uint32_t snap_nvmmu_cnt = u.hdr_words[6];

	if (!hib_ct_eq(hs_out->os_uuid, pt->hib.os_uuid, 16U))
		return GL2_PT_ERR_ACCES;

	const uint64_t sep_pa = (d->sep_flags & GL2_SEP_F_SKS_OOL_LIVE) ?
				d->sep_dart_pa : 0ULL;
	uint32_t old_st_cnt = 0U;

	HIB_NOUNROLL
	for (uint32_t n = 0; n < d->nvmmu_count && n < GL2_PT_MAX_DMA_NVMMU; n++) {
		if (d->nvmmu[n].has_status) {
			u.p1.old_st[old_st_cnt].pa = d->nvmmu[n].status_pa;
			u.p1.old_st[old_st_cnt].off = d->nvmmu[n].status_mon_va_off;
			old_st_cnt++;
		}
	}

	HIB_NOUNROLL
	for (uint32_t m = 0; m < snap_mmio_cnt; m++) {
		if (hib_snap_io(s, &u.p1.io.ms, sizeof(u.p1.io.ms)) != GL2_PT_OK)
			return s->err;
		uint16_t j = hib_find_mmio_idx(d, u.p1.io.ms.pa_base,
					       u.p1.io.ms.kind, u.p1.io.ms.size);

		idx_map[m] = j;
		if (j == 0xFFFFU) {
			if (u.p1.io.ms.state & GL2_DMA_MMIO_S_READY)
				return GL2_PT_ERR_ACCES;
			continue;
		}
		struct gl2_pt_dma_mmio_range *r = &d->mmio[j];

		if ((r->state ^ u.p1.io.ms.state) &
		    (GL2_DMA_MMIO_S_UNMEDIATED | GL2_DMA_MMIO_S_RO_ONLY))
			return GL2_PT_ERR_ACCES;
		uint16_t mapped = r->state & GL2_DMA_MMIO_S_MON_MAPPED;
		bool need_map = (u.p1.io.ms.state & (GL2_DMA_MMIO_S_MON_MAPPED |
						     GL2_DMA_MMIO_S_READY)) != 0U &&
				!(u.p1.io.ms.state & GL2_DMA_MMIO_S_UNMEDIATED);
		if (need_map && !mapped) {
			uint32_t np = r->size >> GL2_PT_PAGE_SHIFT;

			if (np == 0U || np > GL2_PT_MON_MMIO_SLOTS - need_slots)
				return GL2_PT_ERR_OVERFLOW;
			if (!apply) {
				need_slots += np;
			} else {
				uint32_t off = 0U;
				int mrc = gl2_pt_dma_hib_map_mmio(
					pt, r->pa_base, r->size,
					(r->state & GL2_DMA_MMIO_S_RO_ONLY) != 0U, &off);

				if (mrc != GL2_PT_OK)
					return mrc;
				r->mon_va_off = off;
				mapped = GL2_DMA_MMIO_S_MON_MAPPED;
			}
		}
		if (r->kind == GL2_PT_DMA_MMIO_KIND_DART &&
		    (u.p1.io.ms.state & GL2_DMA_MMIO_S_READY) &&
		    gl2_usb_pd_tracked(&d->usb_pd[j])) {
			if (!apply) {
				for (uint32_t k = 0; k < r->pd_count; k++) {
					if (!(d->usb_pd[j].firmware & (1U << k)) &&
					    !d->pd_mon_slot[r->pd_start + k]) {
						if (need_slots >= GL2_PT_MON_MMIO_SLOTS)
							return GL2_PT_ERR_OVERFLOW;
						need_slots++;
					}
				}
			} else {
				int prc = gl2_pt_dma_hib_map_usb_pd(pt, j);

				if (prc != GL2_PT_OK)
					return prc;
			}
		}
		if (apply) {
			if ((u.p1.io.ms.state & GL2_DMA_MMIO_S_READY) && !mapped)
				return GL2_PT_ERR_ACCES;
			if (sep_pa == 0ULL || r->pa_base != sep_pa) {
				r->state = (uint16_t)((u.p1.io.ms.state & ~GL2_DMA_MMIO_S_MON_MAPPED) |
						      mapped);
				r->flags = u.p1.io.ms.flags;
				r->tlbi_pending = u.p1.io.ms.tlbi_pending;
				r->stream_select = u.p1.io.ms.stream_select;
				r->remap_targets = u.p1.io.ms.remap_targets;
				r->reason = u.p1.io.ms.reason;
				d->mmio_version[j] = u.p1.io.ms.version;
			}
		}
	}

	const size_t nvmmu_slot_bytes = sizeof(d->nvmmu[0].slots) +
					sizeof(d->nvmmu[0].slot_prp1) +
					sizeof(d->nvmmu[0].slot_prp2);

	if (apply)
		d->nvmmu_count = 0U;
	HIB_NOUNROLL
	for (uint32_t n = 0; n < snap_nvmmu_cnt; n++) {
		if (hib_snap_io(s, &u.p1.io.nh, sizeof(u.p1.io.nh)) != GL2_PT_OK)
			return s->err;
		if (!u.p1.io.nh.active)
			continue;
		if (nvmmu_slot_bytes > s->limit - s->pos)
			return (s->err = GL2_PT_ERR_INVAL);
		void *slot_dst = NULL;
		uint16_t midx = hib_find_mmio_idx(d, u.p1.io.nh.mmio_pa,
						  GL2_PT_DMA_MMIO_KIND_NVMMU, 0U);
		if (midx == 0xFFFFU)
			return (s->err = GL2_PT_ERR_ACCES);
		{
			uint8_t coh = 0U;
			uint64_t st_pa = 0ULL;
			uint32_t soff = 0U;
			bool have_soff = false;

			for (uint32_t k = 0; k < d->nvmmu_status_count; k++) {
				const struct gl2_pt_dma_nvmmu_status_inv *inv =
					&d->nvmmu_inv_status[k];

				if (inv->nvmmu_pa != u.p1.io.nh.mmio_pa)
					continue;
				coh = inv->coherent;
				st_pa = inv->status_pa;
				for (uint32_t q = 0; q < old_st_cnt; q++) {
					if (u.p1.old_st[q].pa == st_pa) {
						soff = u.p1.old_st[q].off;
						have_soff = true;
					}
				}
				if (st_pa && !have_soff) {
					if (!apply) {
						if (need_slots >= GL2_PT_MON_MMIO_SLOTS)
							return GL2_PT_ERR_OVERFLOW;
						need_slots++;
					} else {
						int src = gl2_pt_dma_hib_map_mmio(
							pt, st_pa, GL2_PT_PAGE_SIZE,
							true, &soff);

						if (src != GL2_PT_OK)
							return src;
						have_soff = true;
					}
				}
				break;
			}
			if (apply) {
				struct gl2_pt_dma_nvmmu_ctrl *nc =
					&d->nvmmu[d->nvmmu_count++];

				hib_memset(nc, 0,
					   offsetof(struct gl2_pt_dma_nvmmu_ctrl, slots));
				nc->mmio_idx = midx;
				nc->tcb_pa[0] = u.p1.io.nh.tcb_pa[0];
				nc->tcb_pa[1] = u.p1.io.nh.tcb_pa[1];
				nc->active = u.p1.io.nh.active;
				nc->num_tcbs = u.p1.io.nh.num_tcbs;
				nc->coherent = coh;
				if (st_pa && have_soff) {
					nc->status_pa = st_pa;
					nc->status_mon_va_off = soff;
					nc->has_status = 1U;
				}
				slot_dst = nc->slots;
			}
		}
		if (hib_snap_io(s, slot_dst, nvmmu_slot_bytes) != GL2_PT_OK)
			return s->err;
	}

	if (!apply && need_slots > 0U) {
		int mrc = gl2_pt_dma_hib_map_mmio(
			pt, 0ULL, (uint64_t)need_slots << GL2_PT_PAGE_SHIFT,
			false, NULL);

		if (mrc != GL2_PT_OK)
			return mrc;
	}

	uint64_t seq = 0ULL;

	if (hib_snap_io(s, &seq, sizeof(seq)) != GL2_PT_OK)
		return s->err;
	if (apply)
		d->tlbi_seq = seq;

	uint64_t *fr = hib_frames(pt);
	uint32_t boot_sep_cnt = 0U;
	uint32_t active_ttbr_cnt = 0U;

	hib_memset(u.p2.sep_slot_mask, 0,
		   sizeof(u.p2.sep_slot_mask) + sizeof(u.p2.used_slot_mask));

	if (sep_pa != 0ULL) {
		HIB_NOUNROLL
		for (uint32_t i = 0; i < GL2_PT_MAX_DMA_TTBR_PINS; i++) {
			uint64_t lpin = d->ttbr_pins[i];

			if (!(lpin & GL2_TTBR_PIN_USED) || (lpin & GL2_TTBR_PIN_ZOMBIE))
				continue;
			uint32_t lmidx = (uint32_t)((lpin & GL2_TTBR_PIN_IDX_MASK) >>
						    GL2_TTBR_PIN_IDX_SHIFT);
			if (lmidx < d->mmio_count && d->mmio[lmidx].pa_base == sep_pa) {
				if (!hib_pin_frozen_root(pt, lpin >> GL2_TTBR_PIN_PFN_SHIFT, apply))
					return GL2_PT_ERR_BUSY;
				if (boot_sep_cnt >= 16U)
					return GL2_PT_ERR_OVERFLOW;
				u.p2.boot_sep_pins[boot_sep_cnt++] = lpin;
				if (apply)
					d->ttbr_pins[i] = 0ULL;
			}
		}
	}

	HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_TTBR_PINS; i++) {
		uint64_t pin = 0ULL;

		if (hib_snap_io(s, &pin, sizeof(pin)) != GL2_PT_OK)
			return s->err;
		if (pin & GL2_TTBR_PIN_USED) {
			uint32_t old_m = (uint32_t)((pin & GL2_TTBR_PIN_IDX_MASK) >>
						    GL2_TTBR_PIN_IDX_SHIFT);
			uint16_t new_j = 0U;

			if (!hib_remap_mmio_idx(d, idx_map, snap_mmio_cnt, old_m,
						GL2_PT_DMA_MMIO_KIND_DART, &new_j))
				return GL2_PT_ERR_ACCES;
			uint64_t rpfn = pin >> GL2_TTBR_PIN_PFN_SHIFT;

			if (sep_pa != 0ULL && d->mmio[new_j].pa_base == sep_pa) {
				u.p2.sep_slot_mask[i >> 6] |= 1ULL << (i & 63U);
				if (apply && !(pin & GL2_TTBR_PIN_ZOMBIE) &&
				    rpfn < pt->boot.frame_count &&
				    !hib_fr_is_boot_fixed(fr[rpfn]) &&
				    gl2_fr_type(fr[rpfn]) == GL2_PT_FRAME_DART_PT &&
				    gl2_fr_aux_cnt(fr[rpfn]) > 0U)
					fr[rpfn] -= (1ULL << GL2_FR_AUX_SHIFT);
				pin = 0ULL;
			} else {
				pin = (pin & ~GL2_TTBR_PIN_IDX_MASK) |
				      ((uint64_t)new_j << GL2_TTBR_PIN_IDX_SHIFT);
				u.p2.used_slot_mask[i >> 6] |= 1ULL << (i & 63U);
				if (!(pin & GL2_TTBR_PIN_ZOMBIE)) {
					active_ttbr_cnt++;
					(void)hib_pin_frozen_root(pt, rpfn, apply);
				}
			}
		}
		if (apply)
			d->ttbr_pins[i] = pin;
	}

	uint32_t out_tlbi_cnt = 0U;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < snap_tlbi_cnt; i++) {
		uint64_t new_ctc[2] = { 0ULL, 0ULL };

		if (hib_snap_io(s, &u.p2.tmp_tp, sizeof(u.p2.tmp_tp)) != GL2_PT_OK)
			return s->err;
		HIB_NOUNROLL
		for (uint32_t w = 0U; w < 4U; w++)
			u.p2.tmp_tp.need_pins[w] &= ~u.p2.sep_slot_mask[w];
		HIB_NOUNROLL
		for (uint32_t w = 0U; w < 2U; w++) {
			uint64_t bits = u.p2.tmp_tp.need_ctc[w];

			while (bits) {
				uint32_t b = (uint32_t)__builtin_ctzll(bits);
				uint16_t new_j = 0U;

				bits &= bits - 1ULL;
				if (!hib_remap_mmio_idx(d, idx_map, snap_mmio_cnt,
							(w << 6) | b,
							GL2_PT_DMA_MMIO_KIND_DART,
							&new_j))
					return GL2_PT_ERR_ACCES;
				if (sep_pa == 0ULL || d->mmio[new_j].pa_base != sep_pa)
					new_ctc[new_j >> 6] |= 1ULL << (new_j & 63U);
			}
		}
		u.p2.tmp_tp.need_ctc[0] = new_ctc[0];
		u.p2.tmp_tp.need_ctc[1] = new_ctc[1];
		if ((u.p2.tmp_tp.need_pins[0] | u.p2.tmp_tp.need_pins[1] |
		     u.p2.tmp_tp.need_pins[2] | u.p2.tmp_tp.need_pins[3] |
		     new_ctc[0] | new_ctc[1]) == 0ULL) {
			if (apply) {
				uint64_t spfn = (uint64_t)(u.p2.tmp_tp.pfn_and_kind &
							   GL2_TLBI_PIN_PFN_MASK);
				uint64_t cnt = u.p2.tmp_tp.count ?
					       (uint64_t)u.p2.tmp_tp.count : 1ULL;

				if (spfn < pt->boot.frame_count &&
				    cnt <= pt->boot.frame_count - spfn)
					gl2_dma_release_tlbi_pin_range(
						pt, u.p2.tmp_tp.pfn_and_kind,
						u.p2.tmp_tp.count);
			}
			continue;
		}
		HIB_NOUNROLL
		for (uint32_t w = 0U; w < 4U; w++)
			u.p2.used_slot_mask[w] |= u.p2.tmp_tp.need_pins[w];
		if (apply)
			d->tlbi_pins[out_tlbi_cnt] = u.p2.tmp_tp;
		out_tlbi_cnt++;
	}
	{
		size_t tail_bytes = (size_t)(GL2_PT_MAX_DMA_TLBI_PINS - snap_tlbi_cnt) *
				    sizeof(d->tlbi_pins[0]);

		if (hib_snap_io(s, NULL, tail_bytes) != GL2_PT_OK)
			return s->err;
		if (apply) {
			hib_memset(&d->tlbi_pins[out_tlbi_cnt], 0,
				   (size_t)(GL2_PT_MAX_DMA_TLBI_PINS - out_tlbi_cnt) *
				   sizeof(d->tlbi_pins[0]));
			d->tlbi_pin_count = out_tlbi_cnt;
		}
	}

	uint32_t placed_sep = 0U;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_TTBR_PINS && placed_sep < boot_sep_cnt; i++) {
		if (u.p2.used_slot_mask[i >> 6] & (1ULL << (i & 63U)))
			continue;
		if (apply)
			d->ttbr_pins[i] = u.p2.boot_sep_pins[placed_sep];
		placed_sep++;
	}
	if (placed_sep < boot_sep_cnt)
		return GL2_PT_ERR_OVERFLOW;
	if (apply)
		d->ttbr_pin_count = active_ttbr_cnt + boot_sep_cnt;

	uint32_t boot_cnt = 0U;
	uint32_t active = 0U;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		if (d->sart_pins[i].flags & GL2_SART_PIN_BOOT) {
			u.p3.boot_idx[boot_cnt] = (uint8_t)i;
			if (apply) {
				d->sart_pins[boot_cnt] = d->sart_pins[i];
				active += (d->sart_pins[boot_cnt].flags &
					   GL2_SART_PIN_ACTIVE) != 0U;
			}
			boot_cnt++;
		}
	}
	uint32_t dst = boot_cnt;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		uint16_t new_j = 0U;
		bool clash = false;

		if (hib_snap_io(s, &u.p3.sp, sizeof(u.p3.sp)) != GL2_PT_OK)
			return s->err;
		if (!(u.p3.sp.flags & GL2_SART_PIN_ACTIVE) ||
		    (u.p3.sp.flags & GL2_SART_PIN_BOOT))
			continue;
		if (!hib_remap_mmio_idx(d, idx_map, snap_mmio_cnt, u.p3.sp.mmio_idx,
					GL2_PT_DMA_MMIO_KIND_SART, &new_j))
			return GL2_PT_ERR_ACCES;
		u.p3.sp.mmio_idx = new_j;
		HIB_NOUNROLL
		for (uint32_t b = 0; b < boot_cnt; b++) {
			const struct gl2_pt_dma_sart_pin *bp =
				&d->sart_pins[apply ? b : u.p3.boot_idx[b]];

			if (bp->mmio_idx == u.p3.sp.mmio_idx &&
			    bp->entry_idx == u.p3.sp.entry_idx)
				clash = true;
		}
		if (!clash) {
			if (dst >= GL2_PT_MAX_DMA_SART_PINS)
				return GL2_PT_ERR_OVERFLOW;
			if (apply) {
				d->sart_pins[dst] = u.p3.sp;
				active++;
			}
			dst++;
		}
	}
	if (apply) {
		hib_memset(&d->sart_pins[dst], 0,
			   (GL2_PT_MAX_DMA_SART_PINS - dst) * sizeof(d->sart_pins[0]));
		d->sart_pin_count = active;
	}
	return hib_uat_io(s, pt, apply);
}

static __attribute__((noinline)) int hib_ft_rle_pass(struct gl2_pt_state *pt,
						     struct hib_snap_stream *sr,
						     uint64_t runs,
						     const uint64_t *range_pages,
						     uint32_t range_count,
						     bool apply)
{
	uint64_t *fr = hib_frames(pt);
	uint64_t fidx = 0ULL;

	HIB_NOUNROLL
	for (uint64_t run = 0; run < runs; run++) {
		struct gl2_pt_hib_rle_entry ent;

		if (hib_snap_io(sr, &ent, sizeof(ent)) != GL2_PT_OK ||
		    ent.count == 0ULL || ent.count > pt->boot.frame_count - fidx)
			return GL2_PT_ERR_INVAL;
		bool skip_mon = (ent.val == GL2_PT_HIB_FT_MON_SENTINEL || ent.val == 0ULL);
		if (!skip_mon && hib_fr_is_boot_fixed(ent.val))
			return GL2_PT_ERR_ACCES;
		bool tracked = !skip_mon && hib_frame_is_tracked_ram(ent.val);

		HIB_NOUNROLL
		for (uint64_t k = 0; k < ent.count; k++) {
			uint64_t live_fr = fr[fidx + k];
			bool is_fixed = hib_fr_is_boot_fixed(live_fr);

			if (!skip_mon && is_fixed)
				return GL2_PT_ERR_ACCES;
			if (!apply) {
				if (tracked) {
					uint64_t pa = pt->boot.ram_base +
						      ((fidx + k) << GL2_PT_PAGE_SHIFT);
					if (!hib_pa_in_ranges(pt, range_pages, range_count, pa))
						return GL2_PT_ERR_ACCES;
				}
			} else if (!is_fixed) {
				fr[fidx + k] = skip_mon ? 0ULL : ent.val;
			} else if (hib_fr_is_hw_frozen(live_fr) && gl2_fr_is_root(live_fr)) {
				fr[fidx + k] = live_fr & ~GL2_FR_AUX_MASK;
			}
		}
		fidx += ent.count;
	}
	return (fidx == pt->boot.frame_count) ? GL2_PT_OK : GL2_PT_ERR_INVAL;
}

GL2_UNITY_LOCAL int64_t gl2_pt_hib_restore(struct gl2_pt_state *pt, uint32_t cpu_id,
			   uint64_t req_pa, uint64_t flags,
			   const uint8_t hib_key[32],
			   uint64_t *caller_ctx,
			   void *ext_buf, uint32_t ext_cap,
			   uint32_t *ext_len_out)
{
	if (ext_len_out)
		*ext_len_out = 0U;
	int rc = hib_check_ready(pt, cpu_id, flags, req_pa, sizeof(struct gl2_pt_hib_restore_req));

	if (rc != GL2_PT_OK)
		return rc;
	if (!pt->boot.mon_hib_ttbr1_pa ||
	    !__atomic_load_n(&pt->hib.mon_hib_ttbr1_ready, __ATOMIC_ACQUIRE))
		return GL2_PT_ERR_OPNOTSUPP;
	if (!hib_key || !caller_ctx)
		return GL2_PT_ERR_INVAL;

	gl2_pt_hib_abort(pt);
	gl2_pt_hib_adopt_lock(pt, cpu_id);

	if (!hib_cpus_idle(pt, true)) {
		rc = GL2_PT_ERR_BUSY;
		goto out_unlock;
	}

	const struct gl2_pt_hib_restore_req *req_in =
		(const struct gl2_pt_hib_restore_req *)hib_pa_to_va(pt, req_pa);
	struct gl2_pt_hib_header *hdr = &pt->hib.u.r.restore_hdr;

	hib_memcpy(hdr, &req_in->hdr, sizeof(*hdr));
	uint64_t pbe_pages_pa = req_in->pbe_pages_pa;
	uint32_t pbe_page_count = req_in->pbe_page_count;
	uint32_t pbe_count = req_in->pbe_count;
	uint64_t range_pages_pa = req_in->range_pages_pa;
	uint32_t range_page_count = req_in->range_page_count;
	uint32_t range_count = req_in->range_count;

	if (hdr->magic != GL2_PT_HIB_MAGIC || hdr->version != GL2_PT_HIB_VERSION ||
	    hdr->snap_page_count == 0U || hdr->snap_page_count > GL2_PT_HIB_MAX_SNAP_PAGES ||
	    hdr->snap_bytes == 0ULL ||
	    hdr->snap_bytes > ((uint64_t)hdr->snap_page_count << GL2_PT_PAGE_SHIFT) ||
	    hdr->page_count == 0ULL)
		goto err_inval;
	if (hdr->monitor_va_base != pt->monitor_va_base ||
	    hdr->carveout_pa != pt->boot.carveout_pa ||
	    hdr->ram_base != pt->boot.ram_base ||
	    hdr->ram_size != pt->boot.ram_size ||
	    !hib_pa_non_monitor(pt, hdr->target_ttbr1))
		goto err_acces;

	uint8_t expect_tag[32];

	hib_header_hmac(hib_key, pt->hib.os_uuid, hdr, expect_tag);
	if (!hib_ct_eq(expect_tag, hdr->tag, 32U) ||
	    hdr->nv_seq_floor < pt->nv_seq_floor ||
	    hdr->sep_rev_floor < pt->sep_rev_floor)
		goto err_acces;

	if (pbe_page_count > GL2_PT_HIB_MAX_PBE_PAGES ||
	    range_page_count == 0U || range_page_count > GL2_PT_HIB_MAX_RANGE_PAGES ||
	    range_count == 0U ||
	    (uint64_t)pbe_count > (uint64_t)pbe_page_count * GL2_PT_HIB_PBES_PER_PAGE ||
	    (uint64_t)range_count > (uint64_t)range_page_count * GL2_PT_HIB_RANGES_PER_PAGE)
		goto err_inval;

	/* Quiesce all live mediated DMA on the resuming boot before reading image RAM */
	rc = gl2_pt_dma_hib_quiesce(pt);
	if (rc != GL2_PT_OK)
		goto out_unlock;

	uint64_t *pbe_pages = pt->hib.u.r.pbe_pages;
	uint64_t *range_pages = pt->hib.u.r.range_pages;

	rc = hib_load_pa_list(pt, pbe_pages_pa, pbe_pages, pbe_page_count);
	if (rc != GL2_PT_OK)
		goto out_unlock;
	rc = hib_load_pa_list(pt, range_pages_pa, range_pages, range_page_count);
	if (rc != GL2_PT_OK)
		goto out_unlock;

	uint64_t prev_end = 0ULL;

	HIB_NOUNROLL
	for (uint32_t r = 0; r < range_count; r++) {
		const struct gl2_pt_hib_range *rg = hib_range_at(pt, range_pages, r);
		uint64_t start_pa = rg->start_pa;
		uint64_t nr_pages = rg->nr_pages;

		if (nr_pages == 0ULL || !hib_pa_in_ram(pt, start_pa) ||
		    nr_pages > (pt->boot.ram_size >> GL2_PT_PAGE_SHIFT))
			goto err_inval;
		uint64_t span = nr_pages << GL2_PT_PAGE_SHIFT;

		if ((start_pa - pt->boot.ram_base) > pt->boot.ram_size - span ||
		    (r > 0U && start_pa < prev_end))
			goto err_inval;
		prev_end = start_pa + span;
	}

	HIB_NOUNROLL
	for (uint32_t i = 0; i < pbe_page_count; i++) {
		if (hib_pa_in_ranges(pt, range_pages, range_count, pbe_pages[i]))
			goto err_acces;
	}

	uint64_t prev_dst = 0ULL;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < pbe_count; i++) {
		const struct gl2_pt_hib_pbe *p = hib_pbe_at(pt, pbe_pages, i);
		uint64_t dst_pa = p->dst_pa;
		uint64_t src_pa = p->src_pa;

		if (!hib_pa_non_mon_or_hw_frozen(pt, dst_pa) ||
		    !hib_pa_non_mon_or_hw_frozen(pt, src_pa) ||
		    hib_pa_in_ranges(pt, range_pages, range_count, src_pa))
			goto err_acces;
		if (i > 0U && dst_pa <= prev_dst)
			goto err_inval;
		prev_dst = dst_pa;
	}

	struct gl2_pt_hib_sha_state *sha = &pt->hib.sha;

	hib_sha_init(sha);
	uint64_t total_pages = 0ULL;
	uint32_t pbe_idx = 0U;

	HIB_NOUNROLL
	for (uint32_t r = 0; r < range_count; r++) {
		const struct gl2_pt_hib_range *rg = hib_range_at(pt, range_pages, r);
		uint64_t start_pa = rg->start_pa;
		uint64_t nr_pages = rg->nr_pages;

		HIB_NOUNROLL
		for (uint64_t k = 0; k < nr_pages; k++) {
			uint64_t orig_pa = start_pa + (k << GL2_PT_PAGE_SHIFT);

			if (!hib_pa_non_mon_or_hw_frozen(pt, orig_pa))
				goto err_acces;
			uint64_t read_pa = orig_pa;

			if (pbe_idx < pbe_count) {
				const struct gl2_pt_hib_pbe *cur =
					hib_pbe_at(pt, pbe_pages, pbe_idx);

				if (cur->dst_pa < orig_pa)
					goto err_acces;
				if (cur->dst_pa == orig_pa) {
					read_pa = cur->src_pa;
					pbe_idx++;
				}
			}
			hib_sha_page(sha, pt, orig_pa, read_pa);
			total_pages++;
		}
	}

	if (pbe_idx != pbe_count || total_pages != hdr->page_count ||
	    !hib_sha_verify(sha, hdr->pages_sha))
		goto err_acces;

	/* Verify phase 1 snapshot hash and RLE + DMA header strictly read-only */
	hib_sha_init(sha);
	uint64_t rem = hdr->snap_bytes;

	HIB_NOUNROLL
	for (uint32_t i = 0; i < hdr->snap_page_count && rem > 0ULL; i++) {
		if (!hib_pa_non_mon_or_hw_frozen(pt, hdr->snap_pages[i]))
			goto err_acces;
		uint64_t pa = hib_resolve_pbe_pa(pt, pbe_pages, pbe_count, hdr->snap_pages[i]);
		size_t chunk = (rem > GL2_PT_PAGE_SIZE) ? GL2_PT_PAGE_SIZE : (size_t)rem;

		hib_sha_stream(sha, hib_pa_to_va(pt, pa), chunk, 64ULL);
		rem -= chunk;
	}
	if (!hib_sha_verify(sha, hdr->snap_sha))
		goto err_acces;

	struct hib_snap_stream sr = {
		.pt = pt,
		.pages = hdr->snap_pages,
		.pbe_pages = pbe_pages,
		.limit = hdr->snap_bytes,
		.pbe_count = pbe_count,
		.use_pbe = 1U,
	};
	rc = hib_ft_rle_pass(pt, &sr, hdr->ft_runs, range_pages, range_count, false);
	if (rc != GL2_PT_OK)
		goto out_unlock;

	struct gl2_pt_hib_host_snap hs;

	hib_memset(&hs, 0, sizeof(hs));
	rc = hib_process_dma_snap(pt, &sr, &hs, false);
	if (rc == GL2_PT_OK) {
		uint32_t elen = 0U;

		if (hib_snap_io(&sr, &elen, sizeof(elen)) != GL2_PT_OK ||
		    elen != sr.limit - sr.pos ||
		    (elen && (!ext_buf || elen > ext_cap ||
			      hib_snap_io(&sr, ext_buf, elen) != GL2_PT_OK)))
			rc = GL2_PT_ERR_INVAL;
#if defined(GL2_PTMON_BLOB) || defined(GL2_FTPM_HOST_TEST)
		else if (ext_buf && !gl2_ftpm_hib_ext_verify(ext_buf, elen))
			rc = GL2_PT_ERR_ACCES;
#endif
		else if (ext_len_out && ext_buf)
			*ext_len_out = elen;
	}
	if (rc != GL2_PT_OK)
		goto out_unlock;

	/* ================= PHASE 2: ATOMIC COMMIT (NO FAILURE RETURN) ================= */
	uint64_t mon_asid_bits = ((uint64_t)pt->boot.mon_asid & 0xFFFFULL) << 48;
	uint64_t mon_hib_ttbr1 = mon_asid_bits | pt->boot.mon_hib_ttbr1_pa;

#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_ttbr1)
		pt->host_ops->write_ttbr1(mon_hib_ttbr1, pt->host_opaque);
#else
	asm volatile("msr ttbr1_el1, %0\n\tisb\n\ttlbi alle2\n\tdsb nsh\n\tisb"
		     :: "r"(mon_hib_ttbr1) : "memory");
#endif

	HIB_NOUNROLL
	for (uint32_t i = 0; i < pbe_count; i++) {
		const volatile struct gl2_pt_hib_pbe *p =
			(const volatile struct gl2_pt_hib_pbe *)hib_pbe_at(pt, pbe_pages, i);
		uint64_t dst_pa = p->dst_pa;
		uint64_t src_pa = p->src_pa;

		if (!hib_pa_non_mon_or_hw_frozen(pt, dst_pa) ||
		    !hib_pa_non_mon_or_hw_frozen(pt, src_pa))
			hib_fatal_halt();
		void *dst = hib_pa_to_va(pt, dst_pa);

#ifdef GL2_HIB_USE_HW_ASM
		gl2_hib_copy_page_64(dst, hib_pa_to_va(pt, src_pa));
#else
		hib_memcpy(dst, hib_pa_to_va(pt, src_pa), GL2_PT_PAGE_SIZE);
#endif
		hib_clean_inval_poc(dst, GL2_PT_PAGE_SIZE);
	}
#ifndef GL2_PT_HOST
	asm volatile("dsb ish" ::: "memory");
#endif

	sr.use_pbe = 0U;
	sr.pos = 0ULL;
	sr.err = 0;
	if (hib_ft_rle_pass(pt, &sr, hdr->ft_runs, NULL, 0U, true) != GL2_PT_OK)
		hib_fatal_halt();

	hib_memset(&hs, 0, sizeof(hs));
	if (hib_process_dma_snap(pt, &sr, &hs, true) != GL2_PT_OK ||
	    sr.err != 0)
		hib_fatal_halt();

	pt->frozen_path_count = 0U;
	if (gl2_pt_hib_refreeze_monitor_window(pt, hdr->target_ttbr1,
					       pt->monitor_va_base) != GL2_PT_OK)
		hib_fatal_halt();

	pt->kernel_root_pa = hdr->target_ttbr1;
	if (!gl2_pt_hib_va_is_kernel_exec(pt, hdr->target_ttbr1, hdr->reenter_va))
		hib_fatal_halt();
	if (hs.host_vbar_el1)
		pt->host_vbar_el1 = hs.host_vbar_el1;
	if (hdr->nv_seq_floor > pt->nv_seq_floor)
		pt->nv_seq_floor = hdr->nv_seq_floor;
	if (hdr->sep_rev_floor > pt->sep_rev_floor)
		pt->sep_rev_floor = hdr->sep_rev_floor;
	pt->panic_entry_va = hs.panic_entry_va;
	pt->panic_arg = hs.panic_arg;
	hib_memcpy(pt->guest_vbar_el1, hs.guest_vbar_el1, sizeof(pt->guest_vbar_el1));
	__atomic_store_n(&pt->dma.sep_sks_inflight, 0U, __ATOMIC_RELEASE);
	pt->active = 1U;
	pt->armed_cpu_mask = 1U;
	HIB_NOUNROLL
	for (uint32_t c = 0; c < GL2_PT_MAX_CPUS; c++) {
		struct gl2_pt_cpu_state *cs = &pt->cpus[c];

		__atomic_store_n(&cs->start_req_valid, 0U, __ATOMIC_RELEASE);
		cs->active_user_root_pa = 0ULL;
		cs->active_s2_root_pa = 0ULL;
		cs->in_guest_ctx = 0U;
		cs->guest_vbar_active = 0U;
		if (pt->setup_cpu_mask & (1U << c))
			__atomic_store_n(&cs->cpu_state, GL2_PT_CPU_PARKED_SLEEP, __ATOMIC_RELEASE);
	}
	__atomic_store_n(&pt->cpus[0].cpu_state, GL2_PT_CPU_ARMED, __ATOMIC_RELEASE);
	pt->cpus[0].host_vbar_el1 = pt->host_vbar_el1;
	pt->cpus[0].active_user_root_pa = hs.cpu0_user_root_pa;
	pt->cpus[0].active_user_granule = hs.cpu0_user_granule;
	pt->cpus[0].pinned_user_root_granule = hs.cpu0_pinned_granule;
	pt->cpus[0].active_user_root_level = hs.cpu0_user_root_level;
	pt->cpus[0].active_user_t0sz = hs.cpu0_user_t0sz;
	gl2_pt_hib_adopt_unlock(pt);
	hib_clean_inval_poc(pt, offsetof(struct gl2_pt_state, dma));

	uint64_t target_ttbr1_cnp = hdr->target_ttbr1 | (uint64_t)pt->host_ttbr1_cnp;
	uint64_t target_ttbr1_val = (pt->host_tcr_el1 & GL2_TCR_A1) ?
				    (mon_asid_bits | target_ttbr1_cnp) :
				    target_ttbr1_cnp;

#ifdef GL2_PT_HOST
	if (pt->host_ops && pt->host_ops->write_ttbr1)
		pt->host_ops->write_ttbr1(target_ttbr1_val, pt->host_opaque);
	if (pt->host_ops && pt->host_ops->write_vbar && pt->host_vbar_el1)
		pt->host_ops->write_vbar(pt->host_vbar_el1, pt->host_opaque);
	if (pt->host_ops && pt->host_ops->tlbi_all)
		pt->host_ops->tlbi_all(pt->host_opaque);
	caller_ctx[5] = hdr->reenter_va;
#else
	uint64_t spsr_el2h_daif = 0x3c9ULL;

	asm volatile("msr ttbr1_el1, %0\n\t"
		     "msr vbar_el1, %3\n\t"
		     "dsb ish\n\t"
		     "tlbi alle2is\n\t"
		     "tlbi alle1is\n\t"
		     "ic ialluis\n\t"
		     "dsb ish\n\t"
		     "isb\n\t"
		     "msr s3_6_c15_c10_6, %1\n\t" /* ELR_GL1 = reenter_va */
		     "msr s3_6_c15_c10_3, %2\n\t" /* SPSR_GL1 = EL2h, DAIF masked */
		     "msr s3_6_c15_c10_4, xzr\n\t" /* ASPSR_GL1 = normal world */
		     "isb"
		     :: "r"(target_ttbr1_val), "r"(hdr->reenter_va),
			"r"(spsr_el2h_daif), "r"(pt->host_vbar_el1)
		     : "memory");
#endif

	if (hs.cpu0_user_root_pa != 0ULL) {
#ifdef GL2_PTMON_UNITY
		uint64_t tg0 = gl2_pt_tg0_for_granule(hs.cpu0_user_granule);
#else
		uint64_t tg0 = (hs.cpu0_user_granule == GL2_PT_GRANULE_4K) ? GL2_TCR_TG0_4K :
			       (hs.cpu0_user_granule == GL2_PT_GRANULE_64K) ? GL2_TCR_TG0_64K :
			       GL2_TCR_TG0_16K;
#endif

		caller_ctx[0] = hs.cpu0_user_root_pa;
		caller_ctx[1] = (pt->host_tcr_el1 &
				 ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK | GL2_TCR_EPD0)) |
				tg0 | ((uint64_t)hs.cpu0_user_t0sz & GL2_TCR_T0SZ_MASK);
	} else {
		uint64_t host_t0sz = pt->host_tcr_el1 & GL2_TCR_T0SZ_MASK;

		caller_ctx[0] = 0ULL;
		caller_ctx[1] = (pt->host_tcr_el1 & ~(GL2_TCR_TG0_MASK | GL2_TCR_T0SZ_MASK)) |
				GL2_TCR_TG0_16K | host_t0sz | GL2_TCR_EPD0;
	}
	caller_ctx[2] = target_ttbr1_cnp;

	return GL2_PT_OK;

err_inval:
	rc = GL2_PT_ERR_INVAL;
	goto out_unlock;
err_acces:
	rc = GL2_PT_ERR_ACCES;
out_unlock:
	gl2_pt_hib_adopt_unlock(pt);
	return rc;
}
