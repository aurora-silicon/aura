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
#define GL2_PT_HIB_DMA_VERSION		2U
#define GL2_PT_HIB_DMA_LAYOUT_COOKIE	((uint32_t)((sizeof(struct gl2_pt_dma_state) << 12) ^ \
						    sizeof(struct gl2_pt_hib_host_snap) ^ 0xA55AU))
#define GL2_PT_HIB_PBES_PER_PAGE	(GL2_PT_PAGE_SIZE / sizeof(struct gl2_pt_hib_pbe))
#define GL2_PT_HIB_RANGES_PER_PAGE	(GL2_PT_PAGE_SIZE / sizeof(struct gl2_pt_hib_range))
#define GL2_PT_HIB_FT_LOCK_MASK		(GL2_FR_PT_LOCK | GL2_FR_TYPE_LOCK)

#ifdef GL2_PTMON_UNITY
static __attribute__((noreturn)) GL2_VCAVE(12) void hib_fatal_halt(void)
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
	uint8_t pad[7];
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
#ifdef GL2_PTMON_UNITY
	return gl2_pt_pa_in_ram(pt, pa);
#else
	return (pa & GL2_PT_PAGE_MASK) == 0ULL &&
	       pa >= pt->boot.ram_base &&
	       (pa - pt->boot.ram_base) < pt->boot.ram_size;
#endif
}

static inline bool hib_fr_is_hw_frozen(uint64_t fr)
{
	return gl2_fr_is_frozen(fr) && gl2_fr_type(fr) != GL2_PT_FRAME_PT;
}

static __attribute__((noinline)) bool hib_pa_non_monitor(const struct gl2_pt_state *pt, uint64_t pa)
{
	if (!hib_pa_in_ram(pt, pa))
		return false;
	return gl2_fr_type(hib_frames(pt)[(pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT]) !=
	       GL2_PT_FRAME_MONITOR;
}

static __attribute__((noinline)) bool
hib_pa_non_mon_or_hw_frozen(const struct gl2_pt_state *pt, uint64_t pa)
{
	if (!hib_pa_in_ram(pt, pa))
		return false;
	uint64_t fr = hib_frames(pt)[(pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT];

	return gl2_fr_type(fr) != GL2_PT_FRAME_MONITOR && !hib_fr_is_hw_frozen(fr);
}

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

static __attribute__((noinline)) void hib_dma_fixed_io(struct hib_snap_stream *s,
						       struct gl2_pt_dma_state *d,
						       struct gl2_pt_hib_host_snap *hs)
{
	(void)hib_snap_io(s, &d->tlbi_seq, sizeof(d->tlbi_seq));
	(void)hib_snap_io(s, d->ttbr_pins,
			  offsetof(struct gl2_pt_dma_state, tunables) -
			  offsetof(struct gl2_pt_dma_state, ttbr_pins));
	for (uint32_t i = 0; i < (uint32_t)(sizeof(hib_uat_spans) / sizeof(hib_uat_spans[0])); i++)
		(void)hib_snap_io(s, (uint8_t *)&d->uat + hib_uat_spans[i].off,
				  hib_uat_spans[i].len);
	(void)hib_snap_io(s, hs, sizeof(*hs));
}

static __attribute__((noinline)) void hib_sha_stream(struct gl2_pt_hib_sha_state *sha,
						     const void *data, size_t len,
						     uint64_t stride)
{
	const uint8_t *p = (const uint8_t *)data;

#if defined(GL2_PTMON_UNITY) && defined(GL2_HIB_USE_HW_ASM)
	if (stride) {
		hib_sha_update(sha, p, len);
		return;
	}
	if (len >= 64U) {
		if (sha->buf_len) {
			size_t fill = 64U - sha->buf_len;

			hib_sha_update(sha, p, fill);
			len -= fill;
		}
		uint64_t blocks = (uint64_t)(len >> 6);

		if (blocks) {
			sha->count += blocks << 6;
			ftpm_sha256_hw_blocks(sha->state, p, blocks, 0ULL);
			len &= 63U;
		}
	}
	if (len)
		hib_sha_update(sha, p, len);
#else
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
			gl2_hib_sha256_hw_blocks(sha->state, p, blocks, ftpm_sha256_k, stride);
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

static bool hib_frame_is_tracked_ram(uint64_t fr)
{
	uint32_t t = gl2_fr_type(fr);

	return t != GL2_PT_FRAME_ORDINARY && t != GL2_PT_FRAME_MONITOR &&
	       !(t == GL2_PT_FRAME_GPU_UAT_PT && gl2_fr_is_uat_reserved(fr)) &&
	       !hib_fr_is_hw_frozen(fr);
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
	if (np > 0U && np <= GL2_PT_HIB_MAX_SNAP_PAGES)
		hib_unpin_snap_pages(pt, pt->hib.u.s.snap_pages, np);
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
	if (st != 1U)
		return;
	if (!pt->hib.fixmap_slot_active && pt->hib.page_count > 0ULL &&
	    pt->hib.tracked_hashed == pt->hib.tracked_expect) {
		__atomic_store_n(&pt->hib.in_progress, 2U, __ATOMIC_RELEASE);
		return;
	}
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

static GL2_VCAVE(5) int hib_check_ready(const struct gl2_pt_state *pt, uint32_t cpu_id,
						     uint64_t flags, uint64_t req_pa, size_t req_len)
{
	if (!pt || pt->magic != GL2_PT_STATE_MAGIC || !pt->active ||
	    pt->mode != GL2_PT_MODE_FULL || !pt->frame_table_va)
		return GL2_PT_ERR_OPNOTSUPP;
	if (cpu_id != 0U || flags != 0ULL)
		return GL2_PT_ERR_INVAL;
	if (req_len && !hib_range_in_ram(pt, req_pa, req_len))
		return GL2_PT_ERR_INVAL;
	return GL2_PT_OK;
}

static GL2_VCAVE(4) uint64_t hib_ft_norm_snap(const struct gl2_pt_state *pt,
				 const uint64_t *snap_pages, uint32_t npages,
				 uint64_t idx, uint64_t raw)
{
	if (gl2_fr_type(raw) == GL2_PT_FRAME_MONITOR)
		return GL2_PT_HIB_FT_MON_SENTINEL;
	raw &= ~GL2_PT_HIB_FT_LOCK_MASK;
	if (gl2_fr_type(raw) == GL2_PT_FRAME_ORDINARY) {
		uint64_t pa = pt->boot.ram_base + (idx << GL2_PT_PAGE_SHIFT);

		for (uint32_t k = 0; k < npages; k++) {
			if (snap_pages[k] == pa) {
				uint64_t ref = gl2_fr_ref_cnt(raw);

				if (ref > 0ULL)
					raw = gl2_fr_with_ref_cnt(raw, ref - 1ULL);
				break;
			}
		}
	}
	return raw;
}

GL2_UNITY_LOCAL int64_t gl2_pt_hib_begin(struct gl2_pt_state *pt, uint32_t cpu_id,
			 uint64_t req_pa, uint64_t flags,
			 const void *ext_buf, uint32_t ext_len,
			 uint64_t *snap_bytes_out)
{
	int rc = hib_check_ready(pt, cpu_id, flags, req_pa, sizeof(struct gl2_pt_hib_begin_req));

	if (rc != GL2_PT_OK)
		return rc;

	gl2_pt_hib_adopt_lock(pt, cpu_id);
	if (!hib_cpus_idle(pt, false)) {
		gl2_pt_hib_adopt_unlock(pt);
		return GL2_PT_ERR_BUSY;
	}

	gl2_pt_hib_abort(pt);
	__atomic_store_n(&pt->hib.in_progress, 3U, __ATOMIC_RELEASE);

	const struct gl2_pt_hib_begin_req *req =
		(const struct gl2_pt_hib_begin_req *)hib_pa_to_va(pt, req_pa);
	uint32_t npages = __atomic_load_n(&req->snap_page_count, __ATOMIC_RELAXED);

	if (npages == 0U || npages > GL2_PT_HIB_MAX_SNAP_PAGES) {
		__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
		gl2_pt_hib_adopt_unlock(pt);
		return GL2_PT_ERR_INVAL;
	}

	uint64_t *pages = pt->hib.u.s.snap_pages;

	rc = hib_load_pa_list(pt, req_pa + offsetof(struct gl2_pt_hib_begin_req, snap_pages),
			      pages, npages);
	if (rc != GL2_PT_OK) {
		__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
		gl2_pt_hib_adopt_unlock(pt);
		return rc;
	}
	for (uint32_t i = 0; i < npages; i++) {
		for (uint32_t j = 0; j < i; j++) {
			if (pages[j] == pages[i]) {
				__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
				gl2_pt_hib_adopt_unlock(pt);
				return GL2_PT_ERR_INVAL;
			}
		}
	}
	rc = hib_adj_snap_pages(pt, pages, npages, true);
	if (rc != GL2_PT_OK) {
		__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
		gl2_pt_hib_adopt_unlock(pt);
		return rc;
	}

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

	while (i < nframes && !s.err) {
		uint64_t val = hib_ft_norm_snap(pt, pages, npages, i, fr[i]);
		uint64_t run = 1ULL;

		while (i + run < nframes &&
		       hib_ft_norm_snap(pt, pages, npages, i + run, fr[i + run]) == val)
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
	(void)hib_snap_io(&s, hdr_words, sizeof(hdr_words));
	hib_dma_fixed_io(&s, &pt->dma, &hs);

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
		};

		(void)hib_snap_io(&s, &ms, sizeof(ms));
	}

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
	uint32_t elen = ext_buf ? ext_len : 0U;

	(void)hib_snap_io(&s, &elen, sizeof(elen));
	if (elen)
		(void)hib_snap_io(&s, (void *)ext_buf, elen);
	if (s.err) {
		hib_unpin_snap_pages(pt, pages, npages);
		__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
		gl2_pt_hib_adopt_unlock(pt);
		return s.err;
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
	hib_sha_init(&pt->hib.sha);
	uint32_t expect_scan = 3U;

	if (!__atomic_compare_exchange_n(&pt->hib.in_progress, &expect_scan, 1U, false,
					 __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		pt->hib.snap_page_count = 0U;
		__atomic_store_n(&pt->hib.in_progress, 0U, __ATOMIC_RELEASE);
		hib_unpin_snap_pages(pt, pages, npages);
		gl2_pt_hib_adopt_unlock(pt);
		return GL2_PT_ERR_BUSY;
	}
	gl2_pt_hib_adopt_unlock(pt);

	if (snap_bytes_out)
		*snap_bytes_out = s.pos;
	return GL2_PT_OK;
}

GL2_UNITY_LOCAL int64_t gl2_pt_hib_hash(struct gl2_pt_state *pt, uint32_t cpu_id,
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

		if (!hib_pa_non_mon_or_hw_frozen(pt, orig_pa)) {
			gl2_pt_hib_abort(pt);
			return GL2_PT_ERR_ACCES;
		}
		if (pt->hib.has_last_orig && orig_pa <= pt->hib.last_orig_pa)
			return GL2_PT_ERR_INVAL;

		uint64_t pfn = (orig_pa - pt->boot.ram_base) >> GL2_PT_PAGE_SHIFT;
		uint64_t cur_fr = __atomic_load_n(&fr[pfn], __ATOMIC_ACQUIRE);

		if (hib_fr_is_hw_frozen(cur_fr)) {
			gl2_pt_hib_abort(pt);
			return GL2_PT_ERR_ACCES;
		}
		if (hib_frame_is_tracked_ram(cur_fr)) {
			const void *orig_va = hib_pa_to_va(pt, orig_pa);
			bool ok = (data_pa == 0ULL) ? hib_page_is_zero(orig_va) :
				  (hib_pa_non_mon_or_hw_frozen(pt, data_pa) &&
				   hib_memeq(orig_va, hib_pa_to_va(pt, data_pa),
					     GL2_PT_PAGE_SIZE));
			if (!ok) {
				gl2_pt_hib_abort(pt);
				return GL2_PT_ERR_ACCES;
			}
			hib_sha_page(sha, pt, orig_pa, orig_pa);
			pt->hib.tracked_hashed++;
		} else {
			if (data_pa != 0ULL && !hib_pa_non_mon_or_hw_frozen(pt, data_pa)) {
				gl2_pt_hib_abort(pt);
				return GL2_PT_ERR_ACCES;
			}
			hib_sha_page(sha, pt, orig_pa, data_pa);
		}
		pt->hib.last_orig_pa = orig_pa;
		pt->hib.has_last_orig = 1U;
		pt->hib.page_count++;
	}

	if (total_pages_out)
		*total_pages_out = pt->hib.page_count;
	return GL2_PT_OK;
}

GL2_UNITY_LOCAL int64_t gl2_pt_hib_finalize(struct gl2_pt_state *pt, uint32_t cpu_id,
			    uint64_t hdr_pa, uint64_t flags,
			    const uint8_t hib_key[32],
			    const uint8_t nonce[16])
{
	int rc = hib_check_ready(pt, cpu_id, flags, hdr_pa, sizeof(struct gl2_pt_hib_header));

	if (rc != GL2_PT_OK)
		return rc;
	if (__atomic_load_n(&pt->hib.in_progress, __ATOMIC_ACQUIRE) == 0U ||
	    pt->hib.fixmap_slot_active || !hib_key || !nonce)
		return GL2_PT_ERR_INVAL;
	if (pt->hib.page_count == 0ULL ||
	    pt->hib.tracked_hashed != pt->hib.tracked_expect) {
		gl2_pt_hib_abort(pt);
		return GL2_PT_ERR_ACCES;
	}

	const volatile struct gl2_pt_hib_header *hdr_in =
		(const volatile struct gl2_pt_hib_header *)hib_pa_to_va(pt, hdr_pa);
	uint64_t target_ttbr1 = hdr_in->target_ttbr1;
	uint64_t reenter_va = hdr_in->reenter_va;
	uint64_t reserved_ttbr0 = hdr_in->reserved_ttbr0;
	uint64_t boot_layout = hdr_in->boot_layout;

	if (target_ttbr1 != pt->kernel_root_pa ||
	    !gl2_pt_hib_va_is_kernel_exec(pt, target_ttbr1, reenter_va))
		return GL2_PT_ERR_ACCES;
	if (reserved_ttbr0 != 0ULL && !hib_pa_non_monitor(pt, reserved_ttbr0))
		return GL2_PT_ERR_ACCES;

	rc = gl2_pt_hib_lock_ordinary(pt, hdr_pa);
	if (rc != GL2_PT_OK)
		return rc;

	struct gl2_pt_hib_header *hdr = &pt->hib.u.s.build_hdr;
	uint64_t begin_nv = hdr->nv_seq_floor;
	uint64_t begin_sep = hdr->sep_rev_floor;

	if (pt->nv_seq_floor != begin_nv || pt->sep_rev_floor != begin_sep) {
		gl2_pt_hib_unlock_ordinary(pt, hdr_pa);
		gl2_pt_hib_abort(pt);
		return GL2_PT_ERR_ACCES;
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

	hib_hmac(hib_key, hdr, offsetof(struct gl2_pt_hib_header, tag), hdr->tag);
	hib_memcpy(hib_pa_to_va(pt, hdr_pa), hdr, sizeof(*hdr));
	gl2_pt_hib_unlock_ordinary(pt, hdr_pa);
	hib_memset(hdr, 0, sizeof(*hdr));
	gl2_pt_hib_abort(pt);
	return GL2_PT_OK;
}

static __attribute__((noinline)) int hib_build_mon_hib_ttbr1(const struct gl2_pt_state *pt)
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

static __attribute__((noinline)) uint16_t hib_find_mmio_idx(const struct gl2_pt_dma_state *d,
							    uint64_t pa)
{
	for (uint32_t j = 0; j < d->mmio_count; j++) {
		if (d->mmio[j].pa_base == pa)
			return (uint16_t)j;
	}
	return 0xFFFFU;
}

static __attribute__((noinline)) void hib_restore_dma_from_snap(struct gl2_pt_state *pt,
								struct hib_snap_stream *s,
								struct gl2_pt_hib_host_snap *hs_out)
{
	struct gl2_pt_dma_state *d = &pt->dma;
	uint32_t hdr_words[8];

	if (hib_snap_io(s, hdr_words, sizeof(hdr_words)) != GL2_PT_OK)
		return;

	/*
	 * Preserve this boot's live SART boot-entry pins and any already-mapped
	 * NVMMU status register offsets across the snapshot restore so cold S4
	 * resume keeps tracking the resuming boot's firmware SART entries and
	 * never leaks monitor MMIO L3 slots.
	 */
	_Static_assert(sizeof(d->sart_pins) <= sizeof(pt->hib.u.r.pbe_pages),
		       "pbe_pages scratch must fit saved SART boot pins");
	struct gl2_pt_dma_sart_pin *boot_sart =
		(struct gl2_pt_dma_sart_pin *)pt->hib.u.r.pbe_pages;
	uint32_t boot_sart_cnt = 0U;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		if (d->sart_pins[i].flags & GL2_SART_PIN_BOOT)
			boot_sart[boot_sart_cnt++] = d->sart_pins[i];
	}

	struct {
		uint64_t pa;
		uint32_t off;
	} old_st[GL2_PT_MAX_DMA_NVMMU];
	uint32_t old_st_cnt = 0U;

	for (uint32_t n = 0; n < d->nvmmu_count && n < GL2_PT_MAX_DMA_NVMMU; n++) {
		if (d->nvmmu[n].has_status) {
			old_st[old_st_cnt].pa = d->nvmmu[n].status_pa;
			old_st[old_st_cnt].off = d->nvmmu[n].status_mon_va_off;
			old_st_cnt++;
		}
	}

	d->ttbr_pin_count = hdr_words[3];
	d->tlbi_pin_count = hdr_words[4];
	hib_dma_fixed_io(s, d, hs_out);

	uint32_t dst = 0U;

	for (uint32_t i = 0; i < GL2_PT_MAX_DMA_SART_PINS; i++) {
		struct gl2_pt_dma_sart_pin sp = d->sart_pins[i];

		if (!(sp.flags & GL2_SART_PIN_ACTIVE) || (sp.flags & GL2_SART_PIN_BOOT))
			continue;
		bool clash = false;

		for (uint32_t b = 0; b < boot_sart_cnt; b++) {
			if (boot_sart[b].mmio_idx == sp.mmio_idx &&
			    boot_sart[b].entry_idx == sp.entry_idx)
				clash = true;
		}
		if (!clash && dst < GL2_PT_MAX_DMA_SART_PINS - boot_sart_cnt)
			d->sart_pins[dst++] = sp;
	}
	uint32_t active = dst;

	for (uint32_t b = 0; b < boot_sart_cnt; b++) {
		d->sart_pins[dst++] = boot_sart[b];
		active += (boot_sart[b].flags & GL2_SART_PIN_ACTIVE) != 0U;
	}
	hib_memset(&d->sart_pins[dst], 0, (GL2_PT_MAX_DMA_SART_PINS - dst) * sizeof(*boot_sart));
	d->sart_pin_count = active;

	for (uint32_t m = 0; m < hdr_words[2] && m < GL2_PT_MAX_DMA_MMIO && !s->err; m++) {
		struct gl2_pt_hib_mmio_snap ms;

		if (hib_snap_io(s, &ms, sizeof(ms)) != GL2_PT_OK)
			return;
		uint16_t j = hib_find_mmio_idx(d, ms.pa_base);

		if (j != 0xFFFFU) {
			struct gl2_pt_dma_mmio_range *r = &d->mmio[j];
			uint16_t mapped = r->state & GL2_DMA_MMIO_S_MON_MAPPED;
			uint32_t off = 0U;

			if ((ms.state & GL2_DMA_MMIO_S_MON_MAPPED) && !mapped &&
			    gl2_pt_dma_hib_map_mmio(pt, r->pa_base, r->size,
						    false, &off) == GL2_PT_OK) {
				r->mon_va_off = off;
				mapped = GL2_DMA_MMIO_S_MON_MAPPED;
			}
			if (r->kind == GL2_PT_DMA_MMIO_KIND_DART &&
			    (ms.state & GL2_DMA_MMIO_S_READY) &&
			    gl2_usb_pd_tracked(&d->usb_pd[j]))
				(void)gl2_pt_dma_hib_map_usb_pd(pt, j);
			r->state = (uint16_t)((ms.state & ~GL2_DMA_MMIO_S_MON_MAPPED) | mapped);
			r->flags = ms.flags;
			r->tlbi_pending = ms.tlbi_pending;
			r->stream_select = ms.stream_select;
			r->remap_targets = ms.remap_targets;
			r->reason = ms.reason;
			d->mmio_version[j] = ms.version;
		}
	}

	const size_t nvmmu_slot_bytes = sizeof(d->nvmmu[0].slots) +
					sizeof(d->nvmmu[0].slot_prp1) +
					sizeof(d->nvmmu[0].slot_prp2);

	d->nvmmu_count = 0U;
	for (uint32_t n = 0; n < hdr_words[6] && n < GL2_PT_MAX_DMA_NVMMU && !s->err; n++) {
		struct gl2_pt_hib_nvmmu_hdr nh;

		if (hib_snap_io(s, &nh, sizeof(nh)) != GL2_PT_OK)
			return;
		uint16_t midx = hib_find_mmio_idx(d, nh.mmio_pa);

		if (!nh.active)
			continue;
		if (midx == 0xFFFFU) {
			s->pos += nvmmu_slot_bytes;
			continue;
		}
		struct gl2_pt_dma_nvmmu_ctrl *nc = &d->nvmmu[d->nvmmu_count++];

		hib_memset(nc, 0, offsetof(struct gl2_pt_dma_nvmmu_ctrl, slots));
		nc->mmio_idx = midx;
		nc->tcb_pa[0] = nh.tcb_pa[0];
		nc->tcb_pa[1] = nh.tcb_pa[1];
		nc->active = nh.active;
		nc->num_tcbs = nh.num_tcbs;
		for (uint32_t k = 0; k < d->nvmmu_status_count; k++) {
			const struct gl2_pt_dma_nvmmu_status_inv *inv = &d->nvmmu_inv_status[k];

			if (inv->nvmmu_pa != nh.mmio_pa)
				continue;
			uint32_t soff = 0U;
			bool have_soff = false;

			nc->coherent = inv->coherent;
			for (uint32_t q = 0; q < old_st_cnt; q++) {
				if (old_st[q].pa == inv->status_pa) {
					soff = old_st[q].off;
					have_soff = true;
				}
			}
			if (inv->status_pa &&
			    (have_soff ||
			     gl2_pt_dma_hib_map_mmio(pt, inv->status_pa, GL2_PT_PAGE_SIZE,
						     true, &soff) == GL2_PT_OK)) {
				nc->status_pa = inv->status_pa;
				nc->status_mon_va_off = soff;
				nc->has_status = 1U;
			}
			break;
		}
		(void)hib_snap_io(s, nc->slots, nvmmu_slot_bytes);
	}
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

	for (uint64_t run = 0; run < runs; run++) {
		struct gl2_pt_hib_rle_entry ent;

		if (hib_snap_io(sr, &ent, sizeof(ent)) != GL2_PT_OK ||
		    ent.count == 0ULL || ent.count > pt->boot.frame_count - fidx)
			return GL2_PT_ERR_INVAL;
		bool skip_mon = (ent.val == GL2_PT_HIB_FT_MON_SENTINEL || ent.val == 0ULL);
		bool tracked = !skip_mon && hib_frame_is_tracked_ram(ent.val);
		bool snap_hw_frz = !skip_mon && hib_fr_is_hw_frozen(ent.val);

		for (uint64_t k = 0; k < ent.count; k++) {
			uint64_t live_fr = fr[fidx + k];
			bool is_mon = gl2_fr_type(live_fr) == GL2_PT_FRAME_MONITOR;
			bool live_hw_frz = hib_fr_is_hw_frozen(live_fr);

			if (snap_hw_frz != live_hw_frz ||
			    (live_hw_frz &&
			     (ent.val & ~GL2_PT_HIB_FT_LOCK_MASK) !=
			     (live_fr & ~GL2_PT_HIB_FT_LOCK_MASK)))
				return GL2_PT_ERR_ACCES;
			if (!apply) {
				if (!skip_mon && is_mon)
					return GL2_PT_ERR_ACCES;
				if (tracked) {
					uint64_t pa = pt->boot.ram_base +
						      ((fidx + k) << GL2_PT_PAGE_SHIFT);
					if (!hib_pa_in_ranges(pt, range_pages, range_count, pa))
						return GL2_PT_ERR_ACCES;
				}
			} else if (live_hw_frz) {
				/* Keep resuming boot's hardware-frozen frame intact */
			} else if (!skip_mon) {
				if (is_mon)
					return GL2_PT_ERR_ACCES;
				fr[fidx + k] = ent.val;
			} else if (!is_mon) {
				fr[fidx + k] = 0ULL;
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
	    hdr->page_count == 0ULL) {
		rc = GL2_PT_ERR_INVAL;
		goto out_unlock;
	}
	if (hdr->monitor_va_base != pt->monitor_va_base ||
	    hdr->carveout_pa != pt->boot.carveout_pa ||
	    hdr->ram_base != pt->boot.ram_base ||
	    hdr->ram_size != pt->boot.ram_size ||
	    !hib_pa_non_monitor(pt, hdr->target_ttbr1)) {
		rc = GL2_PT_ERR_ACCES;
		goto out_unlock;
	}

	uint8_t expect_tag[32];

	hib_hmac(hib_key, hdr, offsetof(struct gl2_pt_hib_header, tag), expect_tag);
	if (!hib_ct_eq(expect_tag, hdr->tag, 32U) ||
	    hdr->nv_seq_floor < pt->nv_seq_floor ||
	    hdr->sep_rev_floor < pt->sep_rev_floor) {
		rc = GL2_PT_ERR_ACCES;
		goto out_unlock;
	}

	if (pbe_page_count > GL2_PT_HIB_MAX_PBE_PAGES ||
	    range_page_count == 0U || range_page_count > GL2_PT_HIB_MAX_RANGE_PAGES ||
	    range_count == 0U ||
	    (uint64_t)pbe_count > (uint64_t)pbe_page_count * GL2_PT_HIB_PBES_PER_PAGE ||
	    (uint64_t)range_count > (uint64_t)range_page_count * GL2_PT_HIB_RANGES_PER_PAGE) {
		rc = GL2_PT_ERR_INVAL;
		goto out_unlock;
	}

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

	for (uint32_t r = 0; r < range_count; r++) {
		const struct gl2_pt_hib_range *rg = hib_range_at(pt, range_pages, r);
		uint64_t start_pa = rg->start_pa;
		uint64_t nr_pages = rg->nr_pages;

		if (nr_pages == 0ULL || !hib_pa_in_ram(pt, start_pa) ||
		    nr_pages > (pt->boot.ram_size >> GL2_PT_PAGE_SHIFT)) {
			rc = GL2_PT_ERR_INVAL;
			goto out_unlock;
		}
		uint64_t span = nr_pages << GL2_PT_PAGE_SHIFT;

		if ((start_pa - pt->boot.ram_base) > pt->boot.ram_size - span ||
		    (r > 0U && start_pa < prev_end)) {
			rc = GL2_PT_ERR_INVAL;
			goto out_unlock;
		}
		prev_end = start_pa + span;
	}

	for (uint32_t i = 0; i < pbe_page_count; i++) {
		if (hib_pa_in_ranges(pt, range_pages, range_count, pbe_pages[i])) {
			rc = GL2_PT_ERR_ACCES;
			goto out_unlock;
		}
	}

	uint64_t prev_dst = 0ULL;

	for (uint32_t i = 0; i < pbe_count; i++) {
		const struct gl2_pt_hib_pbe *p = hib_pbe_at(pt, pbe_pages, i);
		uint64_t dst_pa = p->dst_pa;
		uint64_t src_pa = p->src_pa;

		if (!hib_pa_non_mon_or_hw_frozen(pt, dst_pa) ||
		    !hib_pa_non_mon_or_hw_frozen(pt, src_pa) ||
		    hib_pa_in_ranges(pt, range_pages, range_count, src_pa)) {
			rc = GL2_PT_ERR_ACCES;
			goto out_unlock;
		}
		if (i > 0U && dst_pa <= prev_dst) {
			rc = GL2_PT_ERR_INVAL;
			goto out_unlock;
		}
		prev_dst = dst_pa;
	}

	struct gl2_pt_hib_sha_state *sha = &pt->hib.sha;

	hib_sha_init(sha);
	uint64_t total_pages = 0ULL;
	uint32_t pbe_idx = 0U;

	for (uint32_t r = 0; r < range_count; r++) {
		const struct gl2_pt_hib_range *rg = hib_range_at(pt, range_pages, r);
		uint64_t start_pa = rg->start_pa;
		uint64_t nr_pages = rg->nr_pages;

		for (uint64_t k = 0; k < nr_pages; k++) {
			uint64_t orig_pa = start_pa + (k << GL2_PT_PAGE_SHIFT);

			if (!hib_pa_non_mon_or_hw_frozen(pt, orig_pa)) {
				rc = GL2_PT_ERR_ACCES;
				goto out_unlock;
			}
			uint64_t read_pa = orig_pa;

			if (pbe_idx < pbe_count) {
				const struct gl2_pt_hib_pbe *cur =
					hib_pbe_at(pt, pbe_pages, pbe_idx);

				if (cur->dst_pa < orig_pa) {
					rc = GL2_PT_ERR_ACCES;
					goto out_unlock;
				}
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
	    !hib_sha_verify(sha, hdr->pages_sha)) {
		rc = GL2_PT_ERR_ACCES;
		goto out_unlock;
	}

	/* Verify phase 1 snapshot hash and RLE + DMA header strictly read-only */
	hib_sha_init(sha);
	uint64_t rem = hdr->snap_bytes;

	for (uint32_t i = 0; i < hdr->snap_page_count && rem > 0ULL; i++) {
		if (!hib_pa_non_mon_or_hw_frozen(pt, hdr->snap_pages[i])) {
			rc = GL2_PT_ERR_ACCES;
			goto out_unlock;
		}
		uint64_t pa = hib_resolve_pbe_pa(pt, pbe_pages, pbe_count, hdr->snap_pages[i]);
		size_t chunk = (rem > GL2_PT_PAGE_SIZE) ? GL2_PT_PAGE_SIZE : (size_t)rem;

		hib_sha_stream(sha, hib_pa_to_va(pt, pa), chunk, 64ULL);
		rem -= chunk;
	}
	if (!hib_sha_verify(sha, hdr->snap_sha)) {
		rc = GL2_PT_ERR_ACCES;
		goto out_unlock;
	}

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

	uint32_t dma_hdr[8];

	if (hib_snap_io(&sr, dma_hdr, sizeof(dma_hdr)) != GL2_PT_OK ||
	    dma_hdr[0] != GL2_PT_HIB_DMA_MAGIC ||
	    dma_hdr[1] != GL2_PT_HIB_DMA_VERSION ||
	    dma_hdr[7] != GL2_PT_HIB_DMA_LAYOUT_COOKIE) {
		rc = GL2_PT_ERR_INVAL;
		goto out_unlock;
	}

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

	struct gl2_pt_hib_host_snap hs;

	hib_memset(&hs, 0, sizeof(hs));
	hib_restore_dma_from_snap(pt, &sr, &hs);
	if (sr.err != 0)
		hib_fatal_halt();
	uint32_t elen = 0U;

	if (hib_snap_io(&sr, &elen, sizeof(elen)) == GL2_PT_OK &&
	    elen && ext_buf && elen <= ext_cap &&
	    hib_snap_io(&sr, ext_buf, elen) == GL2_PT_OK && ext_len_out)
		*ext_len_out = elen;

	pt->frozen_path_count = 0U;
	if (gl2_pt_hib_refreeze_monitor_window(pt, hdr->target_ttbr1,
					       pt->monitor_va_base) != GL2_PT_OK)
		hib_fatal_halt();

	pt->kernel_root_pa = hdr->target_ttbr1;
	if (hs.host_vbar_el1)
		pt->host_vbar_el1 = hs.host_vbar_el1;
	if (hdr->nv_seq_floor > pt->nv_seq_floor)
		pt->nv_seq_floor = hdr->nv_seq_floor;
	if (hdr->sep_rev_floor > pt->sep_rev_floor)
		pt->sep_rev_floor = hdr->sep_rev_floor;
	pt->panic_entry_va = hs.panic_entry_va;
	pt->panic_arg = hs.panic_arg;
	hib_memcpy(pt->guest_vbar_el1, hs.guest_vbar_el1, sizeof(pt->guest_vbar_el1));
	pt->active = 1U;
	pt->armed_cpu_mask = 1U;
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
		uint64_t tg0 = (hs.cpu0_user_granule == GL2_PT_GRANULE_4K) ? GL2_TCR_TG0_4K :
			       (hs.cpu0_user_granule == GL2_PT_GRANULE_64K) ? GL2_TCR_TG0_64K :
			       GL2_TCR_TG0_16K;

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

out_unlock:
	gl2_pt_hib_adopt_unlock(pt);
	return rc;
}
