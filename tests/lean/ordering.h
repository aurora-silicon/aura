/* SPDX-License-Identifier: GPL-2.0-only */
/* Host-only fixtures for compare.c, with access to the monitor's static helpers. */
#include <pthread.h>

static void require_order(bool ok, const char *what)
{
	if (!ok) {
		fprintf(stderr, "Vector %u: %s\n", row, what);
		exit(1);
	}
}

struct roots {
	struct gl2_pt_state state;
	uint64_t frames[4], observed[2], ttbr, writes;
};

static void observe_ttbr(uint64_t ttbr, void *opaque)
{
	struct roots *r = opaque;

	r->writes++;
	r->ttbr = ttbr;
	r->observed[0] = gl2_fr_aux_cnt(r->frames[1]);
	r->observed[1] = gl2_fr_aux_cnt(r->frames[2]);
}

static void switch_root(uint64_t cpu, uint64_t target)
{
	static const struct gl2_pt_host_ops ops = { .write_ttbr0 = observe_ttbr };
	static struct roots r;
	struct gl2_pt_state *s = &r.state;
	uint64_t cfg = GL2_PT_SWITCH_USE_GRANULE | (input() ? 16 : 17);
	uint64_t pa = target << GL2_PT_PAGE_SHIFT;

	if (!s->active) {
		s->mode = GL2_PT_MODE_FULL;
		s->active = 1;
		s->boot.ram_size = 4 * GL2_PT_PAGE_SIZE;
		s->frame_table_va = (uintptr_t)r.frames;
		s->host_ops = &ops;
		s->host_opaque = &r;
		s->host_tcr_el1 = GL2_TCR_TG0_16K | 16;
		for (unsigned int i = 0; i < 2; i++) {
			s->cpus[i].cpu_state = GL2_PT_CPU_ARMED;
			s->cpus[i].active_user_t0sz = 16;
			r.frames[i + 1] = gl2_fr_make(GL2_PT_FRAME_PT, 0, GL2_PT_ROOT_USER,
						      true, 0, 0, 0);
		}
	}
	r.writes = r.observed[0] = r.observed[1] = 0;
	CHECK(-gl2_pt_switch_user_root_ctx(s, cpu, pa, 1, cfg, 0, NULL, NULL, NULL));
	CHECK(s->cpus[0].active_user_root_pa >> GL2_PT_PAGE_SHIFT);
	CHECK(s->cpus[1].active_user_root_pa >> GL2_PT_PAGE_SHIFT);
	CHECK(gl2_fr_aux_cnt(r.frames[1]));
	CHECK(gl2_fr_aux_cnt(r.frames[2]));
	CHECK(r.writes);
	CHECK(r.observed[0]);
	CHECK(r.observed[1]);
	require_order(!r.writes || r.ttbr == ((1ULL << 48) | pa), "unexpected TTBR0 value");
}

static void release_locked(uint64_t frame, uint64_t captured)
{
	static struct gl2_pt_state state;

	state.frame_table_va = (uintptr_t)&frame;
	require_order(gl2_pt_lock_type_frame(&state, 0) == captured, "wrong lock snapshot");
	gl2_pt_release_frame_ref(&state, 0);
	CHECK(frame);
	gl2_pt_unlock_type_frame(&state, 0);
	CHECK(frame);
	state.frame_table_va = 0;
}

struct promotion {
	uint64_t frames[3], ram[3][GL2_PT_ENTRIES_PER_PAGE];
	unsigned int count, invalidations, scanned, bad;
	bool dirty;
};

static void check_exclusive(const struct promotion *p)
{
	for (unsigned int i = 0; i < p->count; i++)
		require_order(p->frames[i] == GL2_FR_TYPE_LOCK, "expected locked ordinary frame");
}

static void observe_invalidation(void *opaque)
{
	struct promotion *p = opaque;

	check_exclusive(p);
	p->invalidations++;
	/* Model a prior write becoming visible as the invalidation completes. */
	if (p->dirty)
		p->ram[0][GL2_PT_ENTRIES_PER_PAGE - 1] = 1;
}

static int observe_scan(uint64_t pa, const void *page, void *opaque)
{
	struct promotion *p = opaque;

	check_exclusive(p);
	require_order(p->invalidations == 1, "scan before global invalidation");
	require_order(p->scanned < p->count && pa == (p->scanned + 1) * GL2_PT_PAGE_SIZE &&
		      page == p->ram[p->scanned], "incorrect scan order");
	return p->scanned++ == p->bad;
}

static void promote(bool exec, uint64_t seed, uint64_t option)
{
	static const struct gl2_pt_host_ops ops = { .tlbi_all = observe_invalidation };
	static struct gl2_pt_state s;
	static struct promotion p;

	s.mode = GL2_PT_MODE_FULL;
	s.active = 1;
	s.boot.ram_base = GL2_PT_PAGE_SIZE;
	s.boot.frame_count = 3;
	s.boot.ram_size = sizeof(p.ram);
	s.phys_map_va_base = (uintptr_t)p.ram;
	s.frame_table_va = (uintptr_t)p.frames;
	s.host_ops = &ops;
	s.host_opaque = &p;
	p.invalidations = p.scanned = 0;
	p.count = exec ? 3 : 1;
	p.dirty = !exec && option;
	p.ram[0][GL2_PT_ENTRIES_PER_PAGE - 1] = 0;
	if (exec) {
		uint64_t failed;

		p.bad = option;
		for (unsigned int i = 0; i < 3; i++)
			p.frames[i] = ((seed >> i) & 1) << GL2_FR_REF_SHIFT;
		CHECK(-gl2_pt_approve_exec(&s, 0, s.boot.ram_base, 3, 0,
					   observe_scan, &p, &failed));
		CHECK(failed);
		CHECK(p.invalidations);
		CHECK(p.scanned);
		for (unsigned int i = 0; i < 3; i++)
			CHECK(p.frames[i]);
	} else {
		p.frames[0] = seed;
		CHECK(-gl2_pt_retype(&s, 0, s.boot.ram_base, GL2_PT_FRAME_PT, 3, 0));
		CHECK(p.frames[0]);
		CHECK(p.invalidations);
	}
	require_order(!s.cpus[0].held_lock_count && !s.cpus[0].held_range_count,
		      "promotion retained locks");
}

/* Two logical CPUs racing on one initially ordinary frame. The barriers
 * delimit trials only. Both calls run uninstrumented inside each trial. */
enum { TRIALS = 512 };

struct trial {
	struct gl2_pt_state s;
	uint64_t ram[2][GL2_PT_ENTRIES_PER_PAGE], frames[2];
	pthread_barrier_t barrier;
	int64_t retype_errno;
};

static void *promotion_thread(void *opaque)
{
	struct trial *t = opaque;

	for (int i = 0; i < TRIALS; i++) {
		pthread_barrier_wait(&t->barrier);
		t->retype_errno = -gl2_pt_retype(&t->s, 1, 2 * GL2_PT_PAGE_SIZE,
						  GL2_PT_FRAME_PT, 3, 0);
		pthread_barrier_wait(&t->barrier);
	}
	return NULL;
}

static void race(uint64_t map_first, uint64_t promote_second)
{
	static struct trial t;
	const uint64_t mapped = input(), map_second = input();
	const uint64_t promote_first = input(), promoted = input();
	const uint64_t pte = 2 * GL2_PT_PAGE_SIZE | GL2_PTE_PXN | GL2_PTE_UXN |
			     GL2_PTE_VALID | GL2_PTE_TYPE_TABLE_PAGE;
	pthread_t worker;

	t.s.mode = GL2_PT_MODE_FULL;
	t.s.active = 1;
	t.s.boot.ram_base = GL2_PT_PAGE_SIZE;
	t.s.boot.frame_count = 2;
	t.s.boot.ram_size = sizeof(t.ram);
	t.s.phys_map_va_base = (uintptr_t)t.ram;
	t.s.frame_table_va = (uintptr_t)t.frames;
	t.s.sprr_perm_el1 = APPLE_SPRR_KERNEL;
	require_order(!pthread_barrier_init(&t.barrier, NULL, 2), "barrier initialization");
	require_order(!pthread_create(&worker, NULL, promotion_thread, &t), "worker startup");
	for (int i = 0; i < TRIALS; i++) {
		t.frames[0] = gl2_fr_make(GL2_PT_FRAME_PT, 3, GL2_PT_ROOT_KERNEL, false, 0, 0, 0);
		t.frames[1] = 0;
		t.ram[0][0] = 0;
		pthread_barrier_wait(&t.barrier);
		uint64_t rc = -gl2_pt_write_entry(&t.s, 0, GL2_PT_PAGE_SIZE, 0, pte, 3);
		pthread_barrier_wait(&t.barrier);
		uint64_t other = t.retype_errno;
		bool mapped_first = rc == map_first && other == promote_second &&
				    t.frames[1] == mapped && t.ram[0][0] == pte;
		bool promoted_first = rc == map_second && other == promote_first &&
				      t.frames[1] == promoted && t.ram[0][0] == 0;

		require_order(mapped_first || promoted_first, "unexpected map/retype result");
	}
	require_order(!pthread_join(worker, NULL), "worker join");
	pthread_barrier_destroy(&t.barrier);
	printf("PASS: %d map/retype races matched a modeled serial outcome\n", TRIALS);
}
