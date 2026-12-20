/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "heapblock.h"
#include "assert.h"
#include "sptm_virt.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

/*
 * This is a non-freeing allocator, used as a backend for malloc and for uncompressing data.
 *
 * Allocating 0 bytes is allowed, and guarantees "infinite" (until the end of RAM) space is
 * available at the returned pointer as long as no other malloc/heapblock calls occur, which is
 * useful as a buffer for unknown-length uncompressed data. A subsequent call with a size will then
 * actually reserve the block.
 */

#ifdef ESP_STAGE2
static uintptr_t heap_start;
#endif
static void *heap_base;
static void *heap_limit;

void heapblock_init(void)
{
    u64 carveout_base, carveout_limit;

    /* Under the virtualized SPTM, SPTM owns low RAM: aura's heap lives in its carve-out. */
    if (sptm_virt_heap_window(&carveout_base, &carveout_limit)) {
        heap_base = (void *)carveout_base;
#ifdef ESP_STAGE2
        heap_start = (uintptr_t)heapblock_alloc(0); // align base
#else
        heapblock_alloc(0); // align base
#endif
        printf("Heap base (SPTM-virt carve-out): %p\n", heap_base);
        heapblock_set_limit((void *)carveout_limit);
        return;
    }

    heap_base = (void *)cur_boot_args.top_of_kernel_data;
#ifdef ESP_STAGE2
    heap_start = (uintptr_t)heapblock_alloc(0); // align base
#else
    heapblock_alloc(0); // align base
#endif

    printf("Heap base: %p\n", heap_base);
}

void heapblock_set_limit(void *limit)
{
    uintptr_t base = (uintptr_t)heap_base;
    uintptr_t lim = (uintptr_t)limit;

    heap_limit = limit;
    if (!limit)
        printf("Heap limit: none\n");
    else if (lim >= base)
        printf("Heap limit: %p (%lu MiB)\n", limit, (unsigned long)((lim - base) >> 20));
    else
        printf("Heap limit: %p (below heap base %p)\n", limit, heap_base);
}

uintptr_t heapblock_limit(void)
{
    return (uintptr_t)heap_limit;
}

/*
 * Move the next allocation up to at least @base. Allocations already made stay where they are.
 * Fails, and moves nothing, when the heap is uninitialized, has already passed @base, or @base
 * would exceed the configured limit.
 */
bool heapblock_raise_base(uintptr_t base)
{
    if (!heap_base || (uintptr_t)heap_base > base)
        return false;
    if (heap_limit && base > (uintptr_t)heap_limit)
        return false;
    heap_base = (void *)base;
    return true;
}

#ifdef ESP_STAGE2
uintptr_t heapblock_start(void)
{
    return heap_start;
}
#endif

uintptr_t heapblock_high_water(void)
{
    return (uintptr_t)heap_base;
}

/*
 * Whether malloc() can take @size bytes without running the heap into its limit, which panics.
 * dlmalloc grows the heap by at most the request plus its padding, rounded up to its granularity
 * (the page size), and a page to align the heap's end; the slack covers that many times over.
 * Without a limit the heap can always grow.
 */
#define HEAPBLOCK_MALLOC_SLACK (256 * 1024)

AURA_XTEXT bool heapblock_malloc_fits(size_t size)
{
    uintptr_t base = (uintptr_t)heap_base, limit = (uintptr_t)heap_limit;
    if (!heap_limit)
        return true;
    return base <= limit && limit - base >= HEAPBLOCK_MALLOC_SLACK &&
           size <= limit - base - HEAPBLOCK_MALLOC_SLACK;
}

void *heapblock_alloc(size_t size)
{
    return heapblock_alloc_aligned(size, 64);
}

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    assert(align && (align & (align - 1)) == 0);
    assert(heap_base);

    uintptr_t base = (uintptr_t)heap_base;
    uintptr_t mask = align - 1;

    if (mask > UINTPTR_MAX - base)
        panic("heapblock: alignment overflow (%zu bytes, align 0x%zx at 0x%lx)\n", size, align,
              (unsigned long)base);

    uintptr_t block = (base + mask) & ~mask;

    if (size > UINTPTR_MAX - block)
        panic("heapblock: size overflow (%zu bytes at 0x%lx, limit %p)\n", size,
              (unsigned long)block, heap_limit);

    if (heap_limit && (block > (uintptr_t)heap_limit || size > (uintptr_t)heap_limit - block))
        panic("heapblock: out of memory (%zu bytes at 0x%lx, limit %p)\n", size,
              (unsigned long)block, heap_limit);

    heap_base = (void *)(block + size);

    return (void *)block;
}
