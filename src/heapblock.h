/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef HEAPBLOCK_H
#define HEAPBLOCK_H

#include "../build/build_cfg.h"

#include "types.h"

void heapblock_init(void);

void *heapblock_alloc(size_t size);
void *heapblock_alloc_aligned(size_t size, size_t align);
void heapblock_set_limit(void *limit);
#ifdef ESP_STAGE2
uintptr_t heapblock_start(void);
#endif
uintptr_t heapblock_high_water(void);
/* The limit set by heapblock_set_limit(), or 0 if none. */
uintptr_t heapblock_limit(void);
bool heapblock_malloc_fits(size_t size);
bool heapblock_raise_base(uintptr_t base);

#endif
