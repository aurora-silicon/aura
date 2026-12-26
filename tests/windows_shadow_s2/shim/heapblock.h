/* SPDX-License-Identifier: MIT */
#ifndef SHIM_HEAPBLOCK_H
#define SHIM_HEAPBLOCK_H

#include "types.h"

static inline uintptr_t heapblock_high_water(void)
{
    return 0;
}

static inline uintptr_t heapblock_limit(void)
{
    return 0;
}

static inline bool heapblock_malloc_fits(size_t size)
{
    UNUSED(size);
    return true;
}

#endif
