/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HV_SEP_J804_H
#define HV_SEP_J804_H

#include "types.h"

typedef bool (*j804_sep_block_read_fn)(void *opaque, u64 lba, u32 count, void *buf);

static inline void hv_sep_j804_discover_xart_nvme(j804_sep_block_read_fn read_fn, void *opaque,
                                                  u64 nsze, u8 *scratch_4k)
{
    (void)read_fn;
    (void)opaque;
    (void)nsze;
    (void)scratch_4k;
}

#endif
