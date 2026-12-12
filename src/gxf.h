/* SPDX-License-Identifier: MIT */

#ifndef __GXF_H__
#define __GXF_H__

#include "types.h"

#define GL_STACK_SIZE 0x10000

#ifndef __ASSEMBLER__

#ifdef STAGE1
static inline bool gxf_enabled(void)
{
    return false;
}

static inline bool in_gl12(void)
{
    return false;
}
#else
bool gxf_enabled(void);
bool in_gl12(void);

void gxf_init(void);
void gxf_prealloc(int cpu);

uint64_t gl1_call(void *func, uint64_t a, uint64_t b, uint64_t c, uint64_t d);
uint64_t gl2_call(void *func, uint64_t a, uint64_t b, uint64_t c, uint64_t d);
#endif

#endif

#endif
