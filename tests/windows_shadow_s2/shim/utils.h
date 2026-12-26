/* Host shim: aura's utils.h. System registers are plain variables; barriers are no-ops; TLBIs
 * reach host_tlbi() (transform.py rewrites the inline asm). */
#ifndef SHIM_UTILS_H
#define SHIM_UTILS_H
#include "types.h"
#include <stdio.h>
#define BIT(x)               (1ULL << (x))
#define MASK(x)              (BIT(x) - 1)
#define GENMASK(msb, lsb)    ((BIT((msb + 1) - (lsb)) - 1) << (lsb))
#define FIELD_PREP(mask, v)  ((((u64)(v)) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, v)   ((((u64)(v)) & (mask)) >> __builtin_ctzll(mask))
#define ARRAY_SIZE(a)        (sizeof(a) / sizeof((a)[0]))
#define ALIGN_UP(x, a)       (((x) + ((a) - 1)) & ~((a) - 1))
extern u64 mock_VTTBR_EL2, mock_ID_AA64MMFR0_EL1, mock_cnt;
#define mock_CNTPCT_EL0 (++mock_cnt)
#define mrs(reg)        (mock_##reg)
#define msr(reg, v)     (mock_##reg = (v))
#define sysop(op)       ((void)(op))
typedef int spinlock_t;
#define DECLARE_SPINLOCK(n) spinlock_t n = 0;
#define spin_lock(l)   ((void)(l))
#define spin_unlock(l) ((void)(l))
void host_tlbi(const char *op, u64 arg);
#endif
