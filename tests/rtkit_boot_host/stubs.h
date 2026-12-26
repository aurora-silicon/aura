/* SPDX-License-Identifier: MIT */
/* Host stand-ins for the aura headers src/rtkit.c and src/smc.c include (tests/rtkit_boot_host). */
#ifndef RTKIT_BOOT_HOST_STUBS_H
#define RTKIT_BOOT_HOST_STUBS_H

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef unsigned long u64;
typedef uint64_t uintptr64_t;

#define BIT(n)           (1UL << (n))
#define GENMASK(h, l)    (((~0UL) << (l)) & (~0UL >> (63 - (h))))
#define FIELD_PREP(m, v) ((((u64)(v)) << __builtin_ctzl(m)) & (m))
#define FIELD_GET(m, v)  ((((u64)(v)) & (m)) >> __builtin_ctzl(m))
#define ALIGN_UP(x, a)   (((x) + (a) - 1) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define SZ_16K           0x4000UL
#define USEC_PER_SEC     1000000UL
#define UNUSED(x)        (void)(x)
#define min(a, b)        ((a) < (b) ? (a) : (b))
#define dma_wmb()        ((void)0)
#define dma_rmb()        ((void)0)

int debug_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define printf(...) debug_printf(__VA_ARGS__)

void udelay(u32 usec);
void mdelay(u32 msec);
u64 timeout_calculate(u32 usec);
bool timeout_expired(u64 timeout);

/* adt.h */
extern void *adt;
int adt_path_offset(const void *adt, const char *path);
bool adt_is_compatible(const void *adt, int node, const char *compat);
int adt_getprop_copy(const void *adt, int node, const char *name, void *out, size_t len);
#define ADT_GETPROP(adt, node, name, val) adt_getprop_copy(adt, node, name, (val), sizeof(*(val)))
#define ADT_FOREACH_CHILD(adt, node)      for (; (node) > 0; (node) = 0)
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);

/* soc.h */
extern u32 chip_id;
#define T6050 0x6050
#define T8152 0x8152

/* malloc.h */
void *memalign(size_t align, size_t size);

/* asc.h */
typedef struct asc_dev asc_dev_t;
struct asc_message {
    u64 msg0;
    u32 msg1;
};
asc_dev_t *asc_init(const char *path);
void asc_free(asc_dev_t *asc);
int asc_get_iop_node(asc_dev_t *asc);
bool asc_is_v8(asc_dev_t *asc);
void asc_cpu_start(asc_dev_t *asc);
void asc_cpu_stop(asc_dev_t *asc);
bool asc_cpu_running(asc_dev_t *asc);
bool asc_cpu_idle(asc_dev_t *asc);
u32 asc_cpu_status(asc_dev_t *asc);
void asc_i2a_enable(asc_dev_t *asc, bool on);
bool asc_can_recv(asc_dev_t *asc);
bool asc_recv(asc_dev_t *asc, struct asc_message *msg);
bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 delay_usec);
bool asc_send(asc_dev_t *asc, const struct asc_message *msg);

/* dart.h, iova.h, sart.h */
typedef struct dart_dev dart_dev_t;
typedef struct iova_domain iova_domain_t;
typedef struct sart_dev sart_dev_t;
bool dart_has_failed(dart_dev_t *dart);
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len);
bool dart_unmap_checked(dart_dev_t *dart, uintptr_t iova, size_t len);
void *dart_translate_range(dart_dev_t *dart, uintptr_t iova, size_t len);
void *dart_translate_silent(dart_dev_t *dart, uintptr_t iova);
u64 dart_iova_mask(dart_dev_t *dart);

/* utils.h: the SMC's shared memory is host memory here */
#define write32(addr, val) (*(volatile u32 *)(addr) = (val))
#define sysop(op)          ((void)0)

/* memory.h, utils.h: RAM and cache maintenance for rtkit_access_remote() */
extern uint64_t ram_base;
extern u64 mem_size_actual;
void dc_civac_range(void *addr, size_t length);
void dc_cvac_range(void *addr, size_t length);
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
u64 iova_alloc(iova_domain_t *iovad, size_t sz);
void iova_free(iova_domain_t *iovad, u64 addr, size_t sz);
bool sart_add_allowed_region(sart_dev_t *sart, void *paddr, size_t sz);
bool sart_remove_allowed_region(sart_dev_t *sart, void *paddr, size_t sz);
bool sart_covers(sart_dev_t *sart, u64 paddr, size_t sz);

#endif
