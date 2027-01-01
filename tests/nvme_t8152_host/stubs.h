/* SPDX-License-Identifier: MIT */
/* Host stand-ins for the aura headers src/nvme.c and src/rtkit.c include. */
#ifndef NVME_T8152_HOST_STUBS_H
#define NVME_T8152_HOST_STUBS_H

#include <assert.h>
#include <stdio.h>

#include "../rtkit_boot_host/stubs.h"

typedef long s64;
static inline int smp_id(void)
{
    return 0;
}
static inline int pmgr_adt_is_powered(const char *path)
{
    (void)path;
    return 1;
}
static inline int pmgr_name_is_powered(u32 die, const char *name)
{
    (void)die;
    (void)name;
    return 1;
}
#define PMGR_PS_ACTIVE 0xf
struct pmgr_gate {
    u32 entry;
    u16 id;
    u8 die;
    bool found;
    bool virt;
    const char *name;
    u64 psreg;
    u16 parent[2];
};
static inline int pmgr_device_count(void)
{
    return 0;
}
static inline int pmgr_device_at(u32 index, struct pmgr_gate *gate)
{
    (void)index;
    (void)gate;
    return -1;
}

/* Queues and firmware buffers come from the model's RAM, where the coprocessor finds them. */
#define memalign host_memalign
#define free     host_free
void *host_memalign(size_t align, size_t size);
void host_free(void *p);

#define max(a, b) ((a) > (b) ? (a) : (b))
#define SZ_4K     0x1000UL

enum {
    T6040 = 0x6040,
    T6041 = 0x6041,
    T6051 = 0x6051,
    T8132 = 0x8132,
    T8140 = 0x8140,
    T8142 = 0x8142,
};

/* exception.h / utils.h */
enum exc_guard_t {
    GUARD_OFF = 0,
    GUARD_SKIP,
    GUARD_MARK,
    GUARD_RETURN,
    GUARD_TYPE_MASK = 0xff,
    GUARD_SILENT = 0x100,
};
static __attribute__((unused)) volatile enum exc_guard_t exc_guard;
static __attribute__((unused)) volatile int exc_count;
#ifndef sysop
#define sysop(op) ((void)(op))
#endif

/* utils.h */
#undef read32
#undef write32
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
static inline u32 set32(u64 addr, u32 set)
{
    u32 val = read32(addr) | set;
    write32(addr, val);
    return val;
}
static inline u32 mask32(u64 addr, u32 clear, u32 set)
{
    u32 val = (read32(addr) & ~clear) | set;
    write32(addr, val);
    return val;
}
#define clear32(addr, clear) mask32(addr, clear, 0)
static inline void write64_lo_hi(u64 addr, u64 val)
{
    write32(addr, val);
    write32(addr + 4, val >> 32);
}
int poll32(u64 addr, u32 mask, u32 target, u32 timeout);
u64 get_ticks(void);
#define ticks_to_usecs(t) ((u64)(t))
#define ticks_to_msecs(t) ((u64)(t) / 1000)

struct vector_args {
    void *entry;
};
extern struct vector_args next_stage;

/* xnuboot.h */
extern struct {
    u64 phys_base, mem_size;
} cur_boot_args;

/* adt.h */
#undef ADT_GETPROP
#define ADT_GETPROP(adt, node, name, val) adt_no_prop(val)
static inline int adt_no_prop(void *val)
{
    (void)val;
    return -1;
}
struct adt_segment_ranges {
    u64 phys, iova, remap;
    u32 size, unk;
};
int adt_path_offset_trace(const void *adt, const char *path, int *offsets);
int adt_get_reg(const void *adt, int *path, const char *prop, int idx, u64 *addr, u64 *size);
const void *adt_get_property(const void *adt, int node, const char *name);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);

/* asc.h, sart.h, pmgr.h, pcie.h: the rest of what nvme.c uses, for other SoCs only */
#define PMGR_DIE_ID GENMASK(31, 28)
asc_dev_t *asc_init(const char *path);
void asc_free(asc_dev_t *asc);
u32 asc_cpu_status(asc_dev_t *asc);
struct sart_entry {
    u8 index, flags;
    u64 paddr, size;
};
sart_dev_t *sart_init(const char *path);
void sart_free(sart_dev_t *sart);
void sart_release(sart_dev_t *sart);
int sart_get_entries(sart_dev_t *sart, struct sart_entry *entries, int max);
bool sart_set_entries(sart_dev_t *sart, const struct sart_entry *entries, int count);
bool sart_get_allowed(sart_dev_t *sart, int index, u64 *paddr, size_t *sz);
bool sart_set_allowed(sart_dev_t *sart, int index, u64 paddr, size_t sz);
bool sart_clear_entry(sart_dev_t *sart, int index);
int pmgr_reset(int die, const char *name);
int pmgr_reset_held(int die, const char *name);
int pmgr_power_is_on(int die, const char *name);
int pcie_init(void);
int pcie_ans_power_on(void);
int pcie_ans_power_off(void);

#endif
