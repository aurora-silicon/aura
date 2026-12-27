/* SPDX-License-Identifier: MIT */

#ifndef HV_VGIC_H
#define HV_VGIC_H

#define VIRQ_QUEUE_SIZE 32

//========
// Offsets
//========

//
// Distributor offsets
//
#define GIC_DIST_CTLR       0x0
#define GIC_DIST_TYPER      0x4
#define GIC_DIST_IIDR       0x8
#define GIC_DIST_TYPER2     0xC
#define GIC_DIST_STATUSR    0x10
#define GIC_DIST_SETSPI_NSR 0x40
#define GIC_DIST_CLRSPI_NSR 0x48
#define GIC_DIST_SETSPI_SR  0x50
#define GIC_DIST_CLRSPI_SR  0x58

#define GIC_DIST_IGROUPR0  0x80
#define GIC_DIST_IGROUPR31 0xFC

#define GIC_DIST_ISENABLER0  0x100
#define GIC_DIST_ISENABLER31 0x17C

#define GIC_DIST_ICENABLER0  0x180
#define GIC_DIST_ICENABLER31 0x1FC

#define GIC_DIST_ISPENDR0  0x200
#define GIC_DIST_ISPENDR31 0x27C

#define GIC_DIST_ICPENDR0  0x280
#define GIC_DIST_ICPENDR31 0x2FC

#define GIC_DIST_ISACTIVER0  0x300
#define GIC_DIST_ISACTIVER31 0x37C

#define GIC_DIST_ICACTIVER0  0x380
#define GIC_DIST_ICACTIVER31 0x3FC

#define GIC_DIST_IPRIORITYR0   0x400
#define GIC_DIST_IPRIORITYR254 0x7F8

//
// Apple platforms only support affinity routing *on*, so these are RAZ/WI.
//
#define GIC_DIST_ITARGETSR0   0x800
#define GIC_DIST_ITARGETSR254 0xBF8

#define GIC_DIST_ICFGR0  0xC00
#define GIC_DIST_ICFGR63 0xCFC

#define GIC_DIST_SGIR 0xF00

#define GIC_DIST_IROUTER32   0x6100
#define GIC_DIST_IROUTER1019 0x7FD8

//
// Redistributor offsets
//
#define GIC_REDIST_CTLR      0x0
#define GIC_REDIST_IIDR      0x4
#define GIC_REDIST_TYPER     0x8
#define GIC_REDIST_STATUSR   0x10
#define GIC_REDIST_WAKER     0x14
#define GIC_REDIST_MPAMIDR   0x18
#define GIC_REDIST_PARTIDR   0x1C
#define GIC_REDIST_SETLPIR   0x40
#define GIC_REDIST_CLRLPIR   0x48
#define GIC_REDIST_PROPBASER 0x70
#define GIC_REDIST_PENDBASER 0x78
#define GIC_REDIST_INVLPIR   0xA0
#define GIC_REDIST_INVALLR   0xB0
#define GIC_REDIST_SYNCR     0xC0

//
// SGI base relative registers in the redistributor
//
#define GIC_REDIST_IGROUPR0    0x10080
#define GIC_REDIST_ISENABLER0  0x10100
#define GIC_REDIST_ICENABLER0  0x10180
#define GIC_REDIST_ISPENDR0    0x10200
#define GIC_REDIST_ICPENDR0    0x10280
#define GIC_REDIST_ISACTIVER0  0x10300
#define GIC_REDIST_ICACTIVER0  0x10380
#define GIC_REDIST_IPRIORITYR0 0x10400
#define GIC_REDIST_IPRIORITYR7 0x1041C
#define GIC_REDIST_ICFGR0      0x10C00
#define GIC_REDIST_ICFGR1      0x10C04
#define GIC_REDIST_IGRPMODR0   0x10D00
#define GIC_REDIST_NSACR       0x10E00

#define ICH_LR_VIRTUAL_MASK    0xffff
#define ICH_LR_VIRTUAL_SHIFT   0
#define ICH_LR_CPUID_MASK      0x7
#define ICH_LR_CPUID_SHIFT     10
#define ICH_LR_PHYSICAL_MASK   0x1fff
#define ICH_LR_PHYSICAL_SHIFT  32
#define ICH_LR_STATE_MASK      0x3
#define ICH_LR_STATE_SHIFT     62
#define ICH_LR_STATE_PENDING   (1ULL << 62)
#define ICH_LR_STATE_ACTIVE    (1ULL << 63)
#define ICH_LR_PRIORITY_MASK   0xff
#define ICH_LR_PRIORITY_SHIFT  48
#define ICH_LR_HW_MASK         0x1
#define ICH_LR_HW_SHIFT        61
#define ICH_LR_GRP_MASK        0x1
#define ICH_LR_GRP_SHIFT       60
#define ICH_LR_MAINTENANCE_IRQ (1ULL << 41)
#define ICH_LR_GRP1            (1ULL << 60)
#define ICH_LR_HW              (1ULL << 61)

#define ICH_SGI_IRQMODE_SHIFT   40
#define ICH_SGI_IRQMODE_MASK    0x1
#define ICH_SGI_TARGET_OTHERS   1ULL
#define ICH_SGI_TARGET_LIST     0
#define ICH_SGI_IRQ_SHIFT       24
#define ICH_SGI_IRQ_MASK        0xf
#define ICH_SGI_TARGETLIST_MASK 0xffff
#define ICH_SGI_RS_SHIFT        44
#define ICH_SGI_RS_MASK         0xf
#define ICH_SGI_AFF1(x)         (((x) >> 16) & 0xFF)
#define ICH_SGI_AFF2(x)         (((x) >> 32) & 0xFF)
#define ICH_SGI_AFF3(x)         (((x) >> 48) & 0xFF)

//========
// Structs
//========

/**
 * Emulated GICv3 distributor state backed by MMIO trap handlers.
 */
typedef struct vgicv3_distributor_registers {
    unsigned int gicd_ctl_reg;
    unsigned int gicd_type_reg;
    unsigned int gicd_imp_id_reg;
    unsigned int gicd_type_reg_2;
    unsigned int gicd_err_sts;

    unsigned int gicd_interrupt_group_regs[32];
    unsigned int gicd_interrupt_set_enable_regs[32];
    unsigned int gicd_interrupt_set_pending_regs[32];
    unsigned int gicd_interrupt_set_active_regs[32];
    unsigned int gicd_interrupt_priority_regs[255];
    unsigned int gicd_interrupt_config_regs[64];
    unsigned long gicd_interrupt_router_regs[988];
} vgicv3_dist;

/*
 * Redistributor state (RD and SGI frames).
 */
typedef struct vgicv3_redistributor_rd_region {
    unsigned int gicr_ctl_reg;
    unsigned int gicr_iidr;
    uint64_t gicr_type_reg;
    unsigned int gicr_status_reg;
    unsigned int gicr_wake_reg;
    unsigned int gicr_mpamidr;
    unsigned int gicr_partidr;
    uint64_t gicr_propbaser;
    uint64_t gicr_pendbaser;
} vgicv3_redistributor_rd_region_t;

typedef struct vgicv3_redistributor_sgi_region {
    unsigned int gicr_igroupr0;
    unsigned int gicr_isenabler0;
    unsigned int gicr_ispendr0;
    unsigned int gicr_isactiver0;
    /* Keep SGI (0..15) and PPI (16..31) priority words contiguous for byte indexing. */
    unsigned int gicr_sgi_ipriority_reg[4];
    unsigned int gicr_ppi_ipriority_reg[4];
    unsigned int gicr_icfgr0;
    unsigned int gicr_icfgr1;
    unsigned int gicr_igrpmodr0;
    unsigned int gicr_nsacr;
} vgicv3_redistributor_sgi_region_t;

typedef struct vgicv3_redistributor_region {
    vgicv3_redistributor_rd_region_t rd_region;
    vgicv3_redistributor_sgi_region_t sgi_region;
} vgicv3_vcpu_redist;

/* vGIC */

void hv_vgicv3_init(void);
void hv_vgicv3_init_dist_registers(void);
void hv_vgicv3_init_redist_registers(void);

u8 hv_vgic3_get_priority(u64 intd);
u8 hv_vgic3_get_priority_cpu(int cpu, u64 intd);
/* GICR_ISENABLER0 of that CPU's redistributor (SGI/PPI enables). */
u32 hv_vgic3_redist_enabled0(int cpu);
/* Number of SPIs enabled in GICD_ISENABLER<n>; the first `max` INTIDs go to first[]. */
u32 hv_vgic3_dist_enabled_spis(u32 *first, u32 max);
/* D1: a carrier-emulated SPI's GICD_ISENABLER bit and GICD_IROUTER value (hv_vdev_spi.h). */
bool hv_vgic3_spi_enabled(u32 intid);
u64 hv_vgic3_spi_route(u32 intid);
u16 hv_vgic3_num_cpus(void);
int hv_vgic3_cpu_for_frame(u16 frame);

u64 hv_vgic3_read_lr(u32 lr_num);
void hv_vgic3_write_lr(u32 lr_num, u64 lr_val);

/* Implemented ICH_LR<n>_EL2 count, discovered from ICH_VTR_EL2 at init. */
u32 hv_vgic3_num_lrs(void);

void hv_vgic3_set_igrpen1(u64 reg);
u64 hv_vgic3_get_igrpen1(void);

typedef struct {
    u32 vintid;
    u8 priority;
    bool active;
    bool pending;
    bool hw_status;
    u64 hw_irq;
} virq_t;

typedef struct {
    virq_t buf[VIRQ_QUEUE_SIZE];
    u32 head;
    u32 tail;
    u32 dropped; /* count of pushes rejected because the ring was full */
    spinlock_t p_lock;
} virq_queue_t;

static inline void virq_queue_init(virq_queue_t *q)
{
    q->head = q->tail = 0;
    q->dropped = 0;
    spin_init(&q->p_lock);
}

static inline bool virq_queue_push(virq_queue_t *q, const virq_t *v)
{
    bool result = false;
    spin_lock(&q->p_lock);

    u32 head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    u32 tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    if ((head - tail) < VIRQ_QUEUE_SIZE) {
        q->buf[head & (VIRQ_QUEUE_SIZE - 1)] = *v;
        __atomic_store_n(&q->head, head + 1, __ATOMIC_RELEASE);
        result = true;
    } else {
        /*
         * The ring is full. Callers historically discarded this return value,
         * so an overflow silently lost an interrupt (violating stress gate V0).
         * Record it instead: the count is snapshotable out of band and turns a
         * silent drop into an observable, diagnosable event without changing the
         * fast path when the ring is not full.
         */
        q->dropped++;
    }

    sysop("dsb ishst");
    spin_unlock(&q->p_lock);
    return result;
}

static inline bool virq_queue_pop(virq_queue_t *q, virq_t *out)
{
    u32 tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    u32 head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    if (tail == head)
        return false;

    *out = q->buf[tail & (VIRQ_QUEUE_SIZE - 1)];
    __atomic_store_n(&q->tail, tail + 1, __ATOMIC_RELEASE);

    sysop("dsb ishst");
    return true;
}

static inline bool virq_queue_peek_best(virq_queue_t *q, virq_t *out)
{
    if (__atomic_load_n(&q->tail, __ATOMIC_RELAXED) == __atomic_load_n(&q->head, __ATOMIC_ACQUIRE))
        return false;

    bool found = false;
    virq_t best = {.priority = 0xff};
    spin_lock(&q->p_lock);
    u32 tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    u32 head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    for (u32 idx = tail; idx != head; idx++) {
        virq_t cur = q->buf[idx & (VIRQ_QUEUE_SIZE - 1)];
        if (!found || cur.priority < best.priority) {
            best = cur;
            found = true;
        }
    }
    spin_unlock(&q->p_lock);
    if (found)
        *out = best;
    return found;
}

static inline bool virq_queue_pop_best(virq_queue_t *q, u32 max_prio_exclusive, virq_t *out)
{
    if (__atomic_load_n(&q->tail, __ATOMIC_RELAXED) == __atomic_load_n(&q->head, __ATOMIC_ACQUIRE))
        return false;

    bool found = false;
    u32 best_idx = 0;
    virq_t best = {.priority = 0xff};
    spin_lock(&q->p_lock);
    u32 tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    u32 head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    for (u32 idx = tail; idx != head; idx++) {
        virq_t cur = q->buf[idx & (VIRQ_QUEUE_SIZE - 1)];
        if ((u32)cur.priority < max_prio_exclusive && (!found || cur.priority < best.priority)) {
            best = cur;
            best_idx = idx;
            found = true;
        }
    }
    if (found) {
        for (u32 idx = best_idx; idx != tail; idx--) {
            q->buf[idx & (VIRQ_QUEUE_SIZE - 1)] = q->buf[(idx - 1) & (VIRQ_QUEUE_SIZE - 1)];
        }
        __atomic_store_n(&q->tail, tail + 1, __ATOMIC_RELEASE);
        sysop("dsb ishst");
    }
    spin_unlock(&q->p_lock);
    if (found)
        *out = best;
    return found;
}

void hv_vgic3_set_it_lines(u32 it_lines);
#endif // HV_VGIC_H
