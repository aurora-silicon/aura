/* SPDX-License-Identifier: MIT */
/* Production MTP lifecycle replay; modeled ADT, MMIO and subordinate devices.
 * Failure model: docs/windows-mtp-handoff.md. No physical addresses are accessed. */
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define TYPES_H
#define UTILS_H
#define HV_H
#define PMGR_H
#define ASC_H
#define DART_H
#define DAPF_H
#define IOVA_H
#define RTKIT_H
#define MEMORY_H
#define HEAPBLOCK_H
#define XNUBOOT_H
#define __EXCEPTION_H__
typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
_Static_assert(sizeof(unsigned long) == sizeof(u64), "LP64 host required");
#define PACKED __attribute__((packed))
#define BIT(x) (1ULL << (x))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define T8112 0x8112
#define T8132 0x8132
#define T8142 0x8142
#define T6020 0x6020
#define T6051 0x6051
#define SZ_16K 16384
#define SZ_32M (32ULL << 20)
#define USEC_PER_SEC 1000000
#define HV_STANDBY_CTL_QUERY 0ULL
enum exc_guard_t { GUARD_OFF, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_SILENT=0x100 };
static enum exc_guard_t exc_guard;
static int exc_count;
static u32 chip_id=T8142, board_id=0x24;
static u32 adt_chip_id=T8142, adt_board_id=0x24;
static u32 model_sid=0;
static u64 model_stage_pa=0x10020000000ULL;
static u64 model_sram_base=0x394c00000ULL;
static u64 model_dram_seg_base=0;
static u64 model_dock_irq=0x394b14000ULL;
static u64 model_dock_cfg=0x394b30000ULL;
static u64 model_dock_data=0x394b34000ULL;
static u64 model_dart_base=0x394800000ULL;
static u64 model_dart_size=0xc000;
static u64 model_dapf_base=0x394810000ULL;
static u64 model_dapf_size=0x4000;
static u64 model_mtp_base=0x394600000ULL;
static u64 model_mtp_size=0x88000;
static const char *model_str="Mac17,3";
static const char *model_mtp_compat="iop,ascwrap-v6";
static struct {
    u64 phys_base, mem_size;
    void *devtree;
    u64 virt_base, devtree_size, top_of_kernel_data;
    struct { u64 base, stride, height; } video;
} cur_boot_args={0x10000000000ULL, 0x400000000ULL, (void *)0x10001000000ULL, 0x10000000000ULL,
                 0x80000, 0x10010000000ULL, {0x103fc000000ULL, 16384, 1024}};
#include "src/mcc.h"
size_t mcc_carveout_count;
struct mcc_carveout mcc_carveouts[4];
#include "src/hv/windows/hv_s2r_mtp.h"
#include "src/hv/windows/hv_s2r_mtp_dart.h"
typedef struct { unsigned marker; } asc_dev_t;
typedef struct { unsigned marker; } dart_dev_t;
typedef struct { unsigned marker; } iova_domain_t;
typedef struct { unsigned marker; } rtkit_dev_t;
/* Modeled snapshot boundary; production RTKit is replayed separately. */
struct rtkit_rejection { unsigned reason; u64 msg0, msg1; };
struct rtkit_notification_counts { u64 app, debug, oslog_notifications; };
static asc_dev_t asc_obj; static dart_dev_t dart_obj;
static iova_domain_t iova_obj; static rtkit_dev_t rtkit_obj;
static const char *scenario;
static bool is(const char *name) { return !strcmp(scenario, name); }
static unsigned reads, writes, starts, stops, maps, grants, polls, power_checks, translations, aborts;
static unsigned dapf_std_calls, dapf_t8132_calls, ctxr_checks;
static unsigned ap_idle_sends, ap_on_sends, asc_cleans, rtkit_cleans;
static bool running, mapped, pool, sram, early, cleaned, prepared_power;
static bool standby_epoch, soc_commit_ready, asc_pending_msg;
static u32 ap_answers, ap_state=HV_S2R_MTP_STATE_ON;
static u64 clock_us;
static u32 tcr, ttbr, enable, tlbi;
static unsigned char staging[0x200000];
static u64 heapblock_high_water(void) { return is("heap-overlap") ? model_stage_pa + 0x4000ULL : cur_boot_args.phys_base + 0x18000000ULL; }
static bool hv_windows_mtp_enabled(void) { return !is("disabled"); }
static bool hv_windows_check_range_ctxr(u64 base, u64 size) {
    assert(base == model_stage_pa && size == 0x200000ULL);
    ++ctxr_checks;
    return !is("ctxr-overlap");
}
static void hv_windows_abort_guest(void) { ++aborts; }
static u64 hv_host_counter(void) { return clock_us += 10000; }
static u64 hv_standby_ctl(u64 op) { assert(op == HV_STANDBY_CTL_QUERY); return standby_epoch ? 1ULL : 0ULL; }
static int hv_s2r_soc_can_commit(void) { return soc_commit_ready ? 1 : 0; }
static void udelay(u32 us) { clock_us += us; }
#define mrs(reg) 1000000ULL
static void model_sysop(const char *op) { assert(!strcmp(op,"dsb sy") || !strcmp(op,"isb")); }
#define sysop(op) model_sysop(op)
static u64 timeout_calculate(u32 delay) { return clock_us + delay; }
static bool timeout_expired(u64 deadline) { clock_us += 10000; return clock_us >= deadline; }
static u32 read32(u64 address) {
    assert(prepared_power); ++reads;
    if (is("mmio-fault") && reads == 1) ++exc_count;
    if (address == model_dock_data + 0x2cULL) {
        if (is("readiness-mmio")) ++exc_count;
        return is("no-init") ? 0 : 12;
    }
    assert(address >= model_dart_base && address < model_dart_base + model_dart_size);
    u64 off = address - model_dart_base;
    if (off == 0x200) return is("locked");
    if (off == 0xc00) return enable;
    if (off == 0x1000 + 4 * model_sid) return tcr;
    if (off == 0x1400 + 4 * model_sid) return ttbr;
    if (off == 0x80) return tlbi;
    assert(!"unexpected register read");
    return 0;
}
static void write32(u64 address, u32 value) {
    ++writes;
    u64 off = address - model_dart_base;
    if (off == 0x1000 + 4 * model_sid) tcr = (is("stop-fail") || is("t8132-disable-stop-fail")) ? 1 : value;
    else if (off == 0xc20) { assert(value == (u32)BIT(model_sid)); enable = 0; }
    else if (off == 0x80) { assert(value == ((1U << 8) | model_sid)); tlbi = 0; }
    else assert(!"unexpected register write");
}
static int poll32(u64 address, u32 mask, u32 target, u32 timeout) {
    assert(timeout == 100); return (read32(address) & mask) != target;
}
static int pmgr_adt_power_enable(const char *path) {
    (void)path; ++power_checks; assert(!reads && !writes);
    return is("power-fail") ? -1 : 0;
}
static int pmgr_adt_is_powered(const char *path) {
    (void)path; return is("power-inactive") ? 0 : 1;
}
static asc_dev_t *asc_init(const char *path) {
    assert(!strcmp(path,"/arm-io/mtp")); prepared_power = true;
    return is("asc-allocation") ? NULL : &asc_obj;
}
static bool asc_cpu_running(asc_dev_t *asc) { assert(asc == &asc_obj); return running; }
static void asc_cpu_stop(asc_dev_t *asc) { assert(asc == &asc_obj); ++stops; running=false; }
static bool asc_can_recv(asc_dev_t *asc) { assert(asc == &asc_obj); return asc_pending_msg; }
static void asc_clean(asc_dev_t *asc) { assert(asc == &asc_obj); ++asc_cleans; }
static int dapf_init(const char *path, int index) {
    assert(chip_id != T8132 && !strcmp(path,"/arm-io/dart-mtp") && index == 1);
    ++dapf_std_calls;
    return is("dapf") ? -1 : 0;
}
static int dapf_init_t8132_halted(const char *path, int index) {
    assert(chip_id == T8132 && !strcmp(path,"/arm-io/dart-mtp") && index == 1);
    ++dapf_t8132_calls;
    return is("t8132-dapf") ? -1 : 0;
}
static dart_dev_t *dart_init_adt(const char *path, int index, int sid, bool keep) {
    assert(!strcmp(path,"/arm-io/dart-mtp") && !index && sid == (int)model_sid && !keep);
    if (is("dart-allocation")) return NULL;
    tcr=1; ttbr=1; enable=(u32)BIT(model_sid); return &dart_obj;
}
static bool dart_is_locked(dart_dev_t *dart) { assert(dart == &dart_obj); return false; }
static iova_domain_t *iovad_init(u64 base, u64 limit) {
    assert(base == SZ_32M && limit == SZ_32M+0x10000000ULL);
    return is("iova-allocation") ? NULL : &iova_obj;
}
static void *model_memset(void *p, int value, size_t size) {
    assert(p == (void *)model_stage_pa && value == 0 && size == sizeof(staging));
    return memset(staging, value, size);
}
static void dc_cvac_range(void *p, size_t size) {
    assert(p == (void *)model_stage_pa && size == sizeof(staging));
    for (size_t i=0; i<size; ++i) assert(!staging[i]);
    cleaned=true;
}
static int dart_map(dart_dev_t *dart, uintptr_t dva, void *p, size_t size) {
    assert(dart == &dart_obj && dva == 0x1800000 && p == (void *)model_stage_pa && size == 0x100000 && cleaned);
    mapped=!is("dart-map"); return mapped ? 0 : -1;
}
static void *dart_translate_silent(dart_dev_t *dart, uintptr_t dva) {
    assert(dart == &dart_obj && mapped && dva >= 0x1800000 && dva < 0x1900000 && !(dva & 16383));
    ++translations;
    if (is("translation") && dva == 0x18fc000) return NULL;
    return (void *)(model_stage_pa + dva - 0x1800000);
}
static rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *asc, dart_dev_t *dart, iova_domain_t *domain, void *sart, bool wait) {
    assert(!strcmp(name,"mtp-handoff") && asc == &asc_obj && dart == &dart_obj && domain == &iova_obj && !sart && !wait && translations == 64);
    return is("rtkit-allocation") ? NULL : &rtkit_obj;
}
static bool rtkit_set_phys_window(rtkit_dev_t *rtk, u64 base, size_t size) {
    assert(rtk == &rtkit_obj && base == model_sram_base && size == 0x100000);
    sram=true; return !is("sram-window");
}
static bool rtkit_set_buffer_pool(rtkit_dev_t *rtk, u64 base, size_t size) {
    assert(rtk == &rtkit_obj && base == model_stage_pa + 0x100000ULL && size == 0x100000 && sram);
    ++grants; pool=true; return !is("pool-map");
}
static bool rtkit_set_early_ap_power(rtkit_dev_t *rtk, bool value) {
    assert(rtk == &rtkit_obj && value && pool); early=true; return true;
}
static bool rtkit_boot_timed(rtkit_dev_t *rtk, u32 timeout) {
    assert(rtk == &rtkit_obj && early && timeout == 3000000); ++starts; running=true;
    return !(is("boot-timeout") || is("t8132-disable-clean-stop") || is("t8132-disable-stop-fail"));
}
static int rtkit_service_quiet(rtkit_dev_t *rtk, int count) {
    assert(rtk == &rtkit_obj && count == 4); ++polls;
    if (is("service-mmio")) ++exc_count;
    return is("service-fail") || (is("runtime-fail") && maps) ? -1 : 0;
}
static bool rtkit_send_ap_power_quiet(rtkit_dev_t *rtk, bool on) {
    assert(rtk == &rtkit_obj);
    if (on) ++ap_on_sends;
    else ++ap_idle_sends;
    return true;
}
static void rtkit_get_ap_power(const rtkit_dev_t *rtk, u32 *answers, u32 *state) {
    assert(rtk == &rtkit_obj);
    *answers = ap_answers;
    *state = ap_state;
}
static void rtkit_clean(rtkit_dev_t *rtk) { assert(rtk == &rtkit_obj); ++rtkit_cleans; }
static bool __attribute__((unused)) rtkit_get_first_rejection(const rtkit_dev_t *rtk, struct rtkit_rejection *out) {
    assert(rtk == &rtkit_obj);
    *out = (struct rtkit_rejection){3, 0x123456789abcdef0ULL, 2};
    return true;
}
static bool __attribute__((unused)) rtkit_get_notification_counts(const rtkit_dev_t *rtk, struct rtkit_notification_counts *out) {
    assert(rtk == &rtkit_obj);
    *out = (struct rtkit_notification_counts){2, 1, 3};
    return true;
}
static int hv_map_hw(u64 ipa, u64 pa, u64 size) {
    assert(ipa == 0x1800000 && pa == model_stage_pa && size == 0x100000 && pool);
    ++maps; return is("stage2-map") || (is("final-map") && maps == 2) ? -1 : 0;
}
#include "src/adt.h"
#define ADT_PROP_STRIDE 64
#define ADT_PROP_PER_NODE 8
static _Alignas(8) u8 adt_storage[2 * ADT_PROP_PER_NODE * ADT_PROP_STRIDE];
static int adt_prop_counts[2];
void *adt = adt_storage;
static void adt_add_range(int node, const char *name, u64 base, u64 size) {
    assert(node == 7 || node == 8);
    int bucket = node - 7;
    int idx = adt_prop_counts[bucket]++;
    assert(idx < ADT_PROP_PER_NODE);
    u8 *slot = adt_storage + (bucket * ADT_PROP_PER_NODE + idx) * ADT_PROP_STRIDE;
    struct adt_property *prop = (struct adt_property *)slot;
    memset(slot, 0, ADT_PROP_STRIDE);
    assert(strlen(name) < sizeof(prop->name));
    memcpy(prop->name, name, strlen(name) + 1);
    prop->size = 16;
    u64 range[2] = {base, size};
    memcpy(prop->value, range, sizeof(range));
}
int adt_get_property_count(const void *tree, int node) {
    assert(tree == adt_storage);
    return (node == 7 || node == 8) ? adt_prop_counts[node - 7] : 0;
}
int adt_first_property_offset(const void *tree, int node) {
    assert(tree == adt_storage);
    if ((node == 7 || node == 8) && adt_prop_counts[node - 7] > 0)
        return (node - 7) * ADT_PROP_PER_NODE * ADT_PROP_STRIDE;
    return -1;
}
int adt_next_property_offset(const void *tree, int offset) {
    assert(tree == adt_storage);
    assert(offset >= 0 && offset % ADT_PROP_STRIDE == 0);
    int slot = offset / ADT_PROP_STRIDE;
    int bucket = slot / ADT_PROP_PER_NODE;
    int idx = slot % ADT_PROP_PER_NODE;
    assert(bucket == 0 || bucket == 1);
    return (idx + 1 < adt_prop_counts[bucket]) ? offset + ADT_PROP_STRIDE : -1;
}
static const char *paths[]={"/","/chosen","/arm-io/mtp","/arm-io/dart-mtp","/arm-io/dart-mtp/mapper-mtp","/arm-io/dockchannel-mtp","/arm-io/dockchannel-mtp/mtp-transport","/chosen/memory-map","/chosen/carveout-memory-map"};
int adt_path_offset(const void *tree, const char *path) {
    (void)tree;
    if (is("desktop-no-mtp") && (!strcmp(path, "/arm-io/mtp") || !strcmp(path, "/arm-io/dart-mtp") ||
                                 !strcmp(path, "/arm-io/dockchannel-mtp")))
        return -1;
    if (is("t8132-carveout-absent") && !strcmp(path, "/chosen/carveout-memory-map"))
        return -1;
    for(unsigned i=0; i<ARRAY_SIZE(paths); ++i) if(!strcmp(paths[i],path)) return i;
    return -1;
}
int adt_path_offset_trace(const void *tree, const char *path, int *out) { return out[0]=adt_path_offset(tree,path); }
int adt_first_child_offset(const void *tree, int node) { (void)tree; (void)node; return -1; }
bool adt_is_compatible(const void *tree, int node, const char *value) {
    (void)tree;
    if(is("compatible")) return false;
    if(is("dock-compatible") && node==5) return false;
    return (node==2 && !strcmp(value, model_mtp_compat)) ||
           (node==3 && !strcmp(value,"dart,t8110")) ||
           (node==4 && !strcmp(value,"iommu-mapper")) ||
           (node==5 && !strcmp(value,"dockchannel,t8002"));
}
const void *adt_getprop(const void *tree, int node, const char *name, u32 *length) {
    (void)tree; static u32 value; static u64 segments[12];
    if(length) *length=4;
    if(node==0 && !strcmp(name,"model")) {
        if (is("model")) { if (length) *length=1; return ""; }
        if (length) *length=(u32)strlen(model_str)+1;
        return model_str;
    }
    if(node==1 && !strcmp(name,"chip-id")) value=adt_chip_id;
    else if(node==1 && !strcmp(name,"board-id")) value=adt_board_id;
    else if(node==4 && !strcmp(name,"reg")) value=is("sid") ? 32 : model_sid;
    else if(node==4 && !strcmp(name,"AAPL,phandle")) value=239;
    else if((node==2 || node==6) && !strcmp(name,"iommu-parent")) value=is("mapper") ? 238 : 239;
    else if(node==2 && !strcmp(name,"segment-ranges")) {
        if (is("sram-in-dram")) {
            u64 dram_only[]={0x100054f4000ULL,0x10c0000,0x100054f4000ULL,0xa00003000ULL};
            memcpy(segments,dram_only,sizeof(dram_only));
            if(length) *length=sizeof(dram_only);
            return segments;
        }
        u64 dram_base = model_dram_seg_base ? model_dram_seg_base : cur_boot_args.phys_base+0x54f4000ULL;
        u64 data[]={model_sram_base,0x1000000,model_sram_base,0x300054000ULL,
                    model_sram_base+0x54000ULL,0x1054000,model_sram_base+0x54000ULL,0x20006c000ULL,
                    dram_base,0x10c0000,dram_base,0xa00003000ULL};
        memcpy(segments,data,sizeof(data));
        if(is("segment-overflow")) segments[8]=segments[10]=UINT64_MAX-1;
        if(is("segment-alias")) segments[9]=0x1000000;
        if(length) *length=is("segment-size") ? 95 : sizeof(segments); return segments;
    } else if(!strcmp(name,"clock-gates")) {
        if(node!=2) return NULL;
        value=1; if(length) *length=(is("power-fail") || is("power-inactive")) ? 4 : is("gates-size") ? 3 : 0;
    } else return NULL;
    return &value;
}
int adt_get_reg(const void *tree, int *path, const char *name, int index, u64 *base, u64 *size) {
    (void)tree; assert(!strcmp(name,"reg"));
    if(path[0]==2 && index==0) { *base=model_mtp_base; *size=model_mtp_size; }
    else if(path[0]==3 && index==0) { *base=model_dart_base; *size=model_dart_size; }
    else if(path[0]==3 && index==1) { *base=model_dapf_base; *size=model_dapf_size; }
    else if(path[0]==5 && index==1) { *base=model_dock_irq; *size=0x1000; }
    else if(path[0]==5 && index==2) { *base=model_dock_cfg; *size=0x1000; }
    else if(path[0]==5 && index==3) { *base=model_dock_data; *size=is("data-reg") ? 0x20 : 0x1000; }
    else return -1;
    return 0;
}
/* Aura formats 64-bit u64 with %lx/%lu on freestanding LP64; forward on Darwin LP64. */
static int mtp_host_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int rc = vprintf(fmt, ap);
    va_end(ap);
    return rc;
}
#define memset model_memset
#define printf mtp_host_printf
#include "src/hv/windows/mtp_handoff.c"
#undef printf
#undef memset
int main(int argc, char **argv) {
    assert(argc==2); scenario=argv[1]; memset(staging,0xaa,sizeof(staging));
    if(is("t8112-ascwrap-v4")) {
        chip_id=adt_chip_id=T8112; board_id=adt_board_id=0x28;
        model_str="Mac14,2"; model_mtp_compat="iop,ascwrap-v4"; model_sid=1;
        model_stage_pa=0x900000000ULL;
        model_sram_base=0x4ec00000ULL;
        model_dock_irq=0x4eb14000ULL; model_dock_cfg=0x4eb30000ULL; model_dock_data=0x4eb34000ULL;
        model_dart_base=0x4e808000ULL; model_dart_size=0x4000;
        model_dapf_base=0x4e80c000ULL; model_dapf_size=0x4000;
        model_mtp_base=0x4e400000ULL; model_mtp_size=0x6c000;
        cur_boot_args.phys_base=0x800000000ULL;
        cur_boot_args.mem_size=0x200000000ULL; /* 8 GiB: [0x800000000, 0xA00000000) */
        cur_boot_args.devtree=(void *)0x801000000ULL;
        cur_boot_args.virt_base=0x800000000ULL;
        cur_boot_args.top_of_kernel_data=0x810000000ULL;
        cur_boot_args.video.base=0x9fc000000ULL;
    } else if(is("m2-ascwrap-v4")) {
        chip_id=adt_chip_id=T6020; board_id=adt_board_id=0x04;
        model_str="Mac14,9"; model_mtp_compat="iop,ascwrap-v4"; model_sid=1;
        model_stage_pa=0x10020000000ULL;
        model_sram_base=0x2a9c00000ULL;
        model_dock_irq=0x2a9b14000ULL; model_dock_cfg=0x2a9b30000ULL; model_dock_data=0x2a9b34000ULL;
        model_dart_base=0x2a9808000ULL; model_dart_size=0x4000;
        model_dapf_base=0x2a980c000ULL; model_dapf_size=0x4000;
        model_mtp_base=0x2a9400000ULL; model_mtp_size=0x6c000;
    } else if(is("t6051-ascwrap-v6")) {
        chip_id=adt_chip_id=T6051; board_id=adt_board_id=0x0e;
        model_str="Mac17,6"; model_mtp_compat="iop,ascwrap-v6"; model_sid=0;
        model_stage_pa=0x10100000000ULL;
        model_sram_base=0x294c00000ULL;
        model_dock_irq=0x294b14000ULL; model_dock_cfg=0x294b30000ULL; model_dock_data=0x294b34000ULL;
        model_dart_base=0x294800000ULL; model_dart_size=0xc000;
        model_dapf_base=0x294810000ULL; model_dapf_size=0x4000;
        model_mtp_base=0x294600000ULL; model_mtp_size=0x88000;
    } else if(!strncmp(scenario, "t8132-", 6)) {
        chip_id=adt_chip_id=T8132; board_id=adt_board_id=0x2c;
        model_str="Mac16,12"; model_mtp_compat="iop,ascwrap-v6"; model_sid=0;
        model_stage_pa=MTP_T8132_STAGE_PA;
        model_sram_base=0x394c00000ULL;
        model_dock_irq=0x394b14000ULL; model_dock_cfg=0x394b30000ULL; model_dock_data=0x394b34000ULL;
        model_dart_base=0x394800000ULL; model_dart_size=0xc000;
        model_dapf_base=0x394810000ULL; model_dapf_size=0x4000;
        model_mtp_base=0x394600000ULL; model_mtp_size=0x88000;
        model_dram_seg_base=is("t8132-seg-outside-carveout") ? 0x100454f4000ULL : 0x100254f4000ULL;
        tcr=is("t8132-tcr-bad") ? (u32)BIT(3) : (u32)(BIT(1) | BIT(2));
        if(!is("t8132-carveout-absent")) {
            adt_add_range(8, "region-id-0", cur_boot_args.phys_base, cur_boot_args.mem_size);
            adt_add_range(8, "region-id-45", 0x10020000000ULL, 0x20000000ULL);
            adt_add_range(8, "region-id-181", 0x10100000000ULL, 0x0d468000ULL);
            if(is("t8132-carveout-overlap") || is("t8132-disable-not-owned"))
                adt_add_range(8, "region-id-344", model_stage_pa + 0x4000ULL, 0x4000ULL);
        }
    }
    if(is("chip")) chip_id=0x8112;
    if(is("board")) board_id=0x25;
    if(is("ram-outside")) cur_boot_args.mem_size=0x1000000;
    if(is("adt-overlap")) cur_boot_args.devtree=(void *)model_stage_pa;
    adt_add_range(7, "RAM0", cur_boot_args.phys_base, cur_boot_args.mem_size);
    adt_add_range(7, "SEPFW", is("firmware-overlap") ? model_stage_pa + 0x4000ULL
                                                     : cur_boot_args.phys_base + 0x1000000ULL,
                  0x4000ULL);
    mcc_carveout_count=1;
    mcc_carveouts[0]=(struct mcc_carveout){
        is("mcc-overlap") ? model_stage_pa + 0x8000ULL : cur_boot_args.phys_base + 0x2000000ULL,
        0x4000ULL,
    };
    if(is("fb-overlap")) {
        cur_boot_args.video.base=model_stage_pa - 0x10000ULL;
        cur_boot_args.video.stride=0x10000;
        cur_boot_args.video.height=4;
    }
    if(is("running")) running=true;
    if(is("active-root")) ttbr=1;
    if(is("active-stream")) enable=(u32)BIT(model_sid);
    if(is("bypass")) tcr=2;
    if(is("tlbi-busy")) tlbi=BIT(31);
    bool result=hv_windows_mtp_prepare();
    if(is("disabled")) {
        assert(result && !reads && !writes && !maps && !starts);
        hv_windows_mtp_poll(); hv_windows_mtp_report(); assert(hv_windows_mtp_stop());
    } else if(is("s2r-lifecycle") || is("s2r-lost")) {
        assert(result && maps==1 && starts==1 && translations==64 && grants==1 &&
               ctxr_checks==1 && dapf_std_calls==1 && !dapf_t8132_calls && exc_guard==GUARD_OFF);
        assert(hv_windows_mtp_map_guest());
        assert(hv_windows_mtp_active() && hv_windows_mtp_holds_soc());
        assert(hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_IDLE) == 0);
        standby_epoch=true;
        assert(hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_IDLE) == 0);
        soc_commit_ready=true;
        assert(hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_IDLE) == HV_S2R_MTP_WORD_ACCEPTED);
        assert(hv_windows_mtp_holds_soc() && !hv_windows_mtp_soc_save());
        hv_windows_mtp_poll();
        assert(ap_idle_sends==1 && !ap_on_sends && hv_windows_mtp_holds_soc());
        u64 w=hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_STATUS);
        assert((w & HV_S2R_MTP_WORD_WAITING) && !(w & HV_S2R_MTP_WORD_IDLE));
        ++ap_answers; ap_state=HV_S2R_MTP_STATE_IDLE;
        hv_windows_mtp_poll();
        w=hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_STATUS);
        assert((w & HV_S2R_MTP_WORD_IDLE) &&
               !(w & (HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING)));
        assert(!hv_windows_mtp_holds_soc());
        assert(hv_windows_mtp_soc_save() && asc_cleans==1 && rtkit_cleans==1);
        if(is("s2r-lifecycle")) {
            unsigned w_before=writes;
            assert(hv_windows_mtp_soc_woke() && writes==w_before+1 && hv_windows_mtp_active());
            assert(hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_ON) != 0 && hv_windows_mtp_holds_soc());
            hv_windows_mtp_poll();
            assert(ap_on_sends==1);
            ++ap_answers; ap_state=HV_S2R_MTP_STATE_ON;
            hv_windows_mtp_poll();
            w=hv_windows_mtp_ap_power(HV_S2R_MTP_WANT_STATUS);
            assert(!(w & (HV_S2R_MTP_WORD_IDLE | HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING)));
        } else {
            tcr=0;
            unsigned w_before=writes;
            assert(!hv_windows_mtp_soc_woke() && writes==w_before && !hv_windows_mtp_active());
            unsigned p_before=polls; hv_windows_mtp_poll(); assert(polls==p_before);
        }
        hv_windows_mtp_report(); assert(!aborts);
        assert(hv_windows_mtp_stop() && stops==1 && !running && !enable);
    } else if(is("success") || is("t8112-ascwrap-v4") || is("m2-ascwrap-v4") || is("t6051-ascwrap-v6") ||
              is("t8132-ascwrap-v6") || is("runtime-fail") || is("stop-fail") || is("final-map")) {
        assert(result && maps==1 && starts==1 && translations==64 && grants==1 &&
               ctxr_checks==1 && exc_guard==GUARD_OFF);
        if(chip_id==T8132) assert(dapf_t8132_calls==1 && !dapf_std_calls);
        else assert(dapf_std_calls==1 && !dapf_t8132_calls);
        assert(!hv_windows_mtp_prepare());
        if(is("final-map")) assert(!hv_windows_mtp_map_guest());
        else assert(hv_windows_mtp_map_guest());
        unsigned before=polls; hv_windows_mtp_poll(); assert(polls==before+1); hv_windows_mtp_report();
        assert(aborts == is("runtime-fail"));
        bool stopped=hv_windows_mtp_stop();
        assert(stopped == !(is("stop-fail") || is("runtime-fail")));
        assert(stops==1 && !running && !enable);
        before=polls; hv_windows_mtp_poll(); assert(polls==before);
    } else {
        assert(!result && exc_guard==GUARD_OFF && !mtp.ready);
        unsigned before=reads+writes+starts; assert(!hv_windows_mtp_prepare()); assert(before==reads+writes+starts);
        if(is("t8132-dapf")) assert(dapf_t8132_calls==1 && !dapf_std_calls);
        if(is("t8132-disable-not-owned")) {
            assert(!mtp.owned && !mtp.failed && !hv_windows_mtp_active());
            assert(hv_windows_mtp_disable() && !mtp.failed && !hv_windows_mtp_active());
        } else if(is("t8132-disable-clean-stop")) {
            assert(mtp.owned && mtp.stopped && mtp.failed && stops==1 && !running && !enable && !tcr);
            assert(hv_windows_mtp_disable() && !mtp.failed && !hv_windows_mtp_active());
            assert(stops==1);
        } else if(is("t8132-disable-stop-fail")) {
            assert(mtp.owned && !mtp.stopped && mtp.failed && stops==1 && tcr==1);
            assert(!hv_windows_mtp_disable() && mtp.owned && !mtp.stopped && mtp.failed && !hv_windows_mtp_active());
            assert(stops==2);
        } else if(mtp.owned) {
            assert(stops==1 && !running && !enable && !tcr);
        } else {
            assert(!writes && !starts && !maps);
        }
    }
    assert(clock_us <= 3100000);
    printf("PASS %s reads=%u writes=%u starts=%u stops=%u polls=%u maps=%u\n",scenario,reads,writes,starts,stops,polls,maps);
}
