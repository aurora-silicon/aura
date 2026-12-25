/* SPDX-License-Identifier: MIT */
/* Based on public aurora-silicon/m1n1 src/mtp_handoff.c at
 * 69534d4899e20108d2c7a085565a7097509fa17f. J813-only, explicit and one-shot.
 * Windows owns DockChannel; Aura retains only the RTKit mailbox and DART.
 */
#include "mtp_handoff.h"
#include "adt.h"
#include "asc.h"
#include "dapf.h"
#include "dart.h"
#include "exception.h"
#include "heapblock.h"
#include "hv.h"
#ifdef AURA_WINDOWS
#include "hv_s2r_mtp.h"
#include "hv_s2r_mtp_dart.h"
#include "hv_s2r_soc.h"
#include "hv_mtp_t8152.h"
#endif
#include "iova.h"
#include "memory.h"
#include "pmgr.h"
#include "rtkit.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#define MTP_PATH         "/arm-io/mtp"
#define DART_PATH        "/arm-io/dart-mtp"
#define DOCK_PATH        "/arm-io/dockchannel-mtp"
#define MTP_STAGE_DVA    0x1800000ULL
#define MTP_STAGE_SIZE   0x100000ULL
#define MTP_RESERVE_SIZE 0x200000ULL
#define MTP_TIMEOUT      (3 * USEC_PER_SEC)
#define DART_PROTECT     0x200
#define DART_ENABLE      0xc00
#define DART_DISABLE     0xc20
#define DART_TCR         0x1000
#define DART_TTBR        0x1400
#define DART_TLBI        0x80

#ifndef T8122
#define T8122 0x8122
#endif
#ifndef T8132
#define T8132 0x8132
#endif
#ifndef T6030
#define T6030 0x6030
#endif
#ifndef T6031
#define T6031 0x6031
#endif
#ifndef T6034
#define T6034 0x6034
#endif
#ifndef T6040
#define T6040 0x6040
#endif
#ifndef T6041
#define T6041 0x6041
#endif
#ifndef T6050
#define T6050 0x6050
#endif

struct mtp_board_profile {
    const char *name;
    const char *model;
    size_t model_len;
    u32 chip_id;
    u32 board_id;
    u32 dart_sid;
    u64 stage_pa;
    u64 sram_base;
    u64 sram_size;
    u64 dock_irq;
    u64 dock_cfg;
    u64 dock_data;
    u64 dart_base;
    u64 dart_size;
    u64 dapf_base;
    u64 dapf_size;
    u64 mtp_base;
    u64 mtp_size;
};

static const struct mtp_board_profile mtp_boards[] = {
    {
        .name = "J813",
        .model = "Mac17,3",
        .model_len = sizeof("Mac17,3"),
        .chip_id = T8142,
        .board_id = 0x24,
        .dart_sid = 0,
        .stage_pa = 0x10020000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J815",
        .model = "Mac17,4",
        .model_len = sizeof("Mac17,4"),
        .chip_id = T8142,
        .board_id = 0x26,
        .dart_sid = 0,
        .stage_pa = 0x10020000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J704",
        .model = "Mac17,2",
        .model_len = sizeof("Mac17,2"),
        .chip_id = T8142,
        .board_id = 0x22,
        .dart_sid = 0,
        .stage_pa = 0x10020000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J714s",
        .model = "Mac17,9",
        .model_len = sizeof("Mac17,9"),
        .chip_id = T6050,
        .board_id = 0x08,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J716s",
        .model = "Mac17,8",
        .model_len = sizeof("Mac17,8"),
        .chip_id = T6050,
        .board_id = 0x0c,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J714c",
        .model = "Mac17,7",
        .model_len = sizeof("Mac17,7"),
        .chip_id = T6050,
        .board_id = 0x0a,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J716c",
        .model = "Mac17,6",
        .model_len = sizeof("Mac17,6"),
        .chip_id = T6050,
        .board_id = 0x0e,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "K114s",
        .model = "Mac17,13",
        .model_len = sizeof("Mac17,13"),
        .chip_id = T6050,
        .board_id = 0x14,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "K116s",
        .model = "Mac17,12",
        .model_len = sizeof("Mac17,12"),
        .chip_id = T6050,
        .board_id = 0x16,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "K114c",
        .model = "Mac17,11",
        .model_len = sizeof("Mac17,11"),
        .chip_id = T6050,
        .board_id = 0x04,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "K116c",
        .model = "Mac17,10",
        .model_len = sizeof("Mac17,10"),
        .chip_id = T6050,
        .board_id = 0,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x294c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x294b14000ULL,
        .dock_cfg = 0x294b30000ULL,
        .dock_data = 0x294b34000ULL,
        .dart_base = 0x294800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x294810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x294600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J516c",
        .model = "Mac15,9",
        .model_len = sizeof("Mac15,9"),
        .chip_id = T6031,
        .board_id = 0x46,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2acc00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2acb14000ULL,
        .dock_cfg = 0x2acb30000ULL,
        .dock_data = 0x2acb34000ULL,
        .dart_base = 0x2ac808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2ac80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2ac400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J514c",
        .model = "Mac15,8",
        .model_len = sizeof("Mac15,8"),
        .chip_id = T6031,
        .board_id = 0,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2acc00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2acb14000ULL,
        .dock_cfg = 0x2acb30000ULL,
        .dock_data = 0x2acb34000ULL,
        .dart_base = 0x2ac808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2ac80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2ac400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J514m",
        .model = "Mac15,10",
        .model_len = sizeof("Mac15,10"),
        .chip_id = T6034,
        .board_id = 0,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2acc00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2acb14000ULL,
        .dock_cfg = 0x2acb30000ULL,
        .dock_data = 0x2acb34000ULL,
        .dart_base = 0x2ac808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2ac80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2ac400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J516m",
        .model = "Mac15,11",
        .model_len = sizeof("Mac15,11"),
        .chip_id = T6034,
        .board_id = 0,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2acc00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2acb14000ULL,
        .dock_cfg = 0x2acb30000ULL,
        .dock_data = 0x2acb34000ULL,
        .dart_base = 0x2ac808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2ac80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2ac400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J514s",
        .model = "Mac15,6",
        .model_len = sizeof("Mac15,6"),
        .chip_id = T6030,
        .board_id = 0x04,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x37ac00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x37ab14000ULL,
        .dock_cfg = 0x37ab30000ULL,
        .dock_data = 0x37ab34000ULL,
        .dart_base = 0x37a808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x37a80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x37a400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J516s",
        .model = "Mac15,7",
        .model_len = sizeof("Mac15,7"),
        .chip_id = T6030,
        .board_id = 0x06,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x37ac00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x37ab14000ULL,
        .dock_cfg = 0x37ab30000ULL,
        .dock_data = 0x37ab34000ULL,
        .dart_base = 0x37a808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x37a80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x37a400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J613",
        .model = "Mac15,12",
        .model_len = sizeof("Mac15,12"),
        .chip_id = T8122,
        .board_id = 0x30,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2fac00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2fab14000ULL,
        .dock_cfg = 0x2fab30000ULL,
        .dock_data = 0x2fab34000ULL,
        .dart_base = 0x2fa808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2fa80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2fa400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J615",
        .model = "Mac15,13",
        .model_len = sizeof("Mac15,13"),
        .chip_id = T8122,
        .board_id = 0x32,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2fac00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2fab14000ULL,
        .dock_cfg = 0x2fab30000ULL,
        .dock_data = 0x2fab34000ULL,
        .dart_base = 0x2fa808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2fa80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2fa400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J504",
        .model = "Mac15,3",
        .model_len = sizeof("Mac15,3"),
        .chip_id = T8122,
        .board_id = 0,
        .dart_sid = 1,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x2fac00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x2fab14000ULL,
        .dock_cfg = 0x2fab30000ULL,
        .dock_data = 0x2fab34000ULL,
        .dart_base = 0x2fa808000ULL,
        .dart_size = 0x4000,
        .dapf_base = 0x2fa80c000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x2fa400000ULL,
        .mtp_size = 0x6c000,
    },
    {
        .name = "J713",
        .model = "Mac16,12",
        .model_len = sizeof("Mac16,12"),
        .chip_id = T8132,
        .board_id = 0x2c,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J715",
        .model = "Mac16,13",
        .model_len = sizeof("Mac16,13"),
        .chip_id = T8132,
        .board_id = 0x2e,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J604",
        .model = "Mac16,1",
        .model_len = sizeof("Mac16,1"),
        .chip_id = T8132,
        .board_id = 0x22,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x394c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x394b14000ULL,
        .dock_cfg = 0x394b30000ULL,
        .dock_data = 0x394b34000ULL,
        .dart_base = 0x394800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x394810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x394600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J614s",
        .model = "Mac16,8",
        .model_len = sizeof("Mac16,8"),
        .chip_id = T6040,
        .board_id = 0x04,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x514c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x514b14000ULL,
        .dock_cfg = 0x514b30000ULL,
        .dock_data = 0x514b34000ULL,
        .dart_base = 0x514800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x514810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x514600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J616s",
        .model = "Mac16,7",
        .model_len = sizeof("Mac16,7"),
        .chip_id = T6040,
        .board_id = 0x06,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x514c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x514b14000ULL,
        .dock_cfg = 0x514b30000ULL,
        .dock_data = 0x514b34000ULL,
        .dart_base = 0x514800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x514810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x514600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J614c",
        .model = "Mac16,6",
        .model_len = sizeof("Mac16,6"),
        .chip_id = T6041,
        .board_id = 0x04,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x514c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x514b14000ULL,
        .dock_cfg = 0x514b30000ULL,
        .dock_data = 0x514b34000ULL,
        .dart_base = 0x514800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x514810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x514600000ULL,
        .mtp_size = 0x88000,
    },
    {
        .name = "J616c",
        .model = "Mac16,5",
        .model_len = sizeof("Mac16,5"),
        .chip_id = T6041,
        .board_id = 0x06,
        .dart_sid = 0,
        .stage_pa = 0x10100000000ULL,
        .sram_base = 0x514c00000ULL,
        .sram_size = 0x100000ULL,
        .dock_irq = 0x514b14000ULL,
        .dock_cfg = 0x514b30000ULL,
        .dock_data = 0x514b34000ULL,
        .dart_base = 0x514800000ULL,
        .dart_size = 0xc000,
        .dapf_base = 0x514810000ULL,
        .dapf_size = 0x4000,
        .mtp_base = 0x514600000ULL,
        .mtp_size = 0x88000,
    },
};

static struct {
    const struct mtp_board_profile *board;
    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *iovad;
    rtkit_dev_t *rtkit;
    u64 dart_base;
    bool attempted, owned, ready, failed, stopped;
    u32 busy;
    u64 next_poll;
    /* AURASTBY op 8 (hv_s2r_mtp.h): the guest's wish, and the word the poller last left */
    u32 ap_want;
    u64 ap_word;
    struct hv_s2r_mtp ap;        /* the poller's only, under busy */
    struct hv_s2r_mtp_dart kept; /* a SoC sleep's, the boot core's only */
    int kept_exc;                /* exc_count when its reads began */
} mtp;

static const struct mtp_board_profile *select_board(const char *model, u32 model_len)
{
    const struct mtp_board_profile *wildcard = NULL;
    if (!model)
        return NULL;
    for (unsigned i = 0; i < ARRAY_SIZE(mtp_boards); i++) {
        const struct mtp_board_profile *b = &mtp_boards[i];
        if (chip_id != b->chip_id || model_len != b->model_len ||
            memcmp(model, b->model, b->model_len))
            continue;
        if (b->board_id && board_id == b->board_id)
            return b;
        if (!b->board_id && !wildcard)
            wildcard = b;
    }
    return wildcard;
}

static bool prop32(int node, const char *name, u32 *value)
{
    u32 size;
    const void *p = adt_getprop(adt, node, name, &size);
    if (!p || size != sizeof(*value))
        return false;
    memcpy(value, p, sizeof(*value));
    return true;
}

static bool reg(const char *path, int index, u64 *base, u64 *size)
{
    int nodes[8];
    return adt_path_offset_trace(adt, path, nodes) >= 0 &&
           adt_get_reg(adt, nodes, "reg", index, base, size) == 0 && *size &&
           *base <= UINT64_MAX - *size;
}

static bool overlaps(u64 base, u64 size, u64 other, u64 length)
{
    return size && length && base < other + length && other < base + size;
}

static bool memory_valid(const struct mtp_board_profile *b)
{
    u64 stage_pa = b->stage_pa;
    u64 end = stage_pa + MTP_RESERVE_SIZE;
    if (cur_boot_args.mem_size < MTP_RESERVE_SIZE ||
        cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size ||
        stage_pa < cur_boot_args.phys_base ||
        end > cur_boot_args.phys_base + cur_boot_args.mem_size ||
        heapblock_high_water() > stage_pa)
        return false;
    u64 adt_pa =
        (uintptr_t)cur_boot_args.devtree - cur_boot_args.virt_base + cur_boot_args.phys_base;
    if (adt_pa > UINT64_MAX - cur_boot_args.devtree_size ||
        overlaps(stage_pa, MTP_RESERVE_SIZE, adt_pa, cur_boot_args.devtree_size))
        return false;
    int mm = adt_path_offset(adt, "/chosen/memory-map");
    if (mm < 0)
        return false;
    const char *names[] = {"SEPFW", "TrustCache", "preoslog"};
    for (unsigned i = 0; i < ARRAY_SIZE(names); i++) {
        u32 length;
        const void *p = adt_getprop(adt, mm, names[i], &length);
        if (!p)
            continue;
        u64 range[2];
        if (length != sizeof(range))
            return false;
        memcpy(range, p, sizeof(range));
        if (range[0] > UINT64_MAX - range[1] ||
            overlaps(stage_pa, MTP_RESERVE_SIZE, range[0], range[1]))
            return false;
    }
    return true;
}

static bool resources_valid(void)
{
    u32 length, value, phandle;
    const char *model = adt_getprop(adt, 0, "model", &length);
    const struct mtp_board_profile *b = select_board(model, length);
    int chosen = adt_path_offset(adt, "/chosen");
    int node = adt_path_offset(adt, MTP_PATH);
    int dart = adt_path_offset(adt, DART_PATH);
    int mapper = adt_path_offset(adt, DART_PATH "/mapper-mtp");
    int transport = adt_path_offset(adt, DOCK_PATH "/mtp-transport");
    if (!b || b->dart_sid >= 32 || chosen < 0 || node < 0 || dart < 0 || mapper < 0 ||
        transport < 0 || !prop32(chosen, "chip-id", &value) || value != b->chip_id ||
        !prop32(chosen, "board-id", &value) ||
        (b->board_id ? value != b->board_id : value != board_id) ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, node, "iop,ascwrap-v6") ||
        !adt_is_compatible(adt, mapper, "iommu-mapper") || !prop32(mapper, "reg", &value) ||
        value != b->dart_sid || !prop32(mapper, "AAPL,phandle", &phandle) ||
        !prop32(node, "iommu-parent", &value) || value != phandle ||
        !prop32(transport, "iommu-parent", &value) || value != phandle)
        return false;
    u64 base, size;
    if (!reg(DOCK_PATH, 1, &base, &size) || base != b->dock_irq || size < 0x1000 ||
        !reg(DOCK_PATH, 2, &base, &size) || base != b->dock_cfg || size < 0x1000 ||
        !reg(DOCK_PATH, 3, &base, &size) || base != b->dock_data || size != 0x1000 ||
        !reg(DART_PATH, 0, &mtp.dart_base, &size) || mtp.dart_base != b->dart_base ||
        size != b->dart_size || !reg(DART_PATH, 1, &base, &size) || base != b->dapf_base ||
        size != b->dapf_size || !reg(MTP_PATH, 0, &base, &size) || base != b->mtp_base ||
        size != b->mtp_size)
        return false;
    /* The public pin documents two live firmware segments in this SRAM.
     * Reject a changed/malformed carveout instead of only printing a warning. */
    const u8 *segments = adt_getprop(adt, node, "segment-ranges", &length);
    if (!segments) {
        node = adt_first_child_offset(adt, node);
        if (node >= 0)
            segments = adt_getprop(adt, node, "segment-ranges", &length);
    }
    if (!segments || !length || length % 32 || length > 16 * 32)
        return false;
    u64 last_iova = 0;
    bool found_sram = false;
    for (u32 offset = 0; offset < length; offset += 32) {
        u64 physical, iova, remap;
        u32 bytes;
        memcpy(&physical, segments + offset, 8);
        memcpy(&iova, segments + offset + 8, 8);
        memcpy(&remap, segments + offset + 16, 8);
        memcpy(&bytes, segments + offset + 24, 4);
        if (!bytes || remap != physical || iova < last_iova || iova > UINT64_MAX - bytes ||
            physical > UINT64_MAX - bytes || (!offset && physical != b->sram_base))
            return false;
        if (physical >= b->sram_base && physical - b->sram_base < b->sram_size) {
            if (bytes > b->sram_size - (physical - b->sram_base))
                return false;
            found_sram = true;
        } else {
            /* The captured tree also has a small IOP metadata segment
             * backed by iBoot-owned DRAM. It is not part of the SRAM window. */
            if (physical < cur_boot_args.phys_base ||
                physical + bytes > cur_boot_args.top_of_kernel_data ||
                overlaps(b->stage_pa, MTP_RESERVE_SIZE, physical, bytes))
                return false;
        }
        last_iova = iova + bytes;
    }
    if (!found_sram || !memory_valid(b))
        return false;
    mtp.board = b;
    return true;
}

static bool power(const char *path)
{
    int node = adt_path_offset(adt, path);
    u32 length;
    const void *gates = adt_getprop(adt, node, "clock-gates", &length);
    return !gates || !length ||
           (!(length % 4) && pmgr_adt_power_enable(path) >= 0 && pmgr_adt_is_powered(path) == 1);
}

bool hv_windows_mtp_map_guest(void)
{
    if (!hv_windows_mtp_enabled())
        return true;
#ifdef AURA_WINDOWS
    if (chip_id == T8152 && board_id == 0x22)
        return hv_mtp_t8152_unified_map_guest();
#endif
    if (!mtp.board || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) ||
        hv_map_hw(MTP_STAGE_DVA, mtp.board->stage_pa, MTP_STAGE_SIZE) < 0)
        return false;
    printf("mtp-handoff: stage2 IPA %#lx -> %#lx/+%#lx\n", (unsigned long)MTP_STAGE_DVA,
           (unsigned long)mtp.board->stage_pa, (unsigned long)MTP_STAGE_SIZE);
    return true;
}

bool hv_windows_mtp_stop(void)
{
#ifdef AURA_WINDOWS
    if (chip_id == T8152 && board_id == 0x22)
        return hv_mtp_t8152_unified_stop();
#endif
    if (!mtp.owned)
        return true;
    if (mtp.stopped)
        return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    /* All guest CPUs must be drained before this call. Never free backing
     * allocations in this single-session resident, even on a clean stop. */
    if (__atomic_load_n(&mtp.busy, __ATOMIC_ACQUIRE))
        return false;
    u32 sid = mtp.board->dart_sid;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    asc_cpu_stop(mtp.asc);
    for (int i = 0; i < 100 && asc_cpu_running(mtp.asc); i++)
        udelay(10);
    write32(mtp.dart_base + DART_TCR + 4 * sid, 0);
    write32(mtp.dart_base + DART_DISABLE, (u32)BIT(sid));
    write32(mtp.dart_base + DART_TLBI, (1U << 8) | sid);
    bool failed = poll32(mtp.dart_base + DART_TLBI, BIT(31), 0, 100) || asc_cpu_running(mtp.asc) ||
                  read32(mtp.dart_base + DART_TCR + 4 * sid) != 0;
    sysop("dsb sy");
    exc_guard = saved;
    if (failed || exc_count != before)
        __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    mtp.stopped = !failed && exc_count == before;
    return !__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE);
}

bool hv_windows_mtp_prepare(void)
{
    if (!hv_windows_mtp_enabled())
        return true;
#ifdef AURA_WINDOWS
    if (chip_id == T8152 && board_id == 0x22)
        return hv_mtp_t8152_unified_prepare();
#endif
    if (mtp.attempted)
        return false;
    mtp.attempted = true;
    printf("mtp-handoff: phase1 resource and memory admission\n");
    if (!resources_valid()) {
        printf("mtp-handoff: resource or reserved-memory admission failed\n");
        return false;
    }
    const struct mtp_board_profile *b = mtp.board;
    u32 sid = b->dart_sid;
    u64 stage_pa = b->stage_pa;
    int before = exc_count;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    printf("mtp-handoff: phase2 power admission\n");
    if (!power(MTP_PATH) || !power(DART_PATH) || !power(DOCK_PATH) || exc_count != before)
        goto fail;
    printf("mtp-handoff: phase3 inherited ASC/DART state\n");
    mtp.asc = asc_init(MTP_PATH);
    if (!mtp.asc || asc_cpu_running(mtp.asc) || exc_count != before ||
        read32(mtp.dart_base + DART_PROTECT) & 1 ||
        read32(mtp.dart_base + DART_TTBR + 4 * sid) & 1 ||
        read32(mtp.dart_base + DART_ENABLE) & (u32)BIT(sid) ||
        (read32(mtp.dart_base + DART_TCR + 4 * sid) & ~1U) ||
        (read32(mtp.dart_base + DART_TLBI) & BIT(31)) || exc_count != before) {
        printf("mtp-handoff: inherited ASC/DART is active, locked or unreadable\n");
        goto fail;
    }
    mtp.owned = true;
    printf("mtp-handoff: phase4 DAPF and DART setup\n");
    if (dapf_init(DART_PATH, 1) < 0 || !power(DART_PATH) || exc_count != before)
        goto fail;
    mtp.dart = dart_init_adt(DART_PATH, 0, sid, false);
    if (!mtp.dart || dart_is_locked(mtp.dart) || exc_count != before ||
        read32(mtp.dart_base + DART_TCR + 4 * sid) != 1 ||
        !(read32(mtp.dart_base + DART_TTBR + 4 * sid) & 1) ||
        (read32(mtp.dart_base + DART_TLBI) & BIT(31)))
        goto fail;
    mtp.iovad = iovad_init(SZ_32M, SZ_32M + 0x10000000ULL);
    if (!mtp.iovad)
        goto fail;
    printf("mtp-handoff: phase5 reserved staging and DMA mapping\n");
    memset((void *)stage_pa, 0, MTP_RESERVE_SIZE);
    dc_cvac_range((void *)stage_pa, MTP_RESERVE_SIZE);
    if (dart_map(mtp.dart, MTP_STAGE_DVA, (void *)stage_pa, MTP_STAGE_SIZE) < 0 ||
        exc_count != before || (read32(mtp.dart_base + DART_TLBI) & BIT(31)))
        goto fail;
    for (u64 offset = 0; offset < MTP_STAGE_SIZE; offset += SZ_16K)
        if ((u64)dart_translate_silent(mtp.dart, MTP_STAGE_DVA + offset) != stage_pa + offset)
            goto fail;
    printf("mtp-handoff: phase6 fixed-pool RTKit boot\n");
    mtp.rtkit = rtkit_init("mtp-handoff", mtp.asc, mtp.dart, mtp.iovad, NULL, false);
    if (!mtp.rtkit || !rtkit_set_phys_window(mtp.rtkit, b->sram_base, b->sram_size) ||
        !rtkit_set_buffer_pool(mtp.rtkit, stage_pa + MTP_STAGE_SIZE, MTP_STAGE_SIZE) ||
        !rtkit_set_early_ap_power(mtp.rtkit, true) || !rtkit_boot_timed(mtp.rtkit, MTP_TIMEOUT) ||
        exc_count != before)
        goto fail;
    u64 deadline = timeout_calculate(MTP_TIMEOUT);
    u32 count = 0;
    printf("mtp-handoff: phase7 non-consuming DockChannel readiness\n");
    do {
        int serviced = rtkit_service_quiet(mtp.rtkit, 4);
        if (exc_count != before) {
            printf("mtp-handoff: phase7 RTKit MMIO fault\n");
            goto fail;
        }
        if (serviced < 0) {
            struct rtkit_rejection rejection;
            if (rtkit_get_first_rejection(mtp.rtkit, &rejection))
                printf("mtp-handoff: phase7 RTKit rejected reason=%u msg0=%#lx msg1=%#lx\n",
                       (unsigned)rejection.reason, (unsigned long)rejection.msg0,
                       (unsigned long)rejection.msg1);
            else
                printf("mtp-handoff: phase7 RTKit service state failure\n");
            goto fail;
        }
        count = read32(b->dock_data + 0x2c); /* RX_COUNT only; never consume INIT. */
        if (exc_count != before) {
            printf("mtp-handoff: phase7 DockChannel MMIO fault\n");
            goto fail;
        }
        if (count)
            break;
    } while (!timeout_expired(deadline));
    if (!count) {
        printf("mtp-handoff: phase7 readiness timeout\n");
        goto fail;
    }
    __atomic_store_n(&mtp.ready, true, __ATOMIC_RELEASE);
    if (!hv_windows_mtp_map_guest() || exc_count != before)
        goto fail;
    exc_guard = saved;
    struct rtkit_notification_counts notifications = {0};
    rtkit_get_notification_counts(mtp.rtkit, &notifications);
    printf("mtp-handoff: phase7 notifications app=%lu debug=%lu oslog=%lu\n",
           (unsigned long)notifications.app, (unsigned long)notifications.debug,
           (unsigned long)notifications.oslog_notifications);
    printf("mtp-handoff: %s ready, preserved DockChannel RX=%u, DART SID%u, pool %#lx/+%#lx\n",
           b->name, count, sid, (unsigned long)(stage_pa + MTP_STAGE_SIZE),
           (unsigned long)MTP_STAGE_SIZE);
    return true;
fail:
    exc_guard = saved;
    hv_windows_mtp_stop();
    __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
    printf("mtp-handoff: failed; allocations retained, fresh Aura required\n");
    return false;
}

static bool mtp_ap_send(void *ctx, bool on)
{
    (void)ctx;
    return rtkit_send_ap_power_quiet(mtp.rtkit, on);
}

static void mtp_ap_answers(void *ctx, u32 *count, u32 *state)
{
    (void)ctx;
    rtkit_get_ap_power(mtp.rtkit, count, state);
}

static u64 mtp_ap_now(void *ctx)
{
    u64 c = hv_host_counter(), f = mrs(CNTFRQ_EL0);

    (void)ctx;
    return (c / f) * 1000000 + (c % f) * 1000000 / f;
}

static const struct hv_s2r_mtp_io mtp_ap_io = {
    .send = mtp_ap_send,
    .answers = mtp_ap_answers,
    .now_us = mtp_ap_now,
};

/* hv_s2r_mtp.h, 4: after the service, under busy, so the notice has the mailbox to itself. */
static void mtp_ap_tick(void)
{
    u64 before = __atomic_load_n(&mtp.ap_word, __ATOMIC_RELAXED), w;
    const u64 shown = HV_S2R_MTP_WORD_IDLE | HV_S2R_MTP_WORD_WAITING | HV_S2R_MTP_WORD_PENDING;

    hv_s2r_mtp_tick(&mtp.ap, &mtp_ap_io, __atomic_load_n(&mtp.ap_want, __ATOMIC_ACQUIRE));
    w = hv_s2r_mtp_word(&mtp.ap);
    __atomic_store_n(&mtp.ap_word, w, __ATOMIC_RELEASE);
    if ((w ^ before) & shown) {
        struct rtkit_notification_counts n = {0};

        rtkit_get_notification_counts(mtp.rtkit, &n);
        printf("mtp-handoff: AP power word %#lx (%s%s%s), %lu log counts echoed\n",
               (unsigned long)w, w & HV_S2R_MTP_WORD_IDLE ? "idle" : "on",
               w & HV_S2R_MTP_WORD_WAITING ? ", waiting" : "",
               w & HV_S2R_MTP_WORD_PENDING ? ", pending: no sleep" : "", n.oslog_notifications);
    }
}

/*
 * AURASTBY op 8 (HV_STANDBY_CTL_SOC_MTP_AP_POWER, hv.h): records the guest's wish and returns
 * the word the poller last left; never touches the mailbox (hv_s2r_mtp.h, 4).  0: refused.
 */
u64 hv_windows_mtp_ap_power(u64 want)
{
    bool epoch = hv_standby_ctl(HV_STANDBY_CTL_QUERY) & 1;
    u64 w;

    if (!mtp.owned || !mtp.rtkit || !__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE))
        return 0;
    if (want > HV_S2R_MTP_WANT_ON || !hv_s2r_mtp_want_ok((u32)want, epoch, hv_s2r_soc_can_commit()))
        return 0;
    if (want != HV_S2R_MTP_WANT_STATUS)
        __atomic_store_n(&mtp.ap_want, (u32)want, __ATOMIC_RELEASE);
    w = __atomic_load_n(&mtp.ap_word, __ATOMIC_ACQUIRE);
    return w ? w : HV_S2R_MTP_WORD_ACCEPTED; /* before the poller's first look */
}

void hv_windows_mtp_poll(void)
{
#ifdef AURA_WINDOWS
    if (chip_id == T8152 && board_id == 0x22) {
        hv_mtp_t8152_unified_poll();
        return;
    }
#endif
    if (!__atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE) || !mtp.rtkit)
        return;
    u64 now = hv_host_counter();
    if (now < __atomic_load_n(&mtp.next_poll, __ATOMIC_RELAXED))
        return;
    if (__atomic_exchange_n(&mtp.busy, 1, __ATOMIC_ACQUIRE))
        return;
    if (now >= __atomic_load_n(&mtp.next_poll, __ATOMIC_RELAXED)) {
        __atomic_store_n(&mtp.next_poll, now + mrs(CNTFRQ_EL0) / 100, __ATOMIC_RELAXED);
        if (rtkit_service_quiet(mtp.rtkit, 4) < 0) {
            __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
            __atomic_store_n(&mtp.failed, true, __ATOMIC_RELEASE);
        } else {
            mtp_ap_tick();
        }
    }
    __atomic_store_n(&mtp.busy, 0, __ATOMIC_RELEASE);
}

/* hv_s2r_mtp_dart.h: dart-mtp's window, the MTP's CPU and mailbox, across a sleep of the SoC */
static u32 mtp_kept_r32(void *ctx, u32 offset)
{
    (void)ctx;
    return read32(mtp.dart_base + offset);
}

static void mtp_kept_w32(void *ctx, u32 offset, u32 val)
{
    (void)ctx;
    write32(mtp.dart_base + offset, val);
}

static bool mtp_kept_running(void *ctx)
{
    (void)ctx;
    return asc_cpu_running(mtp.asc);
}

static bool mtp_kept_message(void *ctx)
{
    (void)ctx;
    return asc_can_recv(mtp.asc);
}

static bool mtp_kept_faulted(void *ctx)
{
    (void)ctx;
    sysop("dsb sy"); /* a write's fault too */
    return exc_count != mtp.kept_exc;
}

static void mtp_kept_delay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static const struct hv_s2r_mtp_dart_io mtp_kept_io = {
    .r32 = mtp_kept_r32,
    .w32 = mtp_kept_w32,
    .cpu_running = mtp_kept_running,
    .message = mtp_kept_message,
    .faulted = mtp_kept_faulted,
    .delay_us = mtp_kept_delay,
};

/* hv_s2r_mtp_dart.h, 1: the guest's wish read now, the word from the last tick */
static bool mtp_rests(void)
{
    u64 word = __atomic_load_n(&mtp.ap_word, __ATOMIC_ACQUIRE);

    return hv_s2r_mtp_rests(word, __atomic_load_n(&mtp.ap_want, __ATOMIC_ACQUIRE));
}

bool hv_windows_mtp_holds_soc(void)
{
    return hv_windows_mtp_active() && !mtp_rests();
}

bool hv_windows_mtp_soc_save(void)
{
    if (!hv_windows_mtp_active() || !mtp.rtkit) {
        mtp.kept.taken = false; /* 10 */
        return true;
    }

    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    mtp.kept_exc = exc_count;
    enum hv_s2r_mtp_save r =
        hv_s2r_mtp_dart_save(&mtp.kept, &mtp_kept_io, mtp.board->dart_sid, mtp_rests(),
                             __atomic_load_n(&mtp.busy, __ATOMIC_ACQUIRE));
    exc_guard = saved;
    if (r > HV_S2R_MTP_SAVE_BUSY)
        printf("mtp-handoff: no SoC sleep: the MTP is not as aura set it up (%u: enable %#x "
               "TCR %#x TTBR %#x)\n",
               r, mtp.kept.enable, mtp.kept.tcr, mtp.kept.ttbr);
    if (r == HV_S2R_MTP_SAVE_OK) {
        if (mtp.asc)
            asc_clean(mtp.asc);
        if (mtp.rtkit)
            rtkit_clean(mtp.rtkit);
    }
    return r == HV_S2R_MTP_SAVE_OK;
}

bool hv_windows_mtp_soc_woke(void)
{
    if (!mtp.kept.taken)
        return true;
    __atomic_store_n(&mtp.next_poll, 0, __ATOMIC_RELAXED); /* 11 */

    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    mtp.kept_exc = exc_count;
    enum hv_s2r_mtp_woke r = hv_s2r_mtp_dart_woke(&mtp.kept, &mtp_kept_io);
    exc_guard = saved;
    if (r == HV_S2R_MTP_WOKE_KEPT)
        return true;
    /* 6: given up, not failed: hv_windows_mtp_report() would abort the guest for that */
    __atomic_store_n(&mtp.ready, false, __ATOMIC_RELEASE);
    printf("mtp-handoff: the MTP did not come through the SoC sleep (%u); no keyboard and "
           "trackpad until a reboot\n",
           r);
    return false;
}

bool hv_windows_mtp_active(void)
{
    return __atomic_load_n(&mtp.ready, __ATOMIC_ACQUIRE);
}

void hv_windows_mtp_report(void)
{
#ifdef AURA_WINDOWS
    if (chip_id == T8152 && board_id == 0x22) {
        if (hv_mtp_t8152_unified_failed() && hv_windows_mtp_enabled()) {
            printf("mtp-handoff: J804 unified MTP failed; aborting guest\n");
            hv_windows_abort_guest();
        }
        return;
    }
#endif
    if (__atomic_load_n(&mtp.failed, __ATOMIC_ACQUIRE) && hv_windows_mtp_enabled()) {
        printf("mtp-handoff: RTKit service failed; aborting guest\n");
        hv_windows_abort_guest();
    }
}
