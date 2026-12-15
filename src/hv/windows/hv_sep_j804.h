/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SEP_J804_H
#define HV_SEP_J804_H

#include "types.h"

/*
 * J804 (T8152, board_id 0x22) Touch ID (SEP + Mesa V3 fingerprint sensor,
 * AppleMesaBio / ACPI\NTAS00B0) EL2 Stage-2 pass-through, owned-SID0
 * dart-sep arena mapping, RO handoff region, and APFS-verified xART HVC.
 *
 * Synthetic IPAs exposed to Windows:
 *   - 0xF70014000 (64 KiB, hooked RO): struct j804_mesa_handoff + lpol + ibot
 *   - 0xF70024000 (16 KiB, hooked RW): SEP post-office mailbox alias (+0x00..+0x7F -> 0x28A710080)
 *   - 0xF70028000 (16 KiB, hooked RW): Mesa GPIO/PMGR alias:
 *       +0x00 (RW 32-bit): NUB GPIO 37 (0x3081F0094) - Mesa sensor power
 *       +0x04 (RO 32-bit): AP GPIO 164 (0x31A000290) - Mesa sensor data-ready
 *       +0x08 (RW 32-bit): PMGR G0 ps_spi_p (0x300700D40)
 *       +0x0C (RW 32-bit): PMGR G0 ps_spi2  (0x3007010C0)
 *   - 0xF81000000 (4 MiB, HW NC RW):  SEP DMA arena mapped in dart-sep SID 0 at 0x100_0000_4000
 *   - 0x331108000 (16 KiB, HW RW):    SPI2 controller (spi-1,spimc)
 */

#define HV_MESA_HANDOFF_BASE    0xF70014000UL
#define HV_MESA_HANDOFF_SIZE    0x10000UL /* 64 KiB */
#define HV_MESA_MBOX_ALIAS_BASE 0xF70024000UL
#define HV_MESA_MBOX_ALIAS_SIZE 0x4000UL
#define HV_MESA_GPIO_ALIAS_BASE 0xF70028000UL
#define HV_MESA_GPIO_ALIAS_SIZE 0x4000UL
#define HV_MESA_ARENA_IPA       0xF81000000UL
#define HV_MESA_ARENA_SIZE      0x400000UL /* 4 MiB = 256 x 16 KiB pages */
#define HV_MESA_DVA_BASE        0x10000004000ULL

#define HV_WINDOWS_J804_SEP_XART_CALL 0x4A38584152540000ULL /* "J8XART\0\0" */
#define HV_WINDOWS_J804_SEP_XART_ACK  0x4A3858414F4B0000ULL /* "J8XAOK\0\0" */

#define HV_SEP_XART_OP_INFO        0ULL
#define HV_SEP_XART_OP_READ_BLOCK  1ULL
#define HV_SEP_XART_OP_WRITE_BLOCK 2ULL
#define HV_SEP_XART_OP_ARM_WRITES  3ULL
#define HV_SEP_XART_ARM_MAGIC      0x57494E5841525431ULL /* "WINXART1" */

#define J804_MESA_HANDOFF_MAGIC   0x4D4553414A383034ULL /* "MESAJ804" */
#define J804_MESA_HANDOFF_VERSION 1U

#define J804_MESA_FLAG_LPOL_VALID    (1U << 0)
#define J804_MESA_FLAG_IBOT_VALID    (1U << 1)
#define J804_MESA_FLAG_OS_UUID_VALID (1U << 2)
#define J804_MESA_FLAG_DART_MAPPED   (1U << 3)
#define J804_MESA_FLAG_XART_FOUND    (1U << 4)
#define J804_MESA_FLAG_XART_WRITE_OK (1U << 5)

struct j804_mesa_handoff {
    u64 magic;
    u32 version;
    u32 flags;
    u64 sepfw_pa;
    u64 sepfw_size;
    u64 arena_ipa;
    u64 arena_dva;
    u64 arena_size;
    u32 lpol_offset;
    u32 lpol_size;
    u32 ibot_offset;
    u32 ibot_size;
    u32 xart_gl_blocks;
    u32 spi_clk_hz;
    u64 xart_gl_byte_off;
    u8 win_os_uuid[16];
    u32 sid1_tcr_before;
    u32 sid1_ttbr_before;
    u32 sid2_tcr_before;
    u32 sid2_ttbr_before;
    u32 sid1_tcr_after;
    u32 sid1_ttbr_after;
    u32 sid2_tcr_after;
    u32 sid2_ttbr_after;
    u32 sid0_tcr_after;
    u32 sid0_ttbr_after;
    u32 dart_enable_after;
    u32 board_tag; /* 4 lowercase ASCII bytes from ADT target-type (e.g. "j815"), 0 = j804 */
};

typedef bool (*j804_sep_block_read_fn)(void *opaque, u64 lba, u32 count, void *buf);

/* Called from hv_ahci_nvme_attach() right before nvme_set_fence() is armed. */
void hv_sep_j804_discover_xart_nvme(j804_sep_block_read_fn read_fn, void *opaque, u64 nsze,
                                    u8 *scratch_4k);

int hv_sep_j804_prepare(void);
bool hv_sep_j804_ready(void);
bool hv_sep_j804_xart_hvc(u64 regs[4]);

#endif /* HV_SEP_J804_H */
