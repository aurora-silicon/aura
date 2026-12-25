/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_SEP_J804_H
#define HV_SEP_J804_H

#include "types.h"

/*
 * Touch ID (SEP + Mesa fingerprint sensor, AppleMesaBio / ACPI\NTAS00B0) EL2
 * Stage-2 pass-through, owned-SID0 dart-sep arena mapping, RO handoff region,
 * and APFS-verified xART HVC.
 *
 * Synthetic IPAs exposed to Windows:
 *   - 0xF70014000 (64 KiB, hooked RO): struct j804_mesa_handoff + lpol + ibot [+ XARTWIN1 at +0xFC00]
 *   - 0xF70024000 (16 KiB, hooked RW): SEP post-office mailbox alias
 *   - 0xF70028000 (16 KiB, hooked RW): Mesa GPIO/PMGR alias:
 *       +0x00 (RW 32-bit): power GPIO pin (active-high normalized to guest)
 *       +0x04 (RO 32-bit): AP GPIO data-ready pin
 *       +0x08 (RW 32-bit): PMGR ps_spi_p
 *       +0x0C (RW 32-bit): PMGR ps_spi2
 *   - 0xF81000000 (4 MiB, HW NC RW):  SEP DMA arena mapped in dart-sep SID 0
 *   - board SPI base (16 KiB, RW):    Mesa SPI controller (spi-1,spimc)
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
#define HV_MESA_DVA_BASE_32     0x4000ULL
#define HV_MESA_SEPFW_DVA       0x1000000ULL

#define HV_WINDOWS_J804_SEP_XART_CALL 0x4A38584152540000ULL /* "J8XART\0\0" */
#define HV_WINDOWS_J804_SEP_XART_ACK  0x4A3858414F4B0000ULL /* "J8XAOK\0\0" */

#define HV_SEP_XART_OP_INFO        0ULL
#define HV_SEP_XART_OP_READ_BLOCK  1ULL
#define HV_SEP_XART_OP_WRITE_BLOCK 2ULL
#define HV_SEP_XART_OP_ARM_WRITES  3ULL
#define HV_SEP_XART_ARM_MAGIC      0x57494E5841525431ULL /* "WINXART1" */
/*
 * Native write window (host or standalone boot where Windows' AppleNvme owns the SSD): the
 * guest writes xART blocks itself through its disk stack, only inside the window published in
 * the handoff (struct j804_mesa_xart_window); EL2 never writes the SSD. A driver that knows this
 * arms with ARM_NATIVE_MAGIC, and WRITE_BLOCK then only updates EL2's copy, so the SEP's reads
 * stay coherent. Older drivers never see WRITE_OK on such a boot and stay read-only.
 */
#define HV_SEP_XART_ARM_NATIVE_MAGIC   0x57494E5841525432ULL /* "WINXART2" */
#define HV_SEP_XART_INFO_NATIVE_WINDOW (1ULL << 4)

#define J804_MESA_HANDOFF_MAGIC   0x4D4553414A383034ULL /* "MESAJ804" */
#define J804_MESA_HANDOFF_VERSION 1U

#define J804_MESA_FLAG_LPOL_VALID         (1U << 0)
#define J804_MESA_FLAG_IBOT_VALID         (1U << 1)
#define J804_MESA_FLAG_OS_UUID_VALID      (1U << 2)
#define J804_MESA_FLAG_DART_MAPPED        (1U << 3)
#define J804_MESA_FLAG_XART_FOUND         (1U << 4)
#define J804_MESA_FLAG_XART_WRITE_OK      (1U << 5)
#define J804_MESA_FLAG_XART_NATIVE_WINDOW (1U << 6)
#define J804_MESA_FLAG_SENSOR_R3          (1U << 7)
#define J804_MESA_FLAG_SPI_MODE2          (1U << 8)
#define J804_MESA_FLAG_COLD_BOOT          (1U << 9)
#define J804_MESA_FLAG_SEPOS13            (1U << 10)

/* At this offset in the 64 KiB handoff region (past the largest lpol + ibot) when flag bit 6. */
#define J804_MESA_XART_WINDOW_OFFSET  0xFC00U
#define J804_MESA_XART_WINDOW_MAGIC   0x314E495754524158ULL /* "XARTWIN1" */
#define J804_MESA_XART_WINDOW_VERSION 1U

struct j804_mesa_xart_window {
    u64 magic;
    u32 version;
    u32 block_size;     /* 4096: one xART block is one disk LBA */
    u64 first_lba;      /* disk LBA of .gl block 0 */
    u32 blocks;         /* 1536 */
    u32 reserved0;
    u8 disk_guid[16];   /* GPT header DiskGUID of the SSD */
    u64 disk_blocks;    /* namespace size in LBAs */
    u8 part_guid[16];   /* unique GUID of the iBoot System Container partition */
    u64 part_first_lba; /* its GPT range; the window lies inside it */
    u64 part_last_lba;
};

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
    u32 board_tag; /* 4 lowercase ASCII bytes from ADT target-type (e.g. "j514", "j815"), 0 = j804 */
};

typedef bool (*j804_sep_block_read_fn)(void *opaque, u64 lba, u32 count, void *buf);

/* Called from hv_ahci_nvme_attach() right before nvme_set_fence() is armed. */
void hv_sep_j804_discover_xart_nvme(j804_sep_block_read_fn read_fn, void *opaque, u64 nsze,
                                    u8 *scratch_4k);

/*
 * Native NVMe boot (winmu=): locate the xART .gl store and copy it while Aura still owns NVMe.
 * Call before nvme_shutdown() and before hv_sep_j804_prepare(). 0 when copied.
 */
int hv_sep_j804_snapshot_xart_nvme(void);
bool hv_sep_j804_xart_snapshotted(void);
bool hv_sep_j804_board_supported(void);
int hv_sep_j804_prepare(void);
bool hv_sep_j804_ready(void);
/*
 * winsleep=5 (hv_s2r_sep.h), on the boot core with every other core off.  save(): whether the SEP
 * can be told to sleep.  stop(): tells it; a refusal leaves *@lost false with nothing to undo.
 * woke(): wakes it; false when it is given up until a reboot.
 */
bool hv_sep_soc_save(void);
bool hv_sep_soc_stop(bool *lost);
bool hv_sep_soc_woke(void);
bool hv_sep_j804_xart_hvc(u64 regs[4]);

#ifdef HV_SEP_J804_HOST_TEST
void hv_sep_j804_host_reset(void);
#endif

#endif /* HV_SEP_J804_H */
