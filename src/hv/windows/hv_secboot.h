/* SPDX-License-Identifier: MIT */
/*
 * Shared binary ABI for Aurora Windows Secure Boot, SEP CSR Measured Boot,
 * Authenticated UEFI Variable Store pre-staging, and Read-Only SEP Attestation.
 *
 * Mirrored identically across:
 *   - aura:          src/hv/windows/hv_secboot.h
 *   - mu:            Silicon/Apple/AppleSiliconPkg/Include/IndustryStandard/AuraSecBootHandoff.h
 *   - AuroraSilicon: drivers/AppleSepAttest/AppleSepAttestHandoff.h
 */
#ifndef AURA_SHARED_SECBOOT_ABI_H
#define AURA_SHARED_SECBOOT_ABI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AURA_WIN_SECBOOT_ADT_PROP  "aura,windows-secboot-v1"
#define AURA_WIN_SECBOOT_MAGIC     0x31434553u /* 'SEC1' LE */
#define AURA_WIN_SECBOOT_VERSION   1u
#define AURA_WIN_SECBOOT_HVC_CALL  0x4155525345430000ULL /* "AURSEC\0\0" */
#define AURA_WIN_SECBOOT_HVC_ACK   0x415552534F4B0000ULL /* "AURSOK\0\0" */

/* Handoff capability and status flags */
#define AURA_SECBOOT_FLAG_STAGE_INFO_VALID (1u << 0)
#define AURA_SECBOOT_FLAG_SEP_SHMEM_LIVE   (1u << 1)
#define AURA_SECBOOT_FLAG_SEP_XARM_LIVE    (1u << 2)
#define AURA_SECBOOT_FLAG_SEP_SKS_LIVE     (1u << 3)
#define AURA_SECBOOT_FLAG_SEP_PNON_LIVE    (1u << 4)
#define AURA_SECBOOT_FLAG_CSR_OPEN         (1u << 5)
#define AURA_SECBOOT_FLAG_CSR_LOCKED       (1u << 6)
#define AURA_SECBOOT_FLAG_NVSTORE_PRELOAD  (1u << 7)
#define AURA_SECBOOT_FLAG_ENFORCING        (1u << 8)
#define AURA_SECBOOT_FLAG_TBPM_VALID       (1u << 9)
#define AURA_SECBOOT_FLAG_LP_COIH_VALID    (1u << 10)
#define AURA_SECBOOT_FLAG_LPOL_VALID       (1u << 11)
#define AURA_SECBOOT_FLAG_SEP_DEFERRED_J804 (1u << 12)

/* Aura Stage 1/2 policy, state, and flavour enums */
#define AURA_SECBOOT_POLICY_OFF     0u
#define AURA_SECBOOT_POLICY_AUDIT   1u
#define AURA_SECBOOT_POLICY_ENFORCE 2u

#define AURA_SECBOOT_STATE_UNVERIFIED 0u
#define AURA_SECBOOT_STATE_PARTIAL    1u
#define AURA_SECBOOT_STATE_VERIFIED   2u

#define AURA_SECBOOT_FLAVOUR_DEV    0u
#define AURA_SECBOOT_FLAVOUR_SECURE 1u

/* UEFI Secure Boot modes exposed in AuroraBios & handoff */
#define AURA_UEFI_SECBOOT_DISABLED 0u
#define AURA_UEFI_SECBOOT_AUDIT    1u
#define AURA_UEFI_SECBOOT_ENFORCE  2u

/* UEFI Secure Boot key profiles */
#define AURA_UEFI_KEY_PROFILE_NONE        0u
#define AURA_UEFI_KEY_PROFILE_MS_ONLY     1u
#define AURA_UEFI_KEY_PROFILE_MS_AND_3P   2u
#define AURA_UEFI_KEY_PROFILE_CUSTOM      3u

/*
 * EL2 HVC calling convention (hvc #0, ESR_ISS == 0, serialized under HV bhl):
 *   Inputs:  x0 = AURA_WIN_SECBOOT_HVC_CALL, x1 = opcode (0..9), x2..x4 = args
 *   Outputs: x0 = AURA_WIN_SECBOOT_HVC_ACK
 *            x1 = 0 on success, or negative POSIX errno cast to uint64_t:
 *                 -1 (-EPERM), -2 (-ENOENT), -5 (-EIO), -13 (-EACCES), -16 (-EBUSY),
 *                 -19 (-ENODEV), -22 (-EINVAL), -28 (-ENOSPC), -95 (-EOPNOTSUPP)
 *            x2, x3 = opcode-specific outputs (0 on error unless noted)
 *
 * Per-opcode register assignments:
 *   OP_INFO (0):            in: x2=0, x3=0, x4=0
 *                           out: x2=live_flags (AURA_SECBOOT_FLAG_*),
 *                                x3=((uint64_t)mbl_event_count << 32) | mbl_size
 *   OP_EXTEND (1):          in: x2=req_pa (aura_secboot_extend_req), x3=req_size (128 or 0)
 *                           out: x2=new_mbl_size, x3=new_mbl_event_count
 *                           (rejected with -EPERM once CSR_LOCKED is set)
 *   OP_LOCK (2):            in: x2=uefi_mode | (setup_mode << 8) | (key_profile << 16),
 *                               x3=uefi_policy_sha384_pa (48B guest PA, or 0)
 *                           out: x2=live_flags, x3=csr_slot_flags (0x06)
 *                           (idempotent if already locked)
 *   OP_READ_MBL (3):        in: x2=out_pa, x3=out_cap
 *                           out: x2=bytes_written (or required_size on -ENOSPC), x3=mbl_event_count
 *   OP_READ_PNON (4):       in: x2=pnon_op (0x0E|0x26|0x36|0x3E only), x3=out_pa, x4=out_cap
 *                           out: x2=bytes_written (or required_size on -ENOSPC), x3=0
 *   OP_READ_LPOL (5):       in: x2=out_pa, x3=out_cap
 *                           out: x2=bytes_written (or required_size on -ENOSPC), x3=0
 *   OP_GET_INFO_STRUCT (6): in: x2=out_pa, x3=out_cap (>= 96)
 *                           out: x2=bytes_written (96), x3=0
 *   OP_SKS_ATTEST_DAK (7):  in: x2=req_pa (aura_secboot_dak_req), x3=req_size (64 or 0)
 *                           out: x2=bytes_written, x3=0
 *   OP_SKS_SYSKEY_PUB (8):  in: x2=req_pa (aura_secboot_syskey_req), x3=req_size (80 or 0)
 *                           out: x2=bytes_written, x3=0
 *   OP_SKS_SYSKEY_CERT (9): in: x2=req_pa (aura_secboot_syskey_req), x3=req_size (80 or 0)
 *                           out: x2=bytes_written, x3=0
 */
#define AURA_SECBOOT_HVC_OP_INFO            0ULL
#define AURA_SECBOOT_HVC_OP_EXTEND          1ULL
#define AURA_SECBOOT_HVC_OP_LOCK            2ULL
#define AURA_SECBOOT_HVC_OP_READ_MBL        3ULL
#define AURA_SECBOOT_HVC_OP_READ_PNON       4ULL
#define AURA_SECBOOT_HVC_OP_READ_LPOL       5ULL
#define AURA_SECBOOT_HVC_OP_GET_INFO_STRUCT 6ULL
#define AURA_SECBOOT_HVC_OP_SKS_ATTEST_DAK  7ULL
#define AURA_SECBOOT_HVC_OP_SKS_SYSKEY_PUB  8ULL
#define AURA_SECBOOT_HVC_OP_SKS_SYSKEY_CERT 9ULL

/* AURMBL01 event types (exact match to aura src/sep_csr.h & verifier.py) */
#define AURA_MBL_EVENT_STAGE1_INFO    1u
#define AURA_MBL_EVENT_STAGE2         2u
#define AURA_MBL_EVENT_UBOOT          3u
#define AURA_MBL_EVENT_DTB            4u
#define AURA_MBL_EVENT_KERNEL         5u
#define AURA_MBL_EVENT_INITRAMFS      6u
#define AURA_MBL_EVENT_CMDLINE        7u
#define AURA_MBL_EVENT_SECBOOT_POLICY 8u
#define AURA_MBL_EVENT_UKI            9u

/* Secboot verdicts (exact match to aura src/secboot.h) */
#define AURA_VERDICT_VERIFIED      0u
#define AURA_VERDICT_BAD_FORMAT    1u
#define AURA_VERDICT_UNKNOWN_KEY   2u
#define AURA_VERDICT_BAD_SIGNATURE 3u
#define AURA_VERDICT_ROLLBACK      4u
#define AURA_VERDICT_UNSIGNED      5u
#define AURA_VERDICT_MEASURED      6u
#define AURA_VERDICT_TEST_KEY      7u

/* Extend request passed at guest PA in regs[2] for OP_EXTEND (128 bytes) */
struct aura_secboot_extend_req {
    uint32_t event_type;
    uint32_t verdict;
    uint32_t data_len;
    uint32_t reserved;
    uint8_t  sha384[48];
    char     component[64];
};

/* DAK attestation request passed at guest PA in regs[2] for OP_SKS_ATTEST_DAK (64 bytes) */
struct aura_secboot_dak_req {
    uint64_t out_pa;
    uint32_t out_cap;
    uint32_t salt_len; /* 16..32 */
    uint8_t  salt[48];
};

/* System-key pub/cert request passed at guest PA in regs[2] for OP_SKS_SYSKEY_{PUB,CERT} (80 bytes) */
struct aura_secboot_syskey_req {
    uint64_t out_pa;
    uint32_t out_cap;
    uint32_t skt;      /* 1=SIK, 2=UIK, 6=OIK, 9=DAK, 10=SDAK */
    uint32_t skg;      /* 1=FACTORY (SIK only), 2=COMMITTED */
    uint32_t salt_len; /* 0..32 (oskc2 only) */
    uint8_t  salt[48];
    uint64_t reserved;
};

/* Byte-identical to Linux include/uapi/linux/apple_sep_attest.h struct sep_attest_info (96 bytes) */
struct aura_sep_attest_info {
    uint32_t version;
    uint32_t sks_ready;
    uint32_t pnon_available;
    uint32_t machine_refkey_present;
    uint32_t handoff_active;
    uint32_t csr_locked;
    uint32_t mbl_len;
    uint8_t  csr_slot_uuid[16];
    uint32_t csr_slot_flags;
    uint8_t  csr_digest[48];
};

/* Raw authenticated UEFI variable store A/B envelope (\EFI\Aurora\authvars_{a,b}.bin) (32 bytes) */
#define AURA_AUTHVARS_MAGIC      0x56415241u /* 'ARAV' LE */
#define AURA_AUTHVARS_VERSION    1u
#define AURA_AUTHVARS_STORE_SIZE 0x80000u    /* 512 KiB */
struct aura_authvars_header {
    uint32_t magic;
    uint32_t version;
    uint64_t generation;
    uint32_t store_size;
    uint32_t payload_crc32;
    uint32_t reserved;
    uint32_t header_crc32;
};

/* Handoff blob at /chosen/aura,windows-secboot-v1 AND ACPI \_SB.SEC0 (_HID "AURASEC0") (368 bytes) */
struct aura_windows_secboot_handoff {
    uint32_t magic;
    uint32_t version;
    uint32_t total_size;
    uint32_t crc32; /* IEEE CRC32 over bytes [16..total_size) */
    uint32_t flags;
    uint8_t  aura_policy;
    uint8_t  aura_state;
    uint8_t  stage1_flavour;
    uint8_t  stage2_flavour;
    uint32_t apple_secure_boot;
    uint32_t effective_security_mode_ap;
    uint32_t mu_verdict;
    uint32_t mbl_size;
    uint32_t mbl_event_count;
    uint32_t csr_slot_flags;
    uint32_t nvstore_size;
    uint32_t nvstore_generation;
    uint64_t hvc_call;
    uint64_t mbl_pa;
    uint64_t nvstore_pa;
    uint64_t lpol_pa;
    uint32_t lpol_size;
    uint32_t uefi_secboot_mode;
    uint32_t uefi_setup_mode;
    uint32_t uefi_key_profile;
    uint32_t reserved0;
    uint32_t reserved1;
    uint8_t  lp_coih[48];
    uint8_t  tbpm[48];
    uint8_t  mu_sha384[48];
    uint8_t  csr_slot_uuid[16];
    uint8_t  csr_digest[48];
    uint8_t  uefi_policy_sha384[48];
};

_Static_assert(sizeof(struct aura_secboot_extend_req) == 128,
               "aura_secboot_extend_req must be 128 bytes");
_Static_assert(sizeof(struct aura_secboot_dak_req) == 64,
               "aura_secboot_dak_req must be 64 bytes");
_Static_assert(sizeof(struct aura_secboot_syskey_req) == 80,
               "aura_secboot_syskey_req must be 80 bytes");
_Static_assert(sizeof(struct aura_sep_attest_info) == 96,
               "aura_sep_attest_info must be 96 bytes");
_Static_assert(sizeof(struct aura_authvars_header) == 32,
               "aura_authvars_header must be 32 bytes");
_Static_assert(sizeof(struct aura_windows_secboot_handoff) == 368,
               "aura_windows_secboot_handoff must be 368 bytes");
_Static_assert(offsetof(struct aura_authvars_header, header_crc32) == 28,
               "aura_authvars_header.header_crc32 offset");
_Static_assert(offsetof(struct aura_sep_attest_info, csr_slot_uuid) == 28,
               "aura_sep_attest_info.csr_slot_uuid offset");
_Static_assert(offsetof(struct aura_sep_attest_info, csr_digest) == 48,
               "aura_sep_attest_info.csr_digest offset");
_Static_assert(offsetof(struct aura_windows_secboot_handoff, flags) == 16,
               "aura_windows_secboot_handoff.flags offset");
_Static_assert(offsetof(struct aura_windows_secboot_handoff, hvc_call) == 56,
               "aura_windows_secboot_handoff.hvc_call offset");
_Static_assert(offsetof(struct aura_windows_secboot_handoff, lp_coih) == 112,
               "aura_windows_secboot_handoff.lp_coih offset");

/* Aura Windows EL2 Secure Boot & SEP CSR Measured Boot interfaces */
struct boot_args;

void hv_windows_secboot_set_mu_verdict(uint32_t verdict);
void hv_windows_secboot_set_nvstore(const void *data, uint32_t size, uint32_t generation);
bool hv_windows_secboot_has_nvstore(uint32_t *out_size, uint32_t *out_generation);
int hv_windows_secboot_attach_sep(void);
int hv_windows_secboot_prepare(void *guest_adt, size_t *guest_adt_size, size_t guest_adt_cap,
                               const void *mu_image, size_t mu_size, uint64_t guest_ram_base,
                               uint64_t guest_ram_size, uint64_t nvstore_pa);
int hv_windows_secboot_map_stage2(void);
void hv_windows_secboot_guest_enter(const struct boot_args *gba);
uint64_t hv_windows_secboot_proxy_prepare(uint64_t mu_pa, uint64_t mu_size, uint64_t nvstore_pa,
                                          uint64_t nvstore_size);
bool hv_windows_secboot_hvc(uint64_t *regs);

#endif /* AURA_SHARED_SECBOOT_ABI_H */
