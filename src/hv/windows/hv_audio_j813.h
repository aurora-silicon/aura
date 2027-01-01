/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_AUDIO_J813_H
#define HV_AUDIO_J813_H

#include "types.h"

/*
 * T8142 (J813/J815/J704) and T8152 (J804) AOP audio & sensors for Windows
 * (AppleAopAudio, ACPI\AURA8157 / J804AUD0), built in by default with WINDOWS=1
 * (WINDOWS_AUDIO=1, runtime-gated by live ADT).
 *
 * Shared audio handoff ABI:
 *   - 0xF70008000 (16 KiB, RO): struct j804_audio_handoff (+ J813 extension on T8142;
 *       extension tail remains zeroed on T8152 as expected by AppleAopT8152Hw.c)
 *   - 0xF80000000 (16 MiB, RW): the DMA arena, mapped into the board's AOP DART:
 *       T8142: /arm-io/dart-aop (dart,t8110) streams 0/1/8/11
 *       T8152: /arm-io/dart-sbr (dart,gen3) mapper-{aop,exclave-aop,admac-base-ns,admac-leap-s}
 *       at DVA 0x110_0000_0000 (AOP/ADMAC) and 0x200_0000_0000 (setup/exclave port).
 * All other audio MMIO is the identity MMIO map hv_boot_windows_mu_standalone() gives the guest.
 * J8MEDCAP (hv_exc.c) reports bit 0 once this is set up, which the driver
 * checks before it reads the handoff page.
 */
#define HV_AUDIO_HANDOFF_BASE 0xF70008000UL
#define HV_AUDIO_HANDOFF_SIZE 0x4000UL
#define HV_AUDIO_ARENA_IPA    0xF80000000UL
#define HV_AUDIO_ARENA_SIZE   0x1000000UL /* 16 MiB */

#define J804_AUDIO_HANDOFF_MAGIC   0x5541384AU /* "J8AU" */
#define J804_AUDIO_HANDOFF_VERSION 1U

#define J804_AUDIO_FLAG_MIC_READY        (1U << 0)
#define J804_AUDIO_FLAG_JACK_READY       (1U << 1)
#define J804_AUDIO_FLAG_SPKR_READY       (1U << 2)
#define J804_AUDIO_FLAG_BOP_VALID        (1U << 3)
#define J804_AUDIO_FLAG_SENSOR_CAL_VALID (1U << 4)

#define J804_AOP_CAL_MAX_BYTES 128U

struct j804_aop_cal_slot {
    u32 len;
    u8 data[J804_AOP_CAL_MAX_BYTES];
};

struct j804_audio_handoff {
    u32 magic;
    u32 version;
    u32 flags;
    u32 speaker_id;
    u64 arena_ipa;
    u64 arena_pa;
    u64 arena_size;
    u64 dva_sid0_base;
    u64 dva_sid1_base;
    u32 amp_gain_max;
    u32 dvc_floor;
    u8 bop_config[24];
    u8 amp_tx_zd[6][8];
    u32 speaker_config_len;
    u32 reserved0;
    u8 speaker_config[64];
    /* Appended AOP IMU factory calibration blobs (bits 0..2 accel, 3..5 gyro). */
    u32 sensor_cal_mask;
    u32 reserved1;
    struct j804_aop_cal_slot accel_cal[3];
    struct j804_aop_cal_slot gyro_cal[3];
};

int hv_audio_j813_prepare(void);
bool hv_audio_j813_ready(void);

#ifdef HV_AUDIO_J813_HOST_TEST
void hv_audio_j813_host_reset(void);
#endif

#endif
