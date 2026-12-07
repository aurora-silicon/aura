/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_AUDIO_J804_H
#define HV_AUDIO_J804_H

#include "types.h"

struct exc_info;

/*
 * J804 (T8152, board_id 0x22) Borealis Audio (Internal Mic, 3.5mm Jack, and
 * Protected Internal Speakers) EL2 Stage-2 pass-through, dart-sbr SID 0/1/39/42
 * translation, and RO handoff page.
 *
 * Fixed virtual service IPAs (match Mu MacBookPro2026Pkg SsdtAudio.asl):
 *   - 0xF70008000 (16 KiB, hooked RO): struct j804_audio_handoff
 *   - 0xF80000000 (16 MiB, RW RAM):    Audio DMA arena mapped in dart-sbr
 *       SIDs 0, 39, 42 -> DVA 0x110_0000_0000 + offset
 *       SID  1         -> DVA 0x200_0000_0000 + offset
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

int hv_audio_j804_prepare(void);
bool hv_audio_j804_ready(void);

/* Shared-page hook helpers called by hv_borealis_j804.c (PMGR G0) & j804_n1.c (GPIO0). */
bool hv_audio_j804_pmgr0_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
bool hv_audio_j804_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);

#endif
