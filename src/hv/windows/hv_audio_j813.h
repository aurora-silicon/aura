/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HV_AUDIO_J813_H
#define HV_AUDIO_J813_H

#include "types.h"

/*
 * J813 (T8142, board_id 0x24) AOP audio for Windows (AppleAopAudio, ACPI\AURA8157,
 * Mu J813BoardPkg AUDIO.asl), built in with WINDOWS_AUDIO=1.
 *
 * The J804 ABI at the same IPAs (hv_audio_j804.h):
 *   - 0xF70008000 (16 KiB, RO): struct j804_audio_handoff + the J813 extension below
 *   - 0xF80000000 (16 MiB, RW): the DMA arena, mapped in dart-aop (0x390fc0000) streams
 *       0 (AOP), 8 (admac-base-ns), 11 (admac-leap-s) at DVA 0x110_0000_0000 + offset
 *       1 (setup port)                                at DVA 0x200_0000_0000 + offset
 * All other audio MMIO is the identity MMIO map hv_boot_windows_mu_standalone() gives the guest.
 * J8MEDCAP (hv_borealis_j804.c) reports bit 0 once this is set up, which the driver
 * checks before it reads the handoff page.
 */

int hv_audio_j813_prepare(void);
bool hv_audio_j813_ready(void);

#endif
