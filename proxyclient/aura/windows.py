# SPDX-License-Identifier: MIT
"""Explicit, hash-bound Aura -> Mu Windows launch admission.

Importing this module never opens a device or loads the allocating proxy helpers.
The ordinary Aura guest path is not selected by this launcher.
"""
from dataclasses import dataclass, replace
import hashlib
import json
import os
from pathlib import Path
import re
import struct
from types import SimpleNamespace
import zlib

CAPS_MAGIC = 0x4157494E00000000
CAPS_ABI = 1
REQUIRED_CAPS = 0x000F
FRAMEBUFFER_SHADOW = 0x0010
N1_HANDOFF = 0x0020
N1_ACQUIRE = 0x1000  # 0x0800 is reserved for CPUFREQ_OWNERSHIP (public PR93).
CONFIGURATION = 0x0040
MEMORY_PREFLIGHT = 0x0080
SERIAL_CAPTURE = 0x0100
SERIAL_CDC_ISOLATED = 0x0200
MTP_HANDOFF = 0x0400
CPUFREQ_OWNERSHIP = 0x0800
XFER = 0x2000  # HvXfer bulk channel: P_HV_MAP_XFER + HV_XFER events (src/hv/windows/hv_xfer.c)
ECPU_BOOT_STATE = 0x4000  # P_HV_WINDOWS_ECPU_BOOT_STATE (docs/t8142-ecpu-stepup.md)
TSO = 0x8000  # Hardware TSO enable: HV_WINDOWS_TSO (ACTLR_EL12.EnTSO)
# The T8152 carrier rules are P_HV_WINDOWS_CAPS2 bits 8-12 (they were CAPS bits 11-15, which
# j813-windows uses for CPU frequency ownership, N1 acquire, HvXfer and the E boot state).
# T8152 stage-2 allowlist policy, the guest RAM window op and the T8152 Fast IPI
# opt-in. A resident without it must never run a J804 guest.
CAPS2_T8152_POLICY = 0x0100
T8152_POLICY = CAPS2_T8152_POLICY
# The resident refuses a T8152 launch unless all 12 CPUs are live in its dispatch loop.
# A resident without it must never run one.
CAPS2_T8152_LIVE_CPUS = 0x0200
T8152_LIVE_CPUS = CAPS2_T8152_LIVE_CPUS
# The resident traps and completes guest WFE on T8152 (HCR_EL2.TWE) and keeps its code below
# the CTXR exec window and CTXR_D's last 32 MiB block. A resident without it must never run one.
CAPS2_T8152_WFE_PLACEMENT = 0x0400
T8152_WFE_PLACEMENT = CAPS2_T8152_WFE_PLACEMENT
# The resident reaches the guest's ACTLR_EL1 on T8152 only through the architectural ACTLR_EL12;
# a resident without it writes the implementation-defined alias, which UNDEFs at EL2 there.
CAPS2_T8152_ACTLR_ARCH = 0x0800
T8152_ACTLR_ARCH = CAPS2_T8152_ACTLR_ARCH
# The resident runs a T8152 guest OS with every ICC_* access trapped to EL2 (ICH_HCR_EL2
# En|TC|TALL0|TALL1) and a software GICv3 CPU interface (Phase 3 measurement (f):
# GIC_CPUIF_UNDEF in the hardware-interface configuration). Without it, never run one.
CAPS2_T8152_GIC_TRAPALL = 0x1000
T8152_GIC_TRAPALL = CAPS2_T8152_GIC_TRAPALL
CAPS2_NESTED_EL2 = 0x2000
CAPS2_MAGIC = 0x4157493200000000          # 'AWI2'
CAPS2_AHCI = 0x0001                       # AHCI RAM store v1
CAPS2_AHCI_NVME = 0x0020                  # D5 v1
CAPS2_USB = 0x0002                        # USB passthrough v1
CAPS2_GPU = 0x0004                        # G0 GPU admission v1
CAPS2_GPU_PROBE = 0x0010                  # G1 power-on, boot marker, mediated forwarding
CAPS2_GPU_G2 = 0x0040                     # G2 guards, grants, UAT audit (bit 5 on gpu3)
CAPS2_INPUT = 0x0008                      # input v1
CAPS2_SCANOUT = 0x0080                    # scanout v1
T8152_RULES = (T8152_POLICY | T8152_LIVE_CPUS | T8152_WFE_PLACEMENT | T8152_ACTLR_ARCH |
               T8152_GIC_TRAPALL)
T8152_CPUS = 12
CONFIG_T8142_EXPERIMENTAL = 0x0001
# The same resident bit on T8152: the absent-PMUv3 UNDEF recovery only (M3 run 1: bootmgr's
# "mrs x9, PMCCNTR_EL0" (0xd53b9d09) UNDEFed at EL1 there, ESR_EL1 0x02000000, as on T8142).
CONFIG_GUEST_COMPAT = CONFIG_T8142_EXPERIMENTAL
T8152_PMU_UNDEF = "t8152-pmu-undef"
GUEST_COMPATIBILITY = ("none", "t8142-experimental", T8152_PMU_UNDEF)
CONFIG_FRAMEBUFFER_SHADOW = 0x0002
CONFIG_SERIAL_CAPTURE = 0x0004
CONFIG_SERIAL_CDC = 0x0008
CONFIG_MTP = 0x0010
CONFIG_CPUFREQ = 0x0020
CONFIG_TSO = 0x0040
CONFIG_NESTED_EL2 = 0x0080
CONFIG_SOFT_GIC_TRAPALL = 0x0100
CONFIG_T8152_FAST_IPI = 0x10000
CONFIG_T8152_SOFT_GIC = 0x20000
CONFIG_T8152_WFI = 0x40000  # real WFI at EL2, only after Phase 3 measurement (a)
MTP_DISABLED_PROPERTY = "aura,windows-mtp-disabled"
PSCI_SUSPEND_PROPERTY = "aura,windows-psci-suspend-v1"
S0IX_PROPERTY = "aura,windows-s0ix-v1"
HIBER_WRITE_PROPERTY = "aura,windows-hiber-write-v1"
SECBOOT_PROPERTY = "aura,windows-secboot-v1"
SECBOOT_HANDOFF_MAGIC = 0x31434553  # 'SEC1' LE
SECBOOT_HANDOFF_VERSION = 1
SECBOOT_HANDOFF_SIZE = 368
MTP_RESERVED_BASE = 0x10020000000
MTP_RESERVED_BASE_J516C = 0x10100000000
MTP_RESERVED_BASE_T8112 = 0x900000000
MTP_RESERVED_SIZE = 0x200000
MTP_RESERVED_SIZE_J804 = 0x800000
MTP_PROFILES = {
    "j813-v1": {"chip_id": 0x8142, "model": "Mac17,3", "reserved_base": MTP_RESERVED_BASE},
    "j815-v1": {"chip_id": 0x8142, "model": "Mac17,4", "reserved_base": MTP_RESERVED_BASE},
    "j704-v1": {"chip_id": 0x8142, "model": "Mac17,2", "reserved_base": MTP_RESERVED_BASE},
    "j804-v1": {"chip_id": 0x8152, "model": "Mac18,1", "reserved_base": MTP_RESERVED_BASE,
                "reserved_size": MTP_RESERVED_SIZE_J804},
    "j714s-v1": {"chip_id": 0x6050, "model": "Mac17,9", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j716s-v1": {"chip_id": 0x6050, "model": "Mac17,8", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j714c-v1": {"chip_id": 0x6050, "model": "Mac17,7", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j716c-v1": {"chip_id": 0x6050, "model": "Mac17,6", "reserved_base": MTP_RESERVED_BASE_J516C},
    "k114s-v1": {"chip_id": 0x6050, "model": "Mac17,13", "reserved_base": MTP_RESERVED_BASE_J516C},
    "k116s-v1": {"chip_id": 0x6050, "model": "Mac17,12", "reserved_base": MTP_RESERVED_BASE_J516C},
    "k114c-v1": {"chip_id": 0x6050, "model": "Mac17,11", "reserved_base": MTP_RESERVED_BASE_J516C},
    "k116c-v1": {"chip_id": 0x6050, "model": "Mac17,10", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j516c-v1": {"chip_id": 0x6031, "model": "Mac15,9", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j514c-v1": {"chip_id": 0x6031, "model": "Mac15,8", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j514m-v1": {"chip_id": 0x6034, "model": "Mac15,10", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j516m-v1": {"chip_id": 0x6034, "model": "Mac15,11", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j514s-v1": {"chip_id": 0x6030, "model": "Mac15,6", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j516s-v1": {"chip_id": 0x6030, "model": "Mac15,7", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j613-v1": {"chip_id": 0x8122, "model": "Mac15,12", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j615-v1": {"chip_id": 0x8122, "model": "Mac15,13", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j504-v1": {"chip_id": 0x8122, "model": "Mac15,3", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j713-v1": {"chip_id": 0x8132, "model": "Mac16,12", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j715-v1": {"chip_id": 0x8132, "model": "Mac16,13", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j604-v1": {"chip_id": 0x8132, "model": "Mac16,1", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j614s-v1": {"chip_id": 0x6040, "model": "Mac16,8", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j616s-v1": {"chip_id": 0x6040, "model": "Mac16,7", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j614c-v1": {"chip_id": 0x6041, "model": "Mac16,6", "reserved_base": MTP_RESERVED_BASE_J516C},
    "j616c-v1": {"chip_id": 0x6041, "model": "Mac16,5", "reserved_base": MTP_RESERVED_BASE_J516C},
}

# `usb` profiles that leave the non-proxy USB-C/USB4 ADT nodes to the guest: chip id, model.
USB_ADT_PROFILES = {
    "j313-v1": (0x8103, "MacBookAir10,1"),
    "j293-v1": (0x8103, "MacBookPro17,1"),
    "j813-v1": (0x8142, "Mac17,3"),
    "j815-v1": (0x8142, "Mac17,4"),
    "j704-v1": (0x8142, "Mac17,2"),
    "j804-v1": (0x8152, "Mac18,1"),
    "j714s-v1": (0x6050, "Mac17,9"),
    "j716s-v1": (0x6050, "Mac17,8"),
    "j714c-v1": (0x6050, "Mac17,7"),
    "j716c-v1": (0x6050, "Mac17,6"),
    "k114s-v1": (0x6050, "Mac17,13"),
    "k116s-v1": (0x6050, "Mac17,12"),
    "k114c-v1": (0x6050, "Mac17,11"),
    "k116c-v1": (0x6050, "Mac17,10"),
    "j516c-v1": (0x6031, "Mac15,9"),
    "j514c-v1": (0x6031, "Mac15,8"),
    "j514m-v1": (0x6034, "Mac15,10"),
    "j516m-v1": (0x6034, "Mac15,11"),
    "j514s-v1": (0x6030, "Mac15,6"),
    "j516s-v1": (0x6030, "Mac15,7"),
    "j613-v1": (0x8122, "Mac15,12"),
    "j615-v1": (0x8122, "Mac15,13"),
    "j504-v1": (0x8122, "Mac15,3"),
    "j314s-v1": (0x6000, "MacBookPro18,3"),
    "j316s-v1": (0x6000, "MacBookPro18,1"),
    "j314c-v1": (0x6001, "MacBookPro18,4"),
    "j316c-v1": (0x6001, "MacBookPro18,2"),
    "j713-v1": (0x8132, "Mac16,12"),
    "j715-v1": (0x8132, "Mac16,13"),
    "j604-v1": (0x8132, "Mac16,1"),
    "j773g-v1": (0x8132, "Mac16,10"),
    "j614s-v1": (0x6040, "Mac16,8"),
    "j616s-v1": (0x6040, "Mac16,7"),
    "j614c-v1": (0x6041, "Mac16,6"),
    "j616c-v1": (0x6041, "Mac16,5"),
}


def mtp_reserved_base_for_chip(chip_id):
    if chip_id == 0x8112:
        return MTP_RESERVED_BASE_T8112
    if chip_id in (0x8142, 0x8152, 0x6020, 0x6021):
        return MTP_RESERVED_BASE
    return MTP_RESERVED_BASE_J516C


def mtp_reserved_size_for_chip(chip_id):
    if chip_id == 0x8152:
        return MTP_RESERVED_SIZE_J804
    return MTP_RESERVED_SIZE


def mtp_reserved_base(profile, chip_id=None):
    if profile in MTP_PROFILES:
        return MTP_PROFILES[profile]["reserved_base"]
    if profile == "rtkit-handoff" and chip_id is not None:
        return mtp_reserved_base_for_chip(chip_id)
    require(False, "unsupported MTP handoff profile")


def mtp_reserved_size(profile, chip_id=None):
    if profile in MTP_PROFILES:
        return MTP_PROFILES[profile].get("reserved_size", MTP_RESERVED_SIZE)
    if profile == "rtkit-handoff" and chip_id is not None:
        return mtp_reserved_size_for_chip(chip_id)
    require(False, "unsupported MTP handoff profile")
MAX_IMAGE = 1024 * 1024 * 1024
N1_PROPERTY = "aura,windows-n1-v1"
N1_BYTES = 128
CPUFREQ_PROPERTY = "aura,windows-cpufreq-v1"
# Mu Docs/j813-unified-display-marker.md: 4 bytes, LE 1 selects unified GPU+panel device.
UNIFIED_DISPLAY_PROPERTY = "aura,windows-unified-display-v1"
# docs/windows-gpu-fw.md: 48 bytes (<IIQ32s): build, text_size, text_phys, SHA-256 digest.
GPU_FW_PROPERTY = "aura,windows-gpu-fw-v1"
GPU_FW_BYTES = 48
GPU_FW_MAX_TEXT_SIZE = 16 << 20
T8142_GPU_FW_26B123 = 0x0026B123
T8142_GPU_FW_26C62 = 0x00026C62
_T8142_26C62_ENTROPY = ((0x49D6C, 0x49E4F), (0x997E4, 0x998C7))
_T8142_26C62_FILL = (
    (0x224, 4),
    (0x23C, 8),
    (0x4962C, 0x740),
    (0x49D6C, 0x231),
    (0x50224, 4),
    (0x5023C, 8),
    (0x990A4, 0x740),
    (0x997E4, 0x231),
)
T8142_GPU_FW_BUILDS = (
    {
        "build": T8142_GPU_FW_26B123,
        "text_size": 0x9C000,
        "entropy": ((0x49D54, 0x49E37), (0x997E4, 0x998C7)),
        "fill": (
            (0x224, 4),
            (0x23C, 8),
            (0x49614, 0x740),
            (0x49D54, 0x231),
            (0x50224, 4),
            (0x5023C, 8),
            (0x990A4, 0x740),
            (0x997E4, 0x231),
        ),
        "sha256": bytes.fromhex(
            "e3ab327b731bf2f1749b04441f5cb5abfc23f341c399728e2cb46f68b17a39b9"
        ),
    },
    # macOS 27.3 (26C60 and 26C62 share identical armfw_g17g/armfw1_g17g, RTKit-3514.60.8):
    # c000+c010 (production C0), b000+b010 (B0), and a000+a010 (A0).
    {
        "build": T8142_GPU_FW_26C62,
        "text_size": 0x9C000,
        "entropy": _T8142_26C62_ENTROPY,
        "fill": _T8142_26C62_FILL,
        "sha256": bytes.fromhex(
            "91482806286b3a3544570a2eae58ccb84a6914c95ec4e3ae26c63214c48f16c0"
        ),
    },
    {
        "build": T8142_GPU_FW_26C62,
        "text_size": 0x9C000,
        "entropy": _T8142_26C62_ENTROPY,
        "fill": _T8142_26C62_FILL,
        "sha256": bytes.fromhex(
            "3d6aabd423a61158373a859a2baab49dc63fc7b9cf2e214f38860d6ffda8f498"
        ),
    },
    {
        "build": T8142_GPU_FW_26C62,
        "text_size": 0x9C000,
        "entropy": _T8142_26C62_ENTROPY,
        "fill": _T8142_26C62_FILL,
        "sha256": bytes.fromhex(
            "4434bb1514e78ab2704bb64ee4fac3f0bf1963aef3c255e0f3f9347bfb3146ba"
        ),
    },
)
UNIFIED_DISPLAY_PROFILES = {
    "j313-v1": {"chip_id": 0x8103, "board_id": 0x26, "model": "MacBookAir10,1"},
    "j293-v1": {"chip_id": 0x8103, "board_id": None, "model": "MacBookPro17,1"},
    "j314s-v1": {"chip_id": 0x6000, "board_id": None, "model": "MacBookPro18,3"},
    "j316s-v1": {"chip_id": 0x6000, "board_id": 0x0a, "model": "MacBookPro18,1"},
    "j314c-v1": {"chip_id": 0x6001, "board_id": None, "model": "MacBookPro18,4"},
    "j316c-v1": {"chip_id": 0x6001, "board_id": None, "model": "MacBookPro18,2"},
    "j813-v1": {"chip_id": 0x8142, "board_id": 0x24, "model": "Mac17,3"},
    "j815-v1": {"chip_id": 0x8142, "board_id": 0x26, "model": "Mac17,4"},
    "j704-v1": {"chip_id": 0x8142, "board_id": 0x22, "model": "Mac17,2"},
    "j516c-v1": {"chip_id": 0x6031, "board_id": 0x46, "model": "Mac15,9"},
    "j514c-v1": {"chip_id": 0x6031, "board_id": None, "model": "Mac15,8"},
    "j514m-v1": {"chip_id": 0x6034, "board_id": None, "model": "Mac15,10"},
    "j516m-v1": {"chip_id": 0x6034, "board_id": None, "model": "Mac15,11"},
    "j804-v1": {"chip_id": 0x8152, "board_id": 0x22, "model": "Mac18,1"},
    "j714s-v1": {"chip_id": 0x6050, "board_id": 0x08, "model": "Mac17,9"},
    "j716s-v1": {"chip_id": 0x6050, "board_id": 0x0c, "model": "Mac17,8"},
    "j714c-v1": {"chip_id": 0x6050, "board_id": 0x0a, "model": "Mac17,7"},
    "j716c-v1": {"chip_id": 0x6050, "board_id": 0x0e, "model": "Mac17,6"},
    "k114s-v1": {"chip_id": 0x6050, "board_id": 0x14, "model": "Mac17,13"},
    "k116s-v1": {"chip_id": 0x6050, "board_id": 0x16, "model": "Mac17,12"},
    "k114c-v1": {"chip_id": 0x6050, "board_id": 0x04, "model": "Mac17,11"},
    "k116c-v1": {"chip_id": 0x6050, "board_id": None, "model": "Mac17,10"},
    "j514s-v1": {"chip_id": 0x6030, "board_id": 0x04, "model": "Mac15,6"},
    "j516s-v1": {"chip_id": 0x6030, "board_id": 0x06, "model": "Mac15,7"},
    "j613-v1": {"chip_id": 0x8122, "board_id": 0x30, "model": "Mac15,12"},
    "j615-v1": {"chip_id": 0x8122, "board_id": 0x32, "model": "Mac15,13"},
    "j504-v1": {"chip_id": 0x8122, "board_id": None, "model": "Mac15,3"},
    "j713-v1": {"chip_id": 0x8132, "board_id": 0x2c, "model": "Mac16,12"},
    "j715-v1": {"chip_id": 0x8132, "board_id": 0x2e, "model": "Mac16,13"},
    "j604-v1": {"chip_id": 0x8132, "board_id": 0x22, "model": "Mac16,1"},
    "j773g-v1": {"chip_id": 0x8132, "board_id": 0x2a, "model": "Mac16,10"},
    "j614s-v1": {"chip_id": 0x6040, "board_id": 0x04, "model": "Mac16,8"},
    "j616s-v1": {"chip_id": 0x6040, "board_id": 0x06, "model": "Mac16,7"},
    "j614c-v1": {"chip_id": 0x6041, "board_id": 0x04, "model": "Mac16,6"},
    "j616c-v1": {"chip_id": 0x6041, "board_id": 0x06, "model": "Mac16,5"},
}
CPUFREQ_BOOT_PROFILES = {
    "j313-boot-v1": {"chip_id": 0x8103, "board_id": 0x26, "model": "MacBookAir10,1", "name": "J313"},
    "j293-boot-v1": {"chip_id": 0x8103, "board_id": None, "model": "MacBookPro17,1", "name": "J293"},
    "j314s-boot-v1": {"chip_id": 0x6000, "board_id": None, "model": "MacBookPro18,3", "name": "J314s"},
    "j316s-boot-v1": {"chip_id": 0x6000, "board_id": 0x0a, "model": "MacBookPro18,1", "name": "J316s"},
    "j314c-boot-v1": {"chip_id": 0x6001, "board_id": None, "model": "MacBookPro18,4", "name": "J314c"},
    "j316c-boot-v1": {"chip_id": 0x6001, "board_id": None, "model": "MacBookPro18,2", "name": "J316c"},
    "j516c-boot-v1": {"chip_id": 0x6031, "board_id": 0x46, "model": "Mac15,9", "name": "J516c"},
    "j514c-boot-v1": {"chip_id": 0x6031, "board_id": None, "model": "Mac15,8", "name": "J514c"},
    "j514m-boot-v1": {"chip_id": 0x6034, "board_id": None, "model": "Mac15,10", "name": "J514m"},
    "j516m-boot-v1": {"chip_id": 0x6034, "board_id": None, "model": "Mac15,11", "name": "J516m"},
    "j514s-boot-v1": {"chip_id": 0x6030, "board_id": 0x04, "model": "Mac15,6", "name": "J514s"},
    "j516s-boot-v1": {"chip_id": 0x6030, "board_id": 0x06, "model": "Mac15,7", "name": "J516s"},
    "j613-boot-v1": {"chip_id": 0x8122, "board_id": 0x30, "model": "Mac15,12", "name": "J613"},
    "j615-boot-v1": {"chip_id": 0x8122, "board_id": 0x32, "model": "Mac15,13", "name": "J615"},
    "j504-boot-v1": {"chip_id": 0x8122, "board_id": None, "model": "Mac15,3", "name": "J504"},
    "j704-boot-v1": {"chip_id": 0x8142, "board_id": 0x22, "model": "Mac17,2", "name": "J704"},
    "j714s-boot-v1": {"chip_id": 0x6050, "board_id": 0x08, "model": "Mac17,9", "name": "J714s"},
    "j716s-boot-v1": {"chip_id": 0x6050, "board_id": 0x0c, "model": "Mac17,8", "name": "J716s"},
    "j714c-boot-v1": {"chip_id": 0x6050, "board_id": 0x0a, "model": "Mac17,7", "name": "J714c"},
    "j716c-boot-v1": {"chip_id": 0x6050, "board_id": 0x0e, "model": "Mac17,6", "name": "J716c"},
    "k114s-boot-v1": {"chip_id": 0x6050, "board_id": 0x14, "model": "Mac17,13", "name": "K114s"},
    "k116s-boot-v1": {"chip_id": 0x6050, "board_id": 0x16, "model": "Mac17,12", "name": "K116s"},
    "k114c-boot-v1": {"chip_id": 0x6050, "board_id": 0x04, "model": "Mac17,11", "name": "K114c"},
    "k116c-boot-v1": {"chip_id": 0x6050, "board_id": None, "model": "Mac17,10", "name": "K116c"},
    "j713-boot-v1": {"chip_id": 0x8132, "board_id": 0x2c, "model": "Mac16,12", "name": "J713"},
    "j715-boot-v1": {"chip_id": 0x8132, "board_id": 0x2e, "model": "Mac16,13", "name": "J715"},
    "j604-boot-v1": {"chip_id": 0x8132, "board_id": 0x22, "model": "Mac16,1", "name": "J604"},
    "j773g-boot-v1": {"chip_id": 0x8132, "board_id": 0x2a, "model": "Mac16,10", "name": "J773g"},
    "j614s-boot-v1": {"chip_id": 0x6040, "board_id": 0x04, "model": "Mac16,8", "name": "J614s"},
    "j616s-boot-v1": {"chip_id": 0x6040, "board_id": 0x06, "model": "Mac16,7", "name": "J616s"},
    "j614c-boot-v1": {"chip_id": 0x6041, "board_id": 0x04, "model": "Mac16,6", "name": "J614c"},
    "j616c-boot-v1": {"chip_id": 0x6041, "board_id": 0x06, "model": "Mac16,5", "name": "J616c"},
}
PCIE_PASSTHROUGH_PROFILES = {
    "j516c-v1": (0x6031, "Mac15,9"),
    "j514c-v1": (0x6031, "Mac15,8"),
    "j514m-v1": (0x6034, "Mac15,10"),
    "j516m-v1": (0x6034, "Mac15,11"),
    "j514s-v1": (0x6030, "Mac15,6"),
    "j516s-v1": (0x6030, "Mac15,7"),
    "j314s-v1": (0x6000, "MacBookPro18,3"),
    "j316s-v1": (0x6000, "MacBookPro18,1"),
    "j314c-v1": (0x6001, "MacBookPro18,4"),
    "j316c-v1": (0x6001, "MacBookPro18,2"),
    "j713-v1": (0x8132, "Mac16,12"),
    "j715-v1": (0x8132, "Mac16,13"),
    "j604-v1": (0x8132, "Mac16,1"),
    "j773g-v1": (0x8132, "Mac16,10"),
    "j614s-v1": (0x6040, "Mac16,8"),
    "j616s-v1": (0x6040, "Mac16,7"),
    "j614c-v1": (0x6041, "Mac16,6"),
    "j616c-v1": (0x6041, "Mac16,5"),
}
T8142_AIR_TARGETS = ((0x8142, 0x24, "Mac17,3"), (0x8142, 0x26, "Mac17,4"))
AURA_HEAP_RESERVE = 128 * 1024 * 1024
PROXY_HEAP_SIZE = 128 * 1024 * 1024
N1_RESOURCES = ((0x1cb0000000, 0x200000), (0x488000000, 0x20000),
                (0x488028000, 0x4000), (0x48f010000, 0x1000),
                (0x39a000300, 4), (0xb80000000, 0x600000))
N1_RESOURCES_J804 = ((0x1cb0000000, 0x200000), (0x388000000, 0x20000),
                     (0x388028000, 0x4000), (0x38f010000, 0x1000),
                     (0x31a00000c, 4), (0xb80000000, 0x600000))
# Retained J813 PMGR ADT frequencies, independently decoded from hardware.
# ADT records are {kHz, mV}; index 0 is command state 2 (state 1 is a 300 MHz floor).
# Preserve the P17/P18 ordering: this firmware ladder is not monotonic.
J813_CPU_OPP_KHZ = (
    (972000, 1152000, 1584000, 1992000, 2352000, 2700000, 2964000, 3048000),
    (1308000, 1608000, 1932000, 2220000, 2508000, 2820000, 3072000,
     3300000, 3516000, 3720000, 3876000, 4020000, 4176000, 4248000,
     4272000, 4332000, 4428000, 4416000, 4464000),
)
# Retained J804 (T8152) PMGR ADT frequencies (matches src/hv/windows/hv_cppc.c).
J804_CPU_OPP_KHZ = (
    (972000, 1152000, 1584000, 1980000, 2304000, 2640000, 2940000),
    (1440000, 1728000, 2040000, 2340000, 2640000, 2940000, 3216000,
     3468000, 3696000, 3924000, 4092000, 4272000, 4416000, 4476000,
     4512000, 4536000, 4584000, 4644000, 4692000, 4788000),
)
ECPU_HANDOFF_STATE = 2
ECPU_LAST_STATE = ECPU_HANDOFF_STATE + len(J813_CPU_OPP_KHZ[0]) - 1


class WindowsLaunchRefused(RuntimeError):
    """The launcher or the resident's configure step refused before hv_init(): nothing on the
    machine changed and the proxy keeps running.  Resident failures (ProxyRemoteError) and
    link failures (UartError) are different and are not this."""


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value, label):
    require(isinstance(value, (str, int)) and not isinstance(value, bool), label + " must be an integer")
    try:
        return int(value, 0) if isinstance(value, str) else value
    except ValueError as error:
        raise ValueError(label + " must be an integer") from error


def validate_capabilities(value, framebuffer="native", guest_compatibility="none", n1="disabled",
                          reserved_memory=False, serial="disabled", mtp="disabled", cpufreq="disabled",
                          xfer=False, ecpu_boot_state=0, tso=False, t8152=False, ipi="poll",
                          gic_cpuif=None, caps2=None, nested_el2=False):
    """CAPS (P_HV_WINDOWS_CAPS) against the launch; a T8152 launch also needs CAPS2
    (P_HV_WINDOWS_CAPS2) with the T8152 carrier rules (bits 8-12)."""
    require(isinstance(value, int) and value >> 32 == CAPS_MAGIC >> 32,
            "resident is not an explicit Windows Aura personality")
    require((value >> 16) & 0xffff == CAPS_ABI, "unsupported Windows Aura capability ABI")
    require(value & REQUIRED_CAPS == REQUIRED_CAPS, "resident lacks required Windows capabilities")
    if framebuffer == "bgra-shadow":
        require(value & FRAMEBUFFER_SHADOW, "resident lacks the framebuffer conversion backend")
    if (framebuffer != "native" or guest_compatibility != "none" or serial in ("capture", "cdc")
            or mtp != "disabled" or tso):
        require(value & CONFIGURATION, "resident lacks explicit Windows configuration")
    if n1 not in ("disabled", "auto"):
        require(value & N1_HANDOFF, "resident lacks the N1 handoff producer")
    if n1 in ("j813-acquire-v1", "j815-acquire-v1"):
        require(value & N1_ACQUIRE, "resident lacks explicit whole-N1 acquisition")
    if reserved_memory:
        require(value & MEMORY_PREFLIGHT, "resident lacks read-only memory reservation preflight")
    if serial == "capture":
        require(value & SERIAL_CAPTURE, "resident lacks framed Windows serial capture")
    if serial == "cdc":
        require(value & SERIAL_CDC_ISOLATED, "resident lacks isolated Windows CDC serial mode")
    if mtp != "disabled":
        require(value & MTP_HANDOFF and value & MEMORY_PREFLIGHT,
                "resident lacks guarded Windows MTP handoff")
    if cpufreq != "disabled":
        require(value & CPUFREQ_OWNERSHIP and value & CONFIGURATION,
                "resident lacks exclusive Windows CPU frequency ownership")
    if xfer:
        require(value & XFER, "resident lacks the HvXfer bulk channel")
    if ecpu_boot_state:
        require(value & ECPU_BOOT_STATE and value & CONFIGURATION,
                "resident lacks the explicit E-cluster boot state")
    if tso:
        require(value & TSO and value & CONFIGURATION,
                "resident lacks explicit hardware TSO support")
    if gic_cpuif is None:
        gic_cpuif = "software" if t8152 else "carrier"
    if t8152:
        require(gic_cpuif == "software", "T8152: gic_cpuif carrier is refused (measurement (f): "
                "GIC_CPUIF_UNDEF); the software CPU interface is required")
    if t8152 or ipi != "poll":
        rules = caps2 if isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 else 0
        require(rules & T8152_POLICY, "resident lacks the T8152 stage-2 policy; "
                "never run a J804 guest on it")
        require(rules & T8152_LIVE_CPUS, "resident lacks the T8152 12-live-CPU refusal; "
                "never run a J804 guest on it")
        require(rules & T8152_WFE_PLACEMENT, "resident lacks the T8152 guest-WFE trap and code "
                "placement rule; never run a J804 guest on it")
        require(rules & T8152_ACTLR_ARCH, "resident lacks the T8152 architectural ACTLR_EL12 "
                "rule; never run a J804 guest on it")
        require(rules & T8152_GIC_TRAPALL, "resident lacks the T8152 trapped software GIC CPU "
                "interface; never run a J804 guest on it")
        require(value & CONFIGURATION, "resident lacks explicit Windows configuration")
    if nested_el2 or gic_cpuif != "carrier":
        rules = caps2 if isinstance(caps2, int) and caps2 >> 32 == CAPS2_MAGIC >> 32 else 0
        require(value & CONFIGURATION, "resident lacks explicit Windows configuration")
        require(rules & T8152_GIC_TRAPALL, "resident lacks the trapped software GIC CPU interface")
        if nested_el2:
            require(rules & CAPS2_NESTED_EL2, "resident lacks FEAT_NV2 nested virtualization support")
    return value & 0xffff


@dataclass(frozen=True)
class LaunchPlan:
    profile_path: Path
    profile: dict
    profile_bytes: bytes
    profile_sha256: str
    image: bytes
    images: tuple
    entry_offset: int
    chip_id: int
    model: str
    framebuffer: str
    guest_compatibility: str
    usb: str
    n1: str
    reserved_memory: tuple
    boot_args: str
    serial: str = "disabled"
    mtp: str = "disabled"
    cpufreq: str = "disabled"
    xfer: object = None
    ecpu_boot_state: int = 0  # 0: keep the firmware handoff state (key absent)
    unified_display: str = "disabled"  # key absent: Mu keeps the legacy GPU and display pair
    tso: bool = False
    pcie: str = "disabled"
    guest_ram: tuple = None
    ipi: str = "poll"
    on_reset: str = "stay"
    on_poweroff: str = "stay"
    gic_cpuif: str = "carrier"
    wfi: str = "poll"
    nested_el2: bool = False
    winsleep: bool = False
    winhib: bool = False


XFER_FIELDS = {"doorbell", "window_bytes", "serve_dir", "inbox", "compress"}
XFER_DEFAULT_WINDOW = 1 << 20
# Mirrors of HV_XFER_REGS_SIZE/PAGE_SIZE and HV_XFER_MAX_WINDOW (src/hv/windows/hv_xfer.[ch]);
# kept here so profile validation never imports the aura.hv package.
XFER_PAGE = 0x4000
XFER_MAX_WINDOW = 64 << 20
XFER_IPA_LIMIT = 1 << 44  # hv_pt_init(): vaddr_bits = min(44, PARange)
# Guest-physical windows the Windows C personality hooks with no ADT node
# (vGIC distributor/redistributor/ITS, 36- and 42-bit layouts, hv_vgic.c).
# hv_map_xfer() also refuses any IPA with a stage-2 entry; this fails earlier.
WINDOWS_SYNTHETIC_MMIO = (
    ("vgic-36bit", 0xF00000000, 0xF30000000),
    ("vgic-42bit", 0x5000000000, 0x5300000000),
)


def doorbell_conflicts(base, size=XFER_PAGE, *, dram=None, devices=(), hooks=(),
                       synthetic=WINDOWS_SYNTHETIC_MMIO, ipa_limit=XFER_IPA_LIMIT):
    """Every reason `base` cannot host the HvXfer doorbell (empty = usable).

    ``dram`` is (start, stop); ``devices`` and ``hooks`` are (name, start, stop)
    triples: ADT register ranges, and host tracer zones other than the /arm-io
    HW passthrough the doorbell is meant to sit inside.
    """
    reasons = []
    stop = base + size
    if base <= 0 or base % XFER_PAGE:
        reasons.append(f"doorbell {base:#x} is not a nonzero 16 KiB-aligned address")
    if stop > ipa_limit:
        reasons.append(f"doorbell {base:#x} is beyond the {ipa_limit:#x} IPA limit")
    if dram is not None and base < dram[1] and dram[0] < stop:
        reasons.append(f"doorbell {base:#x} is inside DRAM {dram[0]:#x}..{dram[1]:#x}")
    for kind, ranges in (("ADT device", devices), ("hook", hooks), ("synthetic MMIO", synthetic)):
        for name, lo, hi in ranges:
            if base < hi and lo < stop:
                reasons.append(f"doorbell {base:#x} overlaps {kind} {name} {lo:#x}..{hi:#x}")
    return reasons


def _xfer_directory(value, label):
    require(isinstance(value, str) and os.path.isabs(value), f"xfer {label} must be an absolute path")
    path = Path(value)
    require(not path.is_symlink() and path.is_dir(), f"xfer {label} must be an existing, non-symlink directory")
    return os.path.realpath(path)


def plan_xfer(value):
    """Validate the optional "xfer" profile object; None means disabled.

    {"doorbell": "0x..." | "auto", "window_bytes": 1048576, "serve_dir": "/abs",
     "inbox": "/abs" (optional; PUT disabled without it), "compress": true}
    Hardware-dependent checks (DRAM, ADT devices, live hooks) run again at
    attach time; these are the ones that can be decided from the file alone.
    """
    if value is None:
        return None
    require(isinstance(value, dict) and set(value) <= XFER_FIELDS and {"doorbell", "serve_dir"} <= set(value),
            "xfer must bind doorbell and serve_dir (optional: window_bytes, inbox, compress)")
    doorbell = value["doorbell"]
    if doorbell != "auto":
        doorbell = number(doorbell, "xfer doorbell")
        problems = doorbell_conflicts(doorbell)
        require(not problems, "; ".join(problems))
    window = number(value.get("window_bytes", XFER_DEFAULT_WINDOW), "xfer window_bytes")
    require(0 < window <= XFER_MAX_WINDOW and window % XFER_PAGE == 0,
            "xfer window_bytes must be a nonzero 16 KiB multiple up to 64 MiB")
    serve_dir = _xfer_directory(value["serve_dir"], "serve_dir")
    inbox = value.get("inbox")
    if inbox is not None:
        inbox = _xfer_directory(inbox, "inbox")
        require(os.path.commonpath([serve_dir, inbox]) not in (serve_dir, inbox),
                "xfer inbox must be separate from serve_dir (neither inside the other)")
    compress = value.get("compress", True)
    require(isinstance(compress, bool), "xfer compress must be a boolean")
    return {"doorbell": doorbell, "window_bytes": window, "serve_dir": serve_dir, "inbox": inbox,
            "compress": compress}


def xfer_plan_summary(xfer):
    if xfer is None:
        return {"enabled": False}
    doorbell = xfer["doorbell"]
    return {"enabled": True, "doorbell": doorbell if doorbell == "auto" else hex(doorbell),
            "window_bytes": xfer["window_bytes"], "serve_dir": xfer["serve_dir"],
            "inbox": xfer["inbox"], "put_enabled": xfer["inbox"] is not None,
            "compress": xfer["compress"]}


def attach_windows_xfer(hv, xfer, log_dir):
    """Attach HvXfer before guest entry; returns the receipt for launch.json."""
    from .hv.xfer import XferHostDevice
    engine = XferHostDevice(xfer["serve_dir"], xfer["inbox"],
                            log_path=Path(log_dir) / "xfer-commands.jsonl")
    try:
        info = hv.attach_xfer(xfer["doorbell"], xfer["window_bytes"], engine,
                              compress=xfer["compress"])
    except BaseException:
        engine.close()
        raise
    receipt = xfer_plan_summary(xfer)
    receipt.update(doorbell=hex(info["doorbell"]), aura_window=hex(info["window"]),
                   aura_window_bytes=info["window_bytes"], log=str(engine.log_path),
                   guest_attach={"DoorbellBase": hex(info["doorbell"]),
                                 "note": "IOCTL_APPLE_HVXFER_ATTACH; guest-owned window "
                                         "(SET_WINDOW) is the driver default"})
    print(f"HvXfer: serving {xfer['serve_dir']} (GET), "
          f"inbox {xfer['inbox'] or 'disabled (PUT refused)'}; log {engine.log_path}", flush=True)
    return receipt


def plan_profile(filename):
    filename = Path(filename).resolve()
    with filename.open("rb") as stream:
        raw = stream.read(65537)
    require(len(raw) <= 65536, "profile is too large")
    profile = json.loads(raw)
    require(isinstance(profile, dict), "profile must be an object")
    require(profile.get("schema") == "aura.windows.boot.v1", "unsupported Windows boot profile")
    require(set(profile) <= {"schema", "name", "target", "mu", "append", "framebuffer", "boot_args",
                             "guest_compatibility", "usb", "n1", "reserved_memory", "serial", "mtp", "cpufreq",
                             "xfer", "ecpu_boot_state", "unified_display", "tso", "pcie",
                             "guest_ram", "ipi", "on_reset", "on_poweroff", "gic_cpuif", "wfi", "nested_el2"},
            "unknown Windows profile field")
    require(isinstance(profile.get("name"), str) and 0 < len(profile["name"]) <= 80, "profile name is required")
    target = profile.get("target")
    require(isinstance(target, dict) and set(target) == {"chip_id", "model"}, "target must bind chip_id and model")
    chip = number(target["chip_id"], "chip_id")
    require(0 < chip <= 0xffff, "chip_id is out of range")
    model = target["model"]
    require(isinstance(model, str) and re.fullmatch(r"(?:Mac\d+,\d+|(?:MacBookAir|MacBookPro|Macmini|iMac|MacPro)\d+,\d+)", model),
            "target model must be an exact Apple model identifier")
    mu = profile.get("mu")
    require(isinstance(mu, dict) and set(mu) == {"path", "sha256", "entry_offset"}, "mu must bind path, sha256 and entry_offset")
    append = profile.get("append", [])
    require(isinstance(append, list) and len(append) <= 8, "append must be a bounded image list")
    images, parts = [], []
    size = 0
    for index, item in enumerate([mu, *append]):
        require(isinstance(item, dict), "image record must be an object")
        if index == 0:
            require(set(item) == {"path", "sha256", "entry_offset"}, "invalid Mu image record fields")
            offset = 0
        else:
            require({"path", "sha256"} <= set(item) <= {"path", "sha256", "offset"},
                    "invalid appended image record fields")
            offset = number(item.get("offset", size), "append offset")
        require(size <= offset < MAX_IMAGE, "append offset overlaps a preceding image or exceeds size limit")
        require(isinstance(item["path"], str) and item["path"], "image path is required")
        require(isinstance(item["sha256"], str) and re.fullmatch(r"[0-9a-f]{64}", item["sha256"]),
                "image SHA-256 must be 64 lowercase hex characters")
        path = (filename.parent / item["path"]).resolve()
        require(path.is_file(), "image does not exist: " + str(path))
        require(0 < path.stat().st_size <= MAX_IMAGE - offset, "image set exceeds size limit")
        with path.open("rb") as stream:
            content = stream.read(MAX_IMAGE - offset + 1)
        require(0 < len(content) <= MAX_IMAGE - offset, "image changed size or exceeds limit")
        digest = hashlib.sha256(content).hexdigest()
        require(digest == item["sha256"], "image SHA-256 mismatch: " + str(path))
        size = offset + len(content)
        parts.append((offset, content))
        images.append({"path": str(path), "size": len(content), "sha256": digest, "offset": offset})
    entry = number(mu["entry_offset"], "entry_offset")
    require(0 <= entry < len(parts[0][1]) and entry % 4 == 0, "entry point is outside/aligned incorrectly for Mu")
    framebuffer = profile.get("framebuffer", "native")
    require(framebuffer in ("native", "bgra-shadow"), "unsupported framebuffer policy")
    compatibility = profile.get("guest_compatibility", "none")
    if compatibility == "absent-pmuv3-undef":
        compatibility = "t8142-experimental" if chip in (0x8142, 0x6050, 0x6051) else (
            T8152_PMU_UNDEF if chip == T8152_CHIP else compatibility)
    require(compatibility in GUEST_COMPATIBILITY, "unsupported guest compatibility policy")
    require(compatibility != "t8142-experimental" or chip in (0x8142, 0x6050, 0x6051),
            "t8142-experimental compatibility requires chip 0x8142, 0x6050, or 0x6051")
    require(compatibility != T8152_PMU_UNDEF or chip == T8152_CHIP,
            "t8152-pmu-undef compatibility requires chip 0x8152")
    usb = profile.get("usb", "disabled")
    if usb == "passthrough-adt":
        usb = next((name for name, target in USB_ADT_PROFILES.items()
                    if target == (chip, model)), "passthrough-adt")
    if usb == "passthrough-adt":
        pass
    elif isinstance(usb, str) and usb in USB_ADT_PROFILES:
        want_chip, want_model = USB_ADT_PROFILES[usb]
        require(chip == want_chip and model == want_model,
                f"{usb} USB-C/USB4 handoff requires chip {want_chip:#x} and model {want_model}")
    else:
        require(usb in ("disabled", "off"), "USB passthrough (D4) is a run_guest.py option "
                "(--windows-usb on T8152); a profile takes usb disabled, off, passthrough-adt, "
                + ", ".join(USB_ADT_PROFILES))
        usb = "disabled"
    serial = profile.get("serial", "disabled")
    require(serial in ("disabled", "capture", "cdc"), "unsupported serial capture policy")
    n1 = profile.get("n1", "disabled")
    require(n1 in ("disabled", "auto", "j813-v1", "j813-acquire-v1",
                   "j815-v1", "j815-acquire-v1", "j804-v1"),
            "unsupported N1 handoff profile")
    if n1 in ("j813-v1", "j813-acquire-v1"):
        require(chip == 0x8142 and model == "Mac17,3",
                "J813 N1 handoff requires chip 0x8142 and model Mac17,3")
    elif n1 in ("j815-v1", "j815-acquire-v1"):
        require(chip == 0x8142 and model == "Mac17,4",
                "J815 N1 handoff requires chip 0x8142 and model Mac17,4")
    elif n1 == "j804-v1":
        require(chip == 0x8152 and model == "Mac18,1",
                "J804 N1 handoff requires chip 0x8152 and model Mac18,1")
    mtp = profile.get("mtp", "disabled")
    if mtp == "rtkit-handoff":
        mtp = next((k for k, v in MTP_PROFILES.items()
                    if v["chip_id"] == chip and v["model"] == model), "rtkit-handoff")
    require(mtp in ("disabled", "rtkit-handoff") or mtp in MTP_PROFILES,
            "unsupported MTP handoff profile")
    if mtp in MTP_PROFILES:
        expected = MTP_PROFILES[mtp]
        require(chip == expected["chip_id"] and model == expected["model"],
                f"{mtp} MTP handoff requires chip {expected['chip_id']:#x} and model {expected['model']}")
    cpufreq = profile.get("cpufreq", "disabled")
    if cpufreq == "boot-dvfs":
        cpufreq = next((name for name, cfg in CPUFREQ_BOOT_PROFILES.items()
                        if (cfg["chip_id"], cfg["model"]) == (chip, model)), "boot-dvfs")
    require(cpufreq in ("disabled", "boot-dvfs", "j813-manual-v1", "j815-manual-v1",
                        "j704-manual-v1", "j804-manual-v1", *CPUFREQ_BOOT_PROFILES),
            "unsupported CPU frequency policy")
    require(cpufreq != "j813-manual-v1" or (chip == 0x8142 and model == "Mac17,3"),
            "j813-manual-v1 CPU frequency handoff requires chip 0x8142 and model Mac17,3")
    require(cpufreq != "j815-manual-v1" or (chip == 0x8142 and model == "Mac17,4"),
            "j815-manual-v1 CPU frequency handoff requires chip 0x8142 and model Mac17,4")
    require(cpufreq != "j704-manual-v1" or (chip == 0x8142 and model == "Mac17,2"),
            "j704-manual-v1 CPU frequency handoff requires chip 0x8142 and model Mac17,2")
    require(cpufreq != "j804-manual-v1" or (chip == 0x8152 and model == "Mac18,1"),
            "j804-manual-v1 CPU frequency handoff requires chip 0x8152 and model Mac18,1")
    if cpufreq in CPUFREQ_BOOT_PROFILES:
        expected = CPUFREQ_BOOT_PROFILES[cpufreq]
        require(chip == expected["chip_id"] and model == expected["model"],
                f"{cpufreq} CPU frequency boot policy requires chip {expected['chip_id']:#x} and model {expected['model']}")
    ecpu_boot_state = 0
    if "ecpu_boot_state" in profile:
        ecpu_boot_state = profile["ecpu_boot_state"]
        require(type(ecpu_boot_state) is int and
                ECPU_HANDOFF_STATE <= ecpu_boot_state <= ECPU_LAST_STATE,
                f"ecpu_boot_state must be an integer E command state "
                f"{ECPU_HANDOFF_STATE}..{ECPU_LAST_STATE}")
        require(chip == 0x8142 and model in ("Mac17,3", "Mac17,4"),
                "ecpu_boot_state requires chip 0x8142 and model Mac17,3 or Mac17,4")
        # Either cpufreq policy may accompany it. Mu 45087b59 double-frees the CPUF
        # SSDT when the j813-manual-v1 marker is absent (boot 145), so keep the marker;
        # AppleCpuFreq 0.2.0.3 then fails D0 on a raised E state after reads alone.
    unified_display = "disabled"
    if "unified_display" in profile:
        # Explicit profile name for on, none for off: absent is the only way to keep the legacy pair.
        sel = profile["unified_display"]
        if sel == "direct-dcp-gpu":
            sel = next((k for k, v in UNIFIED_DISPLAY_PROFILES.items()
                        if v["chip_id"] == chip and v["model"] == model), "direct-dcp-gpu")
        require(type(sel) is str and (sel == "direct-dcp-gpu" or sel in UNIFIED_DISPLAY_PROFILES),
                "unsupported unified display selection")
        if sel in UNIFIED_DISPLAY_PROFILES:
            expected = UNIFIED_DISPLAY_PROFILES[sel]
            require(chip == expected["chip_id"] and model == expected["model"],
                    f"{sel} unified display requires chip {expected['chip_id']:#x} and model {expected['model']}")
        unified_display = sel
    declarations = profile.get("reserved_memory", [])
    require(isinstance(declarations, list) and len(declarations) <= 16,
            "reserved_memory must be a list of at most 16 ranges")
    reserved, names = [], set()
    for item in declarations:
        require(isinstance(item, dict) and (set(item) == {"name", "base", "size"} or
                set(item) == {"name", "from_ram_top", "size"}), "invalid reserved memory range fields")
        name = item["name"]
        require(isinstance(name, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", name)
                and name not in names, "reserved memory names must be unique identifiers")
        names.add(name)
        origin = "base" if "base" in item else "from_ram_top"
        start, size = number(item[origin], origin), number(item["size"], "reserved memory size")
        require(0 <= start < 1 << 64 and 0 < size < 1 << 64 and start % 4096 == 0 and size % 4096 == 0,
                "reserved memory ranges must be positive, 4-KiB aligned and fit u64")
        require((origin != "base" or start + size <= 1 << 64) and
                (origin != "from_ram_top" or start >= size), "reserved memory range wraps its address space")
        reserved.append({"name": name, origin: start, "size": size})
    if mtp != "disabled":
        # This reservation is owned by the device ABI, not an optional hint.
        require("aura-mtp-handoff" not in names, "aura-mtp-handoff is an automatic reservation")
        reserved.append({"name": "aura-mtp-handoff", "base": mtp_reserved_base(mtp, chip),
                         "size": mtp_reserved_size(mtp, chip)})
    tso = profile.get("tso", False)
    require(isinstance(tso, bool), "tso must be a boolean")
    pcie = profile.get("pcie", "disabled")
    if pcie == "passthrough-handoff":
        pcie = next((name for name, target in PCIE_PASSTHROUGH_PROFILES.items()
                     if target == (chip, model)), "passthrough-handoff")
    require(pcie in ("disabled", "passthrough-handoff") or pcie in PCIE_PASSTHROUGH_PROFILES,
            "unsupported PCIe handoff profile")
    if pcie in PCIE_PASSTHROUGH_PROFILES:
        want_chip, want_model = PCIE_PASSTHROUGH_PROFILES[pcie]
        require(chip == want_chip and model == want_model,
                f"{pcie} PCIe handoff requires chip {want_chip:#x} and model {want_model}")
    guest_ram, ipi, on_reset, gic_cpuif = t8152_profile_fields(
        profile, chip, framebuffer, compatibility, n1, mtp, declarations)
    on_poweroff = profile.get("on_poweroff", "stay")
    require(on_poweroff in ("stay", "reboot"), "on_poweroff must be stay or reboot")
    wfi = t8152_wfi_field(profile, chip)
    nested_el2 = profile.get("nested_el2", False)
    require(isinstance(nested_el2, bool), "nested_el2 must be a boolean")
    require(not nested_el2 or chip in NV2_CHIPS,
            "nested_el2 requires a supported Apple Silicon FEAT_NV2 chip")
    if nested_el2:
        gic_cpuif = "software"
    boot_args = profile.get("boot_args", "")
    require(isinstance(boot_args, str) and len(boot_args.encode("ascii")) <= 255 and "\0" not in boot_args,
            "boot_args must be at most 255 ASCII bytes without NUL")
    xfer = plan_xfer(profile.get("xfer"))
    # Hash every source file before introducing any padding. Offsets and the
    # final digest bind the zero-filled layout separately from source hashes.
    composed, cursor = [], 0
    for offset, content in parts:
        if offset != cursor:
            composed.append(bytes(offset - cursor))
        composed.append(content)
        cursor = offset + len(content)
    return LaunchPlan(filename, profile, raw, hashlib.sha256(raw).hexdigest(), b"".join(composed),
                      tuple(images), entry, chip, model, framebuffer, compatibility, usb, n1,
                      tuple(reserved), boot_args, serial, mtp, cpufreq, xfer,
                      ecpu_boot_state=ecpu_boot_state, unified_display=unified_display, tso=tso,
                      pcie=pcie, guest_ram=guest_ram, ipi=ipi, on_reset=on_reset,
                      on_poweroff=on_poweroff, gic_cpuif=gic_cpuif, wfi=wfi, nested_el2=nested_el2)


T8152_CHIP = 0x8152
NV2_CHIPS = (
    0x8103, 0x8112, 0x8122, 0x8132, 0x8140, 0x8142, 0x8152,
    0x6000, 0x6001, 0x6002,
    0x6020, 0x6021, 0x6022,
    0x6030, 0x6031, 0x6032, 0x6034,
    0x6040, 0x6041,
    0x6050, 0x6051,
)
N1_AUTO_PROFILES = {
    (0x8142, "Mac17,3"): "j813-v1",
    (0x8142, "Mac17,4"): "j815-v1",
    (0x8152, "Mac18,1"): "j804-v1",
}


def _adt_has_centauri(adt):
    """True when the ADT exposes a Centauri N1 radio (centauri-alpha or centauri-control)."""
    if "/arm-io" not in adt:
        return False

    def walk(node):
        for child in node:
            if child.name in ("centauri-alpha", "centauri-control"):
                return True
            if walk(child):
                return True
        return False

    return walk(adt["/arm-io"])


def resolve_generic_plan(plan, adt):
    """Resolve generic profile tokens dynamically from the live target ADT."""
    updates = {}
    if getattr(plan, "mtp", "disabled") == "rtkit-handoff" and "/arm-io/mtp" not in adt:
        updates["mtp"] = "disabled"
        updates["reserved_memory"] = tuple(
            r for r in plan.reserved_memory if r.get("name") != "aura-mtp-handoff"
        )
    if getattr(plan, "n1", "disabled") == "auto":
        n1_profile = N1_AUTO_PROFILES.get((plan.chip_id, plan.model))
        updates["n1"] = n1_profile if (n1_profile and _adt_has_centauri(adt)) else "disabled"
    if getattr(plan, "pcie", "disabled") == "passthrough-handoff":
        updates["pcie"] = "disabled"
    if not updates:
        return plan
    if isinstance(plan, LaunchPlan):
        return replace(plan, **updates)
    merged = SimpleNamespace(**vars(plan))
    for key, value in updates.items():
        setattr(merged, key, value)
    return merged
T8152_GUEST_ALIGN = 0x10000
T8152_MIN_GUEST = 256 << 20
T8152_ENTRY_OFFSET = 16 << 20  # ADT and TrustCache copies sit below the image (HV.load_raw)
# ADT nodes the Windows guest never sees on T8152 (on top of the stage-2 denylist):
# the QSPI NOR with the NVRAM partition, the speaker amps and their i2c buses, audio,
# the AOP and ADMAC.  Matched against /arm-io children: prefix, or "audio" anywhere.
T8152_HIDE_PREFIXES = ("qspi", "aop", "admac", "i2c")


def t8152_profile_fields(profile, chip, framebuffer, compatibility, n1, mtp, reserved):
    """T8152 (J804) profile rules. Returns (guest_ram, ipi, on_reset, gic_cpuif).

    ipi "fast" is an opt-in for after Phase 3 measurement (c). gic_cpuif is "software" on
    T8152 (the default there; "carrier" is refused since measurement (f) found the hardware
    CPU interface path UNDEF) and "carrier" everywhere else."""
    ipi = profile.get("ipi", "poll")
    require(ipi in ("poll", "fast"), "ipi must be poll or fast")
    gic_cpuif = profile.get("gic_cpuif", "software" if chip == T8152_CHIP else "carrier")
    require(gic_cpuif in ("carrier", "software"), "gic_cpuif must be carrier or software")
    on_reset = profile.get("on_reset", "stay")
    require(on_reset in ("stay", "reboot"), "on_reset must be stay or reboot")
    if chip != T8152_CHIP:
        require("guest_ram" not in profile and ipi == "poll",
                "guest_ram and ipi are T8152 profile fields")
        require(gic_cpuif == "carrier" or chip in NV2_CHIPS,
                "gic_cpuif software is only supported on T8152 and FEAT_NV2 chips")
        return None, ipi, on_reset, gic_cpuif
    ram = profile.get("guest_ram")
    require(isinstance(ram, dict) and set(ram) == {"base", "top"},
            "T8152 profiles must bind guest_ram {base, top}")
    base, top = number(ram["base"], "guest_ram base"), number(ram["top"], "guest_ram top")
    validate_t8152_window(base, top)
    require(gic_cpuif == "software", "T8152 requires gic_cpuif software (measurement (f): "
            "GIC_CPUIF_UNDEF in the hardware CPU interface configuration)")
    require(framebuffer == "bgra-shadow", "T8152 requires framebuffer bgra-shadow")
    require(compatibility in ("none", T8152_PMU_UNDEF),
            "T8152 takes guest_compatibility none or t8152-pmu-undef")
    require(n1 in ("disabled", "auto", "j804-v1") and mtp in ("disabled", "rtkit-handoff", "j804-v1"),
            "T8152 only supports disabled or j804-v1 for N1 and MTP handoff")
    require(not reserved, "T8152 profiles take no reserved_memory; guest_ram is the whole guest")
    return (base, top), ipi, on_reset, gic_cpuif


def t8152_wfi_field(profile, chip):
    """T8152 carrier idle: "poll" only (no WFI at EL2). Phase 3 measurement (a) found
    WFI_WIPES on T8152, so "wfi" is refused here and by the resident."""
    wfi = profile.get("wfi", "poll")
    require(wfi in ("poll", "wfi"), "wfi must be poll or wfi")
    require(chip == T8152_CHIP or wfi == "poll", "wfi is a T8152 profile field")
    require(wfi == "poll", "wfi: WFI does not preserve state on T8152 (WFI_WIPES); use poll")
    return wfi


def validate_t8152_window(base, top):
    require(0 <= base < top <= 1 << 64, "guest_ram must be a non-empty range")
    require(base % T8152_GUEST_ALIGN == 0, "guest_ram base must be 64 KiB aligned")
    require((top - base) % 0x4000 == 0, "guest_ram size must be a multiple of 16 KiB")
    require(top - base >= T8152_MIN_GUEST, "guest_ram must be at least 256 MiB")


def _pairs(node):
    """{name: (base, size)} of a /chosen map node's <u64 base, u64 size> properties."""
    out = {}
    for key, value in node._properties.items():
        if key == "name":
            continue
        if isinstance(value, (bytes, bytearray)) and len(value) == 16:
            value = struct.unpack("<QQ", value)
        if isinstance(value, (tuple, list)) and len(value) == 2 and all(isinstance(v, int) for v in value):
            out[key] = (value[0], value[1])
    return out


def t8152_window_conflicts(base, top, phys_base, mem_size, carveouts, memory_map, occupied=()):
    """Host-side mirror of the resident's hv_t8152_set_guest_ram() checks.

    carveouts and memory_map map names to (base, size); occupied is a list of
    (name, base, size) spans the host knows about (aura and its heaps, the live
    ADT, the scanout). Returns the list of conflicts; empty means acceptable.
    The resident re-checks all of it, plus CTXR_A-D and CTRR_C/D, which only it
    can read.
    """
    validate_t8152_window(base, top)
    problems = []
    if not (phys_base <= base and top <= phys_base + mem_size):
        problems.append(f"[{base:#x}, {top:#x}) is not inside boot_args RAM "
                        f"[{phys_base:#x}, {phys_base + mem_size:#x})")
    for name, (start, size) in sorted(carveouts.items()):
        if not size or (start == phys_base and size == mem_size):
            continue  # the usable-RAM carve-out itself (region-id-24 on J804)
        if start < top and base < start + size:
            problems.append(f"overlaps carve-out {name} [{start:#x}, {start + size:#x})")
    for name, (start, size) in sorted(memory_map.items()):
        if size and start < top and base < start + size:
            why = (" (the GPU pool of a --windows-gpu probe session earlier this boot: the GPU "
                   "firmware may still reach it; reboot the M6)") if name == GPU_POOL_SLOT else ""
            problems.append(f"overlaps memory-map {name} [{start:#x}, {start + size:#x}){why}")
    for name, start, size in occupied:
        if size and start < top and base < start + size:
            problems.append(f"overlaps {name} [{start:#x}, {start + size:#x})")
    return problems


def t8152_check_window(adt, args, base, top, occupied=()):
    """Raise unless [base, top) is a usable T8152 guest RAM window for this ADT."""
    problems = t8152_window_conflicts(
        base, top, args.phys_base, args.mem_size,
        _pairs(adt["/chosen/carveout-memory-map"]), _pairs(adt["/chosen/memory-map"]), occupied)
    require(not problems, "guest_ram refused: " + "; ".join(problems))


def t8152_hidden_nodes(adt):
    """/arm-io children hidden from a T8152 guest, plus every NVRAM store node."""
    paths = []
    for node in adt["/arm-io"]:
        name = node.name
        if name.startswith(T8152_HIDE_PREFIXES) or "audio" in name:
            paths.append("/arm-io/" + name)

    def walk(node, path):
        for child in node:
            here = path + "/" + child.name
            compatible = getattr(child, "compatible", None) or []
            if isinstance(compatible, str):
                compatible = [compatible]
            if "nvram,nor" in compatible and not any(here.startswith(p + "/") or here == p
                                                      for p in paths):
                paths.append(here)
            walk(child, here)
    walk(adt, "")
    return paths


def windows_system_reset(proxy):
    """Guest asked for SYSTEM_RESET (exit status 2): shut NVMe down, then reset by WD1.

    nvme_shutdown is a no-op when aura owns no NVMe session; a failure raises and the
    machine is not reset (hold power to exit; nothing was written in M2/M3). The reboot runs
    the resident's flush_and_reboot(), which also shuts down an ANS the guest drove itself
    (J514s) and parks instead of resetting if that is not confirmed."""
    proxy.nvme_shutdown()
    proxy.reboot()



def _aligned(value, alignment):
    return (value + alignment - 1) & -alignment


from .windows_vdevs import *  # noqa: F401,F403


def predict_windows_layout(args, adt, heap_top, image_length):
    memory = adt["/chosen/memory-map"]
    _, sepfw_size = memory.SEPFW
    _, trust_size = memory.TrustCache
    preoslog_size = getattr(memory, "preoslog", (0, 0))[1]
    adt_base = heap_top + (16 << 20)
    trust_base = adt_base + _aligned(args.devtree_size, 0x4000)
    guest_base = _aligned(trust_base + _aligned(trust_size, 0x4000), 0x10000)
    bootargs_offset = _aligned(image_length, 0x4000) + _aligned(sepfw_size, 0x4000) + preoslog_size
    nvstore_offset = _aligned(bootargs_offset + 0x4000, 0x10000)
    return {"heap_top": heap_top, "adt_base": adt_base, "trust_base": trust_base,
            "guest_base": guest_base, "bootargs": guest_base + bootargs_offset,
            "image_end": guest_base + nvstore_offset + 0x80000}


def validate_reserved_layout(guard, layout):
    require(layout == guard["layout"], "Windows memory layout changed after reservation preflight")
    for reservation in guard["reservations"]:
        start, end = reservation["base"], reservation["base"] + reservation["size"]
        if reservation.get("below_guest"):
            # Only the MTP carveout, placed between the resident's C heap and proxy heap.
            require(guard.get("aura_limit", guard["proxy_base"]) <= start < end <= guard["proxy_base"],
                    "reserved range is not between the resident's heaps: " + reservation["name"])
        else:
            require(layout["heap_top"] <= start < end <= guard["ram_end"],
                    "reserved range is outside guest RAM: " + reservation["name"])
        for occupied in [*guard["occupied"],
                         {"name": "raw image and relocated metadata", "base": layout["heap_top"],
                          "size": layout["image_end"] - layout["heap_top"]}]:
            other_start, other_end = occupied["base"], occupied["base"] + occupied["size"]
            require(end <= other_start or other_end <= start,
                    "reserved range " + reservation["name"] + " overlaps " + occupied["name"])


def memory_reservation_preflight(plan, args, adt, high_water, resident_base,
                                 bootargs_address, bootargs_size, adt_address):
    ram_end = args.phys_base + args.mem_size
    require(not os.environ.get("AURAHEAP"), "reserved memory profiles cannot use AURAHEAP overrides")
    require(args.mem_size > 0 and ram_end <= 1 << 64 and
            args.phys_base <= resident_base <= high_water < ram_end,
            "resident or heap high-water mark is outside reported RAM")
    heap_base = _aligned(high_water, 64)
    proxy_base = heap_base + AURA_HEAP_RESERVE
    aura_limit = proxy_base
    # The MTP staging carveout is a fixed physical address (resident mtp_handoff.c, Mu MTP.asl
    # and its PEI reservation). A resident chainloaded high by a Stage 1 has its C heap
    # reserve below it but the proxy heap across it (J813: high water 0x100134b4000, heap_top
    # 0x100234b4000, MTP at 0x10020000000). Then keep the C heap's limit below the carveout and
    # start the proxy heap after it: the carveout lies between the resident's heaps, outside
    # guest RAM, and nothing but the MTP IOP and its guest window uses it.
    mtp_gap = None
    mtp = getattr(plan, "mtp", "disabled")
    if mtp != "disabled":
        plan_chip = getattr(plan, "chip_id", None)
        mtp_base = mtp_reserved_base(mtp, plan_chip)
        mtp_end = mtp_base + mtp_reserved_size(mtp, plan_chip)
        if aura_limit <= mtp_base < proxy_base + PROXY_HEAP_SIZE:
            mtp_gap = (mtp_base, mtp_end)
            proxy_base = _aligned(mtp_end, 0x10000)
    heap_top = proxy_base + PROXY_HEAP_SIZE
    layout = predict_windows_layout(args, adt, heap_top, len(plan.image))
    require(layout["image_end"] <= ram_end, "planned Windows image does not fit RAM")
    reservations = []
    for declaration in plan.reserved_memory:
        base = declaration.get("base", ram_end - declaration.get("from_ram_top", 0))
        reservations.append({"name": declaration["name"], "base": base, "size": declaration["size"]})
    for previous, current in zip(sorted(reservations, key=lambda r: r["base"]),
                                 sorted(reservations, key=lambda r: r["base"])[1:]):
        require(previous["base"] + previous["size"] <= current["base"],
                "reserved memory ranges overlap each other")
    if mtp_gap is not None:
        for reservation in reservations:
            if reservation["name"] == "aura-mtp-handoff":
                reservation["below_guest"] = True
    occupied = [{"name": "Aura resident and C heap", "base": resident_base,
                 "size": aura_limit - resident_base},
                {"name": "proxy heap", "base": proxy_base, "size": PROXY_HEAP_SIZE},
                {"name": "source boot arguments", "base": bootargs_address, "size": bootargs_size},
                {"name": "source ADT", "base": adt_address, "size": args.devtree_size}]
    memory = adt["/chosen/memory-map"]
    for name in ("SEPFW", "TrustCache", "preoslog"):
        base, size = getattr(memory, name, (0, 0))
        if size:
            occupied.append({"name": "source " + name, "base": base, "size": size})
    if args.video.base and args.video.stride and args.video.height:
        occupied.append({"name": "framebuffer", "base": args.video.base,
                         "size": args.video.stride * args.video.height})
    for region in occupied:
        require(0 <= region["base"] < 1 << 64 and region["size"] > 0 and
                region["base"] + region["size"] <= 1 << 64, "invalid occupied memory span")
    guard = {"ram_end": ram_end, "heap_base": heap_base, "proxy_base": proxy_base,
             "aura_limit": aura_limit, "reservations": reservations, "occupied": occupied,
             "layout": layout}
    validate_reserved_layout(guard, layout)
    return guard


def cpufreq_handoff_marker(policy, chip, board, model, opp_tables=None):
    """Transfer manual DVFS ownership only for the explicitly selected J813 ABI.

    This is not processor power policy or a frequency measurement. The Windows
    owner must bound changes to its validated boot-state/thermal limits.
    """
    require(policy in ("disabled", "boot-dvfs", "j813-manual-v1", "j815-manual-v1",
                       "j704-manual-v1", "j804-manual-v1", *CPUFREQ_BOOT_PROFILES),
            "unsupported CPU frequency policy")
    if policy in ("disabled", "boot-dvfs"):
        return None
    if policy in CPUFREQ_BOOT_PROFILES:
        expected = CPUFREQ_BOOT_PROFILES[policy]
        board_ok = expected["board_id"] is None or board == expected["board_id"]
        require(chip == expected["chip_id"] and board_ok and model == expected["model"],
                f"{policy} CPU frequency boot policy requires the exact {expected['name']} target")
        return None
    expected_opps = J813_CPU_OPP_KHZ
    if policy == "j815-manual-v1":
        require((chip, board, model) == (0x8142, 0x26, "Mac17,4"),
                "CPU frequency ownership requires the exact J815 target")
    elif policy == "j704-manual-v1":
        require((chip, board, model) == (0x8142, 0x22, "Mac17,2"),
                "CPU frequency ownership requires the exact J704 target")
    elif policy == "j804-manual-v1":
        require((chip, board, model) == (0x8152, 0x22, "Mac18,1"),
                "CPU frequency ownership requires the exact J804 target")
        expected_opps = J804_CPU_OPP_KHZ
    else:
        require((chip, board, model) == (0x8142, 0x24, "Mac17,3"),
                "CPU frequency ownership requires the exact J813 target")
    require(isinstance(opp_tables, (list, tuple)) and len(opp_tables) == 2,
            "CPU frequency handoff requires both firmware OPP tables")
    for table, expected in zip(opp_tables, expected_opps):
        _require_opp_table(table, expected)
    return struct.pack("<I", 1)


def unified_display_marker(selection, chip, board, model):
    """The /chosen marker that makes Mu publish the unified GPU+panel device, or None."""
    require(selection in ("disabled", "direct-dcp-gpu") or selection in UNIFIED_DISPLAY_PROFILES,
            "unsupported unified display selection")
    if selection == "disabled":
        return None
    if selection == "direct-dcp-gpu":
        return struct.pack("<I", 1)
    expected = UNIFIED_DISPLAY_PROFILES[selection]
    board_ok = expected["board_id"] is None or board == expected["board_id"]
    require(chip == expected["chip_id"] and board_ok and model == expected["model"],
            f"the {selection} unified display device requires the exact target")
    return struct.pack("<I", 1)


def _require_opp_table(table, expected):
    require(isinstance(table, (list, tuple)) and len(table) == 2 * len(expected)
            and all(type(word) is int and 0 <= word <= 0xffffffff for word in table),
            "malformed CPU frequency OPP table")
    require(tuple(table[::2]) == expected, "firmware CPU OPP mapping differs from J813-v1")


def ecpu_boot_state_khz(state, chip, board, model, e_table):
    """kHz the hypervisor must find for the explicit E boot state, from the J813 E ladder.

    The C side re-reads the same ADT entry and refuses on any mismatch.
    """
    require(type(state) is int and ECPU_HANDOFF_STATE <= state <= ECPU_LAST_STATE,
            "unsupported E boot state")
    require((chip, board, model) in T8142_AIR_TARGETS,
            "the E boot state requires the exact J813 or J815 target")
    # J815 reuses J813's E-cluster OPP ladder, verified against the firmware's own e_table.
    _require_opp_table(e_table, J813_CPU_OPP_KHZ[0])
    return J813_CPU_OPP_KHZ[0][state - ECPU_HANDOFF_STATE]


def _gpu_fw_text_range(adt, path):
    if path not in adt:
        return None
    node = adt[path]
    seg_raw = node._properties.get("segment-ranges")
    names = node._properties.get("segment-names")
    if not isinstance(seg_raw, (bytes, bytearray)) or len(seg_raw) < 32 or len(seg_raw) % 32 != 0:
        return None
    if isinstance(names, str):
        names_b = names.encode("ascii", errors="ignore")
    elif isinstance(names, (bytes, bytearray)):
        names_b = bytes(names)
    else:
        return None
    if len(names_b) < 6 or names_b[:6] != b"__TEXT" or (len(names_b) > 6 and names_b[6] not in (0, ord(";"))):
        return None
    phys, _iova, _remap, size, _unk = struct.unpack_from("<QQQII", seg_raw, 0)
    if not phys or not size or (phys & 0x3FFF):
        return None
    return phys, size


def classify_t8142_gpu_fw(raw, builds=T8142_GPU_FW_BUILDS):
    """Classify combined gfx-asc + gfx1-asc __TEXT bytes without mutating `raw`.

    Returns `(build, digest_bytes)`:
      - matched build != 0: normalized SHA-256 for that build
      - unknown build == 0: raw unnormalized SHA-256 of `raw`
    """
    raw_bytes = bytes(raw)
    text_size = len(raw_bytes)
    raw_digest = hashlib.sha256(raw_bytes).digest()
    tags = (b"GKTS", b"ECAP")
    for entry in builds:
        if entry["text_size"] != text_size:
            continue
        records_ok = True
        for role_offsets in entry["entropy"]:
            for tag, off in zip(tags, role_offsets):
                if (off < 0 or off > text_size or text_size - off < 16 or
                        raw_bytes[off:off + 4] != tag or
                        raw_bytes[off + 4:off + 8] != b"\x08\x00\x00\x00"):
                    records_ok = False
                    break
            if not records_ok:
                break
        if not records_ok:
            continue
        work = bytearray(raw_bytes)
        for role_offsets in entry["entropy"]:
            for off in role_offsets:
                work[off + 8:off + 16] = b"\x00" * 8
        for off, length in entry["fill"]:
            if off >= 0 and length >= 0 and off <= text_size and length <= text_size - off:
                work[off:off + length] = b"\x00" * length
        cand = hashlib.sha256(work).digest()
        if cand == entry["sha256"]:
            return entry["build"], cand
    return 0, raw_digest


def measure_t8142_gpu_fw(adt, readmem, builds=T8142_GPU_FW_BUILDS):
    """Read and classify contiguous T8142 gfx-asc + gfx1-asc __TEXT.

    Returns `(blob_48_bytes, receipt_dict)` or `None` if ADT ranges are absent/invalid.
    """
    gfx = _gpu_fw_text_range(adt, "/arm-io/gfx-asc")
    gfx1 = _gpu_fw_text_range(adt, "/arm-io/gfx1-asc")
    if gfx is None or gfx1 is None:
        return None
    gfx_phys, gfx_size = gfx
    gfx1_phys, gfx1_size = gfx1
    total_size = gfx_size + gfx1_size
    if gfx1_phys != gfx_phys + gfx_size or total_size > GPU_FW_MAX_TEXT_SIZE or total_size > 0xFFFFFFFF:
        return None
    raw = readmem(gfx_phys, total_size)
    if not isinstance(raw, (bytes, bytearray)) or len(raw) != total_size:
        return None
    build, digest = classify_t8142_gpu_fw(raw, builds=builds)
    blob = struct.pack("<IIQ32s", build, total_size, gfx_phys, digest)
    assert len(blob) == GPU_FW_BYTES
    receipt = {
        "build": build,
        "text_phys": gfx_phys,
        "text_size": total_size,
        "sha256": digest.hex(),
    }
    return blob, receipt


def validate_n1_descriptor(descriptor):
    require(isinstance(descriptor, bytes) and len(descriptor) == N1_BYTES,
            "N1 descriptor must contain exactly 128 bytes")
    header = struct.unpack_from("<IHHIIII4H", descriptor)
    resources = tuple(struct.unpack_from("<QQ", descriptor, 32 + i * 16) for i in range(6))
    if header == (0x4831574e, 1, N1_BYTES, 7, 0x8142, 0x24, 0x32354776,
                  0x100, 0x101, 0x102, 0):
        require(resources == N1_RESOURCES, "N1 descriptor resource mismatch")
        profile = "j813-v1"
    elif header == (0x4831574e, 1, N1_BYTES, 7, 0x8142, 0x26, 0x32354776,
                    0x100, 0x101, 0x102, 0):
        require(resources == N1_RESOURCES, "N1 descriptor resource mismatch")
        profile = "j815-v1"
    elif header == (0x4831574e, 1, N1_BYTES, 7, 0x8152, 0x22, 0x32354776,
                    0x100, 0x101, 0x102, 0):
        require(resources == N1_RESOURCES_J804, "N1 descriptor resource mismatch")
        profile = "j804-v1"
    else:
        require(False, "N1 descriptor ABI or target identity mismatch")
    return {"profile": profile, "sha256": hashlib.sha256(descriptor).hexdigest(),
            "descriptor_hex": descriptor.hex(),
            "resources": [{"base": hex(base), "length": hex(size)} for base, size in resources]}


def prepare_n1_handoff(hv):
    if hv.windows_n1 == "disabled":
        return None
    require(hv.windows_n1 in ("j813-v1", "j813-acquire-v1", "j815-v1", "j815-acquire-v1", "j804-v1") and
            hv.windows_initialized,
            "N1 handoff requires successful Windows HV initialization")
    require(not hv.windows_n1_attempted, "N1 handoff cannot be retried; load a fresh Aura resident")
    hv.windows_n1_attempted = True
    address = hv.u.memalign(16, N1_BYTES)
    try:
        hv.iface.writemem(address, bytes(N1_BYTES))
        producer = (hv.p.hv_windows_acquire_n1
                    if hv.windows_n1 in ("j813-acquire-v1", "j815-acquire-v1")
                    else hv.p.hv_windows_prepare_n1)
        result = producer(address, N1_BYTES)
        require(result == 0, f"N1 handoff producer failed: {result}; load a fresh Aura resident")
        descriptor = hv.iface.readmem(address, N1_BYTES)
        receipt = validate_n1_descriptor(descriptor)
        receipt["acquisition"] = hv.windows_n1
        hv.adt["/chosen"]._properties[N1_PROPERTY] = descriptor
        hv._windows_adt_blob()
        hv.windows_n1_handoff = receipt
        hv.windows_n1_ready = True
        return receipt
    finally:
        hv.u.free(address)


from .windows_pcie_t6031 import (  # noqa: F401
    prepare_j516c_pcie_handoff,
    prepare_j516c_pcie_power,
)
from .windows_pcie_t6000 import (  # noqa: F401
    prepare_j316s_pcie_handoff,
    prepare_j316s_pcie_power,
    prepare_j316s_usb_handoff,
)


def source_manifest():
    root = Path(__file__).resolve().parents[1]
    names = ("aura/windows.py", "aura/windows_vdevs.py", "aura/windows_pcie_t6031.py", "aura/windows_pcie_t6000.py",
             "aura/windows_serial.py", "aura/windows_cdc.py",
             "aura/hv/__init__.py", "aura/hv/xfer.py", "aura/proxy.py", "tools/boot_windows.py")
    return {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in names}


class _GuardedHeapProxy:
    """Keep allocator drift from installing an unvalidated heap limit."""
    def __init__(self, proxy, guard):
        object.__setattr__(self, "_proxy", proxy)
        object.__setattr__(self, "_guard", guard)

    def __getattr__(self, name):
        return getattr(self._proxy, name)

    def __setattr__(self, name, value):
        setattr(self._proxy, name, value)

    def heapblock_alloc(self, size):
        require(size == 0, "unexpected allocation during reservation admission")
        # Re-query before even the allocator's alignment update.
        require(_aligned(self._proxy.hv_windows_heap_high_water(), 64) == self._guard["heap_base"],
                "resident heap changed after memory preflight")
        result = self._proxy.heapblock_alloc(size)
        require(result == self._guard["heap_base"], "resident allocator disagrees with memory preflight")
        return result

    def heapblock_set_limit(self, limit):
        require(limit == self._guard.get("aura_limit", self._guard["proxy_base"]),
                "refusing unvalidated heap limit")
        return self._proxy.heapblock_set_limit(limit)


class HardwareSession:
    """Transport boundary. Identity/capability methods are read-only."""
    def __init__(self, device, log):
        from .proxy import AuraProxy, UartInterface
        self.iface = UartInterface(device)
        self.iface.tty_log = log
        try:
            # Features belong to the resident, not to this serial handle.
            # Reopen can follow a CDC session that enabled checksum sentinels.
            self.iface.nop()
        except BaseException:
            self.iface.dev.close()
            raise
        self.proxy = AuraProxy(self.iface, debug=False)
        self.hv = None
        self.serial_capture = None
        self.xfer_receipt = None

    def capabilities(self):
        return self.proxy.hv_windows_capabilities()

    def capabilities2(self):
        return self.proxy.hv_windows_capabilities2()

    def validate_serial_transport(self, plan):
        if plan.serial != "cdc":
            return None
        from .proxy import IODEV
        iodev = self.proxy.iodev_whoami()
        require(int(IODEV.USB0) <= iodev < int(IODEV.USB0) + 8,
                "dedicated CDC logging requires a USB CDC proxy carrier")
        return {"proxy_iodev": int(iodev)}

    def identity(self):
        from .adt import load_adt
        from .tgtypes import BootArgs_r1, BootArgs_r2, BootArgs_r3
        address, revision = self.proxy.get_bootargs_rev()
        require(revision in (1, 2, 3), "unsupported resident boot-arguments revision")
        layout = {1: BootArgs_r1, 2: BootArgs_r2, 3: BootArgs_r3}[revision]
        args = layout.parse(self.iface.readmem(address, layout.sizeof()))
        require(0 < args.devtree_size <= 4 * 1024 * 1024, "resident ADT exceeds bounds")
        physical = (args.devtree - args.virt_base + args.phys_base) & ((1 << 64) - 1)
        ram_end = args.phys_base + args.mem_size
        require(args.mem_size > 0 and ram_end <= 1 << 64 and
                args.phys_base <= physical and physical + args.devtree_size <= ram_end,
                "resident ADT physical span is outside reported RAM")
        self._identity_bootargs = args
        self._identity_bootargs_address = address
        self._identity_bootargs_size = layout.sizeof()
        self._identity_adt_physical = physical
        self._identity_adt_blob = self.iface.readmem(physical, args.devtree_size)
        adt = load_adt(self._identity_adt_blob)
        self._identity_resident_base = self.proxy.get_base()
        return {"chip_id": adt["/chosen"].chip_id, "model": adt.model,
                "resident_base": hex(self._identity_resident_base), "bootargs_revision": revision,
                "framebuffer_depth": args.video.depth & 255}

    def prepare(self, plan):
        from .adt import load_adt
        from .hv import HV
        from .proxyutils import ProxyUtils, bootstrap_port
        # Run the actual host-only ADT transformations before ProxyUtils can
        # reserve memory or bootstrap_port can change the resident baud rate.
        preflight = HV(self.iface, self.proxy, SimpleNamespace(ba=self._identity_bootargs), windows=True)
        preflight.adt = load_adt(self._identity_adt_blob)
        require(preflight.adt["/chosen"].chip_id == plan.chip_id and preflight.adt.model == plan.model,
                "target identity does not match the Windows profile")
        plan = resolve_generic_plan(plan, preflight.adt)
        self._resolved_plan = plan
        tso = getattr(plan, "tso", False)
        nested_el2 = getattr(plan, "nested_el2", False)
        gic_cpuif = getattr(plan, "gic_cpuif", "carrier")
        need_caps2 = plan.chip_id == T8152_CHIP or nested_el2 or gic_cpuif != "carrier"
        validate_capabilities(self.capabilities(), plan.framebuffer, plan.guest_compatibility, plan.n1,
                              bool(plan.reserved_memory), plan.serial, plan.mtp, plan.cpufreq,
                              xfer=plan.xfer is not None, ecpu_boot_state=plan.ecpu_boot_state,
                              tso=tso, t8152=plan.chip_id == T8152_CHIP,
                              ipi=getattr(plan, "ipi", "poll"),
                              gic_cpuif=gic_cpuif,
                              caps2=self.capabilities2() if need_caps2 else None,
                              nested_el2=nested_el2)
        self.validate_serial_transport(plan)
        if plan.serial == "capture":
            from .windows_serial import WindowsSerialRecorder
            self.serial_capture = WindowsSerialRecorder(Path(self.iface.tty_log.name).parent)
        preflight.iodev = self.proxy.iodev_whoami()
        preflight.emulate_sprr = False
        preflight.windows_usb = plan.usb
        preflight.windows_n1 = plan.n1
        preflight.windows_mtp = plan.mtp
        preflight.windows_cpufreq = plan.cpufreq
        preflight.windows_unified_display = plan.unified_display
        guest_ram = getattr(plan, "guest_ram", None)
        preflight.windows_guest_ram = guest_ram
        preflight.windows_ipi = getattr(plan, "ipi", "poll")
        preflight.windows_gic_cpuif = getattr(plan, "gic_cpuif", "carrier")
        preflight.windows_wfi = getattr(plan, "wfi", "poll")
        preflight.windows_nested_el2 = getattr(plan, "nested_el2", False)
        preflight.windows_winsleep = getattr(plan, "winsleep", False)
        preflight.windows_winhib = getattr(plan, "winhib", False)
        preflight.setup_adt()
        if guest_ram is not None:
            args = self._identity_bootargs
            occupied = [("aura resident and heaps", self._identity_resident_base,
                         self.proxy.hv_windows_heap_high_water() + AURA_HEAP_RESERVE +
                         PROXY_HEAP_SIZE - self._identity_resident_base),
                        ("live ADT", self._identity_adt_physical, args.devtree_size)]
            if args.video.base and args.video.stride and args.video.height:
                occupied.append(("scanout", args.video.base, args.video.stride * args.video.height))
            if plan.mtp != "disabled":
                occupied.append(("aura-mtp-handoff", mtp_reserved_base(plan.mtp, plan.chip_id),
                                 mtp_reserved_size(plan.mtp, plan.chip_id)))
            t8152_check_window(preflight.adt, args, *guest_ram, occupied)
        preflight._windows_adt_blob()
        if plan.ecpu_boot_state:
            # Bind the E ladder before any target mutation; HV.init() binds it again.
            chosen = preflight.adt["/chosen"]
            ecpu_boot_state_khz(plan.ecpu_boot_state, chosen.chip_id, getattr(chosen, "board_id", None),
                                preflight.adt.model,
                                preflight.adt["/arm-io/pmgr"].getprop("voltage-states1-sram"))
        guard = None
        if plan.reserved_memory:
            guard = memory_reservation_preflight(
                plan, self._identity_bootargs, preflight.adt, self.proxy.hv_windows_heap_high_water(),
                self._identity_resident_base, self._identity_bootargs_address,
                self._identity_bootargs_size, self._identity_adt_physical)
        bootstrap_port(self.iface, self.proxy)
        allocator_proxy = _GuardedHeapProxy(self.proxy, guard) if guard is not None else self.proxy
        if guard is not None:
            utils = ProxyUtils(allocator_proxy, heap_size=PROXY_HEAP_SIZE,
                               aura_heap=guard["proxy_base"] - guard["heap_base"],
                               aura_limit=guard["aura_limit"])
        else:
            utils = ProxyUtils(allocator_proxy, heap_size=PROXY_HEAP_SIZE, aura_heap=AURA_HEAP_RESERVE)
        utils.proxy = self.proxy
        if guard is not None:
            require(utils.heap_base == guard["proxy_base"] and utils.heap_top == guard["layout"]["heap_top"],
                    "proxy heap disagrees with memory preflight")
        self.hv = HV(self.iface, self.proxy, utils, windows=True)
        self.hv.windows_memory_guard = guard
        self.hv.windows_framebuffer = plan.framebuffer
        self.hv.windows_guest_compatibility = plan.guest_compatibility
        self.hv.windows_usb = plan.usb
        self.hv.windows_n1 = plan.n1
        self.hv.windows_mtp = plan.mtp
        self.hv.windows_cpufreq = plan.cpufreq
        self.hv.windows_ecpu_boot_state = plan.ecpu_boot_state
        self.hv.windows_unified_display = plan.unified_display
        self.hv.windows_tso = getattr(plan, "tso", False)
        self.hv.windows_pcie = getattr(plan, "pcie", "disabled")
        self.hv.windows_serial = plan.serial
        self.hv.windows_serial_recorder = self.serial_capture
        self.hv.windows_xfer = plan.xfer is not None
        self.hv.windows_guest_ram = guest_ram
        self.hv.windows_ipi = getattr(plan, "ipi", "poll")
        self.hv.windows_gic_cpuif = getattr(plan, "gic_cpuif", "carrier")
        self.hv.windows_wfi = getattr(plan, "wfi", "poll")
        self.hv.windows_nested_el2 = getattr(plan, "nested_el2", False)
        self.hv.windows_winsleep = getattr(plan, "winsleep", False)
        self.hv.windows_winhib = getattr(plan, "winhib", False)
        prepare_j516c_pcie_power(self.hv)
        prepare_j316s_pcie_power(self.hv)
        self.hv.init()
        self.hv.set_logfile(self.iface.tty_log)
        prepare_j516c_pcie_handoff(self.hv)
        prepare_j316s_pcie_handoff(self.hv)
        prepare_j316s_usb_handoff(self.hv)
        prepare_n1_handoff(self.hv)
        if plan.xfer is not None:
            # Before load/start: start()'s pt_update() must see the RESERVED tracers.
            self.xfer_receipt = attach_windows_xfer(self.hv, plan.xfer,
                                                    Path(self.iface.tty_log.name).parent)

    def xfer_summary(self):
        """The attached channel's receipt plus engine statistics, or None."""
        if self.xfer_receipt is None:
            return None
        summary = dict(self.xfer_receipt)
        if self.hv is not None and self.hv.xfer_dev is not None:
            summary["engine"] = self.hv.xfer_dev.summary()
        return summary

    def load(self, plan):
        plan = getattr(self, "_resolved_plan", plan)
        if plan.boot_args:
            self.hv.set_bootargs(plan.boot_args)
        self.hv.load_raw(plan.image, plan.entry_offset)
        require(self.hv.guest_base % 0x10000 == 0, "Mu payload base is not 64-KiB aligned")
        secboot = prepare_windows_secboot(
            self.hv,
            self.hv.guest_base,
            len(plan.image),
            getattr(self.hv, "windows_nvstore_pa", 0),
            getattr(self.hv, "windows_nvstore_size", 0),
        )
        cpufreq = {"profile": plan.cpufreq, "automatic_policy": False}
        if plan.ecpu_boot_state:
            cpufreq["ecpu_boot_state"] = plan.ecpu_boot_state  # applied by hv_start, not yet
        record = {"guest_base": hex(self.hv.guest_base), "entry": hex(self.hv.entry),
                  "bootargs": hex(self.hv.guest_base + self.hv.bootargs_off),
                  "usb": plan.usb, "usb_removed": self.hv.windows_usb_removed,
                  "n1": self.hv.windows_n1_handoff, "memory_preflight": self.hv.windows_memory_guard,
                  "mtp": {"profile": plan.mtp, "prepared": self.hv.windows_mtp_ready},
                  "cpufreq": cpufreq}
        if secboot is not None:
            record["secboot"] = secboot
        if plan.unified_display != "disabled":
            record["unified_display"] = plan.unified_display
        if getattr(self.hv, "windows_pcie_handoff", None) is not None:
            record["pcie"] = self.hv.windows_pcie_handoff
        return record

    def start(self):
        return self.hv.start()

    def system_reset(self):
        windows_system_reset(self.proxy)

    def close(self):
        try:
            if self.serial_capture is not None:
                self.serial_capture.close()
            if self.hv is not None and self.hv.xfer_dev is not None:
                self.hv.xfer_dev.close()  # abandons open PUTs (their .part files stay)
        finally:
            self.iface.dev.close()

    def serial_summary(self):
        return self.serial_capture.summary() if self.serial_capture is not None else {"mode": "disabled"}


def prepare_windows_secboot(hv, mu_pa, mu_size, nvstore_pa=0, nvstore_size=0):
    """Prepare the resident Windows secboot/SEP CSR handoff and inject it into the guest ADT.

    Backward-compatible with older resident Aura images: S_BADCMD (ProxyCommandError)
    or missing proxy helper returns None without failing the launch.
    """
    from .proxy import ProxyCommandError

    prep = getattr(hv.p, "hv_windows_secboot_prepare", None)
    if prep is None:
        return None
    dev = getattr(getattr(hv, "iface", None), "dev", None)
    old_timeout = getattr(dev, "timeout", None)
    timeout_bumped = False
    if dev is not None and isinstance(old_timeout, (int, float)) and old_timeout < 30:
        dev.timeout = 30
        timeout_bumped = True
    try:
        handoff_pa = prep(mu_pa, mu_size, nvstore_pa, nvstore_size)
    except ProxyCommandError:
        return None
    finally:
        if timeout_bumped:
            dev.timeout = old_timeout
    if not handoff_pa:
        return None
    blob = hv.iface.readmem(handoff_pa, SECBOOT_HANDOFF_SIZE)
    if len(blob) != SECBOOT_HANDOFF_SIZE:
        return None
    magic, version, total_size, crc32, flags = struct.unpack_from("<IIIII", blob, 0)
    if (magic != SECBOOT_HANDOFF_MAGIC or version != SECBOOT_HANDOFF_VERSION or
            total_size != SECBOOT_HANDOFF_SIZE or
            (zlib.crc32(blob[16:]) & 0xFFFFFFFF) != crc32):
        return None
    chosen_props = hv.adt["/chosen"]._properties
    had_prev = SECBOOT_PROPERTY in chosen_props
    prev = chosen_props.get(SECBOOT_PROPERTY)
    chosen_props[SECBOOT_PROPERTY] = blob
    try:
        hv._windows_adt_blob()
    except ValueError:
        if had_prev:
            chosen_props[SECBOOT_PROPERTY] = prev
        else:
            chosen_props.pop(SECBOOT_PROPERTY, None)
        return None
    return {"handoff_pa": hex(handoff_pa), "flags": hex(flags)}


def _record_xfer(report, session, plan):
    """Keep the planned xfer config in the receipt; overlay the live channel once attached."""
    summary = session.xfer_summary() if hasattr(session, "xfer_summary") else None
    if summary is not None:
        report["xfer"] = dict(summary, attached=True)
    elif plan.xfer is not None:
        report["xfer"] = dict(xfer_plan_summary(plan.xfer), attached=False)


def launch_profile(filename, device, output, session_factory=HardwareSession, guest_serial_device=None,
                   winsleep=False, winhib=False):
    """Launch exactly the validated immutable image and preserve an honest receipt."""
    plan = plan_profile(filename)
    if winsleep or winhib:
        plan = replace(plan, winsleep=plan.winsleep or bool(winsleep),
                       winhib=plan.winhib or bool(winhib))
    if plan.serial == "cdc":
        require(isinstance(guest_serial_device, str) and guest_serial_device,
                "CDC logging requires an explicit guest serial device")
        require(os.path.realpath(device) != os.path.realpath(guest_serial_device),
                "guest serial device must differ from the proxy device")
    else:
        require(guest_serial_device is None, "guest serial device requires serial=cdc in the profile")
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / "profile.json").write_bytes(plan.profile_bytes)
    report = {"schema": "aura.windows.launch.v1", "result": "preflight",
              "profile_sha256": plan.profile_sha256, "images": plan.images,
              "host_sources": source_manifest(), "device": device,
              "combined_sha256": hashlib.sha256(plan.image).hexdigest(),
              "hardware_qualified": False, "target_mutated": False, "windows_ready": False,
              "serial": {"mode": plan.serial, "device": guest_serial_device},
              "xfer": xfer_plan_summary(plan.xfer)}
    session = None
    cdc_recorder = None
    try:
        with (output / "console.log").open("w") as log:
            session = session_factory(device, log)
            caps = session.capabilities()
            nested_el2 = getattr(plan, "nested_el2", False)
            gic_cpuif = getattr(plan, "gic_cpuif", "carrier")
            need_caps2 = plan.chip_id == T8152_CHIP or nested_el2 or gic_cpuif != "carrier"
            validate_capabilities(caps, plan.framebuffer, plan.guest_compatibility, plan.n1,
                                  bool(plan.reserved_memory), plan.serial, plan.mtp, plan.cpufreq,
                                  xfer=plan.xfer is not None,
                                  ecpu_boot_state=plan.ecpu_boot_state, tso=plan.tso,
                                  t8152=plan.chip_id == T8152_CHIP,
                                  ipi=getattr(plan, "ipi", "poll"),
                                  gic_cpuif=gic_cpuif,
                                  caps2=(session.capabilities2()
                                         if need_caps2 and
                                         hasattr(session, "capabilities2") else None),
                                  nested_el2=nested_el2)
            identity = session.identity()
            require(identity["chip_id"] == plan.chip_id and identity["model"] == plan.model,
                    "target identity does not match the Windows profile")
            report.update(capabilities=hex(caps), identity=identity)
            if plan.serial == "cdc":
                from .windows_cdc import CdcSerialRecorder
                report["serial_transport"] = session.validate_serial_transport(plan)
                cdc_recorder = CdcSerialRecorder(output, guest_serial_device)
                cdc_recorder.wait_ready()
            report["target_mutated"] = True
            session.prepare(plan)
            _record_xfer(report, session, plan)
            report["loaded"] = session.load(plan)
            if cdc_recorder is not None:
                cdc_recorder.check()
                report["serial"] = cdc_recorder.summary()
            elif hasattr(session, "serial_summary"):
                report["serial"] = session.serial_summary()
            report["result"] = "guest-running"
            (output / "launch.json").write_text(json.dumps(report, indent=2) + "\n")
            result = session.start()
            if cdc_recorder is not None:
                cdc_recorder.check()
            require(result in (None, 0, 1, 2), "Windows guest returned an error")
            report["guest_exit_status"] = result
            report["result"] = {1: "guest-powered-off-unqualified",
                                2: "guest-reset-requested-unqualified"}.get(
                                    result, "guest-returned-unqualified")
            if (result == 2 and getattr(plan, "on_reset", "stay") == "reboot") or (
                result == 1 and getattr(plan, "on_poweroff", "stay") == "reboot"
            ):
                # The reboot goes through the resident's flush_and_reboot(): aura's own NVMe
                # session first (T8152, whose denylist keeps ANS from the guest), then, on a
                # board whose guest drove ANS itself (J514s, hv_soc_caps guest_owns_ans), that
                # controller's CC.SHN shutdown. Either unconfirmed and the resident parks
                # instead of resetting.
                report["result"] = (
                    "guest-reset-nvme-shutdown-then-reboot"
                    if result == 2
                    else "guest-poweroff-nvme-shutdown-then-reboot"
                )
                (output / "launch.json").write_text(json.dumps(report, indent=2) + "\n")
                session.system_reset()
            return report
    except BaseException as error:
        report.update(result="failed", error=type(error).__name__ + ": " + str(error))
        if getattr(session, "serial_capture", None) is not None:
            session.serial_capture.incomplete("launch-or-transport-error")
        raise
    finally:
        if session is not None:
            try:
                _record_xfer(report, session, plan)  # final per-stream bytes and SHA-256
            except Exception as error:  # noqa: BLE001 - the receipt must still be written
                report["xfer_summary_error"] = repr(error)
        try:
            try:
                if cdc_recorder is not None:
                    cdc_recorder.close()
            finally:
                if session is not None:
                    session.close()
        finally:
            if cdc_recorder is not None:
                report["serial"] = cdc_recorder.summary()
            elif plan.serial != "cdc" and session is not None and hasattr(session, "serial_summary"):
                report["serial"] = session.serial_summary()
            (output / "launch.json").write_text(json.dumps(report, indent=2) + "\n")
