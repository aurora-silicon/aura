# M6 (T8152) Windows Support

M6 (`T8152`) boots Windows through Aurora Silicon's unified ADT-driven Windows
EL2 hypervisor architecture shared across M1–M6, without board-specific carrier
virtual devices, hardcoded J804 physical addresses, or stage-2 allowlist forks.

## Scope

- **Stage 1 / Stage 2 / Linux boot support**: T8152 board admission, USB0 warm
  takeover, SMP, Gen3 DART quiescing, optional DCP/AOP/ISP/AVE/ACIO handoff, and
  `kboot_gpu_t8152.c`.
- **Unified Windows EL2 personality (`WINDOWS=1`)**:
  - **Semantic platform capabilities (`src/hv/windows/hv_platform.c`)**: a single
    generic `T8152` (`board_id = 0`) capability row captures M6 silicon traits
    (`absent_pmuv3`, `ecv_broken`, `trap_el1_cntp_timer`, `quiesce_guest_vtimer`,
    `soft_gic_cpuif`, `soft_gic_trapall`, `require_wfi_wfe_trap`,
    `allows_no_fast_ipi`, `force_arch_actlr_el12`, `wfi_wipes_state`,
    `vuart_no_physical_uart`) alongside the unified Windows flags
    (`supports_nv2`, `supports_cpufreq_hvc`, `supports_mtp_handoff`,
    `release_non_proxy_usb`, `restore_hpm_irqs`, `map_el2_adt_alias`,
    `log_tso_boot_sysregs`, `guest_owns_ans`).
  - **Trapped software GICv3 CPU interface & FEAT_NV2** (`hv_gic_cpuif.c`,
    `hv_exc_gic.c`, `hv_nv2.c`): traps all `ICC_*` accesses (`ICH_HCR_EL2` =
    `En | TC | TALL0 | TALL1`) and advertises `HV_WINDOWS_CAPS2_T8152_GIC_TRAPALL`
    (`BIT(12)`) and `HV_WINDOWS_CAPS2_NESTED_EL2` (`BIT(13)`).
  - **ADT-driven Gen3 DART TLBI HVCs** (`hv_dart_gen3_tlbi.c`): services
    `DSPTLB`, `ISPTLB`, `ANETLB`, `AVDTLB`, and `AVETLB` by discovering
    `/arm-io/dart-tlbi-aperture` and each Gen3 DART node from the live ADT.
  - **Unified subsystems**:
    - USB non-proxy port release (`src/usb.c`) and NVMe guest shutdown / wake
      handoff (`src/nvme.c`, including `nvme-secure-reg-layout`).
    - MTP SCM-over-RTKit handoff (`mtp_handoff.c`, `hv_mtp_t8152.c`,
      `mtp_bringup.c`), dispatched via ADT `iop,ascwrap-v8` compatibility with
      ADT-discovered ASC, DART, SID, and PMGR gates.
    - Centauri N1 handoff (`windows_n1.c`) supporting `apcie,t8152`, Gen3
      `dart-apcie0`, and the `N1TLBI` HVC from live ADT.
    - Universal Touch ID (`hv_sep_j804.c`) and G18G GPU firmware measurement
      (`windows_gpu_fw.c` and `proxyclient/aura/windows.py`).

## Host Launch (`boot_windows.py`)

T8152 uses the unified `proxyclient/tools/boot_windows.py` launcher with the
standard profile tokens (`framebuffer: bgra-shadow`, `usb: passthrough-adt`,
`mtp: rtkit-handoff`, `cpufreq: boot-dvfs`, `unified_display: direct-dcp-gpu`,
`guest_compatibility: absent-pmuv3-undef`, `nested_el2: true`, `n1: auto`).
`gic_cpuif` defaults to `"software"` on `0x8152` and refuses `"carrier"`.

Standalone ESP Stage 2 boots use the same unified `hv_boot_windows_mu_standalone()`
path as M1–M5.

## Clean-room policy and private inputs (`J804_PRIVATE_DATA`)

No Apple firmware, kext code, hardware-derived binary recipes, or
machine-specific identifiers are committed in this repository. Optional Linux
kboot G18G firmware admission data can still be provided out-of-tree via
`J804_PRIVATE_DATA`:

- `aura/g18g-j804-gpu-profile.h` — optional G18G firmware admission entry for
  `kboot_gpu_t8152.c`. Without it, no private G18G entry is built.

## Building and host verification

Windows hypervisor image (requires Clang/LLD):

```sh
gmake USE_CLANG=1 WINDOWS=1 WINDOWS_TOUCHID=1 FILE_LIMIT=0x200000
```

Stage 1 / Stage 2 boot objects:

```sh
tools/j804-build-aura.sh /tmp/j804-aura-out
```

Host verification:

```sh
pytest tests/python/test_windows_*.py tests/python/test_t8152_*.py
```
