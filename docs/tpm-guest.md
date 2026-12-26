# TPM_GUEST resident EL2 monitor prototype

Start with the [developer kit and QEMU instructions](../tests/tpm-guest/README.md).
This prototype targets FEAT_NV2 systems. The original bring-up targeted J413.
A normal build omits the monitor. Selecting the guest without an engine gives
a test stub that refuses TPM commands. Only the optional engine extends real
software PCRs. No protected key custody is claimed.

`TPM_GUEST=1` (with `CHAINLOADING=1`, normally `ESP_STAGE2=1`) builds a Stage 2 that does not leave
when it starts the next stage. It stays at EL2 and runs the next stage (U-Boot, then GRUB and Linux)
as a FEAT_NV2 guest at virtual EL2, under a stage 2 of its own, and gives it a TPM 2.0 on the TCG
TIS memory-mapped interface (`tcg,tpm-tis-mmio`), which U-Boot's `tpm2_tis_mmio` and Linux's
`tpm_tis` drive unchanged. Before the guest runs one instruction, aura measures what it hands over
into PCR0/PCR1 and starts a TCG event log that U-Boot's TCG2 code continues.

## How it hooks in

No file every build compiles calls into it. `tpm_guest.c` replaces a few functions at link time
(`--wrap`, Makefile `TPM_GUEST_WRAPS`):

| Wrapped | Why |
|---|---|
| `kboot_prepare_dt` | before it runs: take a 16 MiB carve-out from the top of RAM (`top_of_memory_alloc`, so `/memory` never covers it) and 32 bytes of SEP entropy for the TPM, while aura still owns the SEP |
| `kboot_boot` | after it succeeds: keep the payload's entry and tree, and point `next_stage.entry` at `tpmg_boot_entry` |
| `mmu_shutdown` | on that hand-off: keep the EL2 MMU on (NV2 redirection goes through the EL2 regime), publish the tables to the secondaries, clean the caches |
| `secboot_measure` | remember the kernel payload's exact size (payload.c measures it) |
| `malloc`, `memalign`, `free`, ... | from the switch on, allocate only from the carve-out |
| `iodev_console_write` | once the guest runs, print only into aura's log ring (`aura_stage2.log`) |
| `smp_resets_return_here`, `smp_s2r_why` | no S2R mailbox: it would return a waking core to the OS at EL2 |
| `aura_main`, `smp_secondary_entry` | a core reset under the guest: the boot core resets the SoC, a secondary parks off |

`nv2.c` (built only for SPTM_VIRT or TPM_GUEST) gained `#ifdef TPM_GUEST` paths: SMC trapping,
aura's stage 2 at every guest entry, stage-2 aborts and SMCs to `tpm_guest.c`, a child without
HCR.VM kept under aura's stage 2. `nv2_asm.S`'s slow path goes to `tpm_guest_asm.S`, whose vector
table is installed only while the guest runs.

## The hand-off (`tpmg_boot_entry`, on the boot CPU, after main.c's device shutdown)

1. Check this Mac's ADT: no `/arm-io` node's `reg` may overlap the TIS window.
2. Copy the tree (in the guest's RAM) and add `/psci` (`method = "smc"`, every CPU
   `enable-method = "psci"`, `cpu-release-addr` gone), `/tpm@250000000`, `/aurora-attest`
   (`compatible = "aurora,monitor-attest-v1"`), no-map `/reserved-memory/tpm-event-log@...`,
   `/reserved-memory/aurora-attest-bounce@...` (16 KiB coherent bounce page) and `aura-monitor@...`
   over aura's image, and `/chosen/aurora,tpm-guest`.
3. Measure (below), switch the allocator to the carve-out, start the TPM back end, extend, write the
   log.
4. Build the stage 2, allocate the NV pages, park the secondaries in aura (`smp_call4`), and enter
   the guest at virtual EL2 with x0 = the new tree.

## Stage 2 and what aura keeps

Identity map of `[0, 2^min(PARange, 41))` (all DRAM and MMIO; the stage-2 MemAttr leaves the
guest's stage-1 attributes in charge), except:

- **absent**: aura's image `[_base, _end)` (code, data, .bss, every stack, the TPM state) and the
  carve-out (stage-2 tables, NV pages). A guest access is reflected to it as a synchronous external
  abort, as a bus error would be;
- **emulated**: the TIS window `0x250000000 + 0x5000` (two 16 KiB pages hooked); only locality 0
  answers, localities 1-4 read as all-ones and ignore writes;
- **filtered**: the 16 KiB page holding each core's RVBAR (ADT `cpu-impl-reg`, +0): reads pass,
  writes to RVBAR are dropped and logged. A7 to M3 leave RVBAR writable, so this is what keeps a
  guest from pointing a core's reset at its own code and resetting it into EL2 (D3 3.2). The PMGR
  CPU start block stays the guest's: with RVBAR kept, any core it stops and starts resets into aura,
  where it parks off (PSCI `AFFINITY_INFO` then says off; `CPU_ON` brings it back).
- **SEP mailbox + `dart-sep` shadow containment (`attest_sep_gate.c`, `attest_dart_guard.c`)**:
  the 16 KiB pages holding `/arm-io/sep` ASC mailbox (`+0x8000`) and T8110 `/arm-io/dart-sep`
  control registers (`0x0000..0x3fff`) are hooked in stage 2. On unlocked T8110 `dart-sep`, EL2
  maintains private shadow L1/L2 page tables in the unmapped carve-out for SEP's hardware stream:
  guest bypass (`BYPASS_DART`/`BYPASS_DAPF`), 4-level mode, `TCR_REMAP`, `PROTECT` writes, and
  unsafe `TTBR`/PTEs targeting EL2 or TZ0/TZ2 are refused or stripped, while EL2 pins
  `DART_G_SHADOW_IOVA` (`0x3fffc000`, preserving high fabric alias bits such as `0x100_0000_0000`)
  to EL2's private SKS inbound shadow buffer. Writes to `A2I_SEND0..SEND1` are latched and
  atomically committed on `A2I_SEND1` (refusing sub-64b/unaligned writes); `EP_SKS` inbound OOL
  images are redirected to `DART_G_SHADOW_IOVA`, copied into EL2 shadow memory, cleaned to PoC,
  and inspected fail-closed (blocking `EP_BOOT`, `osks`, `osko`, non-UIK `oska`, and malformed
  DER). Non-SEP DARTs and GPU UAT containment remain open before enabling `prereqs_met`.
- **Platform-wide DMA containment (`attest_dart_guard.c`, `attest_dma_guard.c`)**:
  `tpmg_dma_guards_setup()` walks `/arm-io/*` and hooks every sibling T8110, T8020, and T6000
  DART (`0x0000..0x3fff`, lazy without boot-time MMIO reads on power-gated controllers), every
  Apple SART (`sart-version` 0/2/3/4, trapping NVMe DMA windows), and `/arm-io/sgx` GPU UAT
  `TTBAT` (`gpu-region-base`) + shared kernel root (`gfx-shared-region-base`). Any unguarded
  controller (such as M5 `dart,gen3`) keeps `dma_isolated = false` fail-closed.
- **Attestation monitor & execution engine (`attest_monitor.c`, `attest_engine.c`)**:
  `tpmg_psci_smc()` dispatches the agreed `aurora-platform#89` SMCCC64 calls
  `0xc600a710..0xc600a713` (`INFO`, `BEGIN`, `READ`, `CLOSE`) over the negotiated `/psci` `smc`
  conduit against the 16 KiB `AAT1` bounce page. `attest_engine.c` implements Locality-3
  `TPM2_CreatePrimary` (non-exportable P-256 ECDSA AK -> 91-byte DER SPKI), two-batch
  `TPM2_PCR_Read` (13 `#89` PCRs with `pcrUpdateCounter` pin), `TPM2_Quote` verification against
  `N` and `P`, and canonical EL2-originated SKS `oska(9,2)` framing (`salt = d`). `BEGIN` stays
  fail-closed (`PREREQ = -3`) until persistent AK custody, EL2 SEP ref-key provisioning, and
  physical `TPM_GUEST=1` validation are complete.

Everything else is the guest's, the AIC, PMGR, watchdogs and DARTs/UAT included (D3's P3 takes
the DARTs and the GPU's UAT from it; until then a guest with DMA can still remap DARTs or reach
aura's memory).

## Interrupts, timers, SMP

- HCR_EL2.{IMO,FMO,AMO} clear: IRQ, FIQ and SError go straight to the guest; aura sees interrupts
  only while a guest of the guest (KVM) runs, and then only to hand the exit to L1 (`nv2.c`).
- Timers are the hardware EL1 timers, which are the guest's EL2 timers under NV2 (`CNTHCTL_EL2`
  lets EL1 at the physical counter and timer; CNTVOFF 0).
- CPUs: PSCI 1.1 over SMC (`HCR_EL2.TSC`): `CPU_ON`, `CPU_OFF` (re-park on a fresh stack),
  `AFFINITY_INFO`, `CPU_SUSPEND` (always a standby WFI), `SYSTEM_RESET`/`SYSTEM_OFF` (a SoC reset:
  there is no power-off path; Linux powers off through the SMC driver, which runs first),
  `PSCI_FEATURES`, `MIGRATE_INFO_TYPE`, SMCCC 1.1 version. Spin-table is gone: its release
  addresses are aura's memory. Every core enters as from reset (SCTLR_EL1 RES1 only, MMU off).
- Deep sleep (S2R): refused (`aurora,s2r-unavailable`), s2idle unaffected on T8112 (cores idle in
  WFI and never reset). Hibernation: not supported.

## TIS window: 0x2_5000_0000

The synthetic window is inside the T8112 U-Boot mapping. Aura checks for
overlap with device ranges at handoff and traps accesses to the guest window.
Placement on each additional chip needs validation.

## Measurements and the event log

PCR0 (all extended at the back end's locality, 3 with the TCG engine: PCR0 starts at 00..03 and
the log carries an `EV_NO_ACTION` StartupLocality event):

| # | Type | Digest | Event data |
|---|---|---|---|
| 1 | EV_S_CRTM_CONTENTS | SHA-256 of `/chosen/asmb/lp-coih` (the LocalPolicy's Stage 1 manifest hash) | `apple,lp-coih <hex>` |
| 2 | EV_S_CRTM_CONTENTS | the Stage 2 file as the chainloading Stage 1 measured it (`/chosen/aurora,boot-security/measurement@N`, stage1 next-stage) | `aura-stage2 <version> tpm-monitor (stage1: <verdict>)` |
| 3 | EV_EFI_PLATFORM_FIRMWARE_BLOB2 | the payload (U-Boot) at its measured size | blob2 `u-boot`, base, length |

PCR1: EV_PLATFORM_CONFIG_FLAGS, SHA-256 of the tree handed over with `/chosen/kaslr-seed` and
`rng-seed` zeroed (the same configuration measures the same every boot).

The log is TCG PC Client crypto-agile, SHA-256 only (the TPM must have only that bank active, or
U-Boot's `tcg2_log_parse` refuses it), 64 KiB, no-map reserved memory, named twice on the TPM node:
`memory-region` (Linux, `devm_memremap`; `linux,sml-base` would `__va()` a no-map region) and
`tpm_event_log_addr`/`tpm_event_log_size` (U-Boot `tcg2_platform_get_log`). U-Boot finds PCR0
non-zero, so it walks the log instead of replaying it, appends its own events and hands the whole
log to Linux in the EFI `TPMEventLog` table. Without TPM support in U-Boot (Fedora's stock
`apple_m1` build has none), Linux reads aura's log from `memory-region`.
`tests/python/test_tpm_guest_host.py` checks the log against U-Boot's parse rules and its replay.

## Back ends

`tpm_guest_backend.h`: `tpmg_backend_init(seed, &startup_locality)`, `tpmg_backend_extend(pcr,
sha256)`, `tpmg_backend_tis_read/write(off, size[, val])`, serialised by one lock.

- default: `tpm_guest_stub.c`, a TIS FIFO for locality 0 (DID/VID `0x0001a5a5`, a placeholder) whose
  TPM answers every command `TPM_RC_FAILURE`. During bring-up, Linux prints
  `2.0 TPM (device-id 0x1, rev-id 1)` and then gives up at the self test.
- `TPM_ENGINE_LIB=<libtpmengine.a> [TPM_ENGINE_INC=<include>]`: `tpm_guest_engine.c` on the
  freestanding TCG reference TPM: RAM-only NV (a fresh TPM every
  boot). The enforcing secure ESP build retains the normal linker bounds.
  Other experimental engine configurations may request a larger file limit.
  Such builds are unsuitable for deployment.

## Known gaps (P1)

- A guest of the guest (KVM with HCR.VM) runs on its own stage 2, not composed with aura's: it can
  reach any physical address the guest's tables name. Logged once. Needs a shadow stage 2 (P2).
- DMA: every DART and the GPU's UAT are the guest's (D3 P3).
- T8110 DART bypass bits (`BYPASS_DART` / `BYPASS_DAPF`) are refused and logged on all streams to
  preserve DMA containment. Thunderbolt PCIe ports that require bypass streams for interrupt writes
  (for example, streams 253 and 255 on `t6040`) will enumerate but will not receive interrupts under
  `TPM_GUEST=1`. No Thunderbolt PCIe device has been tested under `TPM_GUEST=1`.
- The SEP is the guest's after the hand-off (D3 P2); the TPM's seed is taken before.
- Apple IMPDEF EL1 registers are not trapped (no HCR.TIDCP allowlist yet).
- No S2R, no hibernation; PSCI SYSTEM_OFF resets.
- A TPM command executes inside the guest's trap (TCG engine: up to seconds for an RSA key).
