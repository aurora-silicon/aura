# Resident EL2 monitor prototype

This developer kit exercises the guest components of Aura Stage 2. The monitor,
virtual EL2 support, TIS front end, event log and optional engine adapter are
in [src](../../src). Start with the [handoff and measurement design](../../docs/tpm-guest.md).
This branch is for development. Do not deploy its images or use the results
to admit machines.

## Run the EL2 check

On a Linux host with Clang, LLD, GNU timeout, a writable temporary directory
and qemu-system-aarch64, run from the repository root without root privileges.

```sh
tests/tpm-guest/run.sh
```

The script compiles the bundled C sources and a small entry point. QEMU
loads the resulting ELF on a single CPU on the Arm virt machine with
virtualization enabled and no network. Run only the locally built fixture.
It uses semihosting to return a status to the host. The test requires both
a clean exit and a success message from the emulated UART.

Expected output is `EL2 guest components passed: TCR, event log, TIS stub TPM_RC_FAILURE, #89 binding/SMCCC64/engine, SEP/DART/SART/UAT guards`.
The fixture checks CurrentEL, an address size conversion, an event log
entry, a TPM2_Startup transaction through the stub FIFO, the `#89`
binding vector, SMCCC64 bounce-page state machine and EL2 attestation engine
(`oska(9,2)` canonical framing), the SEP mediation gate (`oska(DAK)` refusal
and `dart-sep` EL2-RAM containment), the T8110 `dart-sep` shadow page-table
guard (`shadow_iova` pinning and unsafe-PTE stripping), and SARTv3/GPU UAT
DMA containment. The stub always
returns TPM_RC_FAILURE. This checks the response framing. QEMU virt does
not provide the Apple platform needed to execute the full monitor boot path.
The check does not exercise the live MMIO trap, run the TPM engine or issue a quote.

With pytest, a host C compiler, libfdt development files and the repository's
normal test dependencies, also run the host checks.

```sh
python3 -m pytest -q tests/python/test_tpm_guest_host.py \
    tests/python/test_tpm_guest_dt.py tests/python/test_stack_pool.py
```

## Cross-build the prototype

Use a fresh build directory or clean checkout for each configuration.
Install the normal Aura build dependencies, LLVM tools and Rust with
`aarch64-unknown-none-softfloat` support. This build uses the repository
test key and the TIS stub. The output is for link and size checks only.

```sh
make -j4 RELEASE=1 CHAINLOADING=1 ESP_STAGE2=1 USE_CLANG=1 BUILTIN_LOGO=aurora \
    SECBOOT=enforce SECBOOT_FLAVOUR=secure SECBOOT_TEST_KEY=1 TPM_GUEST=1 \
    PACK_LOGS=1 EXTRA_CFLAGS='-flto=full -Werror=format' build/aura.bin
```

The optional engine adapter needs a separate freestanding TPM engine.
To use it, supply `TPM_ENGINE_LIB` pointing to libtpmengine.a and
`TPM_ENGINE_INC` pointing to the directory containing tpm_engine.h
and tpm_tis.h. Use compatible AArch64 code generation and LTO settings.
Neither the archive nor any key material is in this kit. The adapter uses
volatile state. A successful link does not establish protected EK or AK custody.

## What remains

The earlier software rehearsals exercised selected monitor and engine objects,
synthetic boot measurements, test signatures and disposable software TPM keys.
The QEMU command above is the self-contained component check for this branch.
It requires no archived evidence, signing identity or device data.

Work on the [proposed monitor binding](https://github.com/aurora-silicon/aurora-platform/pull/89)
still needs a reviewed call interface, exclusive SEP mailbox mediation and
a Linux guest driver. The guest currently retains mailbox and DMA access.
Exclusive key use, isolation, real event provenance, suspend and resume,
placement, and physical boot and refusal tests remain open.
