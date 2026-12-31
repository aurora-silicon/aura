# SPDX-License-Identifier: MIT AND GPL-2.0-only
RUSTARCH ?= aarch64-unknown-none-softfloat
# Built-in boot logo. The stock logo is Aurora. A fork or distribution can link its own by
# putting <name>_48.bin, <name>_128.bin and <name>_256.bin (raw RGBA, see data/makelogo.py)
# in a directory and building with LOGO_DIR=<directory> BUILTIN_LOGO=<name>.
BUILTIN_LOGO ?= aurora
LOGO_DIR ?= data

ifneq ($(words $(wildcard $(LOGO_DIR)/$(BUILTIN_LOGO)_48.bin $(LOGO_DIR)/$(BUILTIN_LOGO)_128.bin $(LOGO_DIR)/$(BUILTIN_LOGO)_256.bin)),3)
$(error BUILTIN_LOGO assets $(LOGO_DIR)/$(BUILTIN_LOGO)_{48,128,256}.bin are missing)
endif

ifeq ($(shell uname),Darwin)
USE_CLANG ?= 1
$(info INFO: Building on Darwin)

ifeq ($(shell command -v llvm-config 2>/dev/null),)
BREW ?= $(shell command -v brew)
LLVMCONFIG ?= $(shell $(BREW) --prefix llvm)/bin/llvm-config
else
LLVMCONFIG ?= $(shell command -v llvm-config)
endif
TOOLCHAIN ?= $(shell $(LLVMCONFIG) --bindir)/
$(info INFO: Toolchain path: $(TOOLCHAIN))

ifeq ($(shell ls $(TOOLCHAIN)ld.lld 2>/dev/null),)
BREW ?= $(shell command -v brew)
LLDDIR ?= $(shell $(BREW) --prefix lld)/bin/
else
LLDDIR ?= $(TOOLCHAIN)
endif
ifneq ($(TOOLCHAIN),$(LLDDIR))
$(info INFO: LLD path: $(LLDDIR))
endif
endif

ifeq ($(shell uname -m),aarch64)
ARCH ?=
else
ARCH ?= aarch64-linux-gnu-
endif

ifeq ($(USE_CLANG),1)
CLANG_TARGET := $(if $(ARCH),--target=$(ARCH))
CC := $(TOOLCHAIN)clang $(CLANG_TARGET)
AS := $(TOOLCHAIN)clang $(CLANG_TARGET)
LD := $(LLDDIR)ld.lld
OBJCOPY := $(TOOLCHAIN)llvm-objcopy
OBJDUMP := $(TOOLCHAIN)llvm-objdump
CLANG_FORMAT ?= $(TOOLCHAIN)clang-format
EXTRA_CFLAGS ?=
else
CC := $(TOOLCHAIN)$(ARCH)gcc
AS := $(TOOLCHAIN)$(ARCH)gcc
LD := $(TOOLCHAIN)$(ARCH)ld
OBJCOPY := $(TOOLCHAIN)$(ARCH)objcopy
OBJDUMP := $(TOOLCHAIN)$(ARCH)objdump
CLANG_FORMAT ?= clang-format
EXTRA_CFLAGS ?= -Wstack-usage=2048
endif

ifeq ($(V),)
QUIET := @
else
ifeq ($(V),0)
QUIET := @
else
QUIET :=
endif
endif

# Keep boot images below the DCP log-buffer boundary enforced by aura-raw.ld.
# The ESP Stage 2 needs -Oz even when a build supplies -Os in EXTRA_CFLAGS.
BASE_CFLAGS := -Os -Wall -g -Wundef -Werror=strict-prototypes -fno-common -fno-PIE \
	-Werror=implicit-function-declaration -Werror=implicit-int \
	-Wsign-compare -Wunused-parameter -Wno-multichar \
	-ffreestanding -fpic -ffunction-sections -fdata-sections \
	-nostdinc -isystem $(shell $(CC) -print-file-name=include) -isystem sysinc \
	-Isrc -Isrc/hv \
	-fno-stack-protector -mstrict-align -march=armv8.2-a \
	$(EXTRA_CFLAGS) $(if $(filter 1,$(ESP_STAGE2)),-Oz)

CFG :=
# A dual-monitor ESP image does not fit below _file_limit with plain log
# strings, so pack them by default. A Clang build also omits loader frame
# pointers: with a secure-boot policy the image otherwise ends within a few
# hundred bytes of the next 16 KiB step. Without a policy it also folds
# identical functions whose addresses are insignificant. Resident objects have
# separate compile and link flags. Keep the existing build defaults for other
# toolchains, and the link defaults for secure images.
ifeq ($(ESP_STAGE2)$(GL2_PTMON)$(USE_CLANG),111)
BASE_CFLAGS += -fomit-frame-pointer
ifeq ($(filter audit enforce,$(SECBOOT)),)
GL2_LOADER_LDFLAGS := --icf=safe
endif
endif
ifeq ($(ESP_STAGE2),1)
PACK_LOGS ?= 1
endif
CFLAGS := $(BASE_CFLAGS) -mgeneral-regs-only

ifeq ($(PACK_LOGS),1)
CFG += PACK_LOGS
endif
ifeq ($(RELEASE),1)
CFG += RELEASE
endif

# Required for no_std + alloc for now
export RUSTC_BOOTSTRAP=1
# aura's Rust codegen comes from rust/Cargo.toml: opt-level "z" for aura's own crate and the
# signature code, so Stage 1 stays below the DCP log buffer (aura-raw.ld). A packager's
# RUSTFLAGS would override those profiles for this bare-metal image: rpmbuild's %build exports
# -Copt-level=3 -Cforce-frame-pointers=yes -Cdebuginfo=2, which grows Stage 1 by ~16 KiB and
# no longer links. Keep the environment's flags out of cargo.
unexport RUSTFLAGS CARGO_ENCODED_RUSTFLAGS CARGO_BUILD_RUSTFLAGS
RUST_LIB := librust.a
ifeq ($(BUILDSTD),1)
CARGO_FLAGS := -Z build-std=alloc,core
else
CARGO_FLAGS :=
endif

# Bring-up: skip MMU, MCC, AIC, SMP, PMGR, display and USB init and go
# straight to the proxy on the boot console. A BRINGUP build never hands
# off to a kernel payload (secondary CPUs are not started and carveouts are
# not unmapped): it prints why and stays in the proxy.
ifeq ($(BRINGUP),1)
CFG += BRINGUP
endif

# Proxy-only Stage 1 images can run headless. This selects display.c's existing
# NO_DISPLAY path without changing the default or any installed boot image.
ifeq ($(NO_DISPLAY),1)
CFG += NO_DISPLAY
endif

ifeq ($(CHAINLOADING),1)
CFG += CHAINLOADING
CARGO_FLAGS += --features chainload
endif

# Select an ESP-loaded image and omit the embedded Stage 1 configuration.
# Transport and handoff special cases remain scoped to their supported chips;
# the option does not imply hardware qualification on every platform.
ifeq ($(ESP_STAGE2),1)
ifneq ($(CHAINLOADING),1)
$(error ESP_STAGE2 requires CHAINLOADING=1 for boot=)
endif
CFG += ESP_STAGE2
# Save room in ESP Stage 2 when GNU ld 2.42 leaves the relocations unpacked.
export CARGO_PROFILE_RELEASE_LTO ?= fat
endif

# Signed payloads (docs/secure-boot.md): SECBOOT=audit checks and records, SECBOOT=enforce also
# refuses anything unverified. SECBOOT_PUBKEY is the raw 32-byte Ed25519 key built in; the
# default is the published TEST key, which proves nothing.
ifneq ($(filter audit enforce,$(SECBOOT)),)
CFG += SECBOOT_$(shell echo $(SECBOOT) | tr a-z A-Z)
endif
SECBOOT_TEST_PUBKEY := data/secboot/test-ed25519.pub
SECBOOT_PUBKEY ?= $(SECBOOT_TEST_PUBKEY)
# Anyone can sign with the test key (its private half is in data/secboot), so a build that
# enforces or is the secure flavour refuses it unless SECBOOT_TEST_KEY=1 says this is a test build.
# A stage that enforces (by its build, or by its key block at run time) runs what the test key
# signed only in such a test build.
ifeq ($(SECBOOT_TEST_KEY),1)
ifneq ($(filter audit enforce,$(SECBOOT)),)
CFG += SECBOOT_ALLOW_TEST_KEY
endif
endif
ifneq ($(filter enforce,$(SECBOOT))$(filter secure,$(SECBOOT_FLAVOUR)),)
ifneq ($(SECBOOT_TEST_KEY),1)
ifeq ($(shell cmp -s $(SECBOOT_PUBKEY) $(SECBOOT_TEST_PUBKEY) && echo same),same)
$(error SECBOOT=enforce or SECBOOT_FLAVOUR=secure needs SECBOOT_PUBKEY=<your key>: $(SECBOOT_PUBKEY) is the published test key (SECBOOT_TEST_KEY=1 builds with it anyway, for tests))
endif
endif
endif
# SECBOOT_FLAVOUR=dev (default) keeps the USB host windows someone asks for (aura-proxy, the
# configured window, DebugUSB) unless the stage enforces; SECBOOT_FLAVOUR=secure never opens one and
# needs SECBOOT.
SECBOOT_FLAVOUR ?= dev
ifeq ($(SECBOOT_FLAVOUR),secure)
ifeq ($(filter audit enforce,$(SECBOOT)),)
$(error SECBOOT_FLAVOUR=secure needs SECBOOT=audit or SECBOOT=enforce)
endif
ifeq ($(DEBUGUSB_PROXY),1)
$(error SECBOOT_FLAVOUR=secure cannot have DEBUGUSB_PROXY=1)
endif
CFG += SECBOOT_SECURE_FLAVOUR
else ifneq ($(SECBOOT_FLAVOUR),dev)
$(error SECBOOT_FLAVOUR must be dev or secure)
endif

# Lab Stage 1 builds only: also give the proxy to a USB host nobody asked for, in the recovery
# window after a failed boot and when no payload starts or a hand-off fails (docs/secure-boot.md).
# Without it a Stage 1 reboots instead.
ifeq ($(LAB_PROXY),1)
ifeq ($(SECBOOT_FLAVOUR),secure)
$(error SECBOOT_FLAVOUR=secure cannot have LAB_PROXY=1)
endif
CFG += LAB_PROXY
endif

# Development builds only: a boot started by a VDM `reboot debugusb` with a host reading the
# DockChannel console opens the same 15 s proxy window as an aura-proxy request.
ifeq ($(DEBUGUSB_PROXY),1)
CFG += DEBUGUSB_PROXY
endif

# Development builds only: run macOS's stock SPTM, secure kernel and XNU as a FEAT_NV2
# guest on T8140 (docs/sptm-nv2-virt.md). The image must stay at stage 1's base.
ifeq ($(SPTM_VIRT),1)
ifneq ($(CHAINLOADING),1)
$(error SPTM_VIRT requires CHAINLOADING=1)
endif
CFG += SPTM_VIRT
# Log the first FEAT_NV2 guest entries and exits.
ifeq ($(NV2_TRACE),1)
CFG += NV2_TRACE
endif
ifeq ($(NV2_TRACE_PRINT),1)
CFG += NV2_TRACE_PRINT
endif
endif

# Development builds only: the SPTM-virt guest's kernel controls aura's stage-2 MMIO trace
# through an HVC (src/sptm_virt_ctl.c, src/auractl_abi.h, docs/auractl.md). Never in Stage 1.
ifeq ($(AURACTL),1)
ifneq ($(SPTM_VIRT),1)
$(error AURACTL requires SPTM_VIRT=1)
endif
CFG += AURACTL
endif


# Trace builds only: an ESP Stage 2 that boots macOS under SPTM-virt from files on the ESP (the
# macos= line, src/sptm_virt_esp.c, tools/esp-macos) instead of a Linux boot= or chainload=.
ifeq ($(SPTM_VIRT_ESP),1)
ifneq ($(ESP_STAGE2)$(SPTM_VIRT),11)
$(error SPTM_VIRT_ESP requires ESP_STAGE2=1 and SPTM_VIRT=1)
endif
CFG += SPTM_VIRT_ESP
CARGO_FLAGS += --features sptm_virt_esp
endif

# Development option (default off): enable the GL2 page-table monitor
# boot-time loader and locked-RVBAR reset handoff when aura-ptmon is also
# passed on the boot command line or selected via ptmon= / GL2_PTMON_DEFAULT.
# Stage 2 only.
ifeq ($(GL2_PTMON),1)
CFG += GL2_PTMON
GL2_PTMON_DEFAULT ?= off
GL2_PTMON_DEFAULT_VAL := $(strip $(GL2_PTMON_DEFAULT))
ifeq ($(GL2_PTMON_DEFAULT_VAL),off)
else ifeq ($(GL2_PTMON_DEFAULT_VAL),regs)
CFG += GL2_PTMON_DEFAULT_REGS
else ifeq ($(GL2_PTMON_DEFAULT_VAL),full)
CFG += GL2_PTMON_DEFAULT_FULL
else
$(error GL2_PTMON_DEFAULT must be off, regs, or full)
endif
endif

# Shipped Stage 1 (CHAINLOADING=1 without ESP_STAGE2=1 or SPTM_VIRT=1): storage, debug-USB proxy,
# boot watchdog, chainload, and display bring-up. Linux OS handoff (kboot, FDT, GPU/ISP/SIO/SEP,
# PCIe FDT/T6050, boot=, mitigations, cpufreq, T8152 Linux prep), HV, DAPF, GXF, and XZ stay in
# Stage 2 and development builds so firmware updates rarely require a Stage 1 re-enrol.
ifeq ($(CHAINLOADING),1)
ifneq ($(ESP_STAGE2),1)
ifneq ($(SPTM_VIRT),1)
STAGE1_BUILD := 1
CFG += STAGE1
endif
endif
ifneq ($(STAGE1_BUILD),1)
CARGO_FLAGS += --features esp_log
# direct_boot= loads a kernel from the ESP. The image with the GL2 monitor and a
# secure-boot policy has no room for it below _file_limit; such an image falls
# back to its embedded payload. Enforce refuses these unsigned files in any case.
DIRECT_BOOT ?= $(if $(and $(filter 1,$(GL2_PTMON)),$(filter audit enforce,$(SECBOOT))),0,1)
ifeq ($(DIRECT_BOOT),1)
CARGO_FLAGS += --features direct_boot
else
CFG += NO_DIRECT_BOOT
endif
endif
endif

# Stage 1 DCP/display bring-up (e.g. Mac mini / Mac Studio desktops where iBoot does not
# initialize a framebuffer). Default ON fleet-wide; pass STAGE1_DISPLAY=0 for a headless Stage 1
# that adopts an existing iBoot framebuffer (laptops) without linking DCP/DPTX drivers.
STAGE1_DISPLAY ?= 1
STAGE1_DISPLAY_VAL := $(strip $(STAGE1_DISPLAY))
ifneq ($(STAGE1_DISPLAY_VAL),0)
ifneq ($(STAGE1_DISPLAY_VAL),1)
$(error STAGE1_DISPLAY must be 0 or 1)
endif
endif
ifeq ($(STAGE1_BUILD),1)
ifeq ($(NO_DISPLAY),1)
ifeq ($(origin STAGE1_DISPLAY),command line)
ifeq ($(STAGE1_DISPLAY_VAL),1)
$(error STAGE1_DISPLAY=1 and NO_DISPLAY=1 are mutually exclusive)
endif
endif
STAGE1_HEADLESS := 1
else ifeq ($(STAGE1_DISPLAY_VAL),0)
STAGE1_HEADLESS := 1
CFG += NO_DISPLAY
endif
endif

LDFLAGS := -EL -maarch64elf --no-undefined -X -Bsymbolic \
	-z notext --no-apply-dynamic-relocs --orphan-handling=warn \
	-z nocopyreloc -z pack-relative-relocs --build-id=sha1 --gc-sections -pie $(GL2_LOADER_LDFLAGS)

MINILZLIB_OBJECTS := $(patsubst %,minilzlib/%, \
	dictbuf.o inputbuf.o lzma2dec.o lzmadec.o rangedec.o xzstream.o)

TINF_OBJECTS := $(patsubst %,tinf/%, \
	adler32.o crc32.o tinfgzip.o tinflate.o tinfzlib.o)

DLMALLOC_OBJECTS := dlmalloc/malloc.o

LIBFDT_OBJECTS := $(patsubst %,libfdt/%, \
	fdt_addresses.o fdt_check.o fdt_empty_tree.o fdt_ro.o fdt_rw.o fdt_strerror.o fdt_sw.o \
	fdt_wip.o fdt.o)

CHICKENS_OBJECTS := $(patsubst %,chickens/%, \
	avalanche.o \
	blizzard.o \
	cyclone_typhoon.o \
	everest.o \
	firestorm.o \
	hurricane_zephyr.o \
	icestorm.o \
	monsoon_mistral.o \
	sawtooth.o \
	twister.o)

DCP_OBJECTS := $(patsubst %,dcp/%, \
	atc_phy.o \
	atc_phy_t8103.o \
	dpav_ep.o \
	dptx_phy.o \
	dptx_port_ep.o \
	parser.o \
	system_ep.o \
	t6050_dptx.o)

HV_OBJECTS := $(patsubst %,hv/%, \
	hv.o \
	hv_aic.o \
	hv_asm.o \
	hv_exc.o \
	hv_sprr.o \
	hv_virtio.o \
	hv_vm.o \
	hv_vuart.o \
	hv_wdt.o)

KBOOT_OBJECTS := \
	kboot.o kboot_atc.o kboot_audio.o kboot_mte.o kboot_gpu_t8122.o kboot_gpu_t8122_power.o kboot_pmp.o kboot_pmp_t8122.o \
	kboot_t6020_compat.o kboot_t8132.o kboot_legacy.o \
	kboot_display_handoff.o kboot_display_routes.o kboot_display_facts.o kboot_display_t8142.o kboot_gpu26.o kboot_gpu_t6031.o kboot_t6031.o

OBJECTS := \
	adt.o \
	adt_gpio.o \
	aic.o \
	asc.o \
	$(BUILTIN_LOGO)_48.o $(BUILTIN_LOGO)_128.o $(BUILTIN_LOGO)_256.o \
	chainload.o \
	chainload_asm.o \
	chickens.o \
	dart.o \
	debugport.o \
	display.o \
	dockchannel_uart.o \
	exception.o exception_asm.o \
	fb.o font.o font_retina.o \
	firmware.o \
	heapblock.o \
	i2c.o \
	iodev.o \
	iova.o \
	main.o boot_options.o \
	mcc.o \
	memory.o memory_asm.o \
	nvme.o \
	payload.o \
	pcie.o \
	pmgr.o \
	proxy.o \
	ringbuffer.o \
	rtkit.o \
	sart.o \
	secboot.o \
	stage1_config.o \
	stage1_proxy.o \
	ctxr_exec.o \
	smp.o \
	spmi.o pmu_counter.o proxy_fallback.o \
	start.o \
	startup.o \
	string.o \
	tunables.o tunables_static.o \
	tps6598x.o tps6598x_command_core.o \
	uart.o \
	uartproxy.o \
	usb.o usb_t8152.o usb_dwc3.o usb_dwc3_hs.o usb_dwc3_ss.o usb_dwc3_retain.o usb_cdc.o usb_cdc_atc.o usb_cdc_bulk.o usb_cdc_ss_desc.o usb_cdc_state.o \
	utils.o utils_asm.o \
	vsprintf.o \
	wdt.o \
	$(CHICKENS_OBJECTS) \
	$(TINF_OBJECTS) $(DLMALLOC_OBJECTS)

ifneq ($(STAGE1_HEADLESS),1)
OBJECTS += \
	ace3.o \
	afk.o \
	atc_fuses_t8103.o \
	dcp.o \
	dcp_iboot.o \
	display_route.o \
	smc.o \
	$(DCP_OBJECTS)
endif

ifneq ($(STAGE1_BUILD),1)
OBJECTS += \
	boot_storage.o \
	boot_spec.o \
	clk.o \
	cpufreq.o \
	dapf.o \
	devicetree.o \
	fdt_disable.o \
	gl2_ftpm_blob.o \
	gl2_ftpm_loader.o \
	gxf.o gxf_asm.o \
	isp.o \
	bringup_t8152.o \
	mitigations.o \
	pcie_t8142.o pcie_fdt.o pcie_t6050.o \
	sep.o \
	sio.o \
	$(KBOOT_OBJECTS) \
	$(HV_OBJECTS) \
	$(MINILZLIB_OBJECTS) $(LIBFDT_OBJECTS)
endif

ifeq ($(ESP_STAGE2),1)
OBJECTS += sep_csr.o sep_xarm.o
endif
ifeq ($(SPTM_VIRT),1)
OBJECTS += nv2.o nv2_asm.o sptm_virt.o sptm_virt_cl4.o sptm_virt_gl.o sptm_virt_s2.o sptm_virt_s2r.o sptm_virt_s2r_soc.o sptm_virt_gpu.o sptm_virt_sep.o s2r_dcp_pkt.o
endif
ifeq ($(AURACTL),1)
OBJECTS += sptm_virt_ctl.o
endif
ifeq ($(SPTM_VIRT_ESP),1)
OBJECTS += sptm_virt_esp.o sptm_virt_esp_plan.o sha256.o
endif
ifeq ($(GL2_PTMON),1)
ifeq ($(STAGE1_BUILD),1)
$(error GL2_PTMON requires a Stage 2 build (ESP_STAGE2=1))
endif
OBJECTS += gl2_pt_loader_core.o gl2_pt_dt.o gl2_ptmon_blob.o
endif

ifeq ($(STAGE1_BUILD),1)
FP_OBJECTS :=
else
FP_OBJECTS := \
	kboot_gpu.o kboot_gpu_t8152.o kboot_gpu_m4.o \
	math/expf.o \
	math/exp2f_data.o \
	math/powf.o \
	math/powf_data.o
endif

BUILD_OBJS := $(patsubst %,build/%,$(OBJECTS))
BUILD_FP_OBJS := $(patsubst %,build/%,$(FP_OBJECTS))
BUILD_RUST_LIB := $(patsubst %,build/%,$(RUST_LIB))
BUILD_ALL_OBJS := $(BUILD_OBJS) $(BUILD_FP_OBJS) $(BUILD_RUST_LIB)
NAME := aura
TARGET := aura.macho
TARGET_RAW := aura.bin

DEPDIR := build/.deps

.PHONY: all clean format invoke_cc always_rebuild
all: build/$(TARGET) build/$(TARGET_RAW) build/$(NAME)-boot.macho verify-logo
.PHONY: verify-logo
verify-logo: build/$(TARGET_RAW)
	$(QUIET)python3 tools/verify_builtin_logo.py $< $(BUILTIN_LOGO) --logo-dir $(LOGO_DIR)
clean:
	rm -rf build/* build/.deps
format:
	$(CLANG_FORMAT) -i src/*.c src/*.inc src/chickens/*.c src/dcp/*.c src/hv/*.c src/math/*.c src/*.h src/dcp/*.h src/hv/*.h src/math/*.h sysinc/*.h
format-check:
	$(CLANG_FORMAT) --dry-run --Werror src/*.c src/*.inc src/chickens/*.c src/dcp/*.c src/hv/*.c src/math/*.c src/*.h src/dcp/*.h src/hv/*.h src/math/*.h sysinc/*.h
rustfmt:
	cd rust && cargo fmt
rustfmt-check:
	cd rust && cargo fmt --check

build/$(RUST_LIB): src/../build/build_cfg.h rust/src/*.rs rust/src/gpu/*.rs rust/src/gpu/hw/*.rs rust/Cargo.toml rust/Cargo.lock
	$(QUIET)echo "  RS    $@"
	$(QUIET)mkdir -p $(DEPDIR)
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)cargo build $(CARGO_FLAGS) --target $(RUSTARCH) --lib --release --manifest-path rust/Cargo.toml --target-dir build
	$(QUIET)cp "build/$(RUSTARCH)/release/${RUST_LIB}" "$@"

build/%.o: src/%.S src/../build/build_cfg.h
	$(QUIET)echo "  AS    $@"
	$(QUIET)mkdir -p $(DEPDIR)
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)$(AS) -c $(BASE_CFLAGS) -MMD -MF $(DEPDIR)/$(*F).d -MQ "$@" -MP -o $@ $<

GL2_FTPM_CFLAGS := -Oz -Wall -Wundef -Werror=strict-prototypes -fno-common -fPIC \
	-ffreestanding -fno-builtin -fno-stack-protector -mstrict-align -march=armv8.2-a \
	-mgeneral-regs-only -nostdinc -isystem $(shell $(CC) -print-file-name=include) \
	-isystem sysinc -Isrc

# The GL2 page-table monitor core (gl2_pt_core.o) runs on every page-table
# update and guest world switch and lives outside the vital Stage 2 prefix
# (64 KiB CODE window). Compile gl2_pt_core.o with -Os (and -mno-outline on
# Clang so hot paths avoid OUTLINED_FUNCTION_* stubs), while keeping
# gl2_ptmon_core.o (which also hosts fTPM P-256 attestation), gl2_pt_insn_scan.o,
# and gl2_pt_loader_core.o at -Oz so gl2_ptmon_blob.bin fits the 64 KiB cap.
GL2_PTMON_OPT_CFLAGS := $(filter-out -Oz,$(GL2_FTPM_CFLAGS)) -Os \
	$(if $(filter 1,$(USE_CLANG)),-mno-outline)
GL2_PTMON_MAX_STACK ?= 3072
GL2_PTMON_MAX_PT_STACK ?= 2048

build/gl2_ftpm_entry.o: src/gl2_ftpm_entry.S src/gl2_ftpm_abi.h
	$(QUIET)echo "  AS    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(AS) -c $(GL2_FTPM_CFLAGS) -o $@ $<

build/gl2_ftpm_core.o: src/gl2_ftpm_core.c src/gl2_ftpm_sso.h src/gl2_ftpm_abi.h src/gl2_ftpm_sha256.h src/gl2_ftpm_p256.h src/gl2_ftpm_ak.h Makefile
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(GL2_FTPM_CFLAGS) -fstack-usage -o $@ $<

build/gl2_ftpm_blob.elf: build/gl2_ftpm_entry.o build/gl2_ftpm_core.o src/gl2_ftpm.ld tools/gl2_ptmon_stack_check.py
	$(QUIET)echo "  LD    $@"
	$(QUIET)$(LD) -EL -maarch64elf -T src/gl2_ftpm.ld --no-undefined -o $@ build/gl2_ftpm_entry.o build/gl2_ftpm_core.o
	$(QUIET)python3 tools/gl2_ptmon_stack_check.py --standalone --elf $@ --objdump $(OBJDUMP) --max-bytes $(GL2_PTMON_MAX_STACK) build/gl2_ftpm_core.su

build/gl2_ftpm_blob.bin: build/gl2_ftpm_blob.elf
	$(QUIET)echo "  BIN   $@"
	$(QUIET)$(OBJCOPY) -O binary --strip-debug $< $@

build/gl2_ftpm_blob.bin.gz: build/gl2_ftpm_blob.bin
	$(QUIET)echo "  GZIP  $@"
	$(QUIET)gzip -9 -n -c $< > $@

build/gl2_ftpm_blob.o: build/gl2_ftpm_blob.bin.gz

build/gl2_ptmon_entry.o: src/gl2_ftpm_entry.S src/gl2_ftpm_abi.h
	$(QUIET)echo "  AS    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(AS) -c $(GL2_FTPM_CFLAGS) -DGL2_PTMON_BLOB -o $@ $<

build/gl2_ptmon_core.o: src/gl2_ftpm_core.c src/gl2_ftpm_sso.h src/gl2_ftpm_abi.h src/gl2_ftpm_sha256.h src/gl2_ftpm_p256.h src/gl2_ftpm_ak.h src/gl2_pt_core.h src/gl2_pt_dma.h src/gl2_ptmon_abi.h src/gl2_pt_insn_scan.h Makefile
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(GL2_FTPM_CFLAGS) -fstack-usage -DGL2_PTMON_BLOB -o $@ $<

build/gl2_pt_core.o: src/gl2_pt_core.c src/gl2_pt_core.h src/gl2_pt_dma.h src/gl2_ptmon_abi.h src/gl2_pt_insn_scan.h Makefile
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(GL2_PTMON_OPT_CFLAGS) -fstack-usage -o $@ $<

# Pass -mno-outline on Clang so gl2_pt_dma.o does not gain a cross-function OUTLINED_FUNCTION_* edge into fTPM SHA-256 on the static PT stack check.
build/gl2_pt_dma.o: src/gl2_pt_dma.c src/gl2_pt_dma.h src/gl2_pt_core.h src/gl2_ptmon_abi.h Makefile
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(GL2_FTPM_CFLAGS) $(if $(filter 1,$(USE_CLANG)),-mno-outline) -fstack-usage -o $@ $<

build/gl2_pt_insn_scan.o: src/gl2_pt_insn_scan.c src/gl2_pt_insn_scan.h src/gl2_ptmon_abi.h Makefile
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(GL2_FTPM_CFLAGS) -fstack-usage -o $@ $<

build/gl2_pt_loader_core.o: src/gl2_pt_core.c src/gl2_pt_core.h src/gl2_ptmon_abi.h src/../build/build_cfg.h
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p build
	$(QUIET)$(CC) -c $(CFLAGS) -Oz -DGL2_PT_LOADER -o $@ $<

build/gl2_ptmon_blob.elf: build/gl2_ptmon_entry.o build/gl2_ptmon_core.o build/gl2_pt_core.o build/gl2_pt_dma.o build/gl2_pt_insn_scan.o src/gl2_ftpm.ld tools/gl2_ptmon_stack_check.py
	$(QUIET)echo "  LD    $@"
	$(QUIET)$(LD) -EL -maarch64elf -T src/gl2_ftpm.ld --no-undefined -o $@ build/gl2_ptmon_entry.o build/gl2_ptmon_core.o build/gl2_pt_core.o build/gl2_pt_dma.o build/gl2_pt_insn_scan.o
	$(QUIET)python3 tools/gl2_ptmon_stack_check.py --elf $@ --objdump $(OBJDUMP) --max-bytes $(GL2_PTMON_MAX_STACK) --max-pt-bytes $(GL2_PTMON_MAX_PT_STACK) build/gl2_ptmon_core.su build/gl2_pt_core.su build/gl2_pt_dma.su build/gl2_pt_insn_scan.su

build/gl2_ptmon_blob.bin: build/gl2_ptmon_blob.elf
	$(QUIET)echo "  BIN   $@"
	$(QUIET)$(OBJCOPY) -O binary --strip-debug $< $@

build/gl2_ptmon_blob_hash.h: build/gl2_ptmon_blob.bin
	$(QUIET)echo "  HASH  $@"
	$(QUIET)python3 -c 'import hashlib, pathlib, sys; d = pathlib.Path(sys.argv[1]).read_bytes(); h = hashlib.sha256(d).digest(); out = ["/* Generated from " + sys.argv[1] + " */", "#ifndef __GL2_PTMON_BLOB_HASH_H__", "#define __GL2_PTMON_BLOB_HASH_H__", f"#define GL2_PTMON_BLOB_SIZE {len(d)}U", "static const uint8_t gl2_ptmon_blob_sha256[32] = {"] + ["\t" + ", ".join(f"0x{b:02x}U" for b in h[i:i+8]) + "," for i in range(0, 32, 8)] + ["};", "#endif"]; pathlib.Path(sys.argv[2]).write_text("\n".join(out) + "\n")' $< $@

build/gl2_ptmon_blob.o: build/gl2_ptmon_blob.bin

ifeq ($(GL2_PTMON),1)
build/gl2_ftpm_loader.o: build/gl2_ptmon_blob_hash.h
ifeq ($(PACK_LOGS),1)
build/gl2_ftpm_loader.i: build/gl2_ptmon_blob_hash.h
endif
endif

# Size matters more than speed in these, for the room below _file_limit (aura-raw.ld).
# The virtualized SPTM's objects are a development tool.
build/sptm_virt.o: CFLAGS += -Oz
build/sptm_virt_%.o: CFLAGS += -Oz
build/gl2_ftpm_loader.o: CFLAGS += -Oz
# Run-once OS handoff code. kboot_gpu.o, kboot_gpu_t8152.o and kboot_gpu_m4.o use BASE_CFLAGS.
build/kboot.o: CFLAGS += -Oz
build/kboot_%.o: CFLAGS += -Oz
build/kboot_%.o: BASE_CFLAGS += -Oz

ifeq ($(PACK_LOGS),1)
ifneq ($(ESP_STAGE2),1)
$(error PACK_LOGS needs ESP_STAGE2=1)
endif
build/sptm_virt.i: CFLAGS += -Oz
build/sptm_virt_%.i: CFLAGS += -Oz
build/kboot.i: CFLAGS += -Oz
build/kboot_%.i: CFLAGS += -Oz
build/kboot_%.i: BASE_CFLAGS += -Oz
# Use one dictionary for the selected C sources. The decoder and its caller
# in utils.c must be compiled after the dictionary has been generated.
pack_objects := $(filter-out build/utils.o,$(sort \
    $(foreach o,$(BUILD_OBJS) $(BUILD_FP_OBJS),$(if $(wildcard $(o:build/%.o=src/%.c)),$(o)))))
pack_inputs := $(pack_objects:.o=.i)
pack_flags = $(if $(filter $(@:.i=.o),$(BUILD_FP_OBJS)),$(BASE_CFLAGS),$(CFLAGS))

# Check the format and arguments before replacing any literals. Keep the
# object dependency on build_cfg.h when the next build turns packing off.
$(pack_inputs): build/%.i: src/%.c build-tag build-cfg Makefile src/../build/build_cfg.h
	$(QUIET)mkdir -p $(@D) $(DEPDIR)
	$(QUIET)$(CC) $(pack_flags) -Werror=format -fsyntax-only $<
	$(QUIET)$(CC) $(pack_flags) -E -MMD -MF $(DEPDIR)/$(*F).d -MQ "$@" -MP -o $@ $<
	$(QUIET)echo "$(@:.i=.o): src/../build/build_cfg.h" >> $(DEPDIR)/$(*F).d

build/log_table.h $(pack_inputs:.i=.packed.i) &: $(pack_inputs) tools/pack_logs.py
	$(QUIET)python3 tools/pack_logs.py build/log_table.h $(pack_inputs)

build/utils.o: build/log_table.h src/log_print.h src/log_decode.h
build/utils.o: private CFLAGS += -include src/log_print.h
$(pack_objects): build/%.o: build/%.packed.i build/log_table.h
	$(QUIET)$(CC) $(pack_flags) $(if $(filter 1,$(USE_CLANG)),-Qunused-arguments) \
		-c -x cpp-output $< -o $@
else
$(BUILD_FP_OBJS): build/%.o: src/%.c build-tag build-cfg
	$(QUIET)echo "  CC FP $@"
	$(QUIET)mkdir -p $(DEPDIR)
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)$(CC) -c $(BASE_CFLAGS) -MMD -MF $(DEPDIR)/$(*F).d -MQ "$@" -MP -o $@ $<

endif

build/%.o: src/%.c build-tag build-cfg
	$(QUIET)echo "  CC    $@"
	$(QUIET)mkdir -p $(DEPDIR)
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)$(CC) -c $(CFLAGS) -MMD -MF $(DEPDIR)/$(*F).d -MQ "$@" -MP -o $@ $<

ifeq ($(ESP_STAGE2),1)
$(BUILD_ALL_OBJS): Makefile
endif

# special target for usage by aura.loadobjs
invoke_cc:
	$(QUIET)$(CC) -c $(CFLAGS) -Isrc -Isrc/hv -o $(OBJFILE) $(CFILE)

build/$(NAME).elf: $(BUILD_ALL_OBJS) aura.ld
	$(QUIET)echo "  LD    $@"
	$(QUIET)$(LD) -T aura.ld $(LDFLAGS) -o $@ $(BUILD_ALL_OBJS)

build/$(NAME)-raw.elf: $(BUILD_ALL_OBJS) aura-raw.ld
	$(QUIET)echo "  LDRAW $@"
	$(QUIET)$(LD) -T aura-raw.ld $(LDFLAGS) -o $@ $(BUILD_ALL_OBJS)

build/$(NAME).macho: build/$(NAME).elf
	$(QUIET)echo "  MACHO $@"
	$(QUIET)$(OBJCOPY) -O binary --strip-debug $< $@

# The raw image as a Mach-O boot object for kmutil configure-boot without --raw. It has no
# __TEXT_BOOT_EXEC, so iBoot enters it directly instead of starting SPTM (docs/macho-boot-object.md).
build/$(NAME)-boot.macho: build/$(TARGET_RAW) tools/macho_boot_object.py
	$(QUIET)python3 tools/macho_boot_object.py $< $@

ifeq ($(LOGO),)
build/$(NAME).bin: build/$(NAME)-raw.elf
	$(QUIET)echo "  RAW   $@"
	$(QUIET)$(OBJCOPY) -O binary --strip-debug $< $@

else
build/$(NAME)-payload-base.bin: build/$(NAME)-raw.elf
	$(QUIET)echo "  RAW   $@"
	$(QUIET)$(OBJCOPY) -O binary --strip-debug $< $@

build/$(NAME).bin: build/$(NAME)-payload-base.bin build/$(LOGO).logo
	$(QUIET)echo "  RAW   $@"
	$(QUIET)cat $^ > $@
endif

.INTERMEDIATE: build-tag build-cfg
build-tag src/../build/build_tag.h &:
	$(QUIET)mkdir -p build
	$(QUIET)./version.sh > build/build_tag.tmp
	$(QUIET)cmp -s build/build_tag.h build/build_tag.tmp 2>/dev/null || \
	( mv -f build/build_tag.tmp build/build_tag.h && echo "  TAG   build/build_tag.h" )

build-cfg src/../build/build_cfg.h &:
	$(QUIET)mkdir -p build
	$(QUIET)python3 tools/secboot_sign.py c-header $(SECBOOT_PUBKEY) --test-pub $(SECBOOT_TEST_PUBKEY) > build/secboot_key.tmp
	$(QUIET)cmp -s build/secboot_key.h build/secboot_key.tmp 2>/dev/null || \
	( mv -f build/secboot_key.tmp build/secboot_key.h && echo "  KEY   build/secboot_key.h" )
	$(QUIET)python3 tools/execute_window.py c-header > build/execute_window.tmp
	$(QUIET)cmp -s build/execute_window.h build/execute_window.tmp 2>/dev/null || \
	( mv -f build/execute_window.tmp build/execute_window.h && echo "  XWIN  build/execute_window.h" )
	$(QUIET)for i in $(CFG); do echo "#define $$i"; done > build/build_cfg.tmp
	$(QUIET)echo "#define BUILTIN_LOGO $(BUILTIN_LOGO)" >> build/build_cfg.tmp
	$(QUIET)cmp -s build/build_cfg.h build/build_cfg.tmp 2>/dev/null || \
	( mv -f build/build_cfg.tmp build/build_cfg.h && echo "  CFG   build/build_cfg.h" )

# The built-in boot logos are linked gzip-compressed; fb.c inflates them on first use.
# They are only read, so they go in .rodata. aura-raw.ld links them with the fonts past
# _file_vital_end instead, where the DCP log buffer may overwrite them: fb.c then finds a bad gzip
# CRC and leaves the logo blank.
LOGO_OBJCOPY_FLAGS := --rename-section .data=.rodata,alloc,load,readonly,data,contents
build/$(BUILTIN_LOGO)_%.bin.gz: $(LOGO_DIR)/$(BUILTIN_LOGO)_%.bin
	$(QUIET)echo "  GZIP  $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)gzip -9 -n -c $< > $@

build/$(BUILTIN_LOGO)_%.o: build/$(BUILTIN_LOGO)_%.bin.gz
	$(QUIET)echo "  BIN   $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)$(OBJCOPY) -I binary -B aarch64 -O elf64-littleaarch64 $(LOGO_OBJCOPY_FLAGS) $< $@

build/%.bin: data/%.bin
	$(QUIET)echo "  IMG   $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)cp $< $@

build/%.o: build/%.bin
	$(QUIET)echo "  BIN   $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)$(OBJCOPY) -I binary -B aarch64 -O elf64-littleaarch64 $< $@

build/%.bin: font/%.bin
	$(QUIET)echo "  CP    $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)cp $< $@

build/%.rgba: data/%.png
	$(eval SIZE := $(lastword $(subst _, ,$*)))
	$(QUIET)echo "  MAGIC $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)magick $< -background black -flatten -depth 8 -crop $(SIZE)x$(SIZE) -resize $(SIZE)x$(SIZE) rgba:$@

build/%.logo: build/%_256.rgba build/%_128.rgba
	$(QUIET)echo "  PAYLOAD $@"
	$(QUIET)mkdir -p "$(dir $@)"
	$(QUIET)echo -n "aura_logo_256128" > $@
	$(QUIET)cat $^ >> $@

-include $(DEPDIR)/*
