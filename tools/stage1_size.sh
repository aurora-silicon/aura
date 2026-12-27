#!/bin/sh
# SPDX-License-Identifier: MIT
#
# Link every Stage 1 flavour and the Linux ESP Stage 2 variants with one toolchain and check how much room
# each has left before the DCP log buffer (aura-raw.ld, tools/stage1_room.py). CI runs it with each
# distribution's toolchain (.github/workflows/stage1-size.yml):
#
#   tools/stage1_size.sh <label> [make arguments...]
#
# MAKE, NM and PYTHON pick the tools. Each build starts from make clean. A flavour fails when it
# does not link or has less headroom than its floor, and gets a warning below WARN bytes. The
# lab-only dev flavour with SECBOOT is reported but not required to fit. A Stage 1 also fails when
# it links code built into the ESP Stage 2 only, and the ESP Stage 2 when it does not.
set -u

label=$1
shift
MAKE=${MAKE:-make}
PYTHON=${PYTHON:-python3}
JOBS=${JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 2)}
WARN=${WARN:-8192}
# Built into the ESP Stage 2 only (ESP_STAGE2): a Stage 1 that links one of these fails, and so
# does an ESP Stage 2 that does not.
STAGE2_ONLY='dt_set_dcpext_handoff kboot_prepare_dt kboot_boot boot_storage_load rust_fill_gpu_initdata rust_usb4_router_uuid isp_init sio_setup_fwdata pcie_t6050_init hv_init dapf_init cpufreq_init t8152_usb_prep XzDecode gxf_init gl2_ftpm_blob_start'
# Linked into Stage 1 with STAGE1_DISPLAY=1 (default) and omitted with STAGE1_DISPLAY=0.
STAGE1_DISPLAY_SYMS='dcp_init atc_t8103_find_dp_port dptx_phy_init afk_init'
status=0

# check <name> <floor> <required> <stage1|stage1-nodisplay|esp-stage2> [make arguments...]
check() {
	name=$1 floor=$2 required=$3 stage=$4
	shift 4
	syms=
	for sym in $STAGE2_ONLY; do
		if [ "$stage" = esp-stage2 ]; then
			syms="$syms --require $sym"
		else
			syms="$syms --forbid $sym"
		fi
	done
	# The optional monitor must only appear in its own Stage 2 image.
	if [ "${name#esp-stage2-ptmon}" != "$name" ]; then
		syms="$syms --require gl2_ptmon_blob_start --require gl2_ptmon_reset_trampoline"
	else
		syms="$syms --forbid gl2_ptmon_blob_start --forbid gl2_ptmon_reset_trampoline"
	fi
	if [ "$stage" = stage1 ]; then
		syms="$syms --require dcp_init"
	elif [ "$stage" = stage1-nodisplay ]; then
		for sym in $STAGE1_DISPLAY_SYMS; do
			syms="$syms --forbid $sym"
		done
	fi
	$MAKE clean >/dev/null 2>&1
	log=stage1-size-$name.log
	if ! $MAKE -j"$JOBS" RELEASE=1 CHAINLOADING=1 "$@" >"$log" 2>&1; then
		echo "$label $name: does not link:"
		grep -E 'error|Error' "$log" | grep -v '^  CC' | head -5
		[ "$required" = yes ] && status=1
		return
	fi
	# shellcheck disable=SC2086 # $syms is a list of options
	if ! $PYTHON tools/stage1_room.py build/aura-raw.elf --label "$label $name" --min "$floor" \
		${NM:+--nm "$NM"} $syms; then
		[ "$required" = yes ] && status=1
	elif ! $PYTHON tools/stage1_room.py build/aura-raw.elf --min "$WARN" ${NM:+--nm "$NM"} \
		>/dev/null 2>&1; then
		# A GitHub Actions annotation; plain text elsewhere.
		echo "::warning::$label $name: headroom is below $WARN B"
	fi
}

# The Stage 1 that ships (dev flavour, STAGE1_DISPLAY=1 default on, no signature checks): fails
# below 4 KiB of headroom, and warns below WARN.
check stage1 4096 yes stage1 "$@"
# Optional headless Stage 1 (STAGE1_DISPLAY=0): adopts iBoot's framebuffer without DCP drivers.
check stage1-nodisplay 4096 yes stage1-nodisplay "$@" STAGE1_DISPLAY=0
# The secure flavour that aurora-secboot fills with the owner's key.
# Built with the test key: only the size matters here (distributions build in a key of their own).
check stage1-secure-audit 8192 yes stage1 "$@" SECBOOT=audit SECBOOT_FLAVOUR=secure SECBOOT_TEST_KEY=1
check stage1-secure-enforce 8192 yes stage1 "$@" SECBOOT=enforce SECBOOT_FLAVOUR=secure SECBOOT_TEST_KEY=1
# Lab builds: signature checks with the USB host windows kept.
check stage1-dev-audit 0 no stage1 "$@" SECBOOT=audit
# The Linux ESP Stage 2 that ships: it has the code Stage 1 has no room for, below the same limit.
check esp-stage2 4096 yes esp-stage2 "$@" ESP_STAGE2=1
check esp-stage2-ptmon 4096 yes esp-stage2 "$@" ESP_STAGE2=1 GL2_PTMON=1

# Exercise the combined footprint of the signature verifier and both GL2 images.
for mode in audit enforce; do
	check "esp-stage2-ptmon-$mode" 4096 yes esp-stage2 "$@" ESP_STAGE2=1 GL2_PTMON=1 \
		SECBOOT="$mode" SECBOOT_TEST_KEY=1
done

$MAKE clean >/dev/null 2>&1
exit $status
