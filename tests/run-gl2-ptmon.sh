#!/bin/sh
# Host check of the GL2 page-table monitor validation core (src/gl2_pt_core.c).
#
#   sh tests/run-gl2-ptmon.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -pthread -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -DGL2_PT_HOST -Isrc"
libfdt_cflags="-std=gnu11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -Isrc"
libfdt_objs=""
for f in fdt fdt_ro fdt_rw fdt_wip fdt_sw fdt_empty_tree fdt_strerror fdt_check fdt_addresses; do
    ${CC:-cc} $libfdt_cflags -c "src/libfdt/$f.c" -o "$tmp/$f.o"
    libfdt_objs="$libfdt_objs $tmp/$f.o"
done
${CC:-cc} $cflags tests/gl2_ptmon_host.c src/gl2_pt_core.c src/gl2_pt_dma.c src/gl2_pt_hib.c src/gl2_pt_insn_scan.c src/gl2_pt_dt.c src/boot_options.c $libfdt_objs -o "$tmp/gl2-ptmon-host"
"$tmp/gl2-ptmon-host"
cat > "$tmp/ptmon_default_test.c" <<'EOF'
#include <assert.h>
#include "boot_options.h"

int main(void)
{
#if defined(GL2_PTMON_DEFAULT_FULL)
	assert(aura_ptmon_default_mode() == AURA_PTMON_FULL);
	boot_options_init_ptmon("quiet", 6);
	assert(aura_ptmon_mode() == AURA_PTMON_FULL && aura_ptmon_enabled());
	assert(!aura_ptmon_cmdline_invalid());

	/* Payload variable overrides build-time default */
	assert(boot_options_set_ptmon_var("off"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());
	assert(boot_options_set_ptmon_var("regs"));
	assert(aura_ptmon_mode() == AURA_PTMON_REGS && aura_ptmon_enabled());

	/* Emergency iBoot command-line override always wins over default and payload */
	boot_options_init_ptmon("aura-ptmon=off", 15);
	assert(!aura_ptmon_cmdline_invalid());
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());
	assert(boot_options_set_ptmon_var("full"));
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());

	boot_options_init_ptmon("aura-ptmon=regs", 16);
	assert(aura_ptmon_mode() == AURA_PTMON_REGS);

	/* Invalid command-line value fails safe to OFF even when default is FULL */
	boot_options_init_ptmon("aura-ptmon=bogus", 17);
	assert(aura_ptmon_cmdline_invalid());
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());
#elif defined(GL2_PTMON_DEFAULT_REGS)
	assert(aura_ptmon_default_mode() == AURA_PTMON_REGS);
	boot_options_init_ptmon("quiet", 6);
	assert(aura_ptmon_mode() == AURA_PTMON_REGS && aura_ptmon_enabled());
	assert(boot_options_set_ptmon_var("full"));
	assert(aura_ptmon_mode() == AURA_PTMON_FULL);
	boot_options_init_ptmon("aura-ptmon=off", 15);
	assert(aura_ptmon_mode() == AURA_PTMON_OFF && !aura_ptmon_enabled());
#else
	#error "expected GL2_PTMON_DEFAULT_FULL or GL2_PTMON_DEFAULT_REGS"
#endif
	return 0;
}
EOF
${CC:-cc} $cflags -DGL2_PTMON_DEFAULT_FULL "$tmp/ptmon_default_test.c" src/boot_options.c -o "$tmp/ptmon-default-full"
"$tmp/ptmon-default-full"
${CC:-cc} $cflags -DGL2_PTMON_DEFAULT_REGS "$tmp/ptmon_default_test.c" src/boot_options.c -o "$tmp/ptmon-default-regs"
"$tmp/ptmon-default-regs"
${CC:-cc} $cflags tests/gl2_ptmon_dtb_test.c src/gl2_pt_core.c src/gl2_pt_dma.c src/gl2_pt_hib.c src/gl2_pt_insn_scan.c src/gl2_pt_dt.c src/boot_options.c $libfdt_objs -o "$tmp/gl2-ptmon-dtb-test"
if [ -n "${GL2_PT_TEST_DTBS:-}" ]; then
    # shellcheck disable=SC2086
    "$tmp/gl2-ptmon-dtb-test" $GL2_PT_TEST_DTBS
fi
