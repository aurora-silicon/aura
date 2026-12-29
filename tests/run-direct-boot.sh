#!/bin/sh
# Host ASan/UBSan check of Aura Stage 2 direct_boot= (src/boot_storage.c + src/boot_spec.c).
#
#   sh tests/run-direct-boot.sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT HUP INT TERM

python3 - "$tmp/boot_storage_loader_slice.inc" <<'PY'
from pathlib import Path
import sys
src = Path("src/boot_storage.c").read_text()
def part(start, end):
    return src[src.index(start):src.index(end, src.index(start))]
# Everything but boot_check_dtb(), which needs libfdt: the limits, the image preparation, the loader.
slice_src = (part("#define IMAGE_CAP", "#ifdef CHAINLOADING")
             + part("static int boot_image_header(", "static int boot_check_dtb(")
             + "#ifdef CHAINLOADING\n" + src[src.index("static int boot_storage_join_initrd("):])
Path(sys.argv[1]).write_text(slice_src)
PY

cflags="-std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer
    -fno-sanitize-recover=undefined -DBOOT_SPEC_HOST -Isrc -I$tmp"
${CC:-cc} $cflags tests/direct_boot_host.c src/boot_spec.c \
    src/tinf/tinfgzip.c src/tinf/tinflate.c src/tinf/crc32.c -o "$tmp/direct-boot-host"
"$tmp/direct-boot-host"
