#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
#
# Enroll a Stage 1 boot object for one macOS volume, from that volume's paired
# One True recoveryOS (1TR). See docs/recovery-enroll.md.
#
# recoveryOS has few tools: no grep, cat, dirname or shasum, and bash 3.2. This
# script uses bash 3.2 builtins (including pure-bash SHA-256 for 32-byte keys
# and pure-bash CRC-32 for the key block) plus od (or hexdump), md5, sed, tee,
# date, sync, script, diskutil, bputil and kmutil. Every check runs before
# anything changes.
#
# Security note:
# - Key fingerprints, policy, min_secver and flavour are parsed directly from
#   OBJECT's bytes, never from ENROLL-*.txt or filenames.
# - Showing a fingerprint does NOT make an unverified first Linux boot
#   trustworthy, and if this script itself is run from an untrusted EFI
#   partition, its own output cannot be trusted.

usage() {
    echo "usage: bash enroll-stage1.sh [options] VOLUME OBJECT MD5"
    echo
    echo "  VOLUME                  the target System volume: a name under /Volumes, or a path"
    echo "  OBJECT                  the Stage 1 to enroll: a Mach-O boot object, or a raw image with --raw"
    echo "  MD5                     OBJECT's expected MD5, as printed by 'md5 -q' or 'md5sum'"
    echo
    echo "  --raw                   OBJECT is a raw image: enroll it with"
    echo "                          --raw --entry-point 2048 --lowest-virtual-address 0"
    echo "  --keep FILE MD5         a rollback image that must be present with this MD5 (repeatable)"
    echo "  --no-rollback           enroll without any --keep image"
    echo "  --compress              pass --compress to kmutil (padded Mach-O objects)"
    echo "  --group UUID            the volume's APFS volume group (default: from diskutil info)"
    echo "  --log FILE              append the session here (default: enroll-stage1.log next to OBJECT)"
    echo "  --expect-key SHA256     expected full 64-hex SHA-256 of an embedded Stage 2 key (repeatable;"
    echo "                          exact set match required, refuses on mismatch)"
    echo "  --expect-policy MODE    expected key block policy mode: audit or enforce"
    echo "  --expect-min-secver N   expected key block minimum security version"
    echo "  --expect-flavour FLAV   expected Stage 1 flavour: secure or dev"
    echo "  --check                 run every check, then stop without enrolling"
}

to_lower_hex() {
    printf '%s' "$1" | sed 'y/ABCDEF/abcdef/'
}

RAW=0 COMPRESS=0 CHECK_ONLY=0 NO_ROLLBACK=0
GROUP="" LOG=""
EXPECT_POLICY="" EXPECT_MIN_SECVER="" EXPECT_FLAVOUR=""
KEEP_FILES=() KEEP_MD5S=() EXPECT_KEYS=()

while [ $# -gt 0 ]; do
    case "$1" in
        --raw) RAW=1 ;;
        --compress) COMPRESS=1 ;;
        --check) CHECK_ONLY=1 ;;
        --no-rollback) NO_ROLLBACK=1 ;;
        --group|--log|--expect-policy|--expect-min-secver|--expect-flavour|--expect-key)
            [ $# -ge 2 ] || { usage; exit 2; }
            case "$1" in
                --group) GROUP="$2" ;;
                --log) LOG="$2" ;;
                --expect-policy)
                    [ -z "$EXPECT_POLICY" ] || { echo "duplicate --expect-policy"; exit 2; }
                    [ "$2" = audit ] || [ "$2" = enforce ] || { echo "invalid --expect-policy '$2' (want audit or enforce)"; exit 2; }
                    EXPECT_POLICY="$2" ;;
                --expect-min-secver)
                    [ -z "$EXPECT_MIN_SECVER" ] || { echo "duplicate --expect-min-secver"; exit 2; }
                    [[ "$2" =~ ^[0-9]+$ ]] || { echo "invalid --expect-min-secver '$2'"; exit 2; }
                    if [ "$2" != "0" ] && [[ "$2" =~ ^0 ]]; then
                        echo "invalid --expect-min-secver '$2' (no leading zeros)"
                        exit 2
                    fi
                    if [ ${#2} -gt 10 ] || [ $((10#$2)) -gt 4294967295 ]; then
                        echo "invalid --expect-min-secver '$2' (out of u32 range)"
                        exit 2
                    fi
                    EXPECT_MIN_SECVER="$2" ;;
                --expect-flavour)
                    [ -z "$EXPECT_FLAVOUR" ] || { echo "duplicate --expect-flavour"; exit 2; }
                    [ "$2" = secure ] || [ "$2" = dev ] || { echo "invalid --expect-flavour '$2' (want secure or dev)"; exit 2; }
                    EXPECT_FLAVOUR="$2" ;;
                --expect-key)
                    khex=$(to_lower_hex "$2")
                    [[ "$khex" =~ ^[0-9a-f]{64}$ ]] || { echo "invalid --expect-key '$2' (want 64 hex chars SHA-256)"; exit 2; }
                    if [ ${#EXPECT_KEYS[@]} -gt 0 ]; then
                        for existing in "${EXPECT_KEYS[@]}"; do
                            [ "$existing" != "$khex" ] || { echo "duplicate --expect-key '$khex'"; exit 2; }
                        done
                    fi
                    EXPECT_KEYS+=("$khex") ;;
            esac
            shift ;;
        --keep)
            [ $# -ge 3 ] || { usage; exit 2; }
            KEEP_FILES+=("$2"); KEEP_MD5S+=("$3")
            shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; break ;;
        -*) echo "unknown option: $1"; usage; exit 2 ;;
        *) break ;;
    esac
    shift
done
if [ $# -ne 3 ]; then
    usage
    exit 2
fi

abs() {
    case "$1" in
        /*) printf '%s' "$1" ;;
        *) printf '%s/%s' "$PWD" "$1" ;;
    esac
}

case "$1" in
    /*) SYS="$1" ;;
    *) SYS="/Volumes/$1" ;;
esac
OBJ=$(abs "$2")
OBJ_MD5="$3"
[ -n "$LOG" ] || LOG="${OBJ%/*}/enroll-stage1.log"
BP="${TMPDIR:-/tmp}/enroll-stage1-bputil.txt"

if ! { echo; echo "=== enroll-stage1.sh $(date)"; } >> "$LOG"; then
    echo "Cannot write the log $LOG. Nothing was changed."
    exit 2
fi
echo "args: raw=$RAW compress=$COMPRESS check=$CHECK_ONLY volume=$SYS object=$OBJ" >> "$LOG"

say() { echo "$*" | tee -a "$LOG"; }
fail() {
    say ""
    say "STOPPED: $*"
    say "Nothing was changed. The log is $LOG."
    sync
    exit 1
}
# Matches a fixed text in a file, without grep.
has() { [ -n "$(sed -n "/$1/p" "$2")" ]; }
md5_ok() { [ -f "$1" ] && [ "$(md5 -q "$1")" = "$2" ]; }
has_expect_options() {
    [ ${#EXPECT_KEYS[@]} -gt 0 ] || [ -n "$EXPECT_POLICY" ] || [ -n "$EXPECT_MIN_SECVER" ] || [ -n "$EXPECT_FLAVOUR" ]
}

# Pure bash 3.2 FIPS 180-4 SHA-256 for an exact 32-byte input (64 lowercase hex chars).
# Single 64-byte block: 32 bytes data + 0x80 + 23 zero bytes + u64 BE bit-length (256).
sha256_32bytes_hex() {
    local hex="$1"
    local -a K=(
        0x428a2f98 0x71374491 0xb5c0fbcf 0xe9b5dba5 0x3956c25b 0x59f111f1 0x923f82a4 0xab1c5ed5
        0xd807aa98 0x12835b01 0x243185be 0x550c7dc3 0x72be5d74 0x80deb1fe 0x9bdc06a7 0xc19bf174
        0xe49b69c1 0xefbe4786 0x0fc19dc6 0x240ca1cc 0x2de92c6f 0x4a7484aa 0x5cb0a9dc 0x76f988da
        0x983e5152 0xa831c66d 0xb00327c8 0xbf597fc7 0xc6e00bf3 0xd5a79147 0x06ca6351 0x14292967
        0x27b70a85 0x2e1b2138 0x4d2c6dfc 0x53380d13 0x650a7354 0x766a0abb 0x81c2c92e 0x92722c85
        0xa2bfe8a1 0xa81a664b 0xc24b8b70 0xc76c51a3 0xd192e819 0xd6990624 0xf40e3585 0x106aa070
        0x19a4c116 0x1e376c08 0x2748774c 0x34b0bcb5 0x391c0cb3 0x4ed8aa4a 0x5b9cca4f 0x682e6ff3
        0x748f82ee 0x78a5636f 0x84c87814 0x8cc70208 0x90befffa 0xa4506ceb 0xbef9a3f7 0xc67178f2
    )
    local -a W
    local i=0 s0 s1 ch maj t1 t2 a b c d e f g h x
    while [ $i -lt 8 ]; do
        W[$i]=$(( 0x${hex:$((i*8)):8} ))
        i=$((i + 1))
    done
    W[8]=0x80000000
    W[9]=0; W[10]=0; W[11]=0; W[12]=0; W[13]=0; W[14]=0
    W[15]=256
    i=16
    while [ $i -lt 64 ]; do
        x=${W[$((i-15))]}
        s0=$(( ((x >> 7) | ((x << 25) & 0xffffffff)) ^ ((x >> 18) | ((x << 14) & 0xffffffff)) ^ (x >> 3) ))
        x=${W[$((i-2))]}
        s1=$(( ((x >> 17) | ((x << 15) & 0xffffffff)) ^ ((x >> 19) | ((x << 13) & 0xffffffff)) ^ (x >> 10) ))
        W[$i]=$(( (W[i-16] + s0 + W[i-7] + s1) & 0xffffffff ))
        i=$((i + 1))
    done
    a=0x6a09e667; b=0xbb67ae85; c=0x3c6ef372; d=0xa54ff53a
    e=0x510e527f; f=0x9b05688c; g=0x1f83d9ab; h=0x5be0cd19
    i=0
    while [ $i -lt 64 ]; do
        s1=$(( ((e >> 6) | ((e << 26) & 0xffffffff)) ^ ((e >> 11) | ((e << 21) & 0xffffffff)) ^ ((e >> 25) | ((e << 7) & 0xffffffff)) ))
        ch=$(( (e & f) ^ ((~e & 0xffffffff) & g) ))
        t1=$(( (h + s1 + ch + K[i] + W[i]) & 0xffffffff ))
        s0=$(( ((a >> 2) | ((a << 30) & 0xffffffff)) ^ ((a >> 13) | ((a << 19) & 0xffffffff)) ^ ((a >> 22) | ((a << 10) & 0xffffffff)) ))
        maj=$(( (a & b) ^ (a & c) ^ (b & c) ))
        t2=$(( (s0 + maj) & 0xffffffff ))
        h=$g; g=$f; f=$e
        e=$(( (d + t1) & 0xffffffff ))
        d=$c; c=$b; b=$a
        a=$(( (t1 + t2) & 0xffffffff ))
        i=$((i + 1))
    done
    printf '%08x%08x%08x%08x%08x%08x%08x%08x\n' \
        $(( (0x6a09e667 + a) & 0xffffffff )) \
        $(( (0xbb67ae85 + b) & 0xffffffff )) \
        $(( (0x3c6ef372 + c) & 0xffffffff )) \
        $(( (0xa54ff53a + d) & 0xffffffff )) \
        $(( (0x510e527f + e) & 0xffffffff )) \
        $(( (0x9b05688c + f) & 0xffffffff )) \
        $(( (0x1f83d9ab + g) & 0xffffffff )) \
        $(( (0x5be0cd19 + h) & 0xffffffff ))
}

# Pure bash 3.2 IEEE 802.3 CRC-32 over an even-length lowercase hex string.
crc32_hex() {
    local hex="$1"
    local crc=0xffffffff
    local len=${#hex} i=0 b bit
    while [ $i -lt $len ]; do
        b=$(( 0x${hex:$i:2} ))
        crc=$(( crc ^ b ))
        bit=0
        while [ $bit -lt 8 ]; do
            if [ $(( crc & 1 )) -ne 0 ]; then
                crc=$(( (crc >> 1) ^ 0xedb88320 ))
            else
                crc=$(( crc >> 1 ))
            fi
            bit=$((bit + 1))
        done
        i=$((i + 2))
    done
    printf '%08x\n' $(( crc ^ 0xffffffff ))
}

# Read an unsigned 32-bit little-endian integer from a hex string at byte offset $2.
u32_le_hex() {
    local hex="$1" off=$(( $2 * 2 ))
    local b0=${hex:$off:2} b1=${hex:$((off+2)):2} b2=${hex:$((off+4)):2} b3=${hex:$((off+6)):2}
    echo $(( 0x${b3}${b2}${b1}${b0} ))
}

# Select binary hex dumper (od preferred; hexdump fallback; without either, refuse --expect-*
# or warn that the key was not shown and continue enrollment as before).
BIN_DUMPER=""
if command -v od > /dev/null 2>&1; then
    BIN_DUMPER="od"
elif command -v hexdump > /dev/null 2>&1; then
    BIN_DUMPER="hexdump"
fi

# Read up to $3 bytes from $1 starting at decimal byte offset $2 as contiguous lowercase hex.
read_hex_slice() {
    local file="$1" off="$2" count="$3" raw
    if [ "$BIN_DUMPER" = "od" ]; then
        raw=$(od -A n -t x1 -v -j "$off" -N "$count" "$file" 2>/dev/null) || return 1
    else
        raw=$(hexdump -v -s "$off" -n "$count" -e '16/1 "%02x " "\n"' "$file" 2>/dev/null) || return 1
    fi
    printf '%s' "$raw" | sed 'y/ABCDEF/abcdef/; s/[^0-9a-f]//g' | {
        while IFS= read -r _line || [ -n "$_line" ]; do
            printf '%s' "$_line"
        done
    }
}

# Scan file $1 for candidate 16-byte aligned offsets containing key-block or flavour markers.
# Every alignment 0..15 of AURORA-S1-KEY01\0 contains '41 55 52 4f' or '52 41 2d 53' on one
# 16-byte line; every alignment of chosen.aurora,stage1-flavour= contains '61 75 72 6f' or
# '72 61 2c 73' on one 16-byte line. Repeated identical lines ('*') after '41 55 52 4f' are
# emitted as REPEAT so back-to-back duplicate magics are caught too.
scan_marker_candidates() {
    local file="$1"
    local sed_prog='
y/ABCDEF/abcdef/
s/  */ /g
s/^ //
s/ $//
/^\*$/{
    x
    /41 55 52 4f/{
        s/^/REPEAT /p
        s/.*/AFTER_STAR/
        x
        d
    }
    /52 41 2d 53/{
        s/^/REPEAT /p
        s/.*/AFTER_STAR/
        x
        d
    }
    /61 75 72 6f/{
        s/.*/AFTER_STAR/
        x
        d
    }
    /72 61 2c 73/{
        s/.*/AFTER_STAR/
        x
        d
    }
    x
    d
}
x
/^AFTER_STAR$/{
    x
    p
    h
    d
}
x
h
/41 55 52 4f/{
    p
    d
}
/52 41 2d 53/{
    p
    d
}
/61 75 72 6f/{
    p
    d
}
/72 61 2c 73/{
    p
    d
}
'
    if [ "$BIN_DUMPER" = "od" ]; then
        od -A d -t x1 "$file" 2>/dev/null | sed -n "$sed_prog"
    else
        hexdump -e '"%07_ad " 16/1 "%02x " "\n"' "$file" 2>/dev/null | sed -n "$sed_prog"
    fi
    local p0=${PIPESTATUS[0]} p1=${PIPESTATUS[1]}
    [ "$p0" -eq 0 ] && [ "$p1" -eq 0 ]
}

# Find all byte offsets of hex needle $2 inside hex haystack $1 (starting at base offset $3).
# Appends unique integer offsets into global array FOUND_OFFSETS.
find_needle_in_window() {
    local hay="$1" needle="$2" base="$3"
    local hlen=${#hay} nlen=${#needle} pos=0
    while [ $((pos + nlen)) -le $hlen ]; do
        if [ "${hay:$pos:$nlen}" = "$needle" ]; then
            local exact=$(( base + (pos / 2) ))
            local dup=0 e
            for e in "${FOUND_OFFSETS[@]}"; do
                if [ "$e" = "$exact" ]; then dup=1; break; fi
            done
            [ $dup -eq 1 ] || FOUND_OFFSETS+=("$exact")
        fi
        pos=$((pos + 2))
    done
}

# Inspect candidate Stage 1 binary directly (never ENROLL-*.txt or filename).
KB_STATE=""        # filled | unfilled | unverified
KB_ISSUE=""        # reason key/policy could not be confirmed when KB_STATE=unverified
KB_SYMLINK_WARN=0  # 1 when OBJECT is a symlink (warning without --expect-*, refusal with it)
KB_POLICY=""       # audit | enforce | unknown
KB_MIN_SECVER=""   # integer or empty
KB_FLAVOUR=""      # secure | dev | unknown
KB_KEY_SHAS=()     # 64-hex SHA-256 per embedded key
KB_KEY_IDS=()      # 16-hex key_id per embedded key

inspect_issue() {
    if has_expect_options; then
        fail "$1"
    fi
    KB_STATE="unverified"
    KB_ISSUE="$1"
    KB_POLICY="unknown"
    KB_MIN_SECVER=""
    KB_FLAVOUR="unknown"
    KB_KEY_SHAS=()
    KB_KEY_IDS=()
    return 0
}

inspect_stage1_object() {
    local obj="$1"
    KB_STATE=""
    KB_ISSUE=""
    KB_SYMLINK_WARN=0
    KB_POLICY="unknown"
    KB_MIN_SECVER=""
    KB_FLAVOUR="unknown"
    KB_KEY_SHAS=()
    KB_KEY_IDS=()

    if [ -L "$obj" ]; then
        if has_expect_options; then
            fail "$obj is a symlink; refusing to verify --expect-* options on a symlink."
        fi
        KB_SYMLINK_WARN=1
    fi
    if [ ! -f "$obj" ] || [ ! -r "$obj" ]; then
        inspect_issue "$obj is not a readable regular file"
        return 0
    fi
    if [ -z "$BIN_DUMPER" ]; then
        inspect_issue "neither od nor hexdump is available in PATH"
        return 0
    fi

    local magic_hex="4155524f52412d53312d4b4559303100"
    local flav_sec_hex="63686f73656e2e6175726f72612c7374616765312d666c61766f75723d73656375726500"
    local flav_dev_hex="63686f73656e2e6175726f72612c7374616765312d666c61766f75723d64657600"

    local cand_lines
    if ! cand_lines=$(scan_marker_candidates "$obj"); then
        inspect_issue "failed to scan $obj for key block markers with $BIN_DUMPER"
        return 0
    fi

    local -a kb_offs=()
    local has_flav_sec=0 has_flav_dev=0
    local line first_tok rest off win slice

    while IFS= read -r line; do
        [ -n "$line" ] || continue
        case "$line" in
            REPEAT\ *)
                rest=${line#REPEAT }
                first_tok=${rest%% *}
                [[ "$first_tok" =~ ^[0-9]+$ ]] || continue
                off=$((10#$first_tok))
                # Repeat immediately after a 41 55 52 4f line: inspect off+16 directly for back-to-back magic.
                if ! slice=$(read_hex_slice "$obj" "$off" 48); then
                    inspect_issue "failed reading $obj at offset $off with $BIN_DUMPER"
                    return 0
                fi
                FOUND_OFFSETS=("${kb_offs[@]}")
                find_needle_in_window "$slice" "$magic_hex" "$off"
                kb_offs=("${FOUND_OFFSETS[@]}")
                continue ;;
        esac
        first_tok=${line%% *}
        [[ "$first_tok" =~ ^[0-9]+$ ]] || continue
        off=$((10#$first_tok))
        if [ $off -ge 32 ]; then win=$((off - 32)); else win=0; fi
        if ! slice=$(read_hex_slice "$obj" "$win" 80); then
            inspect_issue "failed reading $obj at offset $win with $BIN_DUMPER"
            return 0
        fi

        FOUND_OFFSETS=("${kb_offs[@]}")
        find_needle_in_window "$slice" "$magic_hex" "$win"
        kb_offs=("${FOUND_OFFSETS[@]}")

        if [ $has_flav_sec -eq 0 ]; then
            FOUND_OFFSETS=()
            find_needle_in_window "$slice" "$flav_sec_hex" "$win"
            [ ${#FOUND_OFFSETS[@]} -eq 0 ] || has_flav_sec=1
        fi
        if [ $has_flav_dev -eq 0 ]; then
            FOUND_OFFSETS=()
            find_needle_in_window "$slice" "$flav_dev_hex" "$win"
            [ ${#FOUND_OFFSETS[@]} -eq 0 ] || has_flav_dev=1
        fi
    done <<< "$cand_lines"

    if [ $has_flav_sec -eq 1 ] && [ $has_flav_dev -eq 1 ]; then
        inspect_issue "$obj contains conflicting stage1-flavour markers (both secure and dev)"
        return 0
    elif [ $has_flav_sec -eq 1 ]; then
        KB_FLAVOUR="secure"
    elif [ $has_flav_dev -eq 1 ]; then
        KB_FLAVOUR="dev"
    else
        KB_FLAVOUR="unknown"
    fi

    local nblocks=${#kb_offs[@]}
    if [ $nblocks -gt 1 ]; then
        inspect_issue "$obj contains $nblocks AURORA-S1-KEY01 key blocks (expected 1)"
        return 0
    fi
    if [ $nblocks -eq 0 ]; then
        inspect_issue "$obj has no AURORA-S1-KEY01 key block"
        return 0
    fi

    local kb_off="${kb_offs[0]}"
    local kb_hex
    if ! kb_hex=$(read_hex_slice "$obj" "$kb_off" 164); then
        inspect_issue "failed to read AURORA-S1-KEY01 block from $obj with $BIN_DUMPER"
        return 0
    fi
    local kb_bytes=$(( ${#kb_hex} / 2 ))
    if [ ${#kb_hex} -ne 328 ]; then
        inspect_issue "$obj has a truncated AURORA-S1-KEY01 key block at offset $kb_off (got $kb_bytes of 164 bytes)"
        return 0
    fi
    if [ "${kb_hex:0:32}" != "$magic_hex" ]; then
        inspect_issue "$obj key block magic mismatch at offset $kb_off"
        return 0
    fi

    local version key_count min_secver flags stored_crc_u32
    version=$(u32_le_hex "$kb_hex" 16)
    key_count=$(u32_le_hex "$kb_hex" 20)
    min_secver=$(u32_le_hex "$kb_hex" 24)
    flags=$(u32_le_hex "$kb_hex" 28)
    stored_crc_u32=$(u32_le_hex "$kb_hex" 160)

    if [ "$version" != "1" ]; then
        inspect_issue "$obj has unsupported AURORA-S1-KEY01 key block version $version (expected 1)"
        return 0
    fi
    if [ "$key_count" -gt 4 ]; then
        inspect_issue "$obj has invalid key_count $key_count in AURORA-S1-KEY01 block (expected 0..4)"
        return 0
    fi
    if [ $(( flags & ~1 )) -ne 0 ]; then
        inspect_issue "$obj has unknown AURORA-S1-KEY01 flags $(printf '0x%x' "$flags") (only bit 0 = enforce is defined)"
        return 0
    fi

    local zero32="0000000000000000000000000000000000000000000000000000000000000000"
    local zero128="${zero32}${zero32}${zero32}${zero32}"
    local keys_hex="${kb_hex:64:256}"

    if [ "$key_count" -eq 0 ]; then
        if [ "$min_secver" -ne 0 ] || [ "$flags" -ne 0 ] || [ "$keys_hex" != "$zero128" ] || [ "$stored_crc_u32" -ne 0 ]; then
            inspect_issue "$obj has a corrupt unfilled AURORA-S1-KEY01 key block (key_count=0 with non-zero fields)"
            return 0
        fi
        KB_STATE="unfilled"
        KB_POLICY="audit"
        KB_MIN_SECVER="0"
        return 0
    fi

    # Filled key block: verify IEEE 802.3 CRC-32 over the 144-byte body (bytes 16..159).
    local body_hex="${kb_hex:32:288}"
    local calc_crc_hex stored_crc_hex
    calc_crc_hex=$(crc32_hex "$body_hex")
    stored_crc_hex=$(printf '%08x' "$stored_crc_u32")
    if [ "$calc_crc_hex" != "$stored_crc_hex" ]; then
        inspect_issue "$obj AURORA-S1-KEY01 key block CRC-32 mismatch (computed 0x$calc_crc_hex, stored 0x$stored_crc_hex)"
        return 0
    fi

    local slot slot_hex sha dup_s
    slot=0
    while [ $slot -lt 4 ]; do
        slot_hex="${kb_hex:$((64 + slot * 64)):64}"
        if [ $slot -lt "$key_count" ]; then
            if [ "$slot_hex" = "$zero32" ]; then
                inspect_issue "$obj AURORA-S1-KEY01 active key slot $slot is all zeros"
                return 0
            fi
            sha=$(sha256_32bytes_hex "$slot_hex")
            for dup_s in "${KB_KEY_SHAS[@]}"; do
                if [ "$dup_s" = "$sha" ]; then
                    inspect_issue "$obj AURORA-S1-KEY01 contains duplicate key sha256=$sha"
                    return 0
                fi
            done
            KB_KEY_SHAS+=("$sha")
            KB_KEY_IDS+=("${sha:0:16}")
        else
            if [ "$slot_hex" != "$zero32" ]; then
                inspect_issue "$obj AURORA-S1-KEY01 unused key slot $slot is non-zero"
                return 0
            fi
        fi
        slot=$((slot + 1))
    done

    KB_STATE="filled"
    if [ $(( flags & 1 )) -eq 1 ]; then
        KB_POLICY="enforce"
    else
        KB_POLICY="audit"
    fi
    KB_MIN_SECVER="$min_secver"
}

verify_and_report_stage1() {
    say ""
    say "== Candidate Stage 1 inspection (read directly from $OBJ)"
    if [ $KB_SYMLINK_WARN -eq 1 ]; then
        say "  WARNING: $OBJ is a symlink (target is not pinned across checks; pass --expect-* to refuse symlinks)."
    fi
    if [ "$KB_STATE" = "unverified" ]; then
        if has_expect_options; then
            fail "$KB_ISSUE"
        fi
        say "  WARNING: $KB_ISSUE"
        say "  WARNING: Stage 1 key could not be confirmed (key not shown); continuing because no --expect-* option was given."
        say "  keys check:  not verified (key not shown; verify $OBJ out-of-band before confirming)"
        say "  note: showing a fingerprint does not make an unverified first Linux boot trustworthy;"
        say "        if this script was run from the EFI partition, verify the script itself out-of-band."
        return 0
    fi
    if [ "$KB_STATE" = "filled" ]; then
        say "  key block:   valid v1 (${#KB_KEY_SHAS[@]} key(s))"
        local idx=0
        while [ $idx -lt ${#KB_KEY_SHAS[@]} ]; do
            say "  key[$idx]:      sha256=${KB_KEY_SHAS[$idx]}  key_id=${KB_KEY_IDS[$idx]}"
            idx=$((idx + 1))
        done
        say "  policy:      $KB_POLICY"
        say "  min_secver:  $KB_MIN_SECVER"
    else
        say "  key block:   unfilled v1 (0 embedded keys; Stage 1 uses its compiled-in built-in key)"
        say "  policy:      $KB_POLICY (unfilled key block)"
        say "  min_secver:  $KB_MIN_SECVER"
    fi
    say "  flavour:     $KB_FLAVOUR"

    # Compare against any owner-supplied expected values; refuse immediately on mismatch.
    # Never claim a match from unauthenticated on-disk receipts (such as installation.json on the
    # unsealed APFS stub volume or ENROLL-*.txt on the ESP).
    local any_unverified=0

    if [ ${#EXPECT_KEYS[@]} -gt 0 ]; then
        if [ "$KB_STATE" != "filled" ]; then
            fail "expected ${#EXPECT_KEYS[@]} embedded key(s), but $OBJ key block is $KB_STATE."
        fi
        if [ ${#EXPECT_KEYS[@]} -ne ${#KB_KEY_SHAS[@]} ]; then
            fail "embedded key count mismatch: expected ${#EXPECT_KEYS[@]}, candidate $OBJ has ${#KB_KEY_SHAS[@]}."
        fi
        local ek fk found
        for ek in "${EXPECT_KEYS[@]}"; do
            found=0
            for fk in "${KB_KEY_SHAS[@]}"; do
                if [ "$fk" = "$ek" ]; then found=1; break; fi
            done
            [ $found -eq 1 ] || fail "embedded key mismatch: expected sha256=$ek not found in $OBJ."
        done
        say "  keys check:  MATCHES owner-supplied --expect-key (${#EXPECT_KEYS[@]} key(s))"
    else
        any_unverified=1
        say "  keys check:  not verified (no authenticated expected key in 1TR; compare by hand)"
    fi

    if [ -n "$EXPECT_POLICY" ]; then
        [ "$KB_POLICY" = "$EXPECT_POLICY" ] || fail "policy mismatch: expected '$EXPECT_POLICY', candidate $OBJ has '$KB_POLICY'."
        say "  policy check: MATCHES owner-supplied --expect-policy ($KB_POLICY)"
    else
        any_unverified=1
        say "  policy check: not verified (no authenticated expected policy in 1TR; compare by hand)"
    fi

    if [ -n "$EXPECT_MIN_SECVER" ]; then
        [ "$KB_MIN_SECVER" = "$EXPECT_MIN_SECVER" ] || fail "min_secver mismatch: expected $EXPECT_MIN_SECVER, candidate $OBJ has $KB_MIN_SECVER."
        say "  secver check: MATCHES owner-supplied --expect-min-secver ($KB_MIN_SECVER)"
    else
        any_unverified=1
        say "  secver check: not verified (no authenticated expected min_secver in 1TR; compare by hand)"
    fi

    if [ -n "$EXPECT_FLAVOUR" ]; then
        [ "$KB_FLAVOUR" = "$EXPECT_FLAVOUR" ] || fail "flavour mismatch: expected '$EXPECT_FLAVOUR', candidate $OBJ has '$KB_FLAVOUR'."
        say "  flavour check: MATCHES owner-supplied --expect-flavour ($KB_FLAVOUR)"
    else
        any_unverified=1
        say "  flavour check: not verified (no authenticated expected flavour in 1TR; compare by hand)"
    fi

    if [ $any_unverified -eq 1 ]; then
        say "  note: one or more fields above are NOT VERIFIED automatically; compare them by hand before confirming."
    fi
    say "  note: showing a fingerprint does not make an unverified first Linux boot trustworthy;"
    say "        if this script was run from the EFI partition, verify the script itself out-of-band."
}

say "== Checks (nothing changes yet)"

if [ ! -d "$SYS" ]; then
    say "Mounted volumes:"
    for v in /Volumes/*; do say "  $v"; done
    fail "$SYS is not mounted. Mount it in Disk Utility, then run this again."
fi
say "  ok  $SYS is mounted"

if [ -z "$GROUP" ]; then
    GROUP=$(diskutil info "$SYS" | sed -n 's/^ *APFS Volume Group: *//p')
fi
[[ "$GROUP" =~ ^[0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12}$ ]] ||
    fail "no APFS volume group UUID for $SYS (got '$GROUP'). Pass it with --group."
say "  ok  volume group $GROUP"

[[ "$OBJ_MD5" =~ ^[0-9a-f]{32}$ ]] || fail "'$OBJ_MD5' is not a lowercase MD5"
md5_ok "$OBJ" "$OBJ_MD5" || fail "$OBJ is missing or its MD5 is not $OBJ_MD5"
say "  ok  $OBJ, MD5 $OBJ_MD5"

i=0
while [ $i -lt ${#KEEP_FILES[@]} ]; do
    k=$(abs "${KEEP_FILES[$i]}")
    md5_ok "$k" "${KEEP_MD5S[$i]}" || fail "rollback image $k is missing or its MD5 is not ${KEEP_MD5S[$i]}"
    say "  ok  rollback image $k"
    i=$((i + 1))
done
if [ $i -eq 0 ] && [ $NO_ROLLBACK -eq 0 ]; then
    fail "no rollback image. Name the Stage 1 to go back to with --keep FILE MD5, or pass --no-rollback."
fi

bputil -d -v "$GROUP" > "$BP" 2>&1
tee -a "$LOG" < "$BP" > /dev/null
has 'one true recoveryOS' "$BP" ||
    fail "this is not 1TR. Shut down, hold the power button until 'Loading startup options', and choose Options."
has ': Paired' "$BP" ||
    fail "this recoveryOS is not paired with $SYS. Make it the startup disk, then enter 1TR again."
say "  ok  1TR, paired with $SYS"

# With Kernel CTRR on, iBoot locks the CTRR ranges over the boot object on the
# secondaries: a raw Stage 1 gets no usable secondary CPUs, and a secondary's
# first store into aura's image faults under the SPTM-virt hypervisor
# (docs/macho-boot-object.md). Both object types need it off.
if has 'Kernel CTRR Status: *Enabled' "$BP"; then
    fail "Kernel CTRR is enabled for this volume. Run 'bputil -nc -v $GROUP' first, then run this again."
fi
if has 'Kernel CTRR Status: *Disabled' "$BP"; then
    say "  ok  Kernel CTRR is disabled"
else
    say "  note: bputil printed no Kernel CTRR status; check it in the log"
fi

if [ $RAW -eq 1 ]; then
    set -- kmutil configure-boot -c "$OBJ" --raw --entry-point 2048 --lowest-virtual-address 0 -v "$SYS"
else
    props=$(kmutil inspect -z -B "$OBJ" --show-mach-boot-properties 2>&1)
    echo "$props" >> "$LOG"
    kcbz=$(echo "$props" | sed -n 's/^.*kcbz *: *//p')
    say "  kcbz: '$kcbz'"
    # kcbz is the size of __TEXT_BOOT_EXEC. iBoot enters SPTM when it is nonzero.
    [ -n "$kcbz" ] || fail "kmutil found no Mach-O boot properties in $OBJ. For a raw image, pass --raw."
    [ "$kcbz" = 0 ] || fail "kmutil reports kcbz $kcbz for $OBJ, so iBoot would start SPTM"
    say "  ok  kcbz 0"
    set -- kmutil configure-boot -c "$OBJ" -v "$SYS"
    [ $COMPRESS -eq 0 ] || set -- "$@" --compress
fi

# Inspect the candidate Stage 1 binary and compare against expected values BEFORE prompting.
inspect_stage1_object "$OBJ"
verify_and_report_stage1

say ""
say "Command: $*"
if [ $CHECK_ONLY -eq 1 ]; then
    say "All checks passed (--check). Nothing was changed."
    sync
    exit 0
fi

read -r -p "Type yes to enroll this Stage 1 for $SYS: " answer
echo "answer: $answer" >> "$LOG"
[ "$answer" = yes ] || fail "not confirmed"

say ""
say "== Enrolling. kmutil asks for the volume owner's password, and may ask which installation: pick $SYS."
if command -v script > /dev/null 2>&1; then
    script -q -a "$LOG" "$@"
    rc=$?
else
    "$@"
    rc=$?
fi
say "kmutil exit status: $rc"
sync
if [ $rc -eq 0 ]; then
    say "DONE. Restart to boot the new Stage 1."
else
    say "kmutil FAILED. It normally leaves the previous Stage 1 enrolled. The log is $LOG."
    exit 1
fi
