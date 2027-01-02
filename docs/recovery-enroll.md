# Enrolling a Stage 1 by hand from Recovery

`tools/recovery/enroll-stage1.sh` enrolls a Stage 1 that you built yourself,
from the target volume's paired One True recoveryOS (1TR). It runs every check
first, then a single `kmutil configure-boot`. It does nothing that
[macho-boot-object.md](macho-boot-object.md#use) and
[j700-install.md](j700-install.md#test-and-install) don't already describe; it
adds the checks and a log.

An installation made by aurora-installer updates its own Stage 1 from its
Recovery app. Use this script for a hand-built Stage 1, such as a development
build or one with a local patch.

## Before Recovery

Put the script, the new Stage 1 and the Stage 1 you would go back to on a FAT
volume that Recovery can mount, such as the ESP or a USB stick. Write down their
MD5s, from `md5 -q` on macOS or `md5sum` on Linux.

For a Mach-O object, check it while still in macOS. It must report `kcbz : 0`:

```sh
kmutil inspect -z -B "$PWD/aura-boot.macho" --show-mach-boot-properties
```

This script doesn't pad an object. On M4-generation chips and later (T8132,
T6040 and up) an OS only starts from a padded object, which aurora-installer
makes, as does `tools/macho_boot_object.py --execute-window` (see
[Running the OS](macho-boot-object.md#running-the-os)). Enroll a padded object
with `--compress`. An unpadded object suits a
proxy-only Stage 1 there, and M1 to M3.

## In Recovery

Shut down. Hold the power button until "Loading startup options", choose
Options, and authenticate. Recovery must be paired with the target volume: if
it isn't, make that volume the startup disk and enter 1TR again. Then open
Utilities → Terminal:

```sh
diskutil list               # find the ESP, or the USB stick
diskutil mount diskXsY
cd /Volumes/EFI/aurora      # wherever the files are
bash enroll-stage1.sh --check --keep old-stage1.bin <old MD5> Linux aura-boot.macho <MD5>
bash enroll-stage1.sh --keep old-stage1.bin <old MD5> Linux aura-boot.macho <MD5>
```

That example enrolls a Mach-O object for the volume `/Volumes/Linux`, with a raw
image kept for rollback. The first run only checks. The arguments are the target
System volume (a name under `/Volumes`, or a path), the object and its MD5.
Options:

| Option | Meaning |
| --- | --- |
| `--raw` | The object is a raw image. It is enrolled with `--raw --entry-point 2048 --lowest-virtual-address 0`. |
| `--keep FILE MD5` | A Stage 1 to go back to, which must be present with that MD5. Repeat it for several. |
| `--no-rollback` | Enroll without a `--keep` image. |
| `--compress` | Pass `--compress` to kmutil, for a padded object. |
| `--group UUID` | The volume's APFS volume group. By default it comes from `diskutil info`. |
| `--log FILE` | Where to append the session. By default `enroll-stage1.log` next to the object. |
| `--expect-key SHA256` | Expected full 64-hex SHA-256 fingerprint of an embedded Stage 2 key (repeatable; exact set match required, stops on mismatch). |
| `--expect-policy MODE` | Expected key block policy mode (`audit` or `enforce`); stops on mismatch. |
| `--expect-min-secver N` | Expected key block `min_security_version`; stops on mismatch. |
| `--expect-flavour FLAV` | Expected Stage 1 flavour (`secure` or `dev`); stops on mismatch. |
| `--check` | Run every check, then stop. |

The checks, in order, all before anything changes:

1. The volume is mounted, and has a volume group UUID.
2. Both the object and each `--keep` image exist and have the MD5 given. Without
   a `--keep` image the script stops, unless `--no-rollback` is given.
3. `bputil -d -v <group>` says this is the one true recoveryOS and that it is
   paired with the volume.
4. Kernel CTRR is not enabled, for either object type. With it on, a raw Stage 1
   gets no secondary CPUs, and under the SPTM-virt hypervisor a secondary faults on
   its first store into aura's image
   ([macho-boot-object.md](macho-boot-object.md#use)). If it is enabled, the script
   stops and prints the `bputil -nc -v <group>` to run first.
5. For a Mach-O object, `kmutil inspect` reports `kcbz` 0, so iBoot won't start
   SPTM.
6. The script parses the `AURORA-S1-KEY01` key block and `stage1-flavour` marker
   directly from `OBJECT`'s bytes (never from `ENROLL-*.txt` or filenames), prints
   each embedded key's full SHA-256 fingerprint and `key_id`, policy mode (`audit` or
   `enforce`), `min_secver`, and flavour, and compares them against any `--expect-*`
   flags before prompting. Because no on-disk file in 1TR today (including
   `installation.json` on the unsealed APFS stub volume or `ENROLL-*.txt` on the ESP)
   is an authenticated trust root for the candidate Stage 1, any field without an
   owner-supplied `--expect-*` value is printed as `not verified` for manual comparison.
   Without `--expect-*`, an image that cannot be inspected or has no valid key block
   (such as a stock rollback image, a malformed key block, a symlink, or missing
   `od`/`hexdump`) prints a clear warning that the key could not be confirmed and
   continues to the confirmation prompt so existing commands and rollbacks are never
   blocked. With any `--expect-*` option, any mismatch or inspection error stops
   without enrolling.

**Security limits:** Showing a fingerprint does not make an unverified first Linux
boot trustworthy. In addition, if `enroll-stage1.sh` itself is run from the
unencrypted EFI partition, its own output cannot be trusted (anyone who could tamper
with Stage 1 on the ESP could also modify the script); verify the script out-of-band
or run it from a trusted read-only medium.

Without `--check`, the script then prints the kmutil command and asks you to type
`yes`. kmutil asks for the volume owner's password. bputil's output, kmutil's
output and the result all go to the log, which stays on the FAT volume for later.

To go back to an earlier Stage 1, run the script again with the kept image in place
of the new one (adding `--raw` if it is raw).

## What recoveryOS has

Recovery has few command-line tools, and its bash is version 3.2. The script uses
bash 3.2 builtins (including pure-bash SHA-256 for 32-byte keys and pure-bash
CRC-32 for the key block) plus `od` (with `hexdump` fallback), `md5`, `sed`, `tee`,
`date`, `sync`, `script`, `diskutil`, `bputil` and `kmutil`, and nothing else:
there is no `grep`, `cat`, `dirname`, `shasum` or `cmp`, which is why file
checksums use `md5` and key fingerprints are computed in pure bash. `script`
records kmutil's prompts in the log. If it is missing, kmutil runs without it.
If neither `od` nor `hexdump` is available in `PATH`, the script refuses whenever
any `--expect-*` option is given; without `--expect-*`, it prints a prominent warning
that the key was not shown and continues to enroll the same way it did before so
environments lacking both tools are not blocked.

## Status

The script enrolled a padded Mach-O Stage 1 on a Mac mini (M6, J873g) in its 1TR
on 2026-12-24 and 2026-12-25, with `--compress`, `--group`, `--keep` and `--log`.
`--raw` and going back to a kept image have not been tried there.

It is a generalization of scripts that
enrolled a Mach-O Stage 1 on a MacBook Air (M3, J613) in its 1TR on 2026-11-07
and 2026-11-08. Those scripts used the same commands and checks, apart
from the Kernel CTRR check, the volume group lookup through `diskutil info` and the
confirmation prompt, which are new here. This script was run on macOS 27.2 with
`PATH` limited to the tools above, stubs for `bputil`, `diskutil` and
`kmutil configure-boot`, and the real `kmutil inspect`.
