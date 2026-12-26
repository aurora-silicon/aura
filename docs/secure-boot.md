# Signed payloads and the boot record

aura can check signatures on what it boots and tells the OS what it checked.
Both are build options; a default build only writes the record.

## Build

- `SECBOOT=audit`: check every signature, record the result, boot anyway.
- `SECBOOT=enforce`: also refuse anything that is not verified: payloads
  without a valid `aura_sig` record, a next stage without a valid trailer,
  and `boot=` files on the ESP (they cannot carry a signature).
- `SECBOOT_PUBKEY=<file>`: the raw 32-byte Ed25519 public key built into the
  stage. The default, `data/secboot/test-ed25519.pub`, is a published test
  key (its private half is in the same directory), so a build with it proves
  nothing about who signed an image. A `SECBOOT=enforce` or `secure` build
  refuses to build with it unless `SECBOOT_TEST_KEY=1` is given (test builds).
  Whatever key a stage trusts, a good signature by the test key is recorded as
  `test-key`, not `verified`, and the chain is not called verified. A stage
  that does not enforce runs it. A stage that enforces, by its build or by its
  key block, refuses it unless it is a `SECBOOT_TEST_KEY=1` test build.
- `SECBOOT_MIN_SECURITY_VERSION` (a `-D` define): the lowest security version
  a signature may carry. Signatures below it are refused as rollbacks.
- `SECBOOT_FLAVOUR=dev|secure` (default `dev`): `dev` keeps the USB host
  windows someone asks for (the configured window, `aura-proxy`, DebugUSB)
  while the stage does not enforce. `secure` never gives a USB host
  the proxy, whatever the policy: no window, and a failed hand-off or a boot
  with no payload reboots instead of falling back to the proxy. `secure` needs
  `SECBOOT=audit` or `enforce` and refuses `DEBUGUSB_PROXY=1`. Its image
  leaves out the proxy and what only the proxy reaches (the hypervisor), which
  keeps a `secure` Stage 1 well below the DCP log buffer (`aura-raw.ld`) on
  every distribution's toolchain. `tools/stage1_room.py` reports how much room
  a Stage 1 build has left; CI checks it for each flavour (`stage1-size.yml`).
- `LAB_PROXY=1` (a `dev` Stage 1 for lab Macs): also give a USB host that
  nobody asked for the proxy, in the recovery window after a boot that stopped
  before an OS, and when no payload starts or a hand-off fails. Anyone with a
  cable could take those, so a Stage 1 built without it leaves a message on
  the panel and reboots instead. Later stages keep these fallbacks while they
  do not enforce.

The usual pair is a `secure` Stage 1 built with `SECBOOT=audit` for users and a
`dev` one for development Macs. Both report and boot by default; enforcing is
chosen when the key block is filled (below), so one build serves both.

## Keys in a Stage 1 image

A Stage 1 built with `SECBOOT=audit` or `enforce` also carries an
`AURORA-S1-KEY01` block: up to four Ed25519 public keys and a minimum
security version, filled before `kmutil` enrols the image, so the
LocalPolicy's `coih` covers them like the rest of Stage 1:
`secboot_sign.py fill-keys --pub aurora.pub [--pub owner.pub] --min-secver N [--enforce] in out`.
`fill-keys --enforce` refuses the published test key unless `--test-key` is
given; that is for a Stage 1 built with `SECBOOT_TEST_KEY=1`.
A record is checked with the key whose id it names. An unfilled block leaves
the built-in key in charge; a damaged one (bad CRC, unknown flags) is reported
and ignored.

- Keys: the distribution's release key by default; an owner who wants to sign
  their own images puts their key in instead of, or next to, it.
- `--min-secver`: the rollback floor. It lives only here, so it moves only when
  a new Stage 1 is enrolled; signatures below it are refused as rollbacks in
  every policy.
- `--enforce`: an `audit` Stage 1 then refuses what it cannot verify, as an
  `enforce` build does. Without it the Stage 1 checks, records and boots.

The record carries the policy that was in force (`policy`), the Stage 1
flavour (`stage1-flavour`, passed on as `chosen.aurora,stage1-flavour`) and
this stage's own (`flavour`).

While a stage enforces, or in the `secure` flavour, no aura stage gives a USB
host the proxy: not the configured or `aura-proxy` window, not the recovery
window after a failed boot, not the DebugUSB window, and not the fallbacks when
no payload starts or a hand-off fails (it leaves a message on the panel and
reboots).

A stage started by one that enforced does the same, whatever it was built with:
the earlier stage's `chosen.aurora,measure-N` line names its policy, and a
stage that reads `enforce` there runs no ESP `boot=` files, gives no USB
host the proxy and chainloads only a next stage it has verified. A stage built
without `SECBOOT` verifies nothing, so under an enforcing stage it refuses
every `chainload=` target; an audit build goes on with what its key signed. It
does not check its own payloads under that policy (the earlier stage's image
trailer covered them) and records its own policy as built. A forged line can
only make a stage stricter.

The line shares a fixed list with the owner's `chosen.*` lines and the
loader's own (`nvme.sart`, the trial, the Stage 1 log). A stage that enforces
and finds no room for the line refuses the next stage, since handing over
without it would drop the policy: keep the configuration a few `chosen.*`
lines under the limit of 16 on an enforcing chain. A stage that does not
enforce goes on without the line, as before.

## Signature forms

Both are made and checked with `tools/secboot_sign.py`.

- Payload record, for the stage that runs the payloads: an `aura_sig` record
  right after the aura head covers every byte after it (DTBs, U-Boot or a
  kernel, initramfs, config lines). The stage checks it before it parses
  anything else. Under `enforce`, it then reads nothing after the covered
  bytes except the lines an earlier aura stage appends (`chosen.aurora,*`,
  the ESP UUID, NVMe hand-over). Older stages skip the record.
  `secboot_sign.py sign-payloads --key K --head-len <aura head size> in out`
- Image trailer, for the stage that chainloads the image: an `aura_sig`
  record and a 16-byte footer (`u64` record offset, `AURSIGT1`) at the end of
  the image cover every byte before the record. The loading stage checks it,
  cuts it off and starts the rest. An aura-try trial image is checked the
  same way. `secboot_sign.py sign-image --key K in out`

The record body is `AURSIG01`, version, algorithm (1 = Ed25519), security
version, flags, covered length and an 8-byte key id (SHA-256 of the public
key), then an Ed25519 signature over `AURA-SIG-V1` (padded to 16 bytes), the
header, and SHA-256 of the covered bytes. The low four bits of the signed
flags name the form (1 = payload record, 2 = image trailer), and each check
asks for its own: a record of one form never verifies as the other. A record
without a form (flags 0, from a signer older than this rule) is `bad-format`
for both, since its covered bytes could be taken for either: re-sign such
images before a stage with this rule checks them. Stages older than the rule
ignore the flags, so a newly signed Stage 2 still verifies under them. The
other flag bits are signed and reserved. The tool refuses to sign an image
that carries `chosen.aurora,measure-` lines, which only a loading stage may
add. In an aura image it searches only what follows the image (from the load
header's footprint, where `_payload_start` is), since aura's own code holds
the line's format string.

## Owner-built enforcing ESP Stage 2

A Stage 1 image signature covers the executable and everything appended to
it. Stage 2 independently checks a second signature over the final DTBs,
compressed U-Boot and configuration. Both records use the same owner key
and security version in this profile. For an offline test, supply a raw
32-byte public key and build the unpopulated executable from trusted source.

```sh
make BUILDSTD=1 RELEASE=1 USE_CLANG=1 CHAINLOADING=1 ESP_STAGE2=1 \
    SECBOOT=enforce SECBOOT_FLAVOUR=secure SECBOOT_PUBKEY=/path/to/owner.pub
```

The head includes a 52-byte descriptor consisting of `AURORA-S2-ENF01`
with its terminating NUL, the verification key and the little-endian u32
security version floor. The verifier reads the same key at runtime.
Developer, audit and test-key builds omit this descriptor. Its presence is
only a format hint. Verify the exact head against the trusted build and
obtain the expected public key independently.

### Preparing an unsigned distributor template

A distributor can build the same secure ESP configuration with a 32-byte
all-zero file as `SECBOOT_PUBKEY`. Only the enforcing secure ESP profile
accepts that placeholder. An empty slot refuses every signature before
invoking the verifier. The test-key escape hatch is unavailable in this
profile.

Before composition, verify the package and obtain the public key from the
owner's trusted signing configuration. Personalize a copy of the empty head.

```sh
python3 tools/secboot_sign.py fill-stage2-key --pub /path/to/owner.pub \
    aura-owner-template.bin aura-owner.bin
```

This command accepts a bare template with exactly one empty slot. It
refuses a populated key, trailing data, the published test key and an
existing output. The floor and every executable byte outside the 32-byte
slot must stay identical to the trusted build. Keep the source template
separate. Do not write an unprovisioned or unsigned image to the ESP.

### Signing the final payloads

After seeding U-Boot with the owner's public EFI variables, the matching
`aurora-secboot` hook calls `sign_enforced_payloads` on the combined bytes.
The 4096-byte payload record starts at the load header's footprint.
The image trailer is added last. Check the trailer before passing its
authenticated body, the expected public key and the outer security version
to `verify_enforced_payloads`. A changed seed or version requires verifying
and removing the previous inner record before signing a replacement.

An older updater may omit the inner record. An enforcing build will refuse
that image. Use a compatible signing hook, verifier and updater together
with a signed EFI loader and a known working fallback. Rehearse with a
one-shot trial on a recoverable test machine. Confirm the live policy,
payloads, DTB, kernel and EFI verdicts before accepting the trial. A boot
through an audit Stage 1 remains partial. This process does not change
Apple LocalPolicy, verify a mutable root filesystem or establish recovery
after removing macOS.

## Updating a Stage 1 that checks signatures

Sign Stage 2 again with the `secboot_sign.py` that ships with the new Stage 1
before, or together with, enrolling that Stage 1:

1. Update aura and its tools, and sign the installed Stage 2 with them
   (`secboot_sign.py sign-image`, or `aurora-secboot stage2 sign`).
   `secboot_sign.py verify --pub K` from the new tools must say `verified`.
2. Boot once. The Stage 1 still enrolled, whatever its age, verifies the
   newly signed Stage 2: it ignores the form.
3. Only then build, fill and enrol the new Stage 1.

The other order does not boot under enforce. A new Stage 1 reports a Stage 2
that an older signer wrote as `bad-format`; an enforcing one refuses it,
leaves the message on the panel and reboots every 10 s until the owner holds
the power button and starts another system or recoveryOS, where the earlier
Stage 1 can be enrolled again or Stage 2 signed. An audit Stage 1 boots it and
records `bad-format`, so check the record after the update and before turning
enforce on. Tools that enrol a Stage 1 (the installer, `aurora-secboot stage1
build`) have to keep this order.

## The record

Every stage measures (SHA-256) what it hands over: the selected DTB, the
kernel or U-Boot payload, ESP `boot=` files and the next stage. A loading
stage passes its entry to the next as `chosen.aurora,measure-N`. The stage
that builds the OS device tree writes `/chosen/aurora,boot-security`:

- `compatible = "aurora,boot-security-v1"`; `stage`, `policy` of that stage;
- `state`: `verified` when every stage enforced and verified the next,
  `partial` when this stage verified what it hands over but an earlier link
  was not verified, `unverified` otherwise;
- `apple,lp-*`: the LocalPolicy facts iBoot reports in ADT `/chosen/asmb`
  (`lp-coih` is the SHA-384 of the Stage 1 Image4 manifest the policy pins),
  and `apple,secure-boot`, `apple,effective-security-mode-ap` and related
  `/chosen` properties, copied as they are;
- `measurement@N`: `stage`, `policy`, `component`, `verdict` (`verified`,
  `test-key`, `unsigned`, `measured`, `bad-signature`, `unknown-key`,
  `rollback`, `bad-format`), `sha256`, and for signed items `key-id` and
  `security-version`.

U-Boot (`EFI_AURORA_MEASURE`) adds an entry for every EFI image it loads.
The record is only as good as the first stage that enforces: a stage nobody
verified can write anything here.

## Stage 2 SEP measured boot

Stage 2 records component bytes in AURMBL01 using SHA-384. Embedded payload
components (`dtb`, `kernel` / U-Boot, and `initramfs`) carry the verdict of
the covering `aura_sig` payload record when their source bytes lie wholly
within it (`verified` / `0` for a trusted key, `test-key` / `7` for the
published test key, and `measured` / `6` otherwise). The embedded `initramfs`
event covers the bytes passed to the kernel. The `stage1-info` event covers
iBoot's trusted boot policy measurement when present.
Each imported `aurora,measure-N` becomes a type 2 event named `prev-stage-N`
with the original verdict. Its input is the exact seven-field property
value, including the loading stage, policy, `next-stage`, verdict, key ID,
security version and lowercase SHA-256 hex, separated by semicolons and
excluding the terminating NUL. The loading stage supplies that evidence
for the image it loaded. Stage 2 cannot reconstruct the original image
from its SHA-256 digest. Imports occur at DT export, after the payload
measurements and before the policy and command line. Missing evidence
produces no corresponding event. Appraisers must require each expected
component explicitly.

On warm-boot SEP Macs (`sepfw-booted` in ADT), Stage 2 always attaches SEP
using its read-only NVMe/APFS xART (`xarm`) provider and ratchet-locks the
measured boot log (`flags=0x06`) before Linux boots; measured boot has no
opt-out. Setting `aurora,sep-csr-attach` to `ro` or `once` selects a
write-once slot (`flags=0x00`). The opt-in boolean `aurora,sep-csr-required`
forces attach and stops boot if unavailable, including under enforce (enforcing
secure boot itself remains opt-in). On cold-boot SEP Macs (such as M1 without
`sepfw-booted`) or when xART is unavailable, non-required attach leaves SEP
untouched. Incomplete measurements prevent sealing. Once attach starts, a
failure stops boot. Only a confirmed lock publishes `aurora,sep-handoff`, with
five DMA reservations, any Aura-allocated DART page-table reservations, and a
separate log reservation.

A T8152 SEP takes about 0.77 s to open its key store. When Stage 2 loads
`boot=` files there, a secondary CPU attaches the SEP while the kernel and
initramfs are read and hashed. Only the attach is early: the log is written and
locked at the same place as before, after the last measurement and before the
next stage. The session's DMA window, DART stream, manifests, OS identity and
ESP must be those of the final device tree, or the boot stops. If the early
attach cannot start, the whole step runs at its old place.

## What a stage that does not enforce trusts

- The ESP. A Stage 1 that does not enforce starts whatever Stage 2 the ESP
  holds, so anyone who can write the ESP already chooses the code that runs.
- The `aura-proxy` request for the same reason. It is an unauthenticated file
  at the ESP root or a boot argument, and it gives a USB host the proxy for 15
  seconds. That is no more than an ESP or NVRAM writer has anyway under such a
  Stage 1, and it is why the request counts as asked for by the owner. A stage
  that enforces, one started by an enforcing stage, and the `secure` flavour
  ignore it.

### Fitting the Stage 2 diagnostic strings

An ESP Stage 2 build defaults to `PACK_LOGS=1` to keep diagnostic strings well
below the DCP log buffer (overridable with `PACK_LOGS=0`); non-`ESP_STAGE2`
builds leave `PACK_LOGS` off. Keep the same linker assertions and check
the resulting image with `python3 tools/stage1_room.py build/aura-raw.elf`.
Changing this setting changes the image. Sign and measure the exact build
selected for deployment.

The compiler checks the original calls before preprocessing. A build step
collects direct `debug_printf` calls with ordinary ASCII literals and packs
them in a shared phrase dictionary with Huffman codes. Empty, dynamic and
long formats, as well as unsupported escapes, retain the original path.
An address unique to this image identifies a packed call and its first
variadic argument selects the message. The decoder uses a 144-byte local
buffer and up to 16 pending 16-bit symbols. It runs at print time, including
during early boot. Track stack use and console timing when validating a
new build. The generator fails if the encoded stream exceeds the 16-bit
offset range or the decoder would exceed its stack bound.

Run `python3 tests/test_pack_logs.py` for the literal and formatting tests.
For a build comparison use one fixed version tag, key and toolchain. Build
`build/aura.bin verify-logo` with packing enabled, disabled and enabled again
in the same build directory. Compare both packed binaries and compare the
disabled binary with a clean build using the same unmodified inputs.
