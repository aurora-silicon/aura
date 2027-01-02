# SPDX-License-Identifier: MIT
"""src/secboot.c on the host: what a stage decides from its build and from the records it checks.

The real secboot.c is built with the defines a stage gets from the Makefile. The Ed25519 check
(rust/src/secboot.rs) is stubbed: these tests are about the decisions around it.
"""

from pathlib import Path
import shutil
import subprocess
import sys
import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]

HEADERS = {
    # src/types.h is for the freestanding target: it defines uintptr_t, ptrdiff_t and ssize_t
    # itself, which a hosted libc whose 64-bit types are not "long" (Darwin) refuses. The host's
    # own types carry the same names here.
    "types.h": r'''
#pragma once
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
#define UNUSED(x) (void)(x)
''',
    "adt.h": r'''
#pragma once
#include "types.h"
extern void *adt;
struct adt_property { char name[32]; u32 size; u8 value[]; };
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);
#define ADT_FOREACH_PROPERTY(adt, node, prop)                                                      \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
''',
    "string.h": "#pragma once\n#include_next <string.h>\n#include <stdlib.h>\n",
    "utils.h": r'''
#pragma once
#include <stdio.h>
#define min(a, b) ((a) < (b) ? (a) : (b))
''',
    "libfdt/libfdt.h": r'''
#pragma once
#include "types.h"
#include <string.h>
/* Pass a verdict flag as dt only for the failed measurement export test. */
static inline int fdt_path_offset(void *dt, const char *p) { return -1; }
static inline int fdt_add_subnode(void *dt, int n, const char *p)
{
    return dt ? 1 : -1;
}
static inline int fdt_subnode_offset(void *dt, int n, const char *p) { return -1; }
static inline int fdt_setprop(void *dt, int n, const char *p, const void *v, int l)
{
    return dt && !strcmp(p, "sha256") ? -1 : 0;
}
static inline int fdt_setprop_u32(void *dt, int n, const char *p, u32 v) { return 0; }
static inline int fdt_setprop_string(void *dt, int n, const char *p, const char *v)
{
    if (dt && !strcmp(p, "verdict")) *(bool *)dt = true;
    return 0;
}
static inline const void *fdt_getprop(void *dt, int n, const char *p, int *l) { return NULL; }
static inline int fdt_delprop(void *dt, int n, const char *p) { return 0; }
''',
    "tinf/tinf.h": r'''
#pragma once
unsigned int tinf_crc32(const void *data, unsigned int length);
''',
}

STUBS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "secboot.h"
#ifdef ESP_STAGE2
#include "sep_csr.h"
/* The sanitizer suite in run-sep-csr.sh covers the real recorder and DT import. */
static int sep_log_cnt;
static char sep_log_comp[16][32];
static u32 sep_log_verdict[16];
void sep_csr_record_failed(void) {}
u32 sep_csr_event_type_for_component(const char *component) { return 0; }
int sep_csr_record(u32 type, u32 verdict, const char *name, const void *data, size_t len)
{
    (void)type; (void)data; (void)len;
    if (sep_log_cnt < 16 && name) {
        strncpy(sep_log_comp[sep_log_cnt], name, sizeof(sep_log_comp[0]) - 1);
        sep_log_comp[sep_log_cnt][sizeof(sep_log_comp[0]) - 1] = 0;
        sep_log_verdict[sep_log_cnt] = verdict;
        sep_log_cnt++;
    }
    return 0;
}
#endif
void *adt;
int adt_path_offset(const void *a, const char *p) { return -1; }
const void *adt_getprop(const void *a, int n, const char *p, u32 *l) { return NULL; }
unsigned int tinf_crc32(const void *data, unsigned int length)
{
    unsigned int crc = ~0u;
    for (const unsigned char *p = data; length--; p++) {
        crc ^= *p;
        for (int k = 0; k < 8; k++)
            crc = crc >> 1 ^ (0xedb88320u & -(crc & 1));
    }
    return ~crc;
}
void aura_sha256(const void *data, size_t size, u8 digest[32]) { memset(digest, 0x5a, 32); }
/* The Ed25519 check: answers what the test sets. */
static u32 verify_verdict = 1; /* bad-format */
static u8 verify_key_id[8];
static u32 verify_form;
u32 aura_secboot_verify(const u8 *body, size_t body_len, const u8 *covered, size_t covered_len,
                        const u8 *pubkey, u32 min_security_version, u32 form, u8 *digest,
                        u32 *security_version, u8 *key_id)
{
    verify_form = form;
    memset(digest, 0x5a, 32);
    *security_version = 1;
    memcpy(key_id, verify_key_id, 8);
    return verify_verdict;
}
'''


def host_source(text, platform=sys.platform):
    """secboot.c as the host's object format takes it.

    The Stage 1 key block sits in an ELF section the linker script places; Mach-O wants the name
    as "segment,section". Nothing here depends on where the block lands.
    """
    if platform == "darwin":
        text = text.replace('section(".data.stage1_config")', 'section("__DATA,stage1_config")')
    return text


def build(tmp_path, name, defines, test, key=None, one_unit=False):
    """Build src/secboot.c with build_cfg.h defines, the stubs and a test main().

    one_unit puts secboot.c in the test's own unit, for tests that fill its static key block.
    """
    src = tmp_path / name / "src"
    stubs = tmp_path / name / "stubs"
    src.mkdir(parents=True)
    (stubs / "libfdt").mkdir(parents=True)
    (stubs / "tinf").mkdir()
    (src.parent / "build").mkdir()
    shutil.copy(ROOT / "src/secboot.h", src / "secboot.h")
    if "ESP_STAGE2" in defines:
        shutil.copy(ROOT / "src/sep_csr.h", src / "sep_csr.h")
    (src / "secboot.c").write_text(host_source((ROOT / "src/secboot.c").read_text()))
    for f, text in HEADERS.items():
        (stubs / f).write_text(text)
    (src.parent / "build/build_cfg.h").write_text("".join(f"#define {d} 1\n" for d in defines))
    pub = key or ROOT / "data/secboot/test-ed25519.pub"
    tool = ["python3", "-I", str(ROOT / "tools/secboot_sign.py"), "c-header", str(pub)]
    # As the Makefile makes it: with the id of the published test key.
    made = subprocess.run(tool + ["--test-pub", str(ROOT / "data/secboot/test-ed25519.pub")],
                          capture_output=True, text=True)
    if made.returncode:  # an older signer
        made = subprocess.run(tool, capture_output=True, text=True, check=True)
    header = made.stdout
    (src.parent / "build/secboot_key.h").write_text(header)
    (src / "test.c").write_text(STUBS + ('#include "secboot.c"\n' if one_unit else "") + test)
    binary = src.parent / name
    units = [] if one_unit else [str(src / "secboot.c")]
    subprocess.run(
        host_cc() + ["-std=gnu11", "-w", "-I", str(src), "-I", str(stubs), *units,
                     str(src / "test.c"), "-o", str(binary)],
        check=True)
    return binary


def run(binary):
    r = subprocess.run([str(binary)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout


UNREQUESTED = r'''
/* Older trees have no secboot_unrequested_proxy_allowed(): every window went by the other check. */
bool secboot_unrequested_proxy_allowed(void) __attribute__((weak));
int main(void)
{
    bool asked = secboot_host_proxy_allowed();
    bool unasked = secboot_unrequested_proxy_allowed ? secboot_unrequested_proxy_allowed() : asked;
    printf("asked %d unasked %d\n", asked, unasked);
    return 0;
}
'''


def test_only_a_lab_stage1_gives_an_unrequested_proxy(tmp_path):
    cases = {
        # A release Stage 1: windows someone asks for, nothing else.
        "stage1": (["CHAINLOADING"], "asked 1 unasked 0"),
        "stage1-audit": (["CHAINLOADING", "SECBOOT_AUDIT"], "asked 1 unasked 0"),
        # A lab Stage 1 keeps the recovery window and the fallbacks.
        "stage1-lab": (["CHAINLOADING", "LAB_PROXY"], "asked 1 unasked 1"),
        # Later stages, which an earlier stage chose to start, keep their fallbacks.
        "stage2": (["CHAINLOADING", "ESP_STAGE2"], "asked 1 unasked 1"),
        "plain": ([], "asked 1 unasked 1"),
        # An enforcing stage gives a host nothing.
        "stage1-lab-enforce": (["CHAINLOADING", "LAB_PROXY", "SECBOOT_ENFORCE"],
                               "asked 0 unasked 0"),
        "stage2-enforce": (["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"],
                           "asked 0 unasked 0"),
    }
    for name, (defines, want) in cases.items():
        out = run(build(tmp_path, name, defines, UNREQUESTED))
        assert want in out, (name, out)


TEST_KEY_ID = "0x6e, 0xf2, 0xba, 0xe2, 0xee, 0xe5, 0x77, 0xcb"  # key_id(test-ed25519.pub)

CHAINLOAD = r"""
/* An image with an aura_sig trailer; the stubbed check answers verify_verdict. */
static int chainload(void)
{
    static u8 img[0x100 + 0x1000 + 16];
    size_t size = sizeof(img);
    memcpy(img + 0x100, "aura_sig", 8);
    u64 off = 0x100;
    memcpy(img + size - 16, &off, 8);
    memcpy(img + size - 8, "AURSIGT1", 8);
    char *vars[4];
    size_t n = 0;
    return secboot_check_chainload(img, &size, vars, &n, 4);
}
"""

TEST_KEY = CHAINLOAD + r"""
int main(int argc, char **argv)
{
    static const u8 test_id[8] = {TEST_KEY_ID};
    static const u8 other_id[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    verify_verdict = 0;
    memcpy(verify_key_id, argv[1][0] == 't' ? test_id : other_id, 8);
#if defined(SECBOOT_AUDIT) && !defined(ESP_STAGE2)
    if (argc > 2) { /* a key block as fill-keys writes it */
        FILE *f = fopen(argv[2], "rb");
        assert(f && fread(&key_block, 1, sizeof(key_block), f) == sizeof(key_block));
        fclose(f);
        assert(secboot_enforcing());
    }
#endif
    printf("ret %d\n", chainload());
    return 0;
}
""".replace("TEST_KEY_ID", TEST_KEY_ID)


def sign_tool(*args):
    return subprocess.run(["python3", "-I", str(ROOT / "tools/secboot_sign.py"), *map(str, args)],
                          capture_output=True, text=True)


def chainload_with(binary, key, block=None):
    args = [str(binary), key] + ([str(block)] if block else [])
    r = subprocess.run(args, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout


def test_a_test_key_signature_is_not_reported_as_verified(tmp_path):
    (tmp_path / "own.pub").write_bytes(bytes(range(32)))
    test_pub = ROOT / "data/secboot/test-ed25519.pub"
    # The key block of a Stage 1, filled with the test key and enforce.
    empty = tmp_path / "block.bin"
    empty.write_bytes(b"AURORA-S1-KEY01\0" + (1).to_bytes(4, "little") + bytes(144))
    block = tmp_path / "block-enforce.bin"
    filled = sign_tool("fill-keys", "--pub", test_pub, "--enforce", "--test-key", empty, block)
    if filled.returncode:  # an older signer has no --test-key
        filled = sign_tool("fill-keys", "--pub", test_pub, "--enforce", empty, block)
    assert filled.returncode == 0, filled.stderr

    for defines in (["CHAINLOADING", "SECBOOT_ENFORCE"], ["CHAINLOADING", "SECBOOT_AUDIT"],
                    ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"]):
        name = "-".join(defines)
        binary = build(tmp_path, name, defines, TEST_KEY, one_unit=True)
        out = chainload_with(binary, "test")
        # Never verified. A stage that does not enforce runs it; an enforcing one refuses it.
        assert "next stage: test-key" in out, out
        assert ("ret -1" if "SECBOOT_ENFORCE" in defines else "ret 0") in out, (defines, out)
        # A test build (SECBOOT_TEST_KEY=1) runs it, still as test-key.
        allowed = build(tmp_path, name + "-test", defines + ["SECBOOT_ALLOW_TEST_KEY"], TEST_KEY,
                        one_unit=True)
        out = chainload_with(allowed, "test")
        assert "next stage: test-key" in out and "ret 0" in out, (defines, out)
        if defines == ["CHAINLOADING", "SECBOOT_AUDIT"]:
            # An audit Stage 1 whose key block asks for enforce decides the same at run time.
            out = chainload_with(binary, "test", block)
            assert "next stage: test-key" in out and "ret -1" in out, out
            out = chainload_with(allowed, "test", block)
            assert "next stage: test-key" in out and "ret 0" in out, out
        # Another trusted key: verified, as before.
        other = build(tmp_path, name + "-own", defines, TEST_KEY, key=tmp_path / "own.pub",
                      one_unit=True)
        out = chainload_with(other, "own")
        assert "next stage: verified" in out and "ret 0" in out, out


def make_dry(*args):
    return subprocess.run(["make", "-n", "-C", str(ROOT), "CHAINLOADING=1", *args, "build-cfg"],
                          capture_output=True, text=True)


def test_enforcing_and_secure_builds_refuse_the_test_key(tmp_path):
    own = tmp_path / "own.pub"
    own.write_bytes(bytes(range(32)))
    for build_args in (["SECBOOT=enforce"], ["SECBOOT=audit", "SECBOOT_FLAVOUR=secure"],
                       ["SECBOOT=enforce", "SECBOOT_FLAVOUR=secure"],
                       ["SECBOOT=enforce", f"SECBOOT_PUBKEY={ROOT}/data/secboot/test-ed25519.pub"]):
        r = make_dry(*build_args)
        assert r.returncode != 0 and "published test key" in r.stderr, (build_args, r.stderr)
        test_build = make_dry(*build_args, "SECBOOT_TEST_KEY=1")
        assert test_build.returncode == 0, build_args
        # The stage is told it is a test build: only then does it run test-key images.
        assert "#define $i" in test_build.stdout and "SECBOOT_ALLOW_TEST_KEY" in test_build.stdout
        own_key = [a for a in build_args if not a.startswith("SECBOOT_PUBKEY=")]
        own_build = make_dry(*own_key, f"SECBOOT_PUBKEY={own}")
        assert own_build.returncode == 0, build_args
        assert "SECBOOT_ALLOW_TEST_KEY" not in own_build.stdout
    # Builds that do not enforce keep the default.
    assert make_dry("SECBOOT=audit").returncode == 0
    assert make_dry().returncode == 0


FORMS = CHAINLOAD + r"""
int main(void)
{
    static u8 payloads[0x1000 + 64];
    memcpy(payloads, "aura_sig", 8);
    u32 size = 0x1000;
    memcpy(payloads + 8, &size, 4);
    u64 covered = 64;
    memcpy(payloads + 12 + 24, &covered, 8);
    u8 *next;
    verify_verdict = 0;
    secboot_check_payloads(payloads, &next);
    printf("payloads form %u\n", verify_form);
    chainload();
    printf("image form %u\n", verify_form);
    return 0;
}
"""


def test_each_check_asks_for_its_own_form(tmp_path):
    out = run(build(tmp_path, "forms", ["CHAINLOADING", "SECBOOT_AUDIT"], FORMS))
    assert "payloads form 1" in out and "image form 2" in out, out


CHAIN = r"""
/* Older trees ignore the line. */
void secboot_note_chosen(const char *line) __attribute__((weak));
int main(int argc, char **argv)
{
    char line[200];
    snprintf(line, sizeof(line), "chosen.aurora,measure-0=stage1;%s;next-stage;verified;"
             "6ef2bae2eee577cb;1;%064d", argv[1], 0);
    if (secboot_note_chosen) {
        secboot_note_chosen("chosen.aurora,stage1-flavour=dev");
        secboot_note_chosen(line);
    }
    printf("boot= %d proxy %d\n", secboot_allow_unverified("an ESP boot= kernel"),
           secboot_host_proxy_allowed());
    return 0;
}
"""


def test_a_stage_started_by_an_enforcing_stage_enforces_too(tmp_path):
    # Stage 2 as the distributions build it (no SECBOOT), and an audit one.
    for defines in (["CHAINLOADING", "ESP_STAGE2"], ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"]):
        binary = build(tmp_path, "-".join(defines), defines, CHAIN)
        out = subprocess.run([str(binary), "enforce"], capture_output=True, text=True).stdout
        assert "boot= 0 proxy 0" in out, (defines, out)
        for policy in ("audit", "off"):
            out = subprocess.run([str(binary), policy], capture_output=True, text=True).stdout
            assert "boot= 1 proxy 1" in out, (defines, policy, out)


LOAD = r"""
static char *vars[24];
static size_t var_cnt;
/* An earlier stage's measure line, as payload.c hands it over; "none" for a stage started alone. */
static void earlier_stage(const char *policy)
{
    static char line[200];
    snprintf(line, sizeof(line), "chosen.aurora,measure-0=stage1;%s;next-stage;verified;"
             "0102030405060708;1;%064d", policy, 0);
    if (strcmp(policy, "none"))
        secboot_note_chosen(line);
}
/* Chainload an image, with or without an aura_sig trailer, with `used` of `capacity` vars taken. */
static int load(bool trailer, size_t used, size_t capacity, const char *filler)
{
    static u8 img[0x100 + 0x1000 + 16];
    size_t size = sizeof(img);
    memset(img, 0, sizeof(img));
    if (trailer) {
        u64 off = 0x100;
        memcpy(img + 0x100, "aura_sig", 8);
        memcpy(img + size - 16, &off, 8);
        memcpy(img + size - 8, "AURSIGT1", 8);
    }
    for (size_t i = 0; i < used; i++)
        vars[i] = (char *)filler;
    var_cnt = used;
    return secboot_check_chainload(img, &size, vars, &var_cnt, capacity);
}
"""

CHAIN_TARGET = LOAD + r"""
int main(int argc, char **argv)
{
    earlier_stage(argv[1]);
    printf("unsigned %d\n", load(false, 0, 4, ""));
    verify_verdict = 0;
    printf("good %d\n", load(true, 0, 4, ""));
    verify_verdict = 3;
    printf("bad %d\n", load(true, 0, 4, ""));
    return 0;
}
"""


def test_a_stage_started_by_an_enforcing_stage_refuses_an_unverified_next_stage(tmp_path):
    (tmp_path / "own.pub").write_bytes(bytes(range(32)))
    cases = {
        # Stage 2 as the distributions build it cannot verify anything: with or without a
        # trailer, the image is not verified.
        ("CHAINLOADING", "ESP_STAGE2"): "unsigned -1\ngood -1\nbad -1\n",
        # An audit Stage 2 can: it goes on with what its key signed, and nothing else.
        ("CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"): "unsigned -1\ngood 0\nbad -1\n",
    }
    for defines, enforced in cases.items():
        binary = build(tmp_path, "-".join(defines), list(defines), CHAIN_TARGET,
                       key=tmp_path / "own.pub")
        results = lambda out: "".join(l + "\n" for l in out.splitlines()
                                      if l.split()[0] in ("unsigned", "good", "bad"))
        out = subprocess.run([str(binary), "enforce"], capture_output=True, text=True).stdout
        assert results(out) == enforced, (defines, out)
        # Started alone, or by a stage that does not enforce: as the stage was built.
        for policy in ("audit", "off", "none"):
            out = subprocess.run([str(binary), policy], capture_output=True, text=True).stdout
            assert results(out) == "unsigned 0\ngood 0\nbad 0\n", (defines, policy, out)


HAND_ON = LOAD + r"""
static void report(const char *name, int ret, size_t used)
{
    /* The line this stage added for the next one, if any: its stage and policy fields. */
    char *line = var_cnt > used ? strchr(vars[used], '=') + 1 : "-";
    char *end = strchr(line, ';');
    end = end ? strchr(end + 1, ';') : NULL;
    printf("%s %d %.*s\n", name, ret, end ? (int)(end - line) : 1, line);
}
int main(int argc, char **argv)
{
    earlier_stage(argv[1]);
    verify_verdict = 0;
    report("room", load(true, 3, 4, "chosen.owner=1"), 3);
    /* The list is shared with the owner's chosen lines and the loader's own. */
    report("full", load(true, 4, 4, "chosen.owner=1"), 4);
    /* The next stage reads measure-0 to measure-9. */
    report("ten", load(true, 10, 24, "chosen.aurora,measure-0=x"), 10);
    return 0;
}
"""


def test_an_enforcing_stage_hands_over_only_with_its_policy(tmp_path):
    (tmp_path / "own.pub").write_bytes(bytes(range(32)))
    cases = [
        # An enforcing Stage 1: the next stage enforces because of this line, so no line, no
        # hand-over.
        (["CHAINLOADING", "SECBOOT_ENFORCE"], "none",
         "room 0 stage1;enforce\nfull -1 -\nten -1 -\n"),
        # A stage that does not enforce goes on without the line, as before.
        (["CHAINLOADING", "SECBOOT_AUDIT"], "none", "room 0 stage1;audit\nfull 0 -\nten 0 -\n"),
        (["CHAINLOADING"], "none", "room 0 stage1;off\nfull 0 -\nten 0 -\n"),
        (["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], "audit",
         "room 0 stage2;audit\nfull 0 -\nten 0 -\n"),
        # A stage started by an enforcing one passes that policy on with what it verified.
        (["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], "enforce",
         "room 0 stage2;enforce\nfull -1 -\nten -1 -\n"),
    ]
    for defines, earlier, want in cases:
        name = "-".join(defines)
        binary = tmp_path / name / name
        if not binary.exists():
            build(tmp_path, name, defines, HAND_ON, key=tmp_path / "own.pub")
        out = subprocess.run([str(binary), earlier], capture_output=True, text=True).stdout
        got = "".join(l + "\n" for l in out.splitlines()
                      if l.split()[0] in ("room", "full", "ten"))
        assert got == want, (defines, earlier, out)


SCAN = r"""
/* Signed payloads, then what follows them; the scan as payload_run() walks it, one line a call. */
static u8 buf[0x2000];
static size_t tail(size_t at, const void *bytes, size_t len)
{
    memcpy(buf + at, bytes, len);
    return at + len;
}
int main(int argc, char **argv)
{
    u32 size = 0x100;
    u64 covered = 0x40;
    memcpy(buf, "aura_sig", 8);
    memcpy(buf + 8, &size, 4);
    memcpy(buf + 12 + 24, &covered, 8);
    size_t at = size + covered;
    if (!strcmp(argv[1], "trailer")) {
        /* The image trailer a Stage 1 older than it leaves in place, its lines after the footer. */
        u32 record = 12 + 104;
        u64 off = at;
        memcpy(buf + at, "aura_sig", 8);
        memcpy(buf + at + 8, &record, 4);
        at = tail(at + record, &off, 8);
        at = tail(at, "AURSIGT1", 8);
    }
    strcpy((char *)buf + at, argv[2]);
    u8 *p;
    verify_verdict = 0;
    printf("payloads %d\n", secboot_check_payloads(buf, &p));
    p += covered;
    while (p && (p = secboot_payload_next(p)) && *p) {
        u8 *nl = memchr(p, '\n', 256);
        printf("handed %.*s\n", (int)(nl - p), p);
        p = nl + 1;
    }
    printf("end %s\n", p ? "of the lines" : "at unsigned data");
    return 0;
}
"""


def scan(binary, case, lines):
    out = subprocess.run([str(binary), case, lines], capture_output=True, text=True).stdout
    return "".join(l + "\n" for l in out.splitlines()
                   if l.split()[0] in ("payloads", "handed", "end"))


def enforcing_scan(tmp_path):
    (tmp_path / "own.pub").write_bytes(bytes(range(32)))
    defines = ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"]
    return build(tmp_path, "scan", defines, SCAN, key=tmp_path / "own.pub")


def test_an_enforcing_stage_hands_on_the_loader_lines_after_its_signed_payloads(tmp_path):
    binary = enforcing_scan(tmp_path)
    # A post-M4 Stage 1 appends the SART it restarts ANS with; a stage that drove the display
    # names the endpoints it left running. Without them the next stage loses its disk or panel.
    lines = ("nvme.sart=0x1,0x2\nchainload=evil\ndcp.afk-live=dcp:1\nboot=evil\n"
             "chosen.aurora,trial=1\n\x1f\x8b\x08")
    assert scan(binary, "lines", lines) == (
        "payloads 0\nhanded nvme.sart=0x1,0x2\nhanded dcp.afk-live=dcp:1\n"
        "handed chosen.aurora,trial=1\nend at unsigned data\n")


def test_an_enforcing_stage_reads_the_loader_lines_after_an_image_trailer(tmp_path):
    binary = enforcing_scan(tmp_path)
    # A Stage 1 older than the image trailer leaves it in place and appends its lines after it.
    lines = ("chosen.asahi,efi-system-partition=ESP\nnvme.adopt=1\nchainload=evil\n"
             "chosen.aurora,trial=1\n")
    assert scan(binary, "trailer", lines) == (
        "payloads 0\nhanded chosen.asahi,efi-system-partition=ESP\nhanded nvme.adopt=1\n"
        "handed chosen.aurora,trial=1\nend of the lines\n")


@pytest.mark.parametrize("esp_stage2", [True, False])
def test_the_payload_scan_goes_on_after_an_image_trailer(tmp_path, esp_stage2):
    """An ESP Stage 2 reads the lines after an image trailer; Stage 1 still stops there."""
    payload = (ROOT / "src/payload.c").read_text()
    consts = payload[payload.index("#define PAYLOAD_PREFIX_LEN"):
                     payload.index("static const u8 initramfs_magic[]")]
    record = payload[payload.index("static size_t payload_record("):]
    record = record[:record.index("\n}\n") + 3]
    branch = "payload_record(p, sig_magic, sizeof sig_magic))) {"
    branch = payload[payload.index(branch) + len(branch):
                     payload.index("} else if ((hdr = payload_record(p, initramfs_magic")]
    test = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
static void payload_scan_stopped(void) {}
CONSTS
RECORD
static void *sig_record(u8 *p)
{
    size_t hdr;
    if ((hdr = payload_record(p, sig_magic, sizeof sig_magic))) {
BRANCH
    }
    return NULL;
}
int main(void)
{
    static u8 buf[0x400];
    u32 size = 0x100;
    memcpy(buf, "aura_sig", 8);
    memcpy(buf + 8, &size, 4);
    /* A payloads record: the payloads follow it. */
    assert(sig_record(buf) == buf + size);
    /* An image trailer: its offset and footer, then the lines a Stage 1 appended. */
    size = 12 + 104;
    memcpy(buf + 8, &size, 4);
    u64 off = 0;
    memcpy(buf + size, &off, 8);
    memcpy(buf + size + 8, "AURSIGT1", 8);
    strcpy((char *)buf + size + 16, "nvme.adopt=1\n");
#ifdef ESP_STAGE2
    assert(sig_record(buf) == buf + size + 16);
#else
    assert(sig_record(buf) == NULL);
#endif
    printf("ok\n");
    return 0;
}
'''.replace("CONSTS", consts).replace("RECORD", record).replace("BRANCH", branch)
    (tmp_path / "sig.c").write_text(test)
    subprocess.run(host_cc() + ["-std=gnu11", "-w"] + (["-DESP_STAGE2"] if esp_stage2 else []) +
                   [str(tmp_path / "sig.c"), "-o", str(tmp_path / "sig")], check=True)
    out = run(tmp_path / "sig")
    assert out.endswith("ok\n")
    # aurora-secboot (stage2 sign) checks an ESP Stage 2 for this text.
    marker = "Found an image trailer, reading the loader lines after it\n"
    assert (marker in out) == esp_stage2


def test_the_payload_scan_hands_chosen_lines_to_secboot():
    payload = (ROOT / "src/payload.c").read_text()
    branch = payload[payload.index('if (IS_VAR("chosen.")) {'):]
    assert branch.index("secboot_note_chosen((char *)*p);") < branch.index("} else if")
    # boot= and the proxy are decided after the scan that reads the lines.
    run = payload[payload.index("int payload_run(void)"):]
    assert run.index("payload_scanned = true;") < run.index("boot_storage_load(")


def test_the_harness_builds_for_a_darwin_host():
    # CI runs these tests on macOS too: the stubs carry no target-only type, and the key block's
    # section is named the way Mach-O accepts.
    assert "uintptr_t;" not in HEADERS["types.h"] and "ssize_t;" not in HEADERS["types.h"]
    source = (ROOT / "src/secboot.c").read_text()
    assert 'section(".data.stage1_config")' in source
    assert 'section("__DATA,stage1_config")' in host_source(source, "darwin")
    assert host_source(source, "linux") == source


PAYLOAD_VERDICT = r"""
static u8 buf[0x400];
int main(int argc, char **argv)
{
    static const u8 test_id[8] = {TEST_KEY_ID};
    static const u8 own_id[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const char *mode = argv[1];
    u32 rec_size = 0x100;
    u64 covered = 0x80;
    memset(buf, 0, sizeof(buf));
    if (strcmp(mode, "unsigned")) {
        memcpy(buf, "aura_sig", 8);
        memcpy(buf + 8, &rec_size, 4);
        memcpy(buf + 12 + 24, &covered, 8);
    }
    if (!strcmp(mode, "verified")) {
        verify_verdict = 0;
        memcpy(verify_key_id, own_id, 8);
    } else if (!strcmp(mode, "test-key")) {
        verify_verdict = 0;
        memcpy(verify_key_id, test_id, 8);
    } else if (!strcmp(mode, "bad-sig")) {
        verify_verdict = 3;
        memcpy(verify_key_id, own_id, 8);
    } else {
        verify_verdict = 1;
    }
    u8 *p = NULL;
    int ret = secboot_check_payloads(buf, &p);
    u8 *base = !strcmp(mode, "unsigned") ? buf : buf + rec_size;
    enum secboot_verdict v_start = secboot_payload_verdict(base, 0x20);
    enum secboot_verdict v_end = secboot_payload_verdict(base + 0x40, 0x40);
    enum secboot_verdict v_straddle = secboot_payload_verdict(base + 0x40, 0x41);
    enum secboot_verdict v_after = secboot_payload_verdict(base + 0x80, 0x10);
    enum secboot_verdict v_before = secboot_payload_verdict(buf, 0x10);
    enum secboot_verdict v_zero = secboot_payload_verdict(base, 0);
    enum secboot_verdict v_null = secboot_payload_verdict(NULL, 0x10);
    enum secboot_verdict v_overflow = secboot_payload_verdict(base + 0x10, SIZE_MAX);
    if (!ret) {
        secboot_measure("dtb", base, 0x20, v_start);
        secboot_measure("kernel", base + 0x40, 0x40, v_end);
    }
    printf("ret=%d start=%d end=%d straddle=%d after=%d before=%d zero=%d null=%d ovf=%d\n",
           ret, v_start, v_end, v_straddle, v_after, v_before, v_zero, v_null, v_overflow);
#ifdef ESP_STAGE2
    for (int i = 0; i < sep_log_cnt; i++)
        printf("sep %s %u\n", sep_log_comp[i], sep_log_verdict[i]);
#endif
    return 0;
}
""".replace("TEST_KEY_ID", TEST_KEY_ID)


def test_payload_verdict_boundaries_and_sep_log(tmp_path):
    (tmp_path / "own.pub").write_bytes(bytes(range(32)))
    cases = [
        ("enforce", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"], tmp_path / "own.pub",
         "verified", "ret=0 start=0 end=0 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 0", "sep kernel 0"]),
        ("enforce-bad", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"], tmp_path / "own.pub",
         "bad-sig", "ret=-1 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         []),
        ("enforce-unsig", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"], tmp_path / "own.pub",
         "unsigned", "ret=-1 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         []),
        ("enforce-tk-deny", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"], None,
         "test-key", "ret=-1 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         []),
        ("enforce-tk-allow", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE",
                              "SECBOOT_ALLOW_TEST_KEY"], None,
         "test-key", "ret=0 start=7 end=7 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 7", "sep kernel 7"]),
        ("audit-verified", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], tmp_path / "own.pub",
         "verified", "ret=0 start=0 end=0 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 0", "sep kernel 0"]),
        ("audit-bad", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], tmp_path / "own.pub",
         "bad-sig", "ret=0 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 6", "sep kernel 6"]),
        ("audit-unsig", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], tmp_path / "own.pub",
         "unsigned", "ret=0 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 6", "sep kernel 6"]),
        ("off-verified", ["CHAINLOADING", "ESP_STAGE2"], tmp_path / "own.pub",
         "verified", "ret=0 start=6 end=6 straddle=6 after=6 before=6 zero=6 null=6 ovf=6",
         ["sep dtb 6", "sep kernel 6"]),
    ]
    for name, defines, key, mode, want_line, want_sep in cases:
        binary = build(tmp_path, name, defines, PAYLOAD_VERDICT, key=key)
        r = subprocess.run([str(binary), mode], capture_output=True, text=True)
        assert r.returncode == 0, (name, r.stdout + r.stderr)
        assert want_line in r.stdout, (name, r.stdout)
        sep_lines = [l for l in r.stdout.splitlines() if l.startswith("sep ")]
        assert sep_lines == want_sep, (name, sep_lines, r.stdout)


PAYLOAD_E2E_STUBS = {
    "adt.h": r"""
#pragma once
#include "types.h"
extern void *adt;
struct adt_property { char name[32]; u32 size; u8 value[]; };
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);
#define ADT_FOREACH_PROPERTY(adt, node, prop)                                                      \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
""",
    "assert.h": "#pragma once\n#include_next <assert.h>\n",
    "boot_options.h": "",
    "boot_storage.h": r"""
#pragma once
#include "types.h"
struct kernel_header;
int boot_storage_load(const char *spec, struct kernel_header **kernel, void **fdt);
int boot_storage_load_direct(const char *spec, struct kernel_header **kernel, void **fdt,
                             bool *used_esp_dtb, const char **cmdline_out);
void boot_storage_log_checkpoint(const char *tag);
void boot_storage_clear_esp_log(void);
void boot_storage_log_payload_rejection(const char *uuid);
""",
    "chainload.h": r"""
#pragma once
#include "types.h"
struct next_stage_s { void *entry; };
extern struct next_stage_s next_stage;
int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t cap);
""",
    "cpufreq.h": r"""
#pragma once
#include "types.h"
void cpufreq_init(void);
void cpufreq_payload_boost(bool on);
""",
    "display.h": r"""
#pragma once
#include "types.h"
#define DCP_HANDOFF 0
void display_configure(const char *cfg);
void display_configure_second(const char *cfg);
bool display_set_afk_live(const char *val);
int display_shutdown(int mode);
""",
    "firmware.h": r"""
#pragma once
enum fw_version { V26_6_2 = 1, V27_0 = 2 };
enum fw_version firmware_os_components(void);
""",
    "heapblock.h": r"""
#pragma once
#include "types.h"
void *heapblock_alloc_aligned(size_t size, size_t align);
""",
    "kboot.h": r"""
#pragma once
#include "types.h"
struct kernel_header {
    u32 code[2];
    u64 text_offset;
    u64 image_size;
    u64 flags;
    u64 res2;
    u64 res3;
    u64 res4;
    u32 magic;
    u32 res5;
};
void kboot_set_initrd(void *start, size_t size);
void kboot_request_hibernate_layout(bool on);
void kboot_request_hibernate_resume_boot(bool on);
void kboot_delete_chosen(const char *name);
int kboot_set_chosen(const char *name, const char *value);
size_t kboot_chosen_free(void);
void kboot_set_config_lost(void);
int kboot_prepare_dt(void *fdt);
int kboot_boot(struct kernel_header *kernel);
""",
    "mitigations.h": r"""
#pragma once
void mitigations_configure(const char *cfg);
int mitigations_perform(void);
""",
    "nvme.h": r"""
#pragma once
#include "types.h"
extern bool nvme_keep_running_for_linux;
bool nvme_set_sart_var(const char *val);
bool nvme_post_m4_passed_off(void);
bool nvme_keep_for_kboot(bool keep);
bool nvme_init(void);
bool nvme_shutdown(void);
""",
    "payload_profile.h": r"""
#pragma once
#include "types.h"
int payload_profile_rank_fw(const void *fdt, bool is_26_6_2, bool is_27_0);
""",
    "smp.h": r"""
#pragma once
#include "types.h"
#define MAX_CPUS 4
extern int boot_cpu_idx;
int smp_start_secondaries(void);
bool smp_is_alive(int cpu);
int smp_call_sync0(int cpu, void (*fn)(void));
int smp_call_all_sync0(void *fn, int *errors);
""",
    "stage1_config.h": r"""
#pragma once
const char *stage1_config_target(void);
const char *stage1_config_esp_uuid(void);
""",
    "string.h": "#pragma once\n#include <ctype.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include_next <string.h>\n",
    "utils.h": r"""
#pragma once
#include "types.h"
#include <stdio.h>
#include <stdlib.h>
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(x) (1UL << (x))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define T8152 0x8152
#define ACTLR_EL1 0
extern u8 _base[];
extern u8 _payload_start[];
extern int chip_id;
static inline u64 mrs(int reg) { UNUSED(reg); return 0; }
static inline void msr(int reg, u64 val) { UNUSED(reg); UNUSED(val); }
""",
    "minilzlib/minlzma.h": r"""
#pragma once
#include "types.h"
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size);
""",
}

PAYLOAD_E2E_MAIN = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "libfdt/libfdt.h"
#include "payload.h"
#include "secboot.h"
#include "sep_csr.h"

void *adt = (void *)1;
u8 _base[64];
_Alignas(8) u8 _payload_start[256 * 1024];
int chip_id = 0;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s { void *entry; } next_stage = {0};

static u8 aligned_heap[6 << 20];
static size_t heap_off;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    uintptr_t base = ((uintptr_t)aligned_heap + (2 << 20) - 1) & ~(uintptr_t)((2 << 20) - 1);
    size_t pos = (heap_off + align - 1) & ~(align - 1);
    assert(base + pos + size <= (uintptr_t)aligned_heap + sizeof(aligned_heap));
    heap_off = pos + size;
    return (void *)(base + pos);
}

int adt_path_offset(const void *a, const char *p) { (void)a; (void)p; return -1; }
const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a; (void)node;
    if (!strcmp(name, "target-type")) {
        if (len) *len = 5;
        return "J313";
    }
    return NULL;
}
int boot_storage_load(const char *s, struct kernel_header **k, void **f)
{ (void)s; (void)k; (void)f; return -1; }
int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f, bool *u,
                             const char **c)
{ (void)s; (void)k; (void)f; (void)u; (void)c; return -1; }
void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
void boot_storage_clear_esp_log(void) {}
void boot_storage_log_payload_rejection(const char *uuid) { (void)uuid; }
int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{ (void)s; (void)v; (void)c; (void)cap; return -1; }
void cpufreq_init(void) {}
void cpufreq_payload_boost(bool on) { (void)on; }
void display_configure(const char *c) { (void)c; }
void display_configure_second(const char *c) { (void)c; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_shutdown(int m) { (void)m; return 0; }
enum fw_version { V26_6_2 = 1, V27_0 = 2 };
enum fw_version firmware_os_components(void) { return V26_6_2; }
void kboot_set_initrd(void *start, size_t size) { (void)start; (void)size; }
void kboot_request_hibernate_layout(bool on) { (void)on; }
void kboot_request_hibernate_resume_boot(bool on) { (void)on; }
void kboot_delete_chosen(const char *n) { (void)n; }
int kboot_set_chosen(const char *n, const char *v) { (void)n; (void)v; return 0; }
size_t kboot_chosen_free(void) { return 16; }
void kboot_set_config_lost(void) {}
void mitigations_configure(const char *c) { (void)c; }
int mitigations_perform(void) { return 0; }
bool nvme_set_sart_var(const char *v) { (void)v; return false; }
bool nvme_post_m4_passed_off(void) { return false; }
bool nvme_keep_for_kboot(bool keep) { (void)keep; return false; }
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { return true; }
int smp_start_secondaries(void) { return 0; }
bool smp_is_alive(int cpu) { (void)cpu; return false; }
int smp_call_sync0(int cpu, void (*fn)(void)) { (void)cpu; (void)fn; return 0; }
int smp_call_all_sync0(void *fn, int *errors) { (void)fn; (void)errors; return 0; }
const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size)
{ (void)in; (void)in_size; (void)out; (void)out_size; return false; }

/* Rank 1 for base apple,j313 DT, rank 2 if it carries a "high-rank" property. */
int payload_profile_rank_fw(const void *fdt, bool is_26_6_2, bool is_27_0)
{
    (void)is_26_6_2; (void)is_27_0;
    return fdt_getprop(fdt, 0, "high-rank", NULL) ? 2 : 1;
}

static u8 prepared_dt[16384];
int kboot_prepare_dt(void *fdt)
{
    assert(!fdt_open_into(fdt, prepared_dt, sizeof(prepared_dt)));
    if (fdt_path_offset(prepared_dt, "/chosen") < 0)
        assert(fdt_add_subnode(prepared_dt, 0, "chosen") >= 0);
    secboot_export_fdt(prepared_dt);
    return 0;
}
int kboot_boot(struct kernel_header *k) { (void)k; return 0; }
void t8152_usb_reset_early(const void *fdt) { (void)fdt; }
void t8152_usb_reset_early_wait(void) {}

extern void sha256(const void *data, size_t len, u8 out[32]);
void aura_sha256(const void *data, size_t size, u8 digest[32]) { sha256(data, size, digest); }

static u32 verify_verdict = 1;
static u8 verify_key_id[8];
u32 aura_secboot_verify(const u8 *body, size_t body_len, const u8 *covered, size_t covered_len,
                        const u8 *pubkey, u32 min_security_version, u32 form, u8 *digest,
                        u32 *security_version, u8 *key_id)
{
    (void)body; (void)body_len; (void)pubkey; (void)min_security_version; (void)form;
    aura_sha256(covered, covered_len, digest);
    *security_version = 1;
    memcpy(key_id, verify_key_id, 8);
    return verify_verdict;
}

int main(int argc, char **argv)
{
    static const u8 test_id[8] = {TEST_KEY_ID};
    static const u8 own_id[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    assert(argc == 3);
    const char *blob_path = argv[1];
    const char *mode = argv[2];

    FILE *f = fopen(blob_path, "rb");
    assert(f);
    size_t n = fread(_payload_start, 1, sizeof(_payload_start) - 16, f);
    fclose(f);
    memset(_payload_start + n, 0, 16);

    if (!strcmp(mode, "verified")) {
        verify_verdict = 0;
        memcpy(verify_key_id, own_id, 8);
    } else if (!strcmp(mode, "test-key")) {
        verify_verdict = 0;
        memcpy(verify_key_id, test_id, 8);
    } else if (!strcmp(mode, "bad-sig")) {
        verify_verdict = 3;
        memcpy(verify_key_id, own_id, 8);
    } else {
        verify_verdict = 1;
    }

    sep_csr_reset();
    int ret = payload_run();
    const struct sep_csr_log *log = sep_csr_get_log();
    printf("ret=%d count=%u failed=%d\n", ret, log->count, log->record_failed ? 1 : 0);
    for (u32 i = 0; i < log->count; i++) {
        printf("mbl %s type=%u verdict=%u len=%u\n", log->entries[i].component,
               log->entries[i].event_type, log->entries[i].verdict, log->entries[i].data_len);
    }
    if (!ret) {
        u8 wire[4096];
        size_t wlen = 0;
        assert(!sep_csr_finalize_log((struct sep_csr_log *)log, SEP_CSR_FLAG_RACHET_LOCK, wire,
                                     sizeof(wire), &wlen));
        int bs = fdt_path_offset(prepared_dt, "/chosen/aurora,boot-security");
        assert(bs >= 0);
        int sub;
        fdt_for_each_subnode(sub, prepared_dt, bs) {
            const char *comp = fdt_getprop(prepared_dt, sub, "component", NULL);
            const char *verd = fdt_getprop(prepared_dt, sub, "verdict", NULL);
            if (comp && verd)
                printf("fdt %s %s\n", comp, verd);
        }
    }
    return 0;
}
""".replace("TEST_KEY_ID", TEST_KEY_ID)


def _make_fdt(compat="apple,j313", high_rank=False):
    # Minimal valid FDT v17 binary (big-endian): root node with compatible (and optional high-rank)
    import struct
    strings = b"compatible\x00"
    props = bytearray()
    cval = compat.encode() + b"\x00"
    props += struct.pack(">III", 3, len(cval), 0) + cval
    while len(props) % 4:
        props.append(0)
    if high_rank:
        hr_off = len(strings)
        strings += b"high-rank\x00"
        props += struct.pack(">III", 3, 0, hr_off)
    struct_blk = struct.pack(">II", 1, 0) + bytes(props) + struct.pack(">II", 2, 9)
    off_rsv = 40
    rsv = b"\x00" * 16
    off_struct = off_rsv + len(rsv)
    off_strings = off_struct + len(struct_blk)
    total = off_strings + len(strings)
    pad = (-total) & 7
    strings += b"\x00" * pad
    total += pad
    hdr = struct.pack(">IIIIIIIIII", 0xd00dfeed, total, off_struct, off_strings, off_rsv,
                      17, 16, 0, len(strings), len(struct_blk))
    return hdr + rsv + struct_blk + strings


def _make_kernel(image_size=0x200):
    import struct
    buf = bytearray(image_size)
    struct.pack_into("<Q", buf, 16, image_size)
    buf[0x38:0x3c] = b"ARM\x64"
    return bytes(buf)


def _make_sig_record(covered_len):
    import struct
    rec_size = 128
    rec = bytearray(rec_size)
    rec[0:8] = b"aura_sig"
    struct.pack_into("<I", rec, 8, rec_size)
    struct.pack_into("<Q", rec, 12 + 24, covered_len)
    return bytes(rec)


def _make_initramfs_record(data=b"070701initrd-body"):
    import struct
    return b"aura_initramfs" + struct.pack("<I", len(data)) + data


def _build_payload_e2e(tmp_path, name, defines, key=None):
    src = tmp_path / name / "src"
    stubs = tmp_path / name / "stubs"
    src.mkdir(parents=True)
    (stubs / "minilzlib").mkdir(parents=True)
    (src.parent / "build").mkdir()
    for fname in ("secboot.h", "sep_csr.h", "sep_xarm.h", "payload.h"):
        shutil.copy(ROOT / "src" / fname, src / fname)
    (src / "secboot.c").write_text(host_source((ROOT / "src/secboot.c").read_text()))
    payload_src = (ROOT / "src/payload.c").read_text()
    if sys.platform == "darwin":
        payload_src = payload_src.replace('__attribute__((section(".data")))', "")
    (src / "payload.c").write_text(payload_src)
    (stubs / "types.h").write_text(HEADERS["types.h"])
    for f, text in PAYLOAD_E2E_STUBS.items():
        (stubs / f).write_text(text)
    (src.parent / "build/build_cfg.h").write_text("".join(f"#define {d} 1\n" for d in defines))
    (src.parent / "build/build_tag.h").write_text('#define BUILD_TAG "host-e2e"\n')
    pub = key or ROOT / "data/secboot/test-ed25519.pub"
    made = subprocess.run(
        ["python3", "-I", str(ROOT / "tools/secboot_sign.py"), "c-header", str(pub),
         "--test-pub", str(ROOT / "data/secboot/test-ed25519.pub")],
        capture_output=True, text=True, check=True)
    (src.parent / "build/secboot_key.h").write_text(made.stdout)
    (src / "main.c").write_text(PAYLOAD_E2E_MAIN)
    binary = src.parent / name
    sources = [
        str(src / "payload.c"),
        str(src / "secboot.c"),
        str(ROOT / "src/sep_csr.c"),
        str(ROOT / "src/sep_xarm.c"),
        str(ROOT / "src/sha256.c"),
        str(ROOT / "src/tinf/tinfgzip.c"),
        str(ROOT / "src/tinf/tinflate.c"),
        str(ROOT / "src/tinf/crc32.c"),
        str(ROOT / "src/libfdt/fdt.c"),
        str(ROOT / "src/libfdt/fdt_ro.c"),
        str(ROOT / "src/libfdt/fdt_rw.c"),
        str(ROOT / "src/libfdt/fdt_wip.c"),
        str(ROOT / "src/libfdt/fdt_sw.c"),
        str(ROOT / "src/libfdt/fdt_strerror.c"),
        str(ROOT / "src/libfdt/fdt_check.c"),
        str(ROOT / "src/libfdt/fdt_addresses.c"),
        str(src / "main.c"),
    ]
    subprocess.run(
        host_cc() + [
            "-std=gnu11", "-O1", "-g", "-w",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-fno-sanitize-recover=undefined",
            "-DSEP_CSR_HOST", "-DAURA_XTEXT=",
            "-I", str(src), "-I", str(stubs), "-I", str(ROOT / "src"),
            *sources, "-o", str(binary),
        ],
        check=True)
    return binary


def test_payload_run_records_verified_verdicts_in_sep_log(tmp_path):
    """End-to-end payload_run() -> secboot_measure() -> AURMBL01 SEP log verdicts (#913)."""
    import gzip
    import os

    own_pub = tmp_path / "own.pub"
    own_pub.write_bytes(bytes(range(32)))

    fdt_base = _make_fdt("apple,j313", high_rank=False)
    fdt_high = _make_fdt("apple,j313", high_rank=True)
    kern_raw = _make_kernel(0x200)
    kern_gz = gzip.compress(kern_raw)
    fdt_gz = gzip.compress(fdt_base)
    initrd_rec = _make_initramfs_record()
    stage1_tail = b"chosen.aurora,aura-stage1-version=test\nnvme.adopt=1\n"

    env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0")

    def run_case(binary, blob_bytes, mode):
        blob = tmp_path / f"{binary.name}-{mode}-{len(blob_bytes)}.bin"
        blob.write_bytes(blob_bytes)
        r = subprocess.run([str(binary), str(blob), mode], capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
        mbl = {}
        fdt_v = {}
        ret_line = None
        for line in r.stdout.splitlines():
            if line.startswith("ret="):
                ret_line = line
            elif line.startswith("mbl "):
                parts = line.split()
                mbl[parts[1]] = int(parts[3].split("=")[1])
            elif line.startswith("fdt "):
                parts = line.split()
                fdt_v[parts[1]] = parts[2]
        return ret_line, mbl, fdt_v, r.stdout

    # 1. SECBOOT=enforce with real key: signed DTB + gzipped U-Boot + inline initramfs + Stage 1 lines
    b_enf = _build_payload_e2e(tmp_path, "e2e-enforce",
                               ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"], key=own_pub)
    signed_body = fdt_base + kern_gz + initrd_rec
    ret, mbl, fdt_v, out = run_case(
        b_enf, _make_sig_record(len(signed_body)) + signed_body + stage1_tail, "verified")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 0 and mbl["kernel"] == 0 and mbl["initramfs"] == 0, (mbl, out)
    assert fdt_v["payloads"] == "verified" and fdt_v["dtb"] == "verified" and fdt_v["kernel"] == "verified", fdt_v

    # 2. SECBOOT=enforce with real key: inline uncompressed kernel (not 2 MiB aligned -> heap copy)
    #    and gzipped DTB + gzipped kernel both record VERIFIED (0)
    signed_unaligned = fdt_base + kern_raw
    ret, mbl, fdt_v, out = run_case(
        b_enf, _make_sig_record(len(signed_unaligned)) + signed_unaligned, "verified")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 0 and mbl["kernel"] == 0, (mbl, out)
    signed_both_gz = fdt_gz + kern_gz
    ret, mbl, fdt_v, out = run_case(
        b_enf, _make_sig_record(len(signed_both_gz)) + signed_both_gz, "verified")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 0 and mbl["kernel"] == 0, (mbl, out)

    # 3. SECBOOT=enforce with bad signature or unsigned: refused fail-closed, 0 SEP entries
    ret, mbl, _, out = run_case(
        b_enf, _make_sig_record(len(signed_body)) + signed_body, "bad-sig")
    assert ret == "ret=-1 count=0 failed=0", out
    ret, mbl, _, out = run_case(b_enf, signed_body, "unsigned")
    assert ret == "ret=-1 count=0 failed=0", out

    # 4. SECBOOT=enforce + SECBOOT_ALLOW_TEST_KEY: published test key yields TEST_KEY (7), never VERIFIED (0)
    b_tk = _build_payload_e2e(
        tmp_path, "e2e-enforce-tk",
        ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE", "SECBOOT_ALLOW_TEST_KEY"], key=None)
    ret, mbl, fdt_v, out = run_case(
        b_tk, _make_sig_record(len(signed_body)) + signed_body, "test-key")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 7 and mbl["kernel"] == 7 and mbl["initramfs"] == 7, (mbl, out)
    assert fdt_v["dtb"] == "test-key" and fdt_v["kernel"] == "test-key", fdt_v

    # 5. SECBOOT=audit: unsigned higher-rank DTB and unsigned gzipped kernel past covered_end stay MEASURED (6)
    b_aud = _build_payload_e2e(tmp_path, "e2e-audit",
                               ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"], key=own_pub)
    ret, mbl, fdt_v, out = run_case(
        b_aud, _make_sig_record(len(fdt_base)) + fdt_base + fdt_high + kern_gz, "verified")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 6 and mbl["kernel"] == 6, (mbl, out)
    assert fdt_v["dtb"] == "measured" and fdt_v["kernel"] == "measured", fdt_v

    # 6. SECBOOT=audit: signed DTB inside covered + inline kernel straddling 1 byte past covered_end
    straddle_len = len(fdt_base) + len(kern_raw) - 1
    ret, mbl, fdt_v, out = run_case(
        b_aud, _make_sig_record(straddle_len) + fdt_base + kern_raw, "verified")
    assert ret.startswith("ret=0 ") and "failed=0" in ret, out
    assert mbl["dtb"] == 0 and mbl["kernel"] == 6, (mbl, out)

    # 7. SECBOOT=audit with unsigned payload and SECBOOT=off: always MEASURED (6)
    ret, mbl, _, out = run_case(b_aud, fdt_base + kern_gz, "unsigned")
    assert ret.startswith("ret=0 ") and mbl["dtb"] == 6 and mbl["kernel"] == 6, (mbl, out)
    b_off = _build_payload_e2e(tmp_path, "e2e-off", ["CHAINLOADING", "ESP_STAGE2"], key=own_pub)
    ret, mbl, _, out = run_case(
        b_off, _make_sig_record(len(signed_body)) + signed_body, "verified")
    assert ret.startswith("ret=0 ") and mbl["dtb"] == 6 and mbl["kernel"] == 6, (mbl, out)



def test_owner_descriptor_and_measurement_coverage(tmp_path):
    key = tmp_path / "own.pub"
    key.write_bytes(bytes(range(32)))
    defines = ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE", "SECBOOT_SECURE_FLAVOUR"]
    marker = b"AURORA-S2-ENF01\0" + key.read_bytes() + bytes(4)
    test = r"""
int main(void)
{
    u8 child[4] = {1};
    secboot_measure("dtb", child, sizeof(child), SECBOOT_VERIFIED);
    assert(all_verified);
    secboot_measure("kernel", child, sizeof(child), SECBOOT_MEASURED);
    assert(!all_verified);
    return 0;
}
"""
    owner = build(tmp_path, "owner", defines, test, key=key, one_unit=True)
    run(owner)
    assert owner.read_bytes().count(marker) == 1
    for name, other in (("dev", defines[:-1]), ("test", defines + ["SECBOOT_ALLOW_TEST_KEY"]),
                        ("audit", defines[:2] + ["SECBOOT_AUDIT", "SECBOOT_SECURE_FLAVOUR"])):
        binary = build(tmp_path, name, other, test, key=key, one_unit=True)
        assert marker[:16] not in binary.read_bytes()


def test_unprovisioned_owner_template_refuses_before_signature_check(tmp_path):
    key = tmp_path / "empty.pub"
    key.write_bytes(bytes(32))
    defines = ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE", "SECBOOT_SECURE_FLAVOUR"]
    test = r"""
int main(void)
{
    u8 record[116] = {0}, body[32] = {0};
    struct measurement m = {0};
    verify_verdict = SECBOOT_VERIFIED;
    assert(check_record(record, sizeof(record), body, sizeof(body), SIG_FORM_PAYLOADS, &m) ==
           SECBOOT_UNKNOWN_KEY);
    assert(!verify_form);
    assert(secboot_enforcing());
    return 0;
}
"""
    run(build(tmp_path, "blank", defines, test, key=key, one_unit=True))


def test_incomplete_fdt_entry_has_no_verdict(tmp_path):
    test = r"""
int main(void)
{
    struct measurement m = {.verdict = SECBOOT_VERIFIED};
    bool verdict_written = false;
    /* The fake FDT can hold the node but rejects the digest. */
    assert(add_entry(&verdict_written, 0, 0, "stage2", "enforce", &m) < 0);
    assert(!verdict_written);
    return 0;
}
"""
    run(build(tmp_path, "incomplete", ["ESP_STAGE2", "SECBOOT_ENFORCE"], test, one_unit=True))
