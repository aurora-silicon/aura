#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Synthetic tests for tools/recovery/enroll-stage1.sh key/policy inspection.

Runs with a strict 1TR-like PATH containing NO grep, cat, dirname, shasum, cmp,
awk, tr, dd, openssl, python3, or perl, and stubbed diskutil/bputil/kmutil.
"""

import hashlib
import os
from pathlib import Path
import shutil
import stat
import struct
import subprocess
import tempfile
import unittest
import zlib

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "tools" / "recovery" / "enroll-stage1.sh"
MAGIC = b"AURORA-S1-KEY01\x00"
FLAVOUR_PREFIX = b"chosen.aurora,stage1-flavour="
GROUP_UUID = "11223344-5566-7788-99AA-BBCCDDEEFF00"

# Synthetic 32-byte public keys (RFC 8032 vector 1 + fixed synthetic test vectors; never real keys).
KEY_A = bytes.fromhex("d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a")
KEY_B = bytes.fromhex("3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c")
KEY_C = bytes.fromhex("fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025")
KEY_HI = bytes([0xFF] * 32)
KEY_A_SHA = hashlib.sha256(KEY_A).hexdigest()
KEY_B_SHA = hashlib.sha256(KEY_B).hexdigest()
KEY_C_SHA = hashlib.sha256(KEY_C).hexdigest()
KEY_HI_SHA = hashlib.sha256(KEY_HI).hexdigest()


def make_key_block(
    keys=(),
    *,
    version=1,
    count=None,
    min_secver=1,
    flags=0,
    crc_override=None,
    unused_slot_fill=None,
):
    if count is None:
        count = len(keys)
    raw_keys = b"".join(keys).ljust(128, b"\x00")
    if unused_slot_fill is not None:
        idx, val = unused_slot_fill
        b = bytearray(raw_keys)
        b[idx * 32 : (idx + 1) * 32] = val
        raw_keys = bytes(b)
    body = struct.pack("<IIII", version, count, min_secver, flags) + raw_keys
    if crc_override is not None:
        crc = crc_override
    elif count == 0:
        crc = 0
    else:
        crc = zlib.crc32(body) & 0xFFFFFFFF
    return MAGIC + body + struct.pack("<I", crc)


def make_stage1(
    *,
    key_blocks=None,
    flavour="secure",
    prefix_len=256,
    suffix_len=512,
    extra_flavour=None,
):
    """Build a synthetic Stage 1 binary with controlled alignment, key blocks, and flavour markers."""
    chunks = [b"\xde\xad\xbe\xef" * (prefix_len // 4) + b"\xaa" * (prefix_len % 4)]
    if key_blocks is None:
        key_blocks = [make_key_block([KEY_A], min_secver=1, flags=0)]
    for i, kb in enumerate(key_blocks):
        chunks.append(kb)
        if i + 1 < len(key_blocks):
            chunks.append(b"\x55" * 73)
    if flavour is not None:
        chunks.append(b"\x00" * 19 + FLAVOUR_PREFIX + flavour.encode("ascii") + b"\x00")
    if extra_flavour is not None:
        chunks.append(b"\x00" * 13 + FLAVOUR_PREFIX + extra_flavour.encode("ascii") + b"\x00")
    chunks.append(b"\x00" * suffix_len)
    return b"".join(chunks)


def md5_hex(data: bytes) -> str:
    return hashlib.md5(data).hexdigest()


class EnrollFixture:
    def __init__(
        self,
        tmpdir: Path,
        *,
        include_od=True,
        bsd_od_spacing=False,
        fail_od=False,
        include_hexdump=False,
    ):
        self.root = tmpdir
        self.bin = tmpdir / "bin"
        self.bin.mkdir()
        self.sys_vol = tmpdir / "Volumes" / "Aurora"
        self.sys_vol.mkdir(parents=True)
        self.esp = tmpdir / "esp"
        self.esp.mkdir()
        self.kmutil_log = tmpdir / "kmutil-calls.log"

        # Symlink ONLY the minimal 1TR tools verified in docs/recovery-enroll.md (+ od when requested).
        # Explicitly EXCLUDES: grep, cat, dirname, shasum, cmp, awk, tr, dd, openssl, python3, perl.
        for name in ("bash", "sed", "tee", "date", "sync"):
            src = shutil.which(name)
            assert src, f"missing host tool {name}"
            os.symlink(src, self.bin / name)

        if include_od:
            real_od = shutil.which("od")
            assert real_od
            if fail_od:
                self._write_exec("od", "#!/bin/bash\nexit 1\n")
            elif bsd_od_spacing:
                # Emulate macOS BSD `od` multi-space formatting and uppercase/extra spaces.
                self._write_exec(
                    "od",
                    f"#!/bin/bash\n"
                    f"exec {real_od} \"$@\" | {self.bin}/sed 's/ /   /g; s/^/  /'\n",
                )
            else:
                os.symlink(real_od, self.bin / "od")

        if include_hexdump:
            real_hd = shutil.which("hexdump")
            assert real_hd
            os.symlink(real_hd, self.bin / "hexdump")

        # macOS `md5 -q FILE` wrapper backed by host md5sum (absolute path outside restricted PATH).
        real_md5sum = shutil.which("md5sum")
        assert real_md5sum
        self._write_exec(
            "md5",
            f"#!/bin/bash\n"
            f"[ \"$1\" = -q ] && shift\n"
            f"out=$({real_md5sum} \"$1\") || exit 1\n"
            f"printf '%s\\n' \"${{out%% *}}\"\n",
        )

        # Stub diskutil, bputil, kmutil.
        self._write_exec(
            "diskutil",
            f"#!/bin/bash\n"
            f"echo '   APFS Volume Group:         {GROUP_UUID}'\n",
        )
        self._write_exec(
            "bputil",
            "#!/bin/bash\n"
            "echo 'Boot Policy Utility'\n"
            "echo '  Boot Environment: one true recoveryOS'\n"
            "echo '  Pairing Status: Paired'\n"
            "echo '  Kernel CTRR Status: Disabled'\n",
        )
        self._write_exec(
            "kmutil",
            f"#!/bin/bash\n"
            f"if [ \"$1\" = inspect ]; then\n"
            f"    echo '  kcbz : 0'\n"
            f"    exit 0\n"
            f"fi\n"
            f"echo \"$*\" >> '{self.kmutil_log}'\n"
            f"exit 0\n",
        )

        self.rollback = self.esp / "stage1-rollback.macho"
        self.rollback.write_bytes(b"ROLLBACK-IMAGE")
        self.rollback_md5 = md5_hex(self.rollback.read_bytes())

    def _write_exec(self, name: str, body: str):
        p = self.bin / name
        p.write_text(body)
        p.chmod(0o755)

    def run(self, obj_path: Path, *extra_args, md5_override=None, stdin_text="yes\n", script=SCRIPT):
        md5_val = md5_override if md5_override is not None else md5_hex(obj_path.read_bytes())
        cmd = [
            str(self.bin / "bash"),
            str(script),
            "--keep",
            str(self.rollback),
            self.rollback_md5,
            *extra_args,
            str(self.sys_vol),
            str(obj_path),
            md5_val,
        ]
        env = {
            "PATH": str(self.bin),
            "TMPDIR": str(self.root),
            "LC_ALL": "C",
        }
        return subprocess.run(cmd, input=stdin_text, text=True, capture_output=True, env=env)

    def run_raw_argv(self, argv, *, cwd: Path, stdin_text="yes\n"):
        env = {
            "PATH": str(self.bin),
            "TMPDIR": str(self.root),
            "LC_ALL": "C",
        }
        return subprocess.run(
            [str(self.bin / "bash"), *argv],
            cwd=str(cwd),
            input=stdin_text,
            text=True,
            capture_output=True,
            env=env,
        )

    def kmutil_calls(self):
        if not self.kmutil_log.exists():
            return []
        return [line for line in self.kmutil_log.read_text().splitlines() if line.strip()]

    def kmutil_enrolled(self) -> bool:
        return bool(self.kmutil_calls())


class EnrollStage1Tests(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.tmp = Path(self._td.name)

    def tearDown(self):
        self._td.cleanup()

    def _assert_warn_without_expect_and_refuse_with_expect(
        self,
        make_fx_and_obj,
        expected_reason: str,
        *,
        expect_options=(
            ["--expect-key", KEY_A_SHA],
            ["--expect-policy", "audit"],
            ["--expect-min-secver", "1"],
            ["--expect-flavour", "secure"],
        ),
    ):
        # Without --expect-*: warns clearly and still enrolls on 'yes'.
        sub_ok = Path(tempfile.mkdtemp(dir=self.tmp))
        fx_ok, obj_ok = make_fx_and_obj(sub_ok)
        r_ok = fx_ok.run(obj_ok, stdin_text="yes\n")
        self.assertEqual(r_ok.returncode, 0, r_ok.stdout + r_ok.stderr)
        self.assertIn("WARNING:", r_ok.stdout)
        self.assertIn(expected_reason, r_ok.stdout)
        self.assertTrue(fx_ok.kmutil_enrolled(), r_ok.stdout)

        # With any --expect-* option: refuses before prompt and never calls kmutil.
        for exp in expect_options:
            with self.subTest(expect=exp):
                sub_no = Path(tempfile.mkdtemp(dir=self.tmp))
                fx_no, obj_no = make_fx_and_obj(sub_no)
                r_no = fx_no.run(obj_no, *exp, stdin_text="yes\n")
                self.assertEqual(r_no.returncode, 1, r_no.stdout + r_no.stderr)
                self.assertIn(expected_reason, r_no.stdout)
                self.assertNotIn("Type yes to enroll", r_no.stdout)
                self.assertFalse(fx_no.kmutil_enrolled())

    def test_documented_example_and_enroll_txt_rollback_still_enroll(self):
        # 1) Documented example in docs/recovery-enroll.md:
        #    bash enroll-stage1.sh --keep old-stage1.bin <old MD5> <VOLUME> aura-boot.macho <MD5>
        #    where aura-boot.macho has NO key block (hand-built or stock Stage 1).
        sub1 = self.tmp / "doc-example"
        sub1.mkdir()
        fx = EnrollFixture(sub1)
        work = fx.esp / "aurora"
        work.mkdir()
        shutil.copyfile(SCRIPT, work / "enroll-stage1.sh")
        old_img = work / "old-stage1.bin"
        old_img.write_bytes(b"OLD-STAGE1")
        new_img = work / "aura-boot.macho"
        new_img.write_bytes(make_stage1(key_blocks=[], flavour=None))
        old_md5 = md5_hex(old_img.read_bytes())
        new_md5 = md5_hex(new_img.read_bytes())

        r_chk = fx.run_raw_argv(
            ["enroll-stage1.sh", "--check", "--keep", "old-stage1.bin", old_md5,
             str(fx.sys_vol), "aura-boot.macho", new_md5],
            cwd=work,
        )
        self.assertEqual(r_chk.returncode, 0, r_chk.stdout + r_chk.stderr)
        self.assertIn("no AURORA-S1-KEY01 key block", r_chk.stdout)
        self.assertIn("key could not be confirmed", r_chk.stdout)
        self.assertFalse(fx.kmutil_enrolled())

        r_enr = fx.run_raw_argv(
            ["enroll-stage1.sh", "--keep", "old-stage1.bin", old_md5,
             str(fx.sys_vol), "aura-boot.macho", new_md5],
            cwd=work,
            stdin_text="yes\n",
        )
        self.assertEqual(r_enr.returncode, 0, r_enr.stdout + r_enr.stderr)
        self.assertIn("no AURORA-S1-KEY01 key block", r_enr.stdout)
        self.assertIn("key could not be confirmed", r_enr.stdout)
        self.assertEqual(len(fx.kmutil_calls()), 1)
        self.assertIn("aura-boot.macho", fx.kmutil_calls()[0])

        # 2) Exact rollback command shape written by aurora-secboot to ENROLL-*.txt:
        #    bash enroll-stage1.sh --compress --keep stage1-stock.macho <stock_md5> <VOLUME> stage1-stock.macho <stock_md5>
        #    and swapping rollback object against stage1-audit.macho as --keep.
        for compress_args in (["--compress"], []):
            for keep_name in ("stage1-stock.macho", "stage1-audit.macho"):
                with self.subTest(compress=compress_args, keep=keep_name):
                    sub_rb = Path(tempfile.mkdtemp(dir=self.tmp))
                    fx_rb = EnrollFixture(sub_rb)
                    s1dir = fx_rb.esp / "aurora" / "stage1"
                    s1dir.mkdir(parents=True)
                    shutil.copyfile(SCRIPT, s1dir / "enroll-stage1.sh")
                    stock = s1dir / "stage1-stock.macho"
                    stock.write_bytes(make_stage1(key_blocks=[], flavour=None))
                    audit = s1dir / "stage1-audit.macho"
                    audit.write_bytes(make_stage1(key_blocks=[make_key_block([KEY_A], min_secver=1, flags=0)]))
                    stock_md5 = md5_hex(stock.read_bytes())
                    audit_md5 = md5_hex(audit.read_bytes())
                    keep_md5 = stock_md5 if keep_name == "stage1-stock.macho" else audit_md5

                    r_rb = fx_rb.run_raw_argv(
                        ["enroll-stage1.sh", *compress_args, "--keep", keep_name, keep_md5,
                         str(fx_rb.sys_vol), "stage1-stock.macho", stock_md5],
                        cwd=s1dir,
                        stdin_text="yes\n",
                    )
                    self.assertEqual(r_rb.returncode, 0, r_rb.stdout + r_rb.stderr)
                    self.assertIn("no AURORA-S1-KEY01 key block", r_rb.stdout)
                    self.assertIn("key could not be confirmed", r_rb.stdout)
                    self.assertEqual(len(fx_rb.kmutil_calls()), 1)
                    self.assertIn("stage1-stock.macho", fx_rb.kmutil_calls()[0])
                    if compress_args:
                        self.assertIn("--compress", fx_rb.kmutil_calls()[0])

        # --allow-no-key-block option is removed.
        r_removed = fx.run_raw_argv(
            ["enroll-stage1.sh", "--allow-no-key-block", "--keep", "old-stage1.bin", old_md5,
             str(fx.sys_vol), "aura-boot.macho", new_md5],
            cwd=work,
        )
        self.assertEqual(r_removed.returncode, 2)
        self.assertIn("unknown option: --allow-no-key-block", r_removed.stdout)

    def test_valid_single_key_audit_unverified_by_default_and_verified_with_expect(self):
        fx = EnrollFixture(self.tmp)
        # Put an unaligned key block (offset % 16 == 13) and misleading filename + ENROLL-enforce.txt!
        obj = fx.esp / "stage1-enforce.macho"
        obj.write_bytes(make_stage1(key_blocks=[make_key_block([KEY_A], min_secver=2, flags=0)],
                                    flavour="secure", prefix_len=253))
        (fx.esp / "ENROLL-enforce.txt").write_text(
            f"policy=enforce\nkey={KEY_B_SHA}\nmin_secver=99\nflavour=dev\n"
        )

        # Without --expect-*: prints actual binary values (ignoring filename & ENROLL-*.txt) and says 'not verified'.
        r = fx.run(obj, "--check")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn(f"sha256={KEY_A_SHA}", r.stdout)
        self.assertIn(f"key_id={KEY_A_SHA[:16]}", r.stdout)
        self.assertIn("policy:      audit", r.stdout)
        self.assertIn("min_secver:  2", r.stdout)
        self.assertIn("flavour:     secure", r.stdout)
        self.assertIn("keys check:  not verified", r.stdout)
        self.assertIn("policy check: not verified", r.stdout)
        self.assertIn("secver check: not verified", r.stdout)
        self.assertIn("flavour check: not verified", r.stdout)
        self.assertIn("does not make an unverified first Linux boot trustworthy", r.stdout)
        self.assertFalse(fx.kmutil_enrolled())

        # With matching --expect-* (including uppercase hex): reports MATCHES and enrolls on 'yes'.
        r_ok = fx.run(
            obj,
            "--expect-key", KEY_A_SHA.upper(),
            "--expect-policy", "audit",
            "--expect-min-secver", "2",
            "--expect-flavour", "secure",
        )
        self.assertEqual(r_ok.returncode, 0, r_ok.stdout + r_ok.stderr)
        self.assertIn("keys check:  MATCHES owner-supplied --expect-key", r_ok.stdout)
        self.assertIn("policy check: MATCHES owner-supplied --expect-policy (audit)", r_ok.stdout)
        self.assertIn("secver check: MATCHES owner-supplied --expect-min-secver (2)", r_ok.stdout)
        self.assertIn("flavour check: MATCHES owner-supplied --expect-flavour (secure)", r_ok.stdout)
        self.assertNotIn("NOT VERIFIED", r_ok.stdout)
        self.assertTrue(fx.kmutil_enrolled())

    def test_multi_key_enforce_and_all_alignments_and_bsd_od_spacing(self):
        # Verify pure-bash SHA-256 on 4 keys including all-0xFF high-bit key, and BSD multi-space od.
        for bsd in (False, True):
            for align in (0, 1, 7, 12, 13, 14, 15):
                with self.subTest(bsd=bsd, align=align):
                    sub = self.tmp / f"sub-{bsd}-{align}"
                    sub.mkdir()
                    fx = EnrollFixture(sub, bsd_od_spacing=bsd)
                    obj = fx.esp / "stage1-multi.macho"
                    obj.write_bytes(
                        make_stage1(
                            key_blocks=[make_key_block([KEY_A, KEY_B, KEY_C, KEY_HI], min_secver=7, flags=1)],
                            flavour="dev",
                            prefix_len=256 + align,
                        )
                    )
                    r = fx.run(
                        obj,
                        "--check",
                        "--expect-key", KEY_HI_SHA,
                        "--expect-key", KEY_B_SHA,
                        "--expect-key", KEY_A_SHA,
                        "--expect-key", KEY_C_SHA,
                        "--expect-policy", "enforce",
                        "--expect-min-secver", "7",
                        "--expect-flavour", "dev",
                    )
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
                    for sha in (KEY_A_SHA, KEY_B_SHA, KEY_C_SHA, KEY_HI_SHA):
                        self.assertIn(f"sha256={sha}", r.stdout)

    def test_mismatches_refused_before_prompt(self):
        fx = EnrollFixture(self.tmp)
        obj = fx.esp / "stage1.macho"
        obj.write_bytes(
            make_stage1(key_blocks=[make_key_block([KEY_A, KEY_B], min_secver=3, flags=1)], flavour="secure")
        )
        cases = [
            (["--expect-key", KEY_A_SHA, "--expect-key", KEY_C_SHA], "embedded key mismatch"),
            (["--expect-key", KEY_A_SHA], "embedded key count mismatch"),
            (["--expect-key", KEY_A_SHA, "--expect-key", KEY_B_SHA, "--expect-key", KEY_C_SHA], "embedded key count mismatch"),
            (["--expect-policy", "audit"], "policy mismatch"),
            (["--expect-min-secver", "4"], "min_secver mismatch"),
            (["--expect-flavour", "dev"], "flavour mismatch"),
        ]
        for args, expected_err in cases:
            with self.subTest(args=args):
                r = fx.run(obj, *args, stdin_text="yes\n")
                self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
                self.assertIn(expected_err, r.stdout)
                self.assertNotIn("Type yes to enroll", r.stdout)
                self.assertFalse(fx.kmutil_enrolled())

    def test_truncated_key_block_and_empty_file_warn_or_refuse(self):
        full_kb = make_key_block([KEY_A], min_secver=1, flags=0)
        for cut in (16, 32, 163):
            with self.subTest(cut=cut):
                def make_trunc(sub, cut=cut):
                    fx = EnrollFixture(sub)
                    obj = fx.esp / f"trunc-{cut}.macho"
                    obj.write_bytes(b"\xaa" * 64 + full_kb[:cut])
                    return fx, obj
                self._assert_warn_without_expect_and_refuse_with_expect(
                    make_trunc, "truncated AURORA-S1-KEY01",
                )

        def make_empty(sub):
            fx = EnrollFixture(sub)
            obj = fx.esp / "empty.macho"
            obj.write_bytes(b"")
            return fx, obj
        self._assert_warn_without_expect_and_refuse_with_expect(make_empty, "no AURORA-S1-KEY01")

    def test_symlink_warns_without_expect_and_refuses_with_expect_and_unreadable_refused(self):
        def make_symlink(sub):
            fx = EnrollFixture(sub)
            real_obj = fx.esp / "real.macho"
            real_obj.write_bytes(make_stage1())
            link_obj = fx.esp / "link.macho"
            link_obj.symlink_to(real_obj)
            return fx, link_obj

        self._assert_warn_without_expect_and_refuse_with_expect(make_symlink, "is a symlink")

        # Unreadable candidate still fails MD5 check (same as original script; skip if uid 0).
        if os.geteuid() != 0:
            sub_u = self.tmp / "unreadable"
            sub_u.mkdir()
            fx_u = EnrollFixture(sub_u)
            unr = fx_u.esp / "unreadable.macho"
            unr.write_bytes(make_stage1())
            md5_val = md5_hex(unr.read_bytes())
            unr.chmod(0o000)
            try:
                r_unr = fx_u.run(unr, "--check", md5_override=md5_val)
                self.assertEqual(r_unr.returncode, 1)
                self.assertFalse(fx_u.kmutil_enrolled())
            finally:
                unr.chmod(0o644)

    def test_no_key_block_and_unfilled_key_block(self):
        def make_no_kb(sub):
            fx = EnrollFixture(sub)
            obj = fx.esp / "stage1-stock.macho"
            obj.write_bytes(make_stage1(key_blocks=[], flavour=None))
            return fx, obj

        self._assert_warn_without_expect_and_refuse_with_expect(make_no_kb, "no AURORA-S1-KEY01 key block")

        # Unfilled key block (SECBOOT=audit build with count=0): accepted without --expect-key, refused with it.
        sub_uf = self.tmp / "unfilled"
        sub_uf.mkdir()
        fx = EnrollFixture(sub_uf)
        unfilled = fx.esp / "stage1-unfilled.macho"
        unfilled.write_bytes(make_stage1(key_blocks=[make_key_block([], min_secver=0, flags=0)], flavour="dev"))
        r_uf = fx.run(unfilled, stdin_text="yes\n")
        self.assertEqual(r_uf.returncode, 0, r_uf.stdout + r_uf.stderr)
        self.assertIn("unfilled v1", r_uf.stdout)
        self.assertIn("keys check:  not verified", r_uf.stdout)
        self.assertTrue(fx.kmutil_enrolled())

        sub_uf2 = self.tmp / "unfilled-exp"
        sub_uf2.mkdir()
        fx2 = EnrollFixture(sub_uf2)
        unfilled2 = fx2.esp / "stage1-unfilled.macho"
        unfilled2.write_bytes(make_stage1(key_blocks=[make_key_block([], min_secver=0, flags=0)], flavour="dev"))
        r_uf_exp = fx2.run(unfilled2, "--expect-key", KEY_A_SHA, stdin_text="yes\n")
        self.assertEqual(r_uf_exp.returncode, 1)
        self.assertIn("unfilled", r_uf_exp.stdout)
        self.assertFalse(fx2.kmutil_enrolled())

    def test_two_key_blocks_warn_without_expect_and_refuse_with_expect(self):
        kb1 = make_key_block([KEY_A], min_secver=1, flags=0)
        kb2 = make_key_block([KEY_B], min_secver=1, flags=1)
        rep_line = b"\xee\xee\xee\xee\xee" + MAGIC[:11]
        split_second = (rep_line * 8) + kb2[11:]

        variants = [
            ("separated", make_stage1(key_blocks=[kb1, kb2])),
            ("back-to-back-repeat", b"\x00" * 32 + MAGIC + kb1 + b"\x00" * 64),
            ("star-split-repeat", b"\x00" * 32 + kb1 + b"\x00" * 64 + split_second + b"\x00" * 64),
        ]
        for label, payload in variants:
            with self.subTest(variant=label):
                def make_two(sub, data=payload, name=label):
                    fx = EnrollFixture(sub)
                    obj = fx.esp / f"two-{name}.macho"
                    obj.write_bytes(data)
                    return fx, obj
                self._assert_warn_without_expect_and_refuse_with_expect(
                    make_two, "2 AURORA-S1-KEY01 key blocks",
                )

    def test_malformed_key_block_fields_and_conflicting_flavour_warn_or_refuse(self):
        bad_blocks = [
            ("version-2", make_key_block([KEY_A], version=2), "unsupported AURORA-S1-KEY01 key block version 2"),
            ("version-0", make_key_block([KEY_A], version=0), "unsupported AURORA-S1-KEY01 key block version 0"),
            ("count-5", make_key_block([KEY_A], count=5), "invalid key_count 5"),
            ("flags-2", make_key_block([KEY_A], flags=2), "unknown AURORA-S1-KEY01 flags"),
            ("bad-crc", make_key_block([KEY_A], crc_override=0x12345678), "CRC-32 mismatch"),
            ("zero-active-slot", make_key_block([b"\x00" * 32]), "active key slot 0 is all zeros"),
            ("nonzero-unused-slot", make_key_block([KEY_A], unused_slot_fill=(2, b"\x01" * 32)), "unused key slot 2 is non-zero"),
            ("duplicate-keys", make_key_block([KEY_A, KEY_A]), "duplicate key"),
            ("corrupt-unfilled", make_key_block([], min_secver=1, flags=0), "corrupt unfilled"),
        ]
        for label, kb, expected in bad_blocks:
            with self.subTest(case=label):
                def make_bad(sub, kb=kb, label=label):
                    fx = EnrollFixture(sub)
                    obj = fx.esp / f"bad-{label}.macho"
                    obj.write_bytes(make_stage1(key_blocks=[kb]))
                    return fx, obj
                self._assert_warn_without_expect_and_refuse_with_expect(
                    make_bad, expected, expect_options=(["--expect-key", KEY_A_SHA],),
                )

        # Conflicting secure + dev flavour markers: warns without --expect-*, refuses with --expect-*.
        def make_conf_flav(sub):
            fx = EnrollFixture(sub)
            obj = fx.esp / "bad-flavour.macho"
            obj.write_bytes(make_stage1(flavour="secure", extra_flavour="dev"))
            return fx, obj
        self._assert_warn_without_expect_and_refuse_with_expect(
            make_conf_flav, "conflicting stage1-flavour",
        )

    def test_failed_scan_warns_without_expect_and_refuses_with_expect(self):
        def make_fail_od(sub):
            fx = EnrollFixture(sub, include_od=True, fail_od=True, include_hexdump=False)
            obj = fx.esp / "stage1.macho"
            obj.write_bytes(make_stage1())
            return fx, obj

        self._assert_warn_without_expect_and_refuse_with_expect(make_fail_od, "failed to scan")

    def test_new_file_with_old_script_backward_compat(self):
        # Extract the unmodified base enroll-stage1.sh from 4cd18fd11aca when git history is present.
        res = subprocess.run(
            ["git", "-C", str(REPO), "show", "4cd18fd11aca:tools/recovery/enroll-stage1.sh"],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            self.skipTest("base commit 4cd18fd11aca not present (shallow clone or source export)")
        old_script = self.tmp / "old-enroll-stage1.sh"
        old_script.write_text(res.stdout)
        old_script.chmod(0o755)

        fx = EnrollFixture(self.tmp)
        new_obj = fx.esp / "stage1-new.macho"
        new_obj.write_bytes(make_stage1(key_blocks=[make_key_block([KEY_A], min_secver=1, flags=1)], flavour="secure"))

        # Legacy invocation succeeds with old script (does not display key info).
        r_legacy = fx.run(new_obj, "--check", script=old_script)
        self.assertEqual(r_legacy.returncode, 0, r_legacy.stdout + r_legacy.stderr)
        self.assertNotIn(KEY_A_SHA, r_legacy.stdout)

        # Passing new --expect-key flag to old script fails closed with usage exit 2.
        r_newflag = fx.run(new_obj, "--check", "--expect-key", KEY_A_SHA, script=old_script)
        self.assertEqual(r_newflag.returncode, 2)
        self.assertIn("unknown option: --expect-key", r_newflag.stdout)

    def test_missing_binary_dumper_warns_without_expect_and_refuses_with_expect(self):
        def make_no_dumper(sub):
            fx = EnrollFixture(sub, include_od=False, include_hexdump=False)
            obj = fx.esp / "stage1.macho"
            obj.write_bytes(make_stage1())
            return fx, obj

        self._assert_warn_without_expect_and_refuse_with_expect(make_no_dumper, "neither od nor hexdump")

        # With hexdump only (no od): full inspection and --expect-* verification work.
        if shutil.which("hexdump"):
            sub2 = self.tmp / "hexdump-only"
            sub2.mkdir()
            fx_hd = EnrollFixture(sub2, include_od=False, include_hexdump=True)
            obj2 = fx_hd.esp / "stage1.macho"
            obj2.write_bytes(make_stage1(key_blocks=[make_key_block([KEY_B], min_secver=5, flags=1)], flavour="secure"))
            r_hd = fx_hd.run(
                obj2,
                "--check",
                "--expect-key", KEY_B_SHA,
                "--expect-policy", "enforce",
                "--expect-min-secver", "5",
                "--expect-flavour", "secure",
            )
            self.assertEqual(r_hd.returncode, 0, r_hd.stdout + r_hd.stderr)


if __name__ == "__main__":
    unittest.main()
