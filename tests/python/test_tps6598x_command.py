# SPDX-License-Identifier: GPL-2.0-only
import ctypes
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
WRITE = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_uint8,
                         ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t)
READ = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_uint8,
                        ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t)
NOW = ctypes.CFUNCTYPE(ctypes.c_uint64, ctypes.c_void_p)
DELAY = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint)
WAKE = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p)


class Ops(ctypes.Structure):
    _fields_ = [("write", WRITE), ("read", READ),
                ("now_ms", NOW), ("delay_us", DELAY), ("wake", WAKE)]


def command_lib(tmp_path):
    library = tmp_path / "libtps_command.dylib"
    subprocess.run(["cc", "-shared", "-fPIC", "-DTPS6598X_COMMAND_HOST_TEST",
                    str(ROOT / "src/tps6598x_command_core.c"), "-o", str(library)],
                   check=True)
    lib = ctypes.CDLL(str(library))
    lib.tps6598x_command_execute.argtypes = [ctypes.POINTER(Ops), ctypes.c_void_p,
                                              ctypes.c_char_p, ctypes.c_void_p,
                                              ctypes.c_size_t, ctypes.c_void_p,
                                              ctypes.c_size_t]
    lib.tps6598x_command_execute.restype = ctypes.c_int
    lib.tps6598x_reset_wait_execute.argtypes = [ctypes.POINTER(Ops), ctypes.c_void_p,
                                                 ctypes.POINTER(ctypes.c_uint32)]
    lib.tps6598x_reset_wait_execute.restype = ctypes.c_int
    return lib


class ResettingHpm:
    """CMD1/MODE as a controller rebooting after Gaid: answers `stale` polls
    from the old firmware, fails the transport for `down` polls, then reads
    MODE `modes` in turn (the last one sticks)."""

    def __init__(self, stale, down, modes):
        self.clock = 0
        self.stale = stale
        self.down = down
        self.modes = list(modes)
        self.wakes = 0
        self.ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(self.read),
                       NOW(lambda ctx: self.clock), DELAY(self.delay), WAKE(self.wake))

    def delay(self, ctx, usec):
        self.clock += usec // 1000
        if self.stale:
            self.stale -= 1
        elif self.down:
            self.down -= 1
        elif len(self.modes) > 1:
            self.modes.pop(0)

    def wake(self, ctx):
        self.wakes += 1
        return 0

    def read(self, ctx, reg, data, length):
        if self.stale:
            value = b"Gaid" if reg == 0x08 else b"APP "
        elif self.down:
            return -1
        else:
            value = b"\0\0\0\0" if reg == 0x08 else self.modes[0]
        ctypes.memmove(data, value, 4)
        return length


def test_reset_wait_ignores_old_firmware_and_rides_out_the_reset(tmp_path):
    lib = command_lib(tmp_path)
    hpm = ResettingHpm(stale=3, down=20, modes=[b"BOOT", b"BOOT", b"APP "])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == 0
    assert mode.value == int.from_bytes(b"APP ", "little")
    # Ready only after the reset was seen and the boot modes passed.
    assert hpm.clock == (3 + 20 + 2) * 10
    assert hpm.wakes == 20


def test_reset_wait_accepts_app1(tmp_path):
    lib = command_lib(tmp_path)
    # Affirmative non-APP boot mode followed by APP1 returns 0 immediately.
    hpm = ResettingHpm(stale=0, down=2, modes=[b"BOOT", b"APP1"])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == 0
    assert mode.value == int.from_bytes(b"APP1", "little")
    assert hpm.clock == 3 * 10

    # Transport errors alone without a non-APP mode wait for the 1000 ms settle fallback.
    hpm = ResettingHpm(stale=0, down=2, modes=[b"APP1"])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == 1
    assert mode.value == int.from_bytes(b"APP1", "little")
    assert hpm.clock == 1000


def test_reset_wait_does_not_take_app_before_the_controller_goes_down(tmp_path):
    """CMD1 cleared while the old firmware still answers MODE with APP: that
    APP must not count at 0 ms. Ready once the controller was seen down."""
    lib = command_lib(tmp_path)
    hpm = ResettingHpm(stale=0, down=0, modes=[b"APP ", b"APP ", b"BOOT", b"APP "])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == 0
    assert mode.value == int.from_bytes(b"APP ", "little")
    # Two stale APP polls, the BOOT poll, then the new firmware's APP.
    assert hpm.clock == 3 * 10


def test_reset_wait_takes_an_unobserved_reset_only_after_the_settle_time(tmp_path):
    """The reset fell between two polls: MODE never left APP. Accept it no
    sooner than TI's 1000 ms reset-to-ready time, the old fixed wait."""
    lib = command_lib(tmp_path)
    hpm = ResettingHpm(stale=0, down=0, modes=[b"APP1"])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == 1  # TPS6598X_RESET_SETTLED
    assert mode.value == int.from_bytes(b"APP1", "little")
    assert hpm.clock == 1000


def test_reset_wait_fails_when_firmware_never_returns(tmp_path):
    lib = command_lib(tmp_path)
    hpm = ResettingHpm(stale=0, down=0, modes=[b"BOOT"])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == -2
    assert mode.value == int.from_bytes(b"BOOT", "little")
    assert hpm.clock == 2000


def test_reset_wait_fails_when_reset_never_happens(tmp_path):
    lib = command_lib(tmp_path)
    hpm = ResettingHpm(stale=10**6, down=0, modes=[b"APP "])
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(hpm.ops), None,
                                           ctypes.byref(mode)) == -2
    assert mode.value == 0


def test_reset_wait_fails_when_gaid_is_rejected(tmp_path):
    """CMD1 reads !CMD: the controller refused Gaid and never resets, so the
    old firmware's APP in MODE must not count as ready."""
    lib = command_lib(tmp_path)
    clock = [0]
    reads = []

    def read(ctx, reg, data, length):
        reads.append(reg)
        ctypes.memmove(data, b"!CMD" if reg == 0x08 else b"APP ", 4)
        return length

    def delay(ctx, usec):
        clock[0] += usec // 1000

    ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
              NOW(lambda ctx: clock[0]), DELAY(delay))
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                           ctypes.byref(mode)) == -1
    assert mode.value == 0
    assert reads == [0x08]


def test_reset_wait_revalidates_cmd1_after_transient_read_error(tmp_path):
    """A single failed CMD1 read must not skip CMD1 on later polls and accept
    stale APP while the controller subsequently reports !CMD or still holds Gaid."""
    lib = command_lib(tmp_path)

    for cmd1_after, expected_rc in [(b"!CMD", -1), (b"Gaid", -2)]:
        clock = [0]
        calls = [0]
        reads = []

        def read(ctx, reg, data, length, cmd1_after=cmd1_after):
            reads.append(reg)
            calls[0] += 1
            if calls[0] == 1:
                return -1
            value = cmd1_after if reg == 0x08 else b"APP "
            ctypes.memmove(data, value, 4)
            return length

        def delay(ctx, usec):
            clock[0] += usec // 1000

        ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
                  NOW(lambda ctx: clock[0]), DELAY(delay), WAKE(lambda ctx: 0))
        mode = ctypes.c_uint32()
        assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                               ctypes.byref(mode)) == expected_rc
        assert mode.value == 0
        assert 0x03 not in reads


def test_reset_wait_clears_transient_down_when_gaid_still_present(tmp_path):
    """Repeated CMD1 transport errors followed by Gaid prove the old firmware
    is still running; once CMD1 later clears, a stale APP must not pass
    immediately as if the controller had gone down."""
    lib = command_lib(tmp_path)
    clock = [0]
    cmd1_seq = [None, None, b"Gaid", b"\0\0\0\0"]
    mode_seq = [b"APP ", b"BOOT", b"APP "]

    def read(ctx, reg, data, length):
        if reg == 0x08:
            val = cmd1_seq.pop(0) if len(cmd1_seq) > 1 else cmd1_seq[0]
            if val is None:
                return -1
        else:
            val = mode_seq.pop(0) if len(mode_seq) > 1 else mode_seq[0]
        ctypes.memmove(data, val, 4)
        return length

    def delay(ctx, usec):
        clock[0] += usec // 1000

    ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
              NOW(lambda ctx: clock[0]), DELAY(delay), WAKE(lambda ctx: 0))
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                           ctypes.byref(mode)) == 0
    assert mode.value == int.from_bytes(b"APP ", "little")
    # Polls 0-1: CMD1 errors (sets went_down); Poll 2: Gaid (clears went_down);
    # Poll 3: CMD1=0 + stale APP (rejected); Poll 4: BOOT; Poll 5: APP.
    assert clock[0] == 50


def test_reset_wait_ignores_transport_errors_before_stale_app(tmp_path):
    """Repeated CMD1 or MODE transport errors alone must not prove restart:
    stale APP must still wait for an affirmative non-APP MODE (BOOT->APP) or
    fall back to the 1000 ms settle time when MODE never leaves APP."""
    lib = command_lib(tmp_path)

    # 1 or 2 consecutive CMD1 errors -> CMD1=0, MODE: APP -> BOOT -> APP (or APP forever).
    for cmd1_errs, mode_seq, expected_rc, expected_ms in [
        (1, [b"APP ", b"BOOT", b"APP "], 0, 30),
        (2, [b"APP ", b"BOOT", b"APP "], 0, 40),
        (1, [b"APP "], 1, 1000),
        (2, [b"APP "], 1, 1000),
    ]:
        clock = [0]
        cmd1_seq = [None] * cmd1_errs + [b"\0\0\0\0"]
        modes = list(mode_seq)

        def read(ctx, reg, data, length, cmd1_seq=cmd1_seq, modes=modes):
            if reg == 0x08:
                val = cmd1_seq.pop(0) if len(cmd1_seq) > 1 else cmd1_seq[0]
                if val is None:
                    return -1
            else:
                val = modes.pop(0) if len(modes) > 1 else modes[0]
            ctypes.memmove(data, val, 4)
            return length

        def delay(ctx, usec):
            clock[0] += usec // 1000

        ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
                  NOW(lambda ctx: clock[0]), DELAY(delay), WAKE(lambda ctx: 0))
        mode = ctypes.c_uint32()
        assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                               ctypes.byref(mode)) == expected_rc
        assert mode.value == int.from_bytes(b"APP ", "little")
        assert clock[0] == expected_ms

    # Repeated MODE read errors after CMD1 cleared -> stale APP -> BOOT -> APP (or settle).
    for mode_seq, expected_rc, expected_ms in [
        ([None, None, b"APP ", b"BOOT", b"APP "], 0, 40),
        ([None, None, b"APP "], 1, 1000),
    ]:
        clock = [0]
        modes = list(mode_seq)

        def read(ctx, reg, data, length, modes=modes):
            if reg == 0x08:
                val = b"\0\0\0\0"
            else:
                val = modes.pop(0) if len(modes) > 1 else modes[0]
                if val is None:
                    return -1
            ctypes.memmove(data, val, 4)
            return length

        def delay(ctx, usec):
            clock[0] += usec // 1000

        ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
                  NOW(lambda ctx: clock[0]), DELAY(delay), WAKE(lambda ctx: 0))
        mode = ctypes.c_uint32()
        assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                               ctypes.byref(mode)) == expected_rc
        assert mode.value == int.from_bytes(b"APP ", "little")
        assert clock[0] == expected_ms


def test_reset_wait_enforces_deadline_after_slow_mode_read(tmp_path):
    """A MODE read that completes past the 2000 ms deadline must time out
    rather than return success."""
    lib = command_lib(tmp_path)
    clock = [0]
    poll = [0]

    def read(ctx, reg, data, length):
        if reg == 0x08:
            ctypes.memmove(data, b"\0\0\0\0", 4)
            return length
        poll[0] += 1
        if poll[0] == 1:
            ctypes.memmove(data, b"BOOT", 4)
        else:
            clock[0] = 2005
            ctypes.memmove(data, b"APP ", 4)
        return length

    def delay(ctx, usec):
        clock[0] += usec // 1000

    ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
              NOW(lambda ctx: clock[0]), DELAY(delay), WAKE(lambda ctx: 0))
    mode = ctypes.c_uint32()
    assert lib.tps6598x_reset_wait_execute(ctypes.byref(ops), None,
                                           ctypes.byref(mode)) == -2
    assert clock[0] == 2005


def test_stuck_register_selection_uses_whole_command_deadline(tmp_path):
    lib = command_lib(tmp_path)
    clock = [0]
    reads = []

    def write(ctx, reg, data, length):
        if reg == 0x08:
            clock[0] += 1600  # selection never completes
        return length

    def read(ctx, reg, data, length):
        reads.append(reg)
        return -1

    ops = Ops(WRITE(write), READ(read), NOW(lambda ctx: clock[0]),
              DELAY(lambda ctx, usec: None))
    assert lib.tps6598x_command_execute(ctypes.byref(ops), None, b"TEST",
                                         None, 0, None, 0) == -2
    assert reads == []


def test_perpetually_busy_command_times_out_without_10000_polls(tmp_path):
    lib = command_lib(tmp_path)
    clock = [0]
    polls = []

    def read(ctx, reg, data, length):
        polls.append(reg)
        clock[0] += 100
        ctypes.memmove(data, b"BUSY", 4)
        return 4

    ops = Ops(WRITE(lambda ctx, reg, data, length: length), READ(read),
              NOW(lambda ctx: clock[0]), DELAY(lambda ctx, usec: None))
    assert lib.tps6598x_command_execute(ctypes.byref(ops), None, b"TEST",
                                         None, 0, None, 0) == -2
    assert 1 <= len(polls) <= 15


def test_status_and_power_reads_require_complete_values(tmp_path):
    source = (ROOT / "src/tps6598x.c").read_text()
    status = source[source.index("int tps6598x_cmd_status("):
                    source.index("int tps6598x_disable_irqs(")]
    power_start = source.index("int tps6598x_powerup(")
    power = source[power_start:source.index("\n}", power_start) + 2]
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef int tps6598x_dev_t;
#define TPS_REG_CMD1 8
#define TPS_CMD_INVALID 0x444d4321
#define TPS_REG_POWER_STATE 0x20
static int count;
static int tps6598x_read_reg(tps6598x_dev_t *d, u8 reg, u8 *data, size_t len)
{
    memset(data, 0, len);
    return count;
}
static int tps6598x_command(tps6598x_dev_t *d, const char *cmd, const u8 *in,
                            size_t ilen, u8 *out, size_t olen) { return 0; }
''' + status + power + r'''
int main(void)
{
    for (count = -1; count <= 4; count++)
        assert((tps6598x_cmd_status(NULL, "LOCK") == 0) == (count == 4));
    for (count = -1; count <= 1; count++)
        assert((tps6598x_powerup(NULL) == 0) == (count == 1));
    return 0;
}
'''
    binary = tmp_path / "tps-status"
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-x", "c", "-", "-o", str(binary)], input=harness, text=True, check=True,
    )
    subprocess.run([str(binary)], check=True)
