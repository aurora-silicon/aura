# SPDX-License-Identifier: MIT
"""Continuous, outbound-only logging from an explicit dedicated CDC port."""
import hashlib
import os
from pathlib import Path
import threading
import time

from .windows_serial import escape_serial

_VUART_PACE_BYTES = 96
_VUART_PACE_DELAY = 0.012


class CdcSerialRecorder:
    def __init__(self, directory, device):
        import serial
        self.directory = Path(directory)
        self.device = device
        self.stop = threading.Event()
        self.finished = threading.Event()
        self.first_read = threading.Event()
        self.issues = []
        # The vUART bridge is an optional input path: its faults are kept apart from
        # self.issues so they never fail the logging capture that check() guards.
        self.bridge_issues = []
        self.state = {"bytes_received": 0, "chunks_received": 0,
                      "sha256": hashlib.sha256().hexdigest()}
        self.dev = self.raw = self.text = self.thread = None
        self._write_lock = threading.Lock()
        # Optional live file bridge (rx/tx files) for the guest vUART; off unless
        # AURA_VUART_DIR names a directory.
        self._bridge_dir = os.environ.get("AURA_VUART_DIR", "").strip()
        self._bridge_rx = None
        self._bridge_tx_thread = None
        try:
            self.raw = (self.directory / "guest-serial.bin").open("xb")
            self.text = (self.directory / "guest-serial.log").open("x", encoding="ascii", newline="\n")
            self.dev = serial.Serial(device, 115200, timeout=0.1, write_timeout=1)
            self.dev.dtr = True
            self._start_bridge()
            self.thread = threading.Thread(target=self._read, name="aura-guest-cdc", daemon=True)
            self.thread.start()
        except BaseException:
            self._stop_bridge()
            for resource in (self.dev, self.raw, self.text):
                if resource is not None:
                    try:
                        resource.close()
                    except Exception:
                        pass
            raise

    def _start_bridge(self):
        if not self._bridge_dir:
            return
        try:
            bdir = Path(self._bridge_dir)
            tx_dir = bdir / "tx"
            tx_dir.mkdir(parents=True, exist_ok=True)
            # Only the bridge's own request files: anything else in tx/ is left alone.
            for stale in tx_dir.glob("*.bin"):
                if not stale.is_file():
                    continue
                try:
                    stale.unlink()
                except OSError as error:
                    self._bridge_issue("clear " + stale.name, error)
            rx_path = bdir / "rx.log"
            self._bridge_rx = rx_path.open("wb")
            self._bridge_tx_thread = threading.Thread(
                target=self._tx_poll_loop, args=(tx_dir,),
                name="aura-guest-cdc-tx", daemon=True,
            )
            self._bridge_tx_thread.start()
        except Exception as error:
            self._bridge_issue("start", error)
            self._bridge_rx = None

    def _tx_poll_loop(self, tx_dir):
        stuck = set()
        while not self.stop.is_set():
            try:
                entries = sorted(p for p in tx_dir.iterdir()
                                 if p.suffix == ".bin" and p.is_file() and p.name not in stuck)
            except OSError:
                entries = []
            if not entries:
                time.sleep(0.005)
                continue
            for path in entries:
                if self.stop.is_set():
                    break
                try:
                    data = path.read_bytes()
                    path.unlink(missing_ok=True)
                except OSError as error:
                    # Left in place: skipped from now on, so the loop never spins on it.
                    stuck.add(path.name)
                    self._bridge_issue("read " + path.name, error)
                    continue
                if not data:
                    continue
                with self._write_lock:
                    if self.dev is None or self.stop.is_set():
                        continue
                    try:
                        for off in range(0, len(data), _VUART_PACE_BYTES):
                            chunk = data[off : off + _VUART_PACE_BYTES]
                            self.dev.write(chunk)
                            self.dev.flush()
                            if len(data) > _VUART_PACE_BYTES:
                                time.sleep(_VUART_PACE_DELAY)
                    except OSError as error:
                        # serial.SerialTimeoutException is an OSError: a guest that stops
                        # reading loses this request, and the bridge goes on to the next.
                        self._bridge_issue("write " + path.name, error)

    def _broadcast(self, data):
        rx = self._bridge_rx
        if rx is None:
            return
        try:
            rx.write(data)
            rx.flush()
        except Exception:
            pass

    def _stop_bridge(self):
        rx = self._bridge_rx
        self._bridge_rx = None
        if rx is not None:
            try:
                rx.close()
            except Exception:
                pass

    def _bridge_issue(self, phase, error):
        if len(self.bridge_issues) < 16:
            self.bridge_issues.append(phase + ": " + type(error).__name__ + ": " + str(error)[:512])
        print(f"aura-guest-cdc: vUART bridge {phase}: {type(error).__name__}: {error}", flush=True)

    def _issue(self, phase, error):
        if len(self.issues) < 16:
            self.issues.append(phase + ": " + type(error).__name__ + ": " + str(error)[:512])

    def _read(self):
        digest = hashlib.sha256()
        count = chunks = 0
        try:
            while not self.stop.is_set():
                data = self.dev.read(16384)
                self.first_read.set()
                if not data:
                    continue
                self.raw.write(data)
                self.raw.flush()
                digest.update(data)
                count += len(data)
                chunks += 1
                # Publish an immutable snapshot; receipt reads cannot race a
                # digest update or observe mismatched count/hash fields.
                self.state = {"bytes_received": count, "chunks_received": chunks,
                              "sha256": digest.hexdigest()}
                self.text.write(escape_serial(data))
                self.text.flush()
                self._broadcast(data)
        except Exception as error:
            if not self.stop.is_set():
                self._issue("read-or-file", error)
        finally:
            self._stop_bridge()
            for name, resource in (("port", self.dev), ("raw", self.raw), ("readable", self.text)):
                try:
                    resource.close()
                except Exception as error:
                    self._issue("close-" + name, error)
            self.finished.set()
            self.first_read.set()

    def wait_ready(self):
        if not self.first_read.wait(1):
            raise RuntimeError("dedicated CDC reader did not complete its initial timed read")
        self.check()

    def check(self):
        if self.issues or (self.finished.is_set() and not self.stop.is_set()):
            raise RuntimeError("dedicated CDC reader failed: " + "; ".join(self.issues))

    def close(self):
        self.stop.set()
        self._stop_bridge()
        if self.thread is None:
            return
        self.thread.join(1)
        if self.thread.is_alive():
            try:
                cancel = getattr(self.dev, "cancel_read", None)
                if cancel is not None:
                    cancel()
            except Exception as error:
                self._issue("cancel-read", error)
            self.thread.join(1)
        if self.thread.is_alive():
            try:
                self.dev.close()
            except Exception as error:
                self._issue("force-close-port", error)
            self.thread.join(1)
        if self.thread.is_alive():
            self._issue("cleanup", RuntimeError("reader did not stop within three bounded joins"))

    def summary(self):
        return {"mode": "cdc", "device": self.device,
                "raw": "guest-serial.bin", "readable": "guest-serial.log", **self.state,
                "reader_stopped": self.finished.is_set(), "issues": list(self.issues),
                "vuart_bridge_issues": list(self.bridge_issues),
                "target_dropped_bytes": None, "drop_count_final": False,
                "received_final": False, "capture_complete": False,
                "completeness": "unavailable-on-raw-cdc", "bidirectional_kd": False}
