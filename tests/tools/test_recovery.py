"""End-to-end recovery tests that need real processes.

The packet-level behaviour is covered by tests/stream_tests.c under a virtual
clock.  These cases depend on threads, the console and process-wide re-init:

* the receiver keeps playing while its console output is blocked (text
  selected in a Windows console, Ctrl+S in a terminal);
* sender and receiver rebuild the stream when the audio device asks for it.
"""

from __future__ import annotations

import os
import re
import shutil
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BINARY = Path(os.environ.get("ULLLAS_TEST_BINARY",
                             ROOT / "build" / ("ulllas_test.exe" if os.name == "nt" else "ulllas_test")))
RATE = 48000


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Stream:
    """One real sender (generated tone) and one real receiver."""

    def __init__(self, rx_env: dict[str, str], tx_env: dict[str, str], rx_seconds: float,
                 tx_seconds: float, rx_stderr=None) -> None:
        self.dir = Path(tempfile.mkdtemp(prefix="ulllas_recovery_"))
        common = ["--backend", "null", "--unicast", "--port", str(free_port()), "--buffer", "480"]
        env = dict(os.environ, ULLLAS_TEST_WAV_OUT=str(self.dir / "out.wav"),
                   ULLLAS_TEST_READY=str(self.dir / "ready"), ULLLAS_TEST_DURATION=str(rx_seconds), **rx_env)
        self.rx_log = open(self.dir / "rx.log", "wb")
        self.tx_log = open(self.dir / "tx.log", "wb")
        self.rx = subprocess.Popen([str(BINARY), "recv", *common, "--bind", "127.0.0.1", "--jitter", "4"], env=env,
                                   stdout=self.rx_log, stderr=rx_stderr or self.rx_log)
        end = time.monotonic() + 5
        while not (self.dir / "ready").exists() and time.monotonic() < end:
            time.sleep(0.01)
        env = dict(os.environ, ULLLAS_TEST_DURATION=str(tx_seconds), **tx_env)
        self.tx = subprocess.Popen([str(BINARY), "send", *common, "--target", "127.0.0.1"], env=env,
                                   stdout=self.tx_log, stderr=self.tx_log)

    def finish(self) -> None:
        for p in (self.tx, self.rx):
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        self.rx_log.close()
        self.tx_log.close()

    def log(self, name: str) -> str:
        return (self.dir / f"{name}.log").read_text(errors="replace")

    def audible(self) -> np.ndarray:
        """Per 10 ms of receiver output: is there any signal?"""
        pcm = np.frombuffer((self.dir / "out.wav").read_bytes()[44:], "<i4").reshape(-1, 2)
        n = len(pcm) // 480
        return np.abs(pcm[:n * 480, 0].astype(np.int64)).reshape(n, 480).max(axis=1) > 0


@unittest.skipUnless(BINARY.exists(), f"{BINARY} not built")
class RecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        # All cases stream in real time; run them side by side.
        read_fd, write_fd = os.pipe()
        cls.blocked = Stream({}, {}, 7.5, 6.0, rx_stderr=write_fd)
        console = b""
        while b"Waiting for stream" not in console:
            console += os.read(read_fd, 4096)

        def fill() -> None:
            try:
                while True:
                    os.write(write_fd, b"." * 256)
            except OSError:
                pass

        def drain() -> None:
            while os.read(read_fd, 65536):
                pass

        threading.Thread(target=fill, daemon=True).start()  # nobody reads: the pipe is full from now on
        cls.rx_reset = Stream({"ULLLAS_TEST_RESTART_AT": "1.5"}, {}, 3.0, 6.0)
        cls.tx_reset = Stream({}, {"ULLLAS_TEST_RESTART_AT": "1.5"}, 7.0, 3.0)
        time.sleep(6.0)
        threading.Thread(target=drain, daemon=True).start()
        for s in (cls.blocked, cls.rx_reset, cls.tx_reset):
            s.finish()

    @classmethod
    def tearDownClass(cls) -> None:
        for s in (cls.blocked, cls.rx_reset, cls.tx_reset):
            shutil.rmtree(s.dir, ignore_errors=True)

    def test_blocked_console_does_not_stop_audio(self) -> None:
        self.assertEqual(self.blocked.rx.returncode, 0)
        self.assertGreater(self.blocked.audible().sum(), 550)  # of 600

    def test_receiver_reinitialises_on_device_reset(self) -> None:
        self.assertEqual(self.rx_reset.rx.returncode, 0)
        self.assertEqual(len(re.findall("reinitialising", self.rx_reset.log("rx"))), 1)
        # The WAV is recreated on re-init: this is audio after the reset.
        self.assertGreater(self.rx_reset.audible().sum(), 250)  # of 300

    def test_sender_reinitialises_on_device_reset(self) -> None:
        self.assertEqual(self.tx_reset.tx.returncode, 0)
        self.assertEqual(len(re.findall("reinitialising", self.tx_reset.log("tx"))), 1)
        on = self.tx_reset.audible()
        first, last = np.flatnonzero(on)[[0, -1]]
        self.assertGreater(last - first, 500)            # 1.5 s + pause + 3 s
        self.assertGreater(on[first:last].sum(), 420)


if __name__ == "__main__":
    unittest.main()
