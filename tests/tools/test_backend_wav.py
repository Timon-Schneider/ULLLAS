#!/usr/bin/env python3
"""Test the headless backend's WAV input formats and malformed files."""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from gen_signals import write_probe  # noqa: E402

ROOT = HERE.parents[1]
BINARY = ROOT / "build" / ("ulllas_test.exe" if os.name == "nt" else "ulllas_test")


class BackendWavTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._tmp = tempfile.TemporaryDirectory(prefix="ulllas-wav-")
        cls.dir = Path(cls._tmp.name)

    @classmethod
    def tearDownClass(cls) -> None:
        cls._tmp.cleanup()

    def _run_sender(self, wav: Path) -> subprocess.CompletedProcess:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        sock.close()
        env = dict(os.environ)
        env.update({
            "ULLLAS_TEST_WAV_IN": str(wav),
            "ULLLAS_TEST_DURATION": "0.4",
            "ULLLAS_TEST_STATS": str(self.dir / "sender_stats.json"),
            "ULLLAS_TEST_VERBOSE": "1",
        })
        cmd = [str(BINARY), "send", "--backend", "null", "--unicast",
               "--target", "127.0.0.1", "--port", str(port),
               "--in-channels", "0,1", "--sample-rate", "48000",
               "--bit-depth", "24", "--buffer", "128"]
        return subprocess.run(cmd, cwd=str(ROOT), env=env,
                              capture_output=True, text=True, timeout=15)

    def test_supported_wav_formats(self) -> None:
        for dtype in ("int16", "int24", "int32", "float32", "float64"):
            wav = self.dir / f"probe_{dtype}.wav"
            write_probe(wav, "tones", 48000, 2.0, 2, dtype)
            p = self._run_sender(wav)
            self.assertEqual(p.returncode, 0, (dtype, p.stdout, p.stderr))

    def test_truncated_wav_is_rejected(self) -> None:
        wav = self.dir / "truncated.wav"
        # Valid RIFF header with an empty data chunk.
        wav.write_bytes(b"RIFF" + (36).to_bytes(4, "little") + b"WAVE"
                        + b"fmt " + (16).to_bytes(4, "little")
                        + (1).to_bytes(2, "little") + (2).to_bytes(2, "little")
                        + (48000).to_bytes(4, "little")
                        + (48000 * 2 * 2).to_bytes(4, "little")
                        + (4).to_bytes(2, "little") + (16).to_bytes(2, "little")
                        + b"data" + (0).to_bytes(4, "little"))
        p = self._run_sender(wav)
        self.assertNotEqual(p.returncode, 0, (p.stdout, p.stderr))

    def test_odd_sized_chunk_is_padded(self) -> None:
        wav = self.dir / "odd_chunk.wav"
        write_probe(wav, "tones", 48000, 1.0, 2, "float32")
        raw = wav.read_bytes()
        # Insert an odd-sized JUNK chunk after WAVE.  RIFF chunks are padded
        # to an even length; the loader must skip the pad byte.
        junk = b"JUNK" + (3).to_bytes(4, "little") + b"abc" + b"\x00"
        raw = raw[:12] + junk + raw[12:]
        # Patch RIFF size to include the new chunk.
        raw = raw[:4] + (len(raw) - 8).to_bytes(4, "little") + raw[8:]
        wav.write_bytes(raw)
        p = self._run_sender(wav)
        self.assertEqual(p.returncode, 0, (p.stdout, p.stderr))


if __name__ == "__main__":
    unittest.main()
