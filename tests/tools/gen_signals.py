#!/usr/bin/env python3
"""Generate deterministic WAV probes for the ULLLAS test suite.

The default probe is a two-channel pair of pure tones at different
frequencies.  That makes channel swaps, dropouts, clicks and harmonic
distortion easy to measure numerically.  Other probes (sweep, multitone,
noise) exercise different parts of the DSP path.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.io import wavfile


def _fade(data: np.ndarray, rate: int, seconds: float = 0.010) -> np.ndarray:
    n = min(int(rate * seconds), data.shape[0] // 2)
    if n > 0:
        ramp = np.linspace(0.0, 1.0, n, dtype=np.float32)[:, None]
        data[:n] *= ramp
        data[-n:] *= ramp[::-1]
    return data


def tone_pair(rate: int = 48000, duration: float = 12.0, channels: int = 2,
              amp: float = 0.25) -> np.ndarray:
    n = int(round(rate * duration))
    t = np.arange(n, dtype=np.float64) / rate
    out = np.zeros((n, channels), dtype=np.float32)
    for ch in range(channels):
        # Different frequency per channel makes a channel swap obvious.
        freq = 997.0 + 211.0 * ch
        phase = 0.17 * ch
        out[:, ch] = amp * np.sin(2.0 * np.pi * freq * t + phase)
    return _fade(out, rate)


def log_sweep(rate: int = 48000, duration: float = 12.0, channels: int = 2,
              amp: float = 0.2) -> np.ndarray:
    n = int(round(rate * duration))
    t = np.arange(n, dtype=np.float64) / rate
    f0, f1 = 20.0, min(20000.0, rate * 0.45)
    k = np.log(f1 / f0)
    phase = 2.0 * np.pi * f0 * duration / k * (np.exp(t / duration * k) - 1.0)
    out = np.zeros((n, channels), dtype=np.float32)
    for ch in range(channels):
        out[:, ch] = amp * np.sin(phase + ch * 0.3)
    return _fade(out, rate)


def multitone(rate: int = 48000, duration: float = 12.0, channels: int = 2,
              amp: float = 0.12) -> np.ndarray:
    n = int(round(rate * duration))
    t = np.arange(n, dtype=np.float64) / rate
    rng = np.random.default_rng(12345)
    freqs = np.geomspace(80.0, 10000.0, 12)
    out = np.zeros((n, channels), dtype=np.float32)
    for ch in range(channels):
        signal = np.zeros(n, dtype=np.float64)
        for i, f in enumerate(freqs):
            signal += np.sin(2.0 * np.pi * f * t + rng.uniform(0, 2 * np.pi) + i * ch)
        signal /= np.max(np.abs(signal)) + 1e-12
        out[:, ch] = (amp * signal).astype(np.float32)
    return _fade(out, rate)


def noise(rate: int = 48000, duration: float = 12.0, channels: int = 2,
          amp: float = 0.1) -> np.ndarray:
    n = int(round(rate * duration))
    rng = np.random.default_rng(54321)
    out = (amp * rng.standard_normal((n, channels))).astype(np.float32)
    # Soft first-order low-pass to make it less harsh but still broadband.
    for ch in range(channels):
        out[1:, ch] = 0.7 * out[1:, ch] + 0.3 * out[:-1, ch]
    return _fade(out, rate)


def noise_bandlimited(rate: int = 48000, duration: float = 12.0,
                      channels: int = 2, amp: float = 0.1,
                      cutoff_hz: float = 10000.0) -> np.ndarray:
    """Band-limited noise: deterministic, non-periodic and safe for SRC tests.

    Full-band white noise is an unfair probe for any fractional-delay
    resampler because it carries energy at Nyquist.  This variant low-passes
    the noise so a resampler can be judged on in-band fidelity, while still
    having a unique waveform for alignment/recovery checks.
    """
    n = int(round(rate * duration))
    rng = np.random.default_rng(54321)
    out = np.zeros((n, channels), dtype=np.float64)
    cutoff = min(float(cutoff_hz), rate * 0.45)
    sos = signal.butter(8, cutoff / (rate / 2.0), btype="lowpass", output="sos")
    for ch in range(channels):
        x = rng.standard_normal(n)
        x = signal.sosfiltfilt(sos, x)
        peak = float(np.max(np.abs(x))) if n else 0.0
        if peak > 0:
            x *= amp / peak
        out[:, ch] = x
    return _fade(out.astype(np.float32), rate)


def silence(rate: int = 48000, duration: float = 12.0, channels: int = 2) -> np.ndarray:
    return np.zeros((int(round(rate * duration)), channels), dtype=np.float32)


BUILDERS = {
    "tones": tone_pair,
    "sweep": log_sweep,
    "multitone": multitone,
    "noise": noise,
    "noise_bw": noise_bandlimited,
    "silence": silence,
}


def _write_wav24(path: Path, rate: int, data: np.ndarray) -> None:
    """Write a 24-bit PCM WAV (scipy only supports 32-bit PCM/float)."""
    import struct
    pcm = np.clip(data * 8388607.0, -8388608, 8388607).astype(np.int32)
    n, ch = pcm.shape
    raw = bytearray()
    for i in range(n):
        for c in range(ch):
            v = int(pcm[i, c]) & 0xFFFFFF
            raw += bytes((v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF))
    block = ch * 3
    header = b"RIFF" + struct.pack("<I", 36 + len(raw)) + b"WAVE"
    header += b"fmt " + struct.pack("<IHHIIHH", 16, 1, ch, rate,
                                    rate * block, block, 24)
    header += b"data" + struct.pack("<I", len(raw))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header + raw)


def write_probe(path: Path, kind: str = "tones", rate: int = 48000,
                duration: float = 12.0, channels: int = 2,
                dtype: str = "float32") -> dict:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = BUILDERS[kind](rate=rate, duration=duration, channels=channels)
    if dtype == "int24":
        _write_wav24(path, rate, data)
    elif dtype == "int16":
        wavfile.write(str(path), rate,
                      np.clip(data * 32768.0, -32768, 32767).astype(np.int16))
    elif dtype == "int32":
        wavfile.write(str(path), rate,
                      np.clip(data * 2147483647.0, -2147483648, 2147483647).astype(np.int32))
    else:
        # The test backend supports float32/float64 WAV input.
        wavfile.write(str(path), rate, data.astype(dtype))
    tones = [997.0 + 211.0 * ch for ch in range(channels)]
    return {
        "path": str(path),
        "kind": kind,
        "sample_rate": rate,
        "channels": channels,
        "duration": duration,
        "tones": tones,
        "dtype": dtype,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("tests/out/signals/probe.wav"))
    ap.add_argument("--kind", choices=sorted(BUILDERS), default="tones")
    ap.add_argument("--sample-rate", type=int, default=48000)
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--channels", type=int, default=2)
    ap.add_argument("--dtype", choices=["float32", "float64", "int16",
                                        "int24", "int32"], default="float32")
    args = ap.parse_args()
    meta = write_probe(args.out, args.kind, args.sample_rate, args.duration,
                       args.channels, args.dtype)
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
