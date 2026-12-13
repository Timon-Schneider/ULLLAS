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


def silence(rate: int = 48000, duration: float = 12.0, channels: int = 2) -> np.ndarray:
    return np.zeros((int(round(rate * duration)), channels), dtype=np.float32)


BUILDERS = {
    "tones": tone_pair,
    "sweep": log_sweep,
    "multitone": multitone,
    "noise": noise,
    "silence": silence,
}


def write_probe(path: Path, kind: str = "tones", rate: int = 48000,
                duration: float = 12.0, channels: int = 2) -> dict:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = BUILDERS[kind](rate=rate, duration=duration, channels=channels)
    # IEEE float32 WAV; the test backend supports this natively.
    wavfile.write(str(path), rate, data.astype(np.float32))
    tones = [997.0 + 211.0 * ch for ch in range(channels)]
    return {
        "path": str(path),
        "kind": kind,
        "sample_rate": rate,
        "channels": channels,
        "duration": duration,
        "tones": tones,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("tests/out/signals/probe.wav"))
    ap.add_argument("--kind", choices=sorted(BUILDERS), default="tones")
    ap.add_argument("--sample-rate", type=int, default=48000)
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--channels", type=int, default=2)
    args = ap.parse_args()
    meta = write_probe(args.out, args.kind, args.sample_rate, args.duration, args.channels)
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
