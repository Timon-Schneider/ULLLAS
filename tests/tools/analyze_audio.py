#!/usr/bin/env python3
"""Objective audio-quality analysis for ULLLAS end-to-end captures.

The receiver's WAV output is compared with the known sender probe.  The report
contains numbers an agent (or a human) can inspect without listening:

  * end-to-end latency and clock drift
  * SNR and segmental SNR
  * THD and THD+N for tone probes
  * dropout events (time, duration, total)
  * digital-silence / PLC-hold runs
  * click/glitch events detected in the error signal
  * clipping, peak/RMS levels, channel-swap detection
  * ULLLAS receiver counters and network-emulator counters

No perceptual codec score is attempted: for uncompressed PCM the signal-domain
metrics above are the useful ones.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Optional

import numpy as np
from scipy import signal
from scipy.io import wavfile


# ---------------------------------------------------------------------------
# Loading and helpers
# ---------------------------------------------------------------------------

def read_json(path: str | Path | None) -> dict:
    if not path:
        return {}
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError, UnboundLocalError):
        return {}


def read_jsonl(path: str | Path | None) -> list[dict]:
    if not path:
        return []
    rows: list[dict] = []
    try:
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    except OSError:
        return []
    return rows


def sender_rate(audio_meta_path: str | Path | None) -> Optional[float]:
    """Frames per second the sender's device really delivered, None if unknown."""
    meta = read_json(audio_meta_path)
    callbacks, wall = float(meta.get("callbacks") or 0), float(meta.get("wall_s") or 0)
    if callbacks < 2 or wall <= 0 or meta.get("clock_ramp_ppm_per_s"):
        return None
    # The first callback comes at the start, not after one period.
    return float(meta["frames"]) * (callbacks - 1) / callbacks / wall


def buffer_drift(rows: list[dict], total: np.ndarray, t: np.ndarray, mask: np.ndarray,
                 rate: int, tx_rate: Optional[float]) -> float:
    """How fast the buffer fills (+) or drains, in ppm of the sample rate.

    A callback finds a block more or less depending on whether it runs just before
    or just after the packets arrive.  Where the two coincide, network jitter
    decides, and over a few seconds the level of an intact buffer seems to change
    by hundreds of ppm.  So do not wait for the packets: what the buffer holds
    minus the sender's position it reaches up to is what the receiver has consumed,
    plus or minus audio it inserted or lost.  The sender's own clock is the rest."""
    slope = float(np.polyfit(t[mask], total[mask], 1)[0])
    if tx_rate is not None and "written" in rows[0]:
        written = np.array([float(r["written"]) for r in rows])[:len(total)][mask]
        since = np.array([float(r["since"]) for r in rows])[:len(total)][mask]
        # Not across an outage or a restart of the sender.
        if written[0] > 0 and np.all(np.diff(written) >= 0) and since.max() < 0.1 * rate:
            slope = float(np.polyfit(t[mask], total[mask] - written, 1)[0]) + tx_rate
    return slope / float(rate) * 1e6


def analyze_buffer_telemetry(path: str | Path | None, rate: int,
                             tx_rate: Optional[float] = None) -> dict[str, Any]:
    """Summarise high-rate receiver ring/FIFO telemetry.

    Settling is defined as the first time total buffered audio stays above 90 %
    of target for one second.  Empty events are only counted after that point,
    which is exactly the "it settled and later dropped out" condition.
    """
    rows = read_jsonl(path)
    if len(rows) < 5:
        return {"telemetry_available": False}
    t = np.array([float(r.get("t", 0.0)) for r in rows])
    total = np.array([float(r.get("total", 0.0)) for r in rows])
    avail = np.array([float(r.get("avail", 0.0)) for r in rows])
    fifo = np.array([float(r.get("fifo", 0.0)) for r in rows])
    target = float(np.median([float(r.get("target", 0.0)) for r in rows]))
    ratio = np.array([float(r.get("ratio", 1.0)) for r in rows])
    # With drift compensation the *average* level is held, but callbacks always
    # see it at the same, random point between two packets: up to half a packet
    # more or less.  The time since the last packet tells which point it is.
    level = total
    if rows[0].get("drift") and "since" in rows[0]:
        burst = np.array([float(r.get("tx_burst", 0.0)) for r in rows])
        since = np.array([float(r.get("since", 0.0)) for r in rows])
        level = total + np.clip(since, 0.0, burst) - 0.5 * burst
    under = np.array([float(r.get("underruns", 0.0)) for r in rows])
    starve = np.array([float(r.get("src_starved", 0.0)) for r in rows])
    if target <= 0:
        target = max(1.0, float(np.percentile(total, 50)))

    # The receiver deliberately outlives the sender.  Ignore the final drain
    # (total -> 0 forever) so it is not reported as a buffer automation
    # failure.
    active = np.flatnonzero(total > max(1.0, 0.10 * target))
    if active.size:
        end = int(active[-1]) + 1
        t, total, avail, fifo, ratio = t[:end], total[:end], avail[:end], fifo[:end], ratio[:end]
        level = level[:end]
        under, starve = under[:end], starve[:end]
    active_end_t = float(t[-1]) if len(t) else 0.0

    # 1-second sustained high-buffer settling.
    hi = total >= 0.90 * target
    settle_idx = 0
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] + 1.0, side="right")
        if j <= len(t) and np.all(hi[i:j]):
            settle_idx = i
            break
    settle_t = float(t[settle_idx])
    # Exclude the last 0.25 s before the stream ends; the final drain is not
    # an automation failure.
    active_mask = t <= max(settle_t, active_end_t - 0.25)
    mask = (t >= settle_t) & active_mask
    ta = total[mask]
    aa = avail[mask]
    fa = fifo[mask]
    ra = ratio[mask]

    empty_thresh = max(1.0, 0.20 * target)
    empty = ta < empty_thresh
    # Merge empty runs and record their audio-time lengths.
    empty_events: list[dict[str, float]] = []
    i = 0
    while i < len(empty):
        if not empty[i]:
            i += 1
            continue
        j = i
        while j < len(empty) and empty[j]:
            j += 1
        prev = ta[max(0, i - 10):i]
        nxt = ta[j:j + 10]
        empty_events.append({
            "start_s": float(t[mask][i]),
            "duration_s": float((j - i) * np.median(np.diff(t)) if j - i > 1 else 0.0),
            "min_total": float(np.min(ta[i:j])),
            "max_total_before": float(np.max(prev)) if prev.size else None,
            "max_total_after": float(np.max(nxt)) if nxt.size else None,
            "ratio_at_event": float(ra[i]) if i < len(ra) else None,
        })
        i = j

    # Pitch/control movement: ratio slew is what the listener hears as bend.
    dr = np.abs(np.diff(ra)) if len(ra) > 1 else np.array([0.0])
    mi = np.flatnonzero(mask)
    end_idx = int(mi[-1]) if mi.size else settle_idx
    buffer_drift_ppm = None
    try:
        if len(ta) > 20 and len(t[mask]) == len(ta):
            buffer_drift_ppm = buffer_drift(rows, total, t, mask, rate, tx_rate)
    except Exception:
        buffer_drift_ppm = None
    return {
        "telemetry_available": True,
        "telemetry_rows": int(len(rows)),
        "buffer_drift_ppm": buffer_drift_ppm,
        "active_end_s": active_end_t,
        "settle_s": settle_t,
        "target_frames": target,
        "min_total_after_settle": float(np.min(ta)) if len(ta) else 0.0,
        "p5_total_after_settle": float(np.percentile(ta, 5)) if len(ta) else 0.0,
        "median_total_after_settle": float(np.median(ta)) if len(ta) else 0.0,
        "median_level_after_settle": float(np.median(level[mask])) if len(ta) else 0.0,
        "max_total_after_settle": float(np.max(ta)) if len(ta) else 0.0,
        "min_avail_after_settle": float(np.min(aa)) if len(aa) else 0.0,
        "min_fifo_after_settle": float(np.min(fa)) if len(fa) else 0.0,
        "empty_after_settle": int(len(empty_events)),
        "empty_events": empty_events[:50],
        "ratio_min": float(np.min(ra)) if len(ra) else 1.0,
        "ratio_max": float(np.max(ra)) if len(ra) else 1.0,
        "ratio_peak_to_peak_ppm": float((np.max(ra) - np.min(ra)) * 1e6) if len(ra) else 0.0,
        "ratio_max_step_ppm": float(np.max(dr) * 1e6) if len(dr) else 0.0,
        "underruns_after_settle": int(max(0, int(under[end_idx] - under[settle_idx]))),
        "src_starved_after_settle": int(max(0, int(starve[end_idx] - starve[settle_idx]))),
        "series": {
            "t": t[::max(1, len(t) // 2000)].round(4).tolist(),
            "total": total[::max(1, len(total) // 2000)].round(2).tolist(),
            "avail": avail[::max(1, len(avail) // 2000)].round(2).tolist(),
            "fifo": fifo[::max(1, len(fifo) // 2000)].round(2).tolist(),
            "ratio": ratio[::max(1, len(ratio) // 2000)].round(8).tolist(),
        },
    }


def analyze_pitch(out: np.ndarray, rate: int, tones: list[float] | None,
                  window_s: float = 0.10, hop_s: float = 0.05) -> dict[str, Any]:
    """Estimate per-window pitch deviation in cents for the tone probe."""
    if not tones:
        return {"pitch_available": False}
    ch = min(out.shape[1], len(tones))
    win = max(256, int(window_s * rate))
    hop = max(1, int(hop_s * rate))
    # Two passes: reject near-silent windows (mostly fade/leading silence or
    # outage) using a level relative to the median active window.  A window
    # holding only a millisecond sliver of the probe edge has plenty of FFT
    # leakage but no meaningful pitch estimate.
    candidates: list[tuple[int, float]] = []
    for start in range(0, max(0, out.shape[0] - win), hop):
        level = rms(out[start:start + win])
        if level >= 10 ** (-55.0 / 20.0):
            candidates.append((start, level))
    if not candidates:
        return {"pitch_available": False}
    median_level = float(np.median([level for _, level in candidates]))
    level_floor = max(10 ** (-55.0 / 20.0), 0.25 * median_level)

    tracks: list[list[float]] = []
    times: list[float] = []
    for start, level in candidates:
        if level < level_floor:
            continue
        seg = out[start:start + win]
        times.append((start + win / 2) / rate)
        row = []
        for c in range(ch):
            x = seg[:, c] * np.hanning(win)
            spec = np.fft.rfft(x, n=win * 4)
            freqs = np.fft.rfftfreq(win * 4, 1.0 / rate)
            f0 = tones[c]
            lo, hi = np.searchsorted(freqs, f0 * 0.90), np.searchsorted(freqs, f0 * 1.10)
            if hi <= lo + 2:
                row.append(0.0)
                continue
            k = lo + int(np.argmax(np.abs(spec[lo:hi])))
            # Parabolic interpolation around the peak.
            if 0 < k < len(spec) - 1:
                a, b, cc = np.abs(spec[k - 1]), np.abs(spec[k]), np.abs(spec[k + 1])
                den = a - 2 * b + cc
                delta = 0.5 * (a - cc) / den if abs(den) > 1e-20 else 0.0
            else:
                delta = 0.0
            fpk = freqs[k] + delta * (freqs[1] - freqs[0])
            row.append(1200.0 * math.log2(max(fpk, 1e-9) / f0))
        tracks.append(row)
    if not tracks:
        return {"pitch_available": False}
    arr = np.array(tracks)
    flat = np.abs(arr)
    return {
        "pitch_available": True,
        "pitch_cents_median": [float(x) for x in np.median(arr, axis=0)],
        "pitch_cents_abs_median": float(np.median(flat)),
        "pitch_cents_abs_p95": float(np.percentile(flat, 95)),
        "pitch_cents_abs_max": float(np.max(flat)),
        "pitch_cents_std": float(np.std(arr)),
        "pitch_series": {"t": [round(x, 4) for x in times[::max(1, len(times) // 1000)]],
                         "cents": arr[::max(1, len(times) // 1000)].round(3).tolist()},
    }


def analyze_marker_latency(events_path: str | Path | None,
                           telemetry_path: str | Path | None,
                           out: np.ndarray, rate: int) -> dict[str, Any]:
    """Measure sender-capture -> receiver-playback latency from click markers."""
    events = read_jsonl(events_path)
    rows = read_jsonl(telemetry_path)
    if not events or not rows or out.size == 0:
        return {"marker_latency_available": False}
    abs_t = []
    for r in rows:
        if "abs" in r:
            abs_t.append((float(r["frame"]), float(r["nframes"]), float(r["abs"])))
    if not abs_t:
        return {"marker_latency_available": False}

    nyq = rate / 2.0
    try:
        sos = signal.butter(6, min(6000.0, nyq * 0.8) / nyq, btype="highpass", output="sos")
        hp = np.abs(signal.sosfiltfilt(sos, out, axis=0)).max(axis=1)
    except Exception:
        hp = np.abs(out).max(axis=1)
    med = float(np.median(hp))
    mad = float(np.median(np.abs(hp - med))) + 1e-12
    # The deliberate marker impulse is much larger than PLC/network clicks.
    # Require a substantial fraction of the strongest impulse so a dropped
    # packet's concealment edge is not mistaken for a latency marker.
    marker_height = max(0.02, med + 10.0 * mad, 0.5 * float(np.max(hp)))
    peaks, _ = signal.find_peaks(hp, height=marker_height,
                                 distance=max(1, int(0.10 * rate)))
    if len(peaks) == 0:
        return {"marker_latency_available": False}

    # Map output marker sample to the wall time of the callback that played it.
    starts = np.array([x[0] for x in abs_t], dtype=np.float64)
    ends = starts + np.array([x[1] for x in abs_t], dtype=np.float64)
    walls = np.array([x[2] for x in abs_t], dtype=np.float64)
    out_abs = []
    for p in peaks:
        j = int(np.searchsorted(starts, p, side="right") - 1)
        if j < 0:
            continue
        if p < starts[j] or p >= ends[j]:
            # marker between callback blocks; use nearest
            j = int(np.argmin(np.abs(starts - p)))
        out_abs.append(walls[j] + (p - starts[j]) / rate)
    out_abs.sort()

    sender_t = sorted(float(e.get("t_wall", 0.0)) for e in events)
    lat = []
    # Pair each output marker with the nearest preceding sender marker.  A
    # marker can be lost without shifting every later pairing.
    for ot in out_abs:
        j = int(np.searchsorted(sender_t, ot, side="right") - 1)
        if j < 0:
            continue
        dt = ot - sender_t[j]
        if 0.0 < dt < 1.0:
            lat.append(dt)
    if not lat:
        return {"marker_latency_available": False,
                "marker_output_count": len(peaks),
                "marker_sender_count": len(events)}
    a = np.array(lat) * 1000.0
    return {
        "marker_latency_available": True,
        "marker_count": int(len(a)),
        "marker_sender_count": len(events),
        "marker_output_count": len(peaks),
        "latency_min_ms": float(np.min(a)),
        "latency_median_ms": float(np.median(a)),
        "latency_p95_ms": float(np.percentile(a, 95)),
        "latency_max_ms": float(np.max(a)),
        "latency_std_ms": float(np.std(a)),
        "latency_series_ms": a.round(3).tolist()[:500],
    }


def load_wav(path: str | Path) -> tuple[int, np.ndarray]:
    rate, raw = wavfile.read(str(path))
    if raw.ndim == 1:
        raw = raw[:, None]
    if raw.dtype == np.int16:
        x = raw.astype(np.float64) / 32768.0
    elif raw.dtype == np.int32:
        x = raw.astype(np.float64) / 2147483648.0
    elif raw.dtype == np.uint8:
        x = (raw.astype(np.float64) - 128.0) / 128.0
    elif raw.dtype in (np.float32, np.float64):
        x = raw.astype(np.float64)
    else:
        raise ValueError(f"unsupported WAV dtype {raw.dtype}")
    x = np.nan_to_num(x, nan=0.0, posinf=0.0, neginf=0.0)
    return int(rate), x


def jsonable(value: Any) -> Any:
    """Convert numpy scalars/arrays and nested containers to JSON-safe types."""
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def db(x: float, floor: float = -200.0) -> float:
    if x <= 0.0 or not math.isfinite(x):
        return floor
    return 20.0 * math.log10(max(x, 1e-20))


def rms(x: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else 0.0


def block_rms(x: np.ndarray, block: int) -> np.ndarray:
    """Per-channel block RMS. x is frames x channels."""
    n = x.shape[0]
    if n == 0:
        return np.zeros((0, x.shape[1]))
    blocks = (n + block - 1) // block
    pad = blocks * block - n
    if pad:
        x = np.pad(x, ((0, pad), (0, 0)), mode="constant")
    r = np.sqrt(np.mean(np.square(x.reshape(blocks, block, x.shape[1])), axis=1))
    return r


def onset_sample(x: np.ndarray, rate: int) -> int:
    """First sample of sustained activity (used for coarse alignment)."""
    if x.size == 0:
        return 0
    mono = np.max(np.abs(x), axis=1)
    peak = float(np.max(mono)) if mono.size else 0.0
    if peak <= 1e-12:
        return 0
    threshold = max(1e-6, peak * 0.01)
    idx = np.flatnonzero(mono > threshold)
    if idx.size == 0:
        return 0
    # Require a few consecutive active samples so a single click does not win.
    for i in idx:
        end = min(len(mono), i + max(1, rate // 200))
        if np.count_nonzero(mono[i:end] > threshold) >= min(3, end - i):
            return int(i)
    return int(idx[0])


def active_end_sample(x: np.ndarray, rate: int, threshold_dbfs: float = -60.0) -> int:
    """Last sample belonging to a non-silent 10 ms block (trims trailing zeros)."""
    if x.size == 0:
        return 0
    block = max(1, int(0.010 * rate))
    nblocks = (x.shape[0] + block - 1) // block
    pad = nblocks * block - x.shape[0]
    if pad:
        x = np.pad(x, ((0, pad), (0, 0)), mode="constant")
    r = block_rms(x, block)
    active = np.flatnonzero(np.max(r, axis=1) > 10 ** (threshold_dbfs / 20.0))
    if active.size == 0:
        return 0
    return min(x.shape[0], (int(active[-1]) + 1) * block)


def _corr_lag(ref: np.ndarray, out: np.ndarray, coarse: int, rate: int,
              start_s: float = 0.5, win_s: float = 1.0,
              margin_s: float = 0.05) -> tuple[float, float]:
    """Refine a coarse lag by normalized FFT cross-correlation."""
    ch = min(ref.shape[1], out.shape[1])
    win = max(64, int(win_s * rate))
    margin = max(16, int(margin_s * rate))
    start = int(start_s * rate)
    if start + win > ref.shape[0]:
        start = max(0, ref.shape[0] - win)
    if start < 0 or win <= 0:
        return coarse, 0.0

    lo = coarse + start - margin
    seg_len = win + 2 * margin
    if lo < 0 or lo + seg_len > out.shape[0]:
        # Fall back to a smaller search range near the available data.
        lo = max(0, min(lo, out.shape[0] - seg_len))
    if lo < 0 or lo + seg_len > out.shape[0] or start + win > ref.shape[0]:
        return coarse, 0.0

    total = np.zeros(2 * margin + 1, dtype=np.float64)
    for c in range(ch):
        r = ref[start:start + win, c]
        seg = out[lo:lo + seg_len, c]
        denom = math.sqrt(float(np.sum(r * r)) * float(np.sum(seg * seg))) + 1e-18
        corr = signal.fftconvolve(seg, r[::-1], mode="valid") / denom
        total += corr
    total /= max(1, ch)
    # A single tone correlates again every period.  Pick the strongest
    # positive peak: near-equal periodic aliases are a fraction of a percent
    # lower, but choosing the one closest to the coarse onset lag can follow a
    # polarity-flipped or wrong alias after a gap has shifted the true lag.
    a = total
    peak = float(np.max(a))
    if peak <= 0.0:
        return coarse, 0.0
    p = int(np.argmax(a))
    quality = float(a[p])
    # Parabolic sub-sample refinement.  Integer lag quantisation is fatal to
    # the drift estimate: 200 ppm moves the lag only ~0.1 sample per 0.5 s.
    delta = 0.0
    if 0 < p < len(a) - 1:
        y0, y1, y2 = float(a[p - 1]), float(a[p]), float(a[p + 1])
        den = y0 - 2.0 * y1 + y2
        if den < -1e-12:
            delta = float(np.clip(0.5 * (y0 - y2) / den, -0.5, 0.5))
    lag = lo + p - start + delta
    return lag, quality


def best_tail_match(ref: np.ndarray, out: np.ndarray, rate: int,
                    window_s: float = 0.5) -> float:
    """Best normalized correlation of a late output window anywhere in ref.

    This is deliberately position-independent: after an outage or restart the
    stream can resume at a different reference position.  It answers "is the
    audio after the event still an intact copy of the probe?" without relying
    on a fragile global timeline.
    """
    end = active_end_sample(out, rate)
    if end <= 0:
        return 0.0
    win = max(1024, int(window_s * rate))
    start = max(0, end - win - int(0.2 * rate))
    if start + win > out.shape[0]:
        start = max(0, out.shape[0] - win)
    oseg = out[start:start + win]
    if oseg.shape[0] < 256:
        return 0.0
    if ref.shape[0] < oseg.shape[0]:
        return 0.0
    total = np.zeros(ref.shape[0] - oseg.shape[0] + 1, dtype=np.float64)
    ch = min(ref.shape[1], oseg.shape[1])
    ones = np.ones(oseg.shape[0], dtype=np.float64)
    for c in range(ch):
        r = ref[:, c]
        o = oseg[:, c]
        corr = signal.fftconvolve(r, o[::-1], mode="valid")
        # Normalise by the energy of each *candidate window*, not the whole
        # (potentially 20 s long) reference, otherwise the score is limited
        # by the window/reference length ratio.
        local_energy = signal.fftconvolve(r * r, ones, mode="valid")
        denom = np.sqrt(np.maximum(local_energy, 0.0)) * (np.linalg.norm(o) + 1e-18)
        total += corr / (denom + 1e-18)
    total /= max(1, ch)
    return float(np.max(np.abs(total)))


def find_global_lag(ref: np.ndarray, out: np.ndarray, rate: int) -> tuple[int, float]:
    coarse = onset_sample(out, rate) - onset_sample(ref, rate)
    lag, quality = _corr_lag(ref, out, coarse, rate, start_s=0.5, win_s=1.0,
                             margin_s=max(0.05, 0.02 + 0.01 * abs(coarse) / rate))
    return int(round(lag)), quality


def lag_track(ref: np.ndarray, out: np.ndarray, coarse: int, rate: int,
              win_s: float = 0.25, step_s: float = 0.25,
              margin_s: float = 0.05) -> list[dict]:
    """Short-window lag estimates, enough to follow a dropout-induced shift."""
    duration = min(ref.shape[0], out.shape[0]) / rate
    points: list[dict] = []
    start = 0.25
    while start + win_s < duration:
        lag, quality = _corr_lag(ref, out, coarse, rate, start_s=start,
                                 win_s=win_s, margin_s=margin_s)
        if quality > 0.35:
            points.append({"t_s": start + win_s / 2.0, "lag": lag,
                           "quality": quality})
        start += step_s
    return points


def frac_shift(y: np.ndarray, start: float, n: int) -> np.ndarray:
    """Vectorised Catmull-Rom interpolation at fractional positions."""
    x = start + np.arange(n, dtype=np.float64)
    k = np.floor(x).astype(np.int64)
    f = x - k
    k0 = np.clip(k - 1, 0, len(y) - 1)
    k1 = np.clip(k, 0, len(y) - 1)
    k2 = np.clip(k + 1, 0, len(y) - 1)
    k3 = np.clip(k + 2, 0, len(y) - 1)
    p0, p1, p2, p3 = y[k0], y[k1], y[k2], y[k3]
    return 0.5 * ((2.0 * p1) + (-p0 + p2) * f
                  + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * f * f
                  + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * f * f * f)


def sinc_interp(y: np.ndarray, positions: np.ndarray, taps: int = 16) -> np.ndarray:
    """High-quality band-limited fractional interpolation of y at positions.

    The product's SRC can legitimately be >80 dB clean; the oracle must not
    cap the measured SNR with a low-order interpolator.  Positions are
    evaluated with a 16-tap Blackman-Harris windowed sinc in chunks.
    """
    y = np.asarray(y, dtype=np.float64)
    pos = np.asarray(positions, dtype=np.float64)
    n = pos.shape[0]
    if n == 0:
        return np.zeros((0, y.shape[1]), dtype=np.float64)
    ch = y.shape[1]
    out = np.empty((n, ch), dtype=np.float64)
    left = taps // 2 - 1
    half = float(taps // 2)
    chunk = 65536
    n_y = y.shape[0]
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        p = pos[start:end]
        k = np.floor(p).astype(np.int64)
        frac = p - k
        acc = np.zeros((end - start, ch), dtype=np.float64)
        wsum = np.zeros(end - start, dtype=np.float64)
        for tap in range(taps):
            j = tap - left
            d = frac - float(j)
            with np.errstate(divide="ignore", invalid="ignore"):
                sinc = np.where(np.abs(d) < 1e-9, 1.0, np.sin(np.pi * d) / (np.pi * d))
            z = d / half
            win = (0.35875 + 0.48829 * np.cos(np.pi * z)
                   + 0.14128 * np.cos(2.0 * np.pi * z)
                   + 0.01168 * np.cos(3.0 * np.pi * z))
            w = np.where(np.abs(d) < half, sinc * win, 0.0)
            idx = np.clip(k + j, 0, n_y - 1)
            acc += w[:, None] * y[idx]
            wsum += w
        safe = np.where(np.abs(wsum) > 1e-12, wsum, 1.0)
        out[start:end] = acc / safe[:, None]
    return out


def fit_lag_model(lag_points: list[dict], rate: int) -> tuple[float, float]:
    """Robust linear fit lag(ref_samples) = a + b * ref_samples.

    Returns (a, b) where b is the lag slope per reference sample
    (approximately ratio - 1).  A tiny slope is snapped to zero so an
    un-drifted stream is compared without spurious time warping.
    """
    if not lag_points:
        return 0.0, 0.0
    t = np.array([float(p["t_s"]) * rate for p in lag_points], dtype=np.float64)
    l = np.array([float(p["lag"]) for p in lag_points], dtype=np.float64)
    if t.size < 2:
        return float(np.median(l)), 0.0
    order = np.argsort(t)
    t = t[order]
    l = l[order]
    # Pairwise slopes (Theil-Sen) are robust to periodic-tone correlation
    # alias outliers in a few tracking windows.
    dt = t[None, :] - t[:, None]
    dl = l[None, :] - l[:, None]
    mask = dt > max(8.0, 0.0005 * rate)
    slopes = dl[mask] / dt[mask]
    if slopes.size:
        b = float(np.median(slopes))
    else:
        b = 0.0
    if not math.isfinite(b):
        b = 0.0
    b = float(np.clip(b, -0.005, 0.005))
    a = float(np.median(l - b * t))
    resid = l - (a + b * t)
    med = float(np.median(resid))
    mad = float(np.median(np.abs(resid - med))) + 1e-9
    keep = np.abs(resid - med) <= max(0.5, 4.0 * mad + 0.01)
    if int(np.count_nonzero(keep)) >= 2:
        tk = t[keep]
        lk = l[keep]
        tm = float(np.mean(tk))
        lm = float(np.mean(lk))
        den = float(np.sum((tk - tm) ** 2))
        if den > 1e-9:
            b = float(np.sum((tk - tm) * (lk - lm)) / den)
            b = float(np.clip(b, -0.005, 0.005))
        a = float(np.mean(lk - b * tk))
    if abs(b) < 25e-6:
        b = 0.0
        a = float(np.median(l))
    return a, b


def telemetry_time_warp(path: str | Path | None, out_frames: int) -> Optional[np.ndarray]:
    """Reconstruct the per-output-frame input position from drift telemetry.

    The receiver telemetry logs each audio callback's frame index and the
    SRC ratio.  Integrating step = 1/ratio across output frames gives the
    exact resampling timeline of a legitimate drift-compensated stream,
    allowing the oracle to undo the intended time warp before measuring
    waveform fidelity.  Returns None when telemetry is absent or not a
    drift-comp stream.
    """
    rows = read_jsonl(path)
    if len(rows) < 3:
        return None
    if not any(bool(r.get("drift")) for r in rows[:20]):
        return None
    for key in ("frame", "nframes", "ratio", "started"):
        if key not in rows[0]:
            return None
    started_rows = [i for i, r in enumerate(rows) if int(r.get("started", 0) or 0) == 1]
    if not started_rows:
        return None
    # Telemetry is logged before the callback updates `started`/ratio for the
    # current block, so the first processed block is the row just before the
    # first row that reports started=1, and its ratio is logged on the next
    # row.
    first = started_rows[0]
    i0 = first - 1 if first > 0 else first
    pos = np.full(out_frames, np.nan, dtype=np.float64)
    p = 0.0
    for idx in range(i0, len(rows)):
        row = rows[idx]
        try:
            start = int(row["frame"])
            nf = int(row["nframes"])
        except (KeyError, TypeError, ValueError):
            return None
        if nf <= 0:
            continue
        ratio = 1.0
        if idx + 1 < len(rows):
            try:
                ratio = float(rows[idx + 1].get("ratio", 1.0))
            except (TypeError, ValueError):
                ratio = 1.0
        else:
            try:
                ratio = float(row.get("ratio", 1.0))
            except (TypeError, ValueError):
                ratio = 1.0
        if not math.isfinite(ratio) or ratio <= 0.0:
            ratio = 1.0
        step = 1.0 / ratio
        # Surplus dropped by the callback that starts playback, for example
        # because two packets arrived at once: nothing was playing yet.  A skip
        # later on is audible and has to show up as an error.
        if idx == i0 and idx + 1 < len(rows):
            p += max(0, int(rows[idx + 1].get("skipped", 0) or 0)
                     - int(row.get("skipped", 0) or 0))
        m = min(nf, max(0, out_frames - start))
        if start >= 0 and m > 0:
            pos[start:start + m] = p + np.arange(m, dtype=np.float64) * step
        p += nf * step
    return pos


def lag_track_positions(lag_points: list[dict], n: int, rate: int) -> np.ndarray:
    """Map trimmed output sample indices to trimmed reference indices using
    the measured lag track.  Handles integer latency steps (underruns,
    conceals) with a piecewise-constant model and falls back to piecewise
    linear interpolation for smooth sub-sample motion."""
    if not lag_points:
        return np.arange(n, dtype=np.float64)
    t = np.array([float(p["t_s"]) * rate for p in lag_points], dtype=np.float64)
    l = np.array([float(p["lag"]) for p in lag_points], dtype=np.float64)
    order = np.argsort(t)
    t = t[order]
    l = l[order]
    if t.size < 2:
        return np.arange(n, dtype=np.float64) - float(l[0])

    # Filter non-monotonic output-index knots (periodic-tone alias outliers).
    k_knots = t + l
    keep = [0]
    for i in range(1, len(k_knots)):
        if k_knots[i] > k_knots[keep[-1]] + 1e-6:
            keep.append(i)
    t = t[keep]
    l = l[keep]
    k_knots = k_knots[keep]
    if len(k_knots) == 1:
        return np.arange(n, dtype=np.float64) - float(l[0])

    kpos = np.arange(n, dtype=np.float64)
    snapped = np.round(l)
    if float(np.mean(np.abs(l - snapped) < 0.25)) > 0.70:
        # Compress into runs of equal integer lag and merge short noisy runs
        # (e.g. low-frequency sweep tracking wobble) into the nearest stable
        # run.  Real latency steps (underruns) persist for many track points.
        runs: list[list[float]] = []
        rs = 0
        for i in range(1, len(snapped) + 1):
            if i == len(snapped) or snapped[i] != snapped[rs]:
                runs.append([float(snapped[rs]), rs, i])
                rs = i
        long_runs = [r for r in runs if (r[2] - r[1]) >= 3]
        if long_runs:
            cleaned = snapped.copy()
            for val, a, b in runs:
                if (b - a) >= 3:
                    continue
                best = min(long_runs,
                           key=lambda r: max(r[1] - b, a - r[2], 0))
                cleaned[a:b] = best[0]
            first_long_start = min(r[1] for r in long_runs)
            if first_long_start > 0:
                cleaned[:first_long_start] = cleaned[first_long_start]
            snapped = cleaned
        # Stable segments.
        seg_vals: list[float] = []
        seg_a: list[int] = []
        seg_b: list[int] = []
        rs = 0
        for i in range(1, len(snapped) + 1):
            if i == len(snapped) or snapped[i] != snapped[rs]:
                seg_vals.append(float(snapped[rs]))
                seg_a.append(rs)
                seg_b.append(i)
                rs = i
        if len(seg_vals) == 1:
            return kpos - seg_vals[0]
        boundaries = []
        for i in range(len(seg_vals) - 1):
            k_prev = float(t[seg_b[i] - 1]) + seg_vals[i]
            k_next = float(t[seg_a[i + 1]]) + seg_vals[i + 1]
            boundaries.append(0.5 * (k_prev + k_next))
        idx = np.searchsorted(np.array(boundaries), kpos, side="right")
        idx = np.clip(idx, 0, len(seg_vals) - 1)
        return kpos - np.array(seg_vals)[idx]

    pos = np.interp(kpos, k_knots, t)
    left_slope = (t[1] - t[0]) / (k_knots[1] - k_knots[0])
    right_slope = (t[-1] - t[-2]) / (k_knots[-1] - k_knots[-2])
    lo = kpos < k_knots[0]
    hi = kpos > k_knots[-1]
    if np.any(lo):
        pos[lo] = t[0] + (kpos[lo] - k_knots[0]) * left_slope
    if np.any(hi):
        pos[hi] = t[-1] + (kpos[hi] - k_knots[-1]) * right_slope
    return pos


def segmental_snr_direct(ref: np.ndarray, out: np.ndarray, rate: int,
                         block_s: float = 0.020, skip_s: float = 0.10) -> tuple[float, float, int, int, int, float]:
    """Segmental SNR after the reference has already been time-warped onto
    the output timeline.  Blocks that are missing or uncorrelated stay in the
    denominator as a floor value; aligned fraction is gated by callers."""
    block = max(8, int(block_s * rate))
    skip = int(skip_s * rate)
    n = min(ref.shape[0], out.shape[0])
    if n <= skip * 2 + block:
        return -20.0, -20.0, 0, 0, 0, 0.0
    ch = min(ref.shape[1], out.shape[1])
    snrs: list[float] = []
    unaligned = 0
    start = skip
    while start + block <= n - skip:
        r = ref[start:start + block, :ch]
        o = out[start:start + block, :ch]
        rm = np.mean(r, axis=1)
        om = np.mean(o, axis=1)
        rp = float(np.mean(rm * rm))
        ep = float(np.mean((om - rm) ** 2))
        denom = math.sqrt(float(np.sum(rm * rm)) * float(np.sum(om * om))) + 1e-18
        corr = float(np.dot(rm, om)) / denom
        if corr < 0.5:
            unaligned += 1
            snrs.append(-20.0)
            start += block
            continue
        if rp > 1e-10:
            snrs.append(float(np.clip(10.0 * math.log10(max(rp, 1e-20) / max(ep, 1e-20)),
                                      -20.0, 100.0)))
        else:
            snrs.append(-20.0)
        start += block
    if not snrs:
        return -20.0, -20.0, 0, 0, 0, 0.0
    snrs_a = np.array(snrs)
    total = int(len(snrs_a))
    aligned = total - unaligned
    return (float(np.median(snrs_a)), float(np.percentile(snrs_a, 10)),
            int(np.count_nonzero(snrs_a < 15.0)), unaligned, total,
            float(aligned) / float(total) if total else 0.0)


def segmental_snr_aligned(ref: np.ndarray, out: np.ndarray, rate: int,
                          lag_points: list[dict], block_s: float = 0.020,
                          skip_s: float = 0.10) -> tuple[float, float, int, int, int, float]:
    """Segmental SNR over every block in the aligned timeline.

    Blocks that cannot be aligned or correlate poorly are *included* with a
    floor value instead of being dropped.  A median of surviving blocks makes
    a stream with half its audio missing look perfect; the aligned fraction is
    the number that describes coverage, and the caller must gate it.
    """
    block = max(8, int(block_s * rate))
    skip = int(skip_s * rate)
    n = min(ref.shape[0], out.shape[0])
    if n <= skip * 2 + block or not lag_points:
        return -20.0, -20.0, 0, 0, 0, 0.0
    ch = min(ref.shape[1], out.shape[1])
    ts = np.array([p["t_s"] for p in lag_points], dtype=np.float64)
    ls = np.array([p["lag"] for p in lag_points], dtype=np.float64)
    snrs: list[float] = []
    unaligned = 0
    start = skip
    while start + block <= n - skip:
        t = (start + block / 2.0) / rate
        lag = int(round(float(np.interp(t, ts, ls))))
        ostart = start + lag
        if ostart < 0 or ostart + block > out.shape[0]:
            unaligned += 1
            snrs.append(-20.0)
            start += block
            continue
        r = ref[start:start + block, :ch]
        o = out[ostart:ostart + block, :ch]
        # The drift SRC introduces a fractional sample delay.  A pure integer
        # lag leaves a phase error that looks like ~25 dB "distortion" even
        # though the audio is clean.  Parabolic interpolation of the ±1-sample
        # correlation peak gives the sub-sample residual; compare against the
        # reference shifted by the opposite amount.
        delta = 0.0
        cs = []
        for d in (-1, 0, 1):
            oo = out[ostart + d:ostart + d + block, :ch]
            if oo.shape != r.shape:
                continue
            csum = 0.0
            for c in range(ch):
                den = math.sqrt(float(np.sum(r[:, c] ** 2)) * float(np.sum(oo[:, c] ** 2))) + 1e-18
                csum += float(np.dot(r[:, c], oo[:, c])) / den
            cs.append(csum / max(1, ch))
        if len(cs) == 3:
            cm, c0, cp = cs
            den = cm - 2.0 * c0 + cp
            if abs(den) > 1e-12:
                delta = float(np.clip(0.5 * (cm - cp) / den, -0.9, 0.9))
        if abs(delta) > 0.05:
            rs = np.column_stack([frac_shift(ref[:, c], start - delta, block)
                                  for c in range(ch)])
        else:
            rs = r
        rm = np.mean(rs, axis=1)
        om = np.mean(o, axis=1)
        rp = float(np.mean(rm * rm))
        ep = float(np.mean((om - rm) ** 2))
        # Very low correlation means this block was lost or replaced, not
        # merely distorted.  Keep it in the denominator as a floor SNR.
        denom = math.sqrt(float(np.sum(rm * rm)) * float(np.sum(om * om))) + 1e-18
        corr = float(np.dot(rm, om)) / denom
        if corr < 0.5:
            unaligned += 1
            snrs.append(-20.0)
            start += block
            continue
        if rp > 1e-10:
            snrs.append(float(np.clip(10.0 * math.log10(max(rp, 1e-20) / max(ep, 1e-20)),
                                      -20.0, 100.0)))
        else:
            snrs.append(-20.0)
        start += block
    if not snrs:
        return -20.0, -20.0, 0, 0, 0, 0.0
    snrs_a = np.array(snrs)
    total = int(len(snrs_a))
    aligned = total - unaligned
    return (float(np.median(snrs_a)), float(np.percentile(snrs_a, 10)),
            int(np.count_nonzero(snrs_a < 15.0)), unaligned, total,
            float(aligned) / float(total) if total else 0.0)


def segmental_snr(ref: np.ndarray, out: np.ndarray, rate: int,
                  block_s: float = 0.020, skip_s: float = 0.10) -> tuple[float, float, int]:
    block = max(8, int(block_s * rate))
    skip = int(skip_s * rate)
    n = min(ref.shape[0], out.shape[0])
    if n <= skip * 2 + block:
        return -20.0, -20.0, 0
    r = ref[skip:n - skip]
    o = out[skip:n - skip]
    ch = min(r.shape[1], o.shape[1])
    # Mono-sum for a single segmental SNR series.
    rm = np.mean(r[:, :ch], axis=1)
    om = np.mean(o[:, :ch], axis=1)
    br = block_rms(rm[:, None], block)[:, 0]
    bo = block_rms(om[:, None], block)[:, 0]
    err = block_rms((om - rm)[:, None], block)[:, 0]
    valid = br > 1e-5
    if not np.any(valid):
        return -20.0, -20.0, 0
    snr = 10.0 * np.log10(np.maximum(br[valid] ** 2, 1e-20) / np.maximum(err[valid] ** 2, 1e-20))
    snr = np.clip(snr, -20.0, 100.0)
    bad = int(np.count_nonzero(snr < 15.0))
    return float(np.median(snr)), float(np.percentile(snr, 10)), bad


def detect_dropouts(ref: np.ndarray, out: np.ndarray, rate: int,
                    block_s: float = 0.001, edge_s: float = 0.020) -> dict:
    """Find intervals where the reference is active but output is silent.

    Uses 1 ms blocks so a single 128-frame underrun is visible.  The first and
    last 20 ms are ignored because the test harness starts/stops the fake
    device there; interior gaps are product behaviour.
    """
    block = max(1, int(block_s * rate))
    ch = min(ref.shape[1], out.shape[1])
    n_blocks = min((ref.shape[0] + block - 1) // block,
                   (out.shape[0] + block - 1) // block)
    mask = np.zeros(n_blocks, dtype=bool)
    for c in range(ch):
        br = block_rms(ref[:, c:c + 1], block)[:n_blocks, 0]
        bo = block_rms(out[:, c:c + 1], block)[:n_blocks, 0]
        active = br > 10 ** (-45.0 / 20.0)
        silent = bo < np.maximum(10 ** (-70.0 / 20.0), br * 10 ** (-40.0 / 20.0))
        mask |= active & silent
    n = len(mask)
    edge_blocks = max(1, int(edge_s * rate / block))
    if n > 2 * edge_blocks + 1:
        mask[:edge_blocks] = False
        mask[n - edge_blocks:] = False

    events: list[dict] = []
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j < n and mask[j]:
            j += 1
        events.append({
            "start_ms": i * block / rate * 1000.0,
            "duration_ms": (j - i) * block / rate * 1000.0,
        })
        i = j

    total = float(sum(e["duration_ms"] for e in events))
    max_d = max((e["duration_ms"] for e in events), default=0.0)
    return {
        "dropout_events": events[:200],
        "dropout_count": len(events),
        "dropout_total_ms": total,
        "dropout_max_ms": max_d,
    }


def detect_zero_runs(out: np.ndarray, ref: np.ndarray, rate: int,
                     edge_s: float = 0.020) -> dict:
    """Runs of exact digital zeros longer than 0.5 ms while reference is active.

    Exact-zero output is the signature of an underrun-filled ring buffer.  The
    first/last 20 ms are ignored so startup and the final drain do not fail a
    clean run, but an interior short gap is still reported.
    """
    block = max(1, int(0.001 * rate))
    ch = min(out.shape[1], ref.shape[1])
    n_blocks = min((ref.shape[0] + block - 1) // block,
                   (out.shape[0] + block - 1) // block)
    mask = np.zeros(n_blocks, dtype=bool)
    for c in range(ch):
        rm = np.abs(ref[:, c])
        om = np.abs(out[:, c])
        active = block_rms(rm[:, None], block)[:n_blocks, 0] > 10 ** (-50.0 / 20.0)
        zero = block_rms(om[:, None], block)[:n_blocks, 0] == 0.0
        mask |= active & zero
    n = len(mask)
    edge_blocks = max(1, int(edge_s * rate / block))
    if n > 2 * edge_blocks + 1:
        mask[:edge_blocks] = False
        mask[n - edge_blocks:] = False
    events: list[dict] = []
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j < n and mask[j]:
            j += 1
        if j - i >= 1:
            events.append({
                "start_ms": i * block / rate * 1000.0,
                "duration_ms": (j - i) * block / rate * 1000.0,
            })
        i = j
    return {
        "digital_silence_events": len(events),
        "digital_silence_total_ms": float(sum(e["duration_ms"] for e in events)),
        "digital_silence_runs": events[:200],
    }


def _cluster_peak_count(peaks: np.ndarray, rate: int) -> int:
    if peaks.size == 0:
        return 0
    gap = max(1, int(0.005 * rate))
    count = 0
    last = None
    for p in np.sort(peaks):
        if last is None or p - last > gap:
            count += 1
        last = p
    return count


def detect_clicks(error: np.ndarray, rate: int,
                  silence: np.ndarray | None = None) -> dict:
    """Broadband impulses in the error signal after alignment.

    All impulses are counted in ``click_count``.  Impulses within 20 ms of an
    exact-zero run are additionally reported as ``gap_edge_click_count`` and
    as ``click_count_excluding_gaps`` so a PLC scenario can be judged without
    penalising the fade edges that are itself the concealment mechanism.
    """
    if error.size == 0:
        return {"click_count": 0, "click_count_excluding_gaps": 0,
                "gap_edge_click_count": 0, "click_max_dbfs": -200.0}
    nyq = rate / 2.0
    cutoff = min(6000.0, nyq * 0.8)
    if cutoff <= 0 or cutoff >= nyq:
        return {"click_count": 0, "click_count_excluding_gaps": 0,
                "gap_edge_click_count": 0, "click_max_dbfs": -200.0}
    try:
        sos = signal.butter(6, cutoff / nyq, btype="highpass", output="sos")
        hp = signal.sosfiltfilt(sos, error, axis=0)
    except Exception:
        hp = error
    # Ignore the high-pass filter's startup/flush transients; a real click in
    # the first or last few milliseconds of the analyzed window is not useful
    # for stream-quality grading.
    edge = max(1, int(0.010 * rate))
    slice_start = 0
    slice_end = error.shape[0]
    if hp.shape[0] > 2 * edge + 1:
        hp = hp[edge:-edge]
        slice_start = edge
        slice_end = error.shape[0] - edge

    exclude = None
    if silence is not None and silence.shape[0] == error.shape[0]:
        guard = max(1, int(0.020 * rate))
        expanded = np.convolve(silence.astype(np.int32),
                               np.ones(2 * guard + 1, dtype=np.int32),
                               mode="same") > 0
        exclude = expanded[slice_start:slice_end]

    peak = 0.0
    dist = max(1, int(0.002 * rate))
    normal_peaks: list[np.ndarray] = []
    gap_peaks: list[np.ndarray] = []
    for c in range(hp.shape[1]):
        a = np.abs(hp[:, c])
        med = float(np.median(a))
        mad = float(np.median(np.abs(a - med))) + 1e-12
        floor = 10 ** (-80.0 / 20.0)
        threshold = max(floor, med + 10.0 * mad)
        peaks, props = signal.find_peaks(a, height=threshold, distance=dist)
        if len(peaks):
            peak = max(peak, float(np.max(props["peak_heights"])))
        if exclude is not None and peaks.size:
            gap = peaks[exclude[peaks]]
            normal = peaks[~exclude[peaks]]
        else:
            gap = np.array([], dtype=int)
            normal = peaks
        if normal.size:
            normal_peaks.append(normal)
        if gap.size:
            gap_peaks.append(gap)

    normal_count = _cluster_peak_count(
        np.concatenate(normal_peaks) if normal_peaks else np.array([], dtype=int), rate)
    gap_count = _cluster_peak_count(
        np.concatenate(gap_peaks) if gap_peaks else np.array([], dtype=int), rate)
    return {
        "click_count": normal_count + gap_count,
        "click_count_excluding_gaps": normal_count,
        "gap_edge_click_count": gap_count,
        "click_max_dbfs": db(peak),
    }


def estimate_thd(x: np.ndarray, freq: float, rate: int, harmonics: int = 8) -> tuple[float, float]:
    """Least-squares THD / THD+N for a known sine frequency."""
    n_win = 4096
    hop = 2048
    thd_vals: list[float] = []
    thdn_vals: list[float] = []
    if x.shape[0] < n_win:
        return float("nan"), float("nan")
    t = np.arange(n_win, dtype=np.float64) / rate
    cols = [np.ones(n_win)]
    for k in range(1, harmonics + 1):
        w = 2.0 * np.pi * freq * k * t
        cols.append(np.sin(w))
        cols.append(np.cos(w))
    A = np.column_stack(cols)
    for start in range(0, x.shape[0] - n_win + 1, hop):
        seg = x[start:start + n_win]
        if rms(seg) < 10 ** (-50.0 / 20.0):
            continue
        coef, *_ = np.linalg.lstsq(A, seg, rcond=None)
        fund = float(coef[1] ** 2 + coef[2] ** 2)
        if fund <= 1e-12:
            continue
        harm = 0.0
        for k in range(2, harmonics + 1):
            idx = 1 + 2 * (k - 1)
            harm += float(coef[idx] ** 2 + coef[idx + 1] ** 2)
        resid = seg - A @ coef
        noise = float(np.mean(resid ** 2))
        fund_ms = fund / 2.0
        harm_ms = harm / 2.0
        thd_vals.append(100.0 * math.sqrt(max(0.0, harm_ms) / fund_ms))
        thdn_vals.append(100.0 * math.sqrt(max(0.0, harm_ms + noise) / fund_ms))
    if not thd_vals:
        return float("nan"), float("nan")
    return float(np.median(thd_vals)), float(np.median(thdn_vals))


def channel_swap_score(ref: np.ndarray, out: np.ndarray) -> Optional[bool]:
    if ref.shape[1] < 2 or out.shape[1] < 2:
        return None
    n = min(ref.shape[0], out.shape[0])
    if n < 100:
        return None
    same = 0.0
    cross = 0.0
    for c in range(min(ref.shape[1], out.shape[1])):
        a = ref[:n, c]
        same += abs(float(np.dot(a, out[:n, c]))) / (np.linalg.norm(a) * np.linalg.norm(out[:n, c]) + 1e-12)
        other = (c + 1) % ref.shape[1]
        cross += abs(float(np.dot(a, out[:n, other]))) / (np.linalg.norm(a) * np.linalg.norm(out[:n, other]) + 1e-12)
    return cross > same * 1.25


def estimate_drift(ref: np.ndarray, out: np.ndarray, coarse: int, rate: int) -> tuple[Optional[float], list[dict]]:
    """Estimate lag slope in ppm using sub-sample windowed correlation."""
    win_s = 1.0
    step_s = 0.5
    points: list[dict] = []
    start = 0.5
    duration = min(ref.shape[0], out.shape[0]) / rate
    while start + win_s < duration:
        lag, quality = _corr_lag(ref, out, coarse, rate, start_s=start,
                                 win_s=win_s, margin_s=0.02)
        if quality > 0.35:
            points.append({"t_s": start + win_s / 2.0, "lag": float(lag),
                           "quality": quality})
        start += step_s
    if len(points) < 3:
        return None, points[:100]
    t = np.array([p["t_s"] for p in points], dtype=np.float64)
    lag = np.array([p["lag"] for p in points], dtype=np.float64)
    # Robust-ish: use median slope of adjacent pairs as well as polyfit.
    slopes = np.diff(lag) / np.diff(t)
    slope = float(np.median(slopes)) if slopes.size else 0.0
    ppm = slope * 1e6
    # A real audio clock is within a few hundred ppm.  Larger values here are
    # almost always period-ambiguity in a single tone / dropout jump, not drift.
    if abs(ppm) > 100000.0:
        ppm = None
    return ppm, points[:100]


# ---------------------------------------------------------------------------
# Main analysis
# ---------------------------------------------------------------------------

def analyze(reference: str | Path, output: str | Path, tones: list[float] | None = None,
            stats_path: str | Path | None = None, proxy_path: str | Path | None = None,
            plot: str | Path | None = None,
            reference_offset_s: float = 0.0,
            latency_offset_s: float = 0.0,
            telemetry_path: str | Path | None = None,
            sender_meta_path: str | Path | None = None,
            audio_meta_path: str | Path | None = None,
            diagnostics_plot: str | Path | None = None,
            marker_events_path: str | Path | None = None) -> dict[str, Any]:
    rate_ref, ref = load_wav(reference)
    rate_out, out = load_wav(output)
    if rate_ref != rate_out:
        raise ValueError(f"sample rate mismatch: reference {rate_ref}, output {rate_out}")

    if reference_offset_s > 0:
        shift = int(round(reference_offset_s * rate_ref))
        if shift >= ref.shape[0]:
            shift = max(0, ref.shape[0] - 1)
        ref = ref[shift:]

    result: dict[str, Any] = {
        "reference": str(reference),
        "output": str(output),
        "reference_offset_s": float(reference_offset_s),
        "sample_rate": rate_ref,
        "reference_frames": int(ref.shape[0]),
        "output_frames": int(out.shape[0]),
        "reference_channels": int(ref.shape[1]),
        "output_channels": int(out.shape[1]),
    }

    ch = min(ref.shape[1], out.shape[1])
    ref = ref[:, :ch]
    out = out[:, :ch]
    if out.shape[0] == 0 or np.max(np.abs(out)) == 0.0:
        result.update({
            "ok": False,
            "grade": "F",
            "error": "output contains no audio",
            "snr_db": -200.0,
            "median_seg_snr_db": -20.0,
            "dropout_total_ms": float(out.shape[0] / rate_ref * 1000.0),
            "click_count": 0,
            "click_count_excluding_gaps": 0,
            "gap_edge_click_count": 0,
            "digital_silence_total_ms": float(out.shape[0] / rate_ref * 1000.0),
            "output_duration_s": float(out.shape[0] / rate_ref),
            "output_active_end_s": 0.0,
            "active_ratio_raw": 0.0,
            "aligned_segment_fraction": 0.0,
            "total_segment_count": 0,
            "alignment_latency_ms": None,
            "receiver_stats": read_json(stats_path),
            "netem_stats": read_json(proxy_path),
        })
        return result

    # The test backend keeps calling the audio callback after the sender
    # stops.  Record how far real audio actually reaches before trimming the
    # final drain.  The evaluator uses this to catch a stream that dies early;
    # trimming is only for waveform comparison.
    active_end = active_end_sample(out, rate_ref)
    result["output_duration_s"] = float(out.shape[0] / rate_ref)
    result["output_active_end_s"] = float(active_end / rate_ref)
    result["trailing_silence_s"] = float(max(0, out.shape[0] - active_end) / rate_ref)
    raw_block = max(1, int(0.010 * rate_ref))
    raw_blocks = block_rms(np.mean(out, axis=1)[:, None], raw_block)[:, 0]
    result["active_ratio_raw"] = (float(np.mean(raw_blocks > 10 ** (-60.0 / 20.0)))
                                  if raw_blocks.size else 0.0)
    if 0 < active_end < out.shape[0]:
        result["trailing_silence_trimmed_frames"] = int(result["output_frames"] - active_end)
        out = out[:active_end]
    tele_pos_full = None
    if reference_offset_s <= 0.0 and telemetry_path is not None:
        tele_pos_full = telemetry_time_warp(telemetry_path, out.shape[0])
    lag, corr_quality = find_global_lag(ref, out, rate_ref)
    if tele_pos_full is not None:
        finite = np.flatnonzero(np.isfinite(tele_pos_full))
        if finite.size:
            # For drift-comp streams the telemetry timeline tells us exactly
            # where the first processed sample played.
            # Periodic probe tones can make correlation pick a period-aliased
            # lag far from the true stream onset.
            onset_frame = int(finite[0])
            if 0 <= onset_frame < out.shape[0]:
                lag = onset_frame
                corr_quality = 1.0
    result["correlation_quality"] = corr_quality
    track = lag_track(ref, out, lag, rate_ref)
    result["lag_track"] = track[:200]

    # Trim to the aligned overlap.
    if lag >= 0:
        n = min(ref.shape[0], out.shape[0] - lag)
        r = ref[:n]
        o = out[lag:lag + n]
    else:
        n = min(ref.shape[0] + lag, out.shape[0])
        r = ref[-lag:-lag + n]
        o = out[:n]
    if n <= 0:
        result.update({"ok": False, "grade": "F", "error": "no overlap after alignment"})
        return result

    track_local = [{"t_s": p["t_s"], "lag": p["lag"] - lag, "quality": p["quality"]}
                   for p in track]
    # Account for legitimate clock-drift time warping: fit a robust linear
    # lag model and resample the reference onto the output timeline with a
    # high-order sinc interpolator before measuring SNR/gain/error.
    warp_pos = None
    if tele_pos_full is not None:
        out_base = lag if lag >= 0 else 0
        ref_slice_start = -lag if lag < 0 else 0
        if out_base + n <= tele_pos_full.shape[0]:
            cand = tele_pos_full[out_base:out_base + n]
            if np.all(np.isfinite(cand)):
                warp_pos = cand - float(ref_slice_start)
    if warp_pos is None:
        warp_pos = lag_track_positions(track_local, n, rate_ref)
    r_warped = sinc_interp(r, warp_pos)

    skip = min(int(0.10 * rate_ref), max(0, n // 4))
    rc = r_warped[skip:n - skip] if n - 2 * skip > 0 else r_warped
    oc = o[skip:n - skip] if n - 2 * skip > 0 else o

    # Per-channel gain alignment; report gain deviation as a check.
    gains = []
    err = np.zeros_like(oc)
    for c in range(ch):
        denom = float(np.dot(rc[:, c], rc[:, c])) + 1e-20
        gain = float(np.dot(oc[:, c], rc[:, c]) / denom)
        gains.append(gain)
        err[:, c] = oc[:, c] - gain * rc[:, c]
    sig_pow = float(np.mean(np.square(rc)))
    err_pow = float(np.mean(np.square(err)))
    snr_db = 10.0 * math.log10(max(sig_pow, 1e-20) / max(err_pow, 1e-20))
    seg_med, seg_p10, bad_blocks, unaligned_blocks, total_blocks, aligned_fraction = segmental_snr_direct(
        r_warped, o, rate_ref)

    dropouts = detect_dropouts(r_warped, o, rate_ref)
    zeros = detect_zero_runs(o, r_warped, rate_ref)
    silence = np.max(np.abs(oc), axis=1) == 0.0 if oc.size else None
    clicks = detect_clicks(err, rate_ref, silence)
    drift_ppm, drift_points = estimate_drift(ref, out, lag, rate_ref)
    swap = channel_swap_score(rc, oc)
    if swap is not None:
        swap = bool(swap)

    result.update({
        "alignment_lag_samples": int(lag),
        # The harness starts the receiver before the sender so the first
        # packets are not missed.  Subtract that deliberate launch offset so
        # the reported latency describes the audio path, not the test rig.
        "alignment_latency_ms": (lag / rate_ref - latency_offset_s) * 1000.0,
        "latency_offset_s": float(latency_offset_s),
        "gains": [float(g) for g in gains],
        "gain_db": [db(abs(float(g))) for g in gains],
        "snr_db": float(snr_db),
        "median_seg_snr_db": float(seg_med),
        "p10_seg_snr_db": float(seg_p10),
        "bad_segment_count": int(bad_blocks),
        "unaligned_segment_count": int(unaligned_blocks),
        "total_segment_count": int(total_blocks),
        "aligned_segment_fraction": float(aligned_fraction),
        "drift_ppm": drift_ppm,
        "drift_points": drift_points,
        "peak_dbfs": db(float(np.max(np.abs(o)))),
        "rms_dbfs": db(rms(o)),
        "active_ratio": float(np.mean(block_rms(np.mean(o, axis=1)[:, None], max(1, int(0.01 * rate_ref)))[:, 0]
                                   > 10 ** (-60.0 / 20.0))) if o.size else 0.0,
        "clipping_pct": float(100.0 * np.mean(np.abs(o) >= 0.999)),
        "dc_offset": float(np.mean(o)),
        "channel_swap": swap,
        "best_tail_match": best_tail_match(ref, out, rate_ref),
        **dropouts,
        **zeros,
        **clicks,
    })

    if tones:
        thd_list = []
        thdn_list = []
        for c in range(ch):
            f = tones[c] if c < len(tones) else tones[0]
            thd, thdn = estimate_thd(oc[:, c], float(f), rate_ref)
            thd_list.append(thd)
            thdn_list.append(thdn)
        result["thd_percent"] = float(np.nanmedian(thd_list)) if thd_list else None
        result["thd_n_percent"] = float(np.nanmedian(thdn_list)) if thdn_list else None
        result["thd_per_channel_percent"] = thd_list
    else:
        result["thd_percent"] = None
        result["thd_n_percent"] = None

    result["buffer_telemetry"] = analyze_buffer_telemetry(telemetry_path, rate_ref,
                                                          sender_rate(sender_meta_path))
    drift = result["buffer_telemetry"].get("buffer_drift_ppm")
    if drift is not None:
        result["buffer_drift_ppm"] = float(drift)
        result["drift_ppm"] = float(drift)
    result["pitch"] = analyze_pitch(out, rate_ref, tones)
    result["marker_latency"] = analyze_marker_latency(marker_events_path, telemetry_path,
                                                       out, rate_ref)
    result["audio_meta"] = read_json(audio_meta_path)
    if diagnostics_plot and result["buffer_telemetry"].get("telemetry_available"):
        try:
            make_diagnostics_plot(Path(diagnostics_plot), result["buffer_telemetry"],
                                  result.get("pitch", {}), result)
        except Exception as exc:
            result["diagnostics_plot_error"] = str(exc)

    # Receiver counters.
    stats = read_json(stats_path)
    result["receiver_stats"] = stats
    if stats:
        for key in ("packets_rx", "packets_lost", "recovered", "dups", "reorders",
                    "underruns", "src_starved", "frames_rx", "buf_min", "buf_max"):
            if key in stats:
                result[key] = stats[key]
        lost = stats.get("packets_lost", 0) or 0
        recovered = stats.get("recovered", 0) or 0
        result["fec_recovery_ratio"] = (recovered / (lost + recovered)) if (lost + recovered) else None

    # Network-emulator counters.
    if proxy_path:
        result["netem_stats"] = read_json(proxy_path)

    # Grade / pass-ish summary.
    result["grade"] = grade(result)
    result["ok"] = result["grade"] not in ("F",)

    if plot:
        try:
            make_plot(Path(plot), r, o, err, result, rate_ref)
        except Exception as exc:  # plotting is best-effort
            result["plot_error"] = str(exc)

    return result


def grade(r: dict[str, Any]) -> str:
    snr = r.get("median_seg_snr_db", -20.0)
    p10 = r.get("p10_seg_snr_db", -20.0)
    dropout = r.get("dropout_total_ms", 1e9)
    clicks = r.get("click_count", 1e9)
    zeros = r.get("digital_silence_total_ms", 1e9)
    aligned = r.get("aligned_segment_fraction", 0.0)
    clip = r.get("clipping_pct", 100.0)
    swap = r.get("channel_swap")
    if (dropout <= 2 and clicks == 0 and snr >= 80 and p10 >= 50
            and zeros <= 2 and aligned >= 0.99 and clip < 0.01 and not swap):
        return "A"
    if (dropout < 50 and clicks <= 2 and snr >= 55 and p10 >= 30
            and zeros < 20 and aligned >= 0.95 and not swap):
        return "B"
    if (dropout < 200 and clicks <= 10 and snr >= 30 and p10 >= 15
            and aligned >= 0.85 and not swap):
        return "C"
    if dropout < 1000 and snr >= 15:
        return "D"
    return "F"


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------

def summary(result: dict[str, Any]) -> str:
    def fmt(v: Any, nd: int = 2) -> str:
        if v is None:
            return "-"
        if isinstance(v, float):
            if not math.isfinite(v):
                return "-"
            return f"{v:.{nd}f}"
        return str(v)

    lines = [
        f"grade={result.get('grade')}  snr={fmt(result.get('snr_db'), 1)} dB  "
        f"segSNR={fmt(result.get('median_seg_snr_db'), 1)} dB  "
        f"p10={fmt(result.get('p10_seg_snr_db'), 1)} dB  "
        f"aligned={fmt(result.get('aligned_segment_fraction'), 3)}  "
        f"dropout={fmt(result.get('dropout_total_ms'), 1)} ms  "
        f"zeros={fmt(result.get('digital_silence_total_ms'), 1)} ms  "
        f"clicks={fmt(result.get('click_count'))}"
        f"(gap-edge {fmt(result.get('gap_edge_click_count'))})  "
        f"THD+N={fmt(result.get('thd_n_percent'), 3)}%  "
        f"alignment={fmt(result.get('alignment_latency_ms'), 1)} ms  "
        f"drift={fmt(result.get('drift_ppm'), 1)} ppm",
    ]
    if result.get("receiver_stats"):
        s = result["receiver_stats"]
        lines.append(
            f"receiver: pkts={s.get('packets_rx')} lost={s.get('packets_lost')} "
            f"recovered={s.get('recovered')} underruns={s.get('underruns')} "
            f"src_starved={s.get('src_starved')}"
        )
    if result.get("netem_stats"):
        n = result["netem_stats"]
        lines.append(
            f"netem: recv={n.get('received')} sent={n.get('sent')} "
            f"loss={n.get('dropped_loss')} burst={n.get('dropped_burst')} "
            f"blackout={n.get('dropped_blackout')} outage={n.get('dropped_outage')} "
            f"dup={n.get('duplicated')} corrupt={n.get('corrupted')} trunc={n.get('truncated')}"
        )
    pitch = result.get("pitch") or {}
    if pitch.get("pitch_available"):
        lines.append(f"pitch: median={fmt(pitch.get('pitch_cents_abs_median'), 3)} ct "
                     f"max={fmt(pitch.get('pitch_cents_abs_max'), 3)} ct")
    ml = result.get("marker_latency") or {}
    if ml.get("marker_latency_available"):
        lines.append(f"marker latency: median={fmt(ml.get('latency_median_ms'))} ms "
                     f"p95={fmt(ml.get('latency_p95_ms'))} ms")
    tm = result.get("buffer_telemetry") or {}
    if tm.get("telemetry_available"):
        lines.append(f"buffer: min={fmt(tm.get('min_total_after_settle'), 0)} "
                     f"empty-after-settle={tm.get('empty_after_settle')} "
                     f"ratio-pp={fmt(tm.get('ratio_peak_to_peak_ppm'), 1)} ppm")
    return "\n".join(lines)


def markdown(result: dict[str, Any], title: str = "Audio quality") -> str:
    rows = [
        ("Grade", result.get("grade")),
        ("SNR (dB)", result.get("snr_db")),
        ("Median segmental SNR (dB)", result.get("median_seg_snr_db")),
        ("P10 segmental SNR (dB)", result.get("p10_seg_snr_db")),
        ("Aligned block fraction", result.get("aligned_segment_fraction")),
        ("Output active end (s)", result.get("output_active_end_s")),
        ("THD+N (%)", result.get("thd_n_percent")),
        ("Dropout total (ms)", result.get("dropout_total_ms")),
        ("Dropout events", result.get("dropout_count")),
        ("Digital silence (ms)", result.get("digital_silence_total_ms")),
        ("Clicks", result.get("click_count")),
        ("Gap-edge clicks", result.get("gap_edge_click_count")),
        ("Clicks excluding gaps", result.get("click_count_excluding_gaps")),
        ("Max click (dBFS)", result.get("click_max_dbfs")),
        ("Alignment offset (ms)", result.get("alignment_latency_ms")),
        ("Drift (ppm)", result.get("drift_ppm")),
        ("Peak (dBFS)", result.get("peak_dbfs")),
        ("RMS (dBFS)", result.get("rms_dbfs")),
        ("Clipping (%)", result.get("clipping_pct")),
        ("Channel swap", result.get("channel_swap")),
    ]
    out = [f"### {title}", "", "| Metric | Value |", "|---|---:|"]
    for name, value in rows:
        if isinstance(value, float):
            value = f"{value:.4f}"
        out.append(f"| {name} | {value} |")
    return "\n".join(out)


def make_plot(path: Path, ref: np.ndarray, out: np.ndarray, err: np.ndarray,
              result: dict[str, Any], rate: int) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # Downsample for a compact plot.
    n = min(ref.shape[0], out.shape[0], err.shape[0])
    if n <= 0:
        return
    step = max(1, rate // 4000)
    t = np.arange(0, n, step) / rate
    mono_r = np.mean(ref[:n:step], axis=1)
    mono_o = np.mean(out[:n:step], axis=1)
    mono_e = np.mean(err[:n:step], axis=1)

    fig, axs = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    try:
        axs[0].plot(t, mono_r, label="reference", alpha=0.7)
        axs[0].plot(t[:min(len(t), len(mono_o))], mono_o[:len(t)], label="output", alpha=0.7)
        axs[0].set_ylabel("amplitude")
        axs[0].legend(loc="upper right")
        axs[0].set_title(f"ULLLAS capture: grade {result.get('grade')}")
        axs[1].plot(t[:len(mono_e)], mono_e, color="tab:red")
        axs[1].set_ylabel("error")
        with np.errstate(divide="ignore", invalid="ignore"):
            axs[2].specgram(mono_o, Fs=rate, NFFT=1024, noverlap=768, cmap="magma")
        axs[2].set_ylabel("frequency")
        axs[2].set_xlabel("time (s)")
        fig.tight_layout()
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=120)
    finally:
        plt.close(fig)


def make_diagnostics_plot(path: Path, tm: dict[str, Any], pitch: dict[str, Any],
                          result: dict[str, Any]) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    series = tm.get("series", {})
    t = np.array(series.get("t", []), dtype=float)
    if t.size == 0:
        return
    total = np.array(series.get("total", []), dtype=float)
    avail = np.array(series.get("avail", []), dtype=float)
    fifo = np.array(series.get("fifo", []), dtype=float)
    ratio = np.array(series.get("ratio", []), dtype=float)

    fig, axs = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    try:
        axs[0].plot(t[:len(total)], total, label="total buffered")
        axs[0].plot(t[:len(avail)], avail, label="ring avail", alpha=0.7)
        axs[0].plot(t[:len(fifo)], fifo, label="SRC FIFO", alpha=0.7)
        axs[0].axhline(tm.get("target_frames", 0), color="k", ls="--", lw=1, label="target")
        axs[0].axvline(tm.get("settle_s", 0), color="tab:green", ls=":", label="settled")
        axs[0].set_ylabel("frames")
        axs[0].legend(loc="upper right")
        axs[0].set_title(f"ULLLAS buffer/pitch diagnostics: grade {result.get('grade')}")

        axs[1].plot(t[:len(ratio)], ratio)
        axs[1].set_ylabel("SRC ratio")
        axs[1].axhline(1.0, color="k", lw=0.5)

        ps = pitch.get("pitch_series", {})
        pt = np.array(ps.get("t", []), dtype=float)
        pc = np.array(ps.get("cents", []), dtype=float)
        if pt.size and pc.ndim == 2:
            for c in range(pc.shape[1]):
                axs[2].plot(pt, pc[:, c], label=f"ch{c}")
            axs[2].legend(loc="upper right")
        axs[2].set_ylabel("pitch deviation (cents)")
        axs[2].set_xlabel("time (s)")
        fig.tight_layout()
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=120)
    finally:
        plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--reference", required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--tones", default="", help="comma-separated probe frequencies")
    ap.add_argument("--stats", default="")
    ap.add_argument("--proxy", default="")
    ap.add_argument("--telemetry", default="")
    ap.add_argument("--audio-meta", default="")
    ap.add_argument("--marker-events", default="")
    ap.add_argument("--json", default="")
    ap.add_argument("--markdown", default="")
    ap.add_argument("--plot", default="")
    ap.add_argument("--diagnostics-plot", default="")
    args = ap.parse_args(argv)

    tones = [float(x) for x in args.tones.split(",") if x.strip()] if args.tones else None
    result = analyze(args.reference, args.output, tones=tones,
                     stats_path=args.stats or None, proxy_path=args.proxy or None,
                     plot=args.plot or None,
                     telemetry_path=args.telemetry or None,
                     audio_meta_path=args.audio_meta or None,
                     diagnostics_plot=args.diagnostics_plot or None,
                     marker_events_path=args.marker_events or None)
    print(summary(result))
    if args.json:
        Path(args.json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json).write_text(json.dumps(jsonable(result), indent=2, allow_nan=True), encoding="utf-8")
    if args.markdown:
        Path(args.markdown).parent.mkdir(parents=True, exist_ok=True)
        Path(args.markdown).write_text(markdown(result) + "\n", encoding="utf-8")
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
