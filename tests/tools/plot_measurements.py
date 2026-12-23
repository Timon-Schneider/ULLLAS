#!/usr/bin/env python3
"""Measure latency, CPU load and transparency and draw docs/measurements.png.

Everything is measured on the real sender and receiver: two processes, a real
UDP socket, real time.  Only the sound cards are simulated (test_backend.c), so
one buffer per sound card is added to the measured latency; a real converter and
the network cable come on top.

    python tests/tools/plot_measurements.py --binary build/ulllas_test.exe
    python tests/tools/plot_measurements.py --plot-only     # redraw only

Takes about three minutes.  The CPU load is read from the Windows cycle counters;
on other systems that chart is left empty.  Do not run it next to the suite.
"""

from __future__ import annotations

import argparse
import ctypes
import json
import os
import platform
import re
import shutil
import socket
import struct
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Optional

import numpy as np
from scipy.io import wavfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from run_suite import (ROOT, binary_path, channel_list, close_proc, free_port,  # noqa: E402
                       start_proc, wait_for_path, wait_proc)

FULL = 2147483648.0
BUFFERS = (64, 128, 256, 512)
STARTS = 8            # restarts per latency setting: the phase of the callbacks is random
PPM = 100.0           # difference between the two clocks where they differ
# Three tones per octave, closer together in the treble, where errors are likely.
TONES = [20.0 * 2 ** (i / 3) for i in range(27)] + [1000.0 * k for k in range(9, 21)]
SWEEP_AT, TONE_S = 8.0, 0.5
port_lock = threading.Lock()


# ----------------------------------------------------------------------
#  Running a stream
# ----------------------------------------------------------------------

def run_stream(binary: Path, out: Path, name: str, secs: float, *, wav: Optional[Path] = None,
               rate: int = 48000, channels: int = 2, bits: int = 24, buffer: int = 128, jitter: int = 2,
               fec: int = 0, extra: tuple[str, ...] = (), ppm: float = 0.0, marker_ms: float = 0.0,
               record: bool = True, relay: Any = None, during: Any = None) -> dict[str, Any]:
    """One sender and one receiver; returns the paths of what they wrote."""
    d = out / name
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    with port_lock:
        port = free_port()
    p = {k: d / f for k, f in (("wav", "received.wav"), ("telemetry", "telemetry.jsonl"),
                               ("markers", "markers.jsonl"), ("rx", "rx.json"), ("tx", "tx.json"),
                               ("rx_audio", "rx_audio.json"), ("tx_audio", "tx_audio.json"))}
    base = {k: v for k, v in os.environ.items() if not k.startswith("ULLLAS_TEST_")}
    env_rx = dict(base, ULLLAS_TEST_DURATION=f"{secs + 1.0}", ULLLAS_TEST_READY=str(d / "ready"),
                  ULLLAS_TEST_STATS=str(p["rx"]), ULLLAS_TEST_AUDIO_STATS=str(p["rx_audio"]),
                  ULLLAS_TEST_RX_CLOCK_PPM=f"{-ppm / 2}")
    if record:
        env_rx.update(ULLLAS_TEST_WAV_OUT=str(p["wav"]), ULLLAS_TEST_TELEMETRY=str(p["telemetry"]))
    env_tx = dict(base, ULLLAS_TEST_DURATION=f"{secs}", ULLLAS_TEST_STATS=str(p["tx"]),
                  ULLLAS_TEST_AUDIO_STATS=str(p["tx_audio"]), ULLLAS_TEST_TX_CLOCK_PPM=f"{ppm / 2}")
    if wav:
        env_tx["ULLLAS_TEST_WAV_IN"] = str(wav)
    if marker_ms:
        env_tx.update(ULLLAS_TEST_MARKER_EVERY_MS=f"{marker_ms}", ULLLAS_TEST_MARKER_EVENTS=str(p["markers"]))
    common = ["--backend", "null", "--unicast", "--sample-rate", str(rate), "--bit-depth", str(bits),
              "--buffer", str(buffer)] + (["--fec", str(fec)] if fec else [])
    rx = tx = None
    link = Relay(port, relay) if relay else None
    try:
        rx = start_proc([str(binary), "recv", "--bind", "127.0.0.1", "--port", str(port), "--out-channels",
                         channel_list(channels), "--jitter", str(jitter), *extra, *common], env_rx, d / "rx.log")
        if not wait_for_path(d / "ready"):
            raise RuntimeError(f"{name}: receiver did not start, see {d / 'rx.log'}")
        tx = start_proc([str(binary), "send", "--target", "127.0.0.1", "--port", str(link.port if link else port),
                         "--in-channels", channel_list(channels), *common], env_tx, d / "tx.log")
        if during:
            during(rx, tx)
        codes = wait_proc(tx, secs + 10, "sender"), wait_proc(rx, secs + 10, "receiver")
        if any(codes):
            raise RuntimeError(f"{name}: exit codes {codes}, see {d}")
    finally:
        close_proc(tx)
        close_proc(rx)
        if link:
            link.close()
    res: dict[str, Any] = dict(p)
    for k in ("rx", "tx", "rx_audio", "tx_audio"):
        res[k] = json.loads(p[k].read_text())
    return res


class Relay:
    """Forwards packets to the receiver except those `drop(timestamp, parity)` picks."""

    def __init__(self, to_port: int, drop: Any) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.to, self.drop, self.stop = ("127.0.0.1", to_port), drop, False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self) -> None:
        while not self.stop:
            try:
                data = self.sock.recv(2048)
            except (socket.timeout, ConnectionResetError):
                continue
            timestamp, parity = struct.unpack_from("<Q", data, 8)[0], data[24] & 1
            if not self.drop(timestamp, parity):
                self.sock.sendto(data, self.to)

    def close(self) -> None:
        self.stop = True
        self.thread.join()
        self.sock.close()


def rows(path: Path, *keys: str) -> list[np.ndarray]:
    data = [json.loads(line) for line in path.read_text().splitlines() if line.startswith("{")]
    return [np.array([r[k] for r in data], dtype=np.float64) for k in keys]


def write_wav(path: Path, rate: int, x: np.ndarray) -> np.ndarray:
    """Stereo, rounded to 24 bit.  Returns the samples as int32."""
    q = (np.round(np.stack([x, x], 1) * 2 ** 23).astype(np.int64) * 256).astype(np.int32)
    wavfile.write(str(path), rate, q)
    return q[:, 0]


# ----------------------------------------------------------------------
#  Latency
# ----------------------------------------------------------------------

def steady(t: np.ndarray, frame: np.ndarray, rate: int, reach: int) -> np.ndarray:
    """Times of the sound card's clock: a callback the system runs late does not delay the sound."""
    late = t - frame / rate
    padded = np.pad(late, reach, mode="edge")
    return frame / rate + np.median(np.lib.stride_tricks.sliding_window_view(padded, 2 * reach + 1), axis=1)


def click_latency(run: dict[str, Any], rate: int, buffer: int) -> tuple[np.ndarray, np.ndarray]:
    """Time and latency (ms) of every click, from sound card input to output.

    The sender notes when the callback carrying a click runs, the receiver when
    the callback playing it runs.  A sound card hands over a block when its last
    frame is in, and plays a block after the one before it: together one buffer,
    less the position in the block, on each side.
    """
    wall, frame = rows(run["markers"], "t_wall", "frame")
    start, played = rows(run["telemetry"], "frame", "abs")
    recorded, y = wavfile.read(str(run["wav"]))
    assert recorded == rate
    y = np.abs(y[:, 0].astype(np.float64))
    in_block = frame % buffer
    captured = steady(wall, frame - in_block, rate, 3) - (buffer - in_block) / rate
    played = steady(played, start, rate, 40)
    loud = np.where(y > 0.2 * FULL)[0]
    if not len(loud):
        return np.array([]), np.array([])
    clicks = np.array([g[np.argmax(y[g])] for g in np.split(loud, np.where(np.diff(loud) > rate // 50)[0] + 1)])
    block = np.searchsorted(start, clicks, side="right") - 1
    heard = played[block] + (clicks - start[block] + buffer) / rate
    j = np.searchsorted(captured, heard, side="right") - 1
    ok = j >= 0
    lat = (heard[ok] - captured[j[ok]]) * 1e3
    return heard[ok] - captured[0], lat


def measure_latency(binary: Path, out: Path, silence: Path) -> dict[str, Any]:
    def one(a: tuple[int, int, int]) -> tuple[int, int, float, int]:
        jitter, buffer, i = a
        # Starting at slightly different moments covers every phase of the two sound cards.
        time.sleep(0.0137 * i)
        r = run_stream(binary, out, f"lat_j{jitter}_b{buffer}_{i}", 2.5, wav=silence, buffer=buffer, jitter=jitter,
                       marker_ms=150)
        _, lat = click_latency(r, 48000, buffer)
        return jitter, buffer, float(np.median(lat[1:])), r["rx"]["underruns"]

    jobs = [(j, b, i) for i in range(STARTS) for b in BUFFERS for j in (1, 2)]
    with ThreadPoolExecutor(4) as ex:
        done = list(ex.map(one, jobs))
    return {f"{j}/{b}": {"ms": [r[2] for r in done if r[:2] == (j, b)],
                         "underruns": sum(r[3] for r in done if r[:2] == (j, b))}
            for j in (1, 2) for b in BUFFERS}


def measure_drift(binary: Path, out: Path, silence: Path, secs: float) -> dict[str, Any]:
    def one(comp: bool) -> dict[str, Any]:
        r = run_stream(binary, out, f"clocks_{'comp' if comp else 'plain'}", secs, wav=silence, ppm=PPM,
                       marker_ms=200, extra=("--drift-comp",) if comp else ())
        t, lat = click_latency(r, 48000, 128)
        skipped, = rows(r["telemetry"], "skipped")
        return {"t": t.tolist(), "ms": lat.tolist(), "underruns": r["rx"]["underruns"], "skipped": int(skipped[-1])}

    with ThreadPoolExecutor(2) as ex:
        plain, comp = ex.map(one, (False, True))
    return {"plain": plain, "comp": comp}


# ----------------------------------------------------------------------
#  CPU load
# ----------------------------------------------------------------------

class ThreadCycles:
    """Cycle counters of the threads of a process (Windows)."""

    class Entry(ctypes.Structure):
        _fields_ = [("size", ctypes.c_uint32), ("usage", ctypes.c_uint32), ("tid", ctypes.c_uint32),
                    ("pid", ctypes.c_uint32), ("base", ctypes.c_int32), ("delta", ctypes.c_int32),
                    ("flags", ctypes.c_uint32)]

    def __init__(self) -> None:
        self.k = ctypes.WinDLL("kernel32", use_last_error=True)
        self.k.CreateToolhelp32Snapshot.restype = ctypes.c_void_p
        self.k.OpenThread.restype = ctypes.c_void_p
        self.k.GetCurrentThread.restype = ctypes.c_void_p
        for f in (self.k.Thread32First, self.k.Thread32Next, self.k.QueryThreadCycleTime):
            f.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        self.k.CloseHandle.argtypes = [ctypes.c_void_p]

    def _cycles(self, handle: int) -> int:
        n = ctypes.c_uint64()
        if not self.k.QueryThreadCycleTime(handle, ctypes.byref(n)):
            raise ctypes.WinError(ctypes.get_last_error())
        return n.value

    def per_second(self) -> float:
        """Cycles counted for a thread that uses a whole core."""
        me = self.k.GetCurrentThread()
        t, c = time.perf_counter(), self._cycles(me)
        while time.perf_counter() - t < 0.5:
            pass
        return (self._cycles(me) - c) / (time.perf_counter() - t)

    def of(self, pid: int) -> dict[int, int]:
        snap, e, res = self.k.CreateToolhelp32Snapshot(4, 0), self.Entry(), {}
        e.size = ctypes.sizeof(e)
        more = self.k.Thread32First(snap, ctypes.byref(e))
        while more:
            if e.pid == pid:
                h = self.k.OpenThread(0x0800, False, e.tid)
                if h:
                    res[e.tid] = self._cycles(h)
                    self.k.CloseHandle(h)
            more = self.k.Thread32Next(snap, ctypes.byref(e))
        self.k.CloseHandle(snap)
        return res


CPU_RUNS = (
    ("Sender", "tx", {}),
    ("Receiver", "rx", {}),
    ("Receiver --plc --fec 4", "rx", dict(fec=4, extra=("--plc",))),
    ("Receiver --drift-comp", "rx", dict(extra=("--drift-comp",))),
    ("Receiver --drift-comp, 8 channels", "rx", dict(extra=("--drift-comp",), channels=8)),
    ("Receiver --drift-comp, 192 kHz", "rx", dict(extra=("--drift-comp",), rate=192000)),
)


def measure_cpu(binary: Path, out: Path, secs: float = 6.0) -> list[dict[str, Any]]:
    """Share of one core used by the audio callback and all other threads.

    The thread that plays sound card waits actively, so of that thread only the
    time inside the audio callback counts.
    """
    if os.name != "nt":
        return []
    cycles = ThreadCycles()
    per_s = max(cycles.per_second() for _ in range(3))
    res = []
    for i, (label, side, kw) in enumerate(CPU_RUNS):
        rate, channels = kw.get("rate", 48000), kw.get("channels", 2)
        wav = out / f"cpu_{rate}_{channels}.wav"
        n = int(rate * (secs + 4))
        noise = np.random.default_rng(1).integers(-2 ** 21, 2 ** 21, (n, channels)).astype(np.int32) * 256
        wavfile.write(str(wav), rate, noise)
        seen: dict[str, float] = {}

        def during(rx: Any, tx: Any) -> None:
            pid = (rx if side == "rx" else tx).pid
            time.sleep(2.0)
            t0, a = time.perf_counter(), cycles.of(pid)
            time.sleep(secs - 0.5)
            t1, b = time.perf_counter(), cycles.of(pid)
            used = sorted((b[k] - a[k] for k in b if k in a), reverse=True)
            seen["other"] = sum(used[1:]) / per_s / (t1 - t0)

        r = run_stream(binary, out, f"cpu_{i}", secs + 2.5, wav=wav, record=False, during=during, ppm=PPM, **kw)
        audio = r[f"{side}_audio"]
        callback = audio["callback_busy_avg_ms"] * 1e-3 * audio["callbacks"] / audio["wall_s"]
        res.append({"label": label, "percent": 100 * (callback + seen["other"]), "callback": 100 * callback,
                    "callback_max_ms": audio["callback_busy_max_ms"], "period_ms": 128e3 / rate})
        wav.unlink()
    return res


# ----------------------------------------------------------------------
#  Transparency
# ----------------------------------------------------------------------

def sweep(rate: int) -> np.ndarray:
    """The tones from 20 Hz to 20 kHz, one after the other, at -3 dBFS."""
    n, at = int(TONE_S * rate), int(SWEEP_AT * rate)
    x = np.zeros(at + len(TONES) * n + rate)
    fade = np.minimum(1.0, np.arange(n) / (0.01 * rate))
    env = 0.5 - 0.5 * np.cos(np.pi * np.minimum(fade, fade[::-1]))
    t = np.arange(n) / rate
    for i, f in enumerate(TONES):
        x[at + i * n:at + (i + 1) * n] = 10 ** (-3 / 20) * env * np.sin(2 * np.pi * f * t)
    return x


def source_positions(run: dict[str, Any], comp: bool) -> np.ndarray:
    """Position in the sender's audio of every recorded frame after the first seconds.

    Telemetry is taken before a block is played: what the sender has delivered
    less what is still buffered is the next whole frame to be played.  With the
    converter the ratio of every block gives the steps in between.
    """
    frame, n, total, written, ratio, skipped, under = rows(run["telemetry"], "frame", "nframes", "total", "written",
                                                           "ratio", "skipped", "underruns")
    rate = run["rx"]["sample_rate"]
    settled = int(np.searchsorted(frame, (SWEEP_AT - 2) * rate))
    # The receiver runs on for a moment after the sender has stopped.
    end = int(np.searchsorted(written, (SWEEP_AT + len(TONES) * TONE_S + 0.2) * rate))
    if skipped[end] != skipped[settled] or under[end] != under[settled] or run["rx"]["packets_lost"]:
        raise RuntimeError("the stream was interrupted while measuring; run again on a quiet machine")
    frame, n, total, written, ratio = (v[:end] for v in (frame, n, total, written, ratio))
    whole = written - total
    step = n / np.r_[ratio[1:], ratio[-1]] if comp else n
    run_up = np.r_[0.0, np.cumsum(step)[:-1]]
    # The network thread may add a packet between the two readings: ignore those rows.
    offset = np.median((whole - run_up)[settled:])
    near = np.abs(whole - run_up - offset) < 3
    near[:settled] = False
    lo, hi = np.percentile((whole - run_up)[near], (0.2, 99.8))
    offset = (lo + hi + 1) / 2 if comp else offset
    pos = np.full(int(frame[-1] + n[-1]), np.nan)
    for k in range(settled, len(frame)):
        a = int(frame[k])
        pos[a:a + int(n[k])] = offset + run_up[k] + np.arange(int(n[k])) * (step[k] / n[k])
    return pos


def tone_windows(pos: np.ndarray, y: np.ndarray, rate: int) -> Any:
    """Per tone: position within the tone, output, both without the faded ends."""
    n, at = int(TONE_S * rate), int(SWEEP_AT * rate)
    for i, f in enumerate(TONES):
        a = at + i * n
        idx = np.where((pos > a + 0.05 * rate) & (pos < a + n - 0.05 * rate))[0]
        yield f, pos[idx] - a, y[idx]


def tone_gain(f: float, pos: np.ndarray, y: np.ndarray, rate: int) -> complex:
    """Level and phase of a sine of known frequency."""
    w = 2 * np.pi * f / rate * pos
    a, b = np.linalg.lstsq(np.stack([np.sin(w), np.cos(w)], 1), y, rcond=None)[0]
    return complex(a, b)


def added_sound(f: float, err: np.ndarray, rate: int, amp: float) -> float:
    """Level of the error relative to the tone (dB), without what is a change of the tone itself.

    A tone that pulses a few times a second has its error within a few hertz of
    its own frequency.  Noise, distortion and foreign tones are elsewhere.
    """
    window = np.hanning(len(err))
    power = np.abs(np.fft.rfft(err * window)) ** 2
    apart = np.abs(np.fft.rfftfreq(len(err), 1 / rate) - f) > min(60.0, f / 2)
    tone = len(err) / 2 * np.sum(window ** 2) * amp ** 2 / 2
    return float(10 * np.log10(np.sum(power[apart]) / tone + 1e-20))


def measure_transparency(binary: Path, out: Path) -> dict[str, Any]:
    secs = SWEEP_AT + len(TONES) * TONE_S + 0.5
    amp = 10 ** (-3 / 20)

    def one(a: tuple[str, int, int, bool]) -> tuple[str, dict[str, Any]]:
        name, rate, bits, comp = a
        wav = out / f"sweep_{rate}_{name}.wav"
        sent = write_wav(wav, rate, sweep(rate))
        r = run_stream(binary, out, f"sweep_{name}", secs, wav=wav, rate=rate, bits=bits, ppm=PPM if comp else 0.0,
                       extra=("--drift-comp",) if comp else ())
        pos = source_positions(r, comp)
        y = wavfile.read(str(r["wav"]))[1][:len(pos), 0]
        res: dict[str, Any] = {"hz": TONES}
        if not comp:
            idx = np.where(np.isfinite(pos) & (pos >= 0) & (pos < len(sent)))[0]
            diff = y[idx].astype(np.int64) - sent[pos[idx].astype(np.int64)]
            res.update(frames=len(idx), wrong=int(np.count_nonzero(diff)))
            full = np.zeros(len(y))
            full[idx] = diff / FULL
            err = [e for _, _, e in tone_windows(pos, full, rate)]
        else:
            tones = list(tone_windows(pos, y / FULL, rate))

            # The start is known to about a thousandth of a frame.  A constant shift of
            # the whole recording is no error, so take it from the tones in the middle.
            shift = float(np.median([np.angle(tone_gain(f, p, v, rate)) * rate / (2 * np.pi * f)
                                     for f, p, v in tones if 1000 < f < 10000]))
            err = [v - amp * np.sin(2 * np.pi * f * (p + shift) / rate) for f, p, v in tones]
            lo, hi = [], []
            for f, p, v in tones:
                win = int(max(0.01, 2.0 / f) * rate)
                g = [abs(tone_gain(f, p[s:s + win], v[s:s + win], rate)) / amp
                     for s in range(0, len(p) - win + 1, win)]
                lo.append(20 * np.log10(min(g)))
                hi.append(20 * np.log10(max(g)))
            res.update(level_min=lo, level_max=hi)
        rms = np.array([np.sqrt(np.mean(e ** 2)) for e in err])
        res["error_db"] = (20 * np.log10(np.maximum(rms, 1e-12) / (amp / np.sqrt(2)))).tolist()
        res["added_db"] = [added_sound(f, e, rate, amp) for f, e in zip(TONES, err)]
        return name, res

    jobs = [("default", 48000, 24, False), ("16bit", 48000, 16, False), ("comp48", 48000, 24, True),
            ("comp44", 44100, 24, True)]
    with ThreadPoolExecutor(4) as ex:
        return dict(ex.map(one, jobs))


# ----------------------------------------------------------------------
#  Lost packets
# ----------------------------------------------------------------------

def vowel(rate: int, secs: float) -> np.ndarray:
    """A sung vowel: gliding pitch, two formants, a little breath noise."""
    t = np.arange(int(rate * secs)) / rate
    f0 = 130 * (1 + 0.05 * np.sin(2 * np.pi * 4.5 * t))
    phase = 2 * np.pi * np.cumsum(f0) / rate
    v = np.zeros(len(t))
    for h in range(1, 30):
        v += np.sin(h * phase + h * h) * np.exp(-((h * 130 - 600) / 700) ** 2)
        v += 0.15 * np.sin(h * phase + h) * np.exp(-((h * 130 - 2500) / 900) ** 2)
    return 0.4 * v / np.abs(v).max() + np.random.default_rng(5).normal(0, 1e-3, len(t))


def measure_loss(binary: Path, out: Path, secs: float = 12.0) -> dict[str, Any]:
    rate, block, every = 48000, 128, 97
    wav = out / "vowel.wav"
    sent = write_wav(wav, rate, vowel(rate, secs + 2)) / FULL

    def drop(timestamp: int, parity: int) -> bool:
        return not parity and timestamp > rate and (timestamp // block) % every == 0

    def one(a: tuple[str, int, tuple[str, ...]]) -> tuple[str, dict[str, Any], np.ndarray]:
        name, fec, extra = a
        r = run_stream(binary, out, f"loss_{name}", secs, wav=wav, fec=fec, extra=extra, relay=drop)
        y = wavfile.read(str(r["wav"]))[1][:, 0] / FULL
        # Every lost packet is replaced by as much audio, so the shift never changes.
        written, total, frame = rows(r["telemetry"], "written", "total", "frame")
        shift = int(np.median((written - total - frame)[len(frame) // 4:len(frame) * 3 // 4]))
        got = np.full(len(sent), np.nan)
        a0 = max(0, shift)
        n = min(len(sent) - a0, len(y) - (a0 - shift))
        got[a0:a0 + n] = y[a0 - shift:a0 - shift + n]
        return name, r["rx"], got

    with ThreadPoolExecutor(3) as ex:
        done = {n: (s, g) for n, s, g in ex.map(one, (("none", 0, ()), ("plc", 0, ("--plc",)), ("fec", 4, ())))}
    lost = [k * block for k in range(rate // block + 1, int((secs - 1) * rate) // block) if k % every == 0]
    span = np.concatenate([np.arange(a, a + block) for a in lost])
    clean = np.arange(2 * rate, int((secs - 1) * rate))
    rel = {}
    for name in ("none", "plc"):
        e = done[name][1] - sent
        rel[name] = [10 * np.log10(np.sum(e[a:a + 2 * block] ** 2) / np.sum(sent[a:a + block] ** 2)) for a in lost]
    # The gap whose concealment is of average quality, not the best one.
    typical = lost[int(np.argsort(rel["plc"])[len(lost) // 2])]
    a, b = typical - 240, typical + block + 240
    outside = np.setdiff1d(clean, np.concatenate([span + k * block for k in (0, 1)]))
    return {"lost": len(lost), "typical_ms": 1e3 * typical / rate, "block": block, "before": 240,
            "error_db": {k: float(np.median(v)) for k, v in rel.items()},
            "wrong_outside_plc": int(np.count_nonzero(done["plc"][1][outside] != sent[outside])),
            "fec_wrong": int(np.count_nonzero(done["fec"][1][clean] != sent[clean])),
            "fec_recovered": done["fec"][0]["recovered"], "fec_lost": done["fec"][0]["packets_lost"],
            "original": sent[a:b].tolist(), "none": done["none"][1][a:b].tolist(), "plc": done["plc"][1][a:b].tolist()}


# ----------------------------------------------------------------------
#  Figure
# ----------------------------------------------------------------------

INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BLUE, LIGHT_BLUE, DARK_BLUE = "#257de0", "#84b9f3", "#1b64be"
ORANGE, AQUA, MAGENTA, VIOLET = "#f47230", "#00b894", "#ee7fac", "#6a4ce2"


def draw(data: dict[str, Any], path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import patheffects
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator

    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Segoe UI", "Arial", "DejaVu Sans"], "font.size": 10,
        "text.color": INK, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "axes.labelsize": 9.5, "xtick.color": INK2,
        "ytick.color": INK2, "xtick.labelsize": 9.5, "ytick.labelsize": 9.5, "axes.spines.top": False,
        "axes.spines.right": False, "axes.spines.left": False, "axes.grid": True, "axes.grid.axis": "y",
        "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True, "xtick.major.size": 0,
        "ytick.major.size": 0, "lines.linewidth": 2, "lines.solid_capstyle": "round",
        "lines.solid_joinstyle": "round", "legend.framealpha": 1.0, "legend.edgecolor": "#ffffff",
        "legend.fontsize": 9.5, "axes.unicode_minus": False})
    fig, axes = plt.subplots(3, 2, figsize=(10, 12.4))
    fig.subplots_adjust(left=0.07, right=0.973, top=0.862, bottom=0.03, hspace=0.49, wspace=0.2)
    fig.text(0.0335, 0.98, f"ULLLAS {data['version']}: measured latency, CPU load and transparency", fontsize=17,
             weight="semibold", va="center")
    fig.text(0.0335, 0.9485,
             "Real sender and receiver, connected by UDP on one PC, with simulated sound cards. "
             "48 kHz, 24 bit, stereo,\n"
             f"--buffer 128 --jitter 2 unless noted. {data['machine']}.",
             fontsize=10.5, color=INK2, va="center", linespacing=1.4)

    def head(ax: Any, title: str, sub: str) -> None:
        ax.annotate(title, (0, 1), (-26, 45), xycoords="axes fraction", textcoords="offset points", fontsize=12.5,
                    weight="semibold", va="center")
        ax.annotate(sub, (0, 1), (-26, 24), xycoords="axes fraction", textcoords="offset points", fontsize=9.5,
                    color=INK2, va="center", linespacing=1.35)

    def hz(ax: Any) -> None:
        ax.set_xscale("log")
        ax.set_xlim(20, 20000)
        ax.xaxis.set_major_locator(FixedLocator([20, 100, 1000, 5000, 20000]))
        ax.xaxis.set_minor_locator(NullLocator())
        ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: {20: "20 Hz", 100: "100 Hz", 1000: "1 kHz",
                                                                 5000: "5 kHz", 20000: "20 kHz"}[int(v)]))

    # Latency by buffer size
    ax = axes[0][0]
    head(ax, "Latency by buffer size",
         f"From sound card input to output, both sound card buffers included.\nBars: median of {STARTS} starts; "
         "lines: lowest and highest")
    for k, (jitter, color) in enumerate(((1, LIGHT_BLUE), (2, DARK_BLUE))):
        ms = [np.array(data["latency"][f"{jitter}/{b}"]["ms"]) for b in BUFFERS]
        x = np.arange(len(BUFFERS)) + (k - 0.5) * 0.36
        mid = [float(np.median(m)) for m in ms]
        ax.bar(x, mid, 0.33, color=color, label=f"--jitter {jitter}" + (" (default)" if jitter == 2 else ""))
        ax.vlines(x, [m.min() for m in ms], [m.max() for m in ms], color=INK, linewidth=1.2,
                  path_effects=[patheffects.withStroke(linewidth=3.2, foreground="#ffffff")])
        for xi, m, v in zip(x, ms, mid):
            ax.annotate(f"{v:.1f}", (xi, m.max()), (0, 3), textcoords="offset points", ha="center", fontsize=9.5)
    ax.set_xticks(range(len(BUFFERS)), [f"--buffer {b}" for b in BUFFERS])
    ax.set_ylabel("ms")
    ax.legend(loc="upper left")

    # Latency over time
    ax = axes[0][1]
    head(ax, "Latency when the two sound cards run at different speeds",
         f"Sender {PPM:.0f} ppm faster than the receiver, as two PCs may well be.\n"
         "Every step down without --drift-comp is a piece of audio skipped")
    for key, color, name in (("plain", BLUE, "without --drift-comp"), ("comp", ORANGE, "with --drift-comp")):
        d = data["drift"][key]
        ax.plot(d["t"], d["ms"], color=color, label=name)
    ax.set_ylim(0, 1.15 * max(data["drift"]["plain"]["ms"]))
    ax.set_xlim(0, max(data["drift"]["plain"]["t"]))
    ax.set_ylabel("ms")
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:.0f} s"))
    ax.legend(loc="lower right")

    # CPU
    ax = axes[1][0]
    head(ax, "CPU load", "Share of one CPU core, all threads of the program without the sound card driver.\n"
                         "Stereo at 48 kHz unless noted")
    ax.grid(False)
    cpu = data["cpu"]
    if cpu:
        y = np.arange(len(cpu))[::-1]
        top = max(c["percent"] for c in cpu)
        ax.barh(y, [c["percent"] for c in cpu], 0.5, color=BLUE)
        for yi, c in zip(y, cpu):
            ax.annotate(f"{c['percent']:.1f} %", (c["percent"], yi), (5, 0), textcoords="offset points", va="center",
                        fontsize=9.5)
            ax.annotate(c["label"], (0, yi), (0, 14), textcoords="offset points", va="center", fontsize=9.5,
                        color=INK2)
        ax.set_xlim(0, top * 1.15)
        ax.set_ylim(-0.5, len(cpu) - 0.3)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.spines["bottom"].set_visible(False)
    ax.axvline(0, color=AXIS, linewidth=0.8)

    # Lost packet
    ax = axes[1][1]
    loss = data["loss"]
    restored = loss["fec_recovered"] and not loss["fec_lost"] and not loss["fec_wrong"]
    head(ax, "What happens to a lost packet",
         f"One lost packet of {loss['block'] / 48:.1f} ms in a sung vowel, the median of {loss['lost']}.\n"
         + ("With --fec 4 every lost packet was restored bit for bit" if restored else ""))
    t = (np.arange(len(loss["original"])) - loss["before"]) / 48.0
    ax.axvspan(0, loss["block"] / 48.0, color="#f3f3f3", zorder=0)
    ax.plot(t, loss["original"], color="#9c9c9c", linewidth=4.5, label="original")
    ax.plot(t, loss["none"], color=BLUE, linewidth=1.6, label="without --plc")
    ax.plot(t, loss["plc"], color=MAGENTA, linewidth=2, label="--plc")
    peak = 1.15 * max(np.abs(loss["original"]).max(), np.abs(loss["plc"]).max())
    ax.set_ylim(-peak, peak * 1.25)
    ax.set_xlim(t[0], t[-1])
    ax.set_yticks([0], [""])
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:.0f} ms"))
    ax.legend(loc="upper center", ncol=3, columnspacing=1.6, handlelength=1.6, framealpha=0)

    # Error over frequency
    ax = axes[2][0]
    tr = data["transparency"]
    head(ax, "Added noise and distortion", "One pure tone is played; this is everything else that comes out\n"
                                           "(the tone ±60 Hz is left out). Lower is better")
    for key, color, name in (("comp44", VIOLET, "--drift-comp at 44.1 kHz"), ("comp48", ORANGE, "--drift-comp"),
                             ("16bit", AQUA, "--bit-depth 16")):
        ax.plot(tr[key]["hz"], tr[key]["added_db"], color=color, label=name)
    if tr["default"]["wrong"] == 0:
        ax.axhline(-160, color=BLUE, linewidth=4)
        ax.annotate("Default settings: nothing added, every bit identical (off the scale)", (24, -160), (0, 9),
                    textcoords="offset points", fontsize=9.5, va="center")
    # 24-bit steps have an rms error of 1/sqrt(12) step; the tone has -3 - 3.01 dBFS rms.
    rounding = 20 * np.log10(2.0 ** -23 / np.sqrt(12)) + 3 + 3.01
    ax.annotate(f"{rounding:.0f} dB is the 24-bit rounding of the test tone itself", (24, rounding), (0, 15),
                textcoords="offset points", fontsize=9.5, va="center", color=INK2)
    hz(ax)
    ax.set_ylim(-160, -60)
    ax.yaxis.set_major_locator(FixedLocator([-140, -120, -100, -80, -60]))
    ax.set_ylabel("dB relative to the tone")
    ax.legend(loc="upper left")

    # Level over frequency
    ax = axes[2][1]
    head(ax, "Frequency response with --drift-comp",
         "It varies slightly while the clocks drift past each other: lowest and\n"
         "highest level of each tone. All other options are perfectly flat")
    for key, color, name in (("comp44", VIOLET, "44.1 kHz"), ("comp48", ORANGE, "48 kHz")):
        ax.fill_between(tr[key]["hz"], tr[key]["level_min"], tr[key]["level_max"], color=color, alpha=0.25, linewidth=0)
        ax.plot(tr[key]["hz"], tr[key]["level_max"], color=color, linewidth=1.6, label=name)
        ax.plot(tr[key]["hz"], tr[key]["level_min"], color=color, linewidth=1.6)
    hz(ax)
    ax.set_ylim(-1.1, 1.1)
    ax.yaxis.set_major_locator(FixedLocator([-1, -0.5, 0, 0.5, 1]))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:+.1f}" if v else "0"))
    ax.set_ylabel("dB")
    ax.legend(loc="upper left")

    for ax in axes.flat:
        ax.tick_params(pad=5)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=180, facecolor="#ffffff")
    plt.close(fig)


# ----------------------------------------------------------------------

def machine_name() -> str:
    cpu = platform.processor()
    if os.name == "nt":
        import winreg
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0") as k:
            cpu = winreg.QueryValueEx(k, "ProcessorNameString")[0]
    cpu = re.sub(r"\s*\d+-Core Processor|\(R\)|\(TM\)", "", cpu).strip()
    # Windows 11 still calls itself version 10.
    windows11 = os.name == "nt" and sys.getwindowsversion().build >= 22000
    return f"{cpu}, Windows 11" if windows11 else f"{cpu}, {platform.system()} {platform.release()}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--binary", default="", help="path to ulllas_test")
    ap.add_argument("--out", default=str(ROOT / "docs" / "measurements.png"))
    ap.add_argument("--work", default=str(ROOT / "tests" / "out" / "measurements"), help="recordings and numbers")
    ap.add_argument("--plot-only", action="store_true", help="draw the numbers of the last run again")
    args = ap.parse_args()
    work = Path(args.work).resolve()
    numbers = work / "measurements.json"
    if not args.plot_only:
        binary = Path(args.binary).resolve() if args.binary else binary_path("ulllas_test")
        shutil.rmtree(work, ignore_errors=True)
        work.mkdir(parents=True)
        silence = work / "silence.wav"
        write_wav(silence, 48000, np.zeros(48000 * 100))
        version = re.search(r"project\(ulllas VERSION ([\d.]+)", (ROOT / "CMakeLists.txt").read_text()).group(1)
        data: dict[str, Any] = {"version": version, "machine": machine_name()}
        with ThreadPoolExecutor(1) as ex:
            drift = ex.submit(measure_drift, binary, work, silence, 90.0)
            data["transparency"] = measure_transparency(binary, work)
            data["loss"] = measure_loss(binary, work)
            data["latency"] = measure_latency(binary, work, silence)
            data["drift"] = drift.result()
        data["cpu"] = measure_cpu(binary, work)
        numbers.write_text(json.dumps(data))
    draw(json.loads(numbers.read_text()), Path(args.out).resolve())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
