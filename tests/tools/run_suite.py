#!/usr/bin/env python3
"""Run the ULLLAS headless end-to-end test suite.

Each scenario starts a real `ulllas_test` sender, a userspace network emulator
and a real `ulllas_test` receiver.  Audio goes through the actual UDP,
jitter-buffer, PLC, FEC and drift-SRC code; only the sound card is replaced by
the deterministic WAV backend.

Quick start (Windows, after building):
    cmake -S . -B build -DULLLAS_BUILD_TESTS=ON
    cmake --build build --target ulllas_test ulllas_unit
    python tests/tools/run_suite.py --quick --build

The suite writes tests/out/latest/report.md, results.json, WAVs, per-process
logs and a proxy JSON summary.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import contextlib
import io
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

import numpy as np
from scipy.io import wavfile

HERE = Path(__file__).resolve().parent
TESTS_DIR = HERE.parent
ROOT = TESTS_DIR.parent
sys.path.insert(0, str(HERE))

PLOTS = True

from analyze_audio import analyze, jsonable, load_wav, read_json, summary  # noqa: E402
from gen_signals import write_probe  # noqa: E402


@dataclass
class Scenario:
    name: str
    profile: str
    duration: float = 6.0
    channels: int = 2
    bit_depth: int = 24
    rx_bit_depth: int = 0
    sample_rate: int = 48000
    buffer: int = 128
    jitter: int = 2
    plc: bool = False
    fec: int = 0
    drift_comp: bool = False
    tx_clock_ppm: float = 0.0
    rx_clock_ppm: float = 0.0
    tx_clock_ramp_ppm_per_s: float = 0.0
    rx_clock_ramp_ppm_per_s: float = 0.0
    rx_timestamp_jitter_ms: float = 0.0
    rx_timestamp_jitter_prob: float = 0.0
    marker_every_ms: float = 0.0
    probe: str = "tones"
    input_dtype: str = "float32"
    receivers: int = 1
    receiver_profiles: list[str] = field(default_factory=list)
    out_map: list[int] = field(default_factory=list)
    force_second_receiver_fail: bool = False
    receiver_kill_index: Optional[int] = None
    sender_kill_at: Optional[float] = None
    receiver_kill_at: Optional[float] = None
    proxy_kill_at: Optional[float] = None
    expect: str = "clean"
    thresholds: dict[str, float] = field(default_factory=dict)
    known_issue: str = ""


def needs_telemetry(sc: Scenario) -> bool:
    if (sc.drift_comp or sc.marker_every_ms > 0
            or sc.expect in ("drift", "drift_pitch", "drift_measure",
                             "buffer", "diagnose", "degradation")):
        return True
    return any(k in sc.thresholds for k in
               ("max_median_fill_frames", "max_abs_buffer_drift_ppm",
                "max_empty_after_settle", "max_underruns_after_settle"))


def clean_quality_scenarios(buffer_size: int, jitter_packets: int) -> list[Scenario]:
    return [
        Scenario("clean_24", "clean", duration=6, buffer=buffer_size,
                 jitter=jitter_packets, expect="clean"),
        Scenario("clean_16", "clean", duration=6, bit_depth=16,
                 buffer=buffer_size, jitter=jitter_packets, expect="clean"),
        Scenario("clean_multitone_24", "clean", duration=6, probe="multitone",
                 buffer=buffer_size, jitter=jitter_packets, expect="clean"),
        Scenario("clean_sweep_24", "clean", duration=6, probe="sweep",
                 buffer=buffer_size, jitter=jitter_packets, expect="clean"),
        Scenario("clean_4ch", "clean", duration=5, channels=4,
                 buffer=buffer_size, jitter=jitter_packets, expect="clean"),
    ]


def quick_scenarios() -> list[Scenario]:
    # Cross-platform smoke: hosted runners cannot schedule the tight 2.7 ms
    # callback cadence reliably, so use a larger safety buffer.  The full
    # Linux matrix below uses the tight default for the strict quality gate.
    return clean_quality_scenarios(2048, 8)

def full_scenarios() -> list[Scenario]:
    s = clean_quality_scenarios(128, 2)
    s += [
        Scenario("clean_mono_24", "clean", duration=5, channels=1),
        Scenario("clean_32", "clean", duration=5, bit_depth=32),
        Scenario("clean_buffer_256", "clean", duration=5, buffer=256),
        Scenario("clean_jitter_4", "clean", duration=5, jitter=4),
        Scenario("clean_noise_bw_24", "clean", duration=6, probe="noise_bw"),
        Scenario("clean_44k1", "clean", duration=5, sample_rate=44100),
        Scenario("clean_96k", "clean", duration=5, sample_rate=96000,
                 buffer=256, jitter=8),
        Scenario("clean_float64", "clean", duration=5, input_dtype="float64"),
        Scenario("clean_wav16", "clean", duration=5, input_dtype="int16"),
        Scenario("clean_wav24", "clean", duration=5, input_dtype="int24"),
        Scenario("clean_wav32", "clean", duration=5, input_dtype="int32"),
        Scenario("clean_4ch_reversed_map", "clean", duration=5, channels=4,
                 out_map=[3, 2, 1, 0]),
        Scenario("format_mismatch", "clean", duration=5, bit_depth=24,
                 rx_bit_depth=16, expect="format_mismatch"),

        Scenario("clean_drift_comp_0ppm", "clean", duration=6,
                 probe="multitone", drift_comp=True, expect="clean"),
        Scenario("drift_tx_plus_200ppm", "clean", duration=10, tx_clock_ppm=200,
                 drift_comp=False, expect="impaired"),
        Scenario("drift_comp_tx_plus_200ppm", "clean", duration=10,
                 tx_clock_ppm=200, drift_comp=True, expect="drift",
                 known_issue="drift-comp quality is below the clean audio standard"),
        Scenario("drift_comp_tx_minus_200ppm", "clean", duration=10,
                 tx_clock_ppm=-200, drift_comp=True, expect="drift",
                 known_issue="drift-comp quality is below the clean audio standard"),
        Scenario("drift_comp_rx_plus_200ppm", "clean", duration=10,
                 rx_clock_ppm=200, drift_comp=True, expect="drift",
                 known_issue="drift-comp quality is below the clean audio standard"),
        Scenario("drift_comp_rx_minus_200ppm", "clean", duration=10,
                 rx_clock_ppm=-200, drift_comp=True, expect="drift",
                 known_issue="drift-comp quality is below the clean audio standard"),
        Scenario("drift_comp_tx_minus_1500ppm", "clean", duration=10,
                 probe="multitone", tx_clock_ppm=-1500, drift_comp=True,
                 expect="drift", known_issue="drift-comp quality/control under real drift"),
        Scenario("drift_comp_tx_plus_1500ppm", "clean", duration=10,
                 probe="multitone", tx_clock_ppm=1500, drift_comp=True,
                 expect="drift", known_issue="drift-comp quality/control under real drift"),
        Scenario("drift_comp_rx_plus_1500ppm", "clean", duration=10,
                 probe="multitone", rx_clock_ppm=1500, drift_comp=True,
                 expect="drift", known_issue="drift-comp quality/control under real drift"),
        Scenario("drift_comp_rx_minus_1500ppm", "clean", duration=10,
                 probe="multitone", rx_clock_ppm=-1500, drift_comp=True,
                 expect="drift", known_issue="drift-comp quality/control under real drift"),
        Scenario("drift_comp_pitch_tx_minus_1500ppm", "clean", duration=10,
                 tx_clock_ppm=-1500, drift_comp=True, expect="drift_pitch",
                 known_issue="drift-comp pitch bend under real drift"),
        # One-packet jitter buffer at a non-unity clock ratio: the retained
        # cushion is exactly one input block, and packet-arrival phase crossings
        # must not require extra SRC lookahead frames.
        Scenario("drift_comp_rx_plus_1500ppm_jitter1", "clean", duration=10,
                 buffer=256, jitter=1, drift_comp=True, rx_clock_ppm=1500,
                 expect="drift"),
        Scenario("drift_comp_tx_minus_1500ppm_jitter1", "clean", duration=10,
                 buffer=256, jitter=1, drift_comp=True, tx_clock_ppm=-1500,
                 expect="drift"),
        # Noisy receiver callback timestamps (e.g. Windows/JACK thread
        # preemption): untrusted rate fits must not drive the SRC ratio into
        # a buffer-starving limit cycle.
        Scenario("drift_comp_sched_jitter_rx_jitter1", "clean", duration=10,
                 buffer=256, jitter=1, drift_comp=True,
                 rx_timestamp_jitter_ms=20.0,
                 rx_timestamp_jitter_prob=0.25, expect="drift"),
        # A real outage drains the one-packet cushion.  Recovery must re-prime
        # the full configured target instead of limping through 300+ subsequent
        # underruns while trimming slowly back up.
        Scenario("drift_comp_jitter1_blackout_recovery", "blackout", duration=8,
                 buffer=256, jitter=1, drift_comp=True, expect="stress",
                 thresholds={"max_underruns_after_settle": 2}),
        # A slow sender on a deep buffer: the receiver leaves a shrinking buffer
        # alone, whereas it trims a growing one and would flatten the slope.
        Scenario("drift_measure_tx_minus_500ppm", "clean", duration=10, jitter=8,
                 probe="noise_bw", tx_clock_ppm=-500, expect="drift_measure"),
        Scenario("drift_no_comp_tx_minus_1500ppm", "clean", duration=10,
                 probe="multitone", tx_clock_ppm=-1500, expect="degradation"),
        Scenario("buffer_soak_0ppm", "clean", duration=30,
                 probe="multitone", drift_comp=True, expect="buffer",
                 known_issue="drift-comp/SRC degrades a clean 0 ppm stream"),
        Scenario("buffer_soak_tx_plus_100", "clean", duration=30,
                 tx_clock_ppm=100, drift_comp=True, expect="buffer",
                 known_issue="buffer/SNR drift quality"),
        Scenario("buffer_soak_tx_minus_1500ppm", "clean", duration=30,
                 probe="multitone", tx_clock_ppm=-1500, drift_comp=True,
                 expect="buffer", known_issue="buffer/SNR drift quality"),
        Scenario("buffer_soak_jitter", "lossy", duration=30,
                 rx_clock_ppm=-100, drift_comp=True, expect="diagnose"),
        Scenario("buffer_soak_jitter4", "clean", duration=30, jitter=4,
                 rx_clock_ppm=-100, drift_comp=True, expect="buffer"),
        Scenario("latency_clean_markers", "clean", duration=10,
                 marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0}),
        Scenario("latency_wifi_markers", "wifi", duration=10,
                 marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0}),
        # User-default buffer/jitter matrix.  The telemetry fill bound is a
        # deterministic guard against re-introducing an extra "safety packet"
        # of buffering: steady pre-consume fill is (jitter + 1) * buffer.
        Scenario("latency_clean_256_j2", "clean", duration=8, buffer=256, jitter=2,
                 marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0,
                             "max_median_fill_frames": (2 + 1) * 256 + 64,
                             "min_packet_samples": 100}),
        Scenario("latency_clean_256_j2_drift", "clean", duration=8, buffer=256,
                 jitter=2, drift_comp=True, marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0,
                             "max_median_fill_frames": (2 + 1) * 256 + 64,
                             "min_packet_samples": 100}),
        Scenario("latency_wifi_256_j2", "wifi", duration=8, buffer=256, jitter=2,
                 marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0,
                             "max_median_fill_frames": (2 + 2) * 256 + 64,
                             "min_packet_samples": 100}),
        Scenario("latency_wifi_256_j2_drift", "wifi", duration=8, buffer=256,
                 jitter=2, drift_comp=True, marker_every_ms=500, expect="latency",
                 thresholds={"max_latency_median": 20.0,
                             "max_latency_p95": 40.0,
                             "max_median_fill_frames": (2 + 2) * 256 + 64,
                             "min_packet_samples": 100}),
        # 0 ppm, lossy, buffer 256: catches concealment-length bugs and
        # packet-size imbalance at the MTU boundary without drift-comp hiding
        # or causing buffer growth.
        Scenario("buffer_256_wifi_0ppm", "wifi", duration=8, buffer=256, jitter=2,
                 plc=True, probe="noise_bw", expect="impaired",
                 thresholds={"max_median_fill_frames": (2 + 2) * 256 + 64,
                             "max_abs_buffer_drift_ppm": 150.0,
                             "min_packet_samples": 100}),
        # Non-MTU-divisible blocks: old splitting produced 240+1 and
        # 240+240+1; losing the tiny tail injected a full concealment block.
        Scenario("buffer_241_wifi_0ppm", "wifi", duration=8, buffer=241, jitter=2,
                 plc=True, probe="noise_bw", expect="impaired",
                 thresholds={"max_median_fill_frames": (2 + 2) * 241 + 64,
                             "max_abs_buffer_drift_ppm": 150.0,
                             "min_packet_samples": 100}),
        Scenario("buffer_481_wifi_0ppm", "wifi", duration=8, buffer=481, jitter=2,
                 plc=True, probe="noise_bw", expect="impaired",
                 thresholds={"max_median_fill_frames": (2 + 2) * 481 + 64,
                             "max_abs_buffer_drift_ppm": 150.0,
                             "min_packet_samples": 140}),
        Scenario("lan", "lan", duration=6, expect="clean"),
        Scenario("wifi_no_plc", "wifi", duration=8, probe="noise_bw", expect="control"),
        Scenario("lossy_nofec", "lossy", duration=8, probe="noise_bw", expect="control"),
        Scenario("wifi_fec8", "lossy", duration=8, fec=8, probe="noise_bw", expect="fec"),
        Scenario("reorder_no_features", "reorder", duration=10, probe="noise_bw",
                 expect="reorder",
                 known_issue="non-FEC reordering drops late packets immediately (no reorder hold latency)"),
        Scenario("sender_restart_early", "clean", duration=8,
                 sender_kill_at=1.0, expect="restart",
                 thresholds={"max_restart_dropout_ms": 1000.0}),
        Scenario("congested", "congested", duration=10, plc=True, fec=4,
                 probe="noise_bw", expect="impaired"),
        Scenario("cutoff", "cutoff", duration=12, plc=True, expect="outage"),
        Scenario("chaos_no_features", "chaos", duration=14, expect="outage"),
        Scenario("burst_stress", "bad_wifi", duration=10, plc=True, fec=4,
                 expect="stress"),
        Scenario("chaos_drift", "chaos", duration=14, plc=True, fec=4,
                 drift_comp=True, expect="stress"),
        Scenario("reorder_fec8", "reorder_mild", duration=10, jitter=8,
                 plc=True, fec=8, probe="noise_bw", expect="impaired"),
        Scenario("reorder_stress", "reorder", duration=10, plc=True, fec=4,
                 expect="stress"),
        Scenario("random_cutoffs", "random_cutoff", duration=16, plc=True, fec=4,
                 expect="stress"),
        Scenario("multi_clean_3", "clean", duration=8, receivers=3,
                 jitter=8, marker_every_ms=500, expect="multi"),
        Scenario("multi_mixed_loss_3", "clean", duration=10, receivers=3,
                 receiver_profiles=["clean", "lossy", "wifi"], plc=True,
                 fec=4, jitter=8, probe="noise_bw", expect="multi"),
        Scenario("multi_recovery_3", "clean", duration=12, receivers=3,
                 receiver_kill_index=1, receiver_kill_at=3.0, jitter=8,
                 expect="multi_recovery"),
        Scenario("multi_sender_restart_3", "clean", duration=12, receivers=3,
                 sender_kill_at=3.0, jitter=8, expect="multi_sender_recovery"),
        Scenario("silent_network", "silent", duration=5, expect="silent"),
        Scenario("receiver_restart", "clean", duration=12, receiver_kill_at=3.0,
                 expect="restart"),
        Scenario("receiver_restart_forced_error", "clean", duration=8,
                 receiver_kill_at=2.0, force_second_receiver_fail=True,
                 expect="restart_failure"),
        Scenario("proxy_crash", "clean", duration=12, proxy_kill_at=3.0,
                 expect="restart"),
    ]
    return s


# ---------------------------------------------------------------------------
# Build / ports / process helpers
# ---------------------------------------------------------------------------

def binary_path(name: str) -> Path:
    suffix = ".exe" if os.name == "nt" else ""
    return ROOT / "build" / f"{name}{suffix}"


def build_targets(build_dir: Path, targets: list[str]) -> None:
    cmd = ["cmake", "--build", str(build_dir), "--target", *targets]
    print("+ " + " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def configure_and_build(build_dir: Path) -> None:
    cmd = ["cmake", "-S", str(ROOT), "-B", str(build_dir),
           "-DULLLAS_BUILD_TESTS=ON", "-DCMAKE_BUILD_TYPE=Release"]
    if os.name == "nt" and not (build_dir / "CMakeCache.txt").exists() and shutil.which("mingw32-make"):
        cmd[1:1] = ["-G", "MinGW Makefiles"]
    print("+ " + " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)
    build_targets(build_dir, ["ulllas_test", "ulllas_unit"])


# Parallel scenarios draw from disjoint ranges (set by run_isolated): a port
# that is merely unused right now could be handed to two of them, and Windows
# lets both receivers bind it.
PORTS_PER_SCENARIO = 24
port_range: Optional[Any] = None


def free_port() -> int:
    for port in port_range or ():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                pass
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def channel_list(n: int) -> str:
    return ",".join(str(i) for i in range(n))


def start_proc(cmd: list[str], env: dict[str, str], log_path: Path) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_path, "wb")
    # The streaming processes must not wait for the audio analysis of other
    # scenarios.  (POSIX does not allow raising the priority unprivileged.)
    flags = subprocess.HIGH_PRIORITY_CLASS if os.name == "nt" else 0
    p = subprocess.Popen(cmd, cwd=str(ROOT), env=env, stdout=log, stderr=subprocess.STDOUT,
                         creationflags=flags)
    p._log = log  # type: ignore[attr-defined]
    return p


def wait_for_path(path: Path, timeout: float = 5.0) -> bool:
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        if path.exists():
            return True
        time.sleep(0.02)
    return False


def wait_for_log_text(path: Path, needle: str, timeout: float = 10.0) -> bool:
    """Wait until a helper process has announced startup in its log.

    Python helpers bind their UDP socket before printing the start JSON line;
    waiting for that line avoids losing the sender's first packets when a
    hosted runner is slow to start the helper process.
    """
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        try:
            if needle in path.read_text(encoding="utf-8", errors="replace"):
                return True
        except OSError:
            pass
        time.sleep(0.02)
    return False


def close_proc(p: Optional[subprocess.Popen]) -> None:
    if not p:
        return
    try:
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait(timeout=3)
    except Exception:
        pass
    log = getattr(p, "_log", None)
    if log:
        try:
            log.close()
        except Exception:
            pass


def wait_proc(p: subprocess.Popen, timeout: float, name: str) -> int:
    try:
        return p.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        print(f"  ! {name} did not exit in {timeout:.1f}s; killing", flush=True)
        p.kill()
        return p.wait(timeout=3)


def active_segments(path: Path, min_gap_ms: float = 120.0,
                    min_seg_ms: float = 250.0) -> list[tuple[int, int, int]]:
    """Return (start_frame, end_frame, rate) for runs of non-silent audio."""
    try:
        rate, data = load_wav(path)
    except Exception:
        # A hard-killed receiver can leave a WAV with an incomplete header.
        return []
    if data.size == 0:
        return []
    block = max(1, int(rate * 0.010))
    nblocks = (len(data) + block - 1) // block
    pad = nblocks * block - len(data)
    if pad:
        data = np.pad(data, ((0, pad), (0, 0)))
    r = np.sqrt(np.mean(np.square(data.reshape(nblocks, block, data.shape[1])), axis=1))
    active = np.max(r, axis=1) > 10 ** (-55.0 / 20.0)
    runs: list[tuple[int, int, int]] = []
    i = 0
    gap_blocks = max(1, int(min_gap_ms / 10.0))
    min_blocks = max(1, int(min_seg_ms / 10.0))
    while i < nblocks:
        if not active[i]:
            i += 1
            continue
        j = i
        last = i
        while j < nblocks:
            if active[j]:
                last = j
                j += 1
            elif j - last <= gap_blocks:
                j += 1
            else:
                break
        if last - i + 1 >= min_blocks:
            runs.append((i * block, min(len(data), (last + 1) * block), rate))
        i = j
    return runs


def segment_metrics(wav_path: Path, ref: Path, tones: list[float],
                    case_dir: Path, restart: bool = False) -> list[dict[str, Any]]:
    segments = active_segments(wav_path)
    out: list[dict[str, Any]] = []
    first_start = segments[0][0] if segments else 0
    for idx, (start, end, rate) in enumerate(segments[:8]):
        try:
            _, data = load_wav(wav_path)
            seg = data[start:end]
            seg_path = case_dir / f"segment_{idx}.wav"
            wavfile.write(seg_path, rate, seg.astype(np.float32))
            # For an outage the stream clock keeps running, so a later
            # segment corresponds to a later part of the reference.  For a
            # sender restart the new stream starts at the reference beginning.
            offset = 0.0 if (restart or idx == 0) else (start - first_start) / rate
            m = analyze(ref, seg_path, tones=tones, reference_offset_s=offset)
            m["start_s"] = start / rate
            m["duration_s"] = (end - start) / rate
            out.append(m)
        except Exception as exc:
            out.append({"start_s": start / rate, "error": repr(exc)})
    return out


def tail_rms_dbfs(path: Path, seconds: float = 2.0) -> float:
    """RMS of the last `seconds` of real audio, ignoring trailing zeros."""
    try:
        rate, data = load_wav(path)
        if len(data) == 0:
            return -200.0
        block = max(1, int(rate * 0.01))
        nblocks = (len(data) + block - 1) // block
        pad = nblocks * block - len(data)
        if pad:
            data = np.pad(data, ((0, pad), (0, 0)))
        r = np.sqrt(np.mean(np.square(data.reshape(nblocks, block, data.shape[1])), axis=1))
        active = np.flatnonzero(np.max(r, axis=1) > 10 ** (-60.0 / 20.0))
        end = len(data) if active.size == 0 else (int(active[-1]) + 1) * block
        start = max(0, end - int(rate * seconds))
        tail = data[start:end]
        val = float(np.sqrt(np.mean(np.square(tail)))) if tail.size else 0.0
        return 20.0 * np.log10(max(val, 1e-12))
    except Exception:
        return -200.0


# ---------------------------------------------------------------------------
# Scenario execution
# ---------------------------------------------------------------------------

def run_scenario(bin_path: Path, sc: Scenario, out_dir: Path, ref: Path,
                 tones: list[float]) -> dict[str, Any]:
    case_dir = out_dir / sc.name
    if case_dir.exists():
        shutil.rmtree(case_dir)
    case_dir.mkdir(parents=True, exist_ok=True)

    rx_port = free_port()
    proxy_port = free_port()
    while proxy_port == rx_port:
        proxy_port = free_port()

    recv_wav = case_dir / "received.wav"
    ref_used = ref
    tones_used = tones
    # A scenario may need a different probe, sample rate, channel count or
    # input sample format.  The shared reference only covers the common
    # 48 kHz/stereo/tone case.
    custom_ref = (sc.sample_rate != 48000 or sc.channels != 2
                  or sc.probe != "tones" or sc.input_dtype != "float32")
    if custom_ref:
        ref_used = case_dir / "reference.wav"
        meta = write_probe(ref_used, sc.probe, sc.sample_rate,
                           max(sc.duration + 4, 12), sc.channels,
                           sc.input_dtype)
        tones_used = meta["tones"] if sc.probe == "tones" else None

    analysis_ref = ref_used
    if sc.out_map:
        rate, ref_data = load_wav(ref_used)
        if len(sc.out_map) != sc.channels or sorted(sc.out_map) != list(range(sc.channels)):
            raise ValueError(f"invalid out_map {sc.out_map} for {sc.channels} channels")
        analysis_ref = case_dir / "reference_mapped.wav"
        wavfile.write(analysis_ref, rate, ref_data[:, sc.out_map].astype(np.float32))
        if tones_used:
            tones_used = [tones_used[i] for i in sc.out_map]

    common = {
        "ULLLAS_TEST_WAV_IN": str(ref_used),
        "ULLLAS_TEST_WAV_OUT": str(recv_wav),
        "ULLLAS_TEST_STATS": str(case_dir / "receiver_stats.json"),
        "ULLLAS_TEST_STATS_JSONL": str(case_dir / "receiver_stats.jsonl"),
        "ULLLAS_TEST_AUDIO_STATS": str(case_dir / "receiver_audio.json"),
        "ULLLAS_TEST_VERBOSE": "1",
        "ULLLAS_TEST_SEED": "1234",
    }
    # High-rate telemetry is only needed for diagnostics.  Avoid adding file
    # writes to the callback path on ordinary quick scenarios, especially on
    # slower hosted macOS runners.
    if needs_telemetry(sc):
        common["ULLLAS_TEST_TELEMETRY"] = str(case_dir / "receiver_telemetry.jsonl")
    env_rx = dict(os.environ, **common)
    env_rx["ULLLAS_TEST_DURATION"] = f"{sc.duration + 4.5:.3f}"
    env_rx["ULLLAS_TEST_RX_CLOCK_PPM"] = f"{sc.rx_clock_ppm:.3f}"
    if sc.rx_clock_ramp_ppm_per_s:
        env_rx["ULLLAS_TEST_RX_CLOCK_RAMP_PPM_PER_S"] = f"{sc.rx_clock_ramp_ppm_per_s:.3f}"
    if sc.rx_timestamp_jitter_ms > 0.0:
        env_rx["ULLLAS_TEST_RX_TIMESTAMP_JITTER_MS"] = f"{sc.rx_timestamp_jitter_ms:.3f}"
        env_rx["ULLLAS_TEST_RX_TIMESTAMP_JITTER_PROB"] = f"{sc.rx_timestamp_jitter_prob:.4f}"
    env_rx["ULLLAS_TEST_READY"] = str(case_dir / "receiver.ready")
    env_tx = dict(os.environ, **common)
    env_tx["ULLLAS_TEST_DURATION"] = f"{sc.duration + 2.5:.3f}"
    env_tx["ULLLAS_TEST_TX_CLOCK_PPM"] = f"{sc.tx_clock_ppm:.3f}"
    if sc.tx_clock_ramp_ppm_per_s:
        env_tx["ULLLAS_TEST_TX_CLOCK_RAMP_PPM_PER_S"] = f"{sc.tx_clock_ramp_ppm_per_s:.3f}"
    env_tx["ULLLAS_TEST_WAV_OUT"] = ""
    env_tx["ULLLAS_TEST_STATS"] = str(case_dir / "sender_stats.json")
    env_tx["ULLLAS_TEST_STATS_JSONL"] = str(case_dir / "sender_stats.jsonl")
    env_tx["ULLLAS_TEST_AUDIO_STATS"] = str(case_dir / "sender_audio.json")
    if sc.marker_every_ms > 0:
        env_tx["ULLLAS_TEST_MARKER_EVERY_MS"] = f"{sc.marker_every_ms:.3f}"
        env_tx["ULLLAS_TEST_MARKER_EVENTS"] = str(case_dir / "sender_markers.jsonl")

    rx_cmd = [str(bin_path), "recv", "--backend", "null", "--unicast",
              "--bind", "127.0.0.1", "--port", str(rx_port),
              "--out-channels", channel_list(sc.channels) if not sc.out_map else ",".join(str(x) for x in sc.out_map),
              "--sample-rate", str(sc.sample_rate),
              "--bit-depth", str(sc.rx_bit_depth or sc.bit_depth),
              "--buffer", str(sc.buffer), "--jitter", str(sc.jitter)]
    tx_cmd = [str(bin_path), "send", "--backend", "null", "--unicast",
              "--target", "127.0.0.1", "--port", str(proxy_port),
              "--in-channels", channel_list(sc.channels),
              "--sample-rate", str(sc.sample_rate), "--bit-depth", str(sc.bit_depth),
              "--buffer", str(sc.buffer)]
    if sc.plc:
        rx_cmd.append("--plc")
    if sc.fec:
        rx_cmd += ["--fec", str(sc.fec)]
        tx_cmd += ["--fec", str(sc.fec)]
    if sc.drift_comp:
        rx_cmd.append("--drift-comp")

    proxy_stats = case_dir / "proxy.json"
    proxy_cmd = [sys.executable, str(HERE / "netem_proxy.py"),
                 "--listen", f"127.0.0.1:{proxy_port}",
                 "--forward", f"127.0.0.1:{rx_port}",
                 "--profile", sc.profile,
                 "--duration", f"{sc.duration + 4.0:.3f}",
                 "--stats-json", str(proxy_stats),
                 "--stats-jsonl", str(case_dir / "proxy.jsonl"),
                 "--seed", "1234"]

    print(f"[{sc.name}] profile={sc.profile} {sc.channels}ch/{sc.bit_depth}bit "
          f"buf={sc.buffer} jitter={sc.jitter} plc={int(sc.plc)} fec={sc.fec} "
          f"drift={int(sc.drift_comp)}", flush=True)

    rx = tx = proxy = None
    second_tx = None
    second_rx = None
    second_proxy = None
    t0 = time.perf_counter()
    tx_launch_offset = 0.0
    failures: list[str] = []
    try:
        rx = start_proc(rx_cmd, env_rx, case_dir / "receiver.log")
        if not wait_for_path(case_dir / "receiver.ready"):
            failures.append("receiver did not become ready")
        proxy = start_proc(proxy_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                           case_dir / "proxy.log")
        if not wait_for_log_text(case_dir / "proxy.log", '"event": "start"'):
            failures.append("network emulator did not become ready")
        tx_launch_offset = time.perf_counter() - t0
        tx = start_proc(tx_cmd, env_tx, case_dir / "sender.log")

        if sc.sender_kill_at is not None:
            time.sleep(sc.sender_kill_at)
            print(f"  killing sender at {sc.sender_kill_at:.1f}s (simulated crash)", flush=True)
            tx.kill()
            tx.wait(timeout=3)
            time.sleep(0.5)
            remaining = max(1.0, sc.duration - sc.sender_kill_at)
            env_tx2 = dict(env_tx)
            env_tx2["ULLLAS_TEST_DURATION"] = f"{remaining:.3f}"
            env_tx2["ULLLAS_TEST_STATS"] = str(case_dir / "sender_stats_2.json")
            second_tx = start_proc(tx_cmd, env_tx2, case_dir / "sender_2.log")

        if sc.receiver_kill_at is not None:
            time.sleep(sc.receiver_kill_at)
            print(f"  killing receiver at {sc.receiver_kill_at:.1f}s", flush=True)
            rx.kill()
            rx.wait(timeout=3)
            time.sleep(0.3)
            env_rx2 = dict(env_rx)
            env_rx2["ULLLAS_TEST_WAV_OUT"] = str(case_dir / "received_2.wav")
            env_rx2["ULLLAS_TEST_STATS"] = str(case_dir / "receiver_stats_2.json")
            env_rx2["ULLLAS_TEST_STATS_JSONL"] = str(case_dir / "receiver_stats_2.jsonl")
            if "ULLLAS_TEST_TELEMETRY" in env_rx:
                env_rx2["ULLLAS_TEST_TELEMETRY"] = str(case_dir / "receiver_telemetry_2.jsonl")
            else:
                env_rx2.pop("ULLLAS_TEST_TELEMETRY", None)
            env_rx2["ULLLAS_TEST_AUDIO_STATS"] = str(case_dir / "receiver_audio_2.json")
            env_rx2["ULLLAS_TEST_READY"] = str(case_dir / "receiver_2.ready")
            if sc.force_second_receiver_fail:
                # Deliberately make the restarted receiver fail initialisation.
                env_rx2["ULLLAS_TEST_WAV_OUT"] = str(
                    case_dir / "nonexistent_directory" / "out.wav")
            env_rx2["ULLLAS_TEST_DURATION"] = f"{max(2.0, sc.duration - sc.receiver_kill_at + 3.5):.3f}"
            # The proxy still forwards to the original port; rebinding the
            # receiver to the same port is the realistic recovery path.
            second_rx = start_proc(rx_cmd, env_rx2, case_dir / "receiver_2.log")
            if not wait_for_path(case_dir / "receiver_2.ready"):
                failures.append("restarted receiver did not become ready")

        if sc.proxy_kill_at is not None:
            time.sleep(sc.proxy_kill_at)
            print(f"  killing proxy at {sc.proxy_kill_at:.1f}s", flush=True)
            proxy.kill()
            proxy.wait(timeout=3)
            time.sleep(0.3)
            proxy2_cmd = list(proxy_cmd)
            proxy2_cmd[proxy2_cmd.index("--duration") + 1] = f"{max(2.0, sc.duration - sc.proxy_kill_at + 4.0):.3f}"
            proxy2_cmd[proxy2_cmd.index("--stats-json") + 1] = str(case_dir / "proxy_2.json")
            proxy2_cmd[proxy2_cmd.index("--stats-jsonl") + 1] = str(case_dir / "proxy_2.jsonl")
            second_proxy = start_proc(proxy2_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                                      case_dir / "proxy_2.log")
            if not wait_for_log_text(case_dir / "proxy_2.log", '"event": "start"'):
                failures.append("second network emulator did not become ready")
            proxy = second_proxy

        # Let the processes hit their own duration timers.
        hard_deadline = t0 + sc.duration + 12.0
        def left() -> float:
            return max(2.0, hard_deadline - time.perf_counter())
        if tx:
            rc_tx = wait_proc(tx, left(), "sender")
        else:
            rc_tx = 0
        if second_tx:
            rc_tx2 = wait_proc(second_tx, left(), "sender2")
        else:
            rc_tx2 = 0
        if proxy:
            wait_proc(proxy, left(), "proxy")
        if second_rx:
            rc_rx2 = wait_proc(second_rx, left(), "receiver2")
        else:
            rc_rx2 = 0
        if rx:
            rc_rx = wait_proc(rx, left(), "receiver")
        else:
            rc_rx = 0
        elapsed = time.perf_counter() - t0

        if rc_rx != 0 and sc.receiver_kill_at is None:
            failures.append(f"receiver exited {rc_rx}")
        if sc.receiver_kill_at is not None and rc_rx2 != 0:
            failures.append(f"restarted receiver exited {rc_rx2}")
        if rc_tx != 0 and sc.sender_kill_at is None:
            failures.append(f"sender exited {rc_tx}")
        if sc.sender_kill_at is not None and rc_tx2 != 0:
            failures.append(f"restarted sender exited {rc_tx2}")
        if not recv_wav.exists():
            failures.append("receiver produced no WAV")

        metrics: dict[str, Any] = {}
        stats_path = case_dir / "receiver_stats.json"
        if not stats_path.exists() and sc.receiver_kill_at is None:
            failures.append("receiver produced no stats JSON")
        if recv_wav.exists() and recv_wav.stat().st_size > 44:
            try:
                metrics = analyze(analysis_ref, recv_wav, tones=tones_used,
                                  stats_path=stats_path if stats_path.exists() else None,
                                  proxy_path=proxy_stats if proxy_stats.exists() else None,
                                  plot=(case_dir / "capture.png") if PLOTS else None,
                                  latency_offset_s=tx_launch_offset,
                                  telemetry_path=case_dir / "receiver_telemetry.jsonl",
                                  audio_meta_path=case_dir / "receiver_audio.json",
                                  diagnostics_plot=(case_dir / "diagnostics.png") if PLOTS else None,
                                  marker_events_path=case_dir / "sender_markers.jsonl")
            except Exception as exc:
                metrics = {"ok": False, "grade": "F", "error": f"analysis failed: {exc!r}"}
        else:
            metrics = {"ok": False, "grade": "F", "error": "no usable receiver WAV"}

        metrics["scenario"] = asdict(sc)
        metrics["gate"] = gate_class(sc)
        metrics["elapsed_s"] = elapsed
        metrics["tx_launch_offset_s"] = tx_launch_offset
        metrics["tail_rms_dbfs"] = tail_rms_dbfs(recv_wav) if recv_wav.exists() else -200.0
        if not metrics.get("netem_stats"):
            n = read_json(proxy_stats)
            if n:
                metrics["netem_stats"] = n
        if sc.proxy_kill_at is not None:
            p2 = read_json(case_dir / "proxy_2.json")
            if p2:
                metrics["proxy_2_stats"] = p2

        # Sender statistics are part of the contract: the receiver cannot be
        # blamed for packets the sender failed to emit.
        s1 = read_json(case_dir / "sender_stats.json")
        s2 = read_json(case_dir / "sender_stats_2.json")
        if s1:
            metrics["sender_stats"] = s1
        if s2:
            metrics["sender_stats_2"] = s2
        if s1 or s2:
            agg = {}
            for src in (s1, s2):
                if not src:
                    continue
                for key in ("frames_tx", "packets_tx", "send_errors",
                            "fec_parity_tx"):
                    agg[key] = agg.get(key, 0) + int(src.get(key, 0) or 0)
            metrics["sender_aggregate"] = agg
        if (case_dir / "received_2.wav").exists():
            try:
                m2 = analyze(analysis_ref, case_dir / "received_2.wav", tones=tones_used,
                             stats_path=case_dir / "receiver_stats_2.json"
                             if (case_dir / "receiver_stats_2.json").exists() else None,
                             proxy_path=case_dir / "proxy_2.json"
                             if (case_dir / "proxy_2.json").exists() else None,
                             plot=(case_dir / "capture_2.png") if PLOTS else None,
                             telemetry_path=case_dir / "receiver_telemetry_2.jsonl",
                             audio_meta_path=case_dir / "receiver_audio_2.json")
            except Exception as exc:
                m2 = {"ok": False, "grade": "F", "error": f"analysis failed: {exc!r}"}
            m2["tail_rms_dbfs"] = tail_rms_dbfs(case_dir / "received_2.wav")
            metrics["second_capture"] = m2

        if sc.expect in ("outage", "restart"):
            restart = sc.sender_kill_at is not None
            if recv_wav.exists():
                metrics["segments"] = segment_metrics(recv_wav, analysis_ref, tones_used, case_dir,
                                                      restart=restart)
            if metrics.get("second_capture") and (case_dir / "received_2.wav").exists():
                metrics["second_capture"]["segments"] = segment_metrics(
                    case_dir / "received_2.wav", analysis_ref, tones_used, case_dir,
                    restart=restart)

        passed, reasons = evaluate(sc, metrics, failures)
        metrics["passed"] = passed
        metrics["failure_reasons"] = reasons
        if not passed:
            print("  FAIL: " + "; ".join(reasons), flush=True)
            if os.environ.get("GITHUB_ACTIONS") == "true":
                print(f"::error::{sc.name}: {'; '.join(reasons)}", flush=True)
        elif show_quality_grade(sc):
            print(f"  PASS grade={metrics.get('grade')} "
                  f"segSNR={metrics.get('median_seg_snr_db', 0):.1f}dB "
                  f"dropout={metrics.get('dropout_total_ms', 0):.1f}ms "
                  f"clicks={metrics.get('click_count', 0)}", flush=True)
        else:
            print("  PASS", flush=True)
        return metrics
    finally:
        close_proc(second_rx)
        close_proc(rx)
        close_proc(second_tx)
        close_proc(tx)
        close_proc(second_proxy)
        close_proc(proxy)


def run_multi_scenario(bin_path: Path, sc: Scenario, out_dir: Path, ref: Path,
                       tones: list[float]) -> dict[str, Any]:
    """One sender -> fan-out hub -> N independent receivers/proxies."""
    case_dir = out_dir / sc.name
    if case_dir.exists():
        shutil.rmtree(case_dir)
    case_dir.mkdir(parents=True, exist_ok=True)
    n = max(2, sc.receivers)
    profiles = sc.receiver_profiles or [sc.profile] * n
    while len(profiles) < n:
        profiles.append(sc.profile)

    rx_ports = [free_port() for _ in range(n)]
    proxy_ports = [free_port() for _ in range(n)]
    fanout_port = free_port()
    ref_used = ref
    tones_used = tones
    custom_ref = (sc.sample_rate != 48000 or sc.channels != 2
                  or sc.probe != "tones" or sc.input_dtype != "float32")
    if custom_ref:
        ref_used = case_dir / "reference.wav"
        meta = write_probe(ref_used, sc.probe, sc.sample_rate,
                           max(sc.duration + 4, 12), sc.channels,
                           sc.input_dtype)
        tones_used = meta["tones"] if sc.probe == "tones" else None

    rx_procs: list[Optional[subprocess.Popen]] = [None] * n
    proxy_procs: list[Optional[subprocess.Popen]] = [None] * n
    fanout = sender = sender2 = None
    restart_rx = None
    tx_launch_offset = 0.0
    failures: list[str] = []
    t0 = time.perf_counter()

    def base_env(role: str, idx: int) -> dict[str, str]:
        env = dict(os.environ)
        env.update({"ULLLAS_TEST_WAV_IN": str(ref_used),
                    "ULLLAS_TEST_DURATION": f"{sc.duration + 4.5:.3f}",
                    "ULLLAS_TEST_VERBOSE": "1",
                    "ULLLAS_TEST_SEED": str(1234 + idx),
                    "ULLLAS_TEST_STATS_JSONL": str(case_dir / f"receiver_{idx}.stats.jsonl"),
                    "ULLLAS_TEST_AUDIO_STATS": str(case_dir / f"receiver_{idx}.audio.json"),
                    "ULLLAS_TEST_READY": str(case_dir / f"receiver_{idx}.ready"),
                    "ULLLAS_TEST_RX_CLOCK_PPM": f"{sc.rx_clock_ppm:.3f}"})
        if needs_telemetry(sc):
            env["ULLLAS_TEST_TELEMETRY"] = str(case_dir / f"receiver_{idx}.telemetry.jsonl")
        env["ULLLAS_TEST_WAV_OUT"] = str(case_dir / f"received_{idx}.wav")
        env["ULLLAS_TEST_STATS"] = str(case_dir / f"receiver_{idx}.stats.json")
        return env

    try:
        for i in range(n):
            cmd = [str(bin_path), "recv", "--backend", "null", "--unicast",
                   "--bind", "127.0.0.1", "--port", str(rx_ports[i]),
                   "--out-channels", channel_list(sc.channels),
                   "--sample-rate", str(sc.sample_rate), "--bit-depth", str(sc.bit_depth),
                   "--buffer", str(sc.buffer), "--jitter", str(sc.jitter)]
            if sc.plc: cmd.append("--plc")
            if sc.fec:
                cmd += ["--fec", str(sc.fec)]
            if sc.drift_comp: cmd.append("--drift-comp")
            rx_procs[i] = start_proc(cmd, base_env("rx", i), case_dir / f"receiver_{i}.log")
        for i in range(n):
            if not wait_for_path(case_dir / f"receiver_{i}.ready"):
                failures.append(f"receiver {i} did not become ready")
        time.sleep(0.10)

        for i in range(n):
            pcmd = [sys.executable, str(HERE / "netem_proxy.py"),
                    "--listen", f"127.0.0.1:{proxy_ports[i]}",
                    "--forward", f"127.0.0.1:{rx_ports[i]}",
                    "--profile", profiles[i],
                    "--duration", f"{sc.duration + 4.0:.3f}",
                    "--stats-json", str(case_dir / f"proxy_{i}.json"),
                    "--seed", str(1234 + i)]
            proxy_procs[i] = start_proc(pcmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                                        case_dir / f"proxy_{i}.log")
        for i in range(n):
            if not wait_for_log_text(case_dir / f"proxy_{i}.log", '"event": "start"'):
                failures.append(f"proxy {i} did not become ready")

        fan_cmd = [sys.executable, str(HERE / "fanout_proxy.py"),
                   "--listen", f"127.0.0.1:{fanout_port}",
                   "--duration", f"{sc.duration + 3.0:.3f}",
                   "--stats-json", str(case_dir / "fanout.json")]
        for port in proxy_ports:
            fan_cmd += ["--forward", f"127.0.0.1:{port}"]
        fanout = start_proc(fan_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                            case_dir / "fanout.log")
        if not wait_for_log_text(case_dir / "fanout.log", '"event": "start"'):
            failures.append("fanout hub did not become ready")

        env_tx = dict(os.environ)
        env_tx.update({
            "ULLLAS_TEST_WAV_IN": str(ref_used),
            "ULLLAS_TEST_DURATION": f"{sc.duration + 2.5:.3f}",
            "ULLLAS_TEST_VERBOSE": "1",
            "ULLLAS_TEST_TX_CLOCK_PPM": f"{sc.tx_clock_ppm:.3f}",
            "ULLLAS_TEST_AUDIO_STATS": str(case_dir / "sender_audio.json"),
            "ULLLAS_TEST_STATS": str(case_dir / "sender_stats.json"),
        })
        if sc.marker_every_ms > 0:
            env_tx["ULLLAS_TEST_MARKER_EVERY_MS"] = f"{sc.marker_every_ms:.3f}"
            env_tx["ULLLAS_TEST_MARKER_EVENTS"] = str(case_dir / "sender_markers.jsonl")
        tx_cmd = [str(bin_path), "send", "--backend", "null", "--unicast",
                  "--target", "127.0.0.1", "--port", str(fanout_port),
                  "--in-channels", channel_list(sc.channels),
                  "--sample-rate", str(sc.sample_rate), "--bit-depth", str(sc.bit_depth),
                  "--buffer", str(sc.buffer)]
        if sc.fec:
            tx_cmd += ["--fec", str(sc.fec)]
        tx_launch_offset = time.perf_counter() - t0
        sender = start_proc(tx_cmd, env_tx, case_dir / "sender.log")

        if sc.sender_kill_at is not None:
            time.sleep(sc.sender_kill_at)
            print(f"  killing sender at {sc.sender_kill_at:.1f}s (multi-receiver)", flush=True)
            sender.kill()
            sender.wait(timeout=3)
            time.sleep(0.5)
            env_tx2 = dict(env_tx)
            env_tx2["ULLLAS_TEST_DURATION"] = f"{max(1.0, sc.duration - sc.sender_kill_at):.3f}"
            env_tx2["ULLLAS_TEST_STATS"] = str(case_dir / "sender2_stats.json")
            sender2 = start_proc(tx_cmd, env_tx2, case_dir / "sender2.log")

        if sc.receiver_kill_index is not None and sc.receiver_kill_at is not None:
            time.sleep(sc.receiver_kill_at)
            idx = max(0, min(n - 1, sc.receiver_kill_index))
            print(f"  killing receiver {idx} at {sc.receiver_kill_at:.1f}s", flush=True)
            if rx_procs[idx]:
                rx_procs[idx].kill()
                rx_procs[idx].wait(timeout=3)
            time.sleep(0.3)
            env2 = base_env("rx", idx)
            env2["ULLLAS_TEST_WAV_OUT"] = str(case_dir / f"received_{idx}_restart.wav")
            env2["ULLLAS_TEST_STATS"] = str(case_dir / f"receiver_{idx}_restart.stats.json")
            env2["ULLLAS_TEST_STATS_JSONL"] = str(case_dir / f"receiver_{idx}_restart.stats.jsonl")
            env2["ULLLAS_TEST_TELEMETRY"] = str(case_dir / f"receiver_{idx}_restart.telemetry.jsonl")
            env2["ULLLAS_TEST_READY"] = str(case_dir / f"receiver_{idx}_restart.ready")
            env2["ULLLAS_TEST_DURATION"] = f"{max(2.0, sc.duration - sc.receiver_kill_at + 3.5):.3f}"
            cmd = [str(bin_path), "recv", "--backend", "null", "--unicast",
                   "--bind", "127.0.0.1", "--port", str(rx_ports[idx]),
                   "--out-channels", channel_list(sc.channels),
                   "--sample-rate", str(sc.sample_rate), "--bit-depth", str(sc.bit_depth),
                   "--buffer", str(sc.buffer), "--jitter", str(sc.jitter)]
            if sc.plc: cmd.append("--plc")
            if sc.fec: cmd += ["--fec", str(sc.fec)]
            if sc.drift_comp: cmd.append("--drift-comp")
            restart_rx = start_proc(cmd, env2, case_dir / f"receiver_{idx}_restart.log")
            if not wait_for_path(case_dir / f"receiver_{idx}_restart.ready"):
                failures.append(f"receiver {idx} did not become ready after restart")

        deadline = t0 + sc.duration + 12.0
        def left() -> float:
            return max(2.0, deadline - time.perf_counter())
        if sender:
            rc = wait_proc(sender, left(), "sender")
            if rc != 0 and sc.sender_kill_at is None:
                failures.append(f"sender exited {rc}")
        if sender2:
            rc = wait_proc(sender2, left(), "sender2")
            if rc != 0:
                failures.append(f"restarted sender exited {rc}")
        if restart_rx:
            rc_restart = wait_proc(restart_rx, left(), "restart receiver")
            if rc_restart != 0:
                failures.append(f"restarted receiver exited {rc_restart}")
        for i, p in enumerate(rx_procs):
            if p:
                rc = wait_proc(p, left(), f"receiver {i}")
                if rc != 0 and not (i == sc.receiver_kill_index and sc.receiver_kill_at is not None):
                    failures.append(f"receiver {i} exited {rc}")
        for p in proxy_procs:
            if p: wait_proc(p, left(), "proxy")
        if fanout: wait_proc(fanout, left(), "fanout")

        s1 = read_json(case_dir / "sender_stats.json")
        s2 = read_json(case_dir / "sender2_stats.json")
        sender_agg: dict[str, Any] = {}
        for src in (s1, s2):
            if not src:
                continue
            for key in ("frames_tx", "packets_tx", "send_errors", "fec_parity_tx"):
                sender_agg[key] = sender_agg.get(key, 0) + int(src.get(key, 0) or 0)

        receiver_results = []
        for i in range(n):
            outp = case_dir / (f"received_{i}_restart.wav"
                               if i == sc.receiver_kill_index and
                               (case_dir / f"received_{i}_restart.wav").exists()
                               else f"received_{i}.wav")
            stats = case_dir / (f"receiver_{i}_restart.stats.json"
                                if i == sc.receiver_kill_index and
                                (case_dir / f"receiver_{i}_restart.stats.json").exists()
                                else f"receiver_{i}.stats.json")
            tele = case_dir / (f"receiver_{i}_restart.telemetry.jsonl"
                               if i == sc.receiver_kill_index and
                               (case_dir / f"receiver_{i}_restart.telemetry.jsonl").exists()
                               else f"receiver_{i}.telemetry.jsonl")
            meta = case_dir / f"receiver_{i}.audio.json"
            try:
                m = analyze(ref_used, outp, tones=tones_used,
                            stats_path=stats if stats.exists() else None,
                            proxy_path=case_dir / f"proxy_{i}.json"
                            if (case_dir / f"proxy_{i}.json").exists() else None,
                            telemetry_path=tele if tele.exists() else None,
                            audio_meta_path=meta if meta.exists() else None,
                            marker_events_path=case_dir / "sender_markers.jsonl"
                            if (case_dir / "sender_markers.jsonl").exists() else None,
                            latency_offset_s=tx_launch_offset,
                            diagnostics_plot=(case_dir / f"diagnostics_{i}.png") if PLOTS else None) \
                    if outp.exists() else {"ok": False, "grade": "F", "error": "missing WAV"}
            except Exception as exc:
                m = {"ok": False, "grade": "F", "error": f"analysis failed: {exc!r}"}
            m["receiver_index"] = i
            m["receiver_profile"] = profiles[i]
            m["restarted"] = i == sc.receiver_kill_index
            m["_is_second_capture"] = bool(m["restarted"])
            m["sender_aggregate"] = sender_agg
            m["tail_rms_dbfs"] = tail_rms_dbfs(outp) if outp.exists() else -200.0
            receiver_results.append(m)

        reasons = list(failures)
        marker_expected = max(1, int(sc.duration * 1000.0 / max(1.0, sc.marker_every_ms))) \
            if sc.marker_every_ms > 0 else 0
        if sc.sender_kill_at is not None:
            for i, m in enumerate(receiver_results):
                outp = case_dir / (f"received_{i}_restart.wav"
                                   if i == sc.receiver_kill_index and
                                   (case_dir / f"received_{i}_restart.wav").exists()
                                   else f"received_{i}.wav")
                if outp.exists():
                    m["segments"] = segment_metrics(outp, ref_used, tones_used,
                                                    case_dir, restart=True)
        for i, m in enumerate(receiver_results):
            before = len(reasons)
            _common_checks(sc, m, reasons)
            if sc.sender_kill_at is not None:
                segs = [s for s in m.get("segments", [])
                        if not s.get("error") and s.get("duration_s", 0) >= 0.30]
                usable = [s for s in segs
                          if float(s.get("median_seg_snr_db", -20) or -20) >= 40.0]
                if len(segs) < 2:
                    reasons.append(f"receiver {i} restart did not produce two segments")
                if segs and not usable:
                    reasons.append(f"receiver {i} post-restart segments below 40 dB segSNR")
                if segs and float(segs[-1].get("median_seg_snr_db", -20) or -20) < 40.0:
                    reasons.append(f"receiver {i} final restart segment below 40 dB segSNR")
                quality = None
            elif m.get("restarted"):
                if m.get("best_tail_match", 0.0) < 0.80:
                    reasons.append(f"restarted receiver {i} waveform match "
                                   f"{m.get('best_tail_match', 0):.2f} < 0.80")
                quality = dict(min_seg=20.0, min_p10=5.0, min_snr=8.0,
                               max_drop=100.0, max_clicks=200,
                               max_zeros=100.0, min_aligned=0.85)
            elif profiles[i] == "clean":
                quality = dict(min_seg=60.0, min_p10=40.0, min_snr=35.0,
                               max_drop=10.0, max_clicks=10**9,
                               max_zeros=10.0, min_aligned=0.95)
            else:
                quality = dict(min_seg=20.0, min_p10=5.0, min_snr=8.0,
                               max_drop=100.0, max_clicks=200,
                               max_zeros=100.0, min_aligned=0.85)
            if quality is not None:
                _quality_checks(sc, m, reasons, quality["min_seg"], quality["min_p10"],
                                quality["min_snr"], quality["max_drop"],
                                quality["max_clicks"], quality["max_zeros"],
                                min_aligned=quality["min_aligned"])
            if int(m.get("output_active_end_s", 0) or 0) < (
                    max(1.0, sc.duration - sc.receiver_kill_at - 0.5)
                    if m.get("restarted") and sc.receiver_kill_at is not None
                    else max(1.0, sc.duration - 0.25)):
                reasons.append(f"receiver {i} audio stopped at "
                               f"{m.get('output_active_end_s', 0):.2f}s")
            if marker_expected:
                ml = m.get("marker_latency") or {}
                if not ml.get("marker_latency_available"):
                    reasons.append(f"receiver {i} produced no marker latency")
                else:
                    if ml.get("marker_count", 0) < max(5, int(0.8 * marker_expected)):
                        reasons.append(f"receiver {i} measured only {ml.get('marker_count')} markers")
                    if ml.get("latency_median_ms", 1e9) > 30.0:
                        reasons.append(f"receiver {i} marker median "
                                       f"{ml.get('latency_median_ms'):.1f} ms > 30 ms")
                    if ml.get("latency_p95_ms", 1e9) > 60.0:
                        reasons.append(f"receiver {i} marker p95 "
                                       f"{ml.get('latency_p95_ms'):.1f} ms > 60 ms")
            if len(reasons) == before and not m.get("ok") and sc.sender_kill_at is None:
                reasons.append(f"receiver {i} grade {m.get('grade')}")
        if sc.expect == "multi_recovery":
            killed = [m for m in receiver_results if m.get("restarted")]
            if (not killed or killed[0].get("tail_rms_dbfs", -200) < -50
                    or killed[0].get("best_tail_match", 0.0) < 0.80):
                reasons.append("restarted receiver did not recover")
        if sc.expect == "multi_sender_recovery":
            for i, m in enumerate(receiver_results):
                if m.get("best_tail_match", 0.0) < 0.80:
                    reasons.append(f"receiver {i} did not recover after sender restart")
                if m.get("tail_rms_dbfs", -200) < -50:
                    reasons.append(f"receiver {i} lost audio after sender restart")
        for i, m in enumerate(receiver_results):
            branch = Scenario(**{**asdict(sc), "profile": profiles[i]})
            _netem_checks(branch, m, reasons)
        # Aggregate table values.
        grades = [m for m in receiver_results if m.get("ok")]
        grade_order = {"A": 0, "B": 1, "C": 2, "D": 3, "F": 4}
        worst_grade = max((m.get("grade", "F") for m in receiver_results),
                          key=lambda g: grade_order.get(g, 5), default="F")
        agg = {
            "scenario": asdict(sc),
            "gate": gate_class(sc),
            "multi": True,
            "receiver_results": receiver_results,
            "grade": worst_grade,
            "median_seg_snr_db": min((m.get("median_seg_snr_db", -20) for m in grades), default=-20),
            "dropout_total_ms": max((m.get("dropout_total_ms", 0) for m in receiver_results), default=0),
            "digital_silence_total_ms": max((m.get("digital_silence_total_ms", 0) for m in receiver_results), default=0),
            "click_count": sum(int(m.get("click_count", 0)) for m in receiver_results),
            "latency_ms": sum(float(m.get("marker_latency", {}).get("latency_median_ms", 0) or 0)
                              for m in receiver_results) / max(1, len(receiver_results)),
            "pitch": {"pitch_cents_abs_max": max(
                ((m.get("pitch") or {}).get("pitch_cents_abs_max", 0) or 0)
                for m in receiver_results) if receiver_results else 0},
            "buffer_telemetry": {"empty_after_settle": sum(
                int((m.get("buffer_telemetry") or {}).get("empty_after_settle", 0))
                for m in receiver_results)},
            "marker_latency": {"latency_median_ms": (
                sum(float(m.get("marker_latency", {}).get("latency_median_ms", 0) or 0
                        ) for m in receiver_results) / max(1, len(receiver_results))),
                "latency_p95_ms": (
                    max((m.get("marker_latency", {}).get("latency_p95_ms", 0) or 0)
                        for m in receiver_results) if receiver_results else 0),
                "marker_count": min((m.get("marker_latency", {}).get("marker_count", 0)
                                     for m in receiver_results), default=0)},
            "passed": not reasons,
            "failure_reasons": reasons,
            "elapsed_s": time.perf_counter() - t0,
        }
        if agg["passed"]:
            print(f"  PASS receivers={n}", flush=True)
        else:
            print(f"  FAIL: {'; '.join(reasons)}", flush=True)
            if os.environ.get("GITHUB_ACTIONS") == "true":
                print(f"::error::{sc.name}: {'; '.join(reasons)}", flush=True)
        return agg
    finally:
        close_proc(restart_rx)
        for p in rx_procs: close_proc(p)
        for p in proxy_procs: close_proc(p)
        close_proc(fanout)
        close_proc(sender2)
        close_proc(sender)


def _sender_stats(m: dict[str, Any]) -> dict[str, Any]:
    return m.get("sender_aggregate") or m.get("sender_stats") or {}


def _coverage_floor(sc: Scenario, m: dict[str, Any]) -> float:
    if sc.receiver_kill_at is not None and m is not None and m.get("_is_second_capture"):
        return max(1.0, sc.duration - sc.receiver_kill_at - 0.5)
    return max(1.0, sc.duration - 0.25)


def _telemetry_checks(sc: Scenario, m: dict[str, Any], reasons: list[str],
                      require_target: bool) -> None:
    wants_fill = any(k in sc.thresholds for k in
                     ("max_median_fill_frames", "max_abs_buffer_drift_ppm",
                      "max_empty_after_settle", "max_underruns_after_settle"))
    if not require_target and not wants_fill:
        return
    tm = m.get("buffer_telemetry") or {}
    if not tm.get("telemetry_available"):
        reasons.append("buffer telemetry missing")
        return
    if require_target:
        expected_jitter = sc.jitter
        if 0 < sc.fec >= expected_jitter:
            expected_jitter = sc.fec - 1 + min(expected_jitter, 2)
        expected_target = expected_jitter * sc.buffer
        # Matches the tiny-buffer floor in run_receiver (DRIFT_SRC_TAPS + 2).
        if sc.drift_comp and expected_target < 18:
            expected_target = 18
        actual_target = float(tm.get("target_frames", 0) or 0)
        if abs(actual_target - expected_target) > 0.5:
            reasons.append(f"telemetry target {actual_target:.0f} frames != "
                           f"configured {expected_target} frames")
    limit_fill = sc.thresholds.get("max_median_fill_frames")
    if limit_fill is not None:
        fill = tm.get("median_total_after_settle")
        if fill is None or float(fill) > float(limit_fill):
            reasons.append(f"median buffer fill {fill} > {limit_fill} frames")
    limit_drift = sc.thresholds.get("max_abs_buffer_drift_ppm")
    if limit_drift is not None:
        drift = tm.get("buffer_drift_ppm")
        if drift is None or abs(float(drift)) > float(limit_drift):
            reasons.append(f"buffer drift {drift} ppm > {limit_drift} ppm")
    limit_empty = sc.thresholds.get("max_empty_after_settle")
    if limit_empty is not None:
        empty = int(tm.get("empty_after_settle", 0) or 0)
        if empty > int(limit_empty):
            reasons.append(f"buffer emptied {empty} time(s) after settle > {int(limit_empty)}")
    limit_under = sc.thresholds.get("max_underruns_after_settle")
    if limit_under is not None:
        under = int(tm.get("underruns_after_settle", 0) or 0)
        if under > int(limit_under):
            reasons.append(f"receiver underruns after settle {under} > {int(limit_under)}")


def _common_checks(sc: Scenario, m: dict[str, Any], reasons: list[str]) -> None:
    if sc.expect == "silent":
        return
    stats = m.get("receiver_stats") or {}
    sender = _sender_stats(m)
    if not stats:
        reasons.append("receiver produced no stats")
    if not sender:
        reasons.append("sender produced no stats")
    else:
        if int(sender.get("send_errors", 0) or 0) > 0:
            reasons.append(f"sender send_errors={sender.get('send_errors')}")
        if int(sender.get("packets_tx", 0) or 0) <= 0:
            reasons.append("sender emitted no packets")
    expected = _coverage_floor(sc, m)
    active_end = float(m.get("output_active_end_s", 0.0) or 0.0)
    if active_end + 1e-6 < expected:
        reasons.append(f"audio stopped at {active_end:.2f}s; expected active through {expected:.2f}s")
    if float(m.get("output_duration_s", 0.0) or 0.0) + 1e-6 < expected:
        reasons.append(f"output duration {m.get('output_duration_s')}s < {expected:.2f}s")
    ar = m.get("active_ratio_raw")
    if ar is not None and float(ar) < 0.20:
        reasons.append(f"active audio ratio {float(ar):.3f} < 0.20")


def _quality_checks(sc: Scenario, m: dict[str, Any], reasons: list[str],
                    min_seg: float, min_p10: float, min_snr: float,
                    max_drop_ms: float, max_clicks: int, max_zeros_ms: float,
                    min_aligned: float = 0.9, min_gain_db: float = -3.0,
                    max_gain_db: float = 3.0, use_non_gap_clicks: bool = False) -> None:
    seg = float(m.get("median_seg_snr_db", -20.0) or -20.0)
    p10 = float(m.get("p10_seg_snr_db", -20.0) or -20.0)
    snr = float(m.get("snr_db", -200.0) or -200.0)
    aligned = float(m.get("aligned_segment_fraction", 0.0) or 0.0)
    drop = m.get("dropout_total_ms")
    drop = 1e9 if drop is None else float(drop)
    zeros = m.get("digital_silence_total_ms")
    zeros = 1e9 if zeros is None else float(zeros)
    clicks_v = m.get("click_count_excluding_gaps" if use_non_gap_clicks else "click_count")
    clicks = 10**9 if clicks_v is None else int(clicks_v)
    if seg < min_seg:
        reasons.append(f"segSNR {seg:.1f} < {min_seg:.1f} dB")
    if p10 < min_p10:
        reasons.append(f"p10 segSNR {p10:.1f} < {min_p10:.1f} dB")
    if snr < min_snr:
        reasons.append(f"whole-file SNR {snr:.1f} < {min_snr:.1f} dB")
    if aligned < min_aligned:
        reasons.append(f"aligned fraction {aligned:.3f} < {min_aligned:.3f}")
    if drop > max_drop_ms:
        reasons.append(f"dropout {drop:.1f} ms > {max_drop_ms:.1f} ms")
    if zeros > max_zeros_ms:
        reasons.append(f"digital silence {zeros:.1f} ms > {max_zeros_ms:.1f} ms")
    if clicks > max_clicks:
        reasons.append(f"clicks {clicks} > {max_clicks}")
    if not m.get("ok"):
        reasons.append(f"audio grade {m.get('grade')} ({m.get('error', 'quality too low')})")
    gains = m.get("gain_db") or []
    for i, gain in enumerate(gains):
        if gain is not None and (gain < min_gain_db or gain > max_gain_db):
            reasons.append(f"channel {i} gain {gain:.2f} dB outside [{min_gain_db}, {max_gain_db}]")
            break
    if m.get("channel_swap"):
        reasons.append("channel swap detected")
    clip = float(m.get("clipping_pct", 0.0) or 0.0)
    if clip >= 0.01:
        reasons.append(f"clipping {clip:.2f}%")
    dc = float(m.get("dc_offset", 0.0) or 0.0)
    if abs(dc) > 0.01:
        reasons.append(f"DC offset {dc:.4f}")


def _netem_checks(sc: Scenario, m: dict[str, Any], reasons: list[str]) -> None:
    n = m.get("netem_stats") or {}
    if not n:
        if sc.expect not in ("restart", "stress") or sc.proxy_kill_at is None:
            reasons.append("network emulator produced no stats")
        return
    received = int(n.get("received", 0) or 0)
    sent = int(n.get("sent", 0) or 0)
    duplicated = int(n.get("duplicated", 0) or 0)
    dropped = sum(int(n.get(k, 0) or 0) for k in
                  ("dropped_loss", "dropped_burst", "dropped_blackout",
                   "dropped_outage", "dropped_mute"))
    if received <= 0:
        reasons.append("network emulator received no packets")
    if received and sent + dropped != received + duplicated:
        reasons.append(f"netem accounting mismatch: received={received} sent={sent} "
                       f"dropped={dropped} duplicated={duplicated}")
    if int(n.get("reordered", 0) or 0) > 0 and sc.profile not in ("reorder", "reorder_mild",
                                                                  "bad_wifi", "chaos",
                                                                  "congested"):
        if sc.sender_kill_at is None and sc.proxy_kill_at is None:
            reasons.append(f"unexpected packet reordering in profile {sc.profile}")
    profile = sc.profile
    if profile in ("wifi", "lossy", "congested") and int(n.get("dropped_loss", 0) or 0) <= 0:
        reasons.append(f"profile {profile} dropped no packets")
    if profile in ("bursty", "bad_wifi") and int(n.get("dropped_burst", 0) or 0) <= 0:
        reasons.append(f"profile {profile} produced no burst loss")
    if profile in ("blackout", "cutoff", "random_cutoff") and int(n.get("dropped_outage", 0) or 0) <= 0:
        reasons.append(f"profile {profile} produced no outage")
    if profile == "silent" and int(n.get("dropped_mute", 0) or 0) <= 0:
        reasons.append("silent profile dropped no packets")
    if profile in ("reorder", "reorder_mild") and int(n.get("reordered", 0) or 0) <= 0:
        reasons.append(f"profile {profile} did not reorder any packets")
    if profile == "chaos":
        if sum(int(n.get(k, 0) or 0) for k in
               ("duplicated", "corrupted", "truncated")) <= 0:
            reasons.append("chaos profile produced no duplicate/corruption/truncation event")
    if profile in ("clean", "lan"):
        if (dropped or duplicated or int(n.get("reordered", 0) or 0)) \
                and sc.sender_kill_at is None and sc.proxy_kill_at is None:
            reasons.append("clean profile unexpectedly impaired packets")
    min_pkt = sc.thresholds.get("min_packet_samples")
    if min_pkt is not None:
        actual_min = int(n.get("min_num_samples", 0) or 0)
        if actual_min < int(min_pkt):
            reasons.append(f"netem saw tiny packets: min num_samples {actual_min} "
                           f"< {int(min_pkt)}")


def _fec_checks(sc: Scenario, m: dict[str, Any], reasons: list[str]) -> None:
    if sc.expect != "fec":
        return
    r = m.get("receiver_stats") or {}
    s = _sender_stats(m)
    if int(r.get("fec", 0) or 0) != int(sc.fec):
        reasons.append(f"receiver FEC setting {r.get('fec')} != {sc.fec}")
    if int(r.get("fec_parity_rx", 0) or 0) <= 0:
        reasons.append("receiver saw no FEC parity packets")
    data_sent = max(0, int(s.get("packets_tx", 0) or 0) - int(s.get("fec_parity_tx", 0) or 0))
    data_rx = int(r.get("fec_data_rx", 0) or 0)
    lost = max(0, data_sent - data_rx)
    accounted = int(r.get("recovered", 0) or 0) + int(r.get("packets_lost", 0) or 0)
    if lost > 0 and int(r.get("recovered", 0) or 0) <= 0:
        reasons.append(f"FEC recovered none of {lost} missing data packets")
    if lost > 0 and abs(accounted - lost) > max(5, int(0.10 * lost)):
        reasons.append(f"FEC accounting: lost={lost}, recovered+unrecoverable={accounted}")
    if int(r.get("recovered", 0) or 0) > lost * 2 + 10:
        reasons.append(f"FEC recovered={r.get('recovered')} is implausible for lost={lost}")


def gate_class(sc: Scenario) -> str:
    """Return the reporting class for a scenario."""
    return {
        "clean": "strict",
        "impaired": "strict",
        "plc": "strict",
        "fec": "strict",
        "latency": "strict",
        "outage": "strict",
        "restart": "strict",
        "restart_failure": "harness",
        "reorder": "control",
        "drift": "strict",
        "drift_pitch": "strict",
        "drift_measure": "sensitivity",
        "format_mismatch": "strict",
        "buffer": "strict",
        "degradation": "sensitivity",
        "stress": "smoke",
        "diagnose": "diagnostic",
        "control": "control",
        "silent": "expected",
        "multi": "strict",
        "multi_recovery": "strict",
        "multi_sender_recovery": "strict",
    }.get(sc.expect, "strict")


def show_quality_grade(sc: Scenario) -> bool:
    """Only strict quality scenarios print a letter grade in CI logs."""
    return sc.expect not in ("stress", "outage", "restart", "restart_failure",
                             "diagnose", "control", "reorder", "silent", "degradation",
                             "multi", "multi_recovery", "multi_sender_recovery")


def evaluate(sc: Scenario, m: dict[str, Any], process_failures: list[str]) -> tuple[bool, list[str]]:
    reasons = list(process_failures)
    if sc.expect == "restart_failure":
        observed = any(("restarted receiver" in r or "receiver 2" in r or
                        "no post-restart" in r) for r in reasons)
        return observed, ([] if observed else ["expected restart failure was not observed"])
    if sc.expect == "format_mismatch":
        stats = m.get("receiver_stats") or {}
        if not stats:
            reasons.append("receiver did not report stats")
        if float(m.get("tail_rms_dbfs", -200) or -200) > -60:
            reasons.append("receiver decoded audio despite a format mismatch")
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons
    if sc.receiver_kill_at is not None:
        if not m.get("second_capture"):
            reasons.append("no post-restart receiver capture")
            return False, reasons
        # The first WAV is deliberately truncated by the kill; judge the
        # post-restart capture, labelled so coverage can use its own clock.
        parent = m
        m = m["second_capture"]
        m["_is_second_capture"] = True
        for key in ("sender_stats", "sender_stats_2", "sender_aggregate",
                    "netem_stats", "elapsed_s"):
            if key in parent and key not in m:
                m[key] = parent[key]

    _common_checks(sc, m, reasons)
    _telemetry_checks(sc, m, reasons, require_target=(sc.expect == "latency"))
    stats = m.get("receiver_stats") or {}

    if sc.expect == "latency":
        ml = m.get("marker_latency") or {}
        expected_markers = max(1, int(sc.duration * 1000.0 / max(1.0, sc.marker_every_ms)))
        if not ml.get("marker_latency_available"):
            reasons.append("no marker latency measurements")
        else:
            if ml.get("marker_count", 0) < max(5, int(0.8 * expected_markers)):
                reasons.append(f"only {ml.get('marker_count')} of {expected_markers} markers measured")
            max_med = float(sc.thresholds.get("max_latency_median", 20.0))
            max_p95 = float(sc.thresholds.get("max_latency_p95", 40.0))
            if ml.get("latency_median_ms", 1e9) > max_med:
                reasons.append(f"median marker latency {ml.get('latency_median_ms'):.1f} ms > {max_med:.1f} ms")
            if ml.get("latency_p95_ms", 1e9) > max_p95:
                reasons.append(f"p95 marker latency {ml.get('latency_p95_ms'):.1f} ms > {max_p95:.1f} ms")
        if sc.profile in ("clean", "lan"):
            _quality_checks(sc, m, reasons, 60.0, 40.0, 35.0, 50.0, 10**9, 30.0,
                            min_aligned=0.95)
        else:
            _quality_checks(sc, m, reasons, 20.0, -20.0, -20.0, 150.0, 10**9, 150.0,
                            min_aligned=0.60, min_gain_db=-25.0, max_gain_db=25.0)
        return (not reasons), reasons

    if sc.expect == "silent":
        if not m.get("receiver_stats"):
            reasons.append("receiver did not report stats")
        if m.get("tail_rms_dbfs", 0) > -60:
            reasons.append("silent-network output is unexpectedly loud")
        n = m.get("netem_stats") or {}
        if n and int(n.get("dropped_mute", 0) or 0) <= 0:
            reasons.append("silent profile did not report dropped mute packets")
        return (not reasons), reasons

    if sc.expect == "stress":
        stats = m.get("receiver_stats") or {}
        if not stats or int(stats.get("frames_rx", 0) or 0) <= 0:
            reasons.append("receiver produced no audio frames")
        if m.get("tail_rms_dbfs", -200) < -60:
            reasons.append("receiver did not recover any audio")
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons

    if sc.expect == "diagnose":
        stats = m.get("receiver_stats") or {}
        if not stats:
            reasons.append("receiver did not report stats")
        tm = m.get("buffer_telemetry") or {}
        if not tm.get("telemetry_available"):
            reasons.append("buffer telemetry missing")
        findings = []
        if tm.get("empty_after_settle", 0) > 0:
            findings.append(f"buffer emptied {tm.get('empty_after_settle')} time(s) after settle")
        if tm.get("underruns_after_settle", 0) > 0:
            findings.append(f"{tm.get('underruns_after_settle')} underrun(s) after settle")
        if tm.get("src_starved_after_settle", 0) > 10:
            findings.append(f"SRC starved {tm.get('src_starved_after_settle')} callback(s)")
        m["diagnostic_findings"] = findings
        return (not reasons), reasons

    if sc.expect == "drift_measure":
        expected = float(sc.tx_clock_ppm - sc.rx_clock_ppm)
        measured = m.get("buffer_drift_ppm")
        if measured is None:
            reasons.append("buffer drift measurement missing")
        else:
            tolerance = max(100.0, abs(expected) * 0.35)
            if abs(float(measured) - expected) > tolerance:
                reasons.append(f"measured buffer drift {float(measured):.1f} ppm "
                               f"vs configured {expected:.1f} ppm")
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons

    if sc.expect in ("drift", "drift_pitch", "buffer"):
        stats = m.get("receiver_stats") or {}
        if not stats or int(stats.get("frames_rx", 0) or 0) <= 0:
            reasons.append("receiver produced no audio frames")
        if m.get("tail_rms_dbfs", -200) < -50:
            reasons.append("clock drift lost the stream")
        tm = m.get("buffer_telemetry") or {}
        if not tm.get("telemetry_available"):
            reasons.append("buffer telemetry missing")
        else:
            target = float(tm.get("target_frames", 0) or 0)
            if target > 0:
                if float(tm.get("min_total_after_settle", 0) or 0) < 0.50 * target:
                    reasons.append(f"buffer minimum {tm.get('min_total_after_settle')} < 0.50 target")
                if float(tm.get("p5_total_after_settle", 0) or 0) < 0.70 * target:
                    reasons.append(f"buffer p5 {tm.get('p5_total_after_settle')} < 0.70 target")
            if tm.get("empty_after_settle", 0) > 0:
                reasons.append(f"buffer emptied {tm.get('empty_after_settle')} time(s) after settling")
            if tm.get("underruns_after_settle", 0) > 0:
                reasons.append(f"receiver underruns after settle: {tm.get('underruns_after_settle')}")
            if tm.get("src_starved_after_settle", 0) > 10:
                reasons.append(f"SRC starved after settle: {tm.get('src_starved_after_settle')}")
            if float(tm.get("ratio_peak_to_peak_ppm", 0) or 0) > 3000.0:
                reasons.append(f"SRC ratio swing {tm.get('ratio_peak_to_peak_ppm'):.0f} ppm > 3000")
        pitch = (m.get("pitch") or {}).get("pitch_cents_abs_max")
        if pitch is not None and pitch > 5.0:
            reasons.append(f"pitch bent {pitch:.2f} cents > 5.0")
        if sc.expect in ("drift", "buffer"):
            _quality_checks(sc, m, reasons, 55.0, 35.0, 40.0,
                            25.0 if sc.expect == "buffer" else 50.0, 100, 30.0)
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons

    if sc.expect == "degradation":
        stats = m.get("receiver_stats") or {}
        zero = float(m.get("digital_silence_total_ms", 0) or 0)
        drop = float(m.get("dropout_total_ms", 0) or 0)
        tm = m.get("buffer_telemetry") or {}
        aligned_v = m.get("aligned_segment_fraction")
        aligned_frac = 1.0 if aligned_v is None else float(aligned_v)
        pitch_v = (m.get("pitch") or {}).get("pitch_cents_abs_max")
        pitch = 0.0 if pitch_v is None else float(pitch_v)
        degraded = (drop > 50.0 or zero > 50.0 or int(tm.get("empty_after_settle", 0) or 0) > 0
                    or pitch > 5.0 or aligned_frac < 0.90)
        if not stats:
            reasons.append("receiver did not report stats")
        if not degraded:
            reasons.append("configured degradation did not appear (test is not sensitive)")
        m["degradation_detected"] = bool(degraded)
        return (not reasons), reasons

    if sc.expect in ("outage", "restart"):
        segments = [s for s in m.get("segments", [])
                    if not s.get("error") and s.get("duration_s", 0) >= 0.30]
        if not segments:
            reasons.append("no usable audio segment (stream did not recover)")
        else:
            if m.get("best_tail_match", 0.0) < 0.80:
                reasons.append(f"post-event waveform match {m.get('best_tail_match', 0):.2f} < 0.80")
            if sc.sender_kill_at is not None and len(segments) < 2:
                reasons.append("sender restart did not produce a second audio segment")
        if sc.expect == "outage" and float(m.get("dropout_total_ms", 0)) < 50.0:
            reasons.append("scheduled outage produced no measurable dropout")
        if m.get("tail_rms_dbfs", -200) < -50:
            reasons.append("audio did not recover after event")
        if sc.sender_kill_at is not None:
            max_restart_drop = float(sc.thresholds.get("max_restart_dropout_ms", 1200.0))
            if float(m.get("dropout_total_ms", 0) or 0) > max_restart_drop:
                reasons.append(f"sender restart caused {m.get('dropout_total_ms'):.0f} ms "
                               f"of dropout > {max_restart_drop:.0f} ms")
            if not stats:
                reasons.append("receiver stats missing after sender restart")
        if sc.proxy_kill_at is not None:
            if not m.get("proxy_2_stats"):
                reasons.append("second proxy produced no stats")
            if len(segments) < 2:
                reasons.append("proxy restart did not produce a second audio segment")
        # The post-event audio must be a real copy of the probe, not merely
        # any tonal window.  Require at least one segment with usable SNR.
        usable = [s for s in segments
                  if float(s.get("median_seg_snr_db", -20) or -20) >= 40.0]
        if sc.expect == "restart" and sc.sender_kill_at is not None:
            if segments and float(segments[-1].get("median_seg_snr_db", -20)
                                  or -20) < 40.0:
                reasons.append("final post-restart segment did not reach 40 dB segSNR")
        if segments and not usable and sc.expect == "restart" and sc.receiver_kill_at is None:
            reasons.append("post-event segments did not reach 40 dB segSNR")
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons

    if sc.expect == "control":
        # A deliberately degraded control run.  It is a baseline, not a
        # pass/fail quality gate; keep the process/coverage checks above.
        _netem_checks(sc, m, reasons)
        return (not reasons), reasons

    if sc.expect == "reorder":
        # Non-FEC reordering is handled with zero added latency: gaps are
        # concealed immediately and late packets are dropped.  This is a
        # documented limitation/control gate, not a fidelity pass.
        _netem_checks(sc, m, reasons)
        if int((m.get("receiver_stats") or {}).get("reorders", 0) or 0) <= 0:
            reasons.append("receiver reported no reordered packets")
        return (not reasons), reasons

    # clean / quality / impaired / plc / fec
    stats = m.get("receiver_stats") or {}
    if sc.expect == "clean":
        _quality_checks(sc, m, reasons, 65.0, 40.0, 35.0, 0.5, 0, 0.0,
                        min_aligned=0.96, min_gain_db=-2.5)
        if int(stats.get("packets_lost", 0) or 0) != 0:
            reasons.append(f"packets_lost={stats.get('packets_lost')} on clean network")
        thd = m.get("thd_n_percent")
        if thd is not None and float(thd) > 1.0:
            reasons.append(f"THD+N {thd:.2f}% > 1.0%")
    elif sc.expect == "plc":
        _quality_checks(sc, m, reasons, 20.0, 10.0, 12.0, 20.0, 100, 25.0,
                        min_aligned=0.90, use_non_gap_clicks=True)
        if int(stats.get("plc", 0) or 0) != 1:
            reasons.append("receiver PLC flag is not enabled")
    elif sc.expect == "fec":
        _quality_checks(sc, m, reasons, 40.0, 25.0, 20.0, 20.0, 20, 25.0,
                        min_aligned=0.95)
        _fec_checks(sc, m, reasons)
    elif sc.expect == "impaired":
        _quality_checks(sc, m, reasons, 20.0, 5.0, 8.0,
                        max(50.0, sc.duration * 100.0), 200, 100.0,
                        min_aligned=0.85)
    else:
        _quality_checks(sc, m, reasons, 20.0, 5.0, 5.0,
                        sc.duration * 250.0, 500, 250.0, min_aligned=0.80)
    _netem_checks(sc, m, reasons)
    return (not reasons), reasons


# ---------------------------------------------------------------------------
# Parallel execution
# ---------------------------------------------------------------------------

# compare_feature_pairs() looks at these together.
COMPARED_PAIRS = [("wifi_fec4", "lossy_nofec"), ("wifi_plc", "wifi_no_plc"),
                  ("clean_drift_comp_0ppm", "clean_multitone_24")]


def select_shard(scenarios: list[Scenario], shard: str) -> list[Scenario]:
    """Part K of N ("K/N") of the scenarios, balanced by running time.

    CI spreads the matrix over several machines this way: more scenarios at a
    time on one small hosted runner would disturb each other's timing.
    """
    k, _, n = shard.partition("/")
    if not (k.isdigit() and n.isdigit() and 1 <= int(k) <= int(n)):
        raise ValueError(f"--shard must look like 2/8, not {shard!r}")
    partner = {b: a for a, b in COMPARED_PAIRS}
    names = {s.name for s in scenarios}
    units: dict[str, float] = {}
    for s in scenarios:
        head = partner[s.name] if partner.get(s.name) in names else s.name
        units[head] = units.get(head, 0.0) + s.duration + 5.0 + 2.0 * (s.receivers - 1)
    load = [0.0] * int(n)
    chosen: set[str] = set()
    for name in sorted(units, key=lambda u: (-units[u], u)):
        i = load.index(min(load))
        load[i] += units[name]
        if i == int(k) - 1:
            chosen.add(name)
    return [s for s in scenarios if s.name in chosen
            or (partner.get(s.name) in names and partner[s.name] in chosen)]

def default_jobs() -> int:
    """Scenarios stream in real time and mostly wait, but their paced threads
    must be scheduled on time.  On Windows the test backend sleeps precisely;
    elsewhere sender and receiver spin for the last milliseconds of every
    period and need a hardware thread each, plus one for the emulator."""
    per_scenario = 2 if os.name == "nt" else 3
    return max(1, min(12, (os.cpu_count() or 1) // per_scenario))


# Shared CI machines pause a process for many milliseconds now and then.  Audio
# is lost for good then, whatever the receiver does, so such a run says nothing
# about the product: repeat it.  Only a measured stall counts; a failure without
# one stands.
MAX_ATTEMPTS = 3


def machine_stall_ms(case_dir: Path) -> float:
    """Longest time any process of the scenario was kept from running."""
    worst = 0.0
    for path in list(case_dir.glob("*audio*.json")) + list(case_dir.glob("proxy*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if not isinstance(data, dict):
            continue
        callbacks = float(data.get("callbacks") or 0)
        if callbacks and float(data.get("callback_busy_avg_ms") or 0.0) > \
                0.25 * 1000.0 * float(data.get("wall_s") or 0.0) / callbacks:
            continue  # callbacks are late because our own code is too slow
        worst = max(worst, float(data.get("late_max_ms") or 0.0),
                    float(data.get("max_stall_ms") or 0.0))
    return worst


def run_until_conclusive(runner: Any, bin_path: Path, sc: Scenario, out_dir: Path,
                         ref: Path, tones: list[float]) -> dict[str, Any]:
    tolerated = 0.5 * sc.jitter * sc.buffer / sc.sample_rate * 1000.0
    for attempt in range(1, MAX_ATTEMPTS + 1):
        m = runner(bin_path, sc, out_dir, ref, tones)
        stall = machine_stall_ms(out_dir / sc.name)
        m["attempts"], m["machine_stall_ms"] = attempt, stall
        if m.get("passed") or stall <= tolerated or attempt == MAX_ATTEMPTS:
            break
        print(f"  REPEAT {sc.name}: failed while the machine stalled for {stall:.1f} ms "
              f"(jitter buffer {2 * tolerated:.1f} ms), attempt {attempt}/{MAX_ATTEMPTS}")
        kept = out_dir / f"{sc.name}.stalled-{attempt}"
        shutil.rmtree(kept, ignore_errors=True)
        (out_dir / sc.name).rename(kept)
    return m


def run_isolated(bin_path: Path, sc: Scenario, out_dir: Path, ref: Path,
                 tones: list[float], plots: bool, index: int) -> tuple[dict[str, Any], str]:
    """Run one scenario (in a worker process) and capture what it prints."""
    global PLOTS, port_range
    PLOTS = plots
    first = 20000 + index % 1000 * PORTS_PER_SCENARIO
    port_range = iter(range(first, first + PORTS_PER_SCENARIO))
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        try:
            runner = run_multi_scenario if sc.receivers > 1 else run_scenario
            m = run_until_conclusive(runner, bin_path, sc, out_dir, ref, tones)
        except Exception as exc:
            print(f"  EXCEPTION in {sc.name}: {exc!r}")
            m = {"scenario": asdict(sc), "passed": False,
                 "failure_reasons": [f"exception: {exc!r}"], "grade": "F"}
    return m, log.getvalue()


def run_all(bin_path: Path, scenarios: list[Scenario], out_dir: Path, ref: Path,
            tones: list[float], jobs: int) -> list[dict[str, Any]]:
    """Run scenarios, `jobs` at a time; results keep the given order.

    Processes rather than threads: the audio analysis is CPU-bound Python and
    would delay the process kills and restarts other scenarios time.
    """
    if jobs <= 1:
        results = []
        for i, sc in enumerate(scenarios):
            m, text = run_isolated(bin_path, sc, out_dir, ref, tones, PLOTS, i)
            print(text, end="", flush=True)
            results.append(m)
        return results
    by_index: dict[int, dict[str, Any]] = {}
    # Longest first, so that no long scenario is left running alone at the end.
    order = sorted(range(len(scenarios)),
                   key=lambda i: -(scenarios[i].duration + 3 * scenarios[i].receivers))
    with concurrent.futures.ProcessPoolExecutor(min(jobs, len(scenarios))) as pool:
        futures = {}
        for i in order:
            futures[pool.submit(run_isolated, bin_path, scenarios[i], out_dir, ref,
                                tones, PLOTS, i)] = i
        for fut in concurrent.futures.as_completed(futures):
            by_index[futures[fut]], text = fut.result()
            print(text, end="", flush=True)
    return [by_index[i] for i in range(len(scenarios))]


# ---------------------------------------------------------------------------
# Unit tests and report
# ---------------------------------------------------------------------------

def compare_feature_pairs(results: dict[str, Any]) -> list[str]:
    """Cross-scenario checks: a named feature must beat its control."""
    by_name = {r.get("scenario", {}).get("name"): r for r in results["scenarios"]}
    reasons: list[str] = []
    results["comparisons"] = []

    def add(name: str, passed: bool, detail: str) -> None:
        results["comparisons"].append({"name": name, "passed": passed,
                                       "detail": detail})
        if not passed:
            reasons.append(f"{name}: {detail}")

    fec = by_name.get("wifi_fec4")
    nofec = by_name.get("lossy_nofec")
    if fec and nofec:
        fec_snr = float(fec.get("snr_db", -200) or -200)
        nofec_snr = float(nofec.get("snr_db", -200) or -200)
        recovered = int((fec.get("receiver_stats") or {}).get("recovered", 0) or 0)
        add("fec_vs_nofec",
            recovered > 0 and fec_snr >= nofec_snr + 3.0,
            f"recovered={recovered}, FEC SNR={fec_snr:.1f} dB, "
            f"no-FEC SNR={nofec_snr:.1f} dB")

    plc = by_name.get("wifi_plc")
    noplc = by_name.get("wifi_no_plc")
    if plc and noplc:
        pz = plc.get("digital_silence_total_ms")
        plc_zero = 1e9 if pz is None else float(pz)
        nz = noplc.get("digital_silence_total_ms")
        noplc_zero = 1e9 if nz is None else float(nz)
        plc_snr = float(plc.get("snr_db", -200) or -200)
        noplc_snr = float(noplc.get("snr_db", -200) or -200)
        add("plc_vs_noplc",
            plc_zero <= noplc_zero * 0.8 + 5.0 and plc_snr >= noplc_snr - 3.0,
            f"PLC silence={plc_zero:.1f} ms vs no-PLC={noplc_zero:.1f} ms; "
            f"PLC SNR={plc_snr:.1f} dB vs no-PLC={noplc_snr:.1f} dB")

    drift0 = by_name.get("clean_drift_comp_0ppm")
    cleanref = by_name.get("clean_multitone_24")
    if drift0 and cleanref:
        dsnr = float(drift0.get("median_seg_snr_db", -20) or -20)
        csnr = float(cleanref.get("median_seg_snr_db", -20) or -20)
        results["comparisons"].append({
            "name": "drift_comp_0ppm_transparency",
            "passed": dsnr >= csnr - 10.0,
            "detail": f"0 ppm drift-comp segSNR={dsnr:.1f} dB vs clean={csnr:.1f} dB",
        })

    return reasons


def run_unit(bin_path: Path) -> dict[str, Any]:
    if not bin_path.exists():
        return {"skipped": True, "reason": f"{bin_path} not found"}
    p = subprocess.run([str(bin_path)], cwd=str(ROOT), capture_output=True, text=True, timeout=60)
    return {
        "skipped": False,
        "returncode": p.returncode,
        "stdout": p.stdout.strip(),
        "stderr": p.stderr.strip(),
        "passed": p.returncode == 0,
    }


def write_report(out_dir: Path, results: dict[str, Any]) -> None:
    lines = [
        "# ULLLAS test report",
        "",
        f"- Generated: {results['started']}",
        f"- Platform: `{results['platform']}`",
        f"- Binary: `{results['binary']}`",
        f"- Mode: `{results['mode']}`",
        f"- Strict: {results.get('strict_passed', 0)}/{results.get('strict_total', 0)} passed",
        "",
    ]
    unit = results.get("unit")
    if unit:
        lines += ["## Unit tests", ""]
        if unit.get("skipped"):
            lines.append(f"SKIPPED: {unit.get('reason')}")
        else:
            lines.append(f"`{unit['stdout']}`")
            lines.append("")
            lines.append(f"**{'PASS' if unit.get('passed') else 'FAIL'}**")
        lines.append("")

    lines += ["## Scenarios", "",
              "| Scenario | Gate | Profile | Format | Features | Result | Grade | segSNR dB | p10 dB | aligned | Zeros ms | Dropout ms | Clicks | THD+N % | Drift ppm | Pitch ct | Empty-after-settle | Marker med/p95 ms |",
              "|---|---|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in results["scenarios"]:
        sc = r["scenario"]
        dr = (r.get("second_capture")
              if sc.get("receiver_kill_at") is not None and r.get("second_capture")
              else r)
        feats = []
        if sc["plc"]:
            feats.append("PLC")
        if sc["fec"]:
            feats.append(f"FEC{sc['fec']}")
        if sc["drift_comp"]:
            feats.append("drift")
        if sc["sender_kill_at"] or sc["receiver_kill_at"] or sc["proxy_kill_at"]:
            feats.append("restart")
        result = "PASS" if r.get("passed") else "FAIL"
        lines.append(
            f"| {sc['name']} | {r.get('gate', '-')} | {sc['profile']} | {sc['channels']}ch/{sc['bit_depth']}b | "
            f"{', '.join(feats) or '-'} | {result} | "
            f"{dr.get('grade')} | {fmt(dr.get('median_seg_snr_db'))} | "
            f"{fmt(dr.get('p10_seg_snr_db'))} | {fmt(dr.get('aligned_segment_fraction'), 3)} | "
            f"{fmt(dr.get('digital_silence_total_ms'))} | "
            f"{fmt(dr.get('dropout_total_ms'))} | {fmt(dr.get('click_count'))} | "
            f"{fmt(dr.get('thd_n_percent'))} | {fmt(dr.get('drift_ppm'))} | "
            f"{fmt((dr.get('pitch') or {}).get('pitch_cents_abs_max'))} | "
            f"{fmt((dr.get('buffer_telemetry') or {}).get('empty_after_settle'))} | "
            f"{fmt((dr.get('marker_latency') or {}).get('latency_median_ms'))}/"
            f"{fmt((dr.get('marker_latency') or {}).get('latency_p95_ms'))} |"
        )
    lines += ["", "## Feature comparisons", ""]
    comparisons = results.get("comparisons") or []
    if comparisons:
        for c in comparisons:
            lines.append(f"- {'PASS' if c.get('passed') else 'FAIL'}: "
                         f"**{c.get('name')}** — {c.get('detail')}")
    else:
        lines.append("None (quick mode has no control pairs).")
    lines += ["", "## Details", ""]
    for r in results["scenarios"]:
        sc = r["scenario"]
        result = "PASS" if r.get("passed") else "FAIL"
        lines += [f"### {sc['name']}", "",
                  f"- Result: **{result}**",
                  f"- Grade: {r.get('grade')}"]
        if not r.get("passed") and sc.get("known_issue"):
            lines.append(f"- Product issue context: {sc['known_issue']}")
        if r.get("failure_reasons"):
            lines.append(f"- Reasons: {'; '.join(r['failure_reasons'])}")
        if "machine_stall_ms" in r:
            lines.append(f"- Machine: longest stall {fmt(r['machine_stall_ms'])} ms, "
                         f"attempts {r['attempts']}")
        if r.get("multi"):
            lines.append("")
            lines.append("| Receiver | Profile | Restarted | Grade | segSNR dB | Dropout ms | Clicks | Marker med ms |")
            lines.append("|---:|---|---:|---|---:|---:|---:|---:|")
            for rr in r.get("receiver_results", []):
                ml = rr.get("marker_latency") or {}
                lines.append(f"| {rr.get('receiver_index')} | {rr.get('receiver_profile')} | "
                             f"{'yes' if rr.get('restarted') else 'no'} | {rr.get('grade')} | "
                             f"{fmt(rr.get('median_seg_snr_db'))} | {fmt(rr.get('dropout_total_ms'))} | "
                             f"{fmt(rr.get('click_count'))} | {fmt(ml.get('latency_median_ms'))} |")
            lines.append("")
        am = r.get("audio_meta") or {}
        if am:
            lines.append(f"- Audio clock: configured={fmt(am.get('clock_ppm'))} ppm "
                         f"clock_scale={fmt(am.get('clock_scale'), 9)} "
                         f"effective_rate={fmt(am.get('effective_rate'), 3)} Hz "
                         f"callbacks={am.get('callbacks')}")
            if "callback_busy_avg_ms" in am:
                lines.append(f"- Backend timing: late_avg={fmt(am.get('late_avg_ms'), 3)} ms "
                             f"late_max={fmt(am.get('late_max_ms'), 3)} ms "
                             f"busy_avg={fmt(am.get('callback_busy_avg_ms'), 3)} ms "
                             f"busy_max={fmt(am.get('callback_busy_max_ms'), 3)} ms")
        stats = r.get("receiver_stats") or {}
        if stats:
            lines.append(f"- Receiver: packets={stats.get('packets_rx')} lost={stats.get('packets_lost')} "
                         f"recovered={stats.get('recovered')} dups={stats.get('dups')} "
                         f"reorders={stats.get('reorders')} underruns={stats.get('underruns')} "
                         f"src_starved={stats.get('src_starved')}")
        tm = r.get("buffer_telemetry") or {}
        if tm.get("telemetry_available"):
            lines.append(
                f"- Buffer: settle={fmt(tm.get('settle_s'))} s target={fmt(tm.get('target_frames'), 0)} "
                f"min-after-settle={fmt(tm.get('min_total_after_settle'), 0)} p5={fmt(tm.get('p5_total_after_settle'), 0)} "
                f"empty-after-settle={tm.get('empty_after_settle')} "
                f"underruns-after-settle={tm.get('underruns_after_settle')} "
                f"ratio-pp={fmt(tm.get('ratio_peak_to_peak_ppm'), 1)} ppm")
            for ev in (tm.get("empty_events") or [])[:5]:
                lines.append(f"  - empty at {fmt(ev.get('start_s'), 3)} s for "
                             f"{fmt(ev.get('duration_s'), 3)} s; min={fmt(ev.get('min_total'), 0)} "
                             f"before={fmt(ev.get('max_total_before'), 0)} "
                             f"after={fmt(ev.get('max_total_after'), 0)} frames, "
                             f"ratio={fmt(ev.get('ratio_at_event'), 6)}")
        if r.get("diagnostic_findings"):
            lines.append("- Diagnostic findings: " + "; ".join(r["diagnostic_findings"]))
        ml = r.get("marker_latency") or {}
        if ml.get("marker_latency_available"):
            lines.append(f"- Marker audio latency: n={ml.get('marker_count')} "
                         f"min={fmt(ml.get('latency_min_ms'))} ms "
                         f"median={fmt(ml.get('latency_median_ms'))} ms "
                         f"p95={fmt(ml.get('latency_p95_ms'))} ms "
                         f"max={fmt(ml.get('latency_max_ms'))} ms "
                         f"std={fmt(ml.get('latency_std_ms'))} ms")
            lines.append("- Note: the deliberate latency marker clicks are included in "
                         "the click/SNR numbers above; use the marker latency for this scenario.")
        pitch = r.get("pitch") or {}
        if pitch.get("pitch_available"):
            lines.append(f"- Pitch: median={fmt(pitch.get('pitch_cents_abs_median'), 3)} ct "
                         f"p95={fmt(pitch.get('pitch_cents_abs_p95'), 3)} ct "
                         f"max={fmt(pitch.get('pitch_cents_abs_max'), 3)} ct "
                         f"std={fmt(pitch.get('pitch_cents_std'), 3)} ct")
        netem = r.get("netem_stats") or {}
        if netem:
            lines.append(f"- Network: received={netem.get('received')} sent={netem.get('sent')} "
                         f"loss={netem.get('dropped_loss')} burst={netem.get('dropped_burst')} "
                         f"blackout={netem.get('dropped_blackout')} outage={netem.get('dropped_outage')} "
                         f"dup={netem.get('duplicated')} corrupt={netem.get('corrupted')} "
                         f"trunc={netem.get('truncated')}")
        second = r.get("second_capture")
        if second:
            lines.append(f"- Second capture (after receiver restart): grade={second.get('grade')} "
                         f"segSNR={fmt(second.get('median_seg_snr_db'))} dB")
        if sc.get("expect") == "silent":
            lines.append("- Expected: no stream; pass means the receiver survived without audio.")
        capture = f"- Capture: `{sc['name']}/received.wav`"
        if PLOTS:
            capture += f", plot: `{sc['name']}/capture.png`"
        lines.append(capture)
        lines.append("")
    (out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def fmt(v: Any, nd: int = 2) -> str:
    if v is None:
        return "-"
    if isinstance(v, float):
        if not np.isfinite(v):
            return "-"
        return f"{v:.{nd}f}"
    return str(v)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true", help="small CI-friendly matrix")
    ap.add_argument("--full", action="store_true", help="full matrix")
    ap.add_argument("--scenario", action="append", default=[],
                    help="run only this scenario name (repeatable)")
    ap.add_argument("--shard", default="", metavar="K/N",
                    help="run only part K of N of the matrix (for several CI machines)")
    ap.add_argument("--build", action="store_true", help="configure/build test targets first")
    ap.add_argument("--binary", default="", help="path to ulllas_test")
    ap.add_argument("--out", default=str(TESTS_DIR / "out" / "latest"))
    ap.add_argument("--repeat", type=int, default=1, help="repeat the matrix N times")
    ap.add_argument("--jobs", type=int, default=0,
                    help="scenarios to run at the same time (default: depends on the "
                         "number of CPUs, at most 12; 1 = serial)")
    ap.add_argument("--no-unit", action="store_true")
    ap.add_argument("--fuzz", action="store_true", help="also run the UDP protocol fuzzer")
    ap.add_argument("--fuzz-seconds", type=float, default=10.0)
    ap.add_argument("--no-plots", action="store_true",
                    help="skip PNG generation (faster headless runs)")
    args = ap.parse_args(argv)
    global PLOTS
    PLOTS = not args.no_plots

    if not args.quick and not args.full:
        args.quick = True
    all_scenarios = full_scenarios() if args.full else quick_scenarios()
    if args.scenario:
        wanted = set(args.scenario)
        scenarios = [s for s in all_scenarios if s.name in wanted]
        if not scenarios:
            print(f"no scenarios matched {sorted(wanted)}", file=sys.stderr)
            return 2
    else:
        # Run the whole matrix.  Product defects are real test failures; they
        # are never excluded or downgraded by the runner.
        scenarios = all_scenarios
    if args.shard:
        try:
            scenarios = select_shard(scenarios, args.shard)
        except ValueError as exc:
            print(exc, file=sys.stderr)
            return 2

    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    build_dir = ROOT / "build"

    if args.build:
        configure_and_build(build_dir)
    bin_path = Path(args.binary).resolve() if args.binary else binary_path("ulllas_test")
    if not bin_path.exists():
        print(f"test binary not found: {bin_path}\n"
              f"build it with: cmake -S . -B build -DULLLAS_BUILD_TESTS=ON && "
              f"cmake --build build --target ulllas_test ulllas_unit",
              file=sys.stderr)
        return 2

    started = datetime.now().isoformat(timespec="seconds")
    unit = None if args.no_unit else run_unit(binary_path("ulllas_unit"))
    if unit and not unit.get("skipped") and not unit.get("passed"):
        print("unit tests FAILED", file=sys.stderr)
        print(unit.get("stdout"), file=sys.stderr)
        print(unit.get("stderr"), file=sys.stderr)

    ref = out_dir / "signals" / "probe_stereo.wav"
    meta = write_probe(ref, "tones", 48000, max(s.duration for s in scenarios) + 5, 2)
    tones = meta["tones"]

    results: dict[str, Any] = {
        "started": started,
        "platform": platform.platform(),
        "python": sys.version.split()[0],
        "binary": str(bin_path),
        "mode": "full" if args.full else "quick",
        "unit": unit,
        "scenarios": [],
        "findings": [],
    }

    todo = [Scenario(**{**asdict(sc), "name": sc.name if args.repeat == 1 else f"{sc.name}_r{rep + 1}"})
            for rep in range(max(1, args.repeat)) for sc in scenarios]
    # The quick matrix buffers 340 ms and tolerates a second scenario anywhere.
    jobs = args.jobs if args.jobs > 0 else max(default_jobs(), 1 if args.full else 2)
    print(f"{len(todo)} scenario(s), {min(jobs, len(todo))} at a time", flush=True)
    results["jobs"] = jobs
    results["scenarios"] = run_all(bin_path, todo, out_dir, ref, tones, jobs)

    failures = 0
    for sc, m in zip(todo, results["scenarios"]):
        if not m.get("passed"):
            failures += 1
            results["findings"].append({
                "scenario": sc.name,
                "finding": sc.known_issue or "test failed",
                "reasons": m.get("failure_reasons", []),
            })

    gate_counts: dict[str, dict[str, int]] = {}
    for m in results["scenarios"]:
        gate = m.get("gate") or gate_class(Scenario(**m["scenario"]))
        c = gate_counts.setdefault(gate, {"total": 0, "passed": 0})
        c["total"] += 1
        if m.get("passed"):
            c["passed"] += 1
    results["gate_counts"] = gate_counts
    results["strict_total"] = gate_counts.get("strict", {}).get("total", 0)
    results["strict_passed"] = gate_counts.get("strict", {}).get("passed", 0)

    pair_reasons = compare_feature_pairs(results)
    if pair_reasons:
        failures += len(pair_reasons)
        for reason in pair_reasons:
            results["findings"].append({
                "scenario": "feature-pair-comparison",
                "finding": reason,
                "reasons": [reason],
            })

    if args.fuzz:
        print("[fuzz] running UDP protocol fuzzer", flush=True)
        fuzz_cmd = [sys.executable, str(HERE / "fuzz_udp.py"),
                    "--binary", str(bin_path),
                    "--seconds", str(args.fuzz_seconds),
                    "--out", str(out_dir / "fuzz")]
        p = subprocess.run(fuzz_cmd, cwd=str(ROOT), capture_output=True, text=True)
        results["fuzz"] = {"returncode": p.returncode,
                           "stdout": p.stdout.strip(),
                           "stderr": p.stderr.strip(),
                           "passed": p.returncode == 0}
        if p.returncode != 0:
            failures += 1
        print(p.stdout.strip(), flush=True)

    if unit and unit.get("skipped") and not args.no_unit:
        print(f"unit tests were not built: {unit.get('reason')}", file=sys.stderr)
        failures += 1
        results["findings"].append({
            "scenario": "unit_tests",
            "finding": "unit tests were not built",
            "reasons": [str(unit.get("reason"))],
        })
    elif unit and not unit.get("skipped") and not unit.get("passed"):
        failures += 1
        unit_lines = [
            line for line in
            (unit.get("stdout", "") + "\n" + unit.get("stderr", "")).splitlines()
            if line.strip().startswith(("FAIL", "ERROR", "SUMMARY"))
        ]
        results["findings"].append({
            "scenario": "unit_tests",
            "finding": "unit test failures",
            "reasons": unit_lines or [unit.get("stdout", "").strip()],
        })

    results["finished"] = datetime.now().isoformat(timespec="seconds")
    results["findings_count"] = len(results["findings"])
    results["passed"] = failures == 0
    (out_dir / "results.json").write_text(
        json.dumps(jsonable(results), indent=2, allow_nan=True), encoding="utf-8")
    write_report(out_dir, results)
    if results.get("findings"):
        fl = ["# ULLLAS local findings", "",
              "Product defects exposed by the test suite.", ""]
        for f in results["findings"]:
            fl.append(f"- **{f['scenario']}**: {f['finding']}")
            for reason in f.get("reasons", []):
                fl.append(f"  - {reason}")
        (out_dir / "FINDINGS.md").write_text("\n".join(fl) + "\n", encoding="utf-8")

    print("")
    print(f"results: {out_dir / 'results.json'}")
    print(f"report : {out_dir / 'report.md'}")
    if results["passed"]:
        print(f"overall: PASS ({len(results['scenarios'])}/{len(results['scenarios'])} "
              "scenarios passed)")
    else:
        print(f"overall: FAIL ({failures} failure(s))")
    return 0 if results["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
