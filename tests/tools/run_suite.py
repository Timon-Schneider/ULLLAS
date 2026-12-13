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

from analyze_audio import analyze, jsonable, load_wav, summary  # noqa: E402
from gen_signals import write_probe  # noqa: E402


@dataclass
class Scenario:
    name: str
    profile: str
    duration: float = 6.0
    channels: int = 2
    bit_depth: int = 24
    buffer: int = 128
    jitter: int = 2
    plc: bool = False
    fec: int = 0
    drift_comp: bool = False
    tx_clock_ppm: float = 0.0
    rx_clock_ppm: float = 0.0
    marker_every_ms: float = 0.0
    receivers: int = 1
    receiver_profiles: list[str] = field(default_factory=list)
    receiver_kill_index: Optional[int] = None
    sender_kill_at: Optional[float] = None
    receiver_kill_at: Optional[float] = None
    proxy_kill_at: Optional[float] = None
    expect: str = "clean"
    thresholds: dict[str, float] = field(default_factory=dict)


def quick_scenarios() -> list[Scenario]:
    return [
        Scenario("clean_24", "clean", duration=6, expect="clean"),
        Scenario("clean_16", "clean", duration=6, bit_depth=16, expect="clean"),
        Scenario("wifi_plc", "wifi", duration=8, plc=True, expect="impaired"),
        Scenario("wifi_fec4", "lossy", duration=8, fec=4, expect="impaired"),
        Scenario("bursty_stress", "bursty", duration=10, plc=True, fec=4,
                 expect="stress"),
        Scenario("blackout", "blackout", duration=12, expect="outage"),
        Scenario("chaos", "chaos", duration=14, plc=True, fec=4,
                 expect="outage"),
        Scenario("sender_restart", "clean", duration=12, sender_kill_at=3.0,
                 expect="restart"),
    ]


def full_scenarios() -> list[Scenario]:
    s = list(quick_scenarios())
    s += [
        Scenario("clean_mono_24", "clean", duration=5, channels=1),
        Scenario("clean_32", "clean", duration=5, bit_depth=32),
        Scenario("clean_buffer_256", "clean", duration=5, buffer=256),
        Scenario("clean_jitter_4", "clean", duration=5, jitter=4),
        Scenario("drift_tx_plus_200ppm", "clean", duration=10, tx_clock_ppm=200,
                 drift_comp=False, expect="impaired"),
        Scenario("drift_comp_tx_plus_200ppm", "clean", duration=10,
                 tx_clock_ppm=200, drift_comp=True, expect="drift"),
        Scenario("drift_comp_tx_minus_200ppm", "clean", duration=10,
                 tx_clock_ppm=-200, drift_comp=True, expect="drift"),
        Scenario("drift_comp_rx_plus_200ppm", "clean", duration=10,
                 rx_clock_ppm=200, drift_comp=True, expect="drift"),
        Scenario("drift_comp_rx_minus_200ppm", "clean", duration=10,
                 rx_clock_ppm=-200, drift_comp=True, expect="drift"),
        Scenario("buffer_soak_tx_plus_100", "clean", duration=30,
                 tx_clock_ppm=100, drift_comp=True, expect="buffer"),
        Scenario("buffer_soak_jitter", "lossy", duration=30,
                 rx_clock_ppm=-100, drift_comp=True, expect="diagnose"),
        Scenario("buffer_soak_jitter4", "lossy", duration=30, jitter=4,
                 rx_clock_ppm=-100, drift_comp=True, expect="diagnose"),
        Scenario("latency_clean_markers", "clean", duration=10,
                 marker_every_ms=500, expect="latency"),
        Scenario("latency_wifi_markers", "wifi", duration=10,
                 marker_every_ms=500, expect="latency"),
        Scenario("lan", "lan", duration=6, expect="clean"),
        Scenario("wifi_no_plc", "wifi", duration=8, expect="impaired"),
        Scenario("wifi_fec8", "lossy", duration=8, fec=8, expect="impaired"),
        Scenario("congested", "congested", duration=10, plc=True, fec=4,
                 expect="impaired"),
        Scenario("cutoff", "cutoff", duration=12, plc=True, expect="outage"),
        Scenario("chaos_no_features", "chaos", duration=14, expect="outage"),
        Scenario("burst_stress", "bad_wifi", duration=10, plc=True, fec=4,
                 expect="stress"),
        Scenario("chaos_drift", "chaos", duration=14, plc=True, fec=4,
                 drift_comp=True, expect="stress"),
        Scenario("reorder_fec8", "reorder_mild", duration=10, jitter=8,
                 plc=True, fec=8, expect="impaired"),
        Scenario("reorder_stress", "reorder", duration=10, plc=True, fec=4,
                 expect="stress"),
        Scenario("random_cutoffs", "random_cutoff", duration=16, plc=True, fec=4,
                 expect="stress"),
        Scenario("multi_clean_3", "clean", duration=8, receivers=3,
                 marker_every_ms=500, expect="multi"),
        Scenario("multi_mixed_loss_3", "clean", duration=10, receivers=3,
                 receiver_profiles=["clean", "lossy", "wifi"], plc=True,
                 fec=4, expect="multi"),
        Scenario("multi_recovery_3", "clean", duration=12, receivers=3,
                 receiver_kill_index=1, receiver_kill_at=3.0,
                 expect="multi_recovery"),
        Scenario("multi_sender_restart_3", "clean", duration=12, receivers=3,
                 sender_kill_at=3.0, expect="multi_sender_recovery"),
        Scenario("silent_network", "silent", duration=5, expect="silent"),
        Scenario("receiver_restart", "clean", duration=12, receiver_kill_at=3.0,
                 expect="restart"),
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
           "-DULLLAS_BUILD_TESTS=ON"]
    if os.name == "nt" and not (build_dir / "CMakeCache.txt").exists() and shutil.which("mingw32-make"):
        cmd[1:1] = ["-G", "MinGW Makefiles"]
    print("+ " + " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)
    build_targets(build_dir, ["ulllas_test", "ulllas_unit"])


def free_port() -> int:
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
    p = subprocess.Popen(cmd, cwd=str(ROOT), env=env, stdout=log, stderr=subprocess.STDOUT)
    p._log = log  # type: ignore[attr-defined]
    return p


def wait_for_path(path: Path, timeout: float = 5.0) -> bool:
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        if path.exists():
            return True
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
    if sc.channels != 2:
        ref_used = case_dir / "reference.wav"
        meta = write_probe(ref_used, "tones", 48000, max(sc.duration + 4, 12), sc.channels)
        tones = meta["tones"]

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
    if (sc.drift_comp or sc.marker_every_ms > 0
            or sc.expect in ("drift", "buffer", "diagnose")):
        common["ULLLAS_TEST_TELEMETRY"] = str(case_dir / "receiver_telemetry.jsonl")
    env_rx = dict(os.environ, **common)
    env_rx["ULLLAS_TEST_DURATION"] = f"{sc.duration + 4.5:.3f}"
    env_rx["ULLLAS_TEST_RX_CLOCK_PPM"] = f"{sc.rx_clock_ppm:.3f}"
    env_rx["ULLLAS_TEST_READY"] = str(case_dir / "receiver.ready")
    env_tx = dict(os.environ, **common)
    env_tx["ULLLAS_TEST_DURATION"] = f"{sc.duration + 2.5:.3f}"
    env_tx["ULLLAS_TEST_TX_CLOCK_PPM"] = f"{sc.tx_clock_ppm:.3f}"
    env_tx["ULLLAS_TEST_WAV_OUT"] = ""
    env_tx["ULLLAS_TEST_STATS"] = str(case_dir / "sender_stats.json")
    env_tx["ULLLAS_TEST_STATS_JSONL"] = str(case_dir / "sender_stats.jsonl")
    env_tx["ULLLAS_TEST_AUDIO_STATS"] = str(case_dir / "sender_audio.json")
    if sc.marker_every_ms > 0:
        env_tx["ULLLAS_TEST_MARKER_EVERY_MS"] = f"{sc.marker_every_ms:.3f}"
        env_tx["ULLLAS_TEST_MARKER_EVENTS"] = str(case_dir / "sender_markers.jsonl")

    rx_cmd = [str(bin_path), "recv", "--backend", "null", "--unicast",
              "--bind", "127.0.0.1", "--port", str(rx_port),
              "--out-channels", channel_list(sc.channels),
              "--sample-rate", "48000", "--bit-depth", str(sc.bit_depth),
              "--buffer", str(sc.buffer), "--jitter", str(sc.jitter)]
    tx_cmd = [str(bin_path), "send", "--backend", "null", "--unicast",
              "--target", "127.0.0.1", "--port", str(proxy_port),
              "--in-channels", channel_list(sc.channels),
              "--sample-rate", "48000", "--bit-depth", str(sc.bit_depth),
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
    t0 = time.perf_counter()
    tx_launch_offset = 0.0
    failures: list[str] = []
    try:
        rx = start_proc(rx_cmd, env_rx, case_dir / "receiver.log")
        if not wait_for_path(case_dir / "receiver.ready"):
            failures.append("receiver did not become ready")
        proxy = start_proc(proxy_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                           case_dir / "proxy.log")
        time.sleep(0.20)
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
            env_rx2["ULLLAS_TEST_DURATION"] = f"{max(2.0, sc.duration - sc.receiver_kill_at + 3.5):.3f}"
            # The proxy still forwards to the original port; rebinding the
            # receiver to the same port is the realistic recovery path.
            second_rx = start_proc(rx_cmd, env_rx2, case_dir / "receiver_2.log")
            wait_for_path(case_dir / "receiver_2.ready")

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
            proxy = start_proc(proxy2_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                               case_dir / "proxy_2.log")

        # Let the processes hit their own duration timers.
        hard_deadline = t0 + sc.duration + 12.0
        def left() -> float:
            return max(2.0, hard_deadline - time.perf_counter())
        if tx:
            rc_tx = wait_proc(tx, left(), "sender")
        else:
            rc_tx = 0
        if second_tx:
            wait_proc(second_tx, left(), "sender2")
        if proxy:
            wait_proc(proxy, left(), "proxy")
        if second_rx:
            wait_proc(second_rx, left(), "receiver2")
        if rx:
            rc_rx = wait_proc(rx, left(), "receiver")
        else:
            rc_rx = 0
        elapsed = time.perf_counter() - t0

        if rc_rx != 0 and sc.receiver_kill_at is None:
            failures.append(f"receiver exited {rc_rx}")
        if rc_tx != 0 and sc.sender_kill_at is None:
            failures.append(f"sender exited {rc_tx}")
        if not recv_wav.exists():
            failures.append("receiver produced no WAV")

        metrics: dict[str, Any] = {}
        stats_path = case_dir / "receiver_stats.json"
        if not stats_path.exists() and sc.receiver_kill_at is None:
            failures.append("receiver produced no stats JSON")
        if recv_wav.exists() and recv_wav.stat().st_size > 44:
            try:
                metrics = analyze(ref_used, recv_wav, tones=tones,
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
        metrics["elapsed_s"] = elapsed
        metrics["tail_rms_dbfs"] = tail_rms_dbfs(recv_wav) if recv_wav.exists() else -200.0
        if (case_dir / "received_2.wav").exists():
            try:
                m2 = analyze(ref_used, case_dir / "received_2.wav", tones=tones,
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
                metrics["segments"] = segment_metrics(recv_wav, ref_used, tones, case_dir,
                                                      restart=restart)
            if metrics.get("second_capture") and (case_dir / "received_2.wav").exists():
                metrics["second_capture"]["segments"] = segment_metrics(
                    case_dir / "received_2.wav", ref_used, tones, case_dir,
                    restart=restart)

        passed, reasons = evaluate(sc, metrics, failures)
        metrics["passed"] = passed
        metrics["failure_reasons"] = reasons
        if reasons:
            print("  FAIL: " + "; ".join(reasons), flush=True)
        else:
            print(f"  PASS grade={metrics.get('grade')} "
                  f"segSNR={metrics.get('median_seg_snr_db', 0):.1f}dB "
                  f"dropout={metrics.get('dropout_total_ms', 0):.1f}ms "
                  f"clicks={metrics.get('click_count', 0)}", flush=True)
        return metrics
    finally:
        close_proc(second_rx)
        close_proc(rx)
        close_proc(second_tx)
        close_proc(tx)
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
    if sc.channels != 2:
        ref_used = case_dir / "reference.wav"
        meta = write_probe(ref_used, "tones", 48000, max(sc.duration + 4, 12), sc.channels)
        tones = meta["tones"]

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
        if (sc.drift_comp or sc.marker_every_ms > 0
                or sc.expect in ("drift", "buffer", "diagnose")):
            env["ULLLAS_TEST_TELEMETRY"] = str(case_dir / f"receiver_{idx}.telemetry.jsonl")
        env["ULLLAS_TEST_WAV_OUT"] = str(case_dir / f"received_{idx}.wav")
        env["ULLLAS_TEST_STATS"] = str(case_dir / f"receiver_{idx}.stats.json")
        return env

    try:
        for i in range(n):
            cmd = [str(bin_path), "recv", "--backend", "null", "--unicast",
                   "--bind", "127.0.0.1", "--port", str(rx_ports[i]),
                   "--out-channels", channel_list(sc.channels),
                   "--sample-rate", "48000", "--bit-depth", str(sc.bit_depth),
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
        time.sleep(0.2)

        fan_cmd = [sys.executable, str(HERE / "fanout_proxy.py"),
                   "--listen", f"127.0.0.1:{fanout_port}",
                   "--duration", f"{sc.duration + 3.0:.3f}",
                   "--stats-json", str(case_dir / "fanout.json")]
        for port in proxy_ports:
            fan_cmd += ["--forward", f"127.0.0.1:{port}"]
        fanout = start_proc(fan_cmd, dict(os.environ, PYTHONUNBUFFERED="1"),
                            case_dir / "fanout.log")
        time.sleep(0.15)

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
                  "--sample-rate", "48000", "--bit-depth", str(sc.bit_depth),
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
                   "--sample-rate", "48000", "--bit-depth", str(sc.bit_depth),
                   "--buffer", str(sc.buffer), "--jitter", str(sc.jitter)]
            if sc.plc: cmd.append("--plc")
            if sc.fec: cmd += ["--fec", str(sc.fec)]
            if sc.drift_comp: cmd.append("--drift-comp")
            restart_rx = start_proc(cmd, env2, case_dir / f"receiver_{idx}_restart.log")
            wait_for_path(case_dir / f"receiver_{idx}_restart.ready")

        deadline = t0 + sc.duration + 12.0
        def left() -> float:
            return max(2.0, deadline - time.perf_counter())
        if sender: wait_proc(sender, left(), "sender")
        if sender2: wait_proc(sender2, left(), "sender2")
        if restart_rx: wait_proc(restart_rx, left(), "restart receiver")
        for p in rx_procs:
            if p: wait_proc(p, left(), f"receiver {rx_procs.index(p)}")
        for p in proxy_procs:
            if p: wait_proc(p, left(), "proxy")
        if fanout: wait_proc(fanout, left(), "fanout")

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
                m = analyze(ref_used, outp, tones=tones,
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
            m["tail_rms_dbfs"] = tail_rms_dbfs(outp) if outp.exists() else -200.0
            receiver_results.append(m)

        reasons = list(failures)
        for i, m in enumerate(receiver_results):
            if not m.get("ok") and sc.expect not in ("multi_recovery",
                                                      "multi_sender_recovery"):
                reasons.append(f"receiver {i} grade {m.get('grade')}")
            if m.get("tail_rms_dbfs", -200) < -50:
                reasons.append(f"receiver {i} lost audio")
            if m.get("marker_latency", {}).get("marker_latency_available"):
                pass
        if sc.expect == "multi_recovery":
            killed = [m for m in receiver_results if m.get("restarted")]
            if (not killed or killed[0].get("tail_rms_dbfs", -200) < -50
                    or killed[0].get("best_tail_match", 0.0) < 0.80):
                reasons.append("restarted receiver did not recover")
            for i, m in enumerate(receiver_results):
                if i != sc.receiver_kill_index and not m.get("ok"):
                    reasons.append(f"unrestarted receiver {i} was affected")
        if sc.expect == "multi_sender_recovery":
            for i, m in enumerate(receiver_results):
                if m.get("best_tail_match", 0.0) < 0.80:
                    reasons.append(f"receiver {i} did not recover after sender restart")
                if m.get("tail_rms_dbfs", -200) < -50:
                    reasons.append(f"receiver {i} lost audio after sender restart")
        # Aggregate table values.
        grades = [m for m in receiver_results if m.get("ok")]
        agg = {
            "scenario": asdict(sc),
            "multi": True,
            "receiver_results": receiver_results,
            "grade": min((m.get("grade", "F") for m in receiver_results), default="F"),
            "median_seg_snr_db": min((m.get("median_seg_snr_db", -20) for m in grades), default=-20),
            "dropout_total_ms": max((m.get("dropout_total_ms", 0) for m in receiver_results), default=0),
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
        print(f"  {'PASS' if agg['passed'] else 'FAIL'} receivers={n} "
              f"grades={[m.get('grade') for m in receiver_results]}", flush=True)
        return agg
    finally:
        close_proc(restart_rx)
        for p in rx_procs: close_proc(p)
        for p in proxy_procs: close_proc(p)
        close_proc(fanout)
        close_proc(sender2)
        close_proc(sender)


def evaluate(sc: Scenario, m: dict[str, Any], process_failures: list[str]) -> tuple[bool, list[str]]:
    reasons = list(process_failures)
    # When the receiver itself is restarted, the first WAV is deliberately
    # truncated by the kill; judge the post-restart capture instead.
    if sc.receiver_kill_at is not None and m.get("second_capture"):
        m = m["second_capture"]
    if sc.expect == "latency":
        ml = m.get("marker_latency") or {}
        if not ml.get("marker_latency_available"):
            reasons.append("no marker latency measurements")
        else:
            if ml.get("marker_count", 0) < 5:
                reasons.append(f"only {ml.get('marker_count')} markers measured")
            if ml.get("latency_median_ms", 1e9) > 150.0:
                reasons.append(f"median audio latency {ml.get('latency_median_ms'):.1f} ms > 150 ms")
            if ml.get("latency_p95_ms", 1e9) > 250.0:
                reasons.append(f"p95 audio latency {ml.get('latency_p95_ms'):.1f} ms > 250 ms")
        return (not reasons), reasons

    if sc.expect == "silent":
        # No stream is expected.  The only requirement is that the receiver
        # survives, emits silence and does not spin/crash.
        if not m.get("receiver_stats"):
            reasons.append("receiver did not report stats")
        if m.get("tail_rms_dbfs", 0) > -60:
            reasons.append("silent-network output is unexpectedly loud")
        return (not reasons), reasons

    if sc.expect == "stress":
        # Extreme loss/bursts: pass criteria are survival and recovery, not
        # fidelity.  The report still carries the objective quality numbers.
        stats = m.get("receiver_stats", {})
        if not stats or stats.get("frames_rx", 0) <= 0:
            reasons.append("receiver produced no audio frames")
        if m.get("tail_rms_dbfs", -200) < -60:
            reasons.append("receiver did not recover any audio")
        return (not reasons), reasons

    if sc.expect == "diagnose":
        # Diagnostic scenario: always report what happened (including buffer
        # empty events) without failing the matrix.  Use expect="buffer" for
        # a hard regression gate.
        stats = m.get("receiver_stats", {})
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

    if sc.expect in ("drift", "buffer"):
        stats = m.get("receiver_stats", {})
        if not stats or stats.get("frames_rx", 0) <= 0:
            reasons.append("receiver produced no audio frames")
        if m.get("dropout_total_ms", 1e9) > 100.0:
            reasons.append("clock drift caused a dropout")
        if m.get("tail_rms_dbfs", -200) < -50:
            reasons.append("clock drift lost the stream")
        tm = m.get("buffer_telemetry") or {}
        if sc.expect == "buffer":
            if not tm.get("telemetry_available"):
                reasons.append("buffer telemetry missing")
            else:
                if tm.get("empty_after_settle", 1) > 0:
                    reasons.append(f"buffer emptied {tm.get('empty_after_settle')} time(s) after settling")
                if tm.get("underruns_after_settle", 0) > 0:
                    reasons.append(f"receiver underruns after settle: {tm.get('underruns_after_settle')}")
                if tm.get("src_starved_after_settle", 0) > 10:
                    reasons.append(f"SRC starved after settle: {tm.get('src_starved_after_settle')}")
                pitch = (m.get("pitch") or {}).get("pitch_cents_abs_max")
                if pitch is not None and pitch > 20.0:
                    reasons.append(f"pitch bent {pitch:.1f} cents")
        return (not reasons), reasons

    stats = m.get("receiver_stats", {})
    underruns = stats.get("underruns", 0)
    min_seg = sc.thresholds.get("min_seg_snr", 35.0 if sc.expect == "clean" else 12.0)
    max_drop = sc.thresholds.get("max_dropout_ms",
                                 80.0 if sc.expect == "clean" else sc.duration * 1000.0 * 0.65)
    max_clicks = sc.thresholds.get("max_clicks", 4 if sc.expect == "clean" else 2000)
    drop = m.get("dropout_total_ms", 1e9)
    clicks = m.get("click_count", 1e9)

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
        if sc.expect == "outage" and drop < 50.0:
            reasons.append("scheduled outage produced no measurable dropout")
        if m.get("tail_rms_dbfs", -200) < -50:
            reasons.append("audio did not recover after event")
        if sc.sender_kill_at is not None and not stats:
            reasons.append("receiver stats missing after sender restart")
        return (not reasons), reasons

    if not m.get("ok"):
        reasons.append(f"audio grade {m.get('grade')} ({m.get('error', 'quality too low')})")
    seg = m.get("median_seg_snr_db", -20.0)
    if seg < min_seg:
        reasons.append(f"segSNR {seg:.1f} < {min_seg:.1f} dB")
    if drop > max_drop:
        reasons.append(f"dropout {drop:.0f} ms > {max_drop:.0f} ms")
    if clicks > max_clicks:
        reasons.append(f"clicks {clicks} > {max_clicks}")
    if sc.expect == "clean":
        # The receiver deliberately outlives the sender so it can flush its
        # own duration timer; callbacks after the stream ends count as
        # underruns/starvation and are not a quality failure.  Audio metrics
        # (dropouts, clicks, SNR) already cover the live part.
        if stats.get("packets_lost", 0) not in (0, None):
            reasons.append(f"packets_lost={stats.get('packets_lost')} on clean network")
    return (not reasons), reasons


# ---------------------------------------------------------------------------
# Unit tests and report
# ---------------------------------------------------------------------------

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
              "| Scenario | Profile | Format | Features | Result | Grade | segSNR dB | Dropout ms | Clicks | THD+N % | Latency ms | Drift ppm | Pitch ct | Empty-after-settle | Marker med/p95 ms |",
              "|---|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in results["scenarios"]:
        sc = r["scenario"]
        feats = []
        if sc["plc"]:
            feats.append("PLC")
        if sc["fec"]:
            feats.append(f"FEC{sc['fec']}")
        if sc["drift_comp"]:
            feats.append("drift")
        if sc["sender_kill_at"] or sc["receiver_kill_at"] or sc["proxy_kill_at"]:
            feats.append("restart")
        lines.append(
            f"| {sc['name']} | {sc['profile']} | {sc['channels']}ch/{sc['bit_depth']}b | "
            f"{', '.join(feats) or '-'} | {'PASS' if r.get('passed') else 'FAIL'} | "
            f"{r.get('grade')} | {fmt(r.get('median_seg_snr_db'))} | "
            f"{fmt(r.get('dropout_total_ms'))} | {fmt(r.get('click_count'))} | "
            f"{fmt(r.get('thd_n_percent'))} | {fmt(r.get('latency_ms'))} | "
            f"{fmt(r.get('drift_ppm'))} | "
            f"{fmt((r.get('pitch') or {}).get('pitch_cents_abs_max'))} | "
            f"{fmt((r.get('buffer_telemetry') or {}).get('empty_after_settle'))} | "
            f"{fmt((r.get('marker_latency') or {}).get('latency_median_ms'))}/"
            f"{fmt((r.get('marker_latency') or {}).get('latency_p95_ms'))} |"
        )
    lines += ["", "## Details", ""]
    for r in results["scenarios"]:
        sc = r["scenario"]
        lines += [f"### {sc['name']}", "",
                  f"- Result: **{'PASS' if r.get('passed') else 'FAIL'}**",
                  f"- Grade: {r.get('grade')}"]
        if r.get("failure_reasons"):
            lines.append(f"- Reasons: {'; '.join(r['failure_reasons'])}")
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
    ap.add_argument("--build", action="store_true", help="configure/build test targets first")
    ap.add_argument("--binary", default="", help="path to ulllas_test")
    ap.add_argument("--out", default=str(TESTS_DIR / "out" / "latest"))
    ap.add_argument("--repeat", type=int, default=1, help="repeat the matrix N times")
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
    scenarios = full_scenarios() if args.full else quick_scenarios()
    if args.scenario:
        wanted = set(args.scenario)
        scenarios = [s for s in scenarios if s.name in wanted]
        if not scenarios:
            print(f"no scenarios matched {sorted(wanted)}", file=sys.stderr)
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
    }

    failures = 0
    for rep in range(max(1, args.repeat)):
        for sc in scenarios:
            name = sc.name if args.repeat == 1 else f"{sc.name}_r{rep + 1}"
            sc2 = Scenario(**{**asdict(sc), "name": name})
            try:
                if sc2.receivers > 1:
                    m = run_multi_scenario(bin_path, sc2, out_dir, ref, tones)
                else:
                    m = run_scenario(bin_path, sc2, out_dir, ref, tones)
            except Exception as exc:
                print(f"  EXCEPTION in {name}: {exc!r}", flush=True)
                m = {"scenario": asdict(sc2), "passed": False,
                     "failure_reasons": [f"exception: {exc!r}"], "grade": "F"}
            results["scenarios"].append(m)
            if not m.get("passed"):
                failures += 1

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

    if unit and not unit.get("skipped") and not unit.get("passed"):
        failures += 1

    results["finished"] = datetime.now().isoformat(timespec="seconds")
    results["passed"] = failures == 0 and not (
        unit and not unit.get("skipped") and not unit.get("passed"))
    (out_dir / "results.json").write_text(
        json.dumps(jsonable(results), indent=2, allow_nan=True), encoding="utf-8")
    write_report(out_dir, results)

    print("")
    print(f"results: {out_dir / 'results.json'}")
    print(f"report : {out_dir / 'report.md'}")
    print(f"overall: {'PASS' if results['passed'] else 'FAIL'} ({failures} failing scenario(s))")
    return 0 if results["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
