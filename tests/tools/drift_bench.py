#!/usr/bin/env python3
"""Deterministic clock-drift stress benchmark.

This runs the real headless sender -> UDP proxy -> receiver pipeline with
simulated sender/receiver clock errors (constant offset, opposite clocks,
thermal ramps, large buffers and jittery links), then reports the stability
metrics that matter for drift compensation:

  * buffer fill drift (ppm and frames over the settled window)
  * min/p5/max fill relative to the steady-state target
  * underruns / empty buffers / SRC starvation after settling
  * SRC ratio ripple (std and peak-to-peak ppm) and slew (ppm/s)
  * pitch wobble (cents std after removing intrinsic clock offset)
  * audio fidelity (segmental SNR, dropouts, clicks)

Run before and after a change against the same scenarios and compare the
JSON summaries.  Existing test-suite gates are not modified or relaxed.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from gen_signals import write_probe  # noqa: E402
from run_suite import Scenario, default_jobs, run_all  # noqa: E402


def bench_scenarios() -> list[Scenario]:
    common = dict(profile="clean", probe="tones", drift_comp=True,
                  expect="diagnose")
    return [
        Scenario("bench_0ppm", duration=8, buffer=128, jitter=2,
                 tx_clock_ppm=0, **common),
        Scenario("bench_tx_p200ppm", duration=10, buffer=128, jitter=2,
                 tx_clock_ppm=200, **common),
        Scenario("bench_tx_m1500ppm", duration=15, buffer=128, jitter=2,
                 tx_clock_ppm=-1500, **common),
        Scenario("bench_rx_p1500ppm", duration=15, buffer=128, jitter=2,
                 rx_clock_ppm=1500, **common),
        Scenario("bench_combined_p3000ppm", duration=25, buffer=128, jitter=2,
                 tx_clock_ppm=1500, rx_clock_ppm=-1500, **common),
        Scenario("bench_combined_m3000ppm", duration=25, buffer=128, jitter=2,
                 tx_clock_ppm=-1500, rx_clock_ppm=1500, **common),
        Scenario("bench_ramp_tx_100pps", duration=15, buffer=128, jitter=2,
                 tx_clock_ramp_ppm_per_s=100, **common),
        Scenario("bench_ramp_combined_100pps", duration=15, buffer=128, jitter=2,
                 tx_clock_ramp_ppm_per_s=50, rx_clock_ramp_ppm_per_s=-50,
                 **common),
        Scenario("bench_largebuf_2048_tx_m1500", duration=20, buffer=2048,
                 jitter=2, tx_clock_ppm=-1500, **common),
        Scenario("bench_soak_30s_tx_p1500", duration=30, buffer=128, jitter=2,
                 tx_clock_ppm=1500, **common),
        Scenario("bench_wifi_tx_p500", duration=12, buffer=128, jitter=2,
                 tx_clock_ppm=500, **{**common, "profile": "wifi"}),
    ]


def _load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.exists():
        return rows
    with path.open() as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return rows


def bench_metrics(result: dict[str, Any], case_dir: Path,
                  sc: Scenario) -> dict[str, Any]:
    tm = result.get("buffer_telemetry") or {}
    rows = _load_jsonl(case_dir / "receiver_telemetry.jsonl")
    scale = float(result.get("sample_rate", 48000))
    started = [r for r in rows if int(r.get("started", 0) or 0) == 1]
    metrics: dict[str, Any] = {
        "median_seg_snr_db": result.get("median_seg_snr_db"),
        "p10_seg_snr_db": result.get("p10_seg_snr_db"),
        "snr_db": result.get("snr_db"),
        "aligned_fraction": result.get("aligned_segment_fraction"),
        "dropout_total_ms": result.get("dropout_total_ms"),
        "digital_silence_total_ms": result.get("digital_silence_total_ms"),
        "click_count": result.get("click_count"),
        "empty_after_settle": tm.get("empty_after_settle"),
        "underruns_after_settle": tm.get("underruns_after_settle"),
        "src_starved_after_settle": tm.get("src_starved_after_settle"),
        "buffer_drift_ppm": tm.get("buffer_drift_ppm"),
        "min_total": tm.get("min_total_after_settle"),
        "p5_total": tm.get("p5_total_after_settle"),
        "median_total": tm.get("median_total_after_settle"),
        "max_total": tm.get("max_total_after_settle"),
        "ratio_pp_ppm": tm.get("ratio_peak_to_peak_ppm"),
        "ratio_max_step_ppm": tm.get("ratio_max_step_ppm"),
        "settle_s": tm.get("settle_s"),
    }

    # Steady-state statistics from raw callback telemetry.  Trim the initial
    # 3 s estimator/ratio acquisition and the final stream drain; both are
    # reported separately by the existing suite metrics above.
    if len(started) > 50:
        target = float(np.median([float(r.get("target", 0.0)) for r in started]))
        nframes = float(np.median([float(r.get("nframes", 0)) for r in started]))
        ideal = target + nframes
        active = [r for r in started if float(r.get("total", 0.0)) > max(1.0, 0.10 * target)]
        active_end = float(active[-1]["t"]) if active else float(started[-1]["t"])
        t0 = float(started[0]["t"])
        steady = [r for r in started
                  if float(r["t"]) >= t0 + 3.0 and float(r["t"]) <= active_end - 0.25]
        low_live = [r for r in started
                    if float(r["t"]) > t0 + 1.0 and float(r["t"]) <= active_end - 0.25
                    and float(r.get("total", 0.0)) < 0.10 * target]
        metrics["live_empty_rows"] = len(low_live)
        if len(steady) > 20:
            t = np.array([float(r["t"]) for r in steady])
            total = np.array([float(r["total"]) for r in steady])
            ratio = np.array([float(r["ratio"]) for r in steady])
            tx = np.array([float(r["tx_rate"]) for r in steady])
            rx = np.array([float(r["rx_rate"]) for r in steady])
            coef = np.polyfit(t, ratio, 1)
            resid = (ratio - (coef[0] * t + coef[1])) * 1e6
            err = total - ideal
            dr = np.diff(ratio) / np.maximum(np.diff(t), 1e-6) * 1e6
            metrics.update({
                "ideal_total": float(ideal),
                "steady_t_s": float(t[-1] - t[0]),
                "buffer_mean_frames": float(np.mean(total)),
                "buffer_center_offset_frames": float(np.mean(total) - ideal),
                "buffer_error_rms_frames": float(np.sqrt(np.mean(err ** 2))),
                "buffer_error_max_abs_frames": float(np.max(np.abs(err))),
                "buffer_range_frames": float(np.max(total) - np.min(total)),
                "buffer_slope_ppm": float(np.polyfit(t, total, 1)[0] / scale * 1e6),
                "ratio_ppm_mean": float((np.mean(ratio) - 1.0) * 1e6),
                "ratio_ppm_median": float((np.median(ratio) - 1.0) * 1e6),
                "ratio_trend_ppm_s": float(coef[0] * 1e6),
                "ratio_ripple_ppm": float(np.std(resid)),
                "ratio_ripple_p95_ppm": float(np.percentile(np.abs(resid), 95)),
                "ratio_slew_abs_p95_ppm_s": float(np.percentile(np.abs(dr), 95)) if dr.size else 0.0,
                "ratio_slew_abs_max_ppm_s": float(np.max(np.abs(dr))) if dr.size else 0.0,
            })
            if sc.tx_clock_ramp_ppm_per_s == 0 and sc.rx_clock_ramp_ppm_per_s == 0:
                # Known constant relative clock error -> required ratio.
                scale_tx = 1.0 - sc.tx_clock_ppm * 1e-6
                scale_rx = 1.0 - sc.rx_clock_ppm * 1e-6
                required = scale_tx / scale_rx
                track_err = (ratio - required) * 1e6
                metrics.update({
                    "required_ratio_ppm": float((required - 1.0) * 1e6),
                    "ratio_tracking_err_mean_ppm": float(np.mean(track_err)),
                    "ratio_tracking_err_rms_ppm": float(np.sqrt(np.mean(track_err ** 2))),
                    "ratio_tracking_err_max_ppm": float(np.max(np.abs(track_err))),
                })
            # Quick sanity: telemetry-estimated rates should agree with ratio.
            req_live = rx / np.maximum(tx, 1e-9)
            metrics["ratio_vs_rate_estimators_rms_ppm"] = float(
                np.sqrt(np.mean(((ratio - req_live) * 1e6) ** 2)))

    pitch = result.get("pitch") or {}
    if pitch.get("pitch_available"):
        series = (pitch.get("pitch_series") or {}).get("cents") or []
        arr = np.array(series, dtype=np.float64)
        metrics["pitch_abs_max_cents"] = pitch.get("pitch_cents_abs_max")
        metrics["pitch_std_cents"] = pitch.get("pitch_cents_std")
        if arr.size:
            flat = arr.reshape(arr.shape[0], -1)
            centered = flat - np.median(flat, axis=0, keepdims=True)
            metrics["pitch_wobble_rms_cents"] = float(np.sqrt(np.mean(centered ** 2)))
            metrics["pitch_wobble_max_cents"] = float(np.max(np.abs(centered)))
    return metrics


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--binary", required=True, help="path to ulllas_test binary")
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--scenario", action="append", default=[],
                    help="run only matching scenario name(s) (repeatable)")
    ap.add_argument("--jobs", type=int, default=0,
                    help="scenarios to run at the same time (default: see run_suite.py)")
    args = ap.parse_args(argv)

    bin_path = Path(args.binary).resolve()
    out_dir = Path(args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    scenarios = bench_scenarios()
    if args.scenario:
        wanted = set(args.scenario)
        scenarios = [s for s in scenarios if s.name in wanted]
        if not scenarios:
            print(f"no benchmark scenarios matched {sorted(wanted)}",
                  file=sys.stderr)
            return 2

    ref = out_dir / "signals" / "probe_stereo.wav"
    meta = write_probe(ref, "tones", 48000,
                       max(s.duration for s in scenarios) + 5, 2)
    tones = meta["tones"]

    report: dict[str, Any] = {"binary": str(bin_path), "scenarios": []}
    failed = 0
    jobs = args.jobs if args.jobs > 0 else default_jobs()
    for sc, m in zip(scenarios, run_all(bin_path, scenarios, out_dir, ref, tones, jobs)):
        bm = bench_metrics(m, out_dir / sc.name, sc)
        bm["name"] = sc.name
        bm["duration_s"] = sc.duration
        # Hard benchmark invariants (independent of the existing suite):
        # the stream must not starve after settling and must not lose audio.
        bad = []
        if int(bm.get("live_empty_rows") or 0) > 0:
            bad.append("buffer emptied")
        if int(bm.get("underruns_after_settle") or 0) > 0:
            bad.append("underruns")
        if int(bm.get("src_starved_after_settle") or 0) > 0:
            bad.append("SRC starved")
        if sc.profile == "clean" and float(bm.get("dropout_total_ms") or 0.0) > 5.0:
            bad.append("dropout")
        bm["stable"] = not bad
        bm["failures"] = bad
        if bad:
            failed += 1
        report["scenarios"].append(bm)
        print(f"  {sc.name}: stable={bm['stable']} "
              f"bufMean={bm.get('buffer_mean_frames'):.1f} "
              f"bufSlope={bm.get('buffer_slope_ppm')} ppm "
              f"ratioRipple={bm.get('ratio_ripple_ppm'):.2f} ppm "
              f"trackRMS={bm.get('ratio_tracking_err_rms_ppm')} ppm "
              f"pitchWobble={bm.get('pitch_wobble_rms_cents'):.3f} ct "
              f"liveEmpty={bm.get('live_empty_rows')} "
              f"underrun={bm.get('underruns_after_settle')}", flush=True)

    with (out_dir / "drift_bench.json").open("w") as f:
        json.dump(report, f, indent=2)
    print(f"\nbenchmark: {len(scenarios) - failed}/{len(scenarios)} stable; "
          f"summary {out_dir / 'drift_bench.json'}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
