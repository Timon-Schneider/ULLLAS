#!/usr/bin/env python3
"""Self-tests for the audio test oracle.

These tests answer a different question from the end-to-end suite: *would the
suite notice if the receiver output were wrong?*  A clean synthetic capture is
mutated with known defects and `analyze()`/`evaluate()` must reject each one.

Run with:
    python -m unittest discover -s tests/tools -p "test_*.py" -v
"""

from __future__ import annotations

import json
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.io import wavfile

import run_suite as rs
from analyze_audio import analyze, analyze_buffer_telemetry
from gen_signals import tone_pair

RATE = 48000
DURATION = 6
LEAD = 0.15


class OracleSelfTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._tmp = tempfile.TemporaryDirectory(prefix="ulllas-oracle-")
        cls.dir = Path(cls._tmp.name)
        cls.ref = cls.dir / "reference.wav"
        cls.ref_data = tone_pair(RATE, DURATION, 2)
        wavfile.write(cls.ref, RATE, cls.ref_data.astype(np.float32))
        cls.lead = np.zeros((int(LEAD * RATE), 2), dtype=np.float32)
        cls.trailing = np.zeros((int(0.5 * RATE), 2), dtype=np.float32)
        cls.clean_path = cls.dir / "clean.wav"
        cls._write_output(cls.clean_path, cls.ref_data)
        cls.stats = {
            "role": "receiver", "channels": 2, "sample_rate": RATE,
            "bit_depth": 24, "buffer": 128, "jitter": 2, "plc": 0,
            "fec": 0, "drift_comp": 0, "packets_rx": 1000,
            "packets_lost": 0, "dups": 0, "reorders": 0,
            "recovered": 0, "underruns": 0, "src_starved": 0,
            "frames_rx": DURATION * RATE,
        }
        cls.netem = {
            "role": "netem", "profile": "clean", "received": 1000,
            "sent": 1000, "dropped_loss": 0, "dropped_burst": 0,
            "dropped_blackout": 0, "dropped_outage": 0, "dropped_mute": 0,
            "duplicated": 0, "corrupted": 0, "truncated": 0, "reordered": 0,
        }
        cls.base = cls._analyse(cls.clean_path)

    @classmethod
    def tearDownClass(cls) -> None:
        cls._tmp.cleanup()

    @classmethod
    def _write_output(cls, path: Path, data: np.ndarray) -> None:
        out = np.concatenate([cls.lead, data.astype(np.float32), cls.trailing], axis=0)
        wavfile.write(path, RATE, out)

    @classmethod
    def _analyse(cls, path: Path) -> dict:
        m = analyze(cls.ref, path, tones=[997.0, 1208.0])
        m["receiver_stats"] = dict(cls.stats)
        m["netem_stats"] = dict(cls.netem)
        m["sender_aggregate"] = {
            "frames_tx": DURATION * RATE,
            "packets_tx": 1000,
            "send_errors": 0,
            "fec_parity_tx": 0,
        }
        m["tail_rms_dbfs"] = rs.tail_rms_dbfs(path)
        return m

    def _evaluate(self, m: dict, expect: str = "clean") -> tuple[bool, list[str]]:
        sc = rs.Scenario("oracle", "clean", duration=DURATION, expect=expect)
        return rs.evaluate(sc, m, [])

    def _mutated(self, name: str, fn) -> tuple[bool, list[str], dict]:
        data = np.array(self.ref_data, copy=True)
        fn(data)
        path = self.dir / f"{name}.wav"
        self._write_output(path, data)
        m = self._analyse(path)
        passed, reasons = self._evaluate(m)
        return passed, reasons, m

    def test_clean_baseline_passes(self) -> None:
        passed, reasons = self._evaluate(self.base)
        self.assertTrue(passed, reasons)
        self.assertGreaterEqual(self.base["aligned_segment_fraction"], 0.99)
        self.assertLessEqual(self.base["digital_silence_total_ms"], 2.0)

    def test_stream_dies_early_fails(self) -> None:
        for seconds in (2.0, 3.0, 5.0):
            data = np.array(self.ref_data, copy=True)
            data[int(seconds * RATE):] = 0.0
            path = self.dir / f"dead_{seconds}.wav"
            self._write_output(path, data)
            m = self._analyse(path)
            passed, reasons = self._evaluate(m)
            self.assertFalse(passed, f"stream death at {seconds}s: {reasons}")
            self.assertTrue(any("stopped" in r or "duration" in r for r in reasons),
                            reasons)

    def test_short_gap_fails_clean(self) -> None:
        for frames in (48, 96, 128, 480, 960):
            def mutate(d, n=frames):
                pos = int(3.0 * RATE)
                d[pos:pos + n] = 0.0
            passed, reasons, m = self._mutated(f"gap_{frames}", mutate)
            self.assertFalse(passed, f"{frames}-frame gap: {reasons}")
            self.assertTrue(m["digital_silence_total_ms"] > 0.0
                            or m["click_count"] > 0
                            or m["dropout_total_ms"] > 0, m)

    def test_one_channel_gap_fails(self) -> None:
        def mutate(d):
            d[int(3.0 * RATE):int(3.5 * RATE), 1] = 0.0
        passed, reasons, _ = self._mutated("channel_gap", mutate)
        self.assertFalse(passed, reasons)

    def test_one_channel_attenuation_fails(self) -> None:
        def mutate(d):
            d[:, 1] *= 0.7  # ~-3.1 dB
        passed, reasons, _ = self._mutated("channel_attenuation", mutate)
        self.assertFalse(passed, reasons)

    def test_channel_swap_fails(self) -> None:
        def mutate(d):
            d[:, [0, 1]] = d[:, [1, 0]]
        passed, reasons, m = self._mutated("channel_swap", mutate)
        self.assertFalse(passed, reasons)
        self.assertTrue(m.get("channel_swap") or "channel swap" in "; ".join(reasons))

    def test_half_gain_fails(self) -> None:
        def mutate(d):
            d *= 0.5
        passed, reasons, _ = self._mutated("half_gain", mutate)
        self.assertFalse(passed, reasons)

    def test_dc_offset_fails(self) -> None:
        def mutate(d):
            d += 0.05
        passed, reasons, _ = self._mutated("dc_offset", mutate)
        self.assertFalse(passed, reasons)

    def test_delayed_latency_fails(self) -> None:
        m = dict(self.base)
        m["marker_latency"] = {
            "marker_latency_available": True,
            "marker_count": 10,
            "latency_median_ms": 80.0,
            "latency_p95_ms": 120.0,
        }
        m.update({"median_seg_snr_db": 100.0, "p10_seg_snr_db": 100.0,
                  "aligned_segment_fraction": 1.0, "snr_db": 100.0,
                  "dropout_total_ms": 0.0, "digital_silence_total_ms": 0.0,
                  "click_count": 0, "ok": True})
        sc = rs.Scenario("latency", "clean", duration=DURATION,
                         marker_every_ms=500, expect="latency")
        passed, reasons = rs.evaluate(sc, m, [])
        self.assertFalse(passed, reasons)
        self.assertTrue(any("latency" in r for r in reasons), reasons)

    def test_wrong_restart_segment_fails(self) -> None:
        m = dict(self.base)
        m.update({
            "best_tail_match": 1.0,
            "tail_rms_dbfs": -15.0,
            "segments": [
                {"duration_s": 1.0, "median_seg_snr_db": 100.0},
                {"duration_s": 1.0, "median_seg_snr_db": -20.0},
            ],
        })
        sc = rs.Scenario("restart", "clean", duration=DURATION,
                         sender_kill_at=1.0, expect="restart")
        passed, reasons = rs.evaluate(sc, m, [])
        self.assertFalse(passed, reasons)
        self.assertTrue(any("final post-restart" in r for r in reasons), reasons)

    def test_fec_and_plc_noop_comparisons_fail(self) -> None:
        results = {"scenarios": [
            {"scenario": {"name": "wifi_fec4"}, "snr_db": 5.0,
             "receiver_stats": {"recovered": 0}},
            {"scenario": {"name": "lossy_nofec"}, "snr_db": 5.0},
            {"scenario": {"name": "wifi_plc"}, "snr_db": 20.0,
             "digital_silence_total_ms": 60.0},
            {"scenario": {"name": "wifi_no_plc"}, "snr_db": 20.0,
             "digital_silence_total_ms": 60.0},
        ]}
        reasons = rs.compare_feature_pairs(results)
        self.assertTrue(any("fec_vs_nofec" in r for r in reasons), reasons)
        self.assertTrue(any("plc_vs_noplc" in r for r in reasons), reasons)

    def test_dead_proxy_stream_fails_recovery(self) -> None:
        data = np.array(self.ref_data, copy=True)
        data[int(3.0 * RATE):] = 0.0
        path = self.dir / "proxy_dead.wav"
        self._write_output(path, data)
        m = self._analyse(path)
        m["segments"] = rs.segment_metrics(path, self.ref, [997.0, 1208.0],
                                           self.dir)
        sc = rs.Scenario("proxy", "clean", duration=DURATION,
                         proxy_kill_at=3.0, expect="restart")
        passed, reasons = rs.evaluate(sc, m, [])
        self.assertFalse(passed, reasons)

    def test_marker_loss_is_visible(self) -> None:
        from analyze_audio import analyze_marker_latency

        rate = RATE
        seconds = 3.0
        n = int(rate * seconds)
        out = np.zeros((n, 1), dtype=np.float64)
        marker_frames = [int((0.5 + 0.5 * k) * rate) + 240 for k in range(5)]
        for f in marker_frames:
            out[f, 0] = 0.9
        wav = self.dir / "markers.wav"
        wavfile.write(wav, rate, out.astype(np.float32))
        _, out = rs.load_wav(wav)

        telemetry = self.dir / "marker_telemetry.jsonl"
        telemetry.write_text("\n".join(
            json.dumps({"frame": f, "nframes": 128, "abs": f / rate})
            for f in range(0, n, 128)) + "\n", encoding="utf-8")

        events = self.dir / "marker_events.jsonl"
        all_events = [{"t_wall": (f - 240) / rate} for f in marker_frames]
        events.write_text("\n".join(json.dumps(e) for e in all_events) + "\n",
                          encoding="utf-8")
        ml = analyze_marker_latency(events, telemetry, out, rate)
        self.assertTrue(ml.get("marker_latency_available"), ml)
        self.assertEqual(ml.get("marker_count"), len(marker_frames))
        self.assertAlmostEqual(ml.get("latency_median_ms", 0.0), 5.0, delta=1.0)

        # Removing most sender markers must reduce the measured count; a
        # latency scenario requires at least 80 % of the expected markers.
        events.write_text("\n".join(json.dumps(e) for e in all_events[:2]) + "\n",
                          encoding="utf-8")
        ml2 = analyze_marker_latency(events, telemetry, out, rate)
        self.assertLess(ml2.get("marker_count", 0), len(marker_frames))
        sc = rs.Scenario("latency", "clean", duration=seconds,
                         marker_every_ms=500, expect="latency")
        m = dict(self.base)
        m.update({
            "marker_latency": ml2,
            "median_seg_snr_db": 100.0,
            "p10_seg_snr_db": 100.0,
            "aligned_segment_fraction": 1.0,
            "snr_db": 100.0,
            "dropout_total_ms": 0.0,
            "digital_silence_total_ms": 0.0,
            "click_count": 0,
            "ok": True,
        })
        passed, reasons = rs.evaluate(sc, m, [])
        self.assertFalse(passed, reasons)
        self.assertTrue(any("markers" in r for r in reasons), reasons)


class LatencyGuardSelfTests(unittest.TestCase):
    def test_telemetry_target_and_fill_guards(self) -> None:
        sc = rs.Scenario("latency_guard", "clean", duration=8, buffer=256,
                         jitter=2, drift_comp=True, expect="latency",
                         thresholds={"max_median_fill_frames": 832})
        good = {"buffer_telemetry": {
            "telemetry_available": True, "target_frames": 512.0,
            "median_total_after_settle": 768.0, "buffer_drift_ppm": 0.0,
        }}
        reasons: list[str] = []
        rs._telemetry_checks(sc, good, reasons, require_target=True)
        self.assertEqual(reasons, [])

        # The old drift-comp extra packet reported target 784 and stayed at
        # ~1024 frames of pre-consume fill; both must be visible.
        bad = {"buffer_telemetry": {
            "telemetry_available": True, "target_frames": 784.0,
            "median_total_after_settle": 1024.0, "buffer_drift_ppm": 0.0,
        }}
        reasons = []
        rs._telemetry_checks(sc, bad, reasons, require_target=True)
        self.assertTrue(any("target" in r for r in reasons), reasons)
        self.assertTrue(any("fill" in r for r in reasons), reasons)

    def test_packet_size_guard(self) -> None:
        sc = rs.Scenario("packet_guard", "clean", duration=8, buffer=256,
                         jitter=2, expect="impaired",
                         thresholds={"min_packet_samples": 100})
        m = {"netem_stats": {
            "role": "netem", "profile": "clean", "received": 100, "sent": 100,
            "dropped_loss": 0, "dropped_burst": 0, "dropped_blackout": 0,
            "dropped_outage": 0, "dropped_mute": 0, "duplicated": 0,
            "corrupted": 0, "truncated": 0, "reordered": 0,
            "min_num_samples": 16,
        }}
        reasons: list[str] = []
        rs._netem_checks(sc, m, reasons)
        self.assertTrue(any("tiny packets" in r for r in reasons), reasons)
        m["netem_stats"]["min_num_samples"] = 128
        reasons = []
        rs._netem_checks(sc, m, reasons)
        self.assertEqual(reasons, [])


class ShardTests(unittest.TestCase):
    def test_shards_cover_the_matrix_exactly_once(self) -> None:
        full = rs.full_scenarios()
        for n in (1, 3, 8):
            shards = [rs.select_shard(full, f"{k}/{n}") for k in range(1, n + 1)]
            names = sorted(s.name for shard in shards for s in shard)
            self.assertEqual(names, sorted(s.name for s in full))
            for a, b in rs.COMPARED_PAIRS:
                for shard in shards:
                    here = {s.name for s in shard}
                    if {a, b} <= {s.name for s in full}:
                        self.assertEqual(a in here, b in here)

    def test_invalid_shard_is_rejected(self) -> None:
        for bad in ("0/4", "5/4", "3", "a/b", "/"):
            with self.assertRaises(ValueError):
                rs.select_shard(rs.full_scenarios(), bad)


class FillLevel(unittest.TestCase):
    def test_level_does_not_depend_on_the_callback_phase(self) -> None:
        """Same average level, callback just after or just before a packet."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.jsonl"
            for since, total in ((5, 768 + 123), (128, 768), (250, 768 - 122)):
                for extra in (0, 100):
                    path.write_text("\n".join(json.dumps(
                        {"t": k * 256 / RATE, "total": total + extra, "avail": total + extra, "fifo": 0,
                         "target": 512, "ratio": 1.0, "drift": 1, "started": 1, "tx_burst": 256,
                         "since": since}) for k in range(1500)))
                    level = analyze_buffer_telemetry(path, RATE)["median_level_after_settle"]
                    self.assertAlmostEqual(level, 768 + extra, delta=2)

    def _drift_ppm(self, seed: int = 1, tx_ppm: float = 0.0, extra_every: int = 0) -> tuple[float, float]:
        """Measured buffer drift of 8 s with 481-frame blocks in three packets, 1 ms of
        network jitter and callbacks that coincide with the arrivals.  Returns it with
        and without knowledge of the sender."""
        rng = random.Random(seed)
        block, parts = 481, (161, 160, 160)
        arrivals, position, last = [], 0, 0.0
        for k in range(1000):
            for n in parts:
                position += n
                last = max(last, (k + 1) * block / (RATE * (1 + tx_ppm * 1e-6)) + rng.uniform(0, 2e-3))
                arrivals.append((last, position))
        rows, got = [], 0
        for k in range(800):
            now = (k + 4) * block / RATE + 1.2e-3
            while got < len(arrivals) and arrivals[got][0] <= now:
                got += 1
            at, written = arrivals[got - 1]
            extra = k // extra_every if extra_every else 0
            total = written - k * block + extra
            rows.append({"t": now, "total": total, "avail": total, "fifo": 0, "target": 962, "ratio": 1.0,
                         "drift": 0, "started": 1, "nframes": block, "tx_burst": block,
                         "since": (now - at) * RATE, "written": written})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.jsonl"
            result = []
            path.write_text("\n".join(json.dumps(r) for r in rows))
            for sender in (RATE * (1 + tx_ppm * 1e-6), None):
                result.append(analyze_buffer_telemetry(path, RATE, sender)["buffer_drift_ppm"])
        return result[0], result[1]

    def test_drift_does_not_depend_on_the_callback_phase(self) -> None:
        runs = [self._drift_ppm(seed) for seed in range(40)]
        self.assertGreater(max(abs(raw) for _, raw in runs), 150.0)  # used to fail an intact receiver
        self.assertLess(max(abs(steady) for steady, _ in runs), 5.0)

    def test_real_drift_is_still_measured(self) -> None:
        for ppm in (-300.0, 200.0):
            self.assertAlmostEqual(self._drift_ppm(tx_ppm=ppm)[0], ppm, delta=5.0)
        # One frame too many inserted every 50 blocks: 2 frames per second.
        self.assertAlmostEqual(self._drift_ppm(extra_every=50)[0], 2.0 * 1e6 / RATE, delta=5.0)
        # Ten frames per second, for example from wrong concealment: over the limit.
        self.assertGreater(self._drift_ppm(extra_every=10)[0], 150.0)


class SkippedSurplus(unittest.TestCase):
    def test_skip_during_playback_is_a_defect(self) -> None:
        """Even if the receiver reports it and cross-fades."""
        ref = tone_pair(RATE, DURATION).astype(np.float64)
        first, at, skipped = 40 * 128, 200 * 128, 256
        out = np.zeros_like(ref)
        out[first:at] = ref[:at - first]
        out[at:] = ref[at - first + skipped:len(ref) - first + skipped]
        fade = ((np.arange(128) + 1) / 129.0)[:, None]
        out[at:at + 128] = ref[at - first:at - first + 128] * (1 - fade) + out[at:at + 128] * fade
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            wavfile.write(root / "ref.wav", RATE, ref.astype(np.float32))
            wavfile.write(root / "out.wav", RATE, out.astype(np.float32))
            rows = [{"t": k * 128 / RATE, "frame": k * 128, "nframes": 128, "ratio": 1.0, "drift": 1,
                     "started": int(k > 40), "skipped": skipped if k > 200 else 0,
                     "total": 384, "target": 256} for k in range(len(out) // 128)]
            (root / "t.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
            m = analyze(root / "ref.wav", root / "out.wav", telemetry_path=root / "t.jsonl")
            self.assertLess(m["snr_db"], 20.0)
            self.assertLess(m["aligned_segment_fraction"], 0.5)

    def test_backlog_dropped_at_start_is_not_a_defect(self) -> None:
        """Playback may start a packet into the stream; that is still aligned."""
        ref = tone_pair(RATE, DURATION).astype(np.float64)
        first, skipped = 40 * 128, 128
        out = np.zeros_like(ref)
        out[first:] = ref[skipped:skipped + len(ref) - first]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            wavfile.write(root / "ref.wav", RATE, ref.astype(np.float32))
            wavfile.write(root / "out.wav", RATE, out.astype(np.float32))
            for logged in (skipped, 0):
                rows = [{"t": k * 128 / RATE, "frame": k * 128, "nframes": 128, "ratio": 1.0, "drift": 1,
                         "started": int(k > 40), "skipped": logged if k > 40 else 0,
                         "total": 384, "target": 256} for k in range(len(out) // 128)]
                (root / "t.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
                m = analyze(root / "ref.wav", root / "out.wav", telemetry_path=root / "t.jsonl")
                if logged:
                    self.assertGreater(m["snr_db"], 60.0)
                    self.assertGreater(m["aligned_segment_fraction"], 0.95)
                else:  # unreported skips must still be noticed
                    self.assertLess(m["snr_db"], 20.0)


if __name__ == "__main__":
    unittest.main()
