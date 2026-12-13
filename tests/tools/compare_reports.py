#!/usr/bin/env python3
"""Compare two run_suite results.json files.

Useful after changing the buffer/drift code: rerun one scenario into a new
directory and compare the before/after metrics, especially pitch, buffer
empty events and marker latency.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def load(path: Path) -> dict[str, dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    out: dict[str, dict] = {}
    for r in data.get("scenarios", []):
        name = r.get("scenario", {}).get("name", "?")
        out[name] = r
    return out


def val(r: dict, *keys, default=None):
    cur = r
    for k in keys:
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--before", required=True)
    ap.add_argument("--after", required=True)
    ap.add_argument("--only", default="", help="comma-separated scenario names")
    args = ap.parse_args(argv)

    before = load(Path(args.before))
    after = load(Path(args.after))
    names = sorted(set(before) & set(after))
    if args.only:
        wanted = {x.strip() for x in args.only.split(",") if x.strip()}
        names = [n for n in names if n in wanted]

    cols = [
        ("grade", ("grade",), None),
        ("segSNR", ("median_seg_snr_db",), 1),
        ("dropout_ms", ("dropout_total_ms",), 1),
        ("clicks", ("click_count",), 0),
        ("pitch_max_ct", ("pitch", "pitch_cents_abs_max"), 2),
        ("empty_after_settle", ("buffer_telemetry", "empty_after_settle"), 0),
        ("buf_min", ("buffer_telemetry", "min_total_after_settle"), 0),
        ("marker_med_ms", ("marker_latency", "latency_median_ms"), 2),
        ("marker_p95_ms", ("marker_latency", "latency_p95_ms"), 2),
    ]
    print("| Scenario | " + " | ".join(c[0] for c in cols) + " |")
    print("|---|" + "---:|" * len(cols))
    for n in names:
        cells = []
        for _, keys, nd in cols:
            b = val(before[n], *keys)
            a = val(after[n], *keys)
            if nd is not None and isinstance(b, (int, float)) and isinstance(a, (int, float)):
                cells.append(f"{b:.{nd}f} -> {a:.{nd}f}")
            else:
                cells.append(f"{b} -> {a}")
        print(f"| {n} | " + " | ".join(cells) + " |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
