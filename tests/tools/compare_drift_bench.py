#!/usr/bin/env python3
"""Compare two drift_bench.py result directories (before vs after)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def _num(v: Any, fmt: str = "{:.2f}") -> str:
    if v is None:
        return "-"
    try:
        return fmt.format(float(v))
    except (TypeError, ValueError):
        return str(v)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--before", required=True)
    ap.add_argument("--after", required=True)
    args = ap.parse_args(argv)

    before = json.loads((Path(args.before) / "drift_bench.json").read_text())
    after = json.loads((Path(args.after) / "drift_bench.json").read_text())
    bmap = {s["name"]: s for s in before["scenarios"]}
    amap = {s["name"]: s for s in after["scenarios"]}

    header = ("| Scenario | Before stable | After stable | segSNR b/a dB | "
              "buf centre offset b/a fr | buf slope b/a ppm | ratio ripple b/a ppm | "
              "tracking RMS b/a ppm | pitch wobble b/a ct | underrun/empty b/a |")
    sep = ("|---|---|---|---:|---:|---:|---:|---:|---:|---|")
    print(header)
    print(sep)
    for name in amap:
        b = bmap.get(name, {})
        a = amap[name]
        b_bad = int(b.get("underruns_after_settle") or 0) + int(b.get("live_empty_rows") or 0)
        a_bad = int(a.get("underruns_after_settle") or 0) + int(a.get("live_empty_rows") or 0)
        print("| {name} | {bs} | {as_} | {seg} | {cen} | {slope} | {ripple} | "
              "{track} | {pitch} | {bad} |".format(
                  name=name,
                  bs="PASS" if b.get("stable") else "FAIL",
                  as_="PASS" if a.get("stable") else "FAIL",
                  seg=_num(b.get("median_seg_snr_db"), "{:.1f}") + " / " +
                      _num(a.get("median_seg_snr_db"), "{:.1f}"),
                  cen=_num(b.get("buffer_center_offset_frames"), "{:.1f}") + " / " +
                      _num(a.get("buffer_center_offset_frames"), "{:.1f}"),
                  slope=_num(b.get("buffer_slope_ppm"), "{:.1f}") + " / " +
                        _num(a.get("buffer_slope_ppm"), "{:.1f}"),
                  ripple=_num(b.get("ratio_ripple_ppm"), "{:.2f}") + " / " +
                         _num(a.get("ratio_ripple_ppm"), "{:.2f}"),
                  track=_num(b.get("ratio_tracking_err_rms_ppm"), "{:.1f}") + " / " +
                        _num(a.get("ratio_tracking_err_rms_ppm"), "{:.1f}"),
                  pitch=_num(b.get("pitch_wobble_rms_cents"), "{:.3f}") + " / " +
                        _num(a.get("pitch_wobble_rms_cents"), "{:.3f}"),
                  bad=f"{b_bad} / {a_bad}"))
    print()
    for label, data in (("before", before), ("after", after)):
        n = len(data["scenarios"])
        ok = sum(1 for s in data["scenarios"] if s.get("stable"))
        print(f"{label}: {ok}/{n} stable")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
