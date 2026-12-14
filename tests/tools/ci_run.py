#!/usr/bin/env python3
"""Run a CI command, tee its output, and surface failures as annotations.

GitHub job logs are only visible to signed-in users on public repositories.
When a CI step fails, this wrapper emits the last relevant output lines as
``::error::`` annotations, which are readable through the public check-runs
API.  It is a thin wrapper; the wrapped command's exit code is preserved.
"""

from __future__ import annotations

import os
import subprocess
import sys


def main(argv: list[str]) -> int:
    report: str | None = None
    i = 0
    while i < len(argv):
        if argv[i] == "--":
            cmd = argv[i + 1:]
            break
        if argv[i] == "--report" and i + 1 < len(argv):
            report = argv[i + 1]
            i += 2
            continue
        print("usage: ci_run.py [--report PATH] -- <command> [args...]", file=sys.stderr)
        return 2
    else:
        print("usage: ci_run.py [--report PATH] -- <command> [args...]", file=sys.stderr)
        return 2
    if not cmd:
        print("ci_run.py: missing command", file=sys.stderr)
        return 2
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(errors="replace")
        except (AttributeError, ValueError):
            pass

    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        bufsize=1,
    )
    tail: list[str] = []
    assert proc.stdout is not None
    for line in proc.stdout:
        sys.stdout.write(line)
        sys.stdout.flush()
        tail.append(line.rstrip("\r\n"))
        if len(tail) > 60:
            tail.pop(0)
    rc = proc.wait()
    if rc != 0:
        interesting = [
            line for line in tail
            if any(key in line.lower() for key in
                   ("fail", "error", "assert", "sanitizer", "underrun",
                    "fatal", "exception", "exit code", "overall:", "leak",
                    "allocated", "freed by"))
        ]
        selected = (interesting or tail)[-25:]
        if report:
            try:
                report_lines = open(report, encoding="utf-8", errors="replace").read().splitlines()
            except OSError:
                report_lines = []
            context = [
                line for line in report_lines
                if any(key in line for key in
                       ("Result:", "Reasons:", "Backend timing", "Audio clock",
                        "Buffer:", "Marker latency", "Network:"))
            ]
            failures: list[str] = []
            for idx, line in enumerate(report_lines):
                if "Result: **FAIL**" in line:
                    failures.append(line)
                    for nxt in report_lines[idx + 1:idx + 5]:
                        if "Reasons:" in nxt:
                            failures.append(nxt)
                            break
            if failures:
                selected = failures[-20:] + selected
            elif context:
                selected = context[-25:] + selected
        if not selected:
            selected = [f"command exited with {rc}: {' '.join(cmd)}"]
        for line in selected[-50:]:
            safe = line[:500].replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
            print(f"::error::{safe}", flush=True)
        summary = os.environ.get("GITHUB_STEP_SUMMARY")
        if summary:
            with open(summary, "a", encoding="utf-8") as fh:
                fh.write("```\n" + "\n".join(selected) + "\n```\n")
    return rc


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
