#!/usr/bin/env python3
"""UDP fan-out hub for multi-receiver tests.

The sender targets this proxy once; the proxy duplicates every datagram to one
or more receiver addresses.  Each destination can sit behind its own
netem_proxy instance, which gives every receiver an independent loss/jitter
path while still testing a single ULLLAS sender stream.
"""

from __future__ import annotations

import argparse
import json
import select
import socket
import time
from pathlib import Path


def split_host_port(value: str) -> tuple[str, int]:
    host, _, port = value.rpartition(":")
    return (host or "127.0.0.1", int(port))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--listen", default="127.0.0.1:19000")
    ap.add_argument("--forward", action="append", required=True,
                    help="receiver/proxy address; repeat for every destination")
    ap.add_argument("--duration", type=float, default=0.0)
    ap.add_argument("--stats-json", default="")
    ap.add_argument("--stats-jsonl", default="")
    args = ap.parse_args(argv)

    forwards = [split_host_port(x) for x in args.forward]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
    except OSError:
        pass
    sock.bind(split_host_port(args.listen))
    sock.setblocking(False)
    print(json.dumps({"role": "fanout", "event": "start", "listen": args.listen}), flush=True)

    received = sent = errors = 0
    start = time.perf_counter()
    next_status = 1.0
    try:
        while True:
            now = time.perf_counter()
            t = now - start
            if args.duration > 0 and t >= args.duration:
                break
            try:
                ready, _, _ = select.select([sock], [], [], 0.01)
            except (OSError, ValueError):
                break
            if ready:
                while True:
                    try:
                        data, _ = sock.recvfrom(65535)
                    except BlockingIOError:
                        break
                    except OSError:
                        break
                    received += 1
                    for addr in forwards:
                        try:
                            sock.sendto(data, addr)
                            sent += 1
                        except OSError:
                            errors += 1
            if args.stats_jsonl and t >= next_status:
                next_status = t + 1.0
                try:
                    with open(args.stats_jsonl, "a", encoding="utf-8") as f:
                        f.write(json.dumps({"t": round(t, 3), "received": received,
                                            "sent": sent, "errors": errors}) + "\n")
                except OSError:
                    pass
    finally:
        sock.close()

    result = {"role": "fanout", "received": received, "sent": sent,
              "errors": errors, "destinations": [f"{h}:{p}" for h, p in forwards]}
    if args.stats_json:
        path = Path(args.stats_json)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
