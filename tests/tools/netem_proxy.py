#!/usr/bin/env python3
"""Userspace UDP network emulator for ULLLAS.

A sender points at the proxy port; the proxy forwards to the receiver port
after applying delay, jitter, loss bursts, duplicates, corruption, truncation
and scheduled blackouts.  It works the same on Windows, Linux and macOS and
needs no administrator rights (unlike tc/netem or WinDivert).

Example:
    python tests/tools/netem_proxy.py \
        --listen 127.0.0.1:19000 --forward 127.0.0.1:19001 \
        --profile bad_wifi --duration 20 --stats-json out/proxy.json
"""

from __future__ import annotations

import argparse
import heapq
import json
import os
import random
import select
import socket
import struct
import sys
import time
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Optional

ULLB_MAGIC = 0x424C4C55
HEADER_SIZE = 28
HEADER_STRUCT = struct.Struct("<IIQBBHIBBH")


@dataclass
class Profile:
    delay_ms: float = 0.0
    jitter_ms: float = 0.0
    loss: float = 0.0
    duplicate: float = 0.0
    corrupt: float = 0.0
    truncate: float = 0.0
    # Correlated loss: chance to enter a burst, then a number of packets dropped.
    burst_start: float = 0.0
    burst_min: int = 2
    burst_max: int = 20
    blackout_every_s: float = 0.0
    blackout_len_s: float = 0.0
    outage_start_s: float = -1.0
    outage_len_s: float = 0.0
    # Randomly scheduled outages: first start uniform in [min,max], then
    # repeated after each recovery.  Length is also uniform.
    outage_every_min_s: float = 0.0
    outage_every_max_s: float = 0.0
    outage_len_min_s: float = 0.0
    outage_len_max_s: float = 0.0
    mute: bool = False
    # Keep packets in send order.  Profiles whose name promises loss but not
    # reordering use this; a loaded host can deliver a burst of datagrams to
    # the Python proxy with one timestamp, and independent random delays then
    # reorder packets even when the configured jitter is small.
    preserve_order: bool = False


PROFILES = {
    "clean": Profile(),
    "lan": Profile(delay_ms=0.2, jitter_ms=0.1, preserve_order=True),
    # Jitter below one packet period keeps packets in order (loss-only).
    "wifi": Profile(delay_ms=1.0, jitter_ms=1.0, loss=0.01,
                    preserve_order=True),
    "lossy": Profile(delay_ms=1.0, jitter_ms=0.2, loss=0.02,
                     preserve_order=True),
    "bursty": Profile(delay_ms=2.0, jitter_ms=1.0, loss=0.01,
                      burst_start=0.02, burst_min=2, burst_max=8,
                      preserve_order=True),
    "bad_wifi": Profile(delay_ms=3.0, jitter_ms=2.0, loss=0.02,
                        burst_start=0.02, burst_min=5, burst_max=40,
                        duplicate=0.005),
    "congested": Profile(delay_ms=25.0, jitter_ms=2.0, loss=0.01,
                         duplicate=0.002, preserve_order=True),
    # A clean outage window with plenty of time to recover afterwards.
    "blackout": Profile(delay_ms=0.5, jitter_ms=0.5,
                        outage_start_s=3.0, outage_len_s=2.0,
                        preserve_order=True),
    "cutoff": Profile(delay_ms=0.5, jitter_ms=0.5,
                      outage_start_s=4.0, outage_len_s=4.0,
                      preserve_order=True),
    "random_cutoff": Profile(delay_ms=0.5, jitter_ms=0.5,
                             outage_every_min_s=3.0, outage_every_max_s=7.0,
                             outage_len_min_s=0.5, outage_len_max_s=1.5,
                             preserve_order=True),
    # Jitter is large enough to reorder packets; FEC/PLC gets a workout.
    "reorder": Profile(delay_ms=2.0, jitter_ms=10.0, loss=0.005),
    "reorder_mild": Profile(delay_ms=2.0, jitter_ms=4.0, loss=0.005),
    "chaos": Profile(delay_ms=2.0, jitter_ms=1.0, loss=0.01,
                     burst_start=0.005, burst_min=2, burst_max=8,
                     duplicate=0.005, corrupt=0.0005, truncate=0.0005,
                     outage_start_s=9.0, outage_len_s=1.5),
    "silent": Profile(mute=True),
}


def parse_ullb(data: bytes) -> Optional[dict]:
    if len(data) < HEADER_SIZE:
        return None
    magic, seq, ts, bits, ch, samples, rate, flags, fec, _reserved = HEADER_STRUCT.unpack_from(data, 0)
    if magic != ULLB_MAGIC:
        return None
    return {
        "seq": seq,
        "timestamp": ts,
        "bit_depth": bits,
        "channels": ch,
        "num_samples": samples,
        "sample_rate": rate,
        "flags": flags,
        "fec_group": fec,
    }


def split_host_port(value: str) -> tuple[str, int]:
    host, _, port = value.rpartition(":")
    if not host:
        host = "127.0.0.1"
    return host, int(port)


class Stats:
    def __init__(self) -> None:
        self.received = 0
        self.sent = 0
        self.dropped_loss = 0
        self.dropped_burst = 0
        self.dropped_blackout = 0
        self.dropped_outage = 0
        self.dropped_mute = 0
        self.duplicated = 0
        self.corrupted = 0
        self.truncated = 0
        self.reordered = 0
        self.queued = 0
        self.max_queue = 0
        self.max_delay_ms = 0.0
        self.max_stall_ms = 0.0  # longest time this process did not get to run
        self.sum_delay_ms = 0.0
        self.dropped_seq_sample: list[int] = []
        self.blackout_events = 0
        self.outage_events = 0
        self.last_sent_seq: Optional[int] = None
        # Wire-format packet size telemetry.  The sender must split large
        # audio blocks into balanced chunks (not e.g. 240+16 frames).
        self.min_num_samples = 0
        self.max_num_samples = 0
        self.sum_num_samples = 0
        self.sample_packets = 0

    def observe_samples(self, num_samples: int) -> None:
        if num_samples <= 0:
            return
        if self.min_num_samples == 0 or num_samples < self.min_num_samples:
            self.min_num_samples = num_samples
        if num_samples > self.max_num_samples:
            self.max_num_samples = num_samples
        self.sum_num_samples += num_samples
        self.sample_packets += 1

    def drop(self, kind: str, seq: Optional[int]) -> None:
        setattr(self, f"dropped_{kind}", getattr(self, f"dropped_{kind}") + 1)
        if seq is not None and len(self.dropped_seq_sample) < 200:
            self.dropped_seq_sample.append(int(seq))

    def as_dict(self) -> dict:
        d = dict(self.__dict__)
        d["mean_delay_ms"] = (self.sum_delay_ms / self.sent) if self.sent else 0.0
        d["mean_num_samples"] = (self.sum_num_samples / self.sample_packets) if self.sample_packets else 0.0
        return d


class Emulator:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.profile = PROFILES[args.profile]
        # CLI overrides are only applied when explicitly supplied.
        overrides = {}
        for name in ("delay_ms", "jitter_ms", "loss", "duplicate", "corrupt",
                     "truncate", "burst_start", "blackout_every_s",
                     "blackout_len_s", "outage_start_s", "outage_len_s"):
            value = getattr(args, name)
            if value is not None:
                overrides[name] = value
        if args.mute:
            overrides["mute"] = True
        if overrides:
            self.profile = replace(self.profile, **overrides)

        self.rng = random.Random(args.seed)
        self.stats = Stats()
        self.listen_addr = split_host_port(args.listen)
        self.forward_addr = split_host_port(args.forward)
        self.queue: list[tuple[float, int, bytes, Optional[dict], float]] = []
        self.counter = 0
        self.last_release = 0.0
        self.burst_remaining = 0
        self.blackout_active = False
        self.outage_active = False
        self.random_outage_until = 0.0
        self.next_random_outage = -1.0
        self.start = 0.0
        self.next_status = 1.0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
        except OSError:
            pass
        self.sock.bind(self.listen_addr)
        self.sock.setblocking(False)

    def blackout_now(self, t: float) -> tuple[bool, str]:
        p = self.profile
        if p.mute:
            return True, "mute"
        if p.outage_len_s > 0 and p.outage_start_s >= 0:
            if p.outage_start_s <= t < p.outage_start_s + p.outage_len_s:
                if not self.outage_active:
                    self.outage_active = True
                    self.stats.outage_events += 1
                return True, "outage"
            self.outage_active = False
        if p.outage_every_max_s > 0 and p.outage_len_max_s > 0:
            if self.next_random_outage < 0:
                self.next_random_outage = self.rng.uniform(p.outage_every_min_s,
                                                           p.outage_every_max_s)
            if self.random_outage_until and t < self.random_outage_until:
                return True, "outage"
            if self.random_outage_until and t >= self.random_outage_until:
                self.random_outage_until = 0.0
                self.next_random_outage = t + self.rng.uniform(p.outage_every_min_s,
                                                               p.outage_every_max_s)
            if not self.random_outage_until and t >= self.next_random_outage:
                self.random_outage_until = t + self.rng.uniform(p.outage_len_min_s,
                                                                p.outage_len_max_s)
                self.stats.outage_events += 1
                return True, "outage"
        if p.blackout_every_s > 0 and p.blackout_len_s > 0:
            phase = t % p.blackout_every_s
            if phase < p.blackout_len_s:
                if not self.blackout_active:
                    self.blackout_active = True
                    self.stats.blackout_events += 1
                return True, "blackout"
            self.blackout_active = False
        return False, ""

    def impair(self, data: bytes, t: float) -> list[tuple[bytes, Optional[dict], float]]:
        """Returns a list of (bytes, header, extra_delay_s)."""
        p = self.profile
        self.stats.received += 1
        hdr = parse_ullb(data)
        seq = hdr["seq"] if hdr else None
        if hdr:
            self.stats.observe_samples(int(hdr.get("num_samples", 0) or 0))

        blocked, kind = self.blackout_now(t)
        if blocked:
            self.stats.drop(kind, seq)
            return []

        if self.burst_remaining > 0:
            self.burst_remaining -= 1
            self.stats.drop("burst", seq)
            return []
        if p.burst_start > 0 and self.rng.random() < p.burst_start:
            self.burst_remaining = self.rng.randint(p.burst_min, p.burst_max)
            self.stats.drop("burst", seq)
            return []

        if p.loss > 0 and self.rng.random() < p.loss:
            self.stats.drop("loss", seq)
            return []

        payload = data
        if p.corrupt > 0 and len(payload) > HEADER_SIZE and self.rng.random() < p.corrupt:
            b = bytearray(payload)
            flips = self.rng.randint(1, 8)
            for _ in range(flips):
                idx = self.rng.randrange(HEADER_SIZE, len(b))
                b[idx] ^= 1 << self.rng.randrange(8)
            payload = bytes(b)
            self.stats.corrupted += 1

        if p.truncate > 0 and len(payload) > HEADER_SIZE and self.rng.random() < p.truncate:
            cut = self.rng.randint(HEADER_SIZE, len(payload) - 1)
            payload = payload[:cut]
            self.stats.truncated += 1

        delay = p.delay_ms / 1000.0
        if p.jitter_ms > 0:
            delay += self.rng.uniform(-p.jitter_ms, p.jitter_ms) / 1000.0
        if delay < 0:
            delay = 0.0
        self.stats.max_delay_ms = max(self.stats.max_delay_ms, delay * 1000.0)
        self.stats.sum_delay_ms += delay * 1000.0

        copies = 1
        if p.duplicate > 0 and self.rng.random() < p.duplicate:
            copies = 2
            self.stats.duplicated += 1

        return [(payload, hdr, delay) for _ in range(copies)]

    def enqueue(self, data: bytes, hdr: Optional[dict], delay: float, t: float) -> None:
        self.counter += 1
        release = t + delay
        if self.profile.preserve_order and release < self.last_release:
            release = self.last_release
        self.last_release = release
        heapq.heappush(self.queue, (release, self.counter, data, hdr, delay))
        self.stats.queued += 1
        self.stats.max_queue = max(self.stats.max_queue, len(self.queue))

    def flush_due(self, t: float) -> None:
        while self.queue and self.queue[0][0] <= t:
            _, _, data, hdr, _ = heapq.heappop(self.queue)
            try:
                self.sock.sendto(data, self.forward_addr)
                self.stats.sent += 1
                seq = hdr["seq"] if hdr else None
                if seq is not None:
                    if self.stats.last_sent_seq is not None and seq < self.stats.last_sent_seq:
                        self.stats.reordered += 1
                    self.stats.last_sent_seq = seq
            except OSError:
                pass

    def run(self) -> int:
        duration = self.args.duration
        self.start = time.perf_counter()
        deadline = self.start + duration if duration > 0 else None
        last_status = 0.0
        expected = self.start

        print(json.dumps({"event": "start", "listen": self.listen_addr,
                          "forward": self.forward_addr, "profile": self.args.profile,
                          "settings": asdict(self.profile)}), flush=True)

        try:
            while True:
                now = time.perf_counter()
                t = now - self.start
                if self.stats.received:
                    self.stats.max_stall_ms = max(self.stats.max_stall_ms, (now - expected) * 1000.0)
                if deadline is not None and now >= deadline:
                    break
                if self.args.kill_after and t >= self.args.kill_after:
                    # Simulate a proxy process crash / network path disappearing.
                    print(json.dumps({"event": "kill", "t": t}), flush=True)
                    if self.args.stats_json:
                        self.write_stats()
                    os._exit(3)

                self.flush_due(t)

                timeout = 0.002
                if self.queue:
                    timeout = min(timeout, max(0.0, self.queue[0][0] - t))
                expected = time.perf_counter() + timeout
                try:
                    readable, _, _ = select.select([self.sock], [], [], timeout)
                except (OSError, ValueError):
                    break
                if readable:
                    while True:
                        try:
                            data, _addr = self.sock.recvfrom(65535)
                        except BlockingIOError:
                            break
                        except OSError:
                            break
                        for payload, hdr, delay in self.impair(data, t):
                            self.enqueue(payload, hdr, delay, t)

                if t >= self.next_status:
                    self.next_status = t + 1.0
                    if self.args.stats_jsonl:
                        self.append_status(t)
                    if self.args.verbose:
                        print(json.dumps({"event": "status", "t": round(t, 2),
                                          "received": self.stats.received,
                                          "sent": self.stats.sent,
                                          "queue": len(self.queue)}), flush=True)

            # Deliver packets still queued at shutdown.
            t = time.perf_counter() - self.start + 0.1
            self.flush_due(t)
            if self.args.stats_json:
                self.write_stats()
            print(json.dumps({"event": "finish", **self.stats.as_dict()}), flush=True)
            return 0
        except KeyboardInterrupt:
            if self.args.stats_json:
                self.write_stats()
            return 0
        finally:
            self.sock.close()

    def append_status(self, t: float) -> None:
        try:
            with open(self.args.stats_jsonl, "a", encoding="utf-8") as f:
                f.write(json.dumps({"t": round(t, 3), "received": self.stats.received,
                                    "sent": self.stats.sent,
                                    "queue": len(self.queue),
                                    "dropped_loss": self.stats.dropped_loss,
                                    "dropped_burst": self.stats.dropped_burst,
                                    "dropped_blackout": self.stats.dropped_blackout,
                                    "duplicated": self.stats.duplicated,
                                    "corrupted": self.stats.corrupted,
                                    "truncated": self.stats.truncated}) + "\n")
        except OSError:
            pass

    def write_stats(self) -> None:
        path = Path(self.args.stats_json)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {
            "role": "netem",
            "profile": self.args.profile,
            "settings": asdict(self.profile),
            "seed": self.args.seed,
            **self.stats.as_dict(),
        }
        path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--listen", default="127.0.0.1:19000",
                    help="UDP address the sender targets (default 127.0.0.1:19000)")
    ap.add_argument("--forward", default="127.0.0.1:19001",
                    help="UDP address of the receiver (default 127.0.0.1:19001)")
    ap.add_argument("--profile", choices=sorted(PROFILES), default="clean")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="seconds to run (0 = until interrupted)")
    ap.add_argument("--kill-after", type=float, default=0.0,
                    help="simulate a proxy crash after N seconds")
    ap.add_argument("--seed", type=int, default=1234)
    ap.add_argument("--stats-json", default="")
    ap.add_argument("--stats-jsonl", default="")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--mute", action="store_true", help="drop every packet")
    # Optional profile overrides.
    ap.add_argument("--delay-ms", type=float, default=None)
    ap.add_argument("--jitter-ms", type=float, default=None)
    ap.add_argument("--loss", type=float, default=None)
    ap.add_argument("--duplicate", type=float, default=None)
    ap.add_argument("--corrupt", type=float, default=None)
    ap.add_argument("--truncate", type=float, default=None)
    ap.add_argument("--burst-start", type=float, default=None)
    ap.add_argument("--blackout-every", type=float, default=None,
                    dest="blackout_every_s")
    ap.add_argument("--blackout-len", type=float, default=None,
                    dest="blackout_len_s")
    ap.add_argument("--outage-start", type=float, default=None,
                    dest="outage_start_s")
    ap.add_argument("--outage-len", type=float, default=None,
                    dest="outage_len_s")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    # Normalize probability inputs.
    for name in ("loss", "duplicate", "corrupt", "truncate", "burst_start"):
        value = getattr(args, name)
        if value is not None:
            if value < 0 or value > 1:
                print(f"{name} must be in [0,1]", file=sys.stderr)
                return 2
    return Emulator(args).run()


if __name__ == "__main__":
    raise SystemExit(main())
