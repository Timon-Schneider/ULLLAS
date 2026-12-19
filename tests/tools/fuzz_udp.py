#!/usr/bin/env python3
"""Black-box UDP protocol fuzzer for ULLLAS.

Starts a real receiver with the headless backend and throws malformed but
mostly-plausible ULLB packets at it: random header fields, truncated payloads,
huge sequence jumps, duplicates, parity flags, bad channel counts, etc.  The
receiver must stay alive and exit cleanly; a hang or crash is a failure.

This complements libFuzzer (which fuzzes the pure functions in-process) by
exercising the actual socket receive loop and main.c's packet handling.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

MAGIC = 0x434C4C55  # v3 "ULLC"
HEADER = struct.Struct("<IIQBBHIBBHI")
HEADER_SIZE = 32


def make_header(seq: int, bits: int = 24, channels: int = 2,
                samples: int = 128, rate: int = 48000,
                flags: int = 0, fec: int = 0) -> bytes:
    return HEADER.pack(MAGIC, seq & 0xFFFFFFFF, seq * 128, bits, channels,
                       samples, rate, flags, fec, 128, 0)


def make_payload(samples: int, channels: int, bits: int, rng: random.Random) -> bytes:
    n = max(0, samples * channels * (bits // 8))
    return bytes(rng.randrange(256) for _ in range(n))


def valid_packet(rng: random.Random, seq: int, bits: int = 24,
                 channels: int = 2, samples: int = 128, flags: int = 0,
                 fec: int = 0) -> bytes:
    header = make_header(seq, bits, channels, samples, 48000, flags, fec)
    return header + make_payload(samples, channels, bits, rng)


def mutate(data: bytes, rng: random.Random) -> bytes:
    b = bytearray(data)
    if not b:
        return bytes(b)
    for _ in range(rng.randint(1, 12)):
        idx = rng.randrange(len(b))
        b[idx] ^= 1 << rng.randrange(8)
    return bytes(b)


def build_packet(rng: random.Random, seq: int, mode: str) -> bytes:
    choice = rng.random()
    if mode == "header":
        choice = min(choice, 0.49)
    elif mode == "mutate":
        choice = 0.5 + choice * 0.49
    elif mode == "state":
        choice = 0.85 + choice * 0.14

    if choice < 0.25:
        # Plausible data packet.
        bits = rng.choice([16, 24, 32])
        ch = rng.choice([1, 2, 2, 2, 3, 8, 16])
        samples = rng.choice([1, 8, 64, 128, 128, 256, 512, 1024])
        return valid_packet(rng, seq, bits, ch, samples)
    if choice < 0.49:
        # Valid header with deliberately short/oversized payload.
        header = make_header(seq, rng.choice([16, 24, 32]), rng.choice([1, 2, 16]),
                             rng.choice([1, 128, 65535]), 48000,
                             rng.randrange(4), rng.randrange(20))
        n = rng.choice([0, 1, 7, 31, 32, 64, 512, 1468, 4096])
        return header + bytes(rng.randrange(256) for _ in range(n))
    if choice < 0.60:
        # Header fields completely random but keep magic.
        raw = bytearray(rng.randrange(256) for _ in range(rng.choice([32, 33, 64, 256])))
        raw[:4] = struct.pack("<I", MAGIC)
        return bytes(raw)
    if choice < 0.75:
        # Random bytes, sometimes with magic at the front.
        n = rng.choice([0, 1, 12, 31, 32, 100, 1500])
        raw = bytearray(rng.randrange(256) for _ in range(n))
        if n >= 4 and rng.random() < 0.5:
            raw[:4] = struct.pack("<I", MAGIC)
        return bytes(raw)
    if choice < 0.90:
        # Mutated otherwise-valid packet.
        base = valid_packet(rng, seq, rng.choice([16, 24, 32]),
                            rng.choice([1, 2, 16]), rng.choice([64, 128, 512]))
        return mutate(base, rng)
    # State abuse: huge jumps, parity flags, backwards/duplicate seq.
    seq2 = seq
    r = rng.random()
    if r < 0.3:
        seq2 = (seq + rng.choice([1, 10, 100, 4096, 100000, 10**9])) & 0xFFFFFFFF
    elif r < 0.5:
        seq2 = (seq - rng.choice([1, 10, 1000])) & 0xFFFFFFFF
    flags = rng.choice([0, 0, 1])
    return valid_packet(rng, seq2, 24, 2, 128, flags, rng.choice([0, 2, 4, 16]))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--binary", required=True)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--rate", type=float, default=1500.0, help="packets per second")
    ap.add_argument("--seed", type=int, default=424242)
    ap.add_argument("--mode", choices=["all", "header", "mutate", "state"], default="all")
    ap.add_argument("--recover-seconds", type=float, default=1.5,
                    help="after fuzzing, send a valid stream and verify recovery")
    ap.add_argument("--out", default="tests/out/fuzz")
    args = ap.parse_args(argv)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stats = out / "receiver_stats.json"
    log = out / "receiver.log"
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    env = dict(os.environ)
    env.update({
        "ULLLAS_TEST_DURATION": f"{args.seconds + 4.0:.2f}",
        "ULLLAS_TEST_STATS": str(stats),
        "ULLLAS_TEST_STATS_JSONL": str(out / "receiver_stats.jsonl"),
        "ULLLAS_TEST_VERBOSE": "1",
        "ULLLAS_TEST_SEED": str(args.seed),
    })
    cmd = [args.binary, "recv", "--backend", "null", "--unicast",
           "--bind", "127.0.0.1", "--port", str(port),
           "--out-channels", "0,1", "--sample-rate", "48000",
           "--bit-depth", "24", "--buffer", "128", "--jitter", "2",
           "--plc", "--fec", "4"]
    log_f = open(log, "wb")
    proc = subprocess.Popen(cmd, cwd=str(Path(args.binary).resolve().parent.parent),
                            env=env, stdout=log_f, stderr=subprocess.STDOUT)
    time.sleep(0.4)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rng = random.Random(args.seed)
    sent = 0
    skipped = 0
    seq = 0
    t0 = time.perf_counter()
    deadline = t0 + args.seconds
    next_tick = t0
    failure = None
    try:
        while time.perf_counter() < deadline:
            if proc.poll() is not None:
                failure = f"receiver exited early with {proc.returncode}"
                break
            mode = args.mode if args.mode != "all" else "all"
            pkt = build_packet(rng, seq, mode)
            try:
                sock.sendto(pkt, ("127.0.0.1", port))
            except OSError as exc:
                # Windows rejects oversized datagrams before they leave the
                # socket; that is a test-generation limit, not a receiver bug.
                if getattr(exc, "winerror", None) == 10040 or getattr(exc, "errno", None) == 90:
                    skipped += 1
                    seq = (seq + 1) & 0xFFFFFFFF
                    continue
                failure = f"send failed: {exc}"
                break
            sent += 1
            seq = (seq + 1) & 0xFFFFFFFF
            # Pace to the requested rate without a busy loop.
            next_tick += 1.0 / max(1.0, args.rate)
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.perf_counter()
        if failure is None:
            # A receiver that survives garbage but has wedged its protocol
            # state is still broken.  Send a fresh valid group and verify it
            # is processed.
            before_packets = 0
            try:
                for line in (out / "receiver_stats.jsonl").read_text().splitlines():
                    row = json.loads(line)
                    before_packets = max(before_packets, int(row.get("packets_rx", 0)))
            except (OSError, ValueError, json.JSONDecodeError):
                pass
            base = 0x80000000
            base -= base % 5
            data_packet = valid_packet(rng, 0, 24, 2, 128, 0, 4)
            for group in range(3):
                seq0 = base + group * 5
                for i in range(4):
                    pkt = bytearray(data_packet)
                    pkt[4:8] = struct.pack("<I", (seq0 + i) & 0xFFFFFFFF)
                    sock.sendto(bytes(pkt), ("127.0.0.1", port))
                parity = bytearray(data_packet)
                parity[4:8] = struct.pack("<I", (seq0 + 4) & 0xFFFFFFFF)
                parity[24] = 1  # PCM_FLAG_PARITY, after 28-byte header? see below
                sock.sendto(bytes(parity), ("127.0.0.1", port))
                sent += 5
            time.sleep(max(0.2, args.recover_seconds))
        if failure is None:
            # Let the receiver's own duration timer finish.
            try:
                proc.wait(timeout=args.seconds + 8)
            except subprocess.TimeoutExpired:
                failure = "receiver HUNG after fuzzing (timeout)"
                proc.kill()
        if failure is None and proc.returncode != 0:
            failure = f"receiver exited {proc.returncode}"
        if failure is None and not stats.exists():
            failure = "receiver did not write stats"
        if failure is None:
            after_packets = 0
            try:
                after_packets = int(json.loads(stats.read_text()).get("packets_rx", 0))
            except (OSError, ValueError, json.JSONDecodeError):
                pass
            if after_packets < before_packets + 4:
                failure = (f"receiver did not recover after fuzzing "
                           f"(packets_rx {before_packets} -> {after_packets})")
            else:
                print(f"[fuzz] recovery check: packets_rx {before_packets} -> {after_packets}",
                      flush=True)
    finally:
        sock.close()
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3)
        log_f.close()

    result = {
        "sent": sent,
        "skipped_oversize": skipped,
        "seconds": args.seconds,
        "returncode": proc.returncode,
        "failure": failure,
        "stats": json.loads(stats.read_text()) if stats.exists() else None,
        "passed": failure is None,
    }
    (out / "fuzz_result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if failure is None else 1


if __name__ == "__main__":
    raise SystemExit(main())
