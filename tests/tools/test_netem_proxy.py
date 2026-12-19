#!/usr/bin/env python3
"""Contract tests for the userspace network emulator."""

from __future__ import annotations

import argparse
import struct
import unittest

from netem_proxy import Emulator, HEADER_SIZE, HEADER_STRUCT, ULLB_MAGIC


def make_packet(seq: int, payload: bytes = b"\x01" * 128) -> bytes:
    return HEADER_STRUCT.pack(ULLB_MAGIC, seq, seq * 128, 24, 2, 128,
                              48000, 0, 0, 128, 0) + payload


def args_for(profile: str) -> argparse.Namespace:
    return argparse.Namespace(
        profile=profile,
        delay_ms=None, jitter_ms=None, loss=None, duplicate=None,
        corrupt=None, truncate=None, burst_start=None,
        blackout_every_s=None, blackout_len_s=None,
        outage_start_s=None, outage_len_s=None, mute=False,
        seed=1234, listen="127.0.0.1:0", forward="127.0.0.1:9",
        stats_json="", stats_jsonl="", verbose=False, duration=0,
        kill_after=0,
    )


class NetemContractTests(unittest.TestCase):
    def test_lossy_profile_drops_but_accounts(self) -> None:
        emu = Emulator(args_for("lossy"))
        try:
            returned = 0
            n = 2000
            for i in range(n):
                copies = emu.impair(make_packet(i), i * 0.001)
                returned += len(copies)
            self.assertEqual(emu.stats.received, n)
            self.assertGreater(emu.stats.dropped_loss, 0)
            self.assertEqual(returned + emu.stats.dropped_loss, n)
            self.assertEqual(emu.stats.duplicated, 0)
        finally:
            emu.sock.close()

    def test_preserve_order_enforces_non_decreasing_release(self) -> None:
        emu = Emulator(args_for("lossy"))
        try:
            for i in range(200):
                for data, hdr, delay in emu.impair(make_packet(i), i * 0.001):
                    emu.enqueue(data, hdr, delay, i * 0.001)
            # Heap tuple order is (release, counter); check by counter.
            ordered = sorted(emu.queue, key=lambda x: x[1])
            releases = [x[0] for x in ordered]
            self.assertEqual(releases, sorted(releases))
        finally:
            emu.sock.close()

    def test_blackout_window(self) -> None:
        emu = Emulator(args_for("blackout"))
        try:
            before = emu.impair(make_packet(0), 1.0)
            inside = emu.impair(make_packet(1), 3.5)
            after = emu.impair(make_packet(2), 6.0)
            self.assertEqual(len(before), 1)
            self.assertEqual(len(inside), 0)
            self.assertEqual(len(after), 1)
            self.assertGreaterEqual(emu.stats.dropped_outage, 1)
        finally:
            emu.sock.close()

    def test_chaos_profile_accounting(self) -> None:
        args = args_for("clean")
        args.duplicate = 0.2
        emu = Emulator(args)
        try:
            returned = 0
            for i in range(1200):
                returned += len(emu.impair(make_packet(i), i * 0.001))
            dropped = sum(int(getattr(emu.stats, k)) for k in
                          ("dropped_loss", "dropped_burst", "dropped_blackout",
                           "dropped_outage", "dropped_mute"))
            self.assertGreater(emu.stats.duplicated, 0)
            self.assertEqual(emu.stats.received - dropped + emu.stats.duplicated,
                             returned)
        finally:
            emu.sock.close()

    def test_silent_drops_everything(self) -> None:
        emu = Emulator(args_for("silent"))
        try:
            for i in range(10):
                self.assertEqual(emu.impair(make_packet(i), i * 0.01), [])
            self.assertEqual(emu.stats.dropped_mute, 10)
        finally:
            emu.sock.close()

    def test_packet_header_is_recognized(self) -> None:
        # Guard against the emulator parsing a different header layout than
        # fuzz_udp/run_suite use.
        self.assertEqual(HEADER_SIZE, struct.calcsize("<IIQBBHIBBHI"))
        self.assertEqual(HEADER_SIZE, 32)

    def test_packet_sample_size_telemetry(self) -> None:
        emu = Emulator(args_for("clean"))
        try:
            packet_sizes = [128, 128, 16, 240]
            for i, ns in enumerate(packet_sizes):
                payload = b"\x01" * (ns * 2 * 3)
                pkt = HEADER_STRUCT.pack(ULLB_MAGIC, i, i * ns, 24, 2, ns,
                                         48000, 0, 0, 128, 0) + payload
                emu.impair(pkt, i * 0.001)
            d = emu.stats.as_dict()
            self.assertEqual(d["min_num_samples"], 16)
            self.assertEqual(d["max_num_samples"], 240)
            self.assertEqual(d["sample_packets"], 4)
            self.assertAlmostEqual(d["mean_num_samples"], 128.0)
        finally:
            emu.sock.close()


if __name__ == "__main__":
    unittest.main()
