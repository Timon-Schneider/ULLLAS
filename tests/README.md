# ULLLAS test suite

This suite tests the real sender -> UDP -> receiver -> jitter-buffer/PLC/FEC/SRC
pipeline **without audio hardware**, so it runs on Windows, Linux and macOS
(including headless CI runners).  Only the sound card is replaced by a
deterministic WAV backend.

```
tests/
├── test_backend.c          headless "null" AudioBackend (WAV in/out, paced clock)
├── unit_tests.c            protocol/PCM/FEC/PLC/ring-buffer/SRC unit tests
├── fuzz/fuzz_protocol.c    libFuzzer target for the portable packet/DSP code
└── tools/
    ├── gen_signals.py      deterministic tone/sweep/multitone/noise probes
    ├── netem_proxy.py      userspace UDP network emulator
    ├── fanout_proxy.py     one sender stream -> many receiver branches
    ├── analyze_audio.py    objective audio-quality metrics
    ├── run_suite.py        end-to-end scenario runner + report
    ├── compare_reports.py  before/after metric comparison
    └── fuzz_udp.py         black-box UDP protocol fuzzer
```

## Quick start

Install the Python dependencies first:

```bash
python -m pip install -r tests/tools/requirements.txt
```

From the repository root:

```powershell
# Windows (UCRT64 terminal or any shell with GCC/CMake in PATH)
cmake -S . -B build -DULLLAS_BUILD_TESTS=ON
cmake --build build --target ulllas_test ulllas_unit
.\build\ulllas_unit.exe
python tests/tools/run_suite.py --quick --out tests/out/latest
```

```bash
# Linux / macOS
cmake -S . -B build -DULLLAS_BUILD_TESTS=ON
cmake --build build --target ulllas_test ulllas_unit
./build/ulllas_unit
python3 tests/tools/run_suite.py --quick --out tests/out/latest
```

The runner prints a PASS/FAIL line per scenario and writes:

- `tests/out/latest/report.md` — human/agent-readable table
- `tests/out/latest/results.json` — all metrics, receiver counters, netem counters
- `<scenario>/received.wav` — receiver output
- `<scenario>/capture.png` — waveform/error/spectrogram plot
- `<scenario>/receiver.log`, `sender.log`, `proxy.log`, `receiver_stats.json`

`--quick` is the CI-friendly matrix (~8 scenarios). `--full` adds formats,
buffer/jitter sizes, clock-drift directions, marker latency, multi-receiver
fan-out, buffer soak diagnostics, more network profiles and restart tests.
`--repeat N` repeats the matrix for stress runs. `--no-plots` skips PNG
generation for faster headless runs (the JSON/report metrics are unchanged).

Notable full-matrix groups:

- `latency_clean_markers` / `latency_wifi_markers`: click-marker latency
  distribution through the real audio pipeline.
- `drift_comp_tx_*`, `drift_comp_rx_*`: independent sender/receiver clock
  errors in both directions, with pitch/buffer telemetry.
- `buffer_soak_tx_plus_100`: 30 s strict buffer-stability gate.
- `buffer_soak_jitter`: 30 s diagnostic under loss + drift; reports the exact
  empty-after-settle events without failing the matrix.
- `buffer_soak_jitter4`: same load with `--jitter 4`, strict gate.
- `multi_clean_3`, `multi_mixed_loss_3`, `multi_recovery_3`,
  `multi_sender_restart_3`: one sender feeding three independent receivers,
  including receiver and sender crash/restart recovery.

## Why a userspace network emulator?

`netem_proxy.py` relays UDP from the sender to the receiver and applies:

| Profile | Behaviour |
|---|---|
| `clean` / `lan` | negligible delay, no loss |
| `wifi` / `lossy` | 1–2 % loss, small delay/jitter |
| `bursty` | correlated burst loss |
| `congested` | 25 ms base delay + jitter + loss |
| `reorder` | delay variation large enough to reorder packets |
| `blackout` | scheduled full outage, then recovery |
| `cutoff` | longer scheduled outage |
| `random_cutoff` | randomly scheduled outages (interval and length randomised by seed) |
| `chaos` | loss + bursts + duplicates + corruption + truncation + outage |
| `silent` | drops everything |

It works identically on Windows, Linux and macOS and needs no administrator
rights (unlike `tc netem` or WinDivert).  It logs received/sent/dropped/
duplicated/reordered/corrupted/truncated counts and the dropped sequence
numbers to `proxy.json`, so a test failure can be correlated with the exact
network event.

Process kills simulate crashes/restarts: the suite can hard-kill and restart
the sender, receiver or proxy mid-stream.  A real power loss/OS shutdown is
not safe to automate on a developer machine; run the same suite in a VM or CI
runner for that, or simulate the network path disappearing with the outage
profiles.

## Objective audio-quality metrics

`analyze_audio.py` compares the receiver WAV with the known sender probe:

- marker-based end-to-end audio roundtrip latency (sender capture callback to
  receiver playback callback; min/median/p95/max/std over many clicks)
- clock drift (windowed cross-correlation plus sender/receiver rate estimates)
- pitch deviation in cents over time (to see buffer automation bending pitch)
- high-rate buffer telemetry: ring fill, SRC FIFO, target, ratio, underruns,
  first empty event after settling, and its before/after buffer context
- global SNR and per-block segmental SNR, with local lag tracking so a single
  dropout does not make the rest of the stream look distorted
- THD / THD+N for tone probes
- dropout events and total/max duration
- exact digital-silence runs (PLC gaps)
- click/glitch count and peak level (broadband error impulses)
- clipping, peak/RMS level, DC offset, channel-swap detection
- `best_tail_match`: waveform match after an outage/restart, independent of
  the absolute timeline
- receiver counters (lost/recovered/dups/reorders/underruns) and netem counters
- a letter grade (A–F) and PASS/FAIL reasons

Grades are a convenience; the JSON contains the raw numbers.  A clean capture
at 24/32-bit should be bit-exact after alignment (SNR > 100 dB, zero
dropouts/clicks).  16-bit is limited by quantization noise (~78 dB segmental
SNR in the default probe).

Clock-drift scenarios (`expect=drift`) pass on survival/no-dropout criteria and
still report the measured SNR/grade; the slow drift-control loop is allowed to
show fidelity limits without making the whole matrix flaky.

## Multiple receivers

`fanout_proxy.py` duplicates one sender stream to several receiver ports.  Each
branch can sit behind its own `netem_proxy.py`, so one sender can feed three
receivers with clean, lossy and bursty paths simultaneously.  The
`multi_*` scenarios also kill and restart one receiver while the others keep
playing, then check every receiver's WAV, buffer telemetry and marker latency.

This tests the sender fan-out and receiver independence.  It is not a
replacement for a real multicast/NIC test; it deliberately removes switch and
NIC behaviour from the equation so failures point at ULLLAS.

## Latency and clock-drift diagnostics

Latency scenarios inject a click every 500 ms at the sender capture callback
and log its wall-clock time.  The receiver logs the wall-clock time of every
output callback in `receiver_telemetry.jsonl`.  Matching the click in the
output WAV to that callback gives a true capture-to-playback latency
distribution (min/median/p95/max/std), including sender/receiver pacing, not
just a cross-correlation offset.  This is the full software audio path from
sender capture to receiver playback; a true microphone -> speaker -> microphone
two-way loop additionally needs a real hardware/VB-Cable loopback.

Clock-drift scenarios set **sender and receiver clock errors independently**
(`ULLLAS_TEST_TX_CLOCK_PPM`, `ULLLAS_TEST_RX_CLOCK_PPM`).  `--drift-comp` now
uses a least-squares sender/receiver rate estimate as feed-forward plus a slow
buffer trim; it does not reserve extra playback buffers.  The report includes:

- pitch deviation (cents) over the session
- buffer target/min/p5/median, SRC ratio range and slew
- empty-after-settle events, with the maximum buffer before/after and ratio
- `buffer_soak_jitter`: a diagnostic run that intentionally keeps `--jitter 2`
  under 2 % loss and receiver clock drift.  It reports buffer empty events but
  does not fail the matrix.
- `buffer_soak_jitter4`: the same run with `--jitter 4`, also diagnostic.
  This shows whether extra jitter headroom removes the empty events without
  turning an OS scheduling hiccup into a flaky matrix failure.  The strict
  regression gate is `buffer_soak_tx_plus_100` (clean path, no packet loss).

After changing the buffer/drift code, rerun a scenario into a new directory and
compare before/after:

```bash
python tests/tools/compare_reports.py \
  --before tests/out/before/results.json \
  --after  tests/out/after/results.json
```

The table includes grade, segmental SNR, dropouts, clicks, pitch, buffer empty
events, buffer minimum and marker latency.

## Fuzzing

Two layers:

1. **libFuzzer** (coverage-guided, ASAN/UBSAN) on `pcm_proto`, `fec`, `plc` and
   `drift_src`:

   ```bash
   cmake -S . -B build-fuzz -DULLLAS_BUILD_TESTS=ON \
         -DULLLAS_BUILD_FUZZERS=ON -DCMAKE_C_COMPILER=clang
   cmake --build build-fuzz --target ulllas_fuzz_protocol
   ./build-fuzz/ulllas_fuzz_protocol -max_total_time=120
   ```

2. **Black-box UDP fuzzing** of the real receiver socket loop (works on any
   OS, no Clang required):

   ```powershell
   python tests/tools/fuzz_udp.py --binary build\ulllas_test.exe --seconds 20
   ```

   It sends malformed headers, truncated payloads, random lengths, huge
   sequence jumps, duplicates, parity flags and mutated packets at a configurable
   rate.  The receiver must survive, exit cleanly and write stats.

`run_suite.py --fuzz` runs the black-box fuzzer after the scenario matrix.

## Testing on other operating systems without a second PC

- **Linux/macOS in CI**: `.github/workflows/tests.yml` builds and runs the same
  unit + quick E2E suite on `windows-latest`, `ubuntu-22.04` and `macos-15`.
  This catches portability, compiler and platform-socket differences.  The
  Linux job also builds ASAN/UBSAN test binaries and runs libFuzzer.
- **Local Linux**: install a WSL2 distro (or Docker Desktop) and run the Linux
  commands there.  No project copy is needed; use the checkout from Windows.
- **Local macOS**: not virtualisable here; use the CI macOS job or a Mac.
- **Real audio backends** (ASIO/CoreAudio/JACK) still need a smoke test on
  hardware.  The headless suite exercises everything above the backend and the
  CI jobs compile the real backend code on each OS.

## Test backend environment variables

These are only read when `ulllas_test` is built with `ULLLAS_TEST_BACKEND`
(the normal `ulllas` binary ignores them):

| Variable | Meaning |
|---|---|
| `ULLLAS_TEST_WAV_IN` | sender source WAV (16/24/32-bit PCM or float32/64) |
| `ULLLAS_TEST_WAV_OUT` | receiver output WAV (32-bit PCM) |
| `ULLLAS_TEST_DURATION` | seconds before the backend asks main() to stop |
| `ULLLAS_TEST_TX_CLOCK_PPM` | sender clock error; positive = faster |
| `ULLLAS_TEST_RX_CLOCK_PPM` | receiver clock error; positive = faster |
| `ULLLAS_TEST_CLOCK_PPM` | fallback for both clock roles |
| `ULLLAS_TEST_CLOCK_RAMP_PPM_PER_S` | gradual clock change (thermal drift) |
| `ULLLAS_TEST_TELEMETRY` | receiver buffer/ratio JSONL telemetry |
| `ULLLAS_TEST_AUDIO_STATS` | actual callback rate/clock summary JSON |
| `ULLLAS_TEST_MARKER_EVERY_MS` | inject a latency marker click every N ms |
| `ULLLAS_TEST_MARKER_EVENTS` | sender marker wall-clock event log |
| `ULLLAS_TEST_JITTER_MS` | extra callback delay (milliseconds) |
| `ULLLAS_TEST_JITTER_PROB` | probability of that delay per callback |
| `ULLLAS_TEST_SEED` | deterministic jitter seed |
| `ULLLAS_TEST_STATS` | final JSON counters path |
| `ULLLAS_TEST_STATS_JSONL` | periodic JSONL counters path |
| `ULLLAS_TEST_VERBOSE` | print one summary line at finish |

## What the suite has already caught

The first runs found and drove fixes for several real defects:

- a one-packet WiFi reorder was mistaken for a sender restart, resetting the
  whole ring buffer and destroying audio;
- FEC data sequence numbers skip parity packets, so the non-FEC gap filler was
  inserting a bogus PLC block after every FEC group;
- FEC flushed as soon as parity arrived, so parity overtaking the last data
  packet turned a harmless reorder into an unrecoverable loss;
- an empty parity slot was counted as lost audio and generated PLC;
- a hostile huge sequence jump could make the receiver loop for hours;
- Windows `WSAEMSGSIZE`/`WSAECONNRESET` on UDP receive killed the receiver;
- the drift SRC controller measured only the ring buffer (not its own FIFO),
  bent the pitch, and starved the converter; FEC also under-primed the ring;
- with `--jitter 2`, 2 % loss + receiver clock drift + a short scheduler stall
  emptied the ring three times and bent pitch by up to ~15 cents; the same
  30 s run with `--jitter 4` had zero empty events and <1 cent pitch.

Known limitations the report still exposes (marked `stress`, not failures):
packet reordering without FEC still drops late packets, and `--drift-comp`
combined with FEC plus heavy bursts is fragile.  Real ASIO/CoreAudio/JACK
devices still need a hardware smoke test.

## CI

`.github/workflows/tests.yml` runs on pushes/PRs and can be triggered
manually.  It uploads `tests/out/ci` (reports, WAVs, logs) even when a job
fails, so the first thing to inspect is `report.md` and the scenario logs.
