# ULLLAS test suite

This suite tests the real sender -> UDP -> receiver -> jitter-buffer/PLC/FEC/SRC
pipeline **without audio hardware**, so it runs on Windows, Linux and macOS
(including headless CI runners).  Only the sound card is replaced by a
deterministic WAV backend.

```
tests/
├── test_backend.c          headless "null" AudioBackend (WAV in/out, paced clock)
├── test_report.c           what the headless build reports: JSON counters, per-callback telemetry
├── unit_tests.c            protocol/PCM/FEC/PLC/ring-buffer/SRC/clock-estimator/drift-control unit tests
├── stream_tests.c          whole receiver (receiver.c) under a virtual clock: outages, jitter, drift, bursts
├── asio_backend_tests.cpp  ASIO backend against a scripted driver (Windows)
├── fuzz/fuzz_protocol.c    libFuzzer target for the portable packet/DSP code
└── tools/
    ├── gen_signals.py      deterministic tone/sweep/multitone/noise probes
    ├── netem_proxy.py      userspace UDP network emulator
    ├── fanout_proxy.py     one sender stream -> many receiver branches
    ├── analyze_audio.py    objective audio-quality metrics
    ├── run_suite.py        end-to-end scenario runner + report
    ├── compare_reports.py  before/after metric comparison
    ├── drift_bench.py      clock-drift stress benchmark (ramps, combined ±3000 ppm, large buffers)
    ├── plot_measurements.py  measures latency, CPU load and transparency, draws docs/measurements.png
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

`ctest --test-dir build` runs all C tests in about a second.  Timing-dependent
receiver behaviour belongs in `stream_tests.c`: it runs the real receiver
(`receiver.c` and everything below it), replaces the clock and feeds packets
directly, so minutes of streaming take milliseconds and give the same result
every time.  The drift control (`drift_ctl.c`) is pure arithmetic and has its own
tests against a simulated buffer in `unit_tests.c`.

Whether audio passes unchanged is checked there too: `test_chain_is_transparent`
compares the receiver's output with the sender's input, bit for bit or, with
`--drift-comp`, with the exact value at every played position.  The matching tests
of the resampler up to 20 kHz, the 16-bit dither and the concealment are in
`unit_tests.c`.  The end-to-end probes stop at 10 kHz, so they do not notice a
defect in the treble.

For a change that must not alter behaviour, compare the simulator's trace before
and after.  It covers every output sample and the state after every callback, in
all test scenarios plus 400 random ones:

```bash
./build/ulllas_stream_test --trace before.txt   # old build
./build/ulllas_stream_test --trace after.txt    # new build
cmp before.txt after.txt
```

Both builds have to come from the same compiler and options.  `--trace FILE 1/6`
to `6/6` write the trace in parts that can run at the same time.

The oracle self-tests prove that the analyzer is sensitive to known defects:

```bash
python -m unittest discover -s tests/tools -p "test_*.py" -v
```

They mutate a clean capture (early death, 48/96/128/480/960-frame gaps,
one-channel dropout, one-channel attenuation, channel swap, gain change, DC
offset, marker loss, delayed output, wrong restart segment, dead proxy
recovery) and assert that `evaluate()` rejects each mutation.  The netem contract tests
check loss accounting, `preserve_order`, blackout and silent profiles.

The runner prints one PASS line per scenario and writes:

- `tests/out/latest/report.md` — human/agent-readable table
- `tests/out/latest/results.json` — all metrics, gate class, receiver counters, netem counters
- `<scenario>/received.wav` — receiver output
- `<scenario>/capture.png` — waveform/error/spectrogram plot
- `<scenario>/receiver.log`, `sender.log`, `proxy.log`, `receiver_stats.json`

A scenario is `PASS` only when its gate class passes.  Nothing is excluded or
downgraded: a confirmed product defect fails the scenario, the job and the
run.  Failed scenarios are also written to `<out>/FINDINGS.md` for the local
findings ledger.  `results.json` carries a `gate` field per scenario (`strict`,
`smoke`, `diagnostic`, `control`, `expected`, `sensitivity` or `harness`) plus
`strict_total`/`strict_passed`.

Every failure counts; nothing is repeated.  The report also shows the longest
time one of the processes was kept from running ("Machine: longest stall"),
which helps to tell an overloaded machine from a product defect.

`--quick` is the deterministic CI matrix (5 clean-quality scenarios) using a larger 2048-frame/jitter-8 safety buffer because hosted runners cannot schedule the tight 2.7 ms callback cadence reliably.  The full Linux matrix uses the tight default 128-frame/jitter-2 settings for the strict quality gate.
`--full` adds formats, buffer/jitter sizes, clock-drift directions, marker
latency, multi-receiver fan-out, buffer soak diagnostics, more network
profiles and restart tests.  `--repeat N` repeats the matrix for stress runs.
Scenarios run in parallel (`--jobs N`, default depends on the CPU count; use
`--jobs 1` for a serial run).  Every scenario has its own processes, ports and
output directory.  `--shard K/N` runs one of N balanced parts of the matrix; CI
uses it to spread the full matrix over several machines.
`--no-plots` skips PNG generation for faster headless runs (the JSON/report
metrics are unchanged).

Notable full-matrix groups:

- `clean_*`, `clean_multitone_24`, `clean_sweep_24`, `clean_noise_bw_24`: strict clean gates on tone, multi-tone, sweep and band-limited-noise probes.
- `clean_4ch`, `clean_44k1`, `clean_96k`, `clean_float64`, `clean_wav16/24/32`: channel count, sample-rate and input-format coverage.
- `clean_4ch_reversed_map`: simulated non-sequential `--out-channels` mapping; `format_mismatch`: bit-depth mismatch must not decode silently.
- `clean_drift_comp_0ppm`: 0 ppm drift-comp control.
- `drift_measure_tx_minus_500ppm`: validates the buffer-slope drift estimator against a known clock error.
- `drift_comp_tx/rx_*`, `drift_comp_*_1500ppm`, `drift_comp_pitch_*`: independent sender/receiver clock errors in both directions; quality/pitch/buffer failures are real test failures.
- `drift_comp_rx_plus_1500ppm_jitter1` / `drift_comp_tx_minus_1500ppm_jitter1`: one-packet jitter cushion with an independent clock in both directions; a full 256-frame output block must still be produced from the retained cushion when a packet-arrival boundary lands late, without increasing buffer target or latency.
- `drift_comp_sched_jitter_rx_jitter1`: deterministic receiver callback timestamp jitter on a one-packet drift-comp stream; untrusted clock-rate fits must be ignored instead of driving the SRC ratio into a buffer-starving limit cycle.
- `drift_comp_jitter1_blackout_recovery`: after an outage drains the one-packet cushion, drift-comp must re-prime the full jitter target instead of accumulating hundreds of follow-on underruns during a slow trim recovery.
- `drift_no_comp_tx_minus_1500ppm`: a sensitivity control; the suite requires the uncompensated stream to actually degrade.
- `buffer_soak_0ppm`: 0 ppm drift-comp buffer gate.
- `buffer_soak_tx_plus_100`, `buffer_soak_tx_minus_1500ppm`, `buffer_soak_jitter4`: buffer-stability and fidelity gates.
- `buffer_soak_jitter`: diagnostic load; reports empty/underrun events without failing.
- `latency_clean_markers` / `latency_wifi_markers`: marker latency distribution with 20/40 ms gates.
- `wifi_plc`, `wifi_no_plc`, `wifi_fec4`, `wifi_fec8`, `lossy_nofec`: feature and control pairs; FEC must show recoveries and PLC must beat the no-PLC control on silence.
- `reorder_no_features`: the non-FEC reorder path. It is a control/limitation
  gate: gaps are concealed immediately and late packets are dropped so no
  reorder-hold latency is added to the live path.
- `sender_restart_early`: restart below the receiver's sequence heuristic threshold.
- `multi_clean_3`, `multi_mixed_loss_3`, `multi_recovery_3`, `multi_sender_restart_3`: one sender feeding three independent receivers, with per-receiver quality and marker-latency gates.
- `proxy_crash`, `receiver_restart`: recovery must remain active through the end of the capture, not just produce one early segment; proxy restart must produce second-proxy stats and a second segment.
- `receiver_restart_forced_error`: forces the restarted receiver to fail and checks that the harness reports it rather than falling back.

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
rights (unlike `tc netem` or WinDivert).  Loss/latency profiles such as `wifi`
and `lossy` preserve packet order; only the profiles explicitly meant to test
reordering (`reorder`, `bad_wifi`, `chaos`) can change it.  The proxy logs
received/sent/dropped/duplicated/reordered/corrupted/truncated counts and the
dropped sequence numbers to `proxy.json`, so a test failure can be correlated
with the exact network event.

Process kills simulate crashes/restarts: the suite can hard-kill and restart
the sender, receiver or proxy mid-stream.  A real power loss/OS shutdown is
not safe to automate on a developer machine; run the same suite in a VM or CI
runner for that, or simulate the network path disappearing with the outage
profiles.

## Objective audio-quality metrics

`analyze_audio.py` compares the receiver WAV with the known sender probe:

- output active end and duration coverage (a stream that dies early cannot look healthy)
- marker-based end-to-end audio roundtrip latency (sender capture callback to
  receiver playback callback; min/median/p95/max/std over many clicks)
- clock drift (sub-sample windowed cross-correlation plus sender/receiver rate
  estimates)
- pitch deviation in cents over time (to see buffer automation bending pitch)
- high-rate buffer telemetry: ring fill, SRC FIFO, target, ratio, underruns,
  first empty event after settling, and its before/after buffer context
- buffer drift: what the sender's device delivers minus what the receiver
  consumes, plus audio the receiver inserted or lost.  It is calculated from the
  sender's own clock, not from the level alone: that one also depends on whether
  a callback runs just before or just after a packet arrives
- global SNR and per-block segmental SNR with coverage: low-correlation blocks
  are included as floor values, and the aligned fraction is reported/gated
- p10 and median segmental SNR; `bad_segment_count` and `unaligned_segment_count`
- THD / THD+N for tone probes
- dropout events at 1 ms resolution and total/max duration
- exact digital-silence runs (PLC gaps), including the run locations
- click/glitch events and peak level; total clicks and gap-edge clicks are
  reported separately
- clipping, peak/RMS level, DC offset, per-channel gain and channel-swap detection
- `best_tail_match`: waveform match after an outage/restart, independent of
  the absolute timeline
- receiver counters (lost/recovered/dups/reorders/underruns) and netem counters
- a letter grade (A–F) and PASS/FAIL reasons

Grades are a convenience; the JSON contains the raw numbers.  Clean scenarios
are gated on coverage, aligned fraction, median/p10 segmental SNR, zero
interior dropouts/digital silence, zero clicks, gain, clipping and no channel
swap.  A clean 24/32-bit capture should be effectively bit-exact after
alignment; 16-bit is limited by quantization noise.  Impaired scenarios have
separate, explicit thresholds; stress/diagnostic/control scenarios are not
counted as fidelity passes.

Clock-drift/quality scenarios are gated on measured SNR, p10, pitch, buffer
minimum/p5, empty events, underruns and SRC ratio movement.  A 0 ppm control
(`clean_drift_comp_0ppm`) must stay clean; a real-drift control with
compensation disabled must actually degrade.  Failures are never suppressed;
the local `FINDINGS.md` ledger explains them, but they still fail the run.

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
- `buffer_soak_jitter4`: a strict buffer-and-quality drift-comp soak with
  `--jitter 4` on a clean network; `buffer_soak_jitter` remains the lossy
  diagnostic variant.
- `drift_no_comp_tx_minus_1500ppm`: sensitivity control; it fails the run if
  the configured drift does not actually produce degradation.
- `clean_drift_comp_0ppm`: a 0 ppm control; a correct drift-comp path should
  be transparent.

The drift suite uses 1500 ppm for 10 s (or 200 ppm for 10 s in the legacy
cases); 200 ppm for 10 s is only 2 ms of accumulated error and is below the
5.33 ms jitter target, so it is a survival test, not a proof of drift handling.

After changing the buffer/drift code, rerun a scenario into a new directory and
compare before/after:

```bash
python tests/tools/compare_reports.py \
  --before tests/out/before/results.json \
  --after  tests/out/after/results.json
```

For dedicated drift-stability stress runs (constant/opposite ±1500 ppm clocks,
±3000 ppm combined error, 100 ppm/s thermal ramps, 2048-frame buffers and a
30 s soak), run the same real pipeline with:

```bash
python tests/tools/drift_bench.py --binary build/ulllas_test.exe \
  --out tests/out/drift_bench/after
```

It reports buffer-fill centre/drift, SRC ratio ripple and tracking error,
underruns/empty events, pitch wobble and audio fidelity for each scenario.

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
   rate.  After the fuzz phase it sends a fresh valid group and verifies that
   `packets_rx` increases; a receiver that survives garbage but has wedged its
   protocol state still fails.

`run_suite.py --fuzz` runs the black-box fuzzer after the scenario matrix.

## Testing on other operating systems without a second PC

- **Linux/macOS in CI**: `.github/workflows/tests.yml` builds and runs the
  unit + quick E2E suite on `windows-latest`, `ubuntu-22.04` and `macos-15`,
  runs the oracle/backend/netem self-tests, and runs the full strict matrix on
  Linux.  Product defects fail the run; they are not excluded from the CI gate.
  The fuzz job also builds ASAN/UBSAN test binaries and runs libFuzzer.  The headless backend paces callbacks from wall-clock
  deadlines; on macOS it uses `mach_wait_until()` plus a QoS class because
  hosted runners coalesce short `nanosleep()` intervals.  The report's
  "Backend timing" line shows late and busy callback times if a runner is
  overloaded.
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
| `ULLLAS_TEST_TX_CLOCK_RAMP_PPM_PER_S` | sender gradual clock change (thermal drift) |
| `ULLLAS_TEST_RX_CLOCK_RAMP_PPM_PER_S` | receiver gradual clock change |
| `ULLLAS_TEST_CLOCK_RAMP_PPM_PER_S` | fallback ramp for both clock roles |
| `ULLLAS_TEST_TELEMETRY` | receiver buffer/ratio JSONL telemetry |
| `ULLLAS_TEST_AUDIO_STATS` | actual callback rate/clock summary JSON |
| `ULLLAS_TEST_MARKER_EVERY_MS` | inject a latency marker click every N ms |
| `ULLLAS_TEST_MARKER_EVENTS` | sender marker wall-clock event log |
| `ULLLAS_TEST_JITTER_MS` | extra callback delay (milliseconds) |
| `ULLLAS_TEST_JITTER_PROB` | probability of that delay per callback |
| `ULLLAS_TEST_CALLBACK_BURST` | run N callbacks back-to-back every N periods (bursty software ASIO engines) |
| `ULLLAS_TEST_RESTART_AT` | seconds until the backend asks once for a re-init (ASIO reset request) |
| `ULLLAS_TEST_SEED` | deterministic jitter seed |
| `ULLLAS_TEST_STATS` | final JSON counters path |
| `ULLLAS_TEST_STATS_JSONL` | periodic JSONL counters path |
| `ULLLAS_TEST_VERBOSE` | print one summary line at finish |

## What the suite has caught / what it now proves

The suite has driven fixes for several real defects:

- a one-packet WiFi reorder was mistaken for a sender restart, resetting the
  whole ring buffer and destroying audio (`reorder_no_features` now exercises
  the non-FEC path);
- FEC data sequence numbers skip parity packets, so the non-FEC gap filler was
  inserting a bogus PLC block after every FEC group;
- FEC flushed as soon as parity arrived, so parity overtaking the last data
  packet turned a harmless reorder into an unrecoverable loss;
- an empty parity slot was counted as lost audio and generated PLC;
- a hostile huge sequence jump could make the receiver loop for hours;
- Windows `WSAEMSGSIZE`/`WSAECONNRESET` on UDP receive killed the receiver;
- the drift SRC controller measured only the ring buffer (not its own FIFO),
  bent the pitch, and starved the converter; FEC also under-primed the ring.

The strengthened gates now also prove that a stream cannot die early, a
short zero gap or one-channel dropout cannot pass clean, FEC must actually
recover packets, PLC must reduce silence relative to its control, feature
pairs are compared, and drift controls must actually degrade.  Confirmed
product failures are recorded in the local, gitignored `FINDINGS.md` and also
fail the run.

Documented limitations (marked `stress`/`control`, not fidelity passes):
packet reordering without FEC drops late packets immediately (no reorder-hold
latency; `reorder_no_features` is a control gate), and `--drift-comp`
combined with FEC plus heavy bursts is fragile.  Real ASIO/CoreAudio/JACK
devices still need a hardware smoke test.

## CI

`.github/workflows/tests.yml` runs on pushes/PRs and can be triggered
manually.  The full Linux matrix is split over eight runners (`--shard K/8`),
one scenario at a time on each.  Every job uploads its report directory
(reports, WAVs, logs) even when it fails, so the first thing to inspect is
`report.md` and the scenario logs.
