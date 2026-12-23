# ULLLAS — Ultra Low Latency LAN Audio Streamer

Point-to-multipoint uncompressed audio streaming over LAN with ASIO (Windows), CoreAudio (macOS), and JACK (Linux) backends. Designed for the lowest possible latency. Stream your microphone or game audio from one PC to another, or broadcast to multiple receivers.

## Download and Run

Pre-built binaries are available on the **[Releases](https://github.com/Timon-Schneider/ULLLAS/releases)** page, or use the direct links below:

| Platform | File | Download |
|---|---|---|
| Windows | `ulllas.exe` | [Download](https://github.com/Timon-Schneider/ULLLAS/releases/latest/download/ulllas.exe) |
| macOS | `ULLLAS.dmg` | [Download](https://github.com/Timon-Schneider/ULLLAS/releases/latest/download/ULLLAS.dmg) |
| Linux | `ulllas` | [Download](https://github.com/Timon-Schneider/ULLLAS/releases/latest/download/ulllas) |

### Windows

1. Download `ulllas.exe`
2. Open a terminal (Command Prompt or PowerShell) in the download folder
3. Run:
   ```
   .\ulllas.exe send --list-devices
   ```

### macOS (Intel / Apple Silicon)

The `.dmg` ships a **universal binary** — runs natively on both Intel Macs and Apple Silicon (M1/M2/M3/M4).

> **Note:** The app is **not signed**, so macOS will block it on first launch.

1. Download the `.dmg` file
2. Open the `.dmg` and drag `ulllas.app` to your Applications folder
3. **First launch only:** Right-click (or Ctrl+click) the app in Applications and select **Open**, then click **Open** in the dialog
4. After that, you can launch the app normally
5. Run from the command line:
   ```
   /Applications/ulllas.app/Contents/MacOS/ulllas send --list-devices
   ```

### Linux

1. Download the `ulllas` binary (no file extension)
2. Make it executable:
   ```
   chmod +x ulllas
   ```
3. Run:
   ```
   ./ulllas send --list-devices
   ```

---

## Usage

### List available audio devices

```bash
ulllas send --list-devices
ulllas send --backend jack --list-devices
```

### Sender (capture audio and stream to network)

```bash
# Default multicast (group 239.77.77.77, port 9000) — sender and receiver auto-config
ulllas send --in-channels 0,1
ulllas recv --out-channels 0,1

# Custom multicast group
ulllas send --in-channels 0,1 --target 239.77.77.77
ulllas recv --out-channels 0,1 --target 239.77.77.77

# Custom port (both sides must match)
ulllas send --in-channels 0,1 --port 9001
ulllas recv --out-channels 0,1 --port 9001

# Single channel (mono), specific device, lower latency
ulllas send --device "Focusrite" --in-channels 0 --buffer 64

# Unicast mode (point-to-point over specific interface)
ulllas send --in-channels 0,1 --target 192.168.1.100 --unicast --iface 192.168.1.10
```

### Receiver (receive network audio and play locally)

```bash
# Default multicast receive (auto-joins group 239.77.77.77, port 9000)
ulllas recv --out-channels 0,1

# Custom multicast group — must match the sender's --target
ulllas recv --out-channels 0,1 --target 239.77.77.77

# Custom channel routing: network stream ch0 → speaker ch4, stream ch1 → speaker ch5
ulllas recv --out-channels 4,5

# More jitter buffer for unreliable networks
ulllas recv --out-channels 0,1 --jitter 4
```

### Multi-receiver (broadcast)

Just run the receiver on multiple PCs — the sender uses multicast by default, so one send reaches all receivers. Both sides default to group 239.77.77.77 port 9000.

```
PC1: ulllas send --in-channels 0,1
PC2: ulllas recv --out-channels 0,1
PC3: ulllas recv --out-channels 0,1
```

### Full-duplex (send and receive simultaneously)

Run two instances:

```bash
# PC1: send mic, receive remote audio
ulllas send --in-channels 0,1 --target 239.77.77.77 --port 9000
ulllas recv --out-channels 0,1 --port 9001

# PC2: send mic, receive remote audio
ulllas send --in-channels 0,1 --target 239.77.77.77 --port 9001
ulllas recv --out-channels 0,1 --port 9000
```

### All options

| Flag | Mode | Default | Description |
|---|---|---|---|
| `--backend <name>` | both | auto | Audio backend: `coreaudio` (macOS), `asio` (Win), `jack` (Linux) |
| `--device <name>` | both | auto | Audio device name substring match |
| `--jack-name <name>` | both | `ulllas` | Stable JACK client name (aliases `--client-name`, `--name`). Use a unique name per instance so saved JACK routings survive restarts |
| `--in-channels <a,b,…>` | send | `0,1` | ASIO/JACK/CoreAudio input channel indices to capture |
| `--out-channels <a,b,…>` | recv | `0,1` | ASIO/JACK/CoreAudio output channel indices to play to |
| `--sample-rate <hz>` | both | `48000` | Sample rate (8000–384000). Ignored on JACK — server sets rate |
| `--bit-depth <bits>` | both | `24` | Network payload bit depth: `16`, `24`, or `32`. With `16`, audio of higher resolution is dithered; 16-bit audio passes unchanged |
| `--buffer <samples>` | both | `128` | Audio buffer size (8–4096). Lower = less latency. On macOS the device may round to nearest supported size |
| `--target <ip>` | both | `239.77.77.77` | Target IP (sender) or multicast group to join (receiver) |
| `--bind <ip>` | recv | `0.0.0.0` | IP to bind the receiving socket to |
| `--port <port>` | both | `9000` | UDP port to send to / listen on |
| `--iface <ip>` | send | `0.0.0.0` | Outbound interface IP for multicast |
| `--unicast` | both | off | Use unicast instead of multicast |
| `--jitter <packets>` | recv | `2` | Receiver-only: static jitter buffer size in packets (1–8). Ignored on sender |
| `--plc` | recv | off | Packet loss concealment: on loss, continue the sound from what was just played and blend into the next packet; gaps over 10 ms fade to silence. No added latency |
| `--fec <N>` | both | off | XOR forward error correction: send a parity packet every `N` data packets. Receiver delays playback by one FEC group (`N+1` packets) to enable recovery. `N` in `[2..16]`. Use the same `N` on both ends; if they differ the stream plays without recovery |
| `--drift-comp` | recv | off | Smoothly adjusts the sample rate to track the sender's clock over long sessions. Feed-forward clock-rate estimate; adds only filter history (~0.24 ms) |
| `--list-devices` | both | — | List audio devices and exit |
| `--verbose` | both | off | Show peak levels and full stats in status line |
| `--help` / `-h` | both | — | Print usage |

> **Note (v2):** the on-the-wire protocol changed in v2 (new magic `ULLB`, larger header, exact sample-rate field, FEC fields). v1 senders cannot talk to v2 receivers or vice versa. Upgrade both ends.

---

## Features

- **ASIO backend** (Windows) — bypasses the Windows audio stack entirely, ~1–3ms capture/playback latency
- **CoreAudio backend** (macOS) — native AudioUnit HAL backend, full send/receive support
- **JACK backend** (Linux) - connects to the JACK graph for pro-audio routing; use `--jack-name` for stable, collision-free client names and saved patchbays
- **Raw PCM over UDP multicast** — no codec latency, single packet reaches all receivers
- **Configurable bit depth** — 16/24/32-bit, user-selectable per `--bit-depth`
- **Channel routing** — map specific ASIO/JACK inputs/outputs to network streams
- **Jitter buffer** — configurable 1–8 packet buffer for network jitter smoothing
- **Zero external runtime dependencies** — fully statically linked on Windows, single `.exe`; uses system frameworks on macOS/Linux

---

## Measurements

![Measured latency, CPU load and transparency of ULLLAS](docs/measurements.png)

Taken with the real sender and receiver, connected by UDP on one PC. The sound cards are simulated: one buffer per card is included in the latency, but the converters of a real sound card and the network cable come on top. The sound card driver is not part of the CPU load.

To repeat the measurements, build the [test programs](tests/README.md) and run `python tests/tools/plot_measurements.py`.

---

## Latency Reference

All calculations assume **48 kHz sample rate** and negligible LAN network latency (<1 ms). They give the lowest possible latency: two sound cards never hand over their blocks at the same moment, which adds up to one more buffer, half a buffer on average. With the default settings that is 10.67 to 13.33 ms, as the measurements above confirm. The sender and receiver audio buffers each add **buffer / sample_rate** seconds. On the receiver, `--jitter N` adds **N × buffer** frames of jitter buffer latency.

`--drift-comp` inserts a variable-rate sample-rate converter (SRC) in the receiver pipeline. The SRC only looks 8 frames (~0.17 ms) ahead; it does **not** add an extra packet of playback latency. Clock tracking uses a least-squares estimate of sender and receiver audio rates, not a large buffer. At the default `--buffer 128 --jitter 2` the total added latency is **~0.24 ms** (history + filter group delay).

### Default config (`--buffer 128 --jitter 2`)

| Pipeline Stage | Frames | Latency |
|---|---|---|
| Sender capture buffer | 128 | 2.67 ms |
| Receiver jitter buffer | 2 × 128 = 256 | 5.33 ms |
| Receiver output buffer | 128 | 2.67 ms |
| **E2E (no drift-comp)** | **512** | **10.67 ms** |

| Pipeline Stage | Frames | Latency |
|---|---|---|
| Sender capture buffer | 128 | 2.67 ms |
| Receiver jitter buffer + SRC history | 2 × 128 + 8 = 264 | 5.50 ms |
| SRC filter group delay | 3.5 | 0.07 ms |
| Receiver output buffer | 128 | 2.67 ms |
| **E2E (with drift-comp)** | **523.5** | **10.91 ms** |

> **Difference:** `--drift-comp` adds **+0.24 ms**

### `--buffer 256 --jitter 2`

| Pipeline Stage | Frames | Latency |
|---|---|---|
| Sender capture buffer | 256 | 5.33 ms |
| Receiver jitter buffer | 2 × 256 = 512 | 10.67 ms |
| Receiver output buffer | 256 | 5.33 ms |
| **E2E (no drift-comp)** | **1024** | **21.33 ms** |

| Pipeline Stage | Frames | Latency |
|---|---|---|
| Sender capture buffer | 256 | 5.33 ms |
| Receiver jitter buffer + SRC history | 2 × 256 + 8 = 520 | 10.83 ms |
| SRC filter group delay | 3.5 | 0.07 ms |
| Receiver output buffer | 256 | 5.33 ms |
| **E2E (with drift-comp)** | **1035.5** | **21.57 ms** |

> **Difference:** `--drift-comp` adds **+0.24 ms**

### Additional options

| Option | Latency impact |
|---|---|
| `--jitter N` | Adds `(N − default) × buffer` frames. Each increment of `--jitter` adds one buffer period (~2.67 ms at default 128, ~5.33 ms at 256) |
| `--fec N` | Raises the jitter buffer to `(N + 1) × buffer` frames (`N × buffer` with `--jitter 1`) so that a lost packet can be recovered in time. E.g. `--fec 4` adds 5 × 128 = 640 frames (13.33 ms) at default buffer. With `--drift-comp`, only the 8-frame SRC history is added on top |
| `--plc` | None. PLC works with audio that has already been played — no additional buffering |
| `--drift-comp` | See above. Adds filter history (8 frames) + filter group delay (3.5 frames) = ~0.24 ms at default 128-frame buffers |

## Transparency

Measured from the sender's input to the receiver's output (48 kHz, 24 bit unless noted):

| Options | What comes out |
|---|---|
| Any `--buffer`, `--jitter`, channel count and sample rate | Bit for bit what went in |
| `--fec N` | Bit for bit, including lost packets that were recovered |
| `--plc` | Bit for bit unless packets are lost |
| `--bit-depth 16` | Bit for bit for 16-bit audio; anything finer gets dither, i.e. constant noise at -96 dBFS and no distortion |
| `--drift-comp` | Not bit-exact by nature. Added noise and distortion about 95 dB below a pure tone at 20 kHz (83 dB at a sample rate of 44.1 kHz; the tone ±60 Hz is left out) and far less at lower pitches; level constant within 0.05 dB up to 18 kHz and 0.15 dB at 20 kHz (0.15 and 0.8 dB at 44.1 kHz); timing steady within 0.1 µs (0.9 µs at 44.1 kHz); pitch within 0.3 cents once settled |

Without `--drift-comp`, two devices that do not share a clock drift apart, and every now and then a bit of audio has to be skipped or is missing. That is audible; use `--drift-comp` unless the clocks are synchronised.

---

## Building on Windows

### 1. Install MSYS2

Download the installer from [msys2.org](https://www.msys2.org/) and run it.  
**Install to the default location** (`C:\msys64`).

After installation, a terminal opens. Run these commands to update and install the toolchain:

```bash
pacman -Syu
# (terminal will close — reopen it manually from Start Menu → MSYS2 → UCRT64)
pacman -Su
pacman -S --needed mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-make
```

> **Why UCRT64?** The UCRT (Universal C Runtime) environment produces binaries that run on any Windows 10+ machine without extra DLLs. The older MINGW64 environment depends on `msvcrt.dll` which ships with Windows but has worse C99/C11 support.

Verify the tools are installed:

```bash
gcc --version    # should show 14.x or later
g++ --version    # same
cmake --version  # 3.15 or later
```

> **Important:** Always use the **UCRT64** terminal for building. Do NOT use the MSYS2 terminal — it targets a different runtime.

### 2. ASIO SDK

The Steinberg ASIO SDK is **already included** in the `asio/` directory. The SDK is available under GPLv3 from [steinberg.net/developers/asiosdk-open/](https://www.steinberg.net/developers/asiosdk-open/).

No manual download is needed — just build. The `asio/` directory contains:

```
asio/
├── asio.h
├── asio.cpp
├── asiodrivers.h
├── asiodrivers.cpp
├── asiolist.h
├── asiolist.cpp
├── asiosys.h
├── ginclude.h
└── iasiodrv.h
```

If CMake doesn't find `asio.h`, it prints a warning and builds without ASIO support (the program won't work on Windows without it).

> **License note:** The ASIO SDK is copyright (c) Steinberg Media Technologies GmbH, licensed under GPLv3. See the LICENSE file for details. ASIO is a trademark of Steinberg Media Technologies GmbH.

### 3. Build

Open the **UCRT64** terminal, navigate to the project directory, and run:

```bash
mkdir build
cd build
cmake .. -G "MinGW Makefiles"
cmake --build .
```

Or as a one-liner from PowerShell (adjust paths):

```powershell
& "C:\Program Files\CMake\bin\cmake.exe" -G "MinGW Makefiles" -S "C:\Users\...\ULLLAS" -B "C:\Users\...\ULLLAS\build"
& "C:\Program Files\CMake\bin\cmake.exe" --build "C:\Users\...\ULLLAS\build"
```

The output binary is `build/ulllas.exe`. It is fully statically linked — no MSYS2 DLLs required on the target machine. Copy the single `.exe` to any Windows 10+ PC.

> **Note:** CMake auto-detects GCC from the UCRT64 environment. If you have Visual Studio installed, explicitly use `-G "MinGW Makefiles"` to force GCC. You also need `mingw32-make` in your PATH (it comes with the MSYS2 GCC package).

### 4. Verify

```bash
./ulllas.exe send --list-devices
```

Should print available ASIO drivers (ASIO4ALL v2, Focusrite USB ASIO, RME, etc.).

---

## Building on Linux

Tested on Debian 12 with JACK 1.9.21.

### Prerequisites

```bash
# Debian/Ubuntu
sudo apt install build-essential cmake pkg-config libjack-jackd2-dev

# Fedora
sudo dnf install gcc-c++ cmake pkg-config jack-audio-connection-kit-devel

# Arch
sudo pacman -S base-devel cmake jack2
```

### Build

Build from the project root (not inside `build/`):

```bash
rm -rf build && mkdir build
cmake -S . -B build
cmake --build build -j$(nproc)
```

The binary is `build/ulllas`.

If you make changes to the source and want to rebuild incrementally:

```bash
cmake --build build -j$(nproc)
```

### Verify

```bash
./build/ulllas --help
./build/ulllas send --backend jack --list-devices
```

### Running

Start JACK (e.g., via `qjackctl`), then:

```bash
# Sender: capture from system inputs
./build/ulllas send --backend jack --jack-name ulllas-tx1 --in-channels 0,1 --target 239.77.77.77 --port 9000

# Receiver: play to system outputs
./build/ulllas recv --backend jack --jack-name ulllas-rx1 --out-channels 0,1 --port 9000
```

Use a distinct `--jack-name` for every running instance. ULLLAS opens the
client with JACK's exact-name option, so JACK will not silently append `-01`
when a name is reused; a duplicate name is reported as an error instead.
The ports appear as `<jack-name>:input_0`, `<jack-name>:output_0`, etc., which
keeps saved patchbay/routing configurations stable across restarts.

You can also connect ports manually with `jack_connect` instead of auto-connect.

> **Note:** The `--sample-rate` and `--buffer` options are ignored when using JACK — the JACK server controls sample rate and buffer size. Configure these in your JACK server settings (e.g., `qjackctl`).

---

## Building on macOS (Intel / Apple Silicon)

Uses the native CoreAudio framework — no additional dependencies required.

### Prerequisites

```bash
# Install Xcode Command Line Tools (provides clang, make, system headers)
xcode-select --install

# Option A: Homebrew (recommended, adds cmake to PATH)
brew install cmake

# Option B: Download the GUI app from https://cmake.org/download/
#           Installs to /Applications/CMake.app
```

> **Note:** The project uses CMake, not Xcode. The Command Line Tools alone are sufficient — the full Xcode.app is not required.

### Build

Build from the project root (the directory containing `CMakeLists.txt`):

```bash
git clone <repo-url> && cd ULLLAS
```

Then run configure and build. **Use Option A or B depending on how you installed CMake:**

**Option A — Homebrew cmake (in PATH):**
```bash
cmake -S . -B build
cmake --build build -j$(sysctl -n hw.ncpu)
```

**Option B — CMake GUI app (use full path):**
```bash
/Applications/CMake.app/Contents/bin/cmake -S . -B build
/Applications/CMake.app/Contents/bin/cmake --build build -j$(sysctl -n hw.ncpu)
```

The binary is built as an app bundle at `build/ulllas.app/Contents/MacOS/ulllas`.

If you make changes to the source and want to rebuild incrementally:

**Homebrew cmake:**
```bash
cmake --build build -j$(sysctl -n hw.ncpu)
```

**CMake GUI app:**
```bash
/Applications/CMake.app/Contents/bin/cmake --build build -j$(sysctl -n hw.ncpu)
```

### Verify

```bash
# List audio devices
./build/ulllas.app/Contents/MacOS/ulllas send --list-devices

# Send mic audio to the network
./build/ulllas.app/Contents/MacOS/ulllas send --in-channels 0,1

# Receive from a Windows/Linux sender on the same LAN
./build/ulllas.app/Contents/MacOS/ulllas recv --out-channels 0,1
```

> **Note:** When running sender mode for the first time, macOS will prompt for microphone permission. Approve it in **System Settings > Privacy & Security > Microphone**.
>
> **Note:** On macOS `--buffer` requests a specific I/O buffer size from CoreAudio. The system may round the value to the nearest supported size. You'll see a warning if the actual buffer differs from the requested value.

### Sample session

```bash
# On a Windows or Linux PC (sender):
ulllas send --in-channels 0,1 --target 239.77.77.77

# On the Mac (receiver):
./build/ulllas.app/Contents/MacOS/ulllas recv --out-channels 0,1
```

Or from macOS as sender:

```bash
# On the Mac (sender):
./build/ulllas.app/Contents/MacOS/ulllas send --in-channels 0,1

# On a Windows or Linux PC (receiver):
ulllas recv --out-channels 0,1
```

---

## ASIO4ALL Configuration

ASIO4ALL v2 wraps WDM (Windows) audio devices into an ASIO interface. When ULLLAS is running, an ASIO4ALL icon appears in the system tray.

**Critical step:** Click the tray icon to open the control panel. Enable your input/output devices by clicking the **blue power button** next to each device. Without this, ASIO4ALL routes audio to nowhere — you'll see peak levels but hear nothing.

For streaming game audio (speaker output, not microphone), you need a loopback device:
- [VB-Cable](https://vb-audio.com/Cable/) (free virtual audio cable)
- Enable "Stereo Mix" in your sound card settings (if supported)
- Or use a hardware loopback cable

Select the loopback device in ASIO4ALL as the input source on the sender PC.

---

## Testing

A headless test suite exercises the real sender → UDP → receiver →
jitter/PLC/FEC/SRC pipeline without audio hardware, on Windows, Linux and
macOS.  It includes a userspace network emulator (loss, jitter, reordering,
bursts, corruption, outages, process crashes), objective audio-quality
analysis (SNR, THD+N, dropouts, clicks, pitch, buffer health, marker-based
roundtrip latency, clock drift), multi-receiver fan-out/recovery tests, unit
tests and protocol fuzzing.  Sender and receiver clocks can be run at
different speeds to exercise drift compensation.

```powershell
cmake -S . -B build -DULLLAS_BUILD_TESTS=ON
cmake --build build --target ulllas_test ulllas_unit
python tests/tools/run_suite.py --quick
```

The report is written to `tests/out/latest/report.md`, with raw metrics in
`results.json`, receiver WAVs, plots and per-process logs.  Use `--full` for
the larger matrix (including marker-measured end-to-end latency, pitch/buffer
drift diagnostics, and multi-receiver recovery), `--fuzz` for the UDP fuzzer,
and `--repeat N` for stress runs.  See [tests/README.md](tests/README.md) for details, metrics, CI and
cross-OS testing without a second PC.

---

## Troubleshooting

### "ASIO: Failed to load driver"
- The ASIO driver DLL is not registered or not found. Reinstall your ASIO driver.
- ASIO4ALL v2 must be installed. Download from [asio4all.org](https://asio4all.org/).

### No audio on receiver (but peak levels show)
- Click the ASIO4ALL tray icon on the receiver PC and enable the speaker output (blue power button).
- Verify the output device is not muted in Windows sound settings.

### "missing libgcc_s_seh-1.dll" or "missing libstdc++-6.dll" or "missing libwinpthread-1.dll"
- You're running a build from before static linking was enabled. Rebuild with the current CMakeLists.txt (it uses `-static` on Windows).
- Or install the MSYS2 UCRT64 runtime on the target machine (not recommended — use the static build).

### High latency / audio glitches
- Reduce `--buffer` (try 64 or 96) for lower latency. On macOS, check if the device rounded your request.
- Increase `--jitter` (1–8) on the receiver for fewer glitches on unreliable networks.
- How much is buffered is decided by `--jitter` alone. The receiver does not buffer more on a poor link, and after an outage or a network stall it drops the surplus and returns to the configured latency.
- Use a wired Ethernet connection. Wi-Fi adds unpredictable jitter.
- Close other applications using the audio driver.
- On Linux, reduce the JACK server's buffer size via `qjackctl` or `jackd` settings.

---
