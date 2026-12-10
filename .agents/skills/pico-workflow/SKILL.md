---
name: pico-workflow
description: >-
  Build and flash Raspberry Pi Pico / Pico 2 W firmware under pico_src with
  CMake+Ninja and picotool. Soft BOOTSEL without the button needs either
  picotool's vendor reset interface (PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE)
  for `picotool load -f`, or a separate CDC 1200-baud path
  (PICO_ENABLE_USB_RESET_VIA_BAUD_RATE) via stty/serial — not the same thing.
  Use when the user works in pico_src (default unnamed target:
  pico_src/usb_dac_2), or says things like "書き込んで", "焼いて", "flash",
  "upload", "ビルドして", "build", "ビルドして再接続して", "再接続して" for a
  Pico CMake project — not PlatformIO / M5Stack (use pio-workflow for those).
  "再接続" uses blueutil, which works on macOS only.
---

# Pico Workflow

CMake + Ninja + `picotool` for first-party trees under `pico_src/`. Prefer this
over PlatformIO when the focused path or request is a Pico project.

## Pico SDK version

Always use **Pico SDK 2.3.1**:

```bash
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
```

- Do not use 2.3.0 or other SDK trees unless the user explicitly requests a different version.
- If `PICO_SDK_PATH` is already set to something else, override it to 2.3.1 for this workflow.
- Prefer app `CMakeLists.txt` / VS Code extension lines with `sdkVersion 2.3.1`. If an app still says `2.3.0`, still build with SDK 2.3.1 via `PICO_SDK_PATH` unless configure fails — then ask before changing the file.
- `pico-extras` for these apps should match the **sdk-2.3.1** tag when the project vendors it.
- **picotool 2.3.0** under `$HOME/.pico-sdk/picotool/2.3.0/` is the companion CLI (not the SDK version); keep using that path.

## When to use which skill

| Context | Skill |
|---|---|
| `platformio.ini` / M5Stack / ESP32 | `pio-workflow` |
| `pico_src/<app>/CMakeLists.txt` + Pico SDK | this skill |

If both could apply, pick from the focused file / cwd. Bare build/flash with
no focused PlatformIO path defaults to this skill (`pico_src/usb_dac_2`). Ask
only when still ambiguous after that.

## Resolving Context

### 1. Project root

Nearest ancestor of the focused file / cwd that:

- contains `CMakeLists.txt`, and
- is under `pico_src/`, and
- is a **first-party app** (has its own `pico_sdk_import.cmake`, or is clearly the app the user named).

Default when unclear (bare「ビルドして」「書き込んで」「ビルドして書き込んで」
or English build/flash with no app named): **`pico_src/usb_dac_2`**.
Use `pico_src/first` only when the user names it or is clearly working in
that tree.

Do **not** treat vendored trees as the app root unless the user names them:

- `pico_src/pico-examples`, `pico_src/pico-extras`, `pico_src/pico-playground`
- `pico_src/first/pico-extras`

Pass the app root to Shell as `working_directory`. Do not `cd` inside the command string.

### 2. Executable / UF2 name

1. User names a target → use it.
2. Else read `add_executable(<name> …)` from that app’s `CMakeLists.txt` (e.g. `a2dp_sink_demo`, `tusb_probe`, `blink`).
3. Else `ls build/*.uf2` and use the single match; if multiple, ask.

Artifacts: `build/<name>.uf2` / `build/<name>.elf`.

### 3. Board / mode

- Board: `-DPICO_BOARD=pico2_w` unless the user or `CMakeLists.txt` cache says otherwise.
- `PARTY_PICO_MODE` (`pico_src/first` only): use the user’s value if given; otherwise keep the existing CMake cache. Reconfigure only when the user changes mode or `build/` is missing.

## Environment

Before cmake / picotool, force SDK 2.3.1 and toolchain PATH:

```bash
# If present (also defaults PICO_SDK_PATH to 2.3.1):
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
```

If `exports.sh` is missing:

```bash
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/cmake/v4.3.4/CMake.app/Contents/bin:$HOME/.pico-sdk/ninja/v1.13.2:$HOME/.pico-sdk/toolchain/15_2_Rel1/bin:$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
```

USB flash needs host device access: Shell `required_permissions: ["all"]`.

## Trigger → Command Mapping

| User intent | Action |
|---|---|
| "ビルドして" / "build" | Configure (if needed) + `cmake --build build --target <name>` |
| "書き込んで" / "焼いて" / "flash" / "upload" | Ensure UF2 exists (build if missing/stale), then flash. Vendor-reset apps: `picotool load -f build/<name>.uf2`. `pico_src/usb_dac_2`: `./rebuild_flash.sh` (one CDC open at 1200, then `picotool load -x`). |
| "ビルドして書き込んで" | Build then flash |
| "ビルドして再接続して" / "再接続して" | Build, flash, then macOS-only `blueutil` reconnect (see Bluetooth reconnect). Skip reconnect if build or flash fails. |
| "クリーンして" / "clean" | `cmake --build build --target clean` (or remove `build/` only if user asks for full clean) |

## Build

```bash
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"

# Configure when build/ is missing or user changed -D options:
cmake -S . -B build -GNinja -DPICO_BOARD=pico2_w
# pico_src/first + pico-extras submodule:
# cmake -S . -B build -GNinja -DPICO_BOARD=pico2_w -DPICO_EXTRAS_PATH="$PWD/pico-extras"
# Optional: -DPARTY_PICO_MODE=SAMPLER|SYNTH|DJ|SYNTH_WITH_BUTTON

cmake --build build --target <name>
```

`block_until_ms`: 300000 for first/full builds; 120000 is usually enough incremental.

Submodules: if configure fails on missing `pico-extras` / SDK pieces, run
`git submodule update --init --recursive -- <path>` for that app only, then retry.

## Flash (no BOOTSEL button)

Two **independent** soft-BOOTSEL paths exist in the SDK. Do not equate them:

| Path | Firmware flag | Host trigger |
|---|---|---|
| picotool force | `PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE=1` (plus Reset vendor IF in USB descriptors) | `picotool load -f` / `picotool reboot -f` — talks to the Reset vendor interface. **Does not** set CDC baud to 1200. |
| Magic baud | `PICO_ENABLE_USB_RESET_VIA_BAUD_RATE=1` | Open / set the CDC port to `PICO_USB_RESET_MAGIC_BAUD_RATE` (default **1200**), e.g. `stty` or a serial open. Used by some Arduino/PlatformIO uploaders; **not** by picotool. |

With custom TinyUSB descriptors (Audio/MIDI/CDC), vendor reset also needs the Reset IF wired into those descriptors; baud reset only needs the CDC line-coding callback linked.

### A — `picotool load -f` (vendor reset)

Use when the running firmware exposes the picotool Reset vendor interface:

```bash
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
picotool load -f build/<name>.uf2
```

### B — 1200 baud then load (baud reset)

Use when baud reset is enabled but picotool has no Reset IF (`-f` fails with no BOOTSEL / no compatible device). `pico_src/usb_dac_2` is this case (vendor IF off, VID `0xCafe`); `./rebuild_flash.sh` does the steps below.

```bash
ls /dev/cu.usbmodem*
# Open the one CDC port at 1200 once, then close it. Do not leave it at 1200.
# wait for RPI-RP2 / RP2350 volume or `picotool info`, then:
picotool load -x build/<name>.uf2
```

Rules:

1. **Do not** gate flash on `picotool info` without `-f` — while the app is running, plain `info` fails and `&&` skips `load`.
2. Already in BOOTSEL → `picotool load build/<name>.uf2` (no `-f` needed; `-f` still OK if a vendor IF is present).
3. After load, `ERROR: … rebooting` is often benign if the progress bar reached 100%. Confirm CDC returns (`ls /dev/cu.usbmodem*`) after ~2s.
4. Optional verify (disruptive; needs vendor IF for `-f`): `picotool info -f` should show program `name: <name>`. Prefer CDC reappearance for routine checks.
5. Soft BOOTSEL fails (neither `-f` nor 1200 enters BOOTSEL) → stop and ask the user to hold BOOTSEL once; do not keep retrying 1200.

## Bluetooth reconnect (macOS only)

`blueutil` is a **macOS-only** Classic Bluetooth CLI (IOBluetooth). It does not exist on Linux or Windows. Do not substitute `bluetoothctl`, Windows Bluetooth APIs, or CoreBluetooth — CoreBluetooth is BLE only, and A2DP is BR/EDR.

「ビルドして再接続して」 means build, flash, then reconnect. Reconnect **only after flash succeeds** (UF2 reached 100% and the board returns to application mode). If build or flash fails, stop and report that error. Do not run `blueutil`.

1. Host check: run reconnect only when `uname -s` is `Darwin`. On any other OS, report build/flash status and say reconnect was skipped because `blueutil` works only on macOS.
2. On macOS, `blueutil` must already be on `PATH` (Homebrew often installs `/opt/homebrew/bin/blueutil`). If `which blueutil` fails, do not install it unless the user asks. Report that this Mac needs `blueutil`.
3. Shell `required_permissions: ["all"]`. Bluetooth calls fail or come back empty in the sandbox.
4. Do **not** open the Pico CDC port (`/dev/cu.usbmodem*`) as part of reconnect. Opening it at 1200 baud reboots into BOOTSEL; a normal open can reset the board and drop the stack just flashed.
5. After CDC is back, wait about 5 seconds so CYW43 / BTstack can become connectable, then connect.

Resolve the device (first match):

1. Address or name the user gave.
2. Else the paired device whose name starts with `A2DP Sink Demo` (`blueutil --paired`).
3. Several matches → ask which one. None paired → say so and stop. Do not inquiry-scan unless the user asks to pair.

```bash
blueutil --paired
blueutil --connect <address>          # xx-xx-xx-xx-xx-xx
blueutil --is-connected <address>      # expect 1
blueutil --info <address>
```

A paired name also works: `blueutil --connect "A2DP Sink Demo …"`.

If the first `--connect` fails, wait about 5 seconds and retry **once**. If it still fails, report the `blueutil` error and stop.

Confirm A2DP, not only that a command exited 0:

- `--is-connected` prints `1`, and `--info` says `connected`.
- `blueutil --connected` can print nothing even when the link is up. Do not treat that empty list as failure.
- `system_profiler SPBluetoothDataType` should list the device under Connected with `A2DP` in Services.
- `system_profiler SPAudioDataType` should show the same name with `Transport: Bluetooth`.

macOS may switch the default output to that device. Report it. Do not switch the default output back unless the user asks.

On success, report the UF2 path, flash OK, CDC back, device name and address, `--is-connected` = 1, and whether A2DP shows up as a Bluetooth output.

## Execution Rules

1. `working_directory` = resolved Pico app root.
2. Flash / device probes: `required_permissions: ["all"]`.
3. After success: report UF2 path, flash OK, and whether CDC reappeared. If this was a reconnect, also report the `blueutil` result (macOS only). Keep it short.
4. After build failure: first compiler error with `file:line`, not a full log dump.
5. Do not hardcode machine-specific absolute project paths in commands; `$HOME/.pico-sdk/...` toolchain paths from this skill are OK.
6. Always build against Pico SDK **2.3.1** (`PICO_SDK_PATH=$HOME/.pico-sdk/sdk/2.3.1`).

## Examples

**"ビルドして" / "書き込んで"** (no app named → `pico_src/usb_dac_2`)

```bash
# working_directory: pico_src/usb_dac_2
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
# Build + CDC 1200-baud BOOTSEL then picotool load -x (vendor IF off):
./rebuild_flash.sh
```

**"pico_src/first を書き込んで"** (UF2 already built; user named `first`)

```bash
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
picotool load -f build/a2dp_sink_demo.uf2
```

**"SAMPLER でビルドして焼いて"** (`pico_src/first` + `PARTY_PICO_MODE`)

```bash
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
cmake -S . -B build -GNinja -DPICO_BOARD=pico2_w -DPICO_EXTRAS_PATH="$PWD/pico-extras" -DPARTY_PICO_MODE=SAMPLER
cmake --build build --target a2dp_sink_demo
picotool load -f build/a2dp_sink_demo.uf2
```

**"ビルドして再接続して"** (macOS only; flash must succeed first; only when the
resolved app is Bluetooth/`first`-style — not the unnamed `usb_dac_2` default)

```bash
. ./exports.sh
export PICO_SDK_PATH="$HOME/.pico-sdk/sdk/2.3.1"
export PATH="$HOME/.pico-sdk/picotool/2.3.0/picotool:$PATH"
cmake --build build --target a2dp_sink_demo
picotool load -f build/a2dp_sink_demo.uf2
# Darwin only. Skip this whole reconnect on Linux/Windows — blueutil is macOS-only.
sleep 5
# Address from `blueutil --paired` (name starts with "A2DP Sink Demo").
blueutil --connect <address>
blueutil --is-connected <address>
```

## Anti-Patterns

- Do not use `pio run` / `pio-workflow` for these Pico CMake apps.
- Do not build with Pico SDK 2.3.0 (or any non-2.3.1) unless the user asks.
- Do not claim `picotool load -f` uses 1200 baud; `-f` is vendor-interface reset only.
- Do not require the physical BOOTSEL button when a working soft-BOOTSEL path (vendor IF or baud 1200) is confirmed on the running firmware.
- Do not `picotool info && picotool load -f …`.
- Do not flash vendored example trees by default.
- Do not invent serial port names; list `/dev/cu.usbmodem*` when needed.
- Do not run `blueutil` except on macOS (`uname -s` = `Darwin`). On Linux or Windows, stop after flash and say reconnect was skipped.
- Do not reconnect when build or flash failed.
- Do not open `/dev/cu.usbmodem*` to check the board during a `blueutil` reconnect.
