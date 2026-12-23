# usb_dac_2

Pico 2 W firmware that shows up on the host as a USB audio output (UAC1, 48 kHz / 16-bit stereo, headphones terminal), a USB MIDI output, a Consumer Control HID (play/pause, next track, and volume), and a CDC serial port. Audio is played through a Pimoroni Pico Audio Pack (I2S), mixed with a sine synth that runs independently of USB. Host USB audio can also be processed with the DJ Filter from `pico_src/first` DJ mode, controlled by the rim of Joystick2.

## Hardware

| Part | Pins |
|---|---|
| Pimoroni Pico Audio Pack (I2S) | DATA = GP9, BCK = GP10, LRCK = GP11 (MUTE / GP22 is left alone) |
| Dual Button 1 (M5Stack Dual Button unit) | Red = GP6, Blue = GP7 (active low, external pull-up). MIDI notes and the synth. |
| Dual Button 2 (M5Stack Dual Button unit) | Red = GP12, Blue = GP13 (active low, external pull-up). Host play/pause and next track. |
| Dual Button 3 (M5Stack Dual Button unit) | Red = GP14, Blue = GP15 (active low, external pull-up). Host volume down and volume up. |
| M5Stack Unit Joystick2 | Red = 3V3, Black = GND, Yellow (SCL) = GP5, White (SDA) = GP4 (I2C0, addr `0x63`, 100 kHz, Pico internal pull-ups) |

## Behavior

- **USB Audio**: the host stream goes Freezer (currently always off) → DJ Filter, then mixes with the Dual Button synth. Host volume and mute apply to the whole output (USB audio + synth). Range is -50 dB to 0 dB in 1 dB steps.
- **Joystick2**: the unit is mounted with the cable to the right. After the axis swap, -x is left and +y is up. The DJ Filter works only while the stick is on the upper half of the rim.
  - Tilt is `sqrt(x² + y²) / 4096`, clamped to 1.0 (the raw value reaches about 1.3 on the diagonals). The stick is on the rim from 0.96 (about 80% of the mechanical travel) and leaves it below 0.91.
  - Angle 0° is left, 90° up, 180° right. 0° is the strongest low-pass, 90° is bypass, 180° is the strongest high-pass. Up to 10° below the horizontal still counts as 0° or 180°. The rest of the lower half is bypass.
  - The angle is mapped onto the former X range (-4096..4096), so the filter curve is the same as before. The filter value is updated when the angle has changed by about 1° (46 in that range). About 4.4° (200) on each side of straight up is bypass.
  - A click (Z) is detected but does nothing. Freezer will get its control elsewhere.
  - A failed axis read keeps the previous values. If the unit is disconnected while on the rim, the filter stays applied.
  - Core1 polls it every 8 ms at 100 kHz with a 1.5 ms I2C timeout. Core0 only runs USB and the Dual Button; a blocking read on that core was stalling the USB audio drain. Core0 sets up I2C and does not probe. On a cold USB insert the stick does not ACK during the first few hundred milliseconds (probes before that returned NACK). Core1 probes at 500 ms, then every 200 ms until it reads the firmware version. Until that succeeds, the filter stays at bypass.
- **USB MIDI** (device to host only): the GP6/GP7 buttons send C4 (note 60) note on / off on channel 1, velocity 100.
- **USB HID** (Consumer Control): one report, four button bits. GP13 down/up is Play/Pause (`0x00CD`), GP12 down/up is Scan Next Track (`0x00B5`), GP15 down/up is Volume Up (`0x00E9`), GP14 down/up is Volume Down (`0x00EA`). Volume usages are host volume, the same as a headphone remote. They do not change the UAC feature-unit volume. These buttons do not send MIDI notes and do not trigger the synth.
- **Synth**: the blue button triggers the `Synth` at C4 while it is held. It plays whether or not the host is streaming.
- **CDC**: `printf` output once per second (FIFO level, overflow / underrun counters, core1 loop rate), followed by `volume raw=... db=... mute=... gain=...` (the UAC feature-unit volume in 1/256 dB, the same in dB, mute, and the linear gain applied to the output). Once Joystick2 answers, every 200 ms also `js2 x=... y=... raw_x=... raw_y=... angle=... tilt=... filter=...`; `raw_x` / `raw_y` are the unit's uncalibrated 16-bit ADC values (register `0x00`) for the same axes as `x` / `y`, after the axis swap; `filter=` is printed only while the stick is on the upper half of the rim, so straight up prints `filter=0.00`. Opening the port at 1200 baud reboots into BOOTSEL.
  - `raw` is a signed 16-bit integer. The range defined by UAC1 is `0x8001` (-32767, -127.9961 dB) to `0x7FFF` (32767, +127.9961 dB).
  - This firmware currently reports a minimum volume of -50 dB, a maximum of 0 dB, and a step of 1 dB to the host.

## Layout

```
src/main.cpp          core0 loop: tud_task, USB audio hand-off, MIDI RX drain, 2 ms Dual Button poll, status print
src/usb_audio.cpp     UAC1 callbacks, volume/mute, TinyUSB FIFO -> hand-off ring
src/audio_engine.cpp  core1: I2S, 8 ms Joystick2 poll, rim → DJ Filter, Freezer + DJ Filter on USB, synth, mix, master gain
src/usb_midi.cpp      GP6/GP7 poll + note on/off; MIDI RX drain
src/usb_media.cpp     GP12–GP15 poll + Consumer Control HID report
src/spsc_ring.h       lock-free ring between core0 and core1
src/Synth.hpp         copied from ../first with kSampleRateHz = 48000
src/DJFilter.hpp      copied from ../first with _fs = 48000
src/Freezer.hpp       copied from ../first (grain 1000–5000 samples)
src/RingBuffer.hpp    copied from ../first
src/joystick2.hpp     copied from ../first (I2C0 GP4/GP5), axes swapped for the cable-right mount
lib/tinyusb           TinyUSB 0.21.0 (git submodule)
```

TinyUSB is only touched from core0; core1 reads the hand-off ring.

## Build and flash

Needs Pico SDK 2.3.1, `picotool` 2.3.0, and the submodules:

```bash
git submodule update --init pico_src/usb_dac_2/lib/tinyusb pico_src/first/pico-extras
cd pico_src/usb_dac_2
./rebuild_flash.sh
```

`rebuild_flash.sh` configures `build/` on first use, builds, then flashes.
This app sets `PICO_ENABLE_USB_RESET_VIA_BAUD_RATE` and turns
`PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE` off, so `picotool load -f` cannot
enter BOOTSEL (no Reset interface, VID `0xCafe`). The script opens the one
`/dev/cu.usbmodem*` port at 1200 baud once, waits for BOOTSEL, then runs
`picotool load -x`. If the board is already in BOOTSEL it skips the 1200 open.
After a successful load it waits until the CDC port is back. Do not leave that
port open at 1200.

## Host tools

macOS helpers live in `tools/`. Compile the Swift programs once:

```bash
swiftc -O -o play_sine tools/play_sine.swift
swiftc -O -o record tools/record.swift
```

`play_sine` and `record` run **at the same time**. Playback goes only to the output whose name contains `Pico USB DAC` (48 kHz stereo 1 kHz at -6 dBFS, same tone on both channels). Recording is the USB PnP input, written to a 48 kHz stereo 16-bit WAV while it captures. The shell waits on `record`; `play_sine` is in the background. Scan after both have finished.

```bash
./play_sine 1800 300 &
./record capture.wav 1800 300
python3 tools/scan_wav.py capture.wav glitches.txt
```

Open CDC at 115200 only. 1200 baud reboots into BOOTSEL.

### Arguments

`play_sine <seconds> [progress_sec]`

| Argument | Meaning |
|---|---|
| `seconds` | How long to play. `1800` is 30 minutes. |
| `progress_sec` | Print elapsed time every N seconds. Default is 60. `300` is every 5 minutes. |

`record <wav> <seconds> [progress_sec]`

| Argument | Meaning |
|---|---|
| `wav` | Output path. The file is rewritten from the start. |
| `seconds` | How long to record. |
| `progress_sec` | Print elapsed time and frames written every N seconds. Default is 60. |

`scan_wav.py <in.wav> <out.txt>`

| Argument | Meaning |
|---|---|
| `in.wav` | 48 kHz stereo 16-bit recording to check. |
| `out.txt` | Report path. The same text is also printed. |

The scan flags 5 ms silence more than 20 dB below the median, sample steps above 2.5× the steady 1 kHz slope, additive bursts left after removing that sine, and full-scale samples. The first and last 0.5 s are edges. Pass/fail uses the rest. Exit status is 0 on pass and 2 on fail.

## What to check on hardware

1. The device enumerates with Audio, MIDI, and Serial on macOS and iOS (Audio + MIDI), and on Windows.
2. The host volume slider and mute change the output level.
3. Play a 1 kHz sine for 30 minutes: `fifo[min,max]` stays near half of the 1176-byte FIFO, `full` and `underruns` stay at 0 after start-up.
4. Hold the blue button with the host idle: C4 (about 261.6 Hz) sounds, and keeps sounding across host play / stop.
5. A MIDI monitor shows C4 note on / off from both buttons.
6. `core1 loops/s` stays at about 1000.
7. With Joystick2 connected, moving the stick along the upper rim sweeps from low-pass (left) through bypass (up) to high-pass (right). With the stick released or on the lower half the filter is bypassed, and a click does nothing. Dual Button blue still triggers C4 with or without USB audio.
8. GP13 press starts or pauses host playback; GP12 press skips to the next track. Releasing the button sends key up. Neither button sends a MIDI note or triggers the synth.
9. GP15 raises the host volume while held; GP14 lowers it. Releasing the button sends key up. Neither button moves the Pico DAC feature-unit volume, sends a MIDI note, or triggers the synth.
