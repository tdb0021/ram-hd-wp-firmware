# Ram HD WP Mod Board firmware

This repository contains the Retropilot Chrysler "WP Mod" Board firmware used on Ram HD trucks (White Panda hardware, STM32F413). The board sits between the vehicle CAN bus and the steering module. When a compatible driver-assistance stack asks for it, the firmware temporarily reports a higher vehicle speed to the steering module so lane-keep can stay available below the truck's normal 65 kph steering cutoff. The reported speed ramps up and down instead of jumping.

The firmware is based on [sunnypilot/panda](https://github.com/sunnypilot/panda) branch `sunnypilot_wp_chrysler_basic` at commit `51ee4da57cb7a85e2bf2db0c373b1879a5074652`. The Ram HD changes are in:

- `board/drivers/can.h`
- `board/safety/safety_defaults.h`
- `board/safety_declarations.h`

The upstream panda README is kept as [`README.panda.md`](README.panda.md). Panda itself is MIT licensed; see [`LICENSE`](LICENSE).

This firmware is meant to be used with the matching WP handshake in [tdb0021/sunnypilot](https://github.com/tdb0021/sunnypilot) branch `ram-hd-chronos`, specifically `opendbc_repo/opendbc/car/chrysler/wp_board.py`.

## What the board does

On a Ram HD, message `0x11C` (ESP_8, decimal 284) carries vehicle speed at 50 Hz. The stock WP firmware rewrites that speed before forwarding it to the steering module. This build adds a request/status handshake and a speed ramp:

1. The car stack sets a request bit on `LKAS_COMMAND` `0x276`.
2. The board clears that bit, repairs the FCA checksum, and forwards `0x276` to the steering module.
3. While the request is active, forwarded speed on `0x11C` ramps from the real speed up to 65 kph at about 80 mph/s, then holds `max(real speed, 65 kph)`.
4. The board publishes status on `0x4FF` so the car stack can see the current ramp state and the speed being forwarded.
5. When the request ends, forwarded speed ramps back down to the real vehicle speed.

If `0x276` never carries the request bit, the board stays idle: `0x11C` and `0x276` are forwarded unchanged, and `0x4FF` reports idle with the real speed.

### Request: `0x276` (`LKAS_COMMAND`)

- Bus 0, 50 Hz, standard 11-bit ID 630.
- Request bit: byte 4 bit 0 (`data[4] & 0x01`).
- The board always clears that request bit before forwarding to bus 2 and recomputes the FCA CRC in byte 7.
- `LKAS_CONTROL_BIT` is `data[3] & 0x07`. Steering torque is the 11-bit field in bytes 1–2.

Request-alive timeout: if `0x276` is missing for 25 `0x11C` frames (about 0.50 s at 50 Hz), the board treats the request as dropped, marks steering inactive, and ramps forwarded speed back to the real speed.

### Status: `0x4FF`

Four bytes sent on bus 0 (vehicle side) with the normal CAN transmit path:

| Byte | Meaning |
| --- | --- |
| 0 | Magic `0xA5` |
| 1 | State: `0` idle, `1` ramping up, `2` ready, `3` ramping down |
| 2–3 | Forwarded speed in raw ESP_8 units (128 per kph), big-endian |

`0x4FF` is sent on every `0x11C` frame (50 Hz) and immediately when a `0x276` frame changes the ramp state.

### Ramp

- Target: 65 kph = `8320` raw units.
- Step: `330` raw units per 50 Hz `0x11C` frame, about 80.10 mph/s.
- Ramp-up starts from the current real speed and never reports a speed below the real speed.
- If real speed is already at or above 65 kph when the request arrives, the board goes straight to ready and passes the real speed through.
- In ready, forwarded speed is `max(real speed, 65 kph)`.
- On release, ready is held while `LKAS_CONTROL_BIT` is nonzero. After that bit clears, speed ramps down at the same rate and the board returns to idle.
- A new request during ramp-down reverses from the current forwarded speed.

Backup guard: while the board is ramping (state 1 or 3), any `0x276` with `LKAS_CONTROL_BIT` set is neutralized before it reaches the steering module (`LKAS_CONTROL_BIT = 0`, steering torque = 1024, request bit cleared, CRC recomputed). Once the board is ready, steering commands pass through.

Ram HD forwarding kept from the base WP firmware:

- `0x124` is passed through, and is blanked only in APA mode.
- `0x346` is forwarded.
- `0x11C` keeps bytes 0–3 and the counter; speed and CRC are rewritten.
- FCA CRC is recomputed on modified frames.

## Prebuilt firmware

The signed application image that matches this source is:

- [`firmware/ram_hd_wp_ramped80_panda.bin`](firmware/ram_hd_wp_ramped80_panda.bin)
- Size: 45,368 bytes
- SHA-256: `70397fba0a7a2f1c6d88543582ab2c6b7998560b6c96f19c0ba4a151ec9a26d5`

That image is signed with the panda debug certificate. Confirm the checksum before flashing:

```bash
sha256sum -c firmware/SHA256SUMS
```

## Build and sign

You need `arm-none-eabi-gcc`, `make`, and Python 3 with PyCryptodome (`Crypto`).

From a Debian/Ubuntu host:

```bash
sudo apt-get install gcc-arm-none-eabi python3-pycryptodome
```

Build the STM32F413 application with debug signing enabled (the default `make` target):

```bash
cd board
make bin
```

That compiles with `ALLOW_DEBUG`, links the app at `0x08004000`, and signs `board/obj/panda.bin` with `certs/debug` through `crypto/sign.py`. The bootstub is not part of this app image. Use `make bin` so the build stops after signing and does not try to flash a connected board.

A rebuild from a later git commit will change the embedded version string, so the signed binary hash will not match the prebuilt image even when the C source is the same. Use the prebuilt image when you want the exact flashed artifact listed above.

## Host tests

The host harness compiles `board/safety/safety_defaults.h` and models bus-0 forwarding plus `0x4FF` status:

```bash
python3 harness/test_ramped.py
```

The tests are synthetic. They cover engage/release ramps, holding 65 kph through a stop, request timeout, neutralizing steering during a ramp, and never forwarding a speed below the real vehicle speed. They do not need a board, recorded drives, or extra firmware variants.

## Flash

`flash_ramped.py` flashes the prebuilt image by default. It talks to a panda over USB (`usb1` / libusb).

```bash
python3 -m pip install libusb1
python3 flash_ramped.py --serial YOUR_PANDA_USB_SERIAL
```

`--serial` is the USB serial of the board you intend to flash. If you omit it, the script still requires exactly one panda on USB, but it will not check the serial.

Safety checks kept by the flasher:

- The firmware file must match the known size and SHA-256.
- Exactly one panda must be present.
- If the app is running, the script asks it to enter the bootstub. It does not rewrite the bootstub.
- It checks the bootstub flasher magic before erasing.
- It erases only application sectors 1–3. Sector 0, which holds the bootstub, is left alone.
- After reset it reads the app signature back and requires it to match the firmware file.

Do not flash a board that is installed in a moving vehicle. Keep a known-good recovery path for the bootstub before you start.

## Repository layout

```
README.md                 This document
README.panda.md           Upstream panda README
LICENSE                   MIT license from panda
board/                    STM32F413 firmware source
firmware/                 Signed application image and checksum
harness/                  Host harness and synthetic tests
flash_ramped.py           USB flasher for the signed image
```
