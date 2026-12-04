# HT-Bridge

HT-Bridge is a Seeed XIAO ESP32-S3 that sits **inline** between an ExpressLRS
receiver and a flight controller on the CRSF link. It injects **DJI O4 goggles
head tracking**, which arrives as SBUS from the O4 air unit, into up to three RC
channels of your choice. Everything else passes through untouched.

> **Status:** the firmware builds and the host unit tests pass. It has **not been
> verified on hardware**. Work through [docs/BENCH_TEST.md](docs/BENCH_TEST.md)
> with **props off** before flying. HT-Bridge is in the RC path.

## What it does

- **RX → FC:** every byte is forwarded at once. In **cut-through** mode, the
  head-tracking channels are patched into `RC_CHANNELS_PACKED` frames *while
  the frame is passing through*, so the added latency is about one byte time or
  less. Link statistics, telemetry, Lua/parameter, MSP and every other frame
  type are forwarded byte-for-byte.
- **FC → RX (telemetry):** forwarded byte-for-byte and never modified.
- **Safety by design:**
  - HT-Bridge never creates RC frames. If the receiver goes silent, the FC sees silence and fails safe.
  - A corrupted frame always stays invalid. The CRC is never "repaired".
  - With HT disabled the bridge is fully transparent.
- **Head tracking:** per axis you get input/output limits, reverse, deadband,
  expo, gain, recenter, and a park position with offset. Parking uses smooth
  ramps, with no steps. If SBUS is lost, the last value is held, then the output
  ramps to park.
- **Switches:** recenter, disable HT, and the arm channel.
- **Wi-Fi AP + web UI** for setup and live monitoring. Wi-Fi turns **off when armed**.
- **Receiver flashing through the bridge:** HT-Bridge emulates Betaflight's
  passthrough on its USB port, so ELRS Configurator and the ELRS web flasher can
  flash the receiver.

## Wiring

| Signal | From → To | XIAO pin | GPIO |
|---|---|---|---|
| CRSF in (RC, link stats) | ELRS RX **TX** pad → HT-Bridge | **D7** | 44 |
| CRSF out (telemetry) | HT-Bridge → ELRS RX **RX** pad | **D6** | 43 |
| CRSF out (RC) | HT-Bridge → FC UART **RX** pad | **D8** | 7 |
| CRSF in (telemetry) | FC UART **TX** pad → HT-Bridge | **D9** | 8 |
| SBUS in (head tracking) | O4 **yellow S.Bus** wire → HT-Bridge | **D1** | 2 |
| Power | FC 5 V BEC → XIAO **5V**, common **GND** | | |

```
                 +-------------------------+
 ELRS RX  TX ---->| D7          XIAO      D8 |----> RX  FC (serial RX UART)
          RX <----| D6        ESP32-S3    D9 |<---- TX
                 |                         |
 DJI O4 S.Bus --->| D1 (inverted in HW)     |
                 |                    5V GND|<---- FC 5 V BEC / GND
                 |  USB-C: CLI + passthrough|
                 +-------------------------+
```

All logic is 3.3 V. SBUS is inverted in the UART hardware, so no external
inverter is needed. Pins are defined in [src/board_pins.h](src/board_pins.h).

## Build and flash

Requirements: [PlatformIO](https://platformio.org/) Core.

```sh
pio run -e xiao_s3                  # build
pio run -e xiao_s3 -t upload        # flash over USB
pio test -e native                  # host unit tests
```

- The platform is pinned to **pioarduino 55.03.37** (Arduino-ESP32 3.3.7, ESP-IDF 5.5).
  Newer pioarduino releases (55.03.38 and later) require **PlatformIO Core ≥ 6.2**.
  To move to them, upgrade Core, change the `platform =` URL in `platformio.ini`,
  rebuild, and re-run the bench tests.
- The web UI ([web/index.html](web/index.html)) is gzipped into
  `include/web_index_gz.h` automatically before each build by
  [tools/embed_web.py](tools/embed_web.py).
- USB is TinyUSB CDC (`ARDUINO_USB_MODE=0`). If an upload doesn't start, hold
  **BOOT** while plugging in USB, then flash.
- Later updates can also go over Wi-Fi: **Firmware** tab → upload
  `.pio/build/xiao_s3/firmware.bin`. This only works while disarmed.

## First-time setup

1. Flash the firmware, wire it up, and power from the FC. **Props off.**
2. Join the Wi-Fi network **`HTBridge-XXXX`** (password **`htbridge`**). The
   setup page should open by itself. If not, browse to **http://192.168.4.1**.
3. **Link / Serial:** set the CRSF baud to match your receiver and FC
   (default 420000). Set the SBUS speed to match the goggles.
4. **Live:** check that the ELRS bars follow your sticks and that SBUS frames
   arrive (the SBUS pill is green).
5. **Head Tracking → Detect SBUS channels.** Move your head for 5 s, then use
   the per-axis **Detect** buttons to assign pitch, yaw and roll. The defaults
   are CH14/15/16 (taken from a community DJI Goggles 3 / O4 Pro project).
   SBUS has only 16 proportional channels, so confirm yours on the bench.
6. Pick a **CRSF target channel** for each axis. Use AUX channels your radio
   does not use. CH1–4, the arm channel and the switch channels are refused.
7. Set reverse, limits, deadband, expo and gain while watching the live preview.
8. **Switches:** set the **arm channel** (default CH5, armed above 1500 µs).
   This drives the Wi-Fi policy and the safety refusals, so get it right.
   Optionally set the recenter and disable switches.
9. Press **Save**. Settings apply live as you edit. Save makes them permanent.

## Flight controller settings (Betaflight)

- Serial RX on the UART wired to D8/D9, provider **CRSF**, not inverted, not half-duplex.
- **Disable CRSF baud negotiation:** `set crsf_use_negotiated_baud = OFF`.
  HT-Bridge v1 does not follow negotiated baud changes, and the UI warns if it sees them.
- Map the HT target channels to your gimbal or camera servos (or modes) as usual.

## ELRS receiver settings

- Serial protocol **CRSF**, at the same baud as HT-Bridge.
- Choose HT target channels that your radio does **not** send (or doesn't use).
  HT-Bridge overwrites them.

## DJI goggles settings

- Enable head tracking output on the O4 S.Bus wire.
- Set SBUS **normal or fast** to match HT-Bridge's **SBUS speed** setting.

## Flashing the receiver through HT-Bridge

1. Plug HT-Bridge's USB-C into the computer. The FC can stay unpowered from USB,
   but HT-Bridge and the receiver need power (USB or the FC BEC).
2. In **ELRS Configurator** (or the ELRS web flasher), choose the receiver
   target and the **Betaflight Passthrough** method. Select HT-Bridge's COM port.
3. Flash. HT-Bridge answers like a Betaflight FC, then bridges USB ↔ receiver.
   While this runs, the FC sees no RC (failsafe) and the web UI shows *Passthrough active*.
4. Afterwards, power-cycle HT-Bridge or press **Exit passthrough** in the web UI.

Passthrough is refused while armed. Details: [docs/PASSTHROUGH.md](docs/PASSTHROUGH.md).

## Wi-Fi behaviour and recovery

- The AP is **off immediately when armed**.
- It comes back `on delay` (2 s by default) after a disarmed state is seen.
- If the link is lost while armed, it stays off until a disarmed state is seen again.
- On the bench, with the link never up, it comes on about 2 s after boot.
- **Recovery:** hold **BOOT** for 3 s to force the AP on for 5 minutes. Use this
  if a wrong arm channel makes the device think it is always armed.
- Default TX power is low (8.5 dBm), because the device sits next to receivers.
- AP name, password, channel and power changes apply the next time Wi-Fi starts.

## USB CLI

Open the USB serial port (any baud). The device prints nothing by default.

```
help            status          config          log on|off      reboot
#               (Betaflight CLI emulation, used by the ELRS tools)
```

## Safety notes

- **Props off** for setup and testing. HT-Bridge is in the RC path.
- HT-Bridge never generates RC frames. Make sure your FC failsafe works with
  HT-Bridge installed: unplug the receiver and confirm the FC enters failsafe.
- Saving settings, OTA, factory reset, reboot and passthrough are refused while armed.
- **Flash writes stall the bridge.** On the ESP32-S3, any SPI-flash write
  (Save, OTA, PHY calibration on the first Wi-Fi start) briefly parks the
  bridge core, which causes a short RC gap. That is why all of these happen only
  while disarmed. Measure the gap on your bench (BENCH_TEST §8).
- At power-up the ESP32-S3 ROM prints its boot banner on GPIO43 (D6), towards
  the receiver's RX pad, for a few milliseconds before HT-Bridge takes over the pin.
- A core-1 watchdog restarts the device if the bridge loop stalls for more than 50 ms.
  The brownout detector is enabled.

## Project layout

```
src/bridge/   core-1 loop (UART LL), cut-through / store-and-forward engine, frame observer
src/proto/    CRSF, SBUS, CRC8 (pure C++)
src/ht/       head-tracking pipeline, switches, arm state (pure C++)
src/config/   config model + validation (pure C++), NVS store, manager
src/net/      Wi-Fi AP + policy, web server / WebSocket
src/usb/      CLI + Betaflight emulation (pure C++), USB glue + passthrough pump
src/diag/     seqlock snapshot, latency histogram, status JSON, supervisor
web/          single-file web UI
test/         host unit tests (pio test -e native)
docs/         PASSTHROUGH.md, BENCH_TEST.md
```

### Architecture in one paragraph

Core 1 runs a single max-priority task that busy-polls the three UART FIFOs
through the ESP-IDF low-level HAL (no UART driver or ISR). It never allocates,
logs or blocks, and it lives in IRAM/DRAM. Core 0 runs Wi-Fi, the web server,
the USB CLI/passthrough pump, config persistence and a watchdog. Config reaches
core 1 through a double buffer with generation/acknowledge, and is adopted only
between frames. Live data comes back through a seqlock snapshot at about 100 Hz.
Commands are generation counters. No read-modify-write atomics cross the cores.
