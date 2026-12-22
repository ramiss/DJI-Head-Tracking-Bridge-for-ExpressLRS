## DJI Head Tracking Bridge for ExpressLRS

Watch the video here:  
[https://youtu.be/8wiJILHnYsM](https://youtu.be/8wiJILHnYsM)

Provides for an ESP32-S3 to pass through ExpressLRS while also receiving the headtracking data from the 04 air unit's SBUS and sends those sbus channels to the flight controller as ExpressLRS channels.

Written for and tested on a Seeeduino XIAO ESP32-S3.  Other targets provided for flexibility, but have not been tested at this time, even on the bench. The Seeeduino XIAO ESP32-S3 hardware build quality is also a known good variable, in this developer's opinion.

ELRS input is prioritized and immediately passes through untouched.

Measured latency introduced by the ESP and this firmware is averaging 24 µs, and at worst about 70 µs - which is about 7 / 100,000's of a second, or 0.07 milliseconds, of added latency. Essentially nothing.

\> **Status:** Testing in flight with no issues, but use at your own risk.  
\> Work through [docs/BENCH\_TEST.md](docs/BENCH_TEST.md)with **props off** before flying. 

## What it does

*   **RX → FC:** every byte is forwarded at once. In **cut-through** mode, the  
    head-tracking channels are patched into `RC_CHANNELS_PACKED` frames _while_  
    _the frame is passing through_, so the added latency is about one byte time or  
    less. Link statistics, telemetry, Lua/parameter, MSP and every other frame  
    type are forwarded byte-for-byte.
*   **FC → RX (telemetry):** forwarded byte-for-byte and never modified.
*   **Safety by design:**
    *   HT-Bridge never creates RC frames. If the receiver goes silent, the FC sees silence and fails safe.
    *   A corrupted frame always stays invalid. The CRC is never "repaired".
    *   With HT disabled the bridge is fully transparent.
    *   **If anything in the bridge goes wrong, it goes silent towards the FC**, exactly like an ELRS  
        receiver that has stopped sending, so the FC enters its own RX failsafe. Then it restarts.  
        See [Fault handling](#fault-handling-fail-silent).
*   **Head tracking:** per axis you get input/output limits, reverse, deadband,  
    expo, gain (default 1.4), recenter, and a park position with offset. Parking uses smooth  
    ramps, with no steps. If SBUS is lost, the last value is held, then the output  
    ramps to park (centre by default). Edge hold and pitch freeze stop the goggles'  
    flips (see [DJI goggles settings](#dji-goggles-settings)).
*   **Switches:** recenter, Lock Center (disable headtracking), and the arm channel. Like  
    Betaflight modes, each is active while its channel is inside a range you set, and  
    several can share one channel (e.g. a 3-position switch). Lock Center ramps every axis  
    to true centre, 1500 µs, plus a per-axis offset.
*   **Wi-Fi AP + web UI** for setup and live monitoring. Wi-Fi turns **off when armed**.
*   **Receiver flashing through the bridge:** HT-Bridge emulates Betaflight's  
    passthrough on its USB port, so ELRS Configurator and the ELRS web flasher can  
    flash the receiver.

## Wiring

Three ESP32-S3 boards are supported, each with its own build target. The firmware is the  
same; only the pins and the status LED differ. All logic is 3.3 V. SBUS is inverted in the  
UART hardware, so no external inverter is needed. Pins are defined in  
[src/board\_pins.h](src/board_pins.h) (XIAO defaults) and overridden per board in  
[platformio.ini](platformio.ini).

| Board | Build target | Flash | Wi-Fi antenna | Status LED |
| --- | --- | --- | --- | --- |
| Seeed XIAO ESP32-S3 | `xiao_s3` (default) | 8 MB | external, U.FL (**must be fitted**) | orange user LED |
| ESP32-S3 SuperMini | `supermini_s3` | 4 MB | on-board ceramic | RGB (WS2812) on GPIO48 |
| Adafruit QT Py ESP32-S3 (8 MB, no PSRAM) | `qtpy_s3` | 8 MB | on-board PCB | RGB NeoPixel on GPIO39 |
| Adafruit QT Py ESP32-S3 (4 MB + 2 MB PSRAM) | `qtpy_s3_n4r2` | 4 MB | on-board PCB | RGB NeoPixel on GPIO39 |

\> The SuperMini and QT Py targets build, but have **not yet been tested on hardware**.  
\> Run the full [bench test](docs/BENCH_TEST.md) on them before flying.

### Seeed XIAO ESP32-S3

| Signal | From → To | XIAO pin | GPIO |
| --- | --- | --- | --- |
| CRSF in (RC, link stats) | ELRS RX **TX** pad → HT-Bridge | **D7** | 44 |
| CRSF out (telemetry) | HT-Bridge → ELRS RX **RX** pad | **D6** | 43 |
| CRSF out (RC) | HT-Bridge → FC UART **RX** pad | **D8** | 7 |
| CRSF in (telemetry) | FC UART **TX** pad → HT-Bridge | **D9** | 8 |
| SBUS in (head tracking) | O4 **yellow S.Bus** wire → HT-Bridge | **D1** | 2 |
| Power | FC 5 V BEC → XIAO **5V**, common **GND** |   |   |

![HT-Bridge wiring with a Seeed XIAO ESP32-S3, ELRS receiver, DJI O4 Air Unit and flight controller](docs/img/wiring_xiao.png)

### ESP32-S3 SuperMini

The pads are labelled with their GPIO numbers. Clones differ in pin order along the  
edges, so go by the labels, not by position.

| Signal | From → To | SuperMini pad | GPIO |
| --- | --- | --- | --- |
| CRSF in (RC, link stats) | ELRS RX **TX** pad → HT-Bridge | **4** | 4 |
| CRSF out (telemetry) | HT-Bridge → ELRS RX **RX** pad | **5** | 5 |
| CRSF out (RC) | HT-Bridge → FC UART **RX** pad | **6** | 6 |
| CRSF in (telemetry) | FC UART **TX** pad → HT-Bridge | **7** | 7 |
| SBUS in (head tracking) | O4 **yellow S.Bus** wire → HT-Bridge | **2** | 2 |
| Power | FC 5 V BEC → SuperMini **5V**, common **GND** |   |   |

```plaintext
                 +--------------------------+
 ELRS RX  TX ----&gt;| 4      ESP32-S3        6 |----&gt; RX  FC (serial RX UART)
          RX &lt;----| 5      SuperMini       7 |&lt;---- TX
                 |                          |
 DJI O4 S.Bus ---&gt;| 2 (inverted in HW)       |
                 |                    5V GND |&lt;---- FC 5 V BEC / GND
                 |  USB-C: CLI + passthrough |
                 +--------------------------+
```

*   Status LED: the RGB LED on GPIO48 shows the same blink patterns as the XIAO's LED,  
    in **green** (normal), **red** (safe mode) or **blue** (receiver passthrough). Some  
    clones wire the LED with red and green swapped.
*   Leave GPIO 0, 3, 45, 46 (strapping), 19/20 (USB) and 43/44 (boot log UART) unconnected.

### Adafruit QT Py ESP32-S3

Both versions (8 MB no PSRAM, and 4 MB + 2 MB PSRAM) use the same pins. Pick the build target  
for yours: `qtpy_s3` or `qtpy_s3_n4r2`.

| Signal | From → To | QT Py pin | GPIO |
| --- | --- | --- | --- |
| CRSF in (RC, link stats) | ELRS RX **TX** pad → HT-Bridge | **RX** | 16 |
| CRSF out (telemetry) | HT-Bridge → ELRS RX **RX** pad | **TX** | 5 |
| CRSF out (RC) | HT-Bridge → FC UART **RX** pad | **A0** | 18 |
| CRSF in (telemetry) | FC UART **TX** pad → HT-Bridge | **A1** | 17 |
| SBUS in (head tracking) | O4 **yellow S.Bus** wire → HT-Bridge | **A2** | 9 |
| Power | FC 5 V BEC → QT Py **5V**, common **GND** |   |   |

```plaintext
                        +-----------------------+
 FC (serial RX)  RX &lt;---| A0                5V  |&lt;---- FC 5 V BEC
                 TX ---&gt;| A1                GND |&lt;---- GND
 DJI O4 S.Bus ---------&gt;| A2    QT Py       3V  |
                        | A3    ESP32-S3    MO  |
                        | SDA               MI  |
                        | SCL               SCK |
 ELRS RX  RX &lt;----------| TX                RX  |&lt;---- TX  ELRS RX
                        |  USB-C: CLI, passthru |
                        +-----------------------+
```

*   Status LED: the NeoPixel (GPIO39, powered through GPIO38) shows the same blink patterns  
    as the XIAO's LED, in **green** (normal), **red** (safe mode) or **blue** (receiver passthrough).
*   The STEMMA QT connector, A3, SDA, SCL, MO, MI and SCK are not used.
*   Flashing HT-Bridge replaces the QT Py's UF2 bootloader. Flash over USB with PlatformIO  
    (or hold **BOOT** while plugging in); drag-and-drop UF2 is no longer available.

## Build and flash

**Without building:** download **HT-Bridge-Flasher.exe** from the  
[latest release](https://github.com/ramiss/DJI-Head-Tracking-Bridge-for-ExpressLRS/releases/latest),  
plug the bridge in over USB (disarmed), pick your board and a release, and press **Flash**.  
See [flasher/README.md](flasher/README.md).

**Building it yourself** needs [PlatformIO](https://platformio.org/) Core.

```plaintext
pio run -e xiao_s3                  # build
pio run -e xiao_s3 -t upload        # flash over USB
pio test -e native                  # host unit tests
```

For another board, replace `xiao_s3` with its build target (see [Wiring](#wiring)):  
`supermini_s3`, `qtpy_s3` or `qtpy_s3_n4r2`. The bring-up build `xiao_s3_diag` exists for the XIAO only.

*   The platform is pinned to **pioarduino 55.03.37** (Arduino-ESP32 3.3.7, ESP-IDF 5.5).  
    Newer pioarduino releases (55.03.38 and later) require **PlatformIO Core ≥ 6.2**.  
    To move to them, upgrade Core, change the `platform =` URL in `platformio.ini`,  
    rebuild, and re-run the bench tests.
*   The web UI ([web/index.html](web/index.html)) is gzipped into  
    `include/web_index_gz.h` automatically before each build by  
    [tools/embed\_web.py](tools/embed_web.py).
*   USB is TinyUSB CDC (`ARDUINO_USB_MODE=0`). **Two COM ports:** the running firmware  
    and the chip's built-in bootloader are different USB devices, so Windows gives them  
    different COM numbers (for example COM13 for the firmware, COM3 for the bootloader).  
    Upload to the firmware's port, or give no port at all. PlatformIO sends a 1200-baud  
    "touch" that restarts the chip into its bootloader, waits for the bootloader port, and  
    flashes that. This "touch" restart only works while disarmed. If an upload doesn't start,  
    hold **BOOT** while plugging in USB, then flash (the bootloader port is used directly).
*   **Bring-up / fault finding:** `pio run -e xiao_s3_diag -t upload`, then `pio device monitor -e xiao_s3_diag`.  
    The same firmware, but on the S3's hardware USB-serial port, which stays visible even if the firmware hangs or crashes.  
    It prints each startup step, the Wi-Fi AP state and a status line every 2 s, plus a crash dump if one occurs.  
    Receiver passthrough is not available in this build.
*   Later updates can also go over Wi-Fi: **Firmware** tab → upload  
    `.pio/build/<target>/firmware.bin` (for example `.pio/build/xiao_s3/firmware.bin`). This only works while disarmed.  
    An OTA update does not change the partition table  
    ([partitions\_htb.csv](partitions_htb.csv): Arduino's 8 MB layout without the core-dump  
    partition; 4 MB boards use [partitions\_htb\_4mb.csv](partitions_htb_4mb.csv)). Flash over USB once to change it. The saved config is kept, because NVS does not move.
*   **Releases** are built by GitHub Actions ([.github/workflows/release.yml](.github/workflows/release.yml))  
    when a `v*.*.*` tag is pushed: all four boards, `flash-manifest.json` and the flasher `.exe`.  
    Use the PlatformIO tasks **Publish Release** / **Publish Pre-release** (`pio run -t publish_release`),  
    which check the tree is clean, push the branch, suggest the next version, tag and push.  
    The firmware version shown in the web UI and CLI comes from the tag (`git describe` for local builds).  
    Other tasks: **Build Flasher (.exe)** and **Run Flasher (from source)**.
*   The **diag** build prints crash details on its USB port. The normal build keeps no crash  
    dump, so that a crash restarts as fast as possible.

## First-time setup

1.  **XIAO only:** fit the **Wi-Fi antenna** to the XIAO's U.FL connector. The board has no antenna of its own, and without one the AP is not visible even close by. (The SuperMini and QT Py have on-board antennas.)  
    Flash the firmware, wire it up, and power from the FC. **Props off.**
2.  Join the Wi-Fi network `**HTBridge-XXXX**` (password `**htbridge**`). The  
    setup page should open by itself. If not, browse to **http://192.168.4.1**.
3.  **Link / Serial:** set the CRSF baud to match your receiver and FC  
    (default 420000). The SBUS speed is detected automatically (normal 100000 or fast 200000).
4.  **Live:** check that the ELRS bars follow your sticks and that SBUS frames  
    arrive (the SBUS pill is green).
5.  **Head Tracking → Detect SBUS channels.** Move your head for 5 s, then use  
    the per-axis **Detect** buttons to assign pitch, yaw and roll. The defaults  
    are CH14/15/16 (taken from a community DJI Goggles 3 / O4 Pro project).  
    SBUS has only 16 proportional channels, so confirm yours on the bench.
6.  Pick a **CRSF target channel** for each axis. Use AUX channels your radio  
    does not use. CH1–4, the arm channel and the switch channels are refused.
7.  Set reverse, limits, deadband, expo and gain while watching the live preview.
8.  **Switches:** set the **arm channel** and its range (default CH5, armed at 1525–2100 µs,  
    i.e. above centre), the same way as Betaflight's Modes tab. This drives the Wi-Fi policy  
    and the safety refusals, so get it right. Optionally set the Recenter and  
    Lock Center (disable headtracking) switches; they may share a channel with each other  
    or with the arm switch. Lock Center sends 1500 µs plus the per-axis offset on that page,  
    kept within each axis's output min/max; the page shows the resulting µs per axis.  
    Saved configs from older versions are converted: "above threshold T" becomes T+1–2100,  
    "inverted" becomes 900–T.
9.  Press **Save**. Settings apply live as you edit. Save makes them permanent.

## Flight controller settings

All three need a **full-duplex** CRSF UART (TX and RX wires) on the UART wired to the bridge's FC pins  
(XIAO D8/D9),  
not inverted, not half-duplex. HT-Bridge passes every frame type through byte-for-byte, so  
telemetry (including ArduPilot passthrough telemetry), Lua and MSP work as without it. Map the  
HT target channels to your gimbal or camera servos (or modes) as usual.

**The arm channel matters.** HT-Bridge uses it to turn Wi-Fi off and to refuse Save, firmware  
update and reboot while armed (a flash write briefly pauses the RC path). If you arm with a  
**stick gesture** instead of a switch, HT-Bridge cannot see that you are armed: use a switch,  
or the flight-mode hint below.

### Betaflight

*   Serial RX, provider **CRSF**.
*   **Disable CRSF baud negotiation:** `set crsf_use_negotiated_baud = OFF` (the default).  
    HT-Bridge does not follow negotiated baud changes, and the UI warns if it sees them.
*   Flight-mode hint: works as is (Betaflight marks disarmed with `*`, `!` or `?`).

### INAV

*   Receiver type Serial, provider **CRSF**. INAV has no CRSF baud negotiation.
*   Arming is always on a switch (ARM mode): set the same channel as HT-Bridge's arm channel.
*   Flight-mode hint: works as is (INAV sends `OK`, `WAIT` or `!ERR` while disarmed).

### ArduPilot

*   `SERIALx_PROTOCOL = 23` (RCIN) on the UART, `RSSI_TYPE = 3`.
*   **Set RC\_OPTIONS bit 13** (use 420 kbaud for ELRS). Without it ArduPilot runs CRSF at  
    416 kbaud, about 0.8 % off HT-Bridge's 420 kbaud.
*   **Arming:** ArduPilot often arms with the rudder stick, which HT-Bridge cannot see. Use an  
    arm switch (`RCx_OPTION = 153`, Arm/Disarm) on HT-Bridge's arm channel, or enable the  
    RC\_OPTIONS option \*"annotate CRSF flight mode with \* on disarm"\* and turn on HT-Bridge's  
    flight-mode hint. Without that option ArduPilot's flight-mode string looks the same armed  
    and disarmed, and the hint stays inactive.
*   ArduPilot accepts a baud change if the radio side proposes one (CRSFv3). ELRS does not  
    propose one; if the UI ever shows _CRSF baud negotiation detected_, the link will break.
*   ArduPilot's own note: rebooting the autopilot over MAVLink can lose the CRSF receiver until  
    the receiver is power-cycled.

## ELRS receiver settings

Serial protocol **CRSF**, at the same baud as HT-Bridge.

**No other ELRS setting is needed for head tracking.** The receiver sends the FC all  
16 channel slots in every RC frame, in every switch mode. HT-Bridge writes the head-tracking  
value into the target slot of each frame, at full CRSF resolution, from the O4's SBUS.  
You do not need a 12ch/16ch switch mode or a "Full" packet rate for the target channels.  
The head-tracking update rate equals the packet rate (HT-Bridge never creates frames).  
The **packet rate does affect head-tracking latency**: a new head position waits for the next  
receiver frame, on average half a packet interval (about 2 ms at 250 Hz, 1 ms at 500 Hz,  
0.5 ms at 1000 Hz).

**A CRSF target is overwritten**: whatever the receiver sends on it never reaches the FC.  
What the receiver puts in each slot (checked in the ELRS 3.6.4 and 4.1.0 receiver source):

| Channel | Hybrid / Wide | Full res 8ch / 12ch | Full res 16ch |
| --- | --- | --- | --- |
| CH1–4 | sticks | sticks | sticks |
| CH5 | arm | arm | arm |
| CH6–12 | radio switches | 8ch: CH6–8 radio · 12ch: CH6–12 radio | radio |
| CH13 | not used | not used | radio |
| CH14 | ELRS 4.x: copy of the arm state · 3.6: not used | 4.x: arm copy | radio |
| CH15 | link quality (LQ) | LQ | radio |
| CH16 | RSSI (dBm) | RSSI | radio |

Good targets: **CH13** in Hybrid/Wide, **CH9–12** in 8ch Full, otherwise any channel  
your radio leaves unused. CH15/CH16 are fine unless your FC or OSD reads LQ/RSSI from a  
channel (Betaflight normally takes them from ELRS's link-statistics frames instead).  
CH1–4, the arm channel and the HT-Bridge switch channels are refused as targets.

The **Head Tracking** page warns you if the receiver is sending changing values on a target  
channel (your radio uses it), and notes CH14–16 as above.

## DJI goggles settings

*   Enable head tracking output on the O4 S.Bus wire.
*   SBUS **normal or fast**: either works. HT-Bridge detects the speed. If bytes arrive but no  
    valid frames for 0.3 s, it tries the other speed. It uses the SBUS values only after 3 valid  
    frames in a row. The detected speed and frame rate are on the **Live** page (SBUS card).  
    Fast SBUS halves the time a frame takes on the wire (3 ms → 1.5 ms).
*   **SBUS lost → centre:** SBUS stops, a frame flagged _failsafe_, or frames flagged _frame lost_  
    (old values repeated, e.g. goggles off) for longer than the SBUS timeout (100 ms): each axis  
    holds its last value for the SBUS hold time (0.5 s), then ramps to its park position, i.e. the  
    output centre plus the park offset (0 by default).
*   **Flip at the range ends (edge hold):** turn past the end of the O4's range on yaw or roll  
    and its value flips to the other end. With **Edge hold** (per axis, on by default) HT-Bridge  
    holds the axis at the edge it left until the value flips back, i.e. until you come back the  
    same way. A flip is a jump of more than half the range, through the middle, within 3 frames;  
    no real head movement is that fast. The hold is dropped if SBUS is lost, and if the value  
    comes back near the centre while held, so an axis never stays stuck at an edge.  
    Diagnostics: each axis card shows flips, steps over 300 µs, the largest step, and the raw  
    values around the latest big step (3 before, the step, 4 after). With `log on` in the USB  
    CLI, every big step is also printed as `ht: yaw step ... [step] ...`.
*   **Gimbal flip near the pitch extremes (pitch freeze):** look far enough up or down and the  
    goggles flip yaw and roll over to one side. With **Pitch freeze** (Head Tracking → Global,  
    on by default) yaw and roll keep their last values while pitch is beyond the pitch axis's  
    **input min/max**, and follow again once pitch is 10 µs back inside. Set pitch input min/max  
    to just before the flip starts; with the default limits (988–2012) it never triggers. The  
    pitch input range also sets how far you move your head for full pitch output. The yaw/roll  
    cards show _FROZEN_ meanwhile. A recenter pressed while frozen is applied after release.

## Receiver flashing mode (ESP32 USB emulates Betaflight passthrough)

1.  Plug HT-Bridge's USB-C into the computer. The FC can stay unpowered from USB,  
    but HT-Bridge and the receiver need power (USB or the FC BEC).
2.  In **ELRS Configurator** (or the ELRS web flasher), choose the receiver  
    target and the **Betaflight Passthrough** method. Select HT-Bridge's COM port.
3.  Flash. HT-Bridge answers like a Betaflight FC, then bridges USB ↔ receiver.  
    While this runs, the FC sees no RC (failsafe) and the web UI shows _Passthrough active_.
4.  Afterwards, power-cycle HT-Bridge or press **Exit passthrough** in the web UI.

Passthrough is refused while armed. Details: [docs/PASSTHROUGH.md](docs/PASSTHROUGH.md).

## Wi-Fi behaviour and recovery

*   The AP is **off when armed**: immediately if nothing is connected. With a phone  
    or laptop connected it stays up 1 s longer, so the web UI can show  
    \*"Wi-Fi is disabled while armed"\* before the page disconnects. Saving,  
    firmware update, reboot and receiver flashing are refused from the moment you arm.
*   **Keep on while armed (optional, off by default):** Wi-Fi that is on when you  
    arm stays on, through arming and disarming. It never _starts_ while armed  
    (starting can write calibration data to flash). Everything refused while armed  
    is still refused. The RC link runs on its own core either way, but the AP is a  
    2.4 GHz transmitter next to your receiver and adds heat: with a 2.4 GHz ELRS  
    link, range-test before flying with this on.
*   It comes back `on delay` (2 s by default) after a disarmed state is seen.
*   If the link is lost while armed, it stays off until a disarmed state is seen again.
*   On the bench, with the link never up, it comes on about 2 s after boot.
*   **Recovery:** hold **BOOT** for 3 s to force the AP on for 5 minutes. Use this  
    if a wrong arm channel makes the device think it is always armed.
*   Default TX power is 13 dBm (about 20 mW). Change it on the Wi-Fi tab: lower means less heat and less 2.4 GHz noise next to the receiver, higher means more range.
*   **Idle timeout (optional, off by default):** _Turn off when idle_ on the Wi-Fi tab  
    switches the AP off after _Idle timeout_ seconds (300 by default, 30..3600) with no  
    phone or laptop connected. The timer restarts whenever a client is connected. To  
    get Wi-Fi back: arm then disarm (props off!), power-cycle, or hold BOOT 3 s. It is  
    off by default because the BOOT button is usually not reachable inside an airframe;  
    only enable it if arming/power-cycling is an easy way back for you.
*   AP name, password, channel and power changes apply the next time Wi-Fi starts.

## USB CLI

Open the USB serial port (any baud). The device prints nothing by default.

```plaintext
help            status          config          log on|off      reboot
selftest fault|stall|wdt|panic  (bench tests of the fail-silent path; refused while armed)
#               (Betaflight CLI emulation, used by the ELRS tools)
```

## Safety notes

*   **Props off** for setup and testing. HT-Bridge is in the RC path.
*   HT-Bridge never generates RC frames. Make sure your FC failsafe works with  
    HT-Bridge installed: unplug the receiver and confirm the FC enters failsafe.
*   Saving settings, OTA, factory reset, reboot and Receiver flashing mode (ESP32 USB emulates Betaflight passthrough) are refused while armed.  
    The arm channel never affects the RC link itself: RX→FC forwarding runs the same armed or disarmed.  
    Saving and factory reset are also refused during receiver passthrough.  
    A reboot scheduled from the web UI waits if the aircraft arms before it fires.
*   **Flash writes stall the bridge.** On the ESP32-S3, any SPI-flash write  
    (Save, OTA, PHY calibration on the first Wi-Fi start) briefly parks the  
    bridge core, which causes a short RC gap. That is why all of these happen only  
    while disarmed. Measure the gap on your bench (BENCH\_TEST §8).
*   XIAO only: at power-up the ESP32-S3 ROM prints its boot banner on GPIO43 (D6), towards  
    the receiver's RX pad, for a few milliseconds before HT-Bridge takes over the pin.  
    The SuperMini and QT Py pin maps do not use GPIO43.
*   A core-0 supervisor restarts the device, with the FC output silenced, if the bridge loop stalls for more than 50 ms.  
    Any detected fault does the same. The bridge loop also feeds the chip's RTC hardware watchdog, so it is reset  
    even if core 0 is dead. See [Fault handling](#fault-handling-fail-silent). The brownout detector is enabled.

## Fault handling (fail silent)

HT-Bridge treats "output nothing" as the only safe failure. A frame with  
every channel at zero would still be a _valid_ frame, and the FC would obey it.  
Only silence makes Betaflight declare RX loss and run its failsafe. So on any  
fault, HT-Bridge:

1.  **Silences the FC output.** The FC TX pad (D8) is disconnected from the  
    UART and driven idle-high, so nothing more can reach the FC, whatever the  
    UART does.
2.  **Restarts.** The reason is kept in RTC memory. For restarts HT-Bridge  
    starts itself, the FC pad is held high through the reset, so the FC sees  
    continuous silence until the bridge is running again (measure the gap in  
    BENCH\_TEST §12). After a crash or hardware-watchdog reset the pad is not  
    held: it floats until the bridge starts, and the FC's RX pull-up decides  
    what it sees (no valid frames either way).

A crash on either core always resets the whole chip: the ESP32-S3 has no way to  
keep one core running. While armed, Wi-Fi and the web server are off, so  
core 0 runs very little. The crash-dump partition is removed, so a crash  
restarts without writing flash first.

**Restart never depends on one core alone:**

*   core 1 stops, hangs or faults → the supervisor (core 0) restarts within 50 ms;
*   the supervisor does not act (core 0 stuck) → the RTC watchdog, fed only by the  
    bridge loop, resets the chip after 0.5 s (8 s during boot and flash writes, when  
    the bridge loop is parked);
*   interrupts disabled on either core for 300 ms → interrupt watchdog reset.

What counts as a fault:

| Detected by | Condition | Limit |
| --- | --- | --- |
| core 1 (bridge) | a byte for the FC would have to be dropped (TX queue full) | immediate |
| core 1 | cut-through did not emit exactly one byte per input byte | immediate |
| core 1 | RX→FC byte accounting: bytes in ≠ bytes out + bytes held | checked on every read |
| core 1 | FC UART TX not draining | 20 ms |
| core 1 | a head-tracking value is not finite, or is outside that axis's output limits | before it is injected |
| core 1 | the adopted config breaks a target-channel guard (CH1–4, arm or switch channel, duplicate) | on adoption |
| supervisor (core 0) | bridge loop stopped (heartbeat frozen) | 50 ms (500 ms during a flash write) |
| supervisor | receiver passthrough: USB pump stopped | 1 s |
| chip (RTC watchdog) | bridge loop stopped feeding it (independent of core 0) | 0.5 s (8 s during boot / flash writes) |
| chip | crash (panic) on either core, or interrupt watchdog | immediate / 300 ms |

Not faults:

*   **SBUS / head-tracking loss** holds the last value, then ramps to park. The aircraft keeps flying normally.
*   **Receiver silence** is passed on as silence, so the FC fails safe by itself.
*   **UART overruns and CRC errors on the input** are counted. The FC rejects the damaged frames by CRC.

**Not restarted for non-critical reasons:**

*   The core-0 task watchdog (a core-0 task hogging the CPU for 5 s) resets the  
    chip only while disarmed. While armed, RC keeps flowing: core 1 does not need core 0.
*   After a **crash or watchdog reset**, Wi-Fi stays off until a power cycle or a  
    deliberate reboot. Hold BOOT for 3 s to turn it on anyway. The Wi-Fi/web code is the  
    likeliest cause, and this stops it from restarting the chip over and over.
*   Wiring problems never cause a restart. A missing receiver, FC or O4 is just silence.

**Safe mode.** After **3 fault restarts in a row**, the bridge boots in safe  
mode. Head tracking is forced off and it works as a plain transparent pipe.  
Safe mode does not read flash at boot: it runs the config that was running  
before the restarts (a copy kept in RTC memory; NVS only if there is no valid copy).  
The web UI shows a red banner, and the LED double-flashes every 2 s. Safe mode  
ends with a power cycle or a deliberate reboot (UI/CLI). The count of fault  
restarts resets after 60 s of healthy running (but not while in safe mode).

**Receiver passthrough watchdog.** The FC is already silent during  
passthrough. HT-Bridge restarts (ending passthrough) in two cases:

*   the USB pump stalls for 1 s;
*   the host sends nothing to the receiver for 10 minutes.

Two things are counted but do _not_ force a restart:

*   receiver→USB bytes dropped while the host is not reading. The ELRS tools  
    close and reopen the port mid-sequence while the receiver keeps streaming  
    CRSF, so this is normal.
*   UART overruns. esptool's own checksums and retries handle these.

The last reset reason, fault-restart count and safe-mode state are shown in  
**Wi-Fi & System**, by the CLI status command, and in /api/status (sys.last\_reset, sys.safe\_mode).

## Project layout

```plaintext
src/bridge/   core-1 loop (UART LL), cut-through / store-and-forward engine, frame observer
src/proto/    CRSF, SBUS, CRC8 (pure C++)
src/ht/       head-tracking pipeline, switches, arm state (pure C++)
src/config/   config model + validation (pure C++), NVS store, manager
src/net/      Wi-Fi AP + policy, web server / WebSocket
src/usb/      CLI + Betaflight emulation (pure C++), USB glue + passthrough pump
src/diag/     seqlock snapshot, latency histogram, status JSON, supervisor, fault/boot record (pure C++)
web/          single-file web UI
test/         host unit tests (pio test -e native)
docs/         PASSTHROUGH.md, BENCH_TEST.md, SOAK_TEST.md
tools/        embed_web.py (UI build step), pio_tasks.py (version + PlatformIO tasks),
              publish_release.py, make_release.py (release assets), soak_test.py (PC reliability test rig)
flasher/      HT-Bridge Flasher desktop app (PySide6 + esptool)
.github/      release workflow (tag -&gt; firmware + flasher release), flasher CI build
```

### Architecture in one paragraph

Core 1 runs a single max-priority task that busy-polls the three UART FIFOs  
through the ESP-IDF low-level HAL (no UART driver or ISR). It never allocates,  
logs or blocks, and it lives in IRAM/DRAM. Core 0 runs Wi-Fi, the web server,  
the USB CLI/passthrough pump, config persistence and a watchdog. Config reaches  
core 1 through a double buffer with generation/acknowledge, and is adopted only  
between frames. Live data comes back through a seqlock snapshot at about 100 Hz.  
Commands are generation counters. No read-modify-write atomics cross the cores.