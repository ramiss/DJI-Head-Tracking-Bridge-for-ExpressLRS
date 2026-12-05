# Soak / reliability test rig

`tools/soak_test.py` makes a PC stand in for the ELRS receiver and the flight
controller. It pushes a realistic CRSF stream through HT-Bridge for as long as
you like and checks **every frame that comes out**. The worst failure we care
about is HT-Bridge silently stopping (or changing) the RC stream. This test
measures exactly that, with timestamps.

**Props off / no aircraft involved.** The rig replaces the receiver and the FC.

## What you need
- HT-Bridge powered from USB (any USB port or charger).
- An FTDI USB-UART **set to 3.3 V logic**. The ESP32-S3 pins are not 5 V tolerant.
  A dual-UART FTDI (FT2232H / FT4232H) gives two COM ports and tests both directions.
  A single-UART FTDI (FT232R/H) tests the RC direction only.
- PlatformIO's Python, which already has `pyserial`:
  `%USERPROFILE%\.platformio\penv\Scripts\python.exe`

FTDI chips can do 420000 baud (FT232R: about 421 k, within 0.3 %).

## Wiring

Disconnect the real receiver and FC from HT-Bridge first.

**Two-port mode (recommended).** Port A is the fake receiver, port B is the fake FC:

| FTDI | → / ← | HT-Bridge |
|---|---|---|
| A TX | → | D6 (CRSF in from receiver) |
| A RX | ← | D7 (telemetry out to receiver) |
| B TX | → | D8 (telemetry in from FC) |
| B RX | ← | D9 (RC out to FC) |
| GND | — | GND (common ground, required) |

**Single-port mode** (`--loop`): FTDI TX → D6, FTDI RX ← D9, GND — GND.

SBUS (D1) can stay unconnected. The head-tracking channels then sit at their
park value, which the rig allows. Connect the O4 if you want SBUS loaded too.

## Windows setup (once)
Device Manager → Ports → your FTDI port → Properties → Port Settings → Advanced →
**Latency Timer = 1 ms**. Without this, USB delivery is batched up to 16 ms,
which shows up as jitter in the gap figures. Results stay valid either way.

## Running it

In the VS Code terminal, in the project folder:

```powershell
$py = "$env:USERPROFILE\.platformio\penv\Scripts\python.exe"

# two-port, until Ctrl+C, polling the bridge over its Wi-Fi (PC joined to HTBridge-XXXX)
& $py tools\soak_test.py --rx-port COM5 --fc-port COM6 --bridge

# overnight: 8 hours
& $py tools\soak_test.py --rx-port COM5 --fc-port COM6 --bridge --duration 480

# single-port FTDI
& $py tools\soak_test.py --rx-port COM5 --loop --bridge
```

To find the COM numbers, look in Device Manager → Ports. With a dual FTDI the
two ports are usually consecutive (A = lower number).

Useful options:
- `--baud 420000`: must match HT-Bridge's CRSF baud (Link / Serial tab).
- `--rate 500`: RC frames per second. Also try 250 and 1000.
- `--bridge`: polls `http://192.168.4.1` every 5 s and logs restarts, faults and stalls.
  It also reads your HT target channels and switch channels from the bridge.
  Without it, pass `--ht-channels 6,7,8` yourself.
- `--armed`: holds the arm channel armed. Wi-Fi turns off, so `--bridge` polling stops.
  This soaks the armed state with Wi-Fi off.
- `--arm-cycle 30`: toggles the arm channel every 30 s (30 s disarmed, 30 s armed). Each cycle
  turns HT-Bridge's Wi-Fi off and back on. That is the busiest moment for the Wi-Fi/web side
  (core 0), and it happens exactly when you arm. Use a period longer than the Wi-Fi on-delay
  (Wi-Fi tab) so the AP really comes back. With `--bridge`, polling works in the disarmed halves
  if Windows rejoins the AP by itself.
- `--corrupt-every 1000`, `--junk-every 97`, `--param-every 50`: stress mix (0 = off).

A status line prints every 10 s. Any problem prints immediately with a
timestamp. Ctrl+C (or the end of `--duration`) prints a summary and a
**PASS/FAIL** result, and appends all events to `soak_log.txt`.

## What it checks

| Check | How | Must be |
|---|---|---|
| No RC frame lost, duplicated or reordered | 22-bit sequence number in CH1/CH2 of every RC frame | 0 |
| No channel changed except HT targets | every other channel has a value derived from the sequence | 0 mismatches |
| Valid stays valid | RC frames sent valid must arrive with a valid CRC | 0 bad |
| **Invalid stays invalid** | every 1000th RC frame is sent with a broken CRC and must arrive still broken | 0 "CRITICAL" |
| Other frame types untouched | sequenced link-statistics and parameter frames, byte-compared | 0 lost / changed |
| Junk passes through | non-sync junk bytes between frames; total bytes in = bytes out | equal |
| Telemetry FC → RX (two-port) | sequenced battery frames, byte-compared | 0 lost / changed |
| No silence | time between RC frames out of the bridge | no gap > 100 ms |
| Bridge-added gaps | gap out minus the gap the PC actually sent, which cancels PC/USB hiccups | ideally 0 over 20 ms |
| No restarts / faults | `/api/status` uptime and fault (with `--bridge`) | 0 |
| Bridge reachable while disarmed | with `--bridge`: 30 s of failed polls while disarmed prints a warning (a crash restart keeps Wi-Fi off until BOOT or a power-cycle; the Wi-Fi idle timeout, if enabled, also turns it off). Informational: a real restart also shows as an RC silence | 0 warnings |
| No memory leak | bridge free heap at the first poll, the last poll and the lowest (with `--bridge`) | no steady fall over hours |

The rig was checked against a simulated bridge. A healthy run passes. A dropped
chunk, a flipped bit and a 300 ms stall are each caught and reported.

The latency figure includes USB/FTDI delay. It is a sanity check only. Measure
the bridge's real added latency with a logic analyzer (BENCH_TEST §2).

## Suggested programme
1. **10 minutes**, two-port, `--bridge`, HT off (Head Tracking → master off): pure transparency. Expect PASS.
2. **10 minutes** with HT on and target channels set: only those channels may differ.
3. **1 hour** while you use the web UI: Live tab open on phone and PC, change settings, Save a few times (disarmed).
   Saves briefly stall the bridge, and the rig shows how long. Note the max gap: ______ ms.
4. **8 hours overnight**, untouched, `--duration 480`. Expect PASS with 0 lost frames and 0 restarts.
5. **1 hour `--armed`** (Wi-Fi off).
5a. **1 hour `--arm-cycle 30`** with the Live tab open on your phone: 60 Wi-Fi off/on cycles with a client connected. Expect PASS, 0 restarts.
6. Repeat 1 at 921600 / 1870000 baud if you use them. Check the FTDI supports the rate.

The bridge's own counters agree with the rig. The Live tab now shows **RC to FC:
longest gap** and **gaps > 50 ms / > 100 ms** (reset with *Reset counters*).
These also work in the real-system soak (receiver → HT-Bridge → FC), where no PC is in the loop.
