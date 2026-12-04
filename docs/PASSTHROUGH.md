# Receiver passthrough (Betaflight CLI emulation)

HT-Bridge sits between the ELRS receiver and the FC, so the FC can no longer
reach the receiver to flash it. Instead, HT-Bridge pretends to be a Betaflight
FC on its own USB port. The ExpressLRS tools then flash the receiver *through*
HT-Bridge with their **"Betaflight Passthrough"** method.

## Sources this was matched against

The protocol was read from the tool sources in December 2026:

| Source | What it does |
|---|---|
| ExpressLRS `src/python/BFinitPassthrough.py` (+ `SerialHelper.py`, `bootloader.py`) | Reference implementation used by ELRS Configurator and PlatformIO uploads |
| ExpressLRS `web-flasher` `src/js/passthrough.js` (+ `serialex.js`) | Web flasher |
| Betaflight `src/main/cli/cli.c` | Exact CLI strings (banner, prompt, errors, `serialpassthrough` output) |

## What the tools send, and what HT-Bridge answers

The port is opened at 115200 8N1. The web flasher may open it at the passthrough
baud instead, and the CLI ignores the baud either way.

| Step | Tool sends | Tool waits for | HT-Bridge replies |
|---|---|---|---|
| 1 | `#` (no CR/LF) | text up to `"# "` (or `CCC`), stripped result must end with `#` | `\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n\r\n# ` |
| 2 | `get serialrx_provider\r\n` | a line containing ` = CRSF` or ` = ELRS`, up to `"# "` | `serialrx_provider = CRSF` + prompt |
| 3 | `get serialrx_inverted\r\n` | ` = OFF` | `serialrx_inverted = OFF` + prompt |
| 4 | `get serialrx_halfduplex\r\n` | ` = OFF` or ` = AUTO` | `serialrx_halfduplex = OFF` + prompt |
| (5) | `get rx_spi_protocol\r\n` (only if 2–4 failed) | ` = EXPRESSLRS` | `###ERROR IN get: INVALID NAME: rx_spi_protocol###` (we are not an SPI-RX FC) |
| 6 | `serial\r\n` | lines matching `serial ((?:UART)?[0-9]+) ([0-9]+) ` with `mask & 64` (first match wins) | `serial 20 1 115200 57600 0 115200` and **`serial 1 64 115200 57600 0 115200`** |
| 7 | `serialpassthrough 1 <baud>\r\n` (default 420000) | nothing specific; Python sleeps 0.2 s and closes the port, JS reads up to 10 lines | `Port1 opened, baud = <baud>.` / `Forwarding, power cycle to exit.` |

Other behaviour:
- Characters are echoed and CR/LF/CRLF are all accepted, like Betaflight's interactive CLI. An empty line prints nothing.
- A `#` at the start of a line re-prints the banner and prompt. This handles a re-run after an aborted session.
- `exit` and `save` leave the CLI. HT-Bridge does **not** reboot, unlike Betaflight.
- Unknown commands get `###ERROR IN input: UNKNOWN COMMAND, TRY 'HELP'###`.
- `version` and `status` return stubs. Neither ELRS tool uses them.
- Port `1` (or `UART2`) is accepted by `serialpassthrough`. Other ports get `###ERROR IN serialpassthrough: INVALID PORT: x###`.
- **Refused while armed** (or while the arm latch is set because the link was lost while armed): `###ERROR IN serialpassthrough: ARMED, PASSTHROUGH REFUSED###`.

A native unit test (`test/test_bf_cli`) replays this transcript and applies the
tools' own parsing rules (delimiters, regexes, mask check) to the replies.

## After `serialpassthrough`

1. Core 1 stops the bridge. The FC sees silence and enters its own failsafe.
   HT injection stops.
2. The receiver UART (UART1) switches to the requested baud.
3. USB CDC and UART1 are bridged byte-for-byte through two lock-free 8 KB rings.
   A core-0 task moves USB data, and the core-1 loop moves UART data.
4. **Baud follows the host.** Every CDC line-coding change is applied to UART1.
   Before the change, bytes still queued at the old baud are allowed to drain
   (up to 5 ms).
5. DTR/RTS are ignored. USB writes go through TinyUSB directly, because Arduino's
   `USBCDC::write()` drops data unless DTR is asserted. The Arduino 1200-baud /
   DTR reset-to-bootloader is disabled (`Serial.enableReboot(false)`).
6. Closing or reopening the port does **not** exit passthrough. Between the CLI step
   and the reset step, the ELRS flow closes the port and reopens it at the
   passthrough baud.
7. The tool then sends the ELRS reboot-to-bootloader sequence to the receiver at
   the passthrough baud: `07 07 12 20` + 32 × `55`, then the CRSF `0x32 'b' 'l'`
   command frame. The receiver answers with its target name, and esptool flashes it
   with `--before no_reset`. HT-Bridge only forwards these bytes.

**Leaving passthrough** happens by USB bus unmount, by a power cycle, or with the
web UI's *Exit passthrough* button (which reboots HT-Bridge into a clean state).
A watchdog also ends it with a restart if the USB pump stalls for 1 s, or if the
host sends nothing to the receiver for 10 minutes. The FC TX pad is silenced
(disconnected from the UART, held idle-high) for the whole of passthrough.
If HT-Bridge is powered from the FC, unplugging USB may produce only a bus
*suspend* rather than an unmount. Power-cycle in that case.

## Assumptions that need bench verification

- [ ] ELRS Configurator, "Betaflight Passthrough", flashes an ESP8285/ESP32 ELRS receiver end to end.
- [ ] The ELRS web flasher, Betaflight passthrough, does the same. Check this with a browser that does not assert DTR too, if possible.
- [ ] esptool's baud handling. If it changes baud after loading its stub, the line-coding follow must keep the link alive.
- [ ] Windows, Linux and macOS CDC drivers all deliver line-coding events on reopen.
- [ ] STM32-based receivers are untested. They use a different bootloader path in the ELRS tools.
