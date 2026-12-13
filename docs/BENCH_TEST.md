# Bench test checklist

None of the items below has been verified on hardware. The firmware builds and
the host unit tests pass. Everything that depends on real UARTs, USB, Wi-Fi,
the DJI O4 or the flight controller still needs checking here.

**Props off for every test.** HT-Bridge is in the RC path.

Equipment: ELRS receiver + transmitter, Betaflight FC, DJI O4 air unit +
goggles, a logic analyzer (≥ 8 MHz sample rate for 420 kbaud; ≥ 24 MHz for
1.87 Mbaud), and USB access to both HT-Bridge and the FC.

## 1. Basic bring-up
- [ ] Wiring matches the README table, with a common GND.
- [ ] At power-up the LED gives a short flash every 2 s (no link). It turns solid once the link is up and SBUS frames arrive.
- [ ] The USB CLI `status` reports `boot->bridge` time. Record it: ______ µs.
- [ ] The ESP32 ROM boot banner goes out on D6 (GPIO43 = UART0 TX at reset) towards the receiver's RX pad for a few ms at power-up. Confirm the receiver ignores it (no bind/boot mode change), and record what the analyzer shows.
- [ ] The web UI loads at `http://192.168.4.1` from a phone and a laptop. No captive-portal pop-up appears (by design: open `http://192.168.4.1` yourself). The phone may report "no internet" for this network; choose to stay connected.
- [ ] All six tabs render. The Live bars move with the sticks and the head. No console errors in the browser dev tools.

## 2. Transparency and latency
- [ ] HT master **off**: byte-compare the logic analyzer captures of D7 (RX→ESP) and D8 (ESP→FC). They must be identical apart from the delay.
- [ ] **Added latency, cut-through, RX→FC**: from the end of each byte's stop bit on D7 to the start of the same byte on D8. min ____ avg ____ max ____ µs. Compare with the UI figure.
- [ ] **Added latency, store-and-forward, RX→FC**: from the first byte of the RC frame on D7 to the first byte on D8. Expect about one frame time (~620 µs at 420 k). ____ µs.
- [ ] **Telemetry FC→RX** (D9 → D6): added delay ____ µs, in both modes.
- [ ] Repeat at 921600 and 1870000 baud if you use them.
- [ ] The UI's `loops/s` and `max core-1 stall` stay sane during Wi-Fi activity (page open, several clients).
- [ ] Watch for periodic latency spikes. The TinyUSB `usbd` task is unpinned at priority 24 and may occasionally run on core 1. The FreeRTOS tick also runs on core 1. Note what you see: ______.

## 3. Failsafe (critical)
- [ ] Unpowering or unplugging the ELRS receiver makes the FC enter **RX failsafe**. Check this in the Betaflight Receiver tab and the arming flags. The D8 line must be silent.
- [ ] Turning off the transmitter gives the FC the ELRS failsafe behaviour you configured, exactly as without HT-Bridge.
- [ ] Brief RX glitches (wiggle the connector): corrupted frames are rejected by the FC, never accepted as valid.

## 4. Telemetry
- [ ] LQ/RSSI show in the FC (Betaflight receiver/OSD).
- [ ] Battery voltage, flight mode and GPS (if fitted) show on the radio's telemetry screen.
- [ ] ELRS Lua script on the radio works (parameter frames pass through both ways).
- [ ] The UI FC→RX counters show FLIGHT_MODE frames, and the Switches tab shows the flight-mode string.

## 5. SBUS / head tracking
- [ ] O4 outputs SBUS with your goggles/radio setup. The SBUS fps pill reads about the expected rate.
- [ ] **SBUS speed auto-detection**: goggles on normal: Live → SBUS card shows *100000 (normal) · confirmed*. Switch the goggles to fast: within about 1 s it shows *200000 (fast) · confirmed* and *speed changes* goes up by 1. Frame rate normal: ______ fps, fast: ______ fps. With the O4 unplugged, the speed never changes.
- [ ] **Which SBUS channels carry pitch/yaw/roll**: run *Detect SBUS channels*, then the per-axis Detect buttons. Result: pitch CH__ yaw CH__ roll CH__. The defaults assume 14/15/16 (1-based).
- [ ] Direction of each axis. Set Reverse as needed.
- [ ] **SBUS lost → centre**: with HT live and your head turned, (a) unplug the O4 SBUS wire, (b) turn the goggles off with the O4 on. In both cases all axes hold about 0.5 s, then ramp to centre (park position). SBUS card: note whether the O4 sends *frame-lost* or *failsafe* flags with the goggles off: ______.
- [ ] **Pitch freeze**: look up/down until yaw/roll flip; note the pitch SBUS-in value where it starts: ______. Set pitch input min/max just inside that (both ends). Repeat: past the limit the yaw/roll cards show *FROZEN* and their outputs stay put (no flip in the FC's receiver view); back inside, they follow again. Turn *Pitch freeze* off: the flip comes back.
- [ ] **Edge hold (O4 flip)**: USB CLI `log on`. Turn slowly past the end of the yaw range until the O4 flips. The yaw card shows *HELD at top/bottom edge*, the output stays at the edge (no jump in the Betaflight Receiver tab), *flips* goes up by 1. Turn back: the hold ends as the value flips back, and the axis follows smoothly. Repeat for both yaw ends and both roll ends. Copy the `ht: ... step` log lines here: ______. Turn Edge hold off and repeat once: the output jumps to the other end (the O4's own behaviour).
- [ ] Target channels are injected. In the Betaflight Receiver tab, the chosen AUX channels follow your head. Other channels are unaffected.
- [ ] Guards: try to set a target on CH1–4, the arm channel, or a switch channel. The UI shows a clear error and nothing changes.

## 6. Loss, park and switches
- [ ] Unplug SBUS: the value holds for `sbus_hold`, then ramps smoothly to the park position over `ramp_ms`. Reconnect: it ramps back to live.
- [ ] Goggles off or O4 failsafe flag: same behaviour.
- [ ] Recenter switch: a rising edge recentres. *Clear recenter* in the UI undoes it. The recentre does not survive a reboot.
- [ ] Lock Center switch: all axes ramp to 1500 µs + their lock offset (not out_center, park offset or recenter; check with a recenter applied and a non-1500 output centre), and ramp back to live when released. The Switches page shows the same µs values as the FC receives.
- [ ] Switch ranges: each switch is active only while its channel is inside min–max (inclusive). Put Recenter and Lock Center on the two ends of one 3-position switch: the middle position activates neither.
- [ ] Park offset moves the park position as configured and clamps at the output limits.
- [ ] No step changes are visible in any of the above on the FC's receiver graph.

## 7. Wi-Fi policy and recovery
- [ ] Arm the FC (props off!) with no client connected. Wi-Fi switches off **immediately**: the AP disappears.
- [ ] Arm with the web UI open. The *Armed* banner appears with "Wi-Fi is disabled while armed", then the page goes offline about 1 s later. The banner stays visible.
- [ ] *Keep on while armed* enabled and saved: arm with the UI open. The banner says "Wi-Fi stays on while armed", the page stays live, Save/OTA/reboot are refused. Disarm: the page stays live (no drop during the on-delay).
- [ ] *Keep on while armed* enabled, Wi-Fi off (e.g. arm within 2 s of boot on the bench, or after an idle turn-off): Wi-Fi does **not** start while armed; it comes on after disarm.
- [ ] *Keep on while armed* with a 2.4 GHz ELRS link: compare LQ/RSSI at range with the AP on vs. off before flying with it.
- [ ] Disarm. Wi-Fi comes back after `on_delay` (2 s by default).
- [ ] Arm, then switch the transmitter off (link lost while armed). Wi-Fi stays off until the link returns *and* shows disarmed.
- [ ] Bench with the ELRS link never up: Wi-Fi comes on about 2 s after boot.
- [ ] Hold BOOT for 3 s: the AP is forced on for 5 minutes, even while armed. The UI shows the remaining time.
- [ ] Idle timeout off (default): with no client connected, the AP stays on indefinitely (check after 10 min).
- [ ] Enable *Turn off when idle* with 30 s, save, disconnect the phone: the AP disappears after about 30 s (CLI log: `wifi: no client for 30 s, turning off`). With a phone connected it never turns off.
- [ ] After an idle turn-off: arm then disarm (props off!) brings the AP back after `on_delay`; repeat and use BOOT 3 s instead; repeat and power-cycle instead.
- [ ] While armed or latched, Save, OTA, factory reset, reboot and passthrough are refused (UI and CLI).

## 8. Flash writes vs. the bridge
On the ESP32-S3, any SPI-flash write parks core 1 for its duration.

- [ ] **Save** while disarmed, with the link running: measure any gap on D8. Typical NVS write: ____ ms gap. Count the FC RX frame losses.
- [ ] **OTA** while disarmed: the gaps during the upload are expected. Confirm the FC treats them as RX loss and nothing worse.
- [ ] **Wi-Fi start** (first boot after flashing may write PHY calibration data to NVS): measure any gap.
- [ ] The supervisor does not reset the device during any of the above (`max core-1 stall` in the UI).

- [ ] **Recovery after a receive overrun**: with the link running, Save a few times (each flash write parks the bridge for long enough to overflow the receive FIFO). In the USB terminal, `status` may show `ovr` going up. After each one, `ELRS link: UP` stays, the fps stays at the packet rate, and `frames` keeps rising at that rate. (Before the fix, one overrun could leave the link "down" with bytes still flowing and the FC reporting "No RC Receiver" until a restart.)

## 9. Receiver passthrough flashing
See [PASSTHROUGH.md](PASSTHROUGH.md).
- [ ] ELRS Configurator → Betaflight Passthrough → receiver flashed OK.
- [ ] ELRS web flasher → Betaflight passthrough → receiver flashed OK.
- [ ] Python `BFinitPassthrough.py` log shows `Serial RX config detected`, then `PASSTHROUGH DONE`, then `RESET TO BOOTLOADER`.
- [ ] The UI shows the *Passthrough active* banner, and the FC sees no RC during flashing.
- [ ] *Exit passthrough* (web) reboots the bridge, which comes back to normal operation.
- [ ] Passthrough is refused while armed.

## 10. Baud negotiation
- [ ] With `crsf_use_negotiated_baud = ON` on the FC, the UI shows the negotiation warning. Turn it OFF and confirm a stable link.

## 11. Robustness
- [ ] Run the PC soak rig programme in [SOAK_TEST.md](SOAK_TEST.md). Record the overnight result: PASS ☐, lost frames ____, max gap ____ ms.
- [ ] Real system for 1 h or more (receiver → HT-Bridge → FC): Live tab *RC to FC: longest gap* ____ ms, gaps > 100 ms = 0.
- [ ] Leave it running for 1 h with Wi-Fi off. Zero RX→FC CRC errors and zero UART overruns introduced by HT-Bridge.
- [ ] Brownout: sag the 5 V supply. The device resets cleanly (brownout detector is enabled in the core's sdkconfig, level 7).

## 12. Fail-silent and watchdogs (critical)
Use the logic analyzer on **D8** (HT-Bridge → FC) and watch the Betaflight
Receiver tab / arming flags. Run the CLI over USB (log on shows the reset
reason at boot).

- [ ] **Injected fault**: selftest fault. D8 goes **idle-high immediately**. No partial frames follow, except at most one cut-off byte. The FC shows RX failsafe. The bridge restarts, and RC returns.
- [ ] Gap on D8 from the fault to the first frame after the restart: ______ ms. Confirm that D8 stays **high** (not floating, not low) for the whole gap. That proves the pad hold survives the reset.
- [ ] After the restart, the web UI shows *Last restart was caused by a fault: self-test*, and status shows Last reset: fault: self-test (injected).
- [ ] **Stall watchdog**: selftest stall. The bridge loop freezes. Within about 50 ms D8 goes high and the device restarts. Last reset: fault: bridge loop stalled.
- [ ] **Safe mode**: run selftest fault three times in a row (each within 60 s of boot). The third boot is in **safe mode**: red banner, LED double-flash, HT channels pass through unmodified (check in the Betaflight Receiver tab). Power-cycle: back to normal.
- [ ] Healthy-uptime reset: selftest fault once, wait more than 60 s, then selftest fault twice more. **No** safe mode (the count was cleared).
- [ ] selftest is refused while armed (props off!).
- [ ] **Hardware watchdog (independent of core 0)**: `selftest wdt`. The bridge keeps forwarding but stops feeding the RTC watchdog. Within about **0.5 s** the chip resets. Last reset: *fault: watchdog reset*. Gap on D8: ______ ms.
- [ ] After that reset, Wi-Fi does **not** come back by itself (UI: *Wi-Fi after crash: BOOT button only*). Hold BOOT 3 s: the AP comes on. Power-cycle: Wi-Fi is back to normal.
- [ ] **Crash restart time**: run the soak rig (SOAK_TEST.md), then `selftest panic` on the USB CLI. Rig's max RC gap = crash-to-RC time: ______ ms. Compare with Betaflight `failsafe_delay` (CLI, units of 0.1 s): the gap should be well inside it. Repeat with `selftest fault`: ______ ms.
- [ ] Boot log / UI after the first flash of this version: no errors about the removed core-dump partition, and the saved config is still there (*config source: nvs*).
- [ ] **Safe mode without flash**: change a setting (e.g. a deadband) without saving, then `selftest fault` three times. In safe mode, *config source* reads *rtc copy (safe mode)* and the unsaved setting is still in effect.
- [ ] **Task watchdog while armed**: not directly testable from the CLI. Confirm that arming and disarming (§7) causes no restarts. The soak rig's `--arm-cycle` does this for an hour.
- [ ] **Reset paths not under our control**: during a crash (panic) the pad hold is *not* applied. Note what D8 does during a panic reset (needs a debug build or a deliberate crash): ______. With the pad floating, the FC's RX pull-up decides what it sees. Check whether your FC enables one.
- [ ] Normal reboot (UI / CLI `reboot`): D8 stays high through the reboot gap as well.
- [ ] 1 h soak (as in §11): no fault restarts. Last reset is still power on.
- [ ] Head-tracking loss (unplug SBUS) does **not** trigger a fault: the axes hold, then park, and RC keeps flowing.

## 13. Passthrough watchdog
- [ ] During a receiver flash, the UI passthrough banner shows the host idle time counting up only while the host sends nothing.
- [ ] Leave passthrough idle (receiver in bootloader, flasher not flashing) for over 10 minutes. The bridge restarts into normal operation. Last reset: passthrough idle timeout.
- [ ] pt.rx_drops rises while the ELRS tool has the port closed between its steps. That is expected and must **not** restart the bridge.
- [ ] Save / factory reset are refused while passthrough is active.
