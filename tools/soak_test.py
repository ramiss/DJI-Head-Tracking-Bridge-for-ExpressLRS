#!/usr/bin/env python3
"""HT-Bridge soak / reliability test rig.

The PC stands in for the ELRS receiver and the flight controller and checks
every frame that comes out of HT-Bridge. Wiring and procedure: docs/SOAK_TEST.md

Two-port mode (FTDI with two UARTs, recommended):
    --rx-port COMa   fake receiver:  FTDI TX -> D7,  FTDI RX <- D6
    --fc-port COMb   fake FC:        FTDI TX -> D9,  FTDI RX <- D8
Single-port mode (RC path only):
    --rx-port COMa --loop            FTDI TX -> D7,  FTDI RX <- D8

What is checked:
  * RC frames carry a 22-bit sequence number in CH1/CH2 and deterministic values
    in every other channel. Every frame must arrive once, in order, with valid
    CRC and identical channels (except the head-tracking target channels, which
    HT-Bridge is allowed to change).
  * Every Nth RC frame is sent with a broken CRC. It must arrive still broken
    ("invalid stays invalid"). A broken frame arriving valid is a CRITICAL fail.
  * Link-statistics and parameter frames (also sequenced) must arrive unchanged.
  * Junk bytes (never sync bytes) are mixed in; the byte count in == out.
  * Telemetry (two-port mode): sequenced battery frames FC -> RX, unchanged.
  * Gaps: time between RC frames out of the bridge, compared with the gap the
    PC actually sent, so PC/USB scheduling hiccups are not blamed on the bridge.
  * Optional --bridge URL: polls /api/status for restarts, faults, stalls.

Exit code 0 = PASS, 1 = FAIL.

Run with PlatformIO's Python (has pyserial):
  %USERPROFILE%\\.platformio\\penv\\Scripts\\python.exe tools\\soak_test.py --help
"""
import argparse
import json
import random
import sys
import threading
import time
import urllib.request
from collections import deque

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: use PlatformIO's python (see docstring) or `pip install pyserial`")

# --------------------------------------------------------------------------- CRSF
SYNC_BYTES = (0xC8, 0xEA, 0xEC, 0xEE)
ADDR_FC = 0xC8
ADDR_RADIO = 0xEA
T_RC = 0x16
T_LINK = 0x14
T_BATT = 0x08
T_PARAM = 0x2B  # extended frame (dest, origin, ...)

_CRC = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c << 1) ^ 0xD5) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    _CRC.append(_c)


def crc8(data):
    c = 0
    for b in data:
        c = _CRC[c ^ b]
    return c


def frame(addr, ftype, payload):
    body = bytes([ftype]) + bytes(payload)
    return bytes([addr, len(body) + 1]) + body + bytes([crc8(body)])


def pack11(ch):
    v = 0
    for i, x in enumerate(ch):
        v |= (x & 0x7FF) << (11 * i)
    return v.to_bytes(22, "little")


def unpack11(b):
    v = int.from_bytes(b, "little")
    return [(v >> (11 * i)) & 0x7FF for i in range(16)]


def us_to_raw(us):
    return max(0, min(2047, round((us - 1500) * 1.6 + 992)))


SEQ_MOD = 1 << 22


class Pattern:
    """Deterministic frame contents, shared by generator and checker."""

    def __init__(self, pinned, corrupt_every, arm=None, armed_hold=False):
        self.armed_hold = armed_hold  # --armed: Wi-Fi is expected off the whole run
        self.pinned = pinned  # {channel index 0..15: raw value}
        self.corrupt_every = corrupt_every
        # arm cycling: (channel index, disarmed raw, armed raw, frames per half period) or None
        self.arm = arm

    def armed_at(self, seq):
        return self.arm is not None and (seq // self.arm[3]) % 2 == 1

    def rc_channels(self, seq):
        ch = [0] * 16
        ch[0] = seq & 0x7FF
        ch[1] = (seq >> 11) & 0x7FF
        for i in range(2, 16):
            ch[i] = 172 + ((seq * (i * 7 + 3) + i * 131) % 1640)
        for i, v in self.pinned.items():
            ch[i] = v
        if self.arm is not None:
            ch[self.arm[0]] = self.arm[2] if self.armed_at(seq) else self.arm[1]
        return ch

    def corrupt(self, seq):
        return self.corrupt_every > 0 and seq % self.corrupt_every == self.corrupt_every - 1

    @staticmethod
    def link_payload(seq):
        s = seq & 0xFFFF
        return bytes([s & 0xFF, s >> 8] + [(s * 13 + k * 29) & 0xFF for k in range(8)])

    @staticmethod
    def param_payload(seq):
        s = seq & 0xFFFF
        return bytes([ADDR_RADIO, ADDR_FC, s & 0xFF, s >> 8] + [(s * 7 + k * 11) & 0xFF for k in range(20)])

    @staticmethod
    def batt_payload(seq):
        s = seq & 0xFFFF
        return bytes([s >> 8, s & 0xFF, 0, 42, 0, 0, 100, 90])


class Parser:
    """Stream framer matching HT-Bridge's own (sync, len 2..62, len bytes)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        b = self.buf
        i = 0
        while True:
            while i < len(b) and b[i] not in SYNC_BYTES:
                i += 1
            if i + 2 > len(b):
                break
            ln = b[i + 1]
            if ln < 2 or ln > 62:
                i += 1
                continue
            if i + 2 + ln > len(b):
                break
            f = bytes(b[i : i + 2 + ln])
            out.append((f, crc8(f[2:-1]) == f[-1]))
            i += 2 + ln
        del b[:i]
        return out


# --------------------------------------------------------------------------- stats
class Stats:
    def __init__(self):
        self.lock = threading.Lock()
        self.events = deque(maxlen=2000)
        self.c = {
            "rc_sent": 0, "rc_recv": 0, "rc_missing": 0, "rc_dup_or_reorder": 0,
            "rc_channel_mismatch": 0, "rc_bad_crc_unexpected": 0, "corrupt_sent": 0,
            "corrupt_stayed_invalid": 0, "CRITICAL_invalid_made_valid": 0,
            "link_sent": 0, "link_recv": 0, "link_missing": 0, "link_mismatch": 0,
            "param_sent": 0, "param_recv": 0, "param_missing": 0, "param_mismatch": 0,
            "unknown_frames": 0, "junk_bytes_sent": 0,
            "rc_bytes_sent": 0, "rc_bytes_recv": 0,
            "tlm_sent": 0, "tlm_recv": 0, "tlm_missing": 0, "tlm_mismatch": 0,
            "tlm_bytes_sent": 0, "tlm_bytes_recv": 0,
            "silence_events_over_100ms": 0, "bridge_gaps_over_20ms": 0,
            "bridge_reboots": 0, "bridge_faults": 0, "bridge_poll_errors": 0,
            "bridge_unreachable_while_disarmed": 0,
        }
        self.max_out_gap_ms = 0.0
        self.max_bridge_extra_ms = 0.0
        self.lat = deque(maxlen=20000)
        self.bridge = {}
        self.heap_first = self.heap_last = self.heap_lowest = None  # bridge free heap (bytes)

    def inc(self, k, n=1):
        with self.lock:
            self.c[k] += n

    def event(self, msg):
        line = "%s  %s" % (time.strftime("%H:%M:%S"), msg)
        with self.lock:
            self.events.append(line)
        print("  ! " + line, flush=True)


# --------------------------------------------------------------------------- generator
def generator(ser_rx, pat, st, args, send_times, stop):
    rnd = random.Random(1)
    seq = 0
    link_seq = 0
    param_seq = 0
    period = 1.0 / args.rate
    t_next = time.perf_counter()
    while not stop.is_set():
        now = time.perf_counter()
        if now < t_next:
            time.sleep(min(0.001, t_next - now))
            continue
        out = bytearray()
        n = 0
        while t_next <= now and n < 50:  # catch up, but bounded
            ch = pat.rc_channels(seq)
            f = bytearray(frame(ADDR_FC, T_RC, pack11(ch)))
            if pat.corrupt(seq):
                f[-1] ^= 0x5A
                st.inc("corrupt_sent")
            out += f
            send_times[seq % SEQ_MOD] = now
            seq = (seq + 1) % SEQ_MOD
            st.inc("rc_sent")
            if seq % 10 == 0:
                out += frame(ADDR_FC, T_LINK, Pattern.link_payload(link_seq))
                link_seq += 1
                st.inc("link_sent")
            if args.param_every and seq % args.param_every == 0:
                out += frame(ADDR_FC, T_PARAM, Pattern.param_payload(param_seq))
                param_seq += 1
                st.inc("param_sent")
            if args.junk_every and seq % args.junk_every == 0:
                junk = bytes(b for b in (rnd.randrange(256) for _ in range(rnd.randrange(1, 12)))
                             if b not in SYNC_BYTES)
                out += junk
                st.inc("junk_bytes_sent", len(junk))
            t_next += period
            n += 1
        if t_next < now - 0.5:  # PC fell far behind (sleep/suspend): resync, don't burst
            t_next = now
        ser_rx.write(out)
        st.inc("rc_bytes_sent", len(out))


def tlm_generator(ser_fc, st, args, stop):
    seq = 0
    period = 1.0 / args.tlm_rate
    while not stop.is_set():
        f = frame(ADDR_RADIO, T_BATT, Pattern.batt_payload(seq))
        ser_fc.write(f)
        st.inc("tlm_sent")
        st.inc("tlm_bytes_sent", len(f))
        seq += 1
        time.sleep(period)


# --------------------------------------------------------------------------- checkers
def rc_checker(ser_out, pat, st, args, send_times, stop, allowed):
    p = Parser()
    last_seq = None
    last_t = None
    last_link = None
    last_param = None
    while not stop.is_set():
        data = ser_out.read(4096)
        t = time.perf_counter()
        if not data:
            continue
        st.inc("rc_bytes_recv", len(data))
        for f, ok in p.feed(data):
            ftype = f[2]
            if ftype == T_RC and f[1] == 24:
                ch = unpack11(f[3:25])
                seq = ch[0] | (ch[1] << 11)
                corrupt = pat.corrupt(seq)
                if corrupt:
                    if ok:
                        st.inc("CRITICAL_invalid_made_valid")
                        st.event("CRITICAL: frame %d was sent with a bad CRC and arrived VALID" % seq)
                    else:
                        st.inc("corrupt_stayed_invalid")
                elif not ok:
                    st.inc("rc_bad_crc_unexpected")
                    st.event("RC frame %d arrived with a bad CRC (sent valid)" % seq)
                exp = pat.rc_channels(seq)
                bad = [i + 1 for i in range(16) if ch[i] != exp[i] and (i + 1) not in allowed]
                if bad:
                    st.inc("rc_channel_mismatch")
                    st.event("RC frame %d: channels changed that must not be: CH%s" % (seq, bad))
                st.inc("rc_recv")
                if last_seq is not None:
                    d = (seq - last_seq) % SEQ_MOD
                    if d == 0 or d > SEQ_MOD // 2:
                        st.inc("rc_dup_or_reorder")
                        st.event("RC frame %d after %d: duplicate or out of order" % (seq, last_seq))
                    elif d > 1:
                        st.inc("rc_missing", d - 1)
                        st.event("RC frames lost: %d (between %d and %d)" % (d - 1, last_seq, seq))
                    out_gap = (t - last_t) * 1000.0
                    ts, tl = send_times.get(seq), send_times.get(last_seq)
                    in_gap = (ts - tl) * 1000.0 if ts is not None and tl is not None else out_gap
                    extra = out_gap - in_gap
                    with st.lock:
                        st.max_out_gap_ms = max(st.max_out_gap_ms, out_gap)
                        st.max_bridge_extra_ms = max(st.max_bridge_extra_ms, extra)
                    if out_gap > 100:
                        st.inc("silence_events_over_100ms")
                        st.event("RC silence %.0f ms out of the bridge (PC sent with a %.0f ms gap)" % (out_gap, in_gap))
                    if extra > 20:
                        st.inc("bridge_gaps_over_20ms")
                if ts := send_times.get(seq):
                    st.lat.append((t - ts) * 1000.0)
                last_seq, last_t = seq, t
            elif ftype == T_LINK and ok:
                s = f[3] | (f[4] << 8)
                st.inc("link_recv")
                if f[3:-1] != Pattern.link_payload(s):
                    st.inc("link_mismatch")
                    st.event("link-stats frame %d changed" % s)
                if last_link is not None and (s - last_link) & 0xFFFF != 1:
                    st.inc("link_missing", ((s - last_link - 1) & 0xFFFF))
                last_link = s
            elif ftype == T_PARAM and ok:
                s = f[5] | (f[6] << 8)
                st.inc("param_recv")
                if f[3:-1] != Pattern.param_payload(s):
                    st.inc("param_mismatch")
                    st.event("parameter frame %d changed" % s)
                if last_param is not None and (s - last_param) & 0xFFFF != 1:
                    st.inc("param_missing", ((s - last_param - 1) & 0xFFFF))
                last_param = s
            else:
                st.inc("unknown_frames")
                if not ok and ftype in (T_LINK, T_PARAM):
                    st.event("type 0x%02X frame arrived with a bad CRC" % ftype)


def tlm_checker(ser_rx, st, stop):
    p = Parser()
    last = None
    while not stop.is_set():
        data = ser_rx.read(4096)
        if not data:
            continue
        st.inc("tlm_bytes_recv", len(data))
        for f, ok in p.feed(data):
            if f[2] != T_BATT:
                continue
            s = (f[3] << 8) | f[4]
            st.inc("tlm_recv")
            if not ok or f[3:-1] != Pattern.batt_payload(s):
                st.inc("tlm_mismatch")
                st.event("telemetry frame %d changed or bad CRC" % s)
            if last is not None and (s - last) & 0xFFFF != 1:
                st.inc("tlm_missing", (s - last - 1) & 0xFFFF)
                st.event("telemetry frames lost: %d" % ((s - last - 1) & 0xFFFF))
            last = s


# --------------------------------------------------------------------------- bridge poll
def http_json(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", "replace"))


def bridge_poller(base, st, stop, pat, t0, rate):
    last_up = None
    last_fault = ""
    fail_since = None   # first failed poll in the current run of failures
    warned = False
    locked_seen = False
    while not stop.is_set():
        try:
            s = http_json(base + "/api/status")
            if fail_since is not None and warned:
                st.event("bridge reachable again after %.0f s" % (time.perf_counter() - fail_since))
            fail_since, warned = None, False
            up = s.get("t", 0)
            sysd = s.get("sys", {})
            if last_up is not None and up + 2000 < last_up:
                st.inc("bridge_reboots")
                st.event("BRIDGE RESTARTED (last reset: %s)" % sysd.get("last_reset"))
            if sysd.get("wifi_locked") and not locked_seen:
                locked_seen = True
                st.event("bridge Wi-Fi is locked after a crash/watchdog reset (last reset: %s)" % sysd.get("last_reset"))
            last_up = up
            f = sysd.get("fault") or ""
            if f and f != last_fault:
                st.inc("bridge_faults")
                st.event("bridge reports fault: %s" % f)
            last_fault = f
            heap = sysd.get("heap")
            with st.lock:
                if heap is not None:
                    if st.heap_first is None:
                        st.heap_first = heap
                    st.heap_last = heap
                    st.heap_lowest = heap if st.heap_lowest is None else min(st.heap_lowest, heap)
                st.bridge = {
                    "heap": heap, "heap_min_since_boot": sysd.get("heap_min"), "heap_largest_block": sysd.get("heap_blk"),
                    "chip_temp_c": sysd.get("temp_c"),
                    "uptime_s": up // 1000, "last_reset": sysd.get("last_reset"),
                    "max_stall_ms": sysd.get("max_stall_ms"), "safe_mode": sysd.get("safe_mode"),
                    "gap_max_ms": s.get("link", {}).get("gap_max_ms"),
                    "gaps100": s.get("link", {}).get("gaps100"),
                    "rx2fc_crc": s.get("dirs", {}).get("rx2fc", {}).get("crc"),
                    "rx2fc_ovr": s.get("dirs", {}).get("rx2fc", {}).get("ovr"),
                    "rx2fc_drops": s.get("dirs", {}).get("rx2fc", {}).get("drops"),
                    "fault_restarts": sysd.get("fault_restarts"), "wifi_locked": sysd.get("wifi_locked"),
                    "cfg_load": sysd.get("cfg_load"),
                    "sbus_baud": s.get("sbus", {}).get("baud"), "sbus_locked": s.get("sbus", {}).get("locked"),
                    "sbus_baud_switches": s.get("sbus", {}).get("baud_switches"),
                }
        except Exception as e:  # noqa: BLE001 - Wi-Fi off (armed) or out of range
            st.inc("bridge_poll_errors")
            now = time.perf_counter()
            if fail_since is None:
                fail_since = now
            # Wi-Fi is expected off while armed. Disarmed for a long time and still
            # unreachable: the bridge may have restarted after a crash (Wi-Fi then
            # stays off until BOOT / power-cycle), or the idle timeout turned it off.
            armed_now = pat.armed_at(int((now - t0) * rate)) if pat.arm else False
            if armed_now:
                fail_since = now  # only disarmed time counts
            if not warned and not armed_now and now - fail_since > 30 and not pat.armed_hold:
                warned = True
                st.inc("bridge_unreachable_while_disarmed")
                st.event("bridge unreachable for 30 s while disarmed (%s): crash restart with Wi-Fi "
                         "locked? idle timeout? out of range?" % type(e).__name__)
        stop.wait(5.0)


# --------------------------------------------------------------------------- main
def pct(v, p):
    if not v:
        return 0.0
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))]


def summary(st, elapsed, args, final):
    with st.lock:
        c = dict(st.c)
        lat = list(st.lat)
        b = dict(st.bridge)
        mg, mx = st.max_out_gap_ms, st.max_bridge_extra_ms
    h = int(elapsed // 3600)
    m = int(elapsed % 3600 // 60)
    s = int(elapsed % 60)
    line = ("[%d:%02d:%02d] RC sent %d recv %d lost %d | bad-CRC %d mismatch %d | corrupt kept %d/%d | "
            "max gap %.0f ms (bridge +%.0f) silences %d" % (
                h, m, s, c["rc_sent"], c["rc_recv"], c["rc_missing"], c["rc_bad_crc_unexpected"],
                c["rc_channel_mismatch"], c["corrupt_stayed_invalid"], c["corrupt_sent"], mg, mx,
                c["silence_events_over_100ms"]))
    if not args.loop:
        line += " | TLM %d/%d lost %d" % (c["tlm_recv"], c["tlm_sent"], c["tlm_missing"])
    if args.bridge:
        line += " | bridge up %ss reboots %d" % (b.get("uptime_s", "?"), c["bridge_reboots"])
    print(line, flush=True)
    if not final:
        return None
    print("\n=========== SUMMARY ===========")
    for k, v in c.items():
        print("  %-32s %d" % (k, v))
    print("  %-32s %.1f ms" % ("max RC gap out of bridge", mg))
    print("  %-32s %.1f ms" % ("max gap added by bridge (est.)", mx))
    if lat:
        print("  %-32s avg %.1f  p99 %.1f  max %.1f ms" % ("PC->bridge->PC latency", sum(lat) / len(lat),
                                                          pct(lat, 0.99), max(lat)))
        print("    (includes USB/FTDI latency; measure the bridge's own latency with a logic analyzer)")
    if b:
        print("  bridge status: %s" % json.dumps(b))
    with st.lock:
        hf, hl, hlo = st.heap_first, st.heap_last, st.heap_lowest
    if hf is not None:
        print("  %-32s first %d  last %d  lowest %d bytes (change %+d)" % ("bridge free heap", hf, hl, hlo, hl - hf))
        print("    (a steady fall over hours would mean a leak; a few kB of movement is normal)")
    fails = []
    if c["CRITICAL_invalid_made_valid"]:
        fails.append("CRITICAL: corrupted frame arrived valid")
    for k in ("rc_missing", "rc_dup_or_reorder", "rc_channel_mismatch", "rc_bad_crc_unexpected",
              "link_missing", "link_mismatch", "param_missing", "param_mismatch",
              "silence_events_over_100ms", "bridge_reboots", "bridge_faults"):
        if c[k]:
            fails.append("%s = %d" % (k, c[k]))
    if c["corrupt_sent"] and c["corrupt_stayed_invalid"] < c["corrupt_sent"] - 2:
        fails.append("corrupted frames not all seen invalid (%d/%d)" % (c["corrupt_stayed_invalid"], c["corrupt_sent"]))
    if c["rc_recv"] == 0:
        fails.append("no RC frames received at all (wiring? baud?)")
    if not args.loop:
        if c["tlm_missing"] or c["tlm_mismatch"]:
            fails.append("telemetry lost/changed (%d/%d)" % (c["tlm_missing"], c["tlm_mismatch"]))
        if c["tlm_recv"] == 0:
            fails.append("no telemetry received (wiring D9/D6?)")
    if abs(c["rc_bytes_sent"] - c["rc_bytes_recv"]) > 64:
        fails.append("RX->FC byte count differs: sent %d, received %d" % (c["rc_bytes_sent"], c["rc_bytes_recv"]))
    print("\nRESULT: %s" % ("PASS" if not fails else "FAIL"))
    for f in fails:
        print("  - " + f)
    return not fails


def main():
    ap = argparse.ArgumentParser(description="HT-Bridge soak test rig (see docs/SOAK_TEST.md)")
    ap.add_argument("--rx-port", required=True, help="FTDI port acting as the receiver (TX->D7, RX<-D6 or D8 with --loop)")
    ap.add_argument("--fc-port", help="FTDI port acting as the FC (TX->D9, RX<-D8)")
    ap.add_argument("--loop", action="store_true", help="single port: TX->D7, RX<-D8 (RC path only)")
    ap.add_argument("--baud", type=int, default=420000, help="CRSF baud, must match HT-Bridge (default 420000)")
    ap.add_argument("--rate", type=float, default=500, help="RC frames per second (default 500)")
    ap.add_argument("--tlm-rate", type=float, default=50, help="telemetry frames per second (default 50)")
    ap.add_argument("--duration", type=float, default=0, help="minutes to run (0 = until Ctrl+C)")
    ap.add_argument("--corrupt-every", type=int, default=1000, help="send every Nth RC frame with a bad CRC (0 = off)")
    ap.add_argument("--junk-every", type=int, default=97, help="insert junk bytes every Nth RC frame (0 = off)")
    ap.add_argument("--param-every", type=int, default=50, help="send a parameter frame every Nth RC frame (0 = off)")
    ap.add_argument("--ht-channels", default="", help="CRSF channels HT-Bridge may change, e.g. 6,7,8")
    ap.add_argument("--arm-ch", type=int, default=5, help="arm channel, held disarmed (default 5)")
    ap.add_argument("--armed", action="store_true", help="hold the arm channel ARMED instead (Wi-Fi turns off)")
    ap.add_argument("--arm-cycle", type=float, default=0,
                    help="toggle the arm channel every N seconds (Wi-Fi goes off/on each cycle; "
                         "set N above the Wi-Fi on-delay so it really comes back on), 0 = off")
    ap.add_argument("--bridge", nargs="?", const="http://192.168.4.1", default=None,
                    help="poll HT-Bridge status over its Wi-Fi (default URL http://192.168.4.1); "
                         "also reads HT target and switch channels from its config")
    ap.add_argument("--log", default="soak_log.txt", help="event log file")
    args = ap.parse_args()
    if not args.loop and not args.fc_port:
        ap.error("give --fc-port (two-port mode) or --loop (single port)")
    if args.arm_cycle and args.armed:
        ap.error("--arm-cycle and --armed are exclusive")

    allowed = {int(x) for x in args.ht_channels.split(",") if x.strip()}
    pinned_ch = {args.arm_ch: 1800 if args.armed else 1000}
    arm_us = (1000, 1800)  # (disarmed, armed)
    if args.bridge:
        try:
            cfg = http_json(args.bridge + "/api/config")["config"]
            if cfg["ht"]["enabled"]:
                for ax in cfg["ht"]["axes"].values():
                    if ax["target_crsf_ch"]:
                        allowed.add(ax["target_crsf_ch"])
            def sw_values(sw):
                # Betaflight-style range [min, max]: active = its middle, inactive = just outside.
                lo, hi = sw["min"], sw["max"]
                active = (lo + hi) // 2
                inactive = lo - 100 if lo - 100 >= 900 else hi + 100
                return active, inactive
            # Arm last: when switches share a channel, the arm values win.
            for name, sw in sorted(cfg["switches"].items(), key=lambda kv: kv[0] == "arm"):
                if isinstance(sw, dict) and sw.get("ch"):
                    active, inactive = sw_values(sw)
                    if name == "arm":
                        args.arm_ch = sw["ch"]
                        pinned_ch.pop(args.arm_ch, None)
                        pinned_ch[sw["ch"]] = active if args.armed else inactive
                        arm_us = (inactive, active)
                    else:
                        pinned_ch[sw["ch"]] = inactive
            print("bridge config: HT may change CH%s; pinned switch channels %s" % (sorted(allowed), pinned_ch))
            if cfg.get("wifi", {}).get("idle_off"):
                print("note: bridge Wi-Fi idle timeout is ON (%s s). Polling keeps it on; if the PC loses Wi-Fi "
                      "for that long the AP turns off until arm+disarm, BOOT or power-cycle." % cfg["wifi"].get("idle_off_s"))
        except Exception as e:  # noqa: BLE001
            print("could not read bridge config (%s); using command-line settings" % e)
    if allowed & {1, 2}:
        sys.exit("CH1/CH2 carry the sequence number; HT targets must not be CH1/CH2 for this test")
    pinned = {ch - 1: us_to_raw(us) for ch, us in pinned_ch.items() if 1 <= ch <= 16}
    arm = None
    if args.arm_cycle:
        if not 1 <= args.arm_ch <= 16 or args.arm_ch in (1, 2):
            sys.exit("--arm-cycle needs an arm channel in CH3..CH16")
        pinned.pop(args.arm_ch - 1, None)
        arm = (args.arm_ch - 1, us_to_raw(arm_us[0]), us_to_raw(arm_us[1]), max(1, int(args.arm_cycle * args.rate)))
        print("arm cycling on CH%d: %.0f s disarmed / %.0f s armed" % (args.arm_ch, args.arm_cycle, args.arm_cycle))
    pat = Pattern(pinned, args.corrupt_every, arm, args.armed)

    def open_port(name):
        s = serial.Serial(name, args.baud, timeout=0.05, write_timeout=2)
        try:
            s.set_buffer_size(rx_size=1 << 16, tx_size=1 << 16)
        except Exception:  # noqa: BLE001 - not on every OS
            pass
        s.reset_input_buffer()
        return s

    ser_rx = open_port(args.rx_port)
    ser_fc = None if args.loop else open_port(args.fc_port)
    rc_out = ser_rx if args.loop else ser_fc

    st = Stats()
    stop = threading.Event()       # generators
    stop_chk = threading.Event()   # checkers stop after in-flight bytes drained
    send_times = {}
    threads = [
        threading.Thread(target=generator, args=(ser_rx, pat, st, args, send_times, stop), daemon=True),
        threading.Thread(target=rc_checker, args=(rc_out, pat, st, args, send_times, stop_chk, allowed), daemon=True),
    ]
    if not args.loop:
        threads.append(threading.Thread(target=tlm_generator, args=(ser_fc, st, args, stop), daemon=True))
        threads.append(threading.Thread(target=tlm_checker, args=(ser_rx, st, stop_chk), daemon=True))
    if args.bridge:
        threads.append(threading.Thread(target=bridge_poller,
                                        args=(args.bridge, st, stop_chk, pat, time.perf_counter(), args.rate),
                                        daemon=True))

    print("HT-Bridge soak test: %s mode, %d baud, RC %.0f Hz, HT may change CH%s. Ctrl+C to stop."
          % ("single-port" if args.loop else "two-port", args.baud, args.rate, sorted(allowed) or "none"))
    t0 = time.perf_counter()
    for t in threads:
        t.start()
    try:
        while True:
            time.sleep(10)
            # bound memory of the send-time map
            if len(send_times) > 200000:
                cutoff = sorted(send_times.values())[len(send_times) // 2]
                for k in [k for k, v in send_times.items() if v < cutoff]:
                    send_times.pop(k, None)
            elapsed = time.perf_counter() - t0
            summary(st, elapsed, args, False)
            if args.duration and elapsed >= args.duration * 60:
                break
    except KeyboardInterrupt:
        pass
    stop.set()
    time.sleep(1.5)  # let in-flight bytes arrive before the checkers stop
    stop_chk.set()
    time.sleep(0.2)
    ok = summary(st, time.perf_counter() - t0, args, True)
    with open(args.log, "a", encoding="utf-8") as f:
        f.write("\n==== run %s ====\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
        f.write("\n".join(st.events) + "\n")
        f.write(json.dumps(st.c) + "\n")
        f.write("RESULT: %s\n" % ("PASS" if ok else "FAIL"))
    print("events written to %s" % args.log)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
