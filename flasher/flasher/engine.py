"""Flash engine (GUI-agnostic).

Lists GitHub releases, reads each release's flash-manifest.json, downloads the
images, gets each device into its ROM bootloader and drives esptool in-process
(so it works inside a PyInstaller one-file bundle).

Nothing here imports PySide6: the GUI runs these functions in a worker thread
and passes callbacks for logging and progress.
"""

from __future__ import annotations

import io
import json
import re
import tempfile
import time
import zlib
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from . import config

GITHUB_API = "https://api.github.com"
_UA = "HT-Bridge-Flasher"
MANIFEST_ASSET = "flash-manifest.json"


class FlashError(Exception):
    """Any user-facing failure (network, missing asset, esptool error)."""


# ---- GitHub release discovery ------------------------------------------------

def _api_get(url: str):
    req = Request(url, headers={"Accept": "application/vnd.github+json", "User-Agent": _UA})
    try:
        with urlopen(req, timeout=30) as resp:
            return json.loads(resp.read())
    except HTTPError as e:
        if e.code == 404:
            raise FlashError(f"Not found on GitHub: {url}")
        if e.code == 403:
            raise FlashError("GitHub API rate limit reached. Try again in a few minutes.")
        raise FlashError(f"GitHub returned HTTP {e.code}.")
    except URLError as e:
        raise FlashError(f"Could not reach GitHub: {e.reason}. Check your internet connection.")


def list_releases(include_prereleases: bool = True, limit: int = 30) -> list[dict]:
    """Published releases that carry a flash manifest, newest first."""
    url = f"{GITHUB_API}/repos/{config.GITHUB_OWNER}/{config.GITHUB_REPO}/releases?per_page={limit}"
    out = []
    for r in _api_get(url):
        if r.get("draft"):
            continue
        if r.get("prerelease") and not include_prereleases:
            continue
        if MANIFEST_ASSET not in assets_by_name(r):
            continue  # not flashable with this tool
        out.append(r)
    return out


def assets_by_name(release: dict) -> dict[str, str]:
    """Map asset filename -> browser_download_url for a release."""
    return {a["name"]: a["browser_download_url"] for a in release.get("assets", [])}


def get_manifest(release: dict) -> dict:
    url = assets_by_name(release).get(MANIFEST_ASSET)
    if not url:
        raise FlashError(f"This release has no {MANIFEST_ASSET}; it cannot be flashed with this tool.")
    req = Request(url, headers={"User-Agent": _UA})
    try:
        with urlopen(req, timeout=30) as resp:
            manifest = json.loads(resp.read())
    except (HTTPError, URLError, json.JSONDecodeError) as e:
        raise FlashError(f"Could not read {MANIFEST_ASSET}: {e}")
    schema = manifest.get("schema", 0)
    if schema > config.SUPPORTED_SCHEMA:
        raise FlashError(
            f"This release needs a newer flasher (manifest schema {schema}, "
            f"this build supports {config.SUPPORTED_SCHEMA}). Please update the tool."
        )
    if manifest.get("chip") != config.CHIP:
        raise FlashError(f"Release is for chip {manifest.get('chip')!r}, not {config.CHIP}.")
    return manifest


# ---- Download -------------------------------------------------------------------

def download(url: str, dest: Path, progress_cb=None, log_cb=None) -> Path:
    dest.parent.mkdir(parents=True, exist_ok=True)
    if log_cb:
        log_cb(f"Downloading {dest.name} ...")
    req = Request(url, headers={"User-Agent": _UA})
    tmp = dest.with_suffix(dest.suffix + ".part")
    read = 0
    try:
        with urlopen(req, timeout=120) as resp:
            total = int(resp.headers.get("Content-Length", 0))
            with open(tmp, "wb") as f:
                while True:
                    chunk = resp.read(64 * 1024)
                    if not chunk:
                        break
                    f.write(chunk)
                    read += len(chunk)
                    if total and progress_cb:
                        progress_cb(read / total)
        tmp.replace(dest)  # only a complete download lands in the cache
    except (HTTPError, URLError, OSError) as e:
        raise FlashError(f"Download failed for {dest.name}: {e}")
    if log_cb:
        log_cb(f"  saved {read:,} bytes")
    return dest


# ---- Generated images ---------------------------------------------------------------

def otadata_image() -> bytes:
    """The otadata partition (8 KB) selecting app0: byte-for-byte the
    Arduino-ESP32 boot_app0.bin. First entry: ota_seq=1, 24 bytes 0xFF, then
    ESP-IDF's esp_rom_crc32_le(UINT32_MAX, &ota_seq, 4), which equals
    zlib.crc32(ota_seq, 0xFFFFFFFF)."""
    seq = (1).to_bytes(4, "little")
    crc = zlib.crc32(seq, 0xFFFFFFFF)
    entry = seq + b"\xff" * 24 + crc.to_bytes(4, "little")
    sector0 = entry + b"\xff" * (0x1000 - len(entry))
    # Second sector: ota_seq=0 and no valid CRC (as boot_app0.bin has it).
    sector1 = b"\x00" * 4 + b"\xff" * (0x1000 - 4)
    return sector0 + sector1


def write_temp(name: str, data: bytes) -> Path:
    p = Path(tempfile.gettempdir()) / "ht-bridge-flasher" / name
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(data)
    return p


# ---- Serial ports -----------------------------------------------------------------------

def list_ports() -> list[tuple[str, str, bool]]:
    """[(device, description, is_likely_esp32), ...], likely ones first."""
    try:
        import serial.tools.list_ports
    except ImportError:
        return []
    out = []
    for p in serial.tools.list_ports.comports():
        likely = p.vid in config.ESP32_VIDS
        desc = p.description or ""
        if p.vid is not None:
            desc += f"  [{p.vid:04X}:{p.pid:04X}]"
        out.append((p.device, desc, likely))
    out.sort(key=lambda t: (not t[2], t[0]))
    return out


def _port_names() -> set[str]:
    try:
        import serial.tools.list_ports
    except ImportError:
        return set()
    return {p.device for p in serial.tools.list_ports.comports()}


def enter_bootloader(port: str, log_cb, wait_s: float = 10.0) -> str:
    """Get the device on `port` into its ROM bootloader; return the port to flash.

    The running HT-Bridge firmware's USB port (TinyUSB) restarts into the ROM
    bootloader on a 1200-baud "touch". The bootloader is a different USB device,
    so it usually appears as a NEW port. If no new port appears, `port` is taken
    to be the bootloader (or a USB-UART) already, and esptool resets it itself.
    """
    import serial

    before = _port_names()
    log_cb(f"  {port}: asking the firmware to restart into its bootloader (1200-baud touch)...")
    try:
        s = serial.Serial(port, 1200)
        s.dtr = False
        s.close()
    except (serial.SerialException, OSError) as e:
        log_cb(f"  touch failed ({e}); trying the port as it is.")
        return port

    deadline = time.monotonic() + wait_s
    seen_gone = False
    while time.monotonic() < deadline:
        time.sleep(0.25)
        now = _port_names()
        new = sorted(now - before)
        if new:
            time.sleep(0.5)  # let the new port settle before opening it
            log_cb(f"  bootloader port: {new[0]}")
            return new[0]
        if port not in now:
            seen_gone = True
        elif seen_gone:
            # Same port name came back: the bootloader reused it.
            time.sleep(0.5)
            log_cb(f"  bootloader port: {port}")
            return port
    if port in _port_names():
        log_cb(f"  no new port appeared; flashing {port} directly.")
        return port
    raise FlashError(
        f"{port} disappeared but no bootloader port appeared. The firmware refuses to restart "
        "while armed: disarm and try again, or hold BOOT while plugging the board in."
    )


# ---- esptool (in-process) -----------------------------------------------------------------

class _Tee(io.TextIOBase):
    """Forwards esptool output to a line callback (handles '\\r' progress redraws)."""

    def __init__(self, log_cb):
        self._log_cb = log_cb
        self._buf = ""

    def write(self, s):
        if not s:
            return 0
        self._buf += s
        while True:
            idx = min((i for i in (self._buf.find("\n"), self._buf.find("\r")) if i >= 0), default=-1)
            if idx < 0:
                break
            line, self._buf = self._buf[:idx], self._buf[idx + 1:]
            if line.strip():
                self._log_cb(line)
        return len(s)

    def flush(self):
        if self._buf.strip():
            self._log_cb(self._buf)
            self._buf = ""


def _esptool(argv: list[str], log_cb) -> None:
    try:
        import esptool
    except ImportError:
        raise FlashError("esptool is not bundled with this build (developer error).")
    sink = _Tee(log_cb)
    try:
        with redirect_stdout(sink), redirect_stderr(sink):
            esptool.main(argv)
    except SystemExit as e:
        sink.flush()
        if e.code not in (0, None):
            raise FlashError(f"esptool exited with code {e.code}.")
    except Exception as e:  # serial errors, sync failures, etc.
        sink.flush()
        raise FlashError(f"esptool failed: {e}")
    finally:
        sink.flush()


def detect_flash_mb(port: str, log_cb=None) -> int | None:
    """Flash size of the chip on `port` in MB, or None if it could not be read.
    Leaves the chip in its bootloader."""
    lines: list[str] = []
    try:
        _esptool(["--chip", config.CHIP, "--port", port, "--baud", str(config.BAUD),
                  "--before", "default_reset", "--after", "no_reset", "flash_id"], lines.append)
    except FlashError:
        if log_cb:
            for ln in lines[-5:]:
                log_cb("    " + ln)
        return None
    for ln in lines:
        m = re.search(r"Detected flash size:\s*(\d+)\s*MB", ln)
        if m:
            return int(m.group(1))
    return None


def flash(port: str, pairs: list[tuple[str, Path]], log_cb) -> None:
    """Write (offset, file) pairs to `port`, then reset into the new firmware."""
    argv = [
        "--chip", config.CHIP, "--port", port, "--baud", str(config.BAUD),
        "--before", "default_reset", "--after", "hard_reset",
        "write_flash", "-z",
        # The images carry the right flash settings (the bootloader header is
        # built for the board); do not override them.
        "--flash_mode", "keep", "--flash_freq", "keep", "--flash_size", "keep",
    ]
    for offset, path in pairs:
        argv += [offset, str(path)]
    log_cb(f"$ esptool {' '.join(argv)}")
    _esptool(argv, log_cb)
