"""Collect built firmware images into a release folder for the HT-Bridge flasher.

Usage (after `pio run` for the boards to release):
    python tools/make_release.py [--out release] [--envs xiao_s3 qtpy_s3 ...]

For each PlatformIO env that has been built, checks its partition table against
the fixed offsets the flasher uses and that firmware.bin fits the app slot, then
copies
    .pio/build/<env>/{bootloader,partitions,firmware}.bin
to <out>/HT-Bridge-<env>-<file>.bin and writes <out>/flash-manifest.json.
Upload every file in <out> as assets of a GitHub release; the flasher lists
only releases that carry flash-manifest.json.

otadata is not shipped: the flasher generates it (boot_app0 layout).
Offsets below must match partitions_htb.csv / partitions_htb_4mb.csv and
flasher/flasher/config.py.
"""

import argparse
import json
import shutil
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ENVS = ["xiao_s3", "supermini_s3", "qtpy_s3", "qtpy_s3_n4r2"]
FILES = {"bootloader": "0x0", "partitions": "0x8000", "firmware": "0x10000"}
# Fixed layout the flasher relies on (flasher/flasher/config.py): checked
# against each build's partitions.bin so a moved partition fails the release.
EXPECT = {"nvs": (1, 0x02, 0x9000), "otadata": (1, 0x00, 0xE000), "app0": (0, 0x10, 0x10000)}
FLASH_MODES = {
    "update": ["otadata", "firmware"],
    "recovery": ["bootloader", "partitions", "otadata", "firmware"],
}


def read_partitions(path: Path) -> list[tuple[str, int, int, int, int]]:
    """(label, type, subtype, offset, size) for each entry of an ESP partition table."""
    data = path.read_bytes()
    out = []
    for i in range(0, len(data) - 31, 32):
        magic, ptype, sub, off, size, label = struct.unpack_from("<HBBII16s", data, i)
        if magic != 0x50AA:
            break  # 0xEBEB (MD5 entry) or 0xFFFF ends the table
        out.append((label.rstrip(b"\0").decode(errors="replace"), ptype, sub, off, size))
    return out


def check_build(env: str, build: Path) -> list[str]:
    """Problems that would make this build unsafe to publish."""
    parts = read_partitions(build / "partitions.bin")
    by_label = {p[0]: p for p in parts}
    errors = []
    for label, (ptype, sub, off) in EXPECT.items():
        p = by_label.get(label)
        if not p or (p[1], p[2], p[3]) != (ptype, sub, off):
            errors.append(f"partition '{label}' is not type {ptype}/{sub:#04x} at {off:#x}: {p}")
    app0 = by_label.get("app0")
    fw = (build / "firmware.bin").stat().st_size
    if app0 and fw > app0[4]:
        errors.append(f"firmware.bin is {fw} bytes, larger than the {app0[4]} byte app slot")
    elif app0:
        print(f"  {env}: firmware {fw} / {app0[4]} bytes ({100 * fw // app0[4]}% of app slot)")
    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default="release", help="output folder (default: release)")
    ap.add_argument("--envs", nargs="+", default=ENVS, help="envs to include")
    ap.add_argument("--version", default="", help="version recorded in the manifest")
    ap.add_argument("--require-all", action="store_true",
                    help="fail if any env is missing (CI), instead of skipping it")
    args = ap.parse_args()

    out = Path(args.out)
    if not out.is_absolute():
        out = ROOT / out
    out.mkdir(parents=True, exist_ok=True)

    boards = {}
    for env in args.envs:
        build = ROOT / ".pio" / "build" / env
        missing = [k for k in FILES if not (build / f"{k}.bin").is_file()]
        if missing:
            if args.require_all:
                print(f"error: {env} not built ({', '.join(missing)}.bin missing)", file=sys.stderr)
                return 1
            print(f"skip {env}: not built ({', '.join(missing)}.bin missing)")
            continue
        errors = check_build(env, build)
        if errors:
            for e in errors:
                print(f"error: {env}: {e}", file=sys.stderr)
            return 1
        assets = {}
        for key, offset in FILES.items():
            name = f"HT-Bridge-{env}-{key}.bin"
            shutil.copyfile(build / f"{key}.bin", out / name)
            assets[key] = {"name": name, "offset": offset}
        boards[env] = {"assets": assets}
        print(f"added {env}")

    if not boards:
        print("nothing built; run `pio run -e <env>` first", file=sys.stderr)
        return 1

    manifest = {"schema": 1, "product": "HT-Bridge", "chip": "esp32s3"}
    if args.version:
        manifest["version"] = args.version
    manifest.update({"boards": boards, "flash_modes": FLASH_MODES})
    (out / "flash-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"wrote {out / 'flash-manifest.json'} ({len(boards)} board(s))")
    return 0


if __name__ == "__main__":
    sys.exit(main())
