"""Collect built firmware images into a release folder for the HT-Bridge flasher.

Usage (after `pio run` for the boards to release):
    python tools/make_release.py [--out release] [--envs xiao_s3 qtpy_s3 ...]

For each PlatformIO env that has been built, copies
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
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ENVS = ["xiao_s3", "supermini_s3", "qtpy_s3", "qtpy_s3_n4r2"]
FILES = {"bootloader": "0x0", "partitions": "0x8000", "firmware": "0x10000"}
FLASH_MODES = {
    "update": ["otadata", "firmware"],
    "recovery": ["bootloader", "partitions", "otadata", "firmware"],
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default="release", help="output folder (default: release)")
    ap.add_argument("--envs", nargs="+", default=ENVS, help="envs to include")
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
            print(f"skip {env}: not built ({', '.join(missing)}.bin missing)")
            continue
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

    manifest = {"schema": 1, "chip": "esp32s3", "boards": boards, "flash_modes": FLASH_MODES}
    (out / "flash-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"wrote {out / 'flash-manifest.json'} ({len(boards)} board(s))")
    return 0


if __name__ == "__main__":
    sys.exit(main())
