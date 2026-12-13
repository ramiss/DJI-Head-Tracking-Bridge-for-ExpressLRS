# HT-Bridge Flasher

A desktop app (Windows, also runs on macOS/Linux from source) for flashing HT-Bridge
firmware onto an ESP32-S3 board over USB. No PlatformIO needed.

## Using it

1. Plug the board in over USB. The bridge must be **disarmed**: the firmware ignores
   the reboot-to-bootloader request while armed or while a receiver is being flashed
   through it (Betaflight passthrough).
2. Pick the **Board** (XIAO ESP32-S3, SuperMini, QT Py 8 MB, QT Py 4 MB + PSRAM).
3. Pick the **Source**:
   - **GitHub release**: lists releases of this repo that carry a `flash-manifest.json`.
     Tick *Include pre-releases* to see betas. Downloads are cached in
     `~/.ht-bridge-flasher/cache/<tag>`.
   - **Local files**: *Browse folder…* and select a PlatformIO build folder
     (`.pio/build/<env>`). It fills in `firmware.bin`, `bootloader.bin` and
     `partitions.bin` and selects the board from the folder name.
4. Pick the **Mode**:
   - **Update**: writes the app and resets otadata so the board boots the new app.
     Bootloader, partition table and saved settings are kept.
   - **Recovery**: writes bootloader, partition table, otadata and app. Use it for a
     blank board or after a bad flash. Saved settings are kept unless *Also erase
     saved settings* is ticked.
5. Tick one or more devices in **Devices** and press **Flash**. Several boards can be
   flashed in one go.

The flasher sends the 1200-baud "touch" that makes the running firmware reboot into
the ESP32-S3 ROM bootloader, then flashes whichever port the bootloader appears on.
Before writing it reads the chip's flash size and refuses a layout that doesn't fit
(e.g. an 8 MB build on a 4 MB board).

If the board doesn't show up or won't enter the bootloader (blank board, crashed
firmware, or armed): unplug it, hold **BOOT**, plug it back in, release BOOT, then
flash. Tick *Show all serial ports* if the port is still not listed.

## Run from source

```
cd flasher
pip install -r requirements.txt
python run.py
```

## Build the Windows exe

```
pip install -r requirements.txt pyinstaller pillow
pyinstaller flasher.spec
```

The single-file exe is written to `dist/HT-Bridge-Flasher.exe`.

The product image and icon are generated from the XIAO ESP32-S3 pinout image by
`tools/make_assets.py <pinout.png>`; the results are committed in `flasher/assets/`.

## Publishing a release the flasher can use

From the repository root, after building every board:

```
pio run -e xiao_s3 -e supermini_s3 -e qtpy_s3 -e qtpy_s3_n4r2
python tools/make_release.py
```

This writes `release/` with `HT-Bridge-<env>-{bootloader,partitions,firmware}.bin` and
`flash-manifest.json`. Upload every file in that folder as assets of a GitHub release.
Envs that haven't been built are skipped (and left out of the manifest).

Manifest format (schema 1):

```json
{
  "schema": 1,
  "chip": "esp32s3",
  "boards": {
    "xiao_s3": {
      "assets": {
        "bootloader": { "name": "HT-Bridge-xiao_s3-bootloader.bin", "offset": "0x0" },
        "partitions": { "name": "HT-Bridge-xiao_s3-partitions.bin", "offset": "0x8000" },
        "firmware":   { "name": "HT-Bridge-xiao_s3-firmware.bin",   "offset": "0x10000" }
      }
    }
  },
  "flash_modes": {
    "update":   ["otadata", "firmware"],
    "recovery": ["bootloader", "partitions", "otadata", "firmware"]
  }
}
```

otadata is not shipped. The flasher generates it (same bytes as Arduino's
`boot_app0.bin`). The offsets must match `partitions_htb.csv` /
`partitions_htb_4mb.csv` and `flasher/config.py`.
