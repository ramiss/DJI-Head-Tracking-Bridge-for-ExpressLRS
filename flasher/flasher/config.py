"""Static configuration for the HT-Bridge flasher.

Everything about the flash *layout* (chip, offsets, which image goes where, per
board) is read from each release's `flash-manifest.json` (written by
tools/make_release.py in the firmware repo), so this file rarely changes.
"""

# GitHub repo that publishes the firmware releases.
GITHUB_OWNER = "ramiss"
GITHUB_REPO = "DJI-Head-Tracking-Bridge-for-ExpressLRS"

PRODUCT = "HT-Bridge"

# Shown under the product image in the GUI.
DEVELOPER = "Richard Amiss"
PROJECT_URL = f"https://github.com/{GITHUB_OWNER}/{GITHUB_REPO}"
PROJECT_LINK_TEXT = "Project page"

CHIP = "esp32s3"
BAUD = 460800

# USB vendor IDs of the supported boards (running firmware and ROM bootloader).
# Used to list only likely devices.
ESP32_VIDS = {
    0x303A,  # Espressif: ROM bootloader (USB-Serial/JTAG); SuperMini firmware port
    0x2886,  # Seeed: XIAO ESP32-S3 firmware port
    0x239A,  # Adafruit: QT Py ESP32-S3 firmware port
    0x10C4,  # Silicon Labs CP210x (USB-UART adapters)
    0x1A86,  # QinHeng CH340/CH341
    0x0403,  # FTDI
}

# Boards, in the order shown. Keys match the PlatformIO env names and the
# release manifest. flash_mb: the board's flash size (the flasher refuses to
# write a layout bigger than the chip it finds).
BOARDS = {
    "xiao_s3": {"name": "Seeed XIAO ESP32-S3", "flash_mb": 8},
    "supermini_s3": {"name": "ESP32-S3 SuperMini (4 MB)", "flash_mb": 4},
    "qtpy_s3": {"name": "Adafruit QT Py ESP32-S3 (8 MB, no PSRAM)", "flash_mb": 8},
    "qtpy_s3_n4r2": {"name": "Adafruit QT Py ESP32-S3 (4 MB + 2 MB PSRAM)", "flash_mb": 4},
}
DEFAULT_BOARD = "xiao_s3"

# Flash layout shared by every HT-Bridge partition table (partitions_htb.csv and
# partitions_htb_4mb.csv). KEEP IN SYNC with those files.
OFFSETS = {
    "bootloader": "0x0",
    "partitions": "0x8000",
    "otadata": "0xe000",
    "firmware": "0x10000",   # app0 (ota_0)
}
NVS_OFFSET = 0x9000          # saved settings
NVS_SIZE = 0x5000

# Which images each mode writes.
#  update:   the app, plus otadata reset so the bootloader starts app0 (the slot
#            just written) even if the last OTA update left it on app1.
#            Bootloader, partition table and saved settings stay as they are.
#  recovery: everything (bootloader, partition table, otadata, app). Saved
#            settings are kept unless "erase settings" is ticked.
FLASH_MODES = {
    "update": ["otadata", "firmware"],
    "recovery": ["bootloader", "partitions", "otadata", "firmware"],
}

# Highest manifest schema this build understands.
SUPPORTED_SCHEMA = 1
