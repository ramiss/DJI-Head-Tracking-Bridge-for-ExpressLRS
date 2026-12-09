# Adafruit board definitions flash a TinyUF2 image at a fixed address. With the
# HT-Bridge partition tables that address lies inside the second OTA slot, so
# drop it: the flash then holds only the bridge firmware.
Import("env")
env.BoardConfig().update("upload.arduino.flash_extra_images", [])
