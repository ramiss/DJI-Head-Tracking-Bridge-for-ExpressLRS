"""Generate the flasher's GUI image and Windows icon from the Seeed XIAO
ESP32-S3 pinout image (the board drawing, without the pin labels).

Outputs (committed to flasher/assets/):
  - product.png   the board, on a transparent background, for the GUI sidebar
  - icon.png      square version of the same, for the icon
  - icon.ico      multi-resolution Windows icon built from icon.png

Usage (needs Pillow):
  python tools/make_assets.py <seeed_xiao_esp32s3_pinout.png>
"""

import sys
from pathlib import Path

from PIL import Image, ImageDraw

ASSETS = Path(__file__).resolve().parent.parent / "flasher" / "assets"

# Board area of the Seeed "FRONT" pinout image (842 x 732), labels excluded.
CROP = (312, 90, 536, 362)
SCALE = 2


def board_rgba(src: Path) -> Image.Image:
    im = Image.open(src).convert("RGB").crop(CROP)
    im = im.resize((im.width * SCALE, im.height * SCALE), Image.LANCZOS)
    # Make the white surround transparent: flood-fill from the corners only, so
    # the white label on the board itself stays.
    marker = (255, 0, 255)
    for xy in ((0, 0), (im.width - 1, 0), (0, im.height - 1), (im.width - 1, im.height - 1)):
        ImageDraw.floodfill(im, xy, marker, thresh=40)
    rgba = im.convert("RGBA")
    px = rgba.load()
    # Board edges (where the castellated pads end), in the scaled crop.
    edge_l, edge_r = (322 - CROP[0]) * SCALE, (525 - CROP[0]) * SCALE
    for y in range(rgba.height):
        for x in range(rgba.width):
            r, g, b, _a = px[x, y]
            # Surround, and Seeed's blue pin-marker dots with their white rings
            # (drawn over the board edge; not part of the board).
            outside = x < edge_l or x > edge_r
            if ((r, g, b) == marker or (b > 140 and b - r > 50 and b >= g)
                    or (outside and min(r, g, b) > 170)):
                px[x, y] = (0, 0, 0, 0)
    return rgba.crop(rgba.getbbox())


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    src = Path(sys.argv[1])
    if not src.is_file():
        raise SystemExit(f"Source image not found: {src}")
    ASSETS.mkdir(parents=True, exist_ok=True)
    board = board_rgba(src)
    board.save(ASSETS / "product.png")
    print(f"product.png  {board.size}")

    side = max(board.size) + 16
    icon = Image.new("RGBA", (side, side), (0, 0, 0, 0))
    icon.paste(board, ((side - board.width) // 2, (side - board.height) // 2), board)
    icon.save(ASSETS / "icon.png")
    icon.save(ASSETS / "icon.ico", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    print(f"icon.png/.ico  {side}x{side}")


if __name__ == "__main__":
    main()
