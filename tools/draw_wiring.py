"""Draws docs/img/wiring_xiao.png: HT-Bridge wiring for the Seeed XIAO ESP32-S3.

Usage: python tools/draw_wiring.py <seeed_xiao_pinout.png> <fc_wiring_diagram.png> <receiver.png> [--bare]

--bare writes docs/img/wiring_xiao_components.png instead: the same layout and
size with the components only (no wires, wire labels or wiring notes).

The pictures are cropped from those source images: the Seeed XIAO ESP32-S3
pinout, a flight-controller wiring diagram that shows a DJI O4 Air Unit Pro,
and a SpeedyBee Nano 2.4G ELRS receiver product photo. Requires Pillow.
"""
import os
import sys

from PIL import Image, ImageDraw, ImageFont

XIAO_SRC, FC_SRC, RX_SRC = sys.argv[1], sys.argv[2], sys.argv[3]
BARE = "--bare" in sys.argv[4:]
OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "img",
                   "wiring_xiao_components.png" if BARE else "wiring_xiao.png")

W, H = 2260, 1640
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
FONT = "C:/Windows/Fonts/segoeuib.ttf"
f_pill = ImageFont.truetype(FONT, 26)
f_chip = ImageFont.truetype(FONT, 20)
f_fc = ImageFont.truetype(FONT, 22)
f_title = ImageFont.truetype(FONT, 34)
f_note = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 22)

C_RX = (66, 190, 240)    # blue
C_TX = (60, 210, 100)    # green
C_5V = (214, 84, 30)     # orange-red
C_GND = (20, 20, 20)
C_SBUS = (247, 184, 0)   # yellow
C_10V = (214, 84, 30)
LW = 7

# ---- XIAO board (crop of the Seeed pinout: board only) ----------------------
s = 2.2
xiao = Image.open(XIAO_SRC).convert("RGB")
cx0, cy0, cx1, cy1 = 312, 90, 536, 362
board = xiao.crop((cx0, cy0, cx1, cy1))
board = board.resize((int((cx1 - cx0) * s), int((cy1 - cy0) * s)), Image.LANCZOS)
BX, BY = 900, 260
img.paste(board, (BX, BY))
L_ROWS = [139.5, 170, 200.5, 231, 261.5, 291.5, 323.5]  # D0..D6
R_ROWS = [140, 170, 200, 230.5, 261, 291, 322]          # 5V, GND, 3V3, D10, D9, D8, D7
PIN_LX = BX + (319 - cx0) * s
PIN_RX = BX + (530 - cx0) * s
ly = lambda i: BY + (L_ROWS[i] - cy0) * s
ry = lambda i: BY + (R_ROWS[i] - cy0) * s
BOARD_BOTTOM = BY + (cy1 - cy0) * s


def pill(x, y, text, color, fg="white", font=f_pill, pad=10):
    """Wire label centred on (x, y), in the style of the reference diagram."""
    tw = d.textlength(text, font=font)
    h = font.size + 12
    d.rounded_rectangle((x - tw / 2 - pad, y - h / 2, x + tw / 2 + pad, y + h / 2), radius=4,
                        fill=color, outline=(255, 255, 255), width=2)
    d.text((x, y), text, font=font, fill=fg, anchor="mm")


def chip(x0, y, text, color, w, fg="white"):
    """Seeed-style pin chip, left edge at x0, centred vertically on y."""
    d.rounded_rectangle((x0, y - 14, x0 + w, y + 14), radius=3, fill=color)
    d.text((x0 + w / 2, y), text, font=f_chip, fill=fg, anchor="mm")


f_pill_s = ImageFont.truetype(FONT, 20)


def wire(pts, color, label=None, at=None, thin=False):
    """thin: a wire that bypasses the bridge (drawn lighter, so the path
    through the bridge stands out)."""
    if BARE:
        return
    w = 4 if thin else LW
    # White casing: where wires cross, the later one is seen passing over.
    d.line(pts, fill="white", width=w + 6, joint="curve")
    d.line(pts, fill=color, width=w, joint="curve")
    for p in pts[1:-1]:
        d.ellipse((p[0] - w / 2, p[1] - w / 2, p[0] + w / 2, p[1] + w / 2), fill=color)
    if label:
        pill(at[0], at[1], label, color, font=f_pill_s if thin else f_pill, pad=7 if thin else 10)


G_DIG, G_GPIO, G_RED, G_UART = (130, 196, 80), (120, 140, 160), (226, 32, 32), (30, 160, 220)


# Pin chips (only the pins that are used); wires start at the outer chip edge.
def left_tags(i, d_name, gpio, extra=None):
    y = ly(i)
    x = PIN_LX - 14
    chip(x - 50, y, d_name, G_DIG, 50)
    x -= 56
    if extra:
        chip(x - 44, y, extra, G_UART, 44)
        x -= 50
    chip(x - 80, y, gpio, G_GPIO, 80)
    return x - 80


def right_tags(i, items):
    y = ry(i)
    x = PIN_RX + 14
    for text, color, w in items:
        chip(x, y, text, color, w)
        x += w + 6
    return x - 6


L_D1 = left_tags(1, "D1", "GPIO2")
L_D6 = left_tags(6, "D6", "GPIO43", "TX")
R_5V = right_tags(0, [("5V", G_RED, 50)])
R_GND = right_tags(1, [("GND", (35, 40, 45), 56)])
R_D9 = right_tags(4, [("D9", G_DIG, 50), ("GPIO8", G_GPIO, 80)])
R_D8 = right_tags(5, [("D8", G_DIG, 50), ("GPIO7", G_GPIO, 80)])
R_D7 = right_tags(6, [("D7", G_DIG, 50), ("RX", G_UART, 44), ("GPIO44", G_GPIO, 80)])

# ---- Layout: inputs (left) -> HT-Bridge (centre) -> flight controller (right) --
GREY = (110, 116, 126)
# Compact FC: the bridge's wires go straight in; the O4 pads stack above them
# and the receiver power pads below, at a fixed pitch.
PS = 38
O4_PADS = [ry(0) - PS * k for k in (4, 3, 2, 1)]  # 10V, GND, RX, TX
RXP_PADS = [ry(5) + PS, ry(5) + 2 * PS]           # GND, 5V (receiver)
FCX0, FCX1, FCY0, FCY1 = 1740, 2240, O4_PADS[0] - 50, RXP_PADS[1] + 50
COL_IN, COL_HT, COL_FC = 300, BX + (cx1 - cx0) * s / 2, (FCX0 + FCX1) / 2

# Stage header with arrows.
f_stage = ImageFont.truetype(FONT, 30)

# ---- FC (drawn) -------------------------------------------------------------
d.rounded_rectangle((FCX0, FCY0, FCX1, FCY1), radius=28, fill=(32, 34, 38))
d.text((COL_FC, (ry(1) + ry(4)) / 2 - 34), "FLIGHT", font=f_title, fill="white", anchor="mm")
d.text((COL_FC, (ry(1) + ry(4)) / 2 + 8), "CONTROLLER", font=f_title, fill="white", anchor="mm")
d.text((COL_FC, (ry(1) + ry(4)) / 2 + 52), "UART n: CRSF, full duplex", font=f_note, fill=(160, 166, 176),
       anchor="mm")


def fc_pad(y, text, sub=None):
    d.ellipse((FCX0 - 12, y - 14, FCX0 + 16, y + 14), fill=(212, 160, 23), outline=(150, 110, 10), width=2)
    d.text((FCX0 + 28, y), text, font=f_fc, fill="white", anchor="lm")
    if sub:
        d.text((FCX0 + 28 + d.textlength(text, font=f_fc) + 10, y), sub, font=f_note, fill=(160, 166, 176),
               anchor="lm")


# ---- O4 Air Unit (crop from the FC diagram), top left ----------------------
os_ = 0.78
fc = Image.open(FC_SRC).convert("RGB")
o4 = fc.crop((520, 1983, 975, 2480))
dd = ImageDraw.Draw(o4)
dd.rectangle((0, 0, 172, 60), fill="white")       # stray wires of the source drawing
dd.rectangle((400, 0, 455, 60), fill="white")
dd.rectangle((165, 0, 305, 12), fill="white")     # wire stubs above the connector
o4 = o4.resize((int(455 * os_), int(497 * os_)), Image.LANCZOS)
O4X, O4Y = COL_IN - 455 * os_ / 2, 300
img.paste(o4, (int(O4X), O4Y))
conn_l, conn_r = O4X + 178 * os_, O4X + 290 * os_
cxs = [conn_l + (conn_r - conn_l) * k / 4 for k in range(5)]  # 10V, GND, TX, RX, SBUS
ctop = O4Y + 10 * os_
# Power and DisplayPort: straight to the FC, over the top (unchanged wiring).
o4w = [(cxs[0], 110, C_10V, "10V", "10V / VBAT", None),
       (cxs[1], 150, C_GND, "GND", "GND", None),
       (cxs[2], 190, C_TX, "TX", "RX", "UART m (DisplayPort)"),
       (cxs[3], 230, C_RX, "RX", "TX", "UART m (DisplayPort)")]
for k, (x, y, col, lab, pad, sub) in enumerate(o4w):
    xj = FCX0 - 30 - 18 * k  # the upper wire steps down further right: no crossings
    wire([(x, ctop), (x, y), (xj, y), (xj, O4_PADS[k]), (FCX0, O4_PADS[k])], col, lab, (1500, y), thin=True)
    fc_pad(O4_PADS[k], pad, sub)
# SBUS -> D1: head tracking into the bridge.
xs = L_D1 - 60
wire([(cxs[4], ctop), (cxs[4], 270), (xs, 270), (xs, ly(1)), (L_D1, ly(1))], C_SBUS, "SBUS",
     ((cxs[4] + xs) / 2, 270))
for x, col in zip(cxs, [C_10V, C_GND, C_TX, C_RX, C_SBUS] if not BARE else []):
    d.line([(x, ctop), (x, ctop + 14)], fill=col, width=4 if col != C_SBUS else LW)

# ---- Receiver (crop of the SpeedyBee Nano 2.4G product photo), bottom left --
# Pads RX, TX, 5V, GND along the bottom edge. The "SB Nano 2G4RX" print is
# painted over in the board colour.
rxsrc = Image.open(RX_SRC).convert("RGB")
board_col = rxsrc.getpixel((170, 130))  # plain board, right of the print
ImageDraw.Draw(rxsrc).rectangle((53, 127, 156, 141), fill=board_col)
rs = 1.6
rq0, rq1, rq2, rq3 = 48, 118, 186, 350
rx_img = rxsrc.crop((rq0, rq1, rq2, rq3))
rx_img = rx_img.resize((int((rq2 - rq0) * rs), int((rq3 - rq1) * rs)), Image.LANCZOS)
RXX, RXY = int(COL_IN - (rq2 - rq0) * rs / 2), 960
img.paste(rx_img, (RXX, RXY))
pad_x = [RXX + (x - rq0) * rs for x in (67, 98, 129, 159)]  # RX, TX, 5V, GND
PAD_Y = RXY + (334 - rq1) * rs

# RX and TX wrap round the receiver's left side up to the bridge.
y_under = BOARD_BOTTOM + 60
Y_TX, Y_RX = PAD_Y + 45, PAD_Y + 85
xw_rx, xw_tx = 70, 110
wire([(pad_x[0], PAD_Y), (pad_x[0], Y_RX), (xw_rx, Y_RX), (xw_rx, ly(6)), (L_D6, ly(6))], C_RX, "RX",
     ((xw_rx + L_D6) / 2, ly(6)))
xT = R_D7 + 40
wire([(pad_x[1], PAD_Y), (pad_x[1], Y_TX), (xw_tx, Y_TX), (xw_tx, y_under), (xT, y_under), (xT, ry(6)),
      (R_D7, ry(6))], C_TX, "TX", ((xw_tx + 900) / 2, y_under))
# Receiver power: straight to the FC along the bottom (unchanged wiring).
Y_G, Y_5 = PAD_Y + 55, PAD_Y + 95
# The lower wire steps up further right: no crossings.
wire([(pad_x[3], PAD_Y), (pad_x[3], Y_G), (FCX0 - 48, Y_G), (FCX0 - 48, RXP_PADS[0]), (FCX0, RXP_PADS[0])],
     C_GND, "GND", (1500, Y_G), thin=True)
wire([(pad_x[2], PAD_Y), (pad_x[2], Y_5), (FCX0 - 30, Y_5), (FCX0 - 30, RXP_PADS[1]), (FCX0, RXP_PADS[1])],
     C_5V, "5V", (1500, Y_5), thin=True)
fc_pad(RXP_PADS[0], "GND", "receiver")
fc_pad(RXP_PADS[1], "5V", "receiver")

# ---- Bridge <-> FC: CRSF UART and the bridge's power -------------------------
wire([(R_5V, ry(0)), (FCX0, ry(0))], C_5V, "5V", (1660, ry(0)))
wire([(R_GND, ry(1)), (FCX0, ry(1))], C_GND, "GND", (1660, ry(1)))
wire([(R_D9, ry(4)), (FCX0, ry(4))], C_TX, "TX", (1660, ry(4)))
wire([(R_D8, ry(5)), (FCX0, ry(5))], C_RX, "RX", (1660, ry(5)))
fc_pad(ry(0), "5V")
fc_pad(ry(1), "GND")
fc_pad(ry(4), "TX", "UART n")
fc_pad(ry(5), "RX", "UART n")

# ---- Captions and stage header ----------------------------------------------
d.text((COL_IN, O4Y + 497 * os_ + 22), "DJI O4 Air Unit", font=f_fc, fill=(60, 60, 60), anchor="mm")
d.text((pad_x[3] + 40, RXY + 120), "ELRS", font=f_fc, fill=(60, 60, 60), anchor="lm")
d.text((pad_x[3] + 40, RXY + 148), "receiver", font=f_fc, fill=(60, 60, 60), anchor="lm")
d.text((COL_HT, BOARD_BOTTOM + 28), "Seeed XIAO ESP32-S3", font=f_fc, fill=(60, 60, 60), anchor="mm")
HDR_Y = 40
for x, t in ((COL_IN, "INPUTS"), (COL_HT, "HT-BRIDGE"), (COL_FC, "FLIGHT CONTROLLER")):
    tw = d.textlength(t, font=f_stage)
    d.rounded_rectangle((x - tw / 2 - 18, HDR_Y - 26, x + tw / 2 + 18, HDR_Y + 26), radius=26,
                        fill=(240, 242, 246) if t != "HT-BRIDGE" else (199, 125, 255))
    d.text((x, HDR_Y), t, font=f_stage, fill=GREY if t != "HT-BRIDGE" else "white", anchor="mm")


def arrow(x0, x1, y):
    d.line([(x0, y), (x1 - 16, y)], fill=GREY, width=5)
    d.polygon([(x1, y), (x1 - 20, y - 12), (x1 - 20, y + 12)], fill=GREY)


arrow(COL_IN + 90, COL_HT - 130, HDR_Y)
arrow(COL_HT + 130, COL_FC - 185, HDR_Y)
notes = [
    "Thick wires: the signal path through HT-Bridge. Thin wires: unchanged, straight to the FC.",
    "The receiver no longer connects to the FC's data pads: its TX/RX go to the bridge (D7/D6). Any ELRS receiver.",
    "The O4's SBUS wire goes to the bridge (D1). Its power and DisplayPort wires stay on the FC.",
    "FC UART for the bridge: serial RX, CRSF, full duplex, not inverted. Fit the Wi-Fi antenna to the XIAO's U.FL.",
]
for k, t in enumerate(notes if not BARE else []):
    d.text((80, 1470 + k * 34), t, font=f_note, fill=(70, 70, 70))

os.makedirs(os.path.dirname(OUT), exist_ok=True)
img.save(OUT, optimize=True)
print("wrote", os.path.normpath(OUT))
