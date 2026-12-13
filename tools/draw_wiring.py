"""Draws docs/img/wiring_xiao.png: HT-Bridge wiring for the Seeed XIAO ESP32-S3.

Usage: python tools/draw_wiring.py <seeed_xiao_pinout.png> <fc_wiring_diagram.png>

The board, receiver and O4 pictures are cropped from those two source images
(the Seeed XIAO ESP32-S3 pinout and a flight-controller wiring diagram that
shows an ELRS EL24E receiver and a DJI O4 Air Unit Pro). Requires Pillow.
"""
import os
import sys

from PIL import Image, ImageDraw, ImageFont

XIAO_SRC, FC_SRC = sys.argv[1], sys.argv[2]
OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "img", "wiring_xiao.png")

W, H = 2200, 1600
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
BX, BY = 850, 150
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


def wire(pts, color, label=None, at=None):
    d.line(pts, fill=color, width=LW, joint="curve")
    for p in pts[1:-1]:
        d.ellipse((p[0] - LW / 2, p[1] - LW / 2, p[0] + LW / 2, p[1] + LW / 2), fill=color)
    if label:
        pill(at[0], at[1], label, color)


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

# ---- Receiver (crop of the EL24E from the FC diagram) -----------------------
fc = Image.open(FC_SRC).convert("RGB")
rs = 1.7
rx_img = fc.crop((60, 1470, 290, 1690))
rx_img = rx_img.resize((int(230 * rs), int(220 * rs)), Image.LANCZOS)
RXX, RXY = 110, 380
img.paste(rx_img, (RXX, RXY))
RX_END = RXX + 230 * rs - 4


# Stub rows on the receiver crop: find each coloured stub at the right edge.
def stub_y(col):
    px = fc.load()
    ys = [y for y in range(1470, 1690)
          if sum(abs(a - b) for a, b in zip(px[285, y], col)) < 120]
    return RXY + ((min(ys) + max(ys)) / 2 - 1470) * rs


yR = stub_y((80, 190, 235))
yT = stub_y((70, 215, 110))
yP = stub_y((215, 85, 35))
yM = stub_y((15, 15, 15))

# ---- FC (drawn) -------------------------------------------------------------
FCX0, FCX1, FCY0, FCY1 = 1800, 2130, 180, 1120
d.rounded_rectangle((FCX0, FCY0, FCX1, FCY1), radius=28, fill=(32, 34, 38))
d.text(((FCX0 + FCX1) / 2, 410), "FLIGHT", font=f_title, fill="white", anchor="mm")
d.text(((FCX0 + FCX1) / 2, 452), "CONTROLLER", font=f_title, fill="white", anchor="mm")


def fc_pad(y, text, sub=None):
    d.ellipse((FCX0 - 12, y - 14, FCX0 + 16, y + 14), fill=(212, 160, 23), outline=(150, 110, 10), width=2)
    d.text((FCX0 + 28, y), text, font=f_fc, fill="white", anchor="lm")
    if sub:
        d.text((FCX0 + 28 + d.textlength(text, font=f_fc) + 10, y), sub, font=f_note, fill=(160, 166, 176),
               anchor="lm")


# ---- Wires ------------------------------------------------------------------
xA, xB, xC, xD = 640, 595, 565, 535
yBelow, yP2, yM2 = 800, 840, 880
# Receiver R pad <- D6 (telemetry from the bridge)
wire([(RX_END, yR), (xA, yR), (xA, ly(6)), (L_D6, ly(6))], C_RX, "RX", ((RX_END + xA) / 2 + 10, yR))
# Receiver T pad -> D7 (RC frames into the bridge)
xT = R_D7 + 40
wire([(RX_END, yT), (xB, yT), (xB, yBelow), (xT, yBelow), (xT, ry(6)), (R_D7, ry(6))], C_TX, "TX",
     (1100, yBelow))
# Receiver power from the FC
wire([(RX_END, yP), (xC, yP), (xC, yP2), (FCX0, yP2)], C_5V, "5V", (1100, yP2))
wire([(RX_END, yM), (xD, yM), (xD, yM2), (FCX0, yM2)], C_GND, "GND", (1100, yM2))
fc_pad(yP2, "5V", "receiver")
fc_pad(yM2, "GND", "receiver")
# Bridge power and the bridge <-> FC UART
wire([(R_5V, ry(0)), (FCX0, ry(0))], C_5V, "5V", (1640, ry(0)))
wire([(R_GND, ry(1)), (FCX0, ry(1))], C_GND, "GND", (1640, ry(1)))
wire([(R_D9, ry(4)), (FCX0, ry(4))], C_TX, "TX", (1640, ry(4)))
wire([(R_D8, ry(5)), (FCX0, ry(5))], C_RX, "RX", (1640, ry(5)))
fc_pad(ry(0), "5V")
fc_pad(ry(1), "GND")
fc_pad(ry(4), "TX", "UART n")
fc_pad(ry(5), "RX", "UART n")
d.text((FCX0 + 28, (ry(4) + ry(5)) / 2), "", font=f_note, fill="white")
d.text((FCX0 + 28, ry(5) + 40), "CRSF, full duplex", font=f_note, fill=(160, 166, 176), anchor="lm")

# ---- O4 Air Unit (crop from the FC diagram) ---------------------------------
os_ = 0.78
o4 = fc.crop((520, 1983, 975, 2480))
dd = ImageDraw.Draw(o4)
dd.rectangle((0, 0, 172, 60), fill="white")       # stray wires of the source drawing
dd.rectangle((400, 0, 455, 60), fill="white")
dd.rectangle((165, 0, 305, 12), fill="white")     # wire stubs above the connector
o4 = o4.resize((int(455 * os_), int(497 * os_)), Image.LANCZOS)
O4X, O4Y = 230, 1090
img.paste(o4, (O4X, O4Y))
conn_l, conn_r = O4X + 178 * os_, O4X + 290 * os_
cxs = [conn_l + (conn_r - conn_l) * k / 4 for k in range(5)]  # SBUS, 10V, GND, TX, RX
ctop = O4Y + 10 * os_
# SBUS -> D1 (head tracking into the bridge); routed round the receiver
wire([(cxs[0], ctop), (cxs[0], 980), (90, 980), (90, ly(1)), (L_D1, ly(1))], C_SBUS, "SBUS",
     (400, ly(1)))
# O4 power and DisplayPort UART to the FC, as before
o4w = [(cxs[1], 920, C_10V, "10V", "10V / VBAT", None),
       (cxs[2], 960, C_GND, "GND", "GND", None),
       (cxs[3], 1000, C_TX, "TX", "RX", "UART m (DisplayPort)"),
       (cxs[4], 1040, C_RX, "RX", "TX", "UART m (DisplayPort)")]
for x, y, col, lab, pad, sub in o4w:
    wire([(x, ctop), (x, y), (FCX0, y)], col, lab, (1380, y))
    fc_pad(y, pad, sub)
# Wire stubs drawn over the connector top edge.
for x, (col) in zip(cxs, [C_SBUS, C_10V, C_GND, C_TX, C_RX]):
    d.line([(x, ctop), (x, ctop + 14)], fill=col, width=LW)

# ---- Captions ----------------------------------------------------------------
d.text((RXX + 230 * rs / 2, RXY + 220 * rs + 22), "ELRS receiver", font=f_fc, fill=(60, 60, 60), anchor="mm")
d.text((BX + (cx1 - cx0) * s / 2, BY - 30), "HT-Bridge: Seeed XIAO ESP32-S3", font=f_fc, fill=(60, 60, 60),
       anchor="mm")
d.text((O4X + 455 * os_ / 2, O4Y + 497 * os_ + 20), "DJI O4 Air Unit", font=f_fc, fill=(60, 60, 60), anchor="mm")
notes = [
    "The receiver no longer connects to the FC's data pads: its TX/RX go to the bridge (D7/D6).",
    "The O4's SBUS wire goes to the bridge (D1). Its power and DisplayPort wires stay on the FC.",
    "The FC UART for the bridge: serial RX, CRSF, full duplex, not inverted. Fit the Wi-Fi antenna to the XIAO's U.FL.",
]
for k, t in enumerate(notes):
    d.text((760, 1330 + k * 36), t, font=f_note, fill=(70, 70, 70))

os.makedirs(os.path.dirname(OUT), exist_ok=True)
img = img.crop((0, 70, W, H - 120))
img.save(OUT, optimize=True)
print("wrote", os.path.normpath(OUT))
