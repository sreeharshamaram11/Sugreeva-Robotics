"""Draws the Garden Mister v2 wiring pictures (cairo).
   1. mister_wiring_full.png         - every part and wire, the new water-level sensor highlighted
   2. mister_wiring_level_sensor.png - ONLY the new sensor: its wires, step by step
   3. mister_tank_sensor_setup.png   - side view: where the sensor goes on the tank, what the settings mean
"""
import math, sys
import cairocffi as cairo

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
FONT = "DejaVu Sans"

RED, BLACK, ORANGE = (0.83, 0.18, 0.18), (0.13, 0.13, 0.13), (0.96, 0.49, 0.0)
BLUE, GREEN, TEAL = (0.08, 0.40, 0.75), (0.18, 0.49, 0.20), (0.0, 0.51, 0.56)
GREY, LIGHT, HALO = (0.45, 0.45, 0.45), (0.96, 0.97, 0.95), (1.0, 0.93, 0.55)
NEWTAG = (0.90, 0.32, 0.0)


def surface(w, h):
    s = cairo.ImageSurface(cairo.FORMAT_RGB24, w, h)
    c = cairo.Context(s)
    c.set_source_rgb(1, 1, 1); c.paint()
    c.set_line_join(cairo.LINE_JOIN_ROUND); c.set_line_cap(cairo.LINE_CAP_ROUND)
    return s, c


def text(c, x, y, s, size=20, bold=False, color=BLACK, anchor="l", italic=False):
    c.select_font_face(FONT, cairo.FONT_SLANT_ITALIC if italic else cairo.FONT_SLANT_NORMAL,
                       cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    c.set_font_size(size)
    lines = s.split("\n")
    for i, ln in enumerate(lines):
        ext = c.text_extents(ln)
        adv = ext[4]
        dx = {"l": 0, "c": -adv / 2, "r": -adv}[anchor]
        c.move_to(x + dx, y + i * size * 1.25)
        c.set_source_rgb(*color); c.show_text(ln)


def rbox(c, x, y, w, h, fill, stroke=BLACK, r=14, lw=2.5, dash=None):
    c.new_path()
    c.arc(x + w - r, y + r, r, -math.pi / 2, 0); c.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    c.arc(x + r, y + h - r, r, math.pi / 2, math.pi); c.arc(x + r, y + r, r, math.pi, 1.5 * math.pi)
    c.close_path()
    if fill: c.set_source_rgb(*fill); c.fill_preserve()
    c.set_source_rgb(*stroke); c.set_line_width(lw)
    c.set_dash(dash or [])
    c.stroke(); c.set_dash([])


def halo(c, x, y, w, h, r=22):
    rbox(c, x - 12, y - 12, w + 24, h + 24, HALO, stroke=(0.98, 0.75, 0.2), r=r, lw=2, dash=[10, 6])


def newtag(c, x, y):
    rbox(c, x, y, 64, 30, NEWTAG, stroke=NEWTAG, r=8, lw=1)
    text(c, x + 32, y + 22, "NEW", 18, True, (1, 1, 1), "c")


def wire(c, pts, color, lw=5, dash=None):
    c.set_source_rgb(*color); c.set_line_width(lw); c.set_dash(dash or [])
    c.move_to(*pts[0])
    for p in pts[1:]: c.line_to(*p)
    c.stroke(); c.set_dash([])


def dot(c, x, y, color=BLACK, r=7):
    c.arc(x, y, r, 0, 2 * math.pi); c.set_source_rgb(*color); c.fill()


def pin(c, x, y, label, side="l", size=19, color=BLACK):
    """A pin pad on a box edge: side = which side the label sits (inside the box)."""
    c.rectangle(x - 7, y - 7, 14, 14); c.set_source_rgb(0.85, 0.65, 0.13); c.fill_preserve()
    c.set_source_rgb(0.3, 0.3, 0.3); c.set_line_width(1.5); c.stroke()
    if side == "l": text(c, x - 14, y + 7, label, size, True, color, "r")
    else:           text(c, x + 14, y + 7, label, size, True, color, "l")


def resistor(c, x, y1, y2, label, color=BLACK):
    """Vertical zig-zag resistor from (x,y1) to (x,y2)."""
    mid = (y1 + y2) / 2; zz = 46
    c.set_source_rgb(*color); c.set_line_width(3.5)
    c.move_to(x, y1); c.line_to(x, mid - zz / 2)
    n = 6; h = zz / n
    for i in range(n):
        c.line_to(x + (12 if i % 2 == 0 else -12), mid - zz / 2 + h * (i + 0.5))
    c.line_to(x, mid + zz / 2); c.line_to(x, y2); c.stroke()
    text(c, x + 22, mid + 8, label, 19, True, color)


# =====================================================================================
# 1. FULL WIRING
# =====================================================================================
def full():
    W, H = 2300, 1660
    s, c = surface(W, H)
    text(c, 60, 62, "Garden Mister v2 - complete wiring", 38, True)
    text(c, 60, 102, "Wires are coloured by what they carry. The new water-level sensor and its parts sit on a yellow background (NEW).", 21, color=GREY)

    rbox(c, 450, 140, 1170, 1060, None, stroke=GREY, r=26, lw=3, dash=[16, 10])
    text(c, 560, 178, "Printed electronics box", 22, True, GREY)

    # ---- adapter (outside)
    rbox(c, 40, 380, 230, 140, (0.93, 0.93, 0.93))
    text(c, 155, 425, "12 V 5 A", 24, True, anchor="c")
    text(c, 155, 457, "wall adapter", 20, anchor="c")
    text(c, 155, 488, "(plug end)", 17, color=GREY, anchor="c")
    text(c, 50, 560, "adapter cable:\nred = +12 V\nblack = GND", 17, color=GREY)

    # ---- rocker + jack (left wall)
    rbox(c, 370, 230, 160, 100, (0.92, 0.92, 0.92))
    text(c, 450, 268, "Rocker switch", 18, True, anchor="c")
    text(c, 450, 294, "(master ON/OFF)", 15, color=GREY, anchor="c")
    pin(c, 450, 330, "", "r"); pin(c, 530, 300, "", "l")
    rbox(c, 370, 390, 160, 120, (0.92, 0.92, 0.92))
    text(c, 450, 438, "12 V jack", 19, True, anchor="c")
    text(c, 450, 464, "(left wall)", 15, color=GREY, anchor="c")
    text(c, 450, 492, "+ centre / - outer", 13, color=GREY, anchor="c")
    pin(c, 370, 420, "", "r"); pin(c, 370, 480, "", "r"); pin(c, 450, 390, "", "r"); pin(c, 530, 480, "", "l")
    wire(c, [(270, 420), (363, 420)], RED)
    wire(c, [(270, 480), (363, 480)], BLACK)
    wire(c, [(450, 383), (450, 337)], RED)                                  # jack + -> rocker
    wire(c, [(537, 300), (600, 300), (600, 340), (633, 340)], RED)          # rocker -> hub 12 V in
    wire(c, [(537, 480), (590, 480), (590, 560), (633, 560)], BLACK)        # jack - -> hub GND in

    # ---- hub board
    HX, HY, HW, HH = 640, 220, 360, 800
    rbox(c, HX, HY, HW, HH, (0.86, 0.94, 0.86), stroke=(0.2, 0.45, 0.2), lw=3)
    text(c, HX + 20, HY + 38, "Hub board", 22, True)
    text(c, HX + 20, HY + 62, "(perfboard)", 16, color=GREY)
    pin(c, HX, 340, "12 V in", "r"); pin(c, HX, 560, "GND in", "r")
    pin(c, 880, HY, "", "l"); text(c, 880, HY + 34, "GND", 16, True, anchor="c")
    pin(c, 950, HY, "", "l"); text(c, 950, HY + 34, "+12 V", 16, True, RED, "c")
    R = HX + HW
    for y, lab in ((360, "+5 V"), (410, "GND"), (760, "+5 V"), (810, "GND")):
        pin(c, R, y, lab, "l")
    for x, w, lab in ((660, 80, "5 A fuse"), (752, 140, "buck 12 V > 5 V"), (904, 84, "capacitor")):
        rbox(c, x, 450, w, 56, (1, 1, 1), stroke=GREY, r=8, lw=1.5)
        text(c, x + w / 2, 484, lab, 14, True, anchor="c")
    text(c, HX + 20, 640, "pads with the same name\nare joined on the board", 15, color=GREY, italic=True)

    # NEW part of the hub: sensor plug, divider, D5 / D6 pads
    halo(c, 652, 846, 356, 180)
    newtag(c, 700, 830)
    for y, lab in ((880, "D5"), (940, "D6")):
        pin(c, R, y, "", "l")
        text(c, R - 14, y - 10, lab, 17, True, NEWTAG, "r")
    hx = {"VCC": 690, "TRIG": 760, "ECHO": 850, "GND": 910}
    for lab, x in hx.items():
        pin(c, x, HY + HH, "", "l")
    wire(c, [(hx["VCC"], HY + HH - 7), (hx["VCC"], 985)], ORANGE, 3); text(c, hx["VCC"] - 8, 980, "+5 V", 13, True, ORANGE, "r")
    wire(c, [(hx["TRIG"], HY + HH - 7), (hx["TRIG"], 880), (R - 7, 880)], GREEN, 3)
    rbox(c, 810, 905, 130, 70, (1, 1, 1), stroke=TEAL, r=8, lw=2)
    text(c, 875, 926, "ECHO divider", 13, True, TEAL, "c")
    text(c, 875, 945, "1 kΩ + 2 kΩ", 13, anchor="c")
    text(c, 875, 964, "5 V > 3.3 V", 13, anchor="c")
    wire(c, [(hx["ECHO"], HY + HH - 7), (hx["ECHO"], 975)], TEAL, 3)
    wire(c, [(hx["GND"], HY + HH - 7), (hx["GND"], 975)], BLACK, 3)
    wire(c, [(940, 940), (R - 7, 940)], TEAL, 3)
    text(c, 664, 930, "sensor\nplug", 14, True, NEWTAG)

    # ---- relay
    RX, RY, RW, RH = 1180, 240, 250, 240
    rbox(c, RX, RY, RW, RH, (0.10, 0.35, 0.65), stroke=BLACK)
    text(c, RX + RW / 2, RY + 118, "Relay", 26, True, (1, 1, 1), "c")
    text(c, RX + RW / 2, RY + 146, "module", 18, False, (0.85, 0.9, 1), "c")
    pin(c, RX, 360, "+", "r", color=(1, 1, 1)); pin(c, RX, 410, "-", "r", color=(1, 1, 1))
    pin(c, RX + RW, 300, "COM", "l", color=(1, 1, 1)); pin(c, RX + RW, 380, "NO", "l", color=(1, 1, 1))
    pin(c, 1305, RY + RH, "", "l"); text(c, 1305, RY + RH - 16, "S", 19, True, (1, 1, 1), "c")
    wire(c, [(R + 7, 360), (RX - 7, 360)], ORANGE)
    wire(c, [(R + 7, 410), (RX - 7, 410)], BLACK)
    wire(c, [(950, HY - 7), (950, 190), (1460, 190), (1460, 300), (RX + RW + 7, 300)], RED)          # +12 -> COM

    # ---- NodeMCU
    NX, NY, NW, NH = 1180, 720, 250, 360
    rbox(c, NX, NY, NW, NH, (0.16, 0.20, 0.24), stroke=BLACK)
    for lab, y in (("VIN", 760), ("GND", 810), ("D5", 880), ("D6", 940)):
        pin(c, NX, y, lab, "r", color=(1, 1, 1))
    pin(c, 1305, NY, "", "l"); text(c, 1305, NY + 34, "D1", 19, True, (1, 1, 1), "c")
    text(c, NX + NW / 2, NY + 290, "NodeMCU", 26, True, (1, 1, 1), "c")
    text(c, NX + NW / 2, NY + 318, "ESP8266", 18, False, (0.8, 0.85, 0.9), "c")
    text(c, NX + NW / 2, NY + 342, "(pin names as printed)", 13, False, (0.7, 0.75, 0.8), "c")
    wire(c, [(R + 7, 760), (NX - 7, 760)], ORANGE)
    wire(c, [(R + 7, 810), (NX - 7, 810)], BLACK)
    wire(c, [(R + 7, 880), (NX - 7, 880)], GREEN)
    wire(c, [(R + 7, 940), (NX - 7, 940)], TEAL)
    wire(c, [(1305, NY - 7), (1305, RY + RH + 7)], BLUE)                                             # D1 -> S

    # ---- pump jack (right wall) + pump
    PX = 1560
    rbox(c, PX, 250, 120, 180, (0.92, 0.92, 0.92))
    text(c, PX + 60, 336, "Pump", 18, True, anchor="c"); text(c, PX + 60, 360, "jack", 18, True, anchor="c")
    text(c, PX + 60, 386, "(right wall)", 13, color=GREY, anchor="c")
    pin(c, PX, 300, "", "r"); pin(c, PX, 380, "", "r"); pin(c, PX + 120, 300, "", "l"); pin(c, PX + 120, 380, "", "l")
    text(c, PX + 14, 290, "-", 16, True); text(c, PX + 14, 405, "+", 16, True)
    wire(c, [(RX + RW + 7, 380), (PX - 7, 380)], RED)                                                # NO -> pump +
    wire(c, [(880, HY - 7), (880, 165), (1530, 165), (1530, 300), (PX - 7, 300)], BLACK)             # GND -> pump -
    wire(c, [(PX + 127, 300), (1850, 300)], GREEN)
    wire(c, [(PX + 127, 380), (1850, 380)], RED)
    dx = 1765                                                                                        # flyback diode
    c.set_source_rgb(*BLACK); c.set_line_width(3)
    c.move_to(dx, 300); c.line_to(dx, 326); c.stroke()
    c.move_to(dx - 13, 326); c.line_to(dx + 13, 326); c.line_to(dx, 350); c.close_path(); c.fill()
    c.move_to(dx - 13, 352); c.line_to(dx + 13, 352); c.stroke()
    c.move_to(dx, 352); c.line_to(dx, 380); c.stroke()
    dot(c, dx, 300, BLACK, 5); dot(c, dx, 380, RED, 5)
    text(c, 1700, 470, "flyback diode (1N4007)\nacross the pump:\nstripe side to +", 15, color=GREY)
    rbox(c, 1850, 230, 300, 210, (0.90, 0.95, 1.0), stroke=BLUE)
    text(c, 2000, 300, "Pump", 26, True, anchor="c")
    text(c, 2000, 334, "EARTH 5002", 19, anchor="c")
    text(c, 2000, 364, "12 V  3.5 A", 18, color=GREY, anchor="c")
    text(c, 2000, 400, "red = +   green = -", 15, color=GREY, anchor="c")

    # ---- tank + sensor (outside, below the box)
    halo(c, 556, 1226, 492, 330)
    newtag(c, 990, 1212)
    rbox(c, 640, 1290, 320, 72, (0.12, 0.30, 0.62), stroke=BLACK, r=8)
    for lab, x in hx.items():
        pin(c, x, 1290, "", "l")
        text(c, x, 1322, lab, 14, True, (1, 1, 1), "c")
    text(c, 800, 1352, "HC-SR04 (sound eyes face down)", 13, False, (0.85, 0.9, 1), "c")
    for ex in (720, 880):
        c.rectangle(ex - 30, 1362, 60, 22); c.set_source_rgb(0.8, 0.8, 0.82); c.fill()
    c.set_source_rgb(0.55, 0.55, 0.55); c.set_line_width(4)
    c.move_to(580, 1390); c.line_to(1020, 1390); c.stroke()
    c.move_to(590, 1390); c.line_to(610, 1540); c.line_to(990, 1540); c.line_to(1010, 1390); c.stroke()
    c.set_source_rgba(0.25, 0.55, 0.95, 0.75)
    c.move_to(601, 1470); c.line_to(999, 1470); c.line_to(990, 1538); c.line_to(610, 1538); c.close_path(); c.fill()
    text(c, 800, 1518, "water tank", 17, True, (1, 1, 1), "c")
    for lab, col in (("VCC", ORANGE), ("TRIG", GREEN), ("ECHO", TEAL), ("GND", BLACK)):
        wire(c, [(hx[lab], HY + HH + 7), (hx[lab], 1283)], col, 4)
    text(c, 935, 1110, "4-wire cable\n(up to ~2 m, with a\n4-pin plug so it\nunplugs)", 16, True, NEWTAG)

    # ---- legend
    lx, ly = 1180, 1260
    text(c, lx, ly, "Wire colours", 22, True)
    items = [(RED, "+12 V (pump power)"), (ORANGE, "+5 V (from the buck)"), (BLACK, "GND (minus)"),
             (BLUE, "relay signal (D1)"), (GREEN, "sensor TRIG (D5)"), (TEAL, "sensor ECHO (D6, via the divider)")]
    for i, (col, lab) in enumerate(items):
        x = lx + (i // 3) * 520; y = ly + 44 + (i % 3) * 40
        wire(c, [(x, y - 7), (x + 56, y - 7)], col, 6)
        text(c, x + 70, y, lab, 18)
    text(c, lx, ly + 200, "The relay switches only the pump's +12 V.\nThe rocker switch turns everything off.\nECHO never goes straight to D6: 5 V would damage the NodeMCU.", 16, color=GREY)
    s.write_to_png(f"{OUT}/mister_wiring_full.png")


# =====================================================================================
# 2. ONLY THE NEW SENSOR - step by step
# =====================================================================================
def sensor_steps():
    W, H = 2260, 1300
    s, c = surface(W, H)
    text(c, 60, 60, "Water-level sensor (HC-SR04) - wiring, one step at a time", 36, True)
    text(c, 60, 98, "Only this sensor's wires are shown. Rocker switch OFF and adapter unplugged while you wire.", 21, color=GREY)

    def badge(x, y, n):
        c.arc(x, y, 21, 0, 2 * math.pi); c.set_source_rgb(1, 1, 1); c.fill()
        c.arc(x, y, 18, 0, 2 * math.pi); c.set_source_rgb(*NEWTAG); c.fill()
        text(c, x, y + 7, str(n), 20, True, (1, 1, 1), "c")

    # NodeMCU (left)
    rbox(c, 60, 330, 260, 400, (0.16, 0.20, 0.24), stroke=BLACK)
    pin(c, 320, 470, "D5", "l", color=(1, 1, 1)); pin(c, 320, 650, "D6", "l", color=(1, 1, 1))
    text(c, 190, 560, "NodeMCU", 24, True, (1, 1, 1), "c")
    text(c, 190, 590, "ESP8266", 18, False, (0.8, 0.85, 0.9), "c")

    # hub (middle)
    rbox(c, 420, 330, 580, 530, (0.86, 0.94, 0.86), stroke=(0.2, 0.45, 0.2), lw=3)
    text(c, 440, 366, "Hub board (the part you add)", 20, True)
    wire(c, [(450, 420), (980, 420)], ORANGE, 7); text(c, 450, 408, "+5 V rail (from the buck)", 15, True, ORANGE)
    wire(c, [(450, 800), (980, 800)], BLACK, 7); text(c, 450, 788, "GND rail", 15, True)
    ex = 760
    resistor(c, ex, 540, 640, "", TEAL)
    resistor(c, ex, 650, 800, "", BLACK)
    dot(c, ex, 540, TEAL, 9); dot(c, ex, 650, TEAL, 9)
    text(c, ex - 18, 534, "ECHO pad", 16, True, TEAL, "r")
    text(c, ex - 26, 596, "1 kΩ (brown-black-red)", 15, True, TEAL, "r")
    text(c, ex - 18, 640, "D6 pad", 16, True, TEAL, "r")
    text(c, ex - 26, 732, "2 kΩ (red-black-red)", 15, True, BLACK, "r")
    badge(ex + 44, 590, 1); badge(ex + 44, 728, 2)

    # sensor (top right), pins down
    SX, SY = 1080, 160
    rbox(c, SX, SY, 400, 170, (0.12, 0.30, 0.62), stroke=BLACK, r=12)
    for cx in (SX + 100, SX + 300):
        c.arc(cx, SY + 72, 52, 0, 2 * math.pi); c.set_source_rgb(0.82, 0.82, 0.84); c.fill_preserve()
        c.set_source_rgb(0.3, 0.3, 0.3); c.set_line_width(3); c.stroke()
        c.arc(cx, SY + 72, 33, 0, 2 * math.pi); c.set_source_rgb(0.55, 0.55, 0.58); c.fill()
    text(c, SX + 200, SY - 14, "HC-SR04 ultrasonic sensor (front)", 18, True, anchor="c")
    px = {"VCC": 1150, "TRIG": 1230, "ECHO": 1310, "GND": 1390}
    for lab, x in px.items():
        text(c, x, SY + 158, lab, 16, True, (1, 1, 1), "c")
        c.rectangle(x - 6, SY + 170, 12, 36); c.set_source_rgb(0.85, 0.65, 0.13); c.fill()
    top = SY + 206

    # wires: each pin goes down, then left (no wire crosses another)
    wire(c, [(px["VCC"], top), (px["VCC"], 420), (980, 420)], ORANGE)
    wire(c, [(px["TRIG"], top), (px["TRIG"], 470), (327, 470)], (1, 1, 1), 11)       # white edge: goes OVER the board
    wire(c, [(px["TRIG"], top), (px["TRIG"], 470), (327, 470)], GREEN)
    text(c, 440, 458, "(this wire goes over the board to the NodeMCU, not soldered to the board)", 13, color=GREY, italic=True)
    wire(c, [(px["ECHO"], top), (px["ECHO"], 540), (ex + 7, 540)], TEAL)
    wire(c, [(px["GND"], top), (px["GND"], 800), (980, 800)], BLACK)
    wire(c, [(ex - 7, 650), (327, 650)], TEAL)
    badge(1065, 420, 3); badge(px["GND"], 640, 4); badge(1110, 470, 5); badge(px["ECHO"], 440, 6); badge(560, 650, 7)

    # before you start (bottom left)
    rbox(c, 60, 900, 1440, 300, (0.98, 0.98, 0.96), stroke=GREY, r=16, lw=2)
    text(c, 84, 942, "Before you start (checks)", 22, True)
    text(c, 84, 980,
         "1. Rocker switch OFF, adapter unplugged.\n"
         "2. Multimeter on resistance (Ω): the 1 kΩ reads 0.95-1.05 kΩ,\n"
         "    the 2 kΩ reads 1.9-2.1 kΩ.  No 2 kΩ? Two 1 kΩ in a row = 2 kΩ.\n"
         "3. Multimeter on DC volts, rocker ON for a moment:\n"
         "    +5 V rail to GND rail = 4.9-5.1 V.  Then rocker OFF again.\n"
         "4. Cable: 4 wires, up to ~2 m. Put a 4-pin plug at the box end\n"
         "    so the sensor unplugs without cutting wires.", 17)
    text(c, 860, 942, "Words used", 22, True)
    text(c, 860, 980, "VCC = power in\nTRIG = 'send a ping'\nECHO = 'the echo came back'\nGND = minus\n"
                      "Rail = a long strip of joined holes on the perfboard\nPad = one solder point", 17)

    # steps (right column)
    rbox(c, 1560, 330, 650, 870, (0.98, 0.98, 0.96), stroke=GREY, r=16, lw=2)
    text(c, 1585, 374, "Steps (one at a time)", 22, True)
    steps = ["Solder the 1 kΩ resistor from the\nECHO pad to the D6 pad.",
             "Solder the 2 kΩ resistor from the\nD6 pad to the GND rail.",
             "Sensor VCC  ->  +5 V rail\n(5 V, not 3.3 V).",
             "Sensor GND  ->  GND rail.",
             "Sensor TRIG  ->  NodeMCU pin D5.",
             "Sensor ECHO  ->  ECHO pad\n(never straight to D6!).",
             "D6 pad  ->  NodeMCU pin D6."]
    y = 416
    for i, st in enumerate(steps):
        badge(1604, y + 10, i + 1)
        text(c, 1636, y + 17, st, 17)
        y += 52 + 22 * st.count("\n")
    text(c, 1585, y + 26, "Check after wiring", 22, True)
    text(c, 1585, y + 62, "Rocker ON. Serial Monitor: type  level\n"
                          "Hold a hand 20 cm under the sensor:\nit should say about 20 cm.\n"
                          "Then set the tank (see the tank picture):\n"
                          "empty  (tank empty)  or  tank 40,  then  min 5", 17)
    text(c, 60, 1250, "Why two resistors: the sensor's ECHO pin gives 5 V, but NodeMCU pins take only 3.3 V. "
                      "1 kΩ + 2 kΩ turn 5 V into 3.3 V (5 x 2 / 3).", 18, color=GREY)
    s.write_to_png(f"{OUT}/mister_wiring_level_sensor.png")


# =====================================================================================
# 3. TANK SIDE VIEW
# =====================================================================================
def tank_view():
    W, H = 1700, 1150
    s, c = surface(W, H)
    text(c, 60, 62, "Where the sensor goes - tank seen from the side", 34, True)
    text(c, 60, 98, "Numbers are the defaults; change them with the typed commands in brackets.", 20, color=GREY)

    tx0, tx1, top, bot = 420, 1020, 260, 960
    # tank walls
    c.set_source_rgb(0.45, 0.45, 0.45); c.set_line_width(6)
    c.move_to(tx0, top); c.line_to(tx0 + 20, bot); c.line_to(tx1 - 20, bot); c.line_to(tx1, top); c.stroke()
    # lid
    c.rectangle(tx0 - 20, top - 22, (tx1 - tx0) + 40, 22); c.set_source_rgb(0.7, 0.7, 0.7); c.fill()
    # water
    wl = 560
    c.set_source_rgba(0.25, 0.55, 0.95, 0.35)
    c.move_to(tx0 + 9, wl); c.line_to(tx1 - 9, wl); c.line_to(tx1 - 20, bot - 3); c.line_to(tx0 + 20, bot - 3); c.close_path(); c.fill()
    c.set_source_rgb(0.15, 0.4, 0.8); c.set_line_width(3); c.move_to(tx0 + 9, wl); c.line_to(tx1 - 9, wl); c.stroke()
    text(c, (tx0 + tx1) / 2, wl + 40, "water", 22, True, (0.15, 0.4, 0.8), "c")
    # sensor on the lid, facing down
    cx = (tx0 + tx1) / 2
    rbox(c, cx - 110, top - 110, 220, 88, (0.12, 0.30, 0.62), stroke=BLACK, r=8)
    text(c, cx, top - 58, "HC-SR04", 20, True, (1, 1, 1), "c")
    for ox in (-55, 55):
        c.rectangle(cx + ox - 26, top - 22, 52, 30); c.set_source_rgb(0.82, 0.82, 0.84); c.fill()
    # sound cone
    c.set_source_rgba(1.0, 0.6, 0.1, 0.18)
    c.move_to(cx - 60, top + 8); c.line_to(cx - 170, wl); c.line_to(cx + 170, wl); c.line_to(cx + 60, top + 8); c.close_path(); c.fill()
    text(c, cx, top + 120, "sound goes down and\nbounces off the water", 18, color=(0.75, 0.4, 0.0), anchor="c")
    # pump intake
    c.set_source_rgb(0.2, 0.2, 0.2); c.set_line_width(10)
    c.move_to(tx1 + 120, top - 60); c.line_to(tx1 - 90, top - 60); c.line_to(tx1 - 90, bot - 40); c.stroke()
    text(c, tx1 + 130, top - 52, "to the pump", 18, True)
    text(c, tx1 - 105, bot - 32, "pump hose end,\n~2 cm above the bottom", 16, True, (0.1, 0.25, 0.5), "r")

    # dimension helper
    def dim(x, y1, y2, label, col, left=True):
        c.set_source_rgb(*col); c.set_line_width(3)
        c.move_to(x, y1); c.line_to(x, y2); c.stroke()
        for y, d in ((y1, 1), (y2, -1)):
            c.move_to(x, y); c.line_to(x - 10, y + 18 * d); c.move_to(x, y); c.line_to(x + 10, y + 18 * d); c.stroke()
        text(c, x - 16 if left else x + 16, (y1 + y2) / 2, label, 18, True, col, "r" if left else "l")

    sensor_face = top + 8
    dim(330, sensor_face, bot, "tank = 40 cm\nsensor face to\nthe BOTTOM\n(tank 40, or\nempty when\nthe tank is empty)", BLACK)
    c.set_source_rgb(0.6, 0.6, 0.6); c.set_line_width(1.5); c.set_dash([6, 6])
    c.move_to(330, sensor_face); c.line_to(cx - 110, sensor_face); c.stroke()
    c.move_to(330, bot); c.line_to(tx0 + 20, bot); c.stroke(); c.set_dash([])

    full_y = sensor_face + 140
    c.set_source_rgb(0.1, 0.55, 0.2); c.set_line_width(2.5); c.set_dash([12, 8])
    c.move_to(tx0, full_y); c.line_to(tx1, full_y); c.stroke(); c.set_dash([])
    dim(1120, sensor_face, full_y, "", (0.1, 0.55, 0.2), left=False)
    text(c, 1140, sensor_face + 60, "FULL line: keep the water\nat least 5 cm below the sensor\n(full = 8 cm, or type full\nwhen the tank is full)", 17, True, (0.1, 0.55, 0.2))

    min_y = bot - 100; unlock_y = bot - 160
    for y, col, lab in ((min_y, RED, "MINIMUM 5 cm: pump stops below this  (min 5)"),
                        (unlock_y, (0.9, 0.45, 0.0), "pump unlocks again above 8 cm  (min + 3 cm)")):
        c.set_source_rgb(*col); c.set_line_width(2.5); c.set_dash([12, 8])
        c.move_to(tx0 + 15, y); c.line_to(tx1 + 40, y); c.stroke(); c.set_dash([])
        text(c, tx1 + 50, y + 7, lab, 18, True, col)
    dim(tx1 + 30, min_y, bot, "", RED, left=False)

    tips = ["Tips",
            "- Sensor in the middle of the lid, pointing straight down, away from the walls.",
            "- Keep the sensor dry: mount it on top of the lid with the two 'eyes' through a hole.",
            "- If readings jump, put the sensor over a wide plastic pipe standing in the water.",
            "- For an outdoor tank, a waterproof JSN-SR04T works with the same code (it needs ~25 cm gap)."]
    for i, t in enumerate(tips):
        text(c, 60, 1015 + i * 30, t, 18 if i else 21, i == 0, BLACK if i == 0 else GREY)
    s.write_to_png(f"{OUT}/mister_tank_sensor_setup.png")


full(); sensor_steps(); tank_view()
print("done")
