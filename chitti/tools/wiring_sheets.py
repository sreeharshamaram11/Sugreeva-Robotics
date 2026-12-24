import math, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch, Ellipse, Circle

RED, BLK, ORG, YEL, PUR = "#d62728", "#222222", "#ff7f0e", "#d4a500", "#8e44ad"
BLU, GRN, CYN, BRN, GRY, PNK = "#1f63c6", "#2e8b3a", "#0e9aa7", "#8b5a2b", "#888888", "#d6337a"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wiring_out") + os.sep   # pictures are written here
os.makedirs(OUT, exist_ok=True)

# ---------------- ESP32 pins (board pins-up, USB to the rear; bin row = VIN row) ----------------
def kpin(k): return -24.5 + 2.54 * k
BIN_X, OUT_X, PZ = 78.7, 101.6, 62
BIN = {n: (BIN_X, kpin(k), PZ) for k, n in enumerate(["VIN", "GNDb", "13", "12", "14", "27", "26", "25", "33", "32", "35", "34", "39", "36", "EN"])}
OUTR = {n: (OUT_X, kpin(k), PZ) for k, n in enumerate(["3V3", "GNDo", "15", "2", "4", "16", "17", "5", "18", "19", "21", "RX", "TX", "22", "23"])}

# ---------------- other nodes (x, y, z) mm, V6 CAD 22 Nov ----------------
BB5, BBG, BB3 = (-106, 6, 56), (-100, 6, 56), (-80, 22, 56)
def tbA(n):   # TB6612 A: power row x -111 (outer), control row x -95 (ASSUMED order, go by the printed labels)
    p = ["VM", "VCC", "GND", "AO1", "AO2", "BO2", "BO1", "GNDp"]; c = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GNDc"]
    return ((-111, 55.5 + 2.54 * p.index(n), PZ) if n in p else (-95, 55.5 + 2.54 * c.index(n), PZ))
def tbB(n):
    p = ["VM", "VCC", "GND", "AO1", "AO2", "BO2", "BO1", "GNDp"]; c = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GNDc"]
    return ((-88, 55.5 + 2.54 * p.index(n), PZ) if n in p else (-71.5, 55.5 + 2.54 * c.index(n), PZ))
N20L, N20R = (-68.5, 0, 32), (68.5, 0, 32)          # N20 6-pin plug on the encoder end, wires from the top
BOL, BOR = (-63.3, 102.9, 60), (63.3, 102.9, 60)      # BO motor tabs on top of the can
KWL = {"C": (-41, 107.5, 34), "NO": (-35, 107.5, 34)}; KWR = {"C": (41, 107.5, 34), "NO": (35, 107.5, 34)}
P0, P1 = (72.3, 36.0, PZ), (72.3, 38.5, PZ)           # PCF8574 header (bin side)
PCF = {"VCC": (74.6, 86, 54), "GND": (77.1, 86, 54), "SDA": (79.7, 86, 54), "SCL": (82.2, 86, 54)}
MPU = {"VCC": (100.4, 25.5, PZ), "GND": (102.9, 25.5, PZ), "SCL": (105.5, 25.5, PZ), "SDA": (108.0, 25.5, PZ)}
S3, SG = (110, -27, 56), (110, -23, 56)              # right-deck splices on ESP 3V3 / ESP GND (outer row)
F5, FG = (-6, 117.5, 42), (6, 117.5, 42)             # front splices (5 V, GND) in front of the pillar
TS = (0, 114, 46)                                     # sonar 4-pin plug (wires soldered at the HC-SR04)
TV = (30, 96, 50)                                     # servo 3-pin plug (SG90 own cable)
IRP = (83, 94, 63.8)                                  # IR receiver pins (G R Y) - 279: hangs under Top_cover_FR, window above
TCP = (-61, -27.5, 16)                                # TCRT jumper plug end
ESCS = (52, -104, 36)                                 # ESC thin signal lead (power end)
ESCM = (102, -56, 29)                                 # ESC motor end
CUP = (11, -42.5, 19.5)                               # cup wire slot (z 18-21)

# ---------------- corridors (checked in V6 with a tube, 22 Nov) ----------------
RAIL_Z = 18.0
def rail_L2R(yl=-11, yr=-11):     # left lane -> riser L -> rail on Cover_X -> riser R -> right lane
    return [(-65.3, yl, 44), (-65.3, -11, 44), (-65.3, -14, 30), (-66, -18.25, RAIL_Z), (66.5, -18.25, RAIL_Z), (66.5, -16.5, 31), (68, -11, 44), (68, yr, 44)]
R2L = [(66.5, -16.5, 31), (66.5, -18.25, RAIL_Z), (-66, -18.25, RAIL_Z), (-65.3, -14, 30), (-65.3, -11, 44)]
def lup(y): return [(-65.3, y, 44), (-65.3, y, 55)]          # left bin-side through holder
def rup(y, x=71.3): return [(68, y, 44), (x, y, 55)]          # right bin-side / ext holder
F_LEFT = [(-65.3, 86, 44), (-47, 86, 41), (-47, 95, 41), (-35, 104, 41), (-30, 107, 41.5), (-22, 117.5, 41.5)]
F_RIGHT = [(22, 117.5, 41.5), (30, 107, 41.5), (35, 104, 41), (47, 95, 41), (47, 86, 41), (60, 80, 43)]
SIDEPINS = [(60, 80, 43), (64, 84, 46), (65.3, 86.7, 55), (65.3, 88.5, 56), (106, 88.5, 56), (110, 80, 56)]
def outer_to(pin): return [(111, pin[1], 56), pin]
REAR_AROUND = [(104, -30, 56), (104, -38, 55), (72, -38, 55), (71.3, -31.3, 54), (68, -31, 44)]
def tb_lane(x_end, y_pin): return [(-65.3, 51.5, 55), (x_end, 51.5, 56), (x_end, y_pin, 58)]

def rev(p): return list(reversed(p))
def L3(p): return sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1))
def cut_len(path, ends):
    slack = 60 if any(k in ends for k in ("PP", "PB", "T-plug", "splice", "plug")) else 40
    return int(math.ceil((L3(path) + slack) / 10.0) * 10)
def use(c, wire):
    if "AWG" in wire or "cable" in wire or "lead" in wire or "N20" in wire: return "cut " + str(c)
    return "10 cm" if c <= 100 else "20 cm" if c <= 200 else "30 cm" if c <= 300 else "join 2 x 20 cm"

# ---------------- background ----------------
def background(ax, sheet):
    ax.set_aspect("equal"); ax.set_xlim(-140, 140); ax.set_ylim(-136, 140); ax.axis("off")
    pts = [(125 * math.cos(math.radians(a)), 125 * math.sin(math.radians(a))) for a in range(0, -181, -3)]
    pts += [(-125, 66)] + [(-65 + 60 * math.cos(math.radians(a)), 66 + 60 * math.sin(math.radians(a))) for a in range(180, 89, -5)]
    pts += [(65 + 60 * math.cos(math.radians(a)), 66 + 60 * math.sin(math.radians(a))) for a in range(90, -1, -5)] + [(125, 0)]
    ax.add_patch(Polygon(pts, closed=True, fc="#f4f4f2", ec="#555", lw=2, zorder=0))
    def box(x0, x1, y0, y1, label=None, fc="#e8e8e8", ec="#888", lw=1, ls="-", fs=7.5, tc="#333", z=1, la=None):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, ec=ec, lw=lw, ls=ls, zorder=z))
        if label:
            lx, ly = la if la else ((x0 + x1) / 2, (y0 + y1) / 2)
            ax.text(lx, ly, label, ha="center", va="center", fontsize=fs, color=tc, zorder=z + 0.5)
    for x0, x1, y0, y1 in ((-86.2, -75.8, -85, 70), (75.8, 86.2, -85, 70)):
        box(x0, x1, y0, y1, fc="#fff3c4", ec="#d8b84a", z=0.6)
    box(-75.8, 75.8, -23.2, -12.8, fc="#ffe9a8", ec="#c9a227", lw=1.3, z=0.65)
    ax.text(0, -26.5, "CROSS RAIL: clips on top of Cover_X (z 15.6-22)", ha="center", fontsize=7, color="#9a7d1a", zorder=0.7)
    box(-26.3, 26.3, -117.2, -86.8, "rear castor", fc="#ececec", ec="#aaa", fs=6.5, z=0.55, la=(0, -97))
    ax.add_patch(Ellipse((2, -57.7), 106.4, 96.9, fc="none", ec="#9db3cf", lw=1.2, ls="--", zorder=0.6))
    ax.text(2, -60, "blower cup", fontsize=7.5, color="#6f8db3", ha="center", zorder=0.7)
    box(-77.4, -1.6, 7.3, 68.2, None, fc="#e3f2e1", ec="#9cc69a", z=0.8); box(2.4, 77.4, 7.6, 68.2, None, fc="#e3f2e1", ec="#9cc69a", z=0.8)
    ax.text(0, 72, "cells + BMS plate (lanes run on its top, z 44)", fontsize=6.5, color="#5d8f5a", ha="center", zorder=0.9)
    box(-29.6, 29.6, 21, 41, "BMS", fc="#2f4b8a", ec="#1b2e57", tc="white", fs=7.5, z=1.0)
    box(-47.1, -36.9, -74.6, -29.0, "FUSE", fc="#fde7c8", ec="#c8873a", fs=6.5, z=1.2)
    box(-61, -36, -120, -93, "ROCKER", fc="#f3c6c6", ec="#b04040", fs=6.5, z=1.2)
    box(-74, -47, -107, -77, "DC jack", fc="#d9d9f3", ec="#5555aa", fs=6.5, z=1.1)
    box(-67.9, -54.1, -74.1, -43.0, "TCRT", fc="#eee" if sheet != 3 else "#d8f0f2", ec="#999", fs=6.5, z=1.0)
    ec_ = (78.8, -78.8); ev = (0.707, 0.707); en = (-0.707, 0.707)
    eq = [(ec_[0] + a * ev[0] + b * en[0], ec_[1] + a * ev[1] + b * en[1]) for a, b in ((-26.5, -3.4), (26.5, -3.4), (26.5, 3.4), (-26.5, 3.4))]
    ax.add_patch(Polygon(eq, fc="#cfe3f7", ec="#2c6fb3", lw=1.1, zorder=1.2)); ax.text(92, -95, "ESC", fontsize=7.5, color="#2c6fb3")
    box(-96, -68, -15, 15, None, fc="#eef4ff", ec="#8fa8d0", z=0.9); box(68, 96, -15, 15, None, fc="#eef4ff", ec="#8fa8d0", z=0.9)
    ax.text(-84, -11, "N20 L", fontsize=6.5, color="#4a6aa0", ha="center", zorder=1); ax.text(84, -11, "N20 R", fontsize=6.5, color="#4a6aa0", ha="center", zorder=1)
    for s in (-1, 1):
        ax.add_patch(Circle((s * 63.3, 102.9), 10.1, fc="#fff1c9", ec="#c99a2e", zorder=1.0))
        ax.text(s * 63.3, 102.9, "BO " + ("R" if s > 0 else "L"), fontsize=6.5, ha="center", va="center", color="#8a6a10", zorder=1.1)
        box(min(s * 25.5, s * 45.5), max(s * 25.5, s * 45.5), 108.1, 118.3, "KW11 " + ("R" if s > 0 else "L"), fc="#e0e0e0", ec="#666", fs=6, z=1.0)
    box(-24.8, 24.8, 85.2, 111.8, "servo pillar\n(SG90)", fc="#eceff4", ec="#8a93a6", fs=6.5, z=0.9)
    box(-23, 23, 118, 124, "HC-SR04 (turret, z 77+)", fc="#dbe9f7", ec="#5b7fae", fs=5.8, z=0.95)
    box(-121.5, -60, -52.4, 118, None, fc="none", ec="#7a7a7a", ls=(0, (6, 3)), lw=1.1, z=1.3)
    box(61, 115.4, -52.4, 89.4, None, fc="none", ec="#7a7a7a", ls=(0, (6, 3)), lw=1.1, z=1.3)
    ax.text(-91, -58, "LEFT DECK (top z 54)", fontsize=7.5, color="#555", ha="center", zorder=1.4)
    ax.text(88, -58, "RIGHT DECK (top z 54)", fontsize=7.5, color="#555", ha="center", zorder=1.4)
    box(-101, -80, -42, -30, "12 V bay", fc="#ffd6d6", ec="#c04040", fs=6.5, z=1.5)
    box(-113, -69.5, -24.4, -3.0, "BUCK", fc="#e1f0ff", ec="#4a7fb5", fs=7, z=1.5)
    box(-114.1, -68.7, 1.2, 35.6, "BREADBOARD\n5V | GND | 3V3", fc="#fffaf0", ec="#b59a5e", fs=6.5, z=1.5)
    box(-112, -94, 54, 75, "TB6612 A\nwheels", fc="#e8f6e8", ec="#4a9a4a", fs=6.5, z=1.5)
    box(-88.5, -70.5, 54, 75, "TB6612 B\nbrushes", fc="#e8f6e8", ec="#4a9a4a", fs=6.5, z=1.5)
    box(75.2, 90.7, 95.5, 114.5, "IR\n(under cover)", fc="#f7e8f0", ec="#b0507a", fs=6, z=1.5)
    box(-120.2, -114.3, -30, 84, None, fc="#fff3c4", ec="#d8b84a", z=1.45)
    box(76, 104.3, -32.5, 19.1, "ESP32\npins up\nUSB rear", fc="#263238", ec="#111", tc="white", fs=7.5, z=1.5)
    box(88.1, 108.2, 23.7, 39.3, "MPU6050", fc="#e6e0f5", ec="#6b55a8", fs=6.5, z=1.5)
    box(70.5, 86.3, 23.7, 71.7, "PCF8574\n(bumpers)", fc="#e0f0e8", ec="#4a8a6a", fs=6.5, z=1.5)
    box(-68.5, -64, -32.4, 113.1, None, fc="#ddd", ec="#999", z=1.45)
    box(70, 74.6, -31.3, 17.5, None, fc="#ddd", ec="#999", z=1.45)
    box(64, 68.9, 23.6, 88.0, None, fc="#ddd", ec="#999", z=1.45)
    box(61, 104.7, -50, -45, None, fc="#ddd", ec="#999", z=1.45)
    for n, p in list(BIN.items()) + list(OUTR.items()):
        ax.add_patch(Circle((p[0], p[1]), 0.75, fc="#ffd54f", ec="none", zorder=1.6))
    ax.annotate("FRONT", xy=(0, 133), ha="center", fontsize=11, fontweight="bold", color="#555")

def draw_wires(ax, W):
    for w in W:
        num, frm, to, wire, col, path, tag, ends = w[:8]
        xs = [p[0] for p in path]; ys = [p[1] for p in path]
        ax.plot(xs, ys, color=col, lw=2.4 if "16" in wire else 1.5, solid_capstyle="round", alpha=0.9, zorder=3)
        end = min((path[0], path[-1]), key=lambda p: math.dist(p[:2], tag))
        ax.plot([tag[0], end[0]], [tag[1], end[1]], color=col, lw=0.6, ls=":", zorder=3.2)
        ax.add_patch(Circle(tag, 3.3, fc="white", ec=col, lw=1.6, zorder=4))
        ax.text(tag[0], tag[1], str(num), ha="center", va="center", fontsize=7.2, fontweight="bold", color=col if col != YEL else "#8a6d00", zorder=5)

def nodes(ax, items):
    for p, lab, off in items:
        ax.add_patch(Circle((p[0], p[1]), 1.9, fc="#ffe066", ec="#333", lw=1.1, zorder=6))
        ax.text(p[0] + off[0], p[1] + off[1], lab, fontsize=7.5, fontweight="bold", zorder=7, bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.85))

def sheet(fname, title, subtitle, W, notes, nodes_list=(), sheetno=2, fs_table=8.6, extra=None):
    fig = plt.figure(figsize=(23, 13.5), dpi=100)
    ax = fig.add_axes([0.005, 0.02, 0.50, 0.93])
    background(ax, sheetno); draw_wires(ax, W); nodes(ax, nodes_list)
    if extra: extra(ax)
    ax.text(-138, -133, "Top view at real V6 positions (22 Nov). Lines = route corridors checked in CAD; number circles sit at the nearer end (dotted leader).", fontsize=8, color="#666")
    fig.text(0.515, 0.965, title, fontsize=19, fontweight="bold")
    fig.text(0.515, 0.94, subtitle, fontsize=11, color="#444")
    tb = fig.add_axes([0.515, 0.20, 0.475, 0.73]); tb.axis("off")
    rows = []
    for w in W:
        num, frm, to, wire, col, path, tag, ends = w[:8]; route = w[8] if len(w) > 8 else ""
        c = cut_len(path, ends); rows.append([str(num), frm, to, route, wire, str(c), use(c, wire)])
    T = tb.table(cellText=rows, colLabels=["#", "From", "To", "Route (holders)", "Wire", "Cut ~mm", "Use"], loc="upper center",
                 cellLoc="left", colLoc="left", colWidths=[0.035, 0.17, 0.17, 0.345, 0.095, 0.065, 0.11])
    T.auto_set_font_size(False); T.set_fontsize(fs_table); T.scale(1, 1.25)
    for (r, cc), cell in T.get_celld().items():
        cell.set_edgecolor("#ccc")
        if r == 0: cell.set_facecolor("#333"); cell.get_text().set_color("white"); cell.get_text().set_fontweight("bold")
        else:
            col = W[r - 1][4]
            if cc == 0: cell.get_text().set_color(col if col != YEL else "#8a6d00"); cell.get_text().set_fontweight("bold")
            if r % 2 == 0: cell.set_facecolor("#f7f7f7")
    nt = fig.add_axes([0.515, 0.005, 0.475, 0.19]); nt.axis("off")
    for i, (t_, c_) in enumerate(notes):
        nt.text(0.0, 0.96 - i * 0.105, t_, fontsize=9.2, color=c_, transform=nt.transAxes)
    fig.savefig(OUT + fname, dpi=100); plt.close(fig)
    return [(w[0], cut_len(w[5], w[7])) for w in W]


# ---- 22 Nov pm: wall routes + PCF via side-pins holder / right lane / rear holders ----
L_WALL = [(-117, 84, 55), (-112, 86, 55), (-112, 88, 50), (-112, 88, 20), (-114.5, 94.6, 16), (-93.6, 115.5, 16), (-40, 123.2, 16), (-22, 119.5, 30), (-12, 117.5, 40)]
XING = [(-12, 117.5, 40), (12, 117.5, 40)]
R_WALL = [(12, 117.5, 40), (24, 121, 28), (40, 123.2, 16), (93.6, 115.5, 16), (114.5, 94.6, 16), (121.6, 50, 16), (120, 42, 18), (120, 40, 50), (113, 36, 56), (111.5, 31, 56), (109.6, -10, 56)]
PCF_BASE = [(65.3, 86.7, 55), (65.3, 86.7, 44), (66, 72, 44), (68, 63.5, 42), (68, 48, 38), (68, 30, 38), (68, 12, 38), (68, -11, 44), (68, -31, 44), (66, -46, 46), (65.3, -48.7, 55), (66, -42, 56), (104, -40, 56), (109.6, -30, 56)]
def override(W, num, path, route, tag=None):
    for i, w in enumerate(W):
        if w[0] == num:
            W[i] = (w[0], w[1], w[2], w[3], w[4], path, tag if tag else w[6], w[7], route); return
    raise KeyError(num)

# =============================== SHEET 2: wheels + brushes ===============================
def drvA(pin, tbpin):
    return [BIN[pin], (74, BIN[pin][1], 58), (71.3, -11.3, 54), (68, -11.3, 44)] + R2L + [(-65.3, 51.5, 44)] + tb_lane(-95, tbA(tbpin)[1])[0:2] + [(-95, tbA(tbpin)[1], 58), tbA(tbpin)]
W2 = [
 (24, "ESP32 25", "TB6612 A  PWMA", "jumper", PUR, drvA("25", "PWMA"), (55, -6.7), "Dupont F > F", "drv-A holder > R lane > RAIL > L lane > bore y51 > TB lane"),
 (25, "ESP32 26", "TB6612 A  AIN1", "jumper", PUR, drvA("26", "AIN1"), (55, -13), "Dupont F > F", "same bundle as 24"),
 (26, "ESP32 27", "TB6612 A  AIN2", "jumper", PUR, drvA("27", "AIN2"), (48, -6.7), "Dupont F > F", "same bundle as 24"),
 (27, "ESP32 33", "TB6612 A  PWMB", "jumper", BLU, drvA("33", "PWMB"), (48, -13), "Dupont F > F", "same bundle as 24"),
 (28, "ESP32 14", "TB6612 A  BIN1", "jumper", BLU, drvA("14", "BIN1"), (41, -6.7), "Dupont F > F", "same bundle as 24"),
 (29, "ESP32 13", "TB6612 A  BIN2", "jumper", BLU, drvA("13", "BIN2"), (41, -13), "Dupont F > F", "same bundle as 24"),
 (30, "ESP32 12  (was 23)", "TB6612 B  PWMA (+PWMB link)", "jumper", PNK,
  [BIN["12"], (74, -16.9, 58), (71.3, -17.0, 54), (68, -17, 44)] + R2L + [(-65.3, 51.5, 44), (-65.3, 51.5, 55), (-71.5, 51.5, 56), tbB("PWMA")],
  (-58, 50), "Dupont F > F", "spare y-17 > RAIL > L lane > bore y51 > TB lane"),
 (31, "breadboard 3V3", "TB6612 A  VCC", "jumper", YEL, [BB3, (-80, 40, 56), (-80, 51.5, 56), (-113, 51.5, 56), (-113, 58, 58), tbA("VCC")], (-131, 58), "pin > Dupont F", "on deck, TB lane"),
 (32, "breadboard 3V3", "TB6612 A  STBY", "jumper", YEL, [BB3, (-81, 40, 56), (-81, 51.5, 56), (-95, 51.5, 56), tbA("STBY")], (-101, 45), "pin > Dupont F", "on deck, TB lane"),
 (33, "breadboard 3V3", "TB6612 B  STBY (+VCC, AIN1, BIN1 links)", "jumper", YEL, [BB3, (-76, 40, 56), (-73, 51.5, 56), tbB("STBY")], (-58, 64), "pin > Dupont F", "on deck"),
 (34, "TB6612 A  AO1", "N20 L  M1", "N20 cable", GRN, [tbA("AO1"), (-113, 63.1, 58), (-113, 51.5, 56), (-65.3, 51.5, 55), (-65.3, 51.5, 44), (-65.3, -6, 44), (-68.5, -6, 33), N20L], (-131, 66), "Dupont F > N20 plug", "TB lane > bore y51 > L lane"),
 (35, "TB6612 A  AO2", "N20 L  M2", "N20 cable", GRN, [tbA("AO2"), (-113.5, 65.7, 58), (-113.5, 51, 56), (-65.3, 51, 55), (-65.3, 51, 44), (-65.3, -6, 44), (-68.5, -6, 33), N20L], (-131, 73), "Dupont F > N20 plug", "same as 34"),
 (36, "TB6612 A  BO1", "N20 R  M1", "N20 cable + ext", GRN, [tbA("BO1"), (-114, 70.8, 58), (-114, 52, 56), (-65.3, 52, 55), (-65.3, 52, 44), (-65.3, -11, 44), (-65.3, -14, 30), (-66, -18.25, RAIL_Z), (66.5, -18.25, RAIL_Z), (66.5, -16.5, 31), (68.5, -6, 33), N20R], (-131, 80), "Dupont F > N20 plug", "TB lane > bore y51 > L lane > RAIL > riser R"),
 (37, "TB6612 A  BO2", "N20 R  M2", "N20 cable + ext", GRN, [tbA("BO2"), (-114.5, 68.2, 58), (-114.5, 52.5, 56), (-65.3, 52.5, 55), (-65.3, 52.5, 44), (-65.3, -11, 44), (-65.3, -14, 30), (-66, -18.25, RAIL_Z), (66.5, -18.25, RAIL_Z), (66.5, -16.5, 31), (68.5, -6, 33), N20R], (-131, 87), "Dupont F > N20 plug", "same as 36"),
 (38, "TB6612 B  AO1", "BO L  +", "22 AWG", ORG, [tbB("AO1"), (-90, 63.1, 58), (-90, 80, 56), (-70, 81, 56), (-66, 92, 58), BOL], (-100, 88), "Dupont F > solder", "front of the TB keys > can top"),
 (39, "TB6612 B  AO2", "BO L  -", "22 AWG", BRN, [tbB("AO2"), (-90.5, 65.7, 58), (-90.5, 81, 56), (-70, 82, 56), (-66, 93, 58), BOL], (-100, 95), "Dupont F > solder", "with 38 (twist)"),
 (40, "TB6612 B  BO1", "BO R  -  (swapped)", "22 AWG", ORG, [tbB("BO1"), (-91, 70.8, 58), (-91, 83, 56), (-66, 84, 56)] + lup(84)[::-1][1:] + F_LEFT + [(22, 117.5, 41.5)] + F_RIGHT[1:4] + [(49, 97, 58), BOR], (56, 112), "Dupont F > solder", "bore y84 > FRONT X > front-R > up by the R can"),
 (41, "TB6612 B  BO2", "BO R  +  (swapped)", "22 AWG", BRN, [tbB("BO2"), (-91.5, 68.2, 58), (-91.5, 84, 56), (-66, 85, 56)] + lup(85)[::-1][1:] + F_LEFT + [(22, 117.5, 41.5)] + F_RIGHT[1:4] + [(49.5, 97.5, 58), BOR], (66, 118), "Dupont F > solder", "with 40 (twist)"),
 (42, "breadboard 3V3", "N20 L  encoder VCC", "N20 cable", YEL, [BB3, (-72, 22, 56)] + lup(22)[::-1] + [(-65.3, -6, 44), (-68.5, -6, 33), N20L], (-58, 10), "pin > N20 plug", "bore y22 > L lane"),
 (43, "breadboard GND", "N20 L  encoder GND", "N20 cable", BLK, [BBG, (-72, 20, 56)] + lup(20)[::-1] + [(-65.3, -5, 44), (-68.5, -5, 33), N20L], (-58, 3), "pin > N20 plug", "bore y20 > L lane"),
 (44, "N20 L  encoder A", "ESP32 34", "N20 cable", CYN, [N20L, (-68.5, -6, 33), (-65.3, -14, 30), (-66, -18.25, RAIL_Z), (66.5, -18.25, RAIL_Z), (66.5, -16.5, 31), (68, -11, 44), (68, 2.2, 44), (71.3, 2.2, 55), BIN["34"]], (55, 6), "N20 plug > Dupont F", "RAIL > R lane > encoders holder y2"),
 (45, "splice S3 (ESP 3V3)", "N20 R  encoder VCC", "jumper", YEL, [S3] + REAR_AROUND + [(68, -6, 44), (68.5, -6, 33), N20R], (60, -36), "splice > N20 plug", "round ESP rear > spare y-31 > R lane"),
 (46, "splice SG (ESP GND)", "N20 R  encoder GND", "jumper", BLK, [SG] + REAR_AROUND + [(68, -5, 44), (68.5, -5, 33), N20R], (60, -43), "splice > N20 plug", "same as 45"),
 (47, "N20 R  encoder A", "ESP32 35", "N20 cable", CYN, [N20R, (68.5, -6, 33), (68, -6, 44), (68, 2.2, 44), (71.3, 2.2, 55), BIN["35"]], (55, 13), "N20 plug > Dupont F", "encoders holder y2"),
]
notes2 = [
 ("TB6612 B (brushes) gets 4 short solder links on its UNDERSIDE: AIN1+STBY+BIN1+VCC joined (one 3V3 wire, #33);", "#000"),
 ("   AIN2 and BIN2 to its GND pin (fixed direction);  PWMA to PWMB (one PWM wire, #30). Brushes then run one speed from GPIO 12.", "#000"),
 ("PIN CHANGE: brush PWM 23 -> 12 (bin row, goes with the wheel bundle; 23 would need a 41 cm run round the back). 12 is a boot pin,", "#b00000"),
 ("   but the TB6612 PWM input has its own pull-down, so it is LOW at reset = boots fine. Say if you want 23 back.", "#b00000"),
 ("BO R leads are swapped (#40/41) so the two brushes spin opposite and both sweep inward.  N20 encoder B: not used, tape it back.", "#333"),
 ("Each N20 keeps its own 6-pin plug at the motor (H2/H3): unplug to remove a pod, nothing cut.  ASSUMED: TB6612 pin order (use printed labels).", "#b06000"),
 ("Motor pairs 34/35, 36/37, 38/39, 40/41: twist each pair (less noise).  Cut ~mm = path + 40 (60 with a plug/splice), rounded up.", "#333"),
]
override(W2, 40, [tbB("BO1"), (-91, 70.8, 58), (-91, 83, 56), (-117, 83, 55)] + L_WALL[1:] + XING[1:] + [(30, 110, 45), (49, 97, 58), BOR], "deck front > L wall supports > FRONT X > over KW11 R")
override(W2, 41, [tbB("BO2"), (-91.5, 68.2, 58), (-91.5, 84, 56), (-117, 84, 55)] + L_WALL[1:] + XING[1:] + [(30.5, 110.5, 45), (49.5, 97.5, 58), BOR], "with 40 (twist)")
r2 = sheet("Chitti_wiring_sheet2_wheels_brushes.png", "CHITTI WIRING  -  SHEET 2:  WHEELS + SIDE BRUSHES",
           "TB6612 A (wheels) and B (brushes) on the left deck;  control from the ESP32 bin row;  N20 + BO motors", W2, notes2,
           [(N20L, "N20 L plug", (-14, 4)), (N20R, "N20 R plug", (3, 4)), (S3, "S3", (2, 2)), (SG, "SG", (2, -5))], 2, fs_table=8.4)

# =============================== SHEET 3: sensors + I2C ===============================
W3 = [
 (48, "ESP32 3V3 (wheel row)", "splice S3", "jumper", YEL, [OUTR["3V3"], (106, -24.5, 58), S3], (120, -30), "Dupont F > splice", "on deck, outer lane"),
 (49, "ESP32 GND (wheel row)", "splice SG", "jumper", BLK, [OUTR["GNDo"], (106, -22, 58), SG], (120, -20), "Dupont F > splice", "on deck, outer lane"),
 (50, "splice S3", "MPU6050 VCC", "jumper", YEL, [S3, (111, -27, 56), (111, 22, 56), MPU["VCC"]], (120, 14), "splice > Dupont F", "outer lane"),
 (51, "splice SG", "MPU6050 GND", "jumper", BLK, [SG, (112, -23, 56), (112, 22, 56), MPU["GND"]], (120, 21), "splice > Dupont F", "outer lane"),
 (52, "MPU6050 SDA", "ESP32 21", "jumper", BLU, [MPU["SDA"], (108, 20, 57), (106, 0.9, 57), OUTR["21"]], (120, 0), "Dupont F > F", "outer lane (short)"),
 (53, "MPU6050 SCL", "ESP32 22", "jumper", CYN, [MPU["SCL"], (106, 20, 57), (106, 8.5, 57), OUTR["22"]], (120, 7), "Dupont F > F", "outer lane (short)"),
 (54, "splice S3", "PCF8574  VCC", "jumper", YEL, [S3, (113, -27, 56), (113, 80, 56), (106, 89, 56), (74.6, 89, 56), PCF["VCC"]], (74, 96), "splice > Dupont F", "outer lane > front edge"),
 (55, "splice SG", "PCF8574  GND", "jumper", BLK, [SG, (113.5, -23, 56), (113.5, 80, 56), (106, 89.5, 56), (77.1, 89.5, 56), PCF["GND"]], (81, 96), "splice > Dupont F", "outer lane > front edge"),
 (56, "PCF8574  SDA", "ESP32 5", "jumper", BLU, [PCF["SDA"], (79.7, 88.5, 56), (106, 88.5, 56), (110, 80, 56)] + outer_to(OUTR["5"]), (120, -7), "Dupont F > F", "front edge > outer lane"),
 (57, "PCF8574  SCL", "ESP32 4", "jumper", CYN, [PCF["SCL"], (82.2, 88, 56), (106, 88, 56), (110, 80, 56)] + outer_to(OUTR["4"]), (120, -14), "Dupont F > F", "front edge > outer lane"),
 (58, "KW11 L  NO", "PCF8574  P0", "jumper", GRN, [KWL["NO"], (-30, 107, 41.5), (-22, 117.5, 41.5)] + F_RIGHT + [(66, 72, 44), (68, 70, 44), (68, 37.4, 44), (65.3, 37.4, 55), P0], (52, 34), "solder > Dupont F", "FRONT X > front-R > R lane > bumpers holder"),
 (59, "KW11 R  NO", "PCF8574  P1", "jumper", GRN, [KWR["NO"], (35, 104, 41)] + F_RIGHT[3:] + [(66, 72, 44), (68, 70, 44), (68, 38.5, 44), (65.3, 38.5, 55), P1], (52, 42), "solder > Dupont F", "front-R > R lane > bumpers holder"),
 (60, "KW11 L  C", "front GND splice FG", "jumper", BLK, [KWL["C"], (-30, 107, 41.5), (-22, 117.5, 41.5), FG], (-18, 128), "solder > splice", "front crossing"),
 (61, "KW11 R  C", "front GND splice FG", "jumper", BLK, [KWR["C"], (30, 107, 41.5), (22, 117.5, 41.5), FG], (18, 128), "solder > splice", "front crossing"),
 (62, "breadboard 3V3", "TCRT  VCC", "jumper", YEL, [BB3, (-72, 24, 56)] + lup(24)[::-1] + [(-65.3, -11, 44), (-65.3, -20, 26), (-64, -25, 21), TCP], (-50, -36), "pin > Dupont F", "bore y24 > L lane > riser L"),
 (63, "breadboard GND", "TCRT  GND", "jumper", BLK, [BBG, (-72, 18, 56)] + lup(18)[::-1] + [(-65, -11, 44), (-65, -20, 26), (-63.5, -25, 21), TCP], (-43, -36), "pin > Dupont F", "bore y18 > L lane > riser L"),
 (64, "TCRT  AO", "ESP32 36", "jumper", PUR, [TCP, (-64, -25, 21), (-66, -18.25, RAIL_Z), (66.5, -18.25, RAIL_Z), (66.5, -16.5, 31), (68, -11, 44), (68, 8.55, 44), (71.3, 8.55, 55), BIN["36"]], (55, 20), "Dupont F > F", "RAIL > R lane > cliff holder y8.5"),
 (65, "splice S3 (ESP 3V3)", "IR  R (VCC)", "jumper", YEL, [BB3, (-117, 23, 55), (-117, 80, 55), (-82, 80, 56), IRP], (-131, 92), "pin > Dupont F", "deck raceway > front of the TB keys"),
 (66, "splice SG (ESP GND)", "IR  G (GND)", "jumper", BLK, [BBG, (-117.5, 7, 55), (-117.5, 81, 55), (-80, 81, 56), IRP], (-131, 99), "pin > Dupont F", "deck raceway"),
 (67, "IR  Y (OUT)", "ESP32 18", "jumper", PNK, [IRP, (-70, 82, 56), (-65.3, 82, 55), (-65.3, 82, 44)] + F_LEFT + [(22, 117.5, 41.5)] + F_RIGHT + SIDEPINS[1:] + outer_to(OUTR["18"]), (120, -0.5 - 6), "Dupont F > F", "bore y82 > FRONT X > side-pins holder > outer lane"),
]
notes3 = [
 ("RIGHT-DECK SPLICES (new, cheap): S3 = one wire from ESP 3V3 split 4 ways (breadboard #23, MPU, PCF, N20 R encoder);", "#000"),
 ("   SG = ESP wheel-row GND split 4 ways. Solder + heat-shrink, tape flat on the deck by the outer lane. Saves 3 long runs.", "#000"),
 ("BUMPERS: PCF8574 P0 / P1 read LOW when pressed (its own weak pull-up).  C legs go to the front GND splice FG (sheet 4).", "#333"),
 ("ESP pins named for a DOIT-style 30-pin board pins-up, USB to the rear, VIN row on the bin side (as the deck holders were made).", "#b06000"),
 ("   CHECK your board: hold it pins-up, USB to the rear. If VIN is on the WHEEL side, tell me - the ESP end of the sheets mirrors.", "#b06000"),
 ("ASSUMED pin orders: MPU (VCC GND SCL SDA), PCF side pins (VCC GND SDA SCL), KW11 (C NO NC) - go by the printed labels.", "#b06000"),
 ("IR OUT (#67) is the longest signal (~45 cm): make it from wire + Dupont ends, or join 2 x 20 cm jumpers with heat-shrink.", "#333"),
]
override(W3, 54, [PCF["VCC"], (74.6, 88, 55)] + PCF_BASE + [S3], "side-pins hldr > R lane > rear hldr > rear wing")
override(W3, 55, [PCF["GND"], (77.1, 88, 55)] + PCF_BASE + [SG], "same as 54")
override(W3, 56, [PCF["SDA"], (79.7, 88, 55)] + PCF_BASE + [(109.6, -10, 56), (111, -6.7, 56), OUTR["5"]], "same as 54 > outer lane")
override(W3, 57, [PCF["SCL"], (82.2, 88, 55)] + PCF_BASE + [(109.6, -10, 56), (111, -14.3, 56), OUTR["4"]], "same as 54 > outer lane")
override(W3, 67, [IRP, (-82, 82, 56), (-117, 82, 55)] + L_WALL[1:] + XING[1:] + R_WALL[1:] + [(111, -4.2, 56), OUTR["18"]], "L wall > FRONT X > R wall > rise y42 > outer lane")
IR_R = [IRP, (95, 70, 60), (100, 48, 56), (111.5, 31, 56), (109.6, -10, 56)]
override(W3, 65, [S3, (111, -27, 56)] + rev(IR_R)[0:], "outer lane (O1, O2) > deck front of gyro > up to the cover", (120, 60))
override(W3, 66, [SG, (112, -23, 56)] + rev(IR_R)[0:], "same as 65", (120, 67))
override(W3, 67, IR_R + [(111, -4.2, 56), OUTR["18"]], "deck front of gyro > O2 > O1 > pin 18", (120, -0.5 - 6))
r3 = sheet("Chitti_wiring_sheet3_sensors.png", "CHITTI WIRING  -  SHEET 3:  SENSORS + I2C + BUMPERS",
           "MPU6050, PCF8574 (+ 2 bumper switches), TCRT cliff/strip sensor, IR receiver;  right-deck 3V3 / GND splices", W3, notes3,
           [(S3, "S3", (2, 2)), (SG, "SG", (2, -5)), (FG, "FG", (2, 3))], 3, fs_table=8.4)

# =============================== SHEET 4: turret, front power, blower ===============================
FPOW = [(-117, 6, 55), (-117, 84, 55), (-112, 88, 52), (-110, 85, 40), (-66, 85, 41)] + F_LEFT[1:]
W4 = [
 (68, "breadboard 5V", "front 5V splice F5", "22 AWG", ORG, [BB5] + FPOW + [F5], (-131, 106), "pin > splice", "raceway > drop front-left > FRONT X"),
 (69, "breadboard GND", "front GND splice FG", "22 AWG", BLK, [BBG, (-117.5, 6.5, 55), (-117.5, 84.5, 55), (-112.5, 88.5, 52), (-110.5, 85.5, 40), (-66, 85.5, 41)] + F_LEFT[1:] + [FG], (-131, 113), "pin > splice", "same as 68"),
 (70, "F5", "sonar VCC (plug TS)", "jumper", ORG, [F5, (-3, 116, 45), TS], (-14, 104), "splice > plug", "front of the pillar"),
 (71, "FG", "sonar GND (plug TS)", "jumper", BLK, [FG, (3, 116, 45), TS], (14, 104), "splice > plug", "front of the pillar"),
 (72, "ESP32 15", "sonar TRIG (plug TS)", "jumper", BLU, rev([TS, (0, 117.5, 41.5), (22, 117.5, 41.5)] + F_RIGHT[1:] + SIDEPINS[1:] + outer_to(OUTR["15"])), (-8, 92), "Dupont F > plug", "outer lane > side-pins holder > front-R"),
 (73, "sonar ECHO (plug TS)", "divider 1k / 2k (at TS)", "solder", PUR, [TS, (2, 113, 48)], (8, 92), "plug > solder", "1k in series, 2k to FG"),
 (74, "divider node", "ESP32 17", "jumper", PUR, [(2, 113, 48), (0, 117.5, 41.5), (22, 117.5, 41.5)] + F_RIGHT[1:] + SIDEPINS[1:] + outer_to(OUTR["17"]), (120, -12), "solder > Dupont F", "front-R > side-pins holder > outer lane"),
 (75, "F5", "servo red (plug TV) + 100 uF", "jumper", ORG, [F5, (-4, 117.5, 42), (22, 117.5, 41.5), (30, 107, 41.5), TV], (40, 106), "splice > plug", "front crossing > TV"),
 (76, "FG", "servo brown (plug TV)", "jumper", BLK, [FG, (24, 116.5, 41.5), (31, 106, 41.5), TV], (44, 100), "splice > plug", "front crossing > TV"),
 (77, "ESP32 19", "servo orange (plug TV)", "jumper", YEL, rev([TV, (47, 95, 41), (47, 86, 41), (60, 80, 43)] + SIDEPINS[1:] + outer_to(OUTR["19"])), (36, 88), "Dupont F > plug", "outer lane > side-pins holder"),
 (78, "ESC signal (white)", "ESP32 16", "ESC lead + jumper", CYN, [ESCS, (57, -99, 45), (95, -61, 45), (99, -52, 45), (102.7, -48.7, 55), (108, -44, 56), (111, -11.8, 56), OUTR["16"]], (120, -42), "ESC plug PE > Dupont F", "ESC top edge > rear holder 'ESC' > outer lane"),
 (79, "ESC motor wires (3)", "RS2205 (bullets)", "16 AWG lead", BLU, [ESCM, (92, -46, 20), (60, -40, 20), (30, -40, 18), CUP], (40, -33), "bullets", "floor level z20 > cup wire slot (z18-21)"),
]
notes4 = [
 ("FRONT SPLICES (in front of the servo pillar, below the lid): F5 = 5 V to sonar + servo (+ 100 uF across F5-FG);  FG = GND to sonar,", "#000"),
 ("   servo and both bumper C legs. Sonar stays soldered at the sensor; its 4-pin plug TS and the servo plug TV unplug for lid-off.", "#000"),
 ("Sonar ECHO is 5 V: 1k in series to GPIO 17, 2k from that node to FG (soldered at TS, heat-shrunk). TRIG goes straight to GPIO 15.", "#333"),
 ("ESC lead: only the white SIGNAL wire is used (#78). Red (BEC 5 V) and black: tape back - grounds are already common via the battery.", "#333"),
 ("ESC motor wires (#79, ~115 mm path): measure the ESC + RS2205 leads; if the two together are short, extend all 3 the same with 16 AWG.", "#b06000"),
 ("Turret wires leave the front through the right-deck 'side pins 4' holder (4 wires: TRIG, ECHO, servo, IR) - holder re-used.", "#333"),
 ("Servo plug TV: the SG90 3-pin plug onto a 3-pin male header; the 3 wires leave the header separately.", "#333"),
]
override(W4, 68, [BB5, (-117, 6, 55)] + L_WALL + [F5], "raceway > L wall supports > F3 clip")
override(W4, 69, [BBG, (-117.5, 6.5, 55), (-117.5, 84, 55)] + L_WALL[1:] + [FG], "raceway > L wall supports > F3 clip")
override(W4, 72, rev([TS, (0, 117.5, 41)] + XING[1:] + R_WALL[1:] + [(111, -19.4, 56), OUTR["15"]]), "F4 > R wall supports > rise y42 > outer lane")
override(W4, 74, [(2, 113, 48), (0, 117.5, 41)] + XING[1:] + R_WALL[1:] + [(111, -9.3, 56), OUTR["17"]], "F4 > R wall supports > rise y42 > outer lane")
override(W4, 77, rev([TV, (20, 112, 42)] + XING[1:] + R_WALL[1:] + [(111, -1.6, 56), OUTR["19"]]), "F4 > R wall supports > rise y42 > outer lane")
r4 = sheet("Chitti_wiring_sheet4_turret_blower.png", "CHITTI WIRING  -  SHEET 4:  TURRET, FRONT POWER, BLOWER SIGNAL",
           "HC-SR04 + SG90 (5 V from the breadboard via the front);  ESC signal + motor leads", W4, notes4,
           [(F5, "F5", (-9, 3)), (FG, "FG", (2, 3)), (TS, "TS", (-9, -4)), (TV, "TV", (2, 2)), ((2, 113, 48), "1k/2k", (3, -6))], 4, fs_table=8.8)

for r in (r2, r3, r4):
    print(r)
