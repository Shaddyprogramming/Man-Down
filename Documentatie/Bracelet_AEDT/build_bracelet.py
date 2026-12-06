"""
Man-down bracelet - parametric 3D model (CadQuery)
Builds every body as a separate, non-overlapping solid (HFSS-safe),
exports a named STEP assembly + material map + GLB preview.

Axes: X = across the arm (strap width), Y = along the strap, Z = up (out of the wrist).
Units: mm.
"""
import json, math, sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "."

# ------------------------------------------------------------------ parameters
OUT_W, OUT_L, CORNER_R, WALL = 36.0, 46.0, 6.0, 1.6     # enclosure outline
IN_W, IN_L, IN_R = OUT_W - 2 * WALL, OUT_L - 2 * WALL, CORNER_R - WALL
Z0 = 22.0            # enclosure bottom (skin side)
FLOOR = 1.5          # bottom floor thickness  -> 23.5
Z_SPLIT = 27.5       # bottom shell top
GASKET_T = 0.5       # -> top cover starts at 28.0
Z_TOP = 37.6         # top cover outer
TOP_T = 1.6          # -> inner top 36.0
PCB_T = 1.0
Z_PCB_BOT = 25.25
Z_PCB_TOP = Z_PCB_BOT + PCB_T          # 26.25
PCB_W, PCB_L, PCB_R = 31.0, 41.0, 4.0
BOSS = [(sx * 14.3, sy * 19.3) for sx in (-1, 1) for sy in (-1, 1)]
BOSS_R = 1.8
BAT = dict(x0=-10.0, x1=10.0, y0=-8.8, y1=21.2, z0=29.8, z1=35.8)   # 602030 LiPo, ~300 mAh
SENSOR_XY = (0.0, 4.0)
BAND_W, BAND_T = 22.0, 2.5
WRIST_W, WRIST_H, WRIST_R = 64.0, 44.0, 10.0   # inner band contour (wrist ~190 mm)

bodies = []   # (name, solid(cq.Workplane), material, rgb, transparency)


def add(name, wp, mat, rgb, tr=0.0):
    bodies.append([name, wp, mat, rgb, tr])


def rbox(w, l, h, r, x=0, y=0, z=0):
    """Rounded-corner box, bottom at z."""
    b = cq.Workplane("XY").box(w, l, h, centered=(True, True, False))
    if r > 0:
        b = b.edges("|Z").fillet(r)
    return b.translate((x, y, z))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cbox(cx, cy, dx, dy, z0, dz):
    return box(cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, z0, z0 + dz)


def cyl(r, z0, z1, x=0, y=0):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def rod(p0, p1, r):
    """Cylinder between two 3D points."""
    v = cq.Vector(*p1) - cq.Vector(*p0)
    s = cq.Solid.makeCylinder(r, v.Length, cq.Vector(*p0), v.normalized())
    return cq.Workplane("XY").add(s)


def wire3d(pts, r):
    w = None
    for a, b in zip(pts[:-1], pts[1:]):
        seg = rod(a, b, r)
        w = seg if w is None else w.union(seg)
    for p in pts[1:-1]:
        w = w.union(cq.Workplane("XY").sphere(r).translate(p))
    return w


def rrect_sketch_solid(w, h, r, length, plane="YZ", zc=0.0):
    """Rounded rectangle in YZ, extruded along X (centered)."""
    s = cq.Workplane(plane).rect(w, h).extrude(length / 2, both=True).edges("|X").fillet(r)
    return s.translate((0, 0, zc))


# ================================================================== ENCLOSURE
# --- bottom shell (skin side)
bot = rbox(OUT_W, OUT_L, Z_SPLIT - Z0, CORNER_R, z=Z0).faces("<Z").edges().fillet(1.2)
bot = bot.cut(rbox(IN_W, IN_L, Z_SPLIT - Z0, IN_R, z=Z0 + FLOOR))
for (bx, by) in BOSS:
    bot = bot.union(cyl(BOSS_R, Z0 + FLOOR - 0.1, Z_SPLIT, bx, by))
# sensor dome + window opening
dome = cyl(6.0, Z0 - 0.8, Z0 + 0.05, *SENSOR_XY).faces("<Z").edges().fillet(0.6)
bot = bot.union(dome)
bot = bot.cut(cyl(3.2, Z0 - 1.0, Z0 + FLOOR + 0.1, *SENSOR_XY))
# strap lugs with spring-bar holes
for s in (-1, 1):
    y0, y1 = (22.0, 28.5) if s > 0 else (-28.5, -22.0)
    lug = box(-BAND_W / 2, BAND_W / 2, y0, y1, Z0 - 0.5, Z0 + 4.0).edges("|X").fillet(1.2)
    bot = bot.union(lug)
    bar_hole = rod((-BAND_W / 2 - 1, s * 25.8, Z0 + 1.6), (BAND_W / 2 + 1, s * 25.8, Z0 + 1.6), 0.8)
    bot = bot.cut(bar_hole)
    add(f"SpringBar_{'N' if s > 0 else 'S'}", rod((-BAND_W / 2 + 0.6, s * 25.8, Z0 + 1.6),
        (BAND_W / 2 - 0.6, s * 25.8, Z0 + 1.6), 0.7), "steel", (190, 190, 195))
# side slot for the slide switch knob (-X wall)
bot = bot.cut(box(-OUT_W / 2 - 1, -IN_W / 2 + 0.3, 9.2, 10.8, 26.4, Z_SPLIT + 0.1))

# --- top cover
z_tc = Z_SPLIT + GASKET_T
top = rbox(OUT_W, OUT_L, Z_TOP - z_tc, CORNER_R, z=z_tc).faces(">Z").edges().fillet(2.5)
top = top.cut(rbox(IN_W, IN_L, (Z_TOP - TOP_T) - z_tc + 0.01, IN_R, z=z_tc - 0.01))
for (bx, by) in BOSS:
    top = top.union(cyl(BOSS_R, z_tc, Z_TOP - TOP_T + 0.1, bx, by))
ACK_XY, LEDR_XY, LEDG_XY, MIC_XY, BUZ_XY = (4.0, -18.0), (1.8, -10.2), (13.5, 6.5), (4.6, -12.6), (10.95, -12.95)
top = top.cut(cyl(1.6, Z_TOP - TOP_T - 1, Z_TOP + 1, *ACK_XY))
top = top.cut(cyl(0.95, Z_TOP - TOP_T - 1, Z_TOP + 1, *LEDR_XY))
top = top.cut(cyl(0.95, Z_TOP - TOP_T - 1, Z_TOP + 1, *LEDG_XY))
top = top.cut(cyl(0.45, Z_TOP - TOP_T - 1, Z_TOP + 1, *MIC_XY))
# buzzer grille, hex pattern
for k in range(7):
    if k == 0:
        gx, gy = BUZ_XY
    else:
        a = math.radians(60 * k)
        gx, gy = BUZ_XY[0] + 1.8 * math.cos(a), BUZ_XY[1] + 1.8 * math.sin(a)
    top = top.cut(cyl(0.5, Z_TOP - TOP_T - 1, Z_TOP + 1, gx, gy))
# shallow recessed ring around ACK button
top = top.cut(cyl(3.6, Z_TOP - 0.4, Z_TOP + 1, *ACK_XY))
# engraved label
try:
    lbl = (cq.Workplane("XY").workplane(offset=Z_TOP - 0.3)
           .center(0, 9.0).transformed(rotate=(0, 0, 90))
           .text("MAN-DOWN", 3.2, 1.0, kind="bold", halign="center", valign="center"))
    top = top.cut(lbl)
except Exception as e:      # no font available -> skip label
    print("label skipped:", e)

# --- gasket ring
gasket = rbox(OUT_W - 0.8, OUT_L - 0.8, GASKET_T, CORNER_R - 0.4, z=Z_SPLIT).cut(
    rbox(OUT_W - 2.4, OUT_L - 2.4, GASKET_T, CORNER_R - 1.2, z=Z_SPLIT))

# --- USB-C opening (+X wall), through shells and gasket
USB_C = (12.6, 27.85)   # (y, z) centre of receptacle mouth
usb_cut = (cq.Workplane("YZ").center(USB_C[0], USB_C[1]).slot2D(9.8, 3.9, 0)
           .extrude(4).translate((IN_W / 2 - 0.5, 0, 0)))
bot, top, gasket = bot.cut(usb_cut), top.cut(usb_cut), gasket.cut(usb_cut)

# --- screws (M1.6, from below)
screws = []
for i, (bx, by) in enumerate(BOSS):
    head = cyl(1.5, Z0 + 0.05, Z0 + 1.0, bx, by)
    head = head.cut(cq.Workplane("XY").polygon(6, 1.4).extrude(0.6).translate((bx, by, Z0 + 0.05)))
    shank = cyl(0.8, Z0 + 1.0, 33.0, bx, by)
    sc = head.union(shank)
    screws.append(sc)
    add(f"Screw_{i + 1}", sc, "steel", (170, 170, 175))
for sc in screws:
    hole = cyl(1.6, Z0 - 0.1, Z0 + 1.0, sc.val().Center().x, sc.val().Center().y)
for (bx, by) in BOSS:
    bot = bot.cut(cyl(1.6, Z0 - 0.1, Z0 + 1.0, bx, by)).cut(cyl(0.8, Z0, 34, bx, by))
    top = top.cut(cyl(0.8, Z0, 33.0, bx, by))
    gasket = gasket.cut(cyl(0.8, Z0, 34, bx, by))

add("Bottom_Shell", bot, "PC_case", (55, 58, 62))
add("Top_Cover", top, "PC_case", (240, 120, 20))
add("Gasket", gasket, "silicone", (30, 30, 30))
add("Sensor_Window", cyl(3.15, Z0 - 0.8, Z0 + FLOOR, *SENSOR_XY), "PC_clear", (120, 140, 160), 0.5)

# ACK cap (rubber) with plunger down to the tact switch
ack = cyl(3.0, Z_TOP - 0.4, Z_TOP + 0.9, *ACK_XY).faces(">Z").edges().fillet(0.5)
ack = ack.union(cyl(1.4, Z_PCB_TOP + 1.5, Z_TOP - 0.4 + 0.01, *ACK_XY))
add("ACK_Button_Cap", ack, "silicone", (200, 30, 30))

# light pipes
for nm, (lx, ly), col in (("LightPipe_Red", LEDR_XY, (255, 90, 90)), ("LightPipe_Green", LEDG_XY, (90, 255, 120))):
    lp = cyl(0.9, Z_PCB_TOP + 0.6, Z_TOP + 0.01, lx, ly).union(cyl(1.3, Z_TOP, Z_TOP + 0.3, lx, ly))
    top_cut_ring = cyl(1.3, Z_TOP, Z_TOP + 0.3, lx, ly)
    add(nm, lp, "PC_clear", col, 0.35)

# mic acoustic duct (silicone tube)
duct = cyl(1.2, Z_PCB_TOP + 1.0, Z_TOP - TOP_T, *MIC_XY).cut(cyl(0.5, 0, 50, *MIC_XY))
add("Mic_Duct", duct, "silicone", (40, 40, 40))

# ================================================================== PCB
pcb = rbox(PCB_W, PCB_L, PCB_T, PCB_R, z=Z_PCB_BOT)
for (bx, by) in BOSS:
    pcb = pcb.cut(cyl(2.4, 0, 40, bx, by))
# antenna keep-out: no PCB under the module antenna
MOD = dict(x0=-12.4, x1=0.8, y0=-20.5, y1=-3.9)
pcb = pcb.cut(box(MOD["x0"] - 0.6, MOD["x1"] + 0.6, -25, MOD["y0"] + 4.5, 0, 40))
add("PCB", pcb, "FR4_epoxy", (20, 110, 60))

zt = Z_PCB_TOP
# --- U1 ESP32-C3-MINI-1
add("U1_ESP32C3_Module_PCB", box(MOD["x0"], MOD["x1"], MOD["y0"], MOD["y1"], zt, zt + 0.8), "FR4_epoxy", (25, 60, 40))
zm = zt + 0.8
SHIELD = dict(x0=MOD["x0"] + 0.3, x1=MOD["x1"] - 0.3, y0=-15.6, y1=MOD["y1"] - 0.3)
add("U1_Shield", box(SHIELD["x0"], SHIELD["x1"], SHIELD["y0"], SHIELD["y1"], zm, zm + 1.5), "copper", (205, 205, 210))
# illustrative meander IFA on the module (Espressif does not publish the real trace)
TW, TT = 0.4, 0.035
segs = [((-0.3, -15.6), (-0.3, -19.6)),      # short to ground (shield)
        ((-1.5, -16.0), (-1.5, -19.6)),      # feed leg (0.4 mm gap to shield = port)
        ((-0.3, -19.6), (-3.0, -19.6))]
x, up = -3.0, True
while x > -10.6:
    y_a, y_b = (-19.6, -17.2) if up else (-17.2, -19.6)
    segs.append(((x, y_a), (x, y_b)))
    segs.append(((x, y_b), (x - 1.6, y_b)))
    x -= 1.6
    up = not up
ant = None
for (a, b) in segs:
    xa, xb = sorted([a[0], b[0]]); ya, yb = sorted([a[1], b[1]])
    sb = box(xa - TW / 2, xb + TW / 2, ya - TW / 2, yb + TW / 2, zm, zm + TT)
    ant = sb if ant is None else ant.union(sb)
# trim the feed leg so it stops 0.4 mm before the shield, and the short so it just touches
ant = ant.cut(box(-1.8, -1.2, -16.0, -15.0, zm - 1, zm + 1))
ant = ant.cut(box(-1, 1, SHIELD["y0"], -14, zm - 1, zm + 1))
add("U1_Antenna_Cu", ant, "copper", (212, 175, 55))

MOLD, MOLDC = "mold_compound", (25, 25, 28)


def ic(name, cx, cy, dx, dy, dz, z=zt, mat=MOLD, col=MOLDC, tr=0.0):
    add(name, cbox(cx, cy, dx, dy, z, dz), mat, col, tr)


ic("U2_MPU6500", -6.0, 6.0, 3.0, 3.0, 0.9)
ic("MK1_I2S_Mic", *MIC_XY, 4.0, 3.0, 1.0, mat="steel", col=(180, 180, 185))
ic("U4_MCP73831", 5.0, 12.0, 2.9, 1.6, 1.1)
ic("U5_ME6211_3V3", 5.0, 8.0, 2.9, 1.6, 1.1)
ic("U6_XC6206_1V8", -6.0, 1.5, 2.9, 1.3, 1.1)
ic("U7_USBLC6", 5.0, 16.0, 2.9, 1.6, 1.1)
ic("Q1_AO3401A", 5.0, 4.0, 2.9, 1.3, 1.1)
ic("D1_B5819W", 5.0, 0.6, 2.7, 1.6, 1.1)
ic("Q2_S8050", 12.5, -6.5, 2.9, 1.3, 1.1)
ic("D2_1N4148W", 12.5, -4.0, 2.7, 1.6, 1.1)
ic("LED1_Red", *LEDR_XY, 1.6, 0.8, 0.6, mat="PC_clear", col=(230, 40, 40))
ic("LED2_Green", *LEDG_XY, 1.6, 0.8, 0.6, mat="PC_clear", col=(40, 220, 80))

# buzzer MLT-8530 with sound hole
bz = cbox(*BUZ_XY, 8.5, 8.5, zt, 3.0).cut(cyl(1.0, zt + 2.5, zt + 3.1, *BUZ_XY))
add("BZ1_MLT8530", bz, MOLD, (20, 20, 20))

# tact switches TS-1187A
for nm, (sx, sy) in (("SW2_ACK_BOOT", ACK_XY), ("SW3_RESET", (-6.0, 17.0))):
    t = cbox(sx, sy, 5.1, 5.1, zt, 1.0).union(cyl(1.5, zt + 1.0, zt + 1.5, sx, sy))
    add(nm, t, MOLD, (40, 40, 45))

# slide switch MSK12C02 + knob through the wall
add("SW1_Slide_Body", box(-15.5, -12.9, 6.65, 13.35, zt, zt + 1.4), "steel", (175, 175, 180))
add("SW1_Slide_Knob", box(-18.4, -15.5, 9.4, 10.6, 26.6, 27.3), MOLD, (20, 20, 20))

# USB-C receptacle (shell + tongue)
usb_shell = (cq.Workplane("YZ").center(*USB_C).slot2D(8.94, 3.2, 0).extrude(7.35)
             .translate((8.15, 0, 0)))
usb_shell = usb_shell.cut(cq.Workplane("YZ").center(*USB_C).slot2D(8.34, 2.6, 0).extrude(6.0)
                          .translate((9.5, 0, 0)))
add("J1_USB_C_Shell", usb_shell, "steel", (200, 200, 205))
add("J1_USB_C_Tongue", box(10.0, 14.6, USB_C[0] - 3.3, USB_C[0] + 3.3, USB_C[1] - 0.35, USB_C[1] + 0.35),
    MOLD, (30, 30, 30))

# JST-PH battery connector (mouth facing -Y)
jst = box(10.8, 15.3, -2.0, 4.0, zt, zt + 4.75).cut(box(11.4, 14.7, -2.1, 1.0, 27.0, 30.0))
add("J2_JST_PH", jst, "PA66", (235, 225, 200))

# --- bottom side: MAX30102
add("U3_MAX30102", cbox(*SENSOR_XY, 5.6, 3.3, Z_PCB_BOT - 1.55, 1.55), MOLD, (15, 15, 15))

# --- battery + leads
bat = box(BAT["x0"], BAT["x1"], BAT["y0"], BAT["y1"], BAT["z0"], BAT["z1"]).edges().fillet(1.0)
add("Battery_LiPo_602030", bat, "aluminum", (190, 195, 200))
w_red = wire3d([(6.0, -8.8, 33.2), (6.0, -10.0, 33.2), (12.05, -10.0, 33.2), (12.05, -3.5, 29.0), (12.05, -0.5, 28.6)], 0.45)
w_blk = wire3d([(7.5, -8.8, 31.6), (7.5, -10.0, 31.6), (14.05, -10.0, 31.6), (14.05, -3.5, 29.0), (14.05, -0.5, 28.6)], 0.45)
add("Battery_Lead_Red", w_red, "copper", (220, 30, 30))
add("Battery_Lead_Black", w_blk, "copper", (25, 25, 25))

# --- passives (dropped automatically if they collide)
CER = "ceramic"
cand_top = [(-8.6, 6.0), (-3.4, 6.0), (-6.0, 8.6), (-8.8, 1.5), (-3.2, 1.5), (2.4, 12.0), (2.4, 8.0),
            (2.4, 4.0), (2.4, 16.0), (7.6, 4.0), (7.6, 8.0), (0.0, -1.0), (-2.0, 9.5), (-10.0, 10.0),
            (-10.0, 13.0), (-2.0, 15.0), (-2.0, 19.0), (1.5, 19.5), (2.6, -6.0), (4.6, -6.0),
            (-9.0, -1.5), (-12.0, 4.0), (8.0, -2.0), (-4.0, 12.5), (0.0, 3.0)]
cand_bot = [(-4.6, 4.0), (4.6, 4.0), (0.0, 7.2), (0.0, 0.8)]
passives = []
for i, (px, py) in enumerate(cand_top):
    if i % 3 == 2:
        passives.append((f"C{i + 1}_0603", cbox(px, py, 1.6, 0.8, zt, 0.8), (150, 120, 80)))
    elif i % 3 == 1:
        passives.append((f"C{i + 1}_0402", cbox(px, py, 1.0, 0.5, zt, 0.5), (150, 120, 80)))
    else:
        passives.append((f"R{i + 1}_0402", cbox(px, py, 1.0, 0.5, zt, 0.35), (20, 20, 20)))
for j, (px, py) in enumerate(cand_bot):
    passives.append((f"C{40 + j}_0402_bot", cbox(px, py, 1.0, 0.5, Z_PCB_BOT - 0.5, 0.5), (150, 120, 80)))

# ================================================================== STRAP + WRIST
half = [(25.0, 22.2), (29.0, 19.0), (31.2, 12.0), (31.5, 2.0), (30.0, -8.0),
        (25.0, -17.5), (16.0, -23.5), (6.0, -25.0)]
path_pts = half + [(0.0, -25.2)] + [(-y, z) for (y, z) in reversed(half)]
path = cq.Workplane("YZ").spline(path_pts, includeCurrent=False)
p0 = cq.Vector(0, *path_pts[0])
tan0 = path.val().tangentAt(0)
prof = cq.Workplane(cq.Plane(origin=p0, xDir=(1, 0, 0), normal=tan0)).rect(BAND_W, BAND_T)
band = prof.sweep(path, isFrenet=True)
band = band.cut(bot)   # strap ends disappear into the lugs
for b in bodies:
    if b[0].startswith("SpringBar"):
        band = band.cut(b[1])
for hy in (-12.0, -8.0, -4.0, 0.0):
    band = band.cut(cyl(1.2, -32, -18, 0, hy))
add("Strap_TPU", band, "TPU", (28, 28, 30))
zb = -26.5                            # just below the strap outer surface
buckle = box(-13.5, 13.5, 4.0, 14.0, zb - 1.5, zb).cut(box(-11.5, 11.5, 6.0, 12.0, zb - 2, zb + 1))
add("Buckle_Frame", buckle, "steel", (200, 200, 205))
add("Buckle_Tongue", rod((0, 12.0, zb - 0.75), (0, 6.0, zb - 0.75), 0.6), "steel", (200, 200, 205))
add("Strap_Keeper", box(-12.5, 12.5, -18.0, -15.0, zb - 1.2, zb).cut(box(-11.0, 11.0, -19, -14, zb - 0.6, zb + 1)),
    "TPU", (40, 40, 42))

wrist = cq.Workplane("YZ").ellipse(29.0, 22.0).extrude(45, both=True).translate((0, 0, -1.0))
add("Wrist_Phantom", wrist, "wrist_tissue", (232, 190, 160), 0.6)

# ================================================================== COLLISION CHECK
def vol(wp):
    try:
        return wp.val().Volume()
    except Exception:
        return 0.0


def bb_overlap(a, b, tol=0.0):
    A, B = a.val().BoundingBox(), b.val().BoundingBox()
    return not (A.xmax <= B.xmin + tol or B.xmax <= A.xmin + tol or A.ymax <= B.ymin + tol or
                B.ymax <= A.ymin + tol or A.zmax <= B.zmin + tol or B.zmax <= A.zmin + tol)


def overlap_vol(a, b):
    if not bb_overlap(a, b):
        return 0.0
    try:
        return vol(a.intersect(b))
    except Exception:
        return -1.0


# passives: keep only the ones that collide with nothing
for (nm, wp, col) in passives:
    clash = [b[0] for b in bodies if overlap_vol(wp, b[1]) > 1e-6]
    if clash:
        print(f"  drop {nm}: clashes {clash}")
    else:
        add(nm, wp, CER, col)

print("checking", len(bodies), "bodies ...")
bad = []
for i in range(len(bodies)):
    for j in range(i + 1, len(bodies)):
        v = overlap_vol(bodies[i][1], bodies[j][1])
        if v > 1e-6 or v < 0:
            bad.append((bodies[i][0], bodies[j][0], round(v, 5)))
print("OVERLAPS:", bad if bad else "none")
for b in bodies:
    if not b[1].val().isValid():
        print("INVALID:", b[0])

# ================================================================== EXPORT
assy = cq.Assembly(name="ManDown_Bracelet")
mat_map = {}
for nm, wp, mat, rgb, tr in bodies:
    assy.add(wp, name=nm, color=cq.Color(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, 1 - tr))
    mat_map[nm] = dict(material=mat, color=list(rgb), transparency=tr)
assy.save(f"{OUT}/bracelet.step", exportType="STEP")
json.dump(mat_map, open(f"{OUT}/bracelet_materials.json", "w"), indent=1)

# GLB preview
import numpy as np, trimesh
scene = trimesh.Scene()
for nm, wp, mat, rgb, tr in bodies:
    vs, fs = wp.val().tessellate(0.05, 0.3)
    m = trimesh.Trimesh(np.array([v.toTuple() for v in vs]), np.array(fs), process=False)
    a = int(255 * (1 - tr))
    m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile([*rgb, a], (len(fs), 1)))
    scene.add_geometry(m, node_name=nm, geom_name=nm)
scene.export(f"{OUT}/bracelet.glb")
print("exported", len(bodies), "bodies")
