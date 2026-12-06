"""
Man-down GUARD RECEIVER - parametric 3D model (CadQuery)
PCB2 (ESP32-WROOM-32E, CH340C, microSD, buzzer, LEDs, ACK) + LCD 16x2 with I2C backpack,
in a desk / wall unit. Every body is a separate non-overlapping solid (HFSS-safe).
Exports a named STEP assembly, a material map (JSON) and a GLB preview.

Axes: X = width, Y = depth (front edge at -Y), Z = up. Units: mm.
"""
import json, math, sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "."

# ------------------------------------------------------------------ parameters
OUT_W, OUT_L, CORNER_R, WALL = 104.0, 72.0, 8.0, 2.0
IN_W, IN_L, IN_R = OUT_W - 2 * WALL, OUT_L - 2 * WALL, CORNER_R - WALL
FLOOR, Z_SPLIT, Z_TOP, TOP_T = 2.0, 12.0, 32.0, 2.0
Z_PCB_BOT, PCB_T = 5.0, 1.6
ZT = Z_PCB_BOT + PCB_T                      # 6.6 main PCB top
PCB_W, PCB_L, PCB_R = 94.0, 62.0, 4.0
BOSS = [(sx * 45.0, sy * 29.0) for sx in (-1, 1) for sy in (-1, 1)]
BOSS_R = 2.5
# LCD 1602 module
LCD_C = (0.0, 12.0)                         # centre of the LCD PCB
LCD_PCB_Z0 = 21.4                           # LCD PCB 21.4..23.0, bezel 23.0..29.9
BP = dict(x0=-34.0, x1=8.0, y0=11.0, y1=30.0, z0=17.3, z1=18.9)   # I2C backpack PCB
ACK_XY, LEDR_XY, LEDG_XY, BUZ_XY = (-25.0, -20.0), (5.0, -18.0), (13.0, -18.0), (28.0, -20.0)

bodies = []


def add(name, wp, mat, rgb, tr=0.0):
    bodies.append([name, wp, mat, rgb, tr])


def rbox(w, l, h, r, x=0, y=0, z=0):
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
    v = cq.Vector(*p1) - cq.Vector(*p0)
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, v.Length, cq.Vector(*p0), v.normalized()))


def wire3d(pts, r):
    w = None
    for a, b in zip(pts[:-1], pts[1:]):
        seg = rod(a, b, r)
        w = seg if w is None else w.union(seg)
    for p in pts[1:-1]:
        w = w.union(cq.Workplane("XY").sphere(r).translate(p))
    return w


# ================================================================== ENCLOSURE
bot = rbox(OUT_W, OUT_L, Z_SPLIT, CORNER_R).faces("<Z").edges().fillet(2.0)
bot = bot.cut(rbox(IN_W, IN_L, Z_SPLIT, IN_R, z=FLOOR))
for (bx, by) in BOSS:
    bot = bot.union(cyl(BOSS_R, FLOOR - 0.1, Z_SPLIT, bx, by))
for (sx, sy) in [(-38, -24), (38, -24), (-38, 24), (38, 24)]:        # PCB standoffs
    bot = bot.union(cyl(2.2, FLOOR - 0.1, Z_PCB_BOT, sx, sy))
# wall-mount keyholes in the floor
for kx in (-30.0, 30.0):
    bot = bot.cut(cyl(3.0, -1, FLOOR + 0.1, kx, 18.0)).cut(box(kx - 1.5, kx + 1.5, 18.0, 24.0, -1, FLOOR + 0.1))
# -X wall: USB-C and microSD openings
USB_C = (3.0, ZT + 1.6)                     # (y, z) mouth centre
usb_cut = (cq.Workplane("YZ").center(*USB_C).slot2D(9.8, 3.9, 0).extrude(5)
           .translate((-OUT_W / 2 - 1, 0, 0)))
bot = bot.cut(usb_cut)
SD_Y = -16.6
bot = bot.cut(box(-OUT_W / 2 - 1, -IN_W / 2 + 0.5, SD_Y - 6.5, SD_Y + 6.5, ZT + 0.2, ZT + 2.6))
bot = bot.cut(cyl(3.5, ZT - 3, ZT + 3, -OUT_W / 2, SD_Y).intersect(box(-60, -IN_W / 2 + 0.5, -50, 50, ZT + 1.4, ZT + 4)))

# --- top cover
top = rbox(OUT_W, OUT_L, Z_TOP - Z_SPLIT, CORNER_R, z=Z_SPLIT).faces(">Z").edges().fillet(3.0)
top = top.cut(rbox(IN_W, IN_L, Z_TOP - TOP_T - Z_SPLIT + 0.01, IN_R, z=Z_SPLIT - 0.01))
for (bx, by) in BOSS:
    top = top.union(cyl(BOSS_R, Z_SPLIT, Z_TOP - TOP_T + 0.1, bx, by))
for sx in (-37.5, 37.5):                    # LCD mounting bosses
    for sy in (LCD_C[1] - 15.5, LCD_C[1] + 15.5):
        top = top.union(cyl(1.8, LCD_PCB_Z0 + 1.6, Z_TOP - TOP_T + 0.1, sx, sy))
# LCD window: through opening + recess for the lens
top = top.cut(cbox(LCD_C[0], LCD_C[1], 66.0, 17.0, Z_TOP - TOP_T - 1, 5))
top = top.cut(cbox(LCD_C[0], LCD_C[1], 74.0, 25.0, Z_TOP - 0.8, 2))
# ACK button recess + hole, LED pipe holes, buzzer grille
top = top.cut(cyl(8.6, Z_TOP - 1.0, Z_TOP + 1, *ACK_XY)).cut(cyl(3.0, Z_TOP - TOP_T - 1, Z_TOP + 1, *ACK_XY))
for p in (LEDR_XY, LEDG_XY):
    top = top.cut(cyl(1.55, Z_TOP - TOP_T - 1, Z_TOP + 1, *p))
for k in range(7):
    if k == 0:
        gx, gy = BUZ_XY
    else:
        a = math.radians(60 * k)
        gx, gy = BUZ_XY[0] + 3.0 * math.cos(a), BUZ_XY[1] + 3.0 * math.sin(a)
    top = top.cut(cyl(0.75, Z_TOP - TOP_T - 1, Z_TOP + 1, gx, gy))
try:
    lbl = (cq.Workplane("XY").workplane(offset=Z_TOP - 0.3).center(9.0, -29.5)
           .text("MAN-DOWN  GUARD", 3.6, 1.0, kind="bold", halign="center", valign="center"))
    top = top.cut(lbl)
    for txt, (tx, ty) in (("ACK", (-25.0, -31.0)), ("ALARM", (5.0, -13.5)), ("OK", (13.0, -13.5))):
        top = top.cut(cq.Workplane("XY").workplane(offset=Z_TOP - 0.3).center(tx, ty)
                      .text(txt, 2.4, 1.0, kind="bold", halign="center", valign="center"))
except Exception as e:
    print("labels skipped:", e)

# --- screws from below into the corner bosses
for i, (bx, by) in enumerate(BOSS):
    head = cyl(2.0, 0.05, 1.4, bx, by).cut(
        cq.Workplane("XY").polygon(6, 1.8).extrude(0.8).translate((bx, by, 0.05)))
    sc = head.union(cyl(1.1, 1.4, 20.0, bx, by))
    add(f"Screw_{i + 1}", sc, "steel", (170, 170, 175))
    bot = bot.cut(cyl(2.1, -0.1, 1.4, bx, by)).cut(cyl(1.1, -1, 30, bx, by))
    top = top.cut(cyl(1.1, -1, 20.0, bx, by))

add("Bottom_Shell", bot, "PC_case", (30, 30, 32))   # near-black for yellow/black contrast
add("Top_Cover", top, "PC_case", (255, 205, 0))   # safety yellow (ANSI/ISO 3864)
add("LCD_Lens", cbox(LCD_C[0], LCD_C[1], 74.0, 25.0, Z_TOP - 0.8, 0.8), "PC_clear", (170, 200, 220), 0.6)
for i, (fx, fy) in enumerate([(-40, -26), (40, -26), (-40, 26), (40, 26)]):
    add(f"Rubber_Foot_{i + 1}", cyl(4.0, -1.5, 0.0, fx, fy), "silicone", (20, 20, 20))

# ACK cap (big red mushroom) with plunger to the tact switch
ack = cyl(8.0, Z_TOP - 1.0 + 0.05, Z_TOP + 2.5, *ACK_XY).faces(">Z").edges().fillet(1.2)
ack = ack.union(cyl(2.5, ZT + 1.5, Z_TOP - 1.0 + 0.06, *ACK_XY))
add("ACK_Button_Cap", ack, "silicone", (210, 25, 25))
for nm, p, col in (("LightPipe_Red", LEDR_XY, (255, 90, 90)), ("LightPipe_Green", LEDG_XY, (90, 255, 120))):
    add(nm, cyl(1.5, ZT + 0.6, Z_TOP + 0.01, *p).union(cyl(2.0, Z_TOP, Z_TOP + 0.4, *p)), "PC_clear", col, 0.35)

# ================================================================== MAIN PCB (PCB2)
pcb = rbox(PCB_W, PCB_L, PCB_T, PCB_R, z=Z_PCB_BOT)
for (bx, by) in BOSS:
    pcb = pcb.cut(cyl(3.2, 0, 40, bx, by))
pcb = pcb.cut(box(40.0, 60.0, -9.6, 9.6, 0, 40))          # antenna keep-out cut-out
for (sx, sy) in [(-38, -24), (38, -24), (-38, 24), (38, 24)]:
    pcb = pcb.cut(cyl(1.1, 0, 40, sx, sy))
add("PCB2_Main", pcb, "FR4_epoxy", (20, 90, 160))

MOLD, MOLDC = "mold_compound", (25, 25, 28)

# U1 ESP32-WROOM-32E (antenna towards +X edge)
add("U1_WROOM32E_Module_PCB", box(21.5, 47.0, -9.0, 9.0, ZT, ZT + 0.8), "FR4_epoxy", (25, 60, 40))
zm = ZT + 0.8
add("U1_Shield", box(21.8, 40.1, -8.7, 8.7, zm, zm + 2.3), "copper", (205, 205, 210))
TT = 0.035
ant = box(40.1, 46.1, 6.8, 7.2, zm, zm + TT)                       # short to shield
ant = ant.union(box(40.5, 46.1, 4.8, 5.2, zm, zm + TT))            # feed (0.4 mm port gap)
ant = ant.union(box(45.7, 46.1, -8.2, 7.2, zm, zm + TT))           # radiating arm
ant = ant.union(box(42.0, 46.1, -8.2, -7.8, zm, zm + TT))          # tail
add("U1_Antenna_Cu", ant, "copper", (212, 175, 55))


def ic(name, cx, cy, dx, dy, dz, z=ZT, mat=MOLD, col=MOLDC, tr=0.0):
    add(name, cbox(cx, cy, dx, dy, z, dz), mat, col, tr)


ic("U2_CH340C", -26.0, 12.0, 9.9, 6.0, 1.75)
ic("Q1_MMBT3904", -26.0, 4.0, 2.9, 1.3, 1.1)
ic("Q2_MMBT3904", -26.0, 0.0, 2.9, 1.3, 1.1)
ic("U3_AMS1117", -18.0, -6.0, 6.5, 7.0, 1.8)
ic("U4_USBLC6", -35.0, 3.0, 2.9, 1.6, 1.1)
ic("Q3_S8050", 28.0, -12.0, 2.9, 1.3, 1.1)
ic("D1_1N4148W", 34.0, -12.0, 2.7, 1.6, 1.1)
ic("LED1_Red", *LEDR_XY, 1.6, 0.8, 0.6, mat="PC_clear", col=(230, 40, 40))
ic("LED2_Green", *LEDG_XY, 1.6, 0.8, 0.6, mat="PC_clear", col=(40, 220, 80))
add("BZ1_MLT8530", cbox(*BUZ_XY, 8.5, 8.5, ZT, 3.0).cut(cyl(1.0, ZT + 2.5, ZT + 3.1, *BUZ_XY)), MOLD, (20, 20, 20))
for nm, (sx, sy) in (("SW1_ACK_BOOT", ACK_XY), ("SW2_RESET", (-5.0, -10.0))):
    add(nm, cbox(sx, sy, 5.1, 5.1, ZT, 1.0).union(cyl(1.5, ZT + 1.0, ZT + 1.5, sx, sy)), MOLD, (40, 40, 45))

# J1 USB-C at the -X edge
usb = (cq.Workplane("YZ").center(*USB_C).slot2D(8.94, 3.2, 0).extrude(7.35).translate((-47.0, 0, 0)))
usb = usb.cut(cq.Workplane("YZ").center(*USB_C).slot2D(8.34, 2.6, 0).extrude(6.0).translate((-47.0, 0, 0)))
add("J1_USB_C_Shell", usb, "steel", (200, 200, 205))
add("J1_USB_C_Tongue", box(-46.6, -42.0, USB_C[0] - 3.3, USB_C[0] + 3.3, USB_C[1] - 0.35, USB_C[1] + 0.35),
    MOLD, (30, 30, 30))
# J2 microSD push-push (TF-01A), card slot facing -X
sd = box(-47.0, -32.5, SD_Y - 7.6, SD_Y + 7.6, ZT, ZT + 1.85).cut(box(-47.1, -33.5, SD_Y - 5.6, SD_Y + 5.6, ZT + 0.35, ZT + 1.5))
add("J2_microSD_TF01A", sd, "steel", (195, 195, 200))
add("microSD_Card", box(-46.0, -35.0, SD_Y - 5.5, SD_Y + 5.5, ZT + 0.5, ZT + 1.26), MOLD, (30, 60, 140))
# J3 1x4 female header for the LCD cable
J3 = (-40.0, 20.5)
pins_y = [J3[1] + (k - 1.5) * 2.54 for k in range(4)]
add("J3_Header_1x4", cbox(J3[0], J3[1], 2.5, 10.16, ZT, 8.5), MOLD, (20, 20, 20))

# --- passives (dropped automatically if they collide)
cand = [(-20, 12), (-20, 8), (-32, 9), (-30, -2), (-12, -6), (-12, -2), (-22, -12), (-8, 4), (-4, 8),
        (0, 0), (4, 4), (8, 8), (12, 0), (16, 4), (16, -4), (12, -8), (18, 12), (14, 16), (6, 14),
        (-2, 16), (-10, 18), (-16, 22), (20, -6), (36, -18), (36, -24), (20, -24), (-8, -18),
        (-14, -24), (-36, -2), (-18, 2)]
passives = []
for i, (px, py) in enumerate(cand):
    if i % 3 == 2:
        passives.append((f"C{i + 1}_0603", cbox(px, py, 1.6, 0.8, ZT, 0.8), (150, 120, 80)))
    elif i % 3 == 1:
        passives.append((f"C{i + 1}_0402", cbox(px, py, 1.0, 0.5, ZT, 0.5), (150, 120, 80)))
    else:
        passives.append((f"R{i + 1}_0402", cbox(px, py, 1.0, 0.5, ZT, 0.35), (20, 20, 20)))

# ================================================================== LCD 1602 + I2C BACKPACK
lx, ly = LCD_C
lcd_pcb = cbox(lx, ly, 80.0, 36.0, LCD_PCB_Z0, 1.6)
for sx in (-37.5, 37.5):
    for sy in (ly - 15.5, ly + 15.5):
        lcd_pcb = lcd_pcb.cut(cyl(1.5, 0, 40, sx, sy))
add("LCD_PCB", lcd_pcb, "FR4_epoxy", (20, 110, 60))
zb0 = LCD_PCB_Z0 + 1.6
bezel = cbox(lx, ly, 71.2, 26.4, zb0, 6.9).cut(cbox(lx, ly, 64.5, 14.5, zb0 + 6.4, 1))
add("LCD_Bezel", bezel, "steel", (40, 40, 45))
add("LCD_Glass", cbox(lx, ly, 64.5, 14.5, zb0 + 6.4, 0.5), "LCD_glass", (60, 110, 230), 0.1)
# 16-pin header spacer between backpack and LCD
add("LCD_Header_16p", box(-33.3, 7.4, ly + 15.5 - 1.25, ly + 15.5 + 1.25, BP["z1"], LCD_PCB_Z0), MOLD, (20, 20, 20))
add("I2C_Backpack_PCB", box(BP["x0"], BP["x1"], BP["y0"], BP["y1"], BP["z0"], BP["z1"]), "FR4_epoxy", (20, 70, 150))
add("I2C_PCF8574", cbox(-5.0, 22.0, 10.0, 4.0, BP["z0"] - 1.6, 1.6), MOLD, MOLDC)
pot = cbox(-24.0, 16.0, 6.5, 6.5, BP["z0"] - 4.0, 4.0).union(cyl(2.0, BP["z0"] - 4.5, BP["z0"] - 4.0, -24.0, 16.0))
add("I2C_Contrast_Pot", pot, "mold_compound", (40, 90, 200))
# backpack 4-pin male header (horizontal, towards -X) + cable to J3
zp = (BP["z0"] + BP["z1"]) / 2
for k, py in enumerate(pins_y):
    add(f"I2C_Pin_{k + 1}", box(-38.5, BP["x0"], py - 0.32, py + 0.32, zp - 0.32, zp + 0.32), "copper", (220, 190, 80))
wire_cols = [(25, 25, 25), (220, 30, 30), (240, 200, 30), (40, 160, 60)]   # GND VCC SDA SCL
for k, py in enumerate(pins_y):
    add(f"LCD_Cable_{['GND', 'VCC', 'SDA', 'SCL'][k]}",
        wire3d([(-38.5, py, zp), (-40.0, py, zp), (-40.0, py, ZT + 8.5)], 0.5), "copper", wire_cols[k])

# ================================================================== COLLISION CHECK
def bb_overlap(a, b):
    A, B = a.val().BoundingBox(), b.val().BoundingBox()
    return not (A.xmax <= B.xmin or B.xmax <= A.xmin or A.ymax <= B.ymin or
                B.ymax <= A.ymin or A.zmax <= B.zmin or B.zmax <= A.zmin)


def overlap_vol(a, b):
    if not bb_overlap(a, b):
        return 0.0
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return -1.0


for (nm, wp, col) in passives:
    clash = [b[0] for b in bodies if overlap_vol(wp, b[1]) > 1e-6]
    if clash:
        print(f"  drop {nm}: {clash}")
    else:
        add(nm, wp, "ceramic", col)

print("checking", len(bodies), "bodies ...")
bad = []
for i in range(len(bodies)):
    for j in range(i + 1, len(bodies)):
        v = overlap_vol(bodies[i][1], bodies[j][1])
        if v > 1e-6 or v < 0:
            bad.append((bodies[i][0], bodies[j][0], round(v, 4)))
print("OVERLAPS:", bad if bad else "none")
for b in bodies:
    if not b[1].val().isValid():
        print("INVALID:", b[0])

# ================================================================== EXPORT
assy = cq.Assembly(name="ManDown_Receiver")
mat_map = {}
for nm, wp, mat, rgb, tr in bodies:
    assy.add(wp, name=nm, color=cq.Color(rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, 1 - tr))
    mat_map[nm] = dict(material=mat, color=list(rgb), transparency=tr)
assy.save(f"{OUT}/receiver.step", exportType="STEP")
json.dump(mat_map, open(f"{OUT}/receiver_materials.json", "w"), indent=1)

import numpy as np, trimesh
scene = trimesh.Scene()
for nm, wp, mat, rgb, tr in bodies:
    vs, fs = wp.val().tessellate(0.05, 0.3)
    m = trimesh.Trimesh(np.array([v.toTuple() for v in vs]), np.array(fs), process=False)
    m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile([*rgb, int(255 * (1 - tr))], (len(fs), 1)))
    scene.add_geometry(m, node_name=nm, geom_name=nm)
scene.export(f"{OUT}/receiver.glb")
print("exported", len(bodies), "bodies")
