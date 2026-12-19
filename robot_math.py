"""
robot_math.py — ตัวคำนวณคณิตศาสตร์หุ่นยนต์อัตโนมัติ + ภาพ 3 มิติแบบเมทริกซ์
(จากสไลด์หลักสูตร RCV "หลักการควบคุมระบบขับเคลื่อนหุ่นยนต์เก็บกู้วัตถุระเบิด" หน้า 71–99)

หัวข้อ: Pose · Translation Vector · Rotation / Transformation Matrix 2 มิติ · TF2 Chain 3 มิติ
· Euler / Quaternion · Static / Dynamic Transform · Differential Kinematics + Odometry
· Mecanum Kinematics · Encoder → rad/s · PID

กรอกค่าแล้วผลคำนวณขึ้นทันที แสดงทีละขั้น และวาดเฟรมพิกัดเป็น 3 มิติ
สีของคอลัมน์ในเมทริกซ์ = สีของแกนในภาพ (แดง = x, เขียว = y, น้ำเงิน = z, ส้ม = ตำแหน่ง)
จึงเห็นว่า "คอลัมน์ของเมทริกซ์ก็คือแกนของเฟรมลูก"

รัน:  python robot_math.py            (หน้าต่าง)
      python robot_math.py --check    (ตรวจตัวอย่างจากสไลด์ทุกข้อ แล้วพิมพ์ผล)
"""
import inspect
import math
import sys
import tkinter as tk
from tkinter import ttk

import appbase
import i18n
from i18n import tr
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
MONO = ("Consolas", 10)
RED, GREEN, BLUE, ORANGE, GREY, PURPLE = "#d1242f", "#1a7f37", "#0969da", "#bc4c00", "#6e7781", "#8250df"
AXIS = (RED, GREEN, BLUE)


# ======================================================================== คณิตศาสตร์ (ไม่มี UI)
def rad(d):
    return d * math.pi / 180.0


def deg(r):
    return r * 180.0 / math.pi


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]


def matvec(A, v):
    return [sum(A[i][k] * v[k] for k in range(len(v))) for i in range(len(A))]


def rot2(th):
    c, s = math.cos(th), math.sin(th)
    return [[c, -s], [s, c]]


def tf2(th, tx, ty):
    """Transformation Matrix 2 มิติ (3×3) = Rotation + Translation"""
    c, s = math.cos(th), math.sin(th)
    return [[c, -s, tx], [s, c, ty], [0.0, 0.0, 1.0]]


def rotx(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def roty(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def tf3(R=None, t=(0, 0, 0)):
    """Transformation Matrix 3 มิติ (4×4)"""
    R = R or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    return [list(R[0]) + [t[0]], list(R[1]) + [t[1]], list(R[2]) + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def euler_R(roll, pitch, yaw):
    """R = Rz(ψ) · Ry(θ) · Rx(φ)"""
    return matmul(matmul(rotz(yaw), roty(pitch)), rotx(roll))


def euler_quat(roll, pitch, yaw):
    """Euler → Quaternion (w, x, y, z) ตามสูตรในสไลด์หน้า 80"""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def quat_R(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def diff_forward(wl, wr, r, L):
    """ล้อ → การเคลื่อนที่: v = (vR + vL)/2, ω = (vR − vL)/L"""
    vl, vr = wl * r, wr * r
    return (vr + vl) / 2, (vr - vl) / L


def diff_inverse(v, w, r, L):
    """การเคลื่อนที่ → ล้อ: vL = v − ωL/2, vR = v + ωL/2, ω = v/r"""
    return (v - w * L / 2) / r, (v + w * L / 2) / r


def odometry(v, w, dt, n, x=0.0, y=0.0, th=0.0):
    """อัปเดตตำแหน่งแบบ midpoint: Δx = v cos(θ + ωΔt/2) Δt ..."""
    poses = [(x, y, th)]
    for _ in range(int(n)):
        x += v * math.cos(th + w * dt / 2) * dt
        y += v * math.sin(th + w * dt / 2) * dt
        th += w * dt
        poses.append((x, y, th))
    return poses


def mecanum_inverse(vx, vy, wz, r, lx, ly):
    """[ωFL, ωFR, ωRL, ωRR] = 1/r · M · [vx, vy, ωz]"""
    k = lx + ly
    return [(vx - vy - k * wz) / r, (vx + vy + k * wz) / r, (vx + vy - k * wz) / r, (vx - vy + k * wz) / r]


def mecanum_forward(ws, r, lx, ly):
    fl, fr, rl, rr = ws
    return (r / 4 * (fl + fr + rl + rr), r / 4 * (-fl + fr + rl - rr), r / (4 * (lx + ly)) * (-fl + fr - rl + rr))


def encoder_speed(pulses, window_ms, ppr, gear):
    """จำนวนพัลส์ในช่วงเวลา → rpm และ rad/s ของล้อ (หลังเกียร์)"""
    rpm = pulses * (1000.0 / window_ms) * 60.0 / (ppr * gear)
    return rpm, rpm * 2 * math.pi / 60


# โมเดลมอเตอร์สำหรับ PID: ปรับให้ตรงกับผลจริงในสไลด์หน้า 98–99
#   Kp=28 → ~7.74 rad/s, PWM ~63 · Kp=32 → เริ่มแกว่ง · Kp=26 Ki=12 Kd=0.2 → ~9.92 rad/s
PLANT_K = 0.1223        # rad/s ต่อหน่วย PWM (ความเร็วคงตัว)
PLANT_TAU = 0.10        # ค่าคงที่เวลาของมอเตอร์ (s)


def pid_sim(kp, ki, kd, target, T=15.0, dt=0.1, ppr=11, gear=35, settle=6.0):
    """จำลองลูป PID ทุก 100 ms แบบโค้ดในสไลด์: นับพัลส์ → rad/s → PID → PWM (0–255)"""
    w = integ = acc = 0.0
    prev = None
    u = 0.0
    rows = []
    for k in range(int(round(T / dt))):
        pulses = 0.0
        for _ in range(40):
            h = dt / 40
            w += h / PLANT_TAU * (PLANT_K * u - w)
            pulses += w / (2 * math.pi) * ppr * gear * h
        acc += pulses
        n = int(acc)
        acc -= n
        meas = encoder_speed(n, dt * 1000, ppr, gear)[1]
        e = target - meas
        integ += e * dt
        de = 0.0 if prev is None else (e - prev) / dt
        prev = e
        u = max(0.0, min(255.0, kp * e + ki * integ + kd * de))
        rows.append(((k + 1) * dt, meas, u, e))
    tail = [r for r in rows if r[0] > settle] or rows
    sp = [r[1] for r in tail]
    stats = {"avg": sum(sp) / len(sp), "min": min(sp), "max": max(sp),
             "pwm": sum(r[2] for r in tail) / len(tail)}
    stats["err"] = target - stats["avg"]
    stats["osc"] = stats["max"] - stats["min"] > max(1.5, 0.15 * abs(target))
    return rows, stats


# ======================================================================== ตัวช่วยแสดงผล
def f3(x):
    return f"{x:.3f}".replace("-0.000", "0.000")


def f2(x):
    return f"{x:.2f}".replace("-0.00", "0.00")


def mat_lines(M, fmt=f3):
    cells = [[fmt(v) for v in row] for row in M]
    w = max(len(c) for row in cells for c in row)
    return ["[ " + "  ".join(c.rjust(w) for c in row) + " ]" for row in cells]


def side_by_side(*blocks, gap="  "):
    """วางเมทริกซ์/ข้อความหลายก้อนเรียงกันในแนวนอน (ก้อนละ list ของบรรทัด) จัดกลางแนวตั้ง"""
    h = max(len(b) for b in blocks)
    out = [""] * h
    for b in blocks:
        w = max((len(s) for s in b), default=0)
        top = (h - len(b)) // 2
        for i in range(h):
            j = i - top
            out[i] += (b[j] if 0 <= j < len(b) else "").ljust(w) + gap
    return [s.rstrip() for s in out]


class Out:
    """สะสมผลลัพธ์: ข้อความทีละขั้น, ฉาก 3 มิติ, การ์ดเมทริกซ์"""

    def __init__(self):
        self.text, self.scene, self.cards = [], [], []
        self.plot = None
        self.anim = None
        self.view = (-55.0, 38.0)
        self.values = {}

    def animate(self, **start):
        """เปิดภาพเคลื่อนไหวแบบค่อย ๆ เปลี่ยนค่า: ค่าที่ระบุเริ่มจาก start แล้วไล่ไปถึงค่าที่ผู้ใช้กรอก
        ระหว่างเล่น ฟังก์ชันของเมนูได้ v["_s"] = 0 → 1 (สัดส่วนของภาพเคลื่อนไหว) ด้วย"""
        self.anim = "sweep"
        self.sweep = start

    def h(self, s):
        self.text.append((s, "h"))

    def p(self, s=""):
        self.text.append((s, None))

    def m(self, lines):
        for s in (lines if isinstance(lines, list) else [lines]):
            self.text.append((s, "m"))

    def ok(self, s):
        self.text.append((s, "ok"))

    def warn(self, s):
        self.text.append((s, "warn"))

    def card(self, title, M, kind="tf"):
        self.cards.append((title, M, kind))

    # ---- ฉาก
    def frame(self, T, name, size=0.6, thin=False):
        self.scene.append(("frame", T, name, size, thin))

    def robot(self, T, color="#57606a", size=(0.5, 0.36, 0.16), wheels="diff", spin=0.0):
        self.scene.append(("robot", T, color, size, wheels, spin))

    def point(self, p, color, label=""):
        self.scene.append(("point", p, color, label))

    def arrow(self, a, b, color, label="", dash=False, width=3):
        self.scene.append(("arrow", a, b, color, label, dash, width))

    def path(self, pts, color, dash=False):
        self.scene.append(("path", pts, color, dash))

    def person(self, p, label=""):
        self.scene.append(("person", p, label))

    def ring(self, R, axis, color, radius=0.9, label=""):
        self.scene.append(("ring", R, axis, color, radius, label))

    def wheel3d(self, center, r, w, phase, color, axis="y", marks=8):
        self.scene.append(("wheel", center, r, w, phase, color, axis, marks))


def apply_T(T, p):
    v = matvec(T, [p[0], p[1], p[2], 1.0])
    return v[0], v[1], v[2]


def T_of2(th, x, y):
    return tf3(rotz(th), (x, y, 0.0))


def slide_check(out, ok, got, slide_txt, page):
    if ok:
        out.ok(f"✔ ตรงกับสไลด์หน้า {page}: {slide_txt}")
    else:
        out.p(f"(ค่าตัวอย่างในสไลด์หน้า {page}: {slide_txt})")


def near(a, b, tol=0.006):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


# ======================================================================== เมนู
# แต่ละเมนู = ฟังก์ชันเดียว ชื่อ calc_<key>(o, v)
#   o = Out (ที่เขียนผลทีละขั้น + สิ่งที่วาดในภาพ 3 มิติ), v = dict ของค่าที่ผู้ใช้กรอก
# ชื่อเมนู กลุ่ม หน้าสไลด์ และช่องกรอก ประกาศไว้ด้วย @menu(...) เหนือฟังก์ชันนั้นเลย
# เพิ่มเมนูใหม่: เขียนฟังก์ชันใหม่หนึ่งตัว + ใส่ @menu ด้านบน ไม่ต้องแก้ส่วนอื่น
GROUPS = [
    "ตำแหน่งและพิกัด",
    "การหมุนและการแปลงพิกัด",
    "การเคลื่อนที่ของล้อ (Kinematics)",
    "มอเตอร์และการควบคุม",
]
MENUS = []          # (key, ชื่อเมนู, หน้าสไลด์, ช่องกรอก, กลุ่ม, ฟังก์ชัน) เรียงตามลำดับที่ประกาศ


def menu(key, group, label, page, inputs):
    """ลงทะเบียนฟังก์ชันเป็นเมนูหนึ่งรายการ
    inputs: list ของ (ชื่อตัวแปร, ป้าย, ค่าเริ่มต้น, ต่ำสุด, สูงสุด, ขั้น)"""
    assert group in GROUPS, group

    def register(fn):
        MENUS.append((key, label, page, inputs, group, fn))
        return fn
    return register


def menu_label(key):
    """ชื่อเมนูในภาษาที่เลือก (ชื่อที่ไม่มีอักษรไทยก็แปลด้วย เช่น "Mecanum Kinematics")"""
    label = TOPIC[key][0]
    return i18n.EN.get(label, tr(label)) if i18n.LANG != "th" else label


def defaults(key):
    return {k: d for k, _, d, *_ in TOPIC[key][2]}


def compute(key, v):
    """เรียกฟังก์ชันของเมนู key แล้วคืนผล (Out)"""
    out = Out()
    MENU_FN[key](out, v)
    return out


# ------------------------------------------------------------------------ 1. Pose
@menu("pose", GROUPS[0], 'ตำแหน่งและทิศทาง (Pose) · เรเดียน', "71", inputs=[
         ('x', 'x (m)', 2.0, -20, 20, 0.1),
         ('y', 'y (m)', 1.0, -20, 20, 0.1),
         ('th', 'θ (องศา)', 30.0, -360, 360, 5),
     ])
def calc_pose(o, v):
    """ตำแหน่ง (x, y) และมุมหัน θ ของหุ่นยนต์ · แปลงองศา ↔ เรเดียน"""
    o.animate(x=0.0, y=0.0, th=0.0)        # ▶ หุ่นยนต์ออกจากจุดกำเนิด เลื่อนและหันไปถึง (x, y, θ)
    x, y, thd = v["x"], v["y"], v["th"]
    th = rad(thd)
    o.h("Pose ของหุ่นยนต์ (2 มิติ)")
    o.m(side_by_side(["P ="], mat_lines([[x], [y], [th]])) + ["      x (m), y (m), θ (rad)"])
    o.h("แปลงองศา → เรเดียน")
    o.m([f"θ = {thd:g}° × π / 180 = {th:.4f} rad", "(π ≈ 3.14 rad = 180°)"])
    a = (thd % 360 + 360) % 360
    names = {0: "+x (ไปทางขวา)", 90: "+y (ขึ้นด้านบน)", 180: "−x (ไปทางซ้าย)", 270: "−y (ลงด้านล่าง)"}
    o.p(f"หุ่นยนต์หันไปทาง: {names.get(round(a), f'{a:.0f}° วัดจากแกน x ทวนเข็มนาฬิกา')}")
    o.h("ตัวอย่างในสไลด์")
    o.m(["θ = 0 rad      → หันไป +x", "θ = π/2 rad    → หันไป +y", "θ = π rad      → หันไป −x",
         "θ = 3π/2 rad   → หันไป −y"])
    T = T_of2(th, x, y)
    o.card("Pose → T (world ← robot)", tf2(th, x, y), "tf")
    o.frame(tf3(), "W", 1.0)
    o.robot(T)
    o.frame(T, "R", 0.7)
    o.arrow((0, 0, 0), (x, y, 0), ORANGE, "(x, y)", dash=True, width=2)
    o.values = {"th_rad": th}
    o.view = (-90.0, 70.0)


# ------------------------------------------------------------------------ 2. Translation
@menu("trans", GROUPS[0], 'Translation Vector (เวกเตอร์การย้ายตำแหน่ง)', "72", inputs=[
         ('x1', 'จุดเริ่ม x₁ (m)', 1.0, -20, 20, 0.1),
         ('y1', 'จุดเริ่ม y₁ (m)', 1.0, -20, 20, 0.1),
         ('x2', 'จุดปลาย x₂ (m)', 4.0, -20, 20, 0.1),
         ('y2', 'จุดปลาย y₂ (m)', 3.0, -20, 20, 0.1),
     ])
def calc_trans(o, v):
    """เวกเตอร์การย้ายตำแหน่ง t = จุดปลาย − จุดเริ่ม และระยะทาง |t|"""
    o.animate(x2=v["x1"], y2=v["y1"])        # ▶ จุดเคลื่อนจาก P₁ ไป P₂ ตามเวกเตอร์ t
    x1, y1, x2, y2 = v["x1"], v["y1"], v["x2"], v["y2"]
    dx, dy = x2 - x1, y2 - y1
    o.h("Translation Vector คือการย้ายตำแหน่งจากจุดหนึ่งไปอีกจุดหนึ่ง")
    o.m(side_by_side(["t ="], mat_lines([[dx], [dy]]), ["="], [f"[ x₂ − x₁ ]", f"[ y₂ − y₁ ]"], ["="],
                     [f"[ {x2:g} − {x1:g} ]", f"[ {y2:g} − {y1:g} ]"]))
    o.p(f"Δx = {f3(dx)} m ({'ไปทางขวา' if dx > 0 else 'ไปทางซ้าย' if dx < 0 else 'ไม่เลื่อน'})"
        f" · Δy = {f3(dy)} m ({'ขึ้น' if dy > 0 else 'ลง' if dy < 0 else 'ไม่เลื่อน'})")
    o.p(f"ระยะทาง |t| = √(Δx² + Δy²) = {f3(math.hypot(dx, dy))} m · ทิศ atan2(Δy, Δx) = "
        f"{deg(math.atan2(dy, dx)):.1f}°")
    o.p("ทิศทาง θ ไม่เปลี่ยน (Translation อย่างเดียว ไม่มีการหมุน)")
    slide_check(o, near((x1, y1, x2, y2, dx, dy), (1, 1, 4, 3, 3, 2)), (dx, dy), "t = (3.0, 2.0)", 72)
    o.card("t (Translation)", [[dx], [dy]], "vec")
    o.frame(tf3(), "W", 1.0)
    o.robot(T_of2(0, x1, y1), "#8c959f")
    o.frame(T_of2(0, x1, y1), "1", 0.5)
    o.robot(T_of2(0, x2, y2))
    o.frame(T_of2(0, x2, y2), "2", 0.5)
    o.arrow((x1, y1, 0.25), (x2, y2, 0.25), ORANGE, "t", width=4)
    o.arrow((x1, y1, 0.02), (x2, y1, 0.02), GREEN, f"Δx = {f2(dx)}", dash=True, width=2)
    o.arrow((x2, y1, 0.02), (x2, y2, 0.02), RED, f"Δy = {f2(dy)}", dash=True, width=2)
    o.values = {"t": (dx, dy)}
    o.view = (-90.0, 70.0)


# ------------------------------------------------------------------------ 3. Person
@menu("person", GROUPS[0], 'ตำแหน่งคนที่หุ่นยนต์มองเห็น (P_W = T + P_R)', "73", inputs=[
         ('rx', 'หุ่นยนต์ในแผนที่ x_R (m)', 3.0, -20, 20, 0.1),
         ('ry', 'หุ่นยนต์ในแผนที่ y_R (m)', 2.0, -20, 20, 0.1),
         ('px', 'คนในพิกัดหุ่นยนต์ x (m)', 2.0, -20, 20, 0.1),
         ('py', 'คนในพิกัดหุ่นยนต์ y (m)', 1.0, -20, 20, 0.1),
     ])
def calc_person(o, v):
    """ตำแหน่งคนในแผนที่ P_W = T + P_R (หุ่นยนต์ไม่หมุน)"""
    o.animate(rx=0.0, ry=0.0)        # ▶ หุ่นยนต์เลื่อนจากจุดกำเนิด คนที่มองเห็นเลื่อนตามไปด้วย
    rx, ry, px, py = v["rx"], v["ry"], v["px"], v["py"]
    wx, wy = rx + px, ry + py
    o.h("ขั้นตอน (หุ่นยนต์หันไป +x, θ = 0)")
    o.p(f"1) หุ่นยนต์รู้ตำแหน่งตัวเองในแผนที่ P_R = ({rx:g}, {ry:g})")
    o.p(f"2) กล้อง/เซนเซอร์เห็นคนในพิกัดหุ่นยนต์ P_P = ({px:g}, {py:g})  → ใช้เป็น Translation Vector T")
    o.p("3) แปลงไปพิกัดโลก:  P_W = T + P_R")
    o.m(side_by_side(mat_lines([[wx], [wy]]), ["="], mat_lines([[px], [py]]), ["+"], mat_lines([[rx], [ry]])))
    o.ok(f"คนอยู่ที่ ({f2(wx)}, {f2(wy)}) ในแผนที่") if not near((rx, ry, px, py), (3, 2, 2, 1)) else None
    slide_check(o, near((rx, ry, px, py), (3, 2, 2, 1)), (wx, wy), "P_W = (5, 3)", 73)
    o.p("ถ้าหุ่นยนต์หันมุม θ ≠ 0 ต้องหมุนก่อน → ดูหัวข้อ 5 Transformation Matrix")
    o.card("P_W = T + P_R", [[wx], [wy]], "vec")
    o.frame(tf3(), "W", 1.0)
    T = T_of2(0, rx, ry)
    o.robot(T)
    o.frame(T, "R", 0.6)
    o.arrow((rx, ry, 0.3), (wx, wy, 0.3), BLUE, "T", width=4)
    o.arrow((rx, ry, 0.02), (rx + px, ry, 0.02), RED, f"Δx = {f2(px)}", dash=True, width=2)
    o.arrow((rx + px, ry, 0.02), (wx, wy, 0.02), GREEN, f"Δy = {f2(py)}", dash=True, width=2)
    o.person((wx, wy, 0), f"P_W ({f2(wx)}, {f2(wy)})")
    o.values = {"pw": (wx, wy)}
    o.view = (-90.0, 65.0)


# ------------------------------------------------------------------------ 4. Rotation 2D
@menu("rot2", GROUPS[1], 'Rotation Matrix 2 มิติ', "74–75", inputs=[
         ('th', 'θ (องศา)', 30.0, -360, 360, 5),
         ('px', "P' x (พิกัดหุ่นยนต์)", 3.0, -20, 20, 0.1),
         ('py', "P' y (พิกัดหุ่นยนต์)", 1.0, -20, 20, 0.1),
     ])
def calc_rot2(o, v):
    """หมุนจุดด้วย Rotation Matrix 2 มิติ R(θ)"""
    o.animate(th=0.0)        # ▶ หมุนจุดจาก 0° ไปถึง θ
    thd, px, py = v["th"], v["px"], v["py"]
    th = rad(thd)
    c, s = math.cos(th), math.sin(th)
    X, Y = c * px - s * py, s * px + c * py
    o.h("หมุนจุดจากพิกัดหุ่นยนต์ (P') ไปพิกัดโลก (P)")
    o.m(side_by_side(["[ P_x ]", "[ P_y ]"], ["="], ["[ cos θ  −sin θ ]", "[ sin θ   cos θ ]"],
                     ["[ P'_x ]", "[ P'_y ]"]))
    o.m(side_by_side(mat_lines([[X], [Y]]), ["="], mat_lines(rot2(th)), mat_lines([[px], [py]])))
    o.h("แทนค่าทีละแถว")
    o.m([f"P_x = P'_x cos θ − P'_y sin θ = {px:g}·cos({thd:g}°) − {py:g}·sin({thd:g}°)",
         f"    = {f3(px * c)} − {f3(py * s)} = {f3(X)}",
         f"P_y = P'_x sin θ + P'_y cos θ = {px:g}·sin({thd:g}°) + {py:g}·cos({thd:g}°)",
         f"    = {f3(px * s)} + {f3(py * c)} = {f3(Y)}"])
    slide_check(o, near((thd, px, py), (30, 3, 1)), (X, Y), "P = (2.1, 2.37)", 75)
    o.p(f"ความยาวเท่าเดิม: |P| = |P'| = {f3(math.hypot(px, py))} (การหมุนไม่ยืด/หด)")
    o.card("R(θ)", [[c, -s], [s, c]], "rot")
    o.frame(tf3(), "W", 1.0)
    Tr = tf3(rotz(th))
    o.robot(Tr, size=(0.4, 0.3, 0.14))
    o.frame(Tr, "R", 1.2)
    o.arrow((0, 0, 0.02), (X, Y, 0.02), ORANGE, f"P ({f2(X)}, {f2(Y)})", width=3)
    o.arrow((0, 0, 0.02), apply_T(Tr, (px, 0, 0.02)), RED, f"{px:g}·x_R", dash=True, width=2)
    o.arrow(apply_T(Tr, (px, 0, 0.02)), (X, Y, 0.02), GREEN, f"{py:g}·y_R", dash=True, width=2)
    o.point((X, Y, 0.02), ORANGE)
    o.values = {"p": (X, Y)}
    o.view = (-90.0, 70.0)


# ------------------------------------------------------------------------ 5. Transformation 2D
@menu("tf2d", GROUPS[1], 'Transformation Matrix 2 มิติ (หมุน + เลื่อน)', "76", inputs=[
         ('th', 'θ หุ่นยนต์ (องศา)', 30.0, -360, 360, 5),
         ('tx', 'T_x หุ่นยนต์ (m)', 3.0, -20, 20, 0.1),
         ('ty', 'T_y หุ่นยนต์ (m)', 2.0, -20, 20, 0.1),
         ('px', 'วัตถุในพิกัดหุ่นยนต์ x (m)', 2.0, -20, 20, 0.1),
         ('py', 'วัตถุในพิกัดหุ่นยนต์ y (m)', 1.0, -20, 20, 0.1),
     ])
def calc_tf2d(o, v):
    """หมุน + เลื่อนจุดในคราวเดียวด้วย Transformation Matrix 3×3"""
    o.animate(th=0.0, tx=0.0, ty=0.0)        # ▶ หุ่นยนต์หมุนและเลื่อนพร้อมกัน วัตถุตามไปด้วย
    thd, tx, ty, px, py = v["th"], v["tx"], v["ty"], v["px"], v["py"]
    th = rad(thd)
    c, s = math.cos(th), math.sin(th)
    X, Y = c * px - s * py + tx, s * px + c * py + ty
    M = tf2(th, tx, ty)
    o.h("Transformation Matrix = Rotation Matrix + Translation Vector")
    o.m(side_by_side(["[ x_P^W ]", "[ y_P^W ]", "[   1   ]"], ["="],
                     ["[ cos θ  −sin θ  T_x ]", "[ sin θ   cos θ  T_y ]", "[   0       0     1  ]"],
                     ["[ x_P ]", "[ y_P ]", "[  1  ]"]))
    o.m(side_by_side(mat_lines([[X], [Y], [1]]), ["="], mat_lines(M), mat_lines([[px], [py], [1]])))
    o.h("แทนค่าทีละแถว")
    o.m([f"x_P^W = cos({thd:g}°)·{px:g} − sin({thd:g}°)·{py:g} + {tx:g}",
         f"      = {f3(c * px)} − {f3(s * py)} + {tx:g} = {f3(X)}",
         f"y_P^W = sin({thd:g}°)·{px:g} + cos({thd:g}°)·{py:g} + {ty:g}",
         f"      = {f3(s * px)} + {f3(c * py)} + {ty:g} = {f3(Y)}"])
    slide_check(o, near((thd, tx, ty, px, py), (30, 3, 2, 2, 1)), (X, Y), "(4.23, 3.87)", 76)
    o.p("ใช้แปลงตำแหน่งวัตถุที่เซนเซอร์ตรวจพบ (พิกัดหุ่นยนต์) ให้เป็นตำแหน่งบนแผนที่โลก")
    o.card("T (world ← robot)", M, "tf")
    o.card("P (robot)", [[px], [py], [1]], "vec")
    T = T_of2(th, tx, ty)
    o.frame(tf3(), "W", 1.0)
    o.arrow((0, 0, 0.02), (tx, ty, 0.02), "#54aeff", "T", width=4)
    o.robot(T)
    o.frame(T, "R", 0.8)
    o.arrow(apply_T(T, (0, 0, 0.03)), apply_T(T, (px, 0, 0.03)), RED, f"x_P = {px:g}", dash=True, width=2)
    o.arrow(apply_T(T, (px, 0, 0.03)), (X, Y, 0.03), GREEN, f"y_P = {py:g}", dash=True, width=2)
    o.person((X, Y, 0), f"P^W ({f2(X)}, {f2(Y)})")
    o.values = {"p": (X, Y)}
    o.view = (-90.0, 65.0)


# ------------------------------------------------------------------------ 6. TF2 chain 3D
@menu("tf3d", GROUPS[1], 'TF2 Chain 3 มิติ: map → base → camera → person', "77–78", inputs=[
         ('bx', 'base ในแผนที่ x (m)', 3.0, -20, 20, 0.1),
         ('by', 'base ในแผนที่ y (m)', 2.0, -20, 20, 0.1),
         ('byaw', 'base หันมุม yaw (องศา)', 30.0, -360, 360, 5),
         ('cx', 'กล้องบนฐาน x (m)', 0.3, -5, 5, 0.05),
         ('cy', 'กล้องบนฐาน y (m)', 0.0, -5, 5, 0.05),
         ('cz', 'กล้องบนฐาน z (m)', 0.5, -5, 5, 0.05),
         ('cpitch', 'กล้องก้ม (+) / เงย (−) (องศา)', 0.0, -90, 90, 5),
         ('px', 'คนในกรอบกล้อง x (m)', 2.0, -20, 20, 0.1),
         ('py', 'คนในกรอบกล้อง y (m)', 0.0, -20, 20, 0.1),
         ('pz', 'คนในกรอบกล้อง z (m)', 1.5, -20, 20, 0.1),
     ])
def calc_tf3d(o, v):
    """ต่อเฟรม 3 มิติแบบ TF2: map → base → camera → person"""
    o.animate(bx=0.0, by=0.0, byaw=0.0)        # ▶ ฐานเลื่อนและหันจาก map ไปถึงตำแหน่ง กล้องและคนตามไปทั้งสาย
    T_mb = tf3(rotz(rad(v["byaw"])), (v["bx"], v["by"], 0.0))
    T_bc = tf3(roty(rad(v["cpitch"])), (v["cx"], v["cy"], v["cz"]))
    T_cp = tf3(None, (v["px"], v["py"], v["pz"]))
    T_bp = matmul(T_bc, T_cp)
    T_mp = matmul(T_mb, T_bp)
    P = (T_mp[0][3], T_mp[1][3], T_mp[2][3])
    o.h("สมการหลัก (Transformation Composition)")
    o.m(["T^map_person = T^map_base · T^base_camera · T^camera_person"])
    o.p("① T^camera_person = ตำแหน่งคนในกรอบกล้อง (ผลจากการตรวจจับด้วย AI)")
    o.m(mat_lines(T_cp))
    o.p("② T^base_camera = ตำแหน่ง/มุมกล้องเทียบกับฐานหุ่นยนต์ (Static: ติดตั้งคงที่)")
    o.m(mat_lines(T_bc))
    o.p("③ T^map_base = ตำแหน่ง/มุมหุ่นยนต์ในแผนที่ (Dynamic: จาก SLAM/AMCL/Odometry)")
    o.m(mat_lines(T_mb))
    o.h("ขั้นที่ 1: T^base_person = T^base_camera · T^camera_person  (สไลด์หน้า 77)")
    o.m(mat_lines(T_bp))
    o.p(f"คนอยู่ในกรอบหุ่นยนต์ P_b = ({f3(T_bp[0][3])}, {f3(T_bp[1][3])}, {f3(T_bp[2][3])}) m")
    o.h("ขั้นที่ 2: T^map_person = T^map_base · T^base_person  (สไลด์หน้า 78)")
    o.m(mat_lines(T_mp))
    c, s = T_mb[0][0], T_mb[1][0]
    bx, by = T_bp[0][3], T_bp[1][3]
    o.m([f"X = cos·{f3(bx)} − sin·{f3(by)} + {v['bx']:g} = {f3(c)}·{f3(bx)} − {f3(s)}·{f3(by)} + {v['bx']:g}"
         f" = {f3(P[0])}",
         f"Y = sin·{f3(bx)} + cos·{f3(by)} + {v['by']:g} = {f3(s)}·{f3(bx)} + {f3(c)}·{f3(by)} + {v['by']:g}"
         f" = {f3(P[1])}",
         f"Z = {f3(P[2])}"])
    o.ok(f"ตำแหน่งคนในแผนที่ P^map_person = ({f3(P[0])}, {f3(P[1])}, {f3(P[2])}) m")
    slide = {"bx": 3, "by": 2, "byaw": 30, "cx": 0.3, "cy": 0, "cz": 0.5, "cpitch": 0, "px": 2, "py": 0, "pz": 1.5}
    if all(abs(v[k] - slide[k]) < 1e-9 for k in slide):
        o.ok("✔ ขั้นที่ 1 ตรงกับสไลด์หน้า 77: P_b = (2.3, 0.0, 2.0)")
        o.warn("⚠ สไลด์หน้า 78 เขียนผลไว้ (4.882, 3.250, 2.000) แต่คูณเมทริกซ์ในสไลด์เองจะได้ "
               "(4.992, 3.150, 2.000): 3 + 0.866 × 2.3 = 4.992 และ 2 + 0.5 × 2.3 = 3.150")
    o.card("T^map_base", T_mb, "tf")
    o.card("T^base_camera", T_bc, "tf")
    o.card("T^camera_person", T_cp, "tf")
    o.card("= T^map_person", T_mp, "tf")
    o.frame(tf3(), "map", 1.0)
    o.robot(T_mb, size=(0.55, 0.4, 0.2))
    o.frame(T_mb, "base", 0.6)
    T_mc = matmul(T_mb, T_bc)
    o.frame(T_mc, "camera", 0.45)
    o.arrow((0, 0, 0.01), apply_T(T_mb, (0, 0, 0.01)), "#54aeff", "T^map_base", dash=True, width=2)
    o.arrow(apply_T(T_mb, (0, 0, 0)), apply_T(T_mc, (0, 0, 0)), PURPLE, "", width=2)
    o.arrow(apply_T(T_mc, (0, 0, 0)), P, ORANGE, "T^camera_person", width=2)
    o.person((P[0], P[1], 0), "")
    o.point(P, ORANGE, f"person ({f2(P[0])}, {f2(P[1])}, {f2(P[2])})")
    o.frame(T_mp, "person", 0.35)
    o.values = {"pb": (T_bp[0][3], T_bp[1][3], T_bp[2][3]), "pmap": P}
    o.view = (-120.0, 28.0)


# ------------------------------------------------------------------------ 7. Euler / Quaternion
@menu("euler", GROUPS[1], 'Euler Angles · Rotation Matrix · Quaternion', "80–81", inputs=[
         ('roll', 'Roll φ หมุนรอบ X (องศา)', 0.0, -180, 180, 5),
         ('pitch', 'Pitch θ หมุนรอบ Y (องศา)', 30.0, -90, 90, 5),
         ('yaw', 'Yaw ψ หมุนรอบ Z (องศา)', 45.0, -180, 180, 5),
     ])
def calc_euler(o, v):
    """แปลง Roll/Pitch/Yaw เป็น Rotation Matrix และ Quaternion (เตือน Gimbal lock)"""
    o.animate(roll=0.0, pitch=0.0, yaw=0.0)        # ▶ หมุน roll/pitch/yaw จาก 0 ไปถึงมุมที่กรอก
    r, p, y = rad(v["roll"]), rad(v["pitch"]), rad(v["yaw"])
    Rz, Ry, Rx = rotz(y), roty(p), rotx(r)
    R = euler_R(r, p, y)
    q = euler_quat(r, p, y)
    n = math.sqrt(sum(c * c for c in q))
    o.h("เมทริกซ์การหมุนแต่ละแกน")
    o.m(side_by_side([f"Rz(ψ={v['yaw']:g}°) ="], mat_lines(Rz)))
    o.m(side_by_side([f"Ry(θ={v['pitch']:g}°) ="], mat_lines(Ry)))
    o.m(side_by_side([f"Rx(φ={v['roll']:g}°) ="], mat_lines(Rx)))
    o.h("ประกอบการหมุน: R = Rz(ψ) · Ry(θ) · Rx(φ)")
    o.m(side_by_side(["R ="], mat_lines(R)))
    o.p("คอลัมน์ 1/2/3 ของ R = ทิศของแกน x/y/z ของหุ่นยนต์ เมื่อมองจากโลก")
    o.h("Quaternion  q = a + bi + cj + dk  (w, x, y, z)")
    o.m([f"a (w) = {q[0]:.4f}", f"b (x) = {q[1]:.4f}", f"c (y) = {q[2]:.4f}", f"d (z) = {q[3]:.4f}",
         f"a² + b² + c² + d² = {n * n:.4f}  (ต้องเท่ากับ 1: Unitary)",
         f"q⁻¹ = a − bi − cj − dk = ({q[0]:.4f}, {-q[1]:.4f}, {-q[2]:.4f}, {-q[3]:.4f})"])
    Rq = quat_R(q)
    same = all(abs(Rq[i][j] - R[i][j]) < 1e-9 for i in range(3) for j in range(3))
    o.ok("✔ แปลง q กลับเป็นเมทริกซ์ได้ R เดียวกัน") if same else o.warn("q กับ R ไม่ตรงกัน")
    if abs(abs(v["pitch"]) - 90) < 0.5:
        o.warn("⚠ Gimbal Lock: Pitch = ±90° แกน Roll ซ้อนทับแกน Yaw (วงแหวนแดงทับวงน้ำเงิน) "
               "สูญเสียการควบคุม 1 องศาอิสระ · Quaternion ไม่มีปัญหานี้")
    else:
        o.p("ลองตั้ง Pitch = 90° จะเห็น Gimbal Lock: วงแหวน Roll (แดง) ซ้อนกับวงแหวน Yaw (น้ำเงิน)")
    o.card("R = Rz·Ry·Rx", R, "rot3")
    o.card("q (w, x, y, z)", [[q[0]], [q[1]], [q[2]], [q[3]]], "vec")
    T = tf3(R, (0, 0, 0.6))
    o.frame(tf3(None, (0, 0, 0.6)), "world", 1.1, thin=True)
    o.robot(T, size=(0.7, 0.5, 0.22), wheels="diff", spin=0)
    o.frame(T, "robot", 0.9)
    o.ring(tf3(None, (0, 0, 0.6)), "z", BLUE, 1.25, "Yaw ψ")
    o.ring(tf3(rotz(y), (0, 0, 0.6)), "y", GREEN, 1.12, "Pitch θ")
    o.ring(tf3(matmul(rotz(y), roty(p)), (0, 0, 0.6)), "x", RED, 1.0, "Roll φ")
    o.values = {"R": R, "q": q}
    o.view = (-50.0, 22.0)


# ------------------------------------------------------------------------ 8. Static / dynamic
DYN_KEYS = [(0.0, 1.0, 1.0, 0.0), (1.0, 2.5, 1.8, 30.0), (2.0, 4.0, 2.2, 45.0)]


def dyn_pose(t):
    t = max(0.0, min(2.0, t))
    for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(DYN_KEYS, DYN_KEYS[1:]):
        if t <= t1:
            u = (t - t0) / (t1 - t0)
            return x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, a0 + (a1 - a0) * u
    return DYN_KEYS[-1][1:]


@menu("dyn", GROUPS[1], 'Static / Dynamic Transform (TF2)', "82", inputs=[
         ('t', 'เวลา t (s): 0 → 2', 2.0, 0, 2, 0.05),
         ('cz', 'Static: กล้องสูงจากฐาน (m)', 0.5, 0, 3, 0.05),
     ])
def calc_dyn(o, v):
    """Static Transform (ค่าคงที่) กับ Dynamic Transform (เปลี่ยนตามเวลา)"""
    t, cz = v["t"], v["cz"]
    x, y, a = dyn_pose(t)
    T_mb = T_of2(rad(a), x, y)
    T_bc = tf3(None, (0, 0, cz))
    o.h("Static Transform (คงที่): base_link → camera_link")
    o.p(f"กล้องติดอยู่สูงจากฐาน {cz:g} m ไม่เปลี่ยนตามเวลา → ส่งครั้งเดียว (latched)")
    o.m(side_by_side(["T^base_camera ="], mat_lines(T_bc)))
    o.m([f"ros2 run tf2_ros static_transform_publisher 0 0 {cz:g} 0 0 0 base_link camera_link"])
    o.h(f"Dynamic Transform (เปลี่ยนตามเวลา): map → base_link ที่ t = {t:.2f} s")
    o.p(f"หุ่นยนต์อยู่ที่ ({f2(x)}, {f2(y)}) หันมุม θ = {a:.1f}° · อัปเดตต่อเนื่อง 10–50 Hz จาก /odom, SLAM, AMCL, EKF")
    o.m(side_by_side([f"T^map_base(t) ="], mat_lines(T_mb)))
    o.p("ตำแหน่งตามเวลา (จากสไลด์): t0 (1.0, 1.0) θ=0° → t1 (2.5, 1.8) θ=30° → t2 (4.0, 2.2) θ=45°")
    if abs(t - 2.0) < 1e-9:
        o.ok("✔ ตรงกับสไลด์หน้า 82: T^map_base(t2) มี cos45° = sin45° = 0.707 และตำแหน่ง (4.0, 2.2)")
    T_mc = matmul(T_mb, T_bc)
    o.p(f"กล้องในแผนที่ = T^map_base · T^base_camera → ({f2(T_mc[0][3])}, {f2(T_mc[1][3])}, {f2(T_mc[2][3])})")
    o.card("T^map_base(t)  Dynamic", T_mb, "tf")
    o.card("T^base_camera  Static", T_bc, "tf")
    o.frame(tf3(), "map", 1.0)
    pts = [dyn_pose(k / 20) for k in range(41)]
    o.path([(px, py, 0.01) for px, py, _ in pts], "#54aeff", dash=True)
    for tk_, kx, ky, ka in DYN_KEYS:
        o.robot(T_of2(rad(ka), kx, ky), "#d0d7de", size=(0.45, 0.32, 0.12))
        o.point((kx, ky, 0.3), GREY, f"t{int(tk_)}")
    o.robot(T_mb, size=(0.45, 0.32, 0.14))
    o.frame(T_mb, "base_link", 0.55)
    o.frame(T_mc, "camera_link", 0.4)
    o.arrow(apply_T(T_mb, (0, 0, 0.14)), apply_T(T_mc, (0, 0, 0)), PURPLE, "static", dash=True, width=2)
    o.anim = "t"
    o.values = {"T": T_mb}
    o.view = (-100.0, 45.0)


# ------------------------------------------------------------------------ 9. Differential
@menu("diff", GROUPS[2], 'Kinematics ล้อแบบ Differential + Odometry', "86–87", inputs=[
         ('wl', 'ω_L ล้อซ้าย (rad/s)', 8.0, -100, 100, 0.5),
         ('wr', 'ω_R ล้อขวา (rad/s)', 10.0, -100, 100, 0.5),
         ('r', 'r รัศมีล้อ (m)', 0.05, 0.005, 1, 0.005),
         ('L', 'L ระยะห่างล้อ (m)', 0.3, 0.05, 3, 0.01),
         ('dt', 'Δt (s)', 0.1, 0.01, 1, 0.01),
         ('n', 'จำนวนขั้น', 30, 1, 500, 1),
     ])
def calc_diff(o, v):
    """ความเร็วล้อซ้าย/ขวา → v, ω ของรถ Differential แล้วคำนวณ Odometry"""
    wl, wr, r, L, dt, n = v["wl"], v["wr"], v["r"], v["L"], v["dt"], int(v["n"])
    vv, w = diff_forward(wl, wr, r, L)
    il, ir = diff_inverse(vv, w, r, L)
    o.h("Forward Kinematics (ล้อ → การเคลื่อนที่)")
    o.m([f"v_L = ω_L · r = {wl:g} × {r:g} = {f3(wl * r)} m/s",
         f"v_R = ω_R · r = {wr:g} × {r:g} = {f3(wr * r)} m/s",
         f"v = (v_R + v_L) / 2 = ({f3(wr * r)} + {f3(wl * r)}) / 2 = {f3(vv)} m/s",
         f"ω = (v_R − v_L) / L = ({f3(wr * r)} − {f3(wl * r)}) / {L:g} = {f3(w)} rad/s"])
    o.p("ω_L = ω_R → เดินตรง · ω_L < ω_R → เลี้ยวซ้าย · ω_L > ω_R → เลี้ยวขวา")
    o.p("→ " + ("เดินหน้าตรง" if abs(w) < 1e-9 and vv > 0 else "ถอยตรง" if abs(w) < 1e-9 and vv < 0 else
                "อยู่กับที่" if abs(w) < 1e-9 else "หมุนรอบตัว" if abs(vv) < 1e-9 else
                ("เลี้ยวซ้าย" if w > 0 else "เลี้ยวขวา") + f" รัศมีเลี้ยว R = v/ω = {f3(vv / w)} m"))
    o.h("Inverse Kinematics (การเคลื่อนที่ → ล้อ) ตรวจย้อนกลับ")
    o.m([f"v_L = v − ωL/2 = {f3(vv)} − {f3(w)}×{L:g}/2 = {f3(vv - w * L / 2)} → ω_L = v_L/r = {f3(il)} rad/s",
         f"v_R = v + ωL/2 = {f3(vv)} + {f3(w)}×{L:g}/2 = {f3(vv + w * L / 2)} → ω_R = v_R/r = {f3(ir)} rad/s"])
    poses = odometry(vv, w, dt, n)
    x, y, th = poses[-1]
    o.h(f"Odometry: อัปเดตตำแหน่ง {n} ขั้น ขั้นละ Δt = {dt:g} s (รวม {n * dt:g} s)")
    o.m(["Δx = v cos(θ + ωΔt/2) Δt", "Δy = v sin(θ + ωΔt/2) Δt", "Δθ = ω Δt"])
    for k in (1, 2):
        if k < len(poses):
            px_, py_, pt_ = poses[k - 1]
            o.m(f"ขั้น {k}: Δx = {f3(vv)}·cos({f3(pt_)} + {f3(w * dt / 2)})·{dt:g} = {f3(poses[k][0] - px_)}, "
                f"Δy = {f3(poses[k][1] - py_)}, θ = {f3(poses[k][2])}")
    o.ok(f"ตำแหน่งสุดท้าย (x, y, θ) = ({f3(x)}, {f3(y)}, {f3(th)} rad = {deg(th):.1f}°)")
    o.card("T^odom_base (สุดท้าย)", tf2(th, x, y), "tf")
    o.card("[v, ω]", [[vv], [w]], "vec")
    o.frame(tf3(), "odom", 0.4)
    o.path([(px, py, 0.005) for px, py, _ in poses], ORANGE)
    o.anim = "path"
    o.values = {"v": vv, "w": w, "end": (x, y, th), "poses": poses, "L": L, "wl": wl, "wr": wr, "r": r}
    o.view = (-90.0, 60.0)


def diff_robot(o, pose, L, r, wl, wr):
    """วาดหุ่นยนต์ 2 ล้อ + ลูกศรความเร็วล้อ (ใช้ซ้ำตอนเล่นภาพเคลื่อนไหว)"""
    x, y, th = pose
    T = T_of2(th, x, y)
    s = max(L * 1.15, 0.12)
    o.robot(T, size=(s * 0.9, L * 0.75, s * 0.35))
    o.frame(T, "base", s * 1.3)
    k = 0.6 * s / max(abs(wl * r), abs(wr * r), 1e-6)
    for side, wv, col in ((1, wl, GREEN), (-1, wr, BLUE)):
        a = apply_T(T, (0, side * L / 2, 0.02))
        b = apply_T(T, (wv * r * k, side * L / 2, 0.02))
        o.arrow(a, b, col, ("v_L" if side > 0 else "v_R"), width=3)
    vv, w = diff_forward(wl, wr, r, L)
    if abs(w) > 1e-6 and abs(vv / w) < 50 * L:
        icr = apply_T(T, (0, vv / w, 0))
        o.point(icr, PURPLE, "ICR")
        o.arrow(apply_T(T, (0, 0, 0.01)), icr, PURPLE, f"R = {f2(vv / w)} m", dash=True, width=1)


# ------------------------------------------------------------------------ 10. Mecanum
@menu("mec", GROUPS[2], 'Mecanum Kinematics', "88", inputs=[
         ('vx', 'v_x เดินหน้า (m/s)', 0.3, -3, 3, 0.05),
         ('vy', 'v_y ไปทางซ้าย (m/s)', 0.2, -3, 3, 0.05),
         ('wz', 'ω_z หมุนตัว (rad/s)', 0.5, -10, 10, 0.1),
         ('r', 'r รัศมีล้อ (m)', 0.05, 0.005, 1, 0.005),
         ('lx', 'L_x ศูนย์กลาง→ล้อ แนว X (m)', 0.15, 0.01, 2, 0.01),
         ('ly', 'L_y ศูนย์กลาง→ล้อ แนว Y (m)', 0.15, 0.01, 2, 0.01),
     ])
def calc_mec(o, v):
    """v_x, v_y, ω_z → ความเร็วล้อ Mecanum ทั้ง 4 ล้อ (และย้อนกลับ)"""
    o.animate()        # ▶ ล้อทั้ง 4 หมุนตามความเร็วที่คำนวณได้ (ทิศและความเร็วต่างกัน)
    vx, vy, wz, r, lx, ly = v["vx"], v["vy"], v["wz"], v["r"], v["lx"], v["ly"]
    ws = mecanum_inverse(vx, vy, wz, r, lx, ly)
    k = lx + ly
    M = [[1, -1, -k], [1, 1, k], [1, 1, -k], [1, -1, k]]
    o.h("Inverse Kinematics ของ Mecanum (สไลด์หน้า 88)")
    o.m(side_by_side(["[ ω_FL ]", "[ ω_FR ]", "[ ω_RL ]", "[ ω_RR ]"], ["= 1/r ·"],
                     ["[ 1  −1  −(Lx+Ly) ]", "[ 1   1  +(Lx+Ly) ]", "[ 1   1  −(Lx+Ly) ]", "[ 1  −1  +(Lx+Ly) ]"],
                     ["[ v_x ]", "[ v_y ]", "[ ω_z ]"]))
    o.m(side_by_side(mat_lines([[w] for w in ws]), [f"= 1/{r:g} ·"], mat_lines(M), mat_lines([[vx], [vy], [wz]])))
    names = ("FL หน้าซ้าย", "FR หน้าขวา", "RL หลังซ้าย", "RR หลังขวา")
    sg = ((-1, -1), (1, 1), (1, -1), (-1, 1))
    for nm, (a, b), w in zip(names, sg, ws):
        o.m(f"ω_{nm[:2]} = (v_x {'+' if a > 0 else '−'} v_y {'+' if b > 0 else '−'} (Lx+Ly)ω_z) / r = "
            f"({vx:g} {'+' if a > 0 else '−'} {abs(vy):g}{'' if vy >= 0 else '(−)'} {'+' if b > 0 else '−'} "
            f"{f3(k * wz)}) / {r:g} = {f3(w)} rad/s  ({nm})")
    fx, fy, fw = mecanum_forward(ws, r, lx, ly)
    o.ok(f"✔ ตรวจย้อน (Forward Kinematics): v_x = {f3(fx)}, v_y = {f3(fy)}, ω_z = {f3(fw)}")
    o.p("ทดลอง: v_y อย่างเดียว = สไลด์ข้าง (ล้อหมุนสวนกันเป็นคู่ทแยง) · ω_z อย่างเดียว = หมุนรอบตัว")
    o.card("1/r · M  (4×3)", [[c / r for c in row] for row in M], "plain")
    o.card("ω ล้อ (rad/s)", [[w] for w in ws], "vec")
    T = tf3()
    o.frame(T, "base", 0.35)
    o.robot(tf3(None, (0, 0, r)), "#bf8700", size=(2 * lx, 2 * ly - 0.04, 0.06), wheels="none")
    pos = ((lx, ly), (lx, -ly), (-lx, ly), (-lx, -ly))
    sc = 0.6 * lx / max(max(abs(w * r) for w in ws), 1e-6)
    for (px, py), w, (a, b), nm in zip(pos, ws, sg, ("FL", "FR", "RL", "RR")):
        o.wheel3d((px, py, r), r, 0.04, w * 3.0 * v.get("_s", 0.0), "#c9a227", "y", marks=6)
        roller = 1 if (px > 0) == (py > 0) else -1          # ลูกกลิ้ง 45° เรียงเป็นรูป X
        o.arrow((px - r * 0.7, py - roller * r * 0.7, 2 * r + 0.01), (px + r * 0.7, py + roller * r * 0.7, 2 * r + 0.01),
                "#57606a", "", width=1)
        o.arrow((px, py, 2 * r + 0.02), (px + w * r * sc, py, 2 * r + 0.02), RED if w < 0 else GREEN,
                f"{nm} {f2(w)}", width=3)
    if math.hypot(vx, vy) > 1e-6:
        s2 = 1.5 * lx / math.hypot(vx, vy)
        o.arrow((0, 0, 0.25), (vx * s2, vy * s2, 0.25), BLUE, "การเคลื่อนที่สุทธิ (v_x, v_y)", width=4)
    if abs(wz) > 1e-6:
        o.point((0, 0, 0.3), PURPLE, f"ω_z = {wz:g} rad/s ({'ทวนเข็มนาฬิกา' if wz > 0 else 'ตามเข็มนาฬิกา'})")
    o.values = {"ws": ws}
    o.view = (-60.0, 50.0)


# ------------------------------------------------------------------------ 11. Encoder
@menu("enc", GROUPS[3], 'Encoder → rpm → rad/s', "93–95", inputs=[
         ('pulses', 'พัลส์ที่นับได้ในช่วงเวลา', 48, 0, 5000, 1),
         ('win', 'ช่วงเวลานับ (ms)', 100, 10, 1000, 10),
         ('ppr', 'Encoder (พัลส์/รอบ, PPR)', 11, 1, 5000, 1),
         ('gear', 'อัตราทดเกียร์ (1 : n)', 35, 1, 1000, 1),
         ('r', 'รัศมีล้อ (m)', 0.035, 0.005, 1, 0.005),
     ])
def calc_enc(o, v):
    """นับพัลส์ Encoder → rpm → rad/s → ความเร็วรถ"""
    pulses, win, ppr, gear, r = v["pulses"], v["win"], v["ppr"], v["gear"], v["r"]
    rpm, rs = encoder_speed(pulses, win, ppr, gear)
    o.h("พัลส์ต่อ 1 รอบล้อ")
    o.m([f"Encoder {ppr:g} พัลส์/รอบมอเตอร์ × เกียร์ 1:{gear:g} = {ppr * gear:g} พัลส์ต่อ 1 รอบล้อ"])
    o.h("ความเร็วรอบ (rpm)")
    o.m([f"vel_rpm = pulse × (1000/{win:g} ms) × 60 s / ({ppr:g} × {gear:g})",
         f"        = {pulses:g} × {1000 / win:g} × 60 / {ppr * gear:g} = {f3(rpm)} rpm"])
    o.h("ความเร็วเชิงมุม (rad/s)")
    o.m([f"vel_rad/s = vel_rpm × 2π/60 = {f3(rpm)} × 0.10472 = {f3(rs)} rad/s",
         f"ความเร็วผิวล้อ v = ω · r = {f3(rs)} × {r:g} = {f3(rs * r)} m/s"])
    res = encoder_speed(1, win, ppr, gear)[1]
    o.p(f"ความละเอียด: 1 พัลส์ = {f3(res)} rad/s ({f3(res * 60 / (2 * math.pi))} rpm) → ค่าที่วัดได้กระโดดทีละขั้นนี้")
    o.p(f"โค้ดในสไลด์: right_wheel_meas_vel = 10 * right_encoder_counter * (60.0/{ppr * gear:g}) * 0.10472")
    if abs(pulses - 48) < 1e-9 and win == 100 and ppr == 11 and gear == 35:
        o.ok("48 พัลส์/100 ms ≈ 7.83 rad/s: ใกล้ความเร็วที่วัดได้ในสไลด์หน้า 98 (7.68–7.84 rad/s ที่ Kp = 28)")
    o.card("pulse → rad/s", [[pulses], [rpm], [rs]], "vec")
    R = max(r, 0.02)
    o.frame(tf3(), "wheel", R * 2.2)
    o.wheel3d((0, 0, R), R, R * 0.6, 0.0, "#24292f", "y", marks=10)
    o.wheel3d((0, -R * 1.3, R), R * 0.35, R * 0.9, 0.0, "#8c959f", "y", marks=0)            # มอเตอร์ + เกียร์
    o.wheel3d((0, -R * 1.95, R), R * 0.45, R * 0.06, 0.0, "#cf222e", "y", marks=int(min(ppr, 24)))   # encoder
    o.point((0, -R * 1.95, R * 1.6), RED, f"Encoder {ppr:g} PPR")
    o.point((0, -R * 1.3, R * 2.6), GREY, f"เกียร์ 1:{gear:g}")
    o.point((0, R * 0.5, 2.25 * R), GREEN, f"ล้อ {f2(rs)} rad/s")
    o.anim = "spin"
    o.values = {"rpm": rpm, "rad_s": rs, "spin": rs, "spin2": rs * gear}
    o.view = (-35.0, 25.0)


# ------------------------------------------------------------------------ 12. PID
@menu("pid", GROUPS[3], 'PID ควบคุมความเร็วมอเตอร์', "96–99", inputs=[
         ('kp', 'Kp', 28.0, 0, 200, 1),
         ('ki', 'Ki', 0.0, 0, 200, 1),
         ('kd', 'Kd', 0.0, 0, 20, 0.05),
         ('target', 'เป้าหมาย (rad/s)', 10.0, 0, 30, 0.5),
         ('T', 'เวลาจำลอง (s)', 15.0, 2, 60, 1),
     ])
def calc_pid(o, v):
    """จำลอง PID ควบคุมความเร็วมอเตอร์ และดูว่าแกว่ง/มี error เท่าไร"""
    o.animate()        # ▶ วาดกราฟตามเวลาให้เห็นการตอบสนองของ PID
    kp, ki, kd, target, T = v["kp"], v["ki"], v["kd"], v["target"], v["T"]
    rows, st = pid_sim(kp, ki, kd, target, T, settle=min(6.0, T / 2))
    o.h("PID: e(t) = Setpoint − Feedback")
    o.m(["u(t) = Kp·e(t) + Ki·∫e(t)dt + Kd·de(t)/dt   (คำนวณทุก 100 ms, PWM 0–255)"])
    o.p("P = ตอบสนองตาม Error ปัจจุบัน · I = แก้ Error ที่สะสมในอดีต · D = คาดการณ์แนวโน้ม ช่วยลดการแกว่ง")
    t, meas, u, e = rows[-1]
    o.h(f"ผลหลังเข้าที่ (t > {min(6.0, T / 2):g} s)")
    o.m([f"ความเร็วเฉลี่ย = {f2(st['avg'])} rad/s (ช่วง {f2(st['min'])}–{f2(st['max'])})",
         f"Error เฉลี่ย   = {target:g} − {f2(st['avg'])} = {f2(st['err'])} rad/s",
         f"PWM เฉลี่ย     = {st['pwm']:.1f}"])
    if ki == 0 and kp > 0:
        ess = target / (1 + PLANT_K * kp)
        o.p(f"P อย่างเดียว (Ki = 0) มี steady-state error เสมอ: e ≈ SP / (1 + K·Kp) = {target:g} / (1 + {PLANT_K}×{kp:g})"
            f" = {f2(ess)} rad/s")
    if st["osc"]:
        o.warn("⚠ แกว่ง (oscillation): ลด Kp หรือเพิ่ม Kd")
    elif abs(st["err"]) < 0.2:
        o.ok("✔ เสถียร และเข้าใกล้เป้าหมาย")
    else:
        o.p("เสถียร แต่ยังไม่ถึงเป้าหมาย → เพิ่ม Ki เพื่อกำจัด steady-state error")
    o.h("เทียบค่าที่ทดลองในสไลด์ (หน้า 98–99)")
    o.m(f"{'Kp':>4} {'Ki':>4} {'Kd':>5} │ {'ความเร็ว':>8} {'Error':>6} {'PWM':>6}  สถานะ")
    for g in ((16, 0, 0), (24, 0, 0), (28, 0, 0), (32, 0, 0), (26, 12, 0.2)):
        _, s2 = pid_sim(*g, target=10.0, T=15.0, settle=6.0)
        o.m(f"{g[0]:>4g} {g[1]:>4g} {g[2]:>5g} │ {f2(s2['avg']):>8} {f2(s2['err']):>6} {s2['pwm']:>6.1f}  "
            + ("แกว่ง" if s2["osc"] else "เสถียร"))
    o.p(f"(โมเดลมอเตอร์ K = {PLANT_K} rad/s ต่อ PWM, τ = {PLANT_TAU} s ปรับให้ตรงผลในสไลด์ "
        "· Encoder 11 PPR × เกียร์ 35)")
    o.plot = {"rows": rows, "target": target, "stats": st, "upto": v.get("_s", 1.0)}
    o.values = {"stats": st}


# ======================================================================== ตรวจตัวอย่างจากสไลด์ (--check)
# ตารางค้นเมนู (สร้างจาก @menu ด้านบน)
TOPICS = [(k, label, page, inputs) for k, label, page, inputs, _g, _f in MENUS]
TOPIC = {k: (label, page, inputs) for k, label, page, inputs in TOPICS}
MENU_FN = {k: f for k, *_x, f in MENUS}
MENU_GROUP = {k: g for k, *_x, g, _f in MENUS}


def slide_examples():
    """คืน list ของ (หัวข้อ, ค่าที่คำนวณ, ค่าจากสไลด์, ผ่านไหม)"""
    res = []
    c = compute("trans", defaults("trans")).values["t"]
    res.append(("72 Translation t", c, (3.0, 2.0)))
    c = compute("person", defaults("person")).values["pw"]
    res.append(("73 P_W = T + P_R", c, (5.0, 3.0)))
    c = compute("rot2", defaults("rot2")).values["p"]
    res.append(("75 Rotation R(30°)·(3,1)", c, (2.1, 2.37)))
    c = compute("tf2d", defaults("tf2d")).values["p"]
    res.append(("76 Transformation", c, (4.23, 3.87)))
    o = compute("tf3d", defaults("tf3d")).values
    res.append(("77 T^base_person", o["pb"], (2.3, 0.0, 2.0)))
    res.append(("78 T^map_person (สไลด์ 4.882, 3.250 คำนวณผิด)", o["pmap"], (4.992, 3.150, 2.0)))
    T = compute("dyn", defaults("dyn")).values["T"]
    res.append(("82 T^map_base(t2)", (T[0][0], T[1][0], T[0][3], T[1][3]), (0.707, 0.707, 4.0, 2.2)))
    res.append(("71 180° → rad", (rad(180),), (3.14,)))
    _, st = pid_sim(28, 0, 0, 10)
    res.append(("98 PID Kp=28 → speed, error", (st["avg"], st["err"]), (7.74, 2.26)))
    _, st = pid_sim(26, 12, 0.2, 10)
    res.append(("99 PID Kp=26 Ki=12 Kd=0.2", (st["avg"],), (9.916,)))
    out = []
    for name, got, want in res:
        tol = 0.02 if name.startswith(("98", "99")) else 0.006
        out.append((name, tuple(got), want, all(abs(a - b) <= tol for a, b in zip(got, want))))
    return out


# ======================================================================== ภาพ 3 มิติ
class View3D:
    def __init__(self, cv):
        self.cv = cv
        self.az, self.el, self.dist = -55.0, 38.0, 8.0
        self.target = (0.0, 0.0, 0.0)
        self.fov = math.radians(42)

    def fit(self, pts, view):
        xs, ys, zs = [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts]
        self.target = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (min(zs) + max(zs)) / 2)
        ext = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), 0.2)
        self.dist = ext * 1.45 + 0.2
        self.az, self.el = view

    def basis(self):
        a, e = math.radians(self.az), math.radians(self.el)
        d = (math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))
        eye = tuple(t + self.dist * c for t, c in zip(self.target, d))
        f = tuple(-c for c in d)
        r = (f[1], -f[0], 0.0)
        n = math.hypot(r[0], r[1]) or 1.0
        r = (r[0] / n, r[1] / n, 0.0)
        u = (r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0])
        return eye, f, r, u

    def projector(self, W, H):
        eye, f, r, u = self.basis()
        k = (H / 2) / math.tan(self.fov / 2)

        def P(p):
            d = (p[0] - eye[0], p[1] - eye[1], p[2] - eye[2])
            z = d[0] * f[0] + d[1] * f[1] + d[2] * f[2]
            if z < 0.02:
                return None
            return (W / 2 + k * (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) / z,
                    H / 2 - k * (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) / z, z)
        return P


def shade(col, k):
    c = col.lstrip("#")
    r, g, b = (int(c[i:i + 2], 16) for i in (0, 2, 4))
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(x * k))) for x in (r, g, b))


def box_faces(T, sx, sy, sz, z0=0.0, color="#57606a"):
    x0, x1, y0, y1, za, zb = -sx / 2, sx / 2, -sy / 2, sy / 2, z0, z0 + sz
    V = [(x0, y0, za), (x1, y0, za), (x1, y1, za), (x0, y1, za), (x0, y0, zb), (x1, y0, zb), (x1, y1, zb), (x0, y1, zb)]
    V = [apply_T(T, p) for p in V]
    F = [((4, 5, 6, 7), 1.15), ((0, 1, 5, 4), 0.85), ((1, 2, 6, 5), 1.0), ((2, 3, 7, 6), 0.8), ((3, 0, 4, 7), 0.95)]
    return [([V[i] for i in idx], shade(color, k)) for idx, k in F]


def cyl_faces(center, r, w, phase, color, axis="y", n=14):
    cx, cy, cz = center
    F = []

    def pt(a, s):
        if axis == "y":
            return (cx + r * math.cos(a), cy + s, cz + r * math.sin(a))
        return (cx + s, cy + r * math.cos(a), cz + r * math.sin(a))
    for k in range(n):
        a0, a1 = phase + 2 * math.pi * k / n, phase + 2 * math.pi * (k + 1) / n
        F.append(([pt(a0, -w / 2), pt(a1, -w / 2), pt(a1, w / 2), pt(a0, w / 2)],
                  shade(color, 1.25 if k % 2 else 0.95)))
    for s in (-w / 2, w / 2):
        F.append(([pt(phase + 2 * math.pi * k / n, s) for k in range(n)], shade(color, 1.4)))
    return F


# ======================================================================== หน้าต่าง
class MathApp(appbase.AppWindow):
    def __init__(self, state=None):
        super().__init__()
        self.restart = None
        self.title(f"คณิตศาสตร์หุ่นยนต์ 3 มิติ — Robot Math (สไลด์ RCV หน้า 71–99)   {WM}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w, h = min(1500, sw - 40), min(900, sh - 90)
        self.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+10")
        self.minsize(1000, 600)
        st = state or {}
        self.vals = {k: defaults(k) for k, *_ in TOPICS}
        for k, d in st.get("vals", {}).items():
            self.vals[k].update(d)
        self.key = st.get("key", "tf3d")
        self.out = None
        self.view = None
        self.phase = 0.0
        self.anim_t = None
        self.playing = False
        self.trans = None            # ภาพที่เล่นเองหลังกรอกค่าใหม่: {"from", "to", "s"}
        self.shown = None            # ค่าที่ภาพแสดงอยู่ตอนนี้ (จุดเริ่มของภาพที่เล่นเองครั้งถัดไป)
        self._build()
        self.view3 = View3D(self.cv)
        self.select(self.key)
        self.after(40, self._tick)

    # ---------------------------------------------------------------- UI
    def _build(self):
        st = ttk.Style(self)
        try:
            st.theme_use("vista")
        except tk.TclError:
            pass
        st.configure(".", font=FONT)
        left = ttk.Frame(self, padding=(8, 6))
        left.pack(side="left", fill="y")
        top = ttk.Frame(left)
        top.pack(fill="x")
        ttk.Label(top, text="เมนู", font=FONT_B).pack(side="left")
        ttk.Button(top, text=i18n.toggle_label(), command=self.toggle_lang).pack(side="right")
        self._build_menubar()
        # รายการเมนูแบ่งกลุ่ม: แถวหัวกลุ่ม (None) + แถวเมนู (key)
        self.rows = []
        self.lst = tk.Listbox(left, height=len(TOPICS) + len(GROUPS), font=FONT, activestyle="none",
                              exportselection=False, selectbackground="#0969da", width=44)
        n = 0
        for g in GROUPS:
            self.lst.insert("end", "▾ " + tr(g))
            self.lst.itemconfig("end", foreground="#57606a", selectbackground="#ffffff",
                                selectforeground="#57606a")
            self.rows.append(None)
            for k, label, *_x in TOPICS:
                if MENU_GROUP[k] == g:
                    n += 1
                    self.lst.insert("end", f"    {n}. {menu_label(k)}")
                    self.rows.append(k)
        self.lst.pack(fill="x", pady=(2, 6))
        self.lst.bind("<<ListboxSelect>>", self._on_list)
        self.inp = ttk.LabelFrame(left, text="ค่าที่ใช้คำนวณ (แก้ได้ ผลคำนวณใหม่ทันที)", padding=6)
        self.inp.pack(fill="x")
        btns = ttk.Frame(left)
        btns.pack(fill="x", pady=4)
        ttk.Button(btns, text="↺ ค่าตัวอย่างจากสไลด์", command=self.reset_vals).pack(side="left")
        self.play_btn = ttk.Button(btns, text="▶ เล่นภาพเคลื่อนไหว", command=self.toggle_play)
        self.play_btn.pack(side="left", padx=6)
        ttk.Button(btns, text="⌖ มุมมองเริ่มต้น", command=lambda: self.redraw(refit=True)).pack(side="left")
        ttk.Button(left, text="{ } ดูโค้ดฟังก์ชันของเมนูนี้", command=self.show_code).pack(fill="x", pady=(0, 4))
        tf = ttk.LabelFrame(left, text="ผลคำนวณทีละขั้น", padding=4)
        tf.pack(fill="both", expand=True)
        self.txt = tk.Text(tf, width=58, wrap="word", font=FONT, relief="flat", bg="#f6f8fa", padx=6, pady=4)
        sb = ttk.Scrollbar(tf, command=self.txt.yview)
        self.txt.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt.pack(side="left", fill="both", expand=True)
        self.txt.tag_configure("h", font=FONT_B, foreground="#0a3069", spacing1=6)
        self.txt.tag_configure("m", font=MONO, foreground="#24292f", wrap="none")
        self.txt.tag_configure("ok", foreground=GREEN, font=FONT_B)
        self.txt.tag_configure("warn", foreground=RED, font=FONT_B)
        self.cv = tk.Canvas(self, bg="#fbfcfd", highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<Configure>", lambda e: self.redraw())
        self.cv.bind("<ButtonPress-1>", self._press)
        self.cv.bind("<B1-Motion>", self._drag)
        self.cv.bind("<MouseWheel>", self._wheel)
        self.bind("<Up>", lambda e: self._step_topic(-1))
        self.bind("<Down>", lambda e: self._step_topic(1))

    def _build_menubar(self):
        """แถบเมนูด้านบน: หนึ่งกลุ่มต่อหนึ่งเมนูย่อย คลิกแล้วเรียกฟังก์ชันของเมนูนั้น"""
        bar = tk.Menu(self)
        n = 0
        for g in GROUPS:
            sub = tk.Menu(bar, tearoff=False)
            for k, label, *_x in TOPICS:
                if MENU_GROUP[k] == g:
                    n += 1
                    sub.add_command(label=f"{n}. {menu_label(k)}", command=lambda k=k: self.select(k))
            bar.add_cascade(label=tr(g), menu=sub)
        self.config(menu=bar)

    def _on_list(self, _e=None):
        sel = self.lst.curselection()
        if not sel:
            return
        i = sel[0]
        if self.rows[i] is None:                    # คลิกหัวกลุ่ม -> เปิดเมนูแรกของกลุ่ม
            i += 1
        self.select(self.rows[i])

    def show_code(self):
        """เปิดหน้าต่างแสดงโค้ดของฟังก์ชันเมนูที่เลือกอยู่"""
        fn = MENU_FN[self.key]
        try:
            src = inspect.getsource(fn)
        except (OSError, TypeError):
            src = f"# {fn.__name__}"
        w = tk.Toplevel(self)
        w.title(f"{fn.__name__}()  —  {menu_label(self.key)}   {WM}")
        w.geometry("860x640")
        t = tk.Text(w, font=MONO, wrap="none", bg="#f6f8fa", padx=8, pady=6)
        sy = ttk.Scrollbar(w, command=t.yview)
        sx = ttk.Scrollbar(w, orient="horizontal", command=t.xview)
        t.config(yscrollcommand=sy.set, xscrollcommand=sx.set)
        sy.pack(side="right", fill="y")
        sx.pack(side="bottom", fill="x")
        t.pack(fill="both", expand=True)
        t.insert("1.0", src)
        t.config(state="disabled")
        w.code = t
        return w

    def _step_topic(self, d):
        if isinstance(self.focus_get(), (ttk.Spinbox, ttk.Entry, tk.Entry)):
            return
        keys = [k for k, *_ in TOPICS]
        self.select(keys[(keys.index(self.key) + d) % len(keys)])

    def select(self, key):
        self.key = key
        self.playing = False
        self.anim_t = None
        self.trans = None
        self.shown = None
        self.play_btn.config(text=tr("▶ เล่นภาพเคลื่อนไหว"))
        idx = self.rows.index(key)
        self.lst.selection_clear(0, "end")
        self.lst.selection_set(idx)
        self.lst.see(idx)
        for w in self.inp.winfo_children():
            w.destroy()
        self.vars = {}
        for row, (k, label, d, lo, hi, step) in enumerate(TOPIC[key][2]):
            ttk.Label(self.inp, text=label).grid(row=row, column=0, sticky="w", pady=1)
            var = tk.StringVar(value=f"{self.vals[key][k]:g}")
            sp = ttk.Spinbox(self.inp, from_=lo, to=hi, increment=step, textvariable=var, width=9,
                             command=lambda: self.recalc(animate=True))
            sp.grid(row=row, column=1, sticky="e", padx=(8, 0), pady=1)
            sp.bind("<KeyRelease>", lambda e: self.after_idle(lambda: self.recalc(animate=True)))
            sp.bind("<Return>", lambda e: self.recalc(animate=True))
            self.vars[k] = var
        self.inp.columnconfigure(0, weight=1)
        self.recalc(refit=True)

    def reset_vals(self):
        self.vals[self.key] = defaults(self.key)
        for k, var in self.vars.items():
            var.set(f"{self.vals[self.key][k]:g}")
        self.recalc(refit=True)

    def recalc(self, refit=False, animate=False):
        """คำนวณใหม่จากช่องกรอก · animate=True (ผู้ใช้กรอกค่าใหม่) = เล่นภาพจากค่าเดิมไปค่าใหม่เอง"""
        v = dict(self.vals[self.key])
        bad = []
        for k, var in self.vars.items():
            try:
                x = float(var.get())
                if not math.isfinite(x):
                    raise ValueError
                v[k] = x
            except ValueError:
                bad.append(k)
        self.txt.config(state="normal")
        self.txt.delete("1.0", "end")
        if bad:
            self.txt.insert("end", tr("กรอกตัวเลขให้ถูกต้อง: ") + ", ".join(bad), "warn")
            self.txt.config(state="disabled")
            return
        self.vals[self.key] = v
        try:
            self.out = compute(self.key, v)
        except (ValueError, ZeroDivisionError, OverflowError) as e:
            self.txt.insert("end", tr("คำนวณไม่ได้กับค่านี้: ") + str(e), "warn")
            self.txt.config(state="disabled")
            return
        old = self.shown
        if animate and not self.playing and old and any(abs(old[k] - v[k]) > 1e-12 for k in v):
            self.trans = {"from": old, "to": dict(v), "s": 0.0}      # เล่นเอง: ค่าเดิม → ค่าใหม่
            self._trans_frame()
            return
        self.trans = None
        self.shown = dict(v)
        self._show_text()
        self.redraw(refit=refit)

    def _trans_frame(self):
        """หนึ่งเฟรมของภาพที่เล่นเองหลังกรอกค่า (ราว 1 วินาที แล้วหยุดที่ค่าใหม่)"""
        tr_ = self.trans
        if tr_["s"] >= 1.0:
            self.trans = None
            self.recalc()
            return
        e = tr_["s"] * tr_["s"] * (3 - 2 * tr_["s"])            # ease in-out
        ints = {k for k, _l, d, *_x in TOPIC[self.key][2] if isinstance(d, int)}
        v = {}
        for k, b in tr_["to"].items():
            x = tr_["from"].get(k, b) + e * (b - tr_["from"].get(k, b))
            v[k] = round(x) if k in ints else x
        try:
            self.out = compute(self.key, v)
        except (ValueError, ZeroDivisionError, OverflowError):
            self.trans = None
            self.recalc()
            return
        self.shown = v
        y = self.txt.yview()[0]
        self._show_text()
        self.txt.yview_moveto(y)
        self.redraw()
        tr_["s"] = min(1.0, tr_["s"] + 0.04)

    def _show_text(self):
        self.txt.config(state="normal")
        self.txt.delete("1.0", "end")
        label, page, _ = TOPIC[self.key]
        self.txt.insert("end", f"{menu_label(self.key)}\n", "h")
        self.txt.insert("end", tr(f"ฟังก์ชัน {MENU_FN[self.key].__name__}() · จากสไลด์หน้า {page}") + "\n")
        for s, tag in self.out.text:
            self.txt.insert("end", s + "\n", tag)
        self.txt.config(state="disabled")

    # ---------------------------------------------------------------- ภาพเคลื่อนไหว
    def toggle_play(self):
        if not self.out or not self.out.anim:
            return
        self.trans = None
        self.playing = not self.playing
        self.play_btn.config(text=tr("⏸ หยุดภาพ") if self.playing else tr("▶ เล่นภาพเคลื่อนไหว"))
        if self.playing and self.out.anim in ("t", "path", "sweep"):
            self.anim_t = 0.0
        if not self.playing and self.out.anim == "sweep":
            self.recalc()                                   # หยุดแล้วกลับไปแสดงผลของค่าที่กรอก

    def _sweep_frame(self, s):
        """หนึ่งเฟรมของภาพเคลื่อนไหวแบบค่อย ๆ เปลี่ยนค่า (s = 0 → 1) โดยไม่แก้ค่าในช่องกรอก"""
        base = self.vals[self.key]
        v = {k: (a + s * (base[k] - a)) if k in self.out.sweep else base[k]
             for k, a in ((k, self.out.sweep.get(k)) for k in base)}
        v["_s"] = s
        self.out = compute(self.key, v)
        y = self.txt.yview()[0]
        self._show_text()
        self.txt.yview_moveto(y)
        self.redraw()

    def _tick(self):
        if getattr(self, "_tick_id", None):        # มีรอบเดียวเสมอ: เรียกซ้ำแล้วไม่ซ้อนรอบ (เดิมซ้อนจน update() ค้าง)
            self.after_cancel(self._tick_id)
        if not self.visible:                       # ซ่อนอยู่ในโปรแกรมรวม
            self._tick_id = self.after(appbase.HIDDEN_MS, self._tick)
            return
        try:
            o = self.out
            if self.trans:
                self._trans_frame()
            elif o and o.anim == "spin":
                self.phase += 0.04
                self.redraw()
            elif o and self.playing and o.anim == "t":
                self.anim_t = (self.anim_t or 0.0) + 0.02
                if self.anim_t > 2.0:
                    self.anim_t = 0.0
                self.vars["t"].set(f"{self.anim_t:.2f}")
                self.recalc()
            elif o and self.playing and o.anim == "sweep":
                self.anim_t = (self.anim_t or 0.0) + 0.0125         # 0 → 1 ใน ~3 วินาที แล้วค้างไว้ ~0.8 วินาที
                if self.anim_t > 1.25:
                    self.anim_t = 0.0
                self._sweep_frame(min(self.anim_t, 1.0))
            elif o and self.playing and o.anim == "path":
                self.anim_t = (self.anim_t or 0.0) + 1
                if self.anim_t >= len(o.values["poses"]) + 15:
                    self.anim_t = 0.0
                self.redraw()
        except Exception:                      # noqa: BLE001 — ภาพเคลื่อนไหวต้องไม่ทำให้หน้าต่างค้าง
            pass
        self._tick_id = self.after(40, self._tick)

    # ---------------------------------------------------------------- เมาส์
    def _press(self, e):
        self._m = (e.x, e.y)

    def _drag(self, e):
        x0, y0 = getattr(self, "_m", (e.x, e.y))
        self.view3.az -= (e.x - x0) * 0.4
        self.view3.el = max(-5.0, min(89.0, self.view3.el + (e.y - y0) * 0.3))
        self._m = (e.x, e.y)
        self.redraw()

    def _wheel(self, e):
        self.view3.dist *= 0.9 if e.delta > 0 else 1.1
        self.redraw()

    # ---------------------------------------------------------------- วาด
    def _scene(self):
        o = self.out
        items = list(o.scene)
        if self.key == "diff":
            ex = Out()
            poses = o.values["poses"]
            k = len(poses) - 1 if self.anim_t is None else min(int(self.anim_t), len(poses) - 1)
            diff_robot(ex, poses[k], o.values["L"], o.values["r"], o.values["wl"], o.values["wr"])
            items += ex.scene
        return items

    def _bounds(self, items):
        pts = [(0, 0, 0)]
        for it in items:
            kind = it[0]
            if kind in ("frame", "robot"):
                pts.append(apply_T(it[1], (0, 0, 0)))
                pts.append(apply_T(it[1], (0, 0, 0.3)))
            elif kind == "point":
                pts.append(it[1])
            elif kind == "arrow":
                pts += [it[1], it[2]]
            elif kind == "path":
                pts += list(it[1])
            elif kind == "person":
                pts += [it[1], (it[1][0], it[1][1], 1.7)]
            elif kind == "ring":
                c = apply_T(it[1], (0, 0, 0))
                pts += [(c[0] - it[4], c[1] - it[4], c[2] - it[4]), (c[0] + it[4], c[1] + it[4], c[2] + it[4])]
            elif kind == "wheel":
                c, r = it[1], it[2]
                pts += [(c[0] - r, c[1] - r, c[2] - r), (c[0] + r, c[1] + r, c[2] + r)]
        return pts

    def redraw(self, refit=False):
        cv = self.cv
        W, H = cv.winfo_width(), cv.winfo_height()
        if W < 50 or not self.out:
            return
        cv.delete("all")
        o = self.out
        if o.plot:
            self._draw_plot(cv, W, H, o.plot)
            self._draw_cards(cv, W, H)
            watermark.stamp(cv, W, H)
            return
        items = self._scene()
        if refit or self.view != self.key:
            self.view3.fit(self._bounds(items), o.view)
            self.view = self.key
        P = self.view3.projector(W, H)
        self._grid(cv, P, items)
        polys, lines = [], []
        for it in items:
            kind = it[0]
            if kind == "robot":
                T, color, (sx, sy, sz), wheels, spin = it[1:]
                if wheels == "diff":
                    rr = sz * 0.75
                    for side in (-1, 1):
                        for poly, col in cyl_faces((0, side * (sy / 2 + 0.02), rr), rr, 0.04, spin, "#30363d"):
                            polys.append(([apply_T(T, p) for p in poly], col))
                polys += box_faces(T, sx, sy, sz * 0.8, sz * 0.35 if wheels == "diff" else 0.0, color)
                front = [apply_T(T, p) for p in ((sx / 2, -sy / 4, sz * 1.16), (sx / 2, sy / 4, sz * 1.16),
                                                 (sx / 2 - sx * 0.18, 0, sz * 1.16))]
                polys.append((front, "#cf222e"))
            elif kind == "wheel":
                c, r, w, ph, col, axis, marks = it[1:]
                spin = 0.0
                if self.key == "enc" and o.values:
                    spin = self.phase * (min(o.values["spin2"], 40.0) if col == "#cf222e" else o.values["spin"]) * 0.25
                for poly, cc in cyl_faces(c, r, w, ph + spin, col, axis):
                    polys.append((poly, cc))
                for m in range(marks):
                    a = ph + spin + 2 * math.pi * m / max(marks, 1)
                    pa = (c[0] + r * 0.95 * math.cos(a), c[1] + w / 2 + 0.002, c[2] + r * 0.95 * math.sin(a))
                    pb = (c[0] + r * 0.35 * math.cos(a), c[1] + w / 2 + 0.002, c[2] + r * 0.35 * math.sin(a))
                    lines.append(("seg", pa, pb, "#ffffff" if col != "#8c959f" else "#24292f", "", False, 2))
            else:
                lines.append(it)
        proj = []
        for pts, col in polys:
            pp = [P(p) for p in pts]
            if all(pp):
                proj.append((sum(p[2] for p in pp) / len(pp), [c for p in pp for c in p[:2]], col))
        for _, flat, col in sorted(proj, key=lambda t: -t[0]):
            cv.create_polygon(*flat, fill=col, outline=shade(col, 0.7))
        for it in lines:
            self._draw_item(cv, P, it)
        self._draw_cards(cv, W, H)
        cv.create_text(W - 12, H - 30, anchor="se", fill=GREY, font=FONT,
                       text="ลากเมาส์ = หมุนมุมมอง · ล้อเมาส์ = ซูม · ↑/↓ = เปลี่ยนหัวข้อ")
        watermark.stamp(cv, W, H)

    def _grid(self, cv, P, items):
        pts = self._bounds(items)
        x0, x1 = math.floor(min(p[0] for p in pts)) - 1, math.ceil(max(p[0] for p in pts)) + 1
        y0, y1 = math.floor(min(p[1] for p in pts)) - 1, math.ceil(max(p[1] for p in pts)) + 1
        span = max(x1 - x0, y1 - y0)
        step = 1.0 if span >= 3 else 0.1 if span < 1.2 else 0.5
        x0, x1 = math.floor(x0 / step) * step, math.ceil(x1 / step) * step
        y0, y1 = math.floor(y0 / step) * step, math.ceil(y1 / step) * step

        def seg(a, b, col, w=1):
            pa, pb = P(a), P(b)
            if pa and pb:
                cv.create_line(pa[0], pa[1], pb[0], pb[1], fill=col, width=w)
        nx = int(round((x1 - x0) / step))
        ny = int(round((y1 - y0) / step))
        for i in range(nx + 1):
            x = x0 + i * step
            seg((x, y0, 0), (x, y1, 0), "#e1e6eb")
            p = P((x, y0 - step * 0.35, 0))
            if p and abs(x) > 1e-9:
                cv.create_text(p[0], p[1], text=f"{x:g}", fill="#8c959f", font=("Segoe UI", 8))
        for j in range(ny + 1):
            y = y0 + j * step
            seg((x0, y, 0), (x1, y, 0), "#e1e6eb")
            p = P((x0 - step * 0.35, y, 0))
            if p and abs(y) > 1e-9:
                cv.create_text(p[0], p[1], text=f"{y:g}", fill="#8c959f", font=("Segoe UI", 8))

    def _draw_item(self, cv, P, it):
        kind = it[0]
        if kind == "frame":
            T, name, size, thin = it[1:]
            o = apply_T(T, (0, 0, 0))
            po = P(o)
            for i, col in enumerate(AXIS):
                e = [0.0, 0.0, 0.0]
                e[i] = size
                pe = P(apply_T(T, e))
                if po and pe:
                    cv.create_line(po[0], po[1], pe[0], pe[1], fill=col, width=1 if thin else 3, arrow="last",
                                   arrowshape=(10, 12, 4), dash=(4, 3) if thin else None)
                    cv.create_text(pe[0] + 4, pe[1] - 2, anchor="sw", fill=col, font=FONT_B,
                                   text=f"{'xyz'[i]}{'_' + name if name else ''}")
            if po:
                cv.create_oval(po[0] - 3, po[1] - 3, po[0] + 3, po[1] + 3, fill="#24292f", outline="")
        elif kind in ("arrow", "seg"):
            a, b, col, label, dash, width = it[1:]
            pa, pb = P(a), P(b)
            if pa and pb:
                cv.create_line(pa[0], pa[1], pb[0], pb[1], fill=col, width=width, dash=(6, 4) if dash else None,
                               arrow="last" if kind == "arrow" and width >= 2 else None, arrowshape=(10, 12, 4))
                if label:
                    tid = cv.create_text((pa[0] + pb[0]) / 2 + 6, (pa[1] + pb[1]) / 2 - 6, anchor="sw", text=label,
                                         fill=col, font=FONT_B)
                    bb = cv.bbox(tid)
                    rid = cv.create_rectangle(bb[0] - 2, bb[1], bb[2] + 2, bb[3], fill="#ffffff", outline="")
                    cv.tag_raise(tid, rid)
        elif kind == "path":
            pts, col, dash = it[1:]
            flat = []
            for p in pts:
                q = P(p)
                if q:
                    flat += q[:2]
            if len(flat) >= 4:
                cv.create_line(*flat, fill=col, width=2, dash=(6, 4) if dash else None)
        elif kind == "point":
            p, col, label = it[1:]
            q = P(p)
            if q:
                cv.create_oval(q[0] - 5, q[1] - 5, q[0] + 5, q[1] + 5, fill=col, outline="white")
                if label:
                    cv.create_text(q[0] + 8, q[1] - 6, anchor="sw", text=label, fill=col, font=FONT_B)
        elif kind == "person":
            p, label = it[1:]
            feet, hip, neck, head = (P((p[0], p[1], z)) for z in (0.0, 0.85, 1.45, 1.62))
            if feet and head:
                for a, b in ((feet, hip), (hip, neck)):
                    cv.create_line(a[0], a[1], b[0], b[1], fill="#24292f", width=4)
                r = max(4, 900 / head[2] * 0.12 / 6)
                cv.create_oval(head[0] - r, head[1] - r, head[0] + r, head[1] + r, fill="#ffd8a8", outline="#24292f")
                for s in (-1, 1):
                    arm = P((p[0], p[1] + s * 0.25, 1.05))
                    if arm and neck:
                        cv.create_line(neck[0], neck[1], arm[0], arm[1], fill="#24292f", width=3)
                cv.create_oval(feet[0] - 4, feet[1] - 4, feet[0] + 4, feet[1] + 4, fill=RED, outline="")
                if label:
                    cv.create_text(head[0] + 10, head[1] - 8, anchor="sw", text=label, fill=RED, font=FONT_B)
        elif kind == "ring":
            T, axis, col, radius, label = it[1:]
            pts = []
            for k in range(49):
                a = 2 * math.pi * k / 48
                c, s = radius * math.cos(a), radius * math.sin(a)
                loc = {"z": (c, s, 0), "y": (c, 0, s), "x": (0, c, s)}[axis]
                q = P(apply_T(T, loc))
                if q:
                    pts += q[:2]
            if len(pts) >= 4:
                cv.create_line(*pts, fill=col, width=3)
                cv.create_text(pts[0] + 6, pts[1], anchor="w", text=label, fill=col, font=FONT_B)

    def _draw_cards(self, cv, W, H):
        """เมทริกซ์มุมบน: สีคอลัมน์ตรงกับสีแกนในภาพ"""
        x, y, line_h, rh = 12, 10, 0, 18
        for title, M, kind in self.out.cards:
            cells = [[f3(v) for v in row] for row in M]
            nrow, ncol = len(M), len(M[0])
            cw = max(len(c) for r in cells for c in r) * 7.6 + 12
            title = tr(title)
            wcard = max(ncol * cw + 30, len(title) * 7.5 + 16)
            hcard = nrow * rh + 34
            if x + wcard > W - 10 and x > 12:
                x, y, line_h = 12, y + line_h + 8, 0
            cv.create_rectangle(x, y, x + wcard, y + hcard, fill="#ffffff", outline="#d0d7de")
            cv.create_text(x + 8, y + 5, anchor="nw", text=title, font=FONT_B, fill="#24292f")
            top, bot = y + 26, y + 26 + nrow * rh
            for bx, d in ((x + 8, 1), (x + 20 + ncol * cw, -1)):
                cv.create_line(bx + 5 * d, top, bx, top, bx, bot, bx + 5 * d, bot, fill="#24292f", width=2)
            for i, row in enumerate(cells):
                for j, c in enumerate(row):
                    cv.create_text(x + 14 + (j + 1) * cw, top + i * rh + 1, anchor="ne", text=c, font=MONO,
                                   fill=self._cell_color(kind, i, j, nrow, ncol))
            line_h = max(line_h, hcard)
            x += wcard + 8
        if any(k in ("tf", "rot", "rot3") for _, _, k in self.out.cards):
            cv.create_text(14, y + line_h + 6, anchor="nw", fill=GREY, font=FONT,
                           text="สีคอลัมน์ = แกนของเฟรมลูกในภาพ: แดง = x · เขียว = y · น้ำเงิน = z · ส้ม = ตำแหน่ง (Translation)")

    @staticmethod
    def _cell_color(kind, i, j, nrow, ncol):
        if kind == "tf":
            if i == nrow - 1:
                return "#8c959f"                       # แถวล่าง 0 0 (0) 1
            if j == ncol - 1:
                return ORANGE                          # คอลัมน์สุดท้าย = ตำแหน่ง
            return AXIS[j]
        if kind in ("rot", "rot3"):
            return AXIS[j]
        return "#24292f"

    def _draw_plot(self, cv, W, H, plot):
        rows, target, st = plot["rows"], plot["target"], plot["stats"]
        ml, mr, mt = 70, 30, 150
        gh = (H - mt - 90) * 0.62
        ph = (H - mt - 90) * 0.38 - 30
        pw = W - ml - mr
        T = rows[-1][0]
        vmax = max(max(r[1] for r in rows), target) * 1.15 + 0.1
        X = lambda t: ml + t / T * pw
        for (y0, h, ymax, title, unit, series, color) in (
                (mt, gh, vmax, "ความเร็วล้อ (rad/s): เป้าหมาย vs ที่วัดได้", "rad/s", [r[1] for r in rows], BLUE),
                (mt + gh + 40, ph, 255, "สัญญาณควบคุม PWM (0–255)", "PWM", [r[2] for r in rows], ORANGE)):
            Y = lambda v, y0=y0, h=h, ymax=ymax: y0 + h - v / ymax * h
            cv.create_rectangle(ml, y0, ml + pw, y0 + h, outline="#d0d7de", fill="#ffffff")
            cv.create_text(ml, y0 - 6, anchor="sw", text=title, font=FONT_B)
            for k in range(6):
                v = ymax * k / 5
                cv.create_line(ml, Y(v), ml + pw, Y(v), fill="#eef1f4")
                cv.create_text(ml - 6, Y(v), anchor="e", text=f"{v:.0f}" if ymax > 20 else f"{v:.1f}",
                               fill=GREY, font=("Segoe UI", 8))
            pts = []
            for (t, *_), val in zip(rows, series):
                if t <= plot.get("upto", 1.0) * T + 1e-9:     # ระหว่างเล่นภาพเคลื่อนไหว วาดถึงเวลาปัจจุบัน
                    pts += [X(t), Y(val)]
            if unit == "rad/s":
                cv.create_line(ml, Y(target), ml + pw, Y(target), fill=GREEN, width=2, dash=(6, 4))
                cv.create_text(ml + pw - 4, Y(target) - 4, anchor="se", text=f"Setpoint {target:g}", fill=GREEN,
                               font=FONT_B)
            if len(pts) >= 4:
                cv.create_line(*pts, fill=color, width=2)
        for k in range(int(T) + 1):
            cv.create_text(X(k), mt + gh + ph + 52, text=f"{k}", fill=GREY, font=("Segoe UI", 8))
        cv.create_text(ml + pw / 2, mt + gh + ph + 68, text="เวลา (s)", fill=GREY)
        col = RED if st["osc"] else (GREEN if abs(st["err"]) < 0.2 else ORANGE)
        cv.create_text(ml + pw, mt - 30, anchor="se", fill=col, font=FONT_B,
                       text=f"เฉลี่ย {st['avg']:.2f} rad/s · error {st['err']:.2f} · PWM {st['pwm']:.1f}"
                            + ("  · แกว่ง" if st["osc"] else ""))

    # ---------------------------------------------------------------- ภาษา
    def export_state(self):
        return {"key": self.key, "vals": self.vals}


# ======================================================================== คำแปลภาษาอังกฤษ
EN = {
    "คณิตศาสตร์หุ่นยนต์ 3 มิติ — Robot Math (สไลด์ RCV หน้า 71–99)": "Robot Math 3D (RCV slides, pages 71–99)",
    "เมนู": "Menu",
    "ตำแหน่งและพิกัด": "Position and coordinates",
    "การหมุนและการแปลงพิกัด": "Rotation and transforms",
    "การเคลื่อนที่ของล้อ (Kinematics)": "Wheel motion (kinematics)",
    "มอเตอร์และการควบคุม": "Motors and control",
    "{ } ดูโค้ดฟังก์ชันของเมนูนี้": "{ } View this menu's function code",
    "ฟังก์ชัน": "Function",
    "ค่าที่ใช้คำนวณ (แก้ได้ ผลคำนวณใหม่ทันที)": "Inputs (edit; results update immediately)",
    "↺ ค่าตัวอย่างจากสไลด์": "↺ Slide example values",
    "▶ เล่นภาพเคลื่อนไหว": "▶ Play animation",
    "⏸ หยุดภาพ": "⏸ Pause",
    "⌖ มุมมองเริ่มต้น": "⌖ Reset view",
    "ผลคำนวณทีละขั้น": "Step-by-step results",
    "ลากเมาส์ = หมุนมุมมอง · ล้อเมาส์ = ซูม · ↑/↓ = เปลี่ยนหัวข้อ": "Drag = rotate view · wheel = zoom · ↑/↓ = change topic",
    "สีคอลัมน์ = แกนของเฟรมลูกในภาพ: แดง = x · เขียว = y · น้ำเงิน = z · ส้ม = ตำแหน่ง (Translation)":
        "Column colours = child-frame axes in the view: red = x · green = y · blue = z · orange = position (translation)",
    "กรอกตัวเลขให้ถูกต้อง: ": "Enter valid numbers: ",
    "คำนวณไม่ได้กับค่านี้: ": "Cannot calculate with these values: ",
    "จากสไลด์หน้า": "From slide page",
    "หน้า": "page",
    # topics
    "ตำแหน่งและทิศทาง (Pose) · เรเดียน": "Position and heading (pose) · radians",
    "Translation Vector (เวกเตอร์การย้ายตำแหน่ง)": "Translation vector",
    "ตำแหน่งคนที่หุ่นยนต์มองเห็น (P_W = T + P_R)": "Position of a person the robot sees (P_W = T + P_R)",
    "Rotation Matrix 2 มิติ": "2D rotation matrix",
    "Transformation Matrix 2 มิติ (หมุน + เลื่อน)": "2D transformation matrix (rotate + translate)",
    "TF2 Chain 3 มิติ: map → base → camera → person": "3D TF2 chain: map → base → camera → person",
    "Euler Angles · Rotation Matrix · Quaternion": "Euler angles · rotation matrix · quaternion",
    "Static / Dynamic Transform (TF2)": "Static / dynamic transform (TF2)",
    "Kinematics ล้อแบบ Differential + Odometry": "Differential-drive kinematics + odometry",
    "Mecanum Kinematics": "Mecanum kinematics",
    "Encoder → rpm → rad/s": "Encoder → rpm → rad/s",
    "PID ควบคุมความเร็วมอเตอร์": "PID motor speed control",
    # inputs
    "θ (องศา)": "θ (deg)", "จุดเริ่ม x₁ (m)": "Start x₁ (m)", "จุดเริ่ม y₁ (m)": "Start y₁ (m)",
    "จุดปลาย x₂ (m)": "End x₂ (m)", "จุดปลาย y₂ (m)": "End y₂ (m)",
    "หุ่นยนต์ในแผนที่ x_R (m)": "Robot on map x_R (m)", "หุ่นยนต์ในแผนที่ y_R (m)": "Robot on map y_R (m)",
    "คนในพิกัดหุ่นยนต์ x (m)": "Person in robot frame x (m)", "คนในพิกัดหุ่นยนต์ y (m)": "Person in robot frame y (m)",
    "P' x (พิกัดหุ่นยนต์)": "P' x (robot frame)", "P' y (พิกัดหุ่นยนต์)": "P' y (robot frame)",
    "θ หุ่นยนต์ (องศา)": "Robot θ (deg)", "T_x หุ่นยนต์ (m)": "Robot T_x (m)", "T_y หุ่นยนต์ (m)": "Robot T_y (m)",
    "วัตถุในพิกัดหุ่นยนต์ x (m)": "Object in robot frame x (m)", "วัตถุในพิกัดหุ่นยนต์ y (m)": "Object in robot frame y (m)",
    "base ในแผนที่ x (m)": "base on map x (m)", "base ในแผนที่ y (m)": "base on map y (m)",
    "base หันมุม yaw (องศา)": "base yaw (deg)", "กล้องบนฐาน x (m)": "camera on base x (m)",
    "กล้องบนฐาน y (m)": "camera on base y (m)", "กล้องบนฐาน z (m)": "camera on base z (m)",
    "กล้องก้ม (+) / เงย (−) (องศา)": "camera tilt down (+) / up (−) (deg)",
    "คนในกรอบกล้อง x (m)": "person in camera frame x (m)", "คนในกรอบกล้อง y (m)": "person in camera frame y (m)",
    "คนในกรอบกล้อง z (m)": "person in camera frame z (m)",
    "Roll φ หมุนรอบ X (องศา)": "Roll φ about X (deg)", "Pitch θ หมุนรอบ Y (องศา)": "Pitch θ about Y (deg)",
    "Yaw ψ หมุนรอบ Z (องศา)": "Yaw ψ about Z (deg)",
    "เวลา t (s): 0 → 2": "Time t (s): 0 → 2", "Static: กล้องสูงจากฐาน (m)": "Static: camera height above base (m)",
    "ω_L ล้อซ้าย (rad/s)": "ω_L left wheel (rad/s)", "ω_R ล้อขวา (rad/s)": "ω_R right wheel (rad/s)",
    "r รัศมีล้อ (m)": "r wheel radius (m)", "L ระยะห่างล้อ (m)": "L wheel track (m)", "จำนวนขั้น": "Steps",
    "v_x เดินหน้า (m/s)": "v_x forward (m/s)", "v_y ไปทางซ้าย (m/s)": "v_y to the left (m/s)",
    "ω_z หมุนตัว (rad/s)": "ω_z rotation (rad/s)",
    "L_x ศูนย์กลาง→ล้อ แนว X (m)": "L_x centre → wheel along X (m)",
    "L_y ศูนย์กลาง→ล้อ แนว Y (m)": "L_y centre → wheel along Y (m)",
    "พัลส์ที่นับได้ในช่วงเวลา": "Pulses counted in window", "ช่วงเวลานับ (ms)": "Counting window (ms)",
    "Encoder (พัลส์/รอบ, PPR)": "Encoder (pulses/rev, PPR)", "อัตราทดเกียร์ (1 : n)": "Gear ratio (1 : n)",
    "รัศมีล้อ (m)": "Wheel radius (m)", "เป้าหมาย (rad/s)": "Target (rad/s)", "เวลาจำลอง (s)": "Simulated time (s)",
    # output phrases
    "Pose ของหุ่นยนต์ (2 มิติ)": "Robot pose (2D)", "แปลงองศา → เรเดียน": "Degrees → radians",
    "หุ่นยนต์หันไปทาง:": "Robot faces:", "+x (ไปทางขวา)": "+x (right)", "+y (ขึ้นด้านบน)": "+y (up)",
    "−x (ไปทางซ้าย)": "−x (left)", "−y (ลงด้านล่าง)": "−y (down)", "วัดจากแกน x ทวนเข็มนาฬิกา": "anticlockwise from the x axis",
    "ตัวอย่างในสไลด์": "Slide examples", "→ หันไป": "→ faces",
    "Translation Vector คือการย้ายตำแหน่งจากจุดหนึ่งไปอีกจุดหนึ่ง": "A translation vector moves a position from one point to another",
    "ไปทางขวา": "to the right", "ไปทางซ้าย": "to the left", "ไม่เลื่อน": "no shift", "ขึ้น": "up", "ลง": "down",
    "ระยะทาง": "Distance", "ทิศ": "direction",
    "ทิศทาง θ ไม่เปลี่ยน (Translation อย่างเดียว ไม่มีการหมุน)": "Heading θ is unchanged (translation only, no rotation)",
    "ตรงกับสไลด์หน้า": "matches slide page", "ค่าตัวอย่างในสไลด์หน้า": "Slide example on page",
    "ขั้นตอน (หุ่นยนต์หันไป +x, θ = 0)": "Steps (robot facing +x, θ = 0)",
    "1) หุ่นยนต์รู้ตำแหน่งตัวเองในแผนที่": "1) The robot knows its own position on the map",
    "2) กล้อง/เซนเซอร์เห็นคนในพิกัดหุ่นยนต์": "2) The camera/sensor sees the person in robot coordinates",
    "→ ใช้เป็น Translation Vector T": "→ used as translation vector T",
    "3) แปลงไปพิกัดโลก:": "3) Convert to world coordinates:", "คนอยู่ที่": "The person is at", "ในแผนที่": "on the map",
    "ถ้าหุ่นยนต์หันมุม θ ≠ 0 ต้องหมุนก่อน → ดูหัวข้อ 5 Transformation Matrix":
        "If the robot heading θ ≠ 0, rotate first → see topic 5, transformation matrix",
    "หมุนจุดจากพิกัดหุ่นยนต์ (P') ไปพิกัดโลก (P)": "Rotate a point from robot coordinates (P') to world coordinates (P)",
    "แทนค่าทีละแถว": "Substitute row by row",
    "ความยาวเท่าเดิม:": "Length is unchanged:", "(การหมุนไม่ยืด/หด)": "(rotation does not stretch or shrink)",
    "Transformation Matrix = Rotation Matrix + Translation Vector": "Transformation matrix = rotation matrix + translation vector",
    "ใช้แปลงตำแหน่งวัตถุที่เซนเซอร์ตรวจพบ (พิกัดหุ่นยนต์) ให้เป็นตำแหน่งบนแผนที่โลก":
        "Converts an object detected by a sensor (robot coordinates) into a position on the world map",
    "สมการหลัก (Transformation Composition)": "Main equation (transformation composition)",
    "① T^camera_person = ตำแหน่งคนในกรอบกล้อง (ผลจากการตรวจจับด้วย AI)":
        "① T^camera_person = person in the camera frame (from AI detection)",
    "② T^base_camera = ตำแหน่ง/มุมกล้องเทียบกับฐานหุ่นยนต์ (Static: ติดตั้งคงที่)":
        "② T^base_camera = camera position/angle relative to the robot base (static: fixed mount)",
    "③ T^map_base = ตำแหน่ง/มุมหุ่นยนต์ในแผนที่ (Dynamic: จาก SLAM/AMCL/Odometry)":
        "③ T^map_base = robot position/heading on the map (dynamic: from SLAM/AMCL/odometry)",
    "ขั้นที่ 1:": "Step 1:", "ขั้นที่ 2:": "Step 2:", "(สไลด์หน้า 77)": "(slide page 77)", "(สไลด์หน้า 78)": "(slide page 78)",
    "คนอยู่ในกรอบหุ่นยนต์": "Person in the robot frame", "ตำแหน่งคนในแผนที่": "Person on the map",
    "ขั้นที่ 1 ตรงกับสไลด์หน้า 77:": "Step 1 matches slide page 77:",
    "สไลด์หน้า 78 เขียนผลไว้ (4.882, 3.250, 2.000) แต่คูณเมทริกซ์ในสไลด์เองจะได้":
        "Slide page 78 gives (4.882, 3.250, 2.000), but multiplying the slide's own matrices gives",
    "และ": "and",
    "เมทริกซ์การหมุนแต่ละแกน": "Rotation matrix for each axis",
    "ประกอบการหมุน: R = Rz(ψ) · Ry(θ) · Rx(φ)": "Compose the rotations: R = Rz(ψ) · Ry(θ) · Rx(φ)",
    "คอลัมน์ 1/2/3 ของ R = ทิศของแกน x/y/z ของหุ่นยนต์ เมื่อมองจากโลก":
        "Columns 1/2/3 of R = directions of the robot's x/y/z axes, seen from the world",
    "(ต้องเท่ากับ 1: Unitary)": "(must equal 1: unitary)",
    "แปลง q กลับเป็นเมทริกซ์ได้ R เดียวกัน": "converting q back gives the same matrix R",
    "q กับ R ไม่ตรงกัน": "q and R do not match",
    "Gimbal Lock: Pitch = ±90° แกน Roll ซ้อนทับแกน Yaw (วงแหวนแดงทับวงน้ำเงิน) สูญเสียการควบคุม 1 องศาอิสระ · Quaternion ไม่มีปัญหานี้":
        "Gimbal lock: at pitch = ±90° the roll axis lines up with the yaw axis (red ring on the blue ring); "
        "one degree of freedom is lost · quaternions do not have this problem",
    "ลองตั้ง Pitch = 90° จะเห็น Gimbal Lock: วงแหวน Roll (แดง) ซ้อนกับวงแหวน Yaw (น้ำเงิน)":
        "Try pitch = 90° to see gimbal lock: the roll ring (red) lines up with the yaw ring (blue)",
    "Static Transform (คงที่): base_link → camera_link": "Static transform (fixed): base_link → camera_link",
    "กล้องติดอยู่สูงจากฐาน": "The camera is mounted", "m ไม่เปลี่ยนตามเวลา → ส่งครั้งเดียว (latched)":
        "m above the base and does not change → sent once (latched)",
    "Dynamic Transform (เปลี่ยนตามเวลา): map → base_link ที่": "Dynamic transform (changes over time): map → base_link at",
    "หุ่นยนต์อยู่ที่": "The robot is at", "หันมุม": "heading",
    "อัปเดตต่อเนื่อง 10–50 Hz จาก /odom, SLAM, AMCL, EKF": "updated continuously at 10–50 Hz from /odom, SLAM, AMCL, EKF",
    "ตำแหน่งตามเวลา (จากสไลด์):": "Position over time (from the slide):",
    "ตรงกับสไลด์หน้า 82: T^map_base(t2) มี cos45° = sin45° = 0.707 และตำแหน่ง (4.0, 2.2)":
        "matches slide page 82: T^map_base(t2) has cos45° = sin45° = 0.707 and position (4.0, 2.2)",
    "กล้องในแผนที่ = T^map_base · T^base_camera →": "Camera on the map = T^map_base · T^base_camera →",
    "Forward Kinematics (ล้อ → การเคลื่อนที่)": "Forward kinematics (wheels → motion)",
    "ω_L = ω_R → เดินตรง · ω_L < ω_R → เลี้ยวซ้าย · ω_L > ω_R → เลี้ยวขวา":
        "ω_L = ω_R → straight · ω_L < ω_R → turn left · ω_L > ω_R → turn right",
    "เดินหน้าตรง": "straight ahead", "ถอยตรง": "straight back", "อยู่กับที่": "stationary", "หมุนรอบตัว": "spin in place",
    "เลี้ยวซ้าย": "turning left", "เลี้ยวขวา": "turning right", "รัศมีเลี้ยว": "turn radius",
    "Inverse Kinematics (การเคลื่อนที่ → ล้อ) ตรวจย้อนกลับ": "Inverse kinematics (motion → wheels), back-check",
    "Odometry: อัปเดตตำแหน่ง": "Odometry: update the position", "ขั้น ขั้นละ": "steps of", "(รวม": "(total",
    "ขั้น": "step", "ตำแหน่งสุดท้าย": "Final pose", "(สุดท้าย)": "(final)",
    "Inverse Kinematics ของ Mecanum (สไลด์หน้า 88)": "Mecanum inverse kinematics (slide page 88)",
    "FL หน้าซ้าย": "FL front-left", "FR หน้าขวา": "FR front-right", "RL หลังซ้าย": "RL rear-left", "RR หลังขวา": "RR rear-right",
    "ตรวจย้อน (Forward Kinematics):": "Back-check (forward kinematics):",
    "ทดลอง: v_y อย่างเดียว = สไลด์ข้าง (ล้อหมุนสวนกันเป็นคู่ทแยง) · ω_z อย่างเดียว = หมุนรอบตัว":
        "Try: v_y only = strafe (diagonal wheel pairs turn in opposite directions) · ω_z only = spin in place",
    "ω ล้อ (rad/s)": "Wheel ω (rad/s)", "การเคลื่อนที่สุทธิ (v_x, v_y)": "Net motion (v_x, v_y)",
    "พัลส์ต่อ 1 รอบล้อ": "Pulses per wheel revolution", "พัลส์/รอบมอเตอร์ × เกียร์": "pulses/motor rev × gear",
    "พัลส์ต่อ 1 รอบล้อ ": "pulses per wheel revolution", "ความเร็วรอบ (rpm)": "Rotational speed (rpm)",
    "ความเร็วเชิงมุม (rad/s)": "Angular speed (rad/s)", "ความเร็วผิวล้อ": "Wheel surface speed",
    "ความละเอียด: 1 พัลส์ =": "Resolution: 1 pulse =", "→ ค่าที่วัดได้กระโดดทีละขั้นนี้": "→ measured values jump in these steps",
    "โค้ดในสไลด์:": "Code on the slide:",
    "48 พัลส์/100 ms ≈ 7.83 rad/s: ใกล้ความเร็วที่วัดได้ในสไลด์หน้า 98 (7.68–7.84 rad/s ที่ Kp = 28)":
        "48 pulses/100 ms ≈ 7.83 rad/s: close to the speed measured on slide page 98 (7.68–7.84 rad/s at Kp = 28)",
    "เกียร์": "Gear", "ล้อ": "Wheel",
    "PID: e(t) = Setpoint − Feedback": "PID: e(t) = setpoint − feedback",
    "(คำนวณทุก 100 ms, PWM 0–255)": "(every 100 ms, PWM 0–255)",
    "P = ตอบสนองตาม Error ปัจจุบัน · I = แก้ Error ที่สะสมในอดีต · D = คาดการณ์แนวโน้ม ช่วยลดการแกว่ง":
        "P = reacts to the current error · I = removes accumulated error · D = predicts the trend, reduces oscillation",
    "ผลหลังเข้าที่": "Result after settling", "ความเร็วเฉลี่ย": "Average speed", "(ช่วง": "(range",
    "Error เฉลี่ย": "Average error", "PWM เฉลี่ย": "Average PWM",
    "P อย่างเดียว (Ki = 0) มี steady-state error เสมอ:": "P only (Ki = 0) always leaves a steady-state error:",
    "แกว่ง (oscillation): ลด Kp หรือเพิ่ม Kd": "Oscillating: lower Kp or raise Kd",
    "เสถียร และเข้าใกล้เป้าหมาย": "Stable and close to the target",
    "เสถียร แต่ยังไม่ถึงเป้าหมาย → เพิ่ม Ki เพื่อกำจัด steady-state error":
        "Stable but short of the target → raise Ki to remove the steady-state error",
    "เทียบค่าที่ทดลองในสไลด์ (หน้า 98–99)": "Compare with the gains tested on the slides (pages 98–99)",
    "ความเร็ว": "Speed", "สถานะ": "Status", "แกว่ง": "oscillates", "เสถียร": "stable",
    "(โมเดลมอเตอร์ K = ": "(Motor model K = ", "rad/s ต่อ PWM,": "rad/s per PWM,",
    "s ปรับให้ตรงผลในสไลด์ · Encoder 11 PPR × เกียร์ 35)": "s, fitted to the slide results · encoder 11 PPR × gear 35)",
    "ความเร็วล้อ (rad/s): เป้าหมาย vs ที่วัดได้": "Wheel speed (rad/s): target vs measured",
    "สัญญาณควบคุม PWM (0–255)": "Control signal PWM (0–255)", "เวลา (s)": "Time (s)", "เฉลี่ย": "average",
    "ทวนเข็มนาฬิกา": "anticlockwise", "ตามเข็มนาฬิกา": "clockwise", "สไลด์": "slide",
}
i18n.add(EN)
i18n.install()


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:                          # noqa: BLE001
        pass
    if "--lang" in sys.argv[1:-1]:
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    if "--check" in sys.argv:
        ok = True
        for name, got, want, good in slide_examples():
            ok &= good
            print(f"{'✔' if good else '✘'} {tr(name):<48} {tuple(round(g, 3) for g in got)}  "
                  f"{tr('สไลด์')} {want}")
        print(WM)
        sys.exit(0 if ok else 1)
    state = None
    while True:
        app = MathApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
