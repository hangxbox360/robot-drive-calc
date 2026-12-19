"""
drive_sim3d.py — แบบจำลอง 3 มิติ + ระบบควบคุม สำหรับทดสอบระบบขับเคลื่อนหุ่นยนต์
(Tkinter ล้วน ไม่ต้องติดตั้งไลบรารีเพิ่ม)

รันเดี่ยว:     python drive_sim3d.py
หรือเปิดจาก:   python drive_gui.py  -> ปุ่ม "เปิดแบบจำลอง 3D"

ระบบขับเคลื่อน 6 แบบ:
  Differential 2 ล้อ + ล้อพยุง · Skid-steer 4WD · Ackermann · Mecanum
  สายพาน · สายพาน + Flipper
สถานการณ์ 11 แบบ:
  สนามรวม · ทางลาด · ไต่ลาดหลายระดับ · ขั้นต่างระดับ · บันได · ข้ามช่องว่าง
  ช่องแคบ · พื้นผิว 7 แบบ · สลาลอม · หมุนรอบตัว · ภารกิจเก็บกู้วัตถุระเบิด

ควบคุม (ใช้ได้ทั้งแป้นไทย/อังกฤษ):
  W/S เดินหน้า/ถอยหลัง   A/D เลี้ยว (Mecanum: A/D = สไลด์ข้าง, Q/E = หมุนตัว)
  Q/E Flipper ขึ้น/ลง (สายพาน + Flipper)   Space หยุด   R รีเซ็ต
  เมาส์ลาก = หมุนกล้อง, ล้อเมาส์ = ซูม

แบบจำลองฟิสิกส์อย่างง่าย (ใช้ทดสอบแนวคิด ไม่ใช่ผลวิเคราะห์ละเอียด):
  - แยกซ้าย/ขวา มวลข้างละ M/2; Mecanum มีแกนด้านข้างเพิ่ม; Ackermann เลี้ยวด้วยมุมล้อหน้า
  - แรงขับจำกัดด้วย แรงบิดสูงสุด 3×nominal, P_max/ω, เส้น torque-speed, แรงยึดเกาะ μ·N
  - แรงต้าน: rolling (ตามพื้นผิว), ทางชัน, การเลี้ยวแบบไถล (skid-steer)
  - ข้ามขั้น / ช่องว่าง ตัดสินด้วยเกณฑ์เรขาคณิตของแต่ละระบบขับ
  - ค่าพื้นผิวและสัมประสิทธิ์ต่าง ๆ เป็นค่าประมาณเพื่อการเรียนรู้
"""
import json
import math
import os
import sys
import time
import tkinter as tk
from tkinter import ttk

import appbase
import gamepad
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr
from drive_calc import Requirement, Motor, battery, forces

i18n.install()

G = 9.81
FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
# วิธีใช้จอย: {L1} {R2} {triangle} … ถูกแทนด้วยชื่อปุ่มของจอยที่เลือก (PS4 หรือ Xbox)
PAD_HELP = {
    "th": ("{L1} ค้าง = เดินหน้า · {R1} ค้าง = ถอยหลัง · ปล่อย = หยุด\n"
           "{cross} = เพิ่มความเร็ว 1 ระดับ (มี 4 ระดับ: 25/50/75/100%) · ไม่กด = ความเร็วคงที่\n"
           "{circle} = หยุดทันที (กลับระดับ 1) · อนาล็อกซ้าย = เลี้ยว (Mecanum: สไลด์ข้าง)\n"
           "อนาล็อกขวา = หมุนกล้อง (Mecanum: หมุนตัว) · ลูกศรขึ้น/ลง = Flipper\n"
           "{L2} ค้าง = โหมดเครื่องยิง: อนาล็อกขวา = เล็ง · {R2} = ยิง (ไม่กด {L2} ยิงไม่ได้)\n"
           "{triangle} = มุมมอง · {square} = กล้องตรง · {options} = รีเซ็ต · ไม่มีจอย: G ค้าง + IJKL เล็ง + F ยิง"),
    "en": ("Hold {L1} = forward · hold {R1} = reverse · release = stop\n"
           "{cross} = one speed level up (4 levels: 25/50/75/100%) · not pressed = speed stays the same\n"
           "{circle} = stop now (back to level 1) · left stick = steer (Mecanum: strafe)\n"
           "Right stick = turn the camera (Mecanum: rotate) · D-pad up/down = flipper\n"
           "Hold {L2} = launcher mode: right stick = aim · {R2} = fire (no {L2}, no firing)\n"
           "{triangle} = view · {square} = centre camera · {options} = reset · No pad: hold G + IJKL aim + F fire"),
}


def load_pad_style():
    return gamepad.load_style()


def save_pad_style(style):
    gamepad.save_style(style)


def L(th, en):
    """ข้อความที่มีชื่อปุ่มจอยแทรกอยู่: เลือกภาษาเองแทนการแปลทีละวลี"""
    return en if i18n.get_lang() == "en" else th


PHONE_HINT = "กดเปิด แล้วเปิดลิงก์ที่ขึ้นบนมือถือ (มือถือต้องต่อ Wi-Fi วงเดียวกับคอม)"
CAM_LIMIT = math.radians(30)        # หมุนกล้องบนหุ่นยนต์ได้ ±30° (แพนและก้มเงย)
CAM_RATE = math.radians(45)         # ความเร็วหมุนกล้องเมื่อกดค้าง (องศา/วินาที)
VIEWS = ("ติดตาม (มุมมองบุคคลที่ 3)", "กล้องบนหุ่นยนต์ (FPV)", "มุมสูง (มองจากด้านบน)")
GREEN, RED, BLUE, ORANGE, GREY = "#1a7f37", "#cf222e", "#0969da", "#bc4c00", "#57606a"
FLIPPER_LEN = 0.306              # m (ตามเอกสาร)
# เครื่องยิง (Disruptor) บนหุ่นยนต์ EOD: กด L2 ค้าง = โหมดเครื่องยิง · อนาล็อกขวา = เล็ง · R2 = ยิง
AIM_PAN = math.radians(120)      # หันซ้าย/ขวาได้ ±120°
AIM_TILT = (math.radians(-10), math.radians(45))
AIM_RATE = math.radians(60)      # องศา/วินาที เมื่อโยกอนาล็อกสุด
SHOT_SPEED = 9.0                 # m/s ความเร็วกระสุนที่ปากลำกล้อง
AMMO = 10
FIRE_COOLDOWN = 0.6              # วินาที
SPEED_LEVELS = 4                 # จอย: กด ✕ (Xbox: A) เพิ่มทีละระดับ = 25 / 50 / 75 / 100 % ของความเร็วสั่งสูงสุด
TARGET_SIZE = 0.3

# ---------------------------------------------------------------- ระบบขับเคลื่อน
# grip = ตัวคูณแรงยึดเกาะ, drive_frac = สัดส่วนน้ำหนักบนล้อขับ, turn = ตัวคูณแรงต้านการเลี้ยว
# step/gap: ล้อ = ตัวคูณของรัศมี r, สายพาน = ใช้ความยาวสายพาน
DRIVES = {
    "diff": dict(name="Differential 2 ล้อ + ล้อพยุง", short="Diff 2 ล้อ", kind="diff",
                 grip=1.0, drive_frac=0.8, turn=0.0, step=0.6, gap=1.2, crr_k=1.0, eff=1.0),
    "skid4": dict(name="Skid-steer 4 ล้อ (4WD)", short="Skid 4WD", kind="skid4",
                  grip=1.0, drive_frac=1.0, turn=0.6, step=0.9, gap=1.6, crr_k=1.0, eff=1.0),
    "ackermann": dict(name="Ackermann (เลี้ยวแบบรถยนต์)", short="Ackermann", kind="ackermann",
                      grip=1.0, drive_frac=0.5, turn=0.0, step=0.9, gap=1.6, crr_k=1.0, eff=1.0),
    "mecanum": dict(name="Mecanum 4 ล้อ (เคลื่อนที่ทุกทิศ)", short="Mecanum", kind="mecanum",
                    grip=0.5, drive_frac=1.0, turn=0.0, step=0.35, gap=0.8, crr_k=1.5, eff=0.85),
    "track": dict(name="สายพาน (ไม่มี Flipper)", short="สายพาน", kind="track",
                  grip=1.0, drive_frac=1.0, turn=1.0, step=1.0, gap=0.45, crr_k=1.0, eff=1.0),
    "hybrid": dict(name="สายพาน + Flipper (Hybrid)", short="สายพาน+Flipper", kind="hybrid",
                   grip=1.0, drive_frac=1.0, turn=1.0, step=1.0, gap=0.45, crr_k=1.0, eff=1.0),
}

# ---------------------------------------------------------------- พื้นผิว
# key: (ชื่อ, Crr ล้อ, Crr สายพาน, μ ล้อ, μ สายพาน, สี)   ("req" = ใช้ค่า Crr จากหน้าหลัก)
SURFACES = {
    "req": ("ค่าจากหน้าหลัก", None, None, 0.8, 1.0, "#e8efe6"),
    "concrete": ("คอนกรีต", 0.02, 0.04, 0.80, 0.80, "#c9c9c4"),
    "grass_s": ("หญ้าสั้น", 0.08, 0.07, 0.55, 0.70, "#9ccc65"),
    "grass_t": ("หญ้าสูง", 0.20, 0.12, 0.45, 0.60, "#558b2f"),
    "laterite": ("ลูกรัง", 0.12, 0.08, 0.50, 0.75, "#c1793b"),
    "gravel": ("หินเกล็ด", 0.18, 0.10, 0.45, 0.75, "#9e9e9e"),
    "sand": ("ทราย", 0.30, 0.15, 0.35, 0.55, "#e6cf8b"),
    "mud": ("โคลน", 0.35, 0.20, 0.20, 0.40, "#6d4c41"),
}


# ================================================================ เวกเตอร์ / วาด
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a):
    l = math.sqrt(dot(a, a)) or 1.0
    return (a[0] / l, a[1] / l, a[2] / l)
def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def clamp(v, lo=-1.0, hi=1.0): return max(lo, min(hi, v))


def shade(hex_color, k):
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    k = max(0.0, min(1.25, k))
    return "#%02x%02x%02x" % tuple(min(255, int(c * k)) for c in (r, g, b))


def box(x0, x1, y0, y1, z0, z1, color):
    p = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    idx = [(4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return [([p[i] for i in f], color) for f in idx]


def tiles(x0, x1, y0, y1, z, color, step=1.0):
    out = []
    nx, ny = max(1, math.ceil((x1 - x0) / step)), max(1, math.ceil((y1 - y0) / step))
    for i in range(nx):
        for j in range(ny):
            a, b = x0 + (x1 - x0) * i / nx, x0 + (x1 - x0) * (i + 1) / nx
            c, d = y0 + (y1 - y0) * j / ny, y0 + (y1 - y0) * (j + 1) / ny
            out.append(([(a, c, z), (b, c, z), (b, d, z), (a, d, z)], color))
    return out


# ================================================================ โลก / ภูมิประเทศ
class World:
    def __init__(self, base="req"):
        self.base = base
        self.ramps, self.boxes, self.stairs, self.ditches = [], [], [], []
        self.walls, self.surfs, self.labels = [], [], []
        self._faces = self._decals = None

    # ---- สร้างฉาก
    def ramp(self, x0, x1, y0, y1, h0, h1, color="#d4a373"):
        self.ramps.append((x0, x1, y0, y1, h0, h1, color))

    def block(self, x0, x1, y0, y1, h, color="#8d99ae"):
        self.boxes.append((x0, x1, y0, y1, h, color))

    def stair(self, x0, y0, y1, n, rise, tread, down=False):
        self.stairs.append((x0, y0, y1, n, rise, tread, down))

    def ditch(self, x0, x1, y0, y1, depth=0.4):
        self.ditches.append((x0, x1, y0, y1, depth))

    def wall(self, x0, x1, y0, y1, h=0.5, color="#6e7781"):
        self.walls.append((x0, x1, y0, y1, h, color))

    def surface(self, x0, x1, y0, y1, key):
        self.surfs.append((x0, x1, y0, y1, key))

    def label(self, x, y, text, z=0.05):
        self.labels.append((x, y, z, text))

    # ---- สอบถาม
    def height(self, x, y, rb):
        for (x0, x1, y0, y1, depth) in self.ditches:
            if x0 <= x < x1 and y0 <= y <= y1 and (x1 - x0) > rb.max_gap:
                return -depth
        h = 0.0
        for (x0, x1, y0, y1, h0, h1, _) in self.ramps:
            if x0 <= x < x1 and y0 <= y <= y1:
                h = max(h, h0 + (x - x0) / (x1 - x0) * (h1 - h0))
        for (x0, x1, y0, y1, hh, _) in self.boxes:
            if x0 <= x < x1 and y0 <= y <= y1:
                h = max(h, hh)
        for (x0, y0, y1, n, rise, tread, down) in self.stairs:
            if y0 <= y <= y1 and x0 <= x < x0 + n * tread:
                k = (x - x0) / tread
                if not down:
                    hh = min(n * rise, rise + k * rise) if rb.tracked else rise * (math.floor(k) + 1)
                else:
                    hh = max(0.0, n * rise - k * rise) if rb.tracked else rise * (n - 1 - math.floor(k))
                h = max(h, hh)
        return h

    def surface_key(self, x, y):
        for (x0, x1, y0, y1, key) in reversed(self.surfs):
            if x0 <= x < x1 and y0 <= y <= y1:
                return key
        return self.base

    def friction(self, x, y, rb):
        key = self.surface_key(x, y)
        name, crr_w, crr_t, mu_w, mu_t, _ = SURFACES[key]
        if key == "req":
            crr = rb.req.c_rr
        else:
            crr = crr_t if rb.tracked else crr_w
        mu = mu_t if rb.tracked else mu_w
        return crr * rb.D["crr_k"], mu * rb.D["grip"], name

    def collide(self, pts):
        for (x0, x1, y0, y1, _, _) in self.walls:
            for (px, py) in pts:
                if x0 <= px <= x1 and y0 <= py <= y1:
                    return True
        return False

    # ---- รูปทรงสำหรับวาด
    def decals(self):
        if self._decals is None:
            D = []
            for (x0, x1, y0, y1, key) in self.surfs:
                D += tiles(x0, x1, y0, y1, 0.002, SURFACES[key][5])
            for (x0, x1, y0, y1, depth) in self.ditches:
                D += tiles(x0, x1, y0, y1, 0.004, "#2b2118", step=0.5)
            self._decals = D
        return self._decals

    def faces(self):
        if self._faces is not None:
            return self._faces
        F = []
        for (x0, x1, y0, y1, h0, h1, c) in self.ramps:
            F.append(([(x0, y0, h0), (x1, y0, h1), (x1, y1, h1), (x0, y1, h0)], c))
            for yy in (y0, y1):
                F.append(([(x0, yy, 0), (x1, yy, 0), (x1, yy, h1), (x0, yy, h0)], shade(c, 0.85)))
        for (x0, x1, y0, y1, h, c) in self.boxes:
            F += box(x0, x1, y0, y1, 0, h, c)
        for (x0, y0, y1, n, rise, t, down) in self.stairs:
            for k in range(n):
                h = (n - k) * rise if down else (k + 1) * rise
                F += box(x0 + k * t, x0 + (k + 1) * t, y0, y1, 0, h, "#adb5bd" if k % 2 else "#b7bec5")
        for (x0, x1, y0, y1, depth) in self.ditches:
            w = x1 - x0
            for yy in (y0, y1):
                F.append(([(x0, yy, 0), (x1, yy, 0), (x1, yy, -depth), (x0, yy, -depth)], "#3e2f25"))
            F.append(([(x1, y0, 0), (x1, y1, 0), (x1, y1, -depth), (x1, y0, -depth)], "#4e3b2e"))
            F.append(([(x0, y0, 0), (x0, y1, 0), (x0, y1, -depth), (x0, y0, -depth)], "#4e3b2e"))
            _ = w
        for (x0, x1, y0, y1, h, c) in self.walls:
            F += box(x0, x1, y0, y1, 0, h, c)
        self._faces = F
        return F


# ================================================================ สถานการณ์จำลอง
class Scenario:
    def __init__(self, key, name, desc, world, runs):
        self.key, self.name, self.desc, self.world, self.runs = key, name, desc, world, runs


def run(label, start, route=None, kind="route", segments=(), flipper=None, time=40.0, front_at=None):
    # front_at: วางหุ่นยนต์ให้ด้านหน้าแตะตำแหน่ง x นี้ (เริ่มจากหยุดนิ่งที่ตีนลาด)
    return dict(label=label, start=start, route=route or [], kind=kind,
                segments=list(segments), flipper=flipper, time=time, front_at=front_at)


def build_scenario(key, slope_deg=17.0, step_h=0.15):
    W = World()
    slope = clamp(slope_deg, 0.0, 60.0)

    def add_ramp(x0, y, ang, H=0.5, plateau=2.0, half=0.8):
        run_ = H / math.tan(math.radians(ang)) if ang >= 0.5 else 0.0
        if run_:
            W.ramp(x0, x0 + run_, y - half, y + half, 0, H)
            W.block(x0 + run_, x0 + run_ + plateau, y - half, y + half, H, "#bc8a5f")
            W.ramp(x0 + run_ + plateau, x0 + 2 * run_ + plateau, y - half, y + half, H, 0)
        return run_

    n, rr, t = 4, 0.17, 0.28

    if key == "free":
        r_ = add_ramp(3, 0, slope)
        if step_h > 0:
            W.block(3, 5, 2.2, 3.8, step_h)
        W.stair(3, -3.8, -2.2, n, rr, t)
        W.block(3 + n * t, 4.5 + n * t, -3.8, -2.2, n * rr, "#9aa3ab")
        W.stair(4.5 + n * t, -3.8, -2.2, n, rr, t, down=True)
        W.label(2.4, 0, f"ทางลาด {slope:.0f}°")
        W.label(2.4, 3, f"ขั้น {step_h*100:.0f} ซม.")
        W.label(2.4, -3, "บันได 17/28 ซม.")
        runs = [run(f"ทางลาด {slope:.0f}°", (0, 0, 0), [(3 + r_ + 1.0 if r_ else 5, 0)]),
                run(f"ขั้น {step_h*100:.0f} ซม.", (0, 3, 0), [(4.0, 3)], flipper=45),
                run("บันได", (0, -3, 0), [(3 + n * t + 0.6, -3)], flipper=45)]
        return Scenario(key, "สนามรวม (ขับอิสระ)",
                        "ทางลาด (มุมจากหน้าหลัก), ขั้น (ปรับความสูงได้) และบันได ในสนามเดียว", W, runs)

    if key == "ramp":
        r_ = add_ramp(3, 0, slope)
        W.label(2.4, 0, f"ทางลาด {slope:.0f}°")
        end = 3 + 2 * r_ + 2 + 1.0 if r_ else 6
        segs = [("ขึ้นลาด", 3, 3 + r_), ("ลงลาด", 3 + r_ + 2, 3 + 2 * r_ + 2)] if r_ else []
        return Scenario(key, f"ทางลาด {slope:.0f}° (ตามหน้าหลัก)",
                        "เริ่มจากหยุดนิ่งที่ตีนลาด ขึ้นทางลาดสูง 0.5 ม. ผ่านที่ราบ แล้วลงทางลาด", W,
                        [run(f"ทางลาด {slope:.0f}°", (2.6, 0, 0), [(end, 0)], segments=segs, front_at=3.0)])

    if key == "ramps":
        W.base = "concrete"
        runs = []
        for i, ang in enumerate((10, 20, 30, 35, 40)):
            y = -6 + 3 * i
            r_ = add_ramp(3, y, ang, H=3.0 * math.tan(math.radians(ang)))   # ทางลาดยาว 3 ม.
            W.label(2.4, y, f"{ang}°")
            runs.append(run(f"ลาด {ang}°", (2.6, y, 0), [(3 + r_ + 1.0, y)], segments=[(f"{ang}°", 3, 3 + r_)],
                            front_at=3.0))
        return Scenario(key, "ไต่ลาดหลายระดับ 10–40°",
                        "5 เลน ทางลาดคอนกรีตยาว 3 ม. มุม 10°–40° เริ่มจากหยุดนิ่งที่ตีนลาด หาว่าไต่ได้ชันสุดเท่าไร", W, runs)

    if key == "step":
        segs = []
        for k, h in enumerate((0.05, 0.10, 0.15, 0.20, 0.25, 0.30)):
            x0 = 2 + 2 * k
            W.block(x0, x0 + 1, -0.8, 0.8, h)
            W.label(x0 + 0.5, 1.1, f"{h*100:.0f} ซม.", z=h + 0.05)
            segs.append((f"{h*100:.0f} ซม.", x0 - 0.5, x0 + 1.3))
        return Scenario(key, "ขั้นต่างระดับ 5–30 ซม.",
                        "ขั้นสูงขึ้นทีละ 5 ซม. หาความสูงขั้นสูงสุดที่ข้ามได้ (Hurdles)", W,
                        [run("ขั้นต่างระดับ", (0, 0, 0), [(14.5, 0)], segments=segs, flipper=45, time=60)])

    if key == "stairs":
        xu1 = 3 + n * t
        xd = xu1 + 1.5
        W.stair(3, -0.8, 0.8, n, rr, t)
        W.block(xu1, xd, -0.8, 0.8, n * rr, "#9aa3ab")
        W.stair(xd, -0.8, 0.8, n, rr, t, down=True)
        W.label(2.4, 0, "บันได 4 ขั้น 17/28 ซม.")
        return Scenario(key, "บันได (ลูกตั้ง 17 ซม.)", "ขึ้นบันได 4 ขั้น ชานพัก แล้วลงบันได (Stair/Landing)", W,
                        [run("บันได", (0, 0, 0), [(xd + n * t + 1.0, 0)],
                             segments=[("ขึ้นบันได", 3, xu1), ("ลงบันได", xd, xd + n * t)], flipper=45)])

    if key == "gap":
        W.base = "concrete"
        segs = []
        for k, w in enumerate((0.10, 0.20, 0.30, 0.40, 0.50)):
            x0 = 2 + 2.2 * k
            W.ditch(x0, x0 + w, -0.8, 0.8)
            W.label(x0 + w / 2, 1.1, f"{w*100:.0f} ซม.")
            segs.append((f"{w*100:.0f} ซม.", x0 - 0.3, x0 + w + 0.6))
        return Scenario(key, "ข้ามช่องว่าง 10–50 ซม.",
                        "คูลึก 40 ซม. กว้างขึ้นทีละ 10 ซม. หาความกว้างสูงสุดที่ข้ามได้ (Gaps)", W,
                        [run("ข้ามช่องว่าง", (0, 0, 0), [(14.5, 0)], segments=segs, flipper=0, time=60)])

    if key == "narrow":
        W.base = "concrete"
        segs = []
        for k, w in enumerate((0.80, 0.60, 0.50, 0.40)):
            x0 = 2 + 3 * k
            for s in (-1, 1):
                a, b = s * w / 2, s * (w / 2 + 0.15)
                W.wall(x0, x0 + 1.5, min(a, b), max(a, b), 0.5, "#8c959f")
            W.label(x0 + 0.75, 0.9, f"{w*100:.0f} ซม.", z=0.55)
            segs.append((f"{w*100:.0f} ซม.", x0 - 0.3, x0 + 1.8))
        return Scenario(key, "ช่องแคบ 80–40 ซม.",
                        "ช่องทางเดินแคบลงเรื่อย ๆ ทดสอบความกว้างตัวหุ่นยนต์ (ท่อ/ประตู)", W,
                        [run("ช่องแคบ", (0, 0, 0), [(14.5, 0)], segments=segs, time=60)])

    if key == "surface":
        W.base = "concrete"
        segs = []
        keys = ("concrete", "grass_s", "grass_t", "laterite", "gravel", "sand", "mud")
        for k, sk in enumerate(keys):
            x0 = 1 + 3 * k
            W.surface(x0, x0 + 3, -1, 1, sk)
            W.label(x0 + 1.5, 1.3, SURFACES[sk][0])
            segs.append((SURFACES[sk][0], x0, x0 + 3))
        return Scenario(key, "พื้นผิว 7 แบบ",
                        "คอนกรีต หญ้าสั้น หญ้าสูง ลูกรัง หินเกล็ด ทราย โคลน (แถบละ 3 ม.) เทียบความเร็ว/พลังงาน", W,
                        [run("พื้นผิว", (0, 0, 0), [(23, 0)], segments=segs, time=120)])

    if key == "slalom":
        W.base = "concrete"
        route = [(1.0, 0.0)]
        for k in range(5):
            x = 2.5 + 2 * k
            W.wall(x - 0.12, x + 0.12, -0.12, 0.12, 0.35, "#f26b1d")
            route.append((x, 0.9 if k % 2 == 0 else -0.9))
        route.append((13.5, 0.0))
        W.label(1.0, 1.4, "กรวย 5 อัน ห่าง 2 ม.")
        return Scenario(key, "สลาลอม (กรวย 5 อัน)",
                        "ขับซิกแซกผ่านกรวยห่าง 2 ม. ทดสอบความคล่องตัวในการเลี้ยว", W,
                        [run("สลาลอม", (0, 0, 0), route, time=60)])

    if key == "spin":
        W.base = "concrete"
        W.label(0, 1.5, "หมุนรอบตัว 360°")
        return Scenario(key, "หมุนรอบตัว 360°",
                        "หมุนรอบตัวเองอยู่กับที่ (Zero turning radius) วัดเวลาและแรงบิด", W,
                        [run("หมุน 360°", (0, 0, 0), kind="spin", time=25)])

    if key == "eod":
        W.base = "concrete"
        W.surface(-1, 5.5, -1.6, 1.6, "grass_s")
        for k, x in enumerate((2.0, 4.0)):
            W.wall(x - 0.12, x + 0.12, -0.12, 0.12, 0.35, "#f26b1d")
        r_ = 0.3 / math.tan(math.radians(15))
        W.ramp(6, 6 + r_, -0.8, 0.8, 0, 0.3)
        W.block(6 + r_, 9, -0.8, 0.8, 0.3, "#bc8a5f")
        W.ramp(9, 9 + r_, -0.8, 0.8, 0.3, 0)
        W.surface(9 + r_, 11, -1.0, 1.0, "sand")
        for s in (-1, 1):
            a, b = s * 0.35, s * 0.5
            W.wall(11, 13.5, min(a, b), max(a, b), 0.5, "#8c959f")
        W.wall(14.85, 15.15, -0.15, 0.15, 0.3, "#cf222e")
        W.label(15, 0.5, "วัตถุต้องสงสัย", z=0.45)
        W.label(3, 1.9, "สลาลอม (หญ้า)")
        W.label(7.5, 1.1, "ทางลาด 15° / แท่น 30 ซม.", z=0.4)
        W.label(12.2, 0.8, "ช่องแคบ 70 ซม.", z=0.55)
        route = [(1, 0), (2.0, 0.9), (4.0, -0.9), (5.4, 0), (8, 0), (10.4, 0), (11, 0), (13.6, 0), (14.4, 0)]
        segs = [("สลาลอม", 0.5, 5.0), ("ทางลาด/แท่น", 6.0, 9 + r_), ("ทราย", 9 + r_, 11.0),
                ("ช่องแคบ", 11.0, 13.5), ("เข้าหาเป้าหมาย", 13.5, 14.3)]
        return Scenario(key, "ภารกิจเก็บกู้วัตถุระเบิด (EOD)",
                        "สลาลอมบนหญ้า → ทางลาด 15° ขึ้นแท่น → ทราย → ช่องแคบ 70 ซม. → หยุดหน้าวัตถุ ≤ 0.8 ม.", W,
                        [run("ภารกิจ EOD", (0, 0, 0), route, kind="stop", segments=segs, flipper=30, time=120)])

    raise KeyError(key)


SCENARIOS = [("free", "สนามรวม (ขับอิสระ)"), ("ramp", "ทางลาด (ตามหน้าหลัก)"),
             ("ramps", "ไต่ลาดหลายระดับ 10–40°"), ("step", "ขั้นต่างระดับ 5–30 ซม."),
             ("stairs", "บันได"), ("gap", "ข้ามช่องว่าง 10–50 ซม."), ("narrow", "ช่องแคบ 80–40 ซม."),
             ("surface", "พื้นผิว 7 แบบ"), ("slalom", "สลาลอม"), ("spin", "หมุนรอบตัว 360°"),
             ("eod", "ภารกิจเก็บกู้วัตถุระเบิด (EOD)")]


# ================================================================ หุ่นยนต์ + ฟิสิกส์
class Robot:
    def __init__(self, req: Requirement, mot: Motor, gear: float, gear_eff: float, dtype=None):
        if dtype is None:
            dtype = "hybrid" if req.drive == "track" else "skid4"
        self.dtype, self.D = dtype, DRIVES[dtype]
        self.kind = self.D["kind"]
        self.tracked = self.kind in ("track", "hybrid")
        self.has_flipper = self.kind == "hybrid"
        self.req, self.mot, self.gear, self.eta = req, mot, gear, gear_eff
        self.r = req.wheel_radius
        self.B = req.track_width
        self.L = req.track_length if self.tracked else max(0.35, req.track_length * 0.8)
        self.wb = max(0.2, self.L - 1.2 * self.r)           # ฐานล้อ (Ackermann)
        self.delta_max = math.radians(30)
        self.width = self.B + (0.18 if self.has_flipper else 0.08)
        self.M = req.total_mass
        self.per_side = max(req.n_motors, 1) / 2
        flat = Requirement(**{**req.__dict__, "slope_deg": 0.0})
        self.batt_wh = battery(req, forces(flat)["total"])["energy_wh"]
        self.v_max_nom = mot.nominal_speed / gear * 2 * math.pi * self.r / 60
        self.flipper = 0.0
        self.aim = [0.0, math.radians(10)]                   # เครื่องยิง: [หันซ้ายขวา, เงย] (rad)
        self.reset(0.0, 0.0)

    def reset(self, x, y, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.vL = self.vR = self.vy = 0.0
        self.steer = 0.0
        self.z = self.pitch = 0.0
        self.phase = 0.0
        self.heat = 0.0
        self.overheat = self.battery_empty = False
        self.used_wh = 0.0
        self.yaw_acc = 0.0
        self.odo = 0.0
        self.status = "พร้อม"
        self.blocked = self.slip = self.sat = False
        self.block_reason = ""
        self.TL = self.TR = 0.0
        self.p_elec = 0.0
        self.surface = "-"
        self.trail = []

    # ---- ขีดความสามารถเชิงเรขาคณิต
    @property
    def max_step(self):
        if self.kind == "hybrid":
            lift = FLIPPER_LEN * math.sin(math.radians(self.flipper)) if self.flipper > 5 else 0
            return min(self.r + lift, self.r + 0.8 * FLIPPER_LEN)
        if self.tracked:
            return self.r
        return self.D["step"] * self.r

    @property
    def max_gap(self):
        if self.kind == "hybrid":
            ext = 2 * FLIPPER_LEN * math.cos(math.radians(self.flipper))
            return 0.45 * (self.L + max(0.0, ext))
        if self.tracked:
            return 0.45 * self.L
        return self.D["gap"] * self.r

    @property
    def min_turn_radius(self):
        return self.wb / math.tan(self.delta_max) if self.kind == "ackermann" else 0.0

    def footprint(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        hl, hw = self.L / 2, self.width / 2
        pts = []
        for lx, ly in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw), (0, hw), (0, -hw), (hl, 0), (-hl, 0)):
            pts.append((x + lx * c - ly * s, y + lx * s + ly * c))
        return pts

    def ground(self, world, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        hf = world.height(x + c * self.L / 2, y + s * self.L / 2, self)
        hr = world.height(x - c * self.L / 2, y - s * self.L / 2, self)
        return hf, hr

    def motor_force_limit(self, v):
        mot, i = self.mot, self.gear
        w_m = abs(v) / self.r * i
        w_nom = mot.nominal_speed * 2 * math.pi / 60
        w_0 = w_nom * 1.25
        t_max = min(3 * mot.nominal_torque, mot.max_power / max(w_m, 1e-3))
        if w_m > w_nom:
            t_max = min(t_max, mot.nominal_torque * max(0.0, (w_0 - w_m) / (w_0 - w_nom)))
        if self.overheat:
            t_max = min(t_max, mot.nominal_torque)
        if self.battery_empty:
            t_max = 0.0
        return t_max * i * self.eta * self.per_side / self.r, w_m

    # ---- 1 ขั้นเวลา   cmd = (เดินหน้า, เลี้ยว, สไลด์ข้าง[, (ซ้าย, ขวา)]) แต่ละค่า -1..1
    #      ค่าที่ 4 (ถ้ามี) = สั่งข้างซ้าย/ขวาโดยตรง แบบรถถัง (tank drive)
    def step(self, world, cmd, v_cmd, dt):
        fwd, turn, strafe = cmd[:3]
        tank = cmd[3] if len(cmd) > 3 else None
        if tank is not None and self.kind == "ackermann":      # รถยนต์: เฉลี่ย = คันเร่ง, ผลต่าง = พวงมาลัย
            fwd, turn, tank = (tank[0] + tank[1]) / 2, (tank[1] - tank[0]) / 2, None
        req, D = self.req, self.D
        k = 0.6 if abs(fwd) > 1e-3 else 1.0
        if self.kind == "ackermann":
            uL = uR = clamp(fwd)
            target = clamp(turn) * self.delta_max
            self.steer += clamp(target - self.steer, -1.5 * dt, 1.5 * dt)
        elif tank is not None:
            uL, uR = clamp(tank[0]), clamp(tank[1])
        else:
            uL, uR = clamp(fwd - turn * k), clamp(fwd + turn * k)
        uy = clamp(strafe) if self.kind == "mecanum" else 0.0

        crr, mu, self.surface = world.friction(self.x, self.y, self)
        hf, hr = self.ground(world, self.x, self.y, self.yaw)
        self.pitch = math.atan2(hf - hr, self.L)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        m_s = self.M / 2
        N_s = self.M * G * cp / 2
        F_g = self.M * G * sp / 2
        F_roll = crr * N_s
        F_turn = D["turn"] * req.mu_turn * self.M * G * cp * self.L / (4 * self.B)
        F_grip = mu * N_s * D["drive_frac"]
        dv = self.vR - self.vL
        slip = sat = False
        out = []
        for side, v, u in (("L", self.vL, uL), ("R", self.vR, uR)):
            v_t = u * v_cmd
            turn_f = (F_turn if side == "R" else -F_turn) * math.copysign(1, dv) if abs(dv) > 0.02 else 0.0
            F_des = m_s * 4.0 * (v_t - v) + F_g + turn_f + (math.copysign(F_roll, v_t) if abs(v_t) > 1e-3 else 0)
            F_m, w_m = self.motor_force_limit(v)
            lim = min(F_m, F_grip)
            if abs(F_des) > F_m:
                sat = True
            if abs(F_des) > F_grip and F_grip < F_m:
                slip = True
            F_drive = clamp(F_des, -lim, lim)
            F_other = F_drive - F_g - turn_f
            if abs(v) > 0.005:
                v_new = v + (F_other - math.copysign(F_roll, v)) / m_s * dt
                if v * v_new < 0 and abs(v_t) < 1e-3:
                    v_new = 0.0
            else:
                v_new = 0.0 if abs(F_other) <= F_roll else (F_other - math.copysign(F_roll, F_other)) / m_s * dt
            T_motor = F_drive * self.r / (self.gear * self.eta * self.per_side)
            p = abs(T_motor * w_m) / (self.mot.efficiency * D["eff"]) * self.per_side
            out.append((v_new, T_motor, p))
        (vL, TL, pL), (vR, TR, pR) = out

        # Mecanum: แกนด้านข้าง (ประสิทธิภาพแรงด้านข้าง ~70%)
        vy, p_lat = self.vy, 0.0
        if self.kind == "mecanum":
            vy_t = uy * v_cmd * 0.7
            Fy_des = self.M * 4.0 * (vy_t - vy) + (math.copysign(2 * F_roll, vy_t) if abs(vy_t) > 1e-3 else 0)
            F_m, w_m = self.motor_force_limit(abs(vy) / 0.7)
            lim = min(2 * F_m * 0.7, 2 * F_grip)
            if abs(Fy_des) > lim:
                slip = slip or 2 * F_grip < 2 * F_m * 0.7
                sat = sat or 2 * F_m * 0.7 <= 2 * F_grip
            Fy = clamp(Fy_des, -lim, lim)
            if abs(vy) > 0.005:
                vy_n = vy + (Fy - math.copysign(2 * F_roll, vy)) / self.M * dt
                if vy * vy_n < 0 and abs(vy_t) < 1e-3:
                    vy_n = 0.0
            else:
                vy_n = 0.0 if abs(Fy) <= 2 * F_roll else (Fy - math.copysign(2 * F_roll, Fy)) / self.M * dt
            vy = vy_n
            T_lat = Fy * self.r / (self.gear * self.eta * self.per_side * 2 * 0.7)
            TL, TR = math.copysign(math.hypot(TL, T_lat), TL or 1), math.copysign(math.hypot(TR, T_lat), TR or 1)
            p_lat = abs(Fy * vy) / (self.mot.efficiency * D["eff"])

        # ความร้อนมอเตอร์ (hysteresis: ตัดที่ 100%, ปล่อยเมื่อ < 70%)
        load = max(abs(TL), abs(TR)) / self.mot.nominal_torque
        self.heat = clamp(self.heat + (load ** 2 - 1.0) * dt / 20.0, 0.0, 1.5)
        if self.heat >= 1.0:
            self.overheat = True
        elif self.heat < 0.7:
            self.overheat = False

        # จลนศาสตร์
        v = (vL + vR) / 2
        w = v * math.tan(self.steer) / self.wb if self.kind == "ackermann" else (vR - vL) / self.B
        nyaw = self.yaw + w * dt
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (v * cp * c - vy * s) * dt
        ny = self.y + (v * cp * s + vy * c) * dt
        hf_n, hr_n = self.ground(world, nx, ny, nyaw)
        rise = (hf_n - hf) if v >= 0 else (hr_n - hr)
        wall = world.collide(self.footprint(nx, ny, nyaw))
        step_block = rise > self.max_step + 1e-3
        self.blocked = wall or step_block
        if self.blocked:
            if wall:
                self.block_reason = "ชนสิ่งกีดขวาง / ช่องแคบเกินไป"
            elif self.z < -0.05 or min(hf, hr) < -0.05:
                self.block_reason = f"ตกลงช่องว่าง (ข้ามได้กว้างสุด {self.max_gap*100:.0f} ซม.)"
            else:
                self.block_reason = (f"ติดสิ่งกีดขวาง: สูง {rise*100:.0f} ซม. "
                                     f"> ปีนได้ {self.max_step*100:.0f} ซม.")
            # ยอมให้หมุนตัวอยู่กับที่ ถ้าไม่ชน
            if not world.collide(self.footprint(self.x, self.y, nyaw)):
                self.yaw = nyaw
                self.yaw_acc += abs(w * dt)
            vL = vR = vy = 0.0
        else:
            self.odo += math.hypot(nx - self.x, ny - self.y)
            self.x, self.y, self.yaw = nx, ny, nyaw
            self.yaw_acc += abs(w * dt)
            hf, hr = hf_n, hr_n
        self.vL, self.vR, self.vy, self.TL, self.TR = vL, vR, vy, TL, TR
        self.z = (hf + hr) / 2
        self.phase += v / self.r * dt
        self.slip, self.sat = slip, sat
        self.p_elec = pL + pR + p_lat + req.hotel_load
        self.used_wh += self.p_elec * dt / 3600
        self.battery_empty = self.used_wh >= self.batt_wh * req.dod
        if not self.trail or (self.x - self.trail[-1][0]) ** 2 + (self.y - self.trail[-1][1]) ** 2 > 0.01:
            self.trail.append((self.x, self.y, self.z + 0.01))
            self.trail = self.trail[-500:]

        if self.battery_empty:
            self.status = "แบตเตอรี่หมด"
        elif self.blocked:
            self.status = self.block_reason
        elif self.overheat:
            self.status = "มอเตอร์ร้อนเกิน: จำกัดแรงบิดเหลือ nominal"
        elif slip:
            self.status = "ลื่นไถล: แรงขับเกินแรงยึดเกาะ μ·N"
        elif sat:
            self.status = "มอเตอร์เต็มกำลัง (แรงบิดไม่พอ)"
        else:
            self.status = "ปกติ"

    # ---------------------------------------------------------- รูปทรง 3D
    def faces(self):
        r, L, B, kd = self.r, self.L, self.B, self.kind
        F = []
        if self.tracked:
            tw = 0.08
            for s in (-1, 1):
                yc = s * B / 2
                F += box(-L / 2, L / 2, yc - tw / 2, yc + tw / 2, 0.0, 2 * r, "#30363d")
                for xc in (-L / 2, L / 2):
                    F += self._wheel(xc, yc + s * 0.005, r, tw + 0.012, "#484f58")
            F += box(-L / 2 + 0.03, L / 2 - 0.03, -B / 2 + tw / 2, B / 2 - tw / 2,
                     0.35 * r, 2 * r + 0.06, "#2f6f3e")
            if self.has_flipper:
                a = math.radians(self.flipper)
                for s in (-1, 1):
                    yc = s * (B / 2 + 0.065)
                    for xp, d in ((L / 2, 1), (-L / 2, -1)):
                        F += self._flipper(xp, yc, r, d, a)
            top = 2 * r + 0.06
        else:
            body = {"diff": "#1f6feb", "skid4": "#2f6f3e", "ackermann": "#8250df", "mecanum": "#bf8700"}[kd]
            if kd == "diff":
                for s in (-1, 1):
                    F += self._wheel(0.0, s * B / 2, r, 0.06, "#222222")
                rc = 0.35 * r
                F += self._wheel(-L / 2 + rc + 0.02, 0.0, rc, 0.04, "#57606a", zc=rc)
            else:
                wx = L / 2 - r * 0.6
                col = "#c9a227" if kd == "mecanum" else "#222222"
                for xc in (-wx, wx):
                    for s in (-1, 1):
                        st = self.steer if (kd == "ackermann" and xc > 0) else 0.0
                        F += self._wheel(xc, s * B / 2, r, 0.06, col, steer=st,
                                         rollers=(kd == "mecanum"))
            F += box(-L / 2, L / 2, -B / 2 + 0.05, B / 2 - 0.05, 0.4 * r, r + 0.12, body)
            top = r + 0.12
        F += box(-0.05, 0.05, -0.03, 0.03, top, top + 0.22, "#6e7781")
        F += box(-0.04, 0.07, -0.05, 0.05, top + 0.22, top + 0.30, "#f0b429")
        F += box(L / 2 - 0.06, L / 2 - 0.01, -0.06, 0.06, top, top + 0.04, "#cf222e")
        F += self._launcher_faces()
        return [([self.to_world(p) for p in poly], c) for poly, c in F]

    def _wheel(self, xc, yc, r, w, color, n=10, steer=0.0, zc=None, rollers=False):
        zc = r if zc is None else zc
        F = []
        pts = [(xc + r * math.cos(self.phase + 2 * math.pi * k / n),
                zc + r * math.sin(self.phase + 2 * math.pi * k / n)) for k in range(n)]
        y0, y1 = yc - w / 2, yc + w / 2
        cs, sn = math.cos(steer), math.sin(steer)

        def rot(x, y, z):
            dx, dy = x - xc, y - yc
            return (xc + dx * cs - dy * sn, yc + dx * sn + dy * cs, z)
        for k in range(n):
            (ax, az), (bx, bz) = pts[k], pts[(k + 1) % n]
            c = (shade(color, 0.55) if k % 2 else color) if rollers else (color if k % 2 else shade(color, 1.6))
            F.append(([rot(ax, y0, az), rot(bx, y0, bz), rot(bx, y1, bz), rot(ax, y1, az)], c))
        cap = shade(color, 1.4) if not rollers else shade(color, 0.8)
        F.append(([rot(x, y0, z) for x, z in pts], cap))
        F.append(([rot(x, y1, z) for x, z in pts], cap))
        return F

    def _flipper(self, xp, yc, r, d, a):
        ux, uz = d * math.cos(a), math.sin(a)
        nx, nz = -math.sin(a) * d, math.cos(a)
        h0, h1 = r * 0.9, r * 0.4
        Lf = FLIPPER_LEN
        p = [(xp + nx * h0, r + nz * h0), (xp + ux * Lf + nx * h1, r + uz * Lf + nz * h1),
             (xp + ux * Lf - nx * h1, r + uz * Lf - nz * h1), (xp - nx * h0, r - nz * h0)]
        y0, y1 = yc - 0.025, yc + 0.025
        c = "#57606a"
        F = [([(x, y0, z) for x, z in p], c), ([(x, y1, z) for x, z in p], c)]
        for k in range(4):
            (ax, az), (bx, bz) = p[k], p[(k + 1) % 4]
            F.append(([(ax, y0, az), (bx, y0, bz), (bx, y1, bz), (ax, y1, az)], shade(c, 0.8)))
        return F

    @property
    def top(self):
        return 2 * self.r + 0.06 if self.tracked else self.r + 0.12

    @property
    def launcher_pivot(self):
        """จุดหมุนเครื่องยิง (พิกัดตัวหุ่นยนต์): ด้านหลังเสากล้อง"""
        return (-0.13, 0.0, self.top + 0.09)

    def launcher_dir_body(self):
        pan, tilt = self.aim
        return (math.cos(tilt) * math.cos(pan), math.cos(tilt) * math.sin(pan), math.sin(tilt))

    def muzzle(self):
        """(ตำแหน่งปากลำกล้อง, ทิศยิง) ในพิกัดโลก"""
        pv, d = self.launcher_pivot, self.launcher_dir_body()
        a = self.to_world(pv)
        b = self.to_world((pv[0] + d[0] * 0.36, pv[1] + d[1] * 0.36, pv[2] + d[2] * 0.36))
        return b, norm(sub(b, a))

    def _launcher_faces(self):
        px, py, pz = self.launcher_pivot
        pan, tilt = self.aim
        cp, sp, ct, st = math.cos(pan), math.sin(pan), math.cos(tilt), math.sin(tilt)

        def turret(p):                                      # หมุนรอบแกนตั้ง (pan) รอบจุดหมุน
            x, y, z = p
            return (px + x * cp - y * sp, py + x * sp + y * cp, z)

        def barrel(p):                                      # เงย (tilt) แล้วหัน (pan)
            x, y, z = p
            x1, z1 = x * ct - z * st, x * st + z * ct
            return turret((x1, y, pz + z1))
        F = []
        for poly, c in box(-0.07, 0.07, -0.07, 0.07, self.top, pz - 0.02, "#57606a"):
            F.append(([turret(q) for q in poly], c))
        for poly, c in box(-0.06, 0.36, -0.025, 0.025, -0.025, 0.025, "#24292f"):
            F.append(([barrel(q) for q in poly], c))
        for poly, c in box(0.30, 0.37, -0.035, 0.035, -0.035, 0.035, "#cf222e"):
            F.append(([barrel(q) for q in poly], c))
        return F

    @property
    def cam_mount(self):
        """ตำแหน่งกล้องบนเสา (พิกัดตัวหุ่นยนต์) — หน้ากล้องสีเหลือง"""
        top = 2 * self.r + 0.06 if self.tracked else self.r + 0.12
        return (0.075, 0.0, top + 0.26)

    def to_world(self, p):
        x, y, z = p
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        x1, z1 = x * cp - z * sp, x * sp + z * cp
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + x1 * cy - y * sy, self.y + x1 * sy + y * cy, self.z + z1)


# ================================================================ ระบบขับอัตโนมัติ + ให้คะแนน
class AutoRunner:
    def __init__(self, rb, world, rn, v_cmd):
        self.rb, self.world, self.run, self.v_cmd = rb, world, rn, v_cmd
        x, y, yaw = rn["start"]
        if rn.get("front_at") is not None:
            x = rn["front_at"] - rb.L / 2 - 0.01
        rb.reset(x, y, yaw)
        if rb.has_flipper and rn.get("flipper") is not None:
            rb.flipper = rn["flipper"]
        self.t = self.peak = self.slip_t = self.block_t = 0.0
        self.idx = self.hits = 0
        self._was_blocked = False
        self.chk_t, self.chk_odo = 0.0, 0.0
        self.stuck = False
        self.segs = [dict(label=l, x0=a, x1=b, t0=None, t1=None, wh0=0.0, wh1=0.0,
                          od0=0.0, od1=0.0, slip=0.0, dur=0.0) for (l, a, b) in rn["segments"]]

    def command(self):
        rb, rn = self.rb, self.run
        if rn["kind"] == "spin":
            return (0.0, 1.0, 0.0)
        route = rn["route"]
        while True:
            tx, ty = route[self.idx]
            dx, dy = tx - rb.x, ty - rb.y
            dist = math.hypot(dx, dy)
            if dist < 0.35 and self.idx < len(route) - 1:
                self.idx += 1
                continue
            break
        err = wrap(math.atan2(dy, dx) - rb.yaw)
        last = self.idx == len(route) - 1
        slow = 1.0
        if last and rn["kind"] == "stop":
            slow = 0.0 if dist < 0.2 else clamp(dist / 1.2, 0.15, 1.0)
        if rb.kind == "mecanum":
            return (math.cos(err) * slow, clamp(1.2 * err) * 0.6, math.sin(err) * slow)
        if rb.kind == "ackermann":
            return ((1.0 if abs(err) < 2.5 else 0.5) * slow, clamp(2.0 * err), 0.0)
        if abs(err) > 0.8:
            return (0.0, clamp(2.0 * err), 0.0)
        return (max(0.3, math.cos(err)) * slow, clamp(2.5 * err), 0.0)

    def update(self, dt):
        rb, rn = self.rb, self.run
        self.t += dt
        self.peak = max(self.peak, max(abs(rb.TL), abs(rb.TR)) / rb.mot.nominal_torque * 100)
        if rb.slip:
            self.slip_t += dt
        if rb.blocked:
            self.block_t += dt
            if not self._was_blocked:
                self.hits += 1
        else:
            self.block_t = 0.0
        self._was_blocked = rb.blocked
        for s in self.segs:
            if s["t0"] is None and rb.x >= s["x0"]:
                s.update(t0=self.t, wh0=rb.used_wh, od0=rb.odo)
            if s["t0"] is not None and s["t1"] is None:
                s["dur"] += dt
                s["slip"] += dt if rb.slip else 0.0
                if rb.x >= s["x1"]:
                    s.update(t1=self.t, wh1=rb.used_wh, od1=rb.odo)

        # ตรวจว่าติดอยู่ (ไม่เคลื่อนที่เกิน 5 ซม. ใน 3 วินาที)
        if self.t - self.chk_t >= 3.0:
            self.stuck = rn["kind"] != "spin" and rb.odo - self.chk_odo < 0.05
            self.chk_t, self.chk_odo = self.t, rb.odo
        ok, why = None, ""
        if rn["kind"] == "spin":
            if rb.kind == "ackermann":
                ok, why = False, f"หมุนรอบตัวไม่ได้ (รัศมีเลี้ยวต่ำสุด {rb.min_turn_radius:.2f} ม.)"
            elif rb.yaw_acc >= 2 * math.pi:
                ok = True
        else:
            tx, ty = rn["route"][-1]
            dist = math.hypot(tx - rb.x, ty - rb.y)
            speed = math.hypot((rb.vL + rb.vR) / 2, rb.vy)
            if rn["kind"] == "stop":
                if dist < 0.3 and speed < 0.05:
                    ok = True
            elif dist < 0.35 or (self.idx == len(rn["route"]) - 1 and rb.x >= tx):
                ok = True
        if ok is None:
            if rb.battery_empty:
                ok, why = False, "แบตเตอรี่หมด"
            elif self.block_t > 2.0:
                ok, why = False, rb.status
            elif self.stuck:
                if rb.slip:
                    why = f"ติดอยู่: ลื่นไถล แรงยึดเกาะไม่พอ (พื้น{rb.surface})"
                elif rb.sat:
                    why = "ติดอยู่: แรงบิดมอเตอร์ไม่พอ"
                else:
                    why = f"ติดอยู่: {rb.status}"
                ok = False
            elif self.t > rn["time"]:
                ok, why = False, f"ไม่สำเร็จใน {rn['time']:.0f} วินาที"
        if ok is None:
            return None
        passed = [s for s in self.segs if s["t1"] is not None]
        return dict(ok=ok, why=why, label=rn["label"], t=self.t, dist=rb.odo,
                    v=rb.odo / self.t if self.t else 0.0, wh=rb.used_wh, peak=self.peak,
                    slip=self.slip_t / self.t * 100 if self.t else 0.0, hits=self.hits,
                    segs=self.segs, upto=passed[-1]["label"] if passed else "-")


def simulate(req, mot, gear, eta, dtype, scen, v_cmd, dt=1 / 60):
    """รันทุก run ของสถานการณ์แบบไม่แสดงผล คืนรายการผลลัพธ์"""
    rb = Robot(req, mot, gear, eta, dtype)
    results = []
    for rn in scen.runs:
        ar = AutoRunner(rb, scen.world, rn, v_cmd)
        res = None
        while res is None:
            rb.step(scen.world, ar.command(), v_cmd, dt)
            res = ar.update(dt)
        results.append(res)
    return results


# ================================================================ หน้าต่างจำลอง
class Sim3D(appbase.ChildWindow):
    DT = 1 / 120
    WIN_KEYS = {87: "w", 65: "a", 83: "s", 68: "d", 81: "q", 69: "e", 82: "r", 86: "v", 70: "f", 71: "g",
                73: "i", 74: "j", 75: "k", 76: "l",
                32: "space", 38: "up", 40: "down", 37: "left", 39: "right"}

    def __init__(self, master, get_params, state=None):
        super().__init__(master)
        self.on_close = None             # เรียกหลังปิดหน้าต่าง (โหมดเปิดเดี่ยว: ปิดโปรแกรม)
        self.title(f"แบบจำลอง 3D — ทดสอบระบบขับเคลื่อน   {WM}")
        # ปรับขนาดหน้าต่างให้พอดีจอ (เผื่อแถบชื่อหน้าต่างและ taskbar)
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{min(1360, sw - 20)}x{min(860, sh - 90)}+5+5")
        self.minsize(900, 560)
        self.option_add("*Font", FONT)
        self.get_params = get_params
        self.keys = set()
        self._release_jobs = {}
        self.btn_cmd = (0, 0)
        self.runner = None
        self.queue = []
        self.compare_job = None
        self.phone = None
        self.pad_style = load_pad_style()               # ชนิดจอยที่เลือก: auto / ps4 / xbox
        self.pad = gamepad.Gamepad(self.pad_style)       # จอยเกมที่เสียบคอม (ทดสอบใส่ gamepad.FakePad แทนได้)
        self.pad_state = None
        self.pad_cmd = None
        self.thr = 0.0                   # คำสั่งเดินหน้า/ถอยจากจอย (-1 … 1)
        self.speed_level = 1             # ระดับความเร็ว 1–4 (✕ เพิ่ม, ○ หยุดและกลับระดับ 1)
        self.pad_hold = False            # หลังกด ○: ไม่ขยับจนกว่าจะปล่อย L1/R1 ก่อน
        self.launcher_mode = False       # กด L2 ค้าง (หรือ G บนคีย์บอร์ด)
        self.shots, self.impacts, self.targets = [], [], []
        self.ammo, self.cool, self.msg = AMMO, 0.0, ("", 0.0)
        self.cam = {"yaw": math.radians(-140), "pitch": math.radians(30), "dist": 5.0}
        self.follow = tk.BooleanVar(value=True)
        self.view = tk.StringVar(value=VIEWS[0])
        self.view_disp = tk.StringVar(value=tr(VIEWS[0]))      # ข้อความที่แสดงใน Combobox
        self.view.trace_add("write", lambda *_: self.view_disp.set(tr(self.view.get())))
        self.fov = tk.DoubleVar(value=50.0)          # องศา (แนวตั้ง)
        self.fpv_look = [0.0, math.radians(-8)]      # แพน/ก้มเงย ของกล้องบนหุ่นยนต์
        self.step_h = tk.DoubleVar(value=0.15)
        self.flip_var = tk.DoubleVar(value=0.0)

        req, mot, gear, eta = get_params()
        self.params = (req, mot, gear, eta)
        self.dtype = "hybrid" if req.drive == "track" else "skid4"
        self.scen_key = "free"
        st = state or {}
        self.dtype = st.get("dtype", self.dtype)
        self.scen_key = st.get("scen_key", self.scen_key)
        self.dtype_var = tk.StringVar(value=tr(DRIVES[self.dtype]["name"]))
        self.scen_var = tk.StringVar(value=tr(dict(SCENARIOS)[self.scen_key]))
        self.robot = Robot(req, mot, gear, eta, self.dtype)
        self.vcmd = tk.DoubleVar(value=round(min(req.velocity, self.robot.v_max_nom), 2))
        self.scen = build_scenario(self.scen_key, req.slope_deg, self.step_h.get())

        self._build_ui()
        self._bind_inputs()
        self.rebuild(log=False)
        self._log(self._param_text())
        self.running = True
        self.protocol("WM_DELETE_WINDOW", self._close)
        self._no_focus(self)
        self.focus_force()
        self.canvas.focus_set()
        self.after(30, self.loop)
        if st:
            self.view.set(st.get("view", VIEWS[0]))
            self.fov.set(st.get("fov", 50.0))
            self.vcmd.set(st.get("vcmd", self.vcmd.get()))
            if st.get("phone"):
                self.toggle_phone()
            if st.get("pad_style"):
                self.set_pad_style(st["pad_style"])

    def export_state(self):
        return {"dtype": self.dtype, "scen_key": self.scen_key, "view": self.view.get(),
                "fov": self.fov.get(), "vcmd": self.vcmd.get(), "phone": bool(self.phone),
                "pad_style": self.pad_style}

    def toggle_lang(self):
        """สลับ ไทย/English แล้วสร้างหน้าต่างใหม่ (คงระบบขับ สถานการณ์ มุมมอง จอยมือถือไว้)"""
        if self.embedded:
            self.winfo_toplevel().toggle_lang()
            return
        if hasattr(self.master, "toggle_lang"):          # เปิดจาก GUI คำนวณ: ให้หน้าหลักสร้างใหม่ทั้งคู่
            self.master.toggle_lang()
            return
        state, on_close, master, gp = self.export_state(), self.on_close, self.master, self.get_params
        i18n.set_lang("th" if i18n.get_lang() == "en" else "en")
        self._close(relaunch=True)
        new = Sim3D(master, gp, state)
        new.on_close = on_close

    # ------------------------------------------------------------ UI
    def _build_ui(self):
        side = ttk.Frame(self, padding=8, width=370)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)
        self.canvas = tk.Canvas(self, bg="#e8efe6", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)

        lrow = ttk.Frame(side)
        lrow.pack(fill="x", pady=(0, 4))
        ttk.Button(lrow, text=i18n.toggle_label(), command=self.toggle_lang).pack(side="right")
        sel = ttk.LabelFrame(side, text="เลือกระบบขับเคลื่อน และสถานการณ์", padding=6)
        sel.pack(fill="x")
        ttk.Label(sel, text="ระบบขับเคลื่อน").pack(anchor="w")
        cb = ttk.Combobox(sel, textvariable=self.dtype_var, state="readonly",
                          values=[d["name"] for d in DRIVES.values()])
        cb.pack(fill="x")
        cb.bind("<<ComboboxSelected>>", lambda e: self._pending_changed())
        ttk.Label(sel, text="สถานการณ์จำลอง").pack(anchor="w", pady=(4, 0))
        cb2 = ttk.Combobox(sel, textvariable=self.scen_var, state="readonly",
                           values=[n for _, n in SCENARIOS], height=12)
        cb2.pack(fill="x")
        cb2.bind("<<ComboboxSelected>>", lambda e: self._pending_changed())
        self.combos = (cb, cb2)
        arow = ttk.Frame(sel)
        arow.pack(fill="x", pady=(5, 0))
        self.apply_btn = ttk.Button(arow, text="✔ ตกลง (เปลี่ยนระบบ/สถานการณ์)", command=self._on_select)
        self.apply_btn.pack(side="left", fill="x", expand=True)
        ttk.Button(arow, text="ยกเลิก", width=7, command=self._cancel_pending).pack(side="left", padx=(3, 0))
        self.pending_lbl = ttk.Label(sel, text="", foreground="#d9480f", font=FONT_B)
        self.pending_lbl.pack(fill="x")
        self.desc = ttk.Label(sel, text="", foreground=GREY, wraplength=330, justify="left")
        self.desc.pack(fill="x", pady=(3, 0))
        row = ttk.Frame(sel)
        row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="▶ ทดสอบอัตโนมัติ", command=self.start_auto).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="⚖ เทียบทุกระบบขับ", command=self.start_compare).pack(side="left", fill="x", expand=True, padx=3)
        ttk.Button(row, text="■ หยุด", width=6, command=self.stop_auto).pack(side="left")

        self.status = tk.Label(side, text="", font=FONT_B, wraplength=340, justify="left")
        self.status.pack(fill="x", pady=(4, 2))

        # แท็บ: ควบคุม / ค่าที่วัดได้ / ผลทดสอบ (ให้พอดีจอเล็ก)
        self.nb = ttk.Notebook(side)
        self.nb.pack(fill="both", expand=True)
        ctl = ttk.Frame(self.nb, padding=6)
        tel = ttk.Frame(self.nb, padding=6)
        logf = ttk.Frame(self.nb, padding=4)
        padf = ttk.Frame(self.nb, padding=6)
        self.nb.add(ctl, text="ควบคุม")
        self.nb.add(padf, text="🎮 จอยเกม")
        self.nb.add(tel, text="ค่าที่วัดได้")
        self.nb.add(logf, text="ผลทดสอบ")
        self.tab_log = logf
        self.tl = {}
        for key, label in (("v", "ความเร็ว"), ("vlr", "ซ้าย / ขวา / ข้าง"),
                           ("surf", "พื้นผิว (Crr, μ)"), ("pitch", "มุมเอียงตัว"),
                           ("p", "กำลังไฟฟ้า"), ("bat", "แบตเตอรี่"), ("heat", "ความร้อนมอเตอร์"),
                           ("cap", "ปีนขั้น / ข้ามช่อง"), ("size", "ความกว้างตัว / รัศมีเลี้ยว")):
            r_ = ttk.Frame(tel)
            r_.pack(fill="x")
            ttk.Label(r_, text=label).pack(side="left")
            self.tl[key] = ttk.Label(r_, text="-", font=FONT_B)
            self.tl[key].pack(side="right")
        self.bars = tk.Canvas(tel, height=56, bg="white", highlightthickness=0)
        self.bars.pack(fill="x", pady=(5, 2))
        top = ttk.Frame(ctl)
        top.pack(fill="x")
        pad = ttk.Frame(top)
        pad.pack(side="left")
        for (r, c, txt, cmd) in ((0, 1, "▲", (1, 0)), (1, 0, "◀", (0, 1)), (1, 1, "■", (0, 0)),
                                 (1, 2, "▶", (0, -1)), (2, 1, "▼", (-1, 0))):
            b = ttk.Button(pad, text=txt, width=3)
            b.grid(row=r, column=c, padx=1, pady=1)
            b.bind("<ButtonPress-1>", lambda e, cm=cmd: self._btn(cm))
            b.bind("<ButtonRelease-1>", lambda e: self._btn((0, 0)))
        self.hint = ttk.Label(top, text="", foreground=GREY, wraplength=220, justify="left")
        self.hint.pack(side="left", padx=8)

        self.vscale = self._scale(ctl, "ความเร็วสั่งสูงสุด (m/s)", self.vcmd, 0.1,
                                  max(0.2, round(self.robot.v_max_nom * 1.2, 1)))
        self._scale(ctl, "มุม Flipper (องศา)", self.flip_var, 0, 90)
        self._scale(ctl, "ความสูงขั้น สนามรวม (m)", self.step_h, 0.02, 0.35,
                    command=lambda *_: self._step_changed())
        vrow = ttk.Frame(ctl)
        vrow.pack(fill="x", pady=(4, 0))
        ttk.Label(vrow, text="มุมมอง (V)").pack(side="left")
        self.view_cb = ttk.Combobox(vrow, textvariable=self.view_disp, values=VIEWS, state="readonly", width=26)
        self.view_cb.pack(side="right", fill="x", expand=True, padx=(6, 0))
        self.view_cb.bind("<<ComboboxSelected>>", lambda e: (self.view.set(VIEWS[self.view_cb.current()]),
                                                             self.view_cb.selection_clear(), self._focus_canvas()))
        self._scale(ctl, "มุมกล้อง FOV (องศา) · ล้อเมาส์ในโหมด FPV", self.fov, 30, 120)
        row = ttk.Frame(ctl)
        row.pack(fill="x", pady=(2, 0))
        ttk.Checkbutton(row, text="กล้องติดตาม", variable=self.follow).pack(side="left")
        ttk.Button(row, text="โหลดค่าหน้าหลัก", command=self.reload).pack(side="right")
        ttk.Button(row, text="รีเซ็ต (R)", command=self.reset).pack(side="right", padx=3)

        ph = ttk.LabelFrame(ctl, text="📱 มือถือเป็นจอย (Wi-Fi / USB)", padding=6)
        ph.pack(fill="x", pady=(8, 0))
        prow = ttk.Frame(ph)
        prow.pack(fill="x")
        self.phone_btn = ttk.Button(prow, text="เปิดจอยมือถือ", command=self.toggle_phone)
        self.phone_btn.pack(side="left")
        self.phone_state = ttk.Label(prow, text="ปิดอยู่", foreground=GREY, font=FONT_B)
        self.phone_state.pack(side="left", padx=8)
        self.phone_url = tk.Text(ph, height=1, font=("Consolas", 10, "bold"), bd=0, bg="#f1f3f5",
                                 wrap="none", takefocus=0)
        self.phone_info = ttk.Label(ph, text=PHONE_HINT, foreground=GREY, wraplength=330, justify="left")
        self.phone_info.pack(fill="x", pady=(4, 0))

        gp = ttk.LabelFrame(padf, text="🎮 จอยเกม (USB / Bluetooth) + เครื่องยิง", padding=6)
        gp.pack(fill="x")
        srow = ttk.Frame(gp)
        srow.pack(fill="x")
        ttk.Label(srow, text="ชนิดจอย").pack(side="left")
        self.pad_style_cb = ttk.Combobox(srow, state="readonly", width=30,
                                         values=[tr(gamepad.STYLE_NAMES[k]) for k in gamepad.STYLES])
        self.pad_style_cb.current(gamepad.STYLES.index(self.pad_style))
        self.pad_style_cb.pack(side="right", fill="x", expand=True, padx=(6, 0))
        self.pad_style_cb.bind("<<ComboboxSelected>>", lambda e: (
            self.set_pad_style(gamepad.STYLES[self.pad_style_cb.current()]),
            self.pad_style_cb.selection_clear(), self._focus_canvas()))
        self.pad_lbl = ttk.Label(gp, text="ไม่พบจอย", foreground=GREY, font=FONT_B)
        self.pad_lbl.pack(anchor="w", pady=(3, 0))
        self.pad_help = ttk.Label(gp, foreground=GREY, wraplength=330, justify="left", text="")
        self.pad_help.pack(fill="x", pady=(2, 0))
        for lb in (self.pad_help, self.phone_info):          # ตัดบรรทัดตามความกว้างแท็บจริง ไม่ล้นขอบ
            lb.bind("<Configure>", lambda e, w=lb: w.configure(wraplength=max(120, e.width - 6)))
        self._pad_help_text()

        sb = ttk.Scrollbar(logf, orient="vertical")
        sb.pack(side="right", fill="y")
        self.log = tk.Text(logf, height=10, font=("Leelawadee UI", 9), wrap="word", bd=1, relief="solid",
                           yscrollcommand=sb.set)
        self.log.pack(fill="both", expand=True)
        sb.config(command=self.log.yview)
        self.log.tag_configure("ok", foreground=GREEN)
        self.log.tag_configure("bad", foreground=RED)
        self.log.tag_configure("h", font=("Leelawadee UI", 9, "bold"))

    def _scale(self, parent, label, var, lo, hi, command=None):
        f = ttk.Frame(parent)
        f.pack(fill="x", pady=1)
        top = ttk.Frame(f)
        top.pack(fill="x")
        ttk.Label(top, text=label).pack(side="left")
        val = ttk.Label(top, text=f"{var.get():.2f}", font=FONT_B)
        val.pack(side="right")

        def on(v):
            val.config(text=f"{float(v):.2f}")
            if command:
                command()
        s = ttk.Scale(f, from_=lo, to=hi, variable=var, command=on)
        s.pack(fill="x")
        var.trace_add("write", lambda *_: val.config(text=f"{var.get():.2f}"))
        return s

    def _param_text(self):
        rb, q = self.robot, self.robot.req
        return (f"พารามิเตอร์: M={rb.M:.0f} kg  r={rb.r} m  i={rb.gear:g}:1  η={rb.eta}  "
                f"มอเตอร์ {q.n_motors}× {rb.mot.nominal_torque} N·m @ {rb.mot.nominal_speed:.0f} rpm  "
                f"P_max {rb.mot.max_power:.0f} W  v_nom {rb.v_max_nom:.2f} m/s")

    def _log(self, s, tag=None):
        self.log.insert("end", s + "\n", tag)
        self.log.see("end")

    # ------------------------------------------------------------ เลือก/สร้างใหม่
    def _focus_canvas(self):
        """คืนโฟกัสคีย์บอร์ดให้ภาพ 3D (หน่วงเวลา เพราะ Combobox ดึงโฟกัสกลับหลังปิดรายการ)"""
        self.keys.clear()
        for ms in (1, 60, 200):
            self.after(ms, self.canvas.focus_set)

    def _pending_changed(self):
        """เลือกในเมนูแล้ว ยังไม่เปลี่ยนจนกว่าจะกด ✔ ตกลง"""
        for cb in self.combos:
            cb.selection_clear()
        changed = (self.dtype_var.get() != tr(DRIVES[self.dtype]["name"])
                   or self.scen_var.get() != tr(dict(SCENARIOS)[self.scen_key]))
        self.pending_lbl.config(text="● เลือกแล้ว — กด ✔ ตกลง เพื่อเปลี่ยน" if changed else "")
        self._focus_canvas()

    def _cancel_pending(self):
        self.dtype_var.set(tr(DRIVES[self.dtype]["name"]))
        self.scen_var.set(tr(dict(SCENARIOS)[self.scen_key]))
        self.pending_lbl.config(text="")
        self._focus_canvas()

    def _on_select(self):
        names = {tr(d["name"]): k for k, d in DRIVES.items()}
        self.dtype = names.get(self.dtype_var.get(), self.dtype)
        self.scen_key = {tr(n): k for k, n in SCENARIOS}.get(self.scen_var.get(), self.scen_key)
        self.pending_lbl.config(text="")
        self.rebuild()
        self._focus_canvas()

    def _step_changed(self):
        if self.scen_key == "free" and not self.runner:
            req = self.params[0]
            self.scen = build_scenario("free", req.slope_deg, self.step_h.get())

    def rebuild(self, log=True):
        self.stop_auto(quiet=True)
        req, mot, gear, eta = self.params
        self.scen = build_scenario(self.scen_key, req.slope_deg, self.step_h.get())
        self.robot = Robot(req, mot, gear, eta, self.dtype)
        self.robot.reset(*self.scen.runs[0]["start"])
        self.flip_var.set(0.0)
        self._reset_launcher()
        self.desc.config(text=self.scen.desc)
        self.vscale.configure(to=max(0.2, round(self.robot.v_max_nom * 1.2, 1)))
        k = self.robot.kind
        hint = "W/S = เดินหน้า/ถอย\nA/D = เลี้ยว\nSpace = หยุด  R = รีเซ็ต"
        if k == "mecanum":
            hint = "W/S = เดินหน้า/ถอย\nA/D = สไลด์ข้าง\nQ/E = หมุนตัว\nSpace = หยุด  R = รีเซ็ต"
        elif k == "hybrid":
            hint = "W/S = เดินหน้า/ถอย\nA/D = เลี้ยว\nQ/E = Flipper ขึ้น/ลง\nSpace = หยุด  R = รีเซ็ต"
        elif k == "ackermann":
            hint = "W/S = เดินหน้า/ถอย\nA/D = หักพวงมาลัย\n(หมุนรอบตัวไม่ได้)\nSpace = หยุด  R = รีเซ็ต"
        self.hint.config(text=hint + "\nJ/L I/K = หมุนกล้อง ±30°\n(แป้นไทย/อังกฤษได้)")
        if log:
            self._log(f"— {DRIVES[self.dtype]['short']} · {self.scen.name} —", "h")

    def reload(self):
        self.params = self.get_params()
        self.rebuild()
        self.vcmd.set(round(min(self.params[0].velocity, self.robot.v_max_nom), 2))
        self._log(self._param_text())

    def set_design(self, dtype):
        """รับแบบใหม่จากหน้าคำนวณ: เปลี่ยนระบบขับแล้วโหลดค่าทั้งหมด"""
        self.dtype = dtype
        self._cancel_pending()
        self.reload()

    def reset(self):
        self.stop_auto(quiet=True)
        self.robot.reset(*self.scen.runs[0]["start"])
        self.flip_var.set(0.0)
        self.fpv_look = [0.0, math.radians(-8)]
        self._reset_launcher()

    # ------------------------------------------------------------ เครื่องยิง + เป้า
    def _reset_launcher(self):
        """กระสุนเต็ม เป้าใหม่ 3 อัน ด้านหน้าหุ่นยนต์ 4, 6, 8 m"""
        rb = self.robot
        rb.aim[:] = [0.0, math.radians(10)]
        self.thr = 0.0
        self.speed_level, self.pad_hold = 1, False
        self.shots, self.impacts = [], []
        self.ammo, self.cool = AMMO, 0.0
        c, s_ = math.cos(rb.yaw), math.sin(rb.yaw)
        self.targets = []
        world = self.scen.world

        def clear(x, y):                       # พื้นเรียบ: รอบเป้าสูง 0 ทั้งหมด (ไม่ทับทางลาด/ขั้น/บันได)
            return all(world.height(x + dx, y + dy, rb) == 0.0 and not world.collide([(x + dx, y + dy)])
                       for dx in (-0.4, 0, 0.4) for dy in (-0.4, 0, 0.4))
        for d, off in ((4.0, 0.8), (6.0, -1.0), (8.0, 0.3)):
            spot = None
            for k in range(60):                # ถ้าวางไม่ได้ ขยับออกด้านข้างทีละ 0.5 m สลับซ้าย/ขวา
                o2 = off + (k + 1) // 2 * 0.5 * (1 if k % 2 else -1)
                x, y = rb.x + d * c - o2 * s_, rb.y + d * s_ + o2 * c
                if clear(x, y) and all(math.hypot(x - t["x"], y - t["y"]) > 1.0 for t in self.targets):
                    spot = (x, y)
                    break
            x, y = spot or (rb.x + d * c - off * s_, rb.y + d * s_ + off * c)
            self.targets.append({"x": x, "y": y, "z": world.height(x, y, rb), "hit": False})

    def _say(self, text, sec=2.5):
        self.msg = (text, time.monotonic() + sec)

    def fire(self):
        """ยิง 1 นัด — ยิงได้เฉพาะตอนอยู่ในโหมดเครื่องยิง (กด L2 ค้าง)"""
        if not self.launcher_mode:
            b = self.btn("L2")
            self._say(L(f"ยิงไม่ได้ — กด {b} ค้างเพื่อเข้าโหมดเครื่องยิงก่อน",
                        f"Cannot fire — hold {b} to enter launcher mode first"))
            return False
        if self.ammo <= 0:
            b = self.btn("options")
            self._say(L(f"กระสุนหมด — กด R (หรือ {b}) เพื่อรีเซ็ต", f"Out of ammo — press R (or {b}) to reset"))
            return False
        if self.cool > 0:
            return False
        p, d = self.robot.muzzle()
        self.shots.append({"p": p, "v": tuple(k * SHOT_SPEED for k in d), "t": 0.0})
        self.ammo -= 1
        self.cool = FIRE_COOLDOWN
        return True

    def _shots_step(self, dt):
        self.cool = max(0.0, self.cool - dt)
        world, rb, keep = self.scen.world, self.robot, []
        for sh in self.shots:
            n = 4
            for _ in range(n):
                h = dt / n
                x, y, z = sh["p"]
                vx, vy, vz = sh["v"]
                vz -= G * h
                sh["p"], sh["v"], sh["t"] = (x + vx * h, y + vy * h, z + vz * h), (vx, vy, vz), sh["t"] + h
                hit = None
                for tg in self.targets:
                    if not tg["hit"] and abs(sh["p"][0] - tg["x"]) < TARGET_SIZE / 2 + 0.04 and \
                            abs(sh["p"][1] - tg["y"]) < TARGET_SIZE / 2 + 0.04 and \
                            tg["z"] - 0.04 <= sh["p"][2] <= tg["z"] + TARGET_SIZE + 0.04:
                        hit = tg
                if hit:
                    hit["hit"] = True
                    self.impacts.append({"p": sh["p"], "t": 0.0, "hit": True})
                    n_ = sum(t['hit'] for t in self.targets)
                    self._say(L(f"ยิงโดนเป้า! ({n_}/{len(self.targets)})", f"Target hit! ({n_}/{len(self.targets)})"))
                    break
                if sh["p"][2] <= world.height(sh["p"][0], sh["p"][1], rb) or sh["t"] > 6:
                    self.impacts.append({"p": sh["p"], "t": 0.0, "hit": False})
                    break
            else:
                keep.append(sh)
        self.shots = keep
        for im in self.impacts:
            im["t"] += dt
        self.impacts = [im for im in self.impacts if im["t"] < 3.0]

    def trajectory(self):
        """เส้นทางกระสุนที่จะยิงออกไป (ใช้วาดเส้นเล็ง) และจุดตก"""
        p, d = self.robot.muzzle()
        v = [k * SHOT_SPEED for k in d]
        pts, world, rb = [p], self.scen.world, self.robot
        for _ in range(120):
            h = 0.03
            v[2] -= G * h
            p = (p[0] + v[0] * h, p[1] + v[1] * h, p[2] + v[2] * h)
            pts.append(p)
            if p[2] <= world.height(p[0], p[1], rb):
                break
        return pts

    # ------------------------------------------------------------ จอยเกม
    def _pad_frame(self, dt):
        """อ่านจอยเกมหนึ่งครั้งต่อเฟรม: L1 เดินหน้า, R1 ถอย, ✕ ระดับความเร็ว, ○ หยุด, เลี้ยว, เครื่องยิง"""
        st = gamepad.read_page(self)
        self.pad_state = st
        txt = (L(f"เชื่อมต่อแล้ว: {st.name}", f"Connected: {st.name}") if st
               else L("ไม่พบจอย (เสียบจอยแล้วรอ 2 วินาที)", "No gamepad found (plug it in and wait 2 s)"))
        if self.pad_lbl.cget("text") != txt:
            self.pad_lbl.config(text=txt, foreground=GREEN if st else GREY)
        self.pad_cmd = None
        rb = self.robot
        self.launcher_mode = bool(st and st["L2"]) or "g" in self.keys
        if not st:
            self.thr = 0.0
            if "g" in self.keys:                           # คีย์บอร์ด: G ค้าง = โหมดเครื่องยิง, IJKL = เล็ง
                ks = self.keys
                self._aim((1 if "j" in ks else 0) - (1 if "l" in ks else 0),
                          (1 if "i" in ks else 0) - (1 if "k" in ks else 0), dt)
            return
        new = self.pad.edges.pressed(st)
        if "triangle" in new:
            self.cycle_view()
        if "options" in new:
            self.reset()
        if "square" in new:
            self.fpv_look[:] = [0.0, math.radians(-8)]
        if "R2" in new:
            self.fire()
        # ✕ = เพิ่มความเร็ว 1 ระดับ (สูงสุด 4) · ไม่กด = คงระดับเดิม
        if "cross" in new and self.speed_level < SPEED_LEVELS:
            self.speed_level += 1
            self._say(L(f"ความเร็วระดับ {self.speed_level}/{SPEED_LEVELS}",
                        f"Speed level {self.speed_level}/{SPEED_LEVELS}"), 1.2)
        # ○ = หยุดทันที กลับระดับ 1 และไม่ขยับจนกว่าจะปล่อย L1/R1
        if "circle" in new:
            self.stop_auto(quiet=True)
            rb.vL = rb.vR = rb.vy = 0.0
            self.speed_level, self.pad_hold = 1, True
            self._say(L("หยุด", "Stop"), 1.2)
        if self.pad_hold and not (st["L1"] or st["R1"]):
            self.pad_hold = False
        # L1 ค้าง = เดินหน้า · R1 ค้าง = ถอยหลัง · ปล่อย = หยุด
        k = self.speed_level / SPEED_LEVELS
        if self.pad_hold or st["L1"] == st["R1"]:
            self.thr = 0.0
        else:
            self.thr = k if st["L1"] else -k
        if rb.has_flipper and (st["up"] or st["down"]):
            self.flip_var.set(clamp(self.flip_var.get() + 45 * dt * (1 if st["up"] else -1), 0, 90))
        turn = side = 0.0
        if self.launcher_mode:
            self._aim(-st.rx, st.ry, dt)                   # โหมดเครื่องยิง: อนาล็อกขวา = เล็ง
        elif rb.kind == "mecanum":
            turn = -st.rx
        elif st.rx or st.ry:                               # โหมดขับ: อนาล็อกขวา = หมุนกล้องบนหุ่นยนต์
            if self.view.get() != VIEWS[1]:
                self.view.set(VIEWS[1])
            self.fpv_look[0] = clamp(self.fpv_look[0] - st.rx * CAM_RATE * dt, -CAM_LIMIT, CAM_LIMIT)
            self.fpv_look[1] = clamp(self.fpv_look[1] + st.ry * CAM_RATE * dt, -CAM_LIMIT, CAM_LIMIT)
        if rb.kind == "mecanum":
            side = -st.lx
        else:
            turn = -st.lx
        if self.pad_hold:
            turn = side = 0.0
        if self.thr or turn or side:
            self.pad_cmd = (self.thr, turn, side)

    def btn(self, name):
        """ชื่อปุ่มตามจอยที่เลือก (auto: ตามจอยที่เจอ — XInput = ชื่อแบบ Xbox)"""
        style = self.pad_style
        if style == "auto":
            style = "xbox" if getattr(self.pad, "kind", None) == "xinput" else "ps4"
        return gamepad.label(name, style)

    def _pad_help_text(self):
        style = self.pad_style if self.pad_style != "auto" else "ps4"
        txt = gamepad.fmt(PAD_HELP[i18n.get_lang() if i18n.get_lang() in PAD_HELP else "th"], style)
        if self.pad_style == "auto":
            txt += L("\n(อัตโนมัติ: แสดงชื่อปุ่มแบบ PS4 · จอย Xbox: LB/RB/LT/RT แทน L1/R1/L2/R2)",
                     "\n(Auto: PS4 names shown · Xbox pad: LB/RB/LT/RT instead of L1/R1/L2/R2)")
        self.pad_help.config(text=txt)

    def set_pad_style(self, style):
        """เลือกชนิดจอย (PS4 / Xbox / อัตโนมัติ) — จำไว้ใช้ครั้งถัดไป"""
        self.pad_style = style if style in gamepad.STYLES else "auto"
        if self.pad:
            self.pad.set_style(self.pad_style)
        save_pad_style(self.pad_style)
        if self.pad_style_cb.current() != gamepad.STYLES.index(self.pad_style):
            self.pad_style_cb.current(gamepad.STYLES.index(self.pad_style))
        self._pad_help_text()

    def _aim(self, pan, tilt, dt):
        a = self.robot.aim
        a[0] = clamp(a[0] + pan * AIM_RATE * dt, -AIM_PAN, AIM_PAN)
        a[1] = clamp(a[1] + tilt * AIM_RATE * dt, *AIM_TILT)

    # ------------------------------------------------------------ input
    def _key(self, e):
        if self.tk.call("tk", "windowingsystem") == "win32" and e.keycode in self.WIN_KEYS:
            return self.WIN_KEYS[e.keycode]
        return e.keysym.lower()

    def _has_focus(self):
        """หน้าต่างนี้มีโฟกัสหรือไม่ (ไม่ใช้ focus_get เพราะ error เมื่อเปิดรายการ Combobox)"""
        try:
            return bool(self.tk.call("focus"))
        except tk.TclError:
            return False

    def _no_focus(self, w):
        for c in w.winfo_children():
            if isinstance(c, ttk.Combobox):
                c.configure(takefocus=0)
            elif isinstance(c, (ttk.Button, ttk.Scale, ttk.Checkbutton, tk.Button)):
                c.configure(takefocus=0)
                c.bind("<ButtonRelease-1>", lambda e: self.canvas.focus_set(), add="+")
            self._no_focus(c)

    def _bind_inputs(self):
        self.bind("<KeyPress>", self._kp)
        self.bind("<KeyRelease>", self._kr)
        c = self.canvas
        c.bind("<ButtonPress-1>", lambda e: (setattr(self, "_drag", (e.x, e.y)), c.focus_set()))
        c.bind("<B1-Motion>", self._drag_cam)
        c.bind("<MouseWheel>", lambda e: self._zoom(-e.delta / 120))
        c.bind("<Button-4>", lambda e: self._zoom(-1))
        c.bind("<Button-5>", lambda e: self._zoom(1))

    def _kp(self, e):
        if isinstance(e.widget, ttk.Combobox):
            return
        k = self._key(e)
        job = self._release_jobs.pop(k, None)
        if job:
            self.after_cancel(job)
        self.keys.add(k)
        if k == "r":
            self.reset()
        elif k == "v":
            self.cycle_view()
        elif k == "f":
            self.launcher_mode = "g" in self.keys or bool(self.pad_state and self.pad_state["L2"])
            self.fire()
        elif k == "space":
            self.stop_auto(quiet=True)
            self.robot.vL = self.robot.vR = self.robot.vy = 0.0

    def _kr(self, e):
        k = self._key(e)
        self._release_jobs[k] = self.after(40, lambda: self.keys.discard(k))

    def _btn(self, cmd):
        self.btn_cmd = cmd

    def cycle_view(self):
        self.view.set(VIEWS[(VIEWS.index(self.view.get()) + 1) % len(VIEWS)])

    def _drag_cam(self, e):
        x0, y0 = self._drag
        if self.view.get() == VIEWS[1]:            # FPV: หมุนกล้องบนเสา
            self.fpv_look[0] = clamp(self.fpv_look[0] - (e.x - x0) * 0.006, -CAM_LIMIT, CAM_LIMIT)
            self.fpv_look[1] = clamp(self.fpv_look[1] - (e.y - y0) * 0.006, -CAM_LIMIT, CAM_LIMIT)
            self._drag = (e.x, e.y)
            return
        self.cam["yaw"] -= (e.x - x0) * 0.008
        self.cam["pitch"] = clamp(self.cam["pitch"] + (e.y - y0) * 0.006, 0.08, 1.45)
        self._drag = (e.x, e.y)

    def _zoom(self, d):
        if self.view.get() == VIEWS[1]:            # FPV: ล้อเมาส์ = ซูมด้วย FOV
            self.fov.set(round(clamp(self.fov.get() + 5 * d, 30, 120)))
            return
        self.cam["dist"] = clamp(self.cam["dist"] * (1.1 ** d), 1.2, 30)

    def manual_command(self):
        fwd = turn = side = 0
        if not self._has_focus():
            self.keys.clear()
        ks = self.keys
        if ks & {"w", "up"}: fwd += 1
        if ks & {"s", "down"}: fwd -= 1
        lr = (1 if ks & {"a", "left"} else 0) - (1 if ks & {"d", "right"} else 0)
        qe = (1 if "q" in ks else 0) - (1 if "e" in ks else 0)
        if self.robot.kind == "mecanum":
            side, turn = lr, qe
        else:
            turn = lr
            if self.robot.has_flipper and qe:
                self.flip_var.set(clamp(self.flip_var.get() + 1.5 * qe, 0, 90))
        if not fwd and not turn and not side:
            fwd, turn = self.btn_cmd
        if not fwd and not turn and not side and self.pad_cmd:
            fwd, turn, side = self.pad_cmd
        if not fwd and not turn and not side and self.phone:
            pc = self.phone.command()           # None = ไม่มีมือถือ หรือขาดการเชื่อมต่อ -> หยุด
            if pc:
                if self.robot.has_flipper and pc["flip"]:
                    self.flip_var.set(clamp(self.flip_var.get() + 1.5 * pc["flip"], 0, 90))
                if pc["mode"] == "tank":            # แบบรถถัง: สไลเดอร์ซ้าย/ขวา = ข้างซ้าย/ขวา
                    if pc["L"] or pc["R"]:
                        return (0, 0, 0, (pc["L"], pc["R"]))
                    return (0, pc["rot"], 0)
                fwd = pc["jy"]                      # แบบเกม: จอยเดียว ขึ้น/ลง = เดินหน้า/ถอย
                if self.robot.kind == "mecanum":    # Mecanum: ซ้าย/ขวา = สไลด์ข้าง, ปุ่ม ⟲/⟳ = หมุนตัว
                    side, turn = -pc["jx"], pc["rot"]
                else:
                    turn = -pc["jx"]
        return (fwd, turn, side)

    # ------------------------------------------------------------ ทดสอบอัตโนมัติ
    def start_auto(self):
        self.stop_auto(quiet=True)
        self.queue = list(self.scen.runs)
        self.nb.select(self.tab_log)
        self._log(f"▶ ทดสอบ: {DRIVES[self.dtype]['short']} · {self.scen.name}", "h")
        self._next_run()

    def _next_run(self):
        if not self.queue:
            self.runner = None
            return
        rn = self.queue.pop(0)
        self.runner = AutoRunner(self.robot, self.scen.world, rn, self.vcmd.get())
        self.flip_var.set(self.robot.flipper)

    def stop_auto(self, quiet=False):
        if self.runner and not quiet:
            self._log("■ หยุดการทดสอบ")
        self.runner = None
        self.queue = []
        if self.compare_job:
            self.after_cancel(self.compare_job)
            self.compare_job = None

    def _report(self, res):
        tag = "ok" if res["ok"] else "bad"
        mark = "✔ ผ่าน" if res["ok"] else "✘ ไม่ผ่าน"
        self._log(f"  {res['label']}: {mark}  {res['t']:.1f} s" + ("" if res["ok"] else f" — {res['why']}"), tag)
        self._log(f"     ระยะ {res['dist']:.1f} ม.  เฉลี่ย {res['v']:.2f} m/s  พลังงาน {res['wh']:.2f} Wh  "
                  f"แรงบิดสูงสุด {res['peak']:.0f}%  ลื่น {res['slip']:.0f}%"
                  + (f"  ชน {res['hits']} ครั้ง" if res["hits"] else ""))
        for s in res["segs"]:
            if s["t1"] is not None:
                dur = s["t1"] - s["t0"]
                v = (s["od1"] - s["od0"]) / dur if dur else 0
                self._log(f"     ✔ {s['label']}: {dur:.1f} s  {v:.2f} m/s  {s['wh1']-s['wh0']:.2f} Wh  "
                          f"ลื่น {s['slip']/dur*100 if dur else 0:.0f}%", "ok")
            elif s["t0"] is not None:
                self._log(f"     ✘ {s['label']}: ไม่ผ่าน", "bad")

    def start_compare(self):
        self.stop_auto(quiet=True)
        req, mot, gear, eta = self.params
        v = self.vcmd.get()
        scen = build_scenario(self.scen_key, req.slope_deg, self.step_h.get())
        self.nb.select(self.tab_log)
        self._log(f"⚖ เทียบทุกระบบขับ: {scen.name} (กำลังคำนวณ...)", "h")
        rows, todo = [], list(DRIVES)

        def work():
            if not todo:
                self.compare_job = None
                self._show_compare(scen, rows)
                return
            dk = todo.pop(0)
            res = simulate(req, mot, gear, eta, dk, scen, v)
            rows.append((dk, res))
            n_ok = sum(r["ok"] for r in res)
            self._log(f"  {DRIVES[dk]['short']}: ผ่าน {n_ok}/{len(res)}", "ok" if n_ok == len(res) else "bad")
            self.compare_job = self.after(1, work)
        self.compare_job = self.after(1, work)

    def _show_compare(self, scen, rows):
        win = tk.Toplevel(self)
        win.title(f"เปรียบเทียบระบบขับเคลื่อน — {scen.name}")
        win.geometry("1060x330")
        ttk.Label(win, text=f"{scen.name}: {scen.desc}", font=FONT_B, padding=6).pack(anchor="w")
        cols = ("drive", "res", "upto", "t", "v", "wh", "peak", "slip", "why")
        heads = ("ระบบขับเคลื่อน", "ผล", "ผ่านถึง", "เวลา (s)", "เฉลี่ย (m/s)", "พลังงาน (Wh)",
                 "แรงบิดสูงสุด (%)", "ลื่น (%)", "หมายเหตุ")
        widths = (190, 70, 110, 70, 85, 95, 110, 60, 260)
        tv = ttk.Treeview(win, columns=cols, show="headings", height=8)
        for c, h, w in zip(cols, heads, widths):
            tv.heading(c, text=h)
            tv.column(c, width=w, anchor="w" if c in ("drive", "upto", "why") else "center")
        tv.tag_configure("ok", foreground=GREEN)
        tv.tag_configure("bad", foreground=RED)
        for dk, res in rows:
            n_ok = sum(r["ok"] for r in res)
            t = sum(r["t"] for r in res)
            dist = sum(r["dist"] for r in res)
            wh = sum(r["wh"] for r in res)
            peak = max(r["peak"] for r in res)
            slip = sum(r["slip"] * r["t"] for r in res) / t if t else 0
            if len(res) > 1:
                upto = ", ".join(r["label"].split()[-1] for r in res if r["ok"]) or "-"
            else:
                upto = res[0]["upto"]
            why = "; ".join(r["why"] for r in res if not r["ok"])
            tv.insert("", "end", tags=("ok" if n_ok == len(res) else "bad",), values=(
                DRIVES[dk]["name"], f"{n_ok}/{len(res)}", upto, f"{t:.1f}", f"{dist/t if t else 0:.2f}",
                f"{wh:.2f}", f"{peak:.0f}", f"{slip:.0f}", why))
        tv.pack(fill="both", expand=True, padx=6, pady=4)
        ttk.Label(win, text="ใช้มอเตอร์ เกียร์ และมวลเดียวกันจากหน้าหลัก ต่างกันเฉพาะระบบขับเคลื่อน "
                  "(ค่าพื้นผิวและเกณฑ์ข้ามสิ่งกีดขวางเป็นค่าประมาณ)", foreground=GREY, padding=6).pack(anchor="w")

    # ------------------------------------------------------------ มือถือ
    def toggle_phone(self):
        if self.phone:
            self.phone.stop()
            self.phone = None
            self.phone_btn.config(text="เปิดจอยมือถือ")
            self.phone_state.config(text="ปิดอยู่", foreground=GREY)
            self.phone_url.pack_forget()
            self.phone_info.config(text=PHONE_HINT)
            self._focus_canvas()
            return
        import phone_joy
        try:
            self.phone = phone_joy.PhoneServer().start()
        except OSError as e:
            self.phone = None
            self._log(f"⚠ เปิดจอยมือถือไม่ได้: {e}", "bad")
            return
        urls = self.phone.urls(labelled=True)
        self.phone_btn.config(text="ปิดจอยมือถือ")
        self.phone_state.config(text=f"รอมือถือ · รหัส {self.phone.token}", foreground=ORANGE)
        self.phone_url.config(state="normal", height=len(urls))
        self.phone_url.delete("1.0", "end")
        self.phone_url.insert("1.0", "\n".join(urls))
        self.phone_url.config(state="disabled")
        self.phone_url.pack(fill="x", pady=(4, 0), before=self.phone_info)
        self.phone_info.config(text="พิมพ์ลิงก์ด้านบนในเบราว์เซอร์มือถือ (ถ้ามีหลายบรรทัดให้ลองทีละอัน)"
                                    " · ถ้า Windows ถามเรื่อง Firewall ให้กด อนุญาต (Allow)")
        self._log("📱 จอยมือถือ (เปิดลิงก์ในเบราว์เซอร์มือถือ):", "h")
        for u in urls:
            self._log("   " + u)
        self._focus_canvas()

    def _phone_frame(self):
        """รับปุ่มพิเศษจากมือถือ อัปเดตสถานะการเชื่อมต่อ และส่งค่าที่วัดได้กลับไป (ทุกเฟรม)"""
        ph = self.phone
        if not ph:
            return
        for a in ph.pop_actions():
            if a == "stop":
                self.stop_auto()
                self.robot.vL = self.robot.vR = self.robot.vy = 0.0
            elif a == "reset":
                self.reset()
            elif a == "view":
                self.cycle_view()
            elif a == "camc":                       # กล้องตรง: หันหน้า ก้มเล็กน้อยเหมือนตอนเริ่ม
                self.fpv_look[:] = [0.0, math.radians(-8)]
        n = ph.n_clients()
        txt = f"เชื่อมต่อแล้ว {n} เครื่อง" if n else f"รอมือถือ · รหัส {ph.token}"
        if self.phone_state.cget("text") != txt:
            self.phone_state.config(text=txt, foreground=GREEN if n else ORANGE)
        rb = self.robot
        soc = max(0.0, 1 - rb.used_wh / (rb.batt_wh * rb.req.dod)) * 100
        ph.set_telemetry({
            "name": tr(DRIVES[self.dtype]["short"]), "kind": rb.kind,
            "v": f"{math.hypot((rb.vL + rb.vR) / 2, rb.vy):.2f} m/s", "bat": f"{soc:.0f}%",
            "pitch": f"{math.degrees(rb.pitch):.0f}°", "surf": tr(rb.surface),
            "status": tr(rb.status), "ok": rb.status in ("ปกติ", "พร้อม"), "auto": bool(self.runner),
            "view": tr(self.view.get()).split(" (")[0]})

    def _close(self, relaunch=False):
        if self.phone:
            self.phone.stop()
            self.phone = None
        self.running = False
        self.stop_auto(quiet=True)
        self.destroy()
        if not relaunch and self.on_close:
            self.on_close()

    # ------------------------------------------------------------ loop
    def loop(self):
        if not self.running:
            return
        if not self.visible:                   # ซ่อนอยู่ในโปรแกรมรวม
            self.pad_wait = True
            self.after(appbase.HIDDEN_MS, self.loop)
            return
        try:
            self._frame()
        except Exception:                      # ห้ามให้ loop หยุด มิฉะนั้นภาพค้างและบังคับไม่ได้
            import traceback
            msg = traceback.format_exc()
            if sys.stderr:                     # pythonw (ไอคอนเดสก์ท็อป) ไม่มี stderr
                sys.stderr.write(msg)
            if not getattr(self, "_err_logged", False):
                self._err_logged = True
                self._log("⚠ เกิดข้อผิดพลาด: " + msg.strip().splitlines()[-1], "bad")
        self.after(33, self.loop)

    def _cam_keys(self, dt):
        """J/L = หันกล้องซ้าย/ขวา, I/K = เงย/ก้ม (กดค้าง) หรือจอยกล้องบนมือถือ จำกัด ±30°"""
        ks = self.keys
        if "g" in ks:                              # G ค้าง: IJKL ใช้เล็งเครื่องยิงแทน
            return
        pan = (1 if "j" in ks else 0) - (1 if "l" in ks else 0)
        tilt = (1 if "i" in ks else 0) - (1 if "k" in ks else 0)
        pc = self.phone.command() if self.phone and not (pan or tilt) else None
        if pc:
            pan, tilt = -pc["cx"], pc["cy"]
        if not pan and not tilt:
            return
        if self.view.get() != VIEWS[1]:            # กด IJKL ในมุมมองอื่น = สลับไปกล้องบนหุ่นยนต์
            self.view.set(VIEWS[1])
        self.fpv_look[0] = clamp(self.fpv_look[0] + pan * CAM_RATE * dt, -CAM_LIMIT, CAM_LIMIT)
        self.fpv_look[1] = clamp(self.fpv_look[1] + tilt * CAM_RATE * dt, -CAM_LIMIT, CAM_LIMIT)

    def _frame(self):
        self._phone_frame()
        self._pad_frame(4 * self.DT)
        self._cam_keys(4 * self.DT)
        rb = self.robot
        if not self.runner:
            rb.flipper = self.flip_var.get()
        for _ in range(4):
            cmd = self.runner.command() if self.runner else self.manual_command()
            rb.step(self.scen.world, cmd, self.vcmd.get(), self.DT)
            if self.runner:
                res = self.runner.update(self.DT)
                if res:
                    self._report(res)
                    rb.vL = rb.vR = rb.vy = 0.0
                    self._next_run()
                    if not self.runner:
                        break
        if self.runner:
            self.flip_var.set(rb.flipper)
        self._shots_step(4 * self.DT)
        self.draw()
        self.update_telemetry()

    # ------------------------------------------------------------ render
    def camera(self):
        rb = self.robot
        mode = self.view.get()
        if mode == VIEWS[1]:                       # กล้องบนหุ่นยนต์
            eye = rb.to_world(rb.cam_mount)
            pan, tilt = self.fpv_look
            d_body = (math.cos(tilt) * math.cos(pan), math.cos(tilt) * math.sin(pan), math.sin(tilt))
            o = rb.to_world((0, 0, 0))
            fwd = norm(sub(rb.to_world(d_body), o))
            right = norm(cross(fwd, (0, 0, 1)))
            up = cross(right, fwd)
            return eye, fwd, right, up
        if mode == VIEWS[2]:                       # มุมสูง: มองลงตรง หันตามหัวหุ่นยนต์
            h = max(4.0, self.cam["dist"] * 1.6)
            eye = (rb.x, rb.y, rb.z + h)
            fwd = (0.0, 0.0, -1.0)
            up = (math.cos(rb.yaw), math.sin(rb.yaw), 0.0)
            right = cross(fwd, up)
            return eye, fwd, right, up
        if self.follow.get():
            self._target = (rb.x, rb.y, rb.z + 0.2)
        tgt = getattr(self, "_target", (rb.x, rb.y, 0.2))
        c = self.cam
        eye = (tgt[0] + c["dist"] * math.cos(c["pitch"]) * math.cos(c["yaw"]),
               tgt[1] + c["dist"] * math.cos(c["pitch"]) * math.sin(c["yaw"]),
               tgt[2] + c["dist"] * math.sin(c["pitch"]))
        fwd = norm(sub(tgt, eye))
        right = norm(cross(fwd, (0, 0, 1)))
        up = cross(right, fwd)
        return eye, fwd, right, up

    def draw(self):
        cv = self.canvas
        cv.delete("all")
        W, H = cv.winfo_width(), cv.winfo_height()
        if W < 50:
            return
        eye, fwd, right, up = self.camera()
        fpv = self.view.get() == VIEWS[1]
        f = (H / 2) / math.tan(math.radians(clamp(self.fov.get(), 20, 150)) / 2)
        NEAR = 0.03

        def proj(p):
            d = sub(p, eye)
            zc = dot(d, fwd)
            if zc < NEAR:
                return None
            return (W / 2 + f * dot(d, right) / zc, H / 2 - f * dot(d, up) / zc, zc)

        def proj_poly(poly):
            """ฉายรูปหลายเหลี่ยม ตัดส่วนที่อยู่หลังกล้อง (near-plane clipping) — จำเป็นในโหมด FPV"""
            cam = []
            for p in poly:
                d = sub(p, eye)
                cam.append((dot(d, right), dot(d, up), dot(d, fwd)))
            if all(c[2] >= NEAR for c in cam):
                clipped = cam
            else:
                clipped = []
                for i, a in enumerate(cam):
                    b = cam[(i + 1) % len(cam)]
                    if a[2] >= NEAR:
                        clipped.append(a)
                    if (a[2] >= NEAR) != (b[2] >= NEAR):
                        t = (NEAR - a[2]) / (b[2] - a[2])
                        clipped.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(3)))
                if len(clipped) < 3:
                    return None
            return [(W / 2 + f * x / z, H / 2 - f * y / z, z) for x, y, z in clipped]

        rb = self.robot
        cv.configure(bg="#cfe3f3" if fpv else "#e8efe6")   # FPV: ท้องฟ้า
        if fpv:
            g = proj_poly([(rb.x - 80, rb.y - 80, 0), (rb.x + 80, rb.y - 80, 0),
                           (rb.x + 80, rb.y + 80, 0), (rb.x - 80, rb.y + 80, 0)])
            if g:
                cv.create_polygon(*[c for p in g for c in p[:2]], fill="#e8efe6", outline="")
        gx0, gx1 = int(min(-6, rb.x - 8)), int(max(24, rb.x + 8))
        gy0, gy1 = int(min(-8, rb.y - 8)), int(max(8, rb.y + 8))
        lines = [((k, gy0, 0), (k, gy1, 0)) for k in range(gx0, gx1 + 1)] + \
                [((gx0, k, 0), (gx1, k, 0)) for k in range(gy0, gy1 + 1)]
        for (a, b) in lines:
            n = 16
            pts = []
            for s in range(n + 1):
                t = s / n
                p = proj((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, 0))
                if p:
                    pts += [p[0], p[1]]
                else:
                    if len(pts) >= 4:
                        cv.create_line(*pts, fill="#c8d6c4")
                    pts = []
            if len(pts) >= 4:
                cv.create_line(*pts, fill="#c8d6c4")

        # พื้นผิว/ช่องว่าง (วาดก่อนเสมอ)
        for poly, col in self.scen.world.decals():
            pp = proj_poly(poly)
            if pp:
                cv.create_polygon(*[c for p in pp for c in p[:2]], fill=col, outline="")

        light = norm((0.4, 0.6, 1.0))
        polys = []
        world_faces = self.scen.world.faces()
        tgt_faces = []
        for tg in self.targets:
            h = TARGET_SIZE * (0.35 if tg["hit"] else 1.0)          # โดนแล้ว = ล้มลง สีเทา
            col = "#8c959f" if tg["hit"] else "#cf222e"
            hs = TARGET_SIZE / 2
            tgt_faces += box(tg["x"] - hs, tg["x"] + hs, tg["y"] - hs, tg["y"] + hs, tg["z"], tg["z"] + h, col)
        for i, (poly, color) in enumerate(world_faces + tgt_faces + rb.faces()):
            pp = proj_poly(poly)
            if not pp:
                continue
            nrm = norm(cross(sub(poly[1], poly[0]), sub(poly[2], poly[0])))
            k = 0.55 + 0.5 * abs(dot(nrm, light))
            depth = sum(p[2] for p in pp) / len(pp)
            polys.append((depth, [c for p in pp for c in p[:2]], shade(color, k)))
        polys.sort(key=lambda t: -t[0])

        tr = [proj(p) for p in rb.trail]
        pts = [c for p in tr if p for c in p[:2]]
        if len(pts) >= 4:
            cv.create_line(*pts, fill=ORANGE, width=2)
        if self.runner and self.runner.run["route"]:
            rp = [proj((x, y, 0.02)) for x, y in self.runner.run["route"]]
            for p in rp:
                if p:
                    cv.create_oval(p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3, outline=BLUE)

        for _, pts, col in polys:
            cv.create_polygon(*pts, fill=col, outline=shade(col, 0.7))

        for (x, y, z, text) in self.scen.world.labels:
            p = proj((x, y, z))
            if p:
                cv.create_text(p[0], p[1], text=text, font=FONT_B, fill="#24292f")

        for k, tg in enumerate(self.targets, 1):                 # ป้ายเป้า
            p = proj((tg["x"], tg["y"], tg["z"] + TARGET_SIZE + 0.15))
            if p:
                cv.create_text(p[0], p[1], text=L(f"เป้า {k}", f"Target {k}") + (" ✔" if tg["hit"] else ""), font=FONT_B,
                               fill=GREY if tg["hit"] else RED)
        for sh in self.shots:                                    # กระสุน
            p = proj(sh["p"])
            if p:
                r_ = max(2.0, min(8.0, f * 0.035 / p[2]))
                cv.create_oval(p[0] - r_, p[1] - r_, p[0] + r_, p[1] + r_, fill=ORANGE, outline="#24292f")
        for im in self.impacts:                                  # จุดตก / จุดโดน
            p = proj(im["p"])
            if p:
                r_ = 6 + 30 * im["t"]
                cv.create_oval(p[0] - r_, p[1] - r_ * 0.5, p[0] + r_, p[1] + r_ * 0.5,
                               outline=GREEN if im["hit"] else ORANGE, width=2)
        if self.launcher_mode:                                   # เส้นเล็ง + จุดตก
            tp = [proj(q) for q in self.trajectory()]
            pts = [c for q in tp if q for c in q[:2]]
            if len(pts) >= 4:
                cv.create_line(*pts, fill=RED, width=2, dash=(6, 4))
            if tp and tp[-1]:
                x_, y_ = tp[-1][:2]
                cv.create_oval(x_ - 12, y_ - 7, x_ + 12, y_ + 7, outline=RED, width=2)
                cv.create_line(x_ - 18, y_, x_ + 18, y_, fill=RED)
                cv.create_line(x_, y_ - 12, x_, y_ + 12, fill=RED)

        if fpv:
            cx, cy = W / 2, H / 2
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                cv.create_line(cx + dx * 8, cy + dy * 8, cx + dx * 22, cy + dy * 22, fill="#ffffff", width=2)
            for (sx, sy) in ((1, 1), (-1, 1), (1, -1), (-1, -1)):          # กรอบมุมจอแบบกล้อง
                x0, y0 = (W - 40 if sx > 0 else 40), (H - 50 if sy > 0 else 60)
                cv.create_line(x0, y0, x0 - sx * 30, y0, fill="#ffffff", width=2)
                cv.create_line(x0, y0, x0, y0 - sy * 30, fill="#ffffff", width=2)
            pan, tilt = (math.degrees(a) for a in self.fpv_look)
            for yy, txt, fnt in ((96, f"● CAM   FOV {self.fov.get():.0f}°   แพน {pan:+.0f}°   ก้มเงย {tilt:+.0f}°", FONT_B),
                                 (120, "J/L = หันซ้าย/ขวา · I/K = เงย/ก้ม (±30°) · ล้อเมาส์ = FOV · V = มุมมอง", FONT)):
                tid = cv.create_text(W - 60, yy, anchor="ne", font=fnt, fill="#ffffff", text=txt)
                x0, y0, x1, y1 = cv.bbox(tid)
                rid = cv.create_rectangle(x0 - 6, y0 - 2, x1 + 6, y1 + 2, fill="#24292f", outline="")
                cv.tag_raise(tid, rid)
            self._draw_orient(cv, rb, 10, 54)
        title = f"{DRIVES[self.dtype]['name']}  ·  {self.scen.name}"
        if self.runner:
            title += f"  ·  ทดสอบอัตโนมัติ: {self.runner.run['label']}  {self.runner.t:.1f} s"
        cv.create_text(10, 10, anchor="nw", fill="#24292f", font=FONT_B, text=title)
        cv.create_text(10, 30, anchor="nw", fill=GREY, font=FONT,
                       text="ลากเมาส์ = หมุนกล้อง · ล้อเมาส์ = ซูม · W/A/S/D = ขับ · V = มุมมอง")
        v = math.hypot((rb.vL + rb.vR) / 2, rb.vy)
        load = max(abs(rb.TL), abs(rb.TR)) / rb.mot.nominal_torque * 100
        soc = max(0.0, 1 - rb.used_wh / (rb.batt_wh * rb.req.dod)) * 100
        hud = (f"{v:.2f} m/s   เอียง {math.degrees(rb.pitch):.0f}°   แรงบิด {load:.0f}%   "
               f"แบต {soc:.0f}%   พื้น: {rb.surface}")
        pan, tilt = (math.degrees(a) for a in rb.aim)
        b2 = self.btn("L2")
        nhit = sum(t['hit'] for t in self.targets)
        if i18n.get_lang() == "en":
            mode = f"launcher (holding {b2})" if self.launcher_mode else "drive"
            lh = (f"Mode: {mode}   aim {pan:+.0f}° / elevation {tilt:+.0f}°   ammo {self.ammo}/{AMMO}   "
                  f"targets {nhit}/{len(self.targets)}")
            if self.pad_state:
                lh += f"   speed level {self.speed_level}/{SPEED_LEVELS} ({self.speed_level * 100 // SPEED_LEVELS}%)"
        else:
            mode = f"เครื่องยิง ({b2} ค้าง)" if self.launcher_mode else "ขับ"
            lh = (f"โหมด: {mode}   เล็ง {pan:+.0f}° / เงย {tilt:+.0f}°   กระสุน {self.ammo}/{AMMO}   "
                  f"เป้า {nhit}/{len(self.targets)}")
            if self.pad_state:
                lh += f"   ความเร็วระดับ {self.speed_level}/{SPEED_LEVELS} ({self.speed_level * 100 // SPEED_LEVELS}%)"
        tid = cv.create_text(14, H - 48, anchor="w", text=lh, font=FONT_B,
                             fill=RED if self.launcher_mode else "#24292f")
        x0, y0, x1, y1 = cv.bbox(tid)
        rid = cv.create_rectangle(x0 - 6, y0 - 3, x1 + 6, y1 + 3, fill="#fff8e1" if self.launcher_mode else "white",
                                  outline="#d0d7de")
        cv.tag_raise(tid, rid)
        if self.msg[0] and time.monotonic() < self.msg[1]:
            mid = cv.create_text(W / 2, 70, text=self.msg[0], font=("Leelawadee UI", 13, "bold"), fill="#ffffff")
            x0, y0, x1, y1 = cv.bbox(mid)
            bg = cv.create_rectangle(x0 - 12, y0 - 6, x1 + 12, y1 + 6, outline="",
                                     fill=GREEN if ("โดน" in self.msg[0] or "hit" in self.msg[0]) else "#24292f")
            cv.tag_raise(mid, bg)
        cv.create_rectangle(8, H - 34, 16 + 7.2 * len(hud), H - 8, fill="white", outline="#d0d7de")
        cv.create_text(14, H - 21, anchor="w", text=hud, font=FONT_B,
                       fill=GREEN if rb.status in ("ปกติ", "พร้อม") else RED)
        watermark.stamp(cv, W, H, dark=fpv)          # ลายน้ำผู้พัฒนา วาดใหม่ทุกเฟรม วาดหลังสุดจึงอยู่บนสุดเสมอ

    def _draw_orient(self, cv, rb, x0, y0, size=176):
        """แผนผังมองจากด้านบน (เฉพาะโหมด FPV): ตัวรถชี้ขึ้นเสมอ แสดงตำแหน่งล้อ/สายพาน
        มุมเลี้ยวล้อหน้า Flipper และกรวยสีเหลือง = ทิศที่กล้องหัน (แพน) กว้างตาม FOV"""
        r, L, B, kd = rb.r, rb.L, rb.B, rb.kind
        ext = L / 2 + (FLIPPER_LEN if rb.has_flipper else 0.0) + 0.05
        s = (size * 0.27) / max(ext, rb.width / 2 + 0.05)  # ตัวรถกินพื้นที่ ~60% ที่เหลือเป็นกรวยกล้อง
        cx, cy = x0 + size / 2, y0 + 26 + size * 0.62    # กรวยกล้องชี้ไปด้านหน้า จึงวางตัวรถต่ำลง

        def P(x, y):                                   # พิกัดตัวรถ (x หน้า, y ซ้าย) -> จอ
            return cx - y * s, cy - x * s

        def rect(xa, xb, ya, yb, fill, outline="#d0d7de", ang=0.0, xc=None, yc=None):
            xc = (xa + xb) / 2 if xc is None else xc
            yc = (ya + yb) / 2 if yc is None else yc
            c, sn = math.cos(ang), math.sin(ang)
            pts = []
            for x, y in ((xa, ya), (xb, ya), (xb, yb), (xa, yb)):
                dx, dy = x - xc, y - yc
                pts += P(xc + dx * c - dy * sn, yc + dx * sn + dy * c)
            cv.create_polygon(*pts, fill=fill, outline=outline)

        cv.create_rectangle(x0, y0, x0 + size, y0 + size + 70, fill="#24292f", outline="#57606a")
        cv.create_text(x0 + 8, y0 + 4, anchor="nw", fill="#ffffff", font=FONT_B, text="ทิศรถ / กล้อง")
        # กรวยกล้อง (วาดก่อนตัวรถ ให้อยู่ด้านล่าง)
        pan = self.fpv_look[0]
        W, H = max(cv.winfo_width(), 2), max(cv.winfo_height(), 2)
        half = math.atan(math.tan(math.radians(self.fov.get()) / 2) * W / H)
        mx, my, _ = rb.cam_mount
        R = size * 0.52 / s
        cone = [*P(mx, my)]
        for k in range(9):
            a = pan - half + 2 * half * k / 8
            cone += P(mx + R * math.cos(a), my + R * math.sin(a))
        cv.create_polygon(*cone, fill="#5c4d16", outline="#f0b429")
        cv.create_line(*P(mx, my), *P(mx + R * math.cos(pan), my + R * math.sin(pan)), fill="#f0b429",
                       width=2, arrow="last")
        # ตัวรถ ล้อ สายพาน
        if rb.tracked:
            tw = 0.08
            rect(-L / 2 + 0.03, L / 2 - 0.03, -B / 2 + tw / 2, B / 2 - tw / 2, "#2f6f3e")
            for sd in (-1, 1):
                rect(-L / 2, L / 2, sd * B / 2 - tw / 2, sd * B / 2 + tw / 2, "#30363d", "#8c959f")
            if rb.has_flipper:
                lf = FLIPPER_LEN * math.cos(math.radians(rb.flipper))
                for sd in (-1, 1):
                    yc = sd * (B / 2 + 0.065)
                    for xp, d in ((L / 2, 1), (-L / 2, -1)):
                        rect(min(xp, xp + d * lf), max(xp, xp + d * lf), yc - 0.025, yc + 0.025, "#8c959f", "#d0d7de")
        else:
            body = {"diff": "#1f6feb", "skid4": "#2f6f3e", "ackermann": "#8250df", "mecanum": "#bf8700"}[kd]
            rect(-L / 2, L / 2, -B / 2 + 0.05, B / 2 - 0.05, body)
            ww = 0.06
            if kd == "diff":
                for sd in (-1, 1):
                    rect(-r, r, sd * B / 2 - ww / 2, sd * B / 2 + ww / 2, "#111111", "#8c959f")
                rc = 0.35 * r
                rect(-L / 2 + 0.02, -L / 2 + 2 * rc + 0.02, -0.02, 0.02, "#57606a")
            else:
                wx = L / 2 - r * 0.6
                for xc in (-wx, wx):
                    for sd in (-1, 1):
                        st = rb.steer if (kd == "ackermann" and xc > 0) else 0.0
                        rect(xc - r, xc + r, sd * B / 2 - ww / 2, sd * B / 2 + ww / 2,
                             "#c9a227" if kd == "mecanum" else "#111111",
                             "#ffd8a8" if st else "#8c959f", ang=st, xc=xc, yc=sd * B / 2)
                        if kd == "mecanum":            # ลูกกลิ้ง 45° (เรียงเป็นรูป X)
                            g = sd * (1 if xc > 0 else -1)
                            cv.create_line(*P(xc - r * 0.6, sd * B / 2 - g * ww * 0.5),
                                           *P(xc + r * 0.6, sd * B / 2 + g * ww * 0.5), fill="#24292f", width=2)
        cv.create_polygon(*P(L / 2 + 0.02, 0), *P(L / 2 - 0.07, 0.06), *P(L / 2 - 0.07, -0.06),
                          fill="#cf222e", outline="#ffffff")             # ลูกศรด้านหน้ารถ
        cv.create_text(*P(L / 2 - 0.10, 0), anchor="n", fill="#ffffff", font=FONT, text="หน้า")
        # ตัวเลข
        pd = math.degrees(pan)
        side = "ตรง" if abs(pd) < 0.5 else (f"ซ้าย {abs(pd):.0f}°" if pd > 0 else f"ขวา {abs(pd):.0f}°")
        tilt = math.degrees(self.fpv_look[1])
        lines = [f"กล้องหัน {side} · ก้มเงย {tilt:+.0f}°"]
        if kd == "ackermann":
            sd = math.degrees(rb.steer)
            lines.append("ล้อหน้า ตรง" if abs(sd) < 0.5 else
                         f"ล้อหน้า เลี้ยว{'ซ้าย' if sd > 0 else 'ขวา'} {abs(sd):.0f}°")
        elif rb.has_flipper:
            lines.append(f"Flipper {rb.flipper:.0f}°")
        else:
            lines.append(f"ทิศรถ {math.degrees(rb.yaw) % 360:.0f}°")
        for k, t in enumerate(lines):
            cv.create_text(x0 + 8, y0 + size + 36 + k * 18, anchor="w", fill="#f0b429" if k == 0 else "#ffffff",
                           font=FONT, text=t)

    def update_telemetry(self):
        rb = self.robot
        v = (rb.vL + rb.vR) / 2
        self.tl["v"].config(text=f"{math.hypot(v, rb.vy):.2f} m/s ({math.hypot(v, rb.vy)*3.6:.1f} km/h)")
        self.tl["vlr"].config(text=f"{rb.vL:.2f} / {rb.vR:.2f} / {rb.vy:.2f}")
        crr, mu, name = self.scen.world.friction(rb.x, rb.y, rb)
        self.tl["surf"].config(text=f"{name} ({crr:.2f}, {mu:.2f})")
        self.tl["pitch"].config(text=f"{math.degrees(rb.pitch):.1f}°")
        self.tl["p"].config(text=f"{rb.p_elec:.0f} W")
        soc = max(0.0, 1 - rb.used_wh / (rb.batt_wh * rb.req.dod)) * 100
        self.tl["bat"].config(text=f"{soc:.1f}%  ({rb.used_wh:.2f} Wh)")
        self.tl["heat"].config(text=f"{min(rb.heat, 1)*100:.0f}%" + (" (จำกัดแรงบิด)" if rb.overheat else ""),
                               foreground=RED if rb.overheat else "black")
        self.tl["cap"].config(text=f"{rb.max_step*100:.0f} / {rb.max_gap*100:.0f} ซม.")
        rt = f"{rb.min_turn_radius:.2f} ม." if rb.kind == "ackermann" else "0 (หมุนรอบตัวได้)"
        self.tl["size"].config(text=f"{rb.width*100:.0f} ซม. / {rt}")

        b = self.bars
        b.delete("all")
        w = b.winfo_width() or 300
        tn = rb.mot.nominal_torque
        for row, (lbl, T) in enumerate((("มอเตอร์ซ้าย", rb.TL), ("มอเตอร์ขวา", rb.TR))):
            y = 5 + row * 25
            pct = abs(T) / tn
            bw = w - 160
            b.create_text(4, y + 8, anchor="w", text=lbl)
            b.create_rectangle(80, y, 80 + bw, y + 16, outline="#d0d7de")
            col = GREEN if pct <= 1 else (ORANGE if pct <= 2 else RED)
            b.create_rectangle(80, y, 80 + bw * min(pct, 3) / 3, y + 16, fill=col, outline="")
            b.create_line(80 + bw / 3, y - 2, 80 + bw / 3, y + 18, fill="#24292f", dash=(2, 2))
            b.create_text(w - 4, y + 8, anchor="e", text=f"{T:+.2f} N·m {pct*100:3.0f}%")
        st = rb.status
        self.status.config(text=f"สถานะ: {st}", fg=GREEN if st in ("ปกติ", "พร้อม") else RED)


# ================================================================ standalone
def default_params():
    return Requirement(), Motor(), 30.0, 0.9


if __name__ == "__main__":
    root = tk.Tk()
    root.withdraw()
    if "--lang" in sys.argv[1:-1]:
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    sim = Sim3D(root, default_params)
    sim.on_close = root.destroy
    if "--phone" in sys.argv:                 # python drive_sim3d.py --phone = เปิดจอยมือถือทันที
        sim.toggle_phone()
        if sim.phone and sys.stdout:
            sys.stdout.reconfigure(encoding="utf-8")
            print("จอยมือถือ:", *sim.phone.urls(labelled=True), sep="\n  ", flush=True)
    root.mainloop()
