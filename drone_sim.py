"""
drone_sim.py — แบบจำลองโดรนบิน 3 มิติ ควบคุมด้วยจอยเกม (PS4 / Xbox) ตามมาตรฐานการบังคับโดรน

การบังคับแบบ Mode 2 (มาตรฐานที่ใช้มากที่สุด):
  อนาล็อกซ้าย  ขึ้น/ลง = Throttle (ไต่/ลดระดับ)   ซ้าย/ขวา = Yaw (หมุนหัว)
  อนาล็อกขวา  ขึ้น/ลง = Pitch (เดินหน้า/ถอย)       ซ้าย/ขวา = Roll (บินออกข้าง)
  (Mode 1: สลับ Throttle กับ Pitch)

ติดเครื่อง (Arm) แบบมาตรฐาน DJI: โยกอนาล็อกทั้งสองลงล่างและเข้าหากัน (CSC) ค้างไว้ หรือกด Options / Start
โหมดการบิน (ตาม DJI):
  P  Position — ปล่อยอนาล็อกแล้วโดรนเบรกและลอยนิ่ง (ความเร็วสูงสุด 6 m/s)
  S  Sport    — เหมือน P แต่เร็วขึ้น (14 m/s) เอียงได้มากขึ้น
  A  Attitude — อนาล็อกสั่งมุมเอียง ไม่เบรกเอง โดรนไหลต่อและลอยตามลม (ต้องบังคับเอง)
ระบบอัตโนมัติ: ขึ้นบิน/ลงจอด, RTH (กลับจุดขึ้นบินแล้วลงจอด), แบตเหลือ 10% = RTH เอง, เพดานบิน 120 m
"""
import math
import sys
import time
import tkinter as tk
from tkinter import ttk

import appbase
import drone_levels as dl
import gamepad
import i18n
from i18n import tr
import training_log
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

G = 9.81
FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
GREEN, RED, ORANGE, BLUE, GREY = "#1a7f37", "#cf222e", "#d9480f", "#0969da", "#57606a"

MODES = {                      # ความเร็วสูงสุด m/s, มุมเอียงสูงสุด, ไต่ / ลด m/s
    "P": {"v": 6.0, "tilt": math.radians(25), "up": 4.0, "down": 3.0},
    "S": {"v": 14.0, "tilt": math.radians(35), "up": 5.0, "down": 4.0},
    "A": {"v": 6.0, "tilt": math.radians(25), "up": 4.0, "down": 3.0},
}
MODE_ORDER = ("P", "S", "A")
MODE_NAMES = {"P": "P · Position (ลอยนิ่งเอง)", "S": "S · Sport (เร็ว)", "A": "A · Attitude (ไม่เบรกเอง)"}
YAW_RATE = math.radians(100)    # องศา/วินาที เมื่อโยกสุด
MAX_ALT = 120.0                 # เพดานบินตามกฎทั่วไป (m)
RTH_ALT = 15.0                  # ความสูงกลับจุดขึ้นบิน
TAKEOFF_ALT = 1.2
WIND = (0.6, 0.25)              # ลม m/s (มีผลชัดในโหมด A)
DRAG = 0.3                      # แรงต้านอากาศ (1/s)
ARM_HOLD = 0.6                  # CSC ค้างกี่วินาที
VIEWS = ("ติดตามด้านหลัง", "กล้องโดรน (FPV)", "มุมสูง")


# ======================================================================== โดรน
class Drone:
    """ฟิสิกส์โดรนแบบง่าย: ตัวควบคุมการบินทำหน้าที่แบบ flight controller จริง
    (P/S = ควบคุมความเร็ว, A = ควบคุมมุมเอียง, ทุกโหมดล็อกความสูงด้วยคันเร่ง)"""

    def __init__(self, spec=None):
        self.mode = "P"
        self.gps = True                         # False = เหลือแต่โหมด A ไม่มี RTH
        self.start_battery = 100.0
        self.set_spec(spec)
        self.reset()

    def set_spec(self, spec=None):
        """สมรรถนะและขนาดจากหน้าออกแบบ (drone_design.flight_spec) · None = โดรนฝึกมาตรฐาน"""
        s = spec or {}
        self.modes = s.get("modes", MODES)
        self.drain = s.get("drain", 0.08)       # % ต่อวินาทีขณะลอยนิ่ง
        self.drag = s.get("drag", DRAG)
        self.flyable = s.get("flyable", True)
        self.rotors, self.arm_len = s.get("rotors", 4), s.get("arm", 0.24 * math.sqrt(2))
        self.prop_r = s.get("prop_r", 0.13)
        self.radius = max(0.3, s.get("arm", 0.3))   # ระยะกันชนรอบตัว

    def start_level(self, level):
        """เงื่อนไขเริ่มต้นของด่าน"""
        self.gps, self.start_battery = level.gps, level.battery
        self.mode = "P" if level.gps else "A"
        self.reset()

    def reset(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.z, self.yaw = x, y, 0.0, yaw
        self.vx = self.vy = self.vz = 0.0
        self.roll = self.pitch = 0.0            # มุมเอียงของลำตัว (rad) ใช้วาดและคำนวณแรง
        self.armed = False
        self.landed = True
        self.crashed = False
        self.auto = None                        # None / "takeoff" / "land" / "rth"
        self.battery = self.start_battery
        self.home = (x, y)
        self.hover_alt = TAKEOFF_ALT            # ความสูงเป้าหมายของการขึ้นบินอัตโนมัติ
        self.gimbal = math.radians(-15)
        self.prop = 0.0
        self.flight_time = 0.0
        self.msg = ""
        self._arm_t = 0.0
        self._land_t = 0.0
        self.low_warned = self._warned10 = False
        self.forced = False                     # ระบบอัตโนมัติที่ยกเลิกด้วยอนาล็อกไม่ได้ (แบตต่ำ)

    # ---------------------------------------------------------- คำสั่ง
    def arm(self):
        if self.crashed:
            self.msg = "โดรนตก — กด R เพื่อเริ่มใหม่"
            return False
        if self.battery <= 5:
            self.msg = "แบตเตอรี่ต่ำเกินกว่าจะติดเครื่อง"
            return False
        if not self.flyable:
            self.msg = "แบบนี้แรงขับไม่พอยกตัวขึ้น — กลับไปแก้แบบก่อน"
            return False
        self.armed, self.msg = True, "ติดเครื่องแล้ว (Armed) — ดันคันเร่งขึ้นเพื่อขึ้นบิน"
        return True

    def disarm(self):
        if not self.landed:
            self.msg = "ดับเครื่องกลางอากาศไม่ได้ — ลงจอดก่อน"
            return False
        self.armed, self.auto, self.msg = False, None, "ดับเครื่องแล้ว (Disarmed)"
        return True

    def toggle_arm(self):
        return self.disarm() if self.armed else self.arm()

    def takeoff_or_land(self):
        if self.landed:
            if not self.armed and not self.arm():
                return
            self.hover_alt = self.z + TAKEOFF_ALT
            self.auto, self.msg = "takeoff", "ขึ้นบินอัตโนมัติ"
        else:
            self.auto, self.msg = "land", "ลงจอดอัตโนมัติ"

    def rth(self):
        if self.crashed:
            self.msg = "โดรนตก — กด R เพื่อเริ่มใหม่"
            return
        if self.landed:
            self.msg = "อยู่บนพื้นแล้ว"
            return
        if not self.gps:
            self.msg = "ไม่มี GPS — ใช้ RTH ไม่ได้ ต้องบินกลับเอง"
            return
        self.auto, self.msg = "rth", "กลับจุดขึ้นบิน (RTH)"

    def cycle_mode(self):
        if not self.gps:
            self.msg = "ไม่มี GPS — ใช้ได้แต่โหมด A"
            return
        self.mode = MODE_ORDER[(MODE_ORDER.index(self.mode) + 1) % len(MODE_ORDER)]
        self.msg = "โหมดการบิน " + MODE_NAMES[self.mode]

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    @property
    def dist_home(self):
        return math.hypot(self.x - self.home[0], self.y - self.home[1])

    # ---------------------------------------------------------- ฟิสิกส์
    def step(self, dt, thr, yaw_in, pitch_in, roll_in, world):
        """thr, yaw_in, pitch_in, roll_in = -1 … 1 (ตามอนาล็อก Mode 2)"""
        if self.crashed:
            return
        self.prop += (60.0 if self.armed else 0.0) * dt * (1.2 + max(0.0, thr))
        if self.armed:
            self.battery = max(0.0, self.battery - dt * self.drain * (1 + 0.5 * self.speed / 6))
            if not self.landed:
                self.flight_time += dt
        if self.armed and not self.landed and self.battery <= 10 and not self.forced:
            # แบตต่ำ: กลับจุดขึ้นบินแบบบังคับ โยกอนาล็อกยกเลิกไม่ได้ (เหลือ 5% = ลงจอดทันที)
            if self.gps:
                self.auto, self.forced, self.msg = "rth", True, "แบตเตอรี่ 10% — กลับจุดขึ้นบินอัตโนมัติ"
            elif not self._warned10:
                self._warned10, self.msg = True, "แบตเตอรี่ 10% — ไม่มี GPS ต้องบินกลับเองทันที"
        if self.armed and not self.landed and self.battery <= 5 and self.auto != "land":
            self.auto, self.forced, self.msg = "land", True, "แบตเตอรี่ 5% — ลงจอดทันที"
        if self.armed and not self.low_warned and self.battery <= 20:
            self.low_warned, self.msg = True, "แบตเตอรี่เหลือ 20% — ควรกลับจุดขึ้นบิน"
        if self.battery <= 0 and not self.landed:
            self.auto = "land"
        if not self.forced and ((self.auto in ("takeoff", "rth") and
                                 any(abs(a) > 0.25 for a in (thr, yaw_in, pitch_in, roll_in))) or
                                (self.auto == "land" and thr > 0.5 and not self.landed)):
            self.auto, self.msg = None, "ยกเลิกระบบอัตโนมัติ (โยกอนาล็อก)"      # แบบ DJI: โยกอนาล็อก = ยกเลิก
        m = self.modes[self.mode]
        drag, wind, gust = self.drag, world.wind, world.gust_now(self.flight_time)

        # ---- ระบบอัตโนมัติแทนอนาล็อก
        hold_xy = None
        if self.auto == "takeoff":
            thr = max(-0.5, min(0.8, (self.hover_alt - self.z) * 1.2))      # ชะลอเมื่อใกล้ความสูงเป้าหมาย
            if abs(self.z - self.hover_alt) < 0.08 and abs(self.vz) < 0.15:
                self.auto, self.msg = None, "ลอยนิ่งที่ 1.2 m — พร้อมบิน"
            yaw_in = pitch_in = roll_in = 0.0
        elif self.auto == "land":
            thr, yaw_in, pitch_in, roll_in = -0.35, 0.0, 0.0, 0.0
        elif self.auto == "rth":
            yaw_in = pitch_in = roll_in = 0.0
            if self.dist_home > 1.0 and self.z < RTH_ALT - 0.5:
                thr = 1.0
            elif self.dist_home > 0.6:
                thr = (RTH_ALT - self.z) * 0.5 if self.z < RTH_ALT + 5 else 0.0
                hold_xy = self.home
            else:
                self.auto = "land"
                thr = -0.35
        if not self.armed:
            thr = yaw_in = pitch_in = roll_in = 0.0

        # ---- แนวตั้ง: คันเร่ง = ความเร็วไต่/ลด (ล็อกความสูงเมื่อปล่อย)
        if self.landed:
            if self.armed and thr > 0.2 and self.battery > 0:
                self.landed, self.msg = False, ""
            else:
                self.vx = self.vy = self.vz = 0.0
                self.roll = self.pitch = 0.0
                self._land_t += dt
                if self.auto == "land" and self._land_t > 0.6:
                    self.auto = None
                    self.disarm()
                return
        vz_des = thr * (m["up"] if thr > 0 else m["down"]) if self.armed else -8.0
        if self.z >= MAX_ALT and vz_des > 0:
            vz_des = 0.0
            self.msg = "ถึงเพดานบิน 120 m"
        self.vz += (vz_des - self.vz) * min(1.0, 4.0 * dt)
        if not self.armed:
            self.vz -= G * dt

        # ---- แนวราบ
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        a_max = G * math.tan(m["tilt"])
        if self.mode == "A" and hold_xy is None:
            # A: อนาล็อกสั่งมุมเอียง → แรงตามมุม, มีแรงต้านอากาศ + ลม ไม่เบรกเอง
            tp, tr_ = pitch_in * m["tilt"], roll_in * m["tilt"]
            self.pitch += (tp - self.pitch) * min(1.0, 8 * dt)
            self.roll += (tr_ - self.roll) * min(1.0, 8 * dt)
            af, ar = G * math.tan(self.pitch), G * math.tan(self.roll)
            ax = af * cy + ar * sy - drag * (self.vx - gust[0])
            ay = af * sy - ar * cy - drag * (self.vy - gust[1])
        else:
            # P/S: อนาล็อกสั่งความเร็ว · ปล่อย = เบรกแล้วลอยนิ่ง (เหมือนมี GPS)
            if hold_xy is not None:
                dx, dy = hold_xy[0] - self.x, hold_xy[1] - self.y
                d = math.hypot(dx, dy)
                v = min(m["v"], 0.8 * d)
                vxd, vyd = (dx / d * v, dy / d * v) if d > 1e-6 else (0.0, 0.0)
            else:
                f, r = pitch_in * m["v"], roll_in * m["v"]
                vxd, vyd = f * cy + r * sy, f * sy - r * cy
            # แรงที่ใบพัดต้องให้ = เร่งเข้าหาความเร็วที่สั่ง + ชดเชยแรงต้านอากาศ (จึงเห็นโดรนก้มขณะบินเร็ว)
            ax = 2.5 * (vxd - self.vx) + drag * (self.vx - wind[0])
            ay = 2.5 * (vyd - self.vy) + drag * (self.vy - wind[1])
            a = math.hypot(ax, ay)
            if a > a_max:
                ax, ay = ax / a * a_max, ay / a * a_max
            af, ar = ax * cy + ay * sy, ax * sy - ay * cy          # ทิศหน้า / ขวา ของตัวโดรน
            self.pitch += (math.atan2(af, G) - self.pitch) * min(1.0, 10 * dt)
            self.roll += (math.atan2(ar, G) - self.roll) * min(1.0, 10 * dt)
            ax -= drag * (self.vx - gust[0])                       # ลมกระโชกไม่ถูกชดเชยล่วงหน้า จึงเห็นโดรนส่าย
            ay -= drag * (self.vy - gust[1])
        self.vx += ax * dt
        self.vy += ay * dt
        self.yaw = (self.yaw + yaw_in * YAW_RATE * dt + math.pi) % (2 * math.pi) - math.pi

        nx, ny, nz = self.x + self.vx * dt, self.y + self.vy * dt, self.z + self.vz * dt
        # ---- ชนอาคาร
        for b in world.buildings:
            x0, x1, y0, y1, h = b
            r = self.radius
            if x0 - r <= nx <= x1 + r and y0 - r <= ny <= y1 + r and nz < h:
                v = math.sqrt(self.vx ** 2 + self.vy ** 2 + self.vz ** 2)
                if v > 3.0:
                    self._crash(f"ชนอาคารที่ {v:.1f} m/s")
                    return
                if not (x0 - r <= self.x <= x1 + r and y0 - r <= self.y <= y1 + r):
                    nx, ny = self.x, self.y                       # ชนเบา ๆ: หยุดด้านข้าง
                    self.vx = self.vy = 0.0
                else:
                    nz = h                                        # ลงบนหลังคา
        # ---- พื้น
        ground = world.ground(nx, ny)
        if nz <= ground:
            if self.vz < -3.0 or self.speed > 4.0:
                self.x, self.y, self.z = nx, ny, ground
                self._crash(f"กระแทกพื้นแรงเกินไป ({-self.vz:.1f} m/s)")
                return
            nz = ground
            self.vz = 0.0
            if thr <= 0.0 or not self.armed:
                self.landed, self._land_t = True, 0.0
                self.vx = self.vy = 0.0
                self.roll = self.pitch = 0.0
        self.x, self.y, self.z = nx, ny, nz

    def _crash(self, why):
        self.crashed, self.armed, self.auto = True, False, None
        self.vx = self.vy = self.vz = 0.0
        self.msg = "โดรนตก! " + why + " — กด R เพื่อเริ่มใหม่"

    # ---------------------------------------------------------- รูปทรง
    def to_world(self, p):
        x, y, z = p
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        y1, z1 = y * cr - z * sr, y * sr + z * cr                  # roll ขวา = ด้านขวา (−y) ลง
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        x2, z2 = x * cp + z1 * sp, -x * sp + z1 * cp                # pitch ไปหน้า = หัวก้ม
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + x2 * cy - y1 * sy, self.y + x2 * sy + y1 * cy, self.z + 0.08 + z2)

    def faces(self):
        F = []
        F += box(-0.12, 0.12, -0.08, 0.08, -0.03, 0.05, "#30363d")
        F += box(0.10, 0.14, -0.03, 0.03, -0.05, 0.0, "#f0b429")        # กล้องด้านหน้า
        for k in range(self.rotors):
            a = math.pi / self.rotors + 2 * math.pi * k / self.rotors
            ax, ay = math.cos(a), math.sin(a)
            ex, ey = self.arm_len * ax, self.arm_len * ay
            px_, py_ = -ay * 0.02, ax * 0.02                              # แขน (แผ่นแบนกว้าง 3 ซม.)
            F.append(([(px_, py_, 0.02), (ex + px_, ey + py_, 0.02), (ex - px_, ey - py_, 0.02),
                       (-px_, -py_, 0.02)], "#57606a"))
            col = RED if ax > 0.1 else GREEN if ax < -0.1 else GREY
                                         # หน้า = แดง หลัง = เขียว (มาตรฐานไฟเดินอากาศ)
            F += box(ex - 0.025, ex + 0.025, ey - 0.025, ey + 0.025, 0.02, 0.06, col)
            ph = self.prop * (1 if k % 2 == 0 else -1)
            pr = self.prop_r
            blade = [(ex + pr * math.cos(ph + s * 0.25) * d, ey + pr * math.sin(ph + s * 0.25) * d, 0.065)
                     for d, s in ((1, 1), (1, -1), (-1, 1), (-1, -1))]
            F.append(([blade[0], blade[1], blade[3], blade[2]], "#8c959f"))
        return [([self.to_world(p) for p in poly], c) for poly, c in F]


def box(x0, x1, y0, y1, z0, z1, color):
    return [([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)], color),
            ([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], color),
            ([(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], color),
            ([(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)], color),
            ([(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)], color),
            ([(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)], color)]


# ======================================================================== ฉาก
class World:
    """สนามฝึกบินของด่าน: จุดขึ้นบิน (H), อาคาร, ซุ้ม, วัตถุที่ต้องตรวจ, จุดลงจอด, ลม"""

    def __init__(self, level=dl.LEVELS[0]):
        self.level = level
        self.wind, self.gust, self.ordered = level.wind, level.gust, level.ordered
        self.buildings = list(level.buildings)
        self.gates = list(level.gates)              # (x, y, z กลาง, หันไปทาง yaw, ขนาดช่อง)
        self.passed = set()

    def gust_now(self, t):
        """ลมขณะนี้ = ลมเฉลี่ย + กระโชก (ผลรวมคลื่นหลายคาบ ค่าเดิมเมื่อเวลาเดิม)"""
        if not self.gust:
            return self.wind
        return (self.wind[0] + self.gust * (0.6 * math.sin(1.1 * t) + 0.4 * math.sin(2.7 * t + 1)),
                self.wind[1] + self.gust * (0.6 * math.sin(0.9 * t + 2) + 0.4 * math.sin(2.3 * t)))

    def ground(self, x, y):
        h = 0.0
        for x0, x1, y0, y1, hh in self.buildings:
            if x0 <= x <= x1 and y0 <= y <= y1:
                h = max(h, hh)
        return h

    def check_gates(self, p0, p1):
        """คืนหมายเลขซุ้มที่เพิ่งบินลอดผ่าน (เส้นจาก p0 ไป p1 ตัดระนาบซุ้มภายในช่อง)"""
        got = []
        for i, (gx, gy, gz, gyaw, sz) in enumerate(self.gates):
            nx, ny = math.cos(gyaw), math.sin(gyaw)
            d0 = (p0[0] - gx) * nx + (p0[1] - gy) * ny
            d1 = (p1[0] - gx) * nx + (p1[1] - gy) * ny
            if d0 * d1 > 0 or d0 == d1:
                continue
            t = d0 / (d0 - d1)
            px, py, pz = (p0[k] + (p1[k] - p0[k]) * t for k in range(3))
            side = -(px - gx) * ny + (py - gy) * nx
            if abs(side) <= sz / 2 and abs(pz - gz) <= sz / 2 and i not in self.passed and (
                    not self.ordered or i == len(self.passed)):
                self.passed.add(i)
                got.append(i)
        return got

    def faces(self):
        F = []
        for x, y, z, _bad in self.level.targets:
            F += box(x - 0.2, x + 0.2, y - 0.2, y + 0.2, z - 0.2, z + 0.15, "#8250df")
        cols = ("#8d99ae", "#adb5bd", "#9a8c98", "#6c757d")
        for k, (x0, x1, y0, y1, h) in enumerate(self.buildings):
            F += box(x0, x1, y0, y1, 0.0, h, cols[k % len(cols)])
        for i, (gx, gy, gz, gyaw, sz) in enumerate(self.gates):
            c = GREEN if i in self.passed else ORANGE
            nx, ny = math.cos(gyaw), math.sin(gyaw)
            sx, sy_ = -ny, nx
            w, hs = 0.12, sz / 2

            def P(u, v, n=0.0):
                return (gx + sx * u + nx * n, gy + sy_ * u + ny * n, gz + v)
            for (u0, u1, v0, v1) in ((-hs - w, hs + w, hs, hs + w), (-hs - w, hs + w, -hs - w, -hs),
                                     (-hs - w, -hs, -hs, hs), (hs, hs + w, -hs, hs)):
                F.append(([P(u0, v0), P(u1, v0), P(u1, v1), P(u0, v1)], c))
            F.append(([P(-0.04, -gz), P(0.04, -gz), P(0.04, -hs - w), P(-0.04, -hs - w)], "#57606a"))  # เสาค้ำ
        return F


# ======================================================================== หน้าต่าง
class DroneApp(appbase.AppWindow):
    DT = 1 / 120

    def __init__(self, state=None):
        super().__init__()
        self.restart = None
        self.title(f"แบบจำลองโดรน 3D — บังคับด้วยจอยเกม (Mode 2)   {WM}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w, h = min(1440, sw - 20), min(880, sh - 90)
        self.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+5")
        self.minsize(960, 600)
        st = state or {}
        self.design = st.get("design")                # สเปกจากหน้าออกแบบโดรน (None = โดรนฝึกมาตรฐาน)
        self.level_i, self.seed = st.get("level", 0), st.get("seed", 1)
        self.drone = Drone(self.design)
        self._load_level()
        self.pad_style = st.get("pad_style", gamepad.load_style())
        self.pad = gamepad.Gamepad(self.pad_style)
        self.pad_state = None
        self.stick_mode = st.get("stick_mode", 2)
        self.view = st.get("view", VIEWS[0])
        self.keys = set()
        self._rel = {}
        self._csc = 0.0
        self.sticks = (0.0, 0.0, 0.0, 0.0)            # thr, yaw, pitch, roll ที่ใช้เฟรมล่าสุด
        self.msg = ("", 0.0)
        self.trail = []
        self.cam = {"yaw": math.radians(200), "pitch": math.radians(22), "dist": 4.0}
        self._build()
        self.running = True
        self.protocol("WM_DELETE_WINDOW", self._close)
        self.after(30, self.loop)

    # ---------------------------------------------------------------- UI
    def _build(self):
        st = ttk.Style(self)
        try:
            st.theme_use("vista")
        except tk.TclError:
            pass
        st.configure(".", font=FONT)
        side = ttk.Frame(self, padding=8, width=360)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)
        top = ttk.Frame(side)
        top.pack(fill="x")
        ttk.Label(top, text="โดรน 3D", font=FONT_B).pack(side="left")
        ttk.Button(top, text=i18n.toggle_label(), command=self.toggle_lang, takefocus=0).pack(side="right")

        jf = ttk.LabelFrame(side, text="🎮 จอยเกม", padding=6)
        jf.pack(fill="x", pady=(6, 0))
        r = ttk.Frame(jf)
        r.pack(fill="x")
        ttk.Label(r, text="ชนิดจอย").pack(side="left")
        self.style_cb = ttk.Combobox(r, state="readonly", width=26, takefocus=0,
                                     values=[tr(gamepad.STYLE_NAMES[k]) for k in gamepad.STYLES])
        self.style_cb.current(gamepad.STYLES.index(self.pad_style))
        self.style_cb.pack(side="right", fill="x", expand=True, padx=(6, 0))
        self.style_cb.bind("<<ComboboxSelected>>", lambda e: (
            self.set_pad_style(gamepad.STYLES[self.style_cb.current()]), self.style_cb.selection_clear(),
            self.cv.focus_set()))
        r = ttk.Frame(jf)
        r.pack(fill="x", pady=(4, 0))
        ttk.Label(r, text="รูปแบบอนาล็อก").pack(side="left")
        self.mode_cb = ttk.Combobox(r, state="readonly", width=26, takefocus=0,
                                    values=[tr("Mode 2 (มาตรฐาน): ซ้าย = คันเร่ง/หมุนหัว"),
                                            tr("Mode 1: ขวา = คันเร่ง/เอียงข้าง")])
        self.mode_cb.current(0 if self.stick_mode == 2 else 1)
        self.mode_cb.pack(side="right", fill="x", expand=True, padx=(6, 0))
        self.mode_cb.bind("<<ComboboxSelected>>", lambda e: (
            self.set_stick_mode(2 if self.mode_cb.current() == 0 else 1), self.mode_cb.selection_clear(),
            self.cv.focus_set()))
        self.pad_lbl = ttk.Label(jf, text="", font=FONT_B, foreground=GREY)
        self.pad_lbl.pack(anchor="w", pady=(4, 0))

        self._build_level(side)
        bf = ttk.LabelFrame(side, text="คำสั่ง", padding=6)
        bf.pack(fill="x", pady=(6, 0))
        g = ttk.Frame(bf)
        g.pack(fill="x")
        for i, (t, cmd) in enumerate((("ติด/ดับเครื่อง", lambda: self.drone.toggle_arm()),
                                      ("ขึ้นบิน / ลงจอด", lambda: self.drone.takeoff_or_land()),
                                      ("กลับจุดขึ้นบิน (RTH)", lambda: self.drone.rth()),
                                      ("เปลี่ยนโหมด P/S/A", lambda: self.drone.cycle_mode()),
                                      ("เปลี่ยนมุมมอง", self.cycle_view),
                                      ("เริ่มใหม่ (R)", self.reset))):
            b = ttk.Button(g, text=t, command=lambda c=cmd: (c(), self.cv.focus_set()), takefocus=0)
            b.grid(row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
        g.columnconfigure(0, weight=1)
        g.columnconfigure(1, weight=1)

        hf = ttk.LabelFrame(side, text="วิธีบังคับ", padding=6)
        hf.pack(fill="both", expand=True, pady=(6, 0))
        self.help = ttk.Label(hf, text="", foreground=GREY, wraplength=330, justify="left")
        self.help.pack(fill="x")
        self._help_text()

        self.cv = tk.Canvas(self, bg="#cfe3f3", highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<ButtonPress-1>", lambda e: (setattr(self, "_drag", (e.x, e.y)), self.cv.focus_set()))
        self.cv.bind("<B1-Motion>", self._drag_cam)
        self.cv.bind("<MouseWheel>", lambda e: self._zoom(-e.delta / 120))
        self.bind("<KeyPress>", self._kp)
        self.bind("<KeyRelease>", self._kr)
        self.cv.focus_set()

    def _build_level(self, side):
        """เลือกด่าน เลขสุ่ม และโดรนที่ใช้"""
        lf = ttk.LabelFrame(side, text="ด่านฝึก", padding=6)
        lf.pack(fill="x", pady=(6, 0))
        r = ttk.Frame(lf)
        r.pack(fill="x")
        self.level_cb = ttk.Combobox(r, state="readonly", takefocus=0, values=[tr(n) for n in dl.LEVEL_NAMES], height=20)
        self.level_cb.current(self.level_i)
        self.level_cb.pack(side="left", fill="x", expand=True)
        self.level_cb.bind("<<ComboboxSelected>>", lambda e: (
            self.set_level(self.level_cb.current()), self.level_cb.selection_clear(), self.cv.focus_set()))
        ttk.Label(r, text="เลขสุ่ม").pack(side="left", padx=(6, 2))
        self.seed_var = tk.StringVar(value=str(self.seed))
        sp = ttk.Spinbox(r, from_=1, to=999, width=4, textvariable=self.seed_var, command=self._seed_changed)
        sp.pack(side="left")
        sp.bind("<Return>", lambda e: self._seed_changed())
        self.level_lbl = ttk.Label(lf, wraplength=330, justify="left", foreground=GREY)
        self.level_lbl.pack(fill="x", pady=(4, 0))
        self.craft_btn = ttk.Button(lf, text="กลับไปใช้โดรนฝึกมาตรฐาน", takefocus=0, command=lambda: self.set_design(None))
        self._level_text()

    def _level_text(self):
        lv = self.world.level
        craft = L("โดรน: แบบที่ออกแบบ", "Drone: your design") if self.design else \
            L("โดรน: มาตรฐาน", "Drone: standard trainer")
        self.level_lbl.config(text=f"{'★' * lv.stars}  {tr(lv.hint)}\n{craft}")
        if self.design:
            self.craft_btn.pack(fill="x", pady=(4, 0))
        else:
            self.craft_btn.pack_forget()

    def _seed_changed(self):
        if self.seed_var.get().isdigit():
            self.set_level(len(dl.LEVELS), int(self.seed_var.get()))
        self.cv.focus_set()

    def _load_level(self):
        lv = dl.get_level(self.level_i, self.seed)
        self.world, self.flight = World(lv), dl.Flight(lv)
        self.drone.start_level(lv)

    def set_level(self, index, seed=None):
        self.level_i, self.seed = index, seed or self.seed
        self.level_cb.current(index)
        self._load_level()
        self.trail = []
        self._level_text()

    def set_design(self, spec):
        """เปลี่ยนโดรนที่บิน (จากหน้าออกแบบ) แล้วเริ่มด่านใหม่"""
        self.design = spec
        self.drone.set_spec(spec)
        self.reset()
        self._level_text()

    def btn(self, name):
        style = self.pad_style
        if style == "auto":
            style = "xbox" if getattr(self.pad, "kind", None) == "xinput" else "ps4"
        return gamepad.label(name, style)

    def _help_text(self):
        b = {k: self.btn(k) for k in ("triangle", "circle", "square", "cross", "options", "L1", "R1")}
        left, right = ("คันเร่ง / หมุนหัว", "เดินหน้า-ถอย / บินข้าง") if self.stick_mode == 2 else \
            ("เดินหน้า-ถอย / หมุนหัว", "คันเร่ง / บินข้าง")
        lft_en, rgt_en = ("throttle / yaw", "pitch / roll") if self.stick_mode == 2 else ("pitch / yaw", "throttle / roll")
        if i18n.get_lang() == "en":
            t = (f"Mode {self.stick_mode} · left stick = {lft_en} · right stick = {rgt_en}\n"
                 f"Arm: both sticks down and inward (hold) or {b['options']}\n"
                 f"{b['triangle']} = auto take-off / land · {b['circle']} = return to home · "
                 f"{b['square']} = flight mode P/S/A · {b['cross']} = view · D-pad up/down = camera tilt\n\n"
                 "P = holds position when sticks are released · S = sport (fast) · "
                 "A = attitude: no auto-brake, drifts with wind\n"
                 "Battery 20% = warning · 10% = returns home by itself · ceiling 120 m\n\n"
                 "Keyboard: W/S throttle · A/D yaw · ↑/↓ pitch · ←/→ roll · Enter arm · T take-off/land · "
                 "H home · M mode · V view · PgUp/PgDn camera · R reset")
        else:
            t = (f"Mode {self.stick_mode} · อนาล็อกซ้าย = {left} · อนาล็อกขวา = {right}\n"
                 f"ติดเครื่อง: โยกอนาล็อกทั้งสองลงล่างและเข้าหากันค้างไว้ หรือกด {b['options']}\n"
                 f"{b['triangle']} = ขึ้นบิน/ลงจอดอัตโนมัติ · {b['circle']} = กลับจุดขึ้นบิน · "
                 f"{b['square']} = โหมดการบิน P/S/A · {b['cross']} = มุมมอง · ลูกศรขึ้น/ลง = ก้มเงยกล้อง\n\n"
                 "P = ปล่อยอนาล็อกแล้วลอยนิ่ง · S = เร็ว · A = ไม่เบรกเอง โดรนไหลตามลม\n"
                 "แบต 20% = เตือน · 10% = กลับจุดขึ้นบินเอง · เพดานบิน 120 m\n\n"
                 "คีย์บอร์ด: W/S คันเร่ง · A/D หมุนหัว · ↑/↓ เดินหน้า/ถอย · ←/→ บินข้าง · Enter ติดเครื่อง · "
                 "T ขึ้น/ลง · H กลับบ้าน · M โหมด · V มุมมอง · PgUp/PgDn กล้อง · R เริ่มใหม่")
        self.help.config(text=t)

    def set_pad_style(self, style):
        self.pad_style = style if style in gamepad.STYLES else "auto"
        if self.pad:
            self.pad.set_style(self.pad_style)
        gamepad.save_style(self.pad_style)
        if self.style_cb.current() != gamepad.STYLES.index(self.pad_style):
            self.style_cb.current(gamepad.STYLES.index(self.pad_style))
        self._help_text()

    def set_stick_mode(self, mode):
        self.stick_mode = 1 if mode == 1 else 2
        self.mode_cb.current(0 if self.stick_mode == 2 else 1)
        self._help_text()

    def export_state(self):
        return {"pad_style": self.pad_style, "stick_mode": self.stick_mode, "view": self.view,
                "level": self.level_i, "seed": self.seed, "design": self.design}

    def _close(self):
        self.running = False
        self.destroy()

    def reset(self):
        self._load_level()
        self.trail = []

    def cycle_view(self):
        self.view = VIEWS[(VIEWS.index(self.view) + 1) % len(VIEWS)]

    def _drag_cam(self, e):
        x0, y0 = self._drag
        self._drag = (e.x, e.y)
        self.cam["yaw"] -= (e.x - x0) * 0.008
        self.cam["pitch"] = max(math.radians(-5), min(math.radians(85), self.cam["pitch"] + (e.y - y0) * 0.006))

    def _zoom(self, d):
        self.cam["dist"] = max(2.0, min(60.0, self.cam["dist"] * (1.12 ** d)))

    # ---------------------------------------------------------------- input
    KEYMAP = {87: "w", 65: "a", 83: "s", 68: "d", 84: "t", 72: "h", 77: "m", 86: "v", 82: "r",
              38: "up", 40: "down", 37: "left", 39: "right", 13: "return", 33: "prior", 34: "next"}

    def _key(self, e):
        if self.tk.call("tk", "windowingsystem") == "win32" and e.keycode in self.KEYMAP:
            return self.KEYMAP[e.keycode]
        return e.keysym.lower()

    def _kp(self, e):
        if isinstance(e.widget, (ttk.Combobox, ttk.Spinbox)):
            return
        k = self._key(e)
        job = self._rel.pop(k, None)
        if job:
            self.after_cancel(job)
        if k in self.keys:
            return
        self.keys.add(k)
        d = self.drone
        {"return": d.toggle_arm, "t": d.takeoff_or_land, "h": d.rth, "m": d.cycle_mode,
         "v": self.cycle_view, "r": self.reset}.get(k, lambda: None)()

    def _kr(self, e):
        k = self._key(e)
        self._rel[k] = self.after(40, lambda: self.keys.discard(k))

    def read_sticks(self, dt):
        """อ่านจอย/คีย์บอร์ด → (throttle, yaw, pitch, roll) และจัดการปุ่มกดครั้งเดียว"""
        ks, d = self.keys, self.drone
        kb = ((1 if "w" in ks else 0) - (1 if "s" in ks else 0), (1 if "a" in ks else 0) - (1 if "d" in ks else 0),
              (1 if "up" in ks else 0) - (1 if "down" in ks else 0),
              (1 if "right" in ks else 0) - (1 if "left" in ks else 0))
        if "prior" in ks or "next" in ks:
            d.gimbal = max(math.radians(-90), min(0.0, d.gimbal + (1 if "prior" in ks else -1) * math.radians(50) * dt))
        st = self.pad.read() if self.pad else None
        self.pad_state = st
        if not st:
            self._csc = 0.0
            return kb
        new = self.pad.edges.pressed(st)
        if "options" in new:
            d.toggle_arm()
        if "triangle" in new:
            d.takeoff_or_land()
        if "circle" in new:
            d.rth()
        if "square" in new:
            d.cycle_mode()
        if "cross" in new:
            self.cycle_view()
        if st["up"] or st["down"]:
            d.gimbal = max(math.radians(-90), min(0.0, d.gimbal + (1 if st["up"] else -1) * math.radians(50) * dt))
        if self.stick_mode == 2:
            thr, yaw, pitch, roll = st.ly, -st.lx, st.ry, st.rx
        else:                                       # Mode 1: ซ้าย = pitch/yaw, ขวา = throttle/roll
            thr, yaw, pitch, roll = st.ry, -st.lx, st.ly, st.rx
        # CSC (Combination Stick Command) แบบ DJI: อนาล็อกทั้งสองลงล่างและเข้าหากัน = ติดเครื่อง
        csc = st.ly < -0.8 and st.ry < -0.8 and st.lx > 0.6 and st.rx < -0.6
        self._csc = self._csc + dt if csc else 0.0
        if csc and self._csc >= ARM_HOLD and d.landed and not d.armed:
            d.arm()
            self._csc = -99.0                       # ต้องปล่อยก่อนจึงทำซ้ำได้
        if csc:
            return (0.0, 0.0, 0.0, 0.0)
        return tuple(a if a else b for a, b in zip((thr, yaw, pitch, roll), kb))

    # ---------------------------------------------------------------- loop
    def loop(self):
        if not self.running:
            return
        if not self.visible:                       # ซ่อนอยู่ในโปรแกรมรวม
            self.after(appbase.HIDDEN_MS, self.loop)
            return
        try:
            self.frame()
        except Exception:                          # noqa: BLE001
            import traceback
            if sys.stderr:
                sys.stderr.write(traceback.format_exc())
        self.after(33, self.loop)

    def frame(self):
        d = self.drone
        dt = 4 * self.DT
        sticks = self.read_sticks(dt)
        self.sticks = sticks
        p0 = (d.x, d.y, d.z)
        for _ in range(4):
            d.step(self.DT, *sticks, self.world)
        for i in self.world.check_gates(p0, (d.x, d.y, d.z)):
            self._say(L(f"ผ่านซุ้ม {i + 1}! ({len(self.world.passed)}/{len(self.world.gates)})",
                        f"Gate {i + 1} passed! ({len(self.world.passed)}/{len(self.world.gates)})"), good=True)
        for th, en, good in self.flight.step(dt, d, self.world):
            self._say(L(th, en), good=good, bad=not good)
            if self.flight.done:
                training_log.record("drone", self.world.level.name, not self.flight.failed, self.flight.points(),
                                    self.flight.time)
        if d.msg:
            self._say(tr(d.msg), good=d.msg.startswith("ผ่าน"), bad=d.crashed)
            d.msg = ""
        if not d.landed and (not self.trail or math.dist(self.trail[-1], (d.x, d.y, d.z)) > 0.3):
            self.trail = (self.trail + [(d.x, d.y, d.z)])[-300:]
        txt = (L(f"เชื่อมต่อแล้ว: {self.pad_state.name}", f"Connected: {self.pad_state.name}") if self.pad_state
               else L("ไม่พบจอย — ใช้คีย์บอร์ดได้", "No gamepad — keyboard works"))
        if self.pad_lbl.cget("text") != txt:
            self.pad_lbl.config(text=txt, foreground=GREEN if self.pad_state else GREY)
        self.draw()

    def _say(self, text, good=False, bad=False):
        self.msg = (text, time.monotonic() + 3.0, GREEN if good else (RED if bad else "#24292f"))

    # ---------------------------------------------------------------- render
    def camera(self):
        d = self.drone
        if self.view == VIEWS[1]:                  # กล้องบน gimbal ของโดรน (ไม่เอียงตามลำตัว)
            eye = (d.x + 0.14 * math.cos(d.yaw), d.y + 0.14 * math.sin(d.yaw), d.z + 0.03)
            fwd = (math.cos(d.gimbal) * math.cos(d.yaw), math.cos(d.gimbal) * math.sin(d.yaw), math.sin(d.gimbal))
        elif self.view == VIEWS[2]:
            h = max(10.0, self.cam["dist"] * 2.5)
            eye = (d.x, d.y - 0.01, d.z + h)
            fwd = (0.0, 0.0, -1.0)
            up = (math.cos(d.yaw), math.sin(d.yaw), 0.0)
            return eye, fwd, cross(fwd, up), up
        else:                                       # ติดตามด้านหลังโดรน
            c = self.cam
            yaw = d.yaw + c["yaw"] - math.radians(200) + math.pi
            dist = c["dist"]
            eye = (d.x + dist * math.cos(c["pitch"]) * math.cos(yaw), d.y + dist * math.cos(c["pitch"]) * math.sin(yaw),
                   max(0.3, d.z + 0.3 + dist * math.sin(c["pitch"])))
            fwd = norm(sub((d.x, d.y, d.z + 0.3), eye))
        right = norm(cross(fwd, (0, 0, 1)))
        up = cross(right, fwd)
        return eye, fwd, right, up

    def draw(self):
        cv = self.cv
        cv.delete("all")
        W, H = cv.winfo_width(), cv.winfo_height()
        if W < 50:
            return
        d = self.drone
        eye, fwd, right, up = self.camera()
        fpv = self.view == VIEWS[1]
        f = (H / 2) / math.tan(math.radians(70 if fpv else 55) / 2)
        NEAR = 0.05

        def proj(p):
            q = sub(p, eye)
            zc = dot(q, fwd)
            if zc < NEAR:
                return None
            return (W / 2 + f * dot(q, right) / zc, H / 2 - f * dot(q, up) / zc, zc)

        def proj_poly(poly):
            cam = [(dot(sub(p, eye), right), dot(sub(p, eye), up), dot(sub(p, eye), fwd)) for p in poly]
            if any(c[2] < NEAR for c in cam):
                out = []
                for i, a in enumerate(cam):
                    b = cam[(i + 1) % len(cam)]
                    if a[2] >= NEAR:
                        out.append(a)
                    if (a[2] >= NEAR) != (b[2] >= NEAR):
                        t = (NEAR - a[2]) / (b[2] - a[2])
                        out.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(3)))
                cam = out
                if len(cam) < 3:
                    return None
            return [(W / 2 + f * x / z, H / 2 - f * y / z, z) for x, y, z in cam]

        # ท้องฟ้า + พื้น
        g = proj_poly([(d.x - 400, d.y - 400, 0), (d.x + 400, d.y - 400, 0),
                       (d.x + 400, d.y + 400, 0), (d.x - 400, d.y + 400, 0)])
        if g:
            cv.create_polygon(*[c for p in g for c in p[:2]], fill="#dfe9d8", outline="")
        step = 2 if d.z < 30 else 10
        gx, gy, R = round(d.x / step) * step, round(d.y / step) * step, 40 if d.z < 30 else 150
        for k in range(-R, R + 1, step):
            for a, b in (((gx + k, gy - R, 0), (gx + k, gy + R, 0)), ((gx - R, gy + k, 0), (gx + R, gy + k, 0))):
                pts = []
                for s in range(17):
                    t = s / 16
                    p = proj(tuple(a[i] + (b[i] - a[i]) * t for i in range(3)))
                    if p:
                        pts += p[:2]
                    elif len(pts) >= 4:
                        cv.create_line(*pts, fill="#c5d3bd")
                        pts = []
                    else:
                        pts = []
                if len(pts) >= 4:
                    cv.create_line(*pts, fill="#c5d3bd")
        # จุดขึ้นบิน H
        hx, hy = d.home
        pad = proj_poly([(hx + 1.2 * math.cos(a), hy + 1.2 * math.sin(a), 0.01) for a in
                         (2 * math.pi * k / 16 for k in range(16))])
        if pad:
            cv.create_polygon(*[c for p in pad for c in p[:2]], fill="#ffd8a8", outline=ORANGE, width=2)
        c0 = proj((hx, hy, 0.02))
        if c0:
            cv.create_text(c0[0], c0[1], text="H", font=("Segoe UI", max(8, min(40, int(f * 0.9 / c0[2]))), "bold"),
                           fill=ORANGE)
        self._draw_tasks(cv, proj, proj_poly)
        # เงาโดรน (ช่วยกะความสูง)
        gz = self.world.ground(d.x, d.y)
        sh = proj_poly([(d.x + 0.3 * math.cos(a), d.y + 0.3 * math.sin(a), gz + 0.02) for a in
                        (2 * math.pi * k / 12 for k in range(12))])
        if sh and not fpv:
            cv.create_polygon(*[c for p in sh for c in p[:2]], fill="#a9b5a0", outline="")
        tp = [proj(p) for p in self.trail]
        pts = [c for p in tp if p for c in p[:2]]
        if len(pts) >= 4:
            cv.create_line(*pts, fill=BLUE, width=1, dash=(3, 3))

        light = norm((0.3, 0.5, 1.0))
        polys = []
        items = self.world.faces() + ([] if fpv else d.faces())
        for poly, col in items:
            pp = proj_poly(poly)
            if not pp:
                continue
            n = norm(cross(sub(poly[1], poly[0]), sub(poly[2], poly[0])))
            k = 0.6 + 0.45 * abs(dot(n, light))
            polys.append((sum(p[2] for p in pp) / len(pp), [c for p in pp for c in p[:2]], shade(col, k)))
        polys.sort(key=lambda t: -t[0])
        for _, pts, col in polys:
            cv.create_polygon(*pts, fill=col, outline=shade(col, 0.75))
        for i, (gx_, gy_, gz_, _y, sz) in enumerate(self.world.gates):
            p = proj((gx_, gy_, gz_ + sz / 2 + 0.45))
            if p:
                cv.create_text(p[0], p[1], text=f"{i + 1}", font=FONT_B,
                               fill=GREEN if i in self.world.passed else ORANGE)
        self._draw_labels(cv, proj)
        if fpv:
            self._fpv_overlay(cv, W, H)
        self._hud(cv, W, H)
        watermark.stamp(cv, W, H, dark=fpv)

    def _draw_tasks(self, cv, proj, proj_poly):
        """สิ่งที่วาดบนพื้น/ในอากาศก่อนอาคาร: เขตห้ามบิน จุดลงจอด จุดสำรวจ วงลอยนิ่ง"""
        def ring(x, y, z, r, color, width=2, fill="", n=28):
            pts = proj_poly([(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z)
                             for k in range(n)])
            if pts:
                cv.create_polygon(*[c for p in pts for c in p[:2]], fill=fill, outline=color, width=width)
        for x, y, r in self.world.level.nofly:
            for z in (0.02, 5, 10, 15):
                ring(x, y, z, r, RED, fill="#f6c9c9" if z < 1 else "")
        for t in self.flight.tasks:
            col = GREEN if t["done"] else BLUE
            if t["kind"] == "survey":
                x, y, lo, hi = t["data"]
                for z in (lo, hi):
                    ring(x, y, z, dl.SURVEY_R, col)
                a, b = proj((x, y, 0)), proj((x, y, hi))
                if a and b:
                    cv.create_line(a[0], a[1], b[0], b[1], fill=col, dash=(4, 4))
            elif t["kind"] == "hover":
                x, y, z, r, _s = t["data"]
                ring(x, y, z, r, col, 3)
                ring(x, y, 0.02, r, col, 1)

    def _draw_labels(self, cv, proj):
        """เลขกำกับงาน (วาดทับทุกอย่าง จึงเห็นเป้าหมายแม้อยู่หลังอาคาร)"""
        for t in self.flight.tasks:
            x, y = t["data"][:2]
            z = {"survey": lambda: t["data"][3], "hover": lambda: t["data"][2],
                 "targets": lambda: t["data"][2] + 0.6, "pads": lambda: self.world.ground(x, y) + 0.4}[t["kind"]]()
            p = proj((x, y, z))
            if not p:
                continue
            icon = {"survey": "S", "hover": "○", "targets": "?", "pads": "▼"}[t["kind"]]
            col = GREEN if t["done"] else BLUE
            if t["kind"] == "targets" and t["done"]:
                icon, col = ("!", RED) if t["data"][3] else ("✔", GREEN)
            cv.create_text(p[0], p[1] - 8, text=f"{icon}{t['i'] + 1}", font=FONT_B, fill=col)
            need = {"hover": lambda: t["data"][4], "targets": lambda: dl.CAM_HOLD}.get(t["kind"])
            if need and t["t"] and not t["done"]:
                cv.create_arc(p[0] - 18, p[1] - 26, p[0] + 18, p[1] + 10, start=90, style="arc", width=4, outline=GREEN,
                              extent=-359.9 * min(1.0, t["t"] / need()))

    def _fpv_overlay(self, cv, W, H):
        d = self.drone
        cx, cy = W / 2, H / 2
        # เส้นขอบฟ้าเทียม: เอียงตาม roll เลื่อนตาม pitch (ภาพกล้อง gimbal นิ่ง แต่ HUD แสดงท่าทางลำตัว)
        a = -d.roll
        off = math.degrees(d.pitch) * 6
        dx, dy = math.cos(a) * 160, math.sin(a) * 160
        cv.create_line(cx - dx, cy + off - dy, cx + dx, cy + off + dy, fill="#ffffff", width=2)
        cv.create_line(cx - 30, cy, cx - 10, cy, fill="#ffd33d", width=3)
        cv.create_line(cx + 10, cy, cx + 30, cy, fill="#ffd33d", width=3)
        cv.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, outline="#ffd33d", width=2)
        cv.create_text(W - 20, 60, anchor="ne", fill="#ffffff", font=FONT_B,
                       text=L(f"กล้อง {math.degrees(d.gimbal):.0f}°", f"Camera {math.degrees(d.gimbal):.0f}°"))

    def _hud(self, cv, W, H):
        d = self.drone
        en = i18n.get_lang() == "en"
        state = (("CRASHED" if en else "ตก") if d.crashed else
                 ("ARMED" if en else "ติดเครื่อง") if d.armed else ("DISARMED" if en else "ดับเครื่อง"))
        auto = {"takeoff": ("กำลังขึ้นบิน", "taking off"), "land": ("กำลังลงจอด", "landing"),
                "rth": ("กลับจุดขึ้นบิน", "returning home")}.get(d.auto)
        mode_txt = tr(MODE_NAMES[d.mode])
        lines = [
            ("M", f"{mode_txt}   ·   {state}" + (f"   ·   {auto[1] if en else auto[0]}" if auto else "")),
            ("H", L(f"ความสูง {d.z:5.1f} m    ความเร็ว {d.speed * 3.6:5.1f} km/h    ไต่ {d.vz:+.1f} m/s",
                    f"Altitude {d.z:5.1f} m    speed {d.speed * 3.6:5.1f} km/h    climb {d.vz:+.1f} m/s")),
            ("D", L(f"ห่างจุดขึ้นบิน {d.dist_home:5.1f} m    เวลาบิน {int(d.flight_time) // 60}:{int(d.flight_time) % 60:02d}"
                    f"    ซุ้ม {len(self.world.passed)}/{len(self.world.gates)}",
                    f"Distance home {d.dist_home:5.1f} m    flight time {int(d.flight_time) // 60}:"
                    f"{int(d.flight_time) % 60:02d}    gates {len(self.world.passed)}/{len(self.world.gates)}")),
        ]
        fl = self.flight
        if not fl.free:
            n, total = fl.count()
            left = f" / {fl.level.limit:.0f}" if fl.level.limit else ""
            end = L("   ผ่านด่าน ✔ (R = เล่นใหม่)", "   Complete ✔ (R = restart)") if fl.done and not fl.failed else \
                L("   ไม่ผ่าน ✘ (R = เล่นใหม่)", "   Failed ✘ (R = restart)") if fl.failed else ""
            lines.insert(0, ("L", L(f"{tr(fl.level.name)}    งาน {n}/{total}    เวลา {fl.time:.0f}{left} s    "
                                    f"คะแนน {fl.points()}{end}",
                                    f"{tr(fl.level.name)}    tasks {n}/{total}    time {fl.time:.0f}{left} s    "
                                    f"score {fl.points()}{end}")))
            wx, wy = self.world.wind
            if math.hypot(wx, wy) > 2:
                lines.append(("W", L(f"ลม {math.hypot(wx, wy):.0f} m/s กระโชก ±{fl.level.gust:g}",
                                     f"Wind {math.hypot(wx, wy):.0f} m/s, gusts ±{fl.level.gust:g}")))
        y = 12
        for tag, t in lines:
            tid = cv.create_text(16, y, anchor="nw", text=f"{tag}  {t}", font=("Consolas", 11, "bold"),
                                 fill=RED if d.crashed else "#24292f")
            x0, y0, x1, y1 = cv.bbox(tid)
            rid = cv.create_rectangle(x0 - 6, y0 - 2, x1 + 6, y1 + 2, fill="#ffffff", outline="#d0d7de")
            cv.tag_raise(tid, rid)
            y = y1 + 6
        # แบตเตอรี่
        bw, bx, by = 140, 16, y + 2
        col = GREEN if d.battery > 20 else (ORANGE if d.battery > 10 else RED)
        cv.create_rectangle(bx, by, bx + bw, by + 16, fill="#ffffff", outline="#57606a")
        cv.create_rectangle(bx + 2, by + 2, bx + 2 + (bw - 4) * d.battery / 100, by + 14, fill=col, outline="")
        cv.create_text(bx + bw + 8, by + 8, anchor="w", font=FONT_B, fill=col,
                       text=L(f"แบต {d.battery:.0f}%", f"Battery {d.battery:.0f}%"))
        # ตัวแสดงอนาล็อก (มุมขวาล่าง) แบบโปรแกรมจำลองโดรนทั่วไป
        thr, yaw, pitch, roll = self.sticks
        if self.stick_mode == 2:
            sticks = ((-yaw, thr), (roll, pitch))
        else:
            sticks = ((-yaw, pitch), (roll, thr))
        s = 64
        for i, (sx, sy) in enumerate(sticks):
            x0 = W - 20 - (2 - i) * (s + 16)
            y0 = H - s - 40
            cv.create_rectangle(x0, y0, x0 + s, y0 + s, fill="#ffffff", outline="#8c959f")
            cv.create_line(x0 + s / 2, y0, x0 + s / 2, y0 + s, fill="#d0d7de")
            cv.create_line(x0, y0 + s / 2, x0 + s, y0 + s / 2, fill="#d0d7de")
            px, py = x0 + s / 2 + sx * s / 2 * 0.9, y0 + s / 2 - sy * s / 2 * 0.9
            cv.create_oval(px - 6, py - 6, px + 6, py + 6, fill=BLUE, outline="")
        cv.create_text(W - 20 - (s + 16) - 8, H - s - 48, anchor="s", font=FONT, fill=GREY,
                       text=L(f"อนาล็อก (Mode {self.stick_mode})", f"Sticks (Mode {self.stick_mode})"))
        if self.msg[0] and time.monotonic() < self.msg[1]:
            mid = cv.create_text(W / 2, by + 44, text=self.msg[0], font=("Leelawadee UI", 13, "bold"), fill="#ffffff")
            x0, y0, x1, y1 = cv.bbox(mid)
            bg = cv.create_rectangle(x0 - 12, y0 - 6, x1 + 12, y1 + 6, fill=self.msg[2], outline="")
            cv.tag_raise(mid, bg)


# ======================================================================== เวกเตอร์
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    n = math.sqrt(dot(a, a)) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


def shade(hex_color, k):
    h = hex_color.lstrip("#")
    r, g, b = (int(h[i:i + 2], 16) for i in (0, 2, 4))
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(c * k))) for c in (r, g, b))


def L(th, en):
    return en if i18n.get_lang() == "en" else th


# ======================================================================== คำแปล
EN = {
    "แบบจำลองโดรน 3D — บังคับด้วยจอยเกม (Mode 2)": "Drone 3D simulator — gamepad control (Mode 2)",
    "ด่านฝึก": "Training level", "เลขสุ่ม": "Seed", "กลับไปใช้โดรนฝึกมาตรฐาน": "Back to the standard trainer",
    "แบบนี้แรงขับไม่พอยกตัวขึ้น — กลับไปแก้แบบก่อน": "This design cannot lift itself — go back and fix it",
    "ไม่มี GPS — ใช้ RTH ไม่ได้ ต้องบินกลับเอง": "No GPS — RTH unavailable, fly back yourself",
    "ไม่มี GPS — ใช้ได้แต่โหมด A": "No GPS — mode A only",
    "แบตเตอรี่ 10% — ไม่มี GPS ต้องบินกลับเองทันที": "Battery 10% — no GPS, fly back now",
    "โดรน 3D": "Drone 3D", "🎮 จอยเกม": "🎮 Gamepad", "ชนิดจอย": "Gamepad type", "อัตโนมัติ": "Automatic",
    "รูปแบบอนาล็อก": "Stick mode",
    "Mode 2 (มาตรฐาน): ซ้าย = คันเร่ง/หมุนหัว": "Mode 2 (standard): left = throttle/yaw",
    "Mode 1: ขวา = คันเร่ง/เอียงข้าง": "Mode 1: right = throttle/roll",
    "คำสั่ง": "Commands", "ติด/ดับเครื่อง": "Arm / disarm", "ขึ้นบิน / ลงจอด": "Take off / land",
    "กลับจุดขึ้นบิน (RTH)": "Return to home (RTH)", "เปลี่ยนโหมด P/S/A": "Flight mode P/S/A",
    "เปลี่ยนมุมมอง": "Change view", "เริ่มใหม่ (R)": "Restart (R)", "วิธีบังคับ": "How to fly",
    "P · Position (ลอยนิ่งเอง)": "P · Position (holds position)", "S · Sport (เร็ว)": "S · Sport (fast)",
    "A · Attitude (ไม่เบรกเอง)": "A · Attitude (no auto-brake)",
    "โดรนตก — กด R เพื่อเริ่มใหม่": "Drone crashed — press R to restart",
    "แบตเตอรี่ต่ำเกินกว่าจะติดเครื่อง": "Battery too low to arm",
    "ติดเครื่องแล้ว (Armed) — ดันคันเร่งขึ้นเพื่อขึ้นบิน": "Armed — push the throttle up to take off",
    "ดับเครื่องกลางอากาศไม่ได้ — ลงจอดก่อน": "Cannot disarm in the air — land first",
    "ดับเครื่องแล้ว (Disarmed)": "Disarmed", "ขึ้นบินอัตโนมัติ": "Auto take-off", "ลงจอดอัตโนมัติ": "Auto landing",
    "อยู่บนพื้นแล้ว": "Already on the ground", "กลับจุดขึ้นบิน (RTH)": "Return to home (RTH)",
    "โหมดการบิน ": "Flight mode ",
    "แบตเตอรี่ 10% — กลับจุดขึ้นบินอัตโนมัติ": "Battery 10% — returning home automatically",
    "แบตเตอรี่เหลือ 20% — ควรกลับจุดขึ้นบิน": "Battery 20% — consider returning home",
    "แบตเตอรี่ 5% — ลงจอดทันที": "Battery 5% — landing now",
    "ยกเลิกระบบอัตโนมัติ (โยกอนาล็อก)": "Automatic flight cancelled (stick input)",
    "ลอยนิ่งที่ 1.2 m — พร้อมบิน": "Hovering at 1.2 m — ready to fly",
    "ถึงเพดานบิน 120 m": "Reached the 120 m ceiling",
    "โดรนตก! ": "Crashed! ", "ชนอาคารที่": "hit a building at", "กระแทกพื้นแรงเกินไป": "hit the ground too hard",
    " — กด R เพื่อเริ่มใหม่": " — press R to restart",
    "ติดตามด้านหลัง": "Chase", "กล้องโดรน (FPV)": "Drone camera (FPV)", "มุมสูง": "Top-down",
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
    state = None
    while True:
        app = DroneApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
