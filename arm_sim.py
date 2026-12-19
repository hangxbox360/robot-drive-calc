"""
arm_sim.py — แบบจำลองแขนกลหุ่นยนต์เก็บกู้วัตถุระเบิด (EOD manipulator) 3 มิติ

แขน 4 ข้อต่อ + มือคีบ:  J1 ฐานหมุน (yaw) · J2 ไหล่ · J3 ศอก · J4 ข้อมือ (pitch) · มือคีบ เปิด/ปิด
เมนู (แต่ละเมนู = ฟังก์ชันเดียว อยู่ใต้ @menu):
  Forward Kinematics · Inverse Kinematics · น้ำหนักยกได้ตามระยะเอื้อม (แรงบิดข้อต่อ) · คีบวัตถุใส่ถัง (ฉากสด)
ฉากสดเลือกมุมกล้องได้ (ภายนอก / กล้องมือคีบ / กล้องเสา / 2 กล้อง) มีจอบอกตำแหน่งมือเทียบตัวหุ่น และโหมดเสริม Auto หยิบเอง

สูตรหลัก (ในระนาบของแขน: r = ระยะแนวนอนจากแกนฐาน, z = ความสูง)
  FK:  r = L1 cos θ2 + L2 cos(θ2+θ3) + L3 cos φ      z = h0 + L1 sin θ2 + L2 sin(θ2+θ3) + L3 sin φ
       φ = θ2 + θ3 + θ4 (มุมมือจับเทียบแนวนอน)      x = r cos θ1, y = r sin θ1
  IK:  จุดข้อมือ w = ปลาย − L3 (cos φ, sin φ) → cos θ3 = (w² − L1² − L2²) / (2 L1 L2)
  แรงบิดจากน้ำหนัก: τ = g Σ m·d (d = ระยะแนวนอนจากข้อต่อถึงจุดศูนย์ถ่วง) → น้ำหนักยกได้ = (τmax/g − Σ m·d) / d_ปลาย
รัน:  python arm_sim.py
"""
import math
import sys

import arm_levels as al
import i18n
import training_log
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, YELLOW, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

G = 9.81
H0 = 0.45                                   # ความสูงข้อไหล่จากพื้น (m)
LINKS = (0.60, 0.50, 0.18)                  # L1 ต้นแขน, L2 ปลายแขน, L3 ข้อมือ → ปลายมือคีบ (m)
MASS = (3.0, 2.0, 1.2)                      # มวลต้นแขน, ปลายแขน, ข้อมือ + มือคีบ (kg)
TORQUE = (60.0, 70.0, 35.0, 10.0)           # แรงบิดสูงสุด J1 (หมุนฐาน), J2 ไหล่, J3 ศอก, J4 ข้อมือ (N·m)
LIMITS = [(-170, 170), (-30, 160), (-165, 0), (-120, 120)]   # มุมจำกัด (องศา)
JOINT_NAMES = ("J1 ฐานหมุน", "J2 ไหล่", "J3 ศอก", "J4 ข้อมือ")
HOME = (0.0, math.radians(70), math.radians(-120), math.radians(-30))


# ======================================================================== การคำนวณ (ไม่มี UI)
def fk_plane(q, links=LINKS, h0=H0):
    """FK ในระนาบแขน: คืนจุด (r, z) ของ ไหล่, ศอก, ข้อมือ, ปลายมือคีบ"""
    _q1, q2, q3, q4 = q
    l1, l2, l3 = links
    a, b, c = q2, q2 + q3, q2 + q3 + q4
    s = (0.0, h0)
    e = (s[0] + l1 * math.cos(a), s[1] + l1 * math.sin(a))
    w = (e[0] + l2 * math.cos(b), e[1] + l2 * math.sin(b))
    t = (w[0] + l3 * math.cos(c), w[1] + l3 * math.sin(c))
    return [s, e, w, t]


def fk(q, links=LINKS, h0=H0):
    """Forward Kinematics 3 มิติ: มุมข้อต่อ → จุด (x, y, z) ของ ไหล่, ศอก, ข้อมือ, ปลายมือคีบ"""
    c, s = math.cos(q[0]), math.sin(q[0])
    return [(r * c, r * s, z) for r, z in fk_plane(q, links, h0)]


def tool_pitch(q):
    """มุมมือคีบเทียบแนวนอน φ = θ2 + θ3 + θ4"""
    return q[1] + q[2] + q[3]


def within_limits(q):
    return all(lo - 1e-6 <= math.degrees(a) <= hi + 1e-6 for a, (lo, hi) in zip(q, LIMITS))


def ik(x, y, z, pitch, links=LINKS, h0=H0):
    """Inverse Kinematics: ตำแหน่งปลายมือคีบ (x, y, z) + มุมมือคีบ → มุมข้อต่อ (θ1…θ4) หรือ None ถ้าเอื้อมไม่ถึง
    เลือกท่าศอกยกขึ้น (θ3 ติดลบ) แบบแขน EOD ทั่วไป"""
    l1, l2, l3 = links
    q1 = math.atan2(y, x) if math.hypot(x, y) > 1e-9 else 0.0
    r = math.hypot(x, y)
    wr, wz = r - l3 * math.cos(pitch), z - h0 - l3 * math.sin(pitch)
    d = (wr * wr + wz * wz - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if abs(d) > 1:
        return None
    q3 = -math.acos(d)
    q2 = math.atan2(wz, wr) - math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))
    q4 = pitch - q2 - q3
    q = (q1, q2, q3, q4)
    return q if within_limits(q) else None


def gravity_torques(q, payload=0.0, links=LINKS, mass=MASS, h0=H0):
    """แรงบิดจากน้ำหนักที่ข้อต่อ J2 ไหล่ · J3 ศอก · J4 ข้อมือ (N·m) = g Σ m · ระยะแนวนอน"""
    s, e, w, t = fk_plane(q, links, h0)
    l3 = links[2]
    c = tool_pitch(q)
    cg = [((s[0] + e[0]) / 2, mass[0]), ((e[0] + w[0]) / 2, mass[1]),
          (w[0] + l3 / 2 * math.cos(c), mass[2]), (t[0], payload)]
    joints = (s[0], e[0], w[0])
    return [G * sum(m * (x - jx) for x, m in cg[i:]) for i, jx in enumerate(joints)]


def payload_limit(q, torque=TORQUE, links=LINKS, mass=MASS, h0=H0):
    """น้ำหนักบรรทุกสูงสุดที่ปลายมือคีบที่ท่านี้ (kg) — ข้อต่อที่รับแรงบิดไม่ไหวก่อนเป็นตัวกำหนด"""
    s, e, w, t = fk_plane(q, links, h0)
    base = gravity_torques(q, 0.0, links, mass, h0)
    best = math.inf
    for i, jx in enumerate((s[0], e[0], w[0])):
        d = abs(t[0] - jx)
        if d < 1e-6:
            continue
        room = torque[i + 1] / G - abs(base[i]) / G
        best = min(best, max(0.0, room / d))
    return best


def payload_at_reach(reach, h=0.3, torque=TORQUE):
    """น้ำหนักยกได้เมื่อปลายมือคีบอยู่ห่างแกนฐาน reach เมตร ที่ความสูง h (มือคีบชี้ลงพื้น) หรือ None ถ้าเอื้อมไม่ถึง"""
    q = ik(reach, 0.0, h, -math.pi / 2)
    if q is None:
        q = ik(reach, 0.0, h, 0.0)
    return payload_limit(q, torque) if q else None


def max_reach(h=0.3):
    """ระยะเอื้อมแนวนอนไกลสุดที่ความสูง h (ค้นทีละ 1 ซม.)"""
    r, best = 0.05, 0.0
    while r < sum(LINKS) + 0.05:
        if ik(r, 0, h, -math.pi / 2) or ik(r, 0, h, 0.0):
            best = r
        r += 0.01
    return best


def clamp_q(q):
    return tuple(clamp(a, math.radians(lo), math.radians(hi)) for a, (lo, hi) in zip(q, LIMITS))


# ======================================================================== Auto: วางแผนหยิบ / วาง (ไม่มี UI)
AUTO_PITCH = (-90, -75, -60, -45, -30, 0)    # มุมมือคีบที่ลอง (ชี้ลงตรงก่อน)
AUTO_CLEAR = 0.22                            # ยกเหนือวัตถุก่อนลงไปคีบ (m)
AUTO_SPEED = 0.8                             # ความเร็วข้อต่อสูงสุดตอน Auto (rad/s)
CARRY = HOME[1:]                             # ท่าหดแขนสำหรับหมุนฐาน (ไหล่, ศอก, ข้อมือ)


def pose_ok(q, mass=0.0):
    """ท่านี้ใช้ได้ไหม: ในมุมจำกัด · ปลายมือคีบไม่จมพื้น · ข้อต่อรับน้ำหนักไหว"""
    return within_limits(q) and fk(q)[3][2] >= 0.02 and payload_limit(q) >= mass


def joint_path(a, b, n=12):
    """จุดแบ่งระหว่างท่า a → b แบบเดินทุกข้อต่อพร้อมกัน"""
    return [tuple(x + (y - x) * i / n for x, y in zip(a, b)) for i in range(1, n + 1)]


def line_path(p0, p1, pitch, n=10):
    """จุดแบ่งให้ปลายมือคีบเดินเป็นเส้นตรง p0 → p1 (IK ทุกจุด) หรือ None ถ้ามีจุดที่เอื้อมไม่ถึง"""
    out = [ik(*(a + (b - a) * i / n for a, b in zip(p0, p1)), pitch) for i in range(1, n + 1)]
    return None if any(q is None for q in out) else out


def retract_path(q, mass=0.0):
    """ยกมือขึ้นตรง ๆ ก่อน (ถ้าทำได้) แล้วหดแขนเข้าท่าถือของ โดยยังไม่หมุนฐาน"""
    tip, out = fk(q)[3], []
    if tip[2] < 0.35:
        for h in (0.35, tip[2] + 0.1):
            up = line_path(tip, (tip[0], tip[1], h), tool_pitch(q))
            if up and all(pose_ok(a, mass) for a in up):
                out = up
                break
    return out + joint_path(out[-1] if out else q, (q[0],) + CARRY)


def approach(x, y, z, mass=0.0):
    """ทางลงไปหาจุด (x, y, z): คืนรายการท่า (เหนือจุด → ลงตรง ๆ) ที่รับน้ำหนัก mass ไหวทุกจุด หรือ None"""
    for deg in AUTO_PITCH:
        p = math.radians(deg)
        top = ik(x, y, z + AUTO_CLEAR, p)
        down = line_path((x, y, z + AUTO_CLEAR), (x, y, z), p) if top else None
        if down and all(pose_ok(q, mass) for q in [top] + down + joint_path((top[0],) + CARRY, top)):
            return [top] + down
    return None


def plan_pick(q, x, y, z, mass):
    """แผนหยิบ: หดแขน → หมุนฐาน → เหนือวัตถุ → ลง → คีบ → ยก → ท่าถือของ
    คืน (รายการ [("move", ท่า, ชื่อขั้น) / ("grip", None, ชื่อขั้น)], "") หรือ (None, "far" / "heavy" / "path")"""
    down = approach(x, y, z, mass)
    if down is None:
        return None, "heavy" if approach(x, y, z) else "far"
    carry = (down[0][0],) + CARRY
    back = retract_path(q)
    go = back + joint_path(back[-1], carry) + joint_path(carry, down[0])
    if not all(pose_ok(a) for a in go):
        return None, "path"
    return ([("move", a, "turn") for a in go] + [("move", a, "down") for a in down[1:]] + [("grip", None, "grip")]
            + [("move", a, "lift") for a in down[-2::-1] + joint_path(down[0], carry)]), ""


def plan_place(q, x, y, z, mass):
    """แผนวางลงถัง: หดแขน → หมุนฐาน → เหนือถัง → ปล่อย → กลับท่าพัก (z = ความสูงปลายมือตอนปล่อย)"""
    back = retract_path(q, mass)
    for deg in AUTO_PITCH:
        over = ik(x, y, z, math.radians(deg))
        if over is None:
            continue
        carry = (over[0],) + CARRY
        go = back + joint_path(back[-1], carry) + joint_path(carry, over)
        if all(pose_ok(a, mass) for a in go):
            return ([("move", a, "bin") for a in go] + [("release", None, "release")]
                    + [("move", a, "home") for a in joint_path(over, carry) + joint_path(carry, HOME)]), ""
    return None, "path"


def step_toward(q, target, dq):
    """ขยับ q เข้าหา target โดยข้อต่อที่ต้องหมุนมากสุดหมุนไม่เกิน dq → (ท่าใหม่, dq ที่เหลือ, ถึงแล้วไหม)"""
    far = max(abs(b - a) for a, b in zip(q, target))
    if far <= dq:
        return target, dq - far, True
    return tuple(a + (b - a) * dq / far for a, b in zip(q, target)), 0.0, False


# ======================================================================== กล้องบนหุ่นยนต์
def cv_text(cv, x, y, text, **kw):
    cv.create_text(x, y, text=text, **kw)


CAM_NAMES = ("ภายนอก (หมุนดูได้)", "กล้องมือคีบ", "กล้องเสาบนตัวหุ่น", "2 กล้องพร้อมกัน")
CAM_KEYS = ("out", "grip", "mast", "dual")
MAST = (-0.40, 0.24, 1.25)                   # ตำแหน่งกล้องเสา (m)


class RobotCam(sc.Cam3D):
    """กล้องติดหุ่นยนต์ วาดในกรอบ rect (x, y, กว้าง, สูง) และตัดส่วนที่เกินกรอบ/อยู่หลังกล้องออก"""
    NEAR = 0.06

    def __init__(self, eye, yaw, pitch, rect, fov=66):
        self.rect = rect
        c, s, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        self.eye, self.fov = eye, fov
        self.fwd, self.right, self.up = (c * cp, s * cp, sp), (s, -c, 0.0), (-c * sp, -s * sp, cp)
        self.ty = math.tan(math.radians(fov) / 2)
        self.tx = self.ty * rect[2] / rect[3]
        self.f = rect[3] / 2 / self.ty

    def local(self, p):
        """จุดในแกนกล้อง (ขวา, ขึ้น, ลึก)"""
        d = [a - b for a, b in zip(p, self.eye)]
        return tuple(sum(a * b for a, b in zip(d, ax)) for ax in (self.right, self.up, self.fwd))

    def proj(self, p):
        x, y, z = self.local(p)
        if z < 0.05:
            return None
        X, Y, W, H = self.rect
        return X + W / 2 + self.f * x / z, Y + H / 2 - self.f * y / z, z

    def _sides(self, p):
        x, y, z = self.local(p)
        return z - self.NEAR, self.tx * z - x, self.tx * z + x, self.ty * z - y, self.ty * z + y

    def visible(self, p):
        return all(v >= 0 for v in self._sides(p))

    def clip(self, poly):
        """ตัดรูปหลายเหลี่ยมด้วยระนาบใกล้ + ขอบภาพ 4 ด้าน (Sutherland–Hodgman) → รูปที่เหลือ หรือ []"""
        for k in range(5):
            out, d = [], [self._sides(p)[k] for p in poly]
            for i, (b, db) in enumerate(zip(poly, d)):
                a, da = poly[i - 1], d[i - 1]
                if (da >= 0) != (db >= 0):
                    t = da / (da - db)
                    out.append(tuple(u + (v - u) * t for u, v in zip(a, b)))
                if db >= 0:
                    out.append(b)
            poly = out
            if len(poly) < 3:
                return []
        return poly

    def line(self, cv, a, b, **kw):
        """เส้นตรง 3 มิติ ตัดให้อยู่ในกรอบภาพ"""
        t0, t1 = 0.0, 1.0
        for da, db in zip(self._sides(a), self._sides(b)):
            if da < 0 and db < 0:
                return
            if da < 0:
                t0 = max(t0, da / (da - db))
            elif db < 0:
                t1 = min(t1, da / (da - db))
        if t0 < t1:
            sc.line3(cv, self, *(tuple(u + (v - u) * t for u, v in zip(a, b)) for t in (t0, t1)), **kw)


def gripper_cam(q, rect):
    """กล้องมือคีบ: ติดเหนือข้อมือ มองตามแนวนิ้ว (ก้มเข้าหาปลายนิ้วเล็กน้อย) — หมุนไปกับมือ"""
    w, p, c, s = fk(q)[2], tool_pitch(q), math.cos(q[0]), math.sin(q[0])
    up, back = 0.10, 0.04
    r = -up * math.sin(p) - back * math.cos(p)
    eye = (w[0] + r * c, w[1] + r * s, w[2] + up * math.cos(p) - back * math.sin(p))
    return RobotCam(eye, q[0], p - math.radians(14), rect, 72)


def mast_cam(q, rect):
    """กล้องเสาท้ายตัวหุ่น: หันตามมือเอง (PTZ) จึงเห็นแขนทั้งท่อนกับพื้นใต้มือ"""
    t = fk(q)[3]
    d = (t[0] - MAST[0], t[1] - MAST[1], t[2] * 0.6 - MAST[2])
    return RobotCam(MAST, math.atan2(d[1], d[0]), math.atan2(d[2], math.hypot(d[0], d[1])), rect, 62)


def beam_faces(a, b, side, hw, hn, color):
    """ท่อนคานสี่เหลี่ยมจาก a ไป b: side = เวกเตอร์หน่วยด้านข้าง, hw / hn = ครึ่งความกว้าง / ครึ่งความหนา"""
    ln = math.dist(a, b) or 1e-9
    u = tuple((y - x) / ln for x, y in zip(a, b))
    n = (u[1] * side[2] - u[2] * side[1], u[2] * side[0] - u[0] * side[2], u[0] * side[1] - u[1] * side[0])

    def P(p, i, j):
        return tuple(p[k] + side[k] * hw * i + n[k] * hn * j for k in range(3))

    def neg(v):
        return tuple(-x for x in v)
    cs = [(1, 1), (-1, 1), (-1, -1), (1, -1)]
    out = [([P(p, *c) for c in cs], color, nv, None) for p, nv in ((a, neg(u)), (b, u))]
    for i, nv in enumerate((n, neg(side), neg(n), side)):
        c0, c1 = cs[i], cs[(i + 1) % 4]
        out.append(([P(a, *c0), P(a, *c1), P(b, *c1), P(b, *c0)], color, nv, None))
    return out


def arm_solid_faces(q, grip):
    """แขนแบบทึบ (ใช้กับกล้องบนหุ่นยนต์): ต้นแขน ปลายแขน ฝ่ามือ และนิ้วคีบสองข้าง"""
    s, e, w, t = fk(q)
    side = (-math.sin(q[0]), math.cos(q[0]), 0.0)
    palm = tuple(a + (b - a) * 0.35 for a, b in zip(w, t))
    out = beam_faces(s, e, side, 0.045, 0.045, "#bf8700") + beam_faces(e, w, side, 0.035, 0.035, "#d4a72c")
    gap = 0.03 + 0.06 * grip
    out += beam_faces(w, palm, side, gap + 0.012, 0.025, "#9a6700")
    for sg in (1, -1):
        a, b = (tuple(p[k] + side[k] * gap * sg for k in range(3)) for p in (palm, t))
        out += beam_faces(a, b, side, 0.009, 0.018, "#57606a")
    return out


def tag_text(cv, x, y, text, **kw):
    """ข้อความบนภาพกล้อง พร้อมพื้นขาวให้อ่านออกทุกฉากหลัง"""
    tid = cv.create_text(x, y, text=text, **kw)
    x0, y0, x1, y1 = cv.bbox(tid)
    cv.tag_lower(cv.create_rectangle(x0 - 3, y0, x1 + 3, y1, fill="#ffffff", outline=""), tid)


def mast_faces():
    """เสากล้องท้ายตัวหุ่น + หัวกล้อง"""
    x, y, z = MAST
    return (sc.box_faces(x - 0.02, x + 0.02, y - 0.02, y + 0.02, 0.32, z - 0.05, "#6e7781")
            + sc.box_faces(x - 0.06, x + 0.06, y - 0.05, y + 0.05, z - 0.05, z + 0.05, DARK))


# ======================================================================== วาดแขน
def arm_faces_lines(cv, cam, q, grip, holding=None):
    """วาดหุ่นยนต์ + แขน ด้วยกล้อง 3 มิติ (ตัวรถเป็นกล่อง แขนเป็นเส้นหนา)"""
    faces = []
    faces += sc.box_faces(-0.45, 0.35, -0.3, 0.3, 0.08, 0.32, "#4d5b46")
    faces += sc.box_faces(-0.5, 0.42, 0.3, 0.42, 0.0, 0.2, "#30363d")
    faces += sc.box_faces(-0.5, 0.42, -0.42, -0.3, 0.0, 0.2, "#30363d")
    faces += sc.box_faces(-0.1, 0.1, -0.1, 0.1, 0.32, H0 - 0.03, "#6e7781")
    return faces


def draw_arm(cv, cam, q, grip):
    pts = fk(q)
    widths = (14, 11, 8)
    cols = ("#bf8700", "#d4a72c", "#9a6700")
    order = sorted(range(3), key=lambda i: -math.dist(cam.eye, pts[i]))
    for i in order:
        a, b = cam.proj(pts[i]), cam.proj(pts[i + 1])
        if a and b:
            k = 6 / max(a[2], 0.5)
            cv.create_line(a[0], a[1], b[0], b[1], width=max(3, widths[i] * k), fill=cols[i], capstyle="round")
    for p in pts[:3]:
        pp = cam.proj(p)
        if pp:
            r = max(3, 40 / pp[2])
            cv.create_oval(pp[0] - r, pp[1] - r, pp[0] + r, pp[1] + r, fill=DARK, outline="")
    # มือคีบ: สองนิ้วตั้งฉากกับแนวมือ
    t, w = pts[3], pts[2]
    c, s = math.cos(q[0]), math.sin(q[0])
    side = (-s, c, 0.0)
    gap = 0.03 + 0.06 * grip
    for sg in (1, -1):
        a = (w[0] + side[0] * gap * sg, w[1] + side[1] * gap * sg, w[2])
        b = (t[0] + side[0] * gap * sg, t[1] + side[1] * gap * sg, t[2])
        sc.line3(cv, cam, a, b, width=4, fill="#57606a")
    return pts


# ======================================================================== เมนู
MENUS = []


def _side_view(cv, W, H, q_from, q_to, k, title="", target=None):
    """ภาพด้านข้าง 2 มิติ: แขนเคลื่อนจาก q_from ไป q_to ตามสัดส่วน k"""
    q = tuple(a + (b - a) * k for a, b in zip(q_from, q_to))
    pts = fk_plane(q)
    s = min((W - 160) / 1.6, (H - 160) / 1.5)
    ox, oy = 140, H - 80

    def P(r, z):
        return ox + r * s, oy - z * s
    cv.create_line(40, oy, W - 40, oy, fill="#8c959f", width=2)
    cv.create_rectangle(*P(-0.45, 0.32), *P(0.35, 0.05), fill="#4d5b46", outline="")
    for i in range(3):
        cv.create_line(*P(*pts[i]), *P(*pts[i + 1]), width=10 - 2 * i, fill=("#bf8700", "#d4a72c", "#9a6700")[i],
                       capstyle="round")
    for i, p in enumerate(pts[:3]):
        x, y = P(*p)
        cv.create_oval(x - 6, y - 6, x + 6, y + 6, fill=DARK, outline="")
        cv.create_text(x - 10, y - 12, anchor="e", text=f"J{i + 2}", font=FONT_S)
    x, y = P(*pts[3])
    cv.create_oval(x - 5, y - 5, x + 5, y + 5, fill=RED, outline="")
    cv.create_text(x + 8, y, anchor="w", text=f"({pts[3][0]:.2f}, {pts[3][1]:.2f}) m", font=FONT_S, fill=RED)
    if target:
        tx, ty = P(*target)
        cv.create_line(tx - 8, ty, tx + 8, ty, fill=BLUE, width=2)
        cv.create_line(tx, ty - 8, tx, ty + 8, fill=BLUE, width=2)
    # ขอบเขตเอื้อมถึง (โดยประมาณ)
    rr = (LINKS[0] + LINKS[1]) * s
    sx, sy = P(0, H0)
    cv.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, outline="#d0d7de", dash=(3, 3))
    cv.create_text(W - 40, 70, anchor="ne", text=title or L("มุมมองด้านข้าง (ระนาบแขน)", "Side view (arm plane)"),
                   font=FONT_S, fill=GREY)


@menu(MENUS, "fk", "Forward Kinematics: มุมข้อต่อ → ตำแหน่งปลายแขน", "", inputs=[
    Inp("q1", "J1 ฐานหมุน (°)", 0, -170, 170, 5), Inp("q2", "J2 ไหล่ (°)", 30, -30, 160, 5),
    Inp("q3", "J3 ศอก (°)", -60, -165, 0, 5), Inp("q4", "J4 ข้อมือ (°)", -30, -120, 120, 5)])
def menu_fk(v):
    """FK: บวกเวกเตอร์ของแต่ละท่อนแขนต่อกันจากไหล่ถึงปลายมือคีบ"""
    q = tuple(math.radians(v[k]) for k in ("q1", "q2", "q3", "q4"))
    pts = fk(q)
    r, z = fk_plane(q)[3]
    lines = [("r = L1 cos θ2 + L2 cos(θ2+θ3) + L3 cos φ", "h"), ("z = h0 + L1 sin θ2 + L2 sin(θ2+θ3) + L3 sin φ", "h"),
             L(f"L1 = {LINKS[0]} m · L2 = {LINKS[1]} m · L3 = {LINKS[2]} m · h0 = {H0} m",
               f"L1 = {LINKS[0]} m · L2 = {LINKS[1]} m · L3 = {LINKS[2]} m · h0 = {H0} m"),
             f"φ = θ2 + θ3 + θ4 = {math.degrees(tool_pitch(q)):.0f}°",
             L(f"ระยะแนวนอน r = {r:.3f} m · สูง z = {z:.3f} m", f"Horizontal r = {r:.3f} m · height z = {z:.3f} m"),
             L(f"ปลายมือคีบ (x, y, z) = ({pts[3][0]:.3f}, {pts[3][1]:.3f}, {pts[3][2]:.3f}) m",
               f"Gripper tip (x, y, z) = ({pts[3][0]:.3f}, {pts[3][1]:.3f}, {pts[3][2]:.3f}) m"),
             L(f"น้ำหนักยกได้ที่ท่านี้ ≈ {payload_limit(q):.1f} kg", f"Payload at this pose ≈ {payload_limit(q):.1f} kg")]
    if z < 0:
        lines.append(("ปลายมือคีบต่ำกว่าพื้น — ท่านี้ใช้จริงไม่ได้", "bad"))

    def draw(cv, W, H, k):
        _side_view(cv, W, H, HOME, q, k)
    return View(lines, draw, 1.5)


@menu(MENUS, "ik", "Inverse Kinematics: ตำแหน่งที่ต้องการ → มุมข้อต่อ", "", inputs=[
    Inp("x", "x ข้างหน้า (m)", 0.9, -1.3, 1.3, 0.05), Inp("y", "y ด้านซ้าย (m)", 0.0, -1.3, 1.3, 0.05),
    Inp("z", "z ความสูง (m)", 0.15, -0.2, 1.6, 0.05), Inp("p", "มุมมือคีบ φ (°)", -60, -90, 90, 5)])
def menu_ik(v):
    """IK: หาจุดข้อมือก่อน แล้วแก้สามเหลี่ยม L1-L2 ด้วยกฎของโคไซน์ (เลือกท่าศอกยกขึ้น)"""
    p = math.radians(v["p"])
    q = ik(v["x"], v["y"], v["z"], p)
    r = math.hypot(v["x"], v["y"])
    lines = [("θ1 = atan2(y, x) · w = ปลาย − L3 (cos φ, sin φ)", "h"),
             ("cos θ3 = (w² − L1² − L2²) / (2 L1 L2)", "h")]
    if q is None:
        lines.append((L(f"เอื้อมไม่ถึง / เกินมุมจำกัด ✘ (r = {r:.2f} m)", f"Out of reach / beyond joint limits ✘ "
                                                                        f"(r = {r:.2f} m)"), "bad"))
        q_draw = HOME
    else:
        lines += [f"θ{i + 1} = {math.degrees(a):7.1f}°" for i, a in enumerate(q)]
        tip = fk(q)[3]
        lines.append(L(f"ตรวจด้วย FK: ({tip[0]:.3f}, {tip[1]:.3f}, {tip[2]:.3f}) ✔",
                       f"Check with FK: ({tip[0]:.3f}, {tip[1]:.3f}, {tip[2]:.3f}) ✔"))
        lines.append(L(f"น้ำหนักยกได้ที่ท่านี้ ≈ {payload_limit(q):.1f} kg", f"Payload at this pose ≈ {payload_limit(q):.1f} kg"))
        q_draw = q

    def draw(cv, W, H, k):
        _side_view(cv, W, H, HOME, (0.0,) + tuple(q_draw[1:]), k, target=(r, v["z"]))
        if q is None:
            cv.create_text(W / 2, 60, text=L("เอื้อมไม่ถึง", "Out of reach"), font=("Leelawadee UI", 16, "bold"), fill=RED)
    return View(lines, draw, 1.5)


@menu(MENUS, "load", "น้ำหนักยกได้ตามระยะเอื้อม (แรงบิดข้อต่อ)", "", inputs=[
    Inp("reach", "ระยะเอื้อม (m)", 0.9, 0.2, 1.3, 0.05), Inp("h", "ความสูงปลายมือคีบ (m)", 0.3, 0.0, 1.0, 0.05),
    Inp("t2", "แรงบิดไหล่สูงสุด (N·m)", TORQUE[1], 20, 200, 5), Inp("t3", "แรงบิดศอกสูงสุด (N·m)", TORQUE[2], 10, 120, 5)])
def menu_load(v):
    """ยื่นแขนไกลขึ้น = แขนเงยไหล่รับแรงบิดมากขึ้น → น้ำหนักยกได้ลดลง (τ = m g d)"""
    torque = (TORQUE[0], v["t2"], v["t3"], TORQUE[3])
    m = payload_at_reach(v["reach"], v["h"], torque)
    q = ik(v["reach"], 0, v["h"], -math.pi / 2) or ik(v["reach"], 0, v["h"], 0.0)
    lines = [("τ = g Σ m·d → น้ำหนักยกได้ = (τmax/g − Σ m·d) / d_ปลาย", "h")]
    if m is None:
        lines.append(("เอื้อมไม่ถึงที่ความสูงนี้", "bad"))
    else:
        tq = gravity_torques(q, m)
        lines += [L(f"ระยะ {v['reach']:.2f} m สูง {v['h']:.2f} m → ยกได้ ≤ {m:.2f} kg",
                    f"Reach {v['reach']:.2f} m, height {v['h']:.2f} m → payload ≤ {m:.2f} kg"),
                  L(f"แรงบิดที่น้ำหนักนั้น: ไหล่ {abs(tq[0]):.1f}/{torque[1]:g} · ศอก {abs(tq[1]):.1f}/{torque[2]:g} · "
                    f"ข้อมือ {abs(tq[2]):.1f}/{torque[3]:g} N·m",
                    f"Torque at that load: shoulder {abs(tq[0]):.1f}/{torque[1]:g} · elbow {abs(tq[1]):.1f}/{torque[2]:g}"
                    f" · wrist {abs(tq[2]):.1f}/{torque[3]:g} N·m")]
    lines.append(L(f"เอื้อมไกลสุดที่ความสูงนี้ ≈ {max_reach(v['h']):.2f} m", f"Max reach at this height ≈ "
                                                                         f"{max_reach(v['h']):.2f} m"))
    lines.append("ยกของหนัก: ขับหุ่นยนต์เข้าใกล้ก่อน แล้วยกในระยะสั้น")
    xs = [0.2 + i * 0.02 for i in range(56)]
    pts = [(x, payload_at_reach(x, v["h"], torque)) for x in xs]
    pts = [(x, y) for x, y in pts if y is not None]

    def draw(cv, W, H, k):
        ymax = max([y for _x, y in pts] + [1]) * 1.1
        sc.plot(cv, 80, 70, W - 160, H - 180, [(pts, BLUE, L("น้ำหนักยกได้ (kg)", "Payload (kg)"))], (0.2, 1.32),
                (0, min(ymax, 40)), L("ระยะเอื้อม (m)", "Reach (m)"), "kg", k,
                marks=[(v["reach"], m, RED, f"{m:.1f} kg")] if m is not None else ())
    return View(lines, draw, 1.6)


class Obj:
    def __init__(self, name, mass, x, y, size, color, base=0.0):
        self.name, self.mass, self.size, self.color = name, mass, size, color
        self.base = base                              # ความสูงชั้นวาง (0 = วางบนพื้น)
        self.home = (x, y)
        self.reset()

    def reset(self):
        self.x, self.y, self.z = self.home[0], self.home[1], self.base + self.size / 2
        self.held, self.binned = False, False


MODES = ("joint", "ik", "auto")
AUTO_STEPS = {"turn": ("หันแขนไปหาวัตถุ", "turning to the object"), "down": ("ลดมือลงไปหาวัตถุ", "lowering the hand"),
              "grip": ("หนีบวัตถุ", "closing the jaws"), "lift": ("ยกวัตถุขึ้น", "lifting"),
              "bin": ("นำไปที่ถัง", "moving to the container"), "release": ("ปล่อยลงถัง", "releasing"),
              "home": ("กลับท่าพัก", "back to rest")}


class PickScene(Scene):
    """คีบวัตถุใส่ถัง: คุมทีละข้อต่อ · คุมปลายแขน (IK) · Auto หยิบเอง · น้ำหนักเกินพิกัดที่ระยะนั้น = มอเตอร์ยกไม่ไหว"""
    BIN = al.BIN_LEFT                             # เปลี่ยนตามด่าน

    def __init__(self):
        self.view = "out"                           # มุมกล้อง: out / grip / mast / dual
        self.rmax = max_reach(0.1)
        self.orbit_cam = sc.Cam3D(target=(0.4, 0.2, 0.3), yaw=math.radians(-140), pitch=math.radians(30), dist=3.5)
        self.setup = None
        self.load_level(0)

    def load_level(self, index, seed=1):
        """เปิดด่าน (ด่านเดิมและเลขสุ่มเดิม = เล่นต่อ)"""
        if self.setup == (index, seed):
            return
        self.setup = (index, seed)
        self.level = al.get_level(index, seed, lambda x, y, z, m: approach(x, y, z, m) is not None)
        self.BIN = self.level.bin
        self.objs = [Obj(*o) for o in self.level.objs]
        self.reset()
        self.say(self.level.hint, i18n.EN.get(self.level.hint, self.level.hint), 6)

    @property
    def cam(self):
        """กล้องที่ลากเมาส์หมุนได้ — เฉพาะมุมมองภายนอก (กล้องบนหุ่นยนต์หันตามมือเอง)"""
        return self.orbit_cam if self.view == "out" else None

    def configure(self, v):
        self.view = CAM_KEYS[int(v.get("cam", 0))]
        self.load_level(int(v.get("level", 0)), int(v.get("seed", 1)))

    def reset(self):
        for o in self.objs:
            o.reset()
        self.plan, self.phase, self.wait = [], "", 0.0   # แผน Auto ที่เหลือ, ขั้นปัจจุบัน, เวลารอมือคีบ
        self.target = self.objs[0]
        self.trail = []                              # รอยทางของมือ (แสดงในจอบอกตำแหน่ง)
        self.q, self.grip, self.mode, self.sel = HOME, 1.0, "joint", 1
        self.msg, self.msg_t, self.stall = "", 0.0, False
        self.score = 0                               # จำนวนที่ใส่ถังแล้ว
        self.time, self.drops, self.wrong = 0.0, 0, 0
        self.done = self.failed = False

    def points(self):
        """คะแนน: ชิ้นละ 100 · ครบแล้วได้โบนัสเวลา · ทำหล่น −20 · ผิดลำดับ −50"""
        s = 100 * self.score - 20 * self.drops - 50 * self.wrong
        if self.score == len(self.objs):
            s += max(0, int(self.level.par - self.time))
        return max(0, s)

    def finish(self, failed=False):
        """จบด่าน: บันทึกผลการฝึก"""
        self.done, self.failed = True, failed
        self.plan = []
        training_log.record("arm", self.level.name, not failed, self.points(), self.time)
        if failed:
            self.say("หมดเวลา — ไม่ผ่าน กด □ เริ่มใหม่", "Time is up — failed. Press □ to restart", 8)
        else:
            self.say(f"ผ่านด่าน ✔ คะแนน {self.points()} · {self.time:.0f} s",
                     f"Level complete ✔ score {self.points()} · {self.time:.0f} s", 8)

    def rest_height(self, x, y):
        """ความสูงของพื้นหรือชั้นวางใต้จุด (x, y)"""
        return max([o.base for o in self.objs if o.base and max(abs(x - o.home[0]), abs(y - o.home[1])) < 0.13],
                   default=0.0)

    def say(self, th, en, t=3.0):
        self.msg, self.msg_t = L(th, en), t

    @property
    def held(self):
        return next((o for o in self.objs if o.held), None)

    def try_move(self, q_new):
        """ขยับแขน — ถ้าถือของแล้วท่าใหม่ยกไม่ไหว (และแย่ลงกว่าเดิม) มอเตอร์จะหยุด"""
        q_new = clamp_q(q_new)
        if fk(q_new)[3][2] < 0.02:                  # ปลายมือคีบลงต่ำกว่าพื้นไม่ได้
            return False
        h = self.held
        if h and payload_limit(q_new) < h.mass and payload_limit(q_new) < payload_limit(self.q):
            self.stall = True
            return False
        self.stall = False
        self.q = q_new
        return True

    # ---------------------------------------------------------------- Auto
    def mode_name(self):
        return {"joint": L("ทีละข้อต่อ", "Joint by joint"), "ik": L("ปลายแขน (IK)", "End effector (IK)"),
                "auto": L("Auto หยิบเอง", "Auto pick")}[self.mode]

    def in_reach(self, o):
        """หยิบแบบ Auto ได้ไหมจากตำแหน่งนี้ (เอื้อมถึงและยกไหว)"""
        return not o.binned and approach(o.x, o.y, o.z + o.size / 2, o.mass) is not None

    def next_target(self, d):
        left = [o for o in self.objs if not o.binned]
        if left and self.level.ordered:
            self.target = left[0]
        elif left:
            i = left.index(self.target) + d if self.target in left else 0
            self.target = left[i % len(left)]

    def start_auto(self):
        """เริ่ม Auto: มือว่าง = หยิบเป้าหมาย · ถือของอยู่ = นำไปใส่ถัง"""
        h = self.held
        if h:
            plan, why = plan_place(self.q, self.BIN[0], self.BIN[1], self.BIN[3] + h.size + 0.1, h.mass)
        else:
            o = self.target
            if o.binned:
                self.say("วัตถุอยู่ในถังครบแล้ว", "Everything is already in the container")
                return
            plan, why = plan_pick(self.q, o.x, o.y, o.z + o.size / 2, o.mass)
            if plan:
                self.grip = 1.0
        self.plan = plan or []
        if not plan:
            self.say(*{"far": ("Auto: วัตถุอยู่นอกระยะมือ — หยิบไม่ได้", "Auto: the object is out of reach"),
                       "heavy": ("Auto: หนักเกินพิกัดที่ระยะนี้ — หยิบไม่ได้", "Auto: too heavy at this distance"),
                       "path": ("Auto: ไม่มีทางเดินแขนที่ปลอดภัย — ขยับแขนเองก่อน",
                                "Auto: no safe path — move the arm by hand first")}[why], 4)

    def stop_auto(self, th="Auto: หยุดแล้ว", en="Auto: stopped"):
        self.plan, self.phase, self.wait = [], "", 0.0
        self.say(th, en)

    def step_auto(self, dt):
        """เดินตามแผนทีละจุด ด้วยความเร็วข้อต่อจำกัด"""
        if self.wait > 0:                           # รอนิ้วคีบหนีบ / ปล่อยให้สุด
            self.wait -= dt
            return
        dq = AUTO_SPEED * dt
        while self.plan and dq > 0:
            kind, q, self.phase = self.plan[0]
            if kind == "move":
                q_new, dq, done = step_toward(self.q, q, dq)
                if not self.try_move(q_new):
                    self.stop_auto("Auto: แขนไปต่อไม่ได้ — หยุด", "Auto: the arm is blocked — stopped")
                    return
                if not done:
                    return
                self.plan.pop(0)
                continue
            self.plan.pop(0)
            self.wait = 0.4
            if kind == "release":
                self.toggle_grip()
                self.next_target(0)
            elif not self.grab(self.target):
                self.plan = []
            break
        if not self.plan:
            self.phase, self.wait = "", 0.0

    def step(self, dt, c):
        if not self.done and (self.time or c.held or self.plan or max(abs(v) for v in (c.lx, c.ly, c.rx, c.ry)) > 0.1):
            self.time += dt                         # เริ่มจับเวลาเมื่อขยับครั้งแรก
            if self.level.limit and self.time >= self.level.limit:
                self.finish(True)
        if self.plan:                               # Auto กำลังทำงาน: ขยับอนาล็อกหรือกดปุ่มใดก็ตาม = หยุดทันที
            if c.new & {"cross", "circle", "square", "triangle", "L1", "R1", "L2", "R2"} or max(
                    abs(v) for v in (c.lx, c.ly, c.rx, c.ry)) > 0.3:
                self.stop_auto()
            else:
                self.step_auto(dt)
        else:
            self.step_manual(dt, c)
        h = self.held
        tip = fk(self.q)[3]
        if h:
            h.x, h.y, h.z = tip[0], tip[1], tip[2] - h.size / 2
            if payload_limit(self.q) < h.mass:
                self.stall = True
        if not self.trail or math.dist(self.trail[-1], tip) > 0.02:
            self.trail = self.trail[-79:] + [tip]
        self.msg_t -= dt

    def step_manual(self, dt, c):
        if "circle" in c.new:
            self.q = HOME if not self.held or payload_limit(HOME) >= self.held.mass else self.q
        if "square" in c.new:
            self.reset()
            self.say("เริ่มใหม่", "Restart")
        if "triangle" in c.new:
            self.mode = MODES[(MODES.index(self.mode) + 1) % len(MODES)]
            self.next_target(0)
            self.say(f"โหมด: {self.mode_name()}", f"Mode: {self.mode_name()}")
            return
        if self.mode == "auto":
            if "L1" in c.new:
                self.next_target(-1)
            if "R1" in c.new:
                self.next_target(1)
            if "cross" in c.new:
                self.start_auto()
            return
        if self.mode == "joint":
            if "L1" in c.new:
                self.sel = (self.sel - 1) % 4
            if "R1" in c.new:
                self.sel = (self.sel + 1) % 4
            q = list(self.q)
            q[0] -= c.lx * 0.9 * dt
            if self.sel:
                q[self.sel] += c.ly * 0.8 * dt
            self.try_move(tuple(q))
        else:
            tip = fk(self.q)[3]
            sp = 0.35 * dt
            th = self.q[0]
            # อนาล็อกซ้าย: ขึ้น = ยื่นออก, ซ้าย/ขวา = เลื่อนข้าง (ตามแนวรถ) · อนาล็อกขวาขึ้น/ลง = สูง/ต่ำ · L2/R2 = ก้ม/เงยมือ
            nx, ny = tip[0] + c.ly * sp, tip[1] - c.lx * sp
            nz = tip[2] + c.ry * sp
            pitch = tool_pitch(self.q) + (c.r2 - c.l2) * 1.2 * dt
            q = ik(nx, ny, nz, pitch)
            if q is None:
                q = ik(nx, ny, nz, tool_pitch(self.q))
            if q is not None and abs(((q[0] - th) + math.pi) % (2 * math.pi) - math.pi) < 0.5:
                self.try_move(q)
        if "cross" in c.new:
            self.toggle_grip()

    def near_object(self):
        """วัตถุที่ใกล้ปลายมือสุด (ไม่นับที่อยู่ในถัง) และระยะห่าง (m)"""
        tip = fk(self.q)[3]
        return min(((o, math.dist((o.x, o.y, o.z), tip)) for o in self.objs if not o.binned), key=lambda a: a[1],
                   default=(None, math.inf))

    @staticmethod
    def grip_range(o):
        return o.size / 2 + 0.07

    def grab(self, o):
        """หนีบวัตถุ o (ปลายมืออยู่ที่วัตถุแล้ว) — หนักเกินพิกัดที่ท่านี้ = ยกไม่ขึ้น คืน False"""
        self.grip = 0.15
        lim = payload_limit(self.q)
        if o.mass > lim:
            self.say(f"หนักเกินพิกัดที่ระยะนี้: {o.mass:g} kg > {lim:.1f} kg — เข้าใกล้ก่อน",
                     f"Too heavy at this reach: {o.mass:g} kg > {lim:.1f} kg — move closer", 4)
            return False
        o.held = True
        self.say(f"คีบแล้ว: {tr(o.name)} {o.mass:g} kg", f"Gripped: {tr(o.name)} {o.mass:g} kg")
        return True

    def toggle_grip(self):
        tip = fk(self.q)[3]
        h = self.held
        if h:                                       # ปล่อย
            h.held = False
            self.grip = 1.0
            bx, by, bh, bz = self.BIN
            if abs(tip[0] - bx) < bh and abs(tip[1] - by) < bh and tip[2] < bz + 0.45:
                if self.level.ordered and any(not o.binned for o in self.objs[:self.objs.index(h)]):
                    h.reset()                       # ผิดลำดับ: วัตถุกลับที่เดิม
                    self.wrong += 1
                    self.say("ผิดลำดับ −50 — วัตถุกลับไปที่เดิม", "Wrong order −50 — the object is back in its place")
                    return
                h.binned = True
                h.x, h.y, h.z = bx, by, h.size / 2 + 0.02
                self.score += 1
                self.say(f"ใส่ถังแล้ว: {tr(h.name)} ✔", f"In the container: {tr(h.name)} ✔")
                if self.score == len(self.objs) and not self.done:
                    self.finish()
            else:
                h.z = self.rest_height(h.x, h.y) + h.size / 2
                self.drops += 1
                self.say("ปล่อยวัตถุ (ไม่อยู่เหนือถัง)", "Released (not above the container)")
            return
        if self.grip < 0.5:
            self.grip = 1.0
            return
        near, dist = self.near_object()
        if near and dist < self.grip_range(near):
            self.grab(near)
        else:
            self.grip = 0.15
            self.say("ไม่มีวัตถุในมือคีบ — ขยับปลายแขนเข้าไปใกล้กว่านี้", "Nothing between the jaws — move the tip closer")

    def lines(self):
        tip = fk(self.q)[3]
        lim = payload_limit(self.q)
        tq = gravity_torques(self.q, self.held.mass if self.held else 0.0)
        mode = self.mode_name()
        lv = self.level
        out = [(tr(lv.name) + "  " + "★" * lv.stars, "h"), tr(lv.hint),
               (L(f"เวลา {self.time:.0f} s · คะแนน {self.points()}", f"Time {self.time:.0f} s · score {self.points()}")
                + (L(f" · เหลือ {max(0, lv.limit - self.time):.0f} s", f" · {max(0, lv.limit - self.time):.0f} s left")
                   if lv.limit else ""), "bad" if self.failed else "ok" if self.done else ())]
        out += [(L(f"โหมด: {mode}" + (f" · เลือก {tr(JOINT_NAMES[self.sel])}" if self.mode == "joint" else ""),
                  f"Mode: {mode}" + (f" · selected {tr(JOINT_NAMES[self.sel])}" if self.mode == "joint" else "")), "h")]
        if self.mode == "auto":
            if self.plan:
                th, en = AUTO_STEPS[self.phase or "turn"]
                out.append((L(f"Auto: {th}…", f"Auto: {en}…"), "ok"))
            elif self.held:
                out.append((L("Auto: กด ✕ = นำไปใส่ถัง", "Auto: ✕ = put it in the container"), "ok"))
            elif not self.target.binned:
                ok, name = self.in_reach(self.target), tr(self.target.name)
                out.append((L(f"เป้าหมาย: {name} — " + ("อยู่ในระยะมือ กด ✕ หยิบ" if ok else "หยิบจากตรงนี้ไม่ได้"),
                              f"Target: {name} — " + ("in reach, ✕ = pick" if ok else "cannot be picked from here")),
                            "ok" if ok else "bad"))
        out += [f"{tr(n)[:12]:12s} {math.degrees(a):7.1f}°" for n, a in zip(JOINT_NAMES, self.q)]
        out.append(L(f"ปลายแขน ({tip[0]:.2f}, {tip[1]:.2f}, {tip[2]:.2f}) m · ระยะ {math.hypot(tip[0], tip[1]):.2f} m",
                     f"Tip ({tip[0]:.2f}, {tip[1]:.2f}, {tip[2]:.2f}) m · reach {math.hypot(tip[0], tip[1]):.2f} m"))
        out.append(L(f"ยกได้ที่ท่านี้ ≤ {lim:.1f} kg", f"Payload at this pose ≤ {lim:.1f} kg"))
        out.append(L(f"แรงบิด ไหล่ {abs(tq[0]):.0f}/{TORQUE[1]:g} · ศอก {abs(tq[1]):.0f}/{TORQUE[2]:g} · "
                     f"ข้อมือ {abs(tq[2]):.1f}/{TORQUE[3]:g} N·m",
                     f"Torque shoulder {abs(tq[0]):.0f}/{TORQUE[1]:g} · elbow {abs(tq[1]):.0f}/{TORQUE[2]:g} · "
                     f"wrist {abs(tq[2]):.1f}/{TORQUE[3]:g} N·m"))
        if self.held:
            out.append((L(f"ถือ {tr(self.held.name)} {self.held.mass:g} kg", f"Holding {tr(self.held.name)} "
                                                                           f"{self.held.mass:g} kg"),
                        "bad" if self.stall else "ok"))
        if self.stall:
            out.append((L("⚠ มอเตอร์ยกไม่ไหว — ดึงแขนเข้าหาตัวหรือลดความสูง", "⚠ Motors cannot hold it — pull the arm in "
                                                                          "or lower it"), "bad"))
        out.append(L(f"ใส่ถังแล้ว {self.score}/{len(self.objs)}", f"In the container {self.score}/{len(self.objs)}"))
        return out

    def help(self, app):
        return L("กล้อง: ลูกศรซ้าย/ขวา · △ สลับโหมด ทีละข้อต่อ / ปลายแขน / Auto · Auto: L1/R1 เลือกเป้าหมาย ✕ หยิบเอง "
                 "✕ อีกครั้งใส่ถัง ขยับอนาล็อกหรือกดปุ่ม = หยุด · ทีละข้อต่อ: L1/R1 เลือกข้อต่อ อนาล็อกซ้ายขึ้น/ลง ขยับ ซ้าย/ขวา หมุนฐาน · "
                 "ปลายแขน: อนาล็อกซ้าย = หน้า/ข้าง อนาล็อกขวา = สูง/ต่ำ L2/R2 = ก้ม/เงยมือ · ✕ คีบ/ปล่อย · ○ ท่าพัก · "
                 "□ เริ่มใหม่ · ลากเมาส์หมุนกล้องภายนอก",
                 "Camera: D-pad left/right · △ cycles joint / end-effector / Auto · Auto: L1/R1 pick a target, ✕ picks it "
                 "up, ✕ again puts it in the container, any stick or button stops · joint: L1/R1 pick a joint, left stick up/down moves it, "
                 "left/right turns the base · end effector: left stick = forward/side, right stick = up/down, "
                 "L2/R2 = tilt the jaws · ✕ grip/release · ○ rest pose · □ restart · drag the mouse to orbit the outside view")

    def scene_faces(self):
        """หน้ากล่องของตัวหุ่นยนต์ ถัง และวัตถุ (ใช้ร่วมกันทุกกล้อง)"""
        faces = arm_faces_lines(None, None, self.q, self.grip)
        bx, by, bh, bz = self.BIN
        faces += [(poly, "#2f81f7" if n[2] == 0 else "#1f6feb", None, tag)       # ถังเปิดด้านบน: วาดผนังทุกด้าน
                  for poly, _c, n, tag in sc.box_faces(bx - bh, bx + bh, by - bh, by + bh, 0.0, bz, "#2f81f7")
                  if n != (0, 0, 1)]
        for o in self.objs:
            if o.base:                              # ชั้นวาง
                hx, hy = o.home
                faces += sc.box_faces(hx - 0.12, hx + 0.12, hy - 0.12, hy + 0.12, 0.0, o.base, "#b08968")
        for o in self.objs:
            s = o.size / 2
            faces += sc.box_faces(o.x - s, o.x + s, o.y - s, o.y + s, o.z - s, o.z + s,
                                  RED if (o.held and self.stall) else o.color)
        return faces

    def draw_labels(self, cv, cam, small=False):
        """ชื่อวัตถุ/ถัง · โหมด Auto: ▶ = เป้าหมาย สีเขียว = อยู่ในระยะมือ สีแดง = หยิบไม่ได้"""
        bx, by, _bh, bz = self.BIN
        auto = self.mode == "auto"
        for o in self.objs:
            pos = (o.x, o.y, o.z + o.size / 2 + (0.04 if small else 0.13))
            if o.binned or (small and not cam.visible(pos)):
                continue
            p = cam.proj(pos)
            if p:
                aim = auto and o is self.target
                col = (GREEN if o.held or self.in_reach(o) else RED) if auto else DARK
                put = tag_text if small else cv_text
                no = f"{self.objs.index(o) + 1}. " if self.level.ordered else ""
                put(cv, p[0], p[1], ("▶ " if aim else "") + no + f"{tr(o.name)} {o.mass:g} kg",
                    font=FONT_B if aim else FONT_S, fill=col)
        pos = (bx, by, bz + 0.1)
        p = cam.proj(pos) if not small or cam.visible(pos) else None
        if p:
            cv.create_text(p[0], p[1], text=L("ถังเก็บ", "Container"), font=FONT_B, fill=BLUE)

    def draw_outside(self, cv, W, H, pw):
        """มุมมองภายนอก (ลากเมาส์หมุนได้) — เลื่อนกลางภาพไปทางซ้าย ไม่ให้จอบอกตำแหน่ง (กว้าง pw) บังถัง"""
        cam = self.orbit_cam
        cam.set_view(W - pw, H)
        cv.create_rectangle(0, 0, W, H, fill="#dfe7ee", outline="")
        sc.ground_grid(cv, cam, -1, 2, -1.5, 1.5, 0.25)
        # วงเอื้อมถึง (ที่ความสูงพื้น)
        ring = [cam.proj((self.rmax * math.cos(a), self.rmax * math.sin(a), 0.0)) for a in
                [i * math.pi / 24 for i in range(-24, 25)]]
        ring = [c for p in ring if p for c in p[:2]]
        if len(ring) >= 4:
            cv.create_line(*ring, fill=ORANGE, dash=(4, 3))
        sc.draw_faces(cv, cam, self.scene_faces() + mast_faces())
        draw_arm(cv, cam, self.q, self.grip)
        self.draw_labels(cv, cam)

    def draw_robot_cam(self, cv, kind, rect):
        """ภาพจากกล้องบนหุ่นยนต์ในกรอบ rect: grip = กล้องมือคีบ, mast = กล้องเสา"""
        x, y, w, h = rect
        cam = (gripper_cam if kind == "grip" else mast_cam)(self.q, rect)
        cv.create_rectangle(x, y, x + w, y + h, fill="#c3d3e0", outline="")
        floor = cam.clip([(-8, -8, 0), (8, -8, 0), (8, 8, 0), (-8, 8, 0)])
        if floor:
            cv.create_polygon([c for p in floor for c in cam.proj(p)[:2]], fill="#dcdcd2", outline="")
        for i in range(-12, 13):
            g = i * 0.25
            cam.line(cv, (g, -3, 0), (g, 3, 0), fill="#bfc4bb")
            cam.line(cv, (-3, g, 0), (3, g, 0), fill="#bfc4bb")
        faces = self.scene_faces() + arm_solid_faces(self.q, self.grip) + (mast_faces() if kind == "grip" else [])
        clipped = [(cam.clip(poly), col, n, tag) for poly, col, n, tag in faces]
        sc.draw_faces(cv, cam, [f for f in clipped if f[0]])
        self.draw_labels(cv, cam, small=True)
        # เส้นดิ่งจากปลายมือลงพื้น: ช่วยกะตำแหน่งมือจากภาพกล้อง
        tip = fk(self.q)[3]
        if not self.held:
            foot = (tip[0], tip[1], 0.0)
            cam.line(cv, tip, foot, fill=RED, dash=(3, 3))
            if cam.visible(foot):
                px, py, _z = cam.proj(foot)
                cv.create_oval(px - 4, py - 3, px + 4, py + 3, outline=RED, width=2)
        cv.create_rectangle(x, y, x + w, y + h, outline=DARK, width=2)
        name = (L("กล้องมือคีบ", "Gripper camera") if kind == "grip"
                else L("กล้องเสา (หันตามมือ)", "Mast camera (follows the hand)"))
        tag_text(cv, x + 10, y + 8, "● " + name, anchor="nw", font=FONT_B, fill=DARK)
        o, dist = self.near_object()
        if kind == "grip" and o and not self.held:
            ok = dist < self.grip_range(o)
            tag_text(cv, x + w / 2, y + h - 8, L(f"{tr(o.name)} ห่าง {dist * 100:.0f} cm" + (" — คีบได้" if ok else ""),
                                                 f"{tr(o.name)} {dist * 100:.0f} cm away" + (" — can grip" if ok else "")),
                     anchor="s", font=FONT_B, fill=GREEN if ok else DARK)

    def draw_position(self, cv, x, y, w):
        """จอบอกตำแหน่งมือเทียบตัวหุ่น: มองจากบน + มองจากข้าง (ระนาบแขน) + ตัวเลข"""
        pts = fk(self.q)
        tip = pts[3]
        k = w / 2.7                                 # พิกเซลต่อเมตร
        h1, h2 = k * 2.15, k * 1.65
        near = self.held or (self.target if self.mode == "auto" and not self.target.binned else self.near_object()[0])

        # ---- มองจากบน (หน้าหุ่นยนต์ = ขึ้น)
        cv.create_rectangle(x, y, x + w, y + h1, fill="#ffffff", outline=GREY)
        ox, oy = x + w / 2, y + k * 1.4

        def T(px, py):
            return ox - py * k, oy - px * k
        ring = [(self.rmax * math.cos(i * math.pi / 36), self.rmax * math.sin(i * math.pi / 36)) for i in range(-36, 37)]
        cv.create_line(*[c for p in ring if p[0] > -0.7 for c in T(*p)], fill=ORANGE, dash=(4, 3))
        for x0, x1, y0, y1, col in ((-0.5, 0.42, 0.3, 0.42, DARK), (-0.5, 0.42, -0.42, -0.3, DARK),
                                    (-0.45, 0.35, -0.3, 0.3, "#8a9a83")):
            cv.create_rectangle(*T(x0, y0), *T(x1, y1), fill=col, outline="")
        cv.create_polygon(*T(0.33, 0), *T(0.22, 0.08), *T(0.22, -0.08), fill="#ffffff", outline="")   # ลูกศรหน้ารถ
        bx, by, bh, _bz = self.BIN
        cv.create_rectangle(*T(bx - bh, by - bh), *T(bx + bh, by + bh), outline=BLUE, width=2)
        for o in self.objs:
            if not o.binned:
                s = o.size / 2
                cv.create_rectangle(*T(o.x - s, o.y - s), *T(o.x + s, o.y + s), fill=o.color,
                                    outline=GREEN if o is near else "", width=2)
        if len(self.trail) > 1:
            cv.create_line(*[c for p in self.trail for c in T(p[0], p[1])], fill="#ff9aa2")
        cv.create_line(*[c for p in pts for c in T(p[0], p[1])], fill=YELLOW, width=4)
        hx, hy = T(tip[0], tip[1])
        cv.create_oval(hx - 5, hy - 5, hx + 5, hy + 5, fill=RED, outline="#ffffff")
        cv.create_text(x + 6, y + 4, anchor="nw", text=L("มองจากบน (หน้า ↑)", "Top view (front ↑)"), font=FONT_S,
                       fill=GREY)

        # ---- มองจากข้าง ในระนาบแขน
        y2 = y + h1 + 6
        cv.create_rectangle(x, y2, x + w, y2 + h2, fill="#ffffff", outline=GREY)
        ox2, oy2 = x + k * 0.95, y2 + h2 - 14

        def S(r, z):
            return ox2 + r * k, oy2 - z * k
        cv.create_line(x + 4, oy2, x + w - 4, oy2, fill=GREY)
        cv.create_rectangle(*S(-0.45, 0.32), *S(0.35, 0.05), fill="#8a9a83", outline="")
        if near:                                    # วัตถุที่ถือ / เป้าหมาย / ใกล้มือสุด ที่ระยะจริงจากแกนฐาน
            r, s = math.hypot(near.x, near.y), near.size / 2
            cv.create_rectangle(*S(r - s, near.z + s), *S(r + s, near.z - s), fill=near.color, outline=GREEN, width=2)
        pl = fk_plane(self.q)
        cv.create_line(*[c for p in pl for c in S(*p)], fill=YELLOW, width=4)
        for p in pl[:3]:
            px, py = S(*p)
            cv.create_oval(px - 3, py - 3, px + 3, py + 3, fill=DARK, outline="")
        hx, hy = S(*pl[3])
        cv.create_line(hx, hy, hx, oy2, fill=RED, dash=(3, 3))
        cv.create_oval(hx - 5, hy - 5, hx + 5, hy + 5, fill=RED, outline="#ffffff")
        cv.create_text(x + 6, y2 + 4, anchor="nw", text=L("มองจากข้าง (แนวแขน)", "Side view (along the arm)"),
                       font=FONT_S, fill=GREY)

        # ---- ตัวเลข
        y3 = y2 + h2 + 6
        fb = L("หน้า", "front") if tip[0] >= 0 else L("หลัง", "back")
        lr = L("ซ้าย", "left") if tip[1] >= 0 else L("ขวา", "right")
        deg = math.degrees(tool_pitch(self.q))
        txt = L(f"มือ: {fb} {abs(tip[0]):.2f} · {lr} {abs(tip[1]):.2f} m\nสูงจากพื้น {tip[2]:.2f} m · มุมมือ {deg:.0f}°",
                f"Hand: {fb} {abs(tip[0]):.2f} · {lr} {abs(tip[1]):.2f} m\nHeight {tip[2]:.2f} m · jaw {deg:.0f}°")
        tid = cv.create_text(x + 6, y3 + 4, anchor="nw", text=txt, font=FONT_S, fill=DARK, width=w - 12, tags="pos_text")
        cv.tag_lower(cv.create_rectangle(x, y3, x + w, cv.bbox(tid)[3] + 4, fill="#ffffff", outline=GREY), tid)

    def draw(self, cv, W, H):
        pw = clamp(min(W * 0.27, (H - 120) / 1.45), 150, 290)     # ความกว้างจอบอกตำแหน่ง
        if self.view == "out":
            self.draw_outside(cv, W, H, pw)
        else:
            cv.create_rectangle(0, 0, W, H, fill="#dfe7ee", outline="")
            x, y, w, h = 12, 70, W - pw - 36, H - 70 - 134
            if self.view == "dual":
                h = (h - 8) / 2
                self.draw_robot_cam(cv, "mast", (x, y, w, h))
                self.draw_robot_cam(cv, "grip", (x, y + h + 8, w, h))
            else:
                self.draw_robot_cam(cv, self.view, (x, y, w, h))
        self.draw_position(cv, W - pw - 12, 38, pw)
        # แถบแรงบิด
        tq = gravity_torques(self.q, self.held.mass if self.held else 0.0)
        for i, (name, t, mx) in enumerate(zip(JOINT_NAMES[1:], tq, TORQUE[1:])):
            y = H - 120 + i * 26
            frac = clamp(abs(t) / mx, 0, 1.2)
            cv.create_text(20, y + 9, anchor="w", text=tr(name), font=FONT_S)
            cv.create_rectangle(110, y, 310, y + 18, outline=GREY)
            cv.create_rectangle(110, y, 110 + 200 * min(frac, 1), y + 18, outline="",
                                fill=GREEN if frac < 0.8 else (ORANGE if frac < 1 else RED))
            cv.create_text(316, y + 9, anchor="w", text=f"{abs(t):.0f}/{mx:g} N·m", font=FONT_S)
        if self.msg_t > 0:
            cv.create_text((W - pw) / 2, 52, text=self.msg, font=("Leelawadee UI", 13, "bold"), fill=DARK)
        extra = (tr(JOINT_NAMES[self.sel]) if self.mode == "joint" else
                 L(*AUTO_STEPS[self.phase or "turn"]) if self.plan else "")
        cv.create_text(W - 16, 14, anchor="ne", text=self.mode_name() + (f" · {extra}" if extra else ""), font=FONT_B,
                       fill=GREEN if self.plan else BLUE)


@menu(MENUS, "pick", "คีบวัตถุใส่ถัง (บังคับด้วยจอย)", "", inputs=[
    Inp("cam", "มุมกล้อง", 0, 0, 3, 1, choices=CAM_NAMES),
    Inp("level", "ด่าน", 0, 0, len(al.LEVEL_NAMES) - 1, 1, choices=al.LEVEL_NAMES),
    Inp("seed", "เลขสุ่ม (ด่านสุดท้าย)", 1, 1, 999, 1)])
def menu_pick(v):
    """ฉากสด 3 มิติ: คีบวัตถุใส่ถังตามด่านที่เลือก — เลือกมุมกล้องได้ มีโหมด Auto · ของหนักต้องยกในระยะใกล้"""
    s = PickScene()
    s.configure(v)
    return s


# ======================================================================== หน้าต่าง
class ArmApp(sc.SimApp):
    TITLE = "แบบจำลองแขนกลหุ่นยนต์ EOD"
    HEAD = "🦾 แขนกล EOD"
    MENUS = MENUS

    def __init__(self, state=None):
        st = dict(state or {})
        st.setdefault("menu", "pick")
        super().__init__(st)


EN = {
    "ด่าน": "Level", "เลขสุ่ม (ด่านสุดท้าย)": "Random number (last level)",
    "แบบจำลองแขนกลหุ่นยนต์ EOD": "EOD robot manipulator simulator", "🦾 แขนกล EOD": "🦾 EOD arm",
    "J1 ฐานหมุน": "J1 base yaw", "J2 ไหล่": "J2 shoulder", "J3 ศอก": "J3 elbow", "J4 ข้อมือ": "J4 wrist",
    "Forward Kinematics: มุมข้อต่อ → ตำแหน่งปลายแขน": "Forward kinematics: joint angles → tip position",
    "J1 ฐานหมุน (°)": "J1 base yaw (°)", "J2 ไหล่ (°)": "J2 shoulder (°)", "J3 ศอก (°)": "J3 elbow (°)",
    "J4 ข้อมือ (°)": "J4 wrist (°)",
    "ปลายมือคีบต่ำกว่าพื้น — ท่านี้ใช้จริงไม่ได้": "The gripper tip is below the ground — this pose is not usable",
    "Inverse Kinematics: ตำแหน่งที่ต้องการ → มุมข้อต่อ": "Inverse kinematics: target position → joint angles",
    "x ข้างหน้า (m)": "x forward (m)", "y ด้านซ้าย (m)": "y left (m)", "z ความสูง (m)": "z height (m)",
    "มุมมือคีบ φ (°)": "Gripper angle φ (°)",
    "θ1 = atan2(y, x) · w = ปลาย − L3 (cos φ, sin φ)": "θ1 = atan2(y, x) · w = tip − L3 (cos φ, sin φ)",
    "น้ำหนักยกได้ตามระยะเอื้อม (แรงบิดข้อต่อ)": "Payload vs reach (joint torque)", "ระยะเอื้อม (m)": "Reach (m)",
    "ความสูงปลายมือคีบ (m)": "Tip height (m)", "แรงบิดไหล่สูงสุด (N·m)": "Max shoulder torque (N·m)",
    "แรงบิดศอกสูงสุด (N·m)": "Max elbow torque (N·m)",
    "τ = g Σ m·d → น้ำหนักยกได้ = (τmax/g − Σ m·d) / d_ปลาย": "τ = g Σ m·d → payload = (τmax/g − Σ m·d) / d_tip",
    "เอื้อมไม่ถึงที่ความสูงนี้": "Out of reach at this height",
    "ยกของหนัก: ขับหุ่นยนต์เข้าใกล้ก่อน แล้วยกในระยะสั้น": "For heavy items: drive closer first, then lift at short reach",
    "คีบวัตถุใส่ถัง (บังคับด้วยจอย)": "Pick and place into the container (gamepad)",
    "มุมกล้อง": "Camera view", "ภายนอก (หมุนดูได้)": "Outside (orbit)", "กล้องมือคีบ": "Gripper camera",
    "กล้องเสาบนตัวหุ่น": "Mast camera", "2 กล้องพร้อมกัน": "Both cameras",
    "กล่องต้องสงสัย": "Suspicious box", "ท่อโลหะ": "Metal pipe", "ขวด": "Bottle", "กระเป๋าหนัก": "Heavy bag",
}
i18n.add(EN)


def main():
    sc.run(ArmApp)


if __name__ == "__main__":
    main()
