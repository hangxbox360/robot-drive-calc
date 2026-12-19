"""
drone_levels.py — ด่านฝึกบินโดรนสำหรับงาน EOD (ไม่มีหน้าจอ) ใช้โดย drone_sim.py

  LEVELS      ข้อมูลด่าน เพิ่มด่าน = เพิ่ม DroneLevel(...) หนึ่งรายการ
  Flight      ติดตามงานของด่าน (ลอยนิ่ง / สำรวจ / ตรวจด้วยกล้อง / ลงจอด / ซุ้ม) คะแนน และเงื่อนไขไม่ผ่าน
  Autopilot   บินด่านเองด้วยอนาล็อกชุดเดียวกับผู้ใช้: ชุดทดสอบใช้พิสูจน์ว่าทุกด่านเล่นจบได้
              และหน้าออกแบบโดรนใช้ทดสอบแบบที่ออกแบบ
"""
import math
import random
from dataclasses import dataclass

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

# อาคาร = (x0, x1, y0, y1, สูง) · ซุ้ม = (x, y, z, ทิศ, ขนาดช่อง)
TOWN = ((8, 12, 4, 9, 6.0), (14, 18, -10, -5, 10.0), (-12, -7, -9, -4, 4.0), (20, 26, 2, 7, 12.0))
GATES = ((6.0, 0.0, 2.0, 0.0, 2.0), (16.0, 0.0, 3.0, 0.0, 2.0), (22.0, -6.0, 4.0, -math.pi / 2, 2.0),
         (10.0, -12.0, 3.0, math.pi, 2.2), (-2.0, -8.0, 2.5, math.pi * 0.75, 2.2))
CAM_RANGE = 12.0                                 # กล้องเห็นรายละเอียดได้ไกลสุด (m)
CAM_ANGLE = math.radians(10)                     # วัตถุต้องอยู่ใกล้กลางภาพ
CAM_HOLD = 1.5                                   # เล็งค้าง (s)
SURVEY_R = 2.0                                   # รัศมีจุดสำรวจ (m)


@dataclass(frozen=True)
class DroneLevel:
    name: str
    hint: str
    buildings: tuple = ()
    gates: tuple = ()
    ordered: bool = False                        # ซุ้มและจุดสำรวจต้องผ่านตามลำดับ
    hover: tuple = ()                            # (x, y, z, รัศมี, วินาที)
    survey: tuple = ()                           # (x, y, สูงต่ำสุด, สูงสุด)
    targets: tuple = ()                          # (x, y, z, ต้องสงสัยหรือไม่) ตรวจด้วยกล้อง
    pads: tuple = ()                             # (x, y) ลงจอดที่จุดนี้
    nofly: tuple = ()                            # (x, y, รัศมี) ห้ามเข้าทุกความสูง
    standoff: float = 3.0                        # เข้าใกล้วัตถุที่ต้องตรวจกว่านี้ = หักคะแนน (m)
    wind: tuple = (0.6, 0.25)
    gust: float = 0.0                            # ลมกระโชก ± m/s
    gps: bool = True                             # False = เหลือแต่โหมด A และไม่มี RTH
    battery: float = 100.0
    limit: float = 0.0                           # เวลาจำกัด (s) 0 = ไม่จำกัด
    par: float = 120.0
    stars: int = 1


LEVELS = [
    DroneLevel("บินอิสระ", "ฝึกตามใจ ไม่จับเวลา ไม่บันทึกผล มีซุ้มให้ลอด 5 ซุ้ม",
               (TOWN[0], TOWN[1], TOWN[2], (20, 26, 2, 7, 14.0)), GATES, stars=0),
    DroneLevel("ลอยนิ่ง", "ค้างในวงกลมฟ้าให้ครบเวลา 3 จุด แล้วกลับมาลงจอดที่ H",
               hover=((0, 0, 3, 1.0, 4), (6, 0, 3, 1.0, 4), (6, 6, 5, 1.0, 4)), stars=1),
    DroneLevel("ลอดซุ้มตามลำดับ", "ซุ้ม 1 → 5 ตามเลข แล้วกลับมาลงจอดที่ H", TOWN, GATES, ordered=True, stars=2),
    DroneLevel("สำรวจพื้นที่แบบตาราง", "บินผ่านจุดสำรวจ 9 จุดที่ความสูง 8–15 m เพื่อทำแผนที่ก่อนส่งหุ่นยนต์",
               TOWN[:1], survey=tuple((x, y, 8, 15) for x in (6, 14, 22) for y in (-8, 0, 8)), par=150, stars=2),
    DroneLevel("ค้นหาวัตถุต้องสงสัย", "ใช้กล้องตรวจวัตถุให้ครบ 6 ชิ้น อยู่ห่างอย่างน้อย 3 m", TOWN[:2],
               targets=((6, -6, 0.2, False), (13, 1, 0.2, False), (20, -2, 0.2, True), (4, 8, 0.2, False),
                        (16, 8, 0.2, False), (24, -9, 0.2, False)), par=200, stars=2),
    DroneLevel("ตรวจหลังคา", "วัตถุอยู่บนหลังคา 3 หลัง สูงไม่เท่ากัน", TOWN,
               targets=((10, 6, 6.2, False), (16, -7, 10.2, True), (-9, -6, 4.2, False)), par=150, stars=2),
    DroneLevel("ตรวจหน้าต่างอาคาร", "วัตถุอยู่ที่หน้าต่าง ต้องเล็งจากด้านหน้า อาคารบังกล้องได้",
               ((10, 16, -4, 4, 12.0), (22, 27, -14, -8, 9.0)),
               targets=((9.9, 0, 8.0, False), (13, 4.1, 5.0, True), (21.9, -11, 4.0, False)), par=160, stars=3),
    DroneLevel("ลาดตระเวนเส้นทาง", "นำหน้าหุ่นยนต์ไปตามถนน 1 → 5 แล้วตรวจวัตถุข้างทาง", ((14, 20, 5, 10, 7.0),),
               ordered=True, survey=((8, 0, 4, 12), (16, 1, 4, 12), (24, 3, 4, 12), (30, 8, 4, 12), (36, 8, 4, 12)),
               targets=((20, -2, 0.2, False), (33, 11, 0.2, True)), par=170, stars=3),
    DroneLevel("เขตห้ามบิน", "วงแดงห้ามเข้าทุกความสูง เข้าแล้วหักคะแนน", TOWN[:1], nofly=((14, -3, 4.0), (22, 6, 4.0)),
               targets=((22, -5, 0.2, False), (28, 2, 0.2, True), (14, 12, 0.2, False)), par=180, stars=3),
    DroneLevel("ลมแรง", "ลม 8 m/s กระโชก ±3 m/s ค้างในวงให้ได้ แล้วตรวจวัตถุ",
               hover=((8, 0, 4, 1.2, 5), (14, 6, 6, 1.2, 5)), targets=((20, 0, 0.2, True),),
               wind=(7.0, 3.9), gust=3.0, par=150, stars=3),
    DroneLevel("GPS ถูกรบกวน", "เหลือแต่โหมด A ปล่อยอนาล็อกแล้วไม่เบรก ต้องสวนลมเอง ไม่มี RTH",
               hover=((6, 0, 3, 2.0, 3),), targets=((14, 3, 0.2, True), (12, -6, 0.2, False)), gps=False,
               par=180, stars=4),
    DroneLevel("วาง Repeater บนหลังคา", "ลงจอดบนหลังคาทั้งสองหลังเพื่อวางตัวขยายสัญญาณให้หุ่นยนต์ แล้วกลับ H",
               TOWN, pads=((10, 6.5), (16, -7.5)), par=150, stars=3),
    DroneLevel("แบตเตอรี่เหลือน้อย", "เริ่มที่ 17% เหลือ 10% จะกลับเอง เลือกเส้นทางให้สั้น", TOWN[:2],
               targets=((8, -4, 0.2, False), (15, 1, 0.2, True), (12, 12, 0.2, False)), battery=17, par=100, stars=4),
    DroneLevel("แข่งกับเวลา", "ลอดซุ้มครบและตรวจวัตถุ 1 ชิ้นภายใน 90 วินาที", TOWN, GATES,
               targets=((26, -4, 0.2, True),), limit=90, par=90, stars=4),
    DroneLevel("ภารกิจรวม", "สำรวจ → ตรวจ → วาง Repeater ในลม มีเขตห้ามบิน", TOWN, survey=((6, -4, 6, 15), (24, -12, 6, 15)),
               targets=((20, -2, 0.2, False), (30, 4, 0.2, True), (14, 12, 0.2, False), (-9, -6, 4.2, False)),
               pads=((10, 6.5),), nofly=((8, -14, 4.0),), wind=(4.0, -2.0), gust=1.5, par=260, stars=5),
]
RANDOM_NAME = "สุ่มพื้นที่ใหม่"
LEVEL_NAMES = [f"{i}. {lv.name}" for i, lv in enumerate(LEVELS)] + [f"{len(LEVELS)}. {RANDOM_NAME}"]


def random_level(seed):
    """พื้นที่สุ่ม (เลขเดิม = พื้นที่เดิม): อาคาร 3–5 หลัง วัตถุ 4 ชิ้น จุดสำรวจ 2 จุด"""
    rng = random.Random(int(seed))
    blocks = []
    while len(blocks) < rng.randint(3, 5):
        x, y = rng.uniform(5, 28), rng.uniform(-15, 10)
        b = (round(x, 1), round(x + rng.uniform(3, 6), 1), round(y, 1), round(y + rng.uniform(3, 6), 1),
             float(rng.randint(3, 12)))
        if all(b[0] > o[1] + 4 or b[1] < o[0] - 4 or b[2] > o[3] + 4 or b[3] < o[2] - 4 for o in blocks):
            blocks.append(b)
        elif rng.random() < 0.02:                # แน่นเกินไป: เริ่มวางใหม่
            blocks = []
    spots = []                                   # 4 จุดแรก = วัตถุ, 2 จุดหลัง = จุดสำรวจ (ต้องไม่ชนอาคาร)
    while len(spots) < 6:
        p = (round(rng.uniform(5, 32), 1), round(rng.uniform(-16, 16), 1))
        gap = 1 if len(spots) < 4 else 2
        if (all(not (b[0] - gap <= p[0] <= b[1] + gap and b[2] - gap <= p[1] <= b[3] + gap) for b in blocks)
                and all(math.dist(p, q) > 6 for q in spots)):
            spots.append(p)
    bad = rng.randrange(4)
    ang = rng.uniform(0, 2 * math.pi)
    w = rng.uniform(0, 6)
    return DroneLevel(RANDOM_NAME, "พื้นที่ใหม่ทุกเลขสุ่ม เลขเดิมได้พื้นที่เดิม", tuple(blocks),
                      targets=tuple((*p, 0.2, i == bad) for i, p in enumerate(spots[:4])),
                      survey=tuple((*p, 5, 18) for p in spots[4:]),
                      wind=(round(w * math.cos(ang), 1), round(w * math.sin(ang), 1)), gust=round(w / 3, 1),
                      par=220, stars=3)


def get_level(index, seed=1):
    return LEVELS[index] if index < len(LEVELS) else random_level(seed)


# ======================================================================== ติดตามงานของด่าน
def blocked(p, q, buildings):
    """มีอาคารบังเส้นตรง p → q หรือไม่ (ตัดกับกล่องแบบ slab)"""
    for x0, x1, y0, y1, h in buildings:
        t0, t1 = 0.0, 1.0
        for a, b, lo, hi in ((p[0], q[0], x0, x1), (p[1], q[1], y0, y1), (p[2], q[2], 0.0, h)):
            if abs(b - a) < 1e-9:
                if not lo < a < hi:
                    break
                continue
            u, v = sorted(((lo - a) / (b - a), (hi - a) / (b - a)))
            t0, t1 = max(t0, u), min(t1, v)
            if t0 >= t1:
                break
        else:
            return True
    return False


def camera_error(d, target):
    """(ระยะ, มุมที่วัตถุห่างจากกลางภาพกล้อง)"""
    v = (target[0] - d.x, target[1] - d.y, target[2] - d.z)
    r = math.sqrt(sum(c * c for c in v)) or 1e-9
    f = (math.cos(d.gimbal) * math.cos(d.yaw), math.cos(d.gimbal) * math.sin(d.yaw), math.sin(d.gimbal))
    return r, math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(v, f)) / r)))


class Flight:
    """สถานะการเล่นหนึ่งรอบ · tasks = รายการ {kind, i, data, done, t}"""

    def __init__(self, level):
        self.level = level
        self.tasks = [{"kind": k, "i": i, "data": x, "done": False, "t": 0.0}
                      for k in ("survey", "hover", "targets", "pads") for i, x in enumerate(getattr(level, k))]
        self.gates = 0                           # ซุ้มที่ผ่านแล้ว
        self.time = 0.0
        self.faults = 0                          # เข้าเขตห้ามบิน / ใกล้วัตถุเกินไป
        self.inside = set()                      # เขตที่อยู่ข้างในตอนนี้ (หักครั้งเดียวต่อการเข้า)
        self.done = self.failed = False

    @property
    def free(self):
        return self.level.stars == 0

    def count(self):
        """(งานที่เสร็จ, งานทั้งหมด) ไม่รวมการกลับมาลงจอด"""
        return sum(t["done"] for t in self.tasks) + self.gates, len(self.tasks) + len(self.level.gates)

    def all_tasks_done(self):
        n, total = self.count()
        return n == total

    def points(self):
        s = 100 * self.count()[0] - 30 * self.faults
        if self.done and not self.failed:
            s += 100 + max(0, int(self.level.par - self.time))
        return max(0, s)

    def next_in_order(self, kind):
        return next((t for t in self.tasks if t["kind"] == kind and not t["done"]), None)

    def step(self, dt, d, world):
        """คืนข้อความ [(ไทย, อังกฤษ, ดีหรือไม่)]"""
        if self.free or self.done:
            return []
        out = []
        if self.time or d.armed:
            self.time += dt                      # เริ่มจับเวลาเมื่อติดเครื่อง
        self.gates = len(world.passed)
        for t in self.tasks:
            if t["done"]:
                continue
            if getattr(self, "_" + t["kind"])(dt, t, d, world):
                t["done"] = True
                n, total = self.count()
                out.append((*self._done_text(t), True))
                if n == total:
                    out.append(("ครบทุกงานแล้ว — กลับมาลงจอดที่ H", "All tasks done — land back at H", True))
        out += self._faults(d)
        if d.crashed:
            self.done = self.failed = True
        elif self.level.limit and self.time >= self.level.limit:
            self.done = self.failed = True
            out.append(("หมดเวลา — ไม่ผ่าน", "Time is up — failed", False))
        elif d.landed and d.battery <= 5 and not (self.all_tasks_done() and d.dist_home < 1.5):
            self.done = self.failed = True
            out.append(("แบตเตอรี่หมดก่อนจบงาน — ไม่ผ่าน", "Battery empty before finishing — failed", False))
        elif self.all_tasks_done() and d.landed and d.dist_home < 1.5:
            self.done = True
            out.append((f"ผ่านด่าน ✔ คะแนน {self.points()}", f"Level complete ✔ score {self.points()}", True))
        return out

    # ---- เงื่อนไขของงานแต่ละแบบ: คืน True เมื่อเสร็จ
    def _survey(self, dt, t, d, world):
        x, y, lo, hi = t["data"]
        if self.level.ordered and self.next_in_order("survey") is not t:
            return False
        return math.hypot(d.x - x, d.y - y) <= SURVEY_R and lo <= d.z <= hi

    def _hover(self, dt, t, d, world):
        x, y, z, r, sec = t["data"]
        t["t"] = t["t"] + dt if math.dist((d.x, d.y, d.z), (x, y, z)) <= r else 0.0
        return t["t"] >= sec

    def _targets(self, dt, t, d, world):
        r, ang = camera_error(d, t["data"])
        seen = (not d.landed and r <= CAM_RANGE and ang <= CAM_ANGLE
                and not blocked((d.x, d.y, d.z), t["data"], world.buildings))
        t["t"] = t["t"] + dt if seen else 0.0
        return t["t"] >= CAM_HOLD

    def _pads(self, dt, t, d, world):
        x, y = t["data"]
        return d.landed and math.hypot(d.x - x, d.y - y) <= 1.2 and d.z > 0

    def _done_text(self, t):
        i = t["i"] + 1
        if t["kind"] == "targets":
            return ((f"วัตถุ {i}: ต้องสงสัย! แจ้งพิกัดให้ชุด EOD", f"Object {i}: suspicious! Report its position")
                    if t["data"][3] else (f"วัตถุ {i}: ปกติ ✔", f"Object {i}: clear ✔"))
        return {"survey": (f"สำรวจจุด {i} แล้ว ✔", f"Survey point {i} done ✔"),
                "hover": (f"ลอยนิ่งจุด {i} ครบเวลา ✔", f"Hover point {i} done ✔"),
                "pads": (f"วาง Repeater จุด {i} แล้ว ✔", f"Repeater {i} placed ✔")}[t["kind"]]

    def _faults(self, d):
        now = {("nofly", i) for i, (x, y, r) in enumerate(self.level.nofly) if math.hypot(d.x - x, d.y - y) < r}
        now |= {("near", i) for i, t in enumerate(self.level.targets)
                if math.dist((d.x, d.y, d.z), t[:3]) < self.level.standoff}
        new, self.inside = now - self.inside, now
        self.faults += len(new)
        return [("เข้าเขตห้ามบิน −30", "Entered a no-fly zone −30", False) if k == "nofly" else
                (f"ใกล้วัตถุเกินไป −30 (ต้องห่าง {self.level.standoff:g} m)",
                 f"Too close to the object −30 (keep {self.level.standoff:g} m)", False) for k, _i in sorted(new)]


# ======================================================================== บินอัตโนมัติ
class Autopilot:
    """แปลงงานของด่านเป็นจุดบิน แล้วคืนค่าอนาล็อก (thr, yaw, pitch, roll) ทีละเฟรม"""

    def __init__(self, level, drone, world):
        self.level, self.d, self.w = level, drone, world
        self.safe = max([b[4] for b in level.buildings] + [5.0]) + 2.5
        self.path = []                           # จุดบิน: (x, y, z, หันหัว, กล้อง, วินาทีที่ค้าง) หรือ "land"
        self.wait = 0.0
        here = (drone.x, drone.y)
        for job in self._jobs():
            here = self._plan(here, job)
        self._cruise(here, drone.home)
        self.path.append("land")

    def _jobs(self):
        lv = self.level
        jobs = [("gate", g) for g in lv.gates]
        jobs += [("survey", s) for s in lv.survey] + [("hover", h) for h in lv.hover]
        rest = [("target", t) for t in lv.targets]
        here = jobs[-1][1][:2] if jobs else self.d.home
        while rest:                              # วัตถุ: ไปชิ้นที่ใกล้ที่สุดก่อน
            j = min(rest, key=lambda k: math.dist(here, k[1][:2]))
            rest.remove(j)
            jobs.append(j)
            here = j[1][:2]
        return jobs + [("pad", p) for p in lv.pads]

    def _cruise(self, a, b):
        """ไต่ขึ้นความสูงปลอดภัย → อ้อมเขตห้ามบิน → เหนือจุดหมาย"""
        self.path.append((*a, self.safe, None, None, 0))
        p = a
        for x, y, r in sorted(self.level.nofly, key=lambda z: math.dist(a, z[:2])):
            vx, vy = b[0] - p[0], b[1] - p[1]
            n = math.hypot(vx, vy) or 1.0
            t = max(0.0, min(1.0, ((x - p[0]) * vx + (y - p[1]) * vy) / n ** 2))
            cx, cy = p[0] + vx * t - x, p[1] + vy * t - y
            off = math.hypot(cx, cy)
            if off < r + 1.5:                    # ดันจุดที่ใกล้ที่สุดออกนอกวง
                ux, uy = (cx / off, cy / off) if off > 0.1 else (-vy / n, vx / n)
                p = (x + ux * (r + 3), y + uy * (r + 3))
                self.path.append((*p, self.safe, None, None, 0))
        self.path.append((*b, self.safe, None, None, 0))

    def _plan(self, here, job):
        kind, x = job
        if kind == "gate":
            gx, gy, gz, yaw, _s = x
            a = (gx - 2.5 * math.cos(yaw), gy - 2.5 * math.sin(yaw))
            b = (gx + 2.5 * math.cos(yaw), gy + 2.5 * math.sin(yaw))
            if blocked((*here, 2.0), (*a, 2.0), self.level.buildings) or math.dist(here, a) > 12:
                self._cruise(here, a)
            self.path += [(*a, gz, None, None, 0), (*b, gz, None, None, 0)]
            return b
        if kind == "survey":
            p, z = x[:2], (x[2] + x[3]) / 2
        elif kind == "hover":
            p, z = x[:2], x[2]
        elif kind == "pad":
            self._cruise(here, x)
            self.path.append("land")
            return x
        else:
            p, z, yaw, gim = self._viewpoint(x, here)
            self._cruise(here, p)
            self.path.append((*p, z, yaw, gim, CAM_HOLD + 1.0))
            return p
        self._cruise(here, p)
        self.path.append((*p, z, None, None, x[4] + 1.0 if kind == "hover" else 0.3))
        return p

    def _viewpoint(self, t, here):
        """จุดมองวัตถุที่ใกล้ที่สุด: ห่างพอ ไม่มีอะไรบัง ไม่อยู่ในอาคารหรือเขตห้ามบิน"""
        best = None
        for k in range(24):
            a = 2 * math.pi * k / 24
            for r in (self.level.standoff + 2.0, self.level.standoff + 3.5):
                p = (t[0] + r * math.cos(a), t[1] + r * math.sin(a))
                z = t[2] + 2.5
                clear = all(not (b[0] - 1.5 < p[0] < b[1] + 1.5 and b[2] - 1.5 < p[1] < b[3] + 1.5 and z < b[4] + 1)
                            for b in self.level.buildings)
                clear = clear and all(math.dist(p, n[:2]) > n[2] + 1.5 for n in self.level.nofly)
                clear = clear and all(math.dist((*p, z), o[:3]) > self.level.standoff + 0.7 for o in self.level.targets)
                if clear and not blocked((*p, z), t[:3], self.level.buildings):
                    cost = math.dist(here, p)
                    if best is None or cost < best[0]:
                        best = (cost, p, z, a + math.pi, -math.atan2(2.5, r))
        if best is None:
            raise ValueError(f"ไม่มีจุดมองวัตถุ {t}")
        return best[1:]

    def sticks(self, dt):
        """ค่าอนาล็อกของเฟรมนี้ (ใช้ได้ทั้งโหมด P/S และ A)"""
        d = self.d
        if not self.path or d.crashed:
            return 0.0, 0.0, 0.0, 0.0
        goal = self.path[0]
        if goal == "land":
            if d.landed:
                self.path.pop(0)
                return 0.0, 0.0, 0.0, 0.0
            x, y, z, yaw, gim, hold = *self._land_xy, -1.0, None, None, 0
        else:
            x, y, z, yaw, gim, hold = goal
            self._land_xy = (x, y)
        if d.landed:
            if not d.armed and not d.arm():
                return 0.0, 0.0, 0.0, 0.0
            return 0.8, 0.0, 0.0, 0.0
        if gim is not None:
            d.gimbal = gim
        ex, ey, ez = x - d.x, y - d.y, z - d.z
        dist = math.hypot(ex, ey)
        if goal != "land" and dist < 0.5 and abs(ez) < 0.4 and d.speed < 1.0:
            self.wait += dt
            if self.wait >= hold:
                self.path.pop(0)
                self.wait = 0.0
        m = d.modes[d.mode]
        v = min(m["v"], 0.9 * dist)
        vx, vy = (ex / dist * v, ey / dist * v) if dist > 1e-6 else (0.0, 0.0)
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        if d.mode == "A":                        # สั่งมุมเอียง: เร่งเข้าหาความเร็วที่ต้องการ + สวนลม
            wx, wy = self.w.wind
            ax = 1.8 * (vx - d.vx) + d.drag * (d.vx - wx)
            ay = 1.8 * (vy - d.vy) + d.drag * (d.vy - wy)
            fwd, right = math.atan2(ax * c + ay * s, 9.81) / m["tilt"], math.atan2(ax * s - ay * c, 9.81) / m["tilt"]
        else:
            fwd, right = (vx * c + vy * s) / m["v"], (vx * s - vy * c) / m["v"]
        if goal == "land":
            thr = -0.35 if dist < 0.6 else 0.0
        else:
            thr = 1.5 * ez / (m["up"] if ez > 0 else m["down"])
        e = (yaw - d.yaw + math.pi) % (2 * math.pi) - math.pi if yaw is not None else 0.0

        def lim(a):
            return max(-1.0, min(1.0, a))
        return lim(thr), lim(2.0 * e), lim(fwd), lim(right)


def fly(level, drone, world, dt=1 / 60, t_max=600.0):
    """ให้ระบบบินเองจนจบด่าน คืน Flight (ใช้ในชุดทดสอบและหน้าออกแบบโดรน)"""
    run = Flight(level)
    pilot = Autopilot(level, drone, world)
    while not run.done and run.time < t_max:
        p0 = (drone.x, drone.y, drone.z)
        if not pilot.path and drone.landed or (not drone.armed and not drone.arm()):
            break
        drone.step(dt, *pilot.sticks(dt), world)
        world.check_gates(p0, (drone.x, drone.y, drone.z))
        run.step(dt, drone, world)
    if not run.done:
        run.done = run.failed = True
    return run


i18n.add({
    "บินอิสระ": "Free flight", "ฝึกตามใจ ไม่จับเวลา ไม่บันทึกผล มีซุ้มให้ลอด 5 ซุ้ม":
        "Practise freely: no timer, no record, 5 gates to fly through",
    "ลอยนิ่ง": "Hovering", "ค้างในวงกลมฟ้าให้ครบเวลา 3 จุด แล้วกลับมาลงจอดที่ H":
        "Hold inside the blue circle at 3 points, then land back at H",
    "ลอดซุ้มตามลำดับ": "Gates in order", "ซุ้ม 1 → 5 ตามเลข แล้วกลับมาลงจอดที่ H": "Gates 1 → 5 in order, then land at H",
    "สำรวจพื้นที่แบบตาราง": "Grid survey",
    "บินผ่านจุดสำรวจ 9 จุดที่ความสูง 8–15 m เพื่อทำแผนที่ก่อนส่งหุ่นยนต์":
        "Fly over 9 survey points at 8–15 m to map the area before the robot goes in",
    "ค้นหาวัตถุต้องสงสัย": "Find the suspicious object",
    "ใช้กล้องตรวจวัตถุให้ครบ 6 ชิ้น อยู่ห่างอย่างน้อย 3 m": "Inspect all 6 objects with the camera from at least 3 m",
    "ตรวจหลังคา": "Roof inspection", "วัตถุอยู่บนหลังคา 3 หลัง สูงไม่เท่ากัน": "Objects on 3 roofs of different heights",
    "ตรวจหน้าต่างอาคาร": "Window inspection",
    "วัตถุอยู่ที่หน้าต่าง ต้องเล็งจากด้านหน้า อาคารบังกล้องได้":
        "Objects at windows: aim from the front, buildings block the camera",
    "ลาดตระเวนเส้นทาง": "Route reconnaissance",
    "นำหน้าหุ่นยนต์ไปตามถนน 1 → 5 แล้วตรวจวัตถุข้างทาง":
        "Lead the robot along the road 1 → 5, then inspect the roadside objects",
    "เขตห้ามบิน": "No-fly zones", "วงแดงห้ามเข้าทุกความสูง เข้าแล้วหักคะแนน":
        "Red circles are closed at every height. Entering costs points",
    "ลมแรง": "Strong wind", "ลม 8 m/s กระโชก ±3 m/s ค้างในวงให้ได้ แล้วตรวจวัตถุ":
        "8 m/s wind with ±3 m/s gusts: hold inside the circles, then inspect",
    "GPS ถูกรบกวน": "GPS jammed", "เหลือแต่โหมด A ปล่อยอนาล็อกแล้วไม่เบรก ต้องสวนลมเอง ไม่มี RTH":
        "Only mode A: no braking when sticks are released, correct for wind yourself, no RTH",
    "วาง Repeater บนหลังคา": "Place repeaters on roofs",
    "ลงจอดบนหลังคาทั้งสองหลังเพื่อวางตัวขยายสัญญาณให้หุ่นยนต์ แล้วกลับ H":
        "Land on both roofs to place radio repeaters for the robot, then return to H",
    "แบตเตอรี่เหลือน้อย": "Low battery", "เริ่มที่ 17% เหลือ 10% จะกลับเอง เลือกเส้นทางให้สั้น":
        "Starts at 17% and returns by itself at 10%: choose a short route",
    "แข่งกับเวลา": "Against the clock", "ลอดซุ้มครบและตรวจวัตถุ 1 ชิ้นภายใน 90 วินาที":
        "All gates and 1 object within 90 seconds",
    "ภารกิจรวม": "Combined mission", "สำรวจ → ตรวจ → วาง Repeater ในลม มีเขตห้ามบิน":
        "Survey → inspect → place a repeater, with wind and a no-fly zone",
    "สุ่มพื้นที่ใหม่": "Random area", "พื้นที่ใหม่ทุกเลขสุ่ม เลขเดิมได้พื้นที่เดิม":
        "A new area for each seed. The same seed gives the same area",
})
