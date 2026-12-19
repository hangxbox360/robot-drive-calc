"""
mission_sim.py — ภารกิจสนามแบบแข่งขันของหุ่นยนต์ EOD (วันที่ 24–25 ของหลักสูตร: ภาคปฏิบัติ / การแข่งขัน)

ด่านทั้งหมดอยู่ใน mission_levels.py (รวมสุ่มสนามใหม่) · ด่านเต็มมี 5 ขั้น (จับเวลา + ให้คะแนน):
  1 ขับเข้าพื้นที่ (ระวังสิ่งกีดขวางและสัญญาณ)   2 ตรวจวัตถุด้วยกล้อง PTZ หาวัตถุต้องสงสัย
  3 คีบวัตถุต้องสงสัย ย้ายไปจุดทำลาย            4 ทำลายด้วย Disruptor ตามขั้นตอนความปลอดภัย
  5 ขับกลับจุดเริ่มต้น
ใช้ร่วมกับแบบจำลองเดิม:
  drive_sim3d  — ปุ่มขับแบบเดียวกัน: L1 ค้างเดินหน้า · R1 ถอย · ✕ เพิ่มความเร็ว 4 ระดับ · ○ หยุด · อนาล็อกซ้ายเลี้ยว
  comm_sim     — สัญญาณตามระยะ/สิ่งกีดขวาง (link, Failsafe) สัญญาณหลุด = หุ่นยนต์หยุดเอง
  arm_sim      — เอื้อมถึงไหม / ยกไหวไหม ที่ระยะนั้น (ik, payload_at_reach)
  firing_sim   — ขั้นตอน Key → ARM → FIRE (Procedure)
  power_sim    — แบตเตอรี่ LFP 8S1P ลดลงตามกำลังที่ใช้ (pack)
รัน:  python mission_sim.py
"""
import math
import random
import sys

import arm_sim
import comm_sim
import firing_sim
import i18n
import mission_levels as ml
import power_sim
import training_log
from drive_sim3d import SPEED_LEVELS
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, YELLOW, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

V_MAX = 2.0                   # m/s ที่ความเร็วระดับสูงสุด
TURN = 1.4                    # rad/s เลี้ยวสุด
ROBOT_R = 0.45                # รัศมีหุ่นยนต์ (m) ใช้ตรวจชน
P_IDLE, P_DRIVE = 75.0, 960.0  # W: กล้อง/คอมพิวเตอร์/วิทยุ และมอเตอร์ขับที่ความเร็วสูงสุด (ตารางกำลังไฟชุดฐาน)
P_ARM = 300.0                 # W ขณะใช้แขน
PAR_TIME = 300.0              # วินาที เวลามาตรฐาน (เร็วกว่านี้ได้โบนัส)
STAGES = list(ml.STAGE_NAMES.values())


# ======================================================================== ฟังก์ชันย่อย (ไม่มี UI)
def eod_drive(state, c):
    """ปุ่มขับแบบ EOD (เหมือน drive_sim3d): คืน (thr −1…1, เลี้ยว −1…1) และแก้ state['level'] / state['hold']
    L1 ค้าง = เดินหน้า, R1 ค้าง = ถอย, ปล่อย = หยุด · ✕ เพิ่มระดับ (สูงสุด 4) · ○ หยุดและกลับระดับ 1"""
    if "cross" in c.new and state["level"] < SPEED_LEVELS:
        state["level"] += 1
    if "circle" in c.new:
        state["level"], state["hold"] = 1, True
    if state["hold"] and not (c["L1"] or c["R1"]):
        state["hold"] = False
    k = state["level"] / SPEED_LEVELS
    if state["hold"] or c["L1"] == c["R1"]:
        thr = 0.0
    else:
        thr = k if c["L1"] else -k
    turn = 0.0 if state["hold"] else -c.lx
    return thr, turn


def ptz_dir(heading, pan, tilt):
    """ทิศกล้อง PTZ ในโลก: หัวรถ + pan (แนวนอน), tilt (ก้มลง = บวก)"""
    a = heading + pan
    return (math.cos(a) * math.cos(tilt), math.sin(a) * math.cos(tilt), -math.sin(tilt))


def ptz_offset(cam_pos, d, target):
    """มุม (องศา) ระหว่างแนวกล้องกับทิศไปยังเป้า และระยะทาง"""
    v = (target[0] - cam_pos[0], target[1] - cam_pos[1], target[2] - cam_pos[2])
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if n < 1e-9:
        return 0.0, 0.0
    cosang = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / n
    return math.degrees(math.acos(clamp(cosang, -1, 1))), n


def arm_can_pick(robot, obj_xy, mass):
    """แขนกลเอื้อมถึงวัตถุไหม (ต้องอยู่ข้างหน้า ระยะพอดี) และยกไหวไหม — ใช้ arm_sim
    คืน (ทำได้, เหตุผล)"""
    x, y, th = robot
    dx, dy = obj_xy[0] - x, obj_xy[1] - y
    fwd = dx * math.cos(th) + dy * math.sin(th)          # ระยะในแกนรถ (ฐานแขนอยู่กลางรถ)
    side = -dx * math.sin(th) + dy * math.cos(th)
    if fwd < 0.2:
        return False, "วัตถุไม่อยู่ข้างหน้า — หันหน้ารถเข้าหาวัตถุ"
    q = arm_sim.ik(fwd, side, 0.08, -math.pi / 2) or arm_sim.ik(fwd, side, 0.08, -math.pi / 4)
    if q is None:
        return False, "แขนเอื้อมไม่ถึง — ขับเข้าใกล้ (ระยะ 0.5–1.1 m)"
    lim = arm_sim.payload_at_reach(math.hypot(fwd, side), 0.3)
    if lim is not None and lim < mass:
        return False, "หนักเกินพิกัดที่ระยะนี้ — ขับเข้าใกล้อีก"
    return True, "คีบได้"


def score_of(m):
    """คะแนนรวม: ขั้นละ 200 · โบนัสเวลา · หักชน / สัญญาณหลุด / ระบุผิด / ผิดขั้นตอนยิง"""
    s = 200 * m["stages"]
    if m["stages"] == m.get("total", len(STAGES)):
        s += max(0, int(m.get("par", PAR_TIME) - m["time"]))
    s -= 20 * m["hits"] + 10 * m["trips"] + 50 * m["wrong"]
    s -= (100 - m["fire_score"]) * 2
    return max(0, s)


class MissionScene(Scene):
    """ภารกิจครบวงจร (ฉากสด)"""

    def __init__(self, v):
        self.app = None
        self.setup = None
        self.configure(v)

    def configure(self, v):
        setup = (int(v.get("layout", 0)), int(v.get("seed", 1)), v.get("noise", ml.NOISE_REF))
        if setup == self.setup:                 # ค่าเดิม (เช่นกลับมาที่เมนูนี้): เล่นต่อ
            return
        self.setup = setup
        self.level = ml.get_level(setup[0], setup[1])
        self.noise = setup[2] + self.level.jam
        self.reset()

    def reset(self):
        lv = self.level
        f = self.field = ml.MissionField(lv)
        self.objs = [{"xy": xy, "mass": lv.mass if i in lv.sus else 1.0, "sus": i in lv.sus, "seen": 0.0,
                      "known": False, "held": False, "placed": False, "gone": False} for i, xy in enumerate(lv.objs)]
        self.x, self.y = f.START
        self.th, self.v = 0.0, 0.0
        self.pan, self.tilt = 0.0, math.radians(15)
        self.drive = {"level": 1, "hold": False}
        self.stage = 0
        self.m = {"time": 0.0, "stages": 0, "hits": 0, "trips": 0, "wrong": 0, "fire_score": 100,
                  "total": len(lv.stages), "par": lv.par}
        self.proc = None
        self.fs = comm_sim.Failsafe(0.5)
        self.rng = random.Random(3 + self.setup[0])
        self.acc, self.cmd = 0.0, (0.0, 0.0)
        self.pack = power_sim.pack()
        self.wh = self.pack["wh"] * (1 - lv.battery)
        self.say(lv.hint, i18n.EN.get(lv.hint, lv.hint), 6)
        self.touching = False
        self.done = self.failed = False
        self.trail = []
        self.update_link()

    # ---------------------------------------------------------- ช่วย
    def say(self, th, en, t=3.5):
        self.msg, self.msg_t = L(th, en), t

    def update_link(self):
        self.lk = ml.field_link(self.field, (self.x, self.y), self.noise)

    @property
    def soc(self):
        return max(0.0, 1 - self.wh / self.pack["wh"])

    def cam_pos(self):
        return (self.x + 0.2 * math.cos(self.th), self.y + 0.2 * math.sin(self.th), 1.1)

    def device(self):
        app = self.app
        return "gamepad" if app is not None and app.pad_state is not None else "keyboard"

    def officer_confirm(self):
        if self.proc:
            self.proc.confirm_area("keyboard")

    def next_stage(self, th, en, t=3.5):
        self.stage += 1
        self.m["stages"] = self.stage
        self.say(th, en, t)
        if self.stage >= len(self.level.stages):
            self.finish()
        elif self.level.stages[self.stage] == "disrupt":
            self.proc = firing_sim.Procedure(0)

    def finish(self, failed=False):
        """จบด่าน: บันทึกผลการฝึก"""
        self.done, self.failed = True, failed
        self.v = 0.0
        training_log.record("mission", self.level.name, not failed, score_of(self.m), self.m["time"])

    def check_fail(self):
        """เงื่อนไขไม่ผ่าน: หมดเวลา / แบตหมด"""
        if self.level.limit and self.m["time"] >= self.level.limit:
            self.say("หมดเวลา — ไม่ผ่าน", "Time is up — failed", 10)
            self.finish(True)
        elif self.soc <= 0:
            self.say("แบตเตอรี่หมด — ไม่ผ่าน", "Battery empty — failed", 10)
            self.finish(True)

    # ---------------------------------------------------------- เฟรม
    def step(self, dt, c):
        if c.l2 > 0.6 and "square" in c.new:     # L2 ค้าง + □ = เริ่มด่านใหม่
            self.reset()
            return
        if self.done:
            return
        self.m["time"] += dt
        self.msg_t -= dt
        # คำสั่งผ่านลิงก์วิทยุ (เหมือน comm_sim): แพ็กเก็ตหายได้ หลุดนานเกิน = Fail-safe หยุด
        self.update_link()
        thr, turn = eod_drive(self.drive, c)
        self.acc += dt * 20
        got = False
        while self.acc >= 1:
            self.acc -= 1
            if self.lk["ok"] and self.rng.random() > self.lk["per"]:
                got, self.cmd = True, (thr, turn)
        was = self.fs.tripped
        alive = self.fs.update(dt, got, thr == 0.0 and abs(turn) < 0.1)
        if not self.fs.tripped:
            self._retro_said = False
        if self.fs.tripped and not was:
            self.m["trips"] += 1
            self.say("สัญญาณหลุด → Fail-safe หยุดหุ่นยนต์ (ถอยกลับไปที่สัญญาณดีแล้วปล่อยปุ่ม)",
                     "Signal lost → fail-safe stopped the robot (back up to good signal, then release)")
        fwd, tn = self.cmd if alive else (0.0, 0.0)
        if self.fs.tripped and self.fs.since > 2.0 and self.trail:
            self._retro(dt)                     # สัญญาณขาดนาน: ถอยกลับตามทางเดิมเอง (auto retro-traverse)
            return
        target_v = fwd * V_MAX
        self.v += (target_v - self.v) * min(1.0, dt * (4 if target_v else 10))   # ปล่อยปุ่ม = เบรก
        self.th += tn * TURN * dt
        nx, ny = self.x + self.v * math.cos(self.th) * dt, self.y + self.v * math.sin(self.th) * dt
        if self.field.blocked(nx, ny, pad=ROBOT_R) or self._hit_obj(nx, ny):
            if not self.touching:
                self.m["hits"] += 1
                self.say("ชน! −20 คะแนน", "Collision! −20 points")
            self.touching, self.v = True, 0.0
        else:
            # ยังแนบกำแพงอยู่ (ห่างไม่ถึง 0.15 m) = ยังเป็นการชนครั้งเดิม ไม่นับซ้ำ
            if self.touching and not (self.field.blocked(nx, ny, pad=ROBOT_R + 0.15) or self._hit_obj(nx, ny, 0.15)):
                self.touching = False
            self.x, self.y = nx, ny
            if not self.trail or math.dist(self.trail[-1], (nx, ny)) > 0.5:
                self.trail = (self.trail + [(nx, ny)])[-400:]
        # กล้อง PTZ: อนาล็อกขวา pan / tilt
        self.pan = clamp(self.pan - c.rx * 1.2 * dt, -math.radians(170), math.radians(170))
        self.tilt = clamp(self.tilt - c.ry * 0.8 * dt, math.radians(-10), math.radians(60))
        # พลังงาน (power_sim): กำลังขับ ∝ |ความเร็ว| + โหลดคงที่ + แขน
        p = P_IDLE + P_DRIVE * abs(self.v) / V_MAX + (P_ARM if any(o["held"] for o in self.objs) else 0.0)
        self.wh += p * dt / 3600 * 25           # เวลาเร่ง ×25 ให้เห็นแบตลดในภารกิจสั้น
        for o in self.objs:
            if o["held"]:
                o["xy"] = (self.x + 0.9 * math.cos(self.th), self.y + 0.9 * math.sin(self.th))
        getattr(self, f"_stage_{self.level.stages[self.stage]}")(dt, c)
        if not self.done:
            self.check_fail()

    def _retro(self, dt):
        """Retro-traverse: สัญญาณขาดเกิน 2 วินาที หุ่นยนต์ถอยกลับตามเส้นทางที่ผ่านมา 0.5 m/s จนสัญญาณกลับ"""
        if not getattr(self, "_retro_said", False):
            self._retro_said = True
            self.say("สัญญาณขาดนาน → หุ่นยนต์ถอยกลับตามทางเดิมเอง (Retro-traverse)",
                     "Signal lost too long → robot retraces its path (retro-traverse)")
        tx, ty = self.trail[-1]
        d = math.dist((tx, ty), (self.x, self.y))
        if d < 0.1:
            self.trail.pop()
            return
        step = min(d, 0.5 * dt)
        self.x += (tx - self.x) / d * step
        self.y += (ty - self.y) / d * step
        self.v = 0.0

    def _hit_obj(self, x, y, margin=0.0):
        return any(not o["held"] and not o["gone"] and math.dist(o["xy"], (x, y)) < ROBOT_R + 0.25 + margin
                   for o in self.objs)

    def _stage_enter(self, dt, c):
        """ขั้น 1: ขับเข้าพื้นที่ตรวจ"""
        z = self.field.ZONE
        if z[0] <= self.x <= z[2] and z[1] <= self.y <= z[3]:
            if "inspect" in self.level.stages:
                self.next_stage("ถึงพื้นที่ตรวจแล้ว ✔ — ใช้อนาล็อกขวาหันกล้อง PTZ ไปที่วัตถุทีละชิ้น",
                                "Search area reached ✔ — use the right stick to point the PTZ camera at each object")
            else:
                self.next_stage("ถึงกรอบส้มแล้ว ✔ — ขับกลับจุดเริ่มต้น", "Orange area reached ✔ — drive back to the start")

    def ptz_target(self):
        """วัตถุที่อยู่กลางภาพกล้อง PTZ (ภายใน 6° และไม่เกิน 14 m) หรือ None"""
        d = ptz_dir(self.th, self.pan, self.tilt)
        best = None
        for o in self.objs:
            if o["gone"]:
                continue
            ang, dist = ptz_offset(self.cam_pos(), d, (o["xy"][0], o["xy"][1], 0.15))
            if ang < 6 and dist < 14 and (best is None or dist < best[1]):
                best = (o, dist)
        return best[0] if best else None

    def _stage_inspect(self, dt, c):
        """ขั้น 2: เล็งกล้องค้างที่วัตถุ 1.5 วินาที = ตรวจแล้ว · เจอวัตถุต้องสงสัย = ผ่าน"""
        o = self.ptz_target()
        if o and not o["known"]:
            o["seen"] += dt
            if o["seen"] >= 1.5:
                o["known"] = True
                left = sum(x["sus"] and not x["known"] for x in self.objs)
                if o["sus"] and left:
                    self.say(f"พบวัตถุต้องสงสัย! เหลืออีก {left} ชิ้น", f"Suspicious object found! {left} more to find")
                elif o["sus"] and "pick" in self.level.stages:
                    self.next_stage("พบวัตถุต้องสงสัย! ✔ — ขับเข้าใกล้ หันหน้าเข้าหา แล้วกด △ เพื่อคีบ",
                                    "Suspicious object found! ✔ — drive close, face it, press △ to grip")
                elif o["sus"]:
                    self.next_stage("พบวัตถุต้องสงสัย! ✔ — กลับไปรายงานที่จุดเริ่มต้น",
                                    "Suspicious object found! ✔ — return to the start to report")
                else:
                    self.say("วัตถุนี้ปลอดภัย — ตรวจชิ้นอื่น", "This object is safe — check another")
        if "triangle" in c.new:
            self.m["wrong"] += 1
            self.say("ยังไม่ได้ระบุวัตถุด้วยกล้อง — ห้ามคีบมั่ว (−50)", "Object not identified with the camera — "
                                                                      "do not grab blindly (−50)")

    def _stage_pick(self, dt, c):
        """ขั้น 3: คีบวัตถุต้องสงสัย (arm_sim ตรวจระยะ/น้ำหนัก) แล้ววางที่จุดทำลาย"""
        if "triangle" not in c.new:
            return
        todo = [o for o in self.objs if o["sus"] and not o["placed"]]      # ถืออยู่ก่อน แล้วชิ้นที่ใกล้ที่สุด
        sus = min(todo, key=lambda o: (not o["held"], math.dist(o["xy"], (self.x, self.y))))
        if not sus["held"]:
            if abs(self.v) > 0.05:
                self.say("หยุดหุ่นยนต์ก่อนใช้แขน", "Stop the robot before using the arm")
                return
            ok, why = arm_can_pick((self.x, self.y, self.th), sus["xy"], sus["mass"])
            if ok:
                sus["held"] = True
                self.say("คีบแล้ว ✔ — ขับไปจุดทำลาย (วงแดง) แล้วกด △ วาง", "Gripped ✔ — drive to the disposal "
                                                                         "point (red ring), press △ to place")
            else:
                self.say(why, tr(why))
            return
        if math.dist(sus["xy"], self.field.PIT) < 1.6:
            n = sum(o["placed"] for o in self.objs)
            sus["held"], sus["placed"] = False, True
            sus["xy"] = (self.field.PIT[0], self.field.PIT[1] + 0.5 * n)
            if len(todo) > 1:
                self.say(f"วางแล้ว ✔ เหลืออีก {len(todo) - 1} ชิ้น", f"Placed ✔ {len(todo) - 1} more to move")
                return
            self.next_stage("วางที่จุดทำลายแล้ว ✔ — ถอยออกห่าง ≥ 3 m แล้วทำขั้นตอนยิง (□ ทดสอบ · O เจ้าหน้าที่ · "
                            "เล็ง PTZ · △ Key · L1+R1 ARM · R2 ค้าง FIRE)",
                            "Placed at the disposal point ✔ — back off ≥ 3 m, then do the firing procedure "
                            "(□ test · O officer · aim PTZ · △ key · L1+R1 ARM · hold R2 FIRE)")
        else:
            self.say("ยังไม่ถึงจุดทำลาย — ขับเข้าใกล้วงแดงอีก", "Not at the disposal point yet — get closer to the "
                                                               "red ring")

    def _stage_disrupt(self, dt, c):
        """ขั้น 4: ทำลายด้วย Disruptor ตามขั้นตอน firing_sim (หุ่นยนต์ต้องหยุด เล็งตรง อยู่ห่าง ≥ 3 m)"""
        p = self.proc
        dev = self.device()
        p.moving = abs(self.v) > 0.05
        p.link_ok = self.lk["ok"] and not self.fs.tripped
        o = self.ptz_target()
        far = math.dist((self.x, self.y), self.field.PIT) >= 3.0
        p.aim_ok = bool(o and o["sus"]) and far
        p.person = False
        if "square" in c.new:
            p.self_test()
        if "triangle" in c.new:
            p.key(not p.key_on)
        if c["L1"] and c["R1"] and ("L1" in c.new or "R1" in c.new):
            if not far:
                self.say("อยู่ใกล้เกินไป — ถอยออกให้ห่าง ≥ 3 m ก่อน ARM", "Too close — back off ≥ 3 m before ARM")
            p.arm(dev)
        if "circle" in c.new and p.state == "ARMED":
            p.disarm("ผู้ควบคุมสั่ง DISARM → SAFE")
        if p.fire(dt, c.r2 > 0.6, dev):
            for x in self.objs:
                x["gone"] = x["gone"] or x["sus"]
        p.update(dt)
        self.m["fire_score"] = p.score
        if p.fired and not p.key_on:
            self.next_stage("ทำลายสำเร็จ ✔ — ขับกลับจุดเริ่มต้น", "Neutralised ✔ — drive back to the start")

    def _stage_return(self, dt, c):
        """ขั้น 5: กลับจุดเริ่มต้น"""
        if math.dist((self.x, self.y), self.field.START) < 2.5:
            self.next_stage("ภารกิจสำเร็จ! ✔", "Mission complete! ✔", 10)

    # ---------------------------------------------------------- แสดงผล
    def lines(self):
        m, lv = self.m, self.level
        n, total = min(self.stage + 1, m["total"]), m["total"]
        name = tr(ml.STAGE_NAMES[lv.stages[n - 1]])
        out = [(tr(lv.name) + "  " + "★" * lv.stars, "h"), tr(lv.hint),
               (L(f"ขั้น {n}/{total}: {name} · เวลา {m['time']:.0f} s · คะแนน {score_of(m)}",
                  f"Stage {n}/{total}: {name} · time {m['time']:.0f} s · score {score_of(m)}"), "h")]
        if lv.limit:
            left = max(0.0, lv.limit - m["time"])
            out.append((L(f"เหลือเวลา {left:.0f} s", f"{left:.0f} s left"), "bad" if left < 30 else ()))
        if self.failed:
            out.append((L("ไม่ผ่าน ✘", "Failed ✘"), "bad"))
        elif self.done:
            out.append((L(f"ภารกิจสำเร็จ ✔ คะแนน {score_of(m)} · เวลา {m['time']:.0f} s",
                          f"Mission complete ✔ score {score_of(m)} · time {m['time']:.0f} s"), "ok"))
        lvl, _c = comm_sim.rssi_level(self.lk["rssi"])
        out += [L(f"ความเร็วระดับ {self.drive['level']}/{SPEED_LEVELS} · {abs(self.v):.1f} m/s",
                  f"Speed level {self.drive['level']}/{SPEED_LEVELS} · {abs(self.v):.1f} m/s"),
                (f"RSSI {self.lk['rssi']:.0f} dBm ({tr(lvl)}) · SNR {self.lk['snr']:.0f} dB",
                 "bad" if self.fs.tripped or self.lk["snr"] < 10 else ()),
                L(f"แบตเตอรี่ {self.soc:.0%} (LFP 8S1P {self.pack['wh']:,.0f} Wh)",
                  f"Battery {self.soc:.0%} (LFP 8S1P {self.pack['wh']:,.0f} Wh)"),
                L(f"ชน {m['hits']} · สัญญาณหลุด {m['trips']} · คีบมั่ว {m['wrong']}",
                  f"Collisions {m['hits']} · signal losses {m['trips']} · blind grabs {m['wrong']}")]
        if self.fs.tripped:
            out.append(("⛔ FAIL-SAFE", "bad"))
        if self.proc:
            p = self.proc
            out.append((L(f"ระบบยิง: {p.state} · คะแนนขั้นตอน {p.score}", f"Firing system: {p.state} · procedure "
                                                                       f"score {p.score}"),
                        "bad" if p.state == "ARMED" else ()))
            for _t, text, kind in p.log[-4:][::-1]:
                out.append(("  " + tr(text), {"bad": "bad", "ok": "ok"}.get(kind, ())))
        return out

    def help(self, app):
        return L("ขับ: L1 ค้าง = เดินหน้า · R1 = ถอย · ✕ เพิ่มความเร็ว (4 ระดับ) · ○ หยุด · อนาล็อกซ้าย = เลี้ยว · "
                 "อนาล็อกขวา = หันกล้อง PTZ · △ = คีบ/วาง · ขั้นยิง: □ ทดสอบ △ Key L1+R1 ARM R2 ค้าง FIRE · "
                 "เจ้าหน้าที่: ปุ่ม O · เริ่มใหม่: L2 ค้าง + □ หรือปุ่ม R · (คีย์บอร์ด Z/C ขับ, Space, B, A/D, I J K L, E, Q, G)",
                 "Drive: hold L1 = forward · R1 = reverse · ✕ speed up (4 levels) · ○ stop · left stick = steer · "
                 "right stick = PTZ camera · △ = grip/place · firing: □ test △ key L1+R1 ARM hold R2 FIRE · "
                 "officer: O key · restart: hold L2 + □ or the R key · (keyboard Z/C drive, Space, B, A/D, I J K L, E, Q, G)")

    def draw(self, cv, W, H):
        f = self.field
        mw = W * 0.62
        s = min((mw - 30) / f.W, (H - 120) / f.H)
        ox, oy = 16, 50

        def P(x, y):
            return ox + x * s, oy + (f.H - y) * s
        cv.create_rectangle(*P(0, f.H), *P(f.W, 0), fill="#c8d6b9", outline=DARK)
        z = f.ZONE
        cv.create_rectangle(*P(z[0], z[3]), *P(z[2], z[1]), outline=ORANGE, dash=(5, 3), width=2)
        cv.create_text(*P(z[0] + 0.5, z[3] - 0.5), anchor="nw", text=L("พื้นที่ตรวจ", "Search area"), font=FONT_S,
                       fill=ORANGE)
        for b in f.BUILDINGS:
            cv.create_rectangle(*P(b[0], b[3]), *P(b[2], b[1]), fill="#57606a", outline=DARK)
        for b in f.FENCES:
            cv.create_rectangle(*P(b[0], b[3]), *P(b[2], b[1]), fill="#b08968", outline=DARK)
        for (cx, cy), r in f.TREES:
            x, y = P(cx, cy)
            cv.create_oval(x - r * s, y - r * s, x + r * s, y + r * s, fill="#4a7c3a", outline="")
        sx, sy = P(*f.START)
        cv.create_oval(sx - 2.5 * s, sy - 2.5 * s, sx + 2.5 * s, sy + 2.5 * s, outline=BLUE, width=2)
        cv.create_text(sx, sy - 2.5 * s - 8, text=L("เริ่ม / OCU", "Start / OCU"), font=FONT_S, fill=BLUE)
        px, py = P(*f.PIT)
        cv.create_oval(px - 1.6 * s, py - 1.6 * s, px + 1.6 * s, py + 1.6 * s, outline=RED, width=2)
        cv.create_text(px - 1.6 * s - 4, py, anchor="e", text=L("จุดทำลาย", "Disposal"), font=FONT_S, fill=RED)
        for o in self.objs:
            if o["gone"]:
                x, y = P(*o["xy"])
                cv.create_text(x, y, text="💥", font=("Segoe UI Emoji", 14))
                continue
            x, y = P(*o["xy"])
            col = (RED if o["sus"] else GREEN) if o["known"] else "#8c959f"
            cv.create_rectangle(x - 5, y - 5, x + 5, y + 5, fill=col, outline="black")
            if o["seen"] > 0 and not o["known"]:
                cv.create_arc(x - 10, y - 10, x + 10, y + 10, start=90, extent=-360 * min(1, o["seen"] / 1.5),
                              style="arc", outline=BLUE, width=2)
        # หุ่นยนต์ + ทิศกล้อง
        x, y = P(self.x, self.y)
        a = -self.th
        pts = [(0.7, 0), (-0.5, 0.45), (-0.5, -0.45)]
        cv.create_polygon([c for u, w in pts for c in (x + (u * math.cos(a) - w * math.sin(a)) * s,
                                                        y + (u * math.sin(a) + w * math.cos(a)) * s)],
                          fill=RED if self.fs.tripped else ORANGE, outline="black", width=2)
        ca = -(self.th + self.pan)
        for da in (-0.25, 0.25):
            cv.create_line(x, y, x + 9 * s * math.cos(ca + da), y + 9 * s * math.sin(ca + da), fill=BLUE, dash=(3, 3))
        # แถบขั้นตอน
        by = oy + f.H * s + 14
        stages = [ml.STAGE_NAMES[k] for k in self.level.stages]
        bw = (mw - 30) / len(stages)
        for i, name in enumerate(stages):
            col = GREEN if i < self.stage else (ORANGE if i == self.stage else "#d0d7de")
            cv.create_rectangle(ox + i * bw, by, ox + (i + 1) * bw - 4, by + 30, fill=col, outline="")
            cv.create_text(ox + i * bw + bw / 2 - 2, by + 15, text=f"{i + 1}. " + tr(name), font=FONT_S,
                           fill="white" if i <= self.stage else DARK, width=bw - 8)
        self._draw_ptz(cv, mw + 10, 50, W - mw - 26, min(H * 0.45, (W - mw - 26) * 0.75))
        # HUD ขวาล่าง
        hx, hy = mw + 10, 70 + min(H * 0.45, (W - mw - 26) * 0.75)
        m = self.m
        rows = [(L(f"⏱ {m['time']:.0f} s", f"⏱ {m['time']:.0f} s"), DARK),
                (L(f"คะแนน {score_of(m)}", f"Score {score_of(m)}"), BLUE),
                (L(f"ความเร็ว {self.drive['level']}/{SPEED_LEVELS}", f"Speed {self.drive['level']}/{SPEED_LEVELS}"), DARK),
                (f"📶 {self.lk['rssi']:.0f} dBm", RED if self.fs.tripped else (GREEN if self.lk["snr"] > 15 else ORANGE)),
                (L(f"🔋 {self.soc:.0%}", f"🔋 {self.soc:.0%}"), GREEN if self.soc > 0.3 else RED)]
        if self.proc:
            rows.append((L(f"ระบบยิง {self.proc.state}", f"Firing {self.proc.state}"),
                         {"SAFE": GREEN, "ARMED": ORANGE, "LOCKOUT": RED}[self.proc.state]))
        for i, (t, col) in enumerate(rows):
            cv.create_text(hx + (i % 2) * (W - mw - 26) / 2, hy + (i // 2) * 30, anchor="nw", text=t, font=FONT_B,
                           fill=col)
        if self.proc:
            yb = hy + 3 * 30 + 6
            cv.create_rectangle(hx, yb, W - 16, yb + 36, fill=BLUE, outline="", tags="officer")
            cv.create_text((hx + W - 16) / 2, yb + 18, text=L("👮 เจ้าหน้าที่: ยืนยันพื้นที่ปลอดภัย (O)",
                                                               "👮 Officer: confirm area clear (O)"),
                           font=FONT_S, fill="white", tags="officer", width=W - 16 - hx - 8)
            cv.tag_bind("officer", "<Button-1>", lambda e: self.officer_confirm())
        if self.msg_t > 0:
            cv.create_text(ox + (mw - 30) / 2, oy + 16, text=self.msg, font=FONT_B, fill=DARK, width=mw - 60)
        if self.done:
            cv.create_text(ox + (mw - 30) / 2, oy + f.H * s / 2,
                           text=(L("ไม่ผ่าน ✘\nกด R เพื่อลองใหม่", "Failed ✘\npress R to retry") if self.failed else
                                 L(f"ภารกิจสำเร็จ ✔\nคะแนน {score_of(m)}", f"Mission complete ✔\nscore {score_of(m)}")),
                           font=("Leelawadee UI", 22, "bold"), fill=RED if self.failed else GREEN, justify="center")

    def _draw_ptz(self, main, X0, Y0, w, h):
        """ภาพกล้อง PTZ แบบ 3 มิติจากตัวหุ่นยนต์ (วาดใน Canvas ย่อย เพื่อให้ภาพถูกตัดขอบพอดีกรอบ)"""
        w, h = int(w), int(h)
        cv = getattr(self, "_ptz_cv", None)
        if cv is None or not cv.winfo_exists() or cv.master is not main:
            cv = self._ptz_cv = sc.tk.Canvas(main, highlightthickness=1, highlightbackground=DARK, bg="#9fb7c9")
        cv.configure(width=w, height=h)
        main.create_window(X0, Y0, window=cv, anchor="nw", width=w, height=h)
        cv.delete("all")
        x0 = y0 = 0
        d = ptz_dir(self.th, self.pan, self.tilt)
        e = self.cam_pos()
        dist = 4.0
        cam = sc.Cam3D(target=(e[0] + d[0] * dist, e[1] + d[1] * dist, e[2] + d[2] * dist),
                       yaw=self.th + self.pan, pitch=self.tilt, dist=dist, fov=50)
        cam.set_view(w, h)
        hz = cam.proj((e[0] + d[0] * 500, e[1] + d[1] * 500, 0.0))
        gy = clamp(hz[1], 0, h) if hz else 0
        cv.create_rectangle(0, gy, w, h, fill="#a8b99a", outline="")
        faces = []
        f = self.field
        for b in f.BUILDINGS:
            faces += sc.box_faces(b[0], b[2], b[1], b[3], 0, 3.0, "#6e7781")
        for b in f.FENCES:
            faces += sc.box_faces(b[0], b[2], b[1], b[3], 0, 0.8, "#b08968")
        for (tx, ty), rad in f.TREES:
            faces += sc.box_faces(tx - 0.2, tx + 0.2, ty - 0.2, ty + 0.2, 0, 2.0, "#7d5a3c")
            faces += sc.box_faces(tx - rad / 2, tx + rad / 2, ty - rad / 2, ty + rad / 2, 2.0, 4.0, "#4a7c3a")
        for o in self.objs:
            if o["gone"] or o["held"]:
                continue
            ox_, oy_ = o["xy"]
            col = (("#cf222e" if o["sus"] else "#2da44e") if o["known"] else "#8c959f")
            faces += sc.box_faces(ox_ - 0.2, ox_ + 0.2, oy_ - 0.15, oy_ + 0.15, 0, 0.3, col)
        px, py = f.PIT
        faces += [([(px - 1.6, py - 1.6, 0.01), (px + 1.6, py - 1.6, 0.01), (px + 1.6, py + 1.6, 0.01),
                    (px - 1.6, py + 1.6, 0.01)], "#e6a1a1", (0, 0, 1), None)]
        sc.draw_faces(cv, cam, faces)
        cx, cy = w / 2, h / 2
        tgt = self.ptz_target()
        col = YELLOW if tgt else "white"
        cv.create_rectangle(cx - 18, cy - 18, cx + 18, cy + 18, outline=col, width=2)
        cv.create_line(cx - 30, cy, cx - 18, cy, fill=col)
        cv.create_line(cx + 18, cy, cx + 30, cy, fill=col)
        cv.create_text(6, 4, anchor="nw", fill="white", font=FONT_S,
                       text=f"PTZ  pan {math.degrees(self.pan):+.0f}°  tilt {math.degrees(self.tilt):.0f}°")
        if tgt is not None:
            label = (L("ต้องสงสัย", "SUSPICIOUS") if tgt["sus"] else L("ปลอดภัย", "safe")) if tgt["known"] else \
                L(f"กำลังตรวจ {tgt['seen'] / 1.5:.0%}", f"Inspecting {tgt['seen'] / 1.5:.0%}")
            cv.create_text(cx, cy + 32, text=label, font=FONT_B, fill=YELLOW)
        if self.fs.tripped:
            cv.create_rectangle(0, 0, w, h, fill="#24292f", stipple="gray50", outline="")
            cv.create_text(cx, cy, text=L("สัญญาณขาด", "NO SIGNAL"), font=("Leelawadee UI", 16, "bold"), fill=RED)


# ======================================================================== เมนู
MENUS = []


@menu(MENUS, "mission", "ภารกิจสนาม: ขับเข้า · ตรวจ · คีบ · ทำลาย · กลับ", "วันที่ 24–25", inputs=[
    Inp("layout", "ด่าน", 0, 0, len(ml.LEVEL_NAMES) - 1, 1, choices=ml.LEVEL_NAMES),
    Inp("seed", "เลขสุ่มสนาม (ด่านสุดท้าย)", 1, 1, 999, 1),
    Inp("noise", "Noise floor (dBm)", -92, -105, -70, 1)])
def menu_mission(v):
    """ฉากสดของด่านที่เลือก จับเวลาและให้คะแนน"""
    return MissionScene(v)


@menu(MENUS, "levels", "รายชื่อด่านและความยาก", "")
def menu_levels(v):
    """ทุกด่าน: ความยาก ขั้นตอน และข้อควรรู้"""
    lines = []
    for n, lv in zip(ml.LEVEL_NAMES, ml.LEVELS):
        lines += [(f"{tr(n)}  {'★' * lv.stars}", "h"), "  " + tr(lv.hint)]

    def draw(cv, W, H, k):
        sc.bar_chart(cv, 30, 90, W - 60, H - 140, [(tr(n), lv.stars) for n, lv in zip(ml.LEVEL_NAMES, ml.LEVELS)],
                     "★", k, [GREEN, BLUE, ORANGE, PURPLE, RED], L("ความยากของแต่ละด่าน", "Difficulty of each level"))
    return View(lines, draw, 1.0)


@menu(MENUS, "rules", "กติกาและคะแนน", "วันที่ 24–25")
def menu_rules(v):
    """สรุปกติกา ขั้นตอน และการคิดคะแนน"""
    lines = [("คะแนน: ผ่านขั้นละ 200 · ครบทุกขั้นได้โบนัสเวลา (300 − วินาทีที่ใช้)", "h"),
             "หัก: ชน −20 · สัญญาณหลุด (Fail-safe) −10 · คีบโดยยังไม่ระบุวัตถุ −50",
             "ขั้นตอนยิง: คะแนนขั้นตอน (เต็ม 100) ที่หายไป × 2",
             "1. ขับเข้าพื้นที่ตรวจ (กรอบสีส้ม) — ระวังอาคารบังสัญญาณ",
             "2. หันกล้อง PTZ ค้างที่วัตถุ 1.5 วินาที จนรู้ว่าชิ้นไหนต้องสงสัย",
             "3. หยุดรถ หันหน้าเข้าหา ระยะ 0.5–1.1 m กด △ คีบ แล้วไปวางที่จุดทำลาย",
             "4. ถอยห่าง ≥ 3 m · □ ทดสอบ · O เจ้าหน้าที่ยืนยัน · เล็ง PTZ · △ Key · L1+R1 ARM · R2 ค้าง FIRE · △ ปิด Key",
             "5. ขับกลับวงสีน้ำเงิน (จุดเริ่ม / OCU)"]

    def draw(cv, W, H, k):
        sc.bar_chart(cv, 60, 110, W - 120, 200, [(f"{i + 1}. " + tr(n), 200) for i, n in enumerate(STAGES)],
                     L("คะแนน", "pts"), k, [BLUE, PURPLE, ORANGE, RED, GREEN], L("คะแนนแต่ละขั้น", "Points per stage"))
    return View(lines, draw, 1.2)


# ======================================================================== หน้าต่าง
class MissionApp(sc.SimApp):
    TITLE = "ภารกิจสนามหุ่นยนต์ EOD (แบบแข่งขัน)"
    HEAD = "🏁 ภารกิจสนาม EOD"
    MENUS = MENUS

    def __init__(self, state=None):
        super().__init__(state)
        self.bind("<KeyPress-o>", lambda e: self._officer(), add="+")
        self.bind("<KeyPress-r>", self._restart_level, add="+")

    def _restart_level(self, e):
        """ปุ่ม R = เริ่มด่านใหม่ (ไม่ใช่ตอนพิมพ์ในช่องกรอก)"""
        if self.scene is not None and not isinstance(e.widget, (sc.tk.Entry, sc.ttk.Entry)):
            self.scene.reset()

    def _officer(self):
        if self.scene is not None and hasattr(self.scene, "officer_confirm"):
            self.scene.officer_confirm()

    def recalc(self):
        super().recalc()
        if self.scene is not None:
            self.scene.app = self


EN = {
    "ด่าน": "Level", "เลขสุ่มสนาม (ด่านสุดท้าย)": "Random field number (last level)",
    "รายชื่อด่านและความยาก": "Level list and difficulty",
    "ภารกิจสนามหุ่นยนต์ EOD (แบบแข่งขัน)": "EOD robot field mission (competition)", "🏁 ภารกิจสนาม EOD": "🏁 EOD mission",
    "ขับเข้าพื้นที่": "Drive in", "ตรวจด้วยกล้อง PTZ": "Inspect with PTZ", "คีบไปจุดทำลาย": "Carry to disposal",
    "ทำลาย (Disruptor)": "Disrupt", "กลับจุดเริ่มต้น": "Return to start", "สนาม A": "Field A", "สนาม B": "Field B",
    "สนาม C": "Field C", "สนาม": "Field",
    "วัตถุไม่อยู่ข้างหน้า — หันหน้ารถเข้าหาวัตถุ": "The object is not in front — turn the robot to face it",
    "แขนเอื้อมไม่ถึง — ขับเข้าใกล้ (ระยะ 0.5–1.1 m)": "Out of the arm's reach — drive closer (0.5–1.1 m)",
    "หนักเกินพิกัดที่ระยะนี้ — ขับเข้าใกล้อีก": "Too heavy at this reach — drive closer",
    "คีบได้": "Can grip",
    "ภารกิจสนาม: ขับเข้า · ตรวจ · คีบ · ทำลาย · กลับ": "Field mission: drive · inspect · grip · disrupt · return",
    "วันที่ 24–25": "days 24–25", "กติกาและคะแนน": "Rules and scoring",
    "คะแนน: ผ่านขั้นละ 200 · ครบทุกขั้นได้โบนัสเวลา (300 − วินาทีที่ใช้)":
        "Scoring: 200 per stage · time bonus when all stages are done (300 − seconds used)",
    "หัก: ชน −20 · สัญญาณหลุด (Fail-safe) −10 · คีบโดยยังไม่ระบุวัตถุ −50":
        "Penalties: collision −20 · signal loss (fail-safe) −10 · grabbing before identifying −50",
    "ขั้นตอนยิง: คะแนนขั้นตอน (เต็ม 100) ที่หายไป × 2": "Firing procedure: points lost from its 100-point score × 2",
    "1. ขับเข้าพื้นที่ตรวจ (กรอบสีส้ม) — ระวังอาคารบังสัญญาณ":
        "1. Drive into the search area (orange frame) — buildings block the signal",
    "2. หันกล้อง PTZ ค้างที่วัตถุ 1.5 วินาที จนรู้ว่าชิ้นไหนต้องสงสัย":
        "2. Hold the PTZ camera on each object for 1.5 s to find the suspicious one",
    "3. หยุดรถ หันหน้าเข้าหา ระยะ 0.5–1.1 m กด △ คีบ แล้วไปวางที่จุดทำลาย":
        "3. Stop, face it at 0.5–1.1 m, press △ to grip, then place it at the disposal point",
    "4. ถอยห่าง ≥ 3 m · □ ทดสอบ · O เจ้าหน้าที่ยืนยัน · เล็ง PTZ · △ Key · L1+R1 ARM · R2 ค้าง FIRE · △ ปิด Key":
        "4. Back off ≥ 3 m · □ test · O officer confirms · aim PTZ · △ key · L1+R1 ARM · hold R2 FIRE · △ key off",
    "5. ขับกลับวงสีน้ำเงิน (จุดเริ่ม / OCU)": "5. Drive back to the blue ring (start / OCU)",
}
i18n.add(EN)


def main():
    sc.run(MissionApp)


if __name__ == "__main__":
    main()
