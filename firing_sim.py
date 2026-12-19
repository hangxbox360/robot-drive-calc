"""
firing_sim.py — ฝึกขั้นตอนความปลอดภัยของระบบจุดยิงปืนยิงน้ำแรงดันสูง (Disruptor) ของหุ่นยนต์ EOD
(สไลด์หลักสูตร หน้า 78–82 "หลักการทำงานของระบบจุดยิง")

ระดับ "ขั้นตอนการปฏิบัติ" เท่านั้น: ภาพเป็นผังกล่องตามสไลด์ (POWER IN · KEY SWITCH · WIRELESS SAFETY ·
ARM · FIRE · CIRCUIT PROTECTION) ไม่มีรายละเอียดการออกแบบวงจรจุดระเบิดจริง

ลำดับที่ถูกต้อง
  1 ทดสอบระบบ (Self-test)  2 เจ้าหน้าที่ความปลอดภัยยืนยันพื้นที่ปลอดภัย (คนที่สอง)  3 หยุดหุ่นยนต์ + เล็งเป้า
  4 เปิด Key switch  5 ARM (กด L1 + R1 พร้อมกัน)  6 FIRE (กด R2 ค้าง 1 วินาที ภายในเวลา ARM)
  7 กลับสู่ SAFE แล้วปิด Key switch
Interlock: ขาดเงื่อนไขใดก็ ARM / FIRE ไม่ได้ และบอกเหตุผล · สัญญาณหลุด = ตัดกลับ SAFE ทันที
· ARM ค้างเกินเวลา = กลับ SAFE เอง · หลักสองคน: ผู้ยืนยันพื้นที่ต้องใช้อุปกรณ์คนละชิ้นกับผู้ควบคุม
รัน:  python firing_sim.py
"""
import math
import sys

import i18n
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, YELLOW, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

ARM_WINDOW = 30.0          # ARM ได้นานสุดกี่วินาที แล้วกลับ SAFE เอง
FIRE_HOLD = 1.0            # ต้องกด FIRE ค้างกี่วินาที (กันกดพลาด)
SCENARIOS = ["ปกติ", "มีคนเข้ามาในพื้นที่", "สัญญาณหลุดระหว่าง ARM", "วงจร ARM ลัดวงจร (ตรวจพบตอนทดสอบ)",
             "หุ่นยนต์ยังเคลื่อนที่"]
BLOCKS = ["POWER IN", "KEY SWITCH", "WIRELESS SAFETY", "ARM CIRCUIT", "FIRE CIRCUIT", "CIRCUIT PROTECTION"]
STEPS = ["ทดสอบระบบ (Self-test)", "ยืนยันพื้นที่ปลอดภัย (เจ้าหน้าที่คนที่สอง)", "หยุดหุ่นยนต์และเล็งเป้า",
         "เปิด Key switch", "ARM", "FIRE", "กลับ SAFE และปิด Key switch"]


# ======================================================================== ขั้นตอน (ไม่มี UI)
class Procedure:
    """สถานะของระบบจุดยิง: SAFE → ARMED → FIRED / LOCKOUT · ทุกคำสั่งตรวจ interlock และบันทึกเหตุผล"""

    def __init__(self, scenario=0):
        self.scenario = scenario
        self.state = "SAFE"
        self.t = 0.0
        self.tested = False
        self.key_on = False
        self.officer = None              # อุปกรณ์ที่ใช้ยืนยันพื้นที่ (เช่น "keyboard")
        self.link_ok = True
        self.moving = scenario == 4
        self.aim_ok = False
        self.person = scenario == 1      # มีคนในพื้นที่
        self.arm_t = 0.0
        self.hold = 0.0
        self.fired = False
        self.done = False
        self.errors = 0
        self.violations = 0
        self.log = []
        self.say("เริ่มฝึก: สถานะ SAFE", "info")

    # ---------------------------------------------------------- บันทึก
    def say(self, text, kind="info"):
        self.log.append((self.t, text, kind))
        self.log = self.log[-60:]

    def mistake(self, text, severe=False):
        if severe:
            self.violations += 1
        else:
            self.errors += 1
        self.say(text, "bad")

    @property
    def score(self):
        return max(0, 100 - 10 * self.errors - 30 * self.violations)

    # ---------------------------------------------------------- เงื่อนไข
    def arm_blockers(self, device):
        """เงื่อนไขที่ยังไม่ครบสำหรับการ ARM (ว่าง = ARM ได้)"""
        r = []
        if self.state == "LOCKOUT":
            r.append("ระบบถูกล็อก: พบความผิดปกติของวงจร ต้องส่งซ่อม")
        if not self.tested:
            r.append("ยังไม่ได้ทดสอบระบบ (Self-test)")
        if not self.key_on:
            r.append("Key switch ยังปิดอยู่")
        if self.officer is None:
            r.append("เจ้าหน้าที่ความปลอดภัยยังไม่ยืนยันพื้นที่")
        elif self.officer == device:
            r.append("หลักสองคน: ผู้ยืนยันพื้นที่ต้องเป็นอีกคน (คนละอุปกรณ์กับผู้ควบคุม)")
        if self.person:
            r.append("มีคนอยู่ในพื้นที่อันตราย")
        if not self.link_ok:
            r.append("สัญญาณสื่อสารขาด")
        if self.moving:
            r.append("หุ่นยนต์ยังเคลื่อนที่ — ต้องหยุดก่อน")
        if not self.aim_ok:
            r.append("ยังไม่ได้เล็งตรงเป้า")
        return r

    # ---------------------------------------------------------- คำสั่ง
    def self_test(self):
        """ทดสอบระบบ: ตรวจสถานะทุกกล่อง (sense) — ถ้าพบวงจร ARM ลัดวงจร = ล็อกระบบ ห้ามใช้งาน"""
        if self.key_on:
            self.mistake("ทดสอบระบบต้องทำตอน Key switch ปิด")
            return None
        report = {b: "ok" for b in BLOCKS}
        if self.scenario == 3:
            report["ARM CIRCUIT"] = "fault"
            self.state = "LOCKOUT"
            self.say("ทดสอบพบ: วงจร ARM ค้าง/ลัดวงจร → ล็อกระบบ ห้ามใช้งาน (ป้องกันการจุดเอง)", "bad")
        else:
            self.tested = True
            self.say("ทดสอบระบบผ่าน ✔ ทุกวงจรปกติ", "ok")
        return report

    def confirm_area(self, device):
        """เจ้าหน้าที่ความปลอดภัย (คนที่สอง) ยืนยันว่าพื้นที่ปลอดภัย"""
        if self.person:
            self.mistake("ยืนยันพื้นที่ทั้งที่ยังมีคนอยู่ — ฝ่าฝืนความปลอดภัย", severe=True)
            return False
        self.officer = device
        self.say("เจ้าหน้าที่ยืนยัน: พื้นที่ปลอดภัย ✔", "ok")
        return True

    def warn_person(self):
        """แจ้งเตือนให้คนออกจากพื้นที่"""
        if self.person:
            self.person = False
            self.officer = None
            self.say("แจ้งเตือนแล้ว คนออกจากพื้นที่ — ต้องยืนยันพื้นที่ใหม่", "info")

    def stop_robot(self):
        if self.moving:
            self.moving = False
            self.say("หยุดหุ่นยนต์แล้ว (เบรก)", "ok")

    def key(self, on):
        """เปิด/ปิด Key switch"""
        if on == self.key_on:
            return
        if on and not self.tested:
            self.mistake("เปิด Key switch ก่อนทดสอบระบบ — ผิดลำดับ")
            return
        if not on and self.state == "ARMED":
            self.disarm("ปิด Key switch ระหว่าง ARM → กลับ SAFE")
        self.key_on = on
        self.say("Key switch: เปิด" if on else "Key switch: ปิด", "info")
        if not on and self.fired and self.state == "SAFE":
            self.done = True
            self.say("จบขั้นตอนครบถูกต้อง ✔", "ok")

    def arm(self, device):
        """ARM (ผู้ควบคุมกดปุ่มคู่) — ตรวจ interlock ทั้งหมดก่อน"""
        if self.state == "ARMED":
            return True
        why = self.arm_blockers(device)
        if why:
            for w in why:
                self.say("ARM ไม่ได้: " + w, "bad")
            self.errors += 1
            return False
        self.state, self.arm_t, self.hold = "ARMED", 0.0, 0.0
        self.say(f"ARMED — ต้อง FIRE ภายใน {ARM_WINDOW:.0f} วินาที", "warn")
        return True

    def disarm(self, why="DISARM → SAFE"):
        if self.state == "ARMED":
            self.state = "SAFE"
            self.hold = 0.0
            self.say(why, "info")

    def fire(self, dt, holding, device):
        """FIRE: ต้อง ARMED และกดค้าง FIRE_HOLD วินาที ระหว่างนั้นเงื่อนไขต้องยังครบ"""
        if not holding:
            self.hold = 0.0
            self.need_release = False
            return False
        if getattr(self, "need_release", False):     # ยิงแล้ว ต้องปล่อยปุ่มก่อน (ไม่นับเป็นความผิด)
            return False
        if self.state != "ARMED":
            if self.hold == 0.0:
                self.mistake("กด FIRE แต่ยังไม่ ARM — ไม่ยิง")
            self.hold = 1e-9
            return False
        why = self.arm_blockers(device)
        if why:
            self.disarm("เงื่อนไขไม่ครบระหว่าง ARM (" + why[0] + ") → SAFE")
            return False
        self.hold += dt
        if self.hold >= FIRE_HOLD:
            self.state, self.fired, self.hold, self.need_release = "SAFE", True, 0.0, True
            self.say("FIRE ✔ — ระบบกลับ SAFE เอง · ปิด Key switch เพื่อจบขั้นตอน", "ok")
            return True
        return False

    def update(self, dt):
        """เวลาเดิน: ARM เกินเวลา = SAFE · สัญญาณหลุดระหว่าง ARM = ตัดกลับ SAFE ทันที"""
        self.t += dt
        if self.state == "ARMED":
            self.arm_t += dt
            if self.scenario == 2 and self.arm_t > 3.0 and self.link_ok:
                self.link_ok = False
                self.say("สัญญาณสื่อสารหลุด!", "bad")
            if not self.link_ok:
                self.disarm("สัญญาณหลุดระหว่าง ARM → ตัดวงจรกลับ SAFE ทันที (Fail-safe)")
            elif self.arm_t > ARM_WINDOW:
                self.disarm(f"ARM เกิน {ARM_WINDOW:.0f} วินาที → กลับ SAFE เอง")
        elif self.scenario == 2 and not self.link_ok and self.t > 0 and self.state == "SAFE":
            # สัญญาณกลับมาเองหลังหลุด 4 วินาที
            self._lost = getattr(self, "_lost", 0.0) + dt
            if self._lost > 4.0:
                self.link_ok, self._lost = True, 0.0
                self.say("สัญญาณกลับมาแล้ว — เริ่ม ARM ใหม่ได้", "info")

    def step_status(self):
        """สถานะของแต่ละขั้น (ใช้แสดงรายการตรวจ)"""
        return [self.tested, self.officer is not None and not self.person, not self.moving and self.aim_ok,
                self.key_on or self.fired, self.state == "ARMED" or self.fired, self.fired, self.done]


# ======================================================================== ฉาก
class FiringScene(Scene):
    """ฝึกขั้นตอนจุดยิงด้วยจอย (ผู้ควบคุม) + คีย์บอร์ด/เมาส์ (เจ้าหน้าที่ความปลอดภัยคนที่สอง)"""

    def __init__(self, v):
        self.app = None
        self.configure(v)

    def configure(self, v):
        self.scenario = int(v.get("sc", 0))
        self.reset()

    def reset(self):
        self.p = Procedure(self.scenario)
        self.aim = [0.0, 0.0]
        self.target = (0.35, -0.2)
        self.robot_x = 0.0
        self.report = None
        self.officer_req = False
        self.person_x = 0.55

    def device(self):
        """ผู้ควบคุมใช้จอย (ถ้าต่ออยู่) · ไม่มีจอย = คีย์บอร์ดเครื่องเดียวกัน (ฝึกคนเดียว ไม่ผ่านหลักสองคน)"""
        app = self.app
        return "gamepad" if app is not None and app.pad_state is not None else "keyboard"

    def officer_confirm(self):
        """เรียกจากปุ่ม O บนคีย์บอร์ด หรือคลิกปุ่มบนจอ (เจ้าหน้าที่คนที่สอง)"""
        self.p.confirm_area("keyboard")

    def step(self, dt, c):
        p = self.p
        dev = self.device()
        if "square" in c.new:
            self.report = p.self_test()
        if "triangle" in c.new:
            p.key(not p.key_on)
        if "circle" in c.new:
            if p.state == "ARMED":
                p.disarm("ผู้ควบคุมสั่ง DISARM → SAFE")
            elif p.moving:
                p.stop_robot()
        if "cross" in c.new:
            p.warn_person()
        if c["L1"] and c["R1"] and ("L1" in c.new or "R1" in c.new):
            p.arm(dev)
        elif ("R1" in c.new and not c["L1"]) or ("L1" in c.new and not c["R1"]):
            pass                                   # กดข้างเดียว = ไม่ ARM (ต้องกดพร้อมกัน)
        p.fire(dt, c.r2 > 0.6, dev)
        # เล็งด้วยอนาล็อกขวา (กล้อง/ปากกระบอก) — หุ่นยนต์ที่ยังเคลื่อนที่ทำให้ภาพส่าย
        sway = 0.04 * math.sin(p.t * 3) if p.moving else 0.0
        self.aim[0] = clamp(self.aim[0] + c.rx * 0.5 * dt, -1, 1)
        self.aim[1] = clamp(self.aim[1] - c.ry * 0.5 * dt, -1, 1)
        if p.moving:
            self.robot_x += 0.05 * dt
        p.aim_ok = math.dist((self.aim[0] + sway, self.aim[1]), self.target) < 0.08
        if self.scenario == 1 and p.person:
            self.person_x = 0.55 + 0.1 * math.sin(p.t)
        p.update(dt)

    def lines(self):
        p = self.p
        st = {"SAFE": ("SAFE", GREEN), "ARMED": ("ARMED", ORANGE), "LOCKOUT": ("LOCKOUT", RED)}[p.state][0]
        out = [(L(f"สถานะ: {st} · คะแนน {p.score} · ผิดลำดับ {p.errors} · ฝ่าฝืนความปลอดภัย {p.violations}",
                  f"State: {st} · score {p.score} · out-of-order {p.errors} · safety violations {p.violations}"), "h")]
        if p.state == "ARMED":
            out.append((L(f"เหลือเวลา ARM {max(0, ARM_WINDOW - p.arm_t):.0f} s", f"ARM time left "
                                                                             f"{max(0, ARM_WINDOW - p.arm_t):.0f} s"),
                        "bad"))
        if self.device() == "keyboard":
            out.append(("ไม่มีจอย: ผู้ควบคุมกับเจ้าหน้าที่ใช้คีย์บอร์ดเดียวกัน → ARM ไม่ได้ตามหลักสองคน "
                        "(ต่อจอยให้ผู้ควบคุม)", "bad"))
        for t, text, kind in p.log[-12:][::-1]:
            out.append((f"{t:5.1f}s  " + tr(text), {"bad": "bad", "ok": "ok"}.get(kind, ())))
        return out

    def help(self, app):
        return L("ผู้ควบคุม (จอย): □ ทดสอบระบบ · △ Key switch · อนาล็อกขวา เล็ง · L1 + R1 พร้อมกัน = ARM · "
                 "R2 ค้าง 1 วินาที = FIRE · ○ DISARM / หยุดหุ่นยนต์ · ✕ แจ้งเตือนคนออกจากพื้นที่ · "
                 "เจ้าหน้าที่ความปลอดภัย (คีย์บอร์ด/เมาส์): ปุ่ม O หรือคลิกปุ่มบนจอ = ยืนยันพื้นที่ปลอดภัย",
                 "Operator (gamepad): □ self-test · △ key switch · right stick aims · L1 + R1 together = ARM · "
                 "hold R2 for 1 s = FIRE · ○ DISARM / stop robot · ✕ warn people out · "
                 "Safety officer (keyboard/mouse): O key or the on-screen button = confirm the area is clear")

    def draw(self, cv, W, H):
        p = self.p
        # ---------------- ผังกล่อง (ตามสไลด์)
        x0, y0 = 30, 60
        bw, bh = min(150, (W - 80) / 5 - 14), 46
        lit = {"POWER IN": True, "KEY SWITCH": p.key_on, "WIRELESS SAFETY": p.link_ok and p.key_on,
               "ARM CIRCUIT": p.state == "ARMED", "FIRE CIRCUIT": p.state == "ARMED" and p.hold > 0,
               "CIRCUIT PROTECTION": True}
        fault = {b: (self.report or {}).get(b) == "fault" for b in BLOCKS}
        if not p.link_ok:
            fault["WIRELESS SAFETY"] = True
        chain = BLOCKS[:5]
        for i, b in enumerate(chain):
            x = x0 + i * (bw + 14)
            col = RED if fault[b] else (ORANGE if lit[b] and b in ("ARM CIRCUIT", "FIRE CIRCUIT") else
                                        (GREEN if lit[b] else "#d0d7de"))
            cv.create_rectangle(x, y0, x + bw, y0 + bh, fill=col, outline=DARK, width=2)
            cv.create_text(x + bw / 2, y0 + bh / 2, text=b, font=FONT_S, fill="white" if col != "#d0d7de" else DARK,
                           width=bw - 6, justify="center")
            if i:
                cv.create_line(x - 14, y0 + bh / 2, x, y0 + bh / 2, arrow="last", width=2,
                               fill=GREEN if lit[chain[i - 1]] else GREY)
        xp = x0 + 3 * (bw + 14)
        cv.create_rectangle(xp, y0 + bh + 18, xp + 2 * bw + 14, y0 + bh + 52, fill="#ddf4ff", outline=DARK)
        cv.create_text(xp + bw + 7, y0 + bh + 35, text="CIRCUIT PROTECTION · SENSE", font=FONT_S)
        for i in (3, 4):
            x = x0 + i * (bw + 14) + bw / 2
            cv.create_line(x, y0 + bh, x, y0 + bh + 18, fill=BLUE, dash=(2, 2))
        state_col = {"SAFE": GREEN, "ARMED": ORANGE, "LOCKOUT": RED}[p.state]
        cv.create_text(x0, y0 + bh + 34, anchor="w", text=p.state, font=("Leelawadee UI", 22, "bold"), fill=state_col)
        if p.state == "ARMED":
            frac = clamp(1 - p.arm_t / ARM_WINDOW, 0, 1)
            cv.create_rectangle(x0 + 130, y0 + bh + 26, x0 + 130 + 120 * frac, y0 + bh + 42, fill=ORANGE, outline="")
            cv.create_rectangle(x0 + 130, y0 + bh + 26, x0 + 250, y0 + bh + 42, outline=DARK)
        if p.hold > 1e-6 and p.state == "ARMED":
            cv.create_text(x0 + 270, y0 + bh + 34, anchor="w", text=f"FIRE {p.hold / FIRE_HOLD:.0%}", font=FONT_B, fill=RED)
        # ---------------- รายการตรวจ
        ys = y0 + bh + 80
        cv.create_text(x0, ys, anchor="w", text=L("ขั้นตอน", "Checklist"), font=FONT_B)
        for i, (name, ok) in enumerate(zip(STEPS, p.step_status())):
            cv.create_text(x0, ys + 24 + i * 22, anchor="w", text=("✔ " if ok else "○ ") + f"{i + 1}. " + tr(name),
                           font=FONT_S, fill=GREEN if ok else DARK)
        # ---------------- ภาพกล้องเล็ง
        vx, vy = max(x0 + 340, W * 0.42), ys - 10
        vw, vh = W - vx - 30, H - vy - 120
        cv.create_rectangle(vx, vy, vx + vw, vy + vh, fill="#2d333b", outline=DARK)
        cv.create_text(vx + 8, vy + 6, anchor="nw", text=L("กล้องเล็ง", "Aiming camera"), font=FONT_S, fill="white")

        def V(u, w):
            return vx + vw / 2 + u * vw / 2.2, vy + vh / 2 + w * vh / 2.2
        tx, ty = V(*self.target)
        cv.create_rectangle(tx - 26, ty - 18, tx + 26, ty + 18, fill="#8250df", outline="white")
        cv.create_text(tx, ty + 28, text=L("วัตถุต้องสงสัย", "Suspicious object"), font=FONT_S, fill="white")
        if p.person:
            px, py = V(self.person_x, 0.25)
            cv.create_oval(px - 8, py - 30, px + 8, py - 14, fill="#f0b07a", outline="")
            cv.create_rectangle(px - 9, py - 14, px + 9, py + 14, fill=RED, outline="")
            cv.create_text(px, py + 26, text=L("คนในพื้นที่!", "Person in area!"), font=FONT_B, fill=RED)
        sway = 0.04 * math.sin(p.t * 3) if p.moving else 0.0
        ax, ay = V(self.aim[0] + sway, self.aim[1])
        col = GREEN if p.aim_ok else "white"
        cv.create_oval(ax - 16, ay - 16, ax + 16, ay + 16, outline=col, width=2)
        cv.create_line(ax - 26, ay, ax + 26, ay, fill=col)
        cv.create_line(ax, ay - 26, ax, ay + 26, fill=col)
        if p.moving:
            cv.create_text(vx + vw - 8, vy + 6, anchor="ne", text=L("หุ่นยนต์เคลื่อนที่ — ภาพส่าย", "Robot moving — "
                                                                                             "image sways"),
                           font=FONT_S, fill=ORANGE)
        if not p.link_ok:
            cv.create_text(vx + vw / 2, vy + vh / 2, text=L("สัญญาณขาด", "NO SIGNAL"), font=("Leelawadee UI", 20, "bold"),
                           fill=RED)
        # ---------------- ปุ่มเจ้าหน้าที่ (คลิกได้)
        by = vy + vh + 20
        cv.create_rectangle(vx, by, vx + vw, by + 44, fill=BLUE, outline="", tags="officer")
        cv.create_text(vx + vw / 2, by + 22, text=L("👮 เจ้าหน้าที่ความปลอดภัย: ยืนยันพื้นที่ปลอดภัย (O)",
                                                     "👮 Safety officer: confirm area clear (O)"),
                       font=FONT_B, fill="white", tags="officer", width=vw - 10)
        cv.tag_bind("officer", "<Button-1>", lambda e: self.officer_confirm())
        if p.done:
            cv.create_text(vx + vw / 2, vy + vh / 2 - 40, text=L(f"ผ่าน ✔ คะแนน {p.score}", f"Passed ✔ score {p.score}"),
                           font=("Leelawadee UI", 22, "bold"), fill=GREEN)


# ======================================================================== เมนู
MENUS = []


@menu(MENUS, "drill", "ฝึกขั้นตอนจุดยิง (Key → ARM → FIRE)", "78–82", inputs=[
    Inp("sc", "สถานการณ์", 0, 0, len(SCENARIOS) - 1, 1, choices=SCENARIOS)])
def menu_drill(v):
    """ฉากสด: ทำตามลำดับให้ครบ ทุกครั้งที่ผิดลำดับ ระบบไม่ยิงและบอกเหตุผล"""
    return FiringScene(v)


@menu(MENUS, "rules", "หลักความปลอดภัยและ interlock", "78–79")
def menu_rules(v):
    """สรุปเหตุผลของแต่ละ interlock (จากปัญหาจริงในสไลด์: สาย ARM/FIRE ช็อตค้างทำให้จุดเอง)"""
    lines = [("ปัญหาในสไลด์: ต่อสายผิด/วงจร ARM และ FIRE ช็อตค้าง → จุดเองโดยไม่ตั้งใจ", "h"),
             "1. Key switch: ตัดไฟวงจรยิงทั้งหมดเมื่อไม่ใช้งาน (กุญแจอยู่กับผู้ควบคุม)",
             "2. Wireless safety: สัญญาณหลุด = ตัดกลับ SAFE ทันที ไม่ค้างสถานะ ARM",
             "3. ARM แยกจาก FIRE: ต้องสองคำสั่งต่างกัน และ ARM มีเวลาจำกัด",
             "4. Circuit protection + sense: ตรวจสถานะวงจรตลอด ถ้าค้าง/ลัดวงจร = ล็อกระบบ",
             "5. หลักสองคน: ผู้ควบคุมยิง และเจ้าหน้าที่ยืนยันพื้นที่ เป็นคนละคน คนละอุปกรณ์",
             "6. หยุดหุ่นยนต์ + เล็งเป้าก่อน ARM · FIRE ต้องกดค้าง กันกดพลาด",
             ("แบบจำลองนี้ฝึกขั้นตอนเท่านั้น ไม่ใช่แบบวงจรจริง", ())]

    def draw(cv, W, H, k):
        n = len(BLOCKS) - 1
        bw = min(170, (W - 80) / n - 16)
        for i, b in enumerate(BLOCKS[:5]):
            x, y = 40 + i * (bw + 16), 120
            on = i / 5 <= k
            cv.create_rectangle(x, y, x + bw, y + 50, fill=GREEN if on else "#d0d7de", outline=DARK, width=2)
            cv.create_text(x + bw / 2, y + 25, text=b, font=FONT_S, fill="white" if on else DARK, width=bw - 6,
                           justify="center")
            if i:
                cv.create_line(x - 16, y + 25, x, y + 25, arrow="last", width=2)
        cv.create_text(40, 90, anchor="w", text=L("ผังกล่องแบบปรับปรุง (สไลด์หน้า 79)", "Improved block diagram "
                                                                                     "(slide p. 79)"), font=FONT_B)
        y = 220
        for i, (name, kind) in enumerate((("SAFE", GREEN), ("ARMED", ORANGE), ("FIRE", RED), ("SAFE", GREEN))):
            x = 60 + i * 200
            if i / 4 > k:
                break
            cv.create_oval(x, y, x + 110, y + 60, fill=kind, outline="")
            cv.create_text(x + 55, y + 30, text=name, font=FONT_B, fill="white")
            if i:
                cv.create_line(x - 90, y + 30, x, y + 30, arrow="last", width=2)
        cv.create_text(60, y + 90, anchor="w", text=L("สัญญาณหลุด / หมดเวลา / DISARM → กลับ SAFE ทันที",
                                                      "Signal loss / timeout / DISARM → back to SAFE at once"),
                       font=FONT_S, fill=RED)
    return View(lines, draw, 2.0)


# ======================================================================== หน้าต่าง
class FiringApp(sc.SimApp):
    TITLE = "ฝึกขั้นตอนความปลอดภัยระบบจุดยิง"
    HEAD = "🧯 ขั้นตอนจุดยิง (ฝึก)"
    MENUS = MENUS

    def __init__(self, state=None):
        super().__init__(state)
        self.bind("<KeyPress-o>", lambda e: self._officer(), add="+")

    def _officer(self):
        if self.scene is not None and hasattr(self.scene, "officer_confirm"):
            self.scene.officer_confirm()

    def recalc(self):
        super().recalc()
        if self.scene is not None:
            self.scene.app = self


EN = {
    "ฝึกขั้นตอนความปลอดภัยระบบจุดยิง": "Firing-circuit safety procedure trainer",
    "🧯 ขั้นตอนจุดยิง (ฝึก)": "🧯 Firing procedure (training)",
    "ปกติ": "Normal", "มีคนเข้ามาในพื้นที่": "Person enters the area", "สัญญาณหลุดระหว่าง ARM": "Signal lost while ARMED",
    "วงจร ARM ลัดวงจร (ตรวจพบตอนทดสอบ)": "ARM circuit shorted (found by self-test)",
    "หุ่นยนต์ยังเคลื่อนที่": "Robot still moving", "สถานการณ์": "Scenario",
    "ทดสอบระบบ (Self-test)": "Self-test", "ยืนยันพื้นที่ปลอดภัย (เจ้าหน้าที่คนที่สอง)": "Area clear (second person)",
    "หยุดหุ่นยนต์และเล็งเป้า": "Stop the robot and aim", "เปิด Key switch": "Key switch on",
    "กลับ SAFE และปิด Key switch": "Back to SAFE, key switch off",
    "เริ่มฝึก: สถานะ SAFE": "Drill started: state SAFE",
    "ระบบถูกล็อก: พบความผิดปกติของวงจร ต้องส่งซ่อม": "System locked out: circuit fault found, send for repair",
    "ยังไม่ได้ทดสอบระบบ (Self-test)": "Self-test not done", "Key switch ยังปิดอยู่": "Key switch is off",
    "เจ้าหน้าที่ความปลอดภัยยังไม่ยืนยันพื้นที่": "Safety officer has not confirmed the area",
    "หลักสองคน: ผู้ยืนยันพื้นที่ต้องเป็นอีกคน (คนละอุปกรณ์กับผู้ควบคุม)":
        "Two-person rule: the area must be confirmed by someone else (a different device from the operator)",
    "มีคนอยู่ในพื้นที่อันตราย": "A person is in the danger area", "สัญญาณสื่อสารขาด": "Communication link lost",
    "หุ่นยนต์ยังเคลื่อนที่ — ต้องหยุดก่อน": "Robot still moving — stop it first", "ยังไม่ได้เล็งตรงเป้า": "Not aimed at the target",
    "ทดสอบระบบต้องทำตอน Key switch ปิด": "Self-test must be done with the key switch off",
    "ทดสอบพบ: วงจร ARM ค้าง/ลัดวงจร → ล็อกระบบ ห้ามใช้งาน (ป้องกันการจุดเอง)":
        "Self-test found the ARM circuit stuck/shorted → system locked out, do not use (prevents self-firing)",
    "ทดสอบระบบผ่าน ✔ ทุกวงจรปกติ": "Self-test passed ✔ all circuits normal",
    "ยืนยันพื้นที่ทั้งที่ยังมีคนอยู่ — ฝ่าฝืนความปลอดภัย": "Area confirmed while a person is still there — safety violation",
    "เจ้าหน้าที่ยืนยัน: พื้นที่ปลอดภัย ✔": "Officer confirmed: area clear ✔",
    "แจ้งเตือนแล้ว คนออกจากพื้นที่ — ต้องยืนยันพื้นที่ใหม่": "Warning given, the person left — confirm the area again",
    "หยุดหุ่นยนต์แล้ว (เบรก)": "Robot stopped (brake on)",
    "เปิด Key switch ก่อนทดสอบระบบ — ผิดลำดับ": "Key switch turned on before the self-test — wrong order",
    "ปิด Key switch ระหว่าง ARM → กลับ SAFE": "Key switch turned off while ARMED → SAFE",
    "Key switch: เปิด": "Key switch: ON", "Key switch: ปิด": "Key switch: OFF",
    "จบขั้นตอนครบถูกต้อง ✔": "Procedure completed correctly ✔", "ARM ไม่ได้: ": "Cannot ARM: ",
    "กด FIRE แต่ยังไม่ ARM — ไม่ยิง": "FIRE pressed but not ARMED — no fire",
    "เงื่อนไขไม่ครบระหว่าง ARM (": "Condition lost while ARMED (", ") → SAFE": ") → SAFE",
    "FIRE ✔ — ระบบกลับ SAFE เอง · ปิด Key switch เพื่อจบขั้นตอน":
        "FIRE ✔ — system back to SAFE automatically · turn the key switch off to finish",
    "สัญญาณสื่อสารหลุด!": "Communication link lost!",
    "สัญญาณหลุดระหว่าง ARM → ตัดวงจรกลับ SAFE ทันที (Fail-safe)":
        "Signal lost while ARMED → circuit cut, back to SAFE at once (fail-safe)",
    "สัญญาณกลับมาแล้ว — เริ่ม ARM ใหม่ได้": "Signal restored — you may ARM again",
    "ผู้ควบคุมสั่ง DISARM → SAFE": "Operator DISARM → SAFE", "ARMED — ต้อง FIRE ภายใน": "ARMED — FIRE within",
    "ARM เกิน": "ARMED for over", "วินาที → กลับ SAFE เอง": "s → back to SAFE automatically", "วินาที": "s",
    "ไม่มีจอย: ผู้ควบคุมกับเจ้าหน้าที่ใช้คีย์บอร์ดเดียวกัน → ARM ไม่ได้ตามหลักสองคน (ต่อจอยให้ผู้ควบคุม)":
        "No gamepad: operator and officer share one keyboard → two-person rule blocks ARM (connect a gamepad "
        "for the operator)",
    "ฝึกขั้นตอนจุดยิง (Key → ARM → FIRE)": "Firing procedure drill (Key → ARM → FIRE)",
    "หลักความปลอดภัยและ interlock": "Safety principles and interlocks",
    "ปัญหาในสไลด์: ต่อสายผิด/วงจร ARM และ FIRE ช็อตค้าง → จุดเองโดยไม่ตั้งใจ":
        "Problem in the slides: miswiring / ARM and FIRE circuits shorted → unintended firing",
    "1. Key switch: ตัดไฟวงจรยิงทั้งหมดเมื่อไม่ใช้งาน (กุญแจอยู่กับผู้ควบคุม)":
        "1. Key switch: removes power from the firing circuits when not in use (the operator keeps the key)",
    "2. Wireless safety: สัญญาณหลุด = ตัดกลับ SAFE ทันที ไม่ค้างสถานะ ARM":
        "2. Wireless safety: signal loss = back to SAFE at once, never stays ARMED",
    "3. ARM แยกจาก FIRE: ต้องสองคำสั่งต่างกัน และ ARM มีเวลาจำกัด":
        "3. ARM is separate from FIRE: two different commands, and ARM has a time limit",
    "4. Circuit protection + sense: ตรวจสถานะวงจรตลอด ถ้าค้าง/ลัดวงจร = ล็อกระบบ":
        "4. Circuit protection + sense: circuits are monitored; stuck/shorted = lockout",
    "5. หลักสองคน: ผู้ควบคุมยิง และเจ้าหน้าที่ยืนยันพื้นที่ เป็นคนละคน คนละอุปกรณ์":
        "5. Two-person rule: the operator fires and an officer confirms the area — different people and devices",
    "6. หยุดหุ่นยนต์ + เล็งเป้าก่อน ARM · FIRE ต้องกดค้าง กันกดพลาด":
        "6. Stop the robot and aim before ARM · FIRE must be held, to prevent accidental presses",
    "แบบจำลองนี้ฝึกขั้นตอนเท่านั้น ไม่ใช่แบบวงจรจริง": "This simulator trains the procedure only; it is not a circuit design",
}
i18n.add(EN)


def main():
    sc.run(FiringApp)


if __name__ == "__main__":
    main()
