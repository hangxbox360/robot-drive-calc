"""
power_sim.py — แบบจำลองงบพลังงานและแบตเตอรี่หุ่นยนต์ (สไลด์หลักสูตร หน้า 42–45
"การออกแบบและคำนวณแบตเตอรี่สำหรับหุ่นยนต์" กรณีศึกษา D-MIR)

เมนู (แต่ละเมนู = ฟังก์ชันเดียว อยู่ใต้ @menu):
  ชนิดแบตเตอรี่ · ตารางกำลังไฟชุดฐาน · ตารางกำลังไฟชุดแขน · Duty cycle (E = Σ P·t)
  · ขนาดแพ็ก LFP 8S1P + ระยะเวลาใช้งาน · กราฟคายประจุ · BMS 8S (ฉากสด บังคับด้วยจอย)
  · เชื่อมกับตัวคำนวณระบบขับ (drive_calc.battery)

สูตรหลัก: P = V × I × N · E (Wh) = P (W) × t (h) · พลังงานแพ็ก = V × Ah
          ใช้ได้จริง = พลังงานระบุ × DoD × ประสิทธิภาพ · Ah ที่ต้องการ = Wh ที่ต้องการ / V
รัน:  python power_sim.py      (หน้าต่าง)
      python power_sim.py --check   (ตรวจตัวเลขเทียบสไลด์)
"""
import math
import sys

import drive_calc
import i18n
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, YELLOW, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

# ======================================================================== ข้อมูลจากสไลด์
# (ชื่อ, V, I ต่อตัว (A), จำนวน, W ตามตารางในเอกสาร)   — หน้า 43
BASE_LOADS = [
    ("DC Motor (ขับเคลื่อน)", 24, 20.0, 2, 960.00),
    ("DC Servo Controller", 24, 0.2, 3, 14.40),
    ("H-Bridge Driver", 24, 0.5, 1, 12.00),
    ("PMU Controller", 24, 0.2, 1, 4.80),
    ("Wireless Communication", 24, 0.2, 1, 4.80),
    ("IP Camera", 12, 0.5, 2, 18.00),
    ("Ethernet Switch", 12, 0.5, 3, 18.00),
    ("Single Board Computer", 5, 1.0, 1, 5.00),
    ("Encoder", 5, 0.02, 2, 0.16),
]
BASE_DOC_TOTAL = 1037.15
# (ชื่อ, W ต่อตัว, จำนวน)   — หน้า 44
ARM_LOADS = [
    ("DC Motor Joint 1", 91.2, 1), ("DC Motor Joint 2", 72.0, 2), ("DC Motor Joint 3", 72.0, 1),
    ("DC Motor Joint 4", 120.0, 1), ("DC Motor Joint 5", 120.0, 1), ("DC Motor Joint 6", 91.2, 1),
    ("DC Servo Controller", 4.8, 8), ("H-Bridge Driver", 12.0, 6), ("IP Camera", 6.0, 1),
    ("Ethernet Switch", 6.0, 1), ("Single Board Computer", 2.5, 1),
]
ARM_DOC_TOTAL = 736.3

# เซลล์ EVE LF105 (LiFePO4) — หน้า 44
CELL = {"v": 3.2, "ah": 105.0, "vmax": 3.65, "vmin": 2.5, "kg": 1.98, "soc_lo": 0.10, "soc_hi": 0.90}

# ชนิดแบตเตอรี่ — หน้า 43 (Wh/kg และจำนวนรอบเป็นค่าทั่วไปโดยประมาณ ใช้เปรียบเทียบเท่านั้น)
CHEMS = [
    ("Lead-Acid", 35, 300, "ต้นทุนเริ่มต้นต่ำ", "น้ำหนักมาก / ความจุต่อน้ำหนักต่ำ", "ระบบราคาประหยัด ขนาดใหญ่"),
    ("NiMH", 80, 500, "ดูแลง่าย / ใช้งานแพร่หลาย", "ความจุต่อน้ำหนักจำกัด", "หุ่นยนต์การศึกษา"),
    ("Li-ion NMC/NCA", 220, 1000, "ความหนาแน่นพลังงานสูง", "จัดการความร้อนเข้มงวด", "หุ่นยนต์พกพา / น้ำหนักจำกัด"),
    ("LiPo (pouch)", 180, 500, "จ่ายกระแสสูง", "ต้องป้องกันบวมและกระแทก", "งานกำลังพีกสูง"),
    ("LiFePO4 (LFP)", 140, 3000, "เสถียรทางความร้อน / อายุรอบสูง", "หนักกว่า NMC ที่พลังงานเท่ากัน",
     "หุ่นยนต์ UGV / EOD / AGV"),
    ("LTO", 80, 7000, "รับกระแสสูง / รอบการชาร์จมาก", "ราคาแพง / พลังงานต่อน้ำหนักต่ำ", "ชาร์จถี่และใช้งานหนัก"),
]

# OCV ของเซลล์ LFP ตาม SOC (เส้นราบช่วงกลาง — ลักษณะเด่นของ LFP)
LFP_OCV = [(0.00, 2.50), (0.03, 2.90), (0.06, 3.10), (0.10, 3.20), (0.20, 3.25), (0.30, 3.27), (0.40, 3.29),
           (0.50, 3.30), (0.60, 3.31), (0.70, 3.32), (0.80, 3.33), (0.90, 3.35), (0.95, 3.40), (1.00, 3.50)]

# ค่าตัดของ BMS 8S (ต่อเซลล์ / ทั้งแพ็ก)
BMS_LIMITS = {"ov": 3.65, "uv": 2.50, "oc": 120.0, "ot": 60.0, "balance": 0.03}


# ======================================================================== การคำนวณ (ไม่มี UI)
def load_power(v, i, n=1):
    """กำลังไฟของอุปกรณ์หนึ่งรายการ: P = V × I × N (W)"""
    return v * i * n


def power_budget(loads):
    """ตาราง Power Budget: คืน (แถว, ผลรวมคำนวณ) — แถว = (ชื่อ, W คำนวณ, W เอกสาร, ตรงกันไหม)"""
    rows = []
    for name, v, i, n, doc in loads:
        p = load_power(v, i, n)
        rows.append((name, p, doc, abs(p - doc) < 0.01))
    return rows, sum(r[1] for r in rows)


def arm_budget(loads):
    """ตารางชุดแขน: แถว = (ชื่อ, W ต่อตัว × จำนวน) · คืน (แถว, ผลรวม)"""
    rows = [(name, w * n) for name, w, n in loads]
    return rows, sum(r[1] for r in rows)


def energy_wh(p_w, hours):
    """พลังงาน E (Wh) = P (W) × t (h)"""
    return p_w * hours


def mode_energy(modes):
    """พลังงานตามรูปแบบภารกิจ E = Σ (P_k × t_k) · modes = [(ชื่อ, W, ชั่วโมง)]"""
    return sum(p * t for _n, p, t in modes)


def pack(s=8, p=1, cell=CELL):
    """แพ็กแบตเตอรี่ sSpP: แรงดันระบุ, แรงดันชาร์จเต็ม, Ah, Wh, น้ำหนักเซลล์"""
    v = cell["v"] * s
    ah = cell["ah"] * p
    return {"s": s, "p": p, "v": v, "v_full": cell["vmax"] * s, "v_min": cell["vmin"] * s, "ah": ah,
            "wh": v * ah, "kg": cell["kg"] * s * p, "cells": s * p}


def usable_wh(pack_wh, dod=1.0, eff=1.0):
    """พลังงานที่ใช้ได้จริง = พลังงานระบุ × DoD × ประสิทธิภาพ"""
    return pack_wh * dod * eff


def runtime_h(pack_wh, p_w, dod=1.0, eff=1.0):
    """ระยะเวลาใช้งาน (ชั่วโมง) = พลังงานใช้ได้ / กำลังไฟ"""
    return usable_wh(pack_wh, dod, eff) / p_w if p_w > 0 else math.inf


def required(p_w, hours, dod, eff, v):
    """แบตเตอรี่ที่ต้องมีให้ได้ hours ชั่วโมง: (Wh, Ah)"""
    wh = energy_wh(p_w, hours) / (dod * eff)
    return wh, wh / v


def lfp_ocv(soc):
    """แรงดันวงจรเปิดของเซลล์ LFP ที่ SOC (0…1) — เทียบเส้นจากตาราง LFP_OCV"""
    soc = clamp(soc, 0.0, 1.0)
    for (s0, v0), (s1, v1) in zip(LFP_OCV, LFP_OCV[1:]):
        if soc <= s1:
            return v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    return LFP_OCV[-1][1]


def discharge(pk, p_w, r_mohm=40.0, dod=0.8, eff=0.9, dt_h=1 / 120):
    """จำลองคายประจุกำลังคงที่: คืนรายการ (ชั่วโมง, SOC, แรงดันแพ็ก, กระแส) จนถึง DoD หรือแรงดันต่ำสุด
    กระแส I = P / (V × ประสิทธิภาพ) · แรงดันขั้ว = OCV × S − I × R"""
    soc, t, out = 1.0, 0.0, []
    r = r_mohm / 1000
    while True:
        ocv = lfp_ocv(soc) * pk["s"]
        # แก้สมการ V = OCV − I·R, P_batt = V·I  → I = (OCV − √(OCV² − 4R·P)) / 2R
        pb = p_w / eff
        disc = ocv * ocv - 4 * r * pb
        i = (ocv - math.sqrt(disc)) / (2 * r) if disc > 0 and r > 0 else pb / ocv
        v = ocv - i * r
        out.append((t, soc, v, i))
        if soc <= 1 - dod + 1e-9 or v <= pk["v_min"] or t > 24:
            return out
        soc -= i * dt_h / pk["ah"]
        t += dt_h


def bms_check(cells, current, temp, lim=BMS_LIMITS):
    """BMS 8S: ตรวจแรงดันแต่ละเซลล์ กระแส อุณหภูมิ → (รายการความผิดปกติ, เซลล์ที่ต้องถ่วงสมดุล)
    OV = แรงดันเกิน · UV = แรงดันต่ำ · OC = กระแสเกิน · OT = อุณหภูมิเกิน"""
    faults = []
    for k, v in enumerate(cells):
        if v >= lim["ov"]:
            faults.append(("OV", k))
        if v <= lim["uv"]:
            faults.append(("UV", k))
    if abs(current) >= lim["oc"]:
        faults.append(("OC", None))
    if temp >= lim["ot"]:
        faults.append(("OT", None))
    lo = min(cells)
    bal = [k for k, v in enumerate(cells) if v - lo > lim["balance"]]
    return faults, bal


def balance_step(cells, bal, dt, rate=0.004):
    """ถ่วงสมดุลแบบ passive: ค่อย ๆ ลดแรงดันเซลล์ที่สูงกว่าเซลล์ต่ำสุด (V/s)"""
    lo = min(cells)
    return [max(lo, v - rate * dt) if k in bal else v for k, v in enumerate(cells)]


def from_drive(mass=35.0, payload=30.0, velocity=1.0, hours=2.0, duty=0.4, hotel=40.0, volt=24.0, dod=0.8):
    """ใช้ฟังก์ชันเดิม drive_calc.forces + drive_calc.battery คำนวณแบตจากแรงต้านของระบบขับ"""
    r = drive_calc.Requirement(robot_mass=mass, payload=payload, velocity=velocity, operating_time=hours,
                               duty=duty, hotel_load=hotel, battery_voltage=volt, dod=dod)
    flat = drive_calc.Requirement(**{**r.__dict__, "slope_deg": 0.0})     # แบบเดียวกับ drive_calc.report
    f = drive_calc.forces(flat)
    return r, f, drive_calc.battery(r, f["total"])


# ======================================================================== เมนู
MENUS = []
PAL = [BLUE, GREEN, ORANGE, PURPLE, RED, YELLOW, "#1b7c83", "#6639ba", "#953800", "#57606a", "#0550ae"]


@menu(MENUS, "chem", "ชนิดแบตเตอรี่สำหรับหุ่นยนต์", "43", inputs=[
    Inp("chem", "ชนิด", 4, 0, 5, 1, choices=[c[0] for c in CHEMS])])
def menu_chem(v):
    """เปรียบเทียบชนิดแบตเตอรี่: ข้อดี ข้อจำกัด และงานที่เหมาะ (D-MIR เลือก LiFePO4)"""
    name, whkg, cyc, pro, con, use = CHEMS[int(v["chem"])]
    lines = [(name, "h"), "ข้อดี: " + tr(pro), "ข้อจำกัด: " + tr(con), "เหมาะกับ: " + tr(use),
             L(f"พลังงานต่อน้ำหนัก ≈ {whkg} Wh/kg · อายุ ≈ {cyc:,} รอบ", f"Energy density ≈ {whkg} Wh/kg · "
                                                                       f"life ≈ {cyc:,} cycles"),
             L(f"แพ็ก 2.69 kWh ด้วย {name} หนักเฉพาะเซลล์ ≈ {2688 / whkg:.0f} kg",
               f"A 2.69 kWh pack in {name} weighs ≈ {2688 / whkg:.0f} kg (cells only)"),
             ("ค่าตัวเลขเป็นค่าทั่วไปโดยประมาณ ใช้เปรียบเทียบเท่านั้น", ())]

    def draw(cv, W, H, k):
        x0, y0, w = 60, 80, W - 120
        sc.bar_chart(cv, x0, y0 + 20, w, H * 0.34, [(c[0], c[1]) for c in CHEMS], "Wh/kg", k,
                     [ORANGE if c[0] == name else "#afb8c1" for c in CHEMS], L("พลังงานต่อน้ำหนัก", "Energy density"))
        sc.bar_chart(cv, x0, y0 + H * 0.46, w, H * 0.34, [(c[0], c[2]) for c in CHEMS],
                     L("รอบ", "cycles"), k, [GREEN if c[0] == name else "#afb8c1" for c in CHEMS],
                     L("อายุรอบการชาร์จ", "Cycle life"))
    return View(lines, draw, 1.2)


@menu(MENUS, "base", "ตารางกำลังไฟชุดฐาน (P = V × I × N)", "43", inputs=[
    Inp("i_motor", "กระแสมอเตอร์ขับ (A/ตัว)", 20.0, 1, 60, 1),
    Inp("n_motor", "จำนวนมอเตอร์ขับ", 2, 1, 6, 1),
    Inp("v_bus", "แรงดันบัส (V)", 24, 12, 48, 1)])
def menu_base(v):
    """Power Budget ชุดฐาน: คำนวณทุกแถวด้วย V × I × N แล้วเทียบกับตัวเลขในเอกสาร"""
    loads = [list(r) for r in BASE_LOADS]
    loads[0][1], loads[0][2], loads[0][3] = v["v_bus"], v["i_motor"], int(v["n_motor"])
    loads[0][4] = load_power(v["v_bus"], v["i_motor"], int(v["n_motor"])) if (
        v["v_bus"], v["i_motor"], int(v["n_motor"])) != (24, 20.0, 2) else 960.0
    rows, total = power_budget(loads)
    doc_total = BASE_DOC_TOTAL - 960.0 + loads[0][4]
    lines = [("P = V × I × N (ผลรวมกำลังไฟของทุกโหลดที่ทำงานในโหมดนั้น)", "h")]
    for (name, p, doc, ok), ld in zip(rows, loads):
        lines.append((f"{tr(name)[:24]:24s} {ld[1]:>3g}V×{ld[2]:g}A×{ld[3]} = {p:7.2f} W" +
                      ("" if ok else L(f"  (เอกสาร {doc:g})", f"  (doc {doc:g})")), () if ok else "bad"))
    lines += [L(f"ผลรวมคำนวณ = {total:,.2f} W · ผลรวมในเอกสาร = {doc_total:,.2f} W",
                f"Computed total = {total:,.2f} W · document total = {doc_total:,.2f} W"),
              L(f"มอเตอร์ขับ = {rows[0][1] / total * 100:.1f}% ของกำลังรวม",
                f"Drive motors = {rows[0][1] / total * 100:.1f}% of the total"),
              ("แถวสีแดง: ค่า V×I×N ไม่ตรงกับเอกสาร (IP Camera, Encoder) — ต้องตรวจข้อมูลก่อนสรุปแบบ", "bad")]

    def draw(cv, W, H, k):
        sc.bar_chart(cv, 40, 70, W - 80, H - 170, [(tr(r[0])[:22], r[1]) for r in rows], "W", k,
                     [BLUE] + [RED if not r[3] else "#57606a" for r in rows[1:]])
        cv.create_text(W / 2, H - 70, text=L(f"รวม {total * k:,.1f} W", f"Total {total * k:,.1f} W"),
                       font=("Leelawadee UI", 16, "bold"), fill=BLUE)
    return View(lines, draw, 1.5)


@menu(MENUS, "arm", "ตารางกำลังไฟชุดแขนกล", "44", inputs=[
    Inp("n_hb", "จำนวน H-Bridge", 6, 1, 10, 1), Inp("j45", "Joint 4–5 (W/ตัว)", 120.0, 20, 200, 5)])
def menu_arm(v):
    """Power Budget ชุดแขน: ผลรวมจากรายการเทียบกับผลรวมที่เขียนในเอกสาร (เอกสารต่างกัน 27 W)"""
    loads = [list(r) for r in ARM_LOADS]
    loads[7][2] = int(v["n_hb"])
    loads[3][1] = loads[4][1] = v["j45"]
    rows, total = arm_budget(loads)
    lines = [("ชุดแขน: เลือกโหมดแขนแล้วปิดโหมดขับ จึงไม่ต้องรวมสองตารางเสมอไป", "h")]
    lines += [f"{name[:22]:22s} {w:6.1f} × {n} = {w * n:6.1f} W" for name, w, n in loads]
    lines.append(L(f"ผลรวมจากรายการ = {total:,.1f} W", f"Sum of the rows = {total:,.1f} W"))
    if (int(v["n_hb"]), v["j45"]) == (6, 120.0):
        lines.append((L(f"เอกสารเขียน {ARM_DOC_TOTAL} W → ต่างกัน {total - ARM_DOC_TOTAL:.0f} W ควรตรวจต้นทางก่อนอนุมัติ",
                        f"Document says {ARM_DOC_TOTAL} W → {total - ARM_DOC_TOTAL:.0f} W difference: "
                        f"check the source before approval"), "bad"))

    def draw(cv, W, H, k):
        sc.bar_chart(cv, 40, 70, W - 80, H - 170, rows, "W", k, PAL)
        cv.create_text(W / 2, H - 70, text=L(f"รวม {total * k:,.1f} W", f"Total {total * k:,.1f} W"),
                       font=("Leelawadee UI", 16, "bold"), fill=GREEN)
    return View(lines, draw, 1.5)


@menu(MENUS, "duty", "รูปแบบภารกิจ / Duty cycle (E = Σ P·t)", "43", inputs=[
    Inp("hours", "เวลาภารกิจ (ชม.)", 2.0, 0.5, 8, 0.5), Inp("drive_pct", "ขับเคลื่อน (%)", 70, 0, 100, 5),
    Inp("p_base", "โหมดขับ (W)", BASE_DOC_TOTAL, 100, 3000, 10), Inp("p_arm", "โหมดแขน (W)", ARM_DOC_TOTAL, 50, 2000, 10),
    Inp("mode", "การทำงาน", 0, 0, 1, 1, choices=["สลับโหมด (ไม่พร้อมกัน)", "ทำงานพร้อมกัน"])])
def menu_duty(v):
    """พลังงานทั้งภารกิจตามสัดส่วนเวลาของแต่ละโหมด: E = Σ (P_k × t_k)"""
    h, d = v["hours"], v["drive_pct"] / 100
    if int(v["mode"]) == 0:
        modes = [("โหมด A: ขับเคลื่อน", v["p_base"], h * d), ("โหมด B: แขนกล", v["p_arm"], h * (1 - d))]
        peak = max(v["p_base"], v["p_arm"])
    else:
        modes = [("ขับ + แขนพร้อมกัน", v["p_base"] + v["p_arm"], h)]
        peak = v["p_base"] + v["p_arm"]
    e = mode_energy(modes)
    lines = [("E = Σ (P × t)", "h")]
    lines += [f"{tr(n)}: {p:,.1f} W × {t:.2f} h = {p * t:,.1f} Wh" for n, p, t in modes]
    lines += [L(f"พลังงานรวม = {e:,.1f} Wh · กำลังเฉลี่ย = {e / h:,.1f} W · พีก = {peak:,.1f} W",
                f"Total energy = {e:,.1f} Wh · average = {e / h:,.1f} W · peak = {peak:,.1f} W"),
              ("แยก W (กำลังขณะทำงาน) ออกจาก Wh (พลังงานสะสม)", ())]
    if int(v["mode"]) == 1:
        lines.append(("ถ้าทำงานพร้อมกันจริง ต้องรวมโหลดและพิจารณากระแสพีก", "bad"))

    def draw(cv, W, H, k):
        x0, y0, w = 60, 110, W - 120
        cv.create_text(x0, y0 - 10, anchor="sw", text=L("ไทม์ไลน์ภารกิจ", "Mission timeline"), font=FONT_B)
        x = x0
        for i, (n, p, t) in enumerate(modes):
            ww = w * t / h
            cv.create_rectangle(x, y0, x + ww * k, y0 + 50, fill=[BLUE, GREEN, ORANGE][i], outline="")
            cv.create_text(x + ww / 2, y0 + 25, text=f"{tr(n)}  {t:.2f} h", fill="white", font=FONT_S)
            x += ww
        # พลังงานสะสม
        pts, acc, tt = [(0, 0)], 0.0, 0.0
        for n, p, t in modes:
            tt += t
            acc += p * t
            pts.append((tt, acc))
        sc.plot(cv, x0, y0 + 110, w, H - y0 - 200, [(pts, PURPLE, L("พลังงานสะสม (Wh)", "Energy used (Wh)"))],
                (0, h), (0, max(e * 1.1, 1)), L("เวลา (ชั่วโมง)", "Time (h)"), "Wh", k)
    return View(lines, draw, 2.0)


@menu(MENUS, "pack", "ขนาดแพ็ก LFP และระยะเวลาใช้งาน", "44", inputs=[
    Inp("s", "เซลล์อนุกรม (S)", 8, 1, 16, 1), Inp("p", "ขนาน (P)", 1, 1, 4, 1),
    Inp("load", "กำลังไฟโหลด (W)", BASE_DOC_TOTAL, 50, 4000, 10), Inp("dod", "DoD (%)", 80, 10, 100, 5),
    Inp("eff", "ประสิทธิภาพ (%)", 90, 50, 100, 1), Inp("target", "เป้าหมาย (ชม.)", 2.0, 0.5, 8, 0.5)])
def menu_pack(v):
    """แพ็ก sSpP จากเซลล์ LF105 (3.2 V 105 Ah): พลังงานระบุ ใช้ได้จริง เวลาใช้งาน และขนาดที่ต้องการ"""
    pk = pack(int(v["s"]), int(v["p"]))
    dod, eff, P, tgt = v["dod"] / 100, v["eff"] / 100, v["load"], v["target"]
    t_ideal, t_real = runtime_h(pk["wh"], P), runtime_h(pk["wh"], P, dod, eff)
    need_wh, need_ah = required(P, tgt, dod, eff, pk["v"])
    ok = t_real >= tgt
    lines = [(L(f"แพ็ก {pk['s']}S{pk['p']}P: {pk['v']:.1f} V × {pk['ah']:.0f} Ah = {pk['wh']:,.0f} Wh",
                f"Pack {pk['s']}S{pk['p']}P: {pk['v']:.1f} V × {pk['ah']:.0f} Ah = {pk['wh']:,.0f} Wh"), "h"),
             L(f"ชาร์จเต็ม {pk['v_full']:.1f} V · ต่ำสุด {pk['v_min']:.1f} V · เซลล์ {pk['cells']} ก้อน ≈ {pk['kg']:.2f} kg",
               f"Full {pk['v_full']:.1f} V · min {pk['v_min']:.1f} V · {pk['cells']} cells ≈ {pk['kg']:.2f} kg"),
             L(f"อุดมคติ (100%): {pk['wh']:,.0f} Wh → {t_ideal:.2f} ชม.",
               f"Ideal (100%): {pk['wh']:,.0f} Wh → {t_ideal:.2f} h"),
             L(f"DoD {dod:.0%} × η {eff:.0%}: {usable_wh(pk['wh'], dod, eff):,.0f} Wh → {t_real:.2f} ชม.",
               f"DoD {dod:.0%} × η {eff:.0%}: {usable_wh(pk['wh'], dod, eff):,.0f} Wh → {t_real:.2f} h"),
             L(f"เป้าหมาย {tgt:g} ชม. ต้องการ ≥ {need_wh:,.0f} Wh ≥ {need_ah:.1f} Ah ที่ {pk['v']:.1f} V",
               f"Target {tgt:g} h needs ≥ {need_wh:,.0f} Wh ≥ {need_ah:.1f} Ah at {pk['v']:.1f} V"),
             (L("ผ่านเป้าหมาย ✔", "Meets the target ✔") if ok else
              L(f"ต่ำกว่าเป้าหมาย ✘ — ต้องเพิ่มความจุ {need_ah - pk['ah']:.1f} Ah หรือลดโหลด",
                f"Below target ✘ — add {need_ah - pk['ah']:.1f} Ah or reduce the load"), "ok" if ok else "bad"),
             ("ระวังหน่วย: V × A = W (กำลัง) ไม่ใช่ Wh (พลังงาน)", ())]

    def draw(cv, W, H, k):
        n = pk["s"]
        cw = min(70, (W - 140) / max(n, 1) - 6)
        x0 = (W - n * (cw + 6)) / 2
        for row in range(pk["p"]):
            for i in range(n):
                x, y = x0 + i * (cw + 6), 80 + row * 64
                lit = (i + row * n) / pk["cells"] <= k
                cv.create_rectangle(x, y, x + cw, y + 52, fill="#2da44e" if lit else "#d0d7de", outline=DARK)
                cv.create_text(x + cw / 2, y + 26, text="LFP\n3.2V", font=FONT_S, justify="center",
                               fill="white" if lit else GREY)
        y = 100 + pk["p"] * 64
        gw = W - 200
        for j, (name, val, col) in enumerate(((L("อุดมคติ", "Ideal"), t_ideal, BLUE),
                                              (L("ใช้ได้จริง", "Usable"), t_real, GREEN if ok else RED),
                                              (L("เป้าหมาย", "Target"), tgt, ORANGE))):
            yy = y + 30 + j * 46
            vmax = max(t_ideal, tgt) * 1.15
            cv.create_text(90, yy + 14, anchor="e", text=name, font=FONT_S)
            cv.create_rectangle(100, yy, 100 + gw * val / vmax * k, yy + 28, fill=col, outline="")
            cv.create_text(106 + gw * val / vmax * k, yy + 14, anchor="w",
                           text=L(f"{val * k:.2f} ชม.", f"{val * k:.2f} h"), font=FONT_B)
    return View(lines, draw, 1.6)


@menu(MENUS, "curve", "กราฟคายประจุ LFP (แรงดัน–เวลา)", "44–45", inputs=[
    Inp("load", "กำลังไฟโหลด (W)", BASE_DOC_TOTAL, 100, 3000, 25), Inp("dod", "DoD (%)", 80, 10, 100, 5),
    Inp("r", "ความต้านทานภายในแพ็ก (mΩ)", 40, 0, 300, 10)])
def menu_curve(v):
    """จำลองการคายประจุกำลังคงที่ของแพ็ก 8S1P: แรงดันตกตามกระแส (I×R) และเส้นราบของ LFP"""
    pk = pack()
    data = discharge(pk, v["load"], v["r"], v["dod"] / 100, 0.9)
    t_end, soc_end, v_end, i_end = data[-1]
    lines = [("แรงดันขั้ว = OCV × 8 − I × R · กระแส I = P / V", "h"),
             L(f"เริ่ม {data[0][2]:.2f} V / {data[0][3]:.1f} A → สิ้นสุด {v_end:.2f} V / {i_end:.1f} A",
               f"Start {data[0][2]:.2f} V / {data[0][3]:.1f} A → end {v_end:.2f} V / {i_end:.1f} A"),
             L(f"ใช้งานได้ {t_end:.2f} ชม. (SOC เหลือ {soc_end:.0%})", f"Runs {t_end:.2f} h (SOC left {soc_end:.0%})"),
             L(f"ช่วง SOC ที่แนะนำ {CELL['soc_lo']:.0%}–{CELL['soc_hi']:.0%} · BMS ตัดที่ {pk['v_min']:.1f} V",
               f"Recommended SOC {CELL['soc_lo']:.0%}–{CELL['soc_hi']:.0%} · BMS cuts off at {pk['v_min']:.1f} V"),
             ("LFP แรงดันเกือบคงที่ช่วงกลาง จึงประเมิน SOC จากแรงดันอย่างเดียวได้ยาก — BMS ใช้นับประจุ (Coulomb counting)", ())]
    v_pts = [(t, vv) for t, _s, vv, _i in data]
    s_pts = [(t, 18 + s * 12) for t, s, _v, _i in data]

    def draw(cv, W, H, k):
        sc.plot(cv, 70, 70, W - 140, H - 180, [(v_pts, BLUE, L("แรงดันแพ็ก (V)", "Pack voltage (V)")),
                                              (s_pts, GREEN, L("SOC (18 V = 0%, 30 V = 100%)",
                                                               "SOC (18 V = 0%, 30 V = 100%)"))],
                (0, max(t_end, 0.1)), (18, 30), L("เวลา (ชั่วโมง)", "Time (h)"), "V", k,
                hlines=[(pk["v_min"], RED, L("BMS ตัด (UV)", "BMS cut-off (UV)")),
                        (pk["v_full"], ORANGE, L("ชาร์จเต็ม 29.2 V", "Full charge 29.2 V"))])
    return View(lines, draw, 3.0)


class BmsScene(Scene):
    """BMS 8S แบบสด: ปรับแรงดันเซลล์ กระแสโหลด อุณหภูมิ แล้วดู BMS ตัดวงจร / ถ่วงสมดุล"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.cells = [3.30, 3.31, 3.29, 3.36, 3.30, 3.28, 3.30, 3.31]
        self.sel, self.current, self.temp = 0, 0.0, 30.0
        self.balance, self.contactor, self.latched = True, True, []

    def step(self, dt, c):
        if "L1" in c.new:
            self.sel = (self.sel - 1) % 8
        if "R1" in c.new:
            self.sel = (self.sel + 1) % 8
        if "triangle" in c.new:
            self.balance = not self.balance
        if "circle" in c.new:
            self.reset()
        if "cross" in c.new and not bms_check(self.cells, self.current, self.temp)[0]:
            self.contactor, self.latched = True, []          # รีเซ็ตได้เมื่อความผิดปกติหายแล้วเท่านั้น
        self.cells[self.sel] = clamp(self.cells[self.sel] + c.ly * 0.25 * dt, 2.3, 3.8)
        self.current = c.r2 * 150.0
        self.temp = clamp(self.temp + (c.ry * 15 + (self.current / 150) ** 2 * 4 - (self.temp - 30) * 0.05) * dt,
                          20, 80)
        faults, bal = bms_check(self.cells, self.current, self.temp)
        if faults and self.contactor:
            self.contactor, self.latched = False, faults
        if self.balance and bal:
            self.cells = balance_step(self.cells, bal, dt)
        self.bal = bal

    def lines(self):
        faults, bal = bms_check(self.cells, self.current, self.temp)
        out = [(L(f"แพ็ก {sum(self.cells):.2f} V · กระแส {self.current:.0f} A · {self.temp:.1f} °C",
                  f"Pack {sum(self.cells):.2f} V · current {self.current:.0f} A · {self.temp:.1f} °C"), "h"),
               (L("คอนแทคเตอร์: ต่อ ✔", "Contactor: closed ✔") if self.contactor else
                L("คอนแทคเตอร์: ตัด ✘ (BMS ป้องกัน)", "Contactor: OPEN ✘ (BMS protection)"),
                "ok" if self.contactor else "bad")]
        names = {"OV": L("แรงดันเกิน", "over-voltage"), "UV": L("แรงดันต่ำ", "under-voltage"),
                 "OC": L("กระแสเกิน", "over-current"), "OT": L("อุณหภูมิเกิน", "over-temperature")}
        for f, k in (faults or self.latched):
            out.append((f"{f} {names[f]}" + (f" — S{k + 1}" if k is not None else ""), "bad"))
        out.append(L(f"ถ่วงสมดุล: {'เปิด' if self.balance else 'ปิด'} · เซลล์ที่กำลังคายส่วนเกิน: "
                     f"{', '.join(f'S{k + 1}' for k in bal) or '-'}",
                     f"Balancing: {'on' if self.balance else 'off'} · bleeding: "
                     f"{', '.join(f'S{k + 1}' for k in bal) or '-'}"))
        out.append(L(f"ค่าตัด: OV {BMS_LIMITS['ov']} V · UV {BMS_LIMITS['uv']} V · OC {BMS_LIMITS['oc']:.0f} A · "
                     f"OT {BMS_LIMITS['ot']:.0f} °C",
                     f"Limits: OV {BMS_LIMITS['ov']} V · UV {BMS_LIMITS['uv']} V · OC {BMS_LIMITS['oc']:.0f} A · "
                     f"OT {BMS_LIMITS['ot']:.0f} °C"))
        return out

    def help(self, app):
        return L("L1 / R1 เลือกเซลล์ · อนาล็อกซ้ายขึ้น/ลง ปรับแรงดันเซลล์ · R2 กดค้าง = กระแสโหลด · "
                 "อนาล็อกขวาขึ้น/ลง = ร้อน/เย็น · △ เปิด/ปิดถ่วงสมดุล · ✕ ต่อคอนแทคเตอร์ใหม่ · ○ เริ่มใหม่ · "
                 "(คีย์บอร์ด Z/C, W/S, G, I/K, E, Space, B)",
                 "L1 / R1 select cell · left stick up/down = cell voltage · hold R2 = load current · "
                 "right stick up/down = heat/cool · △ balancing on/off · ✕ close contactor · ○ restart · "
                 "(keyboard Z/C, W/S, G, I/K, E, Space, B)")

    def draw(self, cv, W, H):
        faults, bal = bms_check(self.cells, self.current, self.temp)
        cw = min(80, (W - 160) / 8 - 8)
        x0 = (W - 8 * (cw + 8)) / 2
        top, hh = 90, H * 0.42
        for k, v in enumerate(self.cells):
            x = x0 + k * (cw + 8)
            frac = clamp((v - 2.3) / (3.8 - 2.3), 0, 1)
            col = RED if v >= BMS_LIMITS["ov"] or v <= BMS_LIMITS["uv"] else (ORANGE if k in bal else GREEN)
            cv.create_rectangle(x, top, x + cw, top + hh, outline=BLUE if k == self.sel else DARK,
                                width=3 if k == self.sel else 1, fill="#ffffff")
            cv.create_rectangle(x + 3, top + hh - (hh - 6) * frac - 3, x + cw - 3, top + hh - 3, fill=col, outline="")
            cv.create_text(x + cw / 2, top - 10, text=f"S{k + 1}", font=FONT_B)
            cv.create_text(x + cw / 2, top + hh + 14, text=f"{v:.3f} V", font=FONT_S)
            if k in bal and self.balance:
                cv.create_text(x + cw / 2, top + hh + 32, text="⚡ bleed", font=FONT_S, fill=ORANGE)
        for lim, col in ((BMS_LIMITS["ov"], RED), (BMS_LIMITS["uv"], RED)):
            y = top + hh - 3 - (hh - 6) * (lim - 2.3) / 1.5
            cv.create_line(x0 - 10, y, x0 + 8 * (cw + 8), y, fill=col, dash=(4, 3))
            cv.create_text(x0 - 14, y, anchor="e", text=f"{lim} V", font=FONT_S, fill=col)
        # ผังกำลัง: แพ็ก → BMS → ฟิวส์ → คอนแทคเตอร์ → บัส 24 V
        y = top + hh + 80
        boxes = [L("แพ็ก 8S", "Pack 8S"), "BMS", L("ฟิวส์หลัก", "Main fuse"), L("คอนแทคเตอร์", "Contactor"),
                 L("บัส 24 VDC", "24 VDC bus")]
        bw = (W - 120) / len(boxes) - 20
        for i, name in enumerate(boxes):
            x = 60 + i * (bw + 20)
            on = self.contactor or i < 3
            col = (GREEN if on else RED) if i == 3 else ("#ddf4ff" if on else "#f6f8fa")
            cv.create_rectangle(x, y, x + bw, y + 44, fill=col, outline=DARK)
            cv.create_text(x + bw / 2, y + 22, text=name, font=FONT_S, fill="white" if i == 3 else DARK,
                           width=bw - 6)
            if i:
                cv.create_line(x - 20, y + 22, x, y + 22, arrow="last", width=2,
                               fill=GREEN if (self.contactor or i <= 3) else GREY)
        cv.create_text(W / 2, y + 70, text=L(f"กระแส {self.current:.0f} A · อุณหภูมิ {self.temp:.1f} °C",
                                             f"Current {self.current:.0f} A · temperature {self.temp:.1f} °C"),
                       font=FONT_B, fill=RED if faults else DARK)


@menu(MENUS, "bms", "BMS 8S: ป้องกัน OV/UV/OC/OT และถ่วงสมดุล", "45")
def menu_bms(v):
    """ฉากสด BMS: บังคับด้วยจอยเพื่อดูว่า BMS ตัดวงจรเมื่อไร และถ่วงสมดุลเซลล์อย่างไร"""
    return BmsScene()


@menu(MENUS, "drive", "เชื่อมกับตัวคำนวณระบบขับ (drive_calc)", "31–33", inputs=[
    Inp("mass", "น้ำหนักหุ่นยนต์ (kg)", 35.0, 5, 300, 5), Inp("payload", "น้ำหนักบรรทุก (kg)", 30.0, 0, 200, 5),
    Inp("vel", "ความเร็ว (m/s)", 1.0, 0.1, 5, 0.1), Inp("hours", "เวลาใช้งาน (ชม.)", 2.0, 0.5, 8, 0.5),
    Inp("duty", "สัดส่วนกำลังเฉลี่ย", 0.4, 0.05, 1, 0.05), Inp("hotel", "โหลดอื่น ๆ (W)", 40.0, 0, 500, 5)])
def menu_drive(v):
    """ใช้ฟังก์ชันแบตเตอรี่เดิมใน drive_calc.py (แรงต้าน → กำลังขับ → Wh / Ah) แล้วเทียบกับแพ็ก LFP 8S1P"""
    r, f, b = from_drive(v["mass"], v["payload"], v["vel"], v["hours"], v["duty"], v["hotel"])
    pk = pack()
    ok = pk["ah"] >= b["capacity_ah"]
    lines = [("drive_calc.battery(): P เฉลี่ย = F × v × duty + โหลดอื่น", "h"),
             L(f"แรงต้านทางราบ = {f['total']:.1f} N", f"Flat-ground resistance = {f['total']:.1f} N"),
             L(f"กำลังเฉลี่ย = {b['p_avg']:.1f} W", f"Average power = {b['p_avg']:.1f} W"),
             L(f"พลังงานที่ต้องการ = {b['energy_wh']:.0f} Wh (รวม DoD {r.dod:.0%})",
               f"Energy needed = {b['energy_wh']:.0f} Wh (incl. DoD {r.dod:.0%})"),
             L(f"ความจุที่ต้องการ = {b['capacity_ah']:.1f} Ah ที่ {r.battery_voltage:g} V",
               f"Capacity needed = {b['capacity_ah']:.1f} Ah at {r.battery_voltage:g} V"),
             (L(f"แพ็ก LFP 8S1P 105 Ah {'พอ ✔' if ok else 'ไม่พอ ✘'}",
                f"LFP 8S1P 105 Ah pack: {'enough ✔' if ok else 'not enough ✘'}"), "ok" if ok else "bad")]

    def draw(cv, W, H, k):
        sc.bar_chart(cv, 60, 110, W - 120, 130, [(L("ต้องการ (Ah)", "Needed (Ah)"), b["capacity_ah"]),
                                                (L("แพ็ก 8S1P (Ah)", "8S1P pack (Ah)"), pk["ah"])], "Ah", k,
                     [ORANGE, GREEN if ok else RED], L("ความจุ", "Capacity"))
        sc.bar_chart(cv, 60, 330, W - 120, 130, [(L("กำลังขับ (W)", "Drive (W)"), b["p_avg"] - r.hotel_load),
                                                (L("โหลดอื่น (W)", "Other loads (W)"), r.hotel_load)], "W", k,
                     [BLUE, GREY], L("กำลังเฉลี่ย", "Average power"))
    return View(lines, draw, 1.4)


# ======================================================================== หน้าต่าง
class PowerApp(sc.SimApp):
    TITLE = "แบบจำลองพลังงานและแบตเตอรี่หุ่นยนต์"
    HEAD = "🔋 พลังงานและแบตเตอรี่"
    MENUS = MENUS


EN = {
    "แบบจำลองพลังงานและแบตเตอรี่หุ่นยนต์": "Robot power and battery simulator",
    "🔋 พลังงานและแบตเตอรี่": "🔋 Power and battery",
    "DC Motor (ขับเคลื่อน)": "DC Motor (drive)",
    "ชนิดแบตเตอรี่สำหรับหุ่นยนต์": "Battery types for robots", "ชนิด": "Type",
    "ต้นทุนเริ่มต้นต่ำ": "Low initial cost", "น้ำหนักมาก / ความจุต่อน้ำหนักต่ำ": "Heavy / low energy per weight",
    "ระบบราคาประหยัด ขนาดใหญ่": "Low-cost, large systems", "ดูแลง่าย / ใช้งานแพร่หลาย": "Easy care / widely used",
    "ความจุต่อน้ำหนักจำกัด": "Limited energy per weight", "หุ่นยนต์การศึกษา": "Educational robots",
    "ความหนาแน่นพลังงานสูง": "High energy density", "จัดการความร้อนเข้มงวด": "Strict thermal management",
    "หุ่นยนต์พกพา / น้ำหนักจำกัด": "Portable / weight-limited robots", "จ่ายกระแสสูง": "High discharge current",
    "ต้องป้องกันบวมและกระแทก": "Must be protected from swelling and impact", "งานกำลังพีกสูง": "High peak power",
    "เสถียรทางความร้อน / อายุรอบสูง": "Thermally stable / long cycle life",
    "หนักกว่า NMC ที่พลังงานเท่ากัน": "Heavier than NMC for the same energy",
    "หุ่นยนต์ UGV / EOD / AGV": "UGV / EOD / AGV robots",
    "รับกระแสสูง / รอบการชาร์จมาก": "High current / many charge cycles",
    "ราคาแพง / พลังงานต่อน้ำหนักต่ำ": "Expensive / low energy per weight",
    "ชาร์จถี่และใช้งานหนัก": "Frequent charging, heavy duty",
    "ข้อดี: ": "Pros: ", "ข้อจำกัด: ": "Cons: ", "เหมาะกับ: ": "Best for: ",
    "ค่าตัวเลขเป็นค่าทั่วไปโดยประมาณ ใช้เปรียบเทียบเท่านั้น": "Figures are typical approximations, for comparison only",
    "ตารางกำลังไฟชุดฐาน (P = V × I × N)": "Base power budget (P = V × I × N)",
    "กระแสมอเตอร์ขับ (A/ตัว)": "Drive motor current (A each)", "จำนวนมอเตอร์ขับ": "Drive motors",
    "แรงดันบัส (V)": "Bus voltage (V)",
    "P = V × I × N (ผลรวมกำลังไฟของทุกโหลดที่ทำงานในโหมดนั้น)": "P = V × I × N (sum over every load running in that mode)",
    "แถวสีแดง: ค่า V×I×N ไม่ตรงกับเอกสาร (IP Camera, Encoder) — ต้องตรวจข้อมูลก่อนสรุปแบบ":
        "Red rows: V×I×N does not match the document (IP Camera, Encoder) — check the data before sign-off",
    "ตารางกำลังไฟชุดแขนกล": "Manipulator power budget", "จำนวน H-Bridge": "H-Bridge drivers",
    "Joint 4–5 (W/ตัว)": "Joint 4–5 (W each)",
    "ชุดแขน: เลือกโหมดแขนแล้วปิดโหมดขับ จึงไม่ต้องรวมสองตารางเสมอไป":
        "Arm set: selecting arm mode turns drive mode off, so the two tables are not always added",
    "รูปแบบภารกิจ / Duty cycle (E = Σ P·t)": "Mission profile / duty cycle (E = Σ P·t)",
    "เวลาภารกิจ (ชม.)": "Mission time (h)", "ขับเคลื่อน (%)": "Driving (%)", "โหมดขับ (W)": "Drive mode (W)",
    "โหมดแขน (W)": "Arm mode (W)", "การทำงาน": "Operation", "สลับโหมด (ไม่พร้อมกัน)": "Alternating modes",
    "ทำงานพร้อมกัน": "Simultaneous", "โหมด A: ขับเคลื่อน": "Mode A: driving", "โหมด B: แขนกล": "Mode B: arm",
    "ขับ + แขนพร้อมกัน": "Drive + arm together",
    "แยก W (กำลังขณะทำงาน) ออกจาก Wh (พลังงานสะสม)": "Keep W (power while running) apart from Wh (energy used)",
    "ถ้าทำงานพร้อมกันจริง ต้องรวมโหลดและพิจารณากระแสพีก": "If they really run together, add the loads and check the peak current",
    "ขนาดแพ็ก LFP และระยะเวลาใช้งาน": "LFP pack size and run time", "เซลล์อนุกรม (S)": "Cells in series (S)",
    "ขนาน (P)": "Parallel (P)", "กำลังไฟโหลด (W)": "Load power (W)", "ประสิทธิภาพ (%)": "Efficiency (%)",
    "เป้าหมาย (ชม.)": "Target (h)",
    "ระวังหน่วย: V × A = W (กำลัง) ไม่ใช่ Wh (พลังงาน)": "Mind the units: V × A = W (power), not Wh (energy)",
    "กราฟคายประจุ LFP (แรงดัน–เวลา)": "LFP discharge curve (voltage vs time)",
    "ความต้านทานภายในแพ็ก (mΩ)": "Pack internal resistance (mΩ)",
    "แรงดันขั้ว = OCV × 8 − I × R · กระแส I = P / V": "Terminal voltage = OCV × 8 − I × R · current I = P / V",
    "LFP แรงดันเกือบคงที่ช่วงกลาง จึงประเมิน SOC จากแรงดันอย่างเดียวได้ยาก — BMS ใช้นับประจุ (Coulomb counting)":
        "LFP voltage is almost flat mid-range, so SOC is hard to read from voltage alone — the BMS counts charge "
        "(Coulomb counting)",
    "BMS 8S: ป้องกัน OV/UV/OC/OT และถ่วงสมดุล": "BMS 8S: OV/UV/OC/OT protection and balancing",
    "เชื่อมกับตัวคำนวณระบบขับ (drive_calc)": "Link to the drive calculator (drive_calc)",
    "น้ำหนักหุ่นยนต์ (kg)": "Robot mass (kg)", "น้ำหนักบรรทุก (kg)": "Payload (kg)", "ความเร็ว (m/s)": "Speed (m/s)",
    "เวลาใช้งาน (ชม.)": "Operating time (h)", "สัดส่วนกำลังเฉลี่ย": "Average power ratio",
    "โหลดอื่น ๆ (W)": "Other loads (W)",
    "drive_calc.battery(): P เฉลี่ย = F × v × duty + โหลดอื่น": "drive_calc.battery(): P avg = F × v × duty + other loads",
}
i18n.add(EN)


def check():
    """ตรวจตัวเลขเทียบสไลด์หน้า 43–44 แล้วพิมพ์ผล"""
    pk = pack()
    rows = [("8S1P = 25.6 V × 105 Ah = 2,688 Wh", pk["wh"], 2688.0, 0.5),
            ("อุดมคติ 2.59 ชม.", runtime_h(pk["wh"], BASE_DOC_TOTAL), 2.59, 0.01),
            ("DoD 80% η 90% = 1,935 Wh", usable_wh(pk["wh"], 0.8, 0.9), 1935.0, 1.0),
            ("DoD 80% η 90% = 1.87 ชม.", runtime_h(pk["wh"], BASE_DOC_TOTAL, 0.8, 0.9), 1.87, 0.01),
            ("เป้า 2 ชม. ต้องการ 2,881 Wh", required(BASE_DOC_TOTAL, 2, 0.8, 0.9, 25.6)[0], 2881.0, 1.0),
            ("เป้า 2 ชม. ต้องการ 112.5 Ah", required(BASE_DOC_TOTAL, 2, 0.8, 0.9, 25.6)[1], 112.5, 0.1),
            ("ชุดแขนรวมจากรายการ 763.3 W", arm_budget(ARM_LOADS)[1], 763.3, 0.05),
            ("น้ำหนักเซลล์ 8 ก้อน 15.84 kg", pk["kg"], 15.84, 0.01)]
    ok = True
    for name, got, want, tol in rows:
        good = abs(got - want) <= tol
        ok &= good
        print(("✔ " if good else "✘ ") + tr(name) + f"  ({got:,.3f})")
    return ok


def main():
    if "--check" in sys.argv:
        try:
            sys.stdout.reconfigure(encoding="utf-8")
        except Exception:                      # noqa: BLE001
            pass
        sys.exit(0 if check() else 1)
    sc.run(PowerApp)


if __name__ == "__main__":
    main()
