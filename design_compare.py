"""
design_compare.py — ตารางเปรียบเทียบแบบระบบขับเคลื่อน (คำนวณล้วน ไม่มีหน้าจอ)

แต่ละตารางเป็นฟังก์ชันแยก 1 ตัว ประกาศด้วย @table(key, ชื่อ, คำอธิบาย)
  รับ Design  ->  คืนรายการแถวจาก evaluate()
เพิ่มตารางใหม่: เขียนฟังก์ชันเดียวแล้วใส่ @table เหนือฟังก์ชัน หน้าจอ (compare_view.py) จะแสดงให้เอง

สูตรแรง แรงบิด และเกียร์ใช้จาก drive_calc.py ส่วนเกณฑ์ของแต่ละระบบขับใช้ตาราง DRIVES เดียวกับแบบจำลอง 3D
"""
import csv
import math
from dataclasses import dataclass, replace

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr
from drive_calc import (G, Motor, Requirement, battery, check_gear, forces, gear_range,
                        wheel_requirements)
from drive_sim3d import DRIVES, SURFACES, Robot


@dataclass
class Design:
    """แบบหนึ่งแบบ: ข้อกำหนด + มอเตอร์ + เกียร์ + ระบบขับ"""
    req: Requirement
    motor: Motor
    gear: float
    gear_eff: float
    dtype: str


def _generic(name, watt, rpm, eff):
    """มอเตอร์ตัวอย่างทั่วไป: T = P / ω ที่รอบพิกัด, กำลังสูงสุดชั่วขณะ = 2 เท่า"""
    return Motor(name, rpm, round(watt / (rpm * 2 * math.pi / 60), 3), 2.0 * watt, eff)


# ไม่ใช่รุ่นของผู้ผลิตรายใด — ใช้เลือกขนาดคร่าว ๆ ก่อนเทียบ datasheet
MOTORS = [
    _generic("BLDC 100 W 3000 rpm", 100, 3000, 0.80),
    _generic("BLDC 200 W 3000 rpm", 200, 3000, 0.82),
    _generic("DC แปรงถ่าน 250 W 2750 rpm", 250, 2750, 0.75),
    _generic("BLDC 400 W 3000 rpm", 400, 3000, 0.85),
    _generic("BLDC 750 W 3000 rpm", 750, 3000, 0.87),
]
WHEEL_RADII = (0.06, 0.08, 0.10, 0.125, 0.15, 0.20)
GEARS = (10, 20, 30, 40, 50, 60, 80)

# คอลัมน์: (key, หัวตาราง, รูปแบบตัวเลข, ความกว้าง)
COLUMNS = [
    ("name", "แบบ", "{}", 200),
    ("result", "ผล", "{}", 70),
    ("gear", "เกียร์ (:1)", "{:g}", 70),
    ("t_need", "แรงบิดที่ต้องการ (N·m)", "{:.2f}", 145),
    ("t_have", "แรงบิดที่ได้ (N·m)", "{:.2f}", 120),
    ("t_margin", "แรงบิดเผื่อ (%)", "{:+.0f}", 105),
    ("speed", "ความเร็ว (km/h)", "{:.2f}", 105),
    ("v_margin", "ความเร็วเผื่อ (%)", "{:+.0f}", 110),
    ("power", "กำลัง/มอเตอร์ (W)", "{:.0f}", 115),
    ("slope_max", "ไต่ชันต่อเนื่อง (°)", "{:.0f}", 115),
    ("step", "ปีนขั้น (ซม.)", "{:.0f}", 85),
    ("gap", "ข้ามช่อง (ซม.)", "{:.0f}", 95),
    ("turn_r", "รัศมีเลี้ยว (ม.)", "{:.2f}", 95),
    ("energy", "แบตเตอรี่ (Wh)", "{:.0f}", 95),
    ("why", "สาเหตุที่ไม่ผ่าน", "{}", 260),
]

# กราฟแท่งใต้ตาราง: (ชื่อ, สี, ฟังก์ชันคืน % ของที่ต้องการ)
SERIES = [("แรงบิด", "#0969da", lambda x: 100 + x["t_margin"]), ("ความเร็ว", "#bf8700", lambda x: 100 + x["v_margin"])]


# ---------------------------------------------------------------- สูตรที่ใช้ทุกตาราง
def design_requirement(d):
    """ข้อกำหนดที่ปรับตามระบบขับ: Crr ของ Mecanum สูงกว่า, สายพานมีแรงต้านการเลี้ยว"""
    D = DRIVES[d.dtype]
    tracked = D["kind"] in ("track", "hybrid")
    return replace(d.req, drive="track" if tracked else "wheel", c_rr=d.req.c_rr * D["crr_k"])


def grip(d):
    """สัมประสิทธิ์แรงยึดเกาะ × สัดส่วนน้ำหนักบนล้อขับ (พื้นมาตรฐานของแบบจำลอง 3D)"""
    D = DRIVES[d.dtype]
    mu = SURFACES["req"][4 if D["kind"] in ("track", "hybrid") else 3]
    return mu * D["grip"] * D["drive_frac"]


def slope_by_grip(d):
    """ทางชันสูงสุดก่อนล้อลื่น: tanθ = μ − Crr (องศา)"""
    return math.degrees(math.atan(max(0.0, grip(d) - design_requirement(d).c_rr)))


def slope_by_torque(d):
    """ทางชันที่แรงบิดพิกัดไต่ได้ต่อเนื่องด้วยความเร็วคงที่ (ไม่รวม Safety Factor และการเลี้ยว)
    Crr·cosθ + sinθ = F / (m·g)"""
    r = design_requirement(d)
    force = d.motor.nominal_torque * d.gear * d.gear_eff * r.n_motors / r.wheel_radius
    ratio = force / (r.total_mass * G * math.hypot(1.0, r.c_rr))
    if ratio >= 1:
        return 90.0
    return math.degrees(max(0.0, math.asin(ratio) - math.atan(r.c_rr)))


def geometry_limits(d):
    """(ปีนขั้น ซม., ข้ามช่อง ซม., รัศมีเลี้ยว ม.) จากโมเดลหุ่นยนต์ตัวเดียวกับแบบจำลอง 3D"""
    rb = Robot(d.req, d.motor, d.gear, d.gear_eff, d.dtype)
    gap = rb.max_gap                      # Flipper ราบ = ข้ามช่องได้กว้างสุด
    rb.flipper = 90.0                     # Flipper ตั้ง = ปีนขั้นได้สูงสุด
    return rb.max_step * 100, gap * 100, rb.min_turn_radius


def energy_wh(d):
    """พลังงานแบตเตอรี่ทางราบ รวมประสิทธิภาพของระบบขับ (Mecanum สูญเสียที่ลูกกลิ้ง)"""
    r = design_requirement(d)
    flat = replace(r, slope_deg=0.0)
    return battery(r, forces(flat)["total"] / DRIVES[d.dtype]["eff"])["energy_wh"]


def gear_limits(d):
    """(อัตราทดต่ำสุดที่แรงบิดพอ, อัตราทดสูงสุดที่ความเร็วพอ)"""
    r = design_requirement(d)
    return gear_range(wheel_requirements(r, forces(r)), d.motor, d.gear_eff)


def balanced_gear(d):
    """อัตราทดที่เผื่อแรงบิดและความเร็วเท่ากัน = √(i_min · i_max) ปัดเป็นจำนวนเต็มถ้ายังอยู่ในช่วง"""
    lo, hi = gear_limits(d)
    g = math.sqrt(lo * hi)
    n = max(1, round(g))
    if lo <= hi and not lo <= n <= hi:
        return round(g, 2)
    return n


def evaluate(d, name, apply=None):
    """คำนวณแบบหนึ่งแบบ -> แถวของตาราง (apply = ค่าที่จะใส่ในช่องกรอกเมื่อเลือกแถวนี้)"""
    r = design_requirement(d)
    req = wheel_requirements(r, forces(r))
    c = check_gear(r, req, d.motor, d.gear, d.gear_eff)
    s_grip = slope_by_grip(d)
    step, gap, turn = geometry_limits(d)
    why = []
    if not c["torque_ok"]:
        why.append("แรงบิดไม่พอ")
    if not c["speed_ok"]:
        why.append("ความเร็วไม่พอ")
    if not c["power_ok"]:
        why.append("กำลังเกินพิกัดมอเตอร์")
    if s_grip < r.slope_deg:
        why.append("ล้อลื่นบนทางชันที่กำหนด")
    return {
        "name": name, "ok": not why, "result": "✘ ไม่ผ่าน" if why else "✔ ผ่าน", "gear": d.gear,
        "t_need": req["torque_per_motor"], "t_have": c["torque"], "t_margin": c["torque_margin"],
        "speed": c["speed"] * 3.6, "v_margin": (c["speed"] / r.velocity - 1) * 100,
        "power": req["power_per_motor"], "slope_max": min(s_grip, slope_by_torque(d)),
        "step": step, "gap": gap, "turn_r": turn, "energy": energy_wh(d),
        "why": " · ".join(why), "best": False, "apply": apply or {}, "design": d,
    }


def mark_best(rows, key):
    """ติดดาวแถวที่ผ่านและได้คะแนน key สูงสุด"""
    ok = [x for x in rows if x["ok"]]
    if ok:
        max(ok, key=key)["best"] = True
    return rows


def balance(row):
    """ค่าเผื่อที่น้อยกว่าระหว่างแรงบิดกับความเร็ว (ยิ่งสูง = แบบยิ่งสมดุล)"""
    return min(row["t_margin"], row["v_margin"])


# ---------------------------------------------------------------- ตาราง
TABLES = {}                   # key -> (ชื่อ, คำอธิบาย, ฟังก์ชัน)
NOW = " (ปัจจุบัน)"


def table(key, title, hint):
    def wrap(fn):
        TABLES[key] = (title, hint, fn)
        return fn
    return wrap


@table("gear", "อัตราทดเกียร์", "มอเตอร์เดิม เปลี่ยนอัตราทด · ★ = เผื่อแรงบิดและความเร็วสมดุลที่สุด")
def compare_gears(d):
    """เทียบอัตราทดมาตรฐาน + ค่าที่เลือกอยู่ + ค่าสมดุล"""
    gears = sorted({float(g) for g in GEARS} | {float(d.gear), float(balanced_gear(d))})
    rows = [evaluate(replace(d, gear=g), f"{g:g}:1" + (NOW if g == d.gear else ""), {"gear": g}) for g in gears]
    return mark_best(rows, balance)


@table("motor", "มอเตอร์",
       "แต่ละตัวใช้อัตราทดที่สมดุลของตัวเอง · ★ = ตัวเล็กที่สุดที่ผ่าน · ค่าตัวอย่างทั่วไป ต้องเทียบ datasheet")
def compare_motors(d):
    """เทียบมอเตอร์ปัจจุบันกับมอเตอร์ตัวอย่าง"""
    rows = [evaluate(d, "มอเตอร์ปัจจุบัน")]
    for m in MOTORS:
        x = replace(d, motor=m)
        g = balanced_gear(x)
        rows.append(evaluate(replace(x, gear=g), m.name, {
            "motor_rpm": m.nominal_speed, "motor_torque": m.nominal_torque,
            "motor_maxpower": m.max_power, "gear": g}))
    return mark_best(rows, lambda x: -x["design"].motor.nominal_torque * x["design"].motor.nominal_speed)


@table("drive", "ระบบขับเคลื่อน",
       "มวล มอเตอร์ และเกียร์เดียวกัน ต่างกันที่ระบบขับ · ปีนขั้น/ข้ามช่องเป็นเกณฑ์ประมาณของแบบจำลอง")
def compare_drives(d):
    """เทียบระบบขับทั้ง 6 แบบ"""
    return [evaluate(replace(d, dtype=k), D["name"] + (NOW if k == d.dtype else ""), {"dtype": k})
            for k, D in DRIVES.items()]


@table("radius", "รัศมีล้อ",
       "แต่ละขนาดใช้อัตราทดที่สมดุลของตัวเอง · ล้อใหญ่ปีนขั้นได้สูงขึ้นแต่ต้องใช้แรงบิดมากขึ้น")
def compare_radii(d):
    """เทียบรัศมีล้อ / sprocket"""
    rows = []
    for rad in sorted(set(WHEEL_RADII) | {d.req.wheel_radius}):
        x = replace(d, req=replace(d.req, wheel_radius=rad))
        g = balanced_gear(x)
        rows.append(evaluate(replace(x, gear=g), f"r = {rad * 100:g} cm" + (NOW if rad == d.req.wheel_radius else ""),
                             {"radius": rad, "gear": g}))
    return rows


def compare_saved(saved):
    """เทียบแบบที่ผู้ใช้บันทึกไว้: รายการ (ชื่อ, Design, ค่าที่กรอก)"""
    return [evaluate(d, name, fields) for name, d, fields in saved]


# ---------------------------------------------------------------- แสดง / ส่งออก
def cell(row, key, columns=COLUMNS):
    """ข้อความในช่องตาราง"""
    fmt = next(c[2] for c in columns if c[0] == key)
    text = tr(fmt.format(row[key]))
    return "★ " + text if key == "name" and row["best"] else text


def sort_rows(rows, key, reverse=False):
    return sorted(rows, key=lambda x: x[key], reverse=reverse)


def export_csv(path, rows, columns=COLUMNS):
    """บันทึกตารางเป็น CSV (UTF-8 BOM ให้ Excel อ่านภาษาไทยได้)"""
    keys = [c[0] for c in columns]
    with open(path, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow([tr(c[1]) for c in columns])
        for x in rows:
            w.writerow([round(x[k], 3) if isinstance(x[k], float) else tr(str(x[k])) for k in keys])


i18n.add({
    "DC แปรงถ่าน 250 W 2750 rpm": "Brushed DC 250 W 2750 rpm",
    "แบบ": "Design", "ผล": "Result", "เกียร์ (:1)": "Gear (:1)",
    "แรงบิดที่ต้องการ (N·m)": "Torque needed (N·m)", "แรงบิดที่ได้ (N·m)": "Torque (N·m)",
    "แรงบิดเผื่อ (%)": "Torque margin (%)", "ความเร็ว (km/h)": "Speed (km/h)",
    "ความเร็วเผื่อ (%)": "Speed margin (%)", "กำลัง/มอเตอร์ (W)": "Power/motor (W)",
    "ไต่ชันต่อเนื่อง (°)": "Continuous slope (°)", "ปีนขั้น (ซม.)": "Step (cm)",
    "ข้ามช่อง (ซม.)": "Gap (cm)", "รัศมีเลี้ยว (ม.)": "Turn radius (m)",
    "แบตเตอรี่ (Wh)": "Battery (Wh)", "สาเหตุที่ไม่ผ่าน": "Why it fails",
    "✘ ไม่ผ่าน": "✘ Fail", "✔ ผ่าน": "✔ Pass", "แรงบิดไม่พอ": "not enough torque",
    "ความเร็วไม่พอ": "too slow", "กำลังเกินพิกัดมอเตอร์": "over motor max power",
    "ล้อลื่นบนทางชันที่กำหนด": "wheels slip on the required slope",
    "อัตราทดเกียร์": "Gear ratio", "มอเตอร์": "Motor", "รัศมีล้อ": "Wheel radius",
    "มอเตอร์ปัจจุบัน": "Current motor", "(ปัจจุบัน)": "(current)",
    "มอเตอร์เดิม เปลี่ยนอัตราทด · ★ = เผื่อแรงบิดและความเร็วสมดุลที่สุด":
        "Same motor, different ratios · ★ = best balance of torque and speed margin",
    "แต่ละตัวใช้อัตราทดที่สมดุลของตัวเอง · ★ = ตัวเล็กที่สุดที่ผ่าน · ค่าตัวอย่างทั่วไป ต้องเทียบ datasheet":
        "Each motor uses its own balanced ratio · ★ = smallest that passes · generic values, check the datasheet",
    "มวล มอเตอร์ และเกียร์เดียวกัน ต่างกันที่ระบบขับ · ปีนขั้น/ข้ามช่องเป็นเกณฑ์ประมาณของแบบจำลอง":
        "Same mass, motor and gear, different drive type · step/gap limits are the simulator's estimates",
    "แต่ละขนาดใช้อัตราทดที่สมดุลของตัวเอง · ล้อใหญ่ปีนขั้นได้สูงขึ้นแต่ต้องใช้แรงบิดมากขึ้น":
        "Each size uses its own balanced ratio · bigger wheels climb higher steps but need more torque",
})
