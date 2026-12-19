"""
drone_design.py — คำนวณออกแบบโดรนหลายใบพัดและตารางเปรียบเทียบ (คำนวณล้วน ไม่มีหน้าจอ)

สูตรหลัก (ค่าประมาณขั้นออกแบบเบื้องต้น ต้องเทียบตารางแรงขับของผู้ผลิตมอเตอร์ก่อนสร้างจริง)
  กำลังลอยนิ่งต่อใบพัด  P = T^1.5 / √(2ρA) / η          (momentum theory, η รวมใบพัดและมอเตอร์)
  แรงขับสูงสุด          ค่าน้อยสุดของ: รอบมอเตอร์ (Ct ρ n² D⁴) · กำลังมอเตอร์ · กระแสที่แบตจ่ายได้
  เวลาบิน              = พลังงานแบต × 80% / (กำลังลอยนิ่ง + อุปกรณ์)
  ลมสูงสุด              แรงต้านอากาศ = น้ำหนัก × tan(มุมเอียงสูงสุด)

ตารางใหม่: เขียนฟังก์ชันเดียวแล้วใส่ @table เหนือฟังก์ชัน (แบบเดียวกับ design_compare.py)
"""
import math
from dataclasses import asdict, dataclass, replace

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

G, RHO = 9.81, 1.225
ETA = 0.50                                       # figure of merit ≈ 0.65 × มอเตอร์+ESC ≈ 0.77
CT = 0.10                                        # สัมประสิทธิ์แรงขับใบพัดทั่วไป (T = Ct ρ n² D⁴)
RPM_LOAD = 0.80                                  # รอบจริงเมื่อมีโหลด เทียบกับ KV × V
V_CELL = 3.7
WH_PER_KG = 160.0                                # แพ็ก LiPo รวมสายและปลอก
USABLE = 0.80                                    # ใช้แบต 80% เก็บ 20% ไว้กลับบ้าน
TW_MIN = 2.0                                     # T/W ขั้นต่ำให้ควบคุมได้ดีในลม
TIP_MAX = 200.0                                  # ความเร็วปลายใบสูงสุด (m/s)
TILT_MAX = math.radians(35)


@dataclass(frozen=True)
class DroneDesign:
    payload: float = 0.5                         # กล้อง/อุปกรณ์ที่บรรทุก (kg)
    frame: float = 0.9                           # โครง ขาตั้ง บอร์ดควบคุม (kg)
    rotors: int = 4
    prop: float = 13.0                           # เส้นผ่านศูนย์กลางใบพัด (นิ้ว)
    kv: float = 400.0                            # รอบต่อนาทีต่อโวลต์
    p_max: float = 400.0                         # กำลังไฟฟ้าสูงสุดต่อมอเตอร์ (W)
    motor_g: float = 130.0                       # มอเตอร์ + ESC + ใบพัด ต่อชุด (g)
    cells: int = 6
    ah: float = 8.0
    c_rate: float = 20.0
    avionics: float = 12.0                       # กล้อง วิทยุ คอมพิวเตอร์ (W)
    t_req: float = 20.0                          # เวลาบินที่ต้องการ (นาที)
    wind_req: float = 10.0                       # ลมที่ต้องทนได้ (m/s)


# ช่องกรอก: (ชื่อ, ป้าย, ต่ำสุด, สูงสุด, ขั้น)
FIELDS = [
    ("payload", "น้ำหนักบรรทุก (kg)", 0, 10, 0.1), ("frame", "โครงและบอร์ดควบคุม (kg)", 0.1, 15, 0.1),
    ("rotors", "จำนวนใบพัด (4/6/8)", 4, 8, 2), ("prop", "ใบพัด (นิ้ว)", 4, 32, 1),
    ("kv", "KV มอเตอร์ (rpm/V)", 80, 3000, 20), ("p_max", "กำลังสูงสุด/มอเตอร์ (W)", 20, 3000, 20),
    ("motor_g", "มอเตอร์+ESC+ใบพัด/ชุด (g)", 10, 1000, 10), ("cells", "แบตเตอรี่ (S)", 2, 14, 1),
    ("ah", "ความจุแบต (Ah)", 0.5, 50, 0.5), ("c_rate", "อัตราคายประจุ (C)", 3, 100, 1),
    ("avionics", "อุปกรณ์ไฟฟ้า (W)", 0, 200, 1), ("t_req", "เวลาบินที่ต้องการ (นาที)", 1, 90, 1),
    ("wind_req", "ลมที่ต้องทน (m/s)", 0, 25, 1),
]


def make_design(values):
    """dict จากช่องกรอก → DroneDesign (จำกัดค่าให้อยู่ในช่วง จำนวนใบพัดเป็นเลขคู่ 4–8)"""
    out = {}
    for key, _label, lo, hi, _step in FIELDS:
        v = max(lo, min(hi, float(values[key])))
        out[key] = v
    out["cells"] = round(out["cells"])
    out["rotors"] = min((4, 6, 8), key=lambda n: abs(n - out["rotors"]))
    return DroneDesign(**out)


# ---------------------------------------------------------------- สูตร
def prop_m(d):
    return d.prop * 0.0254


def disk_k(d):
    """√(2ρA) ของใบพัดหนึ่งใบ"""
    return math.sqrt(2 * RHO * math.pi * prop_m(d) ** 2 / 4)


def volts(d):
    return d.cells * V_CELL


def energy(d):
    return volts(d) * d.ah


def masses(d):
    """น้ำหนักแต่ละส่วน (kg)"""
    return {"payload": d.payload, "frame": d.frame, "motors": d.rotors * d.motor_g / 1000,
            "battery": energy(d) / WH_PER_KG}


def power_for(d, thrust):
    """กำลังไฟฟ้าต่อใบพัดที่ให้แรงขับ thrust (N)"""
    return thrust ** 1.5 / disk_k(d) / ETA


def thrust_for(d, power):
    return (power * ETA * disk_k(d)) ** (2 / 3)


def rpm_thrust(d):
    """แรงขับที่รอบสูงสุดของมอเตอร์ (N) และรอบต่อวินาที"""
    n = d.kv * volts(d) * RPM_LOAD / 60
    return CT * RHO * n ** 2 * prop_m(d) ** 4, n


def max_thrust(d):
    """(แรงขับสูงสุดต่อใบพัด N, สิ่งที่จำกัด)"""
    battery_w = volts(d) * d.ah * d.c_rate / d.rotors
    return min((rpm_thrust(d)[0], "รอบมอเตอร์ (KV × V)"), (thrust_for(d, d.p_max), "กำลังมอเตอร์"),
               (thrust_for(d, battery_w), "กระแสแบตเตอรี่"))


def balanced_kv(d):
    """KV ที่รอบสูงสุดให้แรงขับเท่ากับที่กำลังมอเตอร์ทำได้พอดี"""
    n = math.sqrt(thrust_for(d, d.p_max) / (CT * RHO * prop_m(d) ** 4))
    return max(80, round(n * 60 / (volts(d) * RPM_LOAD) / 10) * 10)


def arm_length(d):
    """ระยะศูนย์กลาง–มอเตอร์ ที่ใบพัดไม่ชนกัน (เว้น 10%)"""
    return 1.1 * prop_m(d) / (2 * math.sin(math.pi / d.rotors))


def performance(d):
    """ผลคำนวณทั้งหมดของแบบหนึ่งแบบ"""
    mass = sum(masses(d).values())
    w = mass * G
    t_max, limit = max_thrust(d)
    tw = t_max * d.rotors / w
    hover = power_for(d, w / d.rotors) * d.rotors + d.avionics
    minutes = energy(d) * USABLE / hover * 60 if tw > 1 else 0.0
    tilt = min(TILT_MAX, math.acos(min(1.0, 1 / (0.8 * tw)))) if tw > 1.25 else 0.0     # เหลือแรงขับ 20% ไว้ทรงตัว
    cda = 0.031 * mass ** (2 / 3)                # พื้นที่ต้านอากาศประมาณตามขนาด
    v_max = math.sqrt(2 * w * math.tan(tilt) / (RHO * cda))
    thrust_rpm, n = rpm_thrust(d)
    return {"mass": mass, "t_max": t_max, "limit": limit, "tw": tw, "hover_w": hover, "minutes": minutes,
            "tilt": tilt, "v_max": v_max, "throttle": 100 * math.sqrt(w / d.rotors / thrust_rpm),
            "amps": hover / volts(d), "amps_max": power_for(d, t_max) * d.rotors / volts(d),
            "amps_limit": d.ah * d.c_rate, "tip": math.pi * prop_m(d) * n * math.sqrt(min(1.0, t_max / thrust_rpm)),
            "span": 2 * arm_length(d) + prop_m(d)}


def flight_spec(d):
    """ค่าที่แบบจำลองบินใช้ (drone_sim.Drone.set_spec)"""
    p = performance(d)
    tilt = max(p["tilt"], math.radians(3))
    v = max(p["v_max"], 1.0)
    up = max(0.5, min(6.0, 2.5 * (p["tw"] - 1)))
    slow = {"v": min(6.0, 0.6 * v), "tilt": min(tilt, math.radians(25)), "up": min(4.0, up), "down": 3.0}
    return {"modes": {"P": slow, "S": {"v": min(20.0, 0.85 * v), "tilt": tilt, "up": up, "down": 4.0}, "A": dict(slow)},
            "drain": 100 * USABLE / (p["minutes"] * 60) if p["minutes"] else 1.0,
            "drag": G * math.tan(tilt) / v, "flyable": p["tw"] > 1.1, "rotors": d.rotors, "arm": arm_length(d),
            "prop_r": prop_m(d) / 2, "payload": d.payload}


# ---------------------------------------------------------------- ตาราง
COLUMNS = [
    ("name", "แบบ", "{}", 180), ("result", "ผล", "{}", 80), ("mass", "น้ำหนักบิน (kg)", "{:.2f}", 115),
    ("tw", "แรงขับ/น้ำหนัก (T/W)", "{:.2f}", 150), ("throttle", "คันเร่งลอยนิ่ง (%)", "{:.0f}", 130),
    ("minutes", "เวลาบิน (นาที)", "{:.1f}", 110), ("wind", "ลมสูงสุด (m/s)", "{:.1f}", 110),
    ("hover_w", "กำลังลอยนิ่ง (W)", "{:.0f}", 125), ("amps_max", "กระแสสูงสุด (A)", "{:.0f}", 120),
    ("span", "กว้างรวมใบพัด (ซม.)", "{:.0f}", 140), ("limit", "แรงขับถูกจำกัดโดย", "{}", 160),
    ("why", "สาเหตุที่ไม่ผ่าน", "{}", 280),
]
# กราฟแท่ง: (ชื่อ, สี, ฟังก์ชันคืน % ของที่ต้องการ)
SERIES = [("T/W", "#0969da", lambda x: 100 * x["tw"] / TW_MIN),
          ("เวลาบิน", "#bf8700", lambda x: 100 * x["minutes"] / x["design"].t_req),
          ("ทนลม", "#8250df", lambda x: 100 * x["wind"] / max(x["design"].wind_req, 0.1))]
NOW = " (ปัจจุบัน)"
TABLES = {}


def table(key, title, hint):
    def wrap(fn):
        TABLES[key] = (title, hint, fn)
        return fn
    return wrap


def evaluate(d, name, apply=None):
    """แบบหนึ่งแบบ → แถวของตาราง"""
    p = performance(d)
    why = []
    if p["tw"] < TW_MIN:
        why.append("แรงขับไม่พอ (T/W < 2)")
    if p["minutes"] < d.t_req:
        why.append("เวลาบินไม่พอ")
    if p["v_max"] < d.wind_req:
        why.append("ทนลมไม่พอ")
    if p["tip"] > TIP_MAX:
        why.append("ปลายใบพัดเร็วเกิน 200 m/s")
    return {**p, "name": name, "ok": not why, "result": "✘ ไม่ผ่าน" if why else "✔ ผ่าน", "wind": p["v_max"],
            "span": p["span"] * 100, "why": " · ".join(why), "best": False, "apply": apply or {}, "design": d}


def _sweep(d, key, values, label, also=None, best="minutes"):
    """เปลี่ยนค่า key ทีละค่า · also(design) = ค่าอื่นที่ปรับตาม · ★ = แถวที่ผ่านและมีค่า best สูงสุด"""
    rows = []
    for v in sorted(set(values) | {getattr(d, key)}):
        x = replace(d, **{key: v})
        extra = also(x) if also and v != getattr(d, key) else {}
        rows.append(evaluate(replace(x, **extra), label(v) + (NOW if v == getattr(d, key) else ""), {key: v, **extra}))
    ok = [r for r in rows if r["ok"]]
    if ok:
        max(ok, key=lambda r: r[best])["best"] = True
    return rows


@table("battery", "ความจุแบต", "แบตใหญ่ขึ้นหนักขึ้น เวลาบินจึงเพิ่มช้าลงเรื่อย ๆ · ★ = ผ่านและบินนานที่สุด")
def compare_battery(d):
    return _sweep(d, "ah", (4.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0), lambda v: f"{d.cells}S {v:g} Ah")


@table("prop", "ขนาดใบพัด", "ใบใหญ่กินไฟน้อยลงแต่โดรนกว้างขึ้น · แต่ละขนาดใช้ KV ที่พอดีกับกำลังมอเตอร์")
def compare_props(d):
    return _sweep(d, "prop", (9.0, 10.0, 11.0, 13.0, 15.0, 17.0, 20.0), lambda v: f"{v:g} in",
                  lambda x: {"kv": balanced_kv(x)})


@table("rotors", "จำนวนใบพัด", "6–8 ใบยกได้มากขึ้นและยังทรงตัวได้เมื่อมอเตอร์เสีย 1 ตัว แต่หนักและกว้างขึ้น")
def compare_rotors(d):
    return _sweep(d, "rotors", (4, 6, 8), lambda v: f"{ {4: 'Quad', 6: 'Hexa', 8: 'Octo'}[v] } × {v}")


@table("kv", "KV มอเตอร์", "KV ต่ำเกิน = รอบไม่พอ · สูงเกิน = มอเตอร์เต็มกำลังก่อนถึงรอบสูงสุด แรงขับไม่เพิ่ม")
def compare_kv(d):
    b = balanced_kv(d)
    return _sweep(d, "kv", {round(b * k / 10) * 10 for k in (0.6, 0.75, 0.9, 1.0, 1.2, 1.5)}, lambda v: f"{v:g} KV")


@table("payload", "น้ำหนักบรรทุก", "โดรนลำนี้บรรทุกได้เท่าไรก่อนจะไม่ผ่านข้อกำหนด · ★ = หนักที่สุดที่ยังผ่าน")
def compare_payload(d):
    return _sweep(d, "payload", (0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0), lambda v: f"{v:g} kg", best="mass")


def compare_saved(saved):
    return [evaluate(d, name, fields) for name, d, fields in saved]


def fields_of(d):
    return asdict(d)


i18n.add({
    "น้ำหนักบรรทุก (kg)": "Payload (kg)", "โครงและบอร์ดควบคุม (kg)": "Frame and controller (kg)",
    "จำนวนใบพัด (4/6/8)": "Rotors (4/6/8)", "ใบพัด (นิ้ว)": "Propeller (inch)", "KV มอเตอร์ (rpm/V)": "Motor KV (rpm/V)",
    "กำลังสูงสุด/มอเตอร์ (W)": "Max power/motor (W)", "มอเตอร์+ESC+ใบพัด/ชุด (g)": "Motor+ESC+prop, each (g)",
    "แบตเตอรี่ (S)": "Battery (S)", "ความจุแบต (Ah)": "Battery capacity (Ah)",
    "อัตราคายประจุ (C)": "Discharge rate (C)", "อุปกรณ์ไฟฟ้า (W)": "Electronics (W)",
    "เวลาบินที่ต้องการ (นาที)": "Required flight time (min)", "ลมที่ต้องทน (m/s)": "Required wind limit (m/s)",
    "รอบมอเตอร์ (KV × V)": "motor rpm (KV × V)", "กำลังมอเตอร์": "motor power", "กระแสแบตเตอรี่": "battery current",
    "น้ำหนักบิน (kg)": "Take-off mass (kg)", "แรงขับ/น้ำหนัก (T/W)": "Thrust/weight (T/W)",
    "คันเร่งลอยนิ่ง (%)": "Hover throttle (%)", "เวลาบิน (นาที)": "Flight time (min)", "ลมสูงสุด (m/s)": "Max wind (m/s)",
    "กำลังลอยนิ่ง (W)": "Hover power (W)", "กระแสสูงสุด (A)": "Max current (A)",
    "กว้างรวมใบพัด (ซม.)": "Overall width (cm)", "แรงขับถูกจำกัดโดย": "Thrust limited by",
    "เวลาบิน": "Flight time", "ทนลม": "Wind", "แรงขับไม่พอ (T/W < 2)": "not enough thrust (T/W < 2)",
    "เวลาบินไม่พอ": "flight time too short", "ทนลมไม่พอ": "wind limit too low",
    "ปลายใบพัดเร็วเกิน 200 m/s": "blade tips over 200 m/s",
    "ความจุแบต": "Battery capacity", "ขนาดใบพัด": "Propeller size", "จำนวนใบพัด": "Rotor count",
    "KV มอเตอร์": "Motor KV", "น้ำหนักบรรทุก": "Payload",
    "แบตใหญ่ขึ้นหนักขึ้น เวลาบินจึงเพิ่มช้าลงเรื่อย ๆ · ★ = ผ่านและบินนานที่สุด":
        "A bigger battery is heavier, so flight time grows less and less · ★ = passes and flies longest",
    "ใบใหญ่กินไฟน้อยลงแต่โดรนกว้างขึ้น · แต่ละขนาดใช้ KV ที่พอดีกับกำลังมอเตอร์":
        "Bigger props use less power but widen the drone · each size uses the KV that suits the motor power",
    "6–8 ใบยกได้มากขึ้นและยังทรงตัวได้เมื่อมอเตอร์เสีย 1 ตัว แต่หนักและกว้างขึ้น":
        "6–8 rotors lift more and can survive one motor failure, but are heavier and wider",
    "KV ต่ำเกิน = รอบไม่พอ · สูงเกิน = มอเตอร์เต็มกำลังก่อนถึงรอบสูงสุด แรงขับไม่เพิ่ม":
        "KV too low = not enough rpm · too high = motor hits its power limit first, no extra thrust",
    "โดรนลำนี้บรรทุกได้เท่าไรก่อนจะไม่ผ่านข้อกำหนด · ★ = หนักที่สุดที่ยังผ่าน":
        "How much this drone can carry before it fails the requirements · ★ = heaviest that passes",
})
