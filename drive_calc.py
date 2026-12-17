"""
drive_calc.py — โปรแกรมคำนวณระบบขับเคลื่อนหุ่นยนต์ภาคพื้น (ล้อ / สายพาน)
อ้างอิงแนวคิดจากเอกสาร "การออกแบบระบบขับเคลื่อนหุ่นยนต์" (สทป.) หน่วยที่ 2

ขั้นตอน:
  1) แรงต้าน (Rolling + Grade + Acceleration [+ Skid-steer turning สำหรับสายพาน])
  2) แรงบิดที่ล้อ/sprocket (คูณ Safety Factor, แบ่งตามจำนวนมอเตอร์)
  3) รอบล้อ และกำลังที่ต้องการ
  4) ช่วงอัตราทดเกียร์ที่ใช้ได้ (เงื่อนไขแรงบิด และเงื่อนไขความเร็ว)
  5) ตรวจสอบมอเตอร์ + เกียร์ที่เลือก
  6) แรงบิดแขน Flipper
  7) ประมาณขนาดแบตเตอรี่

วิธีใช้:
  python drive_calc.py                      # ใช้ค่าโจทย์ตัวอย่างในเอกสาร
  python drive_calc.py --gear 36            # ลองอัตราทดอื่น
  python drive_calc.py --drive track --track-length 0.6 --track-width 0.34
  python drive_calc.py --help               # ดูพารามิเตอร์ทั้งหมด
"""
import argparse
import builtins
import math
import sys
from dataclasses import dataclass

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr

G = 9.81  # m/s^2


# ---------------------------------------------------------------- ข้อมูลนำเข้า
@dataclass
class Requirement:
    robot_mass: float = 35.0        # kg
    payload: float = 30.0           # kg
    wheel_radius: float = 0.1       # m (ล้อ หรือ sprocket สายพาน)
    slope_deg: float = 17.0         # องศา
    c_rr: float = 0.2               # สัมประสิทธิ์แรงต้านการหมุน
    velocity: float = 1.0           # m/s
    accel_time: float = 3.0         # s (0 -> ความเร็วสูงสุด)
    safety_factor: float = 1.5
    n_motors: int = 2               # จำนวนมอเตอร์ขับ (ซ้าย/ขวา = 2)
    drive: str = "wheel"            # "wheel" หรือ "track"
    # เฉพาะสายพาน (skid-steer turning)
    track_length: float = 0.6       # m ความยาวสายพานที่สัมผัสพื้น L
    track_width: float = 0.34       # m ระยะห่างกึ่งกลางสายพานซ้าย-ขวา B
    mu_turn: float = 0.5            # สัมประสิทธิ์แรงต้านด้านข้างขณะเลี้ยว
    # แบตเตอรี่
    operating_time: float = 2.0     # hr
    duty: float = 0.4               # สัดส่วนกำลังเฉลี่ยเทียบกับกำลังทางราบเต็มความเร็ว
    hotel_load: float = 40.0        # W กล้อง/คอมพิวเตอร์/วิทยุ
    battery_voltage: float = 24.0   # V
    dod: float = 0.8                # Depth of Discharge ที่ยอมให้ใช้

    @property
    def total_mass(self) -> float:
        return self.robot_mass + self.payload


@dataclass
class Motor:
    name: str = "BLDC 150 W 24 V (ตามเอกสาร)"
    nominal_speed: float = 5000.0   # rpm
    nominal_torque: float = 0.879   # N·m
    max_power: float = 460.0        # W
    efficiency: float = 0.82


@dataclass
class Flipper:
    mass_lifted: float = 20.0       # kg น้ำหนักที่แขนต้องยก
    cg_distance: float = 0.25       # m ระยะแนวราบจากจุดหมุนถึง CG


# ---------------------------------------------------------------- การคำนวณ
def forces(r: Requirement) -> dict:
    th = math.radians(r.slope_deg)
    m = r.total_mass
    f = {
        "rolling": r.c_rr * m * G * math.cos(th),
        "grade": m * G * math.sin(th),
        "accel": m * (r.velocity / r.accel_time),
    }
    if r.drive == "track":
        # แบบจำลองอย่างง่าย: โมเมนต์ต้านการเลี้ยว M = mu·W·L/4
        # แรงที่สายพานแต่ละข้างต้องเพิ่ม = M / B
        w = m * G * math.cos(th)
        f["turning"] = r.mu_turn * w * r.track_length / (4 * r.track_width)
    f["total"] = sum(f.values())
    return f


def wheel_requirements(r: Requirement, f: dict) -> dict:
    torque_total = f["total"] * r.wheel_radius
    torque_sf = torque_total * r.safety_factor
    per_motor = torque_sf / r.n_motors
    rpm = r.velocity * 60 / (2 * math.pi * r.wheel_radius)
    power = f["total"] * r.velocity
    return {
        "torque_total": torque_total,
        "torque_sf": torque_sf,
        "torque_per_motor": per_motor,
        "wheel_rpm": rpm,
        "power": power,
        "power_per_motor": power / r.n_motors,
    }


def gear_range(req: dict, mot: Motor, gear_eff: float) -> tuple:
    i_min = req["torque_per_motor"] / (mot.nominal_torque * gear_eff)
    i_max = mot.nominal_speed / req["wheel_rpm"]
    return i_min, i_max


def validate(r: Requirement, mot: Motor, gear: float, gear_eff: float):
    """ตรวจค่านำเข้า ถ้าผิดจะ raise ValueError พร้อมข้อความภาษาไทย"""
    checks = [
        (r.robot_mass + r.payload > 0, "มวลรวมต้องมากกว่า 0"),
        (r.robot_mass >= 0 and r.payload >= 0, "มวลและ payload ต้องไม่ติดลบ"),
        (r.wheel_radius > 0, "รัศมีล้อต้องมากกว่า 0"),
        (0 <= r.slope_deg <= 60, "ทางชันต้องอยู่ระหว่าง 0–60 องศา"),
        (r.c_rr >= 0, "Crr ต้องไม่ติดลบ"),
        (r.velocity > 0, "ความเร็วต้องมากกว่า 0"),
        (r.accel_time > 0, "เวลาเร่งต้องมากกว่า 0"),
        (r.safety_factor >= 1, "Safety Factor ต้อง ≥ 1"),
        (r.n_motors >= 1, "จำนวนมอเตอร์ต้อง ≥ 1"),
        (r.track_length > 0 and r.track_width > 0, "ขนาดสายพาน L และ B ต้องมากกว่า 0"),
        (r.mu_turn >= 0, "μ ตอนเลี้ยวต้องไม่ติดลบ"),
        (r.operating_time > 0, "เวลาใช้งานต้องมากกว่า 0"),
        (mot.nominal_speed > 0 and mot.nominal_torque > 0 and mot.max_power > 0,
         "ค่ามอเตอร์ (รอบ แรงบิด กำลัง) ต้องมากกว่า 0"),
        (gear > 0, "อัตราทดต้องมากกว่า 0"),
        (0 < gear_eff <= 1, "ประสิทธิภาพเกียร์ต้องอยู่ระหว่าง 0–1"),
    ]
    for ok, msg in checks:
        if not ok:
            raise ValueError(msg)


def check_gear(r: Requirement, req: dict, mot: Motor, i: float, gear_eff: float) -> dict:
    torque = mot.nominal_torque * i * gear_eff
    wheel_rpm = mot.nominal_speed / i
    v = wheel_rpm * 2 * math.pi * r.wheel_radius / 60
    return {
        "torque": torque,
        "torque_ok": torque >= req["torque_per_motor"],
        "torque_margin": ((torque / req["torque_per_motor"] - 1) * 100
                          if req["torque_per_motor"] > 0 else float("inf")),
        "speed": v,
        "speed_ok": v >= r.velocity,
        "power_ok": req["power_per_motor"] <= mot.max_power,
    }


def flipper_torque(fl: Flipper, sf: float) -> float:
    return fl.mass_lifted * G * fl.cg_distance * sf


def battery(r: Requirement, f_flat_total: float) -> dict:
    p_drive = f_flat_total * r.velocity
    p_avg = p_drive * r.duty + r.hotel_load
    energy_wh = p_avg * r.operating_time / r.dod
    return {"p_avg": p_avg, "energy_wh": energy_wh,
            "capacity_ah": energy_wh / r.battery_voltage}


# ---------------------------------------------------------------- แสดงผล
def print(*args, **kw):                                   # noqa: A001 — แปลทุกบรรทัดที่พิมพ์
    builtins.print(*(tr(x) if isinstance(x, str) else x for x in args), **kw)


def line(label, value, unit="", width=42):
    print(f"  {tr(label):<{width}} {value:>10} {unit}")


def report(r: Requirement, mot: Motor, fl: Flipper, gear: float, gear_eff: float):
    f = forces(r)
    req = wheel_requirements(r, f)

    print("=" * 66)
    print(" โปรแกรมคำนวณระบบขับเคลื่อนหุ่นยนต์  |  ระบบ:",
          "ล้อ (Wheel)" if r.drive == "wheel" else "สายพาน (Track, skid-steer)")
    print("=" * 66)
    print("[ข้อมูลนำเข้า]")
    line("มวลรวม (หุ่น + payload)", f"{r.total_mass:.1f}", "kg")
    line("รัศมีล้อ / sprocket", f"{r.wheel_radius:.3f}", "m")
    line("ทางชัน", f"{r.slope_deg:.1f}", "deg")
    line("ความเร็วเป้าหมาย", f"{r.velocity:.2f}", f"m/s ({r.velocity*3.6:.2f} km/h)")
    line("Safety Factor / จำนวนมอเตอร์", f"{r.safety_factor} / {r.n_motors}")

    print("\n[1] แรงต้าน")
    names = {"rolling": "Rolling  F_r = Crr·m·g·cosθ",
             "grade": "Grade    F_g = m·g·sinθ",
             "accel": "Accel    F_a = m·v/t",
             "turning": "Turning  F_t = μ·W·L/(4B)"}
    for k, label in names.items():
        if k in f:
            pct = f[k] / f["total"] * 100
            line(label, f"{f[k]:.1f}", f"N  ({pct:4.1f}%)")
    line("รวม F_total", f"{f['total']:.1f}", "N")

    print("\n[2] แรงบิดและรอบที่ล้อ")
    line("แรงบิดรวม T = F·r", f"{req['torque_total']:.2f}", "N·m")
    line("แรงบิดรวม × SF", f"{req['torque_sf']:.2f}", "N·m")
    line("แรงบิดต่อมอเตอร์", f"{req['torque_per_motor']:.2f}", "N·m")
    line("รอบล้อ n = v·60/(2πr)", f"{req['wheel_rpm']:.1f}", "rpm")
    line("กำลังรวม P = F·v", f"{req['power']:.1f}", "W")
    line("กำลังต่อมอเตอร์", f"{req['power_per_motor']:.1f}", "W")

    print(f"\n[3] มอเตอร์: {mot.name}")
    i_min, i_max = gear_range(req, mot, gear_eff)
    line(f"อัตราทดต่ำสุด (แรงบิดพอ, η={gear_eff})", f"{i_min:.1f}", ": 1")
    line("อัตราทดสูงสุด (ความเร็วพอ)", f"{i_max:.1f}", ": 1")
    if i_min <= i_max:
        print(f"  -> เลือกอัตราทดในช่วง {math.ceil(i_min)}–{math.floor(i_max)} : 1")
    else:
        print("  -> ไม่มีอัตราทดที่ผ่านทั้งสองเงื่อนไข: ต้องเปลี่ยนมอเตอร์/ล้อ/ข้อกำหนด")

    print(f"\n[4] ตรวจสอบอัตราทดที่เลือก {gear}:1")
    c = check_gear(r, req, mot, gear, gear_eff)
    ok = lambda b: tr("ผ่าน" if b else "ไม่ผ่าน")
    line("แรงบิดที่ล้อต่อมอเตอร์", f"{c['torque']:.2f}",
         f"N·m  [{ok(c['torque_ok'])}, {c['torque_margin']:+.1f}%]")
    line("ความเร็วที่รอบ nominal", f"{c['speed']:.2f}",
         f"m/s ({c['speed']*3.6:.2f} km/h) [{ok(c['speed_ok'])}]")
    line("กำลังต่อมอเตอร์ ≤ Max power", f"{req['power_per_motor']:.0f}",
         f"W  [{ok(c['power_ok'])}]")
    if req["power_per_motor"] > mot.max_power * 0.5:
        print("  หมายเหตุ: ไต่ชันเต็มความเร็วใช้กำลังสูงกว่าพิกัดต่อเนื่อง"
              " ใช้ได้ระยะสั้นหรือลดความเร็วขณะไต่")

    print("\n[5] ตารางเปรียบเทียบอัตราทด")
    print(f"  {'i':>5} {'Torque(N·m)':>12} {'v(km/h)':>9}  แรงบิด  ความเร็ว")
    for i in sorted({10, 20, 30, 36, 40, 50, 60, gear}):
        c = check_gear(r, req, mot, i, gear_eff)
        print(f"  {i:>5g} {c['torque']:>12.2f} {c['speed']*3.6:>9.2f}  "
              f"{ok(c['torque_ok']):<7} {ok(c['speed_ok'])}")

    print("\n[6] แขน Flipper  T = m·g·d·SF")
    line(f"ยก {fl.mass_lifted} kg, CG ห่างจุดหมุน {fl.cg_distance} m",
         f"{flipper_torque(fl, r.safety_factor):.1f}", "N·m")

    print("\n[7] ประมาณแบตเตอรี่ (ทางราบ)")
    flat = Requirement(**{**r.__dict__, "slope_deg": 0.0})
    b = battery(r, forces(flat)["total"])
    line("กำลังเฉลี่ย (ขับ×duty + hotel load)", f"{b['p_avg']:.1f}", "W")
    line(f"พลังงาน ({r.operating_time} h, DoD {r.dod})", f"{b['energy_wh']:.0f}", "Wh")
    line(f"ความจุที่ {r.battery_voltage:.0f} V", f"{b['capacity_ah']:.1f}", "Ah")
    print("=" * 66)
    print(f"{WM:>66}")


# ---------------------------------------------------------------- main
def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    except Exception:
        pass
    if "--lang" in sys.argv[1:-1]:               # ตั้งภาษาก่อนสร้างข้อความ help
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    d = Requirement()
    p = argparse.ArgumentParser(description=tr("คำนวณระบบขับเคลื่อนหุ่นยนต์"), epilog=WM)
    p.add_argument("--lang", choices=["th", "en"], help="th / en")
    p.add_argument("--mass", type=float, default=d.robot_mass, help=tr("มวลหุ่น kg"))
    p.add_argument("--payload", type=float, default=d.payload, help="payload kg")
    p.add_argument("--radius", type=float, default=d.wheel_radius, help=tr("รัศมีล้อ m"))
    p.add_argument("--slope", type=float, default=d.slope_deg, help=tr("ทางชัน องศา"))
    p.add_argument("--crr", type=float, default=d.c_rr, help=tr("สปส.แรงต้านการหมุน"))
    p.add_argument("--velocity", type=float, default=d.velocity, help="m/s")
    p.add_argument("--accel-time", type=float, default=d.accel_time, help="s")
    p.add_argument("--sf", type=float, default=d.safety_factor, help="Safety Factor")
    p.add_argument("--motors", type=int, default=d.n_motors, help=tr("จำนวนมอเตอร์ขับ"))
    p.add_argument("--drive", choices=["wheel", "track"], default=d.drive)
    p.add_argument("--track-length", type=float, default=d.track_length)
    p.add_argument("--track-width", type=float, default=d.track_width)
    p.add_argument("--mu-turn", type=float, default=d.mu_turn)
    p.add_argument("--hours", type=float, default=d.operating_time, help=tr("ชั่วโมงใช้งาน"))
    p.add_argument("--gear", type=float, default=30.0, help=tr("อัตราทดที่ต้องการตรวจสอบ"))
    p.add_argument("--gear-eff", type=float, default=0.9, help=tr("ประสิทธิภาพเกียร์"))
    p.add_argument("--motor-rpm", type=float, default=5000.0)
    p.add_argument("--motor-torque", type=float, default=0.879)
    p.add_argument("--motor-maxpower", type=float, default=460.0)
    p.add_argument("--flipper-mass", type=float, default=20.0)
    p.add_argument("--flipper-cg", type=float, default=0.25)
    a = p.parse_args()

    r = Requirement(robot_mass=a.mass, payload=a.payload, wheel_radius=a.radius,
                    slope_deg=a.slope, c_rr=a.crr, velocity=a.velocity,
                    accel_time=a.accel_time, safety_factor=a.sf, n_motors=a.motors,
                    drive=a.drive, track_length=a.track_length,
                    track_width=a.track_width, mu_turn=a.mu_turn,
                    operating_time=a.hours)
    mot = Motor(nominal_speed=a.motor_rpm, nominal_torque=a.motor_torque,
                max_power=a.motor_maxpower)
    fl = Flipper(mass_lifted=a.flipper_mass, cg_distance=a.flipper_cg)
    try:
        validate(r, mot, a.gear, a.gear_eff)
    except ValueError as e:
        p.error(tr(str(e)))
    report(r, mot, fl, a.gear, a.gear_eff)


if __name__ == "__main__":
    main()
