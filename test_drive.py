"""
test_drive.py — ทดสอบอัตโนมัติ (autotest) ของโปรแกรมคำนวณและแบบจำลอง
รัน:  python test_drive.py
"""
import math
import os
import re
import sys
import traceback

os.environ["DRIVE_LANG"] = "th"          # ทดสอบด้วยภาษาไทยเสมอ ไม่ขึ้นกับภาษาที่ผู้ใช้เลือกไว้
import i18n                              # noqa: E402
_set_lang = i18n.set_lang
i18n.set_lang = lambda lang, save=True: _set_lang(lang, save=False)   # ห้ามเขียนไฟล์ตั้งค่าของผู้ใช้

from drive_calc import (Requirement, Motor, forces, wheel_requirements,
                        gear_range, check_gear)
import drive_sim3d as sim
import tempfile                                      # noqa: E402
import training_log                                  # noqa: E402

training_log.PATH = os.path.join(tempfile.mkdtemp(), "training.json")        # ห้ามเขียนทับผลฝึกของผู้ใช้
import theme                                                             # noqa: E402
theme.PATH = os.path.join(tempfile.mkdtemp(), "theme.json")              # ไม่อ่าน/เขียนธีมของผู้ใช้

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

results = []


def test(name):
    def wrap(fn):
        try:
            fn()
            results.append((True, name, ""))
        except Exception as e:
            results.append((False, name, f"{type(e).__name__}: {e}"))
        return fn
    return wrap


def close(a, b, tol):
    assert abs(a - b) <= tol, f"ได้ {a:.4f} คาดว่า {b:.4f} (±{tol})"


# ------------------------------------------------ การคำนวณ (เทียบมือ)
@test("แรงต้านโจทย์เอกสาร = 330.1 N")
def _():
    close(forces(Requirement())["total"], 330.1, 0.2)


@test("แรงบิดต่อมอเตอร์ = 24.75 N·m")
def _():
    req = wheel_requirements(Requirement(), forces(Requirement()))
    close(req["torque_per_motor"], 24.75, 0.02)


@test("รอบล้อ 1 m/s, r 0.1 m = 95.5 rpm")
def _():
    req = wheel_requirements(Requirement(), forces(Requirement()))
    close(req["wheel_rpm"], 95.49, 0.05)


@test("ช่วงอัตราทด 31.3 – 52.4")
def _():
    r = Requirement()
    lo, hi = gear_range(wheel_requirements(r, forces(r)), Motor(), 0.9)
    close(lo, 31.29, 0.05)
    close(hi, 52.36, 0.05)


@test("เกียร์ 30:1 แรงบิดไม่ผ่าน / ความเร็ว 6.28 km/h ผ่าน")
def _():
    r = Requirement()
    c = check_gear(r, wheel_requirements(r, forces(r)), Motor(), 30, 0.9)
    assert not c["torque_ok"] and c["speed_ok"]
    close(c["speed"] * 3.6, 6.28, 0.01)


@test("สายพานมีแรงต้านการเลี้ยว > 0")
def _():
    assert forces(Requirement(drive="track"))["turning"] > 0


@test("ทางราบไม่มีแรงต้านทางชัน")
def _():
    close(forces(Requirement(slope_deg=0))["grade"], 0, 1e-9)


# ------------------------------------------------ แบบจำลอง (ขับอัตโนมัติ)
def scen_result(dtype, key, slope=17):
    sc = sim.build_scenario(key, slope, 0.15)
    return sim.simulate(Requirement(), Motor(), 30, 0.9, dtype, sc, 1.0)


def passed(dtype, key):
    return [r["ok"] for r in scen_result(dtype, key)]


# (ระบบขับ, สถานการณ์, ผลที่คาด) — สอดคล้องกับผลทดสอบจริงของ สทป. และทฤษฎี
cases = [
    ("skid4", "ramp", [True]), ("track", "ramp", [True]), ("ackermann", "ramp", [False]),
    ("skid4", "stairs", [False]), ("diff", "stairs", [False]), ("hybrid", "stairs", [True]),
    ("track", "stairs", [False]), ("hybrid", "step", [True]), ("skid4", "step", [False]),
    ("hybrid", "gap", [True]), ("skid4", "gap", [False]),
    ("track", "surface", [True]), ("skid4", "surface", [False]),
    ("skid4", "spin", [True]), ("hybrid", "spin", [True]), ("ackermann", "spin", [False]),
    ("mecanum", "spin", [True]), ("skid4", "slalom", [True]), ("hybrid", "eod", [True]),
    # ไต่ลาดได้สูงสุดตามทฤษฎี θmax = atan(μ_eff − Crr)
    ("skid4", "ramps", [True, True, True, True, False]),
    ("diff", "ramps", [True, True, True, False, False]),
    ("ackermann", "ramps", [True, True, False, False, False]),
    ("track", "ramps", [True, True, True, True, False]),
]
for dt_, key, expect in cases:
    label = f"จำลอง: {sim.DRIVES[dt_]['short']} · {key} → {expect}"

    @test(label)
    def _(dt_=dt_, key=key, expect=expect):
        got = passed(dt_, key)
        assert got == expect, f"ได้ {got}"


@test("จำลอง: ช่องแคบ ล้อผ่าน 50 ซม. / สายพาน+Flipper ผ่าน 60 ซม. (ตามความกว้างตัว)")
def _():
    assert scen_result("skid4", "narrow")[0]["upto"] == "50 ซม."
    assert scen_result("hybrid", "narrow")[0]["upto"] == "60 ซม."


@test("จำลอง: ขั้นต่างระดับ สายพาน+Flipper ข้ามได้ 30 ซม., Skid 4WD ได้ 5 ซม.")
def _():
    assert scen_result("hybrid", "step")[0]["upto"] == "30 ซม."
    assert scen_result("skid4", "step")[0]["upto"] == "5 ซม."


@test("จำลอง: ทุกระบบขับ × ทุกสถานการณ์ รันจบโดยไม่มีค่าเพี้ยน")
def _():
    for key, _n in sim.SCENARIOS:
        sc = sim.build_scenario(key, 17, 0.15)
        for dk in sim.DRIVES:
            for r in sim.simulate(Requirement(), Motor(), 30, 0.9, dk, sc, 1.0):
                assert all(math.isfinite(r[k]) for k in ("t", "dist", "wh", "peak")), (key, dk)


@test("จำลอง: แบตเตอรี่ลดลงเมื่อขับ")
def _():
    rb = sim.Robot(Requirement(), Motor(), 30, 0.9)
    w = sim.World("concrete")
    for _ in range(600):
        rb.step(w, (1, 0, 0), 1.0, 1 / 120)
    assert rb.used_wh > 0 and rb.odo > 1


@test("ค่าผิด (0, ติดลบ, ทางชัน > 60°) ถูกปฏิเสธด้วยข้อความ ไม่ crash")
def _():
    from drive_calc import validate
    bad = [dict(n_motors=0), dict(velocity=0), dict(wheel_radius=0), dict(accel_time=0),
           dict(slope_deg=95), dict(track_width=0), dict(safety_factor=0), dict(robot_mass=-5)]
    for kw in bad:
        try:
            validate(Requirement(**kw), Motor(), 30, 0.9)
        except ValueError:
            continue
        raise AssertionError(f"ไม่ปฏิเสธ {kw}")
    validate(Requirement(), Motor(), 30, 0.9)


@test("มอเตอร์ร้อนเกิน: จำกัดแรงบิด แล้วปล่อยเมื่อเย็นลง (hysteresis)")
def _():
    rb = sim.Robot(Requirement(), Motor(), 30, 0.9)
    w = sim.World()
    rb.heat = 1.2
    rb.step(w, (0, 0, 0), 1.0, 1 / 120)
    assert rb.overheat
    rb.heat = 0.9
    rb.step(w, (0, 0, 0), 1.0, 1 / 120)
    assert rb.overheat, "ต้องยังจำกัดอยู่ที่ 90%"
    rb.heat = 0.5
    rb.step(w, (0, 0, 0), 1.0, 1 / 120)
    assert not rb.overheat


@test("แบตเตอรี่หมด: หุ่นยนต์หยุด")
def _():
    rb = sim.Robot(Requirement(), Motor(), 30, 0.9)
    w = sim.World()
    rb.used_wh = rb.batt_wh
    for _ in range(600):
        rb.step(w, (1, 0, 0), 1.0, 1 / 120)
    assert rb.battery_empty and abs(rb.vL) < 0.05 and rb.status == "แบตเตอรี่หมด"


@test("เปลี่ยนระบบขับ: รอกด ✔ ตกลง แล้วบังคับด้วย W ได้ทันทีทุกระบบ")
def _():
    import tkinter as tk, time
    root = tk.Tk()
    root.withdraw()
    try:
        s = sim.Sim3D(root, sim.default_params)

        def hold_w(x0, limit=2.5):              # กด W ค้างจนเคลื่อนที่ > 0.1 ม. (เครื่องช้าใช้เวลานานกว่า)
            import time
            s.canvas.event_generate("<KeyPress>", keycode=87)
            t0 = time.time()
            while time.time() - t0 < limit and s.robot.x - x0 <= 0.1:
                root.update()
                time.sleep(0.01)
            s.canvas.event_generate("<KeyRelease>", keycode=87)

        def pump(t):
            end = time.time() + t
            while time.time() < end:
                root.update()
                time.sleep(0.01)
        pump(0.3)
        for dk in ["mecanum", "ackermann", "hybrid", "diff", "track", "skid4"]:
            cb = s.combos[0]
            cb.focus_force()
            s.dtype_var.set(sim.DRIVES[dk]["name"])
            cb.event_generate("<<ComboboxSelected>>")
            pump(0.1)
            assert s.dtype != dk and s.pending_lbl.cget("text"), f"{dk}: เปลี่ยนก่อนกดตกลง"
            s.apply_btn.invoke()
            pump(0.35)
            assert s.dtype == dk, f"{dk}: กดตกลงแล้วไม่เปลี่ยน"
            assert s.canvas.focus_lastfor() is s.canvas, f"{dk}: โฟกัสไม่กลับมาที่ภาพ 3D"
            s._has_focus = lambda: True        # ไม่ให้ผลขึ้นกับว่า Windows ให้โฟกัสหน้าต่างไหนขณะทดสอบ
            x0 = s.robot.x
            hold_w(x0)
            assert s.robot.x - x0 > 0.1, f"{dk}: กด W แล้วไม่เคลื่อนที่"
        # เปิดรายการ Combobox จริง: loop ต้องไม่ล่ม (เดิม focus_get() error 'popdown' ทำให้ภาพค้าง)
        del s._has_focus                       # ใช้ของจริง
        for cb in s.combos:
            s.tk.call("ttk::combobox::Post", cb)
            pump(0.3)
            s._frame()
            s.tk.call("ttk::combobox::Unpost", cb)
            pump(0.2)
        assert not getattr(s, "_err_logged", False), "loop เกิด error ระหว่างเปิดรายการ"
        x0 = s.robot.x
        s.canvas.focus_force()
        s._has_focus = lambda: True
        hold_w(x0)
        assert s.robot.x - x0 > 0.1, "หลังเปิดรายการแล้ว loop หยุด บังคับไม่ได้"
        s.dtype_var.set(sim.DRIVES["diff"]["name"])
        s._cancel_pending()
        assert s.dtype_var.get() == sim.DRIVES["skid4"]["name"], "ยกเลิกไม่คืนค่าเดิม"
        s._close()
    finally:
        root.destroy()


@test("จอยมือถือ (Wi-Fi/USB): รหัส, เดินหน้า, หยุดเองเมื่อหลุด, ปุ่มหยุด")
def _():
    import json, threading, time, urllib.request, urllib.error
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    out = {}
    try:
        s = sim.Sim3D(root, sim.default_params)
        s.toggle_phone()
        ph = s.phone
        base = ph.urls()[0].split("/?")[0]

        def post(body, k=ph.token):
            rq = urllib.request.Request(f"{base}/cmd?k={k}", data=json.dumps(body).encode(), method="POST")
            with urllib.request.urlopen(rq, timeout=2) as r:
                return json.loads(r.read())

        def client():
            try:
                try:
                    post({}, k="9999x")
                    out["bad"] = "รหัสผิดแต่ยอมรับ"
                except urllib.error.HTTPError as e:
                    out["bad"] = e.code
                out["x0"] = s.robot.x
                end = time.time() + 1.2
                while time.time() < end:
                    out["tel"] = post({"jx": 0, "jy": 1})
                    time.sleep(0.05)
                out["x1"] = s.robot.x
                time.sleep(0.6)                         # หยุดส่ง -> dead-man ตัดคำสั่ง
                out["deadman"] = ph.command() is None
                t1 = time.time()                        # รอหุ่นยนต์เบรกจนหยุด (เครื่องช้าใช้เวลานานกว่า)
                while time.time() - t1 < 4 and abs((s.robot.vL + s.robot.vR) / 2) >= 0.05:
                    time.sleep(0.05)
                out["v_after"] = (s.robot.vL + s.robot.vR) / 2
                post({"a": "stop"})
            except Exception as e:                      # noqa: BLE001
                out["err"] = repr(e)
            out["done"] = True

        threading.Thread(target=client, daemon=True).start()
        t0 = time.time()
        while not out.get("done") and time.time() - t0 < 20:
            root.update()
            time.sleep(0.01)
        s._close()
    finally:
        root.destroy()
    assert "err" not in out, out.get("err")
    assert out["bad"] == 403, f"รหัสผิดไม่ถูกปฏิเสธ: {out['bad']}"
    assert out["x1"] - out["x0"] > 0.3, f"จอยขึ้นแล้วไม่เดินหน้า ({out['x1'] - out['x0']:.2f} ม.)"
    assert out["tel"]["kind"] == "skid4" and "m/s" in out["tel"]["v"], out["tel"]
    assert out["deadman"], "หลุดการเชื่อมต่อเกิน 0.4 วินาที แต่ยังรับคำสั่งเดิม"
    assert abs(out["v_after"]) < 0.05, f"หลุดการเชื่อมต่อแล้วไม่หยุด (v={out['v_after']:.2f})"


@test("มุมมอง 3 แบบ + FOV 30–120° วาดได้ทุกระบบ/สถานการณ์, กล้อง IJKL จำกัด ±30°")
def _():
    import tkinter as tk
    errs = []
    root = tk.Tk()
    root.withdraw()
    root.report_callback_exception = lambda *a: errs.append(a)
    try:
        s = sim.Sim3D(root, sim.default_params)
        s.geometry("1000x650")
        root.update()
        for dk in sim.DRIVES:
            for key, name in sim.SCENARIOS:
                s.dtype_var.set(sim.DRIVES[dk]["name"])
                s.scen_var.set(name)
                s._on_select()
                for _ in range(20):                       # ขยับให้อยู่บนสิ่งกีดขวางบ้าง
                    s.robot.step(s.scen.world, (1, 0.3, 0), 1.0, 1 / 30)
                for v in sim.VIEWS:
                    for fov in (30, 70, 120):
                        s.view.set(v)
                        s.fov.set(fov)
                        s.draw()
                        assert len(s.canvas.find_all()) > 20, f"{dk}/{key}/{v}: ภาพว่าง"
        s.view.set(sim.VIEWS[1])
        s._drag = (0, 0)
        s._drag_cam(type("E", (), {"x": 100, "y": 50})())
        assert s.fpv_look[0] < 0 and s.fpv_look[1] < 0, "ลากเมาส์ใน FPV ไม่หมุนกล้อง"
        s._drag_cam(type("E", (), {"x": 5000, "y": 5000})())
        assert all(abs(v) <= sim.CAM_LIMIT + 1e-9 for v in s.fpv_look), "ลากเมาส์เกิน ±30°"
        s.view.set(sim.VIEWS[0])
        s.fpv_look = [0.0, 0.0]
        for k, idx, sign in (("j", 0, 1), ("l", 0, -1), ("i", 1, 1), ("k", 1, -1)):
            s.keys = {k}
            for _ in range(200):                          # กดค้างนานเกินพอ
                s._cam_keys(1 / 30)
            assert s.view.get() == sim.VIEWS[1], "กด IJKL แล้วไม่สลับเป็นกล้องบนหุ่นยนต์"
            assert abs(s.fpv_look[idx] - sign * sim.CAM_LIMIT) < 1e-9, f"ปุ่ม {k} ไม่หยุดที่ ±30°"
        s.keys = set()
        s.fov.set(70)
        s._zoom(2)
        assert s.fov.get() == 80, "ล้อเมาส์ใน FPV ไม่เปลี่ยน FOV"
        s.cycle_view()
        assert s.view.get() == sim.VIEWS[2]
        s._close()
    finally:
        root.destroy()
    assert not errs, errs[0]


@test("จอยมือถือ 2 แบบ + จอยกล้อง: แบบเกม (จอยเดียว) และแบบรถถัง (สไลเดอร์ซ้าย/ขวา) ทุกระบบขับ")
def _():
    import math as m
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()

    class FakePhone:
        cmd = None

        def command(self):
            return self.cmd

        def stop(self):
            pass

    def drive(s, c, secs=1.5):
        s.phone.cmd = dict({"mode": "game", "jx": 0, "jy": 0, "L": 0, "R": 0, "rot": 0, "flip": 0,
                          "cx": 0, "cy": 0}, **c)
        s.reset()
        x0, y0, a0 = s.robot.x, s.robot.y, s.robot.yaw
        for _ in range(int(secs * 30)):
            s.robot.step(s.scen.world, s.manual_command(), 1.0, 1 / 30)
        return s.robot.x - x0, s.robot.y - y0, s.robot.yaw - a0

    try:
        s = sim.Sim3D(root, sim.default_params)
        s.phone = FakePhone()
        s._has_focus = lambda: False
        for dk in sim.DRIVES:
            s.dtype_var.set(sim.DRIVES[dk]["name"])
            s.scen_var.set(dict(sim.SCENARIOS)["free"])
            s._on_select()
            # แบบเกม: จอยซ้ายขึ้น = เดินหน้า
            dx, dy, da = drive(s, {"jy": 1})
            assert m.hypot(dx, dy) > 0.4, f"{dk} แบบเกม: ดันคันเร่งแล้วไม่เดิน"
            # แบบรถถัง: ดันทั้งสองข้าง = ตรง, ดันสวนกัน = หมุน
            tx, ty, ta = drive(s, {"mode": "tank", "L": 1, "R": 1})
            assert m.hypot(tx, ty) > 0.4 and abs(ta) < 0.1, f"{dk} แบบรถถัง: ดันทั้งสองข้างแล้วไม่วิ่งตรง"
            _, _, ga = drive(s, {"jy": 0.6, "rot": -1} if dk == "mecanum" else {"jy": 0.6, "jx": 1})
            _, _, ka = drive(s, {"mode": "tank", "L": 1, "R": 0.2})
            assert ga < -0.1 and ka < -0.1, f"{dk}: เลี้ยวขวาแล้วไม่หันขวา (เกม {ga:.2f}, รถถัง {ka:.2f})"
            if dk != "ackermann":
                sx, sy, sa = drive(s, {"mode": "tank", "L": -1, "R": 1})
                assert sa > 0.3 and m.hypot(sx, sy) < 0.3, f"{dk} แบบรถถัง: ดันสวนกันแล้วไม่หมุนรอบตัว"
        # จอยกล้อง: ขวา = หันขวา, ขึ้น = เงย, จำกัด ±30°, สลับไปมุมกล้องบนหุ่นยนต์
        s.phone.cmd = dict(s.phone.cmd, cx=1, cy=1)
        s.view.set(sim.VIEWS[0])
        for _ in range(200):
            s._cam_keys(0.04)
        assert s.view.get() == sim.VIEWS[1], "หมุนกล้องจากมือถือแล้วไม่สลับเป็นกล้องบนหุ่นยนต์"
        assert abs(s.fpv_look[0] + sim.CAM_LIMIT) < 1e-9 and abs(s.fpv_look[1] - sim.CAM_LIMIT) < 1e-9,             f"กล้องจากมือถือไม่หยุดที่ ±30° ({s.fpv_look})"
        s.phone.cmd = None
        s._close()
    finally:
        root.destroy()


@test("แผนผังทิศรถ/กล้อง มุมซ้ายบน: แสดงเฉพาะ FPV ทุกระบบขับ บอกมุมกล้องและล้อหน้า")
def _():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    try:
        s = sim.Sim3D(root, sim.default_params)
        root.update()

        def texts():
            cv = s.canvas
            return [cv.itemcget(i, "text") for i in cv.find_all() if cv.type(i) == "text"]
        for dk in sim.DRIVES:
            s.dtype_var.set(sim.DRIVES[dk]["name"])
            s._on_select()
            for v in sim.VIEWS:
                s.view.set(v)
                s.fpv_look[0] = math.radians(-20)
                s.robot.steer = math.radians(25)
                s.draw()
                shown = any(t.startswith("กล้องหัน") for t in texts())
                assert shown == (v == sim.VIEWS[1]), f"{dk}: แผนผังแสดงผิดมุมมอง ({v})"
            s.view.set(sim.VIEWS[1])
            s.fpv_look[:] = [math.radians(-20), math.radians(-8)]
            s.draw()
            assert any("กล้องหัน ขวา 20°" in t for t in texts()), f"{dk}: ไม่บอกมุมกล้อง"
            if dk == "ackermann":
                assert any("ล้อหน้า เลี้ยวซ้าย 25°" in t for t in texts()), "ไม่บอกมุมล้อหน้า"
        s._close()
    finally:
        root.destroy()


@test("ลายน้ำ Tanapat Wareechol: ทุกหน้าจอ, หน้าจอยมือถือ, รายงาน CLI, LICENSE · แก้ชื่อแล้วโปรแกรมไม่ทำงาน")
def _():
    import io
    import os
    import subprocess
    import tkinter as tk
    import urllib.request
    import urllib.error
    import contextlib
    import watermark
    import drive_gui
    import drive_calc
    name = "Tanapat Wareechol"
    assert watermark.AUTHOR == name and name in watermark.TEXT
    here = os.path.dirname(os.path.abspath(__file__))
    assert name in open(os.path.join(here, "LICENSE"), encoding="utf-8").read(), "LICENSE ไม่มีชื่อผู้พัฒนา"
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        drive_calc.report(Requirement(), Motor(), drive_calc.Flipper(), 30, 0.9)
    assert name in buf.getvalue(), "รายงาน CLI ไม่มีลายน้ำ"
    app = drive_gui.App()
    try:
        app.update()
        app.recalc()
        cvt = lambda cv: [cv.itemcget(i, "text") for i in cv.find_all() if cv.type(i) == "text"]
        assert name in app.title() and any(name in t for t in cvt(app.canvas)), "หน้าคำนวณไม่มีลายน้ำ"
        s = sim.Sim3D(app, lambda: app.params)
        s.toggle_phone()
        s.update()
        for v in sim.VIEWS:
            s.view.set(v)
            s.draw()
            assert any(t == watermark.TEXT for t in cvt(s.canvas)), f"แบบจำลอง ({v}) ไม่มีลายน้ำ"
            top = s.canvas.find_all()[-1]                  # ลายน้ำต้องอยู่บนสุด ไม่ถูกอะไรบัง
            assert "wm" in s.canvas.gettags(top) or "wm" in s.canvas.gettags(s.canvas.find_below(top)),                 f"ลายน้ำถูกบังในมุมมอง {v}"
        assert name in s.title()
        base = s.phone.urls()[0].split("/?")[0]
        page = urllib.request.urlopen(f"{base}/?k={s.phone.token}", timeout=3).read().decode()
        assert name in page and "MutationObserver" in page, "หน้าจอยมือถือไม่มีลายน้ำ"
        try:
            urllib.request.urlopen(f"{base}/", timeout=3)
        except urllib.error.HTTPError as e:
            assert name in e.read().decode(), "หน้าใส่รหัสไม่มีลายน้ำ"
        s._close()
    finally:
        app.destroy()
    # แก้ชื่อในไฟล์ลายน้ำ -> ทุกโปรแกรมต้องไม่ทำงาน (ทดสอบในโฟลเดอร์ชั่วคราว ไม่แตะไฟล์จริง)
    import base64
    import shutil
    import tempfile
    tmp = tempfile.mkdtemp()
    try:
        for f in os.listdir(here):
            if f.endswith(".py"):
                shutil.copy(os.path.join(here, f), tmp)
        wp = os.path.join(tmp, "watermark.py")
        src = open(wp, encoding="utf-8").read()
        fake = base64.b85encode("Someone Else"[::-1].encode()).decode()
        open(wp, "w", encoding="utf-8").write(src.replace(watermark._ENC, fake))
        for mod in ("drive_calc", "drive_gui", "drive_sim3d", "phone_joy", "gamepad", "drone_sim"):
            r = subprocess.run([sys.executable, "-c", f"import {mod}"], cwd=tmp, capture_output=True, text=True,
                               timeout=60)
            assert r.returncode != 0 and "watermark" in r.stderr.lower(), f"แก้ชื่อแล้ว {mod} ยังทำงานได้"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


@test("English: ทุกหน้าจอ (GUI, 3D, ผลทดสอบ, ตารางเปรียบเทียบ, จอยมือถือ, error) ไม่เหลืออักษรไทย")
def _():
    import tkinter as tk
    import urllib.request
    import urllib.error
    from tkinter import ttk
    import drive_gui
    from drive_calc import validate
    TH = re.compile("[฀-๿]")
    left = {}

    def note(where, t):
        if isinstance(t, (list, tuple)):
            for x in t:
                note(where, x)
            return
        t = str(t)
        if TH.search(t) and "ภาษาไทย" not in t:          # ปุ่มสลับกลับเป็นภาษาไทย
            left.setdefault(t.strip()[:80], where)

    def walk(w):
        for opt in ("text", "values"):
            try:
                note(w.winfo_class(), w.cget(opt))
            except tk.TclError:
                pass
        if isinstance(w, (tk.Tk, tk.Toplevel)):
            note("title", w.title())
        if isinstance(w, tk.Canvas):
            for i in w.find_all():
                if w.type(i) == "text":
                    note("canvas", w.itemcget(i, "text"))
        if isinstance(w, tk.Text):
            note("Text", w.get("1.0", "end"))
        if isinstance(w, ttk.Treeview):
            for c in w["columns"]:
                note("heading", w.heading(c, "text"))
            for it in w.get_children():
                note("row", w.item(it, "values"))
        if isinstance(w, ttk.Notebook):
            for t in w.tabs():
                note("tab", w.tab(t, "text"))
        for c in w.winfo_children():
            walk(c)

    i18n.set_lang("en")
    app = drive_gui.App()
    try:
        app.update()
        app.recalc()
        walk(app)
        app.vars["velocity"][0].set("0")
        app.update()
        walk(app)
        app.vars["velocity"][0].set("1.0")
        s = sim.Sim3D(app, lambda: app.params)
        s.toggle_phone()
        app.update()
        for dk in sim.DRIVES:
            for key, name in sim.SCENARIOS:
                s.dtype_var.set(i18n.tr(sim.DRIVES[dk]["name"]))
                s.scen_var.set(i18n.tr(name))
                s._pending_changed()
                walk(s)
                s._on_select()
                assert s.dtype == dk and s.scen_key == key, f"EN: เลือก {dk}/{key} ไม่ได้"
                for _ in range(40):
                    s.robot.step(s.scen.world, (1, 0.4, 0), 1.0, 1 / 30)
                for v in sim.VIEWS:
                    s.view.set(v)
                    s.draw()
                    walk(s)
                s.update_telemetry()
                s._phone_frame()
                note("phone", list(s.phone.telemetry.values()))
            for res in sim.simulate(*app.params, dk, s.scen, 1.0, dt=1 / 20):
                s._report(res)
        walk(s)
        s.start_compare()
        import time
        t0 = time.time()
        while s.compare_job and time.time() - t0 < 90:
            app.update()
        for w in app.winfo_children():
            walk(w)
        base = s.phone.urls()[0].split("/?")[0]
        note("phone page", urllib.request.urlopen(f"{base}/?k={s.phone.token}", timeout=3).read().decode())
        try:
            urllib.request.urlopen(f"{base}/", timeout=3)
        except urllib.error.HTTPError as e:
            note("pin page", e.read().decode())
        for kw in (dict(robot_mass=-1), dict(wheel_radius=0), dict(slope_deg=70), dict(velocity=0),
                   dict(n_motors=0), dict(drive="track", track_length=0)):
            try:
                validate(Requirement(**kw), Motor(), 30, 0.9)
            except ValueError as e:
                note("validate", i18n.tr(str(e)))
        s._close()
    finally:
        app.destroy()
        i18n.set_lang("th")
    assert not left, f"ยังไม่ได้แปล {len(left)} จุด เช่น " + "; ".join(f"[{w}] {t}" for t, w in list(left.items())[:3])


@test("สลับภาษา: คงค่าที่กรอก + แบบจำลองเปิดใหม่ด้วยระบบขับ/สถานการณ์/มุมมองเดิม")
def _():
    import time
    import drive_gui
    app = drive_gui.App()
    app.update()
    app.vars["mass"][0].set("50")
    app.recalc()
    s = sim.Sim3D(app, lambda: app.params)
    s.dtype_var.set(sim.DRIVES["mecanum"]["name"])
    s.scen_var.set(dict(sim.SCENARIOS)["eod"])
    s._on_select()
    s.view.set(sim.VIEWS[1])
    s.fov.set(90)
    app.update()
    s.toggle_lang()                                   # ปุ่มในแบบจำลอง -> ให้หน้าหลักสร้างใหม่
    assert i18n.get_lang() == "en" and app.restart, "กดสลับภาษาแล้วไม่สร้างหน้าต่างใหม่"
    app2 = drive_gui.App(app.restart)
    try:
        t0 = time.time()
        while time.time() - t0 < 1.5:
            app2.update()
            time.sleep(0.01)
        assert app2.vars["mass"][0].get() == "50", "ค่าที่กรอกหายหลังสลับภาษา"
        sims = [w for w in app2.winfo_children() if isinstance(w, sim.Sim3D)]
        assert len(sims) == 1, "แบบจำลองไม่เปิดกลับมา"
        s2 = sims[0]
        assert (s2.dtype, s2.scen_key, s2.view.get(), s2.fov.get()) == ("mecanum", "eod", sim.VIEWS[1], 90),             "ระบบขับ/สถานการณ์/มุมมองไม่ตรงกับก่อนสลับ"
        assert "English" not in app2.title() and "Robot" in app2.title(), app2.title()
        s2._close()
    finally:
        app2.destroy()
        i18n.set_lang("th")


@test("หน้าต่าง GUI + 3D เปิดได้ไม่มี error")
def _():
    import tkinter as tk
    errs = []
    tk.Tk.report_callback_exception = lambda self, *a: errs.append(
        "".join(traceback.format_exception(*a)))
    import drive_gui
    app = drive_gui.App()
    try:
        app.update()
        app.recalc()
        s = sim.Sim3D(app, lambda: app.params)
        for _ in range(15):
            app.update()
        for dk in sim.DRIVES:                       # สลับทุกระบบขับ + ทุกสถานการณ์
            s.dtype_var.set(sim.DRIVES[dk]["name"])
            for key, name in sim.SCENARIOS:
                s.scen_var.set(name)
                s._on_select()
                app.update()
        s.start_auto()
        for _ in range(30):
            app.update()
        s.keys = {"w", "a", "q"}
        for _ in range(10):
            app.update()
        s.start_compare()
        import time
        t0 = time.time()
        while s.compare_job and time.time() - t0 < 60:
            app.update()
        s._close()
    finally:
        app.destroy()
    assert not errs, errs[0]


# ------------------------------------------------ จอยเกม + เครื่องยิง (หุ่นยนต์ EOD)
import gamepad                                # noqa: E402

sim.load_pad_style = lambda: "ps4"            # ไม่ขึ้นกับชนิดจอยที่ผู้ใช้เลือกไว้ในเครื่อง
sim.save_pad_style = lambda st: None          # และห้ามเขียนทับค่าของผู้ใช้


@test("จอยเกม EOD: L1 ค้างเดินหน้า ปล่อยหยุด · R1 ถอย · ✕ เพิ่มความเร็ว 4 ระดับ · ○ หยุด · อนาล็อกซ้ายเลี้ยว")
def _():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    sim.save_pad_style = lambda st: None           # ห้ามเขียนไฟล์ตั้งค่าของผู้ใช้
    try:
        s = sim.Sim3D(root, sim.default_params)
        s.running = False                          # เดินเฟรมเองในการทดสอบ
        pad = s.pad = gamepad.FakePad()
        rb = s.robot
        v = lambda: (rb.vL + rb.vR) / 2

        def run(n, **kw):
            pad.set(**kw)
            for _i in range(n):
                s._frame()

        x0 = rb.x
        assert s.speed_level == 1
        run(40, buttons=["L1"])                    # L1 ค้าง = เดินหน้า ที่ระดับ 1 (25%)
        v1 = v()
        assert s.thr == 0.25 and v1 > 0.05 and rb.x - x0 > 0.03, (s.thr, v1)
        run(1)                                     # ปล่อย = หยุด (คำสั่งเป็น 0 ทันที)
        assert s.thr == 0
        run(60)
        assert abs(v()) < 0.02, "ปล่อย L1 แล้วต้องหยุด"
        for lv in (2, 3, 4, 4):                    # ✕ = เพิ่มทีละระดับ ไม่เกิน 4
            run(1, buttons=["cross"])
            run(1)
            assert s.speed_level == lv, (lv, s.speed_level)
        run(3)                                     # ไม่กด = ความเร็วคงที่
        assert s.speed_level == 4
        run(60, buttons=["L1"])
        assert s.thr == 1.0 and v() > v1 * 2, ("ระดับ 4 ต้องเร็วกว่าระดับ 1", v(), v1)
        run(60, buttons=["L1"])
        assert s.speed_level == 4, "ไม่กด ✕ ระดับต้องไม่เปลี่ยน"
        run(1, buttons=["L1", "circle"])           # ○ = หยุดทันที และกลับระดับ 1
        assert s.speed_level == 1 and abs(v()) < 1e-6 and s.thr == 0
        run(20, buttons=["L1"])                    # L1 ยังกดค้างหลัง ○: ไม่ออกตัวจนกว่าจะปล่อยก่อน
        assert s.thr == 0 and abs(v()) < 1e-3, "หลังกด ○ ต้องไม่ออกตัวเองทั้งที่ยังกด L1 ค้าง"
        run(1)
        run(60, buttons=["R1"])                    # R1 ค้าง = ถอยหลัง
        assert s.thr == -0.25 and v() < -0.05, "ถอยหลังไม่ได้"
        run(60)
        yaw0 = rb.yaw
        run(30, lx=-1.0, buttons=["L1"])           # อนาล็อกซ้ายไปทางซ้าย = เลี้ยวซ้าย (yaw เพิ่ม)
        assert rb.yaw > yaw0 + 0.05, "อนาล็อกซ้ายเลี้ยวไม่ได้"
        run(1, buttons=["L1", "R1"])               # กดทั้งคู่ = ไม่ขยับ
        assert s.thr == 0
        help_txt = s.pad_help.cget("text")
        assert "✕" in help_txt and "○" in help_txt and "L1" in help_txt, help_txt
        s._close()
    finally:
        root.destroy()


@test("จอยเกม EOD: ไม่กด L2 ยิงไม่ได้ · L2 ค้าง + อนาล็อกขวาเล็ง · R2 ยิง · กระสุนตก/โดนเป้า")
def _():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    try:
        s = sim.Sim3D(root, sim.default_params)
        s.running = False
        pad = s.pad = gamepad.FakePad()
        pad.set(r2=1.0)                            # R2 อย่างเดียว
        s._frame()
        assert not s.shots and s.ammo == sim.AMMO, "ไม่กด L2 ต้องยิงไม่ได้"
        assert "L2" in s.msg[0], "ต้องบอกให้กด L2 ค้าง"
        aim0 = list(s.robot.aim)
        look0 = list(s.fpv_look)
        pad.set(l2=1.0, rx=1.0, ry=1.0)            # L2 ค้าง + อนาล็อกขวา = เล็ง (กล้องไม่ขยับ)
        for _i in range(10):
            s._frame()
        assert s.launcher_mode
        assert s.robot.aim[0] < aim0[0] and s.robot.aim[1] > aim0[1], "อนาล็อกขวาเล็งไม่ได้"
        assert s.fpv_look == look0, "โหมดเครื่องยิง: อนาล็อกขวาต้องไม่หมุนกล้อง"
        for _i in range(200):                      # ดันสุด: หยุดที่ขีดจำกัด
            s._frame()
        assert abs(s.robot.aim[0]) <= sim.AIM_PAN + 1e-9 and s.robot.aim[1] <= sim.AIM_TILT[1] + 1e-9
        pad.set(l2=1.0)
        s._frame()
        pad.set(l2=1.0, r2=1.0)                    # L2 ค้าง + R2 = ยิง
        s._frame()
        assert s.ammo == sim.AMMO - 1 and (s.shots or s.impacts), "L2 + R2 ต้องยิงได้"
        for _i in range(150):                      # จุดตกแสดง 3 วินาที: ตรวจทันทีที่กระสุนตก
            s._frame()
            if not s.shots:
                break
        assert not s.shots and s.impacts, "กระสุนต้องตกถึงพื้น"
        # เล็งให้ตรงเป้า: วางเป้าที่จุดตกที่คำนวณได้ แล้วยิง
        s.robot.aim[:] = [0.0, math.radians(8)]
        x, y, z = s.trajectory()[-1]
        s.targets = [{"x": x, "y": y, "z": s.scen.world.height(x, y, s.robot), "hit": False}]
        s.cool = 0
        pad.set(l2=1.0)
        s._frame()
        pad.set(l2=1.0, r2=1.0)
        s._frame()
        for _i in range(150):
            s._frame()
        assert s.targets[0]["hit"], "ยิงตามเส้นเล็งแล้วต้องโดนเป้า"
        for _i in range(sim.AMMO):                 # กระสุนหมด
            s.cool = 0
            s.fire()
        assert s.ammo == 0 and not s.fire()
        s.reset()
        assert s.ammo == sim.AMMO and len(s.targets) == 3 and not any(t["hit"] for t in s.targets)
        # คีย์บอร์ด (ไม่มีจอย): G ค้าง + F ยิง, ไม่กด G ยิงไม่ได้
        s.pad = None
        s.keys.clear()
        s._frame()
        assert not s.fire()
        s.keys.add("g")
        s._frame()
        assert s.fire()
        s._close()
    finally:
        root.destroy()


@test("จอยเกม: เลือกได้ PS4 หรือ Xbox · ชื่อปุ่มบนจอเปลี่ยนตาม · อ่านค่าจอยถูก (deadzone, L2/R2)")
def _():
    import tkinter as tk
    saved = []
    sim.save_pad_style = saved.append
    assert gamepad.label("L2", "xbox") == "LT" and gamepad.label("L2", "ps4") == "L2"
    assert gamepad.label("triangle", "xbox") == "Y" and gamepad.label("options", "ps4") == "Options"
    st = gamepad.PadState(lx=0.05, ly=-1.0, l2=0.9, r2=0.1, buttons=["L1"])
    assert st.lx == 0 and st.ly == -1 and st["L2"] and not st["R2"] and st["L1"], st
    root = tk.Tk()
    root.withdraw()
    try:
        s = sim.Sim3D(root, sim.default_params)
        s.running = False
        assert s.pad_style_cb.cget("values"), "ต้องมีช่องเลือกชนิดจอย"
        s.pad_style_cb.current(gamepad.STYLES.index("xbox"))
        s.pad_style_cb.event_generate("<<ComboboxSelected>>")
        root.update()
        assert s.pad_style == "xbox" and s.pad.style == "xbox" and saved[-1] == "xbox"
        h = s.pad_help.cget("text")
        assert "LT" in h and "RT" in h and "LB" in h and "L2" not in h, h
        s.pad = gamepad.FakePad("xbox")
        s.pad.set(r2=1.0)
        s._frame()
        assert "LT" in s.msg[0], "ข้อความเตือนต้องใช้ชื่อปุ่ม Xbox"
        s.set_pad_style("ps4")
        assert s.pad_style_cb.current() == gamepad.STYLES.index("ps4"), "ช่องเลือกต้องตรงกับชนิดที่ตั้ง"
        h = s.pad_help.cget("text")
        assert "L2" in h and "R2" in h and "△" in h and "LT" not in h, h
        assert s.export_state()["pad_style"] == "ps4"
        s._close()
    finally:
        root.destroy()


# ------------------------------------------------ โดรน 3D (drone_sim.py)
import drone_sim as dsim                       # noqa: E402


def _fly(d, w, t, thr=0.0, yaw=0.0, pitch=0.0, roll=0.0, dt=1 / 120):
    for _i in range(int(t / dt)):
        d.step(dt, thr, yaw, pitch, roll, w)


@test("โดรน: ติดเครื่อง → ขึ้นบินอัตโนมัติ 1.2 m → P ปล่อยอนาล็อกแล้วลอยนิ่ง · ดับเครื่องกลางอากาศไม่ได้")
def _():
    d, w = dsim.Drone(), dsim.World()
    _fly(d, w, 1, thr=1.0)
    assert d.landed and d.z == 0, "ยังไม่ติดเครื่อง ต้องขึ้นบินไม่ได้"
    d.takeoff_or_land()
    _fly(d, w, 5)
    assert not d.landed and abs(d.z - dsim.TAKEOFF_ALT) < 0.15 and d.auto is None, d.z
    assert not d.disarm() and d.armed, "ดับเครื่องกลางอากาศต้องไม่ได้"
    _fly(d, w, 3, pitch=1.0)
    assert d.x > 10 and abs(d.speed - dsim.MODES["P"]["v"]) < 0.3 and d.pitch > 0.05, (d.x, d.speed, d.pitch)
    _fly(d, w, 3)
    assert d.speed < 0.05 and abs(d.z - dsim.TAKEOFF_ALT) < 0.2, "P: ปล่อยอนาล็อกต้องเบรกและล็อกความสูง"
    _fly(d, w, 2, thr=1.0)
    assert d.z > 7, "คันเร่งขึ้น = ไต่ระดับ"
    yaw0 = d.yaw
    _fly(d, w, 0.5, yaw=1.0)
    assert d.yaw > yaw0 + 0.6, "Yaw ไม่หมุน"


@test("โดรน: Mode 2 ทิศถูก (Pitch หน้า, Roll ขวา ตามหัวโดรน) · S เร็วกว่า P · A ไหลตามลมไม่เบรกเอง")
def _():
    d, w = dsim.Drone(), dsim.World()
    d.takeoff_or_land()
    _fly(d, w, 5)
    d.yaw = math.pi / 2                         # หันหัวไป +y: ขวามือ = +x
    x0, y0 = d.x, d.y
    _fly(d, w, 2, roll=1.0)
    assert d.x - x0 > 4 and abs(d.y - y0) < 0.5, (d.x - x0, d.y - y0)
    _fly(d, w, 3)
    x0, y0 = d.x, d.y
    _fly(d, w, 2, pitch=1.0)
    assert d.y - y0 > 3 and abs(d.x - x0) < 0.5
    d = dsim.Drone()                            # S: บินไปทาง +x (ไม่มีอาคารขวาง)
    d.cycle_mode()
    assert d.mode == "S"
    d.takeoff_or_land()
    _fly(d, w, 5)
    _fly(d, w, 4, pitch=1.0)
    assert d.speed > dsim.MODES["P"]["v"] + 3, "S ต้องเร็วกว่า P"
    d2 = dsim.Drone()
    d2.mode = "A"
    d2.takeoff_or_land()
    _fly(d2, w, 5)
    x0 = d2.x
    _fly(d2, w, 5)
    assert d2.x - x0 > 1.0, "A: ปล่อยอนาล็อกแล้วต้องไหลตามลม"


@test("โดรน: RTH กลับจุดขึ้นบินแล้วลงจอดดับเครื่อง · แบต 10% กลับเอง · ชนอาคารแรง = ตก · ลอดซุ้มนับคะแนน")
def _():
    d, w = dsim.Drone(), dsim.World()
    d.takeoff_or_land()
    _fly(d, w, 5)
    _fly(d, w, 3, pitch=1.0, roll=-0.3)
    d.rth()
    _fly(d, w, 60)
    assert d.landed and not d.armed and d.dist_home < 0.8, (d.dist_home, d.z, d.auto)
    d.reset()
    d.takeoff_or_land()
    _fly(d, w, 5)
    _fly(d, w, 2, pitch=1.0)
    d.battery = 10.5
    _fly(d, w, 20, pitch=1.0)
    assert d.auto in ("rth", "land") or d.landed, "แบต 10% ต้องกลับจุดขึ้นบินเอง (โยกอนาล็อกยกเลิกไม่ได้)"
    d.reset()
    d.takeoff_or_land()
    _fly(d, w, 5)
    d.x, d.y, d.z = 7.0, 6.5, 2.0                # อาคาร (8–12, 4–9, สูง 6 m) อยู่ด้านหน้า
    d.cycle_mode()                              # S: เร็ว
    _fly(d, w, 3, pitch=1.0)
    assert d.crashed and not d.armed, "ชนอาคารด้วยความเร็วสูงต้องตก"
    assert not d.arm(), "ตกแล้วต้องติดเครื่องใหม่ไม่ได้จนกว่าจะเริ่มใหม่"
    w.passed.clear()
    gx, gy, gz, _gy, _sz = w.gates[0]
    assert w.check_gates((gx - 1, gy, gz), (gx + 1, gy, gz)) == [0], "ลอดกลางซุ้มต้องนับ"
    assert w.check_gates((gx - 1, gy, gz), (gx + 1, gy, gz)) == [], "ซุ้มเดิมนับครั้งเดียว"
    assert w.check_gates((gx - 1, gy + 3, gz), (gx + 1, gy + 3, gz)) == [], "บินอ้อมซุ้มต้องไม่นับ"


@test("โดรน: จอย PS4/Xbox · CSC ติดเครื่อง · △/Y ขึ้นบิน · Mode 1 สลับอนาล็อก · หน้าต่าง + English")
def _():
    import tkinter as tk
    gamepad.save_style = lambda st: None
    TH = re.compile("[฀-๿]")
    app = dsim.DroneApp()
    try:
        app.running = False
        pad = app.pad = gamepad.FakePad("ps4")
        app.set_pad_style("ps4")
        app.update()
        pad.set(lx=1.0, ly=-1.0, rx=-1.0, ry=-1.0)          # CSC: อนาล็อกทั้งสองลงล่าง เข้าหากัน
        for _i in range(int(dsim.ARM_HOLD / (4 * app.DT)) + 3):
            app.frame()
        assert app.drone.armed and app.drone.landed, "CSC ค้างแล้วต้องติดเครื่อง"
        pad.set()
        app.frame()
        pad.set(buttons=["triangle"])                       # △ = ขึ้นบินอัตโนมัติ
        app.frame()
        pad.set()
        for _i in range(40):
            app.frame()
        assert not app.drone.landed and app.drone.z > 0.8
        pad.set(ly=1.0)                                     # Mode 2: อนาล็อกซ้ายขึ้น = ไต่
        z0 = app.drone.z
        for _i in range(10):
            app.frame()
        assert app.drone.z > z0 + 0.3
        app.set_stick_mode(1)                               # Mode 1: อนาล็อกขวา = คันเร่ง
        pad.set()
        for _i in range(40):                                # รอให้หยุดไต่ก่อน
            app.frame()
        pad.set(ly=1.0)
        x0, z0 = app.drone.x, app.drone.z
        for _i in range(20):
            app.frame()
        assert app.drone.x > x0 + 0.5 and abs(app.drone.z - z0) < 0.3, "Mode 1: ซ้ายขึ้น = เดินหน้า"
        app.set_pad_style("xbox")
        assert "Y = " in app.help.cget("text") or "Y =" in app.help.cget("text")
        assert "△" not in app.help.cget("text")
        for v in dsim.VIEWS:
            app.view = v
            app.draw()
            assert app.cv.find_withtag("wm"), "ทุกมุมมองต้องมีลายน้ำ"
    finally:
        app.destroy()
    i18n.set_lang("en")
    left = set()
    try:
        app = dsim.DroneApp()
        app.running = False
        app.pad = gamepad.FakePad()
        app.update()
        app.drone.takeoff_or_land()
        app.drone.msg = "แบตเตอรี่เหลือ 20% — ควรกลับจุดขึ้นบิน"
        app.frame()
        for v in dsim.VIEWS:
            app.view = v
            app.draw()
            texts = [app.cv.itemcget(i, "text") for i in app.cv.find_all() if app.cv.type(i) == "text"]
            left |= {t for t in texts if TH.search(t)}

        def walk(wd):
            try:
                t = wd.cget("text")
                if TH.search(str(t)):
                    left.add(str(t)[:60])
            except tk.TclError:
                pass
            for c in wd.winfo_children():
                walk(c)
        walk(app)
        if TH.search(app.title()):
            left.add(app.title())
        app.destroy()
    finally:
        i18n.set_lang("th")
    left = {t for t in left if "ภาษาไทย" not in t}             # ปุ่มสลับกลับเป็นภาษาไทย
    assert not left, sorted(left)[:5]


# ------------------------------------------------ คณิตศาสตร์หุ่นยนต์ (robot_math.py)
import robot_math as rmath                    # noqa: E402


@test("คณิตหุ่นยนต์: ตัวอย่างจากสไลด์ RCV ตรงทุกข้อ (Translation, Rotation, TF, TF2 chain, PID)")
def _():
    bad = [(n, g, w) for n, g, w, ok in rmath.slide_examples() if not ok]
    assert not bad, bad


@test("คณิตหุ่นยนต์: Kinematics, Encoder, Quaternion คำนวณถูก")
def _():
    v, w = rmath.diff_forward(8, 10, 0.05, 0.30)
    assert abs(v - 0.45) < 1e-9 and abs(w - 1 / 3) < 1e-9
    wl, wr = rmath.diff_inverse(v, w, 0.05, 0.30)
    assert abs(wl - 8) < 1e-9 and abs(wr - 10) < 1e-9
    ws = rmath.mecanum_inverse(0.3, 0.2, 0.5, 0.05, 0.15, 0.15)
    assert all(abs(a - b) < 1e-9 for a, b in zip(ws, (-1, 13, 7, 5)))
    back = rmath.mecanum_forward(ws, 0.05, 0.15, 0.15)
    assert all(abs(a - b) < 1e-9 for a, b in zip(back, (0.3, 0.2, 0.5)))
    rpm, rs = rmath.encoder_speed(48, 100, 11, 35)
    assert abs(rpm - 74.805) < 1e-3 and abs(rs - 7.834) < 1e-3
    q = rmath.euler_quat(0.3, 0.5, 0.7)
    R, Rq = rmath.euler_R(0.3, 0.5, 0.7), rmath.quat_R(q)
    assert abs(sum(c * c for c in q) - 1) < 1e-12
    assert all(abs(R[i][j] - Rq[i][j]) < 1e-9 for i in range(3) for j in range(3))
    _, st = rmath.pid_sim(32, 0, 0, 10)
    assert st["osc"], "Kp=32 ต้องแกว่ง (สไลด์หน้า 98)"


@test("คณิตหุ่นยนต์: เปิดทุกหัวข้อ + เล่นภาพเคลื่อนไหว + สลับภาษา โดยไม่มีข้อผิดพลาด")
def _():
    import tkinter as tk
    errs = []
    tk.Tk.report_callback_exception = lambda self, *a: errs.append(
        "".join(traceback.format_exception(*a)))
    app = rmath.MathApp()
    try:
        app.update()
        for key, *_x in rmath.TOPICS:
            app.select(key)
            app.update()
            assert app.out and app.out.text, key
            assert app.cv.find_withtag("wm"), f"{key}: ไม่มีลายน้ำ"
            assert app.out.anim, f"{key}: ไม่มีภาพเคลื่อนไหว"
            if app.out.anim in ("t", "path", "sweep"):
                before = {k: var.get() for k, var in app.vars.items()}
                app.toggle_play()
                for _i in range(8):
                    app._tick()
                    app.update()
                if app.out.anim == "sweep":
                    assert 0 < app.anim_t < 1, f"{key}: ภาพเคลื่อนไหวไม่เดิน"
                    app.toggle_play()                   # หยุด -> กลับไปผลของค่าที่กรอก ช่องกรอกไม่ถูกแก้
                    assert {k: var.get() for k, var in app.vars.items()} == before, key
                    assert "_s" not in app.vals[key], key
        app.select("euler")
        app.vars["pitch"].set("90")
        app.recalc()
        assert any("Gimbal" in s for s, _t in app.out.text)
        app.vars["pitch"].set("abc")
        app.recalc()
        app.update()
        app._drag(type("E", (), {"x": 30, "y": 40})())
        app._wheel(type("E", (), {"delta": 120})())
    finally:
        app.destroy()
    assert not errs, errs[0]


@test("คณิตหุ่นยนต์: โหมด English ไม่เหลือภาษาไทย")
def _():
    import tkinter as tk
    TH = re.compile("[฀-๿]")
    left = set()

    def note(t):
        for line in str(t).splitlines():
            if TH.search(line) and "ภาษาไทย" not in line:
                left.add(line.strip()[:80])

    def walk(w):
        try:
            note(w.cget("text"))
        except tk.TclError:
            pass
        if isinstance(w, tk.Canvas):
            for i in w.find_all():
                if w.type(i) == "text":
                    note(w.itemcget(i, "text"))
        if isinstance(w, tk.Text):
            note(w.get("1.0", "end"))
        if isinstance(w, tk.Listbox):
            note("\n".join(w.get(0, "end")))
        for c in w.winfo_children():
            walk(c)
    i18n.set_lang("en")
    try:
        app = rmath.MathApp()
        note(app.title())
        for key, *_x in rmath.TOPICS:
            app.select(key)
            app.update()
            walk(app)
        app.destroy()
    finally:
        i18n.set_lang("th")
    assert not left, sorted(left)[:5]
    i18n.set_lang("en")
    try:
        missing = [lab for _k, lab, *_x in rmath.TOPICS if lab not in i18n.EN]
        assert not missing, f"ชื่อเมนูไม่มีคำแปล: {missing}"
        assert rmath.menu_label("mec") == "Mecanum kinematics"
    finally:
        i18n.set_lang("th")


@test("คณิตหุ่นยนต์: ทุกเมนูมีภาพเคลื่อนไหว และแต่ละเฟรมเปลี่ยนผลคำนวณจริง (เริ่ม → ค่าที่กรอก)")
def _():
    for key, *_x in rmath.TOPICS:
        v = rmath.defaults(key)
        o = rmath.compute(key, v)
        assert o.anim, f"{key}: ไม่มีภาพเคลื่อนไหว"
        if o.anim != "sweep":
            continue
        frames = []
        for s_ in (0.0, 0.5, 1.0):
            w = {k: (a + s_ * (v[k] - a)) if k in o.sweep else v[k] for k, a in ((k, o.sweep.get(k)) for k in v)}
            w["_s"] = s_
            frames.append(rmath.compute(key, w))
        sig = lambda f: repr(f.scene) + repr(f.plot and f.plot.get("upto"))
        assert sig(frames[0]) != sig(frames[1]) != sig(frames[2]), f"{key}: ภาพไม่เปลี่ยนระหว่างเล่น"
        assert [t for t in frames[2].text] == [t for t in o.text], f"{key}: เฟรมสุดท้ายต้องตรงกับผลของค่าที่กรอก"


@test("คณิตหุ่นยนต์: แก้ค่าระหว่างเล่นภาพเคลื่อนไหว ภาพเปลี่ยนตามค่าใหม่ทันที")
def _():
    app = rmath.MathApp()
    try:
        app.update()
        app.select("rot2")
        app.toggle_play()
        for _i in range(20):
            app._tick()
        app.vars["th"].set("180")
        app.recalc()
        for _i in range(30):
            app._tick()
        s_ = min(app.anim_t, 1.0)
        a = math.radians(180 * s_)
        want = (3 * math.cos(a) - math.sin(a), 3 * math.sin(a) + math.cos(a))
        got = app.out.values["p"]
        assert all(abs(g - w) < 1e-6 for g, w in zip(got, want)), (got, want)
        app.toggle_play()
        assert abs(app.out.values["p"][0] + 3) < 1e-6, "หยุดแล้วต้องเป็นผลของ θ = 180°"
    finally:
        app.destroy()


@test("คณิตหุ่นยนต์: กรอกค่าใหม่แล้วภาพเล่นเองจากค่าเดิมไปค่าใหม่ ทุกเมนู แล้วหยุดที่ค่าใหม่")
def _():
    app = rmath.MathApp()
    try:
        app.update()
        app.select("rot2")
        app.vars["th"].set("90")
        app.recalc(animate=True)
        assert app.trans, "กรอกค่าใหม่แล้วต้องเล่นภาพเอง"
        seen = []
        for _i in range(40):
            app._tick()
            seen.append(round(app.shown["th"], 3))
        assert seen[0] > 30 and seen[-1] == 90 and seen == sorted(seen), seen[:5]
        assert not app.trans and abs(app.out.values["p"][0] + 1) < 1e-9, "ต้องหยุดที่ผลของ θ = 90°"
        assert app.vars["th"].get() == "90", "ช่องกรอกต้องไม่ถูกแก้"
        app.recalc(animate=True)                            # ค่าไม่เปลี่ยน -> ไม่เล่น
        assert not app.trans
        app.vars["th"].set("abc")
        app.recalc(animate=True)                            # ค่าผิด -> ไม่เล่น ไม่ crash
        assert not app.trans
        for key, _l, _p, inputs in rmath.TOPICS:           # ทุกเมนู: แก้ช่องแรกแล้วเล่นเองจนจบโดยไม่ error
            app.select(key)
            k, _lab, d, lo, hi, step = inputs[0]
            app.vars[k].set(f"{d + 3 * step if d + 3 * step <= hi else d - 3 * step:g}")
            app.recalc(animate=True)
            assert app.trans, f"{key}: ไม่เล่นเอง"
            for _i in range(30):
                app._tick()
            assert not app.trans and app.out.text, key
            assert app.shown == app.vals[key], f"{key}: ภาพสุดท้ายต้องเป็นค่าที่กรอก"
    finally:
        app.destroy()


@test("คณิตหุ่นยนต์: เมนูแยกกลุ่ม · ทุกเมนูเป็นฟังก์ชันแยก calc_<key> · แถบเมนู/รายการ/ดูโค้ด ใช้ได้")
def _():
    import inspect
    keys = [k for k, *_x in rmath.TOPICS]
    assert len(keys) == 12 and len(set(keys)) == 12, keys
    for k in keys:
        fn = rmath.MENU_FN[k]
        assert fn.__name__ == f"calc_{k}" and fn.__doc__, k
        assert rmath.MENU_GROUP[k] in rmath.GROUPS, k
        assert f'@menu("{k}"' in inspect.getsource(rmath), f"{k}: ไม่มี @menu เหนือฟังก์ชัน"
    assert all(any(rmath.MENU_GROUP[k] == g for k in keys) for g in rmath.GROUPS), "มีกลุ่มว่าง"
    app = rmath.MathApp()
    try:
        app.update()
        bar = app.nametowidget(app.cget("menu"))
        casc = [i for i in range(bar.index("end") + 1) if bar.type(i) == "cascade"]
        assert len(casc) == len(rmath.GROUPS), "แถบเมนูต้องมีหนึ่งรายการต่อกลุ่ม"
        sub = app.nametowidget(bar.entrycget(casc[2], "menu"))
        sub.invoke(0)                                   # กลุ่ม Kinematics -> เมนูแรก = diff
        assert app.key == "diff", app.key
        hdr = app.rows.index(None, 1)                   # คลิกหัวกลุ่มที่ 2 -> เปิดเมนูแรกของกลุ่ม
        app.lst.selection_clear(0, "end")
        app.lst.selection_set(hdr)
        app._on_list()
        assert app.key == "rot2", app.key
        assert "calc_rot2()" in app.txt.get("1.0", "end")
        w = app.show_code()
        code = w.code.get("1.0", "end")
        assert code.lstrip().startswith('@menu("rot2"') and "def calc_rot2(o, v):" in code
        w.destroy()
        app.key = "pid"
        app._step_topic(1)
        assert app.key == "pose", "↓ จากเมนูสุดท้ายต้องวนกลับไปเมนูแรก"
    finally:
        app.destroy()


# ------------------------------------------------ แบบจำลองชุดใหม่ (power / comm / arm / firing / mission)
import test_sims                                # noqa: E402  (รันแยกได้: python test_sims.py)
test_sims.register(test)
import test_studio                              # noqa: E402  (รันแยกได้: python test_studio.py)
test_studio.register(test)


# ------------------------------------------------ สรุป
ok = sum(r[0] for r in results)
for passed, name, msg in results:
    print(("  ✔ " if passed else "  ✘ ") + name + (f"\n      {msg}" if msg else ""))
print(f"\nผลรวม: ผ่าน {ok}/{len(results)}")
sys.exit(0 if ok == len(results) else 1)
