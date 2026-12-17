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
        for mod in ("drive_calc", "drive_gui", "drive_sim3d", "phone_joy"):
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


# ------------------------------------------------ สรุป
ok = sum(r[0] for r in results)
for passed, name, msg in results:
    print(("  ✔ " if passed else "  ✘ ") + name + (f"\n      {msg}" if msg else ""))
print(f"\nผลรวม: ผ่าน {ok}/{len(results)}")
sys.exit(0 if ok == len(results) else 1)
