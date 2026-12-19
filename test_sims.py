"""
test_sims.py — ทดสอบอัตโนมัติของแบบจำลองชุดใหม่
(power_sim, comm_sim, arm_sim, firing_sim, mission_sim)

รันแยกเฉพาะชุดนี้:  python test_sims.py
test_drive.py เรียก register(test) เพื่อรวมชุดนี้ในการทดสอบทั้งหมดด้วย
ไม่เขียนไฟล์ตั้งค่าของผู้ใช้ (~/.drive_sim_pad.json, ~/.drive_sim_lang.json)
"""
import math
import os
import re
import sys

os.environ.setdefault("DRIVE_LANG", "th")
import i18n                                          # noqa: E402

if not getattr(i18n.set_lang, "_no_save", False):
    _set_lang = i18n.set_lang

    def _set_lang_nosave(lang, save=True):
        return _set_lang(lang, save=False)
    _set_lang_nosave._no_save = True
    i18n.set_lang = _set_lang_nosave              # ห้ามเขียนไฟล์ภาษาของผู้ใช้

import gamepad                                       # noqa: E402

gamepad.save_style = lambda st: None                 # ห้ามเขียนทับชนิดจอยของผู้ใช้
gamepad.load_style = lambda: "ps4"                   # ผลทดสอบไม่ขึ้นกับชนิดจอยที่ผู้ใช้เลือก

import sim_common as sc                              # noqa: E402
import tempfile                                      # noqa: E402
import training_log                                  # noqa: E402

training_log.PATH = os.path.join(tempfile.mkdtemp(), "training.json")        # ห้ามเขียนทับผลฝึกของผู้ใช้
import theme                                                             # noqa: E402
theme.PATH = os.path.join(tempfile.mkdtemp(), "theme.json")              # ไม่อ่าน/เขียนธีมของผู้ใช้

TH = re.compile("[฀-๿]")


def pytest_approx(v, tol=1e-6):
    class _A:
        def __eq__(self, other):
            return abs(other - v) <= tol
    return _A()


def close(a, b, tol):
    assert abs(a - b) <= tol, f"ได้ {a:.4f} คาดว่า {b:.4f} (±{tol})"


def make(app_cls):
    """เปิดหน้าต่างแบบไม่วนเอง (ทดสอบสั่ง frame() เอง) พร้อมจอยจำลอง PS4"""
    app = app_cls()
    app.running = False
    app.pad = gamepad.FakePad("ps4")
    app.update()
    return app


def frames(app, n, dt=1 / 30, **pad):
    if pad is not None:
        app.pad.set(**pad)
    for _i in range(n):
        app.frame(dt)


def press(app, button, dt=1 / 30):
    """กดแล้วปล่อยปุ่มหนึ่งครั้ง"""
    app.pad.set(buttons=[button])
    app.frame(dt)
    app.pad.set()
    app.frame(dt)


def screen_texts(app):
    """ข้อความทุกจุดบนจอ: ป้าย ปุ่ม ช่องเลือก ผลลัพธ์ และข้อความบน Canvas"""
    out = []

    def walk(w):
        for c in w.winfo_children():
            for opt in ("text",):
                try:
                    out.append(str(c.cget(opt)))
                except Exception:                  # noqa: BLE001
                    pass
            try:
                out.extend(str(x) for x in (c.cget("values") or ()))
            except Exception:                      # noqa: BLE001
                pass
            if c.winfo_class() == "Canvas" and c is not app.cv:      # Canvas ย่อย (เช่นกล้อง PTZ)
                out.extend(c.itemcget(it, "text") for it in c.find_all() if c.type(it) == "text")
            walk(c)
    walk(app)
    out.append(app.txt.get("1.0", "end"))
    out.append(app.lst.get(0, "end") and "\n".join(app.lst.get(0, "end")))
    for it in app.cv.find_all():
        if app.cv.type(it) == "text":
            out.append(app.cv.itemcget(it, "text"))
    return out


def all_menus(app, n=20, buttons=()):
    """เปิดทุกเมนู เล่นภาพ n เฟรม (กดปุ่มที่ให้ไว้ระหว่างนั้น) — คืนข้อความบนจอทั้งหมด"""
    texts = []
    for m in app.MENUS:
        app.select(m.key)
        frames(app, n // 2)
        for b in buttons:
            press(app, b)
        frames(app, n // 2, lx=0.3, ly=0.5, rx=-0.4, ry=0.4, r2=0.5)
        frames(app, 2)
        app.draw()
        assert app.cv.find_withtag("wm"), f"เมนู {m.key}: ต้องมีลายน้ำ"
        texts += screen_texts(app)
    return texts


def ui_check(app_cls, buttons=("cross", "triangle", "square", "L1", "R1")):
    """ทุกเมนูเปิดได้ / จอยเปลี่ยนเมนู + ปรับค่า / English ไม่เหลือภาษาไทย / ข้อความในแถบด้านข้างไม่ล้น"""
    app = make(app_cls)
    try:
        all_menus(app, buttons=buttons)
        app.select(app.MENUS[0].key)
        press(app, "options")
        assert app.key == app.MENUS[1].key, "Options = เมนูถัดไป"
        press(app, "share")
        assert app.key == app.MENUS[0].key, "Share = เมนูก่อนหน้า"
        m = next((m for m in app.MENUS if m.inputs and not m.inputs[0].choices), None)
        if m:
            app.select(m.key)
            v0 = app.values[m.key][m.inputs[0].name]
            press(app, "right")
            assert app.values[m.key][m.inputs[0].name] != v0 or v0 == m.inputs[0].hi, "ลูกศรขวาต้องเพิ่มค่า"
            assert app.t < 0.2, "ค่าเปลี่ยนแล้วภาพต้องเล่นใหม่"
        # ข้อความในแถบด้านข้างต้องไม่เกินความกว้าง (ตัดบรรทัดเอง)
        app.geometry("1100x700")
        app.update()
        side_w = app.help_lbl.master.winfo_width()
        for w in (app.help_lbl, app.pad_lbl):
            assert w.winfo_reqwidth() <= side_w + 4, f"ข้อความล้นแถบด้านข้าง ({w.winfo_reqwidth()} > {side_w})"
        app.set_pad_style("xbox")
        assert "✕" not in app.help_lbl.cget("text"), "จอย Xbox ต้องแสดงชื่อปุ่ม A B X Y"
    finally:
        app.destroy()
    i18n.set_lang("en")
    try:
        app = make(app_cls)
        try:
            texts = all_menus(app, buttons=buttons)
            app.set_pad_style("xbox")
            texts += screen_texts(app)
        finally:
            app.destroy()
        left = sorted({t.strip()[:90] for t in texts if t and TH.search(t) and t != i18n.toggle_label()})
        assert not left, "English ยังเหลือภาษาไทย: " + " | ".join(left[:6])
    finally:
        i18n.set_lang("th")


# ======================================================================== ชุดทดสอบ
def register(test):
    """ลงทะเบียนทุกข้อกับตัวทดสอบ (test = decorator ของ test_drive.py หรือของไฟล์นี้)"""
    import power_sim as ps

    @test("พลังงาน: ตัวเลขตรงสไลด์ D-MIR (2,688 Wh, 1.87 ชม., 2,881 Wh / 112.5 Ah, แขน 763.3 W)")
    def _():
        pk = ps.pack()
        close(pk["wh"], 2688, 0.01)
        close(pk["v_full"], 29.2, 0.001)
        close(ps.runtime_h(pk["wh"], ps.BASE_DOC_TOTAL), 2.59, 0.01)
        close(ps.runtime_h(pk["wh"], ps.BASE_DOC_TOTAL, 0.8, 0.9), 1.87, 0.01)
        wh, ah = ps.required(ps.BASE_DOC_TOTAL, 2, 0.8, 0.9, 25.6)
        close(wh, 2881, 1)
        close(ah, 112.5, 0.1)
        close(ps.arm_budget(ps.ARM_LOADS)[1], 763.3, 0.01)
        rows, total = ps.power_budget(ps.BASE_LOADS)
        bad = [r[0] for r in rows if not r[3]]
        assert bad == ["IP Camera", "Encoder"], f"แถวที่ V×I×N ไม่ตรงเอกสาร: {bad}"
        close(ps.mode_energy([("a", 1037.15, 1.4), ("b", 736.3, 0.6)]), 1037.15 * 1.4 + 736.3 * 0.6, 1e-9)

    @test("พลังงาน: คายประจุ LFP แรงดันลดลงเรื่อย ๆ หยุดที่ DoD · BMS ตัด OV/UV/OC/OT และถ่วงสมดุล")
    def _():
        pk = ps.pack()
        d = ps.discharge(pk, 1037.15, 40, 0.8, 0.9)
        vs = [x[2] for x in d]
        assert all(b <= a + 1e-9 for a, b in zip(vs, vs[1:])), "แรงดันต้องไม่เพิ่มขึ้นขณะคายประจุ"
        close(d[-1][1], 0.2, 0.01)
        assert 1.75 < d[-1][0] < 2.0, f"เวลาใช้งาน {d[-1][0]:.2f} ชม."
        assert ps.lfp_ocv(0.5) < ps.lfp_ocv(0.9) < ps.lfp_ocv(1.0)
        ok = [3.30] * 8
        assert ps.bms_check(ok, 50, 30) == ([], [])
        assert ("OV", 2) in ps.bms_check([3.3, 3.3, 3.7] + [3.3] * 5, 0, 30)[0]
        assert ("UV", 0) in ps.bms_check([2.4] + [3.3] * 7, 0, 30)[0]
        assert ("OC", None) in ps.bms_check(ok, 130, 30)[0]
        assert ("OT", None) in ps.bms_check(ok, 0, 65)[0]
        cells = [3.30, 3.36] + [3.30] * 6
        _f, bal = ps.bms_check(cells, 0, 30)
        assert bal == [1]
        for _i in range(100):
            cells = ps.balance_step(cells, ps.bms_check(cells, 0, 30)[1], 0.5)
        assert max(cells) - min(cells) <= ps.BMS_LIMITS["balance"] + 1e-9, "ถ่วงสมดุลแล้วต้องใกล้กัน"
        r, _f, b = ps.from_drive()
        import drive_calc
        flat = drive_calc.Requirement(slope_deg=0.0)
        close(b["energy_wh"], drive_calc.battery(drive_calc.Requirement(), drive_calc.forces(flat)["total"])
              ["energy_wh"], 1e-6)

    @test("พลังงาน: ฉาก BMS บังคับด้วยจอย — R2 กระแสเกินแล้วตัด ✕ ต่อใหม่ได้เมื่อปกติ · L1/R1 เลือกเซลล์")
    def _():
        app = make(ps.PowerApp)
        try:
            app.select("bms")
            s = app.scene
            frames(app, 5)
            assert s.contactor
            frames(app, 10, r2=1.0)                   # 150 A > 120 A
            assert not s.contactor and any(f == "OC" for f, _k in s.latched)
            frames(app, 3)
            press(app, "cross")
            assert s.contactor, "ปล่อย R2 แล้ว ✕ ต้องต่อคอนแทคเตอร์ใหม่"
            press(app, "R1")
            assert s.sel == 1
            v0 = s.cells[1]
            frames(app, 10, ly=1.0)
            assert s.cells[1] > v0
            press(app, "circle")
            assert s.sel == 0 and s.contactor
        finally:
            app.destroy()

    @test("พลังงาน: ทุกเมนูเปิดได้ · จอยเปลี่ยนเมนู/ปรับค่า · ข้อความไม่ล้น · Xbox · English ไม่เหลือภาษาไทย")
    def _():
        ui_check(ps.PowerApp)

    import comm_sim as cs

    @test("สื่อสาร: FSPL (1 km 2.4 GHz ≈ 100 dB) · 5 GHz มากกว่า 2.4 GHz ≈ 6.4 dB · ระยะ ×2 = +6 dB · RSSI/SNR")
    def _():
        close(cs.fspl_db(1000, 2400), 100.05, 0.05)
        close(cs.band_gap_db(2400, 5000), 6.4, 0.05)
        close(cs.fspl_db(400, 2437) - cs.fspl_db(200, 2437), 6.02, 0.01)
        close(cs.path_loss_db(100, 2437, 2.0), cs.fspl_db(100, 2437), 1e-9)
        assert cs.path_loss_db(100, 2437, 3.0) > cs.fspl_db(100, 2437)
        close(cs.rssi_dbm(20, 5, 2, 90, 2), -65, 1e-9)
        close(cs.snr_db(-65, -95), 30, 1e-9)
        assert [cs.rssi_level(x)[0] for x in (-35, -55, -65, -75, -85, -95)] == [
            "สัญญาณแรงมาก", "สัญญาณค่อนข้างแรง", "สัญญาณระดับปานกลาง", "สัญญาณค่อนข้างอ่อน", "สัญญาณอ่อนมาก", "สัญญาณขาด"]
        assert cs.packet_loss(30) < 0.001 and cs.packet_loss(0) > 0.95
        assert cs.latency_ms(5) > cs.latency_ms(25) and cs.throughput(25) > cs.throughput(10) > cs.throughput(2)
        assert cs.max_range_m(20, 2, 2, 2437, 3) > cs.max_range_m(20, 2, 2, 5800, 3)
        r = cs.link(cs.max_range_m(20, 2, 2, 2437, 3), 2437, ptx=20, gtx=2, grx=2, n=3, cable=0)
        close(r["rssi"], cs.SENS, 1e-6)
        assert cs.pattern_db(0, 30) == 0 and cs.pattern_db(60, 30) == -25 and cs.pattern_db(90, 360) == 0
        close(cs.polarization_db(60), 6.02, 0.01)
        f = cs.Field()
        assert f.obstacle_db((80, 0), (80, 200), 2437) > 25, "ผ่านอาคารต้องลดทอนมาก"
        assert f.obstacle_db((80, 0), (80, 200), 5800) > f.obstacle_db((80, 0), (80, 200), 2437)
        close(cs.seg_rect_len((0, 5), (10, 5), (2, 0, 4, 10)), 2.0, 1e-9)
        close(cs.seg_circle_len((-5, 0), (5, 0), (0, 0), 2), 4.0, 1e-9)

    @test("สื่อสาร: Repeater ข้ามสิ่งกีดขวางแล้ว SNR ดีขึ้น · Fail-safe หยุดเมื่อคำสั่งขาด กลับมาเมื่อปล่อยอนาล็อก")
    def _():
        f = 2437
        direct = cs.link(600, f, n=3.2, obst_db=cs.obstacle_db(15, f))
        half = cs.link(300, f, n=3.2)
        assert half["snr"] > direct["snr"]
        rp = cs.repeater_link(600, 0.5, f, n=3.2)
        assert rp["lat"] > cs.link(600, f, n=3.2)["lat"] * 0.99
        fs = cs.Failsafe(0.5)
        assert fs.update(0.1, True, False)
        for _i in range(4):
            assert fs.update(0.1, False, False)
        assert not fs.update(0.2, False, False), "เกิน 0.5 s ต้องหยุด"
        assert not fs.update(0.05, True, False), "สัญญาณกลับแต่ยังโยกอนาล็อก = ยังไม่ปล่อย"
        assert fs.update(0.05, True, True)

    @test("สื่อสาร: ฉากขับออกห่าง OCU — ขับไกล/หลังอาคารแล้ว Fail-safe หยุดเอง · △ 5.8 GHz ระยะสั้นกว่า · □ Repeater")
    def _():
        app = make(cs.CommApp)
        try:
            app.select("drive")
            s = app.scene
            frames(app, 5)
            assert not s.fs.tripped and s.lk["ok"]
            s0 = s.lk["snr"]
            frames(app, 120, ly=1.0)
            assert s.x > 38, f"อนาล็อกขึ้นต้องเดินหน้า (x = {s.x:.1f})"
            assert s.lk["snr"] < s0, "ห่างออกไปสัญญาณต้องอ่อนลง"
            s.x, s.y = 300.0, 100.0                       # ไกลเกินระยะ
            frames(app, 30, ly=1.0)
            assert s.fs.tripped and abs(s.v) < 0.05, "สัญญาณหลุดต้องหยุดเอง"
            x_stop = s.x
            frames(app, 10, ly=1.0)
            assert abs(s.x - x_stop) < 0.05, "หยุดแล้วต้องไม่เคลื่อนที่"
            s.x, s.y = 60.0, 100.0
            frames(app, 10, ly=1.0)
            assert s.fs.tripped, "ยังโยกอนาล็อกค้าง = ยังไม่ปล่อยให้ขับต่อ"
            frames(app, 10)
            assert not s.fs.tripped, "สัญญาณกลับ + ปล่อยอนาล็อก = ขับต่อได้"
            p = (130.0, 100.0)
            snr24 = s.link_at(p)["snr"]
            press(app, "triangle")
            assert s.band == 3 and s.link_at(p)["snr"] < snr24
            press(app, "triangle")
            s.x, s.y = 200.0, 100.0
            far = s.link_at((300.0, 100.0))["snr"]
            press(app, "square")
            assert s.repeater and s.link_at((300.0, 100.0))["snr"] > far, "Repeater ต้องช่วยให้ไปไกลขึ้น"
            app.draw()
            press(app, "circle")
            assert s.repeater is None and s.x < 40
        finally:
            app.destroy()

    @test("สื่อสาร: ทุกเมนูเปิดได้ · จอยเปลี่ยนเมนู/ปรับค่า · ข้อความไม่ล้น · Xbox · English ไม่เหลือภาษาไทย")
    def _():
        ui_check(cs.CommApp)

    import arm_sim as am

    @test("แขนกล: FK/IK ย้อนกลับกันได้ทุกจุดที่เอื้อมถึง · เอื้อมไม่ถึง = None · มุมจำกัด")
    def _():
        n = 0
        for x in (0.5, 0.7, 0.9, 1.1):
            for y in (-0.4, 0.0, 0.4):
                for z in (0.05, 0.3, 0.8):
                    for p in (-90, -45, 0):
                        q = am.ik(x, y, z, math.radians(p))
                        if q is None:
                            continue
                        n += 1
                        tip = am.fk(q)[3]
                        assert math.dist(tip, (x, y, z)) < 1e-6, f"IK→FK ไม่ตรง {(x, y, z)} → {tip}"
                        close(math.degrees(am.tool_pitch(q)), p, 1e-6)
                        assert am.within_limits(q)
        assert n > 40, f"จุดที่เอื้อมถึงน้อยเกินไป ({n})"
        assert am.ik(2.0, 0, 0.3, 0) is None, "ไกลเกินความยาวแขนต้องเอื้อมไม่ถึง"
        close(am.fk((0, 0, 0, 0))[3][0], sum(am.LINKS), 1e-9)
        close(am.fk((math.pi / 2, 0, 0, 0))[3][1], sum(am.LINKS), 1e-9)

    @test("แขนกล: แรงบิด τ = m g d · ยิ่งเอื้อมไกลยิ่งยกได้น้อย · ข้อต่อที่อ่อนสุดกำหนดน้ำหนัก")
    def _():
        q = (0, 0, 0, 0)                                  # แขนเหยียดตรงแนวนอน
        t0 = am.gravity_torques(q, 0.0)
        l1, l2, l3 = am.LINKS
        m1, m2, m3 = am.MASS
        close(t0[0], am.G * (m1 * l1 / 2 + m2 * (l1 + l2 / 2) + m3 * (l1 + l2 + l3 / 2)), 1e-9)
        t1 = am.gravity_torques(q, 2.0)
        close(t1[0] - t0[0], am.G * 2.0 * sum(am.LINKS), 1e-9)
        lim = am.payload_limit(q)
        tq = am.gravity_torques(q, lim)
        assert max(abs(a) / b for a, b in zip(tq, am.TORQUE[1:])) == pytest_approx(1.0), "ที่พิกัดพอดี ข้อต่อหนึ่งต้องเต็ม"
        loads = [am.payload_at_reach(r) for r in (0.4, 0.6, 0.8, 1.0, 1.2)]
        assert all(a > b for a, b in zip(loads, loads[1:])), f"ยกได้ต้องลดลงตามระยะ {loads}"
        assert am.payload_at_reach(1.25, 0.3, (60, 140, 70, 20)) > am.payload_at_reach(1.25), "แรงบิดมากขึ้นต้องยกได้มากขึ้น"

    @test("แขนกล: ฉากสด — คีบขวดใส่ถังได้คะแนน · ของหนักยกไกลไม่ไหว (มอเตอร์หยุด) · △ สลับโหมด · จอยขยับข้อต่อ")
    def _():
        app = make(am.ArmApp)
        try:
            app.select("pick")
            s = app.scene
            frames(app, 3)
            press(app, "R1")
            assert s.mode == "joint" and s.sel == 2
            q0 = s.q[2]
            frames(app, 10, ly=1.0)
            assert s.q[2] > q0, "อนาล็อกซ้ายขึ้นต้องขยับข้อต่อที่เลือก"
            press(app, "triangle")
            assert s.mode == "ik"
            tip0 = am.fk(s.q)[3]
            frames(app, 10, ry=1.0)
            assert am.fk(s.q)[3][2] > tip0[2] + 0.05, "โหมด IK: อนาล็อกขวาขึ้น = ปลายแขนสูงขึ้น"
            def reach(x, y, z):
                return next(q for q in (am.ik(x, y, z, math.radians(p)) for p in (-90, -60, -45, -30, 0)) if q)
            bottle = next(o for o in s.objs if o.mass == 0.5)
            s.q = reach(bottle.x, bottle.y, bottle.z)
            press(app, "cross")
            assert bottle.held, "ปลายมือคีบอยู่ที่ขวดแล้ว ✕ ต้องคีบได้"
            bx, by, _bh, bz = s.BIN
            assert s.try_move(reach(bottle.x, bottle.y, 0.6))
            assert s.try_move(reach(bx, by, bz + 0.2))
            frames(app, 1)
            press(app, "cross")
            assert bottle.binned and s.score == 1, "ปล่อยเหนือถังต้องนับคะแนน"
            bag = next(o for o in s.objs if o.mass == 6.0)
            s.q = reach(bag.x, bag.y, bag.z)
            press(app, "cross")
            assert bag.held, "กระเป๋า 6 kg ในระยะใกล้ต้องยกได้"
            far = am.ik(1.15, -0.4, 0.4, 0.0)
            assert far and am.payload_limit(far) < 6.0
            assert not s.try_move(far) and s.stall, "ยื่นไกลจนเกินพิกัดต้องไม่ขยับ"
            press(app, "square")
            assert not bag.held and s.score == 0
        finally:
            app.destroy()

    @test("แขนกล: มุมกล้อง 4 แบบ — ลูกศรขวาเปลี่ยนกล้อง · ภาพไม่ล้นกรอบ · กล้องมือคีบไปกับมือ · จอบอกตำแหน่งตรงกับ FK")
    def _():
        app = make(am.ArmApp)
        try:
            app.select("pick")
            s = app.scene
            assert s.view == "out" and s.cam is s.orbit_cam
            for want in ("grip", "mast", "dual", "out"):
                press(app, "right")
                assert s.view == want and (s.cam is None) == (want != "out"), (s.view, want)
                tip = am.fk(s.q)[3]
                txt = app.cv.itemcget("pos_text", "text")
                assert f"{abs(tip[0]):.2f}" in txt and f"{tip[2]:.2f}" in txt, txt
            rect = (50, 60, 500, 300)
            for q in (am.HOME, am.ik(0.9, 0.3, 0.15, -math.pi / 2), am.ik(-0.05, 0.75, 0.5, -math.pi / 2)):
                for make_cam in (am.gripper_cam, am.mast_cam):
                    cam = make_cam(q, rect)
                    n = 0
                    for poly, *_r in s.scene_faces() + am.arm_solid_faces(q, 1.0):
                        for pt in cam.clip(poly):
                            x, y, _z = cam.proj(pt)
                            n += 1
                            assert 49.9 <= x <= 550.1 and 59.9 <= y <= 360.1, f"ภาพล้นกรอบ {(x, y)}"
                    assert n > 10, "กล้องต้องเห็นอะไรบ้าง"
                    assert cam.visible(am.fk(q)[3]), "ทั้งสองกล้องต้องเห็นปลายมือ"
            a, b = am.gripper_cam(am.HOME, rect), am.gripper_cam((1.0,) + am.HOME[1:], rect)
            assert math.dist(a.eye, b.eye) > 0.3, "หมุนฐานแล้วกล้องมือคีบต้องไปกับแขน"
        finally:
            app.destroy()

    @test("แขนกล: Auto — หยิบใส่ถังครบ 4 ชิ้น · เริ่มจากท่าอื่นได้ · นอกระยะ/หนักเกินไม่หยิบ · แตะอนาล็อกหรือปุ่มหยุดทันที")
    def _():
        app = make(am.ArmApp)
        try:
            app.select("pick")
            s = app.scene
            press(app, "triangle")
            press(app, "triangle")
            assert s.mode == "auto"

            def wait(limit=40.0):
                t = 0.0
                while s.plan:
                    q0 = s.q
                    frames(app, 1)
                    t += 1 / 30
                    assert max(abs(a - b) for a, b in zip(s.q, q0)) <= am.AUTO_SPEED / 30 + 1e-6, "ข้อต่อกระโดด"
                    assert am.fk(s.q)[3][2] >= 0.02 and not s.stall
                    assert t < limit, "Auto ใช้เวลานานเกินไป"
            for i in range(4):
                o = s.target
                press(app, "cross")
                assert s.plan, f"ต้องเริ่มหยิบ {o.name}: {s.msg}"
                wait()
                assert o.held, f"{o.name} ต้องอยู่ในมือ"
                press(app, "cross")
                wait()
                assert o.binned and s.score == i + 1, o.name
            press(app, "cross")
            assert not s.plan, "ไม่เหลือวัตถุแล้วต้องไม่เริ่ม"
            press(app, "square")
            assert s.mode == "joint", "□ เริ่มใหม่ทั้งหมด"
            press(app, "triangle")
            press(app, "triangle")
            # หยุดทันทีเมื่อผู้ใช้แตะอนาล็อก / กดปุ่ม
            for kw in ({"lx": 0.8}, {"buttons": ["circle"]}):
                press(app, "cross")
                frames(app, 20)
                assert s.plan
                q0 = s.q
                frames(app, 1, **kw)
                app.pad.set()
                frames(app, 5)
                assert not s.plan and s.q == q0, "หยุดแล้วแขนต้องค้างที่เดิม"
            # เปลี่ยนเป้าหมาย + นอกระยะ + หนักเกิน
            o = s.target
            press(app, "R1")
            assert s.target is not o
            s.target.x = 2.0
            press(app, "cross")
            assert not s.plan and not s.in_reach(s.target)
            assert am.plan_pick(s.q, 0.95, 0, 0.1, 30.0) == (None, "heavy")
            assert am.plan_pick(s.q, 2.0, 0, 0.1, 1.0) == (None, "far")
            for q in (am.ik(0.9, 0.3, 0.03, -math.pi / 2), am.ik(1.2, 0, 0.3, 0.0), (2.5,) + am.HOME[1:]):
                for ob in s.objs:
                    assert am.plan_pick(q, *ob.home, ob.size, ob.mass)[0], f"เริ่มจาก {q} ต้องหยิบ {ob.name} ได้"
        finally:
            app.destroy()

    @test("แขนกล: ทุกเมนูเปิดได้ · จอยเปลี่ยนเมนู/ปรับค่า · ข้อความไม่ล้น · Xbox · English ไม่เหลือภาษาไทย")
    def _():
        ui_check(am.ArmApp)

    import firing_sim as fs

    def drill(app, scenario):
        app.select("drill")
        app.set_value("sc", scenario)
        s = app.scene
        frames(app, 2)
        return s

    @test("จุดยิง: ลำดับถูก □ ทดสอบ → เจ้าหน้าที่ยืนยัน → เล็ง → △ Key → L1+R1 ARM → R2 ค้าง 1 s FIRE → ปิด Key = ผ่าน 100")
    def _():
        app = make(fs.FiringApp)
        try:
            s = drill(app, 0)
            p = s.p
            press(app, "square")
            assert p.tested
            s.officer_confirm()
            s.aim = list(s.target)
            frames(app, 1)
            assert p.aim_ok
            press(app, "triangle")
            assert p.key_on
            app.pad.set(buttons=["L1", "R1"])
            app.frame(1 / 30)
            app.pad.set()
            app.frame(1 / 30)
            assert p.state == "ARMED", p.log[-3:]
            frames(app, 15, r2=1.0)
            assert not p.fired, "กด FIRE ไม่ถึง 1 วินาทีต้องยังไม่ยิง"
            frames(app, 20, r2=1.0)
            assert p.fired and p.state == "SAFE", "กดค้างครบ 1 วินาที = ยิง แล้วกลับ SAFE เอง"
            frames(app, 2)
            press(app, "triangle")
            assert p.done and p.score == 100, (p.score, p.log[-4:])
        finally:
            app.destroy()

    @test("จุดยิง: ผิดลำดับไม่ยิงพร้อมเหตุผล · หลักสองคน · สัญญาณหลุด/หมดเวลา = SAFE · วงจรลัด = ล็อก · คนในพื้นที่")
    def _():
        p = fs.Procedure(0)
        assert not p.fire(1.0, True, "gamepad") and p.errors == 1, "FIRE ก่อน ARM = ไม่ยิง"
        p.key(True)
        assert not p.key_on and p.errors == 2, "เปิดกุญแจก่อนทดสอบ = ผิดลำดับ"
        assert not p.arm("gamepad")
        why = p.arm_blockers("gamepad")
        assert "ยังไม่ได้ทดสอบระบบ (Self-test)" in why and "Key switch ยังปิดอยู่" in why
        p.self_test()
        p.confirm_area("gamepad")
        p.aim_ok = True
        p.key(True)
        assert not p.arm("gamepad"), "คนเดียวกดทั้งยืนยันและ ARM = ผิดหลักสองคน"
        assert any("หลักสองคน" in w for w in p.arm_blockers("gamepad"))
        p.confirm_area("keyboard")
        assert p.arm("gamepad") and p.state == "ARMED"
        p.update(fs.ARM_WINDOW + 0.1)
        assert p.state == "SAFE", "ARM ค้างเกินเวลาต้องกลับ SAFE"
        p.arm("gamepad")
        p.link_ok = False
        p.update(0.1)
        assert p.state == "SAFE", "สัญญาณหลุดระหว่าง ARM ต้องตัดกลับ SAFE"
        q = fs.Procedure(2)
        q.self_test(); q.confirm_area("keyboard"); q.aim_ok = True; q.key(True)
        assert q.arm("gamepad")
        for _i in range(40):
            q.update(0.1)
        assert q.state == "SAFE" and not q.link_ok
        for _i in range(50):
            q.update(0.1)
        assert q.link_ok and q.arm("gamepad"), "สัญญาณกลับมาแล้ว ARM ใหม่ได้"
        r = fs.Procedure(3)
        rep = r.self_test()
        assert rep["ARM CIRCUIT"] == "fault" and r.state == "LOCKOUT" and not r.tested
        r.confirm_area("keyboard"); r.aim_ok = True
        assert not r.arm("gamepad") and r.state == "LOCKOUT"
        h = fs.Procedure(1)
        h.self_test()
        assert not h.confirm_area("keyboard") and h.violations == 1 and h.score == 70
        h.warn_person()
        assert h.confirm_area("keyboard")
        m = fs.Procedure(4)
        m.self_test(); m.confirm_area("keyboard"); m.aim_ok = True; m.key(True)
        assert "หุ่นยนต์ยังเคลื่อนที่ — ต้องหยุดก่อน" in m.arm_blockers("gamepad")
        m.stop_robot()
        assert m.arm("gamepad")

    @test("จุดยิง: กด L1 หรือ R1 อย่างเดียวไม่ ARM · ○ DISARM · ไม่มีจอย = บอกว่าผิดหลักสองคน · ปุ่ม O ยืนยันพื้นที่")
    def _():
        app = make(fs.FiringApp)
        try:
            s = drill(app, 0)
            p = s.p
            press(app, "square")
            assert any("o" in b.lower() for b in app.bind()), "ต้องผูกปุ่ม O"
            app._officer()
            assert p.officer == "keyboard", "ปุ่ม O = เจ้าหน้าที่ยืนยันพื้นที่"
            s.aim = list(s.target)
            press(app, "triangle")
            press(app, "L1")
            press(app, "R1")
            assert p.state == "SAFE", "กดทีละปุ่มต้องไม่ ARM"
            app.pad.set(buttons=["L1", "R1"])
            frames(app, 1, buttons=["L1", "R1"])
            assert p.state == "ARMED"
            press(app, "circle")
            assert p.state == "SAFE"
            app.pad = None
            app.frame(1 / 30)
            assert s.device() == "keyboard"
            assert any("หลักสองคน" in x for x in p.arm_blockers("keyboard"))
        finally:
            app.destroy()

    @test("จุดยิง: ทุกเมนูเปิดได้ · ทุกสถานการณ์ · ข้อความไม่ล้น · Xbox · English ไม่เหลือภาษาไทย")
    def _():
        app = make(fs.FiringApp)
        try:
            for k in range(len(fs.SCENARIOS)):
                s = drill(app, k)
                press(app, "square")
                s.officer_confirm()
                press(app, "triangle")
                app.pad.set(buttons=["L1", "R1"])
                frames(app, 4, buttons=["L1", "R1"])
                frames(app, 30, r2=1.0)
                app.draw()
        finally:
            app.destroy()
        ui_check(fs.FiringApp, buttons=("square", "triangle", "cross", "circle"))

    import mission_sim as ms

    def aim_at(s, xy, z=0.15):
        """หัน PTZ ไปที่จุด xy (คำนวณ pan / tilt จากตำแหน่งกล้อง)"""
        e = s.cam_pos()
        s.pan = math.atan2(xy[1] - e[1], xy[0] - e[0]) - s.th
        s.pan = (s.pan + math.pi) % (2 * math.pi) - math.pi
        s.tilt = math.atan2(e[2] - z, math.dist(e[:2], xy))

    @test("ภารกิจ: ปุ่มขับแบบ EOD (L1 ค้าง/ปล่อยหยุด · R1 ถอย · ✕ 4 ระดับ · ○ หยุด) · ชน −20 · แบตลดตามการขับ")
    def _():
        app = make(ms.MissionApp)
        try:
            s = app.scene
            frames(app, 2)
            x0 = s.x
            frames(app, 30, buttons=["L1"])
            assert s.x > x0 + 0.3 and s.drive["level"] == 1
            v1 = s.v
            frames(app, 15)
            assert abs(s.v) < 0.05, "ปล่อย L1 ต้องหยุด"
            for _i in range(5):
                press(app, "cross")
            assert s.drive["level"] == ms.SPEED_LEVELS
            frames(app, 30, buttons=["L1"])
            assert s.v > v1 * 2, "ระดับ 4 ต้องเร็วกว่าระดับ 1"
            press(app, "circle")
            assert s.drive["level"] == 1
            x1 = s.x
            frames(app, 30, buttons=["R1"])
            assert s.x < x1, "R1 = ถอย"
            assert s.soc < 1.0, "ขับแล้วแบตต้องลด"
            s.x, s.y, s.th = 13.0, 5.0, 0.0                 # หน้ากำแพง
            frames(app, 70, buttons=["L1"])
            assert s.m["hits"] == 1 and s.x < 14 - ms.ROBOT_R + 0.01
        finally:
            app.destroy()

    @test("ภารกิจ: ครบ 5 ขั้น — เข้าพื้นที่ · PTZ ระบุ · คีบ (arm_sim) · ยิงตามขั้นตอน (firing_sim) · กลับ = สำเร็จ + คะแนน")
    def _():
        app = make(ms.MissionApp)
        try:
            s = app.scene
            frames(app, 2)
            press(app, "triangle")
            assert s.m["wrong"] == 0 and s.stage == 0
            s.x, s.y = 34.0, 20.0
            frames(app, 2)
            assert s.stage == 1
            press(app, "triangle")
            assert s.m["wrong"] == 1, "คีบก่อนระบุวัตถุ = −50"
            safe = next(o for o in s.objs if not o["sus"])
            sus = next(o for o in s.objs if o["sus"])
            s.x, s.y = sus["xy"][0] - 6, sus["xy"][1]
            s.th = 0.0
            aim_at(s, safe["xy"])
            frames(app, 50)
            assert safe["known"] and s.stage == 1, "วัตถุปลอดภัยต้องถูกระบุแต่ยังไม่ผ่าน"
            aim_at(s, sus["xy"])
            frames(app, 50)
            assert sus["known"] and s.stage == 2
            s.x, s.y, s.th = sus["xy"][0] - 2.0, sus["xy"][1], 0.0
            frames(app, 3)
            press(app, "triangle")
            assert not sus["held"], "ไกลเกินแขนต้องคีบไม่ได้"
            s.x = sus["xy"][0] - 0.8
            frames(app, 3)
            press(app, "triangle")
            assert sus["held"], "ระยะ 0.8 m ต้องคีบได้"
            px, py = s.field.PIT
            s.x, s.y, s.th = px - 0.9, py, 0.0
            frames(app, 2)
            press(app, "triangle")
            assert s.stage == 3 and not sus["held"] and s.proc is not None
            s.x, s.y, s.th = px - 4.0, py, 0.0
            frames(app, 10)
            aim_at(s, sus["xy"])
            press(app, "square")
            s.officer_confirm()
            press(app, "triangle")
            frames(app, 2)
            assert s.proc.aim_ok and s.proc.key_on, s.proc.arm_blockers("gamepad")
            frames(app, 2, buttons=["L1", "R1"])
            assert s.proc.state == "ARMED", s.proc.log[-3:]
            frames(app, 40, r2=1.0)
            assert sus["gone"] and s.proc.fired
            frames(app, 2)
            press(app, "triangle")
            assert s.stage == 4
            s.x, s.y = s.field.START
            frames(app, 2)
            assert s.done and s.m["stages"] == 5
            sc_ = ms.score_of(s.m)
            assert sc_ == 1000 + max(0, int(ms.PAR_TIME - s.m["time"])) - 50 - 20 * s.m["hits"] - 10 * s.m["trips"], sc_
            app.draw()
        finally:
            app.destroy()

    @test("ภารกิจ: สัญญาณขาด (Noise สูง) = Fail-safe หยุด แล้วถอยกลับตามทางเดิมเองจนสัญญาณกลับ · แขนเช็กระยะ/น้ำหนัก")
    def _():
        app = make(ms.MissionApp)
        try:
            app.set_value("noise", -70)
            s = app.scene
            for _i in range(5):
                press(app, "cross")
            s.x, s.y, s.th = 30.0, 32.0, 0.0
            s.trail = [(20.0 + i, 32.0) for i in range(11)]
            frames(app, 60, buttons=["L1"])
            assert s.m["trips"] >= 1, "noise สูง ไกล OCU ต้องหลุด"
            x_lost = s.x
            frames(app, 120)
            assert s.x < x_lost - 0.3, "สัญญาณขาดนานต้องถอยกลับตามทางเดิม"
        finally:
            app.destroy()
        ok, _w = ms.arm_can_pick((0, 0, 0), (0.8, 0.0), 2.5)
        assert ok
        assert not ms.arm_can_pick((0, 0, 0), (-0.8, 0.0), 2.5)[0], "วัตถุอยู่ข้างหลัง"
        assert not ms.arm_can_pick((0, 0, 0), (1.6, 0.0), 2.5)[0], "ไกลเกินแขน"
        assert not ms.arm_can_pick((0, 0, 0), (1.05, 0.0), 30.0)[0], "หนักเกิน"
        c = sc.Ctl(held=["L1", "R1"], new=["L1"])
        assert ms.eod_drive({"level": 2, "hold": False}, c) == (0.0, -0.0), "L1 + R1 พร้อมกัน = ไม่ขับ"

    @test("ภารกิจ: ทุกเมนู · ทุกสนาม · ข้อความไม่ล้น · Xbox · English ไม่เหลือภาษาไทย")
    def _():
        app = make(ms.MissionApp)
        try:
            for k in range(len(ms.ml.LEVEL_NAMES)):
                app.select("mission")
                app.set_value("layout", k)
                frames(app, 20, buttons=["L1"], rx=0.5)
                app.draw()
        finally:
            app.destroy()
        ui_check(ms.MissionApp, buttons=("cross", "triangle", "L1"))

    @test("ลายน้ำ: แบบจำลองใหม่ทั้ง 6 ไฟล์มีลายน้ำบนจอ · แก้ชื่อผู้พัฒนาแล้วทุกไฟล์ไม่ทำงาน")
    def _():
        import base64
        import shutil
        import subprocess
        import tempfile
        import watermark
        mods = ("sim_common", "power_sim", "comm_sim", "arm_sim", "firing_sim", "mission_sim")
        here = os.path.dirname(os.path.abspath(__file__))
        for m in mods:
            src = open(os.path.join(here, m + ".py"), encoding="utf-8").read()
            assert 'watermark.require("ffc4630ae4941800cd845021")' in src, f"{m} ไม่ตรวจลายน้ำ"
        tmp = tempfile.mkdtemp()
        try:
            for f in os.listdir(here):
                if f.endswith(".py"):
                    shutil.copy(os.path.join(here, f), tmp)
            wp = os.path.join(tmp, "watermark.py")
            src = open(wp, encoding="utf-8").read()
            fake = base64.b85encode("Someone Else"[::-1].encode()).decode()
            open(wp, "w", encoding="utf-8").write(src.replace(watermark._ENC, fake))
            for m in mods:
                r = subprocess.run([sys.executable, "-c", f"import {m}"], cwd=tmp, capture_output=True,
                                   encoding="utf-8", errors="replace", timeout=60,
                                   env={**os.environ, "PYTHONIOENCODING": "utf-8"})
                assert r.returncode != 0 and "watermark" in r.stderr.lower(), f"แก้ชื่อแล้ว {m} ยังทำงานได้"
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    @test("จอยจริง PS4 (winmm): เพิ่งเสียบ ไก L2/R2 ค้าง 0.5 ต้องไม่ถือว่ากด · กดไกแล้วอ่านแรงกดตามจริง")
    def _():
        import gamepad as gp

        class J:                                     # แทนผลของ joyGetPosEx
            x = y = z = r = 32767
            v = u = 32767
            buttons = 0
            pov = 0xFFFF
        j = J()
        p = gp.Gamepad("ps4")
        p.kind, p.index, p._trig_ok = "winmm", 0, [False, False]
        p._joy = lambda i: j
        s = p.read()
        assert "L2" not in s.buttons and "R2" not in s.buttons and s.l2 == 0 and s.r2 == 0, s
        j.buttons = 0x80                             # กด R2 (บิต 7) แต่แกนยังไม่ขยับ
        s = p.read()
        assert "R2" in s.buttons and s.r2 == 1.0 and "L2" not in s.buttons, s
        j.buttons, j.u = 0, 0                        # ปล่อย: แกนลงมาที่ 0
        s = p.read()
        assert "R2" not in s.buttons and s.r2 == 0, s
        j.u = 40000                                  # กดครึ่ง ๆ อ่านจากแกนจริง
        s = p.read()
        assert abs(s.r2 - 40000 / 65535) < 1e-6 and "L2" not in s.buttons, s
        j.v = 1000                                   # L2 แกนขยับเล็กน้อย = เชื่อแกนแล้ว แต่ยังไม่ถึงเกณฑ์กด
        s = p.read()
        assert "L2" not in s.buttons and s.l2 < 0.05, s
        p._trig_ok = [False, False]                  # ค้นหาจอยใหม่ = เริ่มไม่เชื่อแกนอีกครั้ง
        j.v = j.u = 32767
        s = p.read()
        assert s.l2 == 0 and s.r2 == 0, s


# ======================================================================== รันแยก
if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:                                # noqa: BLE001
        pass
    results = []

    def test(name):
        def wrap(fn):
            try:
                fn()
                results.append((True, name, ""))
            except Exception as e:                   # noqa: BLE001
                import traceback
                results.append((False, name, f"{type(e).__name__}: {e}\n{traceback.format_exc(limit=-2)}"))
            return fn
        return wrap
    only = sys.argv[1:]
    if only:
        _t = test

        def test(name):                              # noqa: F811
            if any(o in name for o in only):
                return _t(name)
            return lambda fn: fn
    register(test)
    ok = sum(r[0] for r in results)
    for passed, name, msg in results:
        print(("  ✔ " if passed else "  ✘ ") + name + (f"\n      {msg}" if msg else ""))
    print(f"\nผลรวม: ผ่าน {ok}/{len(results)}")
    sys.exit(0 if ok == len(results) else 1)
