"""
test_studio.py — ทดสอบโปรแกรมรวมและส่วนที่เพิ่ม: ตารางเปรียบเทียบ โมเดล ออกแบบโดรน ด่านฝึก จำลองสัญญาณ ผลการฝึก

รันแยกเฉพาะชุดนี้:  python test_studio.py            (หรือ python test_studio.py ด่าน = เฉพาะข้อที่มีคำนี้)
test_drive.py เรียก register(test) เพื่อรวมชุดนี้ด้วย · ไม่เขียนไฟล์ของผู้ใช้ (ตั้งค่าใน test_sims)
"""
import csv
import math
import os
import random
import re
import sys
import tempfile
import time

import test_sims as ts                           # ตั้งค่าไม่ให้เขียนไฟล์ผู้ใช้ ต้องมาก่อนโมดูลอื่น
import i18n
import sim_common as sc
import training_log

TH = re.compile("[฀-๿]")


def wait(app, done, limit=60):
    """ประมวลผลหน้าต่างจนกว่า done() จะจริง"""
    t0 = time.time()
    while not done():
        assert time.time() - t0 < limit, "ใช้เวลานานเกินไป"
        app.update()


def texts_of(root):
    """ข้อความทุกจุดของหน้าต่าง รวมหัวตาราง แถวตาราง แท็บ และ Canvas"""
    out, todo = [], [root]
    while todo:
        w = todo.pop()
        todo += w.winfo_children()
        kind = w.winfo_class()
        if kind == "Canvas":
            out += [w.itemcget(i, "text") for i in w.find_all() if w.type(i) == "text"]
        elif kind == "Treeview":
            out += [w.heading(c, "text") for c in w["columns"]]
            out += [str(v) for i in w.get_children() for v in w.item(i, "values")]
        elif kind == "TNotebook":
            out += [w.tab(i, "text") for i in w.tabs()]
        elif kind == "Text":
            out.append(w.get("1.0", "end"))
        else:
            for opt in ("text", "values"):
                try:
                    v = w.cget(opt)
                    out += [str(x) for x in v] if isinstance(v, (tuple, list)) else [str(v)]
                except Exception:                # noqa: BLE001
                    pass
    return out


def robot_design():
    import design_compare as dc
    from drive_calc import Motor, Requirement
    import inspect
    req = {"robot_mass": 35, "payload": 30, "wheel_radius": 0.1, "slope_deg": 17, "c_rr": 0.2, "velocity": 1.0}
    names = inspect.signature(Requirement).parameters
    return dc.Design(Requirement(**{k: v for k, v in req.items() if k in names}),
                     Motor("M", 5000, 0.879, 460, 0.9), 40, 0.9, "skid4")


def register(test):
    # ------------------------------------------------------------ โปรแกรมรวม
    @test("โปรแกรมรวม: ทุกหน้าเปิดได้ในหน้าต่างเดียว · หน้าที่ซ่อนหยุดคำนวณ · สลับภาษาแล้วค่าที่กรอกอยู่ครบ")
    def _():
        import robot_studio as rs
        errors = []
        app = rs.Studio()
        app.report_callback_exception = lambda *a: errors.append(repr(a[1]))
        app._page_failed = lambda key, msg: errors.append(f"{key}: {msg}")
        try:
            for key in rs.PAGES:
                app.show(key)
                app.update()
                assert not errors, errors
                assert app.key == key and app.pages[key].winfo_viewable(), key
                assert sum(p.winfo_viewable() for p in app.pages.values()) == 1, "ต้องเห็นทีละหน้า"
            dd = app.pages["dronedesign"]
            dd.vars["ah"].set("12")
            dd.recalc()
            app.pages["drone"].set_level(3)
            assert not app.pages["drone"].visible
            app.toggle_lang()
            state = app.restart
        except BaseException:
            app.destroy()
            i18n.set_lang("th")
            raise
        assert i18n.get_lang() == "en"
        app = rs.Studio(state)
        try:
            app.report_callback_exception = lambda *a: errors.append(repr(a[1]))
            left = set()
            for key in rs.PAGES:
                app.show(key)
                for _i in range(8):
                    app.update()
                    time.sleep(0.02)
                left |= {t.strip()[:70] for t in texts_of(app.pages[key]) if TH.search(t) and t != i18n.toggle_label()}
            assert app.pages["dronedesign"].design().ah == 12 and app.pages["drone"].level_i == 3, "ค่าหายหลังสลับภาษา"
            assert not errors, errors
            assert not left, "English ยังเหลือภาษาไทย: " + " | ".join(sorted(left)[:8])
        finally:
            app._close()
            i18n.set_lang("th")

    # ------------------------------------------------------------ ตารางเปรียบเทียบหุ่นยนต์
    @test("เปรียบเทียบหุ่นยนต์: ทุกตารางคำนวณได้ · ★ ต้องผ่านข้อกำหนด · เกียร์สูงขึ้น = แรงบิดมากขึ้น ช้าลง · CSV")
    def _():
        import design_compare as dc
        d = robot_design()
        for key, (_t, _h, fn) in dc.TABLES.items():
            rows = fn(d)
            assert len(rows) >= 5, key
            assert all(r["ok"] for r in rows if r["best"]) and sum(r["best"] for r in rows) <= 1, key
            assert all(r["ok"] == (not r["why"]) for r in rows), key
        rows = dc.compare_gears(d)
        assert all(a["t_have"] < b["t_have"] and a["speed"] > b["speed"] for a, b in zip(rows, rows[1:]))
        path = os.path.join(tempfile.mkdtemp(), "x.csv")
        dc.export_csv(path, rows)
        with open(path, encoding="utf-8-sig", newline="") as f:
            got = list(csv.reader(f))
        assert len(got) == len(rows) + 1 and len(got[0]) == len(dc.COLUMNS)

    @test("หน้าคำนวณ: ใช้แถวที่เลือกแล้วช่องกรอกเปลี่ยนตาม · บันทึก/ลบแบบ · โมเดลทดสอบครบทุกสนาม")
    def _():
        import model_view
        from drive_gui import App
        app = App()
        try:
            app.tabs.select(1)
            app.update()
            c = app.compare
            i = next(k for k, r in enumerate(c.rows) if r["best"])
            want = c.rows[i]["gear"]
            c.tv.selection_set(str(i))
            c.use_selected()
            assert app.design().gear == want, (app.design().gear, want)
            c.save_current()
            c.save_current()
            assert len(c.rows) == 2 and c.rows[0]["name"] != c.rows[1]["name"]
            c.tv.selection_set("0")
            c.delete_selected()
            assert len(c.rows) == 1
            app.tabs.select(2)
            app.update()
            app.model.start_tests()
            wait(app, lambda: app.model.test_job is None)
            assert len(app.model.tv.get_children()) == len(model_view.COURSES)
            assert app.model.cv.find_withtag("wm")
        finally:
            app.destroy()

    # ------------------------------------------------------------ ออกแบบโดรน
    @test("ออกแบบโดรน: สูตรตรงค่าคำนวณมือ · ใกล้โดรนจริงขนาด 1.4 kg · แนวโน้มของตารางถูกทาง")
    def _():
        import drone_design as dd
        d = dd.DroneDesign()
        p = dd.performance(d)
        ts.close(p["mass"], 0.5 + 0.9 + 0.52 + 6 * 3.7 * 8 / 160, 1e-9)
        area = math.pi * (13 * 0.0254) ** 2 / 4
        t = p["mass"] * 9.81 / 4
        ts.close(p["hover_w"], 4 * t ** 1.5 / math.sqrt(2 * 1.225 * area) / 0.5 + 12, 1e-6)
        ts.close(p["minutes"], 6 * 3.7 * 8 * 0.8 / p["hover_w"] * 60, 1e-9)
        # โดรนกล้องทั่วไป ~1.4 kg ใบ 9.4 นิ้ว แบต ~81 Wh บินจริงประมาณ 25–30 นาที (จนหมด)
        q = dd.performance(dd.DroneDesign(payload=0, frame=0.65, prop=9.4, kv=920, p_max=180, motor_g=60, cells=4,
                                          ah=5.5, avionics=8))
        assert 1.2 < q["mass"] < 1.6 and 18 < q["minutes"] / 0.8 < 35, (q["mass"], q["minutes"])
        for key, (_t, _h, fn) in dd.TABLES.items():
            rows = fn(d)
            assert all(r["ok"] for r in rows if r["best"]) and sum(r["best"] for r in rows) <= 1, key
        pay = dd.compare_payload(d)
        assert all(a["tw"] > b["tw"] and a["minutes"] >= b["minutes"] for a, b in zip(pay, pay[1:]))
        heavy = dd.DroneDesign(payload=10, p_max=100)
        assert not dd.evaluate(heavy, "")["ok"] and not dd.flight_spec(heavy)["flyable"]

    @test("ออกแบบโดรน: แบบที่ดีบินผ่านทุกด่าน · แบบยกไม่ขึ้นไม่ผ่าน · ปุ่มบินส่งแบบไปหน้าฝึกบิน")
    def _():
        import drone_design as dd
        import drone_levels as dl
        import drone_sim as ds
        import robot_studio as rs
        app = rs.Studio(None, "dronedesign")
        try:
            pg = app.pages["dronedesign"]
            pg.tabs.select(2)
            app.update()
            m = pg.model
            m.start_tests()
            wait(app, lambda: m.test_job is None)
            res = [m.tv.item(i, "values")[1] for i in m.tv.get_children()]
            assert len(res) == len(dl.LEVELS) - 1 and all("✔" in r for r in res), res
            pg.vars["rotors"].set("6")
            pg.on_open_sim()
            fly = app.pages["drone"]
            assert app.key == "drone" and fly.drone.rotors == 6 and fly.design["rotors"] == 6
            fly.set_design(None)
            assert fly.drone.rotors == 4 and fly.drone.modes is ds.MODES
        finally:
            app._close()
        d = ds.Drone(dd.flight_spec(dd.DroneDesign(payload=10, p_max=100)))
        assert not d.arm() and not d.armed

    # ------------------------------------------------------------ ด่าน
    @test("ด่านโดรน: ระบบบินอัตโนมัติเล่นจบทุกด่าน + สุ่ม 25 แบบ โดยไม่ชนและไม่ผิดกติกา")
    def _():
        import drone_levels as dl
        import drone_sim as ds
        for lv in dl.LEVELS[1:] + [dl.random_level(s) for s in range(1, 26)]:
            d, w = ds.Drone(), ds.World(lv)
            d.start_level(lv)
            r = dl.fly(lv, d, w)
            assert not r.failed and r.all_tasks_done() and r.faults == 0, (lv.name, r.count(), r.faults, d.msg)
            assert r.points() >= 100 * r.count()[1]
        assert dl.random_level(7) == dl.random_level(7) and dl.random_level(7) != dl.random_level(8)

    @test("ด่านโดรน: อาคารบังกล้อง · เขตห้ามบิน/ใกล้เกินหักคะแนนครั้งเดียว · ตก/หมดเวลา = ไม่ผ่าน · ไม่มี GPS ไม่มี RTH")
    def _():
        import drone_levels as dl
        import drone_sim as ds
        b = ((4, 6, -2, 2, 5.0),)
        assert dl.blocked((0, 0, 1), (10, 0, 1), b) and not dl.blocked((0, 0, 6), (10, 0, 6), b)
        assert not dl.blocked((0, 5, 1), (10, 5, 1), b)
        lv = dl.DroneLevel("t", "t", nofly=((10, 0, 2.0),), targets=((20, 0, 0.2, True),), limit=5)
        w, d, f = ds.World(lv), ds.Drone(), dl.Flight(lv)
        d.start_level(lv)
        d.arm()
        d.landed, d.z = False, 3.0
        for x in (5, 10, 10.5, 10, 5):
            d.x = x
            f.step(0.1, d, w)
        assert f.faults == 1, f.faults
        d.x = 19.0
        d.z = 1.0
        f.step(0.1, d, w)
        assert f.faults == 2, "ใกล้วัตถุกว่า 3 m ต้องหักคะแนน"
        d.x = 5
        for _i in range(60):
            f.step(0.1, d, w)
        assert f.failed and f.done, "เกินเวลาจำกัดต้องไม่ผ่าน"
        g = next(x for x in dl.LEVELS if not x.gps)
        d.start_level(g)
        d.cycle_mode()
        assert d.mode == "A"
        d.landed, d.armed = False, True
        d.rth()
        assert d.auto is None, "ไม่มี GPS ต้องใช้ RTH ไม่ได้"

    @test("ด่านโดรน: เล่นผ่านหน้าจอจริง — เลือกด่าน จบด่านแล้วบันทึกผลครั้งเดียว · R เริ่มใหม่")
    def _():
        import drone_levels as dl
        import drone_sim as ds
        training_log.save([])
        app = ds.DroneApp()
        try:
            app.running = False
            app.pad = None
            app.set_level(1)
            app.update()
            pilot = dl.Autopilot(app.world.level, app.drone, app.world)
            app.read_sticks = pilot.sticks
            for _i in range(6000):
                app.frame()
                if app.flight.done:
                    break
            assert app.flight.done and not app.flight.failed, app.flight.count()
            for _i in range(10):
                app.frame()
            log = training_log.load()
            assert len(log) == 1 and log[0]["ok"] and log[0]["sim"] == "drone", log
            app.reset()
            assert not app.flight.done and app.flight.time == 0 and app.drone.landed
            for k in range(len(dl.LEVEL_NAMES)):
                app.set_level(k)
                for v in ds.VIEWS:
                    app.view = v
                    app.frame()
        finally:
            app.destroy()

    @test("ด่านภารกิจสนาม: ทุกด่านและสนามสุ่ม 15 แบบไปถึงทุกจุดได้จริง · หมดเวลา/แบตหมด = ไม่ผ่าน")
    def _():
        import mission_levels as ml
        import mission_sim as ms
        for lv in ml.LEVELS + [ml.random_level(s) for s in range(1, 16)]:
            assert ml.solvable(lv) == (True, ""), (lv.name, ml.solvable(lv))
        walled = ml.Level("x", "x", ((40.0, 20.0),), (0,), buildings=((14, 0, 18, 40),))
        assert not ml.solvable(walled)[0], "ตัวตรวจต้องจับด่านที่เล่นไม่ได้"
        training_log.save([])
        app = ts.make(ms.MissionApp)
        try:
            app.select("mission")
            app.set_value("layout", next(i for i, lv in enumerate(ml.LEVELS) if lv.limit))
            s = app.scene
            s.m["time"] = s.level.limit - 0.01
            ts.frames(app, 3)
            assert s.done and s.failed and training_log.load()[-1]["ok"] is False
            app.set_value("layout", next(i for i, lv in enumerate(ml.LEVELS) if lv.battery < 1))
            assert abs(app.scene.soc - 0.35) < 0.02, app.scene.soc
            app.scene.wh = app.scene.pack["wh"]
            ts.frames(app, 3)
            assert app.scene.failed
        finally:
            app.destroy()

    @test("ด่านแขนกล: โหมด Auto หยิบครบทุกด่าน + สุ่ม 8 แบบ · ผิดลำดับวัตถุกลับที่เดิมและหักคะแนน")
    def _():
        import arm_sim as am
        for i in list(range(len(am.al.LEVELS))) + [None] * 8:
            s = am.PickScene()
            if i is None:
                s.load_level(len(am.al.LEVELS), random.Random(id(s)).randint(1, 999))
            else:
                s.load_level(i)
            s.mode = "auto"
            for _o in s.objs:
                for _half in range(2):
                    s.step(1 / 30, sc.Ctl(new=["cross"], held=["cross"]))
                    assert s.plan, (s.level.name, s.setup, s.msg)
                    while s.plan:
                        s.step(1 / 30, sc.Ctl())
            assert s.done and not s.failed and s.drops == s.wrong == 0, (s.level.name, s.setup)
        s = am.PickScene()
        s.load_level(next(i for i, lv in enumerate(am.al.LEVELS) if lv.ordered))
        last = s.objs[-1]
        last.held = True
        bx, by, _h, top = s.BIN
        s.q = am.ik(bx, by, top + 0.2, math.radians(-90)) or next(
            q for q in (am.ik(bx, by, top + 0.2, math.radians(a)) for a in am.AUTO_PITCH) if q)
        s.step(1 / 30, sc.Ctl())
        s.step(1 / 30, sc.Ctl(new=["cross"], held=["cross"]))
        assert s.wrong == 1 and not last.binned and (last.x, last.y) == tuple(last.home[:2]), (s.wrong, s.msg)
        assert not last.held and s.score == 0

    # ------------------------------------------------------------ สื่อสาร
    @test("สื่อสาร: BER จากการส่งบิตจริงตรงทฤษฎีทั้ง 5 มอดูเลชัน · ไม่มี noise = ถอดบิตถูกหมด")
    def _():
        import comm_signal as cg
        rng = random.Random(3)
        for m in cg.MODS:
            for _i in range(60):
                bits = [rng.getrandbits(1) for _ in range(cg.BITS[m])]
                assert cg.demodulate(m, cg.modulate(m, bits))[0] == bits, m
            for snr in (4, 8):
                bad, n = cg.count_errors(m, snr, 30000, rng)
                th = cg.ber_theory(m, snr)
                assert abs(bad / n - th) < 5 * math.sqrt(th / n) + 0.02 * th, (m, snr, bad / n, th)

    @test("สื่อสาร: Two-ray = 40 dB ต่อ 10 เท่าที่ระยะไกล · kTB · Fresnel · knife-edge 6 dB · Rayleigh · Shannon")
    def _():
        import comm_signal as cg
        ts.close(cg.two_ray_db(50000, 2437, 2, 1) - cg.two_ray_db(5000, 2437, 2, 1), 40, 0.1)
        ts.close(cg.two_ray_db(50, 2437, 200, 200), cg.cs.fspl_db(50, 2437), 1.5)
        ts.close(cg.thermal_noise_dbm(20, 0), -101, 0.05)
        ts.close(cg.fresnel_radius(500, 500, 2400), 5.59, 0.02)
        ts.close(cg.knife_edge_db(0, 100, 100, 2437), 6.0, 0.1)
        ts.close(cg.rayleigh_outage(cg.margin_for(0.99)), 0.01, 1e-9)
        ts.close(cg.shannon_mbps(20, 0), 20, 1e-9)
        ts.close(cg.rx_microvolt(0), 223607, 1)
        lv = [db for _t, db in cg.fading_trace(1, 2437, 60, 6000)]
        ts.close(sum(10 ** (x / 10) for x in lv) / len(lv), 1.0, 0.25)

    @test("สื่อสาร: รูปสัญญาณใช้ค่าจากลิงก์ที่คำนวณ · ไกลขึ้น BER แย่ลง · ดึงค่าจากเมนู Link budget ได้")
    def _():
        import comm_sim as cs
        app = ts.make(cs.CommApp)
        try:
            app.select("wave")
            ts.frames(app, 30)
            snr0 = app.scene.lk["snr"]
            assert app.scene.total > 0 and app.scene.errors / app.scene.total < 0.05
            app.set_value("d", 600)
            assert app.scene.lk["snr"] < snr0 - 15 and app.scene.total == 0, "ค่าเปลี่ยนต้องเริ่มนับใหม่"
            ts.frames(app, 30)
            assert app.scene.errors / app.scene.total > 0.1
            app.set_value("src", 1)
            b = app.values["budget"]
            assert app.scene.v["d"] == b["d"] and app.scene.v["noise"] == b["noise"]
        finally:
            app.destroy()

    # ------------------------------------------------------------ ออกแบบแขนและโครง
    @test("FEM: คานยื่นตรงสูตรมือ (แอ่น บิด โมเมนต์) · โครงพอร์ทัลตรงสูตรตำรา · หน้าตัดท่อ · โครงไม่มั่นคงต้องแจ้ง")
    def _():
        import frame_fem as ff
        m, s = ff.Material("s", 200e9, 80e9, 7850, 250e6), ff.Section(0.05, 0.003)
        ts.close(s.A, math.pi * (0.05 ** 2 - 0.044 ** 2) / 4, 1e-12)
        ts.close(ff.Section(0.04, 0.02, True).I, 0.04 ** 4 / 12, 1e-15)
        f = ff.Frame()
        a, b = f.node((0, 0, 0)), f.node((0.6, 0.8, 0))          # เอียงในพื้นราบ ทดสอบการแปลงแกนด้วย
        f.line(a, b, 4, m, s, (0, 0, 1), "x")
        f.springs = {k: 1e15 for k in range(6)}
        load = [0.0] * (6 * len(f.nodes))
        load[6 * b + 2] = -100
        load[6 * b + 3], load[6 * b + 4] = 20 * 0.6, 20 * 0.8
        u, = f.solve([load])
        ts.close(u[6 * b + 2] / (-100 / (3 * m.E * s.I)), 1, 1e-5)
        ts.close((u[6 * b + 3] * 0.6 + u[6 * b + 4] * 0.8) / (20 / (m.G * s.J)), 1, 1e-5)
        root = f.end_forces(u)[0][0]
        ts.close(math.hypot(root[4], root[5]), 100, 1e-4)
        ts.close(abs(root[3]), 20, 1e-4)
        sig, vm = s.stress([0, 0, 0, 0, 100, 0])
        ts.close(sig, 100 * 0.025 / s.I, 1)
        # โครงพอร์ทัลฐานยึดแน่น รับแรงข้าง P (EI เท่ากัน สูง h กว้าง L): M ฐาน = Ph(3k+1)/(2(6k+1)), k = h/L
        f, h, w, p = ff.Frame(), 1.0, 2.0, 1000.0
        n = [f.node(q) for q in ((0, 0, 0), (0, 0, h), (w, 0, h), (w, 0, 0))]
        thin = ff.Section(0.02, 0.005)
        for i, j in zip(n, n[1:]):
            f.line(i, j, 2, m, thin, (0, 1, 0), "x")
        f.springs = {6 * q + k: 1e15 for q in (n[0], n[3]) for k in range(6)}
        load = [0.0] * (6 * len(f.nodes))
        load[6 * n[1]] = p
        u, = f.solve([load])
        k = h / w
        want = p * h * (3 * k + 1) / (2 * (6 * k + 1))
        assert abs(math.hypot(*f.end_forces(u)[0][0][4:]) / want - 1) < 0.01
        f.springs = {0: 1.0}
        try:
            f.solve([load])
            raise AssertionError("ไม่มีจุดรองรับพอ ต้องแจ้ง Singular")
        except ff.Singular:
            pass

    @test("ออกแบบแขน: FEM ตรงกับสมดุลแรง · CG/การคว่ำตรงค่าคำนวณมือ · ขีดจำกัดน้ำหนักยกเป็นจุดเปลี่ยนจริง")
    def _():
        from dataclasses import replace
        import arm_design as ad
        for ch in ({}, {"q1": 70.0, "q2": 10.0, "roll": 5.0}, {"pitch": 15.0, "shape": 1}, {"q2": 100.0, "q3": -90.0}):
            a = ad.Analysis(replace(ad.ArmDesign(), **ch))
            fem = a.fr.elems.index(next(e for e in a.fr.elems if e["tag"] == "ต้นแขน"))
            bend = [x + a.d.payload * y for x, y in zip(a.f[0][fem][0], a.f[1][fem][0])]
            ts.close(abs(bend[4]) if abs(a.d.roll) else math.hypot(bend[4], bend[5]),
                     a.torques()[0] if abs(a.d.roll) else math.hypot(a.torques()[0], bend[5]), 0.05)
            # แรงกดล้อรวม = น้ำหนักตัวรถ + แรงกระแทกของแขน ในแนวตั้งฉากพื้น
            arm = sum(m for n, m, _p in a.items if n not in ("โครง", "ตัวถัง ล้อ มอเตอร์", "แบตเตอรี่")) + a.d.payload
            body = a.cg()[0] - arm
            ts.close(sum(a.press.values()), ad.G * (body + a.d.dyn * arm) * -a.g[2], 0.5)
        a = ad.Analysis(ad.ArmDesign())
        m, c = a.cg()
        ts.close(a.stability()[0], math.degrees(math.atan((a.d.length / 2 - c[0]) / c[2])), 1e-6)
        kg, side = a.tip_payload()
        assert side == "หน้า" and a.stability(kg * 0.999)[0] > 0 > a.stability(kg * 1.001)[0]
        kg, _j = a.torque_payload()
        use = lambda x: max(t / q for t, q in zip(a.torques(x), a.torque_limits()))
        assert use(kg * 0.999) < 1 < use(kg * 1.001)
        kg, _t = a.strength_payload()
        ts.close(a.safety(kg)[0], a.d.sf_req, 0.02)
        ts.close(ad.Analysis(replace(ad.ArmDesign(), pitch=12.0)).project((0, 0, 1.0))[0], -math.tan(math.radians(12)), 1e-9)
        for key, (_n, _h, fn) in ad.TABLES.items():
            rows = fn(ad.ArmDesign())
            assert all(r["ok"] for r in rows if r["best"]) and all(r["ok"] == (not r["why"]) for r in rows), key

    @test("ออกแบบแขน: ทุกแท็บและทุกสีแสดงได้ · แถบเลื่อนเปลี่ยนค่าจริง · ท่าสุดขั้วไม่ล้ม · กรอกผิดไม่ล้ม")
    def _():
        import arm_design as ad
        import arm_design_gui as ag
        errors = []
        app = ag.ArmDesignApp()
        app.report_callback_exception = lambda *e: errors.append(repr(e[1]))
        try:
            app.update()
            for i in range(len(app.views)):
                app.tabs.select(i)
                app.update()
            app.tabs.select(0)
            for k in range(len(ag.SHOW)):
                app.model.kind.current(k)
                app.model.refresh()
            app.model.scales["payload"].set(12)
            wait(app, lambda: app.design().payload == 12, 5)
            rng = random.Random(5)
            for _i in range(40):
                for key, _l, lo, hi, _s, ch in ad.FIELDS:
                    app.vars[key].set(str(rng.randint(lo, hi)) if ch else f"{rng.choice((lo, hi, rng.uniform(lo, hi))):.3f}")
                app.tabs.select(rng.randrange(6))
                app.recalc()
                app.update()
            last = app.design()
            app.vars["l1"].set("abc")
            assert app.design() == last and app.note.cget("text")
            assert not errors, errors[:3]
        finally:
            app.destroy()

    @test("Heatmap จุดเสี่ยง: ดึงด้านบนเมื่อแขนยื่น · จุดร้อนตรง FEM · น้ำหนักที่ครากเป็นจุดเปลี่ยนจริง · หักหลังคราก")
    def _():
        from dataclasses import replace
        import arm_design as ad
        import arm_design_gui as ag
        for ch in ({}, {"shape": 1, "q1": 40.0, "roll": 10.0}, {"q2": 110.0, "q3": -120.0}, {"payload": 95.0, "q2": 0.0, "q3": 0.0}):
            a = ad.Analysis(replace(ad.ArmDesign(), **ch))
            spots = ad.hotspots(a)
            ts.close(spots[0]["vm"], max(e["mat"].sy * max(vm) / e["mat"].sy for e, _s, vm in a.member()), 1)
            ts.close(spots[0]["sf"], a.safety()[0], 1e-6)
            assert [h["used"] for h in spots] == sorted((h["used"] for h in spots), reverse=True)
            for h in spots:
                e = a.fr.elems[h["elem"]]
                at = lambda m: e["sec"].stress(ad.internal(a, h["elem"], h["end"], m))[1]
                y = h["yield"]
                assert y == 0 or at(y * 0.999) < e["mat"].sy <= at(y * 1.001)
                assert h["break"] >= y and (h["used"] >= 100) == (y <= a.d.payload)
                # ค่ารอบผิวต้องไม่เกินค่าที่ใช้ตัดสิน และยอดสูงสุดต้องเท่ากัน (ท่อกลม)
                f = ad.internal(a, h["elem"], h["end"], a.d.payload)
                ring = max(e["sec"].stress_at(f, math.radians(t))[1] for t in range(360))
                assert ring <= h["vm"] * 1.0001 and (e["sec"].square or ring > h["vm"] * 0.999)
            # แรงภายในต้องต่อเนื่องระหว่างสองปลายของชิ้น (เครื่องหมายตรงกัน)
            k = spots[0]["elem"]
            assert abs(ad.internal(a, k, 0, 5)[0] - ad.internal(a, k, 1, 5)[0]) < 1
            assert ag.verdict(a, spots)[1] == (ag.RED if min(h["yield"] for h in spots) <= a.d.payload else
                                                ag.GREEN if spots[0]["sf"] >= a.d.sf_req else ag.ORANGE)
        a = ad.Analysis(ad.ArmDesign())
        assert all(h["side"] == "ด้านบน" for h in ad.hotspots(a) if h["at"] is not None), "แขนยื่นยกของ ผิวบนต้องถูกดึง"
        n, vm = a.fr.elems[ad.hotspots(a)[0]["elem"]]["sec"].stress_at([100, 0, 0, 0, 0, 0], 1.0)
        assert n > 0 and abs(n - vm) < 1e-6
        assert all(m.su > m.sy for m in ad.MATERIALS)

    @test("Command Window: ไวยากรณ์ MATLAB · ตรงกับผลของแบบ · คำสั่งผิดบอกสาเหตุ · เข้าถึง Python ไม่ได้")
    def _():
        import arm_design as ad
        import arm_design_gui as ag
        import mini_lab as ml
        a = ad.Analysis(ad.ArmDesign())
        lab = ml.Lab(ag.design_functions(lambda: a))
        lab.vars.update(ag.design_variables(a))

        def val(code):
            lab.run("zz = " + code + ";")
            return lab.vars["zz"]
        for code, want in {"-2^2": [[-4]], "[1 -2]": [[1, -2]], "[1 - 2]": [[-1]], "[1 2; 3 4]'": [[1, 3], [2, 4]],
                           "[2 0; 0 4] \\ [2; 4]": [[1], [1]], "[1 2 3] .* [2 2 2]": [[2, 4, 6]], "10:-5:0": [[10, 5, 0]],
                           "sum([1 2; 3 4])": [[4, 6]], "2^-1": [[0.5]], "~(3 > 2)": [[0]],
                           "det([1 2; 3 4])": [[-2]], "mean([1 2 3])": [[2]]}.items():
            got = val(code)
            assert ml.size(got) == ml.size(want) and all(abs(x - y) < 1e-9 for x, y in zip(ml.flat(got), ml.flat(want))), (code, got)
        ts.close(val("stress(5)")[0][0], a.max_stress(5)[0] / 1e6, 1e-9)
        cg = val("masses' * pos / sum(masses)")[0]
        assert all(abs(x - y) < 1e-9 for x, y in zip(cg, a.cg()[1])), "CG จากเมทริกซ์ต้องตรงโปรแกรม"
        for _n, code in ag.EXAMPLES:
            lab.run(code)
        assert len(lab.figure["lines"]) == 3
        for bad in ("1 +", "foo", "[1 2; 3]", "[1 2]*[3 4]", "inv([1 1; 1 1])", "sqrt(-1)", "zeros(1e9)", "1:1e9", "9^9^9^9",
                    "__import__('os')", "open('x')", "a.b", "(((", "plot([1 2], [1 2 3])", "stress()", "eye(2)^1e9", "'abc",
                    "sum('a')", "(-1)^0.5", "[1 2]^2", "interp1(1)", "if x", "cross([1],[2])", "(" * 3000, "L1(0)"):
            try:
                lab.run(bad)
            except ml.LabError as e:
                assert e.th and e.en and not TH.search(e.en), bad
            else:
                raise AssertionError(f"ต้องแจ้งข้อผิดพลาด: {bad[:30]}")

    # ------------------------------------------------------------ จอยในโปรแกรมรวม
    @test("จอยในโปรแกรมรวม: อ่านเฉพาะหน้าที่เปิด · ปุ่มที่ค้างมาจากหน้าอื่นไม่ทำให้ยิง/เดินหน้า/ขึ้นบินเอง · ปล่อยแล้วใช้ได้ปกติ")
    def _():
        import time

        import gamepad
        import robot_studio as rs
        reads = set()

        class Shared(gamepad.FakePad):
            state_now = gamepad.PadState()

            def read(self):
                reads.add(id(self))
                return Shared.state_now

        def put(**kw):
            Shared.state_now = gamepad.PadState(name="FakePad", **kw)

        def pump(sec):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                app.update()
                time.sleep(0.004)
        app = rs.Studio()
        try:
            names = ("drive3d", "drone", "power", "comm", "arm", "firing", "mission")
            for key in names:
                app.show(key)
                app.pages[key].pad = Shared()
                app.update()
            for key in names:
                app.show(key)
                pump(0.3)
                reads.clear()
                pump(0.15)
                assert reads == {id(app.pages[key].pad)}, f"{key}: หน้าอื่นยังอ่านจอย"
            sim, drone = app.pages["drive3d"], app.pages["drone"]
            ammo = sim.ammo
            put(l2=1, r2=1, buttons=["L1"])                # ค้างทุกอย่างไว้ก่อนเปิดหน้า
            app.show("drive3d")
            pump(0.4)
            assert sim.ammo == ammo and sim.thr == 0, "ปุ่มที่ค้างมาจากหน้าอื่นต้องไม่มีผล"
            put()
            pump(0.15)
            put(buttons=["L1"])
            pump(0.2)
            assert sim.thr > 0, "ปล่อยแล้วกดใหม่ต้องเดินหน้า"
            put(l2=1)
            pump(0.15)
            put(l2=1, r2=1)
            pump(0.15)
            assert sim.ammo == ammo - 1, "ปล่อยแล้วกดใหม่ต้องยิงได้"
            put(buttons=["triangle"])
            app.show("drone")
            pump(0.4)
            assert drone.drone.landed and not drone.drone.armed, "△ ค้างมาจากหน้าอื่น โดรนต้องไม่ขึ้นบิน"
            put()
            pump(0.15)
            put(buttons=["triangle"])
            pump(0.3)
            assert drone.drone.armed, "ปล่อยแล้วกด △ ใหม่ต้องขึ้นบิน"
        finally:
            app._close()

    # ------------------------------------------------------------ ออกแบบลิงก์วิทยุ
    @test("ลิงก์วิทยุ: ความไว/ขอบฟ้า/เผื่อเงาตรงค่าคำนวณมือ · พื้นดิน P.526 ตรงสูตรสองเส้นทาง · Jakes ตรงการรวมเชิงตัวเลข")
    def _():
        import link_design as ld
        ts.close(ld.sensitivity(20, 5, 6), -174 + 73.0103 + 11, 1e-3)                # Wi-Fi 20 MHz ≈ −90 dBm
        ts.close(ld.sensitivity(0.125, -12.5, 6), -129.53, 0.01)                     # LoRa SF9 125 kHz
        ts.close(ld.horizon_m(10, 2) / 1000, 4.1231 * (math.sqrt(10) + math.sqrt(2)), 0.01)
        ts.close(ld.margin_for(95, 8.0), 13.16, 0.01)
        ts.close(ld.margin_for(50, 8.0), 0, 1e-9)
        ts.close(ld.forest_db(50, 2437), 1.33 * 2.437 ** 0.284 * 50 ** 0.588, 1e-9)
        assert abs(ld.forest_db(13.99, 900) - ld.forest_db(14, 900)) < 0.2, "สูตรป่าสองช่วงต้องต่อกัน"
        assert ld.rain_db(1000, 5800, 100) < 1 and ld.rain_db(1000, 433, 100) == 0
        for f, h1, h2, dist in ((433.9, 2, 0.8, 200), (922.5, 2, 0.8, 1000), (2437, 2, 0.8, 1000), (5800, 2, 0.8, 1000),
                                (922.5, 10, 1.5, 3000), (433.9, 10, 1.5, 1000)):
            plane = 40 * math.log10(dist) - 20 * math.log10(h1 * h2)
            ts.close(ld.fspl_db(dist, f) + ld.ground_db(dist, f, h1, h2), plane, 0.5)
        assert ld.ground_db(100, 5800, 10, 10) == 0, "ใกล้และเสาสูง = พื้นดินไม่มีผล"
        far = [ld.ground_db(x, 922.5, 2, 0.8) for x in (20000, 30000)]
        assert far[1] - far[0] > 2 * 20 * math.log10(1.5), "เลยขอบฟ้าต้องลดเร็วกว่าสองเส้นทาง"
        ts.close(ld.ridge_db(1000, 2437, 5, 5, 5 - 500 * 500 / 1.7e7, 500), 6.03, 0.05)     # ยอดแตะเส้นสายตาพอดี ≈ 6 dB
        for ch in ({}, {"area": 0, "rel": 75.0}, {"area": 2, "rel": 95.0}):
            leg = ld.Leg(ld.replace(ld.LinkDesign(), **ch), "v")
            r = leg.max_range()
            ts.close(leg.chance(r), leg.d.rel / 100, 1e-4)
            n = 400
            num = sum(2 * (i + 0.5) / n ** 2 * leg.chance(r * (i + 0.5) / n) for i in range(n))
            ts.close(ld.area_coverage(leg, r), num, 0.02)

    @test("ลิงก์วิทยุ: ระยะสูงสุดเป็นจุดตัดจริง · ปรับดีขึ้น = ไกลขึ้น · หลังเนินหลุด · ช่องกว้างเกินย่านไม่ผ่าน · ตารางถูกต้อง")
    def _():
        import link_design as ld
        base = ld.LinkDesign()
        rng = random.Random(3)
        for _i in range(150):
            d = ld.make_design({k: rng.choice((lo, hi, rng.uniform(lo, hi))) for k, _l, lo, hi, _s, _c in ld.FIELDS})
            p = ld.Plan(d)
            for leg, r in zip(p.legs, p.ranges):
                if 1 < r < ld.D_MAX:
                    assert leg.margin(r * 0.9999) >= -1e-6 and leg.margin(r + max(0.01, r * 1e-4)) < 0.01, (d, r)
            assert p.range == min(p.ranges) and p.ok == (not p.why)
        r0 = ld.plan(base).range
        for better in ({"p_ocu": 30.0, "p_rob": 30.0}, {"g_ocu": 11.0}, {"h_ocu": 6.0}, {"h_rob": 2.0}, {"rise": 0.0}, {"rel": 70.0}, {"area": 0}):
            assert ld.plan(ld.replace(base, **better)).range > r0 * 1.02, better
        for worse in ({"forest": 50.0}, {"walls": 1}, {"nf": 10.0}, {"fade": 15.0}, {"area": 2}):
            assert ld.plan(ld.replace(base, **worse)).range < r0, worse
        hill = ld.plan(ld.replace(base, ridge_h=30.0, ridge_d=100.0))
        assert 100 <= hill.range < 110, "หลังเนินสูงสัญญาณต้องหลุด"
        wide = ld.plan(ld.replace(base, band_v=0))
        assert not wide.ok and wide.ranges[1] == 0 and "กว้างกว่าย่าน" in wide.why[0]
        assert not ld.plan(ld.replace(base, svc_v=0)).ok, "LoRa ส่งภาพไม่ได้"
        assert ld.plan(base).with_repeater() > r0
        got = [r for _n, r, _over in ld.improvements(base)]
        assert got == sorted(got, reverse=True) and got[0] > r0
        assert not ld.plan(base).over, "ค่าเริ่มต้นต้องไม่เกินเพดาน EIRP"
        loud = ld.plan(ld.replace(base, band_v=2))
        ts.close(loud.legs[1].over, 8.5, 1e-9)                                       # 28.5 dBm เทียบเพดาน 20 dBm (100 mW)
        assert not loud.legal().over and loud.legal().range < loud.range
        rel = [m for _r, m in ld.reliability_ranges(base)]
        assert rel == sorted(rel, reverse=True)
        for key, (_n, _h, fn) in ld.TABLES.items():
            rows = fn(base)
            assert sum(r["best"] for r in rows) == (1 if any(r["ok"] for r in rows) else 0), key
            assert all(r["ok"] for r in rows if r["best"]) and any("ปัจจุบัน" in r["name"] for r in rows), key

    @test("หน้าลิงก์วิทยุ + เมนูระยะสูงสุด: ทุกแท็บวาดได้แม้ค่าสุดขั้ว · กรอกผิดไม่ล้ม · English ไม่เหลือภาษาไทย")
    def _():
        import comm_sim
        import link_design as ld
        import link_design_gui as lg
        errors, left, rng = [], set(), random.Random(8)
        i18n.set_lang("en")
        try:
            app = lg.LinkDesignApp()
            app.report_callback_exception = lambda *e: errors.append(repr(e[1]))
            try:
                for n in range(24):
                    if n > 3:
                        for key, _l, lo, hi, _s, ch in ld.FIELDS:
                            app.vars[key].set(str(rng.randint(lo, hi)) if ch else f"{rng.choice((lo, hi, rng.uniform(lo, hi))):.3f}")
                    app.tabs.select(n % 4)
                    app.recalc()
                    app.update()
                    left |= {t.strip()[:80] for t in texts_of(app) if TH.search(t) and t != i18n.toggle_label()}
                last = app.design()
                app.vars["p_ocu"].set("nan")
                assert app.design() == last and app.note.cget("text")
            finally:
                app.destroy()
            sim = comm_sim.CommApp()
            try:
                sim.select("range")
                for i in range(len(ld.SERVICES)):
                    for b in range(len(ld.BANDS)):
                        sim.set_value("svc", i)
                        sim.set_value("band", b)
                        sim.update()
                left |= {t.strip()[:80] for t in texts_of(sim) if TH.search(t) and t != i18n.toggle_label()}
            finally:
                sim.destroy()
        finally:
            i18n.set_lang("th")
        assert not errors, errors[:3]
        assert not left, "English ยังเหลือภาษาไทย: " + " | ".join(sorted(left)[:8])

    # ------------------------------------------------------------ ธีม / หน้าแรก / คู่มือ
    @test("ธีม: ตัวหนังสือทุกชุดสีต่างจากพื้นอย่างน้อย 4.5:1 ทั้งกลางวันและกลางคืน · แปลงสีแล้วไม่จม")
    def _():
        import theme
        for c in (theme.DAY, theme.NIGHT):
            for ink, areas in {"text": ("panel", "field", "button", "hover", "tile"), "dim": ("panel", "field", "tile"),
                               "bar_text": ("bar", "bar_on"), "bar_dim": ("bar",)}.items():
                for area in areas:
                    assert theme.contrast(c[ink], c[area]) >= (7 if ink in ("text",) else 4.5), (ink, area, c[ink], c[area])
            for area in ("accent", "bar_on"):
                assert theme.contrast("#ffffff", c[area]) >= 4.5, area
        # สีตัวหนังสือที่โปรแกรมใช้จริง บนพื้นที่แปลงแล้ว
        inks = ("#000000", "#24292f", "#57606a", "#6e7781", "#1a7f37", "#cf222e", "#0969da", "#bc4c00", "#8250df", "#bf8700")
        for bg in ("#ffffff", "#f6f8fa", "#eef3f7", "#f0f0f0", "#dafbe1", "#e8efe6", "#cfe3f3", "#f1f3f5"):
            for ink in inks:
                got = theme.contrast(theme.night(ink, "ink"), theme.night(bg, "area"))
                assert got >= 4.5, (ink, bg, round(got, 2))
        for grey in ("#6e7781", "#57606a", "#8c959f"):
            assert theme.contrast(theme.day(grey), theme.DAY["panel"]) >= 6, grey
        assert theme.day("#1a7f37") == "#1a7f37" and theme.day("white") == "white"
        for same in ("#1a7f37", "#cf222e", "#444c56"):
            assert theme.night(same, "area") == same, "พื้นสีที่มีความหมายต้องไม่เปลี่ยน"

    @test("หน้าแรก + ธีมกลางคืน: ทุกหน้าเปิดได้ · ปุ่มด่านถัดไปเปิดด่านถูก · F1/Esc · สลับธีมแล้วค่าอยู่ครบ · ไม่มีตัวหนังสือจม")
    def _():
        import home_view
        import page_help
        import robot_studio as rs
        import theme
        import training_log
        ml = home_view.mission_levels
        row = {"sim": "mission", "ok": True, "score": 1, "sec": 1, "level": ml.LEVELS[0].name}
        assert home_view.progress([row], "mission", ml) == (1, len(ml.LEVELS), 1)
        assert home_view.progress([{**row, "ok": False}], "mission", ml)[2] == 0
        every = [{**row, "level": lv.name} for lv in ml.LEVELS]
        assert home_view.progress(every, "mission", ml) == (len(every), len(every), None)
        assert home_view.progress([], "drone", home_view.drone_levels)[2] == 1, "บินอิสระไม่นับเป็นด่าน"
        assert set(page_help.HELP) == set(rs.PAGES), "ทุกหน้าต้องมีคู่มือ"
        assert not [t for steps in page_help.HELP.values() for _th, t in steps if TH.search(t)]
        assert {k for _h, items in home_view.COLUMNS for k, *_r in items} | {k for k, _t in home_view.MORE} | {"home"} == set(rs.PAGES)
        errors = []
        theme.set_mode("day", save=False)
        app = rs.Studio()
        try:
            app._page_failed = lambda key, msg: errors.append(f"{key}: {msg}")
            app.update()
            assert app.key == "home"
            app.open_task("mission", 3)
            app.open_task("drone", 4)
            app.open_task("arm", 2)
            assert app.pages["mission"].values["mission"]["layout"] == 3 and app.pages["drone"].level_i == 4
            assert app.pages["arm"].values["pick"]["level"] == 2 and app.pages["arm"].key == "pick"
            app.toggle_help()
            app.update()
            assert app.help and app.help.winfo_viewable()
            app._escape()
            assert app.help is None
            app.show("armdesign")                # แถบเลื่อนต้องขยับตามค่า
            app.update()
            s = app.pages["armdesign"].model.scales["payload"]
            xs = []
            for v in (0, 15, 30):
                s.set(v)
                app.update()
                xs.append(next(x for x in range(0, s.winfo_width(), 2) if "slider" in s.identify(x, s.winfo_height() // 2)))
            assert xs[0] < xs[1] - 40 < xs[2] - 80, xs
            app.toggle_theme()
            state = app.restart
        finally:
            if app.pages:
                app._close()
        assert theme.get_mode() == "night" and not errors, errors
        app = rs.Studio(state)
        try:
            app.report_callback_exception = lambda *a: errors.append(repr(a[1]))
            app._page_failed = lambda key, msg: errors.append(f"{key}: {msg}")
            dim = set()
            for key in rs.PAGES:
                app.show(key)
                for _i in range(4):
                    app.update()
                    time.sleep(0.02)
                todo = [app.pages[key]]
                while todo:                      # ตัวหนังสือบนพื้น Canvas ต้องไม่เป็นสีดำค่าเริ่มต้น
                    w = todo.pop()
                    todo += w.winfo_children()
                    if w.winfo_class() == "Treeview":
                        for tag in ("ok", "bad", "best"):
                            fg, bg = str(w.tag_configure(tag, "foreground")), str(w.tag_configure(tag, "background"))
                            if fg and theme.contrast(fg, bg or theme.NIGHT["field"]) < 4.5:
                                dim.add(f"{key}: แถวตาราง {tag} {fg} บน {bg}")
                    if w.winfo_class() == "Canvas":
                        dim |= {f"{key}: {w.itemcget(i, 'text')[:30]}" for i in w.find_all()
                                if w.type(i) == "text" and w.itemcget(i, "fill") in ("black", "#000000")}
            assert not dim, dim
            assert app.pages["drone"].level_i == 4 and app.pages["mission"].values["mission"]["layout"] == 3, "ค่าหายหลังสลับธีม"
            assert not errors, errors
        finally:
            app._close()
            theme.set_mode("day", save=False)

    # ------------------------------------------------------------ ผลการฝึก / ลายน้ำ
    @test("ผลการฝึก: สรุปต่อด่านถูก · ไฟล์เสียไม่ล้ม · ส่งออก CSV · เก็บไม่เกิน 500")
    def _():
        training_log.save([])
        training_log.record("arm", "พื้นฐาน", True, 400, 50)
        training_log.record("arm", "พื้นฐาน", True, 350, 40)
        training_log.record("arm", "พื้นฐาน", False, 900, 10)
        s, = training_log.summary(training_log.load())
        assert (s["n"], s["ok"], s["best"], s["sec"]) == (3, 2, 900, 40), s
        app = training_log.TrainingApp()
        try:
            assert len(app.tv.get_children()) == 1
            path = os.path.join(tempfile.mkdtemp(), "t.csv")
            app.export(path)
            assert len(open(path, encoding="utf-8-sig").read().splitlines()) == 4
        finally:
            app.destroy()
        training_log.save(training_log.load() * 300)
        assert len(training_log.load()) == 500
        with open(training_log.PATH, "w", encoding="utf-8") as f:
            f.write("{broken")
        assert training_log.load() == []
        training_log.save([])

    @test("ลายน้ำ: ไฟล์ใหม่ของโปรแกรมรวมทุกไฟล์ตรวจชื่อผู้พัฒนา")
    def _():
        here = os.path.dirname(os.path.abspath(__file__))
        for m in ("appbase", "robot_studio", "design_compare", "compare_view", "model_view", "drone_design",
                  "drone_design_gui", "drone_levels", "mission_levels", "arm_levels", "comm_signal", "training_log",
                  "frame_fem", "arm_design", "arm_design_gui", "mini_lab",
                  "theme", "home_view", "page_help",
                  "link_design", "link_design_gui", "comm_range", "design_form"):
            with open(os.path.join(here, m + ".py"), encoding="utf-8") as f:
                assert 'watermark.require("ffc4630ae4941800cd845021")' in f.read(), m


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    results, only = [], sys.argv[1:]

    def run(name):
        def wrap(fn):
            if only and not any(o in name for o in only):
                return fn
            try:
                fn()
                results.append(True)
                print("  ✔ " + name, flush=True)
            except Exception:                    # noqa: BLE001
                import traceback
                results.append(False)
                print("  ✘ " + name + "\n" + traceback.format_exc(limit=-3), flush=True)
            return fn
        return wrap
    register(run)
    print(f"\nผลรวม: ผ่าน {sum(results)}/{len(results)}")
    sys.exit(0 if all(results) else 1)
