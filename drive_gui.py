"""
drive_gui.py — GUI ทดสอบการคำนวณระบบขับเคลื่อนหุ่นยนต์ (Tkinter)
ใช้ฟังก์ชันคำนวณจาก drive_calc.py (ต้องอยู่โฟลเดอร์เดียวกัน)

รัน:  python drive_gui.py
"""
import math
import tkinter as tk
from tkinter import ttk

import appbase
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from drive_calc import (Requirement, Motor, Flipper, forces, wheel_requirements,
                        gear_range, check_gear, validate, flipper_torque, battery)
from compare_view import CompareTab
from design_compare import Design
from model_view import ModelTab

i18n.install()
FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
FONT_H = ("Leelawadee UI", 12, "bold")
GREEN, RED, BLUE, ORANGE, GREY = "#1a7f37", "#cf222e", "#0969da", "#bc4c00", "#8c959f"

# (key, label, default, from, to, step)
FIELDS = {
    "ข้อกำหนดหุ่นยนต์": [
        ("mass", "มวลหุ่นยนต์ (kg)", 35, 1, 500, 1),
        ("payload", "Payload (kg)", 30, 0, 500, 1),
        ("radius", "รัศมีล้อ/sprocket (m)", 0.1, 0.02, 0.5, 0.005),
        ("slope", "ทางชัน (องศา)", 17, 0, 45, 1),
        ("crr", "Crr แรงต้านการหมุน", 0.2, 0.01, 0.5, 0.01),
        ("velocity", "ความเร็ว (m/s)", 1.0, 0.1, 5, 0.1),
        ("accel_time", "เวลาเร่ง 0→v (s)", 3, 0.5, 20, 0.5),
        ("sf", "Safety Factor", 1.5, 1, 3, 0.1),
        ("motors", "จำนวนมอเตอร์ขับ", 2, 1, 8, 1),
    ],
    "สายพาน (เมื่อเลือก Track)": [
        ("track_length", "ความยาวสัมผัสพื้น L (m)", 0.6, 0.1, 2, 0.01),
        ("track_width", "ระยะห่างสายพาน B (m)", 0.34, 0.1, 2, 0.01),
        ("mu_turn", "μ ตอนเลี้ยว", 0.5, 0.1, 1, 0.05),
    ],
    "มอเตอร์ และเกียร์": [
        ("motor_rpm", "รอบ nominal (rpm)", 5000, 100, 20000, 100),
        ("motor_torque", "แรงบิด nominal (N·m)", 0.879, 0.01, 20, 0.01),
        ("motor_maxpower", "กำลังสูงสุด (W)", 460, 10, 5000, 10),
        ("gear", "อัตราทดที่เลือก (:1)", 30, 1, 200, 1),
        ("gear_eff", "ประสิทธิภาพเกียร์ η", 0.9, 0.5, 1, 0.01),
    ],
    "Flipper และแบตเตอรี่": [
        ("flipper_mass", "มวลที่ Flipper ยก (kg)", 20, 0, 200, 1),
        ("flipper_cg", "ระยะ CG จากจุดหมุน (m)", 0.25, 0.01, 1, 0.01),
        ("hours", "เวลาใช้งาน (h)", 2, 0.5, 12, 0.5),
    ],
}


class App(appbase.AppWindow):
    def __init__(self, state=None):
        super().__init__()               # self.restart ตั้งเมื่อสลับภาษา: ค่าที่กรอก + สถานะแบบจำลอง
        state = state or {}
        self.on_open_sim = None          # โปรแกรมรวมตั้งค่า: เปิดหน้าแบบจำลองแทนการเปิดหน้าต่างใหม่
        self.params = None
        self.title(f"คำนวณระบบขับเคลื่อนหุ่นยนต์ — Drive System Calculator   {WM}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{min(1280, sw - 20)}x{min(800, sh - 90)}+5+5")
        self.minsize(1100, 700)
        self.option_add("*Font", FONT)
        style = ttk.Style(self)
        style.configure("TLabelframe.Label", font=FONT_B)

        self.vars = {}
        self.drive = tk.StringVar(value="wheel")
        self.dtype = None                # ระบบขับที่เลือกจากตารางเปรียบเทียบ (None = ค่าเริ่มต้นของล้อ/สายพาน)
        self._build_inputs()
        self._build_outputs(state.get("saved"))
        if state:
            self.set_fields(state["vars"], state["dtype"])
        self.after(50, self.recalc)
        if state.get("sim") is not None:
            self.after(300, lambda: self.open_sim(state["sim"]))

    def export_state(self):
        return {"dtype": self.design_dtype(), "vars": self.field_values(), "saved": self.compare.saved}

    def toggle_lang(self):
        """สลับ ไทย/English: เก็บค่าที่กรอกและแบบจำลองที่เปิดอยู่ แล้วสร้างหน้าต่างใหม่"""
        sim_state = None
        if not self.embedded:
            from drive_sim3d import Sim3D
            for w in self.winfo_children():
                if isinstance(w, Sim3D):
                    sim_state = w.export_state()
                    w._close(relaunch=True)
        super().toggle_lang()
        if self.restart:
            self.restart["sim"] = sim_state

    # ------------------------------------------------------------ inputs
    def _build_inputs(self):
        left = ttk.Frame(self, padding=8)
        left.pack(side="left", fill="y")

        df = ttk.LabelFrame(left, text="ระบบขับเคลื่อน", padding=(6, 2))
        df.pack(fill="x", pady=2)
        ttk.Button(df, text=i18n.toggle_label(), command=self.toggle_lang).pack(side="right")
        for val, txt in (("wheel", "ล้อ (Wheel)"), ("track", "สายพาน (Track)")):
            ttk.Radiobutton(df, text=txt, value=val, variable=self.drive,
                            command=self._drive_changed).pack(side="left", padx=6)

        for group, items in FIELDS.items():
            lf = ttk.LabelFrame(left, text=group, padding=(6, 3))
            lf.pack(fill="x", pady=2)
            for row, (key, label, default, lo, hi, step) in enumerate(items):
                ttk.Label(lf, text=label).grid(row=row, column=0, sticky="w")
                v = tk.StringVar(value=str(default))
                v.trace_add("write", lambda *_: self.recalc())
                sb = ttk.Spinbox(lf, textvariable=v, from_=lo, to=hi,
                                 increment=step, width=9, justify="right")
                sb.grid(row=row, column=1, sticky="e", padx=(8, 0), pady=0)
                self.vars[key] = (v, default)
            lf.columnconfigure(0, weight=1)

        btns = ttk.Frame(left)
        btns.pack(fill="x", pady=4)
        ttk.Button(btns, text="รีเซ็ตเป็นโจทย์ในเอกสาร",
                   command=self.reset).pack(side="left")
        ttk.Button(btns, text="ใช้อัตราทดที่แนะนำ",
                   command=self.use_recommended).pack(side="right")
        ttk.Button(left, text="▶ เปิดแบบจำลอง 3D (ทดสอบขับ)",
                   command=self.open_sim).pack(fill="x", pady=(0, 4))

    # ------------------------------------------------------------ แบบปัจจุบัน
    def _drive_changed(self):
        self.dtype = None
        self.recalc()

    def design_dtype(self):
        """ระบบขับ 1 ใน 6 แบบ (drive_sim3d.DRIVES)"""
        return self.dtype or ("hybrid" if self.drive.get() == "track" else "skid4")

    def design(self):
        r, mot, gear, eta = self.params
        return Design(r, mot, gear, eta, self.design_dtype())

    def field_values(self):
        return {k: v.get() for k, (v, _d) in self.vars.items()}

    def set_fields(self, values, dtype=None):
        """ใส่ค่าหลายช่องพร้อมกัน แล้วคำนวณครั้งเดียว"""
        if dtype:
            self.dtype = dtype
            self.drive.set("track" if dtype in ("track", "hybrid") else "wheel")
        self._hold = True
        try:
            for k, val in values.items():
                if k in self.vars:
                    self.vars[k][0].set(f"{val:g}" if isinstance(val, float) else str(val))
        finally:
            self._hold = False
        self.recalc()

    def apply_row(self, fields):
        """ใช้แถวที่เลือกจากตารางเปรียบเทียบ"""
        self.set_fields(fields, fields.get("dtype"))

    def current(self):
        """(Design, ค่าที่กรอก) ของแบบปัจจุบัน สำหรับบันทึกไว้เทียบ"""
        return self.design(), {**self.field_values(), "dtype": self.design_dtype()}

    def refresh_tab(self, _e=None):
        """คำนวณเฉพาะแท็บที่เปิดอยู่"""
        if self.params:
            tab = self.tabs.nametowidget(self.tabs.select())
            if tab in (self.compare, self.model):
                tab.refresh()

    def reset(self):
        self.dtype = None
        self.drive.set("wheel")
        for v, default in self.vars.values():
            v.set(str(default))

    def use_recommended(self):
        if getattr(self, "recommended", None):
            self.vars["gear"][0].set(str(self.recommended))

    def open_sim(self, state=None):
        if not self.params:
            return
        if self.on_open_sim:
            self.on_open_sim()
            return
        from drive_sim3d import Sim3D
        Sim3D(self, lambda: self.params, state or {"dtype": self.design_dtype()})

    def get(self, key):
        v, _ = self.vars[key]
        return float(v.get())

    # ------------------------------------------------------------ outputs
    def _build_outputs(self, saved=None):
        right = ttk.Frame(self, padding=8)
        right.pack(side="left", fill="both", expand=True)

        top = ttk.Frame(right)
        top.pack(fill="x")
        self.cards = {}
        for key, title in (("torque", "แรงบิดต่อมอเตอร์"), ("speed", "ความเร็วที่ได้"),
                           ("power", "กำลังต่อมอเตอร์"), ("range", "ช่วงอัตราทดที่ใช้ได้")):
            f = tk.Frame(top, bd=1, relief="solid", padx=10, pady=6, bg="white")
            f.pack(side="left", fill="x", expand=True, padx=4)
            tk.Label(f, text=title, bg="white", fg=GREY).pack(anchor="w")
            val = tk.Label(f, text="-", bg="white", font=("Leelawadee UI", 16, "bold"))
            val.pack(anchor="w")
            sub = tk.Label(f, text="", bg="white", fg=GREY)
            sub.pack(anchor="w")
            self.cards[key] = (val, sub)

        self.tabs = ttk.Notebook(right)
        self.tabs.pack(fill="both", expand=True, pady=8)
        mid = ttk.Frame(self.tabs, padding=6)
        self.compare = CompareTab(self.tabs, self.current, self.apply_row, saved)
        self.model = ModelTab(self.tabs, self.design, self.open_sim)
        self.tabs.add(mid, text="📈 ผลคำนวณ")
        self.tabs.add(self.compare, text="📊 ตารางเปรียบเทียบ")
        self.tabs.add(self.model, text="🧊 โมเดลหลังออกแบบ")
        self.tabs.bind("<<NotebookTabChanged>>", self.refresh_tab)

        self.canvas = tk.Canvas(mid, bg="white", highlightthickness=1,
                                highlightbackground="#d0d7de")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.recalc())

        self.text = tk.Text(mid, width=46, font=("Consolas", 10), bd=1,
                            relief="solid", padx=8, pady=6, wrap="none")
        self.text.pack(side="left", fill="y", padx=(8, 0))
        self.text.tag_configure("h", font=("Leelawadee UI", 10, "bold"))
        self.text.tag_configure("ok", foreground=GREEN)
        self.text.tag_configure("bad", foreground=RED)
        self.text.tag_configure("th", font=("Leelawadee UI", 10))

        self.status = ttk.Label(right, text="", foreground=RED)
        self.status.pack(fill="x")

    def card(self, key, value, sub, ok=None):
        val, s = self.cards[key]
        val.config(text=value, fg={True: GREEN, False: RED, None: "black"}[ok])
        s.config(text=sub)

    # ------------------------------------------------------------ compute
    def recalc(self):
        if getattr(self, "_hold", False):
            return
        try:
            r = Requirement(
                robot_mass=self.get("mass"), payload=self.get("payload"),
                wheel_radius=self.get("radius"), slope_deg=self.get("slope"),
                c_rr=self.get("crr"), velocity=self.get("velocity"),
                accel_time=self.get("accel_time"), safety_factor=self.get("sf"),
                n_motors=max(1, int(self.get("motors"))), drive=self.drive.get(),
                track_length=self.get("track_length"),
                track_width=self.get("track_width"), mu_turn=self.get("mu_turn"),
                operating_time=self.get("hours"))
            mot = Motor(nominal_speed=self.get("motor_rpm"),
                        nominal_torque=self.get("motor_torque"),
                        max_power=self.get("motor_maxpower"))
            fl = Flipper(mass_lifted=self.get("flipper_mass"),
                         cg_distance=self.get("flipper_cg"))
            gear, eta = self.get("gear"), self.get("gear_eff")
            validate(r, mot, gear, eta)
        except (ValueError, ZeroDivisionError, tk.TclError) as e:
            self.status.config(text=f"ข้อมูลไม่ถูกต้อง: {e}")
            return
        self.status.config(text="")

        f = forces(r)
        req = wheel_requirements(r, f)
        i_min, i_max = gear_range(req, mot, eta)
        c = check_gear(r, req, mot, gear, eta)
        self.recommended = math.ceil(i_min) if i_min <= i_max else None
        self.params = (r, mot, gear, eta)

        self.card("torque", f"{c['torque']:.2f} N·m",
                  f"ต้องการ {req['torque_per_motor']:.2f} N·m  ({c['torque_margin']:+.1f}%)",
                  c["torque_ok"])
        self.card("speed", f"{c['speed']*3.6:.2f} km/h",
                  f"ต้องการ {r.velocity*3.6:.2f} km/h", c["speed_ok"])
        self.card("power", f"{req['power_per_motor']:.0f} W",
                  f"Max ของมอเตอร์ {mot.max_power:.0f} W", c["power_ok"])
        if i_min <= i_max:
            self.card("range", f"{math.ceil(i_min)} – {math.floor(i_max)} : 1",
                      f"เลือกอยู่ {gear:g}:1",
                      math.ceil(i_min) <= gear <= math.floor(i_max))
        else:
            self.card("range", "ไม่มีช่วงที่ผ่าน", "เปลี่ยนมอเตอร์/ล้อ/ข้อกำหนด", False)

        self._write_details(r, f, req, mot, fl, i_min, i_max)
        self._draw_chart(r, req, mot, eta, gear, i_min, i_max)
        watermark.stamp(self.canvas, self.canvas.winfo_width(), self.canvas.winfo_height(), top=True)
        self.refresh_tab()

    def _write_details(self, r, f, req, mot, fl, i_min, i_max):
        t = self.text
        t.config(state="normal")
        t.delete("1.0", "end")
        t.insert("end", "แรงต้าน\n", "h")
        names = {"rolling": "Rolling", "grade": "Grade", "accel": "Accel", "turning": "Turning"}
        for k, n in names.items():
            if k in f:
                t.insert("end", f"  {n:<9}{f[k]:8.1f} N  {f[k]/f['total']*100:5.1f}%\n")
        t.insert("end", f"  {'Total':<9}{f['total']:8.1f} N\n\n")

        t.insert("end", "ที่ล้อ\n", "h")
        t.insert("end", f"  T = F·r       {req['torque_total']:8.2f} N·m\n")
        t.insert("end", f"  T × SF        {req['torque_sf']:8.2f} N·m\n")
        t.insert("end", f"  T / motor     {req['torque_per_motor']:8.2f} N·m\n")
        t.insert("end", f"  wheel speed   {req['wheel_rpm']:8.1f} rpm\n")
        t.insert("end", f"  P total       {req['power']:8.1f} W\n\n")

        t.insert("end", "อัตราทด\n", "h")
        t.insert("end", f"  i_min (torque){i_min:8.1f}\n")
        t.insert("end", f"  i_max (speed) {i_max:8.1f}\n\n")

        t.insert("end", "ตารางอัตราทด\n", "h")
        t.insert("end", "     i   T(N·m)  v(km/h)\n")
        for i in (10, 20, 30, 36, 40, 50, 60, 80):
            cc = check_gear(r, req, mot, i, self.get("gear_eff"))
            tag = "ok" if cc["torque_ok"] and cc["speed_ok"] else "bad"
            t.insert("end", f"  {i:>4}  {cc['torque']:7.2f}  {cc['speed']*3.6:7.2f}\n", tag)

        t.insert("end", "\nFlipper\n", "h")
        t.insert("end", f"  T = m·g·d·SF  {flipper_torque(fl, r.safety_factor):8.1f} N·m\n")

        flat = Requirement(**{**r.__dict__, "slope_deg": 0.0})
        b = battery(r, forces(flat)["total"])
        t.insert("end", "\nแบตเตอรี่ (ทางราบ)\n", "h")
        t.insert("end", f"  P avg         {b['p_avg']:8.1f} W\n")
        t.insert("end", f"  Energy        {b['energy_wh']:8.0f} Wh\n")
        t.insert("end", f"  @ {r.battery_voltage:.0f} V        {b['capacity_ah']:8.1f} Ah\n")
        t.config(state="disabled")

    # ------------------------------------------------------------ chart
    def _draw_chart(self, r, req, mot, eta, gear, i_min, i_max):
        cv = self.canvas
        cv.delete("all")
        W, H = cv.winfo_width(), cv.winfo_height()
        if W < 100 or H < 100:
            return
        watermark.faint(cv, W, H)                    # ลายน้ำจางแนวทแยง ด้านหลังกราฟ
        x_max = max(80, gear * 1.3, min(i_max * 1.3, 300) if i_max < 1e6 else 80)
        ml, mr, mt, gap = 60, 20, 30, 50
        ph = (H - mt - gap - 40) / 2
        pw = W - ml - mr
        X = lambda i: ml + i / x_max * pw

        def panel(y0, title, y_unit, curve, need, y_top):
            Y = lambda v: y0 + ph - min(v, y_top) / y_top * ph
            cv.create_text(ml, y0 - 14, text=title, anchor="w", font=FONT_B)
            # valid gear region
            if i_min <= i_max:
                cv.create_rectangle(X(max(i_min, 0)), y0, X(min(i_max, x_max)), y0 + ph,
                                    fill="#dafbe1", outline="")
            # grid + axes
            for k in range(6):
                v = y_top * k / 5
                cv.create_line(ml, Y(v), ml + pw, Y(v), fill="#eaeef2")
                cv.create_text(ml - 6, Y(v), text=f"{v:.0f}" if y_top >= 10 else f"{v:.1f}",
                               anchor="e", fill=GREY)
            for k in range(0, int(x_max) + 1, max(10, int(x_max / 8) // 10 * 10)):
                cv.create_line(X(k), y0 + ph, X(k), y0 + ph + 4, fill=GREY)
                cv.create_text(X(k), y0 + ph + 12, text=str(k), fill=GREY)
            cv.create_rectangle(ml, y0, ml + pw, y0 + ph, outline="#d0d7de")
            cv.create_text(ml - 45, y0 + ph / 2, text=y_unit, angle=90, fill=GREY)
            # requirement line
            cv.create_line(ml, Y(need), ml + pw, Y(need), fill=RED, dash=(6, 3), width=2)
            cv.create_text(ml + pw - 4, Y(need) - 8, text=f"ต้องการ {need:.2f}",
                           anchor="e", fill=RED)
            # curve
            pts = []
            for s in range(1, 201):
                i = x_max * s / 200
                pts += [X(i), Y(curve(i))]
            cv.create_line(*pts, fill=BLUE, width=2, smooth=True)
            # selected gear
            val = curve(gear)
            cv.create_line(X(gear), y0, X(gear), y0 + ph, fill=ORANGE, width=1)
            cv.create_oval(X(gear) - 5, Y(val) - 5, X(gear) + 5, Y(val) + 5,
                           fill=ORANGE, outline="white")
            cv.create_text(X(gear) + 8, Y(val) - 10, text=f"{gear:g}:1 → {val:.2f}",
                           anchor="w", fill=ORANGE, font=FONT_B)

        tq = lambda i: mot.nominal_torque * i * eta
        sp = lambda i: mot.nominal_speed / i * 2 * math.pi * r.wheel_radius / 60 * 3.6
        need_t, need_v = req["torque_per_motor"], r.velocity * 3.6
        panel(mt, "แรงบิดที่ล้อต่อมอเตอร์ vs อัตราทด", "N·m", tq, need_t,
              max(need_t * 2, tq(gear) * 1.2))
        panel(mt + ph + gap, "ความเร็วหุ่นยนต์ vs อัตราทด", "km/h", sp, need_v,
              max(need_v * 3, 1))
        cv.create_text(ml + pw / 2, H - 10, text="อัตราทดเกียร์ (i : 1)   "
                       "■ พื้นเขียว = ช่วงที่ผ่านทั้งแรงบิดและความเร็ว", fill=GREY)


i18n.add({
    "📈 ผลคำนวณ": "📈 Results", "📊 ตารางเปรียบเทียบ": "📊 Comparison table",
    "🧊 โมเดลหลังออกแบบ": "🧊 Designed model",
})


def main():
    import sys
    if "--lang" in sys.argv[1:-1]:
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    state = None
    while True:                          # สลับภาษาแล้วสร้างหน้าต่างใหม่โดยคงค่าเดิม
        app = App(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
