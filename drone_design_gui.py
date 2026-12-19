"""
drone_design_gui.py — หน้าออกแบบโดรน: กรอกค่า → ผลคำนวณ → ตารางเปรียบเทียบ → โมเดล 3 มิติ → ทดสอบบินทุกด่าน

สูตรอยู่ใน drone_design.py · ด่านและระบบบินอัตโนมัติอยู่ใน drone_levels.py
"""
import math
import tkinter as tk
from tkinter import ttk

import appbase
import compare_view
import drone_design as dd
import drone_levels as dl
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from drone_sim import Drone, L, World
from model_view import draw_robot
from sim_common import Cam3D, line3

FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
GREEN, RED, GREY, BLUE = "#1a7f37", "#cf222e", "#6e7781", "#0969da"


# ---------------------------------------------------------------- ผลคำนวณ
def result_lines(d):
    """ข้อความผลคำนวณ [(ข้อความ, สี)] พร้อมขั้นตอน"""
    p, m = dd.performance(d), dd.masses(d)
    row = dd.evaluate(d, "")

    def mark(ok):
        return "ok" if ok else "bad"
    tip = []
    if p["tw"] < dd.TW_MIN:
        tip.append(L(f"แรงขับถูกจำกัดโดย {i18n.tr(p['limit'])} — แก้ที่จุดนี้ก่อน",
                     f"Thrust is limited by {i18n.tr(p['limit'])} — fix this first"))
    if abs(d.kv / dd.balanced_kv(d) - 1) > 0.15:
        tip.append(L(f"KV ที่พอดีกับกำลังมอเตอร์และใบพัดนี้ ≈ {dd.balanced_kv(d)}",
                     f"KV that suits this motor power and prop ≈ {dd.balanced_kv(d)}"))
    if p["minutes"] < d.t_req:
        tip.append(L("เพิ่มเวลาบิน: ใบพัดใหญ่ขึ้นก่อน แล้วค่อยเพิ่มแบตเตอรี่ (ดูตารางเปรียบเทียบ)",
                     "For more flight time: try a bigger propeller first, then more battery (see the comparison table)"))
    return [
        (i18n.tr(row["result"]) + (" — " + i18n.tr(row["why"]) if row["why"] else ""), mark(row["ok"])),
        ("", ""),
        (L("1) น้ำหนัก", "1) Mass"), "h"),
        (L(f"  บรรทุก {m['payload']:.2f} + โครง {m['frame']:.2f} + มอเตอร์ {m['motors']:.2f} + แบต {m['battery']:.2f}"
           f" = {p['mass']:.2f} kg",
           f"  payload {m['payload']:.2f} + frame {m['frame']:.2f} + motors {m['motors']:.2f} + battery "
           f"{m['battery']:.2f} = {p['mass']:.2f} kg"), ""),
        (L("2) แรงขับสูงสุด", "2) Maximum thrust"), "h"),
        (f"  Ct·ρ·n²·D⁴ = {dd.rpm_thrust(d)[0]:.1f} N  ·  (P·η·√(2ρA))^⅔ = {dd.thrust_for(d, d.p_max):.1f} N", ""),
        (L(f"  ใช้ค่าต่ำสุด {p['t_max']:.1f} N ต่อใบพัด (จำกัดโดย {i18n.tr(p['limit'])})",
           f"  lowest value {p['t_max']:.1f} N per rotor (limited by {i18n.tr(p['limit'])})"), ""),
        (f"  T/W = {d.rotors} × {p['t_max']:.1f} / ({p['mass']:.2f} × 9.81) = {p['tw']:.2f}   (≥ 2)",
         mark(p["tw"] >= dd.TW_MIN)),
        (L("3) ลอยนิ่ง", "3) Hover"), "h"),
        (f"  P = T^1.5 / √(2ρA) / η × {d.rotors} + {d.avionics:g} = {p['hover_w']:.0f} W  ·  {p['amps']:.1f} A", ""),
        (L(f"  คันเร่งลอยนิ่ง ≈ {p['throttle']:.0f}%", f"  hover throttle ≈ {p['throttle']:.0f}%"), ""),
        (L("4) เวลาบิน", "4) Flight time"), "h"),
        (L(f"  {dd.energy(d):.0f} Wh × 80% / {p['hover_w']:.0f} W = {p['minutes']:.1f} นาที   (ต้องการ {d.t_req:g})",
           f"  {dd.energy(d):.0f} Wh × 80% / {p['hover_w']:.0f} W = {p['minutes']:.1f} min   (need {d.t_req:g})"),
         mark(p["minutes"] >= d.t_req)),
        (L("5) ลมและความเร็ว", "5) Wind and speed"), "h"),
        (L(f"  เอียงได้ {math.degrees(p['tilt']):.0f}° → ความเร็ว/ลมสูงสุด ≈ {p['v_max']:.1f} m/s   (ต้องการ {d.wind_req:g})",
           f"  tilt {math.degrees(p['tilt']):.0f}° → max speed/wind ≈ {p['v_max']:.1f} m/s   (need {d.wind_req:g})"),
         mark(p["v_max"] >= d.wind_req)),
        (L("6) ไฟฟ้าและใบพัด", "6) Electrical and propeller"), "h"),
        (L(f"  กระแสสูงสุด {p['amps_max']:.0f} A จากที่แบตจ่ายได้ {p['amps_limit']:.0f} A",
           f"  max current {p['amps_max']:.0f} A of the battery's {p['amps_limit']:.0f} A"), ""),
        (L(f"  ปลายใบพัด {p['tip']:.0f} m/s (ไม่เกิน {dd.TIP_MAX:.0f}) · กว้างรวม {p['span'] * 100:.0f} cm",
           f"  blade tips {p['tip']:.0f} m/s (max {dd.TIP_MAX:.0f}) · overall width {p['span'] * 100:.0f} cm"),
         mark(p["tip"] <= dd.TIP_MAX)),
        *([("", ""), (L("คำแนะนำ", "Advice"), "h")] if tip else []), *[("  • " + t, "") for t in tip],
        ("", ""),
        ("ค่าประมาณขั้นออกแบบเบื้องต้น — เทียบตารางแรงขับของผู้ผลิตมอเตอร์ก่อนสร้างจริง", "dim"),
    ]


# ---------------------------------------------------------------- โมเดล
class DroneModelTab(ttk.Frame):
    """โดรน 3 มิติตามขนาดที่ออกแบบ + ให้ระบบบินเองทดสอบแบบในทุกด่าน"""

    def __init__(self, master, get_design, open_sim):
        super().__init__(master, padding=6)
        self.get_design, self.open_sim = get_design, open_sim
        self.cam = Cam3D(target=(0.0, 0.0, 0.1), yaw=math.radians(215), pitch=math.radians(30), dist=2.0, fov=42)
        self.show_dim, self.spin = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
        self.design = self.drone = None
        self.test_job = None
        side = ttk.Frame(self, width=360)
        side.pack(side="right", fill="y", padx=(8, 0))
        side.pack_propagate(False)
        self.cv = tk.Canvas(self, bg="#f6f8fa", highlightthickness=1, highlightbackground="#d0d7de")
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<ButtonPress-1>", lambda e: setattr(self, "_from", (e.x, e.y)))
        self.cv.bind("<B1-Motion>", self._drag)
        self.cv.bind("<MouseWheel>", lambda e: (self.cam.orbit(0, 0, -e.delta / 1200), self.draw()))
        self.cv.bind("<Configure>", lambda e: self.draw())
        ttk.Checkbutton(side, text="แสดงขนาด", variable=self.show_dim, command=self.draw).pack(anchor="w")
        ttk.Checkbutton(side, text="หมุนใบพัด", variable=self.spin).pack(anchor="w")
        ttk.Button(side, text="🚁 บินแบบนี้ในด่านฝึก", command=self.open_sim).pack(fill="x", pady=(6, 0))
        self.test_btn = ttk.Button(side, text="▶ ให้ระบบบินทดสอบทุกด่าน", command=self.start_tests)
        self.test_btn.pack(fill="x", pady=4)
        self.tv = ttk.Treeview(side, columns=("lv", "res", "time", "bat"), show="headings")
        for c, head, w in (("lv", "ด่าน", 170), ("res", "ผล", 70), ("time", "เวลา (s)", 55), ("bat", "แบตเหลือ", 60)):
            self.tv.heading(c, text=head)
            self.tv.column(c, width=w, anchor="w" if c == "lv" else "center")
        self.tv.tag_configure("ok", foreground=GREEN)
        self.tv.tag_configure("bad", foreground=RED)
        self.tv.pack(fill="both", expand=True)
        self._job = self.after(40, self._loop)

    def refresh(self):
        d = self.get_design()
        if d != self.design:
            self.stop_tests()
            self.tv.delete(*self.tv.get_children())
        self.design = d
        self.drone = Drone(dd.flight_spec(d))
        self.cam.dist = max(1.2, 2.6 * dd.performance(d)["span"])
        self.draw()

    def draw(self):
        cv, W, H = self.cv, self.cv.winfo_width(), self.cv.winfo_height()
        cv.delete("all")
        if not self.drone or W < 50:
            return
        self.cam.set_view(W, H)
        s = math.ceil(dd.performance(self.design)["span"] / 0.4) * 0.2 + 0.2
        for k in range(-round(s / 0.2), round(s / 0.2) + 1):
            line3(cv, self.cam, (k * 0.2, -s, 0), (k * 0.2, s, 0), fill="#d0d7de")
            line3(cv, self.cam, (-s, k * 0.2, 0), (s, k * 0.2, 0), fill="#d0d7de")
        draw_robot(cv, self.cam, self.drone)
        if self.show_dim.get():
            self._dimensions(cv)
        row = dd.evaluate(self.design, "")
        cv.create_text(12, 12, anchor="nw", font=("Leelawadee UI", 13, "bold"),
                       text=f"{self.design.rotors} × {self.design.prop:g} in · {row['mass']:.2f} kg")
        cv.create_text(12, 38, anchor="nw", font=FONT_B, fill=GREEN if row["ok"] else RED,
                       text=row["result"] + (f" — {row['why']}" if row["why"] else ""))
        cv.create_text(12, 60, anchor="nw", font=FONT, text=L(
            f"T/W {row['tw']:.2f} · บิน {row['minutes']:.1f} นาที · ทนลม {row['wind']:.1f} m/s",
            f"T/W {row['tw']:.2f} · {row['minutes']:.1f} min flight · {row['wind']:.1f} m/s wind"))
        cv.create_text(12, H - 12, anchor="sw", fill=GREY, text="ลากเมาส์ = หมุน · ล้อเมาส์ = ซูม")
        watermark.stamp(cv, W, H)

    def _dimensions(self, cv):
        p, arm, r = dd.performance(self.design), dd.arm_length(self.design), dd.prop_m(self.design) / 2
        s = p["span"] / 2

        def dim(a, b, text):
            if line3(cv, self.cam, a, b, fill=BLUE, width=2, arrow="both"):
                q = self.cam.proj(tuple((x + y) / 2 for x, y in zip(a, b)))
                t = cv.create_text(q[0], q[1] - 10, text=text, fill=BLUE, font=FONT_B)
                cv.tag_raise(t, cv.create_rectangle(*cv.bbox(t), fill="white", outline=""))
        dim((-s, -s - 0.12, 0), (s, -s - 0.12, 0), L(f"กว้างรวม {p['span'] * 100:.0f} cm",
                                                    f"overall {p['span'] * 100:.0f} cm"))
        a = math.pi / self.design.rotors
        ex, ey = arm * math.cos(a), arm * math.sin(a)
        dim((ex - r, ey, 0.24), (ex + r, ey, 0.24), f"Ø {2 * r * 100:.0f} cm")

    def _loop(self):
        delay = appbase.HIDDEN_MS
        if self.winfo_viewable() and self.drone and self.spin.get():
            self.drone.prop += 0.5
            self.draw()
            delay = 40
        self._job = self.after(delay, self._loop)

    def _drag(self, e):
        x0, y0 = self._from
        self._from = (e.x, e.y)
        self.cam.orbit(-(e.x - x0) * 0.01, (e.y - y0) * 0.01)
        self.draw()

    # ------------------------------------------------------------ ทดสอบทุกด่าน
    def start_tests(self):
        self.stop_tests()
        self.refresh()
        self.tv.delete(*self.tv.get_children())
        self.test_btn.config(state="disabled")
        todo = [lv for lv in dl.LEVELS if lv.stars]

        def work():
            if not todo:
                self.stop_tests()
                return
            self._add_result(todo.pop(0))
            self.test_job = self.after(10, work)
        self.test_job = self.after(10, work)

    def _add_result(self, lv):
        drone, world = Drone(dd.flight_spec(self.design)), World(lv)
        drone.start_level(lv)
        run = dl.fly(lv, drone, world)
        self.tv.insert("", "end", tags=("bad" if run.failed else "ok",), values=(
            i18n.tr(lv.name), i18n.tr("✘ ไม่ผ่าน" if run.failed else "✔ ผ่าน"), f"{run.time:.0f}",
            f"{drone.battery:.0f}%"))

    def stop_tests(self):
        if self.test_job:
            self.after_cancel(self.test_job)
            self.test_job = None
        self.test_btn.config(state="normal")

    def destroy(self):
        self.after_cancel(self._job)
        self.stop_tests()
        super().destroy()


# ---------------------------------------------------------------- หน้าต่าง
class DroneDesignApp(appbase.AppWindow):
    def __init__(self, state=None):
        super().__init__()
        st = state or {}
        self.title(f"ออกแบบโดรน   {WM}")
        self.geometry("1300x760")
        self.on_open_sim = lambda: self.note.config(text="เปิดผ่านโปรแกรมรวม (robot_studio.py) เพื่อบินแบบนี้")
        self.vars = {}
        self._build_fields(st.get("fields") or dd.fields_of(dd.DroneDesign()))
        self.tabs = ttk.Notebook(self)
        self.tabs.pack(side="left", fill="both", expand=True, padx=(0, 6), pady=6)
        self.out = tk.Text(self.tabs, wrap="word", font=("Consolas", 11), relief="flat", padx=14, pady=10)
        for tag, color in (("ok", GREEN), ("bad", RED), ("h", BLUE), ("dim", GREY)):
            self.out.tag_configure(tag, foreground=color)
        self.out.tag_configure("h", font=("Leelawadee UI", 11, "bold"))
        self.compare = compare_view.CompareTab(self.tabs, self.current, self.apply_row, st.get("saved"), module=dd)
        self.model = DroneModelTab(self.tabs, self.design, lambda: self.on_open_sim())
        for w, text in ((self.out, "ผลคำนวณ"), (self.compare, "ตารางเปรียบเทียบ"), (self.model, "โมเดลหลังออกแบบ")):
            self.tabs.add(w, text=text)
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: self.refresh_tab())
        self.recalc()
        self.tabs.select(st.get("tab", 0))

    def _build_fields(self, values):
        side = ttk.LabelFrame(self, text="ค่าที่กรอก", padding=8)
        side.pack(side="left", fill="y", padx=6, pady=6)
        for i, (key, label, lo, hi, step) in enumerate(dd.FIELDS):
            ttk.Label(side, text=label).grid(row=i, column=0, sticky="w", pady=3)
            var = self.vars[key] = tk.StringVar(value=f"{values[key]:g}")
            sp = ttk.Spinbox(side, textvariable=var, from_=lo, to=hi, increment=step, width=9, command=self.recalc)
            sp.grid(row=i, column=1, padx=(8, 0))
            sp.bind("<KeyRelease>", lambda e: self.recalc())
        self.note = ttk.Label(side, foreground=RED, wraplength=260)
        self.note.grid(row=len(dd.FIELDS), column=0, columnspan=2, sticky="w", pady=6)
        ttk.Label(side, text=watermark.TEXT, foreground=GREY).grid(row=len(dd.FIELDS) + 1, column=0, columnspan=2, sticky="w")

    def design(self):
        """แบบจากช่องกรอก (ช่องที่ไม่ใช่ตัวเลข = ใช้แบบล่าสุดที่ถูกต้อง)"""
        try:
            self._last = dd.make_design({k: v.get() for k, v in self.vars.items()})
            self.note.config(text="")
        except ValueError:
            self.note.config(text="กรอกเป็นตัวเลขเท่านั้น")
        return getattr(self, "_last", dd.DroneDesign())

    def current(self):
        d = self.design()
        return d, dd.fields_of(d)

    def apply_row(self, values):
        for k, v in values.items():
            self.vars[k].set(f"{v:g}")
        self.recalc()

    def recalc(self):
        self.out.config(state="normal")
        self.out.delete("1.0", "end")
        for text, tag in result_lines(self.design()):
            self.out.insert("end", i18n.tr(text) + "\n", tag)
        self.out.config(state="disabled")
        self.refresh_tab()

    def refresh_tab(self):
        tab = self.tabs.index("current") if self.tabs.tabs() else 0
        if tab:
            (self.compare if tab == 1 else self.model).refresh()

    def export_state(self):
        return {"fields": self.current()[1], "saved": self.compare.saved, "tab": self.tabs.index("current")}


i18n.add({
    "ออกแบบโดรน": "Drone design", "เปิดผ่านโปรแกรมรวม (robot_studio.py) เพื่อบินแบบนี้":
        "Open the unified program (robot_studio.py) to fly this design",
    "ผลคำนวณ": "Results", "ตารางเปรียบเทียบ": "Comparison table", "โมเดลหลังออกแบบ": "Designed model",
    "ค่าที่กรอก": "Inputs", "กรอกเป็นตัวเลขเท่านั้น": "Numbers only", "แสดงขนาด": "Show dimensions",
    "หมุนใบพัด": "Spin propellers", "🚁 บินแบบนี้ในด่านฝึก": "🚁 Fly this design in the training levels",
    "▶ ให้ระบบบินทดสอบทุกด่าน": "▶ Autopilot test on every level", "เวลา (s)": "Time (s)", "แบตเหลือ": "Battery",
    "ค่าประมาณขั้นออกแบบเบื้องต้น — เทียบตารางแรงขับของผู้ผลิตมอเตอร์ก่อนสร้างจริง":
        "Preliminary estimates — check the motor maker's thrust table before building",
    "ลากเมาส์ = หมุน · ล้อเมาส์ = ซูม": "Drag = rotate · wheel = zoom",
})
i18n.install()


def main():
    state = None
    while True:
        app = DroneDesignApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
