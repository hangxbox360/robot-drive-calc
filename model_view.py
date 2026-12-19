"""
model_view.py — แท็บ "โมเดลหลังออกแบบ": หุ่นยนต์ 3 มิติตามขนาดที่คำนวณ + ทดสอบแบบในทุกสนาม

รูปทรงมาจาก drive_sim3d.Robot ตัวเดียวกับแบบจำลองขับจริง ภาพจึงตรงกับที่จะขับ
แต่ละส่วนของภาพเป็นฟังก์ชันแยก: draw_ground / draw_robot / draw_dimensions / draw_summary
"""
import math
import tkinter as tk
from tkinter import ttk

import appbase
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
import design_compare as dc
from drive_sim3d import SCENARIOS, Robot, build_scenario, cross, dot, norm, shade, simulate, sub
from sim_common import Cam3D, line3

FONT_B = ("Leelawadee UI", 10, "bold")
GREEN, RED, GREY, BLUE = "#1a7f37", "#cf222e", "#6e7781", "#0969da"
COURSES = [(k, n) for k, n in SCENARIOS if k != "free"]


# ---------------------------------------------------------------- วาดแต่ละส่วน
def make_robot(d, on_slope):
    """หุ่นยนต์ตามแบบ วางบนทางชันที่กำหนดหรือบนพื้นราบ"""
    rb = Robot(d.req, d.motor, d.gear, d.gear_eff, d.dtype)
    rb.pitch = math.radians(d.req.slope_deg) if on_slope else 0.0
    rb.flipper = 35.0 if rb.has_flipper else 0.0
    return rb


def draw_ground(cv, cam, rb, size=1.2):
    """พื้นเอียงตามตัวหุ่นยนต์ มีเส้นตารางทุก 20 ซม."""
    n = round(size / 0.2)
    for k in range(-n, n + 1):
        u = k * 0.2
        line3(cv, cam, rb.to_world((u, -size, 0)), rb.to_world((u, size, 0)), fill="#d0d7de")
        line3(cv, cam, rb.to_world((-size, u, 0)), rb.to_world((size, u, 0)), fill="#d0d7de")


def draw_robot(cv, cam, rb):
    """ทุกหน้าของตัวหุ่นยนต์ วาดจากไกลไปใกล้"""
    light = norm((0.4, 0.6, 1.0))
    items = []
    for poly, color in rb.faces():
        pts = [cam.proj(p) for p in poly]
        if any(p is None for p in pts):
            continue
        n = norm(cross(sub(poly[1], poly[0]), sub(poly[2], poly[0])))
        items.append((sum(p[2] for p in pts) / len(pts), [c for p in pts for c in p[:2]],
                      shade(color, 0.65 + 0.45 * abs(dot(n, light)))))
    for _z, flat, color in sorted(items, key=lambda it: -it[0]):
        cv.create_polygon(flat, fill=color, outline="#24292f")


def draw_dimensions(cv, cam, rb):
    """เส้นบอกขนาด: ยาว กว้าง สูง (ถึงยอดเสากล้อง) และรัศมีล้อ"""
    L, w, h = rb.L / 2, rb.width / 2, rb.top + 0.30
    off = 0.14

    def dim(a, b, text):
        a, b = rb.to_world(a), rb.to_world(b)
        if line3(cv, cam, a, b, fill=BLUE, width=2, arrow="both"):
            p = cam.proj(tuple((x + y) / 2 for x, y in zip(a, b)))
            t = cv.create_text(p[0], p[1] - 10, text=text, fill=BLUE, font=FONT_B)
            x0, y0, x1, y1 = cv.bbox(t)
            cv.tag_raise(t, cv.create_rectangle(x0 - 2, y0, x1 + 2, y1, fill="white", outline=""))
    dim((-L, -w - off, 0), (L, -w - off, 0), f"L {rb.L * 100:.0f} cm")
    dim((L + off, -w, 0), (L + off, w, 0), f"W {rb.width * 100:.0f} cm")
    dim((-L - off, -w, 0), (-L - off, -w, h), f"H {h * 100:.0f} cm")
    dim((0, -w - 0.03, rb.r), (0, -w - 0.03, 2 * rb.r), f"r {rb.r * 100:.1f} cm")


def draw_summary(cv, row):
    """สรุปแบบมุมซ้ายบน"""
    cv.create_text(12, 12, anchor="nw", font=("Leelawadee UI", 13, "bold"), text=row["name"])
    cv.create_text(12, 38, anchor="nw", font=FONT_B, fill=GREEN if row["ok"] else RED,
                   text=row["result"] + (f" — {row['why']}" if row["why"] else ""))


def spec_lines(d, row):
    """รายการสเปกด้านขวา (ชื่อ, ค่า)"""
    return [
        ("มวลรวม", f"{d.req.total_mass:.0f} kg"), ("เกียร์", f"{d.gear:g} : 1"),
        ("แรงบิดที่ได้ / ต้องการ", f"{row['t_have']:.1f} / {row['t_need']:.1f} N·m"),
        ("ความเร็ว", f"{row['speed']:.2f} km/h"), ("ไต่ชันต่อเนื่อง (°)", f"{row['slope_max']:.0f}"),
        ("ปีนขั้น (ซม.)", f"{row['step']:.0f}"), ("ข้ามช่อง (ซม.)", f"{row['gap']:.0f}"),
        ("รัศมีเลี้ยว (ม.)", f"{row['turn_r']:.2f}"), ("แบตเตอรี่ (Wh)", f"{row['energy']:.0f}"),
    ]


# ---------------------------------------------------------------- ทดสอบแบบ
def run_course(d, key, step_h=0.15):
    """ให้แบบนี้วิ่งสนามหนึ่งด้วยฟิสิกส์ของแบบจำลอง 3D -> (ผ่านกี่ช่วง, ทั้งหมด, สาเหตุแรกที่ไม่ผ่าน)"""
    scen = build_scenario(key, d.req.slope_deg, step_h)
    v = min(d.req.velocity, Robot(d.req, d.motor, d.gear, d.gear_eff, d.dtype).v_max_nom)
    res = simulate(d.req, d.motor, d.gear, d.gear_eff, d.dtype, scen, v)
    bad = [x for x in res if not x["ok"]]
    return len(res) - len(bad), len(res), f"{bad[0]['label']}: {bad[0]['why']}" if bad else ""


# ---------------------------------------------------------------- แท็บ
class ModelTab(ttk.Frame):
    """get_design() -> Design   open_sim() = เปิดแบบจำลองขับจริงด้วยแบบนี้"""

    def __init__(self, master, get_design, open_sim):
        super().__init__(master, padding=6)
        self.get_design, self.open_sim = get_design, open_sim
        self.cam = Cam3D(target=(0.0, 0.0, 0.2), yaw=math.radians(215), pitch=math.radians(24), dist=2.4, fov=42)
        self.on_slope = tk.BooleanVar(value=False)
        self.show_dim = tk.BooleanVar(value=True)
        self.moving = tk.BooleanVar(value=True)
        self.design = self.robot = self.row = None
        self.test_job = None
        self._build()
        self._job = self.after(40, self._loop)

    def _build(self):
        side = ttk.Frame(self, width=330)
        side.pack(side="right", fill="y", padx=(8, 0))
        side.pack_propagate(False)
        self.cv = tk.Canvas(self, bg="#f6f8fa", highlightthickness=1, highlightbackground="#d0d7de")
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<ButtonPress-1>", lambda e: setattr(self, "_from", (e.x, e.y)))
        self.cv.bind("<B1-Motion>", self._drag)
        self.cv.bind("<MouseWheel>", lambda e: self._zoom(-e.delta / 120))
        self.cv.bind("<Configure>", lambda e: self.draw())
        for text, var in (("วางบนทางชันที่กำหนด", self.on_slope), ("แสดงขนาด", self.show_dim),
                          ("ล้อหมุนตามความเร็ว", self.moving)):
            ttk.Checkbutton(side, text=text, variable=var, command=self.refresh).pack(anchor="w")
        self.spec = ttk.Frame(side)
        self.spec.pack(fill="x", pady=6)
        ttk.Button(side, text="🚗 ขับทดสอบแบบนี้ใน 3D", command=self.open_sim).pack(fill="x")
        self.test_btn = ttk.Button(side, text="▶ ทดสอบแบบนี้ในทุกสนาม", command=self.start_tests)
        self.test_btn.pack(fill="x", pady=4)
        self.tv = ttk.Treeview(side, columns=("scen", "res", "why"), show="headings", height=8)
        for c, head, w in (("scen", "สนามทดสอบ", 170), ("res", "ผ่าน", 50), ("why", "หมายเหตุ", 340)):
            self.tv.heading(c, text=head)
            self.tv.column(c, width=w, stretch=False, anchor="center" if c == "res" else "w")
        sx = ttk.Scrollbar(side, orient="horizontal", command=self.tv.xview)
        self.tv.configure(xscrollcommand=sx.set)
        sx.pack(side="bottom", fill="x")
        self.tv.pack(fill="both", expand=True)
        self.tv.tag_configure("ok", foreground=GREEN)
        self.tv.tag_configure("bad", foreground=RED)

    def refresh(self):
        """โหลดแบบล่าสุดจากช่องกรอก (แบบเปลี่ยน = ล้างผลทดสอบเก่า)"""
        d = self.get_design()
        if d != self.design:
            self.stop_tests()
            self.tv.delete(*self.tv.get_children())
        self.design = d
        self.robot = make_robot(d, self.on_slope.get())
        self.row = dc.evaluate(d, dc.DRIVES[d.dtype]["name"])
        for w in self.spec.winfo_children():
            w.destroy()
        for i, (k, v) in enumerate(spec_lines(d, self.row)):
            ttk.Label(self.spec, text=k, foreground=GREY).grid(row=i, column=0, sticky="w")
            ttk.Label(self.spec, text=v, font=FONT_B).grid(row=i, column=1, sticky="e")
        self.spec.columnconfigure(1, weight=1)
        self.draw()

    def draw(self):
        cv, W, H = self.cv, self.cv.winfo_width(), self.cv.winfo_height()
        cv.delete("all")
        if not self.robot or W < 50:
            return
        self.cam.set_view(W, H)
        draw_ground(cv, self.cam, self.robot)
        draw_robot(cv, self.cam, self.robot)
        if self.show_dim.get():
            draw_dimensions(cv, self.cam, self.robot)
        draw_summary(cv, self.row)
        cv.create_text(12, H - 12, anchor="sw", fill=GREY, text="ลากเมาส์ = หมุน · ล้อเมาส์ = ซูม")
        watermark.stamp(cv, W, H)

    def _loop(self):
        delay = appbase.HIDDEN_MS
        if self.winfo_viewable() and self.robot and self.moving.get():
            self.robot.phase += self.design.req.velocity / self.robot.r * 0.04
            self.draw()
            delay = 40
        self._job = self.after(delay, self._loop)

    def destroy(self):
        self.after_cancel(self._job)
        self.stop_tests()
        super().destroy()

    def _drag(self, e):
        x0, y0 = self._from
        self._from = (e.x, e.y)
        self.cam.orbit(-(e.x - x0) * 0.01, (e.y - y0) * 0.01)
        self.draw()

    def _zoom(self, d):
        self.cam.orbit(0, 0, d * 0.1)
        self.draw()

    # ------------------------------------------------------------ ทดสอบทุกสนาม
    def start_tests(self):
        self.stop_tests()
        self.refresh()
        self.tv.delete(*self.tv.get_children())
        self.test_btn.config(state="disabled")
        todo = list(COURSES)

        def work():
            if not todo:
                self.stop_tests()
                return
            key, name = todo.pop(0)
            n_ok, n, why = run_course(self.design, key)
            self.tv.insert("", "end", tags=("ok" if n_ok == n else "bad",), values=(name, f"{n_ok}/{n}", why))
            self.test_job = self.after(10, work)
        self.test_job = self.after(10, work)

    def stop_tests(self):
        if self.test_job:
            self.after_cancel(self.test_job)
            self.test_job = None
        self.test_btn.config(state="normal")


i18n.add({
    "วางบนทางชันที่กำหนด": "Place on the required slope", "แสดงขนาด": "Show dimensions",
    "ล้อหมุนตามความเร็ว": "Turn wheels at design speed", "🚗 ขับทดสอบแบบนี้ใน 3D": "🚗 Drive this design in 3D",
    "▶ ทดสอบแบบนี้ในทุกสนาม": "▶ Test this design on every course", "สนามทดสอบ": "Course", "ผ่าน": "Pass",
    "หมายเหตุ": "Notes", "มวลรวม": "Total mass", "เกียร์": "Gear",
    "แรงบิดที่ได้ / ต้องการ": "Torque available / needed",
    "ลากเมาส์ = หมุน · ล้อเมาส์ = ซูม": "Drag = rotate · wheel = zoom",
})
