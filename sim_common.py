"""
sim_common.py — โครงหน้าต่างที่แบบจำลองชุดใหม่ใช้ร่วมกัน
(power_sim, comm_sim, arm_sim, firing_sim, mission_sim)

แต่ละแบบจำลองประกาศ "เมนู" ด้วย @menu(...) เหนือฟังก์ชันหนึ่งตัว (แบบเดียวกับ robot_math.py)
ฟังก์ชันเมนูรับค่าที่กรอก (dict) แล้วคืน View: ข้อความผลคำนวณ + ฟังก์ชันวาดภาพ
เมนูที่เป็น "ฉากสด" (เล่นเรียลไทม์ บังคับด้วยจอย) คืน Scene ที่มี step(dt, ctl) / draw(cv, W, H)

ปุ่มที่ใช้ร่วมกันทุกโปรแกรม
  จอย:  ลูกศรขึ้น/ลง = เลือกช่องกรอก   ลูกศรซ้าย/ขวา = ลด/เพิ่มค่า   Options = เมนูถัดไป   Share = เมนูก่อนหน้า
  คีย์บอร์ด:  PageUp / PageDown = เปลี่ยนเมนู   แทนปุ่มจอย: Space = ✕  B = ○  Q = □  E = △
             Z = L1  C = R1  F = L2  G = R2   W A S D = อนาล็อกซ้าย   I J K L = อนาล็อกขวา
"""
import math
import sys
import time
import tkinter as tk
from tkinter import ttk

import appbase
import gamepad
import i18n
from i18n import tr
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")
FONT_S = ("Leelawadee UI", 9)
MONO = ("Consolas", 10)
RED, GREEN, BLUE, ORANGE, GREY, PURPLE = "#d1242f", "#1a7f37", "#0969da", "#bc4c00", "#6e7781", "#8250df"
YELLOW, DARK = "#bf8700", "#24292f"

# ปุ่มคีย์บอร์ดที่ใช้แทนปุ่มจอย
KEY_BUTTONS = {"space": "cross", "b": "circle", "q": "square", "e": "triangle", "z": "L1", "c": "R1",
               "f": "L2", "g": "R2", "tab": "options"}


def L(th, en):
    """เลือกข้อความตามภาษา (ใช้กับข้อความที่มีตัวเลขแทรก)"""
    return en if i18n.get_lang() == "en" else th


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def shade(hex_color, k):
    """ทำสีให้มืด (k < 1) หรือสว่าง (k > 1)"""
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    if k <= 1:
        r, g, b = r * k, g * k, b * k
    else:
        r, g, b = r + (255 - r) * (k - 1), g + (255 - g) * (k - 1), b + (255 - b) * (k - 1)
    return "#%02x%02x%02x" % tuple(int(clamp(c, 0, 255)) for c in (r, g, b))


def lerp_color(c1, c2, t):
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    t = clamp(t, 0.0, 1.0)
    return "#%02x%02x%02x" % tuple(int(x + (y - x) * t) for x, y in zip(a, b))


# ======================================================================== เมนู
class Inp:
    """ช่องกรอกหนึ่งช่อง: ชื่อในโปรแกรม, ข้อความ, ค่าเริ่มต้น, ต่ำสุด, สูงสุด, ช่วงเพิ่มลด"""

    def __init__(self, name, label, default, lo, hi, step, choices=None):
        self.name, self.label, self.default = name, label, default
        self.lo, self.hi, self.step = lo, hi, step
        self.choices = choices            # ถ้ามี = ช่องเลือก (Combobox) ค่าเป็นดัชนี 0, 1, 2, …

    def clamp(self, v):
        if self.choices:
            return int(v) % len(self.choices)
        return clamp(v, self.lo, self.hi)


class Menu:
    def __init__(self, key, label, page, inputs, fn):
        self.key, self.label, self.page, self.inputs, self.fn = key, label, page, list(inputs), fn
        self.doc = (fn.__doc__ or "").strip()


def menu(registry, key, label, page="", inputs=()):
    """ประกาศเมนู: เขียนเหนือฟังก์ชัน  @menu(MENUS, "key", "ชื่อเมนู", "หน้าสไลด์", inputs=[Inp(...)])"""
    def wrap(fn):
        registry.append(Menu(key, label, page, inputs, fn))
        return fn
    return wrap


class View:
    """ผลของเมนูคำนวณ: บรรทัดข้อความ + ฟังก์ชันวาด draw(cv, W, H, t) (t = เวลาภาพเคลื่อนไหว วินาที)"""

    def __init__(self, lines, draw=None, anim=3.0):
        self.lines, self.draw_fn, self.anim = lines, draw, anim


class Scene:
    """ฉากสด (บังคับเรียลไทม์) — แบบจำลองสืบทอดแล้วเขียน step / draw / lines"""
    live = True
    cam = None

    def configure(self, v):
        """ค่าที่กรอกในเมนูเปลี่ยน (ฉากสดที่มีช่องกรอก)"""

    def step(self, dt, ctl):
        pass

    def draw(self, cv, W, H):
        pass

    def lines(self):
        return []

    def help(self, app):
        return ""


class Ctl:
    """สถานะปุ่มรวมจอย + คีย์บอร์ดหนึ่งเฟรม"""

    def __init__(self, lx=0.0, ly=0.0, rx=0.0, ry=0.0, l2=0.0, r2=0.0, held=(), new=()):
        self.lx, self.ly, self.rx, self.ry, self.l2, self.r2 = lx, ly, rx, ry, l2, r2
        self.held, self.new = frozenset(held), frozenset(new)

    def __getitem__(self, k):
        return k in self.held


# ======================================================================== 3 มิติแบบง่าย
class Cam3D:
    """กล้องมองรอบจุด target: yaw / pitch (เรเดียน), ระยะ dist, มุมมอง fov"""

    def __init__(self, target=(0.0, 0.0, 0.0), yaw=math.radians(225), pitch=math.radians(28), dist=6.0, fov=55):
        self.target, self.yaw, self.pitch, self.dist, self.fov = target, yaw, pitch, dist, fov
        self.W, self.H = 800, 600
        self._setup()

    def _setup(self):
        cy, sy, cp, sp = math.cos(self.yaw), math.sin(self.yaw), math.cos(self.pitch), math.sin(self.pitch)
        tx, ty, tz = self.target
        self.eye = (tx - self.dist * cp * cy, ty - self.dist * cp * sy, tz + self.dist * sp)
        self.fwd = (cp * cy, cp * sy, -sp)
        self.right = (sy, -cy, 0.0)
        self.up = (sp * cy, sp * sy, cp)

    def set_view(self, W, H, target=None):
        self.W, self.H = W, H
        if target is not None:
            self.target = target
        self._setup()

    def proj(self, p):
        """จุด 3 มิติ → (x, y, ความลึก) บนจอ หรือ None ถ้าอยู่หลังกล้อง"""
        d = (p[0] - self.eye[0], p[1] - self.eye[1], p[2] - self.eye[2])
        z = d[0] * self.fwd[0] + d[1] * self.fwd[1] + d[2] * self.fwd[2]
        if z < 0.05:
            return None
        x = d[0] * self.right[0] + d[1] * self.right[1]
        y = d[0] * self.up[0] + d[1] * self.up[1] + d[2] * self.up[2]
        f = self.H / 2 / math.tan(math.radians(self.fov) / 2)
        return (self.W / 2 + f * x / z, self.H / 2 - f * y / z, z)

    def orbit(self, dyaw, dpitch, dzoom=0.0):
        self.yaw += dyaw
        self.pitch = clamp(self.pitch + dpitch, math.radians(5), math.radians(85))
        self.dist = clamp(self.dist * (1 + dzoom), 1.5, 80)
        self._setup()


LIGHT = (0.35, 0.55, 0.76)


def box_faces(x0, x1, y0, y1, z0, z1, color, tag=None):
    """กล่อง 3 มิติ → หน้า (polygon, สี, normal)"""
    p = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [((4, 5, 6, 7), (0, 0, 1)), ((0, 1, 5, 4), (0, -1, 0)), ((1, 2, 6, 5), (1, 0, 0)),
         ((2, 3, 7, 6), (0, 1, 0)), ((3, 0, 4, 7), (-1, 0, 0)), ((3, 2, 1, 0), (0, 0, -1))]
    return [([p[i] for i in idx], color, n, tag) for idx, n in f]


def obox_faces(center, yaw, size, color, z0=0.0, tag=None):
    """กล่องหมุนรอบแกน z (เช่นตัวหุ่นยนต์): center (x, y), yaw, size (ยาว, กว้าง, สูง)"""
    cx, cy = center
    lx, ly, h = size[0] / 2, size[1] / 2, size[2]
    c, s = math.cos(yaw), math.sin(yaw)

    def P(u, v, z):
        return (cx + u * c - v * s, cy + u * s + v * c, z)
    out = []
    for poly, n in (([(-lx, -ly), (lx, -ly), (lx, ly), (-lx, ly)], (0, 0, 1)),):
        out.append(([P(u, v, z0 + h) for u, v in poly], color, n, tag))
    sides = [((lx, -ly), (lx, ly), (1, 0)), ((lx, ly), (-lx, ly), (0, 1)), ((-lx, ly), (-lx, -ly), (-1, 0)),
             ((-lx, -ly), (lx, -ly), (0, -1))]
    for a, b, (nu, nv) in sides:
        out.append(([P(a[0], a[1], z0), P(b[0], b[1], z0), P(b[0], b[1], z0 + h), P(a[0], a[1], z0 + h)], color,
                    (nu * c - nv * s, nu * s + nv * c, 0), tag))
    return out


def draw_faces(cv, cam, faces):
    """วาดหน้าทั้งหมด เรียงจากไกลไปใกล้ (painter's algorithm) พร้อมแรเงาตามแสง"""
    items = []
    for poly, color, n, tag in faces:
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        cz = sum(p[2] for p in poly) / len(poly)
        to_eye = (cam.eye[0] - cx, cam.eye[1] - cy, cam.eye[2] - cz)
        if n is not None and n[0] * to_eye[0] + n[1] * to_eye[1] + n[2] * to_eye[2] <= 0:
            continue
        pts = [cam.proj(p) for p in poly]
        if any(q is None for q in pts):
            continue
        depth = math.dist(cam.eye, (cx, cy, cz))
        k = 0.62 + 0.38 * max(0.0, n[0] * LIGHT[0] + n[1] * LIGHT[1] + n[2] * LIGHT[2]) if n else 1.0
        items.append((depth, [c for q in pts for c in q[:2]], shade(color, k), tag))
    items.sort(key=lambda it: -it[0])
    for _d, flat, col, tag in items:
        cv.create_polygon(flat, fill=col, outline=shade(col, 0.7), tags=tag or ())


def line3(cv, cam, a, b, **kw):
    pa, pb = cam.proj(a), cam.proj(b)
    if pa and pb:
        return cv.create_line(pa[0], pa[1], pb[0], pb[1], **kw)
    return None


def ground_grid(cv, cam, x0, x1, y0, y1, step=1.0, color="#c9d3dc"):
    x = x0
    while x <= x1 + 1e-9:
        line3(cv, cam, (x, y0, 0), (x, y1, 0), fill=color)
        x += step
    y = y0
    while y <= y1 + 1e-9:
        line3(cv, cam, (x0, y, 0), (x1, y, 0), fill=color)
        y += step


# ======================================================================== หน้าต่างหลัก
class SimApp(appbase.AppWindow):
    """หน้าต่างแบบจำลอง: ด้านขวา = เมนู / ช่องกรอก / ผล / วิธีใช้ · ด้านซ้าย = ภาพ"""
    TITLE = ""                    # ชื่อหน้าต่าง
    HEAD = ""                     # หัวข้อในแถบด้านข้าง
    MENUS = []                    # รายการ Menu ของแบบจำลองนั้น
    BG = "#eef3f7"
    FRAME_MS = 33

    def __init__(self, state=None):
        super().__init__()
        self.restart = None
        st = state or {}
        self.title(f"{self.TITLE}   {WM}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w, h = min(1440, sw - 20), min(880, sh - 90)
        self.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+5")
        self.minsize(980, 620)
        self.pad_style = st.get("pad_style", gamepad.load_style())
        self.pad = gamepad.Gamepad(self.pad_style)
        self.pad_state = None
        self.keys = set()
        self._prev_btn = frozenset()
        self.values = {m.key: {i.name: i.default for i in m.inputs} for m in self.MENUS}
        for k, v in st.get("values", {}).items():
            self.values.setdefault(k, {}).update(v)
        self.key = st.get("menu", self.MENUS[0].key)
        self.field = 0
        self.t = 0.0                 # เวลาภาพเคลื่อนไหวของเมนูคำนวณ
        self.view = None
        self.scene = None
        self.scenes = {}             # ฉากสดสร้างครั้งเดียวต่อเมนู (เปลี่ยนเมนูแล้วกลับมาเล่นต่อได้)
        self.ctl = Ctl()
        self._last = time.monotonic()
        self._build()
        self.select(self.key)
        self.running = True
        self.protocol("WM_DELETE_WINDOW", self._close)
        self._after = self.after(30, self.loop)

    # ---------------------------------------------------------------- UI
    def _build(self):
        s = ttk.Style(self)
        try:
            s.theme_use("vista")
        except tk.TclError:
            pass
        s.configure(".", font=FONT)
        side = ttk.Frame(self, padding=8, width=390)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)
        top = ttk.Frame(side)
        top.pack(fill="x")
        ttk.Label(top, text=self.HEAD, font=FONT_B).pack(side="left")
        ttk.Button(top, text=i18n.toggle_label(), command=self.toggle_lang, takefocus=0).pack(side="right")

        jf = ttk.LabelFrame(side, text="🎮 จอยเกม", padding=6)
        jf.pack(fill="x", pady=(6, 0))
        r = ttk.Frame(jf)
        r.pack(fill="x")
        ttk.Label(r, text="ชนิดจอย").pack(side="left")
        self.style_cb = ttk.Combobox(r, state="readonly", width=24, takefocus=0,
                                     values=[tr(gamepad.STYLE_NAMES[k]) for k in gamepad.STYLES])
        self.style_cb.current(gamepad.STYLES.index(self.pad_style))
        self.style_cb.pack(side="right", fill="x", expand=True, padx=(6, 0))
        self.style_cb.bind("<<ComboboxSelected>>", lambda e: (
            self.set_pad_style(gamepad.STYLES[self.style_cb.current()]), self.style_cb.selection_clear(),
            self.cv.focus_set()))
        self.pad_lbl = ttk.Label(jf, text="", foreground=GREY)
        self.pad_lbl.pack(anchor="w", pady=(4, 0))

        mf = ttk.LabelFrame(side, text="เมนู", padding=4)
        mf.pack(fill="x", pady=(6, 0))
        self.lst = tk.Listbox(mf, height=min(9, len(self.MENUS)), activestyle="none", exportselection=False,
                              font=FONT, relief="flat", highlightthickness=0, selectbackground=BLUE)
        for m in self.MENUS:
            self.lst.insert("end", tr(f"{m.label}") + (f"  ·  {tr('หน้า')} {tr(m.page)}" if m.page else ""))
        self.lst.pack(fill="x")
        self.lst.bind("<<ListboxSelect>>", self._on_list)

        self.inp_frame = ttk.LabelFrame(side, text="ค่าที่กรอก", padding=4)
        self.inp_frame.pack(fill="x", pady=(6, 0))
        self.inp_widgets = []

        rf = ttk.LabelFrame(side, text="ผลลัพธ์", padding=4)
        rf.pack(fill="both", expand=True, pady=(6, 0))
        self.help_lbl = ttk.Label(rf, text="", foreground=GREY, justify="left", font=FONT_S)
        self.help_lbl.pack(side="bottom", fill="x", pady=(4, 0))
        self.txt = tk.Text(rf, height=8, wrap="word", font=MONO, relief="flat", bg="#f6f8fa")
        self.txt.pack(fill="both", expand=True)
        self.txt.tag_configure("h", font=FONT_B, foreground=BLUE)
        self.txt.tag_configure("ok", foreground=GREEN)
        self.txt.tag_configure("bad", foreground=RED)
        for lb in (self.help_lbl, self.pad_lbl):
            lb.bind("<Configure>", lambda e, w=lb: w.configure(wraplength=max(120, e.width - 6)))

        self.cv = tk.Canvas(self, bg=self.BG, highlightthickness=0)
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<ButtonPress-1>", self._press)
        self.cv.bind("<B1-Motion>", self._drag)
        self.cv.bind("<MouseWheel>", lambda e: self.on_wheel(-e.delta / 120))
        self.bind("<KeyPress>", self._kp)
        self.bind("<KeyRelease>", self._kr)
        self.cv.focus_set()

    def _build_inputs(self, m):
        for w in self.inp_frame.winfo_children():
            w.destroy()
        self.inp_widgets = []
        vals = self.values[m.key]
        if not m.inputs:
            ttk.Label(self.inp_frame, text="ไม่มีช่องกรอก — บังคับด้วยจอย / คีย์บอร์ด", foreground=GREY).pack(anchor="w")
            return
        for row, inp in enumerate(m.inputs):
            lab = ttk.Label(self.inp_frame, text=inp.label)
            lab.grid(row=row, column=0, sticky="w", padx=(0, 6))
            if inp.choices:
                w = ttk.Combobox(self.inp_frame, state="readonly", width=16, takefocus=0,
                                 values=[tr(c) for c in inp.choices])
                w.current(int(vals[inp.name]))
                w.bind("<<ComboboxSelected>>", lambda e, i=inp, w=w: (self.set_value(i.name, w.current()),
                                                                      w.selection_clear(), self.cv.focus_set()))
            else:
                var = tk.StringVar(value=self._fmt(inp, vals[inp.name]))
                w = ttk.Spinbox(self.inp_frame, from_=inp.lo, to=inp.hi, increment=inp.step, width=10,
                                textvariable=var, command=lambda i=inp, v=var: self._typed(i, v))
                w.var = var
                w.bind("<Return>", lambda e, i=inp, v=var: self._typed(i, v))
                w.bind("<FocusOut>", lambda e, i=inp, v=var: self._typed(i, v))
                w.bind("<KeyRelease>", lambda e, i=inp, v=var: self._typed(i, v, quiet=True))
            w.grid(row=row, column=1, sticky="e")
            self.inp_widgets.append((inp, w, lab))
        self.inp_frame.columnconfigure(0, weight=1)
        self.inp_frame.bind("<Configure>", lambda e: [lab.configure(wraplength=max(80, e.width - 140))
                                                      for _i, _w, lab in self.inp_widgets])
        self._mark_field()

    @staticmethod
    def _fmt(inp, v):
        return f"{v:g}" if isinstance(v, (int, float)) else str(v)

    def _typed(self, inp, var, quiet=False):
        try:
            v = float(var.get())
        except ValueError:
            return
        v2 = inp.clamp(v)
        if not quiet and v2 != v:
            var.set(self._fmt(inp, v2))
        self.set_value(inp.name, v2, refresh_widget=False)

    def _mark_field(self):
        for k, (_inp, _w, lab) in enumerate(self.inp_widgets):
            lab.configure(foreground=BLUE if k == self.field else "")

    # ---------------------------------------------------------------- เมนู / ค่า
    @property
    def menu(self):
        return next(m for m in self.MENUS if m.key == self.key)

    def select(self, key):
        """เปิดเมนู (ฉากสดจะเล่นต่อจากเดิม ส่วนเมนูคำนวณเริ่มภาพเคลื่อนไหวใหม่)"""
        self.key = key
        i = [m.key for m in self.MENUS].index(key)
        self.lst.selection_clear(0, "end")
        self.lst.selection_set(i)
        self.lst.see(i)
        self.field = 0
        self._build_inputs(self.menu)
        self.recalc()

    def _on_list(self, _e=None):
        sel = self.lst.curselection()
        if sel and self.MENUS[sel[0]].key != self.key:
            self.select(self.MENUS[sel[0]].key)
        self.cv.focus_set()

    def step_menu(self, d):
        keys = [m.key for m in self.MENUS]
        self.select(keys[(keys.index(self.key) + d) % len(keys)])

    def set_value(self, name, v, refresh_widget=True):
        """เปลี่ยนค่าหนึ่งช่อง แล้วคำนวณใหม่ + เล่นภาพเคลื่อนไหวใหม่ทันที"""
        m = self.menu
        inp = next(i for i in m.inputs if i.name == name)
        v = inp.clamp(v)
        if self.values[m.key].get(name) == v:
            return
        self.values[m.key][name] = v
        if refresh_widget:
            for i, w, _lab in self.inp_widgets:
                if i is inp:
                    if inp.choices:
                        w.current(int(v))
                    else:
                        w.var.set(self._fmt(inp, v))
        self.recalc()

    def nudge(self, d):
        """จอย: ลูกศรซ้าย/ขวา เพิ่ม/ลดค่าช่องที่เลือก"""
        if not self.inp_widgets:
            return
        inp = self.inp_widgets[self.field][0]
        v = self.values[self.key][inp.name]
        self.set_value(inp.name, v + d if inp.choices else round((v + d * inp.step) / inp.step) * inp.step)

    def recalc(self):
        m = self.menu
        v = dict(self.values[m.key])
        if m.key in self.scenes:
            self.scene = self.scenes[m.key]
            self.scene.configure(v)
            self.view = None
        else:
            out = m.fn(v)
            if isinstance(out, Scene):
                self.scenes[m.key] = self.scene = out
                self.view = None
            else:
                self.scene, self.view = None, out
        self.t = 0.0
        self._show_lines(force=True)
        self.help_lbl.configure(text=self.help_text())

    def _show_lines(self, force=False):
        lines = self.scene.lines() if self.scene else self.view.lines
        if not force and lines == getattr(self, "_lines", None):
            return
        self._lines = lines
        self.txt.configure(state="normal")
        self.txt.delete("1.0", "end")
        for ln in lines:
            tag = ()
            if isinstance(ln, tuple):
                ln, tag = ln
            self.txt.insert("end", ln + "\n", tag)
        self.txt.configure(state="disabled")

    def help_text(self):
        base = self.btnfmt(L(
            "เมนู: Options / Share หรือ PageUp / PageDown · ช่องกรอก: ลูกศรขึ้น/ลง เลือก ซ้าย/ขวา ปรับค่า",
            "Menu: Options / Share or PageUp / PageDown · Inputs: D-pad up/down select, left/right adjust"))
        extra = self.scene.help(self) if self.scene else L("กรอกค่าใหม่แล้วภาพเล่นใหม่เอง · ✕ / Space = เล่นซ้ำ",
                                                            "Type a new value and the animation replays · "
                                                            "✕ / Space = replay")
        return (self.btnfmt(extra) + "\n" + base).strip()

    def btnfmt(self, text):
        """แทน ✕ ○ □ △ L1 R1 … ด้วยชื่อปุ่มของจอยที่เลือก (Xbox = A B X Y LB RB …)"""
        if self.pad_style != "xbox":
            return text
        for k in ("cross", "circle", "square", "triangle"):
            text = text.replace(gamepad.label(k, "ps4"), gamepad.label(k, "xbox"))
        for k in ("L1", "R1", "L2", "R2", "options", "share"):
            text = text.replace(gamepad.label(k, "ps4"), gamepad.label(k, "xbox"))
        return text

    def set_pad_style(self, style):
        self.pad_style = style if style in gamepad.STYLES else "auto"
        if self.pad:
            self.pad.set_style(self.pad_style)
        gamepad.save_style(self.pad_style)
        if self.style_cb.current() != gamepad.STYLES.index(self.pad_style):
            self.style_cb.current(gamepad.STYLES.index(self.pad_style))
        self.help_lbl.configure(text=self.help_text())

    def export_state(self):
        return {"pad_style": self.pad_style, "values": self.values, "menu": self.key}

    def _close(self):
        self.running = False
        self.destroy()

    def destroy(self):
        """ยกเลิกรอบวาดที่ค้างอยู่ก่อนปิดหน้าต่าง (กันข้อความ invalid command name)"""
        self.running = False
        try:
            self.after_cancel(self._after)
        except (AttributeError, ValueError, tk.TclError):
            pass
        super().destroy()

    # ---------------------------------------------------------------- อินพุต
    def _kp(self, e):
        k = e.keysym.lower()
        if isinstance(e.widget, (tk.Entry, ttk.Entry, ttk.Spinbox)) and k not in ("prior", "next"):
            return
        if k == "prior":
            self.step_menu(-1)
        elif k == "next":
            self.step_menu(1)
        self.keys.add(k)

    def _kr(self, e):
        self.keys.discard(e.keysym.lower())

    def _press(self, e):
        self._drag_from = (e.x, e.y)
        self.cv.focus_set()

    def _drag(self, e):
        x0, y0 = getattr(self, "_drag_from", (e.x, e.y))
        self._drag_from = (e.x, e.y)
        cam = getattr(self.scene, "cam", None)
        if cam:
            cam.orbit(-(e.x - x0) * 0.01, (e.y - y0) * 0.01)

    def on_wheel(self, d):
        cam = getattr(self.scene, "cam", None)
        if cam:
            cam.orbit(0, 0, d * 0.1)

    def read_ctl(self):
        """รวมจอย + คีย์บอร์ด → Ctl (ปุ่มที่เพิ่งกดอยู่ใน ctl.new)"""
        ks = self.keys
        st = self.pad.read() if self.pad else None
        self.pad_state = st
        kb = {b for k, b in KEY_BUTTONS.items() if k in ks}
        kb |= {d for d in ("up", "down", "left", "right") if d in ks}
        held = set(st.buttons) if st else set()
        held |= kb
        new = frozenset(held) - self._prev_btn
        self._prev_btn = frozenset(held)

        def ax(v, pos, neg):
            return v if v else (1.0 if pos in ks else 0.0) - (1.0 if neg in ks else 0.0)
        lx, ly, rx, ry = (st.lx, st.ly, st.rx, st.ry) if st else (0.0, 0.0, 0.0, 0.0)
        l2, r2 = (st.l2, st.r2) if st else (0.0, 0.0)
        return Ctl(ax(lx, "d", "a"), ax(ly, "w", "s"), ax(rx, "l", "j"), ax(ry, "i", "k"),
                   max(l2, 1.0 if "L2" in held else 0.0), max(r2, 1.0 if "R2" in held else 0.0), held, new)

    # ---------------------------------------------------------------- loop
    def loop(self):
        if not self.running:
            return
        if not self.visible:                       # ซ่อนอยู่ในโปรแกรมรวม: หยุดเวลาและไม่รับจอย
            self._after = self.after(appbase.HIDDEN_MS, self.loop)
            return
        try:
            self.frame()
        except Exception:                          # noqa: BLE001
            import traceback
            if sys.stderr:
                sys.stderr.write(traceback.format_exc())
        if self.running:
            self._after = self.after(self.FRAME_MS, self.loop)

    def frame(self, dt=None):
        now = time.monotonic()
        if dt is None:
            dt = clamp(now - self._last, 0.0, 0.1)
        self._last = now
        c = self.ctl = self.read_ctl()
        if "options" in c.new:
            self.step_menu(1)
        if "share" in c.new:
            self.step_menu(-1)
        n = len(self.inp_widgets)
        if n and "up" in c.new:
            self.field = (self.field - 1) % n
            self._mark_field()
        if n and "down" in c.new:
            self.field = (self.field + 1) % n
            self._mark_field()
        if n and "left" in c.new:
            self.nudge(-1)
        if n and "right" in c.new:
            self.nudge(1)
        if self.scene:
            self.scene.step(dt, c)
        else:
            if "cross" in c.new:
                self.t = 0.0
            self.t += dt
        txt = (L(f"เชื่อมต่อแล้ว: {self.pad_state.name}", f"Connected: {self.pad_state.name}") if self.pad_state
               else L("ไม่พบจอย — ใช้คีย์บอร์ดได้", "No gamepad — keyboard works"))
        if self.pad_lbl.cget("text") != txt:
            self.pad_lbl.config(text=txt, foreground=GREEN if self.pad_state else GREY)
        self._show_lines()
        self.draw()

    def draw(self):
        cv = self.cv
        W, H = max(cv.winfo_width(), 200), max(cv.winfo_height(), 200)
        cv.delete("all")
        if self.scene:
            self.scene.draw(cv, W, H)
        elif self.view and self.view.draw_fn:
            self.view.draw_fn(cv, W, H, min(self.t, self.view.anim) / self.view.anim if self.view.anim else 1.0)
        m = self.menu
        cv.create_text(12, 10, anchor="nw", text=tr(m.label), font=("Leelawadee UI", 13, "bold"), fill=DARK)
        watermark.stamp(cv, W, H)


# ======================================================================== ภาพวาดช่วย
def bar_chart(cv, x0, y0, w, h, items, unit="W", k=1.0, colors=None, title=""):
    """กราฟแท่งแนวนอน: items = [(ชื่อ, ค่า)] · k = สัดส่วนภาพเคลื่อนไหว 0…1"""
    if title:
        cv.create_text(x0, y0 - 6, anchor="sw", text=title, font=FONT_B, fill=DARK)
    if not items:
        return
    vmax = max(v for _n, v in items) or 1.0
    rh = min(26, h / len(items))
    lw = min(190, w * 0.42)
    for i, (name, v) in enumerate(items):
        y = y0 + i * rh
        col = (colors or [BLUE])[i % len(colors or [BLUE])]
        cv.create_text(x0 + lw - 6, y + rh / 2, anchor="e", text=name, font=FONT_S, fill=DARK)
        bw = (w - lw - 80) * v / vmax * k
        cv.create_rectangle(x0 + lw, y + 3, x0 + lw + max(1, bw), y + rh - 3, fill=col, outline="")
        cv.create_text(x0 + lw + bw + 6, y + rh / 2, anchor="w", text=f"{v * k:,.1f} {unit}", font=FONT_S, fill=DARK)


def plot(cv, x0, y0, w, h, series, xr, yr, xlabel="", ylabel="", k=1.0, marks=(), hlines=()):
    """กราฟเส้น: series = [(จุด [(x, y)], สี, ชื่อ)] · k = วาดถึงสัดส่วน k ของแกน x (ภาพเคลื่อนไหว)"""
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, outline="#d0d7de", fill="#ffffff")

    def X(x):
        return x0 + (x - xr[0]) / (xr[1] - xr[0]) * w

    def Y(y):
        return y0 + h - (clamp(y, yr[0], yr[1]) - yr[0]) / (yr[1] - yr[0]) * h
    for i in range(5):
        xv = xr[0] + (xr[1] - xr[0]) * i / 4
        yv = yr[0] + (yr[1] - yr[0]) * i / 4
        cv.create_line(X(xv), y0, X(xv), y0 + h, fill="#eef1f4")
        cv.create_line(x0, Y(yv), x0 + w, Y(yv), fill="#eef1f4")
        cv.create_text(X(xv), y0 + h + 4, anchor="n", text=f"{xv:g}", font=FONT_S, fill=GREY)
        cv.create_text(x0 - 4, Y(yv), anchor="e", text=f"{yv:.4g}", font=FONT_S, fill=GREY)
    for yv, col, name in hlines:
        cv.create_line(x0, Y(yv), x0 + w, Y(yv), fill=col, dash=(4, 3))
        cv.create_text(x0 + w - 4, Y(yv) - 2, anchor="se", text=name, font=FONT_S, fill=col)
    xmax = xr[0] + (xr[1] - xr[0]) * k
    for li, (pts, col, name) in enumerate(series):
        flat = [c for x, y in pts if x <= xmax for c in (X(x), Y(y))]
        if len(flat) >= 4:
            cv.create_line(*flat, fill=col, width=2)
        if name:
            cv.create_text(x0 + 8, y0 + 8 + li * 16, anchor="nw", text="━ " + name, font=FONT_S, fill=col)
    for x, y, col, name in marks:
        if x <= xmax:
            cv.create_oval(X(x) - 4, Y(y) - 4, X(x) + 4, Y(y) + 4, fill=col, outline="")
            if name:
                cv.create_text(X(x) + 6, Y(y) - 6, anchor="sw", text=name, font=FONT_S, fill=col)
    if xlabel:
        cv.create_text(x0 + w / 2, y0 + h + 20, anchor="n", text=xlabel, font=FONT_S, fill=DARK)
    if ylabel:
        cv.create_text(x0, y0 - 6, anchor="sw", text=ylabel, font=FONT_S, fill=DARK)


def run(app_cls):
    """เปิดหน้าต่าง (สลับภาษาแล้วเปิดใหม่ด้วยค่าเดิม)"""
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:                          # noqa: BLE001
        pass
    if "--lang" in sys.argv[1:-1]:
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    state = None
    while True:
        app = app_cls(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


EN = {
    "🎮 จอยเกม": "🎮 Gamepad", "ชนิดจอย": "Gamepad type", "อัตโนมัติ": "Automatic", "เมนู": "Menu",
    "ค่าที่กรอก": "Inputs", "ผลลัพธ์": "Results", "หน้า": "p.",
    "ไม่มีช่องกรอก — บังคับด้วยจอย / คีย์บอร์ด": "No inputs — use the gamepad / keyboard",
}
i18n.add(EN)
i18n.install()
