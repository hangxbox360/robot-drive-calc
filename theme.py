"""
theme.py — ธีมสนามของทุกหน้า: "day" (กลางวัน พื้นสว่าง อ่านกลางแดดได้) และ "night" (กลางคืน จอมืด ไม่แสบตา)

ทุกหน้าจอเขียนสีแบบกลางวันไว้ชุดเดียว · โหมดกลางคืนแปลงสีให้ตอนที่ Tkinter รับค่า (install) จึงไม่ต้องแก้ทีละหน้า
หลักการแปลง: พื้นสว่าง → มืด · ตัวหนังสือ/เส้นเข้ม → สว่าง · สีที่มีความหมาย (เขียว/แดง/heatmap) คงเฉดเดิม
"""
import colorsys
import functools
import json
import os
import tkinter as tk
from tkinter import ttk

import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

PATH = os.path.join(os.path.expanduser("~"), ".drive_sim_theme.json")        # ชุดทดสอบเปลี่ยนค่านี้ได้
FONT = ("Leelawadee UI", 10)
DAY = {"panel": "#e6e7dc", "field": "#fbfbf6", "button": "#d2d6c0", "hover": "#c3c9ab", "text": "#1b2014", "dim": "#474d3b",
       "line": "#a9af95", "accent": "#55692a", "bar": "#2b3520", "bar_on": "#5f7530", "bar_text": "#ffffff",
       "bar_dim": "#dfe5cc", "tile": "#f4f5ec"}
NIGHT = {"panel": "#1c1f22", "field": "#111315", "button": "#34393e", "hover": "#454c52", "text": "#f2f4f5", "dim": "#c3c9ce",
         "line": "#59616a", "accent": "#5b702d", "bar": "#0b0d0e", "bar_on": "#566b2b", "bar_text": "#ffffff",
         "bar_dim": "#c3c9ce", "tile": "#272b30"}
mode = None                                      # "day" / "night" (None = ยังไม่ได้อ่านไฟล์)


def load():
    """โหมดที่ผู้ใช้เลือกไว้ (ไม่มีไฟล์ = กลางวัน)"""
    try:
        with open(PATH, encoding="utf-8") as f:
            m = json.load(f).get("mode")
    except (OSError, ValueError, AttributeError):
        m = None
    return m if m in ("day", "night") else "day"


def set_mode(m, save=True):
    """เปลี่ยนโหมด (มีผลกับหน้าต่างที่สร้างหลังจากนี้)"""
    global mode
    mode = m
    if save:
        try:
            with open(PATH, "w", encoding="utf-8") as f:
                json.dump({"mode": m}, f)
        except OSError:
            pass


def get_mode():
    if mode is None:
        set_mode(load(), save=False)
    return mode


def colors():
    """ชุดสีของโหมดปัจจุบัน"""
    return NIGHT if get_mode() == "night" else DAY


def contrast(a, b):
    """อัตราความต่างความสว่างของสองสีตาม WCAG (1–21) · ตัวหนังสือควรได้อย่างน้อย 4.5"""
    def lum(c):
        v = [int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]
        v = [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in v]
        return 0.2126 * v[0] + 0.7152 * v[1] + 0.0722 * v[2]
    hi, lo = sorted((lum(a), lum(b)), reverse=True)
    return (hi + 0.05) / (lo + 0.05)


# ---------------------------------------------------------------- แปลงสีเป็นกลางคืน
NAMED = {"white": "#ffffff", "black": "#000000"}


def _hex(h, light, s):
    return "#%02x%02x%02x" % tuple(round(255 * c) for c in colorsys.hls_to_rgb(h, max(0.0, min(1.0, light)), s))


@functools.lru_cache(maxsize=8192)
def night(color, role):
    """สีกลางวัน → กลางคืน · role: "ink" = ตัวหนังสือและเส้น, "area" = พื้น, "face" = ผิวของวัตถุ 3 มิติ"""
    c = NAMED.get(color, color)
    if not (isinstance(c, str) and len(c) == 7 and c[0] == "#"):
        return color
    try:
        r, g, b = (int(c[i:i + 2], 16) for i in (1, 3, 5))
    except ValueError:
        return color
    h, light, s = colorsys.rgb_to_hls(r / 255, g / 255, b / 255)
    neutral = max(r, g, b) - min(r, g, b) < 40
    if role != "ink":
        if light < (0.80 if role == "face" else 0.70):                         # สีเข้มและสีกลางใช้ได้กับพื้นมืดอยู่แล้ว
            return c
        return _hex(h, 0.07 + (1 - light) * 0.55, 0.06 if neutral else min(s, 0.45))
    if neutral:
        if light > 0.97:
            return c                             # ตัวหนังสือขาวบนพื้นสี
        return _hex(h, 0.95 - light * 0.3 if light < 0.65 else 0.10 + (1 - light) * 0.9, min(s, 0.10))
    return _hex(h, max(light, 0.72), s) if light < 0.8 else c


@functools.lru_cache(maxsize=256)
def day(color):
    """กลางวัน: ตัวหนังสือสีเทาจางเข้มขึ้นเป็นสี dim (อ่านกลางแดดได้) สีอื่นคงเดิม"""
    try:
        v = [int(color[i:i + 2], 16) for i in (1, 3, 5)]
    except (ValueError, TypeError):
        return color
    return DAY["dim"] if len(color) == 7 and max(v) - min(v) < 40 and 80 < sum(v) / 3 < 180 else color


INK = {"foreground", "fg", "activeforeground", "insertbackground", "outline", "disabledforeground", "highlightbackground"}
AREA = {"background", "bg", "activebackground"}
_item = None                                     # ชนิดของชิ้นใน Canvas ที่กำลังสร้าง/แก้
_raw = False                                     # True = สีมาจากชุดสีของธีมเอง ไม่ต้องแปลง


def _fix(d):
    if not d or _raw or not isinstance(d, dict):
        return d
    if mode != "night":
        fg = [k for k in d if k.lstrip("-") in ("foreground", "fg")]
        return {**d, **{k: day(d[k]) for k in fg if isinstance(d[k], str)}} if fg else d
    out = {}
    for k, v in d.items():
        key = k.lstrip("-").rstrip("_")
        if isinstance(v, str) and v:
            if key == "fill":
                v = night(v, "ink" if _item in ("text", "line") else "face" if _item == "polygon" else "area")
            elif key == "outline" and _item == "polygon":
                v = night(v, "face")             # ขอบผิว 3 มิติคงสีเข้ม ไม่งั้นเห็นเป็นโครงลวด
            elif key in INK:
                v = night(v, "ink")
            elif key in AREA:
                v = night(v, "area")
        out[k] = v
    return out


_installed = False


def install():
    """ให้ทุก widget และทุกชิ้นใน Canvas ผ่านตัวแปลงสี (ทำครั้งเดียว)"""
    global _installed
    if _installed:
        return
    _installed = True
    options, create, itemconfigure = tk.Misc._options, tk.Canvas._create, tk.Canvas.itemconfigure

    def _options(self, cnf, kw=None):
        return options(self, _fix(cnf), _fix(kw))

    def _create(self, kind, args, kw):
        global _item
        _item = kind
        if mode == "night" and kind in ("text", "line") and not (args and isinstance(args[-1], dict)):
            kw.setdefault("fill", "#000000")     # ค่าเริ่มต้นของ Tk คือดำ ซึ่งมองไม่เห็นบนพื้นมืด
        try:
            return create(self, kind, args, kw)
        finally:
            _item = None

    def _itemconfigure(self, tag, cnf=None, **kw):
        global _item
        if mode == "night" and (cnf or kw):
            _item = self.type(tag)
        try:
            return itemconfigure(self, tag, cnf, **kw)
        finally:
            _item = None
    tag_configure = ttk.Treeview.tag_configure

    def _tag_configure(self, tagname, option=None, **kw):
        return tag_configure(self, tagname, option, **(_fix(kw) or {}))      # แถวตารางไม่ผ่าน _options
    ttk.Treeview.tag_configure = _tag_configure
    tk.Misc._options, tk.Canvas._create = _options, _create
    tk.Canvas.itemconfigure = tk.Canvas.itemconfig = _itemconfigure


class raw:
    """with theme.raw(): ใช้สีจาก colors() ตรง ๆ โดยไม่แปลงซ้ำ"""

    def __enter__(self):
        global _raw
        self.old, _raw = _raw, True

    def __exit__(self, *exc):
        global _raw
        _raw = self.old


# ---------------------------------------------------------------- รูปแบบ widget
def apply(root, font=FONT):
    """ตั้งสี ขนาดปุ่ม และระยะห่างของ ttk/tk ทั้งหน้าต่าง (เรียกก่อนสร้าง widget)"""
    get_mode()
    install()
    with raw():
        _apply(root, font)


def _image(root, rows, palette):
    """รูปเล็กจากตัวอักษร: rows = แถวของตัวอักษร, palette = ตัวอักษร → สี ("." = โปร่งใส)"""
    img = tk.PhotoImage(master=root, width=len(rows[0]), height=len(rows))
    for y, row in enumerate(rows):
        for x, ch in enumerate(row):
            if ch != ".":
                img.put(palette[ch], (x, y))
    return img


def _box(kind, on, n=17):
    """ช่องติ๊กสี่เหลี่ยม (✓) หรือวงกลม (●): o = ขอบ, f = พื้น, m = เครื่องหมาย"""
    tick = {(4, 8), (5, 9), (6, 10), (7, 11), (8, 10), (9, 9), (10, 8), (11, 7), (12, 6), (13, 5)}
    tick |= {(x, y + 1) for x, y in tick} | {(x, y - 1) for x, y in tick}
    rows, mid = [], (n - 1) / 2
    for y in range(n):
        row = ""
        for x in range(n):
            if kind == "radio":
                r = ((x - mid) ** 2 + (y - mid) ** 2) ** 0.5
                row += "." if r > 8.2 else "o" if r > 6.6 else "m" if on and r < 3.6 else "f"
            else:
                edge = x in (0, n - 1) or y in (0, n - 1)
                row += "o" if edge else "m" if on and (x, y) in tick else "f"
        rows.append(row + "....")                # เว้นระยะก่อนข้อความ
    return rows


def _indicators(root, s, c):
    """ช่องติ๊กและปุ่มเลื่อนแบบรูป: เห็นชัดและจับง่ายกว่าของ clam (ซึ่งใช้ ✕ แทนการเลือก)"""
    off = {"o": c["dim"], "f": c["field"]}
    on = {"o": c["accent"], "f": c["accent"], "m": "#ffffff"}
    keep = root._theme_images = []               # Tk ไม่เก็บรูปให้ ต้องถือไว้เอง
    for kind, widget in (("check", "Checkbutton"), ("radio", "Radiobutton")):
        a, b = _image(root, _box(kind, False), off), _image(root, _box(kind, True), on)
        keep += [a, b]
        s.element_create(f"Field.{kind}", "image", a, ("selected", b), sticky="w")
        s.layout(f"T{widget}", [(f"{widget}.padding", {"sticky": "nswe", "children": [
            (f"Field.{kind}", {"side": "left", "sticky": ""}),
            (f"{widget}.focus", {"side": "left", "sticky": "w", "children": [(f"{widget}.label", {"sticky": "nswe"})]})]})])
    knob = _image(root, ["b" * 16] + ["b" + "a" * 6 + "ll" + "a" * 6 + "b"] * 18 + ["b" * 16],
                  {"a": c["accent"], "b": c["text"], "l": "#ffffff"})
    keep.append(knob)
    s.element_create("Field.slider", "image", knob)
    s.layout("Horizontal.TScale", [("Horizontal.Scale.trough", {"sticky": "ew", "children": [
        ("Field.slider", {"side": "left", "sticky": ""})]})])


def _apply(root, font):
    c = colors()
    s = ttk.Style(root)
    if s.theme_use() != "clam":
        s.theme_use("clam")
        _indicators(root, s, c)
    line = {"bordercolor": c["line"], "lightcolor": c["panel"], "darkcolor": c["panel"]}
    s.configure(".", font=font, background=c["panel"], foreground=c["text"], fieldbackground=c["field"],
                troughcolor=c["button"], selectbackground=c["accent"], selectforeground="#ffffff", insertcolor=c["text"],
                focuscolor=c["accent"], **line)
    s.map(".", foreground=[("disabled", c["dim"])])
    s.configure("TButton", background=c["button"], padding=(8, 3), lightcolor=c["button"], darkcolor=c["line"])
    s.map("TButton", background=[("disabled", c["panel"]), ("pressed", c["accent"]), ("active", c["hover"])],
          foreground=[("disabled", c["dim"]), ("pressed", "#ffffff")])
    for w in ("TCheckbutton", "TRadiobutton"):
        s.configure(w, padding=1)
        s.map(w, background=[("active", c["hover"])])
    s.configure("TCombobox", arrowsize=15, arrowcolor=c["text"], background=c["button"], padding=1)
    s.map("TCombobox", fieldbackground=[("readonly", c["field"])], foreground=[("readonly", c["text"])],
          selectbackground=[("readonly", c["field"])], selectforeground=[("readonly", c["text"])])
    s.configure("TSpinbox", arrowsize=11, arrowcolor=c["text"], background=c["button"], padding=0)
    s.configure("TLabelframe", relief="solid", borderwidth=1)
    s.configure("TLabelframe.Label", font=(font[0], font[1], "bold"))
    s.configure("TNotebook", borderwidth=0)
    s.configure("TNotebook.Tab", padding=(11, 6), background=c["button"], foreground=c["text"])
    s.map("TNotebook.Tab", background=[("selected", c["accent"]), ("active", c["hover"])],
          foreground=[("selected", "#ffffff")], padding=[("selected", (11, 6))], expand=[("selected", (0, 0, 0, 0))])
    s.configure("Treeview", background=c["field"], foreground=c["text"], rowheight=27)
    s.map("Treeview", background=[("selected", c["accent"])], foreground=[("selected", "#ffffff")])
    s.configure("Treeview.Heading", background=c["bar"], foreground=c["bar_text"], padding=(4, 5), relief="flat")
    s.map("Treeview.Heading", background=[("active", c["bar_on"])])
    s.configure("TScrollbar", background=c["button"], arrowcolor=c["text"])
    s.configure("TProgressbar", background=c["accent"])
    root.configure(background=c["panel"])
    for pat, v in (("*Font", font), ("*Background", c["panel"]), ("*Foreground", c["text"]), ("*Listbox.background", c["field"]),
                   ("*Text.background", c["field"]), ("*Entry.background", c["field"]),
                   ("*Listbox.selectBackground", c["accent"]), ("*Listbox.selectForeground", "#ffffff"),
                   ("*Text.selectBackground", c["accent"]), ("*Text.insertBackground", c["text"]),
                   ("*Menu.background", c["panel"]), ("*highlightBackground", c["line"])):
        root.option_add(pat, v)
