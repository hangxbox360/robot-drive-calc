"""
home_view.py — หน้าแรกของ Robot Studio: ปุ่มใหญ่เลือกงานตามวัตถุประสงค์ + ความคืบหน้าการฝึก

  progress()  ด่านที่ผ่านแล้วและด่านถัดไป (ไม่มีหน้าจอ)  ·  HomePage  หน้าจอ
"""
import tkinter as tk
from tkinter import ttk

import appbase
import arm_levels
import drone_levels
import i18n
import mission_levels
import theme
import training_log
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr
from sim_common import L

BIG = ("Leelawadee UI", 18, "bold")
HEAD = ("Leelawadee UI", 13, "bold")
TITLE = ("Leelawadee UI", 12, "bold")
SMALL = ("Leelawadee UI", 10)
# (หน้า, ชื่อปุ่ม, อธิบายหนึ่งบรรทัด) แยกตามสิ่งที่ผู้ใช้ต้องการทำ
COLUMNS = (
    ("ฝึกปฏิบัติ", (
        ("mission", "🏁 ภารกิจสนาม EOD", "ขับเข้า ตรวจ คีบ ทำลาย และกลับออกมา"),
        ("drone", "🕹 บินโดรน", "ฝึกบังคับ ลาดตระเวน และลงจอด"),
        ("arm", "🦾 แขนกล EOD", "คีบวัตถุใส่ถังด้วยจอยหรือคีย์บอร์ด"),
        ("firing", "🧯 ขั้นตอนจุดยิง", "ทบทวนลำดับความปลอดภัยและหลักสองคน"),
        ("drive3d", "🚗 ขับหุ่นยนต์", "ลองทางลาด บันได ร่อง และพื้นผิวต่าง ๆ"))),
    ("ออกแบบ", (
        ("design", "📐 ระบบขับเคลื่อน", "เลือกมอเตอร์ เกียร์ แบตเตอรี่ แล้วเทียบแบบ"),
        ("armdesign", "🏗 แขนกลและโครง", "ความเค้น จุดเสี่ยงหัก จุดศูนย์ถ่วง การคว่ำ"),
        ("dronedesign", "🚁 โดรน", "แรงยก เวลาบิน ของบรรทุก แล้วบินทดสอบ"),
        ("power", "🔋 พลังงาน", "งบพลังงาน ขนาดแบตเตอรี่ และ BMS"),
        ("linkdesign", "📶 ลิงก์วิทยุ", "ระยะสูงสุด พื้นที่ครอบคลุม และตัวจำกัดระยะ"))),
)
MORE = (("comm", "📡 เรียนรู้ระบบสื่อสาร"), ("math", "🧮 คณิตศาสตร์หุ่นยนต์"), ("training", "📊 ผลการฝึกทั้งหมด"))
TRACKS = (("mission", "ภารกิจสนาม", mission_levels), ("drone", "โดรน", drone_levels), ("arm", "แขนกล", arm_levels))


def progress(rows, sim, module):
    """(จำนวนด่านที่ผ่าน, ด่านทั้งหมด, ดัชนีด่านถัดไปหรือ None) ไม่นับด่านสุ่มและบินอิสระ"""
    passed = {r["level"] for r in rows if r["sim"] == sim and r["ok"]}
    first = 1 if module is drone_levels else 0   # ด่าน 0 ของโดรน = บินอิสระ ไม่มีผ่าน/ไม่ผ่าน
    todo = list(enumerate(module.LEVELS))[first:]
    left = [i for i, lv in todo if lv.name not in passed]
    return len(todo) - len(left), len(todo), left[0] if left else None


class HomePage(appbase.AppWindow):
    def __init__(self, state=None, go=None):
        """go(key, level) = เปิดหน้า key (level = None หรือดัชนีด่าน)"""
        super().__init__()
        self.title(f"หน้าแรก   {WM}")
        self.go = go or (lambda key, level=None: None)
        self.c = theme.colors()
        with theme.raw():
            self._build()
        self.refresh()

    def _build(self):
        c = self.c
        self.configure(bg=c["panel"])
        box = tk.Frame(self, bg=c["panel"], padx=26, pady=14)
        box.pack(fill="both", expand=True)
        tk.Label(box, text="วันนี้จะทำอะไร", font=BIG, bg=c["panel"], fg=c["text"]).pack(anchor="w")
        foot = tk.Frame(box, bg=c["panel"])
        foot.pack(side="bottom", fill="x", pady=(10, 0))
        for key, text in MORE:
            tk.Button(foot, text=text, command=lambda k=key: self.go(k), font=TITLE, bd=0, padx=14, pady=7, bg=c["button"],
                      fg=c["text"], activebackground=c["hover"], activeforeground=c["text"], cursor="hand2").pack(
                          side="left", padx=(0, 8))
        tk.Label(foot, text=watermark.TEXT, bg=c["panel"], fg=c["dim"], font=("Segoe UI", 9, "bold")).pack(side="right")
        self._build_tracks(box)
        grid = tk.Frame(box, bg=c["panel"])
        grid.pack(fill="both", expand=True)
        self.tiles = {}
        for col, (head, items) in enumerate(COLUMNS):
            left = (0 if col == 0 else 10, 0)
            grid.columnconfigure(col, weight=1, uniform="c")
            tk.Label(grid, text=head, font=HEAD, bg=c["panel"], fg=c["text"]).grid(row=0, column=col, sticky="w", padx=left)
            for r, (key, title, desc) in enumerate(items, 1):
                grid.rowconfigure(r, weight=1, uniform="r")
                self.tiles[key] = t = self._tile(grid, key, title, desc)
                t.grid(row=r, column=col, sticky="nsew", pady=3, padx=left)

    def _build_tracks(self, box):
        """แถบความคืบหน้าการฝึก 3 ชุด พร้อมปุ่มไปด่านถัดไป"""
        c = self.c
        track = tk.Frame(box, bg=c["panel"])
        track.pack(fill="x", pady=(8, 10))
        self.tracks = {}
        for i, (sim, name, _m) in enumerate(TRACKS):
            f = tk.Frame(track, bg=c["bar"], padx=14, pady=10)
            f.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 6, 0))
            track.columnconfigure(i, weight=1, uniform="t")
            top = tk.Frame(f, bg=c["bar"])
            top.pack(fill="x")
            tk.Label(top, text=name, font=HEAD, bg=c["bar"], fg=c["bar_text"]).pack(side="left")
            count = tk.Label(top, font=HEAD, bg=c["bar"], fg=c["bar_text"])
            count.pack(side="right")
            bar = ttk.Progressbar(f, maximum=1.0)
            bar.pack(fill="x", pady=6)
            b = tk.Button(f, font=TITLE, bd=0, anchor="w", padx=10, pady=6, bg=c["bar_on"], fg="#ffffff",
                          activebackground=c["accent"], activeforeground="#ffffff", cursor="hand2")
            b.pack(fill="x")
            self.tracks[sim] = (count, bar, b)

    def _tile(self, master, key, title, desc):
        """ปุ่มใหญ่: กดตรงไหนก็ได้ · ใช้แป้น Tab + Enter ได้"""
        c = self.c
        f = tk.Frame(master, bg=c["tile"], highlightthickness=2, highlightbackground=c["line"], highlightcolor=c["accent"],
                     padx=14, pady=4, takefocus=1, cursor="hand2")
        inner = tk.Frame(f, bg=c["tile"])
        inner.pack(expand=True, fill="x")
        parts = [f, inner, tk.Label(inner, text=title, font=HEAD, bg=c["tile"], fg=c["text"], anchor="w"),
                 tk.Label(inner, text=desc, font=SMALL, bg=c["tile"], fg=c["dim"], anchor="w")]
        for w in parts[2:]:
            w.pack(fill="x")

        def paint(bg):
            with theme.raw():
                for w in parts:
                    w.configure(bg=bg)
        for w in parts:
            w.bind("<ButtonRelease-1>", lambda e: self.go(key))
            w.bind("<Enter>", lambda e: paint(c["hover"]))
            w.bind("<Leave>", lambda e: paint(c["tile"]))
        for k in ("<Return>", "<space>"):
            f.bind(k, lambda e: self.go(key))
        return f

    def refresh(self):
        """อ่านผลฝึกล่าสุดมาแสดง (เรียกทุกครั้งที่เปิดหน้านี้)"""
        rows = training_log.load()
        for sim, _name, module in TRACKS:
            n, total, nxt = progress(rows, sim, module)
            count, bar, b = self.tracks[sim]
            count.config(text=L(f"ผ่าน {n}/{total}", f"{n}/{total} passed"))
            bar.config(value=n / total)
            if nxt is None:
                b.config(text="✔ ผ่านครบทุกด่าน — ฝึกแบบสุ่ม", command=lambda s=sim, m=module: self.go(s, len(m.LEVELS)))
            else:
                b.config(text="▶ " + tr(module.LEVEL_NAMES[nxt]), command=lambda s=sim, i=nxt: self.go(s, i))


i18n.add({
    "หน้าแรก": "Home", "วันนี้จะทำอะไร": "What do you need to do?", "ฝึกปฏิบัติ": "Train", "ภารกิจสนาม": "Field mission",
    "แขนกล": "Arm", "โดรน": "Drone", "🕹 บินโดรน": "🕹 Fly the drone", "🧯 ขั้นตอนจุดยิง": "🧯 Firing procedure",
    "🚗 ขับหุ่นยนต์": "🚗 Drive the robot", "📐 ระบบขับเคลื่อน": "📐 Drive system", "🏗 แขนกลและโครง": "🏗 Arm and chassis",
    "🚁 โดรน": "🚁 Drone", "🔋 พลังงาน": "🔋 Power", "📶 ลิงก์วิทยุ": "📶 Radio link", "📡 เรียนรู้ระบบสื่อสาร": "📡 Learn about radio links",
    "📊 ผลการฝึกทั้งหมด": "📊 All training results",
    "ขับเข้า ตรวจ คีบ ทำลาย และกลับออกมา": "Drive in, inspect, grip, dispose and drive back out",
    "ฝึกบังคับ ลาดตระเวน และลงจอด": "Practise control, survey flights and landing",
    "คีบวัตถุใส่ถังด้วยจอยหรือคีย์บอร์ด": "Put objects in the bin with a gamepad or keyboard",
    "ทบทวนลำดับความปลอดภัยและหลักสองคน": "Review the safety sequence and the two-person rule",
    "ลองทางลาด บันได ร่อง และพื้นผิวต่าง ๆ": "Try ramps, stairs, gaps and different surfaces",
    "เลือกมอเตอร์ เกียร์ แบตเตอรี่ แล้วเทียบแบบ": "Choose motor, gearbox and battery, then compare",
    "ความเค้น จุดเสี่ยงหัก จุดศูนย์ถ่วง การคว่ำ": "Stress, weak points, centre of gravity, tip-over",
    "แรงยก เวลาบิน ของบรรทุก แล้วบินทดสอบ": "Thrust, flight time, payload, then a test flight",
    "งบพลังงาน ขนาดแบตเตอรี่ และ BMS": "Power budget, battery size and BMS",
    "ระยะสูงสุด พื้นที่ครอบคลุม และตัวจำกัดระยะ": "Maximum range, coverage and what limits it",
    "✔ ผ่านครบทุกด่าน — ฝึกแบบสุ่ม": "✔ All levels passed — train on random ones",
})
i18n.install()
