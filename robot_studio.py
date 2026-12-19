"""
robot_studio.py — โปรแกรมรวม: ออกแบบ คำนวณ เปรียบเทียบ และจำลองหุ่นยนต์ ในหน้าต่างเดียว

รัน:  python robot_studio.py               (หรือดับเบิลคลิก run_studio.bat)
      python robot_studio.py --page comm   เปิดหน้าที่ต้องการทันที

แต่ละหน้าเป็นฟังก์ชันแยก 1 ตัว ประกาศด้วย @page(key, ชื่อ, กลุ่ม) และโหลดเมื่อเปิดครั้งแรก
เพิ่มหน้าใหม่: เขียนฟังก์ชันที่สร้างและคืนหน้าต่าง (AppWindow / ChildWindow ใน appbase.py)
"""
import sys
import time
import tkinter as tk
import traceback
from tkinter import ttk

import appbase
import i18n
import page_help
import theme
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

i18n.install()
FONT = ("Leelawadee UI", 10)
FONT_B = ("Leelawadee UI", 10, "bold")

PAGES = {}                    # key -> (ชื่อ, กลุ่ม, ฟังก์ชันสร้างหน้า)


def page(key, title, group):
    """ประกาศหน้า: ฟังก์ชันรับ (shell, state) แล้วคืนหน้าต่างที่สร้าง"""
    def wrap(fn):
        PAGES[key] = (title, group, fn)
        return fn
    return wrap


# ---------------------------------------------------------------- หน้าต่าง ๆ
G_DESIGN, G_DRIVE, G_SYSTEM, G_MISSION = "ออกแบบ", "ขับทดสอบ", "ระบบย่อย", "ภารกิจ"


@page("home", "🏠 หน้าแรก", None)
def page_home(shell, state):
    from home_view import HomePage
    return HomePage(state, shell.open_task)


@page("design", "📐 คำนวณและเปรียบเทียบ", G_DESIGN)
def page_design(shell, state):
    from drive_gui import App
    app = App(state)
    app.on_open_sim = lambda: shell.show("drive3d")
    return app


@page("dronedesign", "🚁 ออกแบบโดรน", G_DESIGN)
def page_dronedesign(shell, state):
    from drone_design_gui import DroneDesignApp
    app = DroneDesignApp(state)

    def fly_design():
        import drone_design
        shell.show("drone")
        shell.pages["drone"].set_design(drone_design.flight_spec(app.design()))
    app.on_open_sim = fly_design
    return app


@page("armdesign", "🏗 ออกแบบแขนและโครง", G_DESIGN)
def page_armdesign(shell, state):
    from arm_design_gui import ArmDesignApp
    return ArmDesignApp(state)


@page("linkdesign", "📶 ออกแบบลิงก์วิทยุ", G_DESIGN)
def page_linkdesign(shell, state):
    from link_design_gui import LinkDesignApp
    return LinkDesignApp(state)


@page("math", "🧮 คณิตศาสตร์หุ่นยนต์", G_DESIGN)
def page_math(shell, state):
    from robot_math import MathApp
    return MathApp(state)


@page("drive3d", "🚗 ขับหุ่นยนต์ 3D", G_DRIVE)
def page_drive3d(shell, state):
    from drive_sim3d import Sim3D
    design = shell.pages["design"]                # ใช้ค่าจากหน้าคำนวณเสมอ
    return Sim3D(shell.hosts["drive3d"], lambda: design.params, state or {"dtype": design.design_dtype()})


@page("drone", "🕹 ฝึกบินโดรน (UAV)", G_DRIVE)
def page_drone(shell, state):
    from drone_sim import DroneApp
    return DroneApp(state)


@page("power", "🔋 พลังงานและแบตเตอรี่", G_SYSTEM)
def page_power(shell, state):
    from power_sim import PowerApp
    return PowerApp(state)


@page("comm", "📡 ระบบสื่อสารไร้สาย", G_SYSTEM)
def page_comm(shell, state):
    from comm_sim import CommApp
    return CommApp(state)


@page("arm", "🦾 แขนกล EOD", G_SYSTEM)
def page_arm(shell, state):
    from arm_sim import ArmApp
    return ArmApp(state)


@page("firing", "🧯 ขั้นตอนจุดยิง (ฝึก)", G_MISSION)
def page_firing(shell, state):
    from firing_sim import FiringApp
    return FiringApp(state)


@page("mission", "🏁 ภารกิจสนาม EOD", G_MISSION)
def page_mission(shell, state):
    from mission_sim import MissionApp
    return MissionApp(state)


@page("training", "📊 ผลการฝึก", G_MISSION)
def page_training(shell, state):
    from training_log import TrainingApp
    return TrainingApp(state)


NEEDS = {"drive3d": "design"}                     # หน้าที่ต้องสร้างหน้าอื่นก่อน


# ---------------------------------------------------------------- หน้าต่างหลัก
class Studio(tk.Tk):
    def __init__(self, state=None, start="home"):
        super().__init__()
        state = state or {}
        self.restart = None
        self.states = dict(state.get("pages", {}))    # สถานะของหน้าที่ยังไม่ได้เปิดหลังสลับภาษา
        self.hosts, self.pages, self.buttons = {}, {}, {}
        self.key = None
        self.synced = state.get("synced")             # แบบล่าสุดที่ส่งให้หน้าขับ 3D
        self.title(f"โปรแกรมออกแบบและจำลองหุ่นยนต์   {WM}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{min(1700, sw - 16)}x{min(960, sh - 80)}+0+0")
        self.minsize(1180, 700)
        theme.apply(self, FONT)
        self.c = theme.colors()
        self.help = None
        with theme.raw():
            self._build_bar()
            self._build_nav()
        self.body = ttk.Frame(self)
        self.body.pack(side="left", fill="both", expand=True)
        self.protocol("WM_DELETE_WINDOW", self._close)
        for key, fn in (("<F1>", self.toggle_help), ("<F2>", lambda: self.show("home")), ("<F9>", self.toggle_theme),
                        ("<F10>", self.toggle_nav), ("<F11>", self.toggle_full), ("<Escape>", self._escape)):
            self.bind(key, lambda e, f=fn: (f(), "break")[1])
        if state.get("full"):
            self.attributes("-fullscreen", True)
        self.show(state.get("key", start))
        self._clock()

    # ------------------------------------------------------------ แถบด้านบน
    def _build_bar(self):
        """ชื่อหน้า · เวลา · ปุ่มที่ใช้บ่อย (บอกปุ่มลัดไว้บนปุ่ม)"""
        c = self.c
        bar = self.bar = tk.Frame(self, bg=c["bar"])
        bar.pack(side="top", fill="x")
        self.head = tk.Label(bar, bg=c["bar"], fg=c["bar_text"], font=("Leelawadee UI", 14, "bold"), anchor="w", padx=14)
        self.head.pack(side="left")
        self.tools = {}
        for key, text, fn in (("lang", i18n.toggle_label(), self.toggle_lang), ("full", "⛶ เต็มจอ  F11", self.toggle_full),
                              ("theme", "☀ กลางวัน  F9" if theme.get_mode() == "night" else "🌙 กลางคืน  F9", self.toggle_theme),
                              ("help", "❔ วิธีใช้  F1", self.toggle_help)):
            b = self.tools[key] = tk.Button(bar, text=text, command=fn, bd=0, takefocus=0, padx=12, pady=8, bg=c["bar"],
                                            fg=c["bar_text"], activebackground=c["bar_on"], activeforeground="#ffffff")
            b.pack(side="right", fill="y")
        self.clock = tk.Label(bar, bg=c["bar"], fg=c["bar_dim"], font=("Consolas", 13, "bold"), padx=12)
        self.clock.pack(side="right")

    def _clock(self):
        """นาฬิกา 24 ชม."""
        self.clock.config(text=time.strftime("%H:%M:%S"))
        self.after(1000, self._clock)

    def toggle_full(self):
        self.attributes("-fullscreen", not self.attributes("-fullscreen"))

    def _escape(self):
        """Esc: ปิดคู่มือก่อน ถ้าไม่มีจึงออกจากเต็มจอ"""
        if self.help:
            self.toggle_help()
        elif self.attributes("-fullscreen"):
            self.toggle_full()

    def toggle_help(self):
        """เปิด/ปิดคู่มือย่อของหน้าปัจจุบัน"""
        if self.help:
            self.help.destroy()
            self.help = None
        elif self.key in page_help.HELP:
            self.help = page_help.HelpOverlay(self.body, self.key, self.toggle_help)

    def toggle_theme(self):
        """สลับกลางวัน/กลางคืน แล้วสร้างทุกหน้าใหม่ด้วยค่าเดิม"""
        theme.set_mode("day" if theme.get_mode() == "night" else "night")
        self._rebuild()

    def open_task(self, key, level=None):
        """เปิดหน้าจากหน้าแรก · level = ดัชนีด่านที่ต้องการเริ่ม"""
        self.show(key)
        pg = self.pages.get(key)
        if level is None or pg is None or self.key != key:
            return
        if key == "drone":
            pg.set_level(level)
        else:                                          # แบบจำลองที่ใช้ sim_common: เปิดเมนูฉากสดแล้วเลือกด่าน
            menu, field = {"mission": ("mission", "layout"), "arm": ("pick", "level")}[key]
            pg.select(menu)
            pg.set_value(field, level)

    # ------------------------------------------------------------ เมนูด้านซ้าย
    def _build_nav(self):
        c = self.c
        self.nav = tk.Frame(self, bg=c["bar"])
        self.nav.pack(side="left", fill="y")

        def button(master, text, command, **kw):
            return tk.Button(master, text=text, command=command, bd=0, takefocus=0, bg=c["bar"],
                             activebackground=c["bar_on"], activeforeground="#ffffff", **{"fg": c["bar_text"], **kw})
        button(self.nav, "☰", self.toggle_nav, font=("Segoe UI", 13), anchor="w", padx=12).pack(fill="x")
        group = None
        for key, (title, g, _fn) in PAGES.items():
            if g != group:
                group = g
                tk.Label(self.nav, text=g, bg=c["bar"], fg=c["bar_dim"], anchor="w", padx=10).pack(fill="x", pady=(6, 0))
            self.buttons[key] = button(self.nav, title, lambda k=key: self.show(k), anchor="w", padx=12, pady=6,
                                       font=("Leelawadee UI", 11))
            self.buttons[key].pack(fill="x")
        self.nav_open = True

    def toggle_nav(self):
        """ย่อ/ขยายเมนู (ย่อ = เหลือไอคอน ให้พื้นที่ภาพกว้างขึ้น)"""
        self.nav_open = not self.nav_open
        for key, b in self.buttons.items():
            title = PAGES[key][0]
            b.config(text=title if self.nav_open else title.split()[0])

    # ------------------------------------------------------------ หน้า
    def page(self, key):
        """คืนหน้าที่ต้องการ (สร้างเมื่อเรียกครั้งแรก)"""
        if key not in self.pages:
            if key in NEEDS:
                self.page(NEEDS[key]).recalc()
            self.hosts[key] = ttk.Frame(self.body)
            build = PAGES[key][2]
            self.pages[key] = appbase.embed(self.hosts[key], lambda: build(self, self.states.get(key)))
            self.states.pop(key, None)
            self._hide_lang(self.pages[key])
        return self.pages[key]

    @staticmethod
    def _hide_lang(pg):
        """ซ่อนปุ่มภาษาของแต่ละหน้า (มีที่แถบบนแล้ว) เพื่อคืนพื้นที่ให้เนื้อหา"""
        todo = [pg]
        while todo:
            w = todo.pop()
            todo += w.winfo_children()
            if w.winfo_class() == "TButton" and str(w.cget("text")) == i18n.toggle_label() and w.winfo_manager() == "pack":
                w.pack_forget()
                if not w.master.pack_slaves():
                    w.master.pack_forget()             # แถวที่ว่างแล้ว

    def show(self, key):
        """เปิดหน้า key และซ่อนหน้าเดิม"""
        key = key if key in PAGES else "home"
        if self.help:
            self.toggle_help()
        try:
            pg = self.page(key)
        except Exception:                              # noqa: BLE001 — หน้าเดียวเสียต้องไม่ปิดทั้งโปรแกรม
            self._page_failed(key, traceback.format_exc())
            return
        if self.key:
            self.hosts[self.key].pack_forget()
            keys = getattr(self.pages[self.key], "keys", None)
            if isinstance(keys, set):
                keys.clear()                           # ปุ่มที่กดค้างตอนเปลี่ยนหน้า
            self._mark(self.key, False)
        self.key = key
        self.hosts[key].pack(fill="both", expand=True)
        self._mark(key, True)
        self.head.config(text=PAGES[key][0])
        if key == "drive3d":
            self.sync_drive3d(pg)
        if key in ("training", "home"):
            pg.refresh()
        (getattr(pg, "cv", None) or getattr(pg, "canvas", None) or pg).focus_set()

    def _mark(self, key, on):
        """เน้นปุ่มของหน้าที่เปิดอยู่"""
        with theme.raw():
            self.buttons[key].config(bg=self.c["bar_on" if on else "bar"])

    def _page_failed(self, key, msg):
        from tkinter import messagebox
        host = self.hosts.pop(key, None)
        if host:
            host.destroy()
        if sys.stderr:
            sys.stderr.write(msg)
        messagebox.showerror("เปิดหน้าไม่ได้", msg.strip().splitlines()[-1], parent=self)

    def sync_drive3d(self, sim):
        """แบบในหน้าคำนวณเปลี่ยน -> โหลดเข้าหน้าขับ 3D (ไม่เปลี่ยน = ขับต่อจากเดิม)"""
        d = self.page("design").design()
        if self.synced is not None and self.synced != d:
            sim.set_design(d.dtype)
        self.synced = d

    # ------------------------------------------------------------ ภาษา / ปิด
    def toggle_lang(self):
        """สลับ ไทย/English แล้วสร้างทุกหน้าใหม่ด้วยค่าเดิม"""
        i18n.set_lang("th" if i18n.get_lang() == "en" else "en")
        self._rebuild()

    def _rebuild(self):
        """เก็บค่าของทุกหน้า แล้วให้ main() สร้างหน้าต่างใหม่"""
        pages = {**self.states, **{k: p.export_state() for k, p in self.pages.items()}}
        self.restart = {"key": self.key, "pages": pages, "synced": self.synced,
                        "full": bool(self.attributes("-fullscreen"))}
        self._close()

    def _close(self):
        for p in self.pages.values():
            try:
                p._close()                             # ปิดจอยมือถือและรอบวาดของแต่ละหน้า
            except tk.TclError:
                pass
        self.pages = {}
        appbase.cancel_timers(self)
        self.destroy()


i18n.add({
    "โปรแกรมออกแบบและจำลองหุ่นยนต์": "Robot Design & Simulation Studio",
    "🏠 หน้าแรก": "🏠 Home", "⛶ เต็มจอ  F11": "⛶ Full screen  F11", "☀ กลางวัน  F9": "☀ Day  F9",
    "🌙 กลางคืน  F9": "🌙 Night  F9", "❔ วิธีใช้  F1": "❔ Help  F1",
    "ออกแบบ": "Design", "ขับทดสอบ": "Drive test", "ระบบย่อย": "Subsystems", "ภารกิจ": "Missions",
    "📐 คำนวณและเปรียบเทียบ": "📐 Calculate & compare", "🧮 คณิตศาสตร์หุ่นยนต์": "🧮 Robot math",
    "🚗 ขับหุ่นยนต์ 3D": "🚗 Drive robot 3D", "🕹 ฝึกบินโดรน (UAV)": "🕹 Fly drone (UAV)",
    "🚁 ออกแบบโดรน": "🚁 Drone design", "🏗 ออกแบบแขนและโครง": "🏗 Arm & chassis design", "📶 ออกแบบลิงก์วิทยุ": "📶 Radio link design", "📊 ผลการฝึก": "📊 Training results",
    "🔋 พลังงานและแบตเตอรี่": "🔋 Power and battery", "📡 ระบบสื่อสารไร้สาย": "📡 Wireless link",
    "🦾 แขนกล EOD": "🦾 EOD arm", "🧯 ขั้นตอนจุดยิง (ฝึก)": "🧯 Firing procedure (training)",
    "🏁 ภารกิจสนาม EOD": "🏁 EOD field mission", "เปิดหน้าไม่ได้": "Could not open the page",
})


def main():
    if "--lang" in sys.argv[1:-1]:
        i18n.set_lang(sys.argv[sys.argv.index("--lang") + 1], save=False)
    start = sys.argv[sys.argv.index("--page") + 1] if "--page" in sys.argv[1:-1] else "home"
    state = None
    while True:
        app = Studio(state, start)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
