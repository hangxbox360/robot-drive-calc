"""
appbase.py — หน้าต่างที่ใช้ได้ 2 แบบ: เปิดเดี่ยว หรือฝังเป็นหน้าหนึ่งในโปรแกรมรวม (robot_studio.py)

  AppWindow    แทน tk.Tk        (drive_gui, drone_sim, robot_math และแบบจำลองที่ใช้ sim_common)
  ChildWindow  แทน tk.Toplevel  (drive_sim3d.Sim3D)

เปิดเดี่ยว: ทำงานเหมือน tk.Tk / tk.Toplevel เดิมทุกอย่าง
ฝัง:        page = embed(host, lambda: PowerApp(state))
            หน้าต่างกลายเป็น Frame ใน host · คำสั่งระดับหน้าต่าง (title, geometry, …) ไม่มีผลกับโปรแกรมรวม
            · แป้นพิมพ์ส่งถึงเฉพาะหน้าที่แสดงอยู่ · หน้าที่ซ่อนอยู่หยุดคำนวณ (visible = False)
"""
import tkinter as tk

import i18n
import theme
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

HIDDEN_MS = 200               # หน้าที่ซ่อนอยู่ตรวจทุกกี่ ms ว่าถูกเปิดกลับมาหรือยัง
_host = None                  # Frame ที่หน้าต่างถัดไปจะถูกฝัง (ตั้งโดย embed() เท่านั้น)


def embed(host, make):
    """สร้างหน้าต่างด้วย make() แล้วฝังให้เต็ม host คืนหน้าที่สร้าง"""
    global _host
    _host = host
    try:
        page = make()
    finally:
        _host = None
    tk.Pack.pack_configure(page, fill="both", expand=True)
    return page


def _take_host():
    """ใช้ host ครั้งเดียว: หน้าต่างย่อยที่หน้านั้นเปิดเองต้องไม่ถูกฝังตาม"""
    global _host
    h, _host = _host, None
    return h


def cancel_timers(root):
    """ยกเลิกงาน after ที่ค้างทั้งหมดก่อนปิดหน้าต่างหลัก (ไม่งั้น Tk ฟ้อง invalid command name)"""
    for job in root.tk.splitlist(root.tk.call("after", "info")):
        root.tk.call("after", "cancel", job)


class _Embeddable:
    embedded = False
    _setup = tk.BaseWidget._setup             # tk.Tk ไม่มีสองตัวนี้ แต่ต้องใช้เมื่อทำตัวเป็น Frame
    _do = tk.BaseWidget._do

    def _init_embedded(self, host):
        self.embedded = True
        self._page_title = ""
        tk.BaseWidget.__init__(self, host, "frame")

    @property
    def visible(self):
        """หน้านี้แสดงอยู่หรือไม่ (เปิดเดี่ยว = แสดงเสมอ)"""
        return not self.embedded or bool(self.winfo_viewable())

    # ---- คำสั่งระดับหน้าต่าง: ไม่มีผลเมื่อฝังอยู่
    def title(self, string=None):
        if not self.embedded:
            return super().title(string)
        if string is None:
            return self._page_title
        self._page_title = i18n.tr(string)

    def geometry(self, newGeometry=None):                  # noqa: N803
        return None if self.embedded else super().geometry(newGeometry)

    def minsize(self, width=None, height=None):
        return None if self.embedded else super().minsize(width, height)

    def protocol(self, name=None, func=None):
        return None if self.embedded else super().protocol(name, func)

    def configure(self, cnf=None, **kw):
        if self.embedded:
            kw.pop("menu", None)                           # Frame ไม่มีแถบเมนู
            if not cnf and not kw:
                return None
        return super().configure(cnf, **kw)
    config = configure

    def bind(self, sequence=None, func=None, add=None):
        """ฝังอยู่: ผูกกับหน้าต่างหลัก และทำงานเฉพาะตอนหน้านี้แสดงอยู่"""
        if not self.embedded or not callable(func):
            return super().bind(sequence, func, add)

        def only_visible(e):
            if self.winfo_exists() and self.visible:
                return func(e)
        return self.winfo_toplevel().bind(sequence, only_visible, add="+")

    # ---- ภาษา / ปิด
    def export_state(self):
        """ค่าที่ต้องคงไว้เมื่อสร้างหน้าต่างใหม่ (แต่ละโปรแกรมเขียนเอง)"""
        return {}

    def toggle_lang(self):
        """สลับ ไทย/English แล้วสร้างใหม่ด้วยค่าเดิม (ฝังอยู่ = ให้โปรแกรมรวมสร้างใหม่ทุกหน้า)"""
        if self.embedded:
            self.winfo_toplevel().toggle_lang()
            return
        self.restart = self.export_state()
        i18n.set_lang("th" if i18n.get_lang() == "en" else "en")
        self._close()

    def _close(self):
        self.destroy()


class AppWindow(_Embeddable, tk.Tk):
    def __init__(self):
        host = _take_host()
        if host is None:
            tk.Tk.__init__(self)
            theme.apply(self)
        else:
            self._init_embedded(host)
        self.restart = None

    def destroy(self):
        if self.embedded:
            tk.BaseWidget.destroy(self)
        else:
            cancel_timers(self)
            tk.Tk.destroy(self)


class ChildWindow(_Embeddable, tk.Toplevel):
    def __init__(self, master):
        host = _take_host()
        if host is None:
            tk.Toplevel.__init__(self, master)
        else:
            self._init_embedded(host)
