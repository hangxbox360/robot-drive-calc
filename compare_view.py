"""
compare_view.py — แท็บ "ตารางเปรียบเทียบ" ของหน้าคำนวณ (คำนวณใน design_compare.py)

เลือกตาราง -> คลิกหัวคอลัมน์เพื่อเรียง -> เลือกแถว -> "ใช้แบบที่เลือก" ใส่ค่ากลับไปในช่องกรอก
"""
import tkinter as tk
from tkinter import filedialog, ttk

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr
import design_compare as dc

FONT_B = ("Leelawadee UI", 10, "bold")
GREEN, RED, GREY = "#1a7f37", "#cf222e", "#6e7781"
SAVED = "saved"


class CompareTab(ttk.Frame):
    """get_design() -> (Design, ค่าที่กรอก)   apply(dict) = ใส่ค่าแถวที่เลือกลงช่องกรอก
    module = ไฟล์สูตรที่มี TABLES, COLUMNS, SERIES, compare_saved (หุ่นยนต์ = design_compare, โดรน = drone_design)"""

    def __init__(self, master, get_design, apply, saved=None, module=dc):
        super().__init__(master, padding=6)
        self.mod = module
        self.get_design, self.apply = get_design, apply
        self.saved = list(saved or [])            # (ชื่อ, Design, ค่าที่กรอก)
        self.rows = []
        self.sort = None                          # (คอลัมน์, มากไปน้อย)
        self.kind = tk.StringVar(value=next(iter(module.TABLES)))
        self._build_toolbar()
        self._build_chart()
        self._build_table()

    # ------------------------------------------------------------ หน้าจอ
    def _build_toolbar(self):
        top = ttk.Frame(self)
        top.pack(fill="x")
        ttk.Label(top, text="เปรียบเทียบ:", font=FONT_B).pack(side="left")
        for key, (title, _hint, _fn) in self.mod.TABLES.items():
            ttk.Radiobutton(top, text=title, value=key, variable=self.kind,
                            command=self._kind_changed).pack(side="left", padx=4)
        ttk.Radiobutton(top, text="แบบที่บันทึกไว้", value=SAVED, variable=self.kind,
                        command=self._kind_changed).pack(side="left", padx=4)
        self.hint = ttk.Label(self, foreground=GREY)
        self.hint.pack(fill="x", pady=(2, 4))
        bar = ttk.Frame(self)
        bar.pack(side="bottom", fill="x", pady=(4, 0))
        ttk.Button(bar, text="✔ ใช้แบบที่เลือก", command=self.use_selected).pack(side="left")
        ttk.Button(bar, text="＋ บันทึกแบบปัจจุบัน", command=self.save_current).pack(side="left", padx=4)
        ttk.Button(bar, text="ลบแบบที่บันทึก", command=self.delete_selected).pack(side="left")
        ttk.Button(bar, text="ส่งออก CSV (Excel)", command=self.ask_export).pack(side="right")

    def _build_table(self):
        box = ttk.Frame(self)
        box.pack(fill="both", expand=True)
        self.tv = ttk.Treeview(box, columns=[c[0] for c in self.mod.COLUMNS], show="headings", height=9)
        sx = ttk.Scrollbar(box, orient="horizontal", command=self.tv.xview)
        self.tv.configure(xscrollcommand=sx.set)
        sx.pack(side="bottom", fill="x")
        self.tv.pack(fill="both", expand=True)
        for key, head, _f, width in self.mod.COLUMNS:
            self.tv.heading(key, text=head, command=lambda k=key: self.sort_by(k))
            self.tv.column(key, width=width, minwidth=50, stretch=False,
                           anchor="w" if key in ("name", "why") else "center")
        self.tv.tag_configure("ok", foreground=GREEN)
        self.tv.tag_configure("bad", foreground=RED)
        self.tv.tag_configure("best", background="#dafbe1", font=FONT_B)
        self.tv.bind("<Double-1>", lambda e: self.use_selected() if self.tv.identify_row(e.y) else None)

    def _build_chart(self):
        self.chart = tk.Canvas(self, height=190, bg="white", highlightthickness=1, highlightbackground="#d0d7de")
        self.chart.pack(side="bottom", fill="x", pady=(6, 0))
        self.chart.bind("<Configure>", lambda e: self.draw_chart())

    # ------------------------------------------------------------ ข้อมูล
    def _kind_changed(self):
        self.sort = None
        self.refresh()

    def compute(self):
        """แถวของตารางที่เลือกอยู่"""
        if self.kind.get() == SAVED:
            return self.mod.compare_saved(self.saved)
        return self.mod.TABLES[self.kind.get()][2](self.get_design()[0])

    def refresh(self):
        self.rows = self.compute()
        if self.sort:
            self.rows = dc.sort_rows(self.rows, *self.sort)
        self.hint.config(text="กด ＋ บันทึกแบบปัจจุบัน หลายครั้งเพื่อเทียบหลายแบบในตารางเดียว"
                         if self.kind.get() == SAVED else self.mod.TABLES[self.kind.get()][1])
        self.tv.delete(*self.tv.get_children())
        for i, x in enumerate(self.rows):
            tags = ("ok" if x["ok"] else "bad",) + (("best",) if x["best"] else ())
            self.tv.insert("", "end", iid=str(i), tags=tags, values=[dc.cell(x, c[0], self.mod.COLUMNS) for c in self.mod.COLUMNS])
        self.draw_chart()

    def sort_by(self, key):
        """คลิกหัวคอลัมน์: น้อยไปมาก คลิกซ้ำ = มากไปน้อย"""
        self.sort = (key, not self.sort[1] if self.sort and self.sort[0] == key else False)
        self.refresh()

    def selected(self):
        sel = self.tv.selection()
        return int(sel[0]) if sel else None

    # ------------------------------------------------------------ ปุ่ม
    def use_selected(self):
        i = self.selected()
        if i is None:
            self.hint.config(text="เลือกแถวในตารางก่อน")
            return
        self.apply(self.rows[i]["apply"])
        self.refresh()

    def save_current(self):
        d, fields = self.get_design()
        used = {n for n, _d, _f in self.saved}
        n = 1
        while f"แบบที่ {n}" in used:
            n += 1
        self.saved.append((f"แบบที่ {n}", d, fields))
        self.kind.set(SAVED)
        self._kind_changed()

    def delete_selected(self):
        i = self.selected()
        if self.kind.get() != SAVED or i is None:
            self.hint.config(text="เปิดตาราง “แบบที่บันทึกไว้” แล้วเลือกแถวที่จะลบ")
            return
        name = self.rows[i]["name"]
        self.saved = [x for x in self.saved if x[0] != name]
        self.refresh()

    def ask_export(self):
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".csv", filetypes=[("CSV", "*.csv")],
                                            initialfile=f"compare_{self.kind.get()}.csv")
        if not path:
            return
        try:
            dc.export_csv(path, self.rows, self.mod.COLUMNS)
            self.hint.config(text=tr("บันทึกแล้ว") + f": {path}")
        except OSError as e:
            self.hint.config(text=tr("บันทึกไม่ได้") + f": {e}")

    # ------------------------------------------------------------ กราฟแท่ง
    def draw_chart(self):
        """แท่งของแต่ละค่าใน SERIES เทียบกับที่ต้องการ (เส้นประ = 100%)"""
        cv = self.chart
        cv.delete("all")
        W, H = cv.winfo_width(), cv.winfo_height()
        if W < 100 or not self.rows:
            return
        top, bottom, left, limit = 34, H - 24, 50, 300

        def Y(pct):
            return bottom - min(pct, limit) / limit * (bottom - top)
        cv.create_text(10, 12, anchor="w", font=FONT_B, text="ค่าที่ได้เทียบกับที่ต้องการ (%)")
        series = self.mod.SERIES
        for k, (name, color, _fn) in enumerate(series):
            x0 = 260 + 100 * k
            cv.create_rectangle(x0, 7, x0 + 12, 17, fill=color, outline="")
            cv.create_text(x0 + 18, 12, anchor="w", text=name)
        for pct in (0, 100, 200, 300):
            cv.create_line(left, Y(pct), W - 10, Y(pct), fill=RED if pct == 100 else "#eaeef2",
                           dash=(5, 3) if pct == 100 else ())
            cv.create_text(left - 6, Y(pct), anchor="e", fill=GREY, text=f"{pct}")
        slot = (W - 10 - left) / len(self.rows)
        bar = min(28, slot * 0.7 / len(series))
        for i, x in enumerate(self.rows):
            xc = left + slot * (i + 0.5)
            for k, (_name, color, fn) in enumerate(series):
                pct, x0 = fn(x), xc + (k - len(series) / 2) * bar
                cv.create_rectangle(x0, Y(pct), x0 + bar - 2, bottom, fill=color, outline="")
                cv.create_text(x0 + bar / 2, Y(pct) - 7, text=f"{pct:.0f}", font=("Leelawadee UI", 8))
            name = dc.cell(x, "name", self.mod.COLUMNS)
            n = max(4, int(slot / 8))
            cv.create_text(xc, bottom + 12, text=name if len(name) <= n else name[:n - 1] + "…",
                           fill=GREEN if x["ok"] else RED)
        watermark.stamp(cv, W, H, top=True)


i18n.add({
    "เปรียบเทียบ:": "Compare:", "แบบที่บันทึกไว้": "Saved designs", "✔ ใช้แบบที่เลือก": "✔ Use selected",
    "＋ บันทึกแบบปัจจุบัน": "＋ Save current design", "ลบแบบที่บันทึก": "Delete saved",
    "ส่งออก CSV (Excel)": "Export CSV (Excel)", "แบบที่": "Design", "เลือกแถวในตารางก่อน": "Select a row first",
    "กด ＋ บันทึกแบบปัจจุบัน หลายครั้งเพื่อเทียบหลายแบบในตารางเดียว":
        "Press ＋ Save current design several times to compare designs side by side",
    "เปิดตาราง “แบบที่บันทึกไว้” แล้วเลือกแถวที่จะลบ": "Open “Saved designs” and select the row to delete",
    "บันทึกแล้ว": "Saved", "บันทึกไม่ได้": "Could not save",
    "ค่าที่ได้เทียบกับที่ต้องการ (%)": "Achieved vs required (%)", "แรงบิด": "Torque", "ความเร็ว": "Speed",
})
