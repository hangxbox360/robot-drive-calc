"""
design_form.py — ช่องกรอกแบบแบ่งกลุ่ม + การจำผลล่าสุด ที่หน้าออกแบบหลายหน้าใช้ร่วมกัน

หน้าที่ใช้ประกาศ:  class XxxApp(design_form.DesignForm)  แล้วกำหนด
  MOD       โมดูลคำนวณที่มี GROUPS และ make_design(values)
  solve(d)  คืนผลวิเคราะห์ของแบบ d
  views     [(แท็บ, ชื่อ)] และ refresh_tab() วาดแท็บที่เปิดอยู่
"""
import tkinter as tk
from dataclasses import asdict
from tkinter import ttk

import appbase
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr


class DesignForm(appbase.AppWindow):
    MOD = None

    def init_form(self, values, default):
        self.vars, self._last, self._cache, self._job = {}, default, None, None
        self._build_fields(values or asdict(default))

    def _build_fields(self, values):
        side = ttk.Frame(self)
        side.pack(side="left", fill="y", padx=6, pady=6)
        book = self.field_book = ttk.Notebook(side)
        book.pack(fill="both", expand=True)
        for group, fields in self.MOD.GROUPS:
            box = ttk.Frame(book, padding=6)
            book.add(box, text=group)
            for i, (key, label, lo, hi, step, choices) in enumerate(fields):
                ttk.Label(box, text=label).grid(row=i, column=0, sticky="w", pady=3)
                var = self.vars[key] = tk.StringVar(value=f"{values[key]:g}")
                if choices:
                    names = [tr(c) for c in choices]
                    w = ttk.Combobox(box, state="readonly", width=min(24, max(12, max(map(len, names)))), values=names)
                    w.current(int(values[key]))
                    w.bind("<<ComboboxSelected>>", lambda e, w=w, v=var: (v.set(str(w.current())), self.schedule()))
                    var.trace_add("write", lambda *_a, w=w, v=var: v.get().isdigit() and w.current(int(v.get())))
                else:
                    w = ttk.Spinbox(box, textvariable=var, from_=lo, to=hi, increment=step, width=8, command=self.schedule)
                    w.bind("<KeyRelease>", lambda e: self.schedule())
                w.grid(row=i, column=1, sticky="e", padx=(8, 0))
        self.note = ttk.Label(side, foreground="#cf222e", wraplength=280)
        self.note.pack(fill="x")
        ttk.Label(side, text=watermark.TEXT, foreground="#6e7781").pack(anchor="w")

    # ------------------------------------------------------------ ข้อมูล
    def design(self):
        """แบบจากช่องกรอก (กรอกไม่ครบ/ไม่ใช่ตัวเลข = ใช้แบบล่าสุดที่ถูกต้อง)"""
        try:
            self._last = self.MOD.make_design({k: v.get() for k, v in self.vars.items()})
            self.note.config(text="")
        except ValueError:
            self.note.config(text="กรอกเป็นตัวเลขเท่านั้น")
        return self._last

    def analysis(self):
        """ผลวิเคราะห์ของแบบปัจจุบัน (คำนวณใหม่เฉพาะเมื่อแบบเปลี่ยน)"""
        d = self.design()
        if self._cache is None or self._cache.d != d:
            self._cache = self.solve(d)
        return self._cache

    def current(self):
        d = self.design()
        return d, asdict(d)

    def apply_row(self, values):
        for k, v in values.items():
            self.vars[k].set(f"{v:g}")
        self.recalc()

    def schedule(self):
        """รวมการเปลี่ยนค่าถี่ ๆ (ลากแถบเลื่อน/พิมพ์) เป็นการคำนวณครั้งเดียว"""
        if self._job is None:
            self._job = self.after(25, self.recalc)

    def recalc(self):
        if self._job is not None:
            self.after_cancel(self._job)
            self._job = None
        self.refresh_tab()

    def show_text(self, out, lines):
        """เขียนผลคำนวณทีละบรรทัดลงกล่องข้อความ: lines = [(ข้อความ, แท็กสี)]"""
        out.config(state="normal")
        out.delete("1.0", "end")
        for text, tag in lines:
            out.insert("end", tr(text) + "\n", tag)
        out.config(state="disabled")
