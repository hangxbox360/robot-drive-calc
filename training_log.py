"""
training_log.py — บันทึกผลการฝึกของทุกแบบจำลอง และหน้า "ผลการฝึก"

แบบจำลองเรียก record(sim, level, ok, score, seconds) เมื่อจบด่าน
เก็บในเครื่องที่ ~/.drive_sim_training.json (ไม่ส่งออกเครือข่าย) · เก็บ 500 ครั้งล่าสุด
"""
import csv
import json
import os
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import appbase
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from i18n import tr

PATH = os.path.join(os.path.expanduser("~"), ".drive_sim_training.json")     # ชุดทดสอบเปลี่ยนค่านี้ได้
KEEP = 500
SIMS = {"mission": "ภารกิจสนาม EOD", "drone": "โดรน (UAV)", "arm": "แขนกล EOD"}
FONT_B = ("Leelawadee UI", 11, "bold")


# ---------------------------------------------------------------- ข้อมูล
def load():
    """รายการผลทั้งหมด เก่าไปใหม่ (ไฟล์เสียหรือไม่มี = ว่าง)"""
    try:
        with open(PATH, encoding="utf-8") as f:
            data = json.load(f)
        return [r for r in data if isinstance(r, dict) and {"sim", "level", "ok", "score", "sec"} <= r.keys()]
    except (OSError, ValueError, TypeError):
        return []


def save(rows):
    """เขียนไฟล์ใหม่แล้วค่อยสลับ ไฟล์เดิมจึงไม่เสียถ้าโปรแกรมปิดกลางคัน"""
    tmp = PATH + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(rows[-KEEP:], f, ensure_ascii=False)
        os.replace(tmp, PATH)
    except OSError:
        pass                                     # บันทึกไม่ได้ต้องไม่ทำให้การฝึกหยุด


def record(sim, level, ok, score, seconds):
    """บันทึกผลหนึ่งครั้ง (level = ชื่อด่านภาษาไทย แปลตอนแสดง)"""
    save(load() + [{"when": time.strftime("%Y-%m-%d %H:%M"), "sim": sim, "level": level, "ok": bool(ok),
                    "score": int(score), "sec": round(seconds, 1)}])


def summary(rows):
    """รวมต่อด่าน: จำนวนครั้ง, ผ่าน, คะแนนดีที่สุด, เวลาดีที่สุด (เฉพาะที่ผ่าน), ครั้งล่าสุด"""
    out = {}
    for r in rows:
        s = out.setdefault((r["sim"], r["level"]), {"sim": r["sim"], "level": r["level"], "n": 0, "ok": 0,
                                                    "best": 0, "sec": None, "when": ""})
        s["n"] += 1
        s["best"] = max(s["best"], r["score"])
        s["when"] = r.get("when", "")
        if r["ok"]:
            s["ok"] += 1
            s["sec"] = r["sec"] if s["sec"] is None else min(s["sec"], r["sec"])
    return list(out.values())


# ---------------------------------------------------------------- หน้าจอ
class TrainingApp(appbase.AppWindow):
    COLS = (("sim", "แบบจำลอง", 190), ("level", "ด่าน", 300), ("n", "ฝึก (ครั้ง)", 90), ("ok", "ผ่าน (ครั้ง)", 90),
            ("rate", "อัตราผ่าน", 90), ("best", "คะแนนสูงสุด", 100), ("sec", "เวลาดีที่สุด (s)", 120),
            ("when", "ฝึกล่าสุด", 140))

    def __init__(self, state=None):
        super().__init__()
        self.title(f"ผลการฝึก   {WM}")
        self.geometry("1150x650")
        ttk.Label(self, text="ผลการฝึกของทุกด่าน", font=FONT_B, padding=8).pack(anchor="w")
        bar = ttk.Frame(self, padding=8)
        bar.pack(side="bottom", fill="x")
        ttk.Button(bar, text="ส่งออก CSV (Excel)", command=self.ask_export).pack(side="left")
        ttk.Button(bar, text="ล้างผลทั้งหมด", command=self.ask_clear).pack(side="left", padx=6)
        ttk.Label(bar, text=watermark.TEXT, foreground="#57606a").pack(side="right")
        self.note = ttk.Label(self, foreground="#57606a", padding=(8, 0))
        self.note.pack(side="bottom", fill="x")
        self.tv = ttk.Treeview(self, columns=[c[0] for c in self.COLS], show="headings")
        for key, head, w in self.COLS:
            self.tv.heading(key, text=head)
            self.tv.column(key, width=w, anchor="w" if key in ("sim", "level") else "center")
        self.tv.tag_configure("ok", foreground="#1a7f37")
        self.tv.tag_configure("bad", foreground="#bc4c00")
        self.tv.pack(fill="both", expand=True, padx=8)
        self.bind("<Map>", lambda e: self.refresh() if e.widget is self else None)
        self.refresh()

    def refresh(self):
        rows = summary(load())
        self.tv.delete(*self.tv.get_children())
        for s in rows:
            self.tv.insert("", "end", tags=("ok" if s["ok"] else "bad",), values=(
                tr(SIMS.get(s["sim"], s["sim"])), tr(s["level"]), s["n"], s["ok"], f"{s['ok'] / s['n']:.0%}",
                s["best"], "-" if s["sec"] is None else f"{s['sec']:.0f}", s["when"]))
        self.note.config(text="" if rows else "ยังไม่มีผล — เล่นด่านในหน้าภารกิจสนาม โดรน หรือแขนกลให้จบ ผลจะมาอยู่ที่นี่")

    def export(self, path):
        """ส่งออกทุกครั้งที่ฝึก (ไม่ใช่เฉพาะสรุป)"""
        with open(path, "w", encoding="utf-8-sig", newline="") as f:
            w = csv.writer(f)
            w.writerow([tr(x) for x in ("เวลาที่ฝึก", "แบบจำลอง", "ด่าน", "ผล", "คะแนน", "เวลาที่ใช้ (s)")])
            for r in load():
                w.writerow([r.get("when", ""), tr(SIMS.get(r["sim"], r["sim"])), tr(r["level"]),
                            tr("ผ่าน" if r["ok"] else "ไม่ผ่าน"), r["score"], r["sec"]])

    def ask_export(self):
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".csv", initialfile="training.csv",
                                            filetypes=[("CSV", "*.csv")])
        if path:
            try:
                self.export(path)
                self.note.config(text=tr("บันทึกแล้ว") + f": {path}")
            except OSError as e:
                self.note.config(text=tr("บันทึกไม่ได้") + f": {e}")

    def ask_clear(self):
        if messagebox.askyesno("ล้างผลทั้งหมด", "ลบผลการฝึกทุกด่าน? กู้คืนไม่ได้", parent=self):
            save([])
            self.refresh()


i18n.add({
    "ผลการฝึก": "Training results", "ผลการฝึกของทุกด่าน": "Results for every level", "แบบจำลอง": "Simulator",
    "ด่าน": "Level", "ฝึก (ครั้ง)": "Attempts", "ผ่าน (ครั้ง)": "Passed", "อัตราผ่าน": "Pass rate",
    "คะแนนสูงสุด": "Best score", "เวลาดีที่สุด (s)": "Best time (s)", "ฝึกล่าสุด": "Last attempt",
    "ล้างผลทั้งหมด": "Clear all results", "ลบผลการฝึกทุกด่าน? กู้คืนไม่ได้": "Delete all results? This cannot be undone",
    "ส่งออก CSV (Excel)": "Export CSV (Excel)", "บันทึกแล้ว": "Saved", "บันทึกไม่ได้": "Could not save",
    "ยังไม่มีผล — เล่นด่านในหน้าภารกิจสนาม โดรน หรือแขนกลให้จบ ผลจะมาอยู่ที่นี่":
        "No results yet — finish a level in the field mission, drone or arm page and it appears here",
    "ภารกิจสนาม EOD": "EOD field mission", "โดรน (UAV)": "Drone (UAV)", "แขนกล EOD": "EOD arm",
    "เวลาที่ฝึก": "When", "ผล": "Result", "คะแนน": "Score", "เวลาที่ใช้ (s)": "Time (s)",
    "ผ่าน": "Pass", "ไม่ผ่าน": "Fail",
})
i18n.install()


def main():
    state = None
    while True:
        app = TrainingApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
