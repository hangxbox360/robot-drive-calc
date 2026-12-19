"""
i18n.py — Thai / English language switch.

The program's text is written in Thai. In English mode, text is translated at the moment
it is displayed:
  * install() hooks Tkinter (widget text, canvas text, Text.insert, window titles,
    Notebook tabs, Treeview headings/rows), so labels built anywhere are translated.
  * tr(s) translates one string: exact match first, then phrase by phrase, so messages
    composed at runtime ("Step 15 cm ✔") are covered too.
Internal values (statuses, keys) stay in Thai, so program logic is unchanged.

The choice is saved in ~/.drive_sim_lang.json. Override with the DRIVE_LANG=en|th
environment variable or the CLI option --lang.
"""
import json
import os
import re

from i18n_en import EN

LANG_FILE = os.path.join(os.path.expanduser("~"), ".drive_sim_lang.json")
THAI = re.compile("[฀-๿]")
_listeners = []


def _load():
    env = os.environ.get("DRIVE_LANG", "").lower()
    if env in ("th", "en"):
        return env
    try:
        with open(LANG_FILE, encoding="utf-8") as f:
            v = json.load(f).get("lang")
        return v if v in ("th", "en") else "th"
    except (OSError, ValueError, AttributeError):
        return "th"


LANG = _load()


def get_lang():
    return LANG


def set_lang(lang, save=True):
    """เปลี่ยนภาษา ('th' / 'en') แล้วแจ้งหน้าต่างที่ลงทะเบียนไว้ให้สร้างใหม่"""
    global LANG
    LANG = "en" if lang == "en" else "th"
    if save:
        try:
            with open(LANG_FILE, "w", encoding="utf-8") as f:
                json.dump({"lang": LANG}, f)
        except OSError:
            pass


def toggle_label():
    """ข้อความปุ่มสลับภาษา (แสดงภาษาที่จะเปลี่ยนไป)"""
    return "🌐 ภาษาไทย" if LANG == "en" else "🌐 English"


# ---------------------------------------------------------------- การแปล
_keys = sorted((k for k in EN if THAI.search(k)), key=len, reverse=True)
_PHRASE = re.compile("|".join(re.escape(k) for k in _keys))
_GAP = "\x00"


def add(entries):
    """เพิ่มคำแปลจากโปรแกรมอื่น (เช่น robot_math.py) แล้วสร้างตัวค้นวลีใหม่"""
    global _keys, _PHRASE
    EN.update(entries)
    _keys = sorted((k for k in EN if THAI.search(k)), key=len, reverse=True)
    _PHRASE = re.compile("|".join(re.escape(k) for k in _keys))


def _tidy(s):
    """ใส่ช่องว่างระหว่างคำที่แปลแล้ว แต่ไม่ใส่ข้างเครื่องหมายวรรคตอน/ช่องว่างเดิม"""
    s = re.sub(_GAP + r"+", _GAP, s)
    s = re.sub(r"^" + _GAP + r"|" + _GAP + r"$", "", s)
    s = re.sub(_GAP + r"(?=[\s\)\]\}\.,:;%/!?'\"·×→←–\-])", "", s)
    s = re.sub(r"(?<=[\s\(\[\{/'\"·×→←–\-])" + _GAP, "", s)
    return s.replace(_GAP, " ")


def tr(s):
    """แปลข้อความเป็นภาษาที่เลือก (ภาษาไทย = คืนค่าเดิม)"""
    if LANG == "th" or not isinstance(s, str) or not THAI.search(s):
        return s
    if s in EN:
        return EN[s]
    core = s.strip()
    if core in EN:
        return s.replace(core, EN[core], 1)
    return _tidy(_PHRASE.sub(lambda m: _GAP + EN[m.group(0)] + _GAP, s))


def _tr_any(v):
    if isinstance(v, str):
        return tr(v)
    if isinstance(v, (list, tuple)):
        return type(v)(_tr_any(x) for x in v)
    return v


# ---------------------------------------------------------------- hook Tkinter
_TEXT_KEYS = {"text", "label", "values", "title"}
_installed = False


def install():
    """แปลข้อความทุกจุดที่ Tkinter แสดง (เรียกครั้งเดียว ก่อนสร้างหน้าต่าง)"""
    global _installed
    if _installed:
        return
    _installed = True
    import tkinter as tk
    from tkinter import ttk

    def fix(d):
        if not d or LANG == "th" or not isinstance(d, dict):
            return d
        return {k: (_tr_any(v) if k.lstrip("-") in _TEXT_KEYS else v) for k, v in d.items()}

    orig_options = tk.Misc._options

    def _options(self, cnf, kw=None):
        return orig_options(self, fix(cnf), fix(kw))
    tk.Misc._options = _options

    orig_insert = tk.Text.insert

    def text_insert(self, index, chars, *args):
        return orig_insert(self, index, tr(chars), *args)
    tk.Text.insert = text_insert

    orig_title = tk.Wm.wm_title

    def wm_title(self, string=None):
        return orig_title(self, tr(string) if string is not None else None)
    tk.Wm.wm_title = tk.Wm.title = wm_title

    for cls, name in ((ttk.Notebook, "add"), (ttk.Notebook, "tab"), (ttk.Treeview, "heading"),
                      (ttk.Treeview, "insert"), (ttk.Treeview, "item")):
        orig = getattr(cls, name)

        def wrapped(self, *a, _orig=orig, **kw):
            return _orig(self, *a, **fix(kw))
        setattr(cls, name, wrapped)

    import tkinter.messagebox as mb
    for name in ("showinfo", "showwarning", "showerror", "askyesno", "askokcancel"):
        orig = getattr(mb, name)

        def wrapped(title=None, message=None, _orig=orig, **kw):
            return _orig(tr(title), tr(message), **kw)
        setattr(mb, name, wrapped)


def untranslated(texts):
    """คืนรายการข้อความที่ยังมีอักษรไทยหลังแปล (ใช้ในการทดสอบ)"""
    return sorted({t for t in (tr(x) for x in texts) if isinstance(t, str) and THAI.search(t)})
