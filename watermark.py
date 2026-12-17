"""
watermark.py — ลายน้ำผู้พัฒนา (author watermark)

ชื่อผู้พัฒนาแสดงบนทุกหน้าจอ: หน้าคำนวณ, แบบจำลอง 3D (วาดใหม่ทุกเฟรม), หน้าจอยมือถือ,
รายงานบรรทัดคำสั่ง และคู่มือ PDF
ชื่อเก็บแบบเข้ารหัส และทุกโมดูลตรวจค่า hash ของชื่อตอนเริ่มโปรแกรม
ถ้าชื่อถูกแก้หรือลบ โปรแกรมจะไม่ทำงาน

The author's name is shown on every screen and is checked by every module at start-up.
Under the MIT License (see LICENSE) the copyright notice must be kept in all copies.
"""
import base64
import hashlib

_ENC = "Y;R~|Wo2?<S0Hp@aA9s?Q~"
_SUM = "ffc4630ae4941800cd845021"
YEAR = 2026


def _name():
    try:
        return base64.b85decode(_ENC).decode()[::-1]
    except Exception:            # noqa: BLE001
        return ""


AUTHOR = _name()
TEXT = f"© {YEAR} {AUTHOR}"


class WatermarkError(SystemExit):
    pass


def require(expected):
    """เรียกจากทุกโมดูล: ชื่อผู้พัฒนาต้องตรงกับค่า hash ที่ฝังไว้ ไม่งั้นหยุดโปรแกรม"""
    got = hashlib.sha256(AUTHOR.encode()).hexdigest()[:24]
    if not AUTHOR or got != expected or got != _SUM:
        raise WatermarkError("Author watermark missing or modified — program stopped. "
                             "(ลายน้ำผู้พัฒนาถูกแก้ไข โปรแกรมหยุดทำงาน)")
    return TEXT


def stamp(cv, W, H, dark=False, tag="wm", top=False):
    """วาดลายน้ำมุมขวาล่าง (หรือขวาบน) ของ Canvas (เรียกหลังวาดทุกอย่าง จึงอยู่บนสุดเสมอ)"""
    cv.delete(tag)
    tid = cv.create_text(W - 10, 6 if top else H - 8, anchor="ne" if top else "se", text=TEXT, tags=tag,
                         font=("Segoe UI", 9, "bold"), fill="#ffffff" if dark else "#57606a")
    x0, y0, x1, y1 = cv.bbox(tid)
    rid = cv.create_rectangle(x0 - 5, y0 - 1, x1 + 5, y1 + 1, tags=tag, outline="",
                              fill="#24292f" if dark else "#ffffff")
    cv.tag_raise(tid, rid)


def faint(cv, W, H, color="#eef1f4", tag="wmf"):
    """ลายน้ำจาง ๆ แนวทแยงกลางภาพ (วาดก่อนสิ่งอื่น ให้อยู่ด้านหลัง)"""
    size = max(12, min(int(W / (len(AUTHOR) * 0.95)), int(H / 6)))
    cv.create_text(W / 2, H / 2, text=AUTHOR, angle=18, tags=tag, fill=color,
                   font=("Segoe UI", size, "bold"))


# หน้าเว็บ (จอยมือถือ): ลายน้ำมุมจอ + ถ้าถูกลบจาก DOM จะใส่กลับเอง
HTML = ("<div id=\"wm\" style=\"position:fixed;right:8px;bottom:6px;z-index:99999;pointer-events:none;"
        "font:700 12px system-ui,sans-serif;color:#adb5bd;opacity:.85\">" + TEXT + "</div>"
        "<script>(function(){const t=" + repr(TEXT).replace("'", '"') + ";"
        "function put(){let e=document.getElementById('wm');if(!e||e.textContent!==t||"
        "getComputedStyle(e).display==='none'||getComputedStyle(e).visibility==='hidden'){"
        "if(e)e.remove();e=document.createElement('div');e.id='wm';e.textContent=t;"
        "e.style.cssText='position:fixed;right:8px;bottom:6px;z-index:99999;pointer-events:none;"
        "font:700 12px system-ui,sans-serif;color:#adb5bd;opacity:.85';document.body.appendChild(e);}}"
        "new MutationObserver(put).observe(document.documentElement,{childList:true,subtree:true,"
        "attributes:true,characterData:true});setInterval(put,1000);})();</script>")
