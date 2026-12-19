"""
arm_design_gui.py — หน้าออกแบบแขนกลและโครงหุ่นยนต์ EOD แสดงผลแบบ MATLAB

แท็บ: โมเดล 3 มิติ (สีตามความเค้น) · Heatmap จุดเสี่ยงแตกหัก · กราฟวิเคราะห์ 2×2 · ทรงตัวและจุดศูนย์ถ่วง · ผลคำนวณ · ตารางเปรียบเทียบ · Command Window
แต่ละภาพเป็นฟังก์ชันแยก (draw_*) รับ Canvas และ Analysis · สูตรอยู่ใน arm_design.py / frame_fem.py / mini_lab.py
"""
import math
import tkinter as tk
from dataclasses import asdict, replace
from tkinter import ttk

import appbase
import arm_design as ad
import compare_view
import i18n
import mini_lab
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
import sim_common as sc
from arm_sim import beam_faces
from i18n import tr
from sim_common import L, line3

FONT = ("Leelawadee UI", 10)
FONT_S = ("Leelawadee UI", 9)
FONT_B = ("Leelawadee UI", 10, "bold")
GREEN, RED, GREY, BLUE, ORANGE, PURPLE, DARK = "#1a7f37", "#cf222e", "#6e7781", "#0969da", "#bc4c00", "#8250df", "#24292f"
JET = ((0.0, (0, 0, 180)), (0.15, (0, 70, 255)), (0.4, (0, 220, 220)), (0.6, (130, 240, 90)), (0.75, (255, 225, 0)),
       (0.9, (255, 90, 0)), (1.0, (150, 0, 0)))
SHOW = ("ความเค้น von Mises (MPa)", "ความเครียด (µε)", "ใช้กำลังวัสดุไป (% ของจุดคราก)", "การเคลื่อนตัว (mm)")


def jet(t):
    """สีแบบ jet ของ MATLAB: 0 = น้ำเงิน, 1 = แดงเข้ม"""
    t = max(0.0, min(1.0, t))
    for (a, ca), (b, cb) in zip(JET, JET[1:]):
        if t <= b:
            k = (t - a) / (b - a)
            return "#%02x%02x%02x" % tuple(round(x + (y - x) * k) for x, y in zip(ca, cb))
    return "#960000"


def nice_range(values, zero=True):
    """ช่วงแกนที่อ่านง่าย (หารลงตัว 4 ช่อง)"""
    v = [x for x in values if math.isfinite(x)] or [0.0, 1.0]
    lo, hi = min(v + ([0.0] if zero else [])), max(v + ([0.0] if zero else []))
    if hi - lo < 1e-12:
        hi = lo + 1
    raw = (hi - lo) / 4
    p = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10, 20):
        step = m * p
        a = math.floor(lo / step + 1e-9) * step
        if a + 4 * step >= hi - 1e-9 * step:
            return round(a, 12), round(a + 4 * step, 12)
    return lo, hi


# ======================================================================== ภาพ 3 มิติ
def member_values(a, kind):
    """ค่าที่ใช้ลงสีของแต่ละชิ้น: [(ชิ้น, ค่าปลาย i, ค่าปลาย j)]"""
    out = []
    for e, sig, vm in a.member():
        if kind == 0:
            v = [x / 1e6 for x in vm]
        elif kind == 1:
            v = [x / e["mat"].E * 1e6 for x in sig]          # ความเครียดแนวแกน ε = σ / E
        elif kind == 2:
            v = [100 * x / e["mat"].sy for x in vm]
        else:
            v = [1000 * math.hypot(*a.displacement(n)) for n in (e["i"], e["j"])]
        out.append((e, *v))
    return out


def auto_scale(a):
    """ตัวคูณขยายการแอ่นให้มองเห็น (ปัดเป็น 1-2-5)"""
    u = max(math.hypot(*a.displacement(n)) for n in range(len(a.fr.nodes)))
    s = 0.10 / max(u, 1e-9)
    p = 10 ** math.floor(math.log10(s))
    return max(1.0, max(m * p for m in (1, 2, 5) if m * p <= s))


def draw_model(cv, cam, a, W, H, kind=0, scale=1.0, show_cg=True, loads=True):
    """โครงทั้งคันลงสีตามค่า + รูปเดิม (เส้นประ) + แถบสี + จุดศูนย์ถ่วง"""
    d, fr = a.d, a.fr
    cam.set_view(W, H)
    hl, hw = d.length / 2, d.width / 2
    for k in range(-8, 9):
        line3(cv, cam, (k * 0.2, -1.6, 0), (k * 0.2, 1.6, 0), fill="#e3e8ed")
        line3(cv, cam, (-1.6, k * 0.2, 0), (1.6, k * 0.2, 0), fill="#e3e8ed")
    poly = [cam.proj(p) for p in ((hl, hw, 0), (hl, -hw, 0), (-hl, -hw, 0), (-hl, hw, 0))]
    if all(poly):
        cv.create_polygon(*[c for p in poly for c in p[:2]], fill="#dafbe1", outline=GREEN, width=2)

    def moved(n):
        return tuple(p + scale * u for p, u in zip(fr.nodes[n], a.displacement(n)))
    vals = member_values(a, kind)
    top = max(max(v1, v2) for _e, v1, v2 in vals) or 1.0
    faces = []
    for x in (-hl, hl):                          # ล้อ
        for sg in (1, -1):
            faces += [(poly_, col) for poly_, col, *_r in sc.box_faces(
                x - d.h_frame * 0.8, x + d.h_frame * 0.8, sg * hw - 0.03, sg * hw + 0.03, 0.0, d.h_frame * 1.6, "#444c56")]
    for e, v1, v2 in vals:
        p, q, r = moved(e["i"]), moved(e["j"]), e["sec"].od / 2
        mid = tuple((x + y) / 2 for x, y in zip(p, q))
        for s, t, v in ((p, mid, 0.75 * v1 + 0.25 * v2), (mid, q, 0.25 * v1 + 0.75 * v2)):
            faces += [(poly_, col) for poly_, col, *_r in beam_faces(s, t, e["side"], r, r, jet(v / top))]
    b = moved(a.info["base"])
    s = moved(a.info["joints"][0])
    faces += [(poly_, col) for poly_, col, *_r in beam_faces(b, s, (0.0, 1.0, 0.0), 0.06, 0.06, "#8c959f")]
    items = []
    for poly_, col in faces:
        pp = [cam.proj(p) for p in poly_]
        if all(pp):
            items.append((sum(p[2] for p in pp) / len(pp), [c for p in pp for c in p[:2]], col))
    for _z, pts, col in sorted(items, key=lambda t: -t[0]):
        cv.create_polygon(*pts, fill=col, outline=sc.shade(col, 0.7))
    for p, q in zip(a.pts, a.pts[1:]):           # ตำแหน่งเดิมก่อนแอ่น
        line3(cv, cam, p, q, fill=GREY, dash=(4, 3))
    tip = moved(a.info["joints"][3])
    if loads and d.payload:
        line3(cv, cam, tip, tuple(t + 0.22 * g for t, g in zip(tip, a.g)), fill=RED, width=3, arrow="last")
        c = cam.proj(tuple(t + 0.26 * g for t, g in zip(tip, a.g)))
        if c:
            cv.create_text(c[0], c[1], text=f"{d.payload:g} kg", font=FONT_B, fill=RED)
    if show_cg:
        draw_cg(cv, cam, a)
    _colorbar(cv, W - 92, 90, 18, H - 190, top, tr(SHOW[kind]))


def draw_cg(cv, cam, a):
    """จุดศูนย์ถ่วงรวม และเงาตามแนวแรงโน้มถ่วงลงบนพื้น"""
    _m, c = a.cg()
    g = (*a.project(c), 0.0)
    ok = a.stability()[0] >= 0
    col = GREEN if ok else RED
    line3(cv, cam, c, g, fill=col, width=2, dash=(5, 3))
    for p, r in ((c, 9), (g, 5)):
        q = cam.proj(p)
        if not q:
            continue
        if r == 9:                               # สัญลักษณ์ CG มาตรฐาน: วงกลมแบ่ง 4 สลับสี
            cv.create_oval(q[0] - r, q[1] - r, q[0] + r, q[1] + r, fill="white", outline=DARK, width=2)
            for st in (0, 180):
                cv.create_arc(q[0] - r, q[1] - r, q[0] + r, q[1] + r, start=st, extent=90, fill=DARK, outline=DARK)
            t = cv.create_text(q[0] + 14, q[1], anchor="w", font=FONT_B, text=f"CG ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f}) m")
            cv.tag_raise(t, cv.create_rectangle(*cv.bbox(t), fill="white", outline=""))
        else:
            cv.create_oval(q[0] - r, q[1] - r, q[0] + r, q[1] + r, fill=col, outline="white")


def _colorbar(cv, x, y, w, h, top, title):
    n = 48
    for k in range(n):
        cv.create_rectangle(x, y + h * k / n, x + w, y + h * (k + 1) / n + 1, fill=jet(1 - (k + 0.5) / n), outline="")
    cv.create_rectangle(x, y, x + w, y + h, outline=DARK)
    for k in range(5):
        cv.create_text(x + w + 6, y + h * k / 4, anchor="w", font=FONT_S, text=f"{top * (1 - k / 4):.4g}")
    cv.create_text(x + w + 60, y - 14, anchor="se", font=FONT_B, text=title)


def draw_hotspots(cv, cam, a, scale):
    """หมายเลขชี้จุดที่ความเค้นสูงสุด 3 จุดบนโมเดล (เลขตรงกับแท็บ Heatmap)"""
    for i, h in enumerate(ad.hotspots(a, 3), 1):
        e = a.fr.elems[h["elem"]]
        n = e["j"] if h["end"] else e["i"]
        c = cam.proj(tuple(p + scale * u for p, u in zip(h["pos"], a.displacement(n))))
        if not c:
            continue
        x, y = c[0] + 34 * (1 if i % 2 else -1), c[1] - 46
        cv.create_line(c[0], c[1], x, y, fill=DARK, width=2)
        cv.create_oval(c[0] - 4, c[1] - 4, c[0] + 4, c[1] + 4, fill="white", outline=DARK, width=2)
        badge(cv, x, y, i, h)


def badge(cv, x, y, i, h):
    """วงกลมหมายเลขจุดเสี่ยง สีตามระดับ: ครากแล้ว = แดง, ใช้เกินครึ่งกำลัง = ส้ม"""
    col = RED if h["used"] >= 100 else ORANGE if h["used"] >= 50 else BLUE
    cv.create_oval(x - 11, y - 11, x + 11, y + 11, fill=col, outline="white", width=2)
    cv.create_text(x, y, text=str(i), fill="white", font=FONT_B)


# ======================================================================== Heatmap จุดเสี่ยง
def heat(v):
    """สีตาม % ของจุดคราก: น้ำเงิน→แดง = ยังไม่คราก"""
    return jet(v / 100)


def place(h):
    """ชื่อตำแหน่งของจุดเสี่ยง"""
    if h["at"] is None:
        p = h["pos"]
        return L(f"โครงรถ (x {p[0]:+.2f}, y {p[1]:+.2f} m) {h['side']}", f"Chassis (x {p[0]:+.2f}, y {p[1]:+.2f} m) {tr(h['side'])}")
    cm = h["at"] * 100
    return L(f"{h['tag']} ห่างโคน {cm:.0f} cm {h['side']}", f"{tr(h['tag'])}, {cm:.0f} cm from its root, {tr(h['side'])}")


def kg(v):
    return "∞" if math.isinf(v) else f"{v:.1f} kg"


def verdict(a, spots):
    """สรุปหนึ่งบรรทัด: จุดไหนเสียหายก่อน และอะไรเกิดก่อนโครงพัง → (ข้อความ, สี)"""
    first = min(spots, key=lambda h: h["yield"])
    if first["yield"] <= a.d.payload:
        if first["break"] <= a.d.payload:
            return (L(f"✘ เกินจุดหักแล้วที่ {place(first)} · คาดว่าหักตั้งแต่ประมาณ {kg(first['break'])}",
                      f"✘ Past breaking at {place(first)} · expected to break from about {kg(first['break'])}"), RED)
        return (L(f"✘ ครากแล้วที่ {place(first)} · คาดว่าหักที่ประมาณ {kg(first['break'])}",
                  f"✘ Already yielding at {place(first)} · expected to break near {kg(first['break'])}"), RED)
    lim = {"แรงบิดข้อต่อ": a.torque_payload()[0], "การคว่ำ": a.tip_payload()[0]}
    by = min(lim, key=lim.get)
    text = L(f"จุดที่จะครากก่อน: {place(first)} เมื่อยก {kg(first['yield'])} · หักประมาณ {kg(first['break'])}",
             f"First to yield: {place(first)} at {kg(first['yield'])} · breaks near {kg(first['break'])}")
    if lim[by] < first["yield"]:
        text += L(f"  (ก่อนถึงจุดนั้นจะติด{by}ที่ {kg(lim[by])})", f"  ({tr(by)} limits it first, at {kg(lim[by])})")
    return text, GREEN if first["sf"] >= a.d.sf_req else ORANGE


def draw_heatmap(cv, a, W, H):
    """ผิวแขนคลี่ออก · หน้าตัดจุดวิกฤต · ตำแหน่ง × น้ำหนักยก · รายการจุดเสี่ยง"""
    spots = ad.hotspots(a)
    text, col = verdict(a, spots)
    cv.create_text(16, 10, anchor="nw", text=text, fill=col, font=("Leelawadee UI", 11, "bold"), width=W - 32)
    right = 400
    w, h = W - right - 170, (H - 235) / 2
    heat_surface(cv, a, spots, 70, 72, w, h)
    heat_load(cv, a, spots, 70, 72 + h + 84, w, h)
    heat_section(cv, a, spots[0], W - right + 10, 72, right - 30, h)
    spot_list(cv, a, spots, W - right + 10, 72 + h + 54, right - 30)


def _frame(cv, x0, y0, w, h, a, title, ylabel):
    """กรอบ แกนระยะ และตำแหน่งข้อต่อ ของ heatmap ตามความยาวแขน"""
    d = a.d
    tot = d.l1 + d.l2 + d.l3
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, outline="#262626")
    cv.create_text(x0 + w / 2, y0 - 6, anchor="s", text=title, font=FONT_B)
    cv.create_text(x0 + w / 2, y0 + h + 20, anchor="n", font=FONT_S,
                   text=L("ระยะตามแขนจากไหล่ (m)", "Distance along the arm from the shoulder (m)"))
    cv.create_text(x0 - 60, y0 + h / 2, angle=90, text=ylabel, font=FONT_S)
    for k in range(5):
        cv.create_text(x0 + w * k / 4, y0 + h + 4, anchor="n", text=f"{tot * k / 4:.4g}", font=FONT_S)
    for s, n in ((0, "J2"), (d.l1, "J3"), (d.l1 + d.l2, "J4")):
        x = x0 + w * s / tot
        cv.create_line(x, y0, x, y0 + h, fill="white", dash=(4, 3))
        cv.create_text(x + 3, y0 + 2, anchor="nw", text=n, fill="white", font=FONT_B)
    return tot


def _along(a, h):
    """ระยะจากไหล่ของจุดเสี่ยงบนแขน (โครงรถ = None)"""
    if h["at"] is None:
        return None
    return h["at"] + {"ต้นแขน": 0.0, "ปลายแขน": a.d.l1, "ข้อมือ": a.d.l1 + a.d.l2}[h["tag"]]


def heat_surface(cv, a, spots, x0, y0, w, h):
    """ผิวแขนคลี่ออกเป็นแผ่น: แนวนอน = ระยะ, แนวตั้ง = มุมรอบท่อ"""
    rows = ad.surface_map(a)
    tot, top = rows[-1][1], max(max(r[2]) for r in rows) or 1.0
    for s0, s1, vals in rows:
        for i, v in enumerate(vals):
            n = len(vals)
            cv.create_rectangle(x0 + w * s0 / tot, y0 + h * i / n, x0 + w * s1 / tot + 1, y0 + h * (i + 1) / n + 1,
                                fill=jet(v / top), outline="")
    _frame(cv, x0, y0, w, h, a, L("ผิวแขนคลี่ออก: ความเค้น (% ของจุดคราก)", "Unrolled arm surface: stress (% of yield)"),
           L("รอบท่อ (แขนเหยียดหน้า)", "Around the tube (arm forward)"))
    for k, n in enumerate(("บน", "ซ้าย", "ล่าง", "ขวา", "บน")):
        cv.create_text(x0 - 5, y0 + h * k / 4, anchor="e", text=tr(n), font=FONT_S)
    for i, p in enumerate(spots, 1):
        s = _along(a, p)
        if s is not None:
            th = ad.crack_side(a, p["elem"], p["end"], a.d.payload)[0]
            badge(cv, x0 + max(12, min(w - 12, w * s / tot)), y0 + max(12, min(h - 12, h * th / (2 * math.pi))), i, p)
    _scale(cv, x0 + w + 12, y0, h, top)


def _scale(cv, x, y, h, top):
    for k in range(40):
        cv.create_rectangle(x, y + h * k / 40, x + 14, y + h * (k + 1) / 40 + 1, fill=jet(1 - (k + 0.5) / 40), outline="")
    cv.create_rectangle(x, y, x + 14, y + h, outline=DARK)
    for k in range(3):
        cv.create_text(x + 19, y + h * k / 2, anchor="w", font=FONT_S, text=f"{top * (1 - k / 2):.3g}%")


PLASTIC, BROKEN = "#7d3cb5", "#1b1b1f"


def heat_load(cv, a, spots, x0, y0, w, h):
    """ตำแหน่งบนแขน × น้ำหนักยก: เห็นว่าเริ่มคราก (ม่วง) และหัก (ดำ) ตรงไหนที่กี่ kg"""
    arm = [p for p in spots if p["at"] is not None]
    far = min([p["break"] for p in arm if math.isfinite(p["break"])] or [50.0])
    top = nice_range([0, max(1.25 * far, 1.2 * a.d.payload, 1.0)])[1]
    rows = ad.load_map(a, top)
    tot, n = rows[-1][1], len(rows[0][2])
    ratio = 100 * ad.MATERIALS[a.d.mat].su / ad.MATERIALS[a.d.mat].sy
    for s0, s1, vals in rows:
        for i, v in enumerate(vals):
            cv.create_rectangle(x0 + w * s0 / tot, y0 + h * (1 - (i + 1) / n), x0 + w * s1 / tot + 1, y0 + h * (1 - i / n) + 1,
                                fill=BROKEN if v >= ratio else PLASTIC if v >= 100 else heat(v), outline="")
    _frame(cv, x0, y0, w, h, a, L("ยกหนักขึ้นแล้วเสียหายตรงไหน (% ของจุดคราก)", "Where it fails as the payload grows (% of yield)"),
           L("น้ำหนักที่ยก (kg)", "Payload (kg)"))
    for k in range(5):
        cv.create_text(x0 - 5, y0 + h * (1 - k / 4), anchor="e", text=f"{top * k / 4:.4g}", font=FONT_S)
    lines = [(a.d.payload, "white", L("ที่ยกอยู่", "Current payload"))]
    tq = a.torque_payload()[0]
    if tq < top and abs(tq - a.d.payload) > 0.06 * top:
        lines.append((tq, "#ffd33d", L("ขีดจำกัดแรงบิด", "Torque limit")))
    for v, col, name in lines:
        y = y0 + h * (1 - v / top)
        cv.create_line(x0, y, x0 + w, y, fill=col, width=2, dash=(6, 3))
        cv.create_text(x0 + w - 5, y - 2, anchor="se", text=f"{name} {v:.1f} kg", fill=col, font=FONT_B)
    x = x0 + w + 12
    _scale(cv, x, y0 + 44, h - 44, 100)
    for k, (col, name) in enumerate(((BROKEN, "หัก"), (PLASTIC, "คราก"))):
        cv.create_rectangle(x, y0 + 19 * k, x + 14, y0 + 19 * k + 14, fill=col, outline=DARK)
        cv.create_text(x + 19, y0 + 19 * k + 7, anchor="w", text=tr(name), font=FONT_S)


def heat_section(cv, a, spot, x0, y0, w, h):
    """หน้าตัดท่อที่จุดวิกฤตที่สุด: สีรอบผนังท่อ + ด้านดึง/อัด"""
    e = a.fr.elems[spot["elem"]]
    sec, f = e["sec"], ad.internal(a, spot["elem"], spot["end"], a.d.payload)
    cv.create_text(x0 + w / 2, y0 - 6, anchor="s", font=FONT_B, text=L(
        f"หน้าตัดจุด ①  {'เหลี่ยม' if sec.square else 'กลม'} {sec.od * 1000:g} × {sec.t * 1000:g} mm",
        f"Section at ①  {'square' if sec.square else 'round'} {sec.od * 1000:g} × {sec.t * 1000:g} mm"))
    r = min(w / 2 - 70, h / 2 - 22)
    cx, cy, k = x0 + w / 2, y0 + h / 2, 2 * r / sec.od
    n, inner = 72, sec.inner / sec.od
    vals = [sec.stress_at(f, 2 * math.pi * (i + 0.5) / n) for i in range(n)]
    top = max(v[1] for v in vals) or 1.0

    def P(i, scale):                             # มองจากปลายแขนเข้าหาไหล่: ซ้ายของรถอยู่ขวาของภาพ
        y, z = sec.rim(2 * math.pi * i / n)
        return cx + y * k * scale, cy - z * k * scale
    for i, (_s, vm) in enumerate(vals):
        c = jet(vm / top)
        cv.create_polygon(*P(i, 1), *P(i + 1, 1), *P(i + 1, inner), *P(i, inner), fill=c, outline=c)
    for pick, name, col in ((max, "ดึง", RED), (min, "อัด", BLUE)):
        i = pick(range(n), key=lambda j: vals[j][0])
        y, z = sec.rim(2 * math.pi * (i + 0.5) / n)
        q = math.hypot(y, z)
        ux, uy = y / q, -z / q
        rr = q * k
        cv.create_line(cx + ux * (rr + 3), cy + uy * (rr + 3), cx + ux * (rr + 18), cy + uy * (rr + 18), fill=col, width=3,
                       arrow="last" if pick is max else "first")
        # ข้อความอยู่ในท่อ ใกล้ด้านของตัวเอง จึงไม่ล้นกรอบ
        cv.create_text(cx + ux * rr * inner * 0.55, cy + uy * rr * inner * 0.55, font=FONT_B, fill=col,
                       text=f"{tr(name)}\n{vals[i][0] / 1e6:+.1f} MPa", justify="center")


def spot_list(cv, a, spots, x0, y0, w):
    """ตารางจุดเสี่ยงเรียงตามความเค้น"""
    cv.create_text(x0, y0, anchor="nw", font=FONT_B, text=L(f"จุดเสี่ยง (ที่ยก {a.d.payload:g} kg)", f"Weak points (at {a.d.payload:g} kg)"))
    y = y0 + 26
    for i, h in enumerate(spots, 1):
        badge(cv, x0 + 12, y + 14, i, h)
        cv.create_text(x0 + 30, y, anchor="nw", font=FONT_B, text=place(h))
        cv.create_text(x0 + 30, y + 17, anchor="nw", font=FONT_S, fill=GREY, text=L(
            f"{h['vm'] / 1e6:.1f} MPa · {h['strain']:.0f} µε · SF {min(h['sf'], 999):.2f} · คราก {kg(h['yield'])} · หัก {kg(h['break'])}",
            f"{h['vm'] / 1e6:.1f} MPa · {h['strain']:.0f} µε · SF {min(h['sf'], 999):.2f} · yields {kg(h['yield'])} · breaks {kg(h['break'])}"))
        y += 38
    cv.create_text(x0, y + 2, anchor="nw", width=w, font=FONT_S, fill=GREY,
                   text="หัก = ประมาณแบบเชิงเส้นจากกำลังดึงสูงสุดของวัสดุ ไม่รวมรอยเชื่อม รูเจาะ การล้า และท่อยุบ ซึ่งทำให้หักก่อนได้")


# ======================================================================== กราฟแบบ MATLAB
COLORS = {"b": "#0072BD", "r": "#D95319", "g": "#77AC30", "k": "#000000", "m": "#7E2F8E", "c": "#4DBEEE", "y": "#EDB120"}
CYCLE = ("#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F")


def axes(cv, x0, y0, w, h, lines, title="", xlabel="", ylabel="", legend=(), hlines=(), vlines=(), xr=None, yr=None):
    """แกนกราฟหนึ่งช่อง (subplot) · lines = [{"x", "y", "style", "kind"}] · hlines/vlines = [(ค่า, สี, ชื่อ)]"""
    xs = [v for ln in lines for v in ln["x"]]
    ys = [v for ln in lines for v in ln["y"]] + [v for v, *_r in hlines]
    bars = any(ln.get("kind") == "bar" for ln in lines)
    xr = xr or nice_range(xs, zero=False)
    yr = yr or nice_range(ys, zero=bars or not ys or min(ys) >= 0)

    def X(v):
        return x0 + (v - xr[0]) / (xr[1] - xr[0]) * w

    def Y(v):
        return y0 + h - (max(yr[0], min(yr[1], v)) - yr[0]) / (yr[1] - yr[0]) * h
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, fill="white", outline="")
    for k in range(5):
        a, b = xr[0] + (xr[1] - xr[0]) * k / 4, yr[0] + (yr[1] - yr[0]) * k / 4
        cv.create_line(X(a), y0, X(a), y0 + h, fill="#e0e0e0")
        cv.create_line(x0, Y(b), x0 + w, Y(b), fill="#e0e0e0")
        cv.create_text(X(a), y0 + h + 4, anchor="n", text=f"{a:.4g}", font=FONT_S)
        cv.create_text(x0 - 5, Y(b), anchor="e", text=f"{b:.4g}", font=FONT_S)
    for v, col, name in hlines:
        cv.create_line(x0, Y(v), x0 + w, Y(v), fill=col, dash=(6, 3), width=2)
        cv.create_text(x0 + w - 4, Y(v) - 2, anchor="se", text=name, font=FONT_S, fill=col)
    for v, col, name in vlines:
        cv.create_line(X(v), y0, X(v), y0 + h, fill=col, dash=(3, 3))
        cv.create_text(X(v) + 3, y0 + 3, anchor="nw", text=name, font=FONT_S, fill=col)
    for i, ln in enumerate(lines):
        st = ln.get("style", "")
        col = ln.get("color") or next((COLORS[c] for c in st if c in COLORS), CYCLE[i % len(CYCLE)])
        pts = [(X(a), Y(b)) for a, b in zip(ln["x"], ln["y"]) if math.isfinite(a) and math.isfinite(b)]
        if ln.get("kind") == "bar":
            bw = max(2, 0.35 * w / max(len(pts), 1))
            for px, py in pts:
                cv.create_rectangle(max(x0, px - bw), py, min(x0 + w, px + bw), Y(0), fill=col, outline="")
            continue
        marker = next((c for c in st if c in "o*x."), "")
        if len(pts) > 1 and (not marker or "-" in st):
            dash = {"dash": (7, 4)} if "--" in st else {"dash": (2, 3)} if ":" in st else {}
            cv.create_line(*[c for p in pts for c in p], fill=col, width=2, **dash)
        if marker or len(pts) == 1:
            for px, py in pts:
                cv.create_oval(px - 3, py - 3, px + 3, py + 3, outline=col, fill="white" if marker == "o" else col)
    cv.create_rectangle(x0, y0, x0 + w, y0 + h, outline="#262626")
    cv.create_text(x0 + w / 2, y0 - 6, anchor="s", text=title, font=FONT_B)
    cv.create_text(x0 + w / 2, y0 + h + 19, anchor="n", text=xlabel, font=FONT_S)
    cv.create_text(x0 - 46, y0 + h / 2, angle=90, text=ylabel, font=FONT_S)
    if legend:
        names = [(tr(n), lines[i].get("color") or next((COLORS[c] for c in lines[i].get("style", "") if c in COLORS),
                                                       CYCLE[i % len(CYCLE)])) for i, n in enumerate(legend[:len(lines)])]
        lw = 36 + 8 * max(len(n) for n, _c in names)
        bx = x0 + w - lw - 8
        cv.create_rectangle(bx, y0 + 8, bx + lw, y0 + 14 + 17 * len(names), fill="white", outline="#262626")
        for k, (n, col) in enumerate(names):
            cv.create_line(bx + 6, y0 + 20 + 17 * k, bx + 26, y0 + 20 + 17 * k, fill=col, width=2)
            cv.create_text(bx + 31, y0 + 20 + 17 * k, anchor="w", text=n, font=FONT_S)
    return X, Y


def draw_figure(cv, a, W, H):
    """subplot(2,2): โมเมนต์ดัด/แรงเฉือน · ความเค้น · การแอ่น · แรงบิดข้อต่อ"""
    d, rows = a.d, a.along_arm()
    s = [r[0] for r in rows]
    w, h = (W - 190) / 2, (H - 170) / 2
    x2, y2 = 70 + w + 80, 46 + h + 76
    knots = [(0.0, GREY, "J2"), (d.l1, GREY, "J3"), (d.l1 + d.l2, GREY, "J4")]
    xr = (0.0, round(d.l1 + d.l2 + d.l3, 4))
    xl = L("ระยะตามแขนจากไหล่ (m)", "Distance along the arm from the shoulder (m)")

    def ln(k, scale=1.0, **kw):
        return {"x": s, "y": [r[k] * scale for r in rows], **kw}
    axes(cv, 70, 46, w, h, [ln(2), ln(1, style="r--")], L("โมเมนต์ดัดและแรงเฉือน", "Bending moment and shear"), xl,
         "N·m , N", ("โมเมนต์ดัด (N·m)", "แรงเฉือน (N)"), vlines=knots, xr=xr)
    allow = ad.MATERIALS[d.mat].sy / d.sf_req / 1e6
    axes(cv, x2, 46, w, h, [ln(3, 1e-6)], L("ความเค้น von Mises ตามแขน", "Von Mises stress along the arm"), xl, "MPa",
         hlines=[(allow, RED, L(f"ยอมให้ได้ {allow:.0f} MPa (SF {d.sf_req:g})", f"Allowable {allow:.0f} MPa (SF {d.sf_req:g})"))],
         vlines=knots, xr=xr)
    axes(cv, 70, y2, w, h, [ln(4, 1000, style="g")], L("การเคลื่อนตัวของแขน", "Arm displacement"), xl, "mm", vlines=knots, xr=xr)
    ms = [d.payload * k / 10 for k in range(21)] if d.payload else [k / 2 for k in range(21)]
    tq = [a.torques(m) for m in ms]
    axes(cv, x2, y2, w, h, [{"x": ms, "y": [100 * t[i] / lim for t in tq]} for i, lim in enumerate(a.torque_limits())],
         L("แรงบิดที่ใช้ เทียบน้ำหนักยก", "Torque used vs payload"), L("น้ำหนักที่ยก (kg)", "Payload (kg)"), "%",
         ("J2", "J3", "J4"), hlines=[(100, RED, "100%")], vlines=[(d.payload, BLUE, L("ปัจจุบัน", "now"))])


def draw_balance(cv, a, W, H):
    """ซ้าย: ฐานรองรับมองจากบน + เส้นทาง CG เมื่อหมุนฐานรอบตัว · ขวา: มุมเผื่อคว่ำและน้ำหนักก่อนคว่ำ"""
    d = a.d
    sweep = ad.yaw_sweep(d)
    size = min(W * 0.44, H - 130)
    span = max(d.length, d.width, 2 * max(max(abs(c) for c in p) for _a, p, *_r in sweep)) * 1.25
    cx, cy, k = 60 + size / 2, 60 + size / 2, size / span

    def P(p):                                    # x หน้า = ขึ้นบนจอ, y ซ้าย = ซ้าย
        return cx - p[1] * k, cy - p[0] * k
    cv.create_rectangle(60, 60, 60 + size, 60 + size, fill="white", outline="#262626")
    cv.create_text(cx, 50, anchor="s", font=FONT_B, text=L("ฐานรองรับและจุดศูนย์ถ่วง (มองจากบน หน้ารถอยู่บน)",
                                                          "Support base and CG (top view, front is up)"))
    hl, hw = d.length / 2, d.width / 2
    cv.create_rectangle(*P((hl, hw)), *P((-hl, -hw)), fill="#dafbe1", outline=GREEN, width=2)
    inner = math.tan(math.radians(d.tip_req)) * a.cg()[1][2]       # ขอบเขตที่ยังมีมุมเผื่อครบ
    if inner < min(hl, hw):
        cv.create_rectangle(*P((hl - inner, hw - inner)), *P((-hl + inner, -hw + inner)), outline=ORANGE, dash=(5, 3), width=2)
    for (ang, p, m, _t), (_a2, q, m2, _t2) in zip(sweep, sweep[1:]):
        col = RED if min(m, m2) < 0 else ORANGE if min(m, m2) < d.tip_req else BLUE
        cv.create_line(*P(p), *P(q), fill=col, width=3)
    for (x, y), w in zip(((-hl, hw), (-hl, -hw), (hl, hw), (hl, -hw)), a.info["wheels"]):
        px, py = P((x, y))
        load = a.press.get(w, 0.0)
        cv.create_rectangle(px - 6, py - 12, px + 6, py + 12, fill="#444c56", outline="")
        cv.create_text(px, py + (-20 if x > 0 else 20), font=FONT_S,
                       text=f"{load:.0f} N" if load > 1 else L("ล้อลอย", "lifted"),
                       fill=DARK if load > 1 else RED)
    for p, q in zip(a.pts, a.pts[1:]):           # แขน (ส่วนที่ยื่นเลยกรอบภาพไม่วาด)
        seg = [P(tuple(u + (v - u) * t / 20 for u, v in zip(p, q))) for t in range(21)]
        seg = [c for c in seg if 62 <= c[0] <= 58 + size and 62 <= c[1] <= 58 + size]
        if len(seg) > 1:
            cv.create_line(*seg[0], *seg[-1], fill=GREY, width=4, capstyle="round")
    gx, gy = P(a.project(a.cg()[1]))
    cv.create_oval(gx - 8, gy - 8, gx + 8, gy + 8, fill="white", outline=DARK, width=2)
    for st in (0, 180):
        cv.create_arc(gx - 8, gy - 8, gx + 8, gy + 8, start=st, extent=90, fill=DARK)
    tip, side, dist = a.stability()
    cv.create_text(60, 60 + size + 10, anchor="nw", font=FONT_S, width=size, fill=GREY, text=L(
        f"เส้นสี = ทางเดินของ CG เมื่อหมุนฐาน −180…180° (น้ำเงิน = ปลอดภัย, ส้ม = เผื่อน้อยกว่า {d.tip_req:g}°, แดง = คว่ำ) · "
        f"กรอบประ = เขตที่เผื่อครบ · ตัวเลข = แรงกดล้อรวมแรงกระแทก",
        f"Coloured line = CG path as the base turns −180…180° (blue = safe, orange = under {d.tip_req:g}° margin, "
        f"red = tips) · dashed box = full margin · numbers = wheel loads with the dynamic factor"))
    x0 = 60 + size + 90
    w, h = W - x0 - 30, (H - 190) / 2
    yaw = [r[0] for r in sweep]
    here = [(d.q1, BLUE, L("ท่าปัจจุบัน", "this pose"))]
    axes(cv, x0, 60, w, h, [{"x": yaw, "y": [r[2] for r in sweep]}], L(
        f"มุมเผื่อก่อนคว่ำ: ตอนนี้ {tip:.1f}° ไปทาง{tr(side)} (ห่างขอบ {dist * 100:.0f} cm)",
        f"Tip-over margin: now {tip:.1f}° toward the {tr(side)} ({dist * 100:.0f} cm from the edge)"), L("มุมฐาน J1 (°)", "Base angle J1 (°)"), "°",
        hlines=[(d.tip_req, ORANGE, L("ที่ต้องการ", "Required")), (0, RED, L("คว่ำ", "Tips"))], vlines=here, xr=(-180, 180))
    tq = a.torque_payload()[0]
    top = max([d.payload * 1.5, 1.0] + [min(r[3], 4 * max(d.payload, 5)) for r in sweep])
    axes(cv, x0, 60 + h + 80, w, h, [{"x": yaw, "y": [min(r[3], top) for r in sweep]}],
         L("น้ำหนักที่ยกได้ก่อนคว่ำ", "Payload before tipping"), L("มุมฐาน J1 (°)", "Base angle J1 (°)"), "kg",
         hlines=[(d.payload, BLUE, L("ที่ยกอยู่", "Current payload"))]
         + ([(tq, PURPLE, L("ขีดจำกัดแรงบิด", "Torque limit"))] if tq < top else []), vlines=here, xr=(-180, 180),
         yr=nice_range([0, top]))


# ======================================================================== ผลคำนวณเป็นข้อความ
def result_lines(a):
    """[(ข้อความ, แท็กสี)] ทีละขั้น พร้อมสูตรและตัวเลข"""
    d, r = a.d, ad.summary(a)
    s1, _s2, _s3 = ad.sections(d)
    mat = ad.MATERIALS[d.mat]
    tot, c = a.cg()
    tq = a.torques()
    lim = a.payload_limits()

    def mark(ok):
        return "ok" if ok else "bad"
    out = [(tr(r["result"]) + (" — " + tr(r["why"]) if r["why"] else ""), mark(r["ok"])), ("", ""),
           (L("1) จุดศูนย์ถ่วง  r_cg = Σ m·r / Σ m", "1) Centre of gravity  r_cg = Σ m·r / Σ m"), "h")]
    for n, m, p in a.items + [(tr("น้ำหนักที่ยก (kg)"), d.payload, a.pts[3])]:
        out.append((f"  {m:7.2f} kg   x {p[0]:+.3f}  y {p[1]:+.3f}  z {p[2]:.3f} m   {tr(n)}", ""))
    out += [(f"  {tot:7.2f} kg   x {c[0]:+.3f}  y {c[1]:+.3f}  z {c[2]:.3f} m   " + L("รวม", "Total"), "b"),
            (L("2) การทรงตัว  θ = atan(ระยะถึงขอบฐาน / z_cg)", "2) Stability  θ = atan(distance to edge / z_cg)"), "h"),
            (L(f"  เผื่อ {r['tip']:.1f}° ก่อนคว่ำไปทาง{tr(r['side'])} (ต้องการ {d.tip_req:g}°)",
               f"  {r['tip']:.1f}° before tipping to the {tr(r['side'])} (need {d.tip_req:g}°)"), mark(r["tip"] >= d.tip_req)),
            (L(f"3) แรงบิดข้อต่อ  τ = Σ r × m·g × {d.dyn:g}", f"3) Joint torque  τ = Σ r × m·g × {d.dyn:g}"), "h")]
    for n, t, m in zip(("J2", "J3", "J4"), tq, a.torque_limits()):
        out.append((L(f"  {n}: ต้องการ {t:6.1f} N·m  มี {m:g} N·m  ({100 * t / m:.0f}%)",
                      f"  {n}: need {t:6.1f} N·m  have {m:g} N·m  ({100 * t / m:.0f}%)"), mark(t <= m)))
    out += [(L("4) ความเค้นและความเครียด (FEM โครงเฟรม 3 มิติ)", "4) Stress and strain (3D frame FEM)"), "h"),
            (f"  {mat.name}: E = {mat.E / 1e9:g} GPa  σy = {mat.sy / 1e6:g} MPa", ""),
            (L(f"  ต้นแขน: A = {s1.A * 1e6:.0f} mm²  I = {s1.I * 1e12:.0f} mm⁴  σ = N/A + M·c/I  σ_vm = √(σ² + 3τ²)",
               f"  Upper arm: A = {s1.A * 1e6:.0f} mm²  I = {s1.I * 1e12:.0f} mm⁴  σ = N/A + M·c/I  σ_vm = √(σ² + 3τ²)"), "")]
    for tag in ("ต้นแขน", "ปลายแขน", "ข้อมือ", "โครง"):
        best = max((max(vm), max(sg), e["mat"].E, e["mat"].sy) for e, sg, vm in a.member() if e["tag"] == tag)
        sf = best[3] / max(best[0], 1.0)
        out.append((f"  {best[0] / 1e6:7.1f} MPa   ε = {best[1] / best[2] * 1e6:6.0f} µε   SF {min(sf, 999):6.2f}   {tr(tag)}",
                    mark(sf >= d.sf_req)))
    out += [(L(f"  ปลายแขนเคลื่อนตัว {r['defl']:.1f} mm (รวมการแอ่นของโครงรถ)",
               f"  Arm tip moves {r['defl']:.1f} mm (including chassis flex)"), ""),
            (L("5) ยกได้สูงสุดที่ท่านี้", "5) Maximum payload in this pose"), "h")]
    for n, (kg, who) in lim.items():
        val = "∞" if math.isinf(kg) else f"{kg:.1f} kg"
        out.append((f"  {val:>10s}   {tr(n)} ({tr(who)})", "b" if n == r["by"] else ""))
    out += [("", ""), ("ไม่รวมรอยเชื่อม สลัก รูเจาะ การล้า และการโก่งเดาะ — ตรวจด้วย FEA ละเอียดและทดสอบโหลดจริงก่อนใช้งาน", "dim")]
    return out


# ======================================================================== Command Window
HELP = """ตัวแปรของแบบ: L1 L2 L3 payload W (น้ำหนักรวม) CG tau taumax masses (kg) pos (x y z)
ฟังก์ชันของแบบ (ใส่เวกเตอร์ได้):
  stress(m) MPa · strain(m) µε · sf(m) · defl(m) mm · torque2(m) torque3(m) torque4(m) N·m
  tip(yaw) มุมเผื่อคว่ำ ° · tipload(yaw) kg · mesh() = [x y z] ทุกโหนด
คำสั่งแบบ MATLAB: [1 2; 3 4]  0:0.5:10  .* ./ .^ '  A(1,:)  A\\b  inv det  plot title xlabel ylabel legend hold on  who  clear  clc
ลูกศรขึ้น/ลง = คำสั่งเก่า · Shift+Enter = ขึ้นบรรทัดใหม่"""
EXAMPLES = [
    ("ความเค้นเทียบน้ำหนัก", "m = 0:0.5:20;\nplot(m, stress(m)); title('Stress'); xlabel('payload (kg)'); ylabel('MPa')"),
    ("ตรวจจุดศูนย์ถ่วง", "cg = masses' * pos / sum(masses)\nCG"),
    ("มุมคว่ำรอบตัว", "yaw = -180:5:180;\nplot(yaw, tip(yaw), yaw, 10*ones(1, numel(yaw)), 'r--')\nxlabel('yaw (deg)'); ylabel('deg'); legend('margin', 'required')"),
    ("แรงบิดทุกข้อ", "m = linspace(0, 15, 40);\nplot(m, [torque2(m); torque3(m); torque4(m)])\nlegend('J2', 'J3', 'J4'); xlabel('kg'); ylabel('N m')"),
]


def design_functions(get):
    """ฟังก์ชันของแบบปัจจุบันสำหรับ Command Window · get() → Analysis"""
    def per_load(fn):
        return lambda m: [[fn(get(), x) for x in r] for r in m]

    def per_yaw(fn):
        return lambda y: [[fn(ad.Analysis(replace(get().d, q1=x), fem=False)) for x in r] for r in y]
    return {"stress": per_load(lambda a, m: a.max_stress(m)[0] / 1e6), "sf": per_load(lambda a, m: a.safety(m)[0]),
            "strain": per_load(lambda a, m: max(max(s) / e["mat"].E for e, s, _v in a.member(m)) * 1e6),
            "defl": per_load(lambda a, m: 1000 * a.deflection(m)),
            **{f"torque{i + 2}": per_load(lambda a, m, i=i: a.torques(m)[i]) for i in range(3)},
            "tip": per_yaw(lambda a: a.stability()[0]), "tipload": per_yaw(lambda a: a.tip_payload()[0]),
            "mesh": lambda: [list(p) for p in get().fr.nodes]}


def design_variables(a):
    """ค่าของแบบที่ใส่ใน workspace ให้"""
    d, s = a.d, mini_lab.scalar
    items = a.items + [("", d.payload, a.pts[3])]
    return {"L1": s(d.l1), "L2": s(d.l2), "L3": s(d.l3), "payload": s(d.payload), "W": s(a.cg()[0]), "CG": [list(a.cg()[1])],
            "tau": [list(a.torques())], "taumax": [list(map(float, a.torque_limits()))],
            "masses": [[float(m)] for _n, m, _p in items], "pos": [list(p) for _n, _m, p in items]}


class LabTab(ttk.Frame):
    def __init__(self, master, get):
        super().__init__(master, padding=6)
        self.get = get
        self.lab = mini_lab.Lab(design_functions(get))
        self.history, self.h = [], 0
        self.cv = tk.Canvas(self, bg="#f0f0f0", highlightthickness=0)
        self.cv.pack(side="right", fill="both", expand=True, padx=(6, 0))
        self.cv.bind("<Configure>", lambda e: self.draw())
        left = ttk.Frame(self, width=560)
        left.pack(side="left", fill="y")
        left.pack_propagate(False)
        ttk.Label(left, text="Command Window", font=FONT_B).pack(anchor="w")
        ex = ttk.Frame(left)
        ex.pack(fill="x", pady=2)
        for i, (name, code) in enumerate(EXAMPLES):
            ttk.Button(ex, text=name, command=lambda c=code: self.execute(c)).grid(row=i // 2, column=i % 2, sticky="ew", padx=1)
            ex.columnconfigure(i % 2, weight=1)
        box = ttk.Frame(left)
        box.pack(side="bottom", fill="x")
        ttk.Label(box, text=">>", font=("Consolas", 12, "bold")).pack(side="left", anchor="n")
        self.entry = tk.Text(box, height=3, font=("Consolas", 11), undo=True)
        self.entry.pack(side="left", fill="x", expand=True)
        ttk.Button(box, text="รัน", width=6, command=self.submit).pack(side="left", padx=(4, 0))
        self.entry.bind("<Return>", lambda e: (self.submit(), "break")[1])
        self.entry.bind("<Shift-Return>", lambda e: None)
        self.entry.bind("<Up>", lambda e: self.recall(-1))
        self.entry.bind("<Down>", lambda e: self.recall(1))
        self.out = tk.Text(left, font=("Consolas", 11), wrap="word", relief="solid", bd=1, state="disabled")
        self.out.pack(fill="both", expand=True, pady=4)
        for tag, col in (("in", BLUE), ("err", RED), ("dim", GREY)):
            self.out.tag_configure(tag, foreground=col)
        self.write(tr(HELP) + "\n\n", "dim")

    def write(self, text, tag=""):
        self.out.config(state="normal")
        if "\f" in text:                         # clc
            self.out.delete("1.0", "end")
            text = text.split("\f")[-1].lstrip("\n")
        self.out.insert("end", text, tag)
        self.out.config(state="disabled")
        self.out.see("end")

    def submit(self):
        code = self.entry.get("1.0", "end").strip()
        self.entry.delete("1.0", "end")
        if code:
            self.execute(code)

    def execute(self, code):
        """รันคำสั่ง แสดงผล และวาดกราฟถ้ามี"""
        if not self.history or self.history[-1] != code:
            self.history.append(code)
        self.h = len(self.history)
        self.lab.vars.update(design_variables(self.get()))
        self.write(">> " + code.replace("\n", "\n   ") + "\n", "in")
        try:
            got = self.lab.run(code)
            self.write(got + "\n\n" if got else "\n")
        except mini_lab.LabError as e:
            for t in self.lab.out:
                self.write(t + "\n")
            self.write("✘ " + L(e.th, e.en) + "\n\n", "err")
        self.draw()

    def recall(self, step):
        """ลูกศรขึ้น/ลงเรียกคำสั่งเก่า (เฉพาะเมื่อเคอร์เซอร์อยู่บรรทัดแรก/สุดท้าย)"""
        row, last = int(self.entry.index("insert").split(".")[0]), int(self.entry.index("end-1c").split(".")[0])
        if not self.history or (step < 0 and row > 1) or (step > 0 and row < last):
            return None
        self.h = max(0, min(len(self.history), self.h + step))
        self.entry.delete("1.0", "end")
        if self.h < len(self.history):
            self.entry.insert("1.0", self.history[self.h])
        return "break"

    def refresh(self):
        self.draw()

    def draw(self):
        cv, W, H = self.cv, self.cv.winfo_width(), self.cv.winfo_height()
        cv.delete("all")
        if W < 200 or H < 150:
            return
        f = self.lab.figure
        if f["lines"]:
            axes(cv, 80, 50, W - 120, H - 120, f["lines"], f["title"], f["xlabel"], f["ylabel"], f["legend"])
        else:
            cv.create_text(W / 2, H / 2, text="กราฟจากคำสั่ง plot จะแสดงที่นี่", font=FONT_B, fill=GREY)
        watermark.stamp(cv, W, H)


# ======================================================================== หน้าต่าง
class FigureTab(ttk.Frame):
    """แท็บที่มี Canvas เดียว วาดด้วยฟังก์ชัน draw(cv, analysis, W, H)"""

    def __init__(self, master, get, fn):
        super().__init__(master)
        self.get, self.fn = get, fn
        self.cv = tk.Canvas(self, bg="#f0f0f0", highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        self.cv.bind("<Configure>", lambda e: self.refresh())

    def refresh(self):
        W, H = self.cv.winfo_width(), self.cv.winfo_height()
        self.cv.delete("all")
        if W > 300 and H > 250:
            self.fn(self.cv, self.get(), W, H)
            watermark.stamp(self.cv, W, H)


class ModelTab(ttk.Frame):
    """โมเดล 3 มิติลงสีตามความเค้น + แถบเลื่อนปรับท่าและน้ำหนักสด"""
    SLIDERS = (("payload", 0, 30), ("q1", -180, 180), ("q2", -30, 160), ("q3", -165, 0), ("q4", -120, 120),
               ("pitch", -45, 45), ("roll", -45, 45))

    def __init__(self, master, app):
        super().__init__(master, padding=4)
        self.app = app
        self.cam = sc.Cam3D(target=(0.4, 0, 0.35), yaw=math.radians(235), pitch=math.radians(22), dist=3.4, fov=42)
        side = ttk.Frame(self, width=280)
        side.pack(side="right", fill="y", padx=(6, 0))
        side.pack_propagate(False)
        ttk.Label(side, text="สีแสดง", font=FONT_B).pack(anchor="w")
        self.kind = ttk.Combobox(side, state="readonly", values=[tr(s) for s in SHOW])
        self.kind.current(0)
        self.kind.pack(fill="x", pady=(0, 4))
        self.kind.bind("<<ComboboxSelected>>", lambda e: self.refresh())
        self.exaggerate, self.show_cg, self.show_spots = (tk.BooleanVar(value=True) for _ in range(3))
        ttk.Checkbutton(side, text="ขยายการแอ่นให้มองเห็น", variable=self.exaggerate, command=self.refresh).pack(anchor="w")
        ttk.Checkbutton(side, text="แสดงจุดศูนย์ถ่วง", variable=self.show_cg, command=self.refresh).pack(anchor="w")
        ttk.Checkbutton(side, text="ชี้จุดเสี่ยงแตกหัก", variable=self.show_spots, command=self.refresh).pack(anchor="w")
        self.scales, self.labels = {}, {}
        names = {f[0]: f[1] for f in ad.FIELDS}
        for key, lo, hi in self.SLIDERS:
            self.labels[key] = ttk.Label(side, text=names[key], font=FONT_S)
            self.labels[key].pack(anchor="w", pady=(6, 0))
            s = self.scales[key] = ttk.Scale(side, from_=lo, to=hi)
            s.pack(fill="x")
            s.configure(command=lambda v, k=key: self._slid(k, float(v)))
        self.info = ttk.Label(side, justify="left", wraplength=270, font=FONT_B)
        self.info.pack(fill="x", pady=8)
        self.cv = tk.Canvas(self, bg="#f6f8fa", highlightthickness=1, highlightbackground="#d0d7de")
        self.cv.pack(side="left", fill="both", expand=True)
        self.cv.bind("<ButtonPress-1>", lambda e: setattr(self, "_from", (e.x, e.y)))
        self.cv.bind("<B1-Motion>", self._drag)
        self.cv.bind("<MouseWheel>", lambda e: (self.cam.orbit(0, 0, -e.delta / 1200), self.refresh()))
        self.cv.bind("<Configure>", lambda e: self.refresh())

    def _slid(self, key, v):
        v = round(v * 2) / 2 if key == "payload" else round(v)
        if not self._loading and f"{v:g}" != self.app.vars[key].get():
            self.app.vars[key].set(f"{v:g}")
            self.app.schedule()

    _loading = False

    def _drag(self, e):
        x0, y0 = self._from
        self._from = (e.x, e.y)
        self.cam.orbit(-(e.x - x0) * 0.01, (e.y - y0) * 0.01)
        self.refresh()

    def refresh(self):
        cv, W, H = self.cv, self.cv.winfo_width(), self.cv.winfo_height()
        cv.delete("all")
        if W < 200 or H < 250:
            return
        a = self.app.analysis()
        names = {f[0]: f[1] for f in ad.FIELDS}
        self._loading = True
        for key, s in self.scales.items():
            s.set(getattr(a.d, key))
            self.labels[key].config(text=f"{tr(names[key])}:  {getattr(a.d, key):g}")
        self._loading = False
        scale = auto_scale(a) if self.exaggerate.get() else 1.0
        draw_model(cv, self.cam, a, W, H, self.kind.current(), scale, self.show_cg.get())
        if self.show_spots.get():
            draw_hotspots(cv, self.cam, a, scale)
        r = ad.summary(a)
        cv.create_text(12, 12, anchor="nw", font=("Leelawadee UI", 13, "bold"), fill=GREEN if r["ok"] else RED,
                       text=tr(r["result"]) + (" — " + tr(r["why"]) if r["why"] else ""))
        cv.create_text(12, 38, anchor="nw", font=FONT_S, fill=GREY,
                       text=L(f"ภาพแอ่นขยาย ×{scale:g} · เส้นประ = ก่อนรับน้ำหนัก · ลากเมาส์ = หมุน · ล้อเมาส์ = ซูม",
                              f"Deflection ×{scale:g} · dashed = unloaded · drag = rotate · wheel = zoom"))
        watermark.stamp(cv, W, H)
        self.info.config(foreground=GREEN if r["ok"] else RED, text=L(
            f"ความเค้นสูงสุด {r['stress']:.1f} MPa ({tr(r['weak'])})\nSafety Factor {r['sf']:.2f}\nปลายแขนแอ่น {r['defl']:.1f} mm\n"
            f"แรงบิดที่ใช้ {r['torque']:.0f}%\nมุมเผื่อคว่ำ {r['tip']:.1f}° ({tr(r['side'])})\n"
            f"ยกได้สูงสุด {r['limit']:.1f} kg\nจำกัดโดย {tr(r['by'])}",
            f"Max stress {r['stress']:.1f} MPa ({tr(r['weak'])})\nSafety factor {r['sf']:.2f}\nTip deflection {r['defl']:.1f} mm\n"
            f"Torque used {r['torque']:.0f}%\nTip-over margin {r['tip']:.1f}° ({tr(r['side'])})\n"
            f"Max payload {r['limit']:.1f} kg\nLimited by {tr(r['by'])}"))


class ArmDesignApp(appbase.AppWindow):
    def __init__(self, state=None):
        super().__init__()
        st = state or {}
        self.title(f"ออกแบบแขนกลและโครงหุ่นยนต์   {WM}")
        self.geometry("1400x780")
        self.vars, self._last, self._cache, self._job = {}, ad.ArmDesign(), None, None
        self._build_fields(st.get("fields") or asdict(ad.ArmDesign()))
        self.tabs = ttk.Notebook(self)
        self.tabs.pack(side="left", fill="both", expand=True, padx=(0, 6), pady=6)
        self.model = ModelTab(self.tabs, self)
        self.out = tk.Text(self.tabs, wrap="none", font=("Consolas", 11), relief="flat", padx=14, pady=10)
        for tag, color in (("ok", GREEN), ("bad", RED), ("h", BLUE), ("dim", GREY), ("b", DARK)):
            self.out.tag_configure(tag, foreground=color)
        self.out.tag_configure("h", font=("Leelawadee UI", 11, "bold"))
        self.out.tag_configure("b", font=("Consolas", 11, "bold"))
        self.compare = compare_view.CompareTab(self.tabs, self.current, self.apply_row, st.get("saved"), module=ad)
        self.lab = LabTab(self.tabs, self.analysis)
        self.views = [(self.model, "โมเดลและความเค้น"), (FigureTab(self.tabs, self.analysis, draw_heatmap), "Heatmap จุดเสี่ยง"),
                      (FigureTab(self.tabs, self.analysis, draw_figure), "กราฟวิเคราะห์"),
                      (FigureTab(self.tabs, self.analysis, draw_balance), "ทรงตัวและ CG"), (self.out, "ผลคำนวณ"),
                      (self.compare, "ตารางเปรียบเทียบ"), (self.lab, "Command Window")]
        for w, text in self.views:
            self.tabs.add(w, text=text)
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: self.refresh_tab())
        self.tabs.select(st.get("tab", 0))
        self.recalc()

    def _build_fields(self, values):
        side = ttk.Frame(self)
        side.pack(side="left", fill="y", padx=6, pady=6)
        book = self.field_book = ttk.Notebook(side)
        book.pack(fill="both", expand=True)
        for group, fields in ad.GROUPS:
            box = ttk.Frame(book, padding=6)
            book.add(box, text=group)
            for i, (key, label, lo, hi, step, choices) in enumerate(fields):
                ttk.Label(box, text=label).grid(row=i, column=0, sticky="w", pady=3)
                var = self.vars[key] = tk.StringVar(value=f"{values[key]:g}")
                if choices:
                    w = ttk.Combobox(box, state="readonly", width=12, values=[tr(c) for c in choices])
                    w.current(int(values[key]))
                    w.bind("<<ComboboxSelected>>", lambda e, w=w, v=var: (v.set(str(w.current())), self.schedule()))
                    var.trace_add("write", lambda *_a, w=w, v=var: v.get().isdigit() and w.current(int(v.get())))
                else:
                    w = ttk.Spinbox(box, textvariable=var, from_=lo, to=hi, increment=step, width=8, command=self.schedule)
                    w.bind("<KeyRelease>", lambda e: self.schedule())
                w.grid(row=i, column=1, sticky="e", padx=(8, 0))
        self.note = ttk.Label(side, foreground=RED, wraplength=280)
        self.note.pack(fill="x")
        ttk.Label(side, text=watermark.TEXT, foreground=GREY).pack(anchor="w")

    # ------------------------------------------------------------ ข้อมูล
    def design(self):
        """แบบจากช่องกรอก (กรอกไม่ครบ/ไม่ใช่ตัวเลข = ใช้แบบล่าสุดที่ถูกต้อง)"""
        try:
            self._last = ad.make_design({k: v.get() for k, v in self.vars.items()})
            self.note.config(text="")
        except ValueError:
            self.note.config(text="กรอกเป็นตัวเลขเท่านั้น")
        return self._last

    def analysis(self):
        """ผลวิเคราะห์ของแบบปัจจุบัน (คำนวณใหม่เฉพาะเมื่อแบบเปลี่ยน)"""
        d = self.design()
        if self._cache is None or self._cache.d != d:
            self._cache = ad.Analysis(d)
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

    def refresh_tab(self):
        w = self.views[self.tabs.index("current")][0]
        if w is not self.out:
            w.refresh()
            return
        self.out.config(state="normal")
        self.out.delete("1.0", "end")
        for text, tag in result_lines(self.analysis()):
            self.out.insert("end", tr(text) + "\n", tag)
        self.out.config(state="disabled")

    def export_state(self):
        return {"fields": self.current()[1], "saved": self.compare.saved, "tab": self.tabs.index("current")}


i18n.add({
    "ออกแบบแขนกลและโครงหุ่นยนต์": "Arm and chassis design", "ความเค้น von Mises (MPa)": "Von Mises stress (MPa)",
    "ความเครียด (µε)": "Strain (µε)", "ใช้กำลังวัสดุไป (% ของจุดคราก)": "Strength used (% of yield)",
    "การเคลื่อนตัว (mm)": "Displacement (mm)", "สีแสดง": "Colour shows", "ขยายการแอ่นให้มองเห็น": "Exaggerate deflection",
    "แสดงจุดศูนย์ถ่วง": "Show centre of gravity", "โมเดลและความเค้น": "Model and stress", "กราฟวิเคราะห์": "Analysis plots",
    "ทรงตัวและ CG": "Balance and CG", "ผลคำนวณ": "Results", "ตารางเปรียบเทียบ": "Comparison table",
    "Heatmap จุดเสี่ยง": "Failure heatmap", "ชี้จุดเสี่ยงแตกหัก": "Mark weak points", "บน": "Top", "ล่าง": "Bottom",
    "ซ้าย": "Left", "ขวา": "Right", "ด้านบน": "top side", "ด้านล่าง": "bottom side", "ด้านหน้า": "front side",
    "ด้านหลัง": "rear side", "ด้านซ้าย": "left side", "ด้านขวา": "right side", "หัก": "Break", "คราก": "Yield",
    "ดึง": "Tension", "อัด": "Compression",
    "หัก = ประมาณแบบเชิงเส้นจากกำลังดึงสูงสุดของวัสดุ ไม่รวมรอยเชื่อม รูเจาะ การล้า และท่อยุบ ซึ่งทำให้หักก่อนได้":
        "Break = linear estimate from the material's tensile strength. Welds, holes, fatigue and tube denting are not "
        "included and can make it break sooner",
    "กรอกเป็นตัวเลขเท่านั้น": "Numbers only", "รัน": "Run", "กราฟจากคำสั่ง plot จะแสดงที่นี่": "Graphs from plot appear here",
    "โมเมนต์ดัด (N·m)": "Moment (N·m)", "แรงเฉือน (N)": "Shear (N)",
    "ความเค้นเทียบน้ำหนัก": "Stress vs payload", "ตรวจจุดศูนย์ถ่วง": "Check the CG", "มุมคว่ำรอบตัว": "Tip margin all round",
    "แรงบิดทุกข้อ": "All joint torques",
    "ไม่รวมรอยเชื่อม สลัก รูเจาะ การล้า และการโก่งเดาะ — ตรวจด้วย FEA ละเอียดและทดสอบโหลดจริงก่อนใช้งาน":
        "Excludes welds, bolts, holes, fatigue and buckling — check with detailed FEA and a real load test before use",
    HELP: """Design variables: L1 L2 L3 payload W (total mass) CG tau taumax masses (kg) pos (x y z)
Design functions (vectors allowed):
  stress(m) MPa · strain(m) µε · sf(m) · defl(m) mm · torque2(m) torque3(m) torque4(m) N·m
  tip(yaw) tip-over margin ° · tipload(yaw) kg · mesh() = [x y z] of every node
MATLAB-style: [1 2; 3 4]  0:0.5:10  .* ./ .^ '  A(1,:)  A\\b  inv det  plot title xlabel ylabel legend hold on  who  clear  clc
Up/Down = earlier commands · Shift+Enter = new line""",
})
i18n.install()


def main():
    state = None
    while True:
        app = ArmDesignApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
