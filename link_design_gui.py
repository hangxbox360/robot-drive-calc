"""
link_design_gui.py — หน้าออกแบบลิงก์วิทยุ: ระยะสูงสุด · เส้นทางคลื่นและพื้นที่ครอบคลุม · งบลิงก์ทีละขั้น · ตารางเปรียบเทียบ

แต่ละภาพเป็นฟังก์ชัน draw_*(cv, plan, W, H) · สูตรทั้งหมดอยู่ใน link_design.py
"""
import math
import tkinter as tk
from tkinter import ttk

import compare_view
import design_form
import i18n
import link_design as ld
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from arm_design_gui import FONT_B, FONT_S, GREEN, RED, GREY, BLUE, ORANGE, DARK, FigureTab, axes
from comm_signal import fresnel_radius
from i18n import tr
from sim_common import L

COLOR = {"c": "#0072BD", "v": "#D95319"}


def dist(m):
    """ระยะที่อ่านง่าย: m หรือ km"""
    if m >= ld.D_MAX:
        return L(f"เกิน {ld.D_MAX / 1000:g} km", f"over {ld.D_MAX / 1000:g} km")
    return f"{m / 1000:.2f} km" if m >= 1000 else f"{m:.0f} m"


def headline(p):
    """(ข้อความสรุป, สี)"""
    col = GREEN if p.ok else RED
    text = L(f"ระยะใช้งานสูงสุด {dist(p.range)}  จำกัดโดยขา{p.limit.name}",
             f"Maximum range {dist(p.range)}  limited by {tr(p.limit.name).lower()}")
    sub = L(f"ควบคุม {dist(p.ranges[0])} · ภาพ {dist(p.ranges[1])} · ใช้ได้ {p.d.rel:g}% ของตำแหน่งที่ขอบระยะ · ต้องการ {dist(p.d.d_req)}",
            f"Control {dist(p.ranges[0])} · Video {dist(p.ranges[1])} · works at {p.d.rel:g}% of positions at the edge · need {dist(p.d.d_req)}")
    return text, sub + ("" if p.ok else "  ✘ " + tr(" · ".join(p.why))), col


def over_text(p):
    """คำเตือนเมื่อ EIRP เกินเพดาน กสทช. พร้อมระยะเมื่อลดกำลังส่งให้ถูกเกณฑ์ ("" = ไม่เกิน)"""
    if not p.over:
        return ""
    r = dist(p.legal().range)
    return L("⚠ EIRP เกินเพดาน: " + ", ".join(f"{g.name} {g.over:g} dB" for g in p.over) + f" · ส่งตามเพดานได้ระยะ {r} (ส่งแรงกว่านี้ต้องมีใบอนุญาต)",
             "⚠ EIRP above the limit: " + ", ".join(f"{tr(g.name)} {g.over:g} dB" for g in p.over) + f" · at the limit the range is {r} (more power needs a licence)")


def draw_range(cv, p, W, H):
    """กำลังรับเทียบระยะของสองขา + แท่งบอกว่าปรับอะไรแล้วไปได้ไกลขึ้น"""
    text, sub, col = headline(p)
    cv.create_text(16, 8, anchor="nw", text=text, font=("Leelawadee UI", 17, "bold"), fill=col)
    cv.create_text(16, 42, anchor="nw", text=sub, font=FONT_S, fill=DARK, width=W - 32)
    cv.create_text(16, 62, anchor="nw", text=over_text(p), font=FONT_B, fill=ORANGE, width=W - 32)
    right = 400
    w, h = W - right - 110, H - 160
    far = min(ld.D_MAX, max(1.35 * max(p.ranges), 1.2 * p.d.d_req, 20))
    xs = [far * (k + 0.5) / 160 for k in range(160)]
    lines = [{"x": xs, "y": [leg.rx(x) for x in xs], "color": COLOR[leg.kind]} for leg in p.legs]
    need = [(leg.sens + leg.shadow + p.d.fade, COLOR[leg.kind],
             L(f"{leg.name} ต้องการ", f"{tr(leg.name)} needs")) for leg in p.legs]
    lo = min(v for v, *_r in need) - 25
    X, Y = axes(cv, 74, 112, w, h - 16, lines, L("กำลังที่รับได้เฉลี่ย เทียบระยะ", "Average received power vs distance"),
                L("ระยะจาก OCU (m)", "Distance from the OCU (m)"), "dBm", ("ควบคุม", "ภาพ"), hlines=need,
                vlines=[(p.d.d_req, GREY, L("ที่ต้องการ", "Required"))] if p.d.d_req < far else (), xr=(0, far),
                yr=(10 * math.floor(lo / 10), 10 * math.floor(lo / 10) + 120))
    for leg, r, (v, c, _n) in zip(p.legs, p.ranges, need):
        if 0 < r < far:
            cv.create_oval(X(r) - 6, Y(v) - 6, X(r) + 6, Y(v) + 6, fill=c, outline="white", width=2)
            cv.create_text(X(r), Y(v) + 10, anchor="n", text=dist(r), font=FONT_B, fill=c)
    x0 = W - right + 10
    bars(cv, x0, 112, right - 30, L("ปรับอะไรแล้วไปได้ไกลขึ้น", "What extends the range most"),
         [(tr(n) + (" ⚠" if over else ""), r, GREY if r <= p.range * 1.02 else ORANGE if over else GREEN)
          for n, r, over in ld.improvements(p.d)], p.range)
    cv.create_text(x0, 112 + 30 * len(ld.improvements(p.d)) + 18, anchor="nw", font=FONT_S, fill=ORANGE,
                   text=L("⚠ = EIRP เกินเพดาน กสทช.", "⚠ = EIRP above the NBTC limit"))
    y = 112 + 30 * len(ld.improvements(p.d)) + 76
    bars(cv, x0, y, right - 30, L("ระยะเทียบความเชื่อถือได้ที่ต้องการ", "Range vs required reliability"),
         [(f"{r}%", m, BLUE) for r, m in ld.reliability_ranges(p.d)], p.range)


def bars(cv, x0, y0, w, title, items, now):
    """กราฟแท่งแนวนอน มีเส้นบอกค่าปัจจุบัน"""
    top = max([v for _n, v, _c in items] + [now, 1.0])
    cv.create_text(x0, y0 - 6, anchor="sw", text=title, font=FONT_B, fill=DARK)
    wide = w - 78
    for i, (name, v, col) in enumerate(items):
        y = y0 + 4 + 30 * i
        cv.create_text(x0, y, anchor="nw", text=tr(name), font=FONT_S, fill=DARK)
        cv.create_rectangle(x0, y + 17, x0 + max(2, wide * v / top), y + 25, fill=col, outline="")
        cv.create_text(x0 + w, y + 21, anchor="e", text=dist(v), font=FONT_B, fill=DARK)
    xn = x0 + wide * now / top
    for i in range(len(items)):
        cv.create_line(xn, y0 + 17 + 30 * i, xn, y0 + 33 + 30 * i, fill=RED, width=2)
    cv.create_text(xn, y0 + 30 * len(items) + 1, anchor="n", text=L("ปัจจุบัน", "now"), font=FONT_S, fill=RED)


def chance_color(c, need):
    """โอกาสใช้งานได้ → สี: ครบตามต้องการ = เขียว, ครึ่งหนึ่ง = เหลือง, น้อย = แดง"""
    if c >= need:
        return "#2da44e"
    stops = ((0.0, (110, 20, 30)), (0.25, (207, 60, 46)), (0.5, (240, 170, 40)), (1.0, (190, 215, 80)))
    for (a, ca), (b, cb) in zip(stops, stops[1:]):
        if c <= b:
            t = (c - a) / (b - a)
            return "#%02x%02x%02x" % tuple(round(x + (y - x) * t) for x, y in zip(ca, cb))
    return "#bed750"


def draw_path(cv, p, W, H):
    """บน: หน้าตัดเส้นทาง (ความโค้งโลก Fresnel เนินบัง) · ล่าง: แผนที่โอกาสใช้งานได้รอบ OCU"""
    draw_profile(cv, p, 74, 46, W - 110, H * 0.34)
    draw_coverage(cv, p, 40, H * 0.34 + 112, W - 60, H - H * 0.34 - 136)


def draw_profile(cv, p, x0, y0, w, h):
    """เส้นสายตาระหว่างเสา ที่ระยะที่ต้องการ พร้อม Fresnel zone ของขาที่จำกัดระยะ"""
    d, D, leg = p.d, p.d.d_req, p.limit
    bulge = lambda x: x * (D - x) / (2 * ld.AE * 1000)
    line = lambda x: d.h_ocu + (d.h_rob - d.h_ocu) * x / D
    xs = [D * k / 80 for k in range(81)]
    r = [0.6 * fresnel_radius(max(x, 1e-6), max(D - x, 1e-6), leg.f) for x in xs]
    ridge = d.ridge_h > 0 and d.ridge_d < D
    hi = max([line(x) + q for x, q in zip(xs, r)] + [d.ridge_h + bulge(d.ridge_d) if ridge else 0]) * 1.15
    lo = min(0.0, min(line(x) - q for x, q in zip(xs, r))) * 1.1
    ground = [bulge(x) for x in xs]
    X, Y = axes(cv, x0, y0, w, h, [{"x": xs, "y": ground, "color": "#8b6b3f"}, {"x": [0, D], "y": [d.h_ocu, d.h_rob], "color": BLUE}],
                L(f"หน้าตัดเส้นทางที่ {dist(D)} และ 60% ของ Fresnel zone ({leg.band[0]})",
                  f"Path profile at {dist(D)} with 60% of the Fresnel zone ({tr(leg.band[0])})"),
                L("ระยะจาก OCU (m)", "Distance from the OCU (m)"), "m", xr=(0, D), yr=(lo, hi))
    zone = [(X(x), Y(line(x) + q)) for x, q in zip(xs, r)] + [(X(x), Y(line(x) - q)) for x, q in reversed(list(zip(xs, r)))]
    cv.create_polygon(*[c for q in zone for c in q], fill="", outline=BLUE, dash=(4, 3))
    earth = [(X(0), y0 + h)] + [(X(x), Y(g)) for x, g in zip(xs, ground)] + [(X(D), y0 + h)]
    cv.create_polygon(*[c for q in earth for c in q], fill="#b08d57", outline="")
    if ridge:
        a, half = d.ridge_d, D * 0.03
        cv.create_polygon(X(max(0, a - half)), Y(bulge(a)), X(a), Y(bulge(a) + d.ridge_h), X(min(D, a + half)), Y(bulge(a)), fill="#6e7781")
    for x, top, name in ((0, d.h_ocu, "OCU"), (D, d.h_rob, L("หุ่นยนต์", "Robot"))):
        cv.create_line(X(x), Y(0), X(x), Y(top), fill=DARK, width=4)
        cv.create_text(X(x) + (8 if x == 0 else -8), Y(top) - 4, anchor="sw" if x == 0 else "se", text=f"{name} {top:g} m", font=FONT_B, fill=DARK)
    low = min(line(x) - q - g for x, q, g in zip(xs, r, ground))
    cv.create_text(x0 + w / 2, y0 + h + 38, anchor="n", font=FONT_S, fill=ORANGE if low < 0 else GREEN, text=L(
        f"ขอบฟ้าวิทยุ {dist(ld.horizon_m(d.h_ocu, d.h_rob))} · " + ("พื้นดินล้ำเข้า Fresnel zone: ยกเสาจะช่วย" if low < 0 else "Fresnel zone โล่ง"),
        f"Radio horizon {dist(ld.horizon_m(d.h_ocu, d.h_rob))} · " + ("the ground cuts into the Fresnel zone: raise the antennas" if low < 0
                                                                   else "the Fresnel zone is clear")))


def draw_coverage(cv, p, x0, y0, w, h):
    """แผนที่วงกลมรอบ OCU: สี = โอกาสที่ทั้งควบคุมและภาพใช้ได้ (เนินบังเฉพาะด้านขวา)"""
    from dataclasses import replace
    R = min(h / 2, w * 0.22)
    cx, cy = x0 + R + 20, y0 + h / 2
    far = min(ld.D_MAX, max(1.5 * p.range, 1.15 * p.d.d_req, 20))
    need = p.d.rel / 100
    flat = p if not p.d.ridge_h else ld.Plan(replace(p.d, ridge_h=0.0))

    def chance(q, m):
        return min(leg.chance(m) if leg.fits else 0.0 for leg in q.legs)
    n = 44
    for k in range(n, 0, -1):
        rr, m = R * k / n, far * (k - 0.5) / n
        c = chance_color(chance(flat, m) + 1e-9, need)
        cv.create_oval(cx - rr, cy - rr, cx + rr, cy + rr, fill=c, outline="")
    if p.d.ridge_h:
        for k in range(n, 0, -1):
            rr, m = R * k / n, far * (k - 0.5) / n
            c = chance_color(chance(p, m) + 1e-9, need)
            cv.create_arc(cx - rr, cy - rr, cx + rr, cy + rr, start=-35, extent=70, fill=c, outline="")
        q = R * p.d.ridge_d / far
        if q < R:
            cv.create_arc(cx - q, cy - q, cx + q, cy + q, start=-35, extent=70, style="arc", outline=DARK, width=4)
    for m, col, name in ((p.range, "white", L("สูงสุด", "max")), (p.d.d_req, "#24292f", L("ต้องการ", "need"))):
        q = R * m / far
        if 4 < q <= R:
            cv.create_oval(cx - q, cy - q, cx + q, cy + q, outline=col, width=2, dash=(5, 3))
            cv.create_text(cx, cy - q + 2, anchor="n", text=f"{name} {dist(m)}", font=FONT_B, fill=col)
    cv.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill="white", outline=DARK, width=2)
    cv.create_text(cx, cy + 8, anchor="n", text="OCU", font=FONT_B, fill="white")
    x = cx + R + 50
    cv.create_text(x, y0, anchor="nw", font=FONT_B, fill=DARK,
                   text=L("โอกาสที่ใช้งานได้ทั้งควบคุมและภาพ", "Chance that both control and video work"))
    for i, (c, name) in enumerate(((need, L(f"≥ {p.d.rel:g}% ตามที่ต้องการ", f"≥ {p.d.rel:g}% as required")), (0.75, "75%"), (0.5, "50%"),
                                   (0.25, "25%"), (0.02, "< 5%"))):
        yy = y0 + 28 + 22 * i
        cv.create_rectangle(x, yy, x + 26, yy + 16, fill=chance_color(min(c, need if i == 0 else need - 1e-6), need), outline=DARK)
        cv.create_text(x + 34, yy + 8, anchor="w", text=name, font=FONT_S, fill=DARK)
    if p.d.ridge_h and p.range < flat.range * 0.98:
        cv.create_text(x, y0 + 150, anchor="nw", width=max(160, x0 + w - x), font=FONT_S, fill=ORANGE, text=L(
            f"ทิศที่มีเนิน (ด้านขวา) สัญญาณไม่ถึงเกณฑ์ตั้งแต่ {dist(p.range)} · ทิศอื่นใช้ได้ถึง {dist(flat.range)}",
            f"Toward the ridge (right side) the signal falls below the requirement from {dist(p.range)} · other directions reach {dist(flat.range)}"))
        return
    cover = ld.area_coverage(p.limit, p.range)
    cv.create_text(x, y0 + 150, anchor="nw", width=max(160, x0 + w - x), font=FONT_S, fill=DARK, text=L(
        f"ในวงรัศมี {dist(p.range)} ใช้งานได้ประมาณ {100 * cover:.0f}% ของพื้นที่ (สูตร Jakes) ส่วนที่ขอบวงใช้ได้ {p.d.rel:g}%",
        f"Inside {dist(p.range)}, about {100 * cover:.0f}% of the area works (Jakes formula); at the edge it is {p.d.rel:g}%"))


def result_lines(p):
    """งบลิงก์ทีละขั้นของสองขา ที่ระยะที่ต้องการ"""
    d = p.d
    out = [(headline(p)[0], "ok" if p.ok else "bad"), (headline(p)[1], ""), (over_text(p), "bad"), ("", "")]
    for leg, r, m in zip(p.legs, p.ranges, p.margins):
        bw, snr, rate = leg.svc[1:]
        way = L("OCU → หุ่นยนต์", "OCU → robot") if leg.kind == "c" else L("หุ่นยนต์ → OCU", "robot → OCU")
        out += [(f"{tr(leg.name)}: {way}   {tr(leg.band[0])} · {tr(leg.svc[0])}", "h"),
                (f"  EIRP = {leg.p:g} dBm + G − L = {leg.eirp:.1f} dBm ({10 ** (leg.eirp / 10):,.0f} mW)" + L(" · เพดาน ", " · limit ")
                 + f"{leg.band[3]:g} dBm ({10 ** (leg.band[3] / 10):,.0f} mW)", "bad" if leg.over else ""),
                (L(f"  ความไว = −174 + 10log({bw * 1e6:,.0f}) + NF {d.nf:g} + SNR {snr:g} + รบกวน {d.rise:g} = {leg.sens:.1f} dBm",
                   f"  Sensitivity = −174 + 10log({bw * 1e6:,.0f}) + NF {d.nf:g} + SNR {snr:g} + interference {d.rise:g} = {leg.sens:.1f} dBm"), ""),
                (L(f"  เผื่อเงา = Q⁻¹({100 - d.rel:g}%) × σ {leg.sigma:g} = {leg.shadow:.1f} dB · เผื่อวูบ {d.fade:g} dB",
                   f"  Shadowing margin = Q⁻¹({100 - d.rel:g}%) × σ {leg.sigma:g} = {leg.shadow:.1f} dB · fading {d.fade:g} dB"), ""),
                (L(f"  การสูญเสียที่ยอมได้ = {leg.eirp:.1f} + {leg.g_rx:.1f} − ({leg.sens:.1f}) − {leg.shadow:.1f} − {d.fade:g} = {leg.mapl:.1f} dB",
                   f"  Allowed path loss = {leg.eirp:.1f} + {leg.g_rx:.1f} − ({leg.sens:.1f}) − {leg.shadow:.1f} − {d.fade:g} = {leg.mapl:.1f} dB"), "b"),
                (L(f"  การสูญเสียที่ {dist(d.d_req)}:", f"  Path loss at {dist(d.d_req)}:"), "")]
        out += [(f"    {v:7.1f} dB  {tr(n)}", "") for n, v in ld.loss_parts(d, d.d_req, leg.f, d.h_ocu, d.h_rob) if v > 0.005]
        out += [(f"    {leg.loss(d.d_req):7.1f} dB  " + L("รวม", "Total"), "b"),
                (L(f"  เหลือ {m:+.1f} dB → ระยะสูงสุด {dist(r)} · อัตราข้อมูล {rate:,.0f} kbps",
                   f"  Margin {m:+.1f} dB → maximum range {dist(r)} · data rate {rate:,.0f} kbps"), "ok" if m >= 0 and leg.fits else "bad"), ("", "")]
    return out + [
        ("ค่าทั่วไปของพื้นที่ใช้ประมาณขั้นวางแผนเท่านั้น ต้องเดินวัดสัญญาณจริงก่อนใช้งาน และตั้ง Fail-safe เสมอ", "dim"),
        ("เพดาน EIRP: ประกาศ กสทช. ฉบับที่ 2 (ราชกิจจานุเบกษา 28 เม.ย. 2566) ตรวจฉบับล่าสุดก่อนส่งสัญญาณ", "dim")]


class LinkDesignApp(design_form.DesignForm):
    MOD = ld

    def __init__(self, state=None):
        super().__init__()
        st = state or {}
        self.title(f"ออกแบบลิงก์วิทยุ   {WM}")
        self.geometry("1400x780")
        self.init_form(st.get("fields"), ld.LinkDesign())
        self.tabs = ttk.Notebook(self)
        self.tabs.pack(side="left", fill="both", expand=True, padx=(0, 6), pady=6)
        self.out = tk.Text(self.tabs, wrap="none", font=("Consolas", 11), relief="flat", padx=14, pady=10)
        for tag, color in (("ok", GREEN), ("bad", RED), ("h", BLUE), ("dim", GREY), ("b", DARK)):
            self.out.tag_configure(tag, foreground=color)
        self.out.tag_configure("h", font=("Leelawadee UI", 11, "bold"))
        self.out.tag_configure("b", font=("Consolas", 11, "bold"))
        self.compare = compare_view.CompareTab(self.tabs, self.current, self.apply_row, st.get("saved"), module=ld)
        self.views = [(FigureTab(self.tabs, self.analysis, draw_range), "ระยะสูงสุด"),
                      (FigureTab(self.tabs, self.analysis, draw_path), "เส้นทางและพื้นที่ครอบคลุม"), (self.out, "งบลิงก์ทีละขั้น"),
                      (self.compare, "ตารางเปรียบเทียบ")]
        for w, text in self.views:
            self.tabs.add(w, text=text)
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: self.refresh_tab())
        self.tabs.select(st.get("tab", 0))
        self.recalc()

    def solve(self, d):
        return ld.plan(d)

    def refresh_tab(self):
        w = self.views[self.tabs.index("current")][0]
        if w is self.out:
            self.show_text(self.out, result_lines(self.analysis()))
        else:
            self.design()                        # แสดง/ล้างข้อความกรอกผิด
            w.refresh()

    def export_state(self):
        return {"fields": self.current()[1], "saved": self.compare.saved, "tab": self.tabs.index("current")}


i18n.add({
    "ออกแบบลิงก์วิทยุ": "Radio link design", "ระยะสูงสุด": "Maximum range", "เส้นทางและพื้นที่ครอบคลุม": "Path and coverage",
    "งบลิงก์ทีละขั้น": "Link budget steps",
    "ค่าทั่วไปของพื้นที่ใช้ประมาณขั้นวางแผนเท่านั้น ต้องเดินวัดสัญญาณจริงก่อนใช้งาน และตั้ง Fail-safe เสมอ":
        "Typical area values are for planning only. Walk-test the real signal before use and always set a fail-safe",
    "เพดาน EIRP: ประกาศ กสทช. ฉบับที่ 2 (ราชกิจจานุเบกษา 28 เม.ย. 2566) ตรวจฉบับล่าสุดก่อนส่งสัญญาณ":
        "EIRP limits: NBTC notice No. 2 (Royal Gazette, 28 April 2023). Check the latest version before transmitting",
})
i18n.install()


def main():
    state = None
    while True:
        app = LinkDesignApp(state)
        app.mainloop()
        if not app.restart:
            break
        state = app.restart


if __name__ == "__main__":
    main()
