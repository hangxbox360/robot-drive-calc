"""
comm_range.py — เมนู "ระยะสูงสุด" ในหน้าระบบสื่อสาร (แบบย่อ ใช้สูตรเดียวกับหน้าออกแบบลิงก์วิทยุ link_design.py)
"""
import i18n
import link_design as ld
import sim_common as sc
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from sim_common import Inp, L, View, menu, BLUE, GREEN, RED, GREY

MENUS = []


def km(m):
    return f"{m / 1000:.2f} km" if m >= 1000 else f"{m:.0f} m"


@menu(MENUS, "range", "คำนวณระยะสูงสุด (ใกล้พื้น + ความโค้งโลก)", "", inputs=[
    Inp("svc", "ชนิดสัญญาณ", 2, 0, len(ld.SERVICES) - 1, 1, choices=[s[0] for s in ld.SERVICES]),
    Inp("band", "ความถี่", 2, 0, len(ld.BANDS) - 1, 1, choices=[b[0] for b in ld.BANDS]),
    Inp("ptx", "กำลังส่ง (dBm)", 27, 0, 40, 1), Inp("gain", "Gain เสารวมสองฝั่ง (dBi)", 7, -5, 50, 1),
    Inp("h1", "เสา OCU สูง (m)", 2.0, 0.1, 50, 0.5), Inp("h2", "เสาหุ่นยนต์สูง (m)", 0.8, 0.1, 120, 0.1),
    Inp("area", "สภาพพื้นที่", 1, 0, len(ld.AREAS) - 1, 1, choices=[a[0] for a in ld.AREAS]),
    Inp("rel", "ความเชื่อถือได้ (%)", 90, 50, 99, 1)])
def menu_range(v):
    """ระยะไกลสุดที่ใช้งานได้ตามความเชื่อถือได้ที่เลือก และระยะของย่านอื่นด้วยอุปกรณ์เดียวกัน"""
    def leg(band):
        return ld.Leg(ld.LinkDesign(p_rob=v["ptx"], g_rob=v["gain"], g_ocu=0.0, c_ocu=0.0, c_rob=0.0, h_ocu=v["h1"], h_rob=v["h2"],
                                    band_v=band, svc_v=int(v["svc"]), area=int(v["area"]), rel=float(v["rel"])), "v")
    me = leg(int(v["band"]))
    r = me.max_range()
    if me.fits:
        lines = [(L(f"ระยะสูงสุด {km(r)}", f"Maximum range {km(r)}"), "h"),
                 L(f"ความไวเครื่องรับ {me.sens:.1f} dBm", f"Receiver sensitivity {me.sens:.1f} dBm"),
                 L(f"เผื่อเงา {me.shadow:.1f} dB + เผื่อวูบ {me.d.fade:g} dB", f"Margins: shadowing {me.shadow:.1f} dB + fading {me.d.fade:g} dB"),
                 L(f"การสูญเสียที่ยอมได้ {me.mapl:.1f} dB", f"Allowed path loss {me.mapl:.1f} dB")]
    else:
        lines = [("ช่องสัญญาณนี้กว้างกว่าย่านที่เลือก ใช้ไม่ได้", "bad")]
    others = [(b[0], leg(i)) for i, b in enumerate(ld.BANDS)]
    lines.append(("อุปกรณ์เดียวกัน ย่านอื่น", "h"))
    lines += [(f"  {i18n.tr(n):12s} " + (km(x.max_range()) if x.fits else "—"), "ok" if x.fits and x.max_range() >= r else "") for n, x in others]
    lines.append("คำนวณสองขาพร้อมกัน ป่า เนิน และตารางเปรียบเทียบ → หน้าออกแบบลิงก์วิทยุ")

    def draw(cv, W, H, k):
        far = max(1.5 * r, 50.0)
        xs = [far * (i + 0.5) / 120 for i in range(120)]
        need = me.sens + me.shadow + me.d.fade
        lo = 10 * int((need - 30) // 10)
        sc.plot(cv, 80, 70, W - 160, H - 180, [([(x, me.rx(x)) for x in xs if lo < me.rx(x) < lo + 110], BLUE, L("กำลังที่รับได้", "Received"))],
                (0, far), (lo, lo + 110), L("ระยะ (m)", "Distance (m)"), "dBm", k,
                marks=[(r, need, RED, km(r))] if r > 0 else [],
                hlines=[(need, GREEN, L("ต้องการอย่างน้อย", "Minimum needed")), (me.sens, GREY, L("ความไวเครื่องรับ", "Sensitivity"))])
    return View(lines, draw, 1.5)


i18n.add({
    "คำนวณระยะสูงสุด (ใกล้พื้น + ความโค้งโลก)": "Maximum range calculator (near ground + earth curvature)",
    "ชนิดสัญญาณ": "Signal type", "Gain เสารวมสองฝั่ง (dBi)": "Total antenna gain, both ends (dBi)",
    "ช่องสัญญาณนี้กว้างกว่าย่านที่เลือก ใช้ไม่ได้": "This channel is wider than the chosen band and cannot be used",
    "อุปกรณ์เดียวกัน ย่านอื่น": "Same equipment, other bands",
    "คำนวณสองขาพร้อมกัน ป่า เนิน และตารางเปรียบเทียบ → หน้าออกแบบลิงก์วิทยุ":
        "Both directions, forest, ridges and comparison tables → Radio link design page",
})
