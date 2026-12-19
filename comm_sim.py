"""
comm_sim.py — แบบจำลองระบบสื่อสารไร้สายของหุ่นยนต์ (สไลด์หลักสูตร หน้า 46–61
"ระบบสื่อสารของหุ่นยนต์" และ "การควบคุมและทดสอบการทำงานแบบไร้สาย")

เมนู (แต่ละเมนู = ฟังก์ชันเดียว อยู่ใต้ @menu):
  FSPL · 2.4 เทียบ 5.8 GHz · เสาอากาศ (Gain / Beamwidth / Polarization) · Link budget → RSSI / SNR
  · คุณภาพลิงก์ (Packet loss / Latency / Throughput) · Repeater · ขับหุ่นยนต์ออกห่าง OCU + Fail-safe (ฉากสด)

สูตรหลัก
  FSPL (dB) = 20 log10(d_km) + 20 log10(f_MHz) + 32.44
  Path loss ภาคสนาม = FSPL(1 m) + 10 · n · log10(d) + สิ่งกีดขวาง      (n = 2 ที่โล่ง, 2.7–3.5 ภาคพื้น)
  RSSI = Ptx + Gtx + Grx − สายนำสัญญาณ − Path loss          SNR = RSSI − Noise floor
หมายเหตุ: ค่าการลดทอนของสิ่งกีดขวาง อัตราสูญหาย และอัตรารับส่ง เป็นแบบจำลองโดยประมาณเพื่อการเรียนรู้
เมนูเพิ่มเติม (วิธีคำนวณอื่นและจำลองรูปสัญญาณ) อยู่ใน comm_signal.py
รัน:  python comm_sim.py
"""
import math
import random
import sys

import i18n
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, YELLOW, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")

BANDS = [433.0, 915.0, 2437.0, 5800.0]            # MHz (433 / 920 ย่านตามประกาศ กสทช.)
BAND_NAMES = ["433 MHz", "915 MHz", "2.4 GHz", "5.8 GHz"]
# เสาอากาศ: (ชื่อ, Gain dBi, Beamwidth องศา)
ANTENNAS = [("Omni 2 dBi (ยาง)", 2.0, 360), ("Omni 5 dBi", 5.0, 360), ("Sector 14 dBi", 14.0, 90),
            ("Panel 18 dBi", 18.0, 30), ("Dish 24 dBi", 24.0, 10)]
# สิ่งกีดขวาง: (ชื่อ, ลดทอนที่ 2.4 GHz (dB))  — ความถี่สูงขึ้นลดทอนมากขึ้น
OBSTACLES = [("ไม่มี (มองเห็นกัน LOS)", 0.0), ("กระจก / คน", 3.0), ("ต้นไม้ / พุ่มไม้", 8.0),
             ("ผนังอิฐ", 10.0), ("ผนังคอนกรีต", 15.0), ("โลหะ / รถ", 26.0)]
# ระดับ RSSI (หน้า 59) และ Noise floor (หน้า 60)
RSSI_LEVELS = [(-40, "สัญญาณแรงมาก", GREEN), (-60, "สัญญาณค่อนข้างแรง", GREEN), (-70, "สัญญาณระดับปานกลาง", YELLOW),
               (-80, "สัญญาณค่อนข้างอ่อน", ORANGE), (-90, "สัญญาณอ่อนมาก", RED)]
NOISE_LEVELS = [(-100, "Noise ต่ำมาก"), (-95, "Noise ต่ำ"), (-90, "Noise ค่อนข้างต่ำ"), (-80, "Noise สูงขึ้น"),
                (-70, "Noise สูง")]
# อัตราข้อมูลตาม SNR (คล้าย 802.11n 20 MHz 1 สตรีม): (SNR ต่ำสุด dB, Mbps)
MCS = [(5, 6.5), (8, 13.0), (11, 19.5), (14, 26.0), (17, 39.0), (20, 52.0), (23, 58.5), (26, 65.0)]
SENS = -90.0                                       # ความไวเครื่องรับ (dBm)


# ======================================================================== การคำนวณ (ไม่มี UI)
def fspl_db(d_m, f_mhz):
    """Free-Space Path Loss (dB) = 20 log10(d_km) + 20 log10(f_MHz) + 32.44"""
    d_km = max(d_m, 0.01) / 1000.0
    return 20 * math.log10(d_km) + 20 * math.log10(f_mhz) + 32.44


def band_gap_db(f1, f2):
    """ระยะเท่ากัน ความถี่ f2 สูญเสียมากกว่า f1 = 20 log10(f2 / f1) dB"""
    return 20 * math.log10(f2 / f1)


def path_loss_db(d_m, f_mhz, n=2.0):
    """Log-distance path loss: FSPL ที่ 1 m + 10 n log10(d) (n = 2 คือที่โล่งเท่ากับ FSPL)"""
    return fspl_db(1.0, f_mhz) + 10 * n * math.log10(max(d_m, 1.0))


def obstacle_db(base_24, f_mhz):
    """ลดทอนของสิ่งกีดขวางที่ความถี่ f (เทียบจากค่าที่ 2.4 GHz · ความถี่สูงทะลุได้น้อยกว่า)"""
    return base_24 * math.sqrt(f_mhz / 2437.0)


def beam_gain_dbi(az_deg, el_deg=60.0):
    """Gain โดยประมาณจากมุมกว้างลำคลื่น: G ≈ 10 log10(41253 / (θaz × θel))"""
    return 10 * math.log10(41253.0 / (az_deg * el_deg))


def pattern_db(off_deg, beam_deg):
    """การลดลงของ Gain เมื่อหุ่นยนต์อยู่นอกแนวลำคลื่น (−12 (θ/θ3dB)², ต่ำสุด −25 dB)"""
    if beam_deg >= 360:
        return 0.0
    off = abs((off_deg + 180) % 360 - 180)
    return max(-25.0, -12.0 * (off / beam_deg) ** 2)


def polarization_db(angle_deg):
    """เสาอากาศเอียงต่างกัน θ: ลดทอน = −20 log10(|cos θ|) (90° = ไขว้กัน ≈ ไม่รับเลย จำกัด 30 dB)"""
    c = abs(math.cos(math.radians(angle_deg)))
    return min(30.0, -20 * math.log10(max(c, 1e-3)))


def rssi_dbm(ptx, gtx, grx, loss_db, cable_db=0.0):
    """RSSI (dBm) = Ptx + Gtx + Grx − สายนำสัญญาณ − การสูญเสียทางเดินคลื่น"""
    return ptx + gtx + grx - cable_db - loss_db


def snr_db(rssi, noise):
    """SNR (dB) = RSSI − Noise floor"""
    return rssi - noise


def rssi_level(rssi):
    """แปล RSSI เป็นคำ (ตามสไลด์หน้า 59)"""
    for lim, name, col in RSSI_LEVELS:
        if rssi >= lim:
            return name, col
    return "สัญญาณขาด", RED


def noise_level(noise):
    for lim, name in NOISE_LEVELS:
        if noise <= lim:
            return name
    return "Noise สูงมาก"


def packet_loss(snr):
    """อัตราแพ็กเก็ตสูญหาย (0…1) ตาม SNR — แบบจำลองโค้ง S: 50% ที่ SNR 6 dB"""
    return 1.0 / (1.0 + math.exp((snr - 6.0) / 1.3))


def phy_rate(snr, width_mhz=20):
    """อัตราข้อมูลทางกายภาพ (Mbps) ที่ SNR นั้น — ช่องกว้าง 40 MHz ได้ประมาณสองเท่า"""
    r = 0.0
    for need, mbps in MCS:
        if snr >= need:
            r = mbps
    return r * width_mhz / 20


def throughput(snr, width_mhz=20):
    """อัตรารับส่งจริง ≈ อัตราทางกายภาพ × 0.6 (โปรโตคอล) × (1 − packet loss)"""
    return phy_rate(snr, width_mhz) * 0.6 * (1 - packet_loss(snr))


def latency_ms(snr, hops=1, base=4.0, per_hop=3.0):
    """เวลาแฝงเฉลี่ย: พื้นฐาน + ต่อ hop × จำนวนส่งซ้ำที่คาดไว้ 1 / (1 − loss)"""
    p = min(packet_loss(snr), 0.95)
    return (base + per_hop * hops) / (1 - p)


def max_range_m(ptx, gtx, grx, f_mhz, n=2.0, sens=SENS, extra_db=0.0):
    """ระยะไกลสุดที่ RSSI ยังสูงกว่าความไวเครื่องรับ (แก้สมการ path loss = งบลิงก์)"""
    budget = ptx + gtx + grx - extra_db - sens
    return 10 ** ((budget - fspl_db(1.0, f_mhz)) / (10 * n))


def link(d_m, f_mhz, ptx=20.0, gtx=2.0, grx=2.0, n=2.0, obst_db=0.0, noise=-95.0, cable=1.0):
    """คำนวณลิงก์ครบชุด: คืน dict ของ loss, rssi, snr, packet loss, latency, throughput"""
    loss = path_loss_db(d_m, f_mhz, n) + obst_db
    r = rssi_dbm(ptx, gtx, grx, loss, cable)
    s = snr_db(r, noise)
    return {"loss": loss, "rssi": r, "snr": s, "per": packet_loss(s), "lat": latency_ms(s),
            "tput": throughput(s), "ok": r >= SENS}


def repeater_link(d_total, frac, f_mhz, **kw):
    """ลิงก์ผ่าน Repeater ที่ระยะ frac ของทาง: ลิงก์รวมเท่ากับช่วงที่แย่กว่า · latency เพิ่มหนึ่ง hop"""
    a = link(d_total * frac, f_mhz, **kw)
    b = link(d_total * (1 - frac), f_mhz, **kw)
    worst = a if a["snr"] < b["snr"] else b
    per = 1 - (1 - a["per"]) * (1 - b["per"])
    return {"a": a, "b": b, "snr": worst["snr"], "rssi": worst["rssi"], "per": per,
            "lat": latency_ms(worst["snr"], hops=2) * 1.0, "tput": min(a["tput"], b["tput"]) / 2,
            "ok": a["ok"] and b["ok"]}


# ---------------------------------------------------------------- สิ่งกีดขวางบนแผนที่
def seg_rect_len(p, q, rect):
    """ความยาวส่วนของเส้น p→q ที่อยู่ในสี่เหลี่ยม (x0, y0, x1, y1) — ตัดแบบ Liang–Barsky"""
    x0, y0, x1, y1 = rect
    dx, dy = q[0] - p[0], q[1] - p[1]
    t0, t1 = 0.0, 1.0
    for pp, qq in ((-dx, p[0] - x0), (dx, x1 - p[0]), (-dy, p[1] - y0), (dy, y1 - p[1])):
        if pp == 0:
            if qq < 0:
                return 0.0
        else:
            t = qq / pp
            if pp < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
    return max(0.0, t1 - t0) * math.hypot(dx, dy)


def seg_circle_len(p, q, c, r):
    """ความยาวส่วนของเส้น p→q ที่อยู่ในวงกลม (ใช้กับกลุ่มต้นไม้)"""
    dx, dy = q[0] - p[0], q[1] - p[1]
    fx, fy = p[0] - c[0], p[1] - c[1]
    a = dx * dx + dy * dy
    if a == 0:
        return 0.0
    b = 2 * (fx * dx + fy * dy)
    cc = fx * fx + fy * fy - r * r
    disc = b * b - 4 * a * cc
    if disc <= 0:
        return 0.0
    s = math.sqrt(disc)
    t0, t1 = clamp((-b - s) / (2 * a), 0, 1), clamp((-b + s) / (2 * a), 0, 1)
    return (t1 - t0) * math.sqrt(a)


class Field:
    """แผนที่สนาม: อาคารคอนกรีต (สี่เหลี่ยม) และกลุ่มต้นไม้ (วงกลม) หน่วยเมตร"""
    W, H = 320.0, 200.0
    BUILDINGS = [(70, 40, 100, 75), (150, 120, 190, 160), (210, 30, 245, 70), (120, 0, 135, 25)]
    TREES = [((110, 110), 18), ((250, 130), 22), ((60, 150), 15)]
    WALLS = 2                                  # สัญญาณทะลุอาคารผ่านผนังกี่ชั้น

    def obstacle_db(self, p, q, f_mhz):
        """ลดทอนจากสิ่งกีดขวางบนเส้นตรง p → q: อาคาร = WALLS ผนังคอนกรีต · ต้นไม้ = 0.4 dB/m"""
        loss = 0.0
        for b in self.BUILDINGS:
            if seg_rect_len(p, q, b) > 0.1:
                loss += self.WALLS * obstacle_db(15.0, f_mhz)
        for c, r in self.TREES:
            loss += seg_circle_len(p, q, c, r) * obstacle_db(0.4, f_mhz)
        return loss

    def blocked(self, x, y, pad=1.0):
        if not (0 <= x <= self.W and 0 <= y <= self.H):
            return True
        return any(b[0] - pad <= x <= b[2] + pad and b[1] - pad <= y <= b[3] + pad for b in self.BUILDINGS)


class Failsafe:
    """Fail-safe: ไม่ได้รับคำสั่งเกิน timeout วินาที → หยุดหุ่นยนต์ · กลับมาได้เมื่อสัญญาณกลับและปล่อยอนาล็อก"""

    def __init__(self, timeout=0.5):
        self.timeout, self.since, self.tripped = timeout, 0.0, False

    def update(self, dt, got_packet, neutral):
        if got_packet:
            self.since = 0.0
        else:
            self.since += dt
        if self.since > self.timeout:
            self.tripped = True
        elif self.tripped and got_packet and neutral:
            self.tripped = False
        return not self.tripped


# ======================================================================== เมนู
MENUS = []


@menu(MENUS, "fspl", "Free-Space Path Loss (FSPL)", "54", inputs=[
    Inp("d", "ระยะทาง (m)", 200, 1, 5000, 10), Inp("band", "ความถี่", 2, 0, 3, 1, choices=BAND_NAMES)])
def menu_fspl(v):
    """FSPL = 20 log10(d_km) + 20 log10(f_MHz) + 32.44 — ระยะเพิ่ม 2 เท่า สูญเสียเพิ่ม 6 dB"""
    d, f = v["d"], BANDS[int(v["band"])]
    loss = fspl_db(d, f)
    lines = [("FSPL = 20·log10(d_km) + 20·log10(f_MHz) + 32.44", "h"),
             f"= 20·log10({d / 1000:g}) + 20·log10({f:g}) + 32.44 = {loss:.1f} dB",
             L(f"ระยะ ×2 → +{fspl_db(2 * d, f) - loss:.1f} dB · ความถี่ ×2 → +6.0 dB",
               f"Distance ×2 → +{fspl_db(2 * d, f) - loss:.1f} dB · frequency ×2 → +6.0 dB")]
    for f2, name in zip(BANDS, BAND_NAMES):
        lines.append(f"  {name:8s}: {fspl_db(d, f2):6.1f} dB")
    dmax = max(d * 2, 100)
    series = [([(x, fspl_db(x, f2)) for x in [dmax * i / 80 for i in range(1, 81)]], col, name)
              for f2, name, col in zip(BANDS, BAND_NAMES, (GREY, PURPLE, BLUE, ORANGE))]

    def draw(cv, W, H, k):
        sc.plot(cv, 80, 70, W - 160, H - 180, series, (0, dmax), (40, 130), L("ระยะทาง (m)", "Distance (m)"),
                "FSPL (dB)", k, marks=[(d, loss, RED, f"{loss:.1f} dB")])
    return View(lines, draw, 2.0)


@menu(MENUS, "band", "เปรียบเทียบ 2.4 GHz กับ 5.8 GHz", "50–54", inputs=[
    Inp("ptx", "กำลังส่ง (dBm)", 20, 0, 30, 1), Inp("g", "Gain เสาทั้งสองฝั่ง (dBi)", 2, 0, 24, 1),
    Inp("n", "Path-loss exponent n", 3.0, 2.0, 4.5, 0.1), Inp("noise", "Noise floor (dBm)", -95, -105, -70, 1)])
def menu_band(v):
    """ระยะเท่ากัน 5.8 GHz สูญเสียมากกว่า 2.4 GHz ≈ 7.5 dB (5 GHz ≈ 6.4 dB) แต่ช่องกว้างกว่า/สัญญาณรบกวนน้อยกว่า"""
    kw = dict(ptx=v["ptx"], gtx=v["g"], grx=v["g"], n=v["n"])
    r24, r58 = max_range_m(f_mhz=2437, **kw), max_range_m(f_mhz=5800, **kw)
    lines = [("ระยะเท่ากัน: ความถี่สูงกว่า = สูญเสียมากกว่า", "h"),
             L(f"5.8 เทียบ 2.4 GHz: +{band_gap_db(2437, 5800):.1f} dB · 5 GHz เทียบ 2.4 GHz: +{band_gap_db(2400, 5000):.1f} dB",
               f"5.8 vs 2.4 GHz: +{band_gap_db(2437, 5800):.1f} dB · 5 GHz vs 2.4 GHz: +{band_gap_db(2400, 5000):.1f} dB"),
             L(f"ระยะไกลสุด (RSSI ≥ {SENS:g} dBm): 2.4 GHz ≈ {r24:,.0f} m · 5.8 GHz ≈ {r58:,.0f} m",
               f"Max range (RSSI ≥ {SENS:g} dBm): 2.4 GHz ≈ {r24:,.0f} m · 5.8 GHz ≈ {r58:,.0f} m"),
             "2.4 GHz: ไปได้ไกลกว่า ทะลุสิ่งกีดขวางดีกว่า แต่ช่องน้อยและมีสัญญาณรบกวน (Wi-Fi, Bluetooth) มาก",
             "5.8 GHz: ช่องกว้างกว่า ส่งวิดีโอความละเอียดสูงได้ดี รบกวนน้อย แต่ระยะสั้นกว่าและต้องมองเห็นกัน"]
    dmax = max(r24 * 1.2, 50)
    xs = [dmax * i / 100 for i in range(1, 101)]
    s24 = [(x, snr_db(link(x, 2437, **kw, noise=v["noise"])["rssi"], v["noise"])) for x in xs]
    s58 = [(x, snr_db(link(x, 5800, **kw, noise=v["noise"])["rssi"], v["noise"])) for x in xs]

    def draw(cv, W, H, k):
        sc.plot(cv, 80, 70, W - 160, H - 180, [(s24, BLUE, "2.4 GHz"), (s58, ORANGE, "5.8 GHz")], (0, dmax),
                (-10, 60), L("ระยะทาง (m)", "Distance (m)"), "SNR (dB)", k,
                hlines=[(6, RED, L("SNR 6 dB: สูญหาย 50%", "SNR 6 dB: 50% loss")),
                        (20, GREEN, L("SNR 20 dB: วิดีโอดี", "SNR 20 dB: good video"))])
    return View(lines, draw, 2.0)


@menu(MENUS, "ant", "เสาอากาศ: Gain · Beamwidth · Polarization", "53–54", inputs=[
    Inp("ant", "ชนิดเสา", 3, 0, 4, 1, choices=[a[0] for a in ANTENNAS]),
    Inp("off", "หุ่นยนต์อยู่นอกแนวลำคลื่น (°)", 0, -180, 180, 5),
    Inp("pol", "เสาเอียงต่างกัน (°)", 0, 0, 90, 5)])
def menu_ant(v):
    """Gain สูง = รวมพลังงานไปทิศเดียว ลำคลื่นแคบลง · ถ้าหุ่นยนต์ออกนอกลำคลื่นหรือเสาเอียงไม่ตรงกัน สัญญาณจะลดลง"""
    name, g, beam = ANTENNAS[int(v["ant"])]
    pat = pattern_db(v["off"], beam)
    pol = polarization_db(v["pol"])
    eff = g + pat - pol
    lines = [(tr(name), "h"),
             L(f"Gain {g:g} dBi · ลำคลื่นกว้าง {beam}° · ทิศหุ่นยนต์ {v['off']:+g}° → {pat:+.1f} dB",
               f"Gain {g:g} dBi · beamwidth {beam}° · robot bearing {v['off']:+g}° → {pat:+.1f} dB"),
             L(f"Polarization ต่างกัน {v['pol']:g}° → −{pol:.1f} dB", f"Polarization mismatch {v['pol']:g}° → −{pol:.1f} dB"),
             (L(f"Gain ที่ได้จริง = {eff:+.1f} dBi", f"Effective gain = {eff:+.1f} dBi"), "ok" if eff > 0 else "bad"),
             "Omni: รับได้รอบตัว เหมาะกับหุ่นยนต์ที่เคลื่อนที่ · Panel/Dish: ไกลแต่ต้องหันตามหุ่นยนต์",
             "V/H = แนวการสั่นของสนามไฟฟ้า เสาทั้งสองฝั่งต้องตั้งแนวเดียวกัน · MIMO ใช้หลายเสาช่วย"]

    def draw(cv, W, H, k):
        cx, cy, R = W * 0.36, H * 0.55, min(W * 0.3, H * 0.36)
        for rr in (0.25, 0.5, 0.75, 1.0):
            cv.create_oval(cx - R * rr, cy - R * rr, cx + R * rr, cy + R * rr, outline="#d0d7de")
        cv.create_text(cx, cy - R - 12, text=L("รูปแบบการแผ่คลื่น (มองจากด้านบน)", "Radiation pattern (top view)"),
                       font=FONT_B)
        pts = []
        for a in range(0, 361, 3):
            gg = (g + pattern_db(a, beam) + 25) / (24 + 25)
            rr = R * clamp(gg, 0.02, 1) * k
            pts += [cx + rr * math.cos(math.radians(a)), cy - rr * math.sin(math.radians(a))]
        cv.create_polygon(pts, fill="#ddf4ff", outline=BLUE, width=2)
        a = math.radians(v["off"])
        cv.create_line(cx, cy, cx + R * math.cos(a), cy - R * math.sin(a), fill=ORANGE, width=2, arrow="last")
        cv.create_text(cx + (R + 18) * math.cos(a), cy - (R + 18) * math.sin(a), text="🤖", font=("Segoe UI Emoji", 16))
        cv.create_text(cx, cy, text="OCU", font=FONT_B)
        # Polarization
        px, py = W * 0.8, H * 0.4
        cv.create_text(px, py - 90, text="Polarization", font=FONT_B)
        cv.create_line(px - 40, py - 60, px - 40, py + 60, width=6, fill=BLUE)
        t = math.radians(v["pol"] * k)
        cv.create_line(px + 40 - 60 * math.sin(t), py - 60 * math.cos(t), px + 40 + 60 * math.sin(t),
                       py + 60 * math.cos(t), width=6, fill=ORANGE)
        cv.create_text(px, py + 84, text=f"−{pol:.1f} dB", font=FONT_B, fill=RED if pol > 3 else GREEN)
    return View(lines, draw, 1.2)


@menu(MENUS, "budget", "Link budget → RSSI · SNR", "54–60", inputs=[
    Inp("ptx", "กำลังส่ง (dBm)", 20, 0, 30, 1), Inp("gtx", "Gain เสาฝั่ง OCU (dBi)", 5, 0, 24, 1),
    Inp("grx", "Gain เสาหุ่นยนต์ (dBi)", 2, 0, 24, 1), Inp("cable", "สายนำสัญญาณ (dB)", 2, 0, 10, 0.5),
    Inp("d", "ระยะทาง (m)", 150, 1, 3000, 10), Inp("band", "ความถี่", 2, 0, 3, 1, choices=BAND_NAMES),
    Inp("n", "Path-loss exponent n", 3.0, 2.0, 4.5, 0.1),
    Inp("obst", "สิ่งกีดขวาง", 0, 0, 5, 1, choices=[o[0] for o in OBSTACLES]),
    Inp("noise", "Noise floor (dBm)", -95, -105, -70, 1)])
def menu_budget(v):
    """งบลิงก์: เริ่มจากกำลังส่ง บวก Gain ลบการสูญเสียทีละขั้น จนได้ RSSI แล้วเทียบกับ Noise floor ได้ SNR"""
    f = BANDS[int(v["band"])]
    ob_name, ob24 = OBSTACLES[int(v["obst"])]
    ob = obstacle_db(ob24, f)
    pl = path_loss_db(v["d"], f, v["n"])
    r = rssi_dbm(v["ptx"], v["gtx"], v["grx"], pl + ob, v["cable"])
    s = snr_db(r, v["noise"])
    lvl, col = rssi_level(r)
    steps = [(L("กำลังส่ง", "Tx power"), v["ptx"]), (L("Gain OCU", "OCU gain"), v["gtx"]),
             (L("Gain หุ่นยนต์", "Robot gain"), v["grx"]), (L("สายนำสัญญาณ", "Cables"), -v["cable"]),
             (L("Path loss", "Path loss"), -pl), (tr(ob_name), -ob)]
    lines = [("RSSI = Ptx + Gtx + Grx − สาย − Path loss − สิ่งกีดขวาง", "h")]
    lines += [f"{n:18s} {x:+7.1f} dB" for n, x in steps]
    lines += [(f"RSSI = {r:.1f} dBm → {tr(lvl)}", "ok" if r >= -70 else "bad"),
              f"Noise floor {v['noise']:g} dBm ({tr(noise_level(v['noise']))})",
              (f"SNR = {r:.1f} − ({v['noise']:g}) = {s:.1f} dB", "ok" if s >= 20 else "bad"),
              L(f"Packet loss ≈ {packet_loss(s):.1%} · latency ≈ {latency_ms(s):.0f} ms · "
                f"throughput ≈ {throughput(s):.1f} Mbps",
                f"Packet loss ≈ {packet_loss(s):.1%} · latency ≈ {latency_ms(s):.0f} ms · "
                f"throughput ≈ {throughput(s):.1f} Mbps")]

    def draw(cv, W, H, k):
        x0, y0, h = 90, 80, H - 200
        lo, hi = -130, 50

        def Y(db):
            return y0 + h * (hi - db) / (hi - lo)
        for db in range(lo, hi + 1, 20):
            cv.create_line(x0, Y(db), W - 60, Y(db), fill="#eef1f4")
            cv.create_text(x0 - 6, Y(db), anchor="e", text=f"{db} dBm", font=FONT_S, fill=GREY)
        n = len(steps) + 1
        bw = (W - 60 - x0) / (n + 1)
        level = 0.0
        shown = int(k * (n + 0.999))
        for i, (name, dx) in enumerate(steps):
            if i >= shown:
                break
            x = x0 + 10 + i * bw
            new = level + dx
            cv.create_rectangle(x, Y(max(level, new)), x + bw * 0.7, Y(min(level, new)),
                                fill=GREEN if dx >= 0 else RED, outline="")
            cv.create_text(x + bw * 0.35, Y(min(level, new)) + 12, text=f"{dx:+.0f}", font=FONT_S)
            cv.create_text(x + bw * 0.35, y0 + h + 14, text=name, font=FONT_S, width=bw)
            if i:
                cv.create_line(x - bw * 0.3, Y(level), x, Y(level), dash=(2, 2))
            level = new
        if shown > len(steps):
            x = x0 + 10 + len(steps) * bw
            cv.create_rectangle(x, Y(r), x + bw * 0.7, Y(lo), fill=col, outline="")
            cv.create_text(x + bw * 0.35, Y(r) - 10, text=f"{r:.0f} dBm", font=FONT_B)
            cv.create_text(x + bw * 0.35, y0 + h + 14, text="RSSI", font=FONT_S)
        cv.create_line(x0, Y(v["noise"]), W - 60, Y(v["noise"]), fill=PURPLE, dash=(5, 3), width=2)
        cv.create_text(W - 62, Y(v["noise"]) + (4 if v["noise"] < SENS else -4),
                       anchor="ne" if v["noise"] < SENS else "se", text="Noise floor", font=FONT_S, fill=PURPLE)
        cv.create_line(x0, Y(SENS), W - 60, Y(SENS), fill=RED, dash=(2, 3))
        cv.create_text(W - 62, Y(SENS) + (-4 if v["noise"] < SENS else 4),
                       anchor="se" if v["noise"] < SENS else "ne", text=L("ความไวเครื่องรับ", "Receiver sensitivity"),
                       font=FONT_S, fill=RED)
    return View(lines, draw, 2.5)


@menu(MENUS, "qual", "คุณภาพลิงก์: Packet loss · Latency · Throughput", "55–58", inputs=[
    Inp("snr", "SNR (dB)", 18, -5, 45, 1), Inp("hops", "จำนวน hop (ผ่าน Repeater)", 1, 1, 4, 1),
    Inp("video", "วิดีโอที่ต้องการ (Mbps)", 8, 1, 40, 1), Inp("width", "ความกว้างช่อง", 0, 0, 1, 1,
                                                             choices=["20 MHz", "40 MHz"])])
def menu_qual(v):
    """SNR ต่ำ → แพ็กเก็ตหาย ต้องส่งซ้ำ → ล่าช้าและได้อัตรารับส่งน้อย · วิดีโอกระตุกเมื่ออัตรารับส่งไม่พอ"""
    s, hops, width = v["snr"], int(v["hops"]), 20 if int(v["width"]) == 0 else 40
    per, lat, tp = packet_loss(s), latency_ms(s, hops), throughput(s, width) / hops
    ok = tp >= v["video"]
    lines = [(L(f"SNR {s:g} dB · {hops} hop · ช่อง {width} MHz", f"SNR {s:g} dB · {hops} hop(s) · {width} MHz channel"), "h"),
             f"Packet loss ≈ {per:.1%}", f"Latency ≈ {lat:.0f} ms (Ping)",
             L(f"PHY rate {phy_rate(s, width):g} Mbps → throughput ≈ {tp:.1f} Mbps (iPerf)",
               f"PHY rate {phy_rate(s, width):g} Mbps → throughput ≈ {tp:.1f} Mbps (iPerf)"),
             (L(f"วิดีโอ {v['video']:g} Mbps: {'ลื่น ✔' if ok else 'กระตุก ✘'}",
                f"Video {v['video']:g} Mbps: {'smooth ✔' if ok else 'stutters ✘'}"), "ok" if ok else "bad"),
             "คำสั่งควบคุม (Command) ใช้ข้อมูลน้อยแต่ต้องไม่ล่าช้า · วิดีโอใช้ข้อมูลมาก",
             "TCP ส่งซ้ำจนครบ (ช้าลง) · UDP ไม่ส่งซ้ำ (เร็วแต่ข้อมูลหายได้) — วิดีโอ/คำสั่งมักใช้ UDP"]
    xs = [x / 2 for x in range(-10, 91)]

    def draw(cv, W, H, k):
        h3 = (H - 220) / 3
        sc.plot(cv, 80, 70, W - 160, h3, [([(x, packet_loss(x) * 100) for x in xs], RED, "Packet loss %")],
                (-5, 45), (0, 100), "", "%", k, marks=[(s, per * 100, RED, "")])
        sc.plot(cv, 80, 70 + h3 + 40, W - 160, h3, [([(x, latency_ms(x, hops)) for x in xs], ORANGE, "Latency ms")],
                (-5, 45), (0, 120), "", "ms", k, marks=[(s, min(lat, 120), ORANGE, "")])
        sc.plot(cv, 80, 70 + 2 * h3 + 80, W - 160, h3, [([(x, throughput(x, width) / hops) for x in xs], GREEN,
                                                          "Throughput Mbps")],
                (-5, 45), (0, 80 * width / 20), "SNR (dB)", "Mbps", k, marks=[(s, tp, GREEN, "")],
                hlines=[(v["video"], BLUE, L("วิดีโอ", "Video"))])
    return View(lines, draw, 2.0)


@menu(MENUS, "rep", "Repeater ขยายระยะสื่อสาร", "52", inputs=[
    Inp("d", "ระยะ OCU → หุ่นยนต์ (m)", 300, 20, 3000, 10), Inp("pos", "ตำแหน่ง Repeater (% ของทาง)", 50, 5, 95, 5),
    Inp("band", "ความถี่", 2, 0, 3, 1, choices=BAND_NAMES), Inp("n", "Path-loss exponent n", 3.2, 2.0, 4.5, 0.1),
    Inp("obst", "สิ่งกีดขวางช่วงหลัง", 4, 0, 5, 1, choices=[o[0] for o in OBSTACLES])])
def menu_rep(v):
    """Repeater แบ่งทางเป็นสองช่วงสั้นกว่า (หลบสิ่งกีดขวางได้) แต่ช่วงที่แย่ที่สุดกำหนดคุณภาพ และเพิ่ม latency หนึ่ง hop"""
    f = BANDS[int(v["band"])]
    ob = obstacle_db(OBSTACLES[int(v["obst"])][1], f)
    kw = dict(n=v["n"], gtx=5.0, grx=2.0)
    direct = link(v["d"], f, obst_db=ob, **kw)
    frac = v["pos"] / 100
    a = link(v["d"] * frac, f, **kw)                 # ช่วงแรกมองเห็นกัน
    b = link(v["d"] * (1 - frac), f, obst_db=0.0, **kw)   # Repeater ตั้งบนที่สูง ข้ามสิ่งกีดขวาง
    worst = min(a["snr"], b["snr"])
    rp = {"snr": worst, "per": 1 - (1 - a["per"]) * (1 - b["per"]), "lat": latency_ms(worst, 2),
          "ok": a["ok"] and b["ok"]}
    lines = [("ตรง: OCU → หุ่นยนต์ (ผ่านสิ่งกีดขวาง)", "h"),
             f"  RSSI {direct['rssi']:.1f} dBm · SNR {direct['snr']:.1f} dB · loss {direct['per']:.0%} · "
             f"{direct['lat']:.0f} ms",
             ("ผ่าน Repeater (ตั้งบนที่สูง ข้ามสิ่งกีดขวาง)", "h"),
             L(f"  ช่วง 1: SNR {a['snr']:.1f} dB · ช่วง 2: SNR {b['snr']:.1f} dB",
               f"  Hop 1: SNR {a['snr']:.1f} dB · hop 2: SNR {b['snr']:.1f} dB"),
             f"  SNR {worst:.1f} dB · loss {rp['per']:.0%} · {rp['lat']:.0f} ms",
             (L("Repeater ช่วยได้ ✔", "The repeater helps ✔") if rp["snr"] > direct["snr"] else
              L("Repeater ไม่ช่วย — ย้ายตำแหน่ง", "The repeater does not help — move it"),
              "ok" if rp["snr"] > direct["snr"] else "bad"),
             "Station 192.168.1.20 ↔ Repeater 192.168.1.15 ↔ Access Point 192.168.1.10"]

    def draw(cv, W, H, k):
        y = H * 0.45
        x0, x1 = 80, W - 80
        xr = x0 + (x1 - x0) * frac
        cv.create_rectangle(x0 + (x1 - x0) * 0.62, y - 70, x0 + (x1 - x0) * 0.72, y + 30, fill="#8c959f", outline="")
        cv.create_text(x0 + (x1 - x0) * 0.67, y - 80, text=tr(OBSTACLES[int(v["obst"])][0]), font=FONT_S)
        nodes = ((x0, y, "OCU", BLUE), (xr, y - 60, "Repeater", PURPLE), (x1, y, L("หุ่นยนต์", "Robot"), ORANGE))
        for x, yy, name, col in nodes:
            cv.create_oval(x - 14, yy - 14, x + 14, yy + 14, fill=col, outline="")
            cv.create_text(x, yy - 26, text=name, font=FONT_B)
        dcol = GREEN if direct["snr"] >= 15 else (ORANGE if direct["snr"] >= 6 else RED)
        cv.create_line(x0, y + 50, x0 + (x1 - x0) * k, y + 50, fill=dcol, width=3, dash=(6, 3))
        cv.create_text((x0 + x1) / 2, y + 66, text=L(f"ตรง SNR {direct['snr']:.0f} dB", f"Direct SNR {direct['snr']:.0f} dB"),
                       font=FONT_S, fill=dcol)
        for (xa, ya), (xb, yb), s in (((x0, y), (xr, y - 60), a["snr"]), ((xr, y - 60), (x1, y), b["snr"])):
            col = GREEN if s >= 15 else (ORANGE if s >= 6 else RED)
            cv.create_line(xa, ya, xa + (xb - xa) * k, ya + (yb - ya) * k, fill=col, width=3)
            cv.create_text((xa + xb) / 2, (ya + yb) / 2 - 14, text=f"SNR {s:.0f} dB", font=FONT_S, fill=col)
    return View(lines, draw, 1.5)


class DriveScene(Scene):
    """ขับหุ่นยนต์ออกห่าง OCU บนแผนที่: ดู RSSI/SNR เปลี่ยนตามระยะและสิ่งกีดขวาง · สัญญาณหลุด = Fail-safe หยุดเอง"""
    RATE = 20                                     # คำสั่งต่อวินาทีจาก OCU

    def __init__(self, v):
        self.field = Field()
        self.ocu = (20.0, 100.0)
        self.rng = random.Random(7)
        self.configure(v)
        self.reset()

    def configure(self, v):
        self.ptx, self.noise, self.n = v["ptx"], v["noise"], v["n"]
        self.fs_timeout = v["timeout"]
        self._heat = None

    def reset(self):
        self.x, self.y, self.th, self.v = 32.0, 100.0, 0.0, 0.0
        self.band, self.ant, self.repeater = 2, 1, None
        self.fs = Failsafe(self.fs_timeout)
        self.hist, self.acc, self.sent, self.lost, self.cmd = [], 0.0, 0, 0, (0.0, 0.0)
        self.t, self.trips, self._heat = 0.0, 0, None
        self.update_link()

    def _hop(self, a, b):
        f = BANDS[self.band]
        d = math.dist(a, b)
        g_ocu = ANTENNAS[self.ant][1] if a == self.ocu else 5.0
        if a == self.ocu and ANTENNAS[self.ant][2] < 360:     # เสาทิศทาง หันไปทางตะวันออก (แกน +x)
            g_ocu += pattern_db(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])), ANTENNAS[self.ant][2])
        return link(d, f, ptx=self.ptx, gtx=g_ocu, grx=2.0, n=self.n,
                    obst_db=self.field.obstacle_db(a, b, f), noise=self.noise)

    def link_at(self, p):
        if self.repeater:
            a, b = self._hop(self.ocu, self.repeater), self._hop(self.repeater, p)
            w = a if a["snr"] < b["snr"] else b
            return {**w, "per": 1 - (1 - a["per"]) * (1 - b["per"]), "lat": latency_ms(w["snr"], 2),
                    "tput": min(a["tput"], b["tput"]) / 2}
        return self._hop(self.ocu, p)

    def update_link(self):
        self.lk = self.link_at((self.x, self.y))

    def step(self, dt, c):
        if "triangle" in c.new:
            self.band = 3 if self.band == 2 else 2
            self._heat = None
        if "cross" in c.new:
            self.ant = (self.ant + 1) % len(ANTENNAS)
            self._heat = None
        if "square" in c.new:
            self.repeater = None if self.repeater else (self.x, self.y)
            self._heat = None
        if "circle" in c.new:
            self.reset()
            return
        self.t += dt
        self.update_link()
        # OCU ส่งคำสั่ง 20 ครั้ง/วินาที แต่ละครั้งหายตามอัตรา packet loss (สัญญาณต่ำกว่าความไว = หายหมด)
        self.acc += dt * self.RATE
        got = False
        while self.acc >= 1:
            self.acc -= 1
            self.sent += 1
            if self.lk["ok"] and self.rng.random() > self.lk["per"]:
                got = True
                self.cmd = (c.ly, c.lx)
            else:
                self.lost += 1
        neutral = abs(c.ly) < 0.1 and abs(c.lx) < 0.1
        was = self.fs.tripped
        alive = self.fs.update(dt, got, neutral)
        if self.fs.tripped and not was:
            self.trips += 1
        fwd, turn = self.cmd if alive else (0.0, 0.0)
        self.v += (fwd * 3.0 - self.v) * min(1.0, dt * 3) if alive else -self.v * min(1.0, dt * 8)
        self.th -= turn * 1.6 * dt
        nx, ny = self.x + self.v * math.cos(self.th) * dt, self.y + self.v * math.sin(self.th) * dt
        if not self.field.blocked(nx, ny):
            self.x, self.y = nx, ny
        else:
            self.v = 0.0
        self.hist = (self.hist + [(self.t, self.lk["rssi"], self.fs.tripped)])[-300:]

    def lines(self):
        lk = self.lk
        lvl, _c = rssi_level(lk["rssi"])
        d = math.dist(self.ocu, (self.x, self.y))
        out = [(L(f"ระยะจาก OCU {d:.0f} m · {BAND_NAMES[self.band]} · {tr(ANTENNAS[self.ant][0])}",
                  f"{d:.0f} m from the OCU · {BAND_NAMES[self.band]} · {tr(ANTENNAS[self.ant][0])}"), "h"),
               (f"RSSI {lk['rssi']:.1f} dBm ({tr(lvl)}) · SNR {lk['snr']:.1f} dB", "ok" if lk["snr"] >= 15 else "bad"),
               f"Packet loss {lk['per']:.0%} · latency {lk['lat']:.0f} ms · {lk['tput']:.1f} Mbps",
               L(f"วิดีโอ: {'ลื่น' if lk['tput'] >= 8 else ('กระตุก' if lk['tput'] > 1 else 'ภาพหาย')} · "
                 f"คำสั่งส่ง {self.sent} หาย {self.lost}",
                 f"Video: {'smooth' if lk['tput'] >= 8 else ('stuttering' if lk['tput'] > 1 else 'lost')} · "
                 f"commands sent {self.sent} lost {self.lost}")]
        if self.fs.tripped:
            out.append((L(f"⛔ FAIL-SAFE: ไม่ได้รับคำสั่งเกิน {self.fs.timeout:g} s — หุ่นยนต์หยุดเอง "
                          "(สัญญาณกลับมาแล้วปล่อยอนาล็อกเพื่อขับต่อ)",
                          f"⛔ FAIL-SAFE: no command for over {self.fs.timeout:g} s — robot stopped "
                          "(when the signal returns, centre the stick to drive again)"), "bad"))
        else:
            out.append((L("ลิงก์ปกติ ✔", "Link OK ✔"), "ok"))
        out.append(L(f"Fail-safe ทำงานแล้ว {self.trips} ครั้ง" + (" · มี Repeater" if self.repeater else ""),
                     f"Fail-safe tripped {self.trips} time(s)" + (" · repeater placed" if self.repeater else "")))
        return out

    def help(self, app):
        return L("อนาล็อกซ้าย = ขับ (ขึ้น เดินหน้า · ซ้าย/ขวา เลี้ยว) · △ สลับ 2.4/5.8 GHz · ✕ เปลี่ยนเสา OCU · "
                 "□ วาง/เก็บ Repeater · ○ เริ่มใหม่ · (คีย์บอร์ด W A S D, E, Space, Q, B)",
                 "Left stick = drive (up forward · left/right turn) · △ 2.4/5.8 GHz · ✕ change OCU antenna · "
                 "□ place/pick up repeater · ○ restart · (keyboard W A S D, E, Space, Q, B)")

    def _heatmap(self, nx=48, ny=30):
        f = self.field
        cells = []
        for j in range(ny):
            for i in range(nx):
                p = ((i + 0.5) * f.W / nx, (j + 0.5) * f.H / ny)
                cells.append((i, j, self.link_at(p)["snr"]))
        return nx, ny, cells

    def draw(self, cv, W, H):
        f = self.field
        top, gh = 50, 120
        s = min((W - 40) / f.W, (H - top - gh - 50) / f.H)
        ox, oy = (W - f.W * s) / 2, top

        def P(x, y):
            return ox + x * s, oy + (f.H - y) * s
        if self._heat is None:
            self._heat = self._heatmap()
        nx, ny, cells = self._heat
        cw, ch = f.W / nx * s, f.H / ny * s
        for i, j, snr in cells:
            col = (sc.lerp_color("#cf222e", "#e3b341", (snr + 5) / 13) if snr < 8 else
                   sc.lerp_color("#e3b341", "#2da44e", (snr - 8) / 17))
            x, y = P(i * f.W / nx, (j + 1) * f.H / ny)
            cv.create_rectangle(x, y, x + cw + 1, y + ch + 1, fill=col, outline="")
        for b in f.BUILDINGS:
            x0, y0 = P(b[0], b[3])
            x1, y1 = P(b[2], b[1])
            cv.create_rectangle(x0, y0, x1, y1, fill="#57606a", outline="#24292f")
        for (cx, cy), r in f.TREES:
            x, y = P(cx, cy)
            cv.create_oval(x - r * s, y - r * s, x + r * s, y + r * s, outline="#116329", width=2, dash=(3, 2))
            cv.create_text(x, y, text="🌳", font=("Segoe UI Emoji", 14))
        ox_, oy_ = P(*self.ocu)
        cv.create_rectangle(ox_ - 10, oy_ - 10, ox_ + 10, oy_ + 10, fill=BLUE, outline="white")
        cv.create_text(ox_, oy_ - 18, text="OCU", font=FONT_B, fill="white")
        if self.repeater:
            rx, ry = P(*self.repeater)
            cv.create_polygon(rx, ry - 12, rx - 10, ry + 8, rx + 10, ry + 8, fill=PURPLE, outline="white")
            cv.create_line(ox_, oy_, rx, ry, fill="white", dash=(4, 3))
        x, y = P(self.x, self.y)
        a = -self.th
        cv.create_line((rx, ry) if self.repeater else (ox_, oy_), x, y,
                       fill="#ffffff" if not self.fs.tripped else RED, dash=(4, 3))
        pts = [(9, 0), (-7, 6), (-7, -6)]
        cv.create_polygon([c for u, w in pts for c in (x + u * math.cos(a) - w * math.sin(a),
                                                        y + u * math.sin(a) + w * math.cos(a))],
                          fill=ORANGE if not self.fs.tripped else RED, outline="black", width=2)
        if self.fs.tripped:
            cv.create_text(x, y - 20, text="FAIL-SAFE STOP", font=FONT_B, fill=RED)
        # กราฟ RSSI ตามเวลา
        y0 = H - gh - 30
        x0, w = 60, W - 120
        cv.create_rectangle(x0, y0, x0 + w, y0 + gh, fill="white", outline="#d0d7de")
        cv.create_text(x0, y0 - 4, anchor="sw", text=L("RSSI ตามเวลา (dBm)", "RSSI over time (dBm)"), font=FONT_S)
        for db in (-40, -70, -90):
            yy = y0 + gh * (-30 - db) / 80
            cv.create_line(x0, yy, x0 + w, yy, fill="#eef1f4")
            cv.create_text(x0 - 4, yy, anchor="e", text=str(db), font=FONT_S, fill=GREY)
        if len(self.hist) > 1:
            t0 = self.hist[0][0]
            span = max(self.hist[-1][0] - t0, 1)
            pts = [c for t, r, _tr in self.hist for c in (x0 + (t - t0) / span * w,
                                                         y0 + gh * clamp((-30 - r) / 80, 0, 1))]
            cv.create_line(*pts, fill=BLUE, width=2)
            for t, r, trip in self.hist:
                if trip:
                    xx = x0 + (t - t0) / span * w
                    cv.create_line(xx, y0 + gh - 6, xx, y0 + gh, fill=RED)
        # แถบสถานะ
        lvl, col = rssi_level(self.lk["rssi"])
        cv.create_text(W - 16, 12, anchor="ne", text=f"{self.lk['rssi']:.0f} dBm · {tr(lvl)}", font=FONT_B, fill=col)


@menu(MENUS, "drive", "ขับหุ่นยนต์ออกห่าง OCU + Fail-safe", "46–61", inputs=[
    Inp("ptx", "กำลังส่ง (dBm)", 17, 0, 30, 1), Inp("noise", "Noise floor (dBm)", -92, -105, -70, 1),
    Inp("n", "Path-loss exponent n", 3.3, 2.0, 4.5, 0.1), Inp("timeout", "Fail-safe timeout (s)", 0.5, 0.1, 3, 0.1)])
def menu_drive(v):
    """ฉากสด: ขับหุ่นยนต์ด้วยจอยบนแผนที่ ดูสีพื้น = SNR (เขียวดี แดงหลุด) และ Fail-safe หยุดหุ่นยนต์เมื่อคำสั่งขาด"""
    return DriveScene(v)


# ======================================================================== หน้าต่าง
class CommApp(sc.SimApp):
    TITLE = "แบบจำลองระบบสื่อสารไร้สายของหุ่นยนต์"
    HEAD = "📡 ระบบสื่อสารไร้สาย"
    MENUS = MENUS

    def __init__(self, state=None):
        import comm_range                        # โหลดตรงนี้ เพราะสองไฟล์นี้ใช้สูตรจากไฟล์นี้
        import comm_signal
        self.MENUS = comm_range.MENUS + MENUS + comm_signal.MENUS
        super().__init__(state)

    def recalc(self):
        if self.key in self.scenes:
            self.scenes[self.key].app = self     # ให้หน้าจำลองสัญญาณอ่านค่าจากเมนู Link budget ได้
        super().recalc()
        if self.scene is not None and getattr(self.scene, "app", self) is None:
            self.scene.app = self
            super().recalc()


EN = {
    "แบบจำลองระบบสื่อสารไร้สายของหุ่นยนต์": "Robot wireless communication simulator",
    "📡 ระบบสื่อสารไร้สาย": "📡 Wireless link", "Omni 2 dBi (ยาง)": "Omni 2 dBi (rubber duck)",
    "ไม่มี (มองเห็นกัน LOS)": "None (line of sight)", "กระจก / คน": "Glass / people", "ต้นไม้ / พุ่มไม้": "Trees / bushes",
    "ผนังอิฐ": "Brick wall", "ผนังคอนกรีต": "Concrete wall", "โลหะ / รถ": "Metal / vehicle",
    "สัญญาณแรงมาก": "very strong", "สัญญาณค่อนข้างแรง": "fairly strong", "สัญญาณระดับปานกลาง": "moderate",
    "สัญญาณค่อนข้างอ่อน": "fairly weak", "สัญญาณอ่อนมาก": "very weak", "สัญญาณขาด": "no signal",
    "Noise ต่ำมาก": "very low noise", "Noise ต่ำ": "low noise", "Noise ค่อนข้างต่ำ": "fairly low noise",
    "Noise สูงขึ้น": "raised noise", "Noise สูง": "high noise", "Noise สูงมาก": "very high noise",
    "ระยะทาง (m)": "Distance (m)", "ความถี่": "Frequency",
    "เปรียบเทียบ 2.4 GHz กับ 5.8 GHz": "2.4 GHz vs 5.8 GHz", "กำลังส่ง (dBm)": "Tx power (dBm)",
    "Gain เสาทั้งสองฝั่ง (dBi)": "Antenna gain, both ends (dBi)",
    "ระยะเท่ากัน: ความถี่สูงกว่า = สูญเสียมากกว่า": "Same distance: higher frequency = more loss",
    "2.4 GHz: ไปได้ไกลกว่า ทะลุสิ่งกีดขวางดีกว่า แต่ช่องน้อยและมีสัญญาณรบกวน (Wi-Fi, Bluetooth) มาก":
        "2.4 GHz: longer range, better through obstacles, but few channels and lots of interference (Wi-Fi, Bluetooth)",
    "5.8 GHz: ช่องกว้างกว่า ส่งวิดีโอความละเอียดสูงได้ดี รบกวนน้อย แต่ระยะสั้นกว่าและต้องมองเห็นกัน":
        "5.8 GHz: wider channels, good for HD video, less interference, but shorter range and needs line of sight",
    "เสาอากาศ: Gain · Beamwidth · Polarization": "Antennas: gain · beamwidth · polarization", "ชนิดเสา": "Antenna",
    "หุ่นยนต์อยู่นอกแนวลำคลื่น (°)": "Robot off the beam axis (°)", "เสาเอียงต่างกัน (°)": "Antenna tilt mismatch (°)",
    "Omni: รับได้รอบตัว เหมาะกับหุ่นยนต์ที่เคลื่อนที่ · Panel/Dish: ไกลแต่ต้องหันตามหุ่นยนต์":
        "Omni: all-round, suits a moving robot · Panel/Dish: long range but must point at the robot",
    "V/H = แนวการสั่นของสนามไฟฟ้า เสาทั้งสองฝั่งต้องตั้งแนวเดียวกัน · MIMO ใช้หลายเสาช่วย":
        "V/H = direction the electric field vibrates; both antennas must match · MIMO uses several antennas",
    "Link budget → RSSI · SNR": "Link budget → RSSI · SNR", "Gain เสาฝั่ง OCU (dBi)": "OCU antenna gain (dBi)",
    "Gain เสาหุ่นยนต์ (dBi)": "Robot antenna gain (dBi)", "สายนำสัญญาณ (dB)": "Cable loss (dB)",
    "สิ่งกีดขวาง": "Obstacle",
    "RSSI = Ptx + Gtx + Grx − สาย − Path loss − สิ่งกีดขวาง": "RSSI = Ptx + Gtx + Grx − cables − path loss − obstacles",
    "คุณภาพลิงก์: Packet loss · Latency · Throughput": "Link quality: packet loss · latency · throughput",
    "จำนวน hop (ผ่าน Repeater)": "Hops (via repeaters)", "วิดีโอที่ต้องการ (Mbps)": "Video needed (Mbps)",
    "ความกว้างช่อง": "Channel width",
    "คำสั่งควบคุม (Command) ใช้ข้อมูลน้อยแต่ต้องไม่ล่าช้า · วิดีโอใช้ข้อมูลมาก":
        "Commands need little data but must not be late · video needs a lot of data",
    "TCP ส่งซ้ำจนครบ (ช้าลง) · UDP ไม่ส่งซ้ำ (เร็วแต่ข้อมูลหายได้) — วิดีโอ/คำสั่งมักใช้ UDP":
        "TCP resends until complete (slower) · UDP does not resend (fast, may lose data) — video/commands often use UDP",
    "Repeater ขยายระยะสื่อสาร": "Repeater to extend range", "ระยะ OCU → หุ่นยนต์ (m)": "OCU → robot distance (m)",
    "ตำแหน่ง Repeater (% ของทาง)": "Repeater position (% of the way)", "สิ่งกีดขวางช่วงหลัง": "Obstacle on the far half",
    "ตรง: OCU → หุ่นยนต์ (ผ่านสิ่งกีดขวาง)": "Direct: OCU → robot (through the obstacle)",
    "ผ่าน Repeater (ตั้งบนที่สูง ข้ามสิ่งกีดขวาง)": "Via repeater (mounted high, over the obstacle)",
    "ขับหุ่นยนต์ออกห่าง OCU + Fail-safe": "Drive away from the OCU + fail-safe",
    "Fail-safe timeout (s)": "Fail-safe timeout (s)",
}
i18n.add(EN)


def main():
    sc.run(CommApp)


if __name__ == "__main__":
    main()
