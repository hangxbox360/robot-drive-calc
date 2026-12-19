"""
link_design.py — ออกแบบลิงก์วิทยุของหุ่นยนต์/โดรน และหาระยะใช้งานสูงสุด (คำนวณล้วน ไม่มีหน้าจอ)

คิดสองขา: ควบคุม (OCU → หุ่นยนต์) และภาพ (หุ่นยนต์ → OCU) ระยะของระบบ = ขาที่สั้นกว่า
  ความไวเครื่องรับ = −174 + 10 log B + NF + SNR ที่ต้องการ + สัญญาณรบกวน
  การสูญเสีย = FSPL + พื้นดิน/ความโค้งโลก (ITU-R P.526) + สภาพพื้นที่ c·log d + สันเนิน + ป่า + ผนัง + ฝน
  ระยะสูงสุด = จุดแรกที่การสูญเสียเกินค่าที่ยอมได้ หลังหักเผื่อเงา (shadowing) และเผื่อวูบ (fading)
ที่มา: ITU-R P.526 (การเลี้ยวเบนรอบผิวโลก, k = 4/3 และสันคม), P.838 (ฝน), Weissberger (ป่า), Jakes (พื้นที่ครอบคลุม)
ค่า c และ σ ของพื้นที่เป็นค่าทั่วไป คลาดเคลื่อนได้หลายสิบเปอร์เซ็นต์ ต้องวัดจริงในพื้นที่ก่อนใช้งาน
"""
import functools
import math
from dataclasses import asdict, dataclass, replace
from statistics import NormalDist

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from comm_signal import wavelength
from comm_sim import fspl_db, obstacle_db

AE = 8500.0                                      # รัศมีโลกสมมูล km (k = 4/3)
D_MAX = 60_000.0                                 # ไกลสุดที่ค้นหา (m)
# ย่านความถี่: (ชื่อ, MHz กลางย่าน, ความกว้างทั้งย่าน MHz, EIRP สูงสุดที่ใช้ได้โดยไม่ต้องมีใบอนุญาตใช้/ตั้ง dBm)
# เพดานจากประกาศ กสทช. หลักเกณฑ์การใช้คลื่นความถี่...ที่อนุญาตให้มีการใช้งานเป็นการทั่วไป (ฉบับที่ 2) 21 เม.ย. 2566 ภาคผนวก ก:
# 433 = 10 mW · 920–925 = 500 mW (ถึง 4 W เมื่อมีใบอนุญาต) · 2.4 GHz = 100 mW · 5.725–5.85 GHz = 1 W
BANDS = (("433 MHz", 433.9, 1.74, 10.0), ("920–925 MHz", 922.5, 5.0, 27.0), ("2.4 GHz", 2437.0, 83.5, 20.0),
         ("5.8 GHz", 5800.0, 125.0, 30.0))
# บริการ: (ชื่อ, ช่องกว้าง MHz, SNR ที่ต้องการ dB, อัตราข้อมูล kbps)
SERVICES = (("LoRa SF9 (ควบคุม)", 0.125, -12.5, 1.8), ("FSK 50 kbps (ควบคุม)", 0.1, 12.0, 50),
            ("COFDM QPSK 2.5 MHz (ภาพ SD)", 2.5, 6.0, 2000), ("Wi-Fi BPSK 20 MHz (6.5 Mbps)", 20.0, 5.0, 6500),
            ("Wi-Fi 16-QAM 20 MHz (26 Mbps)", 20.0, 14.0, 26000), ("Wi-Fi 64-QAM 20 MHz (65 Mbps)", 20.0, 26.0, 65000))
# สภาพพื้นที่: (ชื่อ, สูญเสียเพิ่มจากพื้นโล่ง c dB ต่อระยะ 10 เท่า, σ ของเงา dB, คิดผลของพื้นดินหรือไม่)
AREAS = (("ทุ่งโล่ง / ถนน", 0.0, 4.0, True), ("ชานเมือง / มีต้นไม้ประปราย", 4.0, 7.0, True), ("ในเมือง / ตึกบัง", 9.0, 9.0, True),
         ("ในอาคาร / อุโมงค์", 10.0, 8.0, False))
VIDEO_KBPS = 1000                                # ต่ำกว่านี้ส่งภาพเคลื่อนไหวไม่ไหว


@dataclass(frozen=True)
class LinkDesign:
    # สถานีควบคุม (OCU)
    p_ocu: float = 23.0                          # dBm
    g_ocu: float = 5.0                           # dBi
    h_ocu: float = 2.0                           # m
    c_ocu: float = 1.0                           # dB สาย/ขั้วต่อ
    # หุ่นยนต์ / โดรน
    p_rob: float = 27.0
    g_rob: float = 2.0
    h_rob: float = 0.8
    c_rob: float = 0.5
    # คลื่น
    band_c: int = 1
    svc_c: int = 1
    band_v: int = 3
    svc_v: int = 2
    nf: float = 6.0
    rise: float = 3.0                            # สัญญาณรบกวนยก noise floor ขึ้น (dB)
    # พื้นที่และข้อกำหนด
    area: int = 1
    forest: float = 0.0                          # ความลึกป่าบนเส้นทาง (m)
    walls: int = 0                               # ผนังคอนกรีต (ชั้น)
    ridge_h: float = 0.0                         # สันเนิน/อาคารบัง (m)
    ridge_d: float = 100.0                       # ห่างจาก OCU (m)
    rain: float = 0.0                            # mm/h
    rel: float = 90.0                            # ความเชื่อถือได้ที่ขอบระยะ (%)
    fade: float = 6.0                            # เผื่อวูบจากคลื่นหลายทาง (dB)
    d_req: float = 300.0                         # ระยะที่ต้องการ (m)


_B, _S, _A = (tuple(x[0] for x in t) for t in (BANDS, SERVICES, AREAS))
GROUPS = [
    ("สถานี", [
        ("p_ocu", "กำลังส่ง OCU (dBm)", 0, 40, 1, None), ("g_ocu", "Gain เสา OCU (dBi)", -5, 30, 1, None),
        ("h_ocu", "ความสูงเสา OCU (m)", 0.1, 100, 0.5, None), ("c_ocu", "สายและขั้วต่อ OCU (dB)", 0, 20, 0.5, None),
        ("p_rob", "กำลังส่งหุ่นยนต์ (dBm)", 0, 40, 1, None), ("g_rob", "Gain เสาหุ่นยนต์ (dBi)", -5, 30, 1, None),
        ("h_rob", "ความสูงเสาหุ่นยนต์ / โดรน (m)", 0.1, 120, 0.1, None), ("c_rob", "สายและขั้วต่อหุ่นยนต์ (dB)", 0, 20, 0.5, None)]),
    ("คลื่น", [
        ("band_c", "ย่านควบคุม", 0, 3, 1, _B), ("svc_c", "สัญญาณควบคุม", 0, 5, 1, _S), ("band_v", "ย่านภาพ", 0, 3, 1, _B),
        ("svc_v", "สัญญาณภาพ", 0, 5, 1, _S), ("nf", "Noise figure (dB)", 0, 20, 0.5, None),
        ("rise", "สัญญาณรบกวนเพิ่ม (dB)", 0, 40, 1, None)]),
    ("พื้นที่", [
        ("area", "สภาพพื้นที่", 0, 3, 1, _A), ("forest", "ป่าบนเส้นทาง (m)", 0, 400, 5, None),
        ("walls", "ผนังคอนกรีต (ชั้น)", 0, 10, 1, None), ("ridge_h", "เนิน/ตึกบัง สูง (m)", 0, 100, 1, None),
        ("ridge_d", "เนินห่างจาก OCU (m)", 5, 20000, 10, None), ("rain", "ฝน (mm/h)", 0, 200, 10, None),
        ("rel", "ความเชื่อถือได้ (%)", 50, 99.9, 1, None), ("fade", "เผื่อสัญญาณวูบ (dB)", 0, 40, 1, None),
        ("d_req", "ระยะที่ต้องการ (m)", 10, 50000, 50, None)]),
]
FIELDS = [f for _g, fs in GROUPS for f in fs]


def make_design(values):
    """dict จากช่องกรอก → LinkDesign (ค่าเกินขอบเขตถูกปรับเข้าช่วง)"""
    out = {}
    for key, _label, lo, hi, _step, choices in FIELDS:
        v = float(values[key])
        if not math.isfinite(v):
            raise ValueError(key)
        v = max(lo, min(hi, v))
        out[key] = int(v) if choices or key == "walls" else v
    return LinkDesign(**out)


# ======================================================================== สูตรการสูญเสีย
def sensitivity(bw_mhz, snr, nf, rise=0.0):
    """ความไวเครื่องรับ (dBm) = −174 + 10 log B(Hz) + NF + SNR ที่ต้องการ + สัญญาณรบกวน"""
    return -174 + 10 * math.log10(bw_mhz * 1e6) + nf + snr + rise


def horizon_m(h1, h2):
    """ระยะขอบฟ้าวิทยุบนพื้นเรียบ (m) = √(2·ae·h1) + √(2·ae·h2)"""
    return math.sqrt(2 * AE * 1000 * h1) + math.sqrt(2 * AE * 1000 * h2)


def _height_gain(y, k):
    """G(Y) ของ P.526: เสายิ่งสูงยิ่งได้เปรียบ (ต่ำสุดตามความนำของพื้นดิน)"""
    g = 17.6 * math.sqrt(y - 1.1) - 5 * math.log10(y - 1.1) - 8 if y > 2 else 20 * math.log10(y + 0.1 * y ** 3)
    return max(g, 2 + 20 * math.log10(k))


def ground_db(d, f_mhz, h1, h2):
    """การสูญเสียเพิ่มจาก FSPL เพราะพื้นดินและความโค้งโลก (ITU-R P.526 พจน์แรก ดินปานกลาง คลื่นแนวตั้ง)
    ระยะใกล้ให้ผลใกล้เคียงสองเส้นทาง 40 log d − 20 log(h1·h2) ระยะไกลลดเร็วหลังขอบฟ้า"""
    eps, sig = 22.0, 0.003
    q = 18000 * sig / f_mhz
    k = 0.36 * (AE * f_mhz) ** (-1 / 3) * ((eps - 1) ** 2 + q * q) ** -0.25 * math.sqrt(eps * eps + q * q)
    x = 2.188 * f_mhz ** (1 / 3) * AE ** (-2 / 3) * d / 1000
    y = 9.575e-3 * f_mhz ** (2 / 3) * AE ** (-1 / 3)
    fx = 11 + 10 * math.log10(x) - 17.6 * x if x >= 1.6 else -20 * math.log10(x) - 5.6488 * x ** 1.425
    return max(0.0, -(fx + _height_gain(y * h1, k) + _height_gain(y * h2, k)))


def forest_db(depth, f_mhz):
    """ป่ามีใบ (Weissberger): 0.45 f^0.284 d (d < 14 m) หรือ 1.33 f^0.284 d^0.588 (ถึง 400 m) f เป็น GHz"""
    f = (f_mhz / 1000) ** 0.284
    return 0.45 * f * depth if depth < 14 else 1.33 * f * min(depth, 400) ** 0.588


_RAIN = ((1000, 3.87e-5, 0.912), (2000, 1.54e-4, 0.963), (4000, 6.5e-4, 1.121), (6000, 1.75e-3, 1.308))


def rain_db(d, f_mhz, rate):
    """ฝน (ITU-R P.838): γ = k·R^α dB/km ประมาณค่าระหว่างตารางแบบ log"""
    if rate <= 0 or f_mhz < 1000:
        return 0.0
    for (f1, k1, a1), (f2, k2, a2) in zip(_RAIN, _RAIN[1:]):
        if f_mhz <= f2:
            t = math.log(f_mhz / f1) / math.log(f2 / f1)
            return k1 * (k2 / k1) ** t * rate ** (a1 + (a2 - a1) * t) * d / 1000
    return 0.0


def ridge_db(d, f_mhz, h1, h2, top, at):
    """สันคมบังเส้นทาง (ITU-R P.526) รวมความโค้งโลก · ยังไม่ถึงเนิน = 0"""
    if top <= 0 or d <= at + 1:
        return 0.0
    d1, d2 = at, d - at
    h = top + d1 * d2 / (2 * AE * 1000) - (h1 + (h2 - h1) * d1 / d)
    v = h * math.sqrt(2 * d / (wavelength(f_mhz) * d1 * d2))
    return 0.0 if v <= -0.78 else 6.9 + 20 * math.log10(math.sqrt((v - 0.1) ** 2 + 1) + v - 0.1)


def loss_parts(d, dist, f_mhz, h1, h2):
    """การสูญเสียแยกส่วนที่ระยะ dist: [(ชื่อ, dB)]"""
    _n, c, _s, earth = AREAS[d.area]
    return [("FSPL", fspl_db(dist, f_mhz)), ("พื้นดิน/ความโค้งโลก", ground_db(dist, f_mhz, h1, h2) if earth else 0.0),
            ("สภาพพื้นที่", c * math.log10(max(dist, 1.0))),
            ("เนิน/ตึกบัง", ridge_db(dist, f_mhz, h1, h2, d.ridge_h, d.ridge_d)),
            ("ป่า", forest_db(min(d.forest, dist), f_mhz)), ("ผนัง", d.walls * obstacle_db(15.0, f_mhz)),
            ("ฝน", rain_db(dist, f_mhz, d.rain))]


# ======================================================================== ลิงก์หนึ่งขา
class Leg:
    """ลิงก์ทางเดียว: kind "c" = ควบคุม (OCU ส่ง), "v" = ภาพ (หุ่นยนต์ส่ง)"""

    def __init__(self, d, kind):
        self.d, self.kind = d, kind
        self.band = BANDS[d.band_c if kind == "c" else d.band_v]
        self.svc = SERVICES[d.svc_c if kind == "c" else d.svc_v]
        self.name = "ควบคุม" if kind == "c" else "ภาพ"
        self.f = self.band[1]
        self.p, g, c = (d.p_ocu, d.g_ocu, d.c_ocu) if kind == "c" else (d.p_rob, d.g_rob, d.c_rob)
        self.eirp = self.p + g - c
        self.g_rx = (d.g_rob - d.c_rob) if kind == "c" else (d.g_ocu - d.c_ocu)
        self.sens = sensitivity(self.svc[1], self.svc[2], d.nf, d.rise)
        self.sigma = AREAS[d.area][2]
        self.shadow = margin_for(d.rel, self.sigma)
        self.mapl = self.eirp + self.g_rx - self.sens - self.shadow - d.fade     # การสูญเสียสูงสุดที่ยอมได้
        self.fits = self.svc[1] <= self.band[2]
        self.over = max(0.0, round(self.eirp - self.band[3], 1))                 # EIRP เกินเพดาน กสทช. (dB)

    def loss(self, dist, h1=None, h2=None):
        return sum(v for _n, v in loss_parts(self.d, dist, self.f, h1 or self.d.h_ocu, h2 or self.d.h_rob))

    def rx(self, dist):
        """กำลังที่รับได้เฉลี่ย (dBm) ก่อนหักเผื่อ"""
        return self.eirp + self.g_rx - self.loss(dist)

    def margin(self, dist):
        """ส่วนเหลือหลังหักเผื่อทุกอย่าง (dB) ≥ 0 = ใช้งานได้"""
        return self.mapl - self.loss(dist)

    def chance(self, dist):
        """โอกาส (0..1) ที่ลิงก์ใช้ได้ที่ระยะนี้ เมื่อเงาจากสิ่งรอบข้างเปลี่ยนไปแบบ log-normal"""
        return NormalDist().cdf((self.rx(dist) - self.d.fade - self.sens) / self.sigma)

    def max_range(self, h1=None, h2=None):
        """ระยะสูงสุด (m): เดินออกจาก OCU จนส่วนเหลือติดลบครั้งแรก แล้วแบ่งครึ่งหาจุดตัด"""
        if not self.fits or self.loss(1.0, h1, h2) > self.mapl:
            return 0.0
        lo = 1.0
        while lo < D_MAX:
            hi = min(D_MAX, lo * 1.03)
            if self.d.ridge_h and lo < self.d.ridge_d + 1.5 <= hi:
                hi = self.d.ridge_d + 1.5                # ต้องไม่กระโดดข้ามเงาหลังเนิน
            if self.loss(hi, h1, h2) > self.mapl:
                for _ in range(30):
                    mid = (lo + hi) / 2
                    lo, hi = (mid, hi) if self.loss(mid, h1, h2) <= self.mapl else (lo, mid)
                return lo
            lo = hi
        return D_MAX


def margin_for(rel, sigma):
    """เผื่อเงา (dB) ให้ใช้ได้ rel % ของตำแหน่งที่ขอบระยะ = Q⁻¹(1 − rel) · σ"""
    return NormalDist().inv_cdf(min(rel, 99.99) / 100) * sigma


def area_coverage(leg, radius):
    """สัดส่วนพื้นที่ในวงกลมรัศมีนี้ที่ใช้งานได้ (สูตร Jakes ใช้ความชันของการสูญเสียที่ขอบ)"""
    if radius <= 1:
        return 0.0
    slope = (leg.loss(radius) - leg.loss(radius * 0.9)) / math.log(1 / 0.9)      # dB ต่อ ln(d)
    a = -(leg.rx(radius) - leg.d.fade - leg.sens) / leg.sigma
    b = max(slope, 1.0) / leg.sigma
    q = lambda x: 1 - NormalDist().cdf(x)
    return min(1.0, q(a) + math.exp((2 - 2 * a * b) / b ** 2) * q((2 - a * b) / b))


# ======================================================================== ทั้งระบบ
class Plan:
    """ผลของทั้งระบบ: สองขา ระยะสูงสุด ตัวจำกัด และส่วนเหลือที่ระยะที่ต้องการ"""

    def __init__(self, d):
        self.d = d
        self.legs = (Leg(d, "c"), Leg(d, "v"))
        self.ranges = [leg.max_range() for leg in self.legs]
        self.range = min(self.ranges)
        self.limit = self.legs[self.ranges.index(self.range)]
        self.margins = [leg.margin(d.d_req) for leg in self.legs]
        self.why = [f"ช่อง{leg.name}กว้างกว่าย่าน" for leg in self.legs if not leg.fits]
        if self.legs[1].svc[3] < VIDEO_KBPS:
            self.why.append("ช้าเกินไปสำหรับภาพ")
        if self.range < d.d_req and not self.why:
            self.why.append("ระยะไม่ถึง")
        self.ok = not self.why
        self.over = [leg for leg in self.legs if leg.over > 0]

    def legal(self):
        """แบบเดียวกันที่ลดกำลังส่งลงให้ EIRP ไม่เกินเพดาน"""
        c, v = self.legs
        return plan(replace(self.d, p_ocu=self.d.p_ocu - c.over, p_rob=self.d.p_rob - v.over))

    def with_repeater(self, h=3.0):
        """ระยะรวมเมื่อวาง Repeater ไว้ที่ขอบของช่วงแรก (สูง h m ใช้วิทยุแบบเดียวกับหุ่นยนต์)"""
        hop1 = min(leg.max_range(h2=h) for leg in self.legs)
        hop2 = min(Leg(replace(self.d, ridge_h=0.0, g_ocu=self.d.g_rob, c_ocu=self.d.c_rob, p_ocu=self.d.p_rob), k).max_range(h1=h)
                   for k in "cv")
        return hop1 + hop2


@functools.lru_cache(maxsize=256)
def plan(d):
    return Plan(d)


def improvements(d):
    """ลองปรับทีละอย่าง: [(ชื่อ, ระยะใหม่ m, EIRP เกินเพดานหรือไม่)] เรียงจากได้ผลมากสุด — บอกว่าควรลงทุนตรงไหนก่อน"""
    lower = replace(d, band_v=max(0, d.band_v - 1)) if BANDS[max(0, d.band_v - 1)][2] >= SERVICES[d.svc_v][1] else None
    simple = min(range(len(SERVICES)), key=lambda i: (SERVICES[i][3] < VIDEO_KBPS, SERVICES[i][2]
                                                      + 10 * math.log10(SERVICES[i][1])))
    tries = [("ส่งแรงขึ้น 3 dB ทั้งสองฝั่ง", replace(d, p_ocu=d.p_ocu + 3, p_rob=d.p_rob + 3)),
             ("เสา OCU Gain +6 dBi", replace(d, g_ocu=d.g_ocu + 6)),
             ("ยกเสา OCU สูงเป็น 2 เท่า", replace(d, h_ocu=d.h_ocu * 2)),
             ("ยกเสาหุ่นยนต์ +0.5 m", replace(d, h_rob=d.h_rob + 0.5)),
             ("ลดสัญญาณรบกวน (เปลี่ยนช่อง)", replace(d, rise=0.0)),
             ("ภาพใช้ย่านต่ำลงหนึ่งขั้น", lower), ("ภาพแบบทนสุด (ลดความละเอียด)", replace(d, svc_v=simple))]
    out = [(n, plan(x).range, bool(plan(x).over)) for n, x in tries if x is not None and x != d]
    return sorted(out + [("เพิ่ม Repeater 1 ตัว (เสา 3 m)", plan(d).with_repeater(), bool(plan(d).over))], key=lambda t: -t[1])


def reliability_ranges(d, levels=(50, 80, 90, 95, 99)):
    """[(ความเชื่อถือได้ %, ระยะ m)]"""
    return [(r, plan(replace(d, rel=float(r))).range) for r in levels]


# ======================================================================== ตารางเปรียบเทียบ
COLUMNS = [
    ("name", "แบบ", "{}", 250), ("result", "ผล", "{}", 80), ("range", "ระยะสูงสุด (m)", "{:,.0f}", 115),
    ("limit", "จำกัดโดย", "{}", 90), ("r_c", "ระยะควบคุม (m)", "{:,.0f}", 115), ("r_v", "ระยะภาพ (m)", "{:,.0f}", 105),
    ("m_c", "เหลือ ควบคุม (dB)", "{:+.1f}", 120), ("m_v", "เหลือ ภาพ (dB)", "{:+.1f}", 110),
    ("sens", "ความไวภาพ (dBm)", "{:.1f}", 120), ("eirp", "EIRP ภาพ (dBm)", "{:.1f}", 115),
    ("why", "หมายเหตุ", "{}", 300),
]
SERIES = [("ควบคุม", "#0969da", lambda x: 100 * x["r_c"] / x["design"].d_req),
          ("ภาพ", "#bf8700", lambda x: 100 * x["r_v"] / x["design"].d_req)]
NOW = " (ปัจจุบัน)"
TABLES = {}


def table(key, title, hint):
    def wrap(fn):
        TABLES[key] = (title, hint, fn)
        return fn
    return wrap


def evaluate(d, name, values, best=False):
    p = plan(d)
    return {"name": name, "ok": p.ok, "result": "✔ ผ่าน" if p.ok else "✘ ไม่ผ่าน", "range": p.range, "limit": p.limit.name,
            "r_c": p.ranges[0], "r_v": p.ranges[1], "m_c": p.margins[0], "m_v": p.margins[1], "sens": p.legs[1].sens,
            "eirp": p.legs[1].eirp, "why": " · ".join(p.why + ["EIRP เกินเพดาน กสทช."] * bool(p.over)), "best": best, "values": values, "design": d}


def _rows(d, variants):
    """[(ชื่อ, ค่าที่เปลี่ยน)] → แถวตาราง · ★ = ระยะไกลสุดที่ผ่าน · มีแบบปัจจุบันให้เทียบเสมอ"""
    rows = [] if any(replace(d, **v) == d for _n, v in variants) else [evaluate(d, "แบบปัจจุบัน", {})]
    for name, values in variants:
        x = replace(d, **values)
        rows.append(evaluate(x, name + (NOW if x == d else ""), values))
    good = [r for r in rows if r["ok"]]
    if good:
        max(good, key=lambda r: r["range"])["best"] = True
    return rows


@table("band", "ย่านภาพ", "วิทยุเดิม เปลี่ยนย่านความถี่ของภาพ · ★ = ไกลสุดที่ผ่าน")
def compare_bands(d):
    return _rows(d, [(b[0], {"band_v": i}) for i, b in enumerate(BANDS)])


@table("legal", "ย่านภาพ ที่เพดาน EIRP", "ส่งแรงสุดเท่าที่ประกาศ กสทช. 2566 ให้ใช้โดยไม่ต้องมีใบอนุญาตใช้/ตั้ง")
def compare_legal(d):
    loss = d.g_rob - d.c_rob
    return _rows(d, [
        (f"{b[0]} · {10 ** (b[3] / 10):,.0f} mW", {"band_v": i, "p_rob": max(0.0, b[3] - loss)}) for i, b in enumerate(BANDS)])


@table("service", "ชนิดสัญญาณภาพ", "ภาพละเอียดขึ้นต้องใช้ SNR สูงขึ้น ระยะจึงสั้นลง")
def compare_services(d):
    return _rows(d, [(s[0], {"svc_v": i}) for i, s in enumerate(SERVICES)])


@table("height", "ความสูงเสา", "เสาใกล้พื้นเสียสัญญาณให้พื้นดินมาก ยกเสามักได้ผลกว่าเพิ่มกำลังส่ง")
def compare_heights(d):
    return _rows(d, [(f"OCU {a:g} m · Robot {b:g} m", {"h_ocu": a, "h_rob": b})
                     for a, b in ((1.0, 0.5), (2.0, 0.8), (2.0, 1.5), (4.0, 0.8), (6.0, 1.5), (10.0, 1.5))])


@table("antenna", "เสาอากาศและกำลังส่ง", "Gain สูง = ลำคลื่นแคบ ต้องเล็ง · ตรวจ EIRP กับประกาศ กสทช. ก่อนใช้")
def compare_antennas(d):
    return _rows(d, [(f"OCU {g:g} dBi · {p:g} dBm", {"g_ocu": float(g), "p_ocu": float(p), "p_rob": float(p)})
                     for g, p in ((2, 20), (5, 20), (5, 27), (9, 27), (14, 27), (14, 30), (18, 30))])


@table("area", "สภาพพื้นที่", "อุปกรณ์ชุดเดียวกัน ไปได้ไกลต่างกันตามพื้นที่")
def compare_areas(d):
    return _rows(d, [(a[0], {"area": i}) for i, a in enumerate(AREAS)]
                 + [("ชานเมือง + ป่า 50 m", {"area": 1, "forest": 50.0}), ("ในเมือง + ผนัง 2 ชั้น", {"area": 2, "walls": 2})])


def compare_saved(d, saved):
    """แบบที่บันทึกไว้ เทียบกับแบบปัจจุบัน"""
    return [evaluate(d, "แบบปัจจุบัน", {})] + [evaluate(make_design(x["values"]), x["name"], x["values"]) for x in saved]


i18n.add({
    "ควบคุม": "Control", "ภาพ": "Video", "ระยะไม่ถึง": "range is too short", "ช้าเกินไปสำหรับภาพ": "too slow for video",
    "ช่องควบคุมกว้างกว่าย่าน": "control channel is wider than the band", "ช่องภาพกว้างกว่าย่าน": "video channel is wider than the band",
    "สถานี": "Stations", "คลื่น": "Radio", "พื้นที่": "Area", "กำลังส่ง OCU (dBm)": "OCU power (dBm)",
    "Gain เสา OCU (dBi)": "OCU antenna gain (dBi)", "ความสูงเสา OCU (m)": "OCU antenna height (m)",
    "สายและขั้วต่อ OCU (dB)": "OCU cable loss (dB)", "กำลังส่งหุ่นยนต์ (dBm)": "Robot power (dBm)",
    "Gain เสาหุ่นยนต์ (dBi)": "Robot antenna gain (dBi)", "ความสูงเสาหุ่นยนต์ / โดรน (m)": "Robot / drone height (m)",
    "สายและขั้วต่อหุ่นยนต์ (dB)": "Robot cable loss (dB)", "ย่านควบคุม": "Control band", "สัญญาณควบคุม": "Control signal",
    "ย่านภาพ": "Video band", "สัญญาณภาพ": "Video signal", "สัญญาณรบกวนเพิ่ม (dB)": "Interference rise (dB)",
    "สภาพพื้นที่": "Surroundings", "ป่าบนเส้นทาง (m)": "Forest on the path (m)", "ผนังคอนกรีต (ชั้น)": "Concrete walls",
    "เนิน/ตึกบัง สูง (m)": "Ridge/building height (m)", "เนินห่างจาก OCU (m)": "Ridge distance from OCU (m)", "ฝน (mm/h)": "Rain (mm/h)",
    "ความเชื่อถือได้ (%)": "Reliability (%)", "เผื่อสัญญาณวูบ (dB)": "Fading margin (dB)", "ระยะที่ต้องการ (m)": "Required range (m)",
    "LoRa SF9 (ควบคุม)": "LoRa SF9 (control)", "FSK 50 kbps (ควบคุม)": "FSK 50 kbps (control)",
    "COFDM QPSK 2.5 MHz (ภาพ SD)": "COFDM QPSK 2.5 MHz (SD video)", "ทุ่งโล่ง / ถนน": "Open field / road",
    "ชานเมือง / มีต้นไม้ประปราย": "Suburban / scattered trees", "ในเมือง / ตึกบัง": "Urban / buildings", "ในอาคาร / อุโมงค์": "Indoors / tunnel",
    "พื้นดิน/ความโค้งโลก": "Ground / earth curvature", "เนิน/ตึกบัง": "Ridge / building", "ป่า": "Forest", "ผนัง": "Walls", "ฝน": "Rain",
    "ส่งแรงขึ้น 3 dB ทั้งสองฝั่ง": "+3 dB power on both sides", "เสา OCU Gain +6 dBi": "OCU antenna +6 dBi",
    "ยกเสา OCU สูงเป็น 2 เท่า": "Double the OCU mast height", "ยกเสาหุ่นยนต์ +0.5 m": "Raise the robot antenna 0.5 m",
    "ลดสัญญาณรบกวน (เปลี่ยนช่อง)": "Remove interference (change channel)", "ภาพใช้ย่านต่ำลงหนึ่งขั้น": "Video on the next lower band",
    "ภาพแบบทนสุด (ลดความละเอียด)": "Most robust video (lower quality)", "เพิ่ม Repeater 1 ตัว (เสา 3 m)": "Add one repeater (3 m mast)",
    "ระยะสูงสุด (m)": "Max range (m)", "จำกัดโดย": "Limited by", "ระยะควบคุม (m)": "Control range (m)", "ระยะภาพ (m)": "Video range (m)",
    "เหลือ ควบคุม (dB)": "Control margin (dB)", "เหลือ ภาพ (dB)": "Video margin (dB)", "ความไวภาพ (dBm)": "Video sensitivity (dBm)",
    "EIRP ภาพ (dBm)": "Video EIRP (dBm)", "หมายเหตุ": "Notes", "EIRP เกินเพดาน กสทช.": "EIRP above the NBTC limit",
    "ย่านภาพ ที่เพดาน EIRP": "Video band at the EIRP limit",
    "ส่งแรงสุดเท่าที่ประกาศ กสทช. 2566 ให้ใช้โดยไม่ต้องมีใบอนุญาตใช้/ตั้ง":
        "Highest power the 2023 NBTC notice allows without a licence to use/install", "แบบ": "Design", "ผล": "Result", " (ปัจจุบัน)": " (current)",
    "✔ ผ่าน": "✔ Pass", "✘ ไม่ผ่าน": "✘ Fail", "แบบปัจจุบัน": "Current design",
    "วิทยุเดิม เปลี่ยนย่านความถี่ของภาพ · ★ = ไกลสุดที่ผ่าน": "Same radios, different video band · ★ = longest range that passes",
    "ชนิดสัญญาณภาพ": "Video signal type", "ภาพละเอียดขึ้นต้องใช้ SNR สูงขึ้น ระยะจึงสั้นลง": "Better video needs a higher SNR, so the range is shorter",
    "ความสูงเสา": "Antenna height",
    "เสาใกล้พื้นเสียสัญญาณให้พื้นดินมาก ยกเสามักได้ผลกว่าเพิ่มกำลังส่ง":
        "Antennas near the ground lose a lot of signal; raising them often beats more power",
    "เสาอากาศและกำลังส่ง": "Antenna and power",
    "Gain สูง = ลำคลื่นแคบ ต้องเล็ง · ตรวจ EIRP กับประกาศ กสทช. ก่อนใช้":
        "High gain = narrow beam that must be aimed · check the EIRP against NBTC rules before use",
    "อุปกรณ์ชุดเดียวกัน ไปได้ไกลต่างกันตามพื้นที่": "The same equipment reaches different distances in different areas",
    "ชานเมือง + ป่า 50 m": "Suburban + 50 m forest", "ในเมือง + ผนัง 2 ชั้น": "Urban + 2 walls",
})
