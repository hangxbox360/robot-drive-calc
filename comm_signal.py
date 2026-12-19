"""
comm_signal.py — ส่วนเพิ่มของระบบสื่อสาร: วิธีคำนวณเพิ่มเติม และจำลองรูปสัญญาณหลังคำนวณ

เมนู (แต่ละเมนู = ฟังก์ชันเดียวใต้ @menu) แสดงต่อท้ายเมนูของ comm_sim.py:
  models   เทียบแบบจำลองการสูญเสีย: FSPL · Log-distance · Two-ray · ในอาคาร (ITU-R P.1238)
  fresnel  Fresnel zone และการเลี้ยวเบนข้ามสิ่งกีดขวาง (knife-edge, ITU-R P.526)
  noise    Noise floor = kTB + NF และความจุช่องสัญญาณ (Shannon)
  fading   Fade margin และโอกาสสัญญาณหลุดจากคลื่นหลายทาง (Rayleigh)
  wave     จำลองสัญญาณ: link budget → SNR → มอดูเลต → ใส่ noise → ถอดบิต → BER (ฉากสด)

การจำลองสัญญาณถอดบิตจากคลื่นที่มี noise จริง ไม่ได้สุ่มผลจากสูตร จึงใช้ตรวจสูตร BER ได้
ความถี่พาหะในภาพย่อส่วน (2 รอบต่อสัญลักษณ์) เพราะ 2.4 GHz จริงถี่เกินกว่าจะวาด
"""
import cmath
import math
import random

import comm_sim as cs
import i18n
from i18n import tr
import sim_common as sc
from sim_common import (Inp, Scene, View, L, menu, clamp, BLUE, GREEN, RED, ORANGE, GREY, PURPLE, DARK,
                        FONT_S, FONT_B)
import watermark

WM = watermark.require("ffc4630ae4941800cd845021")
C = 299_792_458.0                                # ความเร็วแสง m/s


# ======================================================================== สูตร (ไม่มี UI)
def wavelength(f_mhz):
    return C / (f_mhz * 1e6)


def two_ray_db(d, f_mhz, ht, hr):
    """Two-ray: คลื่นตรงรวมกับคลื่นสะท้อนพื้น (สัมประสิทธิ์สะท้อน −1) → path loss (dB)"""
    lam = wavelength(f_mhz)
    direct, bounce = math.hypot(d, ht - hr), math.hypot(d, ht + hr)
    field = 1 / direct - cmath.exp(-2j * math.pi * (bounce - direct) / lam) / bounce
    return -20 * math.log10(max(abs(field) * lam / (4 * math.pi), 1e-12))


def breakpoint_m(f_mhz, ht, hr):
    """ระยะที่การสูญเสียเปลี่ยนจาก 20 dB เป็น 40 dB ต่อ 10 เท่าของระยะ = 4·ht·hr/λ"""
    return 4 * ht * hr / wavelength(f_mhz)


def indoor_db(d, f_mhz, n=30.0):
    """ITU-R P.1238 ชั้นเดียวกัน: L = 20 log10 f + N log10 d − 28 (N = 30 สำนักงาน ย่าน 2.4 GHz)"""
    return 20 * math.log10(f_mhz) + n * math.log10(max(d, 1.0)) - 28


def fresnel_radius(d1, d2, f_mhz):
    """รัศมี Fresnel zone ที่ 1 ณ จุดห่างปลายทั้งสอง d1, d2 (m) = √(λ d1 d2 / (d1 + d2))"""
    return math.sqrt(wavelength(f_mhz) * d1 * d2 / (d1 + d2))


def knife_edge_db(h, d1, d2, f_mhz):
    """การสูญเสียจากการเลี้ยวเบนข้ามขอบ (h = ยอดสิ่งกีดขวางเหนือเส้นตรง, ติดลบ = อยู่ต่ำกว่า)"""
    v = h * math.sqrt(2 / wavelength(f_mhz) * (1 / d1 + 1 / d2))
    if v <= -0.78:
        return 0.0
    return 6.9 + 20 * math.log10(math.sqrt((v - 0.1) ** 2 + 1) + v - 0.1)


def thermal_noise_dbm(bw_mhz, nf_db=6.0):
    """Noise floor = −174 dBm/Hz + 10 log10(B) + Noise figure"""
    return -174 + 10 * math.log10(bw_mhz * 1e6) + nf_db


def shannon_mbps(bw_mhz, snr):
    """ความจุสูงสุดทางทฤษฎี C = B log2(1 + SNR)"""
    return bw_mhz * math.log2(1 + 10 ** (snr / 10))


def rayleigh_outage(margin_db):
    """โอกาสที่สัญญาณจางลึกกว่า fade margin = 1 − exp(−10^(−M/10))"""
    return 1 - math.exp(-10 ** (-margin_db / 10))


def margin_for(reliability):
    """Fade margin (dB) ที่ให้สัญญาณใช้ได้ตามสัดส่วนเวลา (0–1)"""
    return -10 * math.log10(-math.log(reliability))


def q_func(x):
    return 0.5 * math.erfc(x / math.sqrt(2))


# ======================================================================== มอดูเลชัน
SPS = 32                                         # จำนวนจุดต่อสัญลักษณ์ในภาพ
CYCLES = 2                                       # รอบคลื่นพาหะต่อสัญลักษณ์ (FSK: บิต 0 = 2 รอบ, บิต 1 = 3 รอบ)
MODS = ["ASK (OOK)", "FSK", "BPSK", "QPSK", "16-QAM"]
BITS = {"ASK (OOK)": 1, "FSK": 1, "BPSK": 1, "QPSK": 2, "16-QAM": 4}
_GRAY = {(0, 0): -3, (0, 1): -1, (1, 1): 1, (1, 0): 3}


def map_symbol(mod, bits):
    """บิต → จุดในผังสัญญาณ (พลังงานเฉลี่ยต่อสัญลักษณ์ = 1) · FSK คืน 1 เสมอ เพราะข้อมูลอยู่ในความถี่"""
    if mod == "ASK (OOK)":
        return complex(math.sqrt(2) * bits[0], 0)
    if mod == "FSK":
        return 1 + 0j
    if mod == "BPSK":
        return complex(2 * bits[0] - 1, 0)
    if mod == "QPSK":
        return complex(2 * bits[0] - 1, 2 * bits[1] - 1) / math.sqrt(2)
    return complex(_GRAY[tuple(bits[:2])], _GRAY[tuple(bits[2:])]) / math.sqrt(10)


def demap_symbol(mod, z):
    """จุดที่รับได้ → บิต (เลือกจุดที่ใกล้ที่สุด)"""
    if mod == "ASK (OOK)":
        return [int(z.real > math.sqrt(2) / 2)]
    if mod == "BPSK":
        return [int(z.real > 0)]
    if mod == "QPSK":
        return [int(z.real > 0), int(z.imag > 0)]
    out = []
    for v in (z.real * math.sqrt(10), z.imag * math.sqrt(10)):
        out += min(_GRAY, key=lambda b: abs(_GRAY[b] - v))
    return out


def modulate(mod, bits):
    """บิตของหนึ่งสัญลักษณ์ → คลื่น SPS จุด"""
    a = map_symbol(mod, bits)
    cyc = CYCLES + (bits[0] if mod == "FSK" else 0)
    return [(a * cmath.exp(2j * math.pi * cyc * k / SPS)).real for k in range(SPS)]


def correlate(wave, cyc):
    """คูณคลื่นที่รับด้วยพาหะ cyc รอบแล้วรวม = จุด I + jQ (ตัวรับแบบ matched filter)"""
    return 2 / SPS * sum(x * cmath.exp(-2j * math.pi * cyc * k / SPS) for k, x in enumerate(wave))


def demodulate(mod, wave):
    """คลื่นหนึ่งสัญลักษณ์ → (บิต, จุด I/Q)"""
    z = correlate(wave, CYCLES)
    if mod == "FSK":
        z1 = correlate(wave, CYCLES + 1)
        return [int(abs(z1) > abs(z))], complex(abs(z), abs(z1))
    return demap_symbol(mod, z), z


def noise_sigma(snr):
    """ส่วนเบี่ยงเบนของ noise ต่อจุด ที่ทำให้ Es/N0 ของตัวรับ = SNR (พลังงานสัญลักษณ์เฉลี่ย = SPS/2)"""
    return math.sqrt(SPS / 4 / 10 ** (snr / 10))


def add_noise(wave, snr, rng):
    s = noise_sigma(snr)
    return [x + rng.gauss(0, s) for x in wave]


def ber_theory(mod, snr):
    """BER ทางทฤษฎีในช่อง AWGN (γ = Es/N0)"""
    g = 10 ** (snr / 10)
    if mod == "ASK (OOK)":
        return q_func(math.sqrt(g))
    if mod == "FSK":
        return 0.5 * math.exp(-g / 2)            # non-coherent
    if mod == "BPSK":
        return q_func(math.sqrt(2 * g))
    if mod == "QPSK":
        return q_func(math.sqrt(g))
    a = math.sqrt(g / 5)                         # 16-QAM Gray (รวมพจน์ลำดับสูง)
    return 0.25 * (3 * q_func(a) + 2 * q_func(3 * a) - q_func(5 * a))


def count_errors(mod, snr, n_sym, rng):
    """ส่ง n_sym สัญลักษณ์ผ่าน noise แล้วนับบิตผิด (คำนวณที่จุด I/Q โดยตรง เร็วกว่าสร้างคลื่น)
    คืน (บิตผิด, บิตทั้งหมด)"""
    nb, s = BITS[mod], math.sqrt(0.5 / 10 ** (snr / 10))
    bad = 0
    for _ in range(n_sym):
        bits = [rng.getrandbits(1) for _ in range(nb)]
        n = complex(rng.gauss(0, s), rng.gauss(0, s))
        if mod == "FSK":                         # สัญญาณอยู่ในช่องความถี่หนึ่ง อีกช่องมีแต่ noise
            other = complex(rng.gauss(0, s), rng.gauss(0, s))
            bad += abs(1 + n) < abs(other)
        else:
            bad += sum(a != b for a, b in zip(bits, demap_symbol(mod, map_symbol(mod, bits) + n)))
    return bad, n_sym * nb


def spectrum_db(x):
    """FFT (radix-2, หน้าต่าง Hann) → กำลังแต่ละความถี่ (dB เทียบค่าสูงสุด) · len(x) ต้องเป็นกำลังของ 2"""
    n = len(x)

    def fft(a):
        if len(a) == 1:
            return a
        e, o = fft(a[::2]), fft(a[1::2])
        h = len(a) // 2
        t = [cmath.exp(-2j * math.pi * k / len(a)) * o[k] for k in range(h)]
        return [e[k] + t[k] for k in range(h)] + [e[k] - t[k] for k in range(h)]
    w = [v * (0.5 - 0.5 * math.cos(2 * math.pi * k / n)) for k, v in enumerate(x)]
    p = [abs(v) ** 2 for v in fft([complex(v) for v in w])[:n // 2]]
    top = max(p) or 1.0
    return [10 * math.log10(max(v / top, 1e-6)) for v in p]


def rx_microvolt(rssi):
    """แรงดัน RMS ที่ขั้วรับ 50 Ω (µV) จาก RSSI (dBm)"""
    return math.sqrt(10 ** (rssi / 10) * 1e-3 * 50) * 1e6


# ======================================================================== เมนูคำนวณ
MENUS = []


@menu(MENUS, "models", "เทียบวิธีคำนวณการสูญเสีย 4 แบบ", "", inputs=[
    Inp("d", "ระยะทาง (m)", 200, 1, 3000, 10), Inp("band", "ความถี่", 2, 0, 3, 1, choices=cs.BAND_NAMES),
    Inp("ht", "เสา OCU สูง (m)", 2.0, 0.3, 30, 0.1), Inp("hr", "เสาหุ่นยนต์สูง (m)", 0.8, 0.1, 100, 0.1),
    Inp("n", "Path-loss exponent n", 3.0, 2.0, 4.5, 0.1)])
def menu_models(v):
    """เลือกแบบจำลองให้ตรงสถานที่: ที่โล่งสูง = FSPL, พื้นดินเสาเตี้ย = Two-ray, เมือง/ป่า = Log-distance, ในตึก = ITU"""
    f = cs.BANDS[int(v["band"])]
    fns = [("FSPL", GREY, lambda d: cs.fspl_db(d, f)),
           (f"Log-distance n={v['n']:g}", BLUE, lambda d: cs.path_loss_db(d, f, v["n"])),
           ("Two-ray", ORANGE, lambda d: two_ray_db(d, f, v["ht"], v["hr"])),
           ("ITU indoor", PURPLE, lambda d: indoor_db(d, f))]
    bp = breakpoint_m(f, v["ht"], v["hr"])
    lines = [(L(f"การสูญเสียที่ {v['d']:g} m", f"Path loss at {v['d']:g} m"), "h")]
    lines += [f"  {name:22s} {fn(v['d']):6.1f} dB" for name, _c, fn in fns]
    lines += [L(f"Breakpoint ของ Two-ray = 4·ht·hr/λ = {bp:.0f} m", f"Two-ray breakpoint = 4·ht·hr/λ = {bp:.0f} m"),
              "ก่อน breakpoint: สัญญาณขึ้นลงเพราะคลื่นสะท้อนพื้น · หลังจากนั้นลดเร็ว 40 dB ต่อระยะ 10 เท่า",
              "ยกเสาสูงขึ้น 2 เท่า = breakpoint ไกลขึ้น 2 เท่า จึงช่วยหุ่นยนต์ภาคพื้นได้มาก",
              "ที่โล่ง/โดรน → FSPL · สนามราบเสาเตี้ย → Two-ray · เมือง/ป่า → Log-distance · ในอาคาร → ITU"]
    dmax = max(v["d"] * 2, 100)
    xs = [1 + (dmax - 1) * i / 300 for i in range(301)]

    def draw(cv, W, H, k):
        sc.plot(cv, 80, 70, W - 160, H - 180, [([(x, fn(x)) for x in xs], c, n) for n, c, fn in fns], (0, dmax),
                (40, 140), L("ระยะทาง (m)", "Distance (m)"), "Path loss (dB)", k,
                marks=[(v["d"], fn(v["d"]), c, "") for _n, c, fn in fns])
    return View(lines, draw, 1.5)


@menu(MENUS, "fresnel", "Fresnel zone และสิ่งกีดขวางบนเส้นตรง", "", inputs=[
    Inp("d", "ระยะทาง (m)", 200, 10, 5000, 10), Inp("pos", "สิ่งกีดขวางอยู่ที่ (% ของทาง)", 50, 5, 95, 5),
    Inp("obs", "สิ่งกีดขวางสูง (m)", 1.5, 0, 50, 0.1), Inp("ht", "เสา OCU สูง (m)", 3.0, 0.3, 30, 0.1),
    Inp("hr", "เสาหุ่นยนต์สูง (m)", 1.0, 0.1, 100, 0.1), Inp("band", "ความถี่", 2, 0, 3, 1, choices=cs.BAND_NAMES)])
def menu_fresnel(v):
    """มองเห็นกันอย่างเดียวไม่พอ: ต้องเว้น 60% ของรัศมี Fresnel zone รอบเส้นตรง"""
    f = cs.BANDS[int(v["band"])]
    d1 = v["d"] * v["pos"] / 100
    d2 = v["d"] - d1
    r1 = fresnel_radius(d1, d2, f)
    line_h = v["ht"] + (v["hr"] - v["ht"]) * d1 / v["d"]
    h = v["obs"] - line_h
    loss = knife_edge_db(h, d1, d2, f)
    clear = -h / r1
    ok = clear >= 0.6
    need = v["obs"] + 0.6 * r1 - line_h
    lines = [("r₁ = √(λ·d₁·d₂ / (d₁+d₂))", "h"), f"λ = {wavelength(f) * 100:.1f} cm · r₁ = {r1:.2f} m",
             L(f"เส้นตรงสูง {line_h:.2f} m · ระยะเว้น {-h:+.2f} m = {clear:.0%} ของ r₁",
               f"Line height {line_h:.2f} m · clearance {-h:+.2f} m = {clear:.0%} of r₁"),
             (L(f"สูญเสียจากการเลี้ยวเบน ≈ {loss:.1f} dB", f"Diffraction loss ≈ {loss:.1f} dB"), "ok" if ok else "bad"),
             (L("ผ่านเกณฑ์ 60% ✔", "Meets the 60% rule ✔") if ok else
              L(f"ไม่ถึง 60% — ยกเส้นตรง ณ จุดนั้นขึ้นอีก {need:.2f} m",
                f"Below 60% — raise the line at that point by {need:.2f} m"), "ok" if ok else "bad"),
             "ยอดสิ่งกีดขวางแตะเส้นตรงพอดีก็เสียไปแล้ว ≈ 6 dB · ความถี่ต่ำ Fresnel กว้างกว่าแต่เลี้ยวเบนได้ดีกว่า"]

    def draw(cv, W, H, k):
        x0, x1, base = 80, W - 80, H - 130
        top = max(v["ht"], v["hr"], v["obs"], line_h + r1, 1.0) * 1.15
        X = lambda d: x0 + (x1 - x0) * d / v["d"]
        Y = lambda z: base - z / top * (base - 90)
        n = 60
        up, low = [], []
        for i in range(n + 1):
            d = clamp(v["d"] * i / n, 1e-6, v["d"] - 1e-6)
            z = v["ht"] + (v["hr"] - v["ht"]) * d / v["d"]
            r = fresnel_radius(d, v["d"] - d, f) * k
            up += [X(d), Y(z + r)]
            low = [X(d), Y(z - r)] + low
        cv.create_polygon(*up, *low, fill="#ddf4ff", outline=BLUE)
        cv.create_rectangle(x0 - 40, base, x1 + 40, base + 10, fill="#8a9a83", outline="")
        cv.create_line(X(0), Y(v["ht"]), X(v["d"]), Y(v["hr"]), fill=BLUE, dash=(5, 3), width=2)
        xo = X(d1)
        cv.create_rectangle(xo - 12, Y(v["obs"]), xo + 12, base, fill=RED if not ok else "#6e7781", outline="")
        cv.create_text(xo, base + 24, text=L(f"สิ่งกีดขวาง {v['obs']:g} m", f"Obstacle {v['obs']:g} m"), font=FONT_S)
        for x, z, name in ((X(0), v["ht"], "OCU"), (X(v["d"]), v["hr"], L("หุ่นยนต์", "Robot"))):
            cv.create_line(x, base, x, Y(z), width=5, fill=DARK)
            cv.create_text(x, Y(z) - 14, text=f"{name} {z:g} m", font=FONT_B)
        cv.create_text(W / 2, 60, text=L(f"Fresnel zone ที่ 1 (กว้างสุด {fresnel_radius(v['d'] / 2, v['d'] / 2, f):.2f} m) · "
                                         f"แกนตั้งขยายสเกล", f"First Fresnel zone (max "
                                         f"{fresnel_radius(v['d'] / 2, v['d'] / 2, f):.2f} m) · vertical scale enlarged"),
                       font=FONT_S, fill=GREY)
    return View(lines, draw, 1.0)


@menu(MENUS, "noise", "Noise floor (kTB) และความจุช่อง (Shannon)", "", inputs=[
    Inp("bw", "ความกว้างช่อง (MHz)", 20, 0.1, 160, 5), Inp("nf", "Noise figure เครื่องรับ (dB)", 6, 0, 15, 0.5),
    Inp("extra", "สัญญาณรบกวนเพิ่ม (dB)", 0, 0, 40, 1), Inp("rssi", "RSSI (dBm)", -70, -110, -20, 1)])
def menu_noise(v):
    """ช่องกว้างขึ้นส่งได้มากขึ้น แต่รับ noise เข้ามามากขึ้นด้วย: กว้าง 2 เท่า noise เพิ่ม 3 dB"""
    nfl = thermal_noise_dbm(v["bw"], v["nf"])
    total = nfl + v["extra"]
    snr = v["rssi"] - total
    cap = shannon_mbps(v["bw"], snr)
    lines = [("N = −174 + 10·log10(B) + NF", "h"),
             f"= −174 + {10 * math.log10(v['bw'] * 1e6):.1f} + {v['nf']:g} = {nfl:.1f} dBm",
             L(f"รวมสัญญาณรบกวน +{v['extra']:g} dB = {total:.1f} dBm", f"With interference +{v['extra']:g} dB = {total:.1f} dBm"),
             (f"SNR = {v['rssi']:g} − ({total:.1f}) = {snr:.1f} dB", "ok" if snr >= 10 else "bad"),
             ("C = B·log2(1 + SNR)", "h"),
             L(f"ความจุสูงสุดทางทฤษฎี = {cap:.1f} Mbps (อุปกรณ์จริงได้น้อยกว่านี้)",
               f"Theoretical capacity = {cap:.1f} Mbps (real equipment gets less)"),
             "คำสั่งควบคุมใช้ไม่ถึง 1 Mbps: ลดความกว้างช่อง = noise ต่ำลง ไปได้ไกลขึ้น"]
    noise_mw = 10 ** (total / 10) / v["bw"]          # ความหนาแน่น noise คงที่ เปลี่ยนเฉพาะความกว้างช่อง

    def curve(b):
        return shannon_mbps(b, v["rssi"] - 10 * math.log10(noise_mw * b))
    pts = [(b, curve(b)) for b in [160 * i / 120 for i in range(1, 121)]]

    def draw(cv, W, H, k):
        sc.plot(cv, 90, 70, W - 170, H - 180, [(pts, GREEN, L("ความจุที่ RSSI นี้", "Capacity at this RSSI"))], (0, 160),
                (0, max(p[1] for p in pts) * 1.1), L("ความกว้างช่อง (MHz)", "Channel width (MHz)"), "Mbps", k,
                marks=[(v["bw"], cap, RED, f"{cap:.0f} Mbps")])
    return View(lines, draw, 1.5)


def fading_trace(speed, f_mhz, seconds, n, seed=4):
    """ระดับสัญญาณ (dB เทียบค่าเฉลี่ย) ขณะหุ่นยนต์วิ่ง: รวมคลื่นสะท้อน 16 ทิศ (Rayleigh แบบ Jakes)"""
    rng = random.Random(seed)
    fd = speed / wavelength(f_mhz)
    waves = [(rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi)) for _ in range(16)]
    out = []
    for i in range(n):
        t = seconds * i / (n - 1)
        z = sum(cmath.exp(1j * (2 * math.pi * fd * math.cos(a) * t + p)) for a, p in waves) / 4
        out.append((t, 20 * math.log10(max(abs(z), 1e-3))))
    return out


@menu(MENUS, "fading", "Fade margin: สัญญาณวูบจากคลื่นหลายทาง", "", inputs=[
    Inp("snr", "SNR เฉลี่ย (dB)", 25, 0, 50, 1), Inp("need", "SNR ต่ำสุดที่ใช้งานได้ (dB)", 10, 0, 35, 1),
    Inp("v", "ความเร็วหุ่นยนต์ (m/s)", 1.0, 0.1, 20, 0.1), Inp("band", "ความถี่", 2, 0, 3, 1, choices=cs.BAND_NAMES)])
def menu_fading(v):
    """คลื่นสะท้อนหลายทางรวมกันแล้วหักล้าง สัญญาณจึงวูบเป็นช่วง ต้องเผื่อ margin ไว้"""
    f = cs.BANDS[int(v["band"])]
    m = v["snr"] - v["need"]
    out = rayleigh_outage(m)
    lam = wavelength(f)
    lines = [("Outage = 1 − exp(−10^(−M/10))", "h"), f"Fade margin M = {v['snr']:g} − {v['need']:g} = {m:g} dB",
             (L(f"โอกาสสัญญาณหลุด ≈ {out:.1%} ของเวลา", f"Outage ≈ {out:.1%} of the time"), "ok" if out < 0.05 else "bad"),
             L(f"Doppler = v/λ = {v['v'] / lam:.1f} Hz · จุดวูบห่างกันราว λ/2 = {lam * 50:.1f} cm",
               f"Doppler = v/λ = {v['v'] / lam:.1f} Hz · nulls about λ/2 = {lam * 50:.1f} cm apart")]
    for rel in (0.90, 0.99, 0.999):
        lines.append(L(f"  ใช้งานได้ {rel:.1%} ต้องเผื่อ {margin_for(rel):.1f} dB",
                       f"  {rel:.1%} availability needs {margin_for(rel):.1f} dB"))
    lines.append("จอดแล้วสัญญาณหลุด: ขยับหุ่นยนต์ไม่กี่เซนติเมตรมักกลับมา · ใช้ 2 เสา (Diversity) ช่วยได้มาก")
    sec = 2.0
    pts = [(t, v["snr"] + db) for t, db in fading_trace(v["v"], f, sec, 400)]

    def draw(cv, W, H, k):
        sc.plot(cv, 80, 70, W - 160, H - 180, [(pts, BLUE, L("SNR ขณะวิ่ง (จำลอง)", "SNR while driving (simulated)"))],
                (0, sec), (v["snr"] - 40, v["snr"] + 10), L("เวลา (s)", "Time (s)"), "SNR (dB)", k,
                hlines=[(v["need"], RED, L("ต่ำสุดที่ใช้ได้", "Minimum usable")),
                        (v["snr"], GREEN, L("ค่าเฉลี่ย", "Average"))])
    return View(lines, draw, 2.5)


# ======================================================================== จำลองรูปสัญญาณ
class WaveScene(Scene):
    """ส่งบิตจริงผ่านช่องสัญญาณที่คำนวณไว้ แล้วดูคลื่น ผังสัญญาณ สเปกตรัม และบิตที่รับได้"""
    SHOW = 10                                    # สัญลักษณ์บนจอ
    RATE = 4.0                                   # สัญลักษณ์ต่อวินาที (ช้าให้ดูทัน)
    BULK = 400                                   # สัญลักษณ์ที่ใช้นับ BER ต่อเฟรม

    def __init__(self, v):
        self.app = None
        self.rng = random.Random(7)
        self.paused = False
        self.v = None
        self.configure(v)

    def configure(self, v):
        if int(v["src"]) == 1 and self.app is not None:     # ใช้ค่าจากเมนู Link budget ที่กรอกไว้
            v = {**v, **self.app.values["budget"]}
        if v == self.v:
            return
        self.v = dict(v)
        self.mod = MODS[int(v["mod"])]
        f = cs.BANDS[int(v["band"])]
        obst = cs.obstacle_db(cs.OBSTACLES[int(v["obst"])][1], f)
        self.lk = cs.link(v["d"], f, ptx=v["ptx"], gtx=v["gtx"], grx=v["grx"], n=v["n"], obst_db=obst,
                          noise=v["noise"], cable=v["cable"])
        self.symbols = []                        # (บิตส่ง, คลื่นส่ง, คลื่นรับ, บิตรับ)
        self.points = []
        self.errors = self.total = 0
        self.psd = None
        self.phase = 0.0                         # ส่วนของสัญลักษณ์ที่เลื่อนไปแล้ว 0–1
        for _ in range(self.SHOW + 1):
            self.send()

    def send(self):
        """ส่งหนึ่งสัญลักษณ์: มอดูเลต → ใส่ noise → ถอดบิต"""
        bits = [self.rng.getrandbits(1) for _ in range(BITS[self.mod])]
        tx = modulate(self.mod, bits)
        rx = add_noise(tx, self.lk["snr"], self.rng)
        got, z = demodulate(self.mod, rx)
        self.symbols = (self.symbols + [(bits, tx, rx, got)])[-(self.SHOW + 1):]
        self.points = (self.points + [z])[-250:]

    def step(self, dt, ctl):
        if "cross" in ctl.new:
            self.paused = not self.paused
        if self.paused:
            return
        self.phase += dt * self.RATE
        while self.phase >= 1:
            self.phase -= 1
            self.send()
            rx = [x for s in self.symbols[-8:] for x in s[2]]
            new = spectrum_db(rx)
            self.psd = new if self.psd is None else [0.8 * a + 0.2 * b for a, b in zip(self.psd, new)]
        if self.total < 2_000_000:
            bad, n = count_errors(self.mod, self.lk["snr"], self.BULK, self.rng)
            self.errors, self.total = self.errors + bad, self.total + n
        for _ in range(3):                       # เติมจุดในผังสัญญาณให้เห็นการกระจาย
            bits = [self.rng.getrandbits(1) for _ in range(BITS[self.mod])]
            self.points = (self.points + [demodulate(self.mod, add_noise(
                modulate(self.mod, bits), self.lk["snr"], self.rng))[1]])[-250:]

    def lines(self):
        lk, th = self.lk, ber_theory(self.mod, self.lk["snr"])
        ber = self.errors / self.total if self.total else 0.0
        good = th < 1e-3
        return [(L("1) คำนวณลิงก์", "1) Link calculation"), "h"),
                f"Path loss {lk['loss']:.1f} dB → RSSI {lk['rssi']:.1f} dBm",
                L(f"แรงดันที่ขั้วรับ ≈ {rx_microvolt(lk['rssi']):.3g} µV (50 Ω)",
                  f"Receiver input ≈ {rx_microvolt(lk['rssi']):.3g} µV (50 Ω)"),
                f"SNR = {lk['rssi']:.1f} − ({self.v['noise']:g}) = {lk['snr']:.1f} dB",
                (L(f"2) ส่งด้วย {self.mod} ({BITS[self.mod]} บิต/สัญลักษณ์)",
                   f"2) Send with {self.mod} ({BITS[self.mod]} bit/symbol)"), "h"),
                L(f"BER ทฤษฎี {th:.2e}", f"BER theory {th:.2e}"),
                (L(f"BER จำลอง {ber:.2e} (ผิด {self.errors:,} จาก {self.total:,} บิต)",
                   f"BER simulated {ber:.2e} ({self.errors:,} of {self.total:,} bits wrong)"), "ok" if good else "bad"),
                (L(f"แพ็กเก็ต 1,000 บิตเสีย ≈ {1 - (1 - th) ** 1000:.1%}",
                   f"1,000-bit packets lost ≈ {1 - (1 - th) ** 1000:.1%}"), "ok" if good else "bad"),
                (L("ใช้งานได้ดี ✔", "Good link ✔") if good else
                 L("บิตผิดมาก: ใช้มอดูเลชันที่ทนกว่า เข้าใกล้ขึ้น หรือเพิ่ม gain",
                   "Too many errors: use a tougher modulation, get closer or add gain"), "ok" if good else "bad")]

    def help(self, app):
        return L("✕ / Space = หยุดภาพ · ลูกศรขึ้น/ลง เลือกช่อง · ซ้าย/ขวา ปรับค่า · ลองเพิ่มระยะแล้วดูผังสัญญาณแตก · "
                 "พาหะในภาพย่อส่วน ไม่ใช่ความถี่จริง",
                 "✕ / Space = pause · D-pad up/down selects a field · left/right changes it · increase the distance and "
                 "watch the constellation break up · the carrier is scaled down, not the real frequency")

    # ---------------------------------------------------------------- วาด
    def draw(self, cv, W, H):
        h = (H - 150) / 4
        self.draw_wave(cv, 70, 70, W - 100, h - 28, 1, L("สัญญาณที่ส่ง", "Transmitted"), BLUE)
        self.draw_wave(cv, 70, 70 + h + 22, W - 100, h - 28, 2,
                       L(f"สัญญาณที่รับ (SNR {self.lk['snr']:.1f} dB)", f"Received (SNR {self.lk['snr']:.1f} dB)"), ORANGE)
        y = 70 + 2 * h + 38
        size = min(2 * h - 20, W * 0.36)
        self.draw_constellation(cv, 70, y, size)
        self.draw_spectrum(cv, 70 + size + 70, y, W - 100 - size - 70, size - 22)
        th, ber = ber_theory(self.mod, self.lk["snr"]), self.errors / max(self.total, 1)
        cv.create_text(W - 30, 46, anchor="e", font=FONT_B, fill=GREEN if th < 1e-3 else RED, text=L(
            f"{self.mod} · BER ทฤษฎี {th:.1e} · จำลอง {ber:.1e}", f"{self.mod} · BER theory {th:.1e} · simulated {ber:.1e}")
            + ("  ⏸" if self.paused else ""))

    def draw_wave(self, cv, x0, y0, w, h, col, title, color):
        """คลื่นเลื่อนจากขวาไปซ้าย · col = 1 ส่ง, 2 รับ · บิตที่ผิดเป็นสีแดง"""
        cv.create_text(x0, y0 - 4, anchor="sw", text=title, font=FONT_B, fill=color)
        cv.create_rectangle(x0, y0, x0 + w, y0 + h, fill="white", outline="#d0d7de")
        sw, mid = w / self.SHOW, y0 + h / 2
        pts = []
        for i, (bits, *waves, got) in enumerate(self.symbols):
            xs = x0 + (i - self.phase) * sw
            for j, val in enumerate(waves[col - 1]):
                x = xs + j / SPS * sw
                if x0 <= x <= x0 + w:
                    pts += [x, mid - clamp(val / 3.2, -1, 1) * h / 2]
            if x0 <= xs <= x0 + w:
                cv.create_line(xs, y0, xs, y0 + h, fill="#eaeef2")
            xc = xs + sw / 2
            if x0 < xc < x0 + w:
                shown = bits if col == 1 else got
                cv.create_text(xc, y0 + h + 10, text="".join(map(str, shown)), font=("Consolas", 11, "bold"),
                               fill=DARK if shown == bits else RED)
        if len(pts) >= 4:
            cv.create_line(*pts, fill=color, width=2)

    def draw_constellation(self, cv, x0, y0, size):
        """ผังสัญญาณ (I/Q): จุดรับได้กระจายรอบจุดอุดมคติ · FSK = พลังงานของสองความถี่"""
        fsk = self.mod == "FSK"
        cv.create_rectangle(x0, y0, x0 + size, y0 + size, fill="white", outline="#d0d7de")
        cv.create_text(x0 + 6, y0 + 4, anchor="nw", font=FONT_B, fill=PURPLE,
                       text=L("ผังสัญญาณ (Constellation)", "Constellation"))
        s = size / (2.2 if fsk else 4.0)
        cx, cy = (x0 + 14, y0 + size - 14) if fsk else (x0 + size / 2, y0 + size / 2)
        cv.create_line(x0, cy, x0 + size, cy, fill="#d0d7de")
        cv.create_line(cx, y0, cx, y0 + size, fill="#d0d7de")
        for z in self.points:
            x, y = clamp(cx + z.real * s, x0 + 2, x0 + size - 2), clamp(cy - z.imag * s, y0 + 2, y0 + size - 2)
            cv.create_oval(x - 2, y - 2, x + 2, y + 2, fill=ORANGE, outline="")
        if fsk:
            ideal = [1 + 0j, 1j]
        else:
            nb = BITS[self.mod]
            ideal = [map_symbol(self.mod, [(k >> b) & 1 for b in range(nb)]) for k in range(2 ** nb)]
        for z in ideal:
            x, y = cx + z.real * s, cy - z.imag * s
            cv.create_line(x - 5, y, x + 5, y, fill=BLUE, width=2)
            cv.create_line(x, y - 5, x, y + 5, fill=BLUE, width=2)

    def draw_spectrum(self, cv, x0, y0, w, h):
        if w < 80 or not self.psd:
            return
        n = len(self.psd) // 3                   # แสดงเฉพาะช่วงรอบพาหะ
        pts = [(k / 8, p) for k, p in enumerate(self.psd[:n])]
        sc.plot(cv, x0, y0, w, h, [(pts, GREEN, L("สเปกตรัมที่รับ", "Received spectrum"))], (0, n / 8), (-50, 0),
                L("ความถี่ (รอบต่อสัญลักษณ์)", "Frequency (cycles per symbol)"), "dB")


@menu(MENUS, "wave", "จำลองรูปสัญญาณหลังคำนวณ (ส่งบิตจริง)", "", inputs=[
    Inp("mod", "มอดูเลชัน", 3, 0, 4, 1, choices=MODS),
    Inp("src", "ค่าลิงก์จาก", 0, 0, 1, 1, choices=["กรอกในหน้านี้", "เมนู Link budget"]),
    Inp("d", "ระยะทาง (m)", 150, 1, 3000, 10), Inp("band", "ความถี่", 2, 0, 3, 1, choices=cs.BAND_NAMES),
    Inp("ptx", "กำลังส่ง (dBm)", 20, 0, 30, 1), Inp("gtx", "Gain เสาฝั่ง OCU (dBi)", 5, 0, 24, 1),
    Inp("grx", "Gain เสาหุ่นยนต์ (dBi)", 2, 0, 24, 1), Inp("cable", "สายนำสัญญาณ (dB)", 2, 0, 10, 0.5),
    Inp("n", "Path-loss exponent n", 3.2, 2.0, 4.5, 0.1),
    Inp("obst", "สิ่งกีดขวาง", 0, 0, 5, 1, choices=[o[0] for o in cs.OBSTACLES]),
    Inp("noise", "Noise floor (dBm)", -95, -105, -60, 1)])
def menu_wave(v):
    """ฉากสด: คลื่นส่ง/รับ ผังสัญญาณ สเปกตรัม และอัตราบิตผิด ที่ SNR ซึ่งคำนวณจากลิงก์"""
    return WaveScene(v)


@menu(MENUS, "ber", "BER เทียบ SNR ของทุกมอดูเลชัน", "", inputs=[
    Inp("snr", "SNR (dB)", 12, -5, 30, 1)])
def menu_ber(v):
    """ส่งบิตต่อสัญลักษณ์มากขึ้น = เร็วขึ้นแต่ต้องการ SNR สูงขึ้น"""
    cols = (GREY, PURPLE, GREEN, BLUE, RED)
    lines = [(f"SNR {v['snr']:g} dB", "h")]
    for m in MODS:
        b = ber_theory(m, v["snr"])
        lines.append((L(f"  {m:10s} {BITS[m]} บิต  BER {b:.1e}", f"  {m:10s} {BITS[m]} bit  BER {b:.1e}"),
                      "ok" if b < 1e-3 else "bad"))
    lines.append("วิทยุจริงเลือกให้เอง (Adaptive modulation): ใกล้ = 16-QAM ขึ้นไป, ไกล = ถอยมา QPSK / BPSK")

    def lg(m, x):
        return math.log10(max(ber_theory(m, x), 1e-9))
    xs = [-5 + 35 * i / 140 for i in range(141)]

    def draw(cv, W, H, k):
        sc.plot(cv, 80, 70, W - 160, H - 180, [([(x, lg(m, x)) for x in xs if lg(m, x) > -7], c, m)
                                              for m, c in zip(MODS, cols)], (-5, 30), (-7, 0), "SNR (dB)",
                "log10(BER)", k, marks=[(v["snr"], lg(m, v["snr"]), c, "") for m, c in zip(MODS, cols)
                                        if lg(m, v["snr"]) > -7],
                hlines=[(-3, GREEN, L("BER 10⁻³: เริ่มใช้งานได้", "BER 10⁻³: usable"))])
    return View(lines, draw, 1.5)


i18n.add({
    "เทียบวิธีคำนวณการสูญเสีย 4 แบบ": "Compare 4 path-loss methods",
    "เสา OCU สูง (m)": "OCU antenna height (m)", "เสาหุ่นยนต์สูง (m)": "Robot antenna height (m)",
    "ก่อน breakpoint: สัญญาณขึ้นลงเพราะคลื่นสะท้อนพื้น · หลังจากนั้นลดเร็ว 40 dB ต่อระยะ 10 เท่า":
        "Before the breakpoint the signal ripples from the ground reflection · after it, loss grows 40 dB per decade",
    "ยกเสาสูงขึ้น 2 เท่า = breakpoint ไกลขึ้น 2 เท่า จึงช่วยหุ่นยนต์ภาคพื้นได้มาก":
        "Doubling one antenna height doubles the breakpoint distance, which helps ground robots a lot",
    "ที่โล่ง/โดรน → FSPL · สนามราบเสาเตี้ย → Two-ray · เมือง/ป่า → Log-distance · ในอาคาร → ITU":
        "Open air/drones → FSPL · flat ground, low antennas → Two-ray · urban/forest → Log-distance · indoors → ITU",
    "Fresnel zone และสิ่งกีดขวางบนเส้นตรง": "Fresnel zone and obstacles on the line",
    "สิ่งกีดขวางอยู่ที่ (% ของทาง)": "Obstacle position (% of path)", "สิ่งกีดขวางสูง (m)": "Obstacle height (m)",
    "ยอดสิ่งกีดขวางแตะเส้นตรงพอดีก็เสียไปแล้ว ≈ 6 dB · ความถี่ต่ำ Fresnel กว้างกว่าแต่เลี้ยวเบนได้ดีกว่า":
        "An obstacle just touching the line already costs ≈ 6 dB · low bands have a wider zone but diffract better",
    "Noise floor (kTB) และความจุช่อง (Shannon)": "Noise floor (kTB) and channel capacity (Shannon)",
    "ความกว้างช่อง (MHz)": "Channel width (MHz)", "Noise figure เครื่องรับ (dB)": "Receiver noise figure (dB)",
    "สัญญาณรบกวนเพิ่ม (dB)": "Extra interference (dB)",
    "คำสั่งควบคุมใช้ไม่ถึง 1 Mbps: ลดความกว้างช่อง = noise ต่ำลง ไปได้ไกลขึ้น":
        "Control commands need under 1 Mbps: a narrower channel lowers the noise and extends the range",
    "Fade margin: สัญญาณวูบจากคลื่นหลายทาง": "Fade margin: multipath fading",
    "SNR เฉลี่ย (dB)": "Average SNR (dB)", "SNR ต่ำสุดที่ใช้งานได้ (dB)": "Minimum usable SNR (dB)",
    "ความเร็วหุ่นยนต์ (m/s)": "Robot speed (m/s)",
    "จอดแล้วสัญญาณหลุด: ขยับหุ่นยนต์ไม่กี่เซนติเมตรมักกลับมา · ใช้ 2 เสา (Diversity) ช่วยได้มาก":
        "Link lost while parked: moving a few centimetres often restores it · two antennas (diversity) help a lot",
    "จำลองรูปสัญญาณหลังคำนวณ (ส่งบิตจริง)": "Signal simulation from the link (real bits)",
    "มอดูเลชัน": "Modulation", "ค่าลิงก์จาก": "Link values from", "กรอกในหน้านี้": "This page",
    "เมนู Link budget": "Link budget menu", "BER เทียบ SNR ของทุกมอดูเลชัน": "BER vs SNR for every modulation",
    "วิทยุจริงเลือกให้เอง (Adaptive modulation): ใกล้ = 16-QAM ขึ้นไป, ไกล = ถอยมา QPSK / BPSK":
        "Real radios adapt on their own: close = 16-QAM or higher, far = back to QPSK / BPSK",
})
