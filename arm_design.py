"""
arm_design.py — ออกแบบแขนกลและโครงหุ่นยนต์ EOD (คำนวณล้วน ไม่มีหน้าจอ)

  build()      สร้างโครงเฟรม 3 มิติ: แชสซี (ราง 2 + คานขวาง) + ฐานหมุน + แขน 3 ท่อน
  Analysis     ความเค้น ความเครียด การแอ่น แรงบิดข้อต่อ จุดศูนย์ถ่วง การทรงตัว และน้ำหนักยกสูงสุด
  evaluate()   ผลหนึ่งแถวของตารางเปรียบเทียบ · ตารางใหม่ = ฟังก์ชันเดียวใต้ @table

แกน: x หน้า, y ซ้าย, z ขึ้น จุดเริ่มที่พื้นกลางตัวรถ · มุมข้อต่อใช้แบบเดียวกับ arm_sim
ค่าประมาณขั้นออกแบบ: ไม่รวมรอยเชื่อม สลัก รูเจาะ การล้า และการโก่งเดาะ ต้องทดสอบโหลดจริงก่อนใช้งาน
"""
import math
from dataclasses import asdict, dataclass, replace

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from frame_fem import Frame, Material, Section, Singular, cross, dot, local_axes, unit

G = 9.81
MATERIALS = (Material("Al 6061-T6", 68.9e9, 26.0e9, 2700, 276e6, 310e6), Material("Al 6063-T5", 68.9e9, 25.8e9, 2700, 145e6, 186e6),
             Material("Steel S235", 210e9, 81e9, 7850, 235e6, 360e6), Material("SUS 304", 193e9, 77e9, 8000, 215e6, 505e6),
             Material("Ti-6Al-4V", 114e9, 44e9, 4430, 880e6, 950e6))
SHAPES = ("ท่อกลม", "ท่อเหลี่ยม")
RIGID = Material("rigid", 2e12, 8e11, 0, 1e12)
RIGID_SEC = Section(0.08, 0.02)
WHEEL_K = 2e6                                    # ความแข็งจุดสัมผัสพื้น N/m
PLATE = 0.08                                     # ฐานแขนยึดกับคานขวางห่างจากศูนย์กลาง ± (m)


@dataclass(frozen=True)
class ArmDesign:
    # แขน
    l1: float = 0.60
    l2: float = 0.50
    l3: float = 0.18
    shape: int = 0
    mat: int = 0
    od1: float = 50.0                            # mm
    t1: float = 3.0
    od2: float = 40.0
    t2: float = 2.5
    m_j3: float = 1.8                            # ชุดขับข้อศอก (kg)
    m_j4: float = 0.9                            # ชุดขับข้อมือ
    m_grip: float = 1.0                          # มือคีบ + กล้อง
    tq2: float = 150.0                           # แรงบิดที่ชุดขับให้ได้ (N·m)
    tq3: float = 75.0
    tq4: float = 20.0
    # โครงและตัวรถ
    length: float = 0.70                         # ระยะจุดสัมผัสพื้นหน้า–หลัง (m)
    width: float = 0.50                          # ระยะล้อซ้าย–ขวา (m)
    h_frame: float = 0.16                        # ความสูงโครงจากพื้น
    od3: float = 30.0                            # ท่อโครง mm
    t3: float = 2.0
    mat3: int = 0
    m_body: float = 20.0                         # ล้อ มอเตอร์ ตัวถัง อุปกรณ์ (kg)
    m_batt: float = 8.0
    x_batt: float = -0.15                        # ตำแหน่งแบตเตอรี่ (m)
    x_arm: float = 0.10                          # ตำแหน่งฐานแขน
    h_arm: float = 0.45                          # ความสูงข้อไหล่จากพื้น
    # ภาระ ท่าทาง และข้อกำหนด
    payload: float = 5.0
    q1: float = 0.0                              # องศา
    q2: float = 35.0
    q3: float = -35.0
    q4: float = 0.0
    pitch: float = 0.0                           # ทางชัน หน้าเชิด +
    roll: float = 0.0                            # เอียงข้าง ขวาต่ำ +
    dyn: float = 1.5                             # ตัวคูณแรงกระแทก/เร่ง
    sf_req: float = 2.0
    tip_req: float = 10.0                        # มุมเผื่อก่อนคว่ำ (องศา)


# ช่องกรอก: กลุ่ม → (ชื่อ, ป้าย, ต่ำสุด, สูงสุด, ขั้น, ตัวเลือก)
_MAT = tuple(m.name for m in MATERIALS)
GROUPS = [
    ("แขน", [
        ("l1", "ต้นแขน L1 (m)", 0.1, 2, 0.05, None), ("l2", "ปลายแขน L2 (m)", 0.1, 2, 0.05, None),
        ("l3", "ข้อมือถึงปลายคีบ L3 (m)", 0.05, 0.6, 0.01, None), ("shape", "หน้าตัด", 0, 1, 1, SHAPES),
        ("mat", "วัสดุแขน", 0, 4, 1, _MAT), ("od1", "ต้นแขน ขนาดนอก (mm)", 10, 150, 5, None),
        ("t1", "ต้นแขน หนา (mm)", 0.5, 20, 0.5, None), ("od2", "ปลายแขน ขนาดนอก (mm)", 10, 150, 5, None),
        ("t2", "ปลายแขน หนา (mm)", 0.5, 20, 0.5, None), ("m_j3", "ชุดขับข้อศอก (kg)", 0, 20, 0.1, None),
        ("m_j4", "ชุดขับข้อมือ (kg)", 0, 10, 0.1, None), ("m_grip", "มือคีบ + กล้อง (kg)", 0, 10, 0.1, None),
        ("tq2", "แรงบิดไหล่ J2 (N·m)", 1, 2000, 5, None), ("tq3", "แรงบิดศอก J3 (N·m)", 1, 1000, 5, None),
        ("tq4", "แรงบิดข้อมือ J4 (N·m)", 1, 500, 1, None)]),
    ("โครงรถ", [
        ("length", "ระยะสัมผัสพื้นหน้า–หลัง (m)", 0.3, 2, 0.05, None), ("width", "ระยะล้อซ้าย–ขวา (m)", 0.2, 1.5, 0.05, None),
        ("h_frame", "ความสูงโครง (m)", 0.05, 0.6, 0.01, None), ("od3", "ท่อโครง ขนาดนอก (mm)", 10, 100, 5, None),
        ("t3", "ท่อโครง หนา (mm)", 0.5, 10, 0.5, None), ("mat3", "วัสดุโครง", 0, 4, 1, _MAT),
        ("m_body", "ตัวถัง ล้อ มอเตอร์ (kg)", 1, 300, 1, None), ("m_batt", "แบตเตอรี่ (kg)", 0, 100, 0.5, None),
        ("x_batt", "ตำแหน่งแบต x (m)", -1, 1, 0.05, None), ("x_arm", "ตำแหน่งฐานแขน x (m)", -1, 1, 0.05, None),
        ("h_arm", "ความสูงข้อไหล่ (m)", 0.1, 1.5, 0.05, None)]),
    ("ภาระและท่า", [
        ("payload", "น้ำหนักที่ยก (kg)", 0, 100, 0.5, None), ("q1", "J1 หมุนฐาน (°)", -180, 180, 5, None),
        ("q2", "J2 ไหล่ (°)", -30, 160, 5, None), ("q3", "J3 ศอก (°)", -165, 0, 5, None),
        ("q4", "J4 ข้อมือ (°)", -120, 120, 5, None), ("pitch", "ทางชัน หน้าเชิด (°)", -45, 45, 1, None),
        ("roll", "เอียงข้าง ขวาต่ำ (°)", -45, 45, 1, None), ("dyn", "ตัวคูณแรงกระแทก", 1, 4, 0.1, None),
        ("sf_req", "Safety Factor ที่ต้องการ", 1, 6, 0.1, None), ("tip_req", "มุมเผื่อก่อนคว่ำ (°)", 0, 40, 1, None)]),
]
FIELDS = [f for _g, fs in GROUPS for f in fs]


def make_design(values):
    """dict จากช่องกรอก → ArmDesign ที่สร้างรูปทรงได้จริง"""
    out = {}
    for key, _label, lo, hi, _step, choices in FIELDS:
        v = max(lo, min(hi, float(values[key])))
        out[key] = int(v) if choices else v
    for od, t in (("od1", "t1"), ("od2", "t2"), ("od3", "t3")):
        out[t] = min(out[t], out[od] / 2)        # หนาเกินครึ่ง = เพลาตัน
    room = max(0.0, out["length"] / 2 - PLATE - 0.02)
    out["x_arm"] = max(-room, min(room, out["x_arm"]))
    out["x_batt"] = max(-out["length"] / 2, min(out["length"] / 2, out["x_batt"]))
    out["h_arm"] = max(out["h_arm"], out["h_frame"] + 0.05)
    return ArmDesign(**out)


def sections(d):
    sq = bool(d.shape)
    return (Section(d.od1 / 1000, d.t1 / 1000, sq), Section(d.od2 / 1000, d.t2 / 1000, sq),
            Section(d.od3 / 1000, d.t3 / 1000, True))


def joints(d):
    """จุด ไหล่ ศอก ข้อมือ ปลายคีบ ในแกนตัวรถ"""
    a, r, z = 0.0, 0.0, d.h_arm
    c, s = math.cos(math.radians(d.q1)), math.sin(math.radians(d.q1))
    pts = [(d.x_arm, 0.0, z)]
    for ln, q in ((d.l1, d.q2), (d.l2, d.q3), (d.l3, d.q4)):
        a += math.radians(q)
        r += ln * math.cos(a)
        z += ln * math.sin(a)
        pts.append((d.x_arm + r * c, r * s, z))
    return pts


def gravity_dir(d):
    """ทิศแรงโน้มถ่วงในแกนตัวรถ เมื่อพื้นเอียง"""
    p, r = math.radians(d.pitch), math.radians(d.roll)
    return (-math.sin(p), -math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p))


def build(d, n_link=6):
    """โครงเฟรมทั้งคัน → (Frame, ข้อมูลโหนดสำคัญ)"""
    fr = Frame()
    s1, s2, s3 = sections(d)
    m_arm, m_fr = MATERIALS[d.mat], MATERIALS[d.mat3]
    hl, rail = d.length / 2, max(d.width / 4, d.width / 2 - 0.06)
    xs = sorted({-hl, hl, d.x_arm - PLATE, d.x_arm + PLATE})
    rails = {}
    for sg in (1, -1):
        ids = [fr.node((x, sg * rail, d.h_frame)) for x in xs]
        for a, b in zip(ids, ids[1:]):
            fr.line(a, b, 2, m_fr, s3, (0, 1, 0), "โครง")
        rails[sg] = dict(zip(xs, ids))
    mids = []
    for x in xs:                                 # คานขวางทุกตำแหน่ง ตรงฐานแขนมีโหนดกลาง
        if abs(abs(x - d.x_arm) - PLATE) < 1e-9:
            m = fr.node((x, 0.0, d.h_frame))
            fr.line(rails[-1][x], m, 2, m_fr, s3, (1, 0, 0), "โครง")
            fr.line(m, rails[1][x], 2, m_fr, s3, (1, 0, 0), "โครง")
            mids.append(m)
        else:
            fr.line(rails[-1][x], rails[1][x], 3, m_fr, s3, (1, 0, 0), "โครง")
    wheels = []
    for x in (-hl, hl):
        for sg in (1, -1):
            w = fr.node((x, sg * d.width / 2, d.h_frame))
            fr.add(rails[sg][x], w, RIGID, RIGID_SEC, (1, 0, 0), "", True)
            wheels.append(w)
    base = fr.node((d.x_arm, 0.0, d.h_frame))
    for m in mids:
        fr.add(m, base, RIGID, RIGID_SEC, (0, 1, 0), "", True)
    q1 = math.radians(d.q1)
    side = (-math.sin(q1), math.cos(q1), 0.0)
    pts = [fr.node(p) for p in joints(d)]
    fr.add(base, pts[0], RIGID, RIGID_SEC, (0, 1, 0), "", True)
    chain = [pts[0]]
    for a, b, sec, tag in ((pts[0], pts[1], s1, "ต้นแขน"), (pts[1], pts[2], s2, "ปลายแขน"), (pts[2], pts[3], s2, "ข้อมือ")):
        chain += fr.line(a, b, n_link, m_arm, sec, side, tag)[1:]
    return fr, {"wheels": wheels, "base": base, "joints": pts, "chain": chain, "frame": list(rails[1].values())
                + list(rails[-1].values()), "side": side}


def mass_items(d, fr=None, info=None):
    """มวลทุกส่วน: (ชื่อ, kg, ตำแหน่ง) ใช้หาจุดศูนย์ถ่วงและแรงบิด"""
    if fr is None:
        fr, info = build(d)
    tags = {}
    for e in fr.elems:
        m = fr.mass(e)
        if m:
            mid = tuple((a + b) / 2 for a, b in zip(fr.nodes[e["i"]], fr.nodes[e["j"]]))
            tags.setdefault(e["tag"], []).append((m, mid))
    out = []
    for name, parts in tags.items():
        tot = sum(m for m, _p in parts)
        out.append((name, tot, tuple(sum(m * p[k] for m, p in parts) / tot for k in range(3))))
    _s, e, w, t = joints(d)
    grip = tuple((a + b) / 2 for a, b in zip(w, t))
    return out + [("ตัวถัง ล้อ มอเตอร์", d.m_body, (0.0, 0.0, d.h_frame)), ("แบตเตอรี่", d.m_batt, (d.x_batt, 0.0, d.h_frame + 0.05)),
                  ("ชุดขับข้อศอก", d.m_j3, e), ("ชุดขับข้อมือ", d.m_j4, w), ("มือคีบ + กล้อง", d.m_grip, grip)]


# ======================================================================== วิเคราะห์
class Analysis:
    """แก้ FEM ครั้งเดียวด้วย 2 กรณี (น้ำหนักตัวเอง, ยกของ 1 kg) แล้วรวมเชิงเส้นได้ทุกน้ำหนักยก"""

    def __init__(self, d, fem=True):
        self.d = d
        self.fr, self.info = build(d)
        self.items = mass_items(d, self.fr, self.info)
        self.g = gravity_dir(d)
        self.pts = joints(d)
        self.ok_fem = False
        if fem:
            self._solve()

    # ------------------------------------------------------------ FEM
    def _loads(self):
        """เวกเตอร์แรง: [น้ำหนักตัวเอง, ยกของ 1 kg] คูณตัวคูณแรงกระแทกเฉพาะส่วนของแขน"""
        d, fr, info = self.d, self.fr, self.info
        own, unit_load = [0.0] * (6 * len(fr.nodes)), [0.0] * (6 * len(fr.nodes))

        def push(vec, nodes, pos, m, k=1.0):
            """แรงจากมวล m ที่ pos กระจายเท่ากันบนโหนด พร้อมโมเมนต์จากระยะเยื้อง"""
            f = tuple(G * m * k * c / len(nodes) for c in self.g)
            c = tuple(sum(fr.nodes[n][a] for n in nodes) / len(nodes) for a in range(3))
            mo = cross(tuple(p - q for p, q in zip(pos, c)), f)
            for n in nodes:
                for a in range(3):
                    vec[6 * n + a] += f[a]
                    vec[6 * n + 3 + a] += mo[a]
        for e in fr.elems:
            k = 1.0 if e["tag"] == "โครง" else d.dyn
            for n in (e["i"], e["j"]):
                push(own, [n], fr.nodes[n], fr.mass(e) / 2, k)
        named = {name: (m, p) for name, m, p in self.items}
        _s, elbow, wrist, tip = info["joints"]
        push(own, info["frame"], named["ตัวถัง ล้อ มอเตอร์"][1], d.m_body)
        push(own, info["frame"], named["แบตเตอรี่"][1], d.m_batt)
        push(own, [elbow], self.pts[1], d.m_j3, d.dyn)
        push(own, [wrist], self.pts[2], d.m_j4, d.dyn)
        push(own, [wrist, tip], named["มือคีบ + กล้อง"][1], d.m_grip, d.dyn)
        push(unit_load, [tip], self.pts[3], 1.0, d.dyn)
        return [own, unit_load]

    def _solve(self):
        """ล้อดึงพื้นไม่ได้: ตัดล้อที่แรงกดติดลบออกแล้วแก้ใหม่ (ถ้ารถคว่ำ ใช้ล้อครบ 4 เพื่อดูแรงในโครง)"""
        fr, wheels = self.fr, self.info["wheels"]
        loads = self._loads()
        active = set(wheels)
        self.lifted = []
        while True:
            fr.springs = {6 * w + a: (WHEEL_K if a < 2 or w in active else WHEEL_K * 1e-6)
                          for w in wheels for a in range(3)}
            try:
                u = fr.solve(loads)
            except Singular:
                break
            # แรงกดของล้อที่ยังสัมผัสพื้น (u ติดลบ = ถูกกด)
            press = {w: -fr.springs[6 * w + 2] * (u[0][6 * w + 2] + self.d.payload * u[1][6 * w + 2]) for w in wheels}
            self.u, self.press, self.ok_fem = u, press, True
            bad = [w for w in active if press[w] < -1e-6]
            if not bad or len(active) - 1 < 3:
                break
            active.discard(min(bad, key=press.get))
        self.lifted = [w for w in wheels if w not in active]
        if min(press.values()) < -1.0:           # คว่ำ: กลับไปใช้ล้อครบ
            fr.springs = {6 * w + a: WHEEL_K for w in wheels for a in range(3)}
            self.u = fr.solve(loads)
            self.lifted = []
        self.f = [fr.end_forces(x) for x in self.u]

    def member(self, payload=None):
        """ผลของทุกชิ้นที่น้ำหนักยกหนึ่ง: [(ชิ้น, ความเค้นตั้งฉาก i/j, von Mises i/j)] Pa"""
        m = self.d.payload if payload is None else payload
        out = []
        for e, f0, f1 in zip(self.fr.elems, *self.f):
            if e["rigid"]:
                continue
            ends = [e["sec"].stress([a + m * b for a, b in zip(p, q)]) for p, q in zip(f0, f1)]
            out.append((e, [x[0] for x in ends], [x[1] for x in ends]))
        return out

    def max_stress(self, payload=None, tag=None):
        """(von Mises สูงสุด Pa, ชิ้นส่วน)"""
        return max(((max(vm), e["tag"]) for e, _s, vm in self.member(payload) if tag is None or e["tag"] == tag))

    def safety(self, payload=None):
        """(Safety Factor ต่ำสุดเทียบจุดคราก, ชิ้นส่วนที่อ่อนสุด)"""
        return min((e["mat"].sy / max(max(vm), 1.0), e["tag"]) for e, _s, vm in self.member(payload))

    def displacement(self, n, payload=None):
        m = self.d.payload if payload is None else payload
        return tuple(self.u[0][6 * n + a] + m * self.u[1][6 * n + a] for a in range(3))

    def deflection(self, payload=None):
        """ปลายแขนแอ่น (m) เทียบตำแหน่งที่ไม่มีภาระ"""
        return math.hypot(*self.displacement(self.info["joints"][3], payload))

    def along_arm(self):
        """กราฟตามความยาวแขน: [(ระยะ, แรงเฉือน, โมเมนต์ดัด, von Mises, แอ่น)]"""
        fr, m, s, out = self.fr, self.d.payload, 0.0, []
        for e, f0, f1 in zip(fr.elems, *self.f):
            if e["rigid"] or e["tag"] == "โครง":
                continue
            for end, n in ((0, e["i"]), (1, e["j"])):
                f = [a + m * b for a, b in zip(f0[end], f1[end])]
                out.append((s + end * fr.length(e), math.hypot(f[1], f[2]), math.hypot(f[4], f[5]),
                            e["sec"].stress(f)[1], math.hypot(*self.displacement(n))))
            s += fr.length(e)
        return out

    # ------------------------------------------------------------ แรงบิดข้อต่อ
    def torques(self, payload=None):
        """แรงบิดที่ข้อ J2 J3 J4 ต้องรับ (N·m) รวมตัวคูณแรงกระแทก"""
        d = self.d
        m = d.payload if payload is None else payload
        named = {n: (w, p) for n, w, p in self.items}
        order = [["ต้นแขน", "ชุดขับข้อศอก"], ["ปลายแขน", "ชุดขับข้อมือ"], ["ข้อมือ", "มือคีบ + กล้อง"]]
        out = []
        for i in range(3):
            tot = 0.0
            for w, p in [named[n] for grp in order[i:] for n in grp] + [(m, self.pts[3])]:
                r = tuple(a - b for a, b in zip(p, self.pts[i]))
                tot += dot(cross(r, tuple(G * w * c for c in self.g)), self.info["side"])
            out.append(abs(tot) * d.dyn)
        return out

    def torque_limits(self):
        return (self.d.tq2, self.d.tq3, self.d.tq4)

    # ------------------------------------------------------------ จุดศูนย์ถ่วงและการทรงตัว
    def cg(self, payload=None):
        """(มวลรวม, จุดศูนย์ถ่วง) รวมของที่ยก"""
        m = self.d.payload if payload is None else payload
        items = self.items + [("", m, self.pts[3])]
        tot = sum(w for _n, w, _p in items)
        return tot, tuple(sum(w * p[k] for _n, w, p in items) / tot for k in range(3))

    def project(self, p):
        """ฉายจุดลงพื้นตามแนวแรงโน้มถ่วง"""
        k = -p[2] / self.g[2]
        return p[0] + self.g[0] * k, p[1] + self.g[1] * k

    def edges(self, p):
        """ระยะจากจุดบนพื้นถึงขอบฐานทั้ง 4 (ติดลบ = เลยขอบ)"""
        hl, hw = self.d.length / 2, self.d.width / 2
        return {"หน้า": hl - p[0], "หลัง": hl + p[0], "ซ้าย": hw - p[1], "ขวา": hw + p[1]}

    def stability(self, payload=None):
        """(มุมเผื่อก่อนคว่ำน้อยสุด องศา, ด้านที่จะคว่ำ, ระยะเผื่อ m)"""
        _m, c = self.cg(payload)
        side, dist = min(self.edges(self.project(c)).items(), key=lambda kv: kv[1])
        return math.degrees(math.atan2(dist, c[2])), side, dist

    def tip_payload(self):
        """น้ำหนักยกที่ทำให้รถเริ่มคว่ำที่ท่านี้ (kg, ด้าน) inf = ยกเท่าไรก็ไม่คว่ำ"""
        m0, c = self.cg(0.0)
        own, load = self.edges(self.project(c)), self.edges(self.project(self.pts[3]))
        return min((max(0.0, m0 * own[k]) / -load[k] if load[k] < 0 else math.inf, k) for k in own)

    def torque_payload(self):
        """น้ำหนักยกที่ชุดขับข้อใดข้อหนึ่งรับไม่ไหว (kg, ข้อ)"""
        t0, t10 = self.torques(0.0), self.torques(10.0)
        out = []
        for a, b, lim, name in zip(t0, t10, self.torque_limits(), ("J2", "J3", "J4")):
            if a >= lim:
                out.append((0.0, name))
            else:
                out.append((10 * (lim - a) / (b - a) if b > a + 1e-9 else math.inf, name))
        return min(out)

    def strength_payload(self):
        """น้ำหนักยกที่ Safety Factor เหลือเท่าที่กำหนดพอดี (kg, ชิ้นส่วน) ค้นแบบแบ่งครึ่ง"""
        if self.safety(0.0)[0] < self.d.sf_req:
            return 0.0, self.safety(0.0)[1]
        lo, hi = 0.0, 1.0
        while self.safety(hi)[0] >= self.d.sf_req and hi < 5000:
            lo, hi = hi, hi * 2
        for _ in range(18):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if self.safety(mid)[0] >= self.d.sf_req else (lo, mid)
        return lo, self.safety(hi)[1]

    def payload_limits(self):
        """{ตัวจำกัด: (kg, รายละเอียด)}"""
        return {"โครงสร้าง": self.strength_payload(), "แรงบิดข้อต่อ": self.torque_payload(), "การคว่ำ": self.tip_payload()}


# ======================================================================== จุดความเค้นสูงและจุดแตกหัก
ARM_TAGS = ("ต้นแขน", "ปลายแขน", "ข้อมือ")


def internal(a, k, end, payload):
    """แรงภายในบนหน้าตัดที่ปลาย i (0) หรือ j (1) ของชิ้นที่ k (เครื่องหมายแบบหน้าตัดหันไปทาง +x)"""
    return [p + payload * q for p, q in zip(a.f[0][k][end], a.f[1][k][end])]


def fail_payload(a, k, end, limit):
    """น้ำหนักยก (kg) ที่ von Mises ของจุดนี้ถึง limit · เกินตั้งแต่ไม่ยกของ = 0 · ยกเท่าไรก็ไม่ถึง = inf"""
    sec = a.fr.elems[k]["sec"]

    def vm(m):
        return sec.stress(internal(a, k, end, m))[1]
    if vm(0.0) >= limit:
        return 0.0
    hi = 1.0
    while vm(hi) < limit:
        hi *= 2
        if hi > 1e5:
            return math.inf
    lo = 0.0 if hi == 1.0 else hi / 2
    for _ in range(30):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if vm(mid) < limit else (lo, mid)
    return hi


def crack_side(a, k, end, payload):
    """(มุมผิวที่ถูกดึงมากสุด, ด้านในพิกัดจริง) — รอยร้าวมักเริ่มที่ผิวด้านที่ถูกดึง"""
    e = a.fr.elems[k]
    f = internal(a, k, end, payload)
    th = max((2 * math.pi * i / 72 for i in range(72)), key=lambda t: e["sec"].stress_at(f, t)[0])
    _x, ey, ez = local_axes(a.fr.nodes[e["i"]], a.fr.nodes[e["j"]], e["side"])
    y, z = e["sec"].rim(th)
    out = unit(tuple(y * p + z * q for p, q in zip(ey, ez)))
    if abs(out[2]) >= 0.5:
        return th, "ด้านบน" if out[2] > 0 else "ด้านล่าง"
    return th, max((("ด้านหน้า", out[0]), ("ด้านหลัง", -out[0]), ("ด้านซ้าย", out[1]), ("ด้านขวา", -out[1])), key=lambda s: s[1])[0]


def hotspots(a, n=5, gap=0.12):
    """จุดที่จะเสียหายก่อน เรียงตาม % ของจุดคราก (เว้นระยะกันอย่างน้อย gap เมตร)"""
    m, ends = a.d.payload, []
    for k, e in enumerate(a.fr.elems):
        if not e["rigid"]:
            for end, node in ((0, e["i"]), (1, e["j"])):
                vm = e["sec"].stress(internal(a, k, end, m))[1]
                ends.append((vm / e["mat"].sy, vm, k, end, a.fr.nodes[node]))
    out, start = [], {"ต้นแขน": a.pts[0], "ปลายแขน": a.pts[1], "ข้อมือ": a.pts[2]}
    for used, vm, k, end, p in sorted(ends, key=lambda t: -t[0]):
        if any(math.dist(p, h["pos"]) < gap for h in out):
            continue
        e = a.fr.elems[k]
        out.append({"pos": p, "elem": k, "end": end, "tag": e["tag"], "used": 100 * used, "vm": vm, "sf": 1 / max(used, 1e-9),
                    "strain": e["sec"].stress(internal(a, k, end, m))[0] / e["mat"].E * 1e6, "side": crack_side(a, k, end, m)[1],
                    "at": math.dist(p, start[e["tag"]]) if e["tag"] in start else None,
                    "yield": fail_payload(a, k, end, e["mat"].sy), "break": fail_payload(a, k, end, e["mat"].su)})
        if len(out) == n:
            break
    return out


def arm_stations(a, sub=3):
    """หน้าตัดตามแขน: [(ระยะเริ่ม, ระยะจบ, หมายเลขชิ้น, สัดส่วนกลางช่อง 0..1)]"""
    s, out = 0.0, []
    for k, e in enumerate(a.fr.elems):
        if e["tag"] in ARM_TAGS:
            w = a.fr.length(e) / sub
            out += [(s + i * w, s + (i + 1) * w, k, (i + 0.5) / sub) for i in range(sub)]
            s += sub * w
    return out


def force_at(a, k, t, payload):
    """แรงภายในที่สัดส่วน t ของชิ้น (เชิงเส้นระหว่างสองปลาย)"""
    return [p + (q - p) * t for p, q in zip(internal(a, k, 0, payload), internal(a, k, 1, payload))]


def surface_map(a, n=36):
    """heatmap ผิวแขนคลี่ออก: [(s0, s1, [% ของจุดคราก ที่มุม 0..360°])]"""
    out = []
    for s0, s1, k, t in arm_stations(a):
        e, f = a.fr.elems[k], force_at(a, k, t, a.d.payload)
        out.append((s0, s1, [100 * e["sec"].stress_at(f, 2 * math.pi * (i + 0.5) / n)[1] / e["mat"].sy for i in range(n)]))
    return out


def load_map(a, top, n=30):
    """heatmap ตำแหน่งบนแขน × น้ำหนักยก 0..top: [(s0, s1, [% ของจุดคราก ทุกน้ำหนัก])]"""
    out = []
    for s0, s1, k, t in arm_stations(a, 2):
        e = a.fr.elems[k]
        out.append((s0, s1, [100 * e["sec"].stress(force_at(a, k, t, top * (i + 0.5) / n))[1] / e["mat"].sy for i in range(n)]))
    return out


def yaw_sweep(d, step=10):
    """หมุนฐานรอบตัว: [(มุม, จุดศูนย์ถ่วงบนพื้น, มุมเผื่อคว่ำ, น้ำหนักก่อนคว่ำ)]"""
    out = []
    for a in range(-180, 181, step):
        x = Analysis(replace(d, q1=float(a)), fem=False)
        out.append((a, x.project(x.cg()[1]), x.stability()[0], x.tip_payload()[0]))
    return out


# ======================================================================== ตารางเปรียบเทียบ
COLUMNS = [
    ("name", "แบบ", "{}", 190), ("result", "ผล", "{}", 80), ("sf", "Safety Factor", "{:.2f}", 105),
    ("stress", "ความเค้นสูงสุด (MPa)", "{:.1f}", 140), ("weak", "ชิ้นที่รับมากสุด", "{}", 110),
    ("defl", "ปลายแขนแอ่น (mm)", "{:.1f}", 130), ("torque", "แรงบิดที่ใช้ (%)", "{:.0f}", 110),
    ("tip", "มุมเผื่อคว่ำ (°)", "{:.1f}", 110), ("limit", "ยกได้สูงสุด (kg)", "{:.1f}", 115),
    ("by", "จำกัดโดย", "{}", 110), ("m_arm", "น้ำหนักแขน (kg)", "{:.2f}", 115), ("mass", "น้ำหนักรวม (kg)", "{:.1f}", 115),
    ("why", "สาเหตุที่ไม่ผ่าน", "{}", 300),
]
SERIES = [("ความแข็งแรง", "#0969da", lambda x: 100 * x["sf"] / x["design"].sf_req),
          ("แรงบิด", "#bf8700", lambda x: 10000 / max(x["torque"], 1)),
          ("การทรงตัว", "#8250df", lambda x: 100 * max(0.0, x["tip"]) / max(x["design"].tip_req, 0.1))]
NOW = " (ปัจจุบัน)"
TABLES = {}


def table(key, title, hint):
    def wrap(fn):
        TABLES[key] = (title, hint, fn)
        return fn
    return wrap


def summary(a):
    """ผลรวมของแบบหนึ่งแบบ (ใช้ทั้งตารางและหน้าผลคำนวณ)"""
    d = a.d
    sf, weak = a.safety()
    use = max(100 * t / lim for t, lim in zip(a.torques(), a.torque_limits()))
    tip, side, _dist = a.stability()
    limits = a.payload_limits()
    by = min(limits, key=lambda k: limits[k][0])
    why = []
    if sf < d.sf_req:
        why.append("โครงสร้างไม่แข็งแรงพอ")
    if use > 100:
        why.append("แรงบิดข้อต่อไม่พอ")
    if tip < 0:
        why.append("รถคว่ำ")
    elif tip < d.tip_req:
        why.append("มุมเผื่อคว่ำน้อยเกินไป")
    arm = sum(m for n, m, _p in a.items if n not in ("โครง", "ตัวถัง ล้อ มอเตอร์", "แบตเตอรี่"))
    return {"ok": not why, "result": "✘ ไม่ผ่าน" if why else "✔ ผ่าน", "sf": sf, "weak": weak,
            "stress": a.max_stress()[0] / 1e6, "defl": a.deflection() * 1000, "torque": use, "tip": tip, "side": side,
            "limit": limits[by][0], "by": by, "m_arm": arm, "mass": a.cg(0.0)[0], "why": " · ".join(why)}


def evaluate(d, name, apply=None):
    return {**summary(Analysis(d)), "name": name, "best": False, "apply": apply or {}, "design": d}


def _sweep(d, changes, best):
    """changes = [(ชื่อ, ค่าที่เปลี่ยน)] · ★ = แถวที่ผ่านและ best(แถว) สูงสุด"""
    rows = []
    for name, ch in changes:
        x = make_design({**asdict(d), **ch})
        rows.append(evaluate(x, name + (NOW if x == d else ""), ch))
    if not any(r["design"] == d for r in rows):
        rows.insert(0, evaluate(d, "แบบปัจจุบัน", {}))
    ok = [r for r in rows if r["ok"]]
    if ok:
        max(ok, key=best)["best"] = True
    return rows


@table("material", "วัสดุแขน", "ขนาดท่อเท่ากัน เปลี่ยนวัสดุ · ★ = เบาที่สุดที่ผ่าน")
def compare_materials(d):
    return _sweep(d, [(m.name, {"mat": i}) for i, m in enumerate(MATERIALS)], lambda r: -r["m_arm"])


@table("tube", "ขนาดท่อแขน", "ท่อใหญ่แต่บางแข็งกว่าท่อเล็กหนาที่น้ำหนักเท่ากัน · ★ = เบาที่สุดที่ผ่าน")
def compare_tubes(d):
    sizes = ((30, 2), (40, 2), (40, 3), (50, 2), (50, 3), (60, 2), (60, 3), (80, 3))
    return _sweep(d, [(f"{a} × {t} mm", {"od1": float(a), "t1": float(t), "od2": round(a * 0.8), "t2": float(t)})
                      for a, t in sizes], lambda r: -r["m_arm"])


@table("reach", "ความยาวแขน", "แขนยาวขึ้น แรงบิด ความเค้น และโอกาสคว่ำเพิ่มพร้อมกัน · ★ = ยาวที่สุดที่ผ่าน")
def compare_reach(d):
    return _sweep(d, [(f"L1 {a:.2f} + L2 {b:.2f} m", {"l1": a, "l2": b}) for a, b in
                      ((0.4, 0.35), (0.5, 0.4), (0.6, 0.5), (0.7, 0.6), (0.85, 0.7), (1.0, 0.85))],
                  lambda r: r["design"].l1 + r["design"].l2)


@table("base", "ขนาดฐานรถ", "ฐานกว้าง/ยาวขึ้นทรงตัวดีขึ้นแต่เข้าประตูและเลี้ยวยากขึ้น · ★ = เล็กที่สุดที่ผ่าน")
def compare_base(d):
    return _sweep(d, [(f"{a:.2f} × {b:.2f} m", {"length": a, "width": b}) for a, b in
                      ((0.5, 0.4), (0.6, 0.45), (0.7, 0.5), (0.8, 0.55), (0.9, 0.6), (1.1, 0.7))],
                  lambda r: -r["design"].length * r["design"].width)


@table("pose", "ท่าแขน", "น้ำหนักยกเท่าเดิม เปลี่ยนท่าและทิศ · ดูว่าท่าใดเสี่ยงสุดก่อนสั่งหุ่นยนต์จริง")
def compare_poses(d):
    return _sweep(d, [("เหยียดตรงไปหน้า", {"q1": 0, "q2": 0, "q3": 0, "q4": 0}),
                      ("เหยียดตรงออกข้าง", {"q1": 90, "q2": 0, "q3": 0, "q4": 0}),
                      ("งอศอกไปหน้า", {"q1": 0, "q2": 60, "q3": -90, "q4": -30}),
                      ("งอศอกออกข้าง", {"q1": 90, "q2": 60, "q3": -90, "q4": -30}),
                      ("ยกเก็บเหนือตัวรถ", {"q1": 0, "q2": 110, "q3": -150, "q4": 0})], lambda r: r["limit"])


def compare_saved(saved):
    return [evaluate(d, name, fields) for name, d, fields in saved]


i18n.add({
    "ท่อกลม": "Round tube", "ท่อเหลี่ยม": "Square tube", "แขน": "Arm", "โครงรถ": "Chassis", "ภาระและท่า": "Load & pose",
    "ต้นแขน L1 (m)": "Upper arm L1 (m)", "ปลายแขน L2 (m)": "Forearm L2 (m)", "ข้อมือถึงปลายคีบ L3 (m)": "Wrist to tip L3 (m)",
    "หน้าตัด": "Section", "วัสดุแขน": "Arm material", "ต้นแขน ขนาดนอก (mm)": "Upper arm outside (mm)",
    "ต้นแขน หนา (mm)": "Upper arm wall (mm)", "ปลายแขน ขนาดนอก (mm)": "Forearm outside (mm)",
    "ปลายแขน หนา (mm)": "Forearm wall (mm)", "ชุดขับข้อศอก (kg)": "Elbow drive (kg)", "ชุดขับข้อมือ (kg)": "Wrist drive (kg)",
    "มือคีบ + กล้อง (kg)": "Gripper + camera (kg)", "แรงบิดไหล่ J2 (N·m)": "Shoulder torque J2 (N·m)",
    "แรงบิดศอก J3 (N·m)": "Elbow torque J3 (N·m)", "แรงบิดข้อมือ J4 (N·m)": "Wrist torque J4 (N·m)",
    "ระยะสัมผัสพื้นหน้า–หลัง (m)": "Ground contact length (m)", "ระยะล้อซ้าย–ขวา (m)": "Track width (m)",
    "ความสูงโครง (m)": "Frame height (m)", "ท่อโครง ขนาดนอก (mm)": "Frame tube outside (mm)",
    "ท่อโครง หนา (mm)": "Frame tube wall (mm)", "วัสดุโครง": "Frame material",
    "ตัวถัง ล้อ มอเตอร์ (kg)": "Body, wheels, motors (kg)", "แบตเตอรี่ (kg)": "Battery (kg)",
    "ตำแหน่งแบต x (m)": "Battery position x (m)", "ตำแหน่งฐานแขน x (m)": "Arm base position x (m)",
    "ความสูงข้อไหล่ (m)": "Shoulder height (m)", "น้ำหนักที่ยก (kg)": "Payload (kg)", "J1 หมุนฐาน (°)": "J1 base (°)",
    "J2 ไหล่ (°)": "J2 shoulder (°)", "J3 ศอก (°)": "J3 elbow (°)", "J4 ข้อมือ (°)": "J4 wrist (°)",
    "ทางชัน หน้าเชิด (°)": "Slope, nose up (°)", "เอียงข้าง ขวาต่ำ (°)": "Side tilt, right low (°)",
    "ตัวคูณแรงกระแทก": "Dynamic load factor", "Safety Factor ที่ต้องการ": "Required safety factor",
    "มุมเผื่อก่อนคว่ำ (°)": "Required tip-over margin (°)",
    "ความเค้นสูงสุด (MPa)": "Max stress (MPa)", "ชิ้นที่รับมากสุด": "Weakest part", "ปลายแขนแอ่น (mm)": "Tip deflection (mm)",
    "แรงบิดที่ใช้ (%)": "Torque used (%)", "มุมเผื่อคว่ำ (°)": "Tip margin (°)", "ยกได้สูงสุด (kg)": "Max payload (kg)",
    "จำกัดโดย": "Limited by", "น้ำหนักแขน (kg)": "Arm mass (kg)", "น้ำหนักรวม (kg)": "Total mass (kg)",
    "ความแข็งแรง": "Strength", "การทรงตัว": "Stability", "โครงสร้างไม่แข็งแรงพอ": "structure not strong enough",
    "แรงบิดข้อต่อไม่พอ": "not enough joint torque", "รถคว่ำ": "robot tips over", "มุมเผื่อคว่ำน้อยเกินไป": "tip-over margin too small",
    "โครงสร้าง": "structure", "แรงบิดข้อต่อ": "joint torque", "การคว่ำ": "tip-over", "แบบปัจจุบัน": "Current design",
    "โครง": "Frame", "ต้นแขน": "Upper arm", "ปลายแขน": "Forearm", "ข้อมือ": "Wrist", "ตัวถัง ล้อ มอเตอร์": "Body, wheels, motors",
    "แบตเตอรี่": "Battery", "ชุดขับข้อศอก": "Elbow drive", "ชุดขับข้อมือ": "Wrist drive", "มือคีบ + กล้อง": "Gripper + camera",
    "หน้า": "front", "หลัง": "rear", "ซ้าย": "left", "ขวา": "right",
    "ขนาดท่อแขน": "Arm tube size", "ความยาวแขน": "Arm length", "ขนาดฐานรถ": "Base size", "ท่าแขน": "Arm pose",
    "เหยียดตรงไปหน้า": "Straight, forward", "เหยียดตรงออกข้าง": "Straight, sideways", "งอศอกไปหน้า": "Elbow bent, forward",
    "งอศอกออกข้าง": "Elbow bent, sideways", "ยกเก็บเหนือตัวรถ": "Folded over the body",
    "ขนาดท่อเท่ากัน เปลี่ยนวัสดุ · ★ = เบาที่สุดที่ผ่าน": "Same tubes, different material · ★ = lightest that passes",
    "ท่อใหญ่แต่บางแข็งกว่าท่อเล็กหนาที่น้ำหนักเท่ากัน · ★ = เบาที่สุดที่ผ่าน":
        "At equal mass a wide thin tube is stiffer than a small thick one · ★ = lightest that passes",
    "แขนยาวขึ้น แรงบิด ความเค้น และโอกาสคว่ำเพิ่มพร้อมกัน · ★ = ยาวที่สุดที่ผ่าน":
        "A longer arm raises torque, stress and tip-over risk together · ★ = longest that passes",
    "ฐานกว้าง/ยาวขึ้นทรงตัวดีขึ้นแต่เข้าประตูและเลี้ยวยากขึ้น · ★ = เล็กที่สุดที่ผ่าน":
        "A bigger base is more stable but harder to turn and fit through doors · ★ = smallest that passes",
    "น้ำหนักยกเท่าเดิม เปลี่ยนท่าและทิศ · ดูว่าท่าใดเสี่ยงสุดก่อนสั่งหุ่นยนต์จริง":
        "Same payload, different poses: find the riskiest one before commanding the real robot",
})
