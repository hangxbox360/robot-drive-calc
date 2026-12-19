"""
frame_fem.py — ไฟไนต์เอลิเมนต์ของโครงเฟรม 3 มิติ (คาน Euler–Bernoulli 2 โหนด โหนดละ 6 องศาอิสระ)

ใช้ Python ล้วน ไม่ต้องมี numpy · หน่วย SI ทั้งหมด (m, N, Pa)
  Section  หน้าตัดท่อกลม/ท่อเหลี่ยม  ·  Frame  เก็บโหนด ชิ้นส่วน จุดรองรับ แล้ว solve()
ขอบเขต: วัสดุยืดหยุ่นเชิงเส้น การโก่งน้อย ไม่รวมรอยเชื่อม สลัก ความเค้นรวมที่รู เจาะ และการโก่งเดาะ
"""
import math
from dataclasses import dataclass

import watermark
WM = watermark.require("ffc4630ae4941800cd845021")


@dataclass(frozen=True)
class Material:
    name: str
    E: float                                     # Pa
    G: float
    rho: float                                   # kg/m³
    sy: float                                    # ความเค้นคราก Pa
    su: float = 0.0                              # ความเค้นที่ขาด Pa


@dataclass(frozen=True)
class Section:
    """ท่อ: od = ขนาดนอก, t = ความหนา (m) · square = ท่อเหลี่ยม"""
    od: float
    t: float
    square: bool = False

    @property
    def inner(self):
        return max(0.0, self.od - 2 * self.t)

    @property
    def A(self):
        k = 1.0 if self.square else math.pi / 4
        return k * (self.od ** 2 - self.inner ** 2)

    @property
    def I(self):                                 # noqa: E743 — สัญลักษณ์มาตรฐาน
        k = 1 / 12 if self.square else math.pi / 64
        return k * (self.od ** 4 - self.inner ** 4)

    @property
    def J(self):
        return (self.od - self.t) ** 3 * self.t if self.square else 2 * self.I

    def stress(self, f, at=1.0):
        """แรงภายใน [N, Vy, Vz, T, My, Mz] → (ความเค้นตั้งฉากสูงสุด, von Mises) Pa
        รวมค่าสูงสุดของดัด บิด และเฉือนไว้ที่จุดเดียวกัน จึงเป็นค่าด้านปลอดภัย"""
        n, vy, vz, t, my, mz = f
        c = self.od / 2
        m = abs(my) + abs(mz) if self.square else math.hypot(my, mz)     # ท่อเหลี่ยม: มุมรับสองแกนพร้อมกัน
        sigma = abs(n) / self.A + m * c / self.I
        tau = abs(t) / (2 * (self.od - self.t) ** 2 * self.t) if self.square else abs(t) * c / self.J
        tau += 2 * math.hypot(vy, vz) / self.A
        return sigma, math.sqrt(sigma ** 2 + 3 * tau ** 2)


    def rim(self, theta):
        """จุดบนผิวนอกที่มุม theta (0 = ด้าน z, 90° = ด้าน y) → (y, z) เมตร"""
        s, c = math.sin(theta), math.cos(theta)
        r = self.od / 2 / (max(abs(s), abs(c)) if self.square else 1.0)
        return r * s, r * c

    def stress_at(self, f, theta):
        """แรงภายในบนหน้าตัด → (ความเค้นตั้งฉาก + ดึง / − อัด, von Mises) ที่ผิวมุม theta
        ค่าสูงสุดรอบหน้าตัดเท่ากับ stress() (ใช้ความเค้นเฉือนค่าด้านปลอดภัยเดียวกัน)"""
        n, vy, vz, t, my, mz = f
        y, z = self.rim(theta)
        sigma = n / self.A + (my * z - mz * y) / self.I
        tau = abs(t) / (2 * (self.od - self.t) ** 2 * self.t) if self.square else abs(t) * self.od / 2 / self.J
        tau += 2 * math.hypot(vy, vz) / self.A
        return sigma, math.sqrt(sigma ** 2 + 3 * tau ** 2)


# ---------------------------------------------------------------- เวกเตอร์
def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def unit(a):
    n = math.sqrt(dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


def local_axes(a, b, side):
    """แกนของชิ้นส่วน: x ตามยาว, y ใกล้ทิศ side ที่สุด, z = x × y"""
    x = unit(sub(b, a))
    k = dot(side, x)
    y = unit(tuple(s - k * c for s, c in zip(side, x)))
    return x, y, cross(x, y)


def stiffness(mat, sec, L):
    """เมทริกซ์ความแข็ง 12×12 ในแกนของชิ้นส่วน (ลำดับ u v w θx θy θz ของสองปลาย)"""
    k = [[0.0] * 12 for _ in range(12)]

    def put(i, j, v):
        k[i][j] = k[j][i] = v
    ea, gj, ei = mat.E * sec.A / L, mat.G * sec.J / L, mat.E * sec.I
    a, b, c, d = 12 * ei / L ** 3, 6 * ei / L ** 2, 4 * ei / L, 2 * ei / L
    for i, v in ((0, ea), (3, gj)):
        put(i, i, v), put(i + 6, i + 6, v), put(i, i + 6, -v)
    for w, th, s in ((1, 5, 1), (2, 4, -1)):     # ดัดรอบ z และรอบ y (เครื่องหมายตรงข้าม)
        put(w, w, a), put(w + 6, w + 6, a), put(w, w + 6, -a)
        put(th, th, c), put(th + 6, th + 6, c), put(th, th + 6, d)
        put(w, th, s * b), put(w, th + 6, s * b), put(w + 6, th, -s * b), put(w + 6, th + 6, -s * b)
    return k


class Singular(ValueError):
    """โครงไม่มั่นคง (จุดรองรับไม่พอ)"""


class Frame:
    def __init__(self):
        self.nodes = []                          # (x, y, z)
        self.elems = []                          # dict: i, j, mat, sec, side, tag, rigid
        self.springs = {}                        # หมายเลของศาอิสระ → ความแข็งสปริง N/m

    def node(self, p):
        self.nodes.append(tuple(map(float, p)))
        return len(self.nodes) - 1

    def add(self, i, j, mat, sec, side, tag="", rigid=False):
        """rigid = ชิ้นต่อเสมือนแข็งเกร็ง (ไม่คิดความเค้นและน้ำหนัก)"""
        self.elems.append({"i": i, "j": j, "mat": mat, "sec": sec, "side": side, "tag": tag, "rigid": rigid})

    def line(self, i, j, n, mat, sec, side, tag):
        """แบ่งช่วง i → j เป็น n ชิ้น คืนหมายเลขโหนดทั้งหมดตามลำดับ"""
        a, b = self.nodes[i], self.nodes[j]
        ids = [i] + [self.node(tuple(p + (q - p) * k / n for p, q in zip(a, b))) for k in range(1, n)] + [j]
        for p, q in zip(ids, ids[1:]):
            self.add(p, q, mat, sec, side, tag)
        return ids

    def length(self, e):
        return math.dist(self.nodes[e["i"]], self.nodes[e["j"]])

    def mass(self, e):
        return 0.0 if e["rigid"] else e["mat"].rho * e["sec"].A * self.length(e)

    # ------------------------------------------------------------ แก้สมการ
    def _element(self, e):
        """(k ในแกนชิ้นส่วน, แกน 3 ทิศ, องศาอิสระรวม 12 ตัว)"""
        a, b = self.nodes[e["i"]], self.nodes[e["j"]]
        dofs = [6 * e["i"] + k for k in range(6)] + [6 * e["j"] + k for k in range(6)]
        return stiffness(e["mat"], e["sec"], self.length(e)), local_axes(a, b, e["side"]), dofs

    def assemble(self):
        """เมทริกซ์รวมแบบเบาบาง เก็บเฉพาะครึ่งบน: rows[i] = {j: ค่า} (j ≥ i)"""
        rows = [{} for _ in range(6 * len(self.nodes))]
        for e in self.elems:
            k, R, dofs = self._element(e)
            # K = Tᵀ k T โดย T มีบล็อก R ขนาด 3×3 สี่บล็อก
            kt = [[sum(k[i][3 * (j // 3) + m] * R[m][j % 3] for m in range(3)) for j in range(12)] for i in range(12)]
            for i in range(12):
                for j in range(12):
                    if dofs[j] >= dofs[i]:
                        v = sum(R[m][i % 3] * kt[3 * (i // 3) + m][j] for m in range(3))
                        if v:
                            r = rows[dofs[i]]
                            r[dofs[j]] = r.get(dofs[j], 0.0) + v
        for i, s in self.springs.items():
            rows[i][i] = rows[i].get(i, 0.0) + s
        return rows

    def solve(self, loads):
        """loads = รายการเวกเตอร์แรง (แต่ละตัวยาว 6 × จำนวนโหนด) → การเคลื่อนตัวของแต่ละกรณี (LDLᵀ แบบเบาบาง)"""
        U = self.assemble()
        n = len(U)
        top = max(r[i] for i, r in enumerate(U) if i in r)
        X = [list(f) for f in loads]
        for k in range(n):
            row = U[k]
            p = row.get(k, 0.0)
            if p < top * 1e-13:
                raise Singular("structure is not stable")
            items = [(j, v) for j, v in row.items() if j > k]
            for i, v in items:
                f = v / p
                ri = U[i]
                for j, w in items:
                    if j >= i:
                        ri[j] = ri.get(j, 0.0) - f * w
                for x in X:
                    x[i] -= f * x[k]
        for x in X:
            for k in range(n - 1, -1, -1):
                row = U[k]
                x[k] = (x[k] - sum(v * x[j] for j, v in row.items() if j > k)) / row[k]
        return X

    def end_forces(self, u):
        """แรงภายในที่ปลายทั้งสองของทุกชิ้น → [(แรงปลาย i, แรงปลาย j)] แต่ละตัว [N, Vy, Vz, T, My, Mz]"""
        out = []
        for e in self.elems:
            k, R, dofs = self._element(e)
            d = [u[x] for x in dofs]
            loc = [sum(R[i % 3][m] * d[3 * (i // 3) + m] for m in range(3)) for i in range(12)]
            f = [sum(a * b for a, b in zip(row, loc)) for row in k]
            out.append(([-v for v in f[:6]], f[6:]))
        return out
