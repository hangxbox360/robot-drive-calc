"""
mini_lab.py — ตัวแปลคำสั่งแบบ MATLAB ขนาดเล็ก (ไม่มีหน้าจอ ไม่ใช้ eval จึงรันได้แต่คำสั่งคำนวณ)

รองรับ: ตัวแปร · เมทริกซ์ [1 2; 3 4] · ช่วง 0:0.5:10 · + - * / \\ ^ .* ./ .^ ' · == ~= < <= > >= & | ~
        การอ้าง A(2,1) A(:,1) A(end) · ฟังก์ชันใน FUNCS · plot(x, y, 'r--', ...) title xlabel ylabel legend hold
        หลายคำสั่งต่อบรรทัดคั่นด้วย ; หรือ ,  · ; ท้ายคำสั่ง = ไม่พิมพ์ผล · % = หมายเหตุ
ไม่รองรับ: if / for / function / ไฟล์ .m / จำนวนเชิงซ้อน (ใช้การคำนวณทั้งเวกเตอร์แทน for)

ค่าทุกค่าเป็นเมทริกซ์ (list ของแถว) ตัวเลขเดี่ยว = 1×1 · ข้อความเป็น str
"""
import math
import re

import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

MAX_CELLS = 200_000                              # กันเมทริกซ์ใหญ่จนโปรแกรมค้าง


class LabError(Exception):
    """ข้อผิดพลาดของคำสั่ง (ข้อความไทย, อังกฤษ)"""

    def __init__(self, th, en):
        super().__init__(en)
        self.th, self.en = th, en


# ---------------------------------------------------------------- เมทริกซ์
def scalar(v):
    return [[float(v)]]


def size(a):
    return len(a), len(a[0]) if a else 0


def num(a):
    """เมทริกซ์ 1×1 → ตัวเลข"""
    if isinstance(a, str) or size(a) != (1, 1):
        raise LabError("ต้องเป็นตัวเลขเดี่ยว", "a single number is needed here")
    return a[0][0]


def flat(a):
    if isinstance(a, str):
        raise LabError("ใช้ข้อความในที่ที่ต้องเป็นตัวเลข", "text used where a number is needed")
    return [x for r in a for x in r]


def column_order(a):
    return [a[i][j] for j in range(size(a)[1]) for i in range(len(a))]


def check(n):
    if n > MAX_CELLS:
        raise LabError("เมทริกซ์ใหญ่เกินไป", "matrix is too large")


def same_shape(a, b, fn):
    """ทำทีละช่อง ขยายแถว/คอลัมน์เดี่ยวให้พอดีอัตโนมัติ"""
    flat(a), flat(b)
    (r1, c1), (r2, c2) = size(a), size(b)
    if (r1 != r2 and 1 not in (r1, r2)) or (c1 != c2 and 1 not in (c1, c2)):
        raise LabError(f"ขนาดไม่ตรงกัน: {r1}×{c1} กับ {r2}×{c2}", f"sizes do not match: {r1}×{c1} and {r2}×{c2}")
    R, C = max(r1, r2) if r1 and r2 else 0, max(c1, c2) if c1 and c2 else 0
    check(R * C)
    return [[fn(a[i if r1 > 1 else 0][j if c1 > 1 else 0], b[i if r2 > 1 else 0][j if c2 > 1 else 0])
             for j in range(C)] for i in range(R)]


def transpose(a):
    flat(a)
    return [list(r) for r in zip(*a)]


def matmul(a, b):
    flat(a), flat(b)
    if size(a) == (1, 1) or size(b) == (1, 1):
        return same_shape(a, b, lambda x, y: x * y)
    if size(a)[1] != size(b)[0]:
        raise LabError(f"คูณเมทริกซ์ไม่ได้: {size(a)[0]}×{size(a)[1]} กับ {size(b)[0]}×{size(b)[1]} (คูณทีละช่องใช้ .*)",
                       f"cannot multiply {size(a)[0]}×{size(a)[1]} by {size(b)[0]}×{size(b)[1]} (use .* for elementwise)")
    check(size(a)[0] * size(b)[1])
    t = transpose(b)
    return [[sum(x * y for x, y in zip(r, c)) for c in t] for r in a]


def _eliminate(a, b):
    """Gauss พร้อมสลับแถว → (คำตอบของ a x = b, det a)"""
    n = len(a)
    if size(a) != (n, n) or len(b) != n:
        raise LabError("ต้องเป็นเมทริกซ์จัตุรัสและจำนวนแถวตรงกัน", "a square matrix with matching rows is needed")
    m, det = [list(r) + list(s) for r, s in zip(a, b)], 1.0
    big = max((abs(x) for r in a for x in r), default=0.0)
    for k in range(n):
        p = max(range(k, n), key=lambda i: abs(m[i][k]))
        if abs(m[p][k]) <= big * 1e-14:
            return None, 0.0
        if p != k:
            m[k], m[p], det = m[p], m[k], -det
        det *= m[k][k]
        for i in range(n):
            if i != k:
                f = m[i][k] / m[k][k]
                m[i] = [x - f * y for x, y in zip(m[i], m[k])]
    return [[x / m[k][k] for x in m[k][n:]] for k in range(n)], det


def solve(a, b):
    flat(a), flat(b)
    x, _d = _eliminate(a, b)
    if x is None:
        raise LabError("เมทริกซ์เอกฐาน แก้ไม่ได้", "matrix is singular")
    return x


def eye(n):
    n = int(n)
    check(n * n)
    return [[float(i == j) for j in range(n)] for i in range(n)]


def power(a, p):
    if size(a) == (1, 1) and size(p) == (1, 1):
        return same_shape(a, p, _pow)
    n = num(p)
    if n != int(n) or size(a)[0] != size(a)[1]:
        raise LabError("^ ใช้กับเมทริกซ์จัตุรัสและเลขจำนวนเต็ม (ทีละช่องใช้ .^)",
                       "^ needs a square matrix and an integer (use .^ for elementwise)")
    if abs(n) > 1000:
        raise LabError("เลขชี้กำลังมากเกินไป", "exponent is too large")
    base, out = (solve(a, eye(len(a))) if n < 0 else a), eye(len(a))
    for _ in range(abs(int(n))):
        out = matmul(out, base)
    return out


def _pow(x, y):
    r = x ** y
    if isinstance(r, complex):
        raise LabError("ผลเป็นจำนวนเชิงซ้อน ไม่รองรับ", "the result is complex, which is not supported")
    return r


def _div(x, y):
    if y == 0:
        return math.nan if x == 0 else math.copysign(math.inf, x)
    return x / y


# ---------------------------------------------------------------- ฟังก์ชัน
def _each(fn):
    return lambda a: [[fn(x) for x in r] for r in a] if flat(a) is not None else a


def _reduce(fn):
    """รวมทั้งเวกเตอร์ หรือทีละคอลัมน์ถ้าเป็นเมทริกซ์ (แบบ MATLAB)"""
    def run(a):
        v = flat(a)
        if not v:
            return scalar(0)
        return scalar(fn(v)) if 1 in size(a) else [[fn(list(c)) for c in zip(*a)]]
    return run


def _minmax(fn):
    red = _reduce(fn)
    return lambda a, b=None: red(a) if b is None else same_shape(a, b, lambda x, y: fn((x, y)))


def _cumsum(a):
    s, out = 0.0, []
    for x in flat(a):
        s += x
        out.append(s)
    return [out] if len(a) == 1 else [[x] for x in out]


def _linspace(a, b, n=None):
    a, b, n = num(a), num(b), int(num(n)) if n else 100
    check(n)
    return [[a + (b - a) * i / max(n - 1, 1) for i in range(n)]]


def _fill(v):
    def make(r=None, c=None):
        r = int(num(r)) if r else 1
        c = int(num(c)) if c else r
        check(r * c)
        return [[v] * c for _ in range(r)]
    return make


def _cross(a, b):
    x, y = flat(a), flat(b)
    if len(x) != 3 or len(y) != 3:
        raise LabError("cross ใช้เวกเตอร์ 3 ตัว", "cross needs 3-element vectors")
    v = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    return [v] if len(a) == 1 else [[t] for t in v]


def _interp1(x, y, q):
    xs, ys = flat(x), flat(y)

    def at(v):
        for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
            if min(x0, x1) <= v <= max(x0, x1) and x0 != x1:
                return y0 + (y1 - y0) * (v - x0) / (x1 - x0)
        return math.nan
    return _each(at)(q)


def _trapz(x, y):
    a, b = flat(x), flat(y)
    return scalar(sum((p + q) / 2 * (v - u) for u, v, p, q in zip(a, a[1:], b, b[1:])))


def _find(a):
    return [[float(i + 1) for i, x in enumerate(column_order(a)) if x]]


FUNCS = {
    **{n: _each(f) for n, f in {
        "sin": math.sin, "cos": math.cos, "tan": math.tan, "asin": math.asin, "acos": math.acos, "atan": math.atan,
        "sind": lambda x: math.sin(math.radians(x)), "cosd": lambda x: math.cos(math.radians(x)),
        "tand": lambda x: math.tan(math.radians(x)), "sinh": math.sinh, "cosh": math.cosh, "tanh": math.tanh,
        "sqrt": math.sqrt, "exp": math.exp, "log": math.log, "log10": math.log10, "abs": abs,
        "round": lambda x: float(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1), "floor": lambda x: float(math.floor(x)),
        "ceil": lambda x: float(math.ceil(x)), "sign": lambda x: float((x > 0) - (x < 0)),
        "deg2rad": math.radians, "rad2deg": math.degrees}.items()},
    "atan2": lambda a, b: same_shape(a, b, math.atan2), "mod": lambda a, b: same_shape(a, b, lambda x, y: x % y if y else x),
    "sum": _reduce(sum), "prod": _reduce(math.prod), "mean": _reduce(lambda v: sum(v) / len(v)),
    "std": _reduce(lambda v: math.sqrt(sum((x - sum(v) / len(v)) ** 2 for x in v) / max(len(v) - 1, 1))),
    "max": _minmax(max), "min": _minmax(min), "cumsum": _cumsum, "norm": lambda a: scalar(math.hypot(*flat(a))),
    "dot": lambda a, b: scalar(sum(x * y for x, y in zip(flat(a), flat(b)))), "cross": _cross,
    "inv": lambda a: solve(a, eye(len(a))), "det": lambda a: scalar(_eliminate(a, eye(len(a)))[1]),
    "transpose": transpose, "eye": lambda n: eye(num(n)), "zeros": _fill(0.0), "ones": _fill(1.0),
    "linspace": _linspace, "size": lambda a: [[float(x) for x in size(a)]], "numel": lambda a: scalar(len(flat(a))),
    "length": lambda a: scalar(max(size(a))), "interp1": _interp1, "trapz": _trapz, "find": _find,
    "diff": lambda a: [[q - p for p, q in zip(flat(a), flat(a)[1:])]], "sort": lambda a: [sorted(flat(a))],
}
CONST = {"pi": math.pi, "e": math.e, "inf": math.inf, "Inf": math.inf, "nan": math.nan, "NaN": math.nan, "eps": 2 ** -52}

# ---------------------------------------------------------------- แยกคำ
TOKEN = re.compile(r"""(?P<num>(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?)|(?P<name>[A-Za-z_]\w*)
    |(?P<op>\.\*|\./|\.\^|\.'|==|~=|<=|>=|&&|\|\||[-+*/\\^()\[\],;:=<>&|~'])|(?P<sp>[ \t]+)|(?P<nl>\n)""", re.X)


def tokenize(text):
    """[(ชนิด, ค่า, มีช่องว่างนำหน้า)] · ' หลังค่า = transpose, ที่อื่น = เริ่มข้อความ"""
    out, i, space = [], 0, False
    while i < len(text):
        ch = text[i]
        if ch == "%":
            while i < len(text) and text[i] != "\n":
                i += 1
            continue
        after_value = out and not space and (out[-1][0] in ("num", "name", "str") or out[-1][1] in (")", "]", "'", ".'"))
        if ch == '"' or (ch == "'" and not after_value):
            j = text.find(ch, i + 1)
            if j < 0 or "\n" in text[i:j]:
                raise LabError("ไม่ได้ปิดเครื่องหมายคำพูด", "missing closing quote")
            out.append(("str", text[i + 1:j], space))
            i, space = j + 1, False
            continue
        m = TOKEN.match(text, i)
        if not m:
            raise LabError(f"ไม่รู้จักอักขระ “{ch}”", f"unexpected character “{ch}”")
        i = m.end()
        if m.lastgroup == "sp" or m.group("sp"):
            space = True
            continue
        kind = next(k for k in ("num", "name", "op", "nl") if m.group(k))
        out.append((kind, m.group(), space))
        space = False
    return out + [("end", "", space)]


# ---------------------------------------------------------------- ตัวแปล
class Lab:
    """workspace หนึ่งชุด · run(text) → ข้อความผล · figure = กราฟล่าสุด"""

    def __init__(self, funcs=None):
        self.vars = {}
        self.funcs = {**FUNCS, **(funcs or {})}
        self.out = []
        self.reset_figure()

    def reset_figure(self):
        self.figure = {"lines": [], "title": "", "xlabel": "", "ylabel": "", "legend": [], "hold": False}
        self.plotted = False

    # ------------------------------------------------------------ คำสั่ง
    def run(self, text):
        """รันทุกคำสั่ง คืนข้อความผล (หยุดที่คำสั่งแรกที่ผิด แล้วโยน LabError)"""
        self.out, self.plotted = [], False
        self.tok, self.k = tokenize(text), 0
        try:
            while self.peek()[0] != "end":
                if self.peek()[1] in (";", ",", "\n"):
                    self.k += 1
                    continue
                self.statement()
        except RecursionError:
            raise LabError("คำสั่งซ้อนกันลึกเกินไป", "expression is nested too deeply") from None
        except (OverflowError, ValueError) as e:
            raise LabError(f"คำนวณไม่ได้: ค่าอยู่นอกช่วงของฟังก์ชัน ({e})", f"value outside the function's range ({e})") from None
        return "\n".join(self.out)

    def peek(self, n=0):
        return self.tok[min(self.k + n, len(self.tok) - 1)]

    def take(self, value=None):
        t = self.peek()
        if value is not None and t[1] != value:
            got = t[1].strip() or "จบบรรทัด"
            raise LabError(f"ต้องมี “{value}” แต่พบ “{got}”", f"expected “{value}” before “{t[1].strip() or 'end of line'}”")
        self.k += 1
        return t

    def statement(self):
        t, nx = self.peek(), self.peek(1)
        if t[0] == "name" and t[1] in ("hold", "grid", "axis", "format", "close", "clc", "clear", "who", "whos", "figure") \
                and nx[1] != "=":
            return self.command()
        if t[0] == "name" and nx[1] == "=":
            self.k += 2
            name, val = t[1], self.expr()
            self.vars[name] = val
        else:
            name, val = "ans", self.expr()
            if t[0] == "name" and t[1] in self.vars and self.k and self.tok[self.k - 1] is t:
                name = t[1]
            elif val is not None:
                self.vars["ans"] = val
        end = self.peek()
        if end[1] not in (";", ",", "\n") and end[0] != "end":
            raise LabError(f"ไม่เข้าใจ “{end[1]}” ตรงนี้", f"unexpected “{end[1]}”")
        if end[1] != ";" and val is not None:
            self.out.append(show(name, val))

    def command(self):
        """คำสั่งแบบคำ: hold on, clear, who"""
        words = []
        while self.peek()[1] not in (";", ",", "\n") and self.peek()[0] != "end":
            words.append(self.take()[1])
        if words[0] == "hold":
            self.figure["hold"] = (words[1] == "on") if len(words) > 1 else not self.figure["hold"]
        elif words[0] in ("figure", "close"):
            self.reset_figure()
            self.plotted = True
        elif words[0] == "clear":
            for n in words[1:] or list(self.vars):
                self.vars.pop(n, None)
        elif words[0] in ("who", "whos"):
            self.out += [f"  {n:12s} " + (f"'{v}'" if isinstance(v, str) else "%d×%d" % size(v))
                         for n, v in sorted(self.vars.items())]
        elif words[0] == "clc":
            self.out.append("\f")

    # ------------------------------------------------------------ นิพจน์ (ลำดับความสำคัญแบบ MATLAB)
    LEVELS = (("||", "|"), ("&&", "&"), ("==", "~=", "<", "<=", ">", ">="))
    COMPARE = {"==": lambda x, y: x == y, "~=": lambda x, y: x != y, "<": lambda x, y: x < y, "<=": lambda x, y: x <= y,
               ">": lambda x, y: x > y, ">=": lambda x, y: x >= y, "|": lambda x, y: bool(x or y),
               "&": lambda x, y: bool(x and y)}

    def expr(self, level=0):
        if level == len(self.LEVELS):
            return self.range()
        a = self.expr(level + 1)
        while self.peek()[1] in self.LEVELS[level] and self.peek()[0] == "op" and not self._splits():
            fn = self.COMPARE[self.take()[1].replace("||", "|").replace("&&", "&")]
            a = same_shape(a, self.expr(level + 1), lambda x, y, f=fn: float(f(x, y)))
        return a

    def range(self):
        a = self.additive()
        if self.peek()[1] != ":" or self.peek()[0] != "op" or self.peek(1)[1] in (")", ","):
            return a
        self.take()
        b = self.additive()
        step = 1.0
        if self.peek()[1] == ":":
            self.take()
            step, b = num(b), self.additive()
        lo, hi = num(a), num(b)
        if step == 0 or (hi - lo) / step < 0:
            return [[]]
        n = (hi - lo) / step
        check(n)
        return [[lo + step * i for i in range(int(n + 1e-9) + 1)]]

    def _splits(self):
        """ใน [ ]: “1 -2” = สองค่า แต่ “1 - 2” และ “1-2” = ลบกัน"""
        t, nx = self.peek(), self.peek(1)
        return self.in_matrix and t[1] in ("+", "-", "~") and t[2] and not nx[2]

    in_matrix = False

    def additive(self):
        a = self.term()
        while self.peek()[0] == "op" and self.peek()[1] in ("+", "-") and not self._splits():
            op = self.take()[1]
            a = same_shape(a, self.term(), (lambda x, y: x + y) if op == "+" else (lambda x, y: x - y))
        return a

    def term(self):
        a = self.unary()
        while self.peek()[0] == "op" and self.peek()[1] in ("*", "/", "\\", ".*", "./"):
            op = self.take()[1]
            b = self.unary()
            if op == "*":
                a = matmul(a, b)
            elif op == ".*":
                a = same_shape(a, b, lambda x, y: x * y)
            elif op == "./" or (op == "/" and size(b) == (1, 1)):
                a = same_shape(a, b, _div)
            elif op == "/":                      # a / b = (bᵀ \ aᵀ)ᵀ
                a = transpose(solve(transpose(b), transpose(a)))
            else:
                a = same_shape(b, a, _div) if size(a) == (1, 1) else solve(a, b)
        return a

    def unary(self):
        if self.peek()[0] == "op" and self.peek()[1] in ("-", "+", "~"):
            op = self.take()[1]
            v = self.unary()
            return _each({"-": lambda x: -x, "+": lambda x: x, "~": lambda x: float(not x)}[op])(v)
        return self.power()

    def power(self):
        a = self.postfix()
        while self.peek()[0] == "op" and self.peek()[1] in ("^", ".^"):
            op = self.take()[1]
            neg = 1
            while self.peek()[1] in ("-", "+"):
                neg *= -1 if self.take()[1] == "-" else 1
            b = same_shape(self.postfix(), scalar(neg), lambda x, y: x * y)
            a = power(a, b) if op == "^" else same_shape(a, b, _pow)
        return a

    def postfix(self):
        a = self.atom()
        while self.peek()[0] == "op" and self.peek()[1] in ("'", ".'"):
            self.take()
            a = transpose(a)
        return a

    def atom(self):
        kind, val, _sp = t = self.peek()
        if kind == "num":
            self.take()
            return scalar(float(val))
        if kind == "str":
            self.take()
            return val
        if val == "(":
            self.take()
            keep, self.in_matrix = self.in_matrix, False
            v = self.expr()
            self.take(")")
            self.in_matrix = keep
            return v
        if val == "[":
            return self.matrix()
        if kind == "name":
            self.take()
            return self.name(val)
        what = t[1].strip() or "จบบรรทัด"
        raise LabError(f"ต้องมีค่าก่อน “{what}”", f"a value is missing before “{t[1].strip() or 'end of line'}”")

    def matrix(self):
        self.take("[")
        keep, self.in_matrix = self.in_matrix, True
        rows, row = [], []

        def close_row():
            if not row:
                return
            n = {len(x) for x in row}
            if len(n) > 1:
                raise LabError("จำนวนแถวในเมทริกซ์ไม่เท่ากัน", "matrix parts have different row counts")
            rows.extend([sum((x[i] for x in row), []) for i in range(n.pop())])
            row.clear()
        while self.peek()[1] != "]":
            if self.peek()[0] == "end":
                raise LabError("ไม่ได้ปิดวงเล็บ ]", "missing ]")
            if self.peek()[1] in (";", "\n"):
                self.take()
                close_row()
            elif self.peek()[1] == ",":
                self.take()
            else:
                v = self.expr()
                flat(v)
                row.append(v)
        close_row()
        self.take("]")
        self.in_matrix = keep
        if len({len(r) for r in rows}) > 1:
            raise LabError("แต่ละแถวของเมทริกซ์ต้องยาวเท่ากัน", "matrix rows must have the same length")
        return rows or [[]]

    def arguments(self, target=None):
        """ค่าในวงเล็บ · target = เมทริกซ์ที่กำลังอ้าง (ให้ใช้ : และ end ได้)"""
        self.take("(")
        keep, self.in_matrix, out = self.in_matrix, False, []
        old_end = self.vars.get("end")
        while self.peek()[1] != ")":
            if self.peek()[1] == ":" and self.peek(1)[1] in (")", ","):
                self.take()
                out.append(":")
            else:
                if target is not None:
                    two = out or self._has_comma()
                    dims = size(target)
                    self.vars["end"] = scalar(dims[len(out)] if two and len(out) < 2 else dims[0] * dims[1])
                out.append(self.expr())
            if self.peek()[1] == ",":
                self.take()
            elif self.peek()[1] != ")":
                self.take(")")
        self.take(")")
        self.in_matrix = keep
        self.vars.pop("end", None)
        if old_end is not None:
            self.vars["end"] = old_end
        return out

    def _has_comma(self):
        depth, j = 0, self.k
        while j < len(self.tok):
            v = self.tok[j][1]
            depth += (v in ("(", "[")) - (v in (")", "]"))
            if depth < 0:
                return False
            if v == "," and depth == 0:
                return True
            j += 1
        return False

    def name(self, name):
        called = self.peek()[1] == "(" and self.peek()[0] == "op" and not (self.in_matrix and self.peek()[2])
        if name in self.vars:
            return self.index(self.vars[name], self.arguments(self.vars[name])) if called else self.vars[name]
        if name in CONST:
            return scalar(CONST[name])
        args = self.arguments() if called else []
        if name in ("plot", "bar"):
            return self.plot(args, name)
        if name in ("title", "xlabel", "ylabel"):
            self.figure[name] = str(args[0]) if args else ""
            self.plotted = True
            return None
        if name == "legend":
            self.figure["legend"] = [str(a) for a in args]
            self.plotted = True
            return None
        if name == "disp":
            self.out.append(args[0] if args and isinstance(args[0], str) else body(args[0]) if args else "")
            return None
        if name not in self.funcs:
            raise LabError(f"ไม่รู้จัก “{name}”", f"unknown name “{name}”")
        try:
            return self.funcs[name](*args)
        except TypeError:
            raise LabError(f"{name}: จำนวนค่าที่ใส่ไม่ถูกต้อง", f"{name}: wrong number of inputs") from None

    def index(self, a, args):
        if isinstance(a, str):
            raise LabError("อ้างตำแหน่งในข้อความไม่ได้", "text cannot be indexed")

        def pick(sel, n):
            if sel == ":":
                return list(range(n))
            idx = [int(x) - 1 for x in flat(sel)]
            if any(not 0 <= i < n for i in idx):
                raise LabError(f"ตำแหน่งเกินขนาด (มี {n})", f"index out of range (size {n})")
            return idx
        if len(args) == 2:
            return [[a[i][j] for j in pick(args[1], size(a)[1])] for i in pick(args[0], len(a))]
        if len(args) != 1:
            raise LabError("อ้างได้ 1 หรือ 2 ตำแหน่ง", "use 1 or 2 indices")
        v = column_order(a)
        got = [v[i] for i in pick(args[0], len(v))]
        return [[x] for x in got] if args[0] == ":" or size(a)[1] == 1 else [got]

    def plot(self, args, kind):
        """plot(y) · plot(x, y) · plot(x, y, 'r--', x2, y2, 'b') · bar(x, y)"""
        if not self.figure["hold"]:
            self.figure.update(lines=[], title="", xlabel="", ylabel="", legend=[])
        i = 0
        while i < len(args):
            a = flat(args[i])
            if i + 1 < len(args) and not isinstance(args[i + 1], str):
                ys = args[i + 1]
                rows = ys if size(ys)[1] == len(a) else transpose(ys)      # หลายแถว = หลายเส้น
                if size(rows)[1] != len(a):
                    raise LabError(f"plot: x มี {len(a)} ค่า แต่ y มี {len(flat(ys))} ค่า",
                                   f"plot: x has {len(a)} values but y has {len(flat(ys))}")
                i += 2
            else:
                rows, a = [a], [float(k + 1) for k in range(len(a))]
                i += 1
            style = args[i] if i < len(args) and isinstance(args[i], str) else ""
            i += bool(style)
            self.figure["lines"] += [{"x": a, "y": list(r), "style": style, "kind": kind} for r in rows]
        self.plotted = True
        return None


# ---------------------------------------------------------------- แสดงผล
def fmt(x):
    if x != x or math.isinf(x):
        return "NaN" if x != x else ("Inf" if x > 0 else "-Inf")
    if x == int(x) and abs(x) < 1e7:
        return str(int(x))
    return f"{x:.4f}" if 1e-3 <= abs(x) < 1e5 else f"{x:.4e}"


def body(a, max_rows=20, max_cols=10):
    if isinstance(a, str):
        return a
    r, c = size(a)
    if not r or not c:
        return "    []"
    cells = [[fmt(x) for x in row[:max_cols]] for row in a[:max_rows]]
    w = max(len(x) for row in cells for x in row) + 3
    out = ["".join(x.rjust(w) for x in row) + (" …" if c > max_cols else "") for row in cells]
    return "\n".join(out + (["   …"] if r > max_rows else []))


def show(name, a):
    if isinstance(a, str):
        return f"{name} = '{a}'"
    if size(a) == (1, 1):
        return f"{name} = {fmt(a[0][0])}"
    return f"{name} =  ({size(a)[0]}×{size(a)[1]})\n{body(a)}"
