"""
gamepad.py — อ่านจอยเกมที่เสียบคอม (USB / Bluetooth) ด้วยไลบรารีมาตรฐานของ Python เท่านั้น

รองรับ
  * จอย Xbox และจอยที่เป็น XInput        → XInput (xinput1_4.dll)
  * จอย PS4 (DualShock 4) / PS5 (DualSense) และจอย HID ทั่วไป → winmm (joyGetPosEx)

ทุกจอยถูกแปลงเป็นชื่อปุ่มแบบ PlayStation เดียวกัน:
  แกน  lx, ly, rx, ry  (-1 … 1, ขึ้น/ขวา = +)   l2, r2 (0 … 1)
  ปุ่ม  L1 R1 L2 R2  cross circle square triangle  options share  L3 R3  up down left right
  (Xbox: LB = L1, RB = R1, LT = L2, RT = R2, A = cross, B = circle, X = square, Y = triangle,
   Start = options, Back = share)

ทดสอบจอย:  python gamepad.py [auto|ps4|xbox]   (แสดงค่าทุกปุ่ม/แกนแบบสด ๆ)
"""
import ctypes
import json
import os
import sys
import time

import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

DEAD = 0.12                     # deadzone ของแกนอนาล็อก
TRIGGER_ON = 0.35               # L2/R2 แบบอนาล็อก: กดเกินนี้ถือว่ากด
BUTTONS = ("L1", "R1", "L2", "R2", "cross", "circle", "square", "triangle", "options", "share",
           "L3", "R3", "up", "down", "left", "right")


# ชนิดจอยที่ผู้ใช้เลือก: ใช้ตัดสินว่าจะอ่านจอยแบบไหนก่อน และชื่อปุ่มที่แสดงบนจอ
STYLES = ("auto", "ps4", "xbox")
STYLE_NAMES = {"auto": "อัตโนมัติ", "ps4": "PS4 / PS5 (DualShock / DualSense)", "xbox": "Xbox"}
LABELS = {
    "ps4": {"L1": "L1", "R1": "R1", "L2": "L2", "R2": "R2", "cross": "✕", "circle": "○", "square": "□",
            "triangle": "△", "options": "Options", "share": "Share", "L3": "L3", "R3": "R3"},
    "xbox": {"L1": "LB", "R1": "RB", "L2": "LT", "R2": "RT", "cross": "A", "circle": "B", "square": "X",
             "triangle": "Y", "options": "Start", "share": "Back", "L3": "LS", "R3": "RS"},
}


STYLE_FILE = os.path.join(os.path.expanduser("~"), ".drive_sim_pad.json")


def load_style():
    """ชนิดจอยที่เลือกไว้ครั้งก่อน (ใช้ร่วมกันทั้งแบบจำลองหุ่นยนต์และโดรน)"""
    try:
        with open(STYLE_FILE, encoding="utf-8") as f:
            st = json.load(f).get("style", "auto")
        return st if st in STYLES else "auto"
    except (OSError, ValueError, AttributeError):
        return "auto"


def save_style(style):
    try:
        with open(STYLE_FILE, "w", encoding="utf-8") as f:
            json.dump({"style": style}, f)
    except OSError:
        pass


def label(button, style):
    """ชื่อปุ่มตามชนิดจอย เช่น label("L2", "xbox") = "LT" (auto = ชื่อแบบ PS4)"""
    return LABELS.get(style, LABELS["ps4"]).get(button, button)


def fmt(text, style):
    """แทน {L1} {R2} {triangle} … ในข้อความด้วยชื่อปุ่มของจอยที่เลือก"""
    return text.format(**LABELS.get(style, LABELS["ps4"]))


def dead(v, dz=DEAD):
    """ตัดค่าเล็ก ๆ ตอนปล่อยแกน แล้วปรับให้ยังไปถึง ±1 ได้"""
    if abs(v) < dz:
        return 0.0
    return max(-1.0, min(1.0, (abs(v) - dz) / (1 - dz))) * (1 if v > 0 else -1)


class PadState:
    """สถานะจอยหนึ่งเฟรม"""

    def __init__(self, lx=0.0, ly=0.0, rx=0.0, ry=0.0, l2=0.0, r2=0.0, buttons=(), name=""):
        self.lx, self.ly, self.rx, self.ry = dead(lx), dead(ly), dead(rx), dead(ry)
        self.l2, self.r2 = max(0.0, min(1.0, l2)), max(0.0, min(1.0, r2))
        b = set(buttons)
        if self.l2 > TRIGGER_ON:
            b.add("L2")
        if self.r2 > TRIGGER_ON:
            b.add("R2")
        self.buttons = frozenset(b)
        self.name = name

    def __getitem__(self, key):
        return key in self.buttons

    def __repr__(self):
        return (f"PadState(L({self.lx:+.2f},{self.ly:+.2f}) R({self.rx:+.2f},{self.ry:+.2f}) "
                f"L2 {self.l2:.2f} R2 {self.r2:.2f} {sorted(self.buttons)})")


class _Edges:
    """จำปุ่มเฟรมก่อน เพื่อบอกว่าปุ่มไหนเพิ่งถูกกด (กดครั้งเดียว ไม่ซ้ำทุกเฟรม)"""

    def __init__(self):
        self._prev = frozenset()

    def pressed(self, st):
        new = st.buttons - self._prev
        self._prev = st.buttons
        return new


# ------------------------------------------------------------------ XInput (Xbox)
class _XGamepad(ctypes.Structure):
    _fields_ = [("buttons", ctypes.c_ushort), ("lt", ctypes.c_ubyte), ("rt", ctypes.c_ubyte),
                ("lx", ctypes.c_short), ("ly", ctypes.c_short), ("rx", ctypes.c_short), ("ry", ctypes.c_short)]


class _XState(ctypes.Structure):
    _fields_ = [("packet", ctypes.c_ulong), ("pad", _XGamepad)]


_XBTN = {0x0001: "up", 0x0002: "down", 0x0004: "left", 0x0008: "right", 0x0010: "options", 0x0020: "share",
         0x0040: "L3", 0x0080: "R3", 0x0100: "L1", 0x0200: "R1", 0x1000: "cross", 0x2000: "circle",
         0x4000: "square", 0x8000: "triangle"}


def _load_xinput():
    if sys.platform != "win32":
        return None
    for dll in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
        try:
            return ctypes.WinDLL(dll)
        except OSError:
            pass
    return None


# ------------------------------------------------------------------ winmm (PS4 / PS5 / HID)
class _JoyInfoEx(ctypes.Structure):
    _fields_ = [(n, ctypes.c_ulong) for n in ("size", "flags", "x", "y", "z", "r", "u", "v", "buttons",
                                               "nbuttons", "pov", "res1", "res2")]


# DualShock 4 / DualSense ผ่าน DirectInput: ปุ่ม 1–14
_PSBTN = {0: "square", 1: "cross", 2: "circle", 3: "triangle", 4: "L1", 5: "R1", 6: "L2", 7: "R2",
          8: "share", 9: "options", 10: "L3", 11: "R3"}


def _axis(v):
    return (v - 32767.5) / 32767.5


class Gamepad:
    """ค้นหาจอยตัวแรกที่เสียบอยู่ แล้วอ่านสถานะด้วย read() (ไม่มีจอย = None)
    ค้นหาใหม่เองทุก ~2 วินาที จึงเสียบจอยทีหลังได้"""

    def __init__(self, style="auto"):
        self.style = style if style in STYLES else "auto"
        self.xinput = _load_xinput()
        try:
            self.winmm = ctypes.WinDLL("winmm") if sys.platform == "win32" else None
        except OSError:
            self.winmm = None
        self.kind, self.index, self.name = None, None, ""
        self._trig_ok = [False, False]       # แกนไก L2/R2 ของ winmm เชื่อถือได้แล้วหรือยัง
        self._next_scan = 0.0
        self.edges = _Edges()

    def set_style(self, style):
        """เปลี่ยนชนิดจอย แล้วค้นหาจอยใหม่ทันที"""
        self.style = style if style in STYLES else "auto"
        self.kind, self._next_scan = None, 0.0

    # ---------------------------------------------------------- ค้นหา
    def _scan(self):
        """PS4 = ลอง winmm (HID) ก่อน · Xbox/อัตโนมัติ = ลอง XInput ก่อน · ไม่เจอจึงลองอีกแบบ
        (จอย PS4 ที่ใช้ DS4Windows จะเป็น XInput จึงยังใช้ได้)"""
        self.kind = None
        order = (self._scan_winmm, self._scan_xinput) if self.style == "ps4" else (self._scan_xinput, self._scan_winmm)
        for f in order:
            if f():
                return

    def _scan_xinput(self):
        if self.xinput:
            for i in range(4):
                st = _XState()
                if self.xinput.XInputGetState(i, ctypes.byref(st)) == 0:
                    self.kind, self.index, self.name = "xinput", i, f"XInput #{i + 1}"
                    return True
        return False

    def _scan_winmm(self):
        if self.winmm:
            for i in range(min(16, self.winmm.joyGetNumDevs())):
                if self._joy(i) is not None:
                    self.kind, self.index, self.name = "winmm", i, f"HID (DirectInput) #{i + 1}"
                    self._trig_ok = [False, False]
                    return True
        return False

    def _joy(self, i):
        ji = _JoyInfoEx()
        ji.size = ctypes.sizeof(_JoyInfoEx)
        ji.flags = 0xFF                      # JOY_RETURNALL
        return ji if self.winmm.joyGetPosEx(i, ctypes.byref(ji)) == 0 else None

    def _trigger(self, k, raw, bit):
        """แรงกดไก 0–1 จากแกน V/U ของ winmm
        จอย DS4 รายงานแกนไกค้างที่ 32767 (= 0.5) จนกว่าจะกดไกนั้นครั้งแรก ถ้าเชื่อค่านี้
        โปรแกรมจะเห็น L2/R2 ถูกกดครึ่งหนึ่งทันทีที่เสียบจอย จึงใช้เฉพาะบิตปุ่มจนกว่าแกนจะขยับจริง"""
        if raw != 32767:
            self._trig_ok[k] = True
        if not self._trig_ok[k]:
            return 1.0 if bit else 0.0
        return raw / 65535

    # ---------------------------------------------------------- อ่าน
    def read(self):
        now = time.monotonic()
        if self.kind is None and now >= self._next_scan:
            self._next_scan = now + 2.0
            self._scan()
        if self.kind == "xinput":
            st = _XState()
            if self.xinput.XInputGetState(self.index, ctypes.byref(st)) != 0:
                self.kind = None
                return None
            p = st.pad
            btn = [n for m, n in _XBTN.items() if p.buttons & m]
            return PadState(p.lx / 32767, p.ly / 32767, p.rx / 32767, p.ry / 32767, p.lt / 255, p.rt / 255,
                            btn, self.name)
        if self.kind == "winmm":
            ji = self._joy(self.index)
            if ji is None:
                self.kind = None
                return None
            btn = [n for b, n in _PSBTN.items() if ji.buttons & (1 << b)]
            if ji.pov != 0xFFFF:             # ปุ่มลูกศร (hat) เป็นองศา × 100
                a = ji.pov / 100
                if a >= 315 or a <= 45:
                    btn.append("up")
                if 45 <= a <= 135:
                    btn.append("right")
                if 135 <= a <= 225:
                    btn.append("down")
                if 225 <= a <= 315:
                    btn.append("left")
            # DS4/DS5: X,Y = อนาล็อกซ้าย · Z,R = อนาล็อกขวา (Y ชี้ลง = + จึงกลับเครื่องหมาย)
            # V = แรงกด L2 · U = แรงกด R2 (0 = ปล่อย, 65535 = กดสุด) — ปุ่ม L2/R2 แบบกด/ไม่กดอ่านจากบิต 6/7 ด้วย
            return PadState(_axis(ji.x), -_axis(ji.y), _axis(ji.z), -_axis(ji.r),
                            self._trigger(0, ji.v, ji.buttons & 0x40), self._trigger(1, ji.u, ji.buttons & 0x80),
                            btn, self.name)
        return None


def read_page(page):
    """อ่านจอยของหน้าใน Robot Studio: หน้าที่เพิ่งกลับมาแสดงไม่รับคำสั่งจนกว่าจะปล่อยทุกปุ่มก่อน
    (กันปุ่มที่กดค้างมาจากหน้าอื่นทำให้ยิง เดินหน้า หรือขึ้นบินเอง)"""
    st = page.pad.read() if page.pad else None
    if st and getattr(page, "pad_wait", False):
        if st.buttons:
            return PadState(name=st.name)
        page.pad_wait = False
    return st


class FakePad:
    """จอยจำลองสำหรับทดสอบอัตโนมัติ: ตั้งค่า state เองแล้วโปรแกรมอ่านเหมือนจอยจริง"""

    def __init__(self, style="auto", **kw):
        self.style = style
        self.name = "FakePad"
        self.state = PadState(name=self.name, **kw)
        self.edges = _Edges()

    def set_style(self, style):
        self.style = style

    def set(self, **kw):
        self.state = PadState(name=self.name, **kw)

    def read(self):
        return self.state


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:                          # noqa: BLE001
        pass
    style = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] in STYLES else "auto"
    pad = Gamepad(style)
    print("ทดสอบจอย (Ctrl+C = ออก) — กดปุ่ม/โยกแกน แล้วดูค่าที่เปลี่ยน   " + WM)
    last = None
    try:
        while True:
            st = pad.read()
            line = f"{st.name}: {st!r}" if st else "ไม่พบจอย — เสียบจอยแล้วรอสักครู่"
            if line != last:
                print(line)
                last = line
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
