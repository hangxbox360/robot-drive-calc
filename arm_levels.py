"""
arm_levels.py — ด่านฝึกแขนกล (ข้อมูลล้วน ไม่มีหน้าจอ) ใช้โดย arm_sim.PickScene

เพิ่มด่าน: เพิ่ม ArmLevel(...) หนึ่งรายการ · ชุดทดสอบให้โหมด Auto เล่นทุกด่านจนจบ จึงรู้ว่าเอื้อมถึงและยกไหวจริง
วัตถุ = (ชื่อ, มวล kg, x หน้า, y ซ้าย, ขนาด m, สี, ความสูงชั้นวาง m)
"""
import random
from dataclasses import dataclass

import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

PURPLE, STEEL, GREEN, BROWN, TEAL, GOLD = "#8250df", "#57606a", "#1a7f37", "#953800", "#0a7ea4", "#bf8700"
BIN_LEFT = (-0.05, 0.75, 0.22, 0.25)             # ถัง: x, y ศูนย์กลาง, ครึ่งความกว้าง, ความสูง
BIN_RIGHT = (-0.05, -0.75, 0.22, 0.25)
BIN_SMALL = (0.0, 0.75, 0.12, 0.25)


@dataclass(frozen=True)
class ArmLevel:
    name: str
    hint: str
    objs: tuple
    bin: tuple = BIN_LEFT
    ordered: bool = False                        # ต้องใส่ถังตามลำดับในรายการ
    limit: float = 0.0                           # เวลาจำกัด (s) 0 = ไม่จำกัด
    par: float = 180.0                           # เร็วกว่านี้ได้โบนัส
    stars: int = 1


LEVELS = [
    ArmLevel("พื้นฐาน", "คีบวัตถุ 4 ชิ้นใส่ถัง กระเป๋า 6 kg ต้องยกในระยะใกล้",
             (("กล่องต้องสงสัย", 1.5, 0.95, -0.25, 0.14, PURPLE, 0), ("ท่อโลหะ", 3.0, 0.75, 0.25, 0.12, STEEL, 0),
              ("ขวด", 0.5, 1.15, 0.15, 0.10, GREEN, 0), ("กระเป๋าหนัก", 6.0, 0.50, -0.40, 0.18, BROWN, 0))),
    ArmLevel("เก็บกวาดพื้นที่", "ของเบา 6 ชิ้นกระจายรอบตัว ฝึกหมุนฐานและยื่นแขน",
             (("ขวด", 0.5, 1.10, 0.10, 0.10, GREEN, 0), ("กระป๋อง", 0.3, 0.90, -0.45, 0.09, TEAL, 0),
              ("กล่องเล็ก", 0.8, 0.70, 0.20, 0.11, PURPLE, 0), ("เศษท่อ", 1.0, 0.60, -0.25, 0.10, STEEL, 0),
              ("ขวด", 0.5, 0.95, 0.40, 0.10, GREEN, 0), ("กระป๋อง", 0.3, 0.45, -0.65, 0.09, TEAL, 0)),
             par=240, stars=1),
    ArmLevel("ของหนัก", "ดูแถบแรงบิดด้านล่าง ดึงแขนเข้าหาตัวก่อนยกและหมุน",
             (("ลังเครื่องมือ", 5.0, 0.60, -0.20, 0.16, BROWN, 0), ("กระเป๋าหนัก", 6.0, 0.50, 0.15, 0.18, STEEL, 0),
              ("แบตเตอรี่", 4.0, 0.65, -0.40, 0.14, GOLD, 0)), stars=3),
    ArmLevel("บนชั้นวาง", "วัตถุอยู่สูงต่างกัน ยกมือให้พ้นขอบชั้นก่อนเข้าหา",
             (("กล่องต้องสงสัย", 1.5, 0.85, -0.30, 0.14, PURPLE, 0.30), ("ขวด", 0.5, 0.95, 0.10, 0.10, GREEN, 0.50),
              ("กล่องเล็ก", 0.8, 0.70, -0.55, 0.11, TEAL, 0.15)), stars=2),
    ArmLevel("ตามลำดับ", "ใส่ถังตามเลข 1 → 4 เท่านั้น ผิดลำดับหัก 50 คะแนน",
             (("กล่องต้องสงสัย", 1.5, 0.75, 0.10, 0.13, PURPLE, 0), ("ท่อโลหะ", 2.0, 0.90, -0.30, 0.12, STEEL, 0),
              ("ขวด", 0.5, 1.05, 0.25, 0.10, GREEN, 0), ("กระป๋อง", 0.3, 0.55, -0.45, 0.09, TEAL, 0)),
             ordered=True, stars=2),
    ArmLevel("ชิ้นเล็ก ถังแคบ", "ต้องเข้าใกล้กว่าเดิมจึงคีบได้ และปล่อยให้ตรงถังกว้าง 24 cm",
             (("ฟิวส์", 0.1, 0.85, 0.05, 0.04, GOLD, 0), ("น็อต", 0.1, 0.70, -0.30, 0.04, STEEL, 0),
              ("สวิตช์", 0.1, 1.00, -0.15, 0.05, TEAL, 0)), bin=BIN_SMALL, stars=3),
    ArmLevel("ถังอยู่อีกฝั่ง", "วัตถุอยู่ซ้าย ถังอยู่ขวา ต้องหมุนฐานข้ามหน้ารถทุกครั้ง",
             (("กล่องเล็ก", 0.8, 0.60, 0.50, 0.11, PURPLE, 0), ("ท่อโลหะ", 3.0, 0.45, 0.60, 0.12, STEEL, 0),
              ("ขวด", 0.5, 0.85, 0.55, 0.10, GREEN, 0.20)), bin=BIN_RIGHT, stars=2),
    ArmLevel("สุดระยะแขน", "ของเบาแต่อยู่ไกล แขนเกือบเหยียดสุด",
             (("ขวด", 0.5, 1.18, 0.0, 0.10, GREEN, 0), ("กระป๋อง", 0.3, 1.05, -0.50, 0.09, TEAL, 0),
              ("กล่องเล็ก", 0.8, 1.10, 0.35, 0.11, PURPLE, 0)), stars=3),
    ArmLevel("แข่งกับเวลา", "ครบ 4 ชิ้นภายใน 90 วินาที",
             (("กล่องเล็ก", 0.8, 0.80, 0.20, 0.11, PURPLE, 0), ("ขวด", 0.5, 0.95, -0.20, 0.10, GREEN, 0),
              ("กระป๋อง", 0.3, 0.60, -0.35, 0.09, TEAL, 0), ("เศษท่อ", 1.0, 0.65, 0.45, 0.10, STEEL, 0)),
             limit=90, par=90, stars=4),
]
RANDOM_NAME = "สุ่มวัตถุใหม่"
LEVEL_NAMES = [f"{i + 1}. {lv.name}" for i, lv in enumerate(LEVELS)] + [f"{len(LEVELS) + 1}. {RANDOM_NAME}"]
KINDS = (("กล่องเล็ก", 0.8, 0.11, PURPLE), ("ขวด", 0.5, 0.10, GREEN), ("ท่อโลหะ", 3.0, 0.12, STEEL),
         ("กระป๋อง", 0.3, 0.09, TEAL), ("ลังเครื่องมือ", 5.0, 0.16, BROWN), ("แบตเตอรี่", 4.0, 0.14, GOLD))


def random_level(seed, can_pick):
    """วัตถุ 5 ชิ้นสุ่มตำแหน่ง/ความสูง (เลขเดิม = ด่านเดิม) can_pick(x, y, z, mass) = แขนหยิบได้จริง"""
    rng = random.Random(int(seed))
    objs = []
    while len(objs) < 5:
        name, mass, size, color = rng.choice(KINDS)
        x, y = round(rng.uniform(0.4, 1.15), 2), round(rng.uniform(-0.7, 0.45), 2)
        base = rng.choice((0, 0, 0.2, 0.35))
        far_apart = all(max(abs(x - o[2]), abs(y - o[3])) > 0.26 for o in objs)
        if far_apart and can_pick(x, y, base + size, mass):
            objs.append((name, mass, x, y, size, color, base))
    return ArmLevel(RANDOM_NAME, "วัตถุใหม่ทุกเลขสุ่ม เลขเดิมได้ด่านเดิม", tuple(objs), par=240, stars=3)


def get_level(index, seed, can_pick):
    return LEVELS[index] if index < len(LEVELS) else random_level(seed, can_pick)


i18n.add({
    "พื้นฐาน": "Basics", "คีบวัตถุ 4 ชิ้นใส่ถัง กระเป๋า 6 kg ต้องยกในระยะใกล้":
        "Put 4 objects in the container. Lift the 6 kg bag close in",
    "เก็บกวาดพื้นที่": "Clear the area", "ของเบา 6 ชิ้นกระจายรอบตัว ฝึกหมุนฐานและยื่นแขน":
        "6 light objects around the robot: practise base rotation and reach",
    "ของหนัก": "Heavy objects", "ดูแถบแรงบิดด้านล่าง ดึงแขนเข้าหาตัวก่อนยกและหมุน":
        "Watch the torque bars below: pull the arm in before lifting and turning",
    "บนชั้นวาง": "On shelves", "วัตถุอยู่สูงต่างกัน ยกมือให้พ้นขอบชั้นก่อนเข้าหา":
        "Objects at different heights: raise the hand above the shelf first",
    "ตามลำดับ": "In order", "ใส่ถังตามเลข 1 → 4 เท่านั้น ผิดลำดับหัก 50 คะแนน":
        "Fill the container in the order 1 → 4. Wrong order costs 50 points",
    "ชิ้นเล็ก ถังแคบ": "Small parts, narrow container",
    "ต้องเข้าใกล้กว่าเดิมจึงคีบได้ และปล่อยให้ตรงถังกว้าง 24 cm":
        "Get closer to grip, and release exactly over the 24 cm container",
    "ถังอยู่อีกฝั่ง": "Container on the other side", "วัตถุอยู่ซ้าย ถังอยู่ขวา ต้องหมุนฐานข้ามหน้ารถทุกครั้ง":
        "Objects left, container right: swing the base across the front every time",
    "สุดระยะแขน": "Full reach", "ของเบาแต่อยู่ไกล แขนเกือบเหยียดสุด": "Light but far: the arm is almost straight",
    "แข่งกับเวลา": "Against the clock", "ครบ 4 ชิ้นภายใน 90 วินาที": "All 4 objects within 90 seconds",
    "สุ่มวัตถุใหม่": "Random objects", "วัตถุใหม่ทุกเลขสุ่ม เลขเดิมได้ด่านเดิม":
        "New objects for each seed. The same seed gives the same level",
    "กระป๋อง": "Can", "กล่องเล็ก": "Small box", "เศษท่อ": "Pipe offcut", "ลังเครื่องมือ": "Toolbox",
    "แบตเตอรี่": "Battery", "ฟิวส์": "Fuse", "น็อต": "Bolt", "สวิตช์": "Switch",
})
