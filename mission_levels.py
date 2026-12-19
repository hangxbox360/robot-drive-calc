"""
mission_levels.py — ด่านของภารกิจสนาม EOD (ข้อมูลล้วน ไม่มีหน้าจอ) ใช้โดย mission_sim.py

เพิ่มด่าน: เพิ่ม Level(...) หนึ่งรายการใน LEVELS · ชุดทดสอบตรวจทุกด่านด้วย solvable() ว่าเล่นจบได้จริง
(มีทางขับที่กว้างพอและสัญญาณไม่ขาด ไปถึงพื้นที่ตรวจ วัตถุ และจุดทำลาย)
"""
import math
import random
from collections import deque
from dataclasses import dataclass

import comm_sim
import i18n
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

STAGE_NAMES = {"enter": "ขับเข้าพื้นที่", "inspect": "ตรวจด้วยกล้อง PTZ", "pick": "คีบไปจุดทำลาย",
               "disrupt": "ทำลาย (Disruptor)", "return": "กลับจุดเริ่มต้น"}
FULL = tuple(STAGE_NAMES)                        # ครบ 5 ขั้น
DRIVE_ONLY = ("enter", "return")
RECON = ("enter", "inspect", "return")
WALLS_STD = ((14, 0, 18, 14), (14, 24, 18, 40), (26, 16, 30, 24), (54, 6, 60, 14))
TREES_STD = (((30, 33), 3.5), ((24, 6), 3.0))
NOISE_REF = -92.0                                # Noise floor มาตรฐานของสนาม
SNR_OK = 7.0                                     # SNR ต่ำสุดที่ยังขับได้ต่อเนื่อง (dB)


@dataclass(frozen=True)
class Level:
    name: str
    hint: str
    objs: tuple                                  # ตำแหน่งวัตถุ (x, y) เมตร
    sus: tuple                                   # ดัชนีวัตถุต้องสงสัย
    stages: tuple = FULL
    size: tuple = (60.0, 40.0)
    buildings: tuple = WALLS_STD                 # (x0, y0, x1, y1)
    trees: tuple = TREES_STD                     # ((x, y), รัศมี)
    fences: tuple = ()                           # รั้วเตี้ย: กันรถแต่ไม่บังสัญญาณ (x0, y0, x1, y1)
    start: tuple = (4.0, 20.0)
    zone: tuple = (33.0, 6.0, 52.0, 34.0)        # พื้นที่ตรวจ
    pit: tuple = (55.0, 33.0)                    # จุดทำลาย
    mass: float = 2.5                            # น้ำหนักวัตถุต้องสงสัย (kg)
    jam: float = 0.0                             # Noise ที่เพิ่มขึ้นจากสัญญาณรบกวน (dB)
    battery: float = 1.0                         # แบตเตอรี่ตอนเริ่ม (0–1)
    limit: float = 0.0                           # เวลาจำกัด (s) 0 = ไม่จำกัด
    par: float = 300.0                           # เวลามาตรฐาน เร็วกว่านี้ได้โบนัส
    stars: int = 1                               # ความยาก 1–5


LEVELS = [
    Level("สนาม A", "ภารกิจครบ 5 ขั้นบนสนามมาตรฐาน", ((40.0, 26.0), (46.0, 15.0), (36.0, 10.0)), (1,), stars=2),
    Level("สนาม B", "ภารกิจครบ 5 ขั้น วัตถุอยู่คนละตำแหน่ง", ((42.0, 30.0), (37.0, 14.0), (48.0, 22.0)), (0,), stars=2),
    Level("สนาม C", "ภารกิจครบ 5 ขั้น วัตถุอยู่ไกลจุดเริ่ม", ((35.0, 28.0), (44.0, 9.0), (47.0, 27.0)), (2,), stars=2),
    Level("ฝึกขับ: ทางคดเคี้ยว", "ขับผ่านช่องกำแพงสลับซ้ายขวาไปกรอบส้ม แล้วกลับ ห้ามชน", (), (), DRIVE_ONLY,
          buildings=(), fences=((12, 0, 14, 28), (22, 12, 24, 40), (32, 0, 34, 28)), trees=(), zone=(44, 14, 56, 26),
          par=150, stars=1),
    Level("ฝึกขับ: ซอยแคบ", "ซอยกว้าง 2.4 m หุ่นยนต์กว้าง 0.9 m ใช้ความเร็วระดับ 1–2", (), (), DRIVE_ONLY,
          buildings=((10, 0, 44, 18.8), (10, 21.2, 44, 40)), trees=(), zone=(48, 14, 58, 26), par=140, stars=2),
    Level("ลาดตระเวน: หาวัตถุ 1 ใน 6", "ใช้กล้อง PTZ ตรวจทีละชิ้นจนพบ แล้วกลับมารายงาน ไม่ต้องคีบ",
          ((36, 9), (43, 12), (50, 18), (38, 20), (45, 27), (36, 31)), (4,), RECON, par=240, stars=2),
    Level("วัตถุต้องสงสัย 2 ชิ้น", "ต้องระบุและย้ายให้ครบทั้งสองชิ้นก่อนทำลาย",
          ((38, 12), (46, 16), (40, 28), (49, 26)), (0, 2), par=420, stars=3),
    Level("ป่าทึบ", "ต้นไม้ลดทอนสัญญาณ ขับอ้อมแนวต้นไม้จะได้สัญญาณดีกว่า",
          ((40, 12), (47, 20), (38, 29)), (1,), buildings=(),
          trees=(((14, 10), 4.5), ((15, 30), 4.5), ((25, 20), 5.0), ((33, 8), 3.5), ((33, 33), 3.5)), stars=3),
    Level("สัญญาณรบกวน", "Noise สูงขึ้น 8 dB อาคารบังเมื่อไรสัญญาณอาจหลุด", ((38, 17), (46, 23), (41, 30)), (1,),
          buildings=((16, 0, 20, 12), (16, 30, 20, 40), (30, 30, 34, 40)), trees=(), jam=8.0, stars=4),
    Level("โกดัง", "ห้องแบ่งด้วยผนัง ประตูกว้าง 4 m", ((39, 8), (49, 10), (48, 29), (38, 32)), (2,),
          buildings=((10, 0, 11, 16), (10, 24, 11, 40), (26, 0, 27, 10), (26, 14, 27, 40), (33, 19, 52, 20)),
          trees=(), zone=(29, 3, 56, 37), pit=(56.5, 5.0), par=360, stars=4),
    Level("แข่งกับเวลา", "ครบ 5 ขั้นภายใน 200 วินาที", ((40, 24), (45, 14), (37, 12)), (0,),
          limit=200, par=200, stars=4),
    Level("แบตเตอรี่เหลือน้อย", "เริ่มที่ 35% ขับเฉพาะเท่าที่จำเป็น แบตหมด = ไม่ผ่าน", ((39, 25), (45, 18), (37, 11)), (1,),
          battery=0.35, stars=4),
    Level("วัตถุหนัก", "หนัก 5 kg แขนยกไหวเฉพาะระยะใกล้ ต้องเข้าใกล้ที่สุดโดยไม่ชน", ((41, 24), (47, 14), (36, 12)), (1,),
          mass=5.0, stars=3),
    Level("สนามใหญ่", "สนาม 90 × 60 m วัตถุต้องสงสัย 2 ใน 5 ชิ้น สัญญาณอ่อนที่ปลายสนาม",
          ((52, 16), (64, 30), (56, 44), (74, 18), (70, 46)), (1, 4), size=(90.0, 60.0),
          buildings=((18, 0, 22, 24), (18, 46, 22, 60), (38, 24, 43, 34), (60, 0, 66, 10)),
          trees=(((32, 10), 4.0), ((32, 50), 4.0)), start=(5.0, 30.0), zone=(48, 10, 80, 52), pit=(83.0, 46.0),
          par=540, stars=5),
]
RANDOM_NAME = "สุ่มสนามใหม่"


# ---------------------------------------------------------------- สนาม
class MissionField(comm_sim.Field):
    """สนามจริงของด่านหนึ่ง: กำแพง/อาคาร (กันสัญญาณ) ต้นไม้ จุดเริ่ม พื้นที่ตรวจ จุดทำลาย"""
    WALLS = 1                                    # อาคารในสนามเป็นห้องโล่ง: ผนังคอนกรีตชั้นเดียว

    def __init__(self, level=LEVELS[0]):
        self.W, self.H = level.size
        self.BUILDINGS, self.TREES = list(level.buildings), list(level.trees)
        self.FENCES = list(level.fences)
        self.START, self.ZONE, self.PIT = level.start, level.zone, level.pit

    def blocked(self, x, y, pad=1.0):
        return super().blocked(x, y, pad) or any(
            b[0] - pad <= x <= b[2] + pad and b[1] - pad <= y <= b[3] + pad for b in self.FENCES)


def field_link(field, pos, noise):
    """ลิงก์ OCU (จุดเริ่ม) → หุ่นยนต์ที่ pos"""
    return comm_sim.link(math.dist(field.START, pos), 2437.0, ptx=17, gtx=5, grx=2, n=3.0,
                         obst_db=field.obstacle_db(field.START, pos, 2437.0), noise=noise)


def reachable(level, pad=0.6):
    """ช่องตาราง 1 m ที่ขับจากจุดเริ่มไปถึงได้ โดยไม่ชนและสัญญาณไม่ขาด"""
    field = MissionField(level)
    noise = NOISE_REF + level.jam
    start = (round(level.start[0]), round(level.start[1]))
    seen, todo = {start}, deque([start])

    def free(x, y):
        return (not field.blocked(x, y, pad=pad)
                and all(math.dist((x, y), o) > 0.75 for o in level.objs)
                and field_link(field, (x, y), noise)["snr"] >= SNR_OK)
    while todo:
        x, y = todo.popleft()
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if (nx, ny) not in seen and free((x + nx) / 2, (y + ny) / 2) and free(nx, ny):
                seen.add((nx, ny))
                todo.append((nx, ny))
    return seen


def solvable(level):
    """เล่นจบได้หรือไม่ คืน (ได้, จุดที่ไปไม่ถึง)"""
    cells = reachable(level)
    z = level.zone
    if not any(z[0] <= x <= z[2] and z[1] <= y <= z[3] for x, y in cells):
        return False, "zone"

    def near(p, r):
        return any(math.dist(c, p) <= r for c in cells)
    if "inspect" in level.stages:
        for i in level.sus:
            if not near(level.objs[i], 2.0 if "pick" in level.stages else 12.0):
                return False, f"obj{i}"
    if "pick" in level.stages and not near(level.pit, 2.0):
        return False, "pit"
    return True, ""


# ---------------------------------------------------------------- สุ่มด่าน
_cache = {}


def _random_rect(rng):
    """อาคารหนึ่งหลังในช่วงกลางสนาม"""
    x, y, w, h = rng.uniform(11, 48), rng.uniform(0, 32), rng.uniform(2, 7), rng.uniform(4, 14)
    return round(x, 1), round(y, 1), round(x + w, 1), round(min(40.0, y + h), 1)


def random_level(seed):
    """สนามสุ่มจากเลข seed (เลขเดิม = สนามเดิม ใช้แข่งกันได้) สุ่มซ้ำจนได้สนามที่เล่นจบได้จริง"""
    seed = int(seed)
    if seed in _cache:
        return _cache[seed]
    rng = random.Random(seed)
    while True:
        blocks = tuple(_random_rect(rng) for _ in range(rng.randint(3, 6)))
        trees = tuple(((rng.uniform(12, 50), rng.uniform(4, 36)), rng.uniform(2, 4)) for _ in range(rng.randint(0, 3)))
        objs = []
        while len(objs) < 4:
            p = (round(rng.uniform(34, 51), 1), round(rng.uniform(7, 33), 1))
            clear = all(not (b[0] - 1.5 <= p[0] <= b[2] + 1.5 and b[1] - 1.5 <= p[1] <= b[3] + 1.5) for b in blocks)
            if clear and all(math.dist(p, o) > 5 for o in objs):
                objs.append(p)
            elif rng.random() < 0.01:            # อาคารแน่นเกินวางวัตถุ: สุ่มใหม่ทั้งสนาม
                break
        if len(objs) < 4:
            continue
        sus = tuple(sorted(rng.sample(range(4), rng.choice((1, 1, 2)))))
        pit = (round(rng.uniform(53, 57), 1), round(rng.choice((5.0, 35.0)), 1))
        lv = Level(RANDOM_NAME, "สนามใหม่ทุกเลขสุ่ม เลขเดิมได้สนามเดิม", tuple(objs), sus, buildings=blocks,
                   trees=trees, pit=pit, par=300 if len(sus) == 1 else 420, stars=3)
        if solvable(lv)[0]:
            _cache[seed] = lv
            return lv


def get_level(index, seed=1):
    """ด่านที่เลือก (รายการสุดท้าย = สุ่มสนาม)"""
    return LEVELS[index] if index < len(LEVELS) else random_level(seed)


LEVEL_NAMES = [f"{i + 1}. {lv.name}" for i, lv in enumerate(LEVELS)] + [f"{len(LEVELS) + 1}. {RANDOM_NAME}"]

i18n.add({
    "สนาม A": "Field A", "สนาม B": "Field B", "สนาม C": "Field C",
    "ภารกิจครบ 5 ขั้นบนสนามมาตรฐาน": "Full 5-stage mission on the standard field",
    "ภารกิจครบ 5 ขั้น วัตถุอยู่คนละตำแหน่ง": "Full 5-stage mission, objects in different places",
    "ภารกิจครบ 5 ขั้น วัตถุอยู่ไกลจุดเริ่ม": "Full 5-stage mission, object far from the start",
    "ฝึกขับ: ทางคดเคี้ยว": "Driving: winding path",
    "ขับผ่านช่องกำแพงสลับซ้ายขวาไปกรอบส้ม แล้วกลับ ห้ามชน":
        "Weave through the wall gaps to the orange area and come back without collisions",
    "ฝึกขับ: ซอยแคบ": "Driving: narrow alley",
    "ซอยกว้าง 2.4 m หุ่นยนต์กว้าง 0.9 m ใช้ความเร็วระดับ 1–2":
        "The alley is 2.4 m wide and the robot 0.9 m: use speed level 1–2",
    "ลาดตระเวน: หาวัตถุ 1 ใน 6": "Recon: find 1 of 6 objects",
    "ใช้กล้อง PTZ ตรวจทีละชิ้นจนพบ แล้วกลับมารายงาน ไม่ต้องคีบ":
        "Inspect each object with the PTZ camera until found, then return to report. No gripping",
    "วัตถุต้องสงสัย 2 ชิ้น": "Two suspicious objects",
    "ต้องระบุและย้ายให้ครบทั้งสองชิ้นก่อนทำลาย": "Identify and move both before neutralising",
    "ป่าทึบ": "Dense trees",
    "ต้นไม้ลดทอนสัญญาณ ขับอ้อมแนวต้นไม้จะได้สัญญาณดีกว่า": "Trees weaken the signal: driving around them gives a better link",
    "สัญญาณรบกวน": "Interference",
    "Noise สูงขึ้น 8 dB อาคารบังเมื่อไรสัญญาณอาจหลุด": "Noise is 8 dB higher: the link may drop behind buildings",
    "โกดัง": "Warehouse", "ห้องแบ่งด้วยผนัง ประตูกว้าง 4 m": "Rooms divided by walls with 4 m doors",
    "แข่งกับเวลา": "Against the clock", "ครบ 5 ขั้นภายใน 200 วินาที": "All 5 stages within 200 seconds",
    "แบตเตอรี่เหลือน้อย": "Low battery",
    "เริ่มที่ 35% ขับเฉพาะเท่าที่จำเป็น แบตหมด = ไม่ผ่าน": "Starts at 35%: drive only as needed. Empty battery = fail",
    "วัตถุหนัก": "Heavy object",
    "หนัก 5 kg แขนยกไหวเฉพาะระยะใกล้ ต้องเข้าใกล้ที่สุดโดยไม่ชน":
        "5 kg: the arm can only lift it up close, so get as near as possible without touching",
    "สนามใหญ่": "Large field",
    "สนาม 90 × 60 m วัตถุต้องสงสัย 2 ใน 5 ชิ้น สัญญาณอ่อนที่ปลายสนาม":
        "90 × 60 m, 2 of 5 objects are suspicious, weak signal at the far end",
    "สุ่มสนามใหม่": "Random field",
    "สนามใหม่ทุกเลขสุ่ม เลขเดิมได้สนามเดิม": "A new field for each seed. The same seed gives the same field",
})
