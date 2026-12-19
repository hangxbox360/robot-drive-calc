"""
page_help.py — คู่มือย่อของแต่ละหน้า (กด F1) · เพิ่มหน้าใหม่ = เพิ่มหนึ่งรายการใน HELP
แต่ละรายการ: (ชื่อไทย, ชื่ออังกฤษ), แล้วตามด้วยขั้นตอน (ไทย, อังกฤษ)
"""
import tkinter as tk

import theme
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")
from sim_common import L

KEYS = ("F1 คู่มือหน้านี้ · F2 หน้าแรก · F9 กลางวัน/กลางคืน · F10 ย่อเมนู · F11 เต็มจอ · Esc ปิด",
        "F1 this guide · F2 home · F9 day/night · F10 shrink menu · F11 full screen · Esc close")
PAD = ("จอย: L1 ค้าง = เดินหน้า · R1 ค้าง = ถอย · ✕ = เพิ่มความเร็ว · ○ = หยุด · อนาล็อกซ้าย = เลี้ยว",
       "Gamepad: hold L1 = forward · hold R1 = reverse · ✕ = faster · ○ = stop · left stick = steer")
HELP = {
    "home": (
        ("เลือกงานที่ต้องการ", "Choose a task"),
        ("กดแถบบนเพื่อฝึกด่านถัดไปที่ยังไม่ผ่าน", "Press a top bar to train on the next level you have not passed"),
        ("กดปุ่มใหญ่เพื่อเปิดหน้างาน", "Press a large button to open that page"),
        ("กลับมาหน้านี้ได้ทุกเมื่อด้วย F2", "Come back here at any time with F2")),
    "design": (
        ("คำนวณระบบขับเคลื่อน", "Drive-system calculation"),
        ("กรอกน้ำหนัก ความชัน ความเร็ว และมอเตอร์ทางซ้าย", "Enter mass, slope, speed and motor on the left"),
        ("ดูกล่องด้านบน: เขียว = ผ่าน แดง = ไม่ผ่าน", "Check the boxes at the top: green = pass, red = fail"),
        ("เปิดแท็บตารางเปรียบเทียบ เลือกแถวที่มี ★ แล้วกดใช้แบบที่เลือก",
         "Open the comparison table, pick a ★ row and press Use selected"),
        ("ไปหน้าขับหุ่นยนต์ 3D เพื่อลองแบบในสนาม", "Open Drive robot 3D to try the design on a course")),
    "dronedesign": (
        ("ออกแบบโดรน", "Drone design"),
        ("กรอกเฟรม มอเตอร์ ใบพัด แบตเตอรี่ และของบรรทุก", "Enter frame, motors, propellers, battery and payload"),
        ("ดูผลและตารางเปรียบเทียบ", "Check the results and the comparison table"),
        ("กดให้ระบบบินทดสอบทุกด่าน แล้วบินเองด้วยแบบเดียวกัน",
         "Let the autopilot test every level, then fly the same design yourself")),
    "armdesign": (
        ("ออกแบบแขนและโครง", "Arm and chassis design"),
        ("กรอกขนาดแขน โครงรถ และน้ำหนักที่ยก", "Enter arm size, chassis size and payload"),
        ("แท็บโมเดล: แดง = ความเค้นสูง · เลข 1 2 3 = จุดเสี่ยง", "Model tab: red = high stress · 1 2 3 = weak points"),
        ("แท็บ Heatmap: ดูว่าจะครากหรือหักตรงไหนที่กี่ kg", "Heatmap tab: where it yields or breaks, and at how many kg"),
        ("แท็บทรงตัว: จุดศูนย์ถ่วงต้องอยู่ในกรอบเขียว", "Balance tab: the centre of gravity must stay in the green box"),
        ("ก่อนสร้างใช้งาน ต้องตรวจด้วย FEA ละเอียดและทดสอบโหลดจริง",
         "Before building, check with detailed FEA and a real load test")),
    "linkdesign": (
        ("ออกแบบลิงก์วิทยุ", "Radio link design"),
        ("กรอกกำลังส่ง เสาอากาศ และความสูงเสาของทั้งสองฝั่ง", "Enter power, antennas and heights for both ends"),
        ("เลือกย่านและชนิดสัญญาณของขาควบคุมกับขาภาพ", "Choose the band and signal type for control and for video"),
        ("อ่านระยะสูงสุดและขาที่จำกัดระยะ", "Read the maximum range and which direction limits it"),
        ("ดูแท่งด้านขวาว่าปรับอะไรแล้วไปได้ไกลขึ้นมากสุด", "The bars on the right show which change extends the range most"),
        ("เดินวัดสัญญาณจริงก่อนใช้งาน และตั้ง Fail-safe เสมอ", "Walk-test the real signal before use and always set a fail-safe")),
    "math": (
        ("คณิตศาสตร์หุ่นยนต์", "Robot math"),
        ("เลือกเมนูทางซ้าย", "Choose a menu on the left"),
        ("แก้ตัวเลข ภาพจะเคลื่อนไปค่าใหม่เอง", "Change a number and the picture moves to the new value"),
        ("อ่านวิธีทำทีละขั้นด้านล่าง", "Read the step-by-step working below")),
    "drive3d": (
        ("ขับหุ่นยนต์ 3D", "Drive robot 3D"),
        ("เลือกระบบขับและสนาม แล้วกดตกลง", "Choose a drive type and course, then press OK"),
        ("W/S = เดินหน้า/ถอย · A/D = เลี้ยว · Space = หยุด · V = มุมมอง",
         "W/S = forward/reverse · A/D = turn · Space = stop · V = view"),
        PAD,
        ("L2 ค้าง = โหมดเครื่องยิง · อนาล็อกขวาเล็ง · R2 ยิง", "Hold L2 = launcher mode · right stick aims · R2 fires")),
    "drone": (
        ("ฝึกบินโดรน", "Drone flight training"),
        ("เลือกด่าน แล้วกดติดเครื่องและขึ้นบิน", "Choose a level, then arm and take off"),
        ("อนาล็อกซ้าย = ความสูงและหมุนหัว · อนาล็อกขวา = เดินหน้าและข้าง",
         "Left stick = height and yaw · right stick = forward and sideways"),
        ("คีย์บอร์ด: W/S A/D และลูกศร · T = ขึ้น/ลง · H = กลับบ้าน",
         "Keyboard: W/S A/D and arrows · T = take off/land · H = return home"),
        ("แบตเหลือ 20% ให้เริ่มกลับ", "Start back when the battery reaches 20%")),
    "power": (
        ("พลังงานและแบตเตอรี่", "Power and battery"),
        ("เลือกเมนูทางขวา", "Choose a menu on the right"),
        ("แก้ค่าในช่อง ผลเปลี่ยนทันที", "Change a value and the result updates at once")),
    "comm": (
        ("ระบบสื่อสาร", "Radio link"),
        ("เลือกเมนูและกรอกระยะ ความถี่ กำลังส่ง", "Choose a menu and enter distance, frequency and power"),
        ("เปิดเมนูจำลองสัญญาณเพื่อดูรูปคลื่นและบิตที่ผิด", "Open the signal simulation to see the waveform and bit errors"),
        ("ขับห่างจนสัญญาณขาด เพื่อดูว่า Fail-safe ทำงานอย่างไร",
         "Drive away until the link drops to see how the fail-safe works")),
    "arm": (
        ("แขนกล EOD", "EOD arm"),
        ("เปิดเมนูคีบวัตถุใส่ถัง แล้วเลือกด่าน", "Open the pick-and-place menu and choose a level"),
        ("เล็งให้ตรงวัตถุ หนีบ ยก แล้วปล่อยในถัง", "Line up, grip, lift, then release over the bin"),
        ("ปุ่มบังคับอยู่ที่มุมขวาล่างของหน้า", "The controls are listed at the bottom right of the page")),
    "firing": (
        ("ขั้นตอนจุดยิง (ฝึก)", "Firing procedure (training)"),
        ("ทำตามรายการตรวจจากบนลงล่าง ห้ามข้ามขั้น", "Follow the checklist from top to bottom. Do not skip a step"),
        ("ต้องมีสองคน: ผู้ควบคุมและเจ้าหน้าที่ความปลอดภัย", "Two people are needed: the operator and the safety officer"),
        ("ผิดลำดับ = ระบบไม่ทำงานและบอกเหตุผล", "Wrong order = the system refuses and says why"),
        ("ใช้ฝึกลำดับขั้นเท่านั้น การปฏิบัติจริงยึดระเบียบของหน่วย",
         "For practising the sequence only. Real work follows your unit's regulations")),
    "mission": (
        ("ภารกิจสนาม EOD", "EOD field mission"),
        ("เลือกด่าน แล้วทำตามเป้าหมายที่แสดงบนจอ", "Choose a level and follow the goal shown on screen"),
        PAD,
        ("เฝ้าดูแบตเตอรี่และสัญญาณตลอดเวลา", "Watch the battery and the signal all the time"),
        ("ชนสิ่งกีดขวางถูกหักคะแนน", "Collisions cost points")),
    "training": (
        ("ผลการฝึก", "Training results"),
        ("ดูจำนวนครั้ง อัตราผ่าน และคะแนนดีที่สุดของแต่ละด่าน", "See attempts, pass rate and best score for each level"),
        ("กดส่งออก CSV เพื่อนำไปเปิดใน Excel", "Export CSV to open the results in Excel")),
}


class HelpOverlay(tk.Frame):
    """แผ่นคู่มือทับกลางหน้า · กด F1 / Esc / ปุ่ม เพื่อปิด"""

    def __init__(self, master, key, close):
        c = theme.colors()
        with theme.raw():
            super().__init__(master, bg=c["panel"], highlightthickness=3, highlightbackground=c["accent"], padx=26, pady=20)
            title, *steps = HELP[key]
            tk.Label(self, text=L(*title), font=("Leelawadee UI", 18, "bold"), bg=c["panel"], fg=c["text"]).pack(
                anchor="w", pady=(0, 10))
            for i, step in enumerate(steps, 1):
                row = tk.Frame(self, bg=c["panel"])
                row.pack(fill="x", pady=5)
                tk.Label(row, text=str(i), font=("Leelawadee UI", 13, "bold"), bg=c["accent"], fg="#ffffff", width=3).pack(
                    side="left", anchor="n")
                tk.Label(row, text=L(*step), font=("Leelawadee UI", 13), bg=c["panel"], fg=c["text"], justify="left",
                         wraplength=640).pack(side="left", padx=12)
            tk.Label(self, text=L(*KEYS), font=("Leelawadee UI", 10), bg=c["panel"], fg=c["dim"], wraplength=700,
                     justify="left").pack(anchor="w", pady=(14, 8))
            tk.Button(self, text=L("เข้าใจแล้ว", "Got it"), font=("Leelawadee UI", 13, "bold"), command=close, bd=0, padx=24,
                      pady=8, bg=c["accent"], fg="#ffffff", activebackground=c["bar_on"], activeforeground="#ffffff").pack(
                          anchor="e")
        self.place(relx=0.5, rely=0.5, anchor="center")
        self.lift()
