# Ground Robot Drive-System Design & Simulation

> 🇹🇭 [ภาษาไทย](README.th.md) · Developed by **Tanapat Wareechol** · [MIT License](LICENSE)

A set of Python tools for **sizing** the motors, gearbox and battery of an unmanned ground vehicle (UGV),
and a **3D simulator** for testing 6 drive types across 11 scenarios. You can drive it with the keyboard
or use a phone as a joystick.

Made as companion material for a tactical-robot operation and maintenance training course
(Unit 2: drive and power systems). The program runs in **English or Thai**: press **🌐 English / ภาษาไทย**
in the calculator or simulator. The PDF guide is in Thai.

**Requirements:** Python 3.8+ with Tkinter. No third-party packages.

---

## Contents
1. [Files](#1-files)
2. [Running](#2-running)
3. [Design calculations](#3-design-calculations)
4. [Command-line calculator](#4-command-line-calculator-drive_calcpy)
5. [GUI calculator](#5-gui-calculator-drive_guipy)
6. [3D simulator](#6-3d-simulator-drive_sim3dpy)
7. [Drive-type comparison](#7-drive-type-comparison)
8. [Automated tests](#8-automated-tests-test_drivepy)
9. [Code structure](#9-code-structure)
10. [Limitations and assumptions](#10-limitations-and-assumptions)
11. [Author and license](#author-and-license)

---

## 1. Files

| File | Purpose |
|---|---|
| `drive_calc.py` | All design calculations + command-line tool |
| `drive_gui.py` | Input-form calculator with gear-ratio charts |
| `drive_sim3d.py` | 3D simulator: 6 drive types, 11 scenarios, WASD driving, automated test runs |
| `phone_joy.py` | Phone-joystick web server (Wi-Fi / USB tethering) |
| `i18n.py`, `i18n_en.py` | Thai / English language switch and the English translations |
| `test_drive.py` | Automated test suite (46 tests) |
| `run_gui.bat` | Double-click launcher for the GUI (Windows) |
| `คู่มือระบบขับเคลื่อนหุ่นยนต์.pdf` | Printable user guide in Thai (source: `docs/guide.html`) |
| `README.th.md` | Thai version of this README |
| `watermark.py` | Author watermark (Tanapat Wareechol) |
| `LICENSE` | MIT License |

## 2. Running

```bash
python drive_gui.py      # calculator GUI (opens the 3D simulator from a button)
python drive_sim3d.py    # 3D simulator on its own
python drive_sim3d.py --phone   # simulator with the phone joystick already on
python drive_calc.py     # command-line report
python test_drive.py     # run all tests
```

**Language:** press **🌐 English** (or **🌐 ภาษาไทย**) in either window. The program reopens in the
other language and keeps your inputs, the drive type, the scenario, the view and the phone joystick.
The choice is saved in `~/.drive_sim_lang.json`. For one run, use `--lang en` / `--lang th`,
for example `python drive_calc.py --lang en`, or set `DRIVE_LANG=en`.
The phone page follows the PC's language.

## 3. Design calculations

Design flow:

```
Requirements → resistive forces → wheel torque / speed / power → motor selection → gear ratio
→ checks (enough torque? enough speed? enough power?) → flipper → battery
```

### 3.1 Formulas

| Quantity | Formula |
|---|---|
| Rolling resistance | `F_r = Crr · m · g · cos θ` |
| Grade resistance | `F_g = m · g · sin θ` |
| Acceleration force | `F_a = m · v / t_a` |
| Turning resistance (tracks) | `F_t = μ_t · W · L / (4B)` |
| Torque per motor | `T = F_total · r · SF / n_motor` |
| Wheel speed | `n = v · 60 / (2π r)` |
| Power | `P = F_total · v` |
| Minimum ratio (torque) | `i ≥ T / (T_motor · η_gear)` |
| Maximum ratio (speed) | `i ≤ n_motor / n_wheel` |
| Flipper torque | `T = m · g · d · SF` |
| Battery energy | `E = (P_flat · duty + P_hotel) · t / DoD` |
| Max climbable slope (traction) | `θ_max = atan(μ_eff − Crr)` |

### 3.2 Worked example (course exercise)

Inputs: robot 35 kg + payload 30 kg, r = 0.1 m, 17° slope, Crr = 0.2, v = 1 m/s, 3 s acceleration, SF 1.5, 2 motors.

| Item | Result |
|---|---|
| F_r / F_g / F_a | 122.0 / 186.4 / 21.7 N → **330.1 N total** |
| Torque per motor (× SF) | **24.75 N·m** |
| Wheel speed / total power | 95.5 rpm / 330 W |
| Motor | BLDC 150 W, 24 V, 5,000 rpm, 0.879 N·m, P_max 460 W |
| Valid gear-ratio range (η = 0.9) | **32 – 52 : 1** |
| 30:1 gearbox from the course | torque 23.73 N·m ✘ (−4.1%), speed 6.28 km/h ✔ |
| Tracks (L 0.6 m, B 0.34 m) | turning resistance 134.5 N → ratio 45 – 52 : 1 |
| Flipper (20 kg, d 0.25 m) | 73.6 N·m |
| Battery for 2 h | 249 Wh ≈ 10.4 Ah @ 24 V |

> **Note:** the course slides give 3.14 km/h at 30:1, but `v = (n/i)·π·D` gives **6.28 km/h**.
> The 3.14 figure comes from using π·r instead of π·D.

## 4. Command-line calculator (`drive_calc.py`)

```bash
python drive_calc.py                          # course exercise
python drive_calc.py --gear 36                # check a 36:1 ratio
python drive_calc.py --slope 31 --payload 20  # change requirements
python drive_calc.py --drive track            # tracked vehicle
python drive_calc.py --help                   # all options
```

| Option | Meaning | Default |
|---|---|---|
| `--mass` / `--payload` | Robot mass / payload (kg) | 35 / 30 |
| `--radius` | Wheel or sprocket radius (m) | 0.1 |
| `--slope` / `--crr` | Slope 0–60° / rolling-resistance coefficient | 17 / 0.2 |
| `--velocity` / `--accel-time` | Speed (m/s) / acceleration time (s) | 1.0 / 3 |
| `--sf` / `--motors` | Safety factor / number of drive motors | 1.5 / 2 |
| `--drive` | `wheel` or `track` | wheel |
| `--track-length` / `--track-width` / `--mu-turn` | Track L, B, μ_t | 0.6 / 0.34 / 0.5 |
| `--gear` / `--gear-eff` | Ratio to check / gearbox efficiency | 30 / 0.9 |
| `--motor-rpm` / `--motor-torque` / `--motor-maxpower` | Motor data | 5000 / 0.879 / 460 |
| `--flipper-mass` / `--flipper-cg` / `--hours` | Flipper and operating time | 20 / 0.25 / 2 |

Invalid input, such as zero or negative values, is rejected with an error message instead of crashing.

## 5. GUI calculator (`drive_gui.py`)

- **Left panel:** choose wheels or tracks and edit the 4 groups of inputs. Results update immediately.
- **4 summary cards:** torque, speed, power and gear-ratio range (green = pass, red = fail).
- **Charts:** torque vs. ratio and speed vs. ratio. **The green band is the range that satisfies both.**
- **Buttons:** reset to the course exercise · apply the recommended ratio · **▶ open the 3D simulator** with the current values.
- **🌐 English / ภาษาไทย** (top left): switch language without losing your inputs.

## 6. 3D simulator (`drive_sim3d.py`)

Pure-Tkinter 3D renderer (painter's algorithm with near-plane clipping) plus a physics model running at 120 Hz.
The physics uses the motor, gearbox and mass from the calculator.

### 6.1 Drive types

| Drive | Description | Max step* | Max gap* | Notes |
|---|---|---|---|---|
| Differential 2-wheel + caster | 2 driven wheels + caster | 0.6 r | 1.2 r | 80% of weight on driven wheels |
| Skid-steer 4WD | 4 driven wheels, turns by skidding | 0.9 r | 1.6 r | Turning resistance |
| Ackermann | Car-like front-wheel steering | 0.9 r | 1.6 r | Rear-wheel drive, cannot spin in place, min turn radius ≈ 0.6 m |
| Mecanum | Holonomic, moves in any direction | 0.35 r | 0.8 r | Traction ×0.5, Crr ×1.5, 85% efficiency |
| Tracks | Two tracks | r | 0.45 L | Full turning resistance |
| Tracks + flippers | Hybrid, D-EMPIR style | r + L_f·sin φ | 0.45 (L + 2L_f·cos φ) | Adjustable flipper angle φ |

\* r = wheel radius, L = track length, L_f = 306 mm flipper length.

### 6.2 Scenarios

| Scenario | Layout | Measures |
|---|---|---|
| Free drive | Ramp + step + stairs in 3 lanes | Free driving / 3-part test |
| Ramp (from calculator) | Slope and Crr from the GUI | Climb and descend from standstill |
| Slope ladder | 3 m concrete ramps at 10/20/30/35/40° | Steepest climbable slope |
| Steps | 5–30 cm in 5 cm increments | Maximum step height (hurdles) |
| Stairs | 4 steps, 17 cm rise / 28 cm run, up and down | Stair / landing |
| Gaps | 40 cm deep ditches, 10–50 cm wide | Maximum gap width |
| Narrow passage | 80/60/50/40 cm openings | Vehicle width |
| 7 surfaces | Concrete, short grass, tall grass, laterite, gravel, sand, mud | Speed, energy and slip per surface |
| Slalom | 5 cones 2 m apart | Manoeuvrability, collisions |
| 360° spin | Open area | Zero turning radius |
| EOD mission | Slalom on grass → 15° ramp to a 30 cm platform → sand → 70 cm corridor → stop ≤ 0.8 m from the object | Mission success |

Approximate surface values:

| Surface | Crr wheel | Crr track | μ wheel | μ track |
|---|---|---|---|---|
| Concrete | 0.02 | 0.04 | 0.80 | 0.80 |
| Short grass | 0.08 | 0.07 | 0.55 | 0.70 |
| Tall grass | 0.20 | 0.12 | 0.45 | 0.60 |
| Laterite | 0.12 | 0.08 | 0.50 | 0.75 |
| Gravel | 0.18 | 0.10 | 0.45 | 0.75 |
| Sand | 0.30 | 0.15 | 0.35 | 0.55 |
| Mud | 0.35 | 0.20 | 0.20 | 0.40 |

### 6.3 Controls

Keys are mapped by physical key position, so they work on both Thai and English keyboard layouts.

| Key | General | Mecanum | Ackermann | Tracks + flippers |
|---|---|---|---|---|
| **W / S** | Forward / reverse | ← | ← | ← |
| **A / D** | Turn (alone = spin in place) | **Strafe** | **Steer** | Turn |
| **Q / E** | — | **Rotate** | — | **Flippers up / down** |
| **Space / R** | Stop / reset | ← | ← | ← |
| **V** | Cycle view (follow → FPV → top) | ← | ← | ← |
| **J / L / I / K** | Pan the onboard camera left / right / tilt up / down (±30°, switches to FPV) | ← | ← | ← |
| Mouse drag / wheel | Rotate camera / zoom (FOV in FPV) | ← | ← | ← |

### 6.4 Camera views and FOV

| View | Use |
|---|---|
| **Follow (third person)** | Drag = orbit the robot · wheel = zoom |
| **Onboard camera (FPV)** | View from the mast camera, like an EOD operator console · J/L/I/K or drag = pan/tilt (limited to **±30°**) · wheel = FOV · R = reset |
| **Top-down** | Looking straight down, robot heading always up |

The **FOV slider (30–120°)** works in every view: low values zoom in like a telephoto lens, high values give a wide angle.

**Heading panel (FPV only, top left):** a top-down sketch of the robot, front always up. It shows:
- where the wheels or tracks are; on Ackermann the front wheels turn with the steering, and the flippers are shown
- the camera direction as a yellow cone, as wide as the FOV
- the camera pan and tilt in degrees, plus the front-wheel angle (Ackermann), the flipper angle (hybrid) or the robot heading

### 6.5 Testing in the simulator

1. Pick a **drive type** and **scenario** from the right-hand menus and press **✔ OK** to apply (or **Cancel**).
2. **▶ Auto test:** the robot follows the route by itself and logs the results:
   - pass/fail, time, distance, average speed
   - energy (Wh), peak torque (% of nominal), slip %, collisions
   - a result for each section, e.g. step 5 cm ✔, 10 cm ✘
3. **⚖ Compare all drives:** runs the same scenario headless for all 6 drive types and shows a comparison table.
4. **■ Stop:** cancels the test.

**A run fails if:**
- the robot is blocked for more than 2 s
- it moves less than 5 cm in 3 s (reported as slip or insufficient torque)
- the time limit is reached
- the battery runs out

**Telemetry shown:**
- speed: total, left, right and lateral
- surface (Crr, μ) and body pitch
- electrical power, battery % and motor heat
- step and gap capability
- vehicle width and turning radius
- left/right motor torque bars and status

### 6.6 Phone as a joystick (`phone_joy.py`)

1. In the simulator's **Controls** tab, press **Open phone joystick**, or start with `--phone`.
   The server uses port 8765. If that port is busy, for example because another copy is already open, it takes the next free one (up to 8775).
2. Put the phone and PC on the same network:
   - **Phone hotspot:** the PC joins the phone's Wi-Fi.
   - **USB tethering:** plug in the phone and enable USB tethering on it.
   - **Shared Wi-Fi:** both devices on the same router.
3. Open the link shown in the program in the phone's browser, e.g. `http://192.168.43.10:8765/?k=1234`.
4. **Install as an app:** in Chrome, ⋮ → *Add to Home screen*. It then opens full screen.
   The 4-digit code is saved in `~/.drive_sim_phone.json`, so it stays the same between runs.

Two control modes; switch with **🎮 Game / 🚜 Tank** on the phone. The choice is remembered on the
phone; `&m=tank` in the link opens tank mode directly. Use one thumb per side; both can be pressed at once.

| Mode | Left thumb | Right thumb |
|---|---|---|
| 🎮 **Game** (two sticks) | **Drive stick:** up/down = forward/reverse, left/right = turn (strafe on Mecanum, steer on Ackermann). On Mecanum, rotate with ⟲ / ⟳ | **Camera stick:** left/right = pan, up/down = tilt, ±30°. Switches to the on-board camera view |
| 🚜 **Tank** (two sliders) | Left track/wheels | Right track/wheels. Both up = straight; opposite = spin in place. On Ackermann: average = throttle, difference = steering. Camera: ◀ ▲ ▼ ▶ buttons in the centre |

**⌖ Centre camera** returns the camera to straight ahead (both modes).

| On the phone | Action |
|---|---|
| Flipper up/down | Tracks + flippers only |
| ■ Stop / ↺ Reset / 📷 View | Stop immediately (also cancels auto tests) / back to start / cycle camera view |
| Sensitivity | Limits speed to 20–100% |
| ⛶ Full screen | Full screen, locked to landscape |

**Safety:**
- A 4-digit code is required.
- A **dead-man timeout** stops the robot if no command arrives for 0.4 s, for example when Wi-Fi drops or the screen turns off.
- Windows may show a firewall prompt the first time. Allow it on the network you use.
- Uses only the Python standard library (HTTP polling at 20 Hz).

## 7. Drive-type comparison

Course exercise parameters (65 kg, r = 0.1 m, 30:1 gearbox, 2 × 150 W motors, 1 m/s command):

| Scenario | Diff 2-wheel | Skid 4WD | Ackermann | Mecanum | Tracks | Tracks + flippers |
|---|---|---|---|---|---|---|
| Free drive (ramp/step/stairs) | 1/3 | 1/3 | 0/3 | 0/3 | 1/3 | **3/3** |
| 17° ramp (Crr 0.2) | ✔ | ✔ | ✘ slip | ✘ slip | ✔ | ✔ |
| Slope ladder 10–40° (concrete) | up to 30° | up to 35° | up to 20° | up to 20° | up to 35° | up to 35° |
| Steps | 5 cm | 5 cm | 5 cm | — | 10 cm | **30 cm** |
| Stairs (17 cm rise) | ✘ | ✘ | ✘ | ✘ | ✘ | **✔** |
| Gaps | 10 cm | 10 cm | 10 cm | — | 20 cm | **50 cm** |
| Narrowest passage | 50 cm | 50 cm | 50 cm | 50 cm | 50 cm | 60 cm |
| 7 surfaces (stuck on) | sand | mud | sand | gravel | **all passed** | **all passed** |
| Slalom | ✔ | ✔ | ✔ | ✔ | ✔ | ✔ |
| 360° spin | ✔ | ✔ | ✘ | ✔ | ✔ | ✔ |
| EOD mission | ✔ | ✔ | ✘ sand | ✘ sand | ✔ | ✔ |

**Takeaway:**
- These results match the field-test results presented in the course.
- Wheeled robots cannot climb stairs and struggle on sand.
- Tracks with flippers handle obstacles best. The price is a wider body, so the narrowest passage is wider, and higher torque when turning.
- The climbable slopes agree with `θ_max = atan(μ_eff − Crr)`.

## 8. Automated tests (`test_drive.py`)

```bash
python test_drive.py
```

46 tests:
- **Calculations (7):** against hand calculations (330.1 N, 24.75 N·m, 95.5 rpm, 31.3–52.4, 6.28 km/h, …)
- **Scenarios (23):** each drive type × scenario gives the expected outcome, including the `θ_max` slope limits
- **Limits (2):** narrow passage vs. width, maximum step height
- **Robustness (5):**
  - no non-finite values for any drive × scenario
  - invalid input rejected
  - motor overheat hysteresis
  - stop on empty battery
  - battery drains while driving
- **Drive switching (1):** applies only on OK, and the robot drives with W right after, for every drive type
- **Phone joystick (1):** wrong code rejected, joystick drives the robot, dead-man stop
- **Views (1):**
  - 3 views × FOV 30/70/120° × every drive type and scenario render
  - FPV mouse controls
  - IJKL camera limited to ±30°
- **English (1):** every screen in English mode has no Thai left:
  - calculator, simulator for every drive × scenario × view, and auto-test logs
  - comparison table, phone page and validation errors
- **Language switch (1):** keeps inputs; the simulator reopens with the same drive, scenario and view
- **Phone control modes (1):**
  - game and tank modes drive straight, turn and spin correctly for every drive type
  - the camera stick pans and tilts, stops at ±30° and switches to FPV
- **Heading panel (1):** shown only in FPV for every drive type; reports the camera and front-wheel angles
- **Watermark (1):**
  - the author name is on every screen, the phone page, the CLI report and LICENSE
  - changing the name stops every program
- **GUI (1):** opens the windows, cycles every drive type and scenario, runs auto test and compare without errors

Current result: **46/46 passed**. Run it after every code change.

## 9. Code structure

| Part | File | Description |
|---|---|---|
| `Requirement`, `Motor`, `Flipper` | drive_calc.py | Input dataclasses |
| `forces`, `wheel_requirements`, `gear_range`, `check_gear`, `battery`, `validate` | drive_calc.py | Calculations |
| `DRIVES`, `SURFACES` | drive_sim3d.py | Drive-type and surface parameter tables. **Add new types here.** |
| `World` | drive_sim3d.py | Scene builder: `ramp`, `block`, `stair`, `ditch`, `wall`, `surface`, `label` |
| `build_scenario(key, slope, step_h)` | drive_sim3d.py | Scenario definitions. **Add new scenarios here** and list them in `SCENARIOS`. |
| `Robot.step(world, (fwd, turn, strafe[, (left, right)]), v_cmd, dt)` | drive_sim3d.py | One physics step. The optional 4th item drives each side directly (tank mode). |
| `AutoRunner`, `simulate(...)` | drive_sim3d.py | Route following + scoring; also works headless |
| `Sim3D` | drive_sim3d.py | 3D window (Tkinter Canvas). `_draw_orient` draws the FPV heading panel. |
| `PhoneServer` | phone_joy.py | Phone joystick HTTP server and page. `command()` returns the latest command dict (`mode`, `jx`, `jy`, `L`, `R`, `rot`, `flip`, `cx`, `cy`), or `None` after the dead-man timeout. |
| `require`, `stamp`, `faint`, `HTML` | watermark.py | Author watermark: start-up check, canvas label, faint diagonal, phone-page overlay |
| `tr`, `install` | i18n.py | Translation at display time: Tkinter is hooked so all text is translated as it is shown, while internal values stay Thai. **Add English text in `i18n_en.py`.** |

Headless example:

```python
from drive_calc import Requirement, Motor
import drive_sim3d as sim

scen = sim.build_scenario("stairs")
for dtype in sim.DRIVES:
    res = sim.simulate(Requirement(), Motor(), 30, 0.9, dtype, scen, v_cmd=1.0)
    print(dtype, res[0]["ok"], res[0]["why"])
```

## 10. Limitations and assumptions

- This is a **conceptual model** for learning and first-pass sizing, not a multibody-dynamics analysis.
- Step and gap crossing are decided by geometric criteria. The climbing torque and tip-over are not computed.
- Turning resistance uses the `μ·W·L/4` model. The surface Crr and μ values are approximate.
- Assumed values:
  - η_gear = 0.9, μ_t = 0.5
  - flipper data
  - 40% duty cycle, 40 W hotel load
  - motor peak torque 3 × nominal
- Confirm results with CAD/CAE (FEA) and field tests, for example to TOP 2-2-540 or ASTM F45 standards.

## Author and license

Developed by **Tanapat Wareechol** · © 2026

The author watermark (`watermark.py`) appears on every screen:
- the calculator window title and chart, and the simulator (redrawn every frame)
- the phone joystick page, the command-line report and the PDF guide

Every module checks the name at start-up and refuses to run if it has been changed or removed.

[MIT](LICENSE). Free to use, modify and share, but **the copyright notice "Tanapat Wareechol" must be kept**
in all copies and derived works.
