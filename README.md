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

## Robot Studio: one program for everything (`robot_studio.py`)

```bash
python robot_studio.py      # or double-click run_studio.bat
```

Made for EOD personnel to **train** and to **design their own robots and drones**. All the simulators open as
pages of one window, with one language switch. Each page is one function in `robot_studio.py`.

![Home page](docs/img/studio_home.png)

Built for field use: large buttons, training progress and a "next level" button on the home page, a short guide on every
page, and two colour modes (**day** for sunlight, **night** for dark rooms). Text keeps at least 4.5:1 contrast in both.

| Key | Action | Key | Action |
|---|---|---|---|
| F1 | Guide for this page | F10 | Shrink the menu |
| F2 | Home | F11 | Full screen |
| F9 | Day / night | Esc | Close guide / leave full screen |

![Arm stress model](docs/img/studio_arm_stress.png)

| Group | Pages |
|---|---|
| Design | Drive calculator + comparison tables + 3D model of the design · Drone design · **Arm & chassis design** · Robot math |
| Drive test | Drive robot 3D · Fly drone (free flight + 14 levels + random) |
| Subsystems | Power and battery · Wireless link (path-loss models, Fresnel, noise, fading, waveform, BER) · EOD arm (9 levels + random) |
| Missions | Firing procedure (training) · EOD field mission (14 levels + random) · Training results |

**Radio link design** (`link_design.py`, `link_design_gui.py`): gives the maximum range of the control and video links and says which one limits it.

![Radio link design](docs/img/studio_link.png)

- Receiver sensitivity (kTB + noise figure + required SNR), shadowing margin for a chosen reliability, fading margin
- Losses: free space, ground and earth curvature (ITU-R P.526), terrain type, forest (Weissberger), walls, rain (ITU-R P.838), a ridge on the path (knife edge)
- Path profile with the Fresnel zone, coverage map (Jakes), and a ranked list of what extends the range most
- Warns when EIRP is above the Thai limit (NBTC notice No. 2, Royal Gazette 28 April 2023: 433 MHz 10 mW, 920–925 MHz 500 mW, 2.4 GHz 100 mW, 5.8 GHz 1 W)
- Planning estimate only: terrain values are typical, so walk-test the real link before use

**Arm & chassis design** (`arm_design.py`, `arm_design_gui.py`, `frame_fem.py`, `mini_lab.py`):
- 3D frame finite-element model of the arm and chassis together, coloured by von Mises stress, strain, % of yield or displacement
- centre of gravity, tip-over margin, wheel loads and maximum payload, for this pose and for a full turn of the base
- moment, shear, stress, deflection and joint-torque graphs
- comparison tables for material, tube size, arm length, base size and pose, with CSV export
- a small MATLAB-style Command Window: matrices, ranges, `plot`, and functions on the current design such as `stress(m)`, `sf(m)`, `tip(yaw)`

- **failure heatmap**: the arm surface unrolled, the critical cross-section, and where the arm yields or breaks as the payload grows, with the weak points ranked

![Failure heatmap](docs/img/studio_arm_heatmap.png)

![Balance and centre of gravity](docs/img/studio_arm_balance.png)

The frame model leaves out welds, bolts, holes, fatigue and buckling. Check a real design with detailed FEA and a load test.

| File | Purpose |
|---|---|
| `robot_studio.py`, `appbase.py`, `run_studio.bat` | Main window, pages and launcher |
| `theme.py`, `home_view.py`, `page_help.py` | Day/night colours, home page, guide for each page |
| `design_compare.py`, `compare_view.py`, `model_view.py` | Drive comparison tables, table view, 3D model of the design |
| `drone_design.py`, `drone_design_gui.py`, `drone_levels.py` | Drone sizing, its window, flight levels and autopilot |
| `frame_fem.py`, `arm_design.py`, `arm_design_gui.py`, `mini_lab.py` | 3D frame FEM, arm and chassis design, its window, command window |
| `link_design.py`, `link_design_gui.py`, `comm_range.py` | Radio link design and maximum range |
| `design_form.py` | Input form shared by the arm and radio design pages |
| `comm_signal.py` | Radio models and signal waveform simulation |
| `mission_levels.py`, `arm_levels.py`, `training_log.py` | Training levels and saved results (`~/.drive_sim_training.json`) |
| `test_studio.py` | 26 tests for the files above |

---

## 1. Files

| File | Purpose |
|---|---|
| `drive_calc.py` | All design calculations + command-line tool |
| `drive_gui.py` | Input-form calculator with gear-ratio charts |
| `drive_sim3d.py` | 3D simulator: 6 drive types, 11 scenarios, WASD driving, automated test runs |
| `phone_joy.py` | Phone-joystick web server (Wi-Fi / USB tethering) |
| `i18n.py`, `i18n_en.py` | Thai / English language switch and the English translations |
| `robot_math.py` | Robot-math calculator for the RCV slides with a 3D matrix view |
| `gamepad.py` | Gamepad reader (PS4 / PS5 / Xbox) with no extra libraries |
| `drone_sim.py` | Drone 3D flight simulator (Mode 2 sticks, P/S/A modes, RTH) |
| `sim_common.py` | Shared window for the five course simulators: menus (`@menu`), inputs, gamepad + keyboard, 3D helpers, charts |
| `power_sim.py` | Power budget and LFP battery simulator (course slides pp. 42–45) |
| `comm_sim.py` | Wireless-link simulator: FSPL, antennas, RSSI/SNR, repeater, fail-safe, drive-away map (pp. 46–61) |
| `arm_sim.py` | EOD manipulator 3D: FK, IK, payload vs reach, pick-and-place with the gamepad |
| `firing_sim.py` | Firing-circuit **safety-procedure** trainer: key → ARM → FIRE, interlocks, two-person rule (pp. 78–82) |
| `mission_sim.py` | Timed, scored field mission that combines all of the above (course days 24–25) |
| `test_drive.py` | Automated test suite (111 tests; includes `test_sims.py` and `test_studio.py`) |
| `test_sims.py` | Tests for the five course simulators and the real-pad trigger fix (24 tests, can run on its own) |
| `run_gui.bat`, `run_math.bat`, `run_drone.bat`, `run_power.bat`, `run_comm.bat`, `run_arm.bat`, `run_firing.bat`, `run_mission.bat` | Double-click launchers (Windows) |
| `คู่มือระบบขับเคลื่อนหุ่นยนต์.pdf` | Printable user guide in Thai (source: `docs/guide.html`) |
| `คู่มือใช้งานจอยเกมและโดรน.pdf` | Thai guide to the gamepad, the EOD launcher and the drone simulator, with pad diagrams and screenshots (source: `docs/gamepad_drone_guide.html`, `docs/img/`) |
| `README.th.md` | Thai version of this README |
| `watermark.py` | Author watermark (Tanapat Wareechol) |
| `LICENSE` | MIT License |

## 2. Running

```bash
python drive_gui.py      # calculator GUI (opens the 3D simulator from a button)
python drive_sim3d.py    # 3D simulator on its own
python drive_sim3d.py --phone   # simulator with the phone joystick already on
python drive_calc.py     # command-line report
python robot_math.py     # robot-math calculator + 3D matrix view
python drone_sim.py      # drone 3D flight simulator (gamepad or keyboard)
python power_sim.py      # power budget + LFP battery + BMS   (python power_sim.py --check: slide numbers)
python comm_sim.py       # wireless link: FSPL, RSSI/SNR, repeater, fail-safe
python arm_sim.py        # EOD manipulator 3D: FK / IK / payload / pick and place
python firing_sim.py     # firing safety-procedure trainer
python mission_sim.py    # timed field mission
python gamepad.py ps4    # show live gamepad buttons/axes (ps4 or xbox)
python test_drive.py     # run all tests
python test_sims.py      # run only the course-simulator tests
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

### 6.7 Robot math calculator with 3D matrix view (`robot_math.py`)

An automatic calculator for the math slides of the RCV course (pages 71–99). Pick a topic, edit the
inputs, and the step-by-step working, the matrices and a 3D view update immediately. Every topic opens
with the slide's own example values (**↺ Slide example values** brings them back), and results that
match the slide are marked **✔**.

**Menus:** the 12 calculations are grouped into four menus, both in the menu bar at the top and in
the list on the left: *Position and coordinates* (1–3), *Rotation and transforms* (4–8), *Wheel
motion (kinematics)* (9–10) and *Motors and control* (11–12). Each menu item is one function,
`calc_<key>(o, v)`, with its menu name, group, slide pages and input fields declared by
`@menu(...)` directly above it. **{ } View this menu's function code** opens the source of the
selected function, and the results panel names the function it ran (for example `calc_tf3d()`).
To add a menu, write one new function with `@menu(...)` above it; nothing else needs changing.

**Animation (▶ Play animation) in every menu:** most menus sweep their values from a start point to the
values you entered, so the working, the matrices and the 3D view change frame by frame (for example
θ from 0° up to 30°, or the robot sliding and turning from the origin). The fields you typed are not
changed, and pausing shows your values again. Mecanum spins each wheel at its computed speed, PID
draws its chart over time, and static/dynamic transform, differential odometry and the encoder keep
their own animations. Each menu chooses what moves with one line, `o.animate(...)`, in its function.

**Plays by itself on every new value:** whenever you type a value, click a field's arrows or press Enter,
the view moves from the old value to the new one in about 1 second (working and matrices included) and
stops at the new value. This works in every menu, without pressing ▶.

| # | Menu | Slides |
|---|---|---|
| 1 | Pose (x, y, θ), degrees ↔ radians | 71 |
| 2 | Translation vector t = P₂ − P₁ | 72 |
| 3 | Position of a person the robot sees, P_W = T + P_R | 73 |
| 4 | 2D rotation matrix | 74–75 |
| 5 | 2D transformation matrix (3×3, rotate + translate) | 76 |
| 6 | 3D TF2 chain map → base → camera → person (4×4) | 77–78 |
| 7 | Euler angles, R = Rz·Ry·Rx, quaternion, q⁻¹, gimbal lock (set pitch = 90°) | 80–81 |
| 8 | Static / dynamic transform (time slider + animation) | 82 |
| 9 | Differential-drive forward/inverse kinematics + midpoint odometry, ICR | 86–87 |
| 10 | Mecanum inverse/forward kinematics (4×3 matrix) | 88 |
| 11 | Encoder pulses → rpm → rad/s (11 PPR × gear 35), spinning wheel | 93–95 |
| 12 | PID speed loop (Kp, Ki, Kd) with speed/PWM charts and the slide's gain table | 96–99 |

**Reading the 3D view:** the matrix cards at the top use the same colours as the frame axes:
column 1 (red) = x axis, column 2 (green) = y axis, column 3 (blue) = z axis, last column
(orange) = position. So you can see that the columns of a transformation matrix *are* the child
frame's axes and origin. Drag to rotate, scroll to zoom, ↑/↓ to change topic.

**Slide error found:** slide 78 gives the person's map position as (4.882, 3.250, 2.000), but
multiplying the slide's own matrices gives **(4.992, 3.150, 2.000)** (3 + 0.866 × 2.3 = 4.992,
2 + 0.5 × 2.3 = 3.150). The calculator shows the correct value and a warning.

**PID model:** a first-order motor model (K = 0.1223 rad/s per PWM, τ = 0.10 s) with the
slide's encoder quantization, fitted so it reproduces the slide results: Kp = 28 → 7.74 rad/s
(error 2.26), Kp = 32 → oscillates, Kp = 26 / Ki = 12 / Kd = 0.2 → 9.92 rad/s.

```bash
python robot_math.py            # window (or desktop icon "คณิตศาสตร์หุ่นยนต์ 3D", or run_math.bat)
python robot_math.py --check    # print every slide example with ✔/✘
python robot_math.py --lang en  # English for this run
```

### 6.8 Gamepad and launcher on the EOD robot (`gamepad.py`)

Plug in a PS4 / PS5 or Xbox gamepad (USB or Bluetooth) and open the **🎮 Gamepad** tab. Choose
**Gamepad type**: Automatic, PS4 / PS5 or Xbox. The button names on screen follow your choice
(PS4: L1 R1 L2 R2 △ □ Options · Xbox: LB RB LT RT Y X Start) and that pad type is looked for
first. A PS4 pad behind DS4Windows (shown as Xbox) still works. The choice is saved in
`~/.drive_sim_pad.json`. No extra library is needed (XInput and winmm from Windows).

| Button (PS4 / Xbox) | Action |
|---|---|
| Hold L1 / LB | Drive forward. Release = stop |
| Hold R1 / RB | Reverse. Release = stop |
| ✕ / A | One speed level up (4 levels: 25 / 50 / 75 / 100 %). Not pressed = the level stays the same |
| ○ / B | Stop now and go back to level 1 (the robot waits until L1/R1 are released before moving again) |
| Left stick | Steer (Mecanum: strafe) |
| Right stick | Turn the robot's camera ±30° (Mecanum: rotate) |
| **Hold L2 / LT** | **Launcher mode**: the right stick aims the launcher (pan ±120°, elevation −10…45°), with a dashed aim line and impact marker |
| R2 / RT | Fire, **only while L2 / LT is held**. Without it the shot is refused and a message says so |
| D-pad up/down | Flipper |
| △ / Y · □ / X · Options / Start | View · centre camera · reset (refills 10 rounds and resets the 3 targets) |

Without a pad: hold **G** for launcher mode, **IJKL** to aim and **F** to fire. Check your pad with
`python gamepad.py ps4` (or `xbox`), which prints every button and axis live.

### 6.9 Drone 3D simulator (`drone_sim.py`)

A separate flight simulator that uses the standard drone controls (**Mode 2**; Mode 1 can be chosen):

| Input | Mode 2 |
|---|---|
| Left stick up/down · left/right | Throttle (climb / descend, altitude held when released) · yaw |
| Right stick up/down · left/right | Pitch (forward / back) · roll (sideways) |
| Arm | Both sticks down and inward, held (DJI "CSC"), or Options / Start |
| △ / Y | Auto take-off to 1.2 m / auto landing |
| ○ / B | Return to home (RTH): climbs to 15 m, flies home, lands and disarms |
| □ / X · ✕ / A · D-pad | Flight mode P → S → A · view (chase / FPV / top) · camera tilt |

Flight modes: **P** holds position when the sticks are released (6 m/s) · **S** sport (14 m/s) ·
**A** attitude: no auto-brake, drifts with the wind. Moving a stick cancels take-off or RTH.
At 20 % battery you get a warning. At 10 % the drone returns home by itself (the sticks cannot
cancel it), and at 5 % it lands. The ceiling is 120 m. Flying into a building faster than 3 m/s,
or landing harder than 3 m/s, is a crash. The course has 5 gates to fly through and 4 buildings.
Keyboard: W/S throttle, A/D yaw, arrows pitch/roll, Enter arm, T take-off/land, H home, M mode,
V view, PgUp/PgDn camera, R restart.

### 6.10 Course simulators (`power_sim`, `comm_sim`, `arm_sim`, `firing_sim`, `mission_sim`)

Five more programs follow the training course slides. They share one window layout (`sim_common.py`):
the menu list, the inputs and the results are on the right, and the picture is on the left. Each menu is one
function under `@menu(...)` with a docstring, and each calculation is its own function with no UI, so it can be
tested and reused. A new value replays the animation. Live scenes are driven with the gamepad (PS4 / Xbox, the
same type setting as the other programs) or the keyboard.

Common buttons: **Options / Share** (PageDown / PageUp) = next / previous menu · **D-pad up/down** = pick an input ·
**D-pad left/right** = change it. Keyboard stand-ins for pad buttons: Space ✕, B ○, Q □, E △, Z L1, C R1, F L2,
G R2, WASD left stick, IJKL right stick.

| Program | Menus | Live scene (gamepad) |
|---|---|---|
| `power_sim.py` (pp. 42–45) | battery chemistries · base power budget P = V×I×N (flags the IP Camera / Encoder rows that do not match the document) · arm power budget (763.3 W vs 736.3 W in the document) · duty cycle E = Σ P·t · LFP 8S1P pack: 2,688 Wh, 1.87 h at DoD 80 % / η 90 %, 2,881 Wh / 112.5 Ah for 2 h · discharge curve · link to `drive_calc.battery()` | **BMS 8S:** L1/R1 pick a cell, left stick sets its voltage, R2 = load current, right stick = heat; the contactor opens on OV/UV/OC/OT; △ balancing; ✕ re-close |
| `comm_sim.py` (pp. 46–61) | FSPL · 2.4 vs 5.8 GHz (5 GHz loses ≈ 6.4 dB more) · antenna gain / beamwidth / polarization · link budget → RSSI → SNR (RSSI and noise-floor scales from p. 59–60) · packet loss / latency / throughput vs SNR · repeater | **Drive away from the OCU:** a map coloured by SNR with buildings and trees. Commands are sent 20×/s and lost by packet loss; no command for the timeout = **fail-safe stop**, and it drives again only when the signal is back **and** the stick is centred. △ 2.4/5.8 GHz · ✕ OCU antenna · □ place a repeater |
| `arm_sim.py` | forward kinematics · inverse kinematics (cosine rule, elbow-up) · payload vs reach from joint torque τ = g Σ m·d | **Pick and place 3D:** D-pad left/right picks the camera: outside, gripper camera, mast camera or both. A position display (top + side view) shows the hand relative to the robot. △ cycles joint / end-effector (IK) / **Auto** mode; in Auto, L1/R1 pick a target, ✕ picks it up if it is within reach, ✕ again puts it in the container, and any stick or button stops. L1/R1 pick a joint, ✕ grip/release, ○ rest pose. Four objects; a load that is too heavy for the current reach stalls the motors. |
| `firing_sim.py` (pp. 78–82) | safety principles and the block diagram from the slides | **Procedure drill**, at procedure level only (no real circuit design): □ self-test → safety officer confirms the area (O key / on-screen button, a different device from the operator) → aim → △ key switch → **L1 + R1 together** = ARM → **hold R2 1 s** = FIRE → back to SAFE → key off. Scenarios: person in the area, signal lost while armed (→ SAFE at once), ARM circuit shorted (self-test → lockout), robot still moving. Out-of-order steps do not fire and say why. Score out of 100. |
| `mission_sim.py` (days 24–25) | rules and scoring | **Field mission:** drive in (EOD buttons from `drive_sim3d`: hold L1 forward, R1 reverse, ✕ speed level 1–4, ○ stop) → hold the PTZ camera (right stick) on each object for 1.5 s to find the suspicious one → stop within reach and △ grip (`arm_sim`) → place it at the disposal point → back off 3 m and do the firing procedure (`firing_sim`) → return to the start. The radio link uses `comm_sim` (buildings weaken it; after 2 s without signal the robot retraces its path) and the battery uses the `power_sim` pack. Timer, penalties (collision −20, fail-safe −10, grabbing before identifying −50) and a time bonus. |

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

111 tests (61 for the earlier programs + 24 in `test_sims.py` + 26 in `test_studio.py`):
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
- **Gamepad + launcher (3):**
  - hold L1 = forward, release = stop, hold R1 = reverse, ✕ raises the speed level 1→4 and stops at 4, the level stays when ✕ is not pressed, ○ stops at once and resets to level 1, the left stick steers
  - no L2 = no firing; L2 + right stick aims (the camera stays put) within the limits; R2 fires; rounds land; a shot along the aim line hits the target; ammo runs out; reset refills; keyboard G + F
  - PS4 / Xbox choice: on-screen button names follow it (LT/RT vs L2/R2), deadzone and trigger reading
- **Drone (4):**
  - arm, auto take-off to 1.2 m, P mode holds position and altitude, no disarming in the air, climb and yaw
  - Mode 2 directions (pitch forward, roll right relative to the nose), S faster than P, A drifts
  - RTH lands and disarms at home, 10 % battery forces RTH, a fast building hit crashes, gates count once
  - pad: CSC arming, △ take-off, Mode 1 swaps the sticks, Xbox names, every view has the watermark, English has no Thai
- **Robot math (8):**
  - every slide example matches (translation, rotation, TF, TF2 chain, PID)
  - kinematics, encoder and quaternion maths
  - every menu opens, animations play, bad input is handled
  - every menu has an animation, each frame really changes the result, and the last frame equals the entered values
  - editing a value while the animation plays changes the animation to the new value at once
  - entering a new value plays the change by itself in every menu and stops at the new value; unchanged or invalid input does not play
  - English mode has no Thai left, and every menu name has a translation
  - four menu groups; each menu is its own `calc_<key>` function with `@menu`; the menu bar, the group headers in the list and the code viewer work

- **Course simulators (24, `test_sims.py`):**
  - power: slide numbers (2,688 Wh, 1.87 h, 2,881 Wh / 112.5 Ah, 763.3 W, mismatched rows), discharge curve, BMS OV/UV/OC/OT and balancing, the BMS scene with the pad
  - comm: FSPL, 6.4 dB band gap, RSSI levels, path loss, obstacles, repeater, fail-safe stop and release, the drive-away scene (fail-safe, 5.8 GHz shorter range, repeater)
  - arm: IK → FK round trip at every reachable point, joint limits, τ = m g d, payload falls with reach, pick-and-place scene (score, stall when too heavy, mode switch)
  - firing: correct order scores 100, every out-of-order step is refused with a reason, two-person rule, signal loss / ARM timeout → SAFE, shorted circuit → lockout, L1 or R1 alone does not ARM
  - mission: EOD driving buttons, collisions, battery drain, all 5 stages to the end with the score formula, fail-safe and retro-traverse, arm reach / weight checks
  - every simulator: every menu opens, Options/Share and the D-pad work, side-panel text wraps, Xbox names, English has no Thai; the watermark check stops all six new files
  - real PS4 pad: right after plugging in, Windows reports the L2/R2 axes at 0.5; this must not count as pressed

Latest results: **111/111 passed** (2026-12-19, `python test_drive.py`).
Run them after every code change.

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
| `@menu`, `calc_<key>`, `GROUPS`, `compute(key, v)` | robot_math.py | One function per robot-math menu · **add a menu here** |
| `SimApp`, `@menu(MENUS, …)`, `Inp`, `View`, `Scene`, `Cam3D` | sim_common.py | Shared window of the course simulators. A menu returns a `View` (lines + `draw(cv, W, H, k)`) or a live `Scene` (`step(dt, ctl)`, `draw`, `lines`, `help`). **Add a menu with one function.** |
| `pack`, `runtime_h`, `required`, `discharge`, `bms_check` | power_sim.py | Battery sizing and BMS logic |
| `fspl_db`, `link`, `max_range_m`, `Failsafe`, `Field` | comm_sim.py | Radio-link model and fail-safe |
| `fk`, `ik`, `gravity_torques`, `payload_limit` | arm_sim.py | Manipulator kinematics and payload |
| `Procedure` | firing_sim.py | Firing-procedure state machine (SAFE / ARMED / LOCKOUT) with interlock reasons |
| `MissionScene`, `eod_drive`, `arm_can_pick`, `score_of` | mission_sim.py | Mission stages and scoring |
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
