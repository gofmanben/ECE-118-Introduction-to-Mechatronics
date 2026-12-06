# ECE 118 - Sluggy Potter and the Philosopher's Slime

**Autonomous robot navigation, tape following, obstacle bypass, tower detection, and two-robot CoppeliaSim competition**

This repository contains the ECE 118 robot firmware (`ECE118_Final.X`), a CoppeliaSim demonstration and two-robot competition (`Simulator`), the original project specification (`ECE118_SluggyPotter.pdf`), and a recorded competition animation (`competition.gif`).

## Competition animation

![Two autonomous robots running the competition simulation](competition.gif)

**What the animation demonstrates:** two robots operate simultaneously in the same simulated field. Both use the **same C navigation and opponent-handling logic, sensor rules, motor commands, and action timeframes**. They are separate robot instances with separate sensor readings and independent controller state: each can detect tape, navigate, encounter and bypass the other robot, react to a beacon, and progress through the mission based on its own observations. The shared simulation clock advances both robots together; the robots do **not** share their state variables or decision outcomes.

## Project requirements and scope

The accompanying **`ECE118_SluggyPotter.pdf`** defines the class challenge:

- Start near the center of an **8 ft × 8 ft** field, at a random orientation, and remain within the **2-inch black tape boundary**.
- Identify the opponent using its **2 kHz IR beacon**, then launch ping-pong balls.
- Find slime tower targets using their **24–26 kHz track wire** and identify the designated hole using the **black vertical stripe/banner**.
- For the **official minimum specification**, score **two direct hits** on the opponent's body and put **one ball through the marked hole on each of two different towers**, all within a **two-minute round**.

**Important simulation distinction:** The included two-robot demonstration uses `ENABLE_COMPETITION_MODE=1`, a *custom simulator game mode* defined by this codebase. In this mode, a robot fires **one feeder cycle** on its first qualifying non-beacon bumper collision, continues tower navigation, and-after its two tower shot cycles-searches for and **touches `/Beacon`** to finish. A beacon touch wins this *simulation mode*. This is **not the same scoring rule** as the official PDF's minimum specification. The simulation tracks feed cycles and touch/completion state; neither alone proves that balls passed through official target holes.

## Main strategy: `ECE118_Final.X/Navigation.c`

`Navigation.c` is the central state machine and is the primary reference for the robot's overall behavior. It coordinates tape sensors, boundary recovery, front-bumper events, opponent bypass, beacon search, tower shots, and the final `DONE` state. `Opponent.c` implements the detailed opponent/bypass operations; `Tower.c` implements banner confirmation and tower feed cycles.

### 1. Find and follow tape; avoid the boundary

The forward-facing tape decision table is preserved from the **bench-test strategy** at the top of `Navigation.c`:

| FL | FM | FR | Navigation state | Left PWM | Right PWM |
|:--:|:--:|:--:|---|---:|---:|
| 0 | 0 | 0 | `FIND_TAPE` | +800 | +800 |
| 1 | 0 | 0 | `FOLLOW_TAPE` | +500 | +600 |
| 1 | 1 | 0 | `FOLLOW_TAPE` | +600 | +600 |
| 0 | 1 | 0 | `FOLLOW_TAPE` | +600 | +500 |
| * | * | 1 | `BOUNDARY_TURN` | +600 | -600 |

- `FL`, `FM`, and `FR` mean front-left, front-middle, and front-right tape sensor; `*` means either sensor value.
- **`FR` has priority over `FL` and `FM`**: whenever `FR=1`, the controller commands a **right pivot** to protect against leaving the field.
- The rear tape sensors (`RL`, `RM`, `RR`) support navigation when reversing, subject to the active state.
- The code also handles transient tape loss, reacquisition, boundary status, and recovery. Two `BOUNDARY_TURN` entries without an intervening `FIND_TAPE` can mark the boundary as known.
- This table documents the **forward-direction bench test**, not every recovery, reverse, or competition-specific override in the full state machine.

### 2. Opponent encounter and 12-step bypass: `Opponent.c`

When the front bumper (`FB`) detects an obstacle, the navigation controller begins a controlled reverse-and-turn maneuver rather than continuing to push into the obstacle. This allows it to **avoid or go around another robot**, return to tape navigation, and resume seeking mission targets. The full strategy distinguishes the *global robot `STATE`* from a *local bypass phase/STEP*; names such as `EXIT_FORWARD` describe a maneuver phase, not necessarily a separate global `RobotState`.

The 12-step sequence, based on the reference table in `Opponent.c`, is:

| Step | State / phase | Operation | Next |
|---:|---|---|---|
| 1 | `FIND_TAPE` / `FOLLOW_TAPE` | Locate or follow tape | `FB=1` → 2 |
| 2 | `OPP_BYPASS_1` | Begin first bypass | 3 |
| 3 | `OPP_BACK_UP` | Reverse **400 ms**; check analog beacon input `V4` where enabled | 4 |
| 4 | `OPP_BYPASS_1 / EXIT_TURN` | Turn **right ~90°** | Optional `OPP_SHOT` on verified `V4` in normal mode; otherwise 5 |
| 5 | `EXIT_SIDE` | Drive forward; check `FB` | 6 |
| 6 | `EXIT_TURN_LEFT` | Turn **left ~90°** | 7 |
| 7 | `EXIT_FORWARD` | Forward **700 ms**, then stop and check `FB` for **200 ms** | `FB=1` → 2; clear → 8 |
| 8 | `OPP_BYPASS_2 / EXIT_FINAL_LEFT` | Turn **left ~90°**, ignore `FB` while completing the turn | 9 |
| 9 | `FIND_TAPE` | Restore tape search and await next contact | `FB=1` → 10 |
| 10 | `OPP_BYPASS_2` | Start second-side bypass | 11 |
| 11 | `OPP_BACK_UP` | Reverse **400 ms** | 12 |
| 12 | `OPP_BYPASS_3 / EXIT_RETRY_RIGHT` | Turn **right ~90°** to retry | 7 |

**Timing note:** the header comment in `Opponent.c` describes STEP 5 as **500 ms**, while the compiled configuration in `Opponent.h` sets `OPP_BYPASS_SIDE_MS` to **550 ms** and the `Navigation.c` step log also reports **550 ms**. **550 ms is the current configured STEP 5 duration**. The turn target is a nominal 90°; the code uses measured yaw when available and has timing estimates/fallbacks (see `Opponent.h`). These timings are shared by both competition robots.

**Bypass behavior and sensor gating**

- `FB` remains relevant to obstacle contact; analog `V4` and the TOP target sensor have their own detection paths.
- Steps **1 and 9** use tape sensors. When `ENABLE_COMPETITION_MODE=0`, bypass tape checks are disabled during **2–8 and 10–12**. In **competition mode 1**, tape protection remains available during bypass.
- A new `FB` event during STEP 7 can restart at STEP 2; STEP 8 completes its turn before entering STEP 9, even if `FB` activates.
- STEP 12 returns to STEP 7 rather than restarting the entire search.
- When enabled in normal mode, confirmed `V4` contact after STEP 3 can lead to two opponent feed cycles between STEP 4 and STEP 5. Competition mode follows the separate one-shot/non-beacon collision rule described above.

### 3. Detect and shoot slime towers

The TOP sensor looks for the tower's vertical banner while the robot is in an eligible tape-following state. `Tower.c` debounces the detection, stops the motors while a servo feed cycle runs, and prevents repeated shots at an uninterrupted banner detection. `Tower.h` currently specifies:

- `TOWER_TARGET_COUNT = 2` - two tower feed cycles/target detections are required before the next mission stage.
- `BANNER_CLEAR_MS = 600` - the banner must clear for rearming.
- `TOWER_REARM_MS = 3000` - minimum rearm spacing between tower shots.

The original project identifies towers by track wire and judges actual balls through marked holes; the code's TOP/banner-triggered feed sequence is the behavior to inspect for this simulator and firmware implementation.

### 4. Search for the beacon and finish

`BeaconDetector.c`, `Opponent.c`, and `Navigation.c` coordinate beacon presence checks, scanning, approach, and opponent shooting/termination behavior.

- In **normal mode** (`ENABLE_COMPETITION_MODE=0`), verified opponent-beacon detection can trigger a two-shot sequence. After the second tower, the navigation code only begins an additional **360° analog `V4` opponent search if the opponent objective is still incomplete** (`opponentDone == 0`); if the opponent has already been handled, it proceeds to `DONE` rather than scanning unnecessarily.
- In the **included two-robot competition mode** (`ENABLE_COMPETITION_MODE=1`), each robot operates independently: it navigates and bypasses collisions, takes its one eligible non-beacon contact shot, completes two tower shot cycles, then uses `V4` and the simulator forward-ray identity to locate `/Beacon`. The winner is the first robot that meets the simulation's beacon-touch completion condition. A `DONE` state stops its motors.

In other words, **navigation and avoidance do not end the mission**: after navigating the course and handling opponent encounters, the robot continues with tower targets and the beacon objective according to the selected mode.

## Two robots: identical logic, synchronized time, independent state

`Simulator/competition.py` creates two `RobotController` objects, one for `/Robot1` and one for `/Robot2`:

- Both load builds of the **same C source files** (`Navigation.c`, `Opponent.c`, `TapeSensor.c`, `BeaconDetector.c`, and `Tower.c`).
- The launch batch file builds `sim_robot1.dll` with `-DENABLE_COMPETITION_MODE=1` and copies the same binary to `sim_robot2.dll`.
- Each DLL is loaded separately to provide **independent C static variables**, bypass phases, detector history, tower counters, and states. This is *identical behavior logic*, not a shared mind or predetermined identical trajectory.
- Every simulation step provides **the same simulation timestamp** to both controllers, while each receives **its own** camera, bumper, heading, and beacon readings. It then computes its own PWM motor outputs.
- `RUN_SECONDS = 120.0` sets a **120-second simulated round**. Pressing **Space** pauses/resumes both robots together. If either controller reaches its finishing condition first, the simulator declares that robot the winner; simultaneous completion is a draw.
- The simulation accepts an existing `RobotsCompetition.simscene.xml` with `/Robot1` and `/Robot2`, or can duplicate a single `/Robot` model when auto-create is enabled.

## Running the competition on Windows

**Prerequisites:** CoppeliaSim with the Python remote API usable by `demo.py`/`competition.py`, Python and its required simulation packages, and **MinGW-w64 GCC** on `PATH`.

1. Open `Simulator/RobotsCompetition.simscene.xml` in CoppeliaSim, with the simulation **stopped**.
2. Run `Simulator/competition.bat`. It compiles two independent simulator controller DLLs from the shared C sources, then launches `competition.py`.
3. Watch the robots' individual state, tape-sensor, bumper, and PWM diagnostics in the console. **Space** pauses/resumes both at the same simulation instant.
4. Review `competition.gif` for an animated illustration of the two-robot run.

For a single-robot demonstration, see `Simulator/demo.bat` and `Simulator/demo.py`. The embedded PIC32/MPLAB X firmware sources are under `ECE118_Final.X/`; simulator builds use the host interface in `Simulator/SimHost.c` and `Simulator/SimulatorSupport/`.

## File guide

| File or directory | Purpose |
|---|---|
| `ECE118_SluggyPotter.pdf` | Original assignment rules, field, objectives, and official scoring |
| `competition.gif` | Animated two-robot competition illustration |
| `ECE118_Final.X/Navigation.c` | **Primary strategy reference:** state machine, tape table, routing between tasks |
| `ECE118_Final.X/Opponent.c` / `.h` | 12-step bypass, opponent contact, scan, and shooting phases |
| `ECE118_Final.X/TapeSensor.c` | Tape sensor processing |
| `ECE118_Final.X/Tower.c` / `.h` | TOP/banner confirmation and tower shot bookkeeping |
| `ECE118_Final.X/BeaconDetector.c` | Beacon sensing support |
| `ECE118_Final.X/Servo.c` and `Motor.c` | Ball-feed actuation and drive control |
| `ECE118_Final.X/ES_Configure.h` | Hardware feature toggles and competition-mode selection |
| `Simulator/competition.py` | Runs both autonomous robot instances on one clock |
| `Simulator/competition.bat` | Compiles the competition-mode DLLs and launches the run |
| `Simulator/RobotsCompetition.simscene.xml` | Two-robot competition scene |
| `Simulator/demo.py` / `demo.bat` | Single-robot simulation runner |


