"""Transport-only bridge between CoppeliaSim and the original ECE118 C navigation.

Reads six downward-facing vision sensors, one banner-facing sensor, and contact force.
Calls the compiled C controller with seven digital inputs and applies C motor PWM.
No navigation logic or movement sequence is implemented in Python.
"""
from __future__ import annotations

import ctypes
import math
import sys
import time
from pathlib import Path


# Simulator configuration. These values are fixed for the current test setup.
# The angle-test runner calls main(start_pose=...) directly.
AUTO_PAUSE = False  # True pauses after STEP x; False runs continuously
SIMULATION_DURATION_S = 120.0
MOTOR_RPM_AT_FULL_PWM = 100.0
LEFT_MOTOR_SIGN = 1
RIGHT_MOTOR_SIGN = 1
TAPE_DARK_PIXEL_THRESHOLD = 110.0
TAPE_MIN_DARK_FRACTION = 0.15
BANNER_WHITE_MIN = 180
BANNER_MIN_WHITE_FRACTION = 0.05
BUMPER_FORCE_THRESHOLD_N = 1.0
BUMPER_CONFIRMATION_MS = 30.0
# Diagnostics only: higher frequency while escaping the boundary.
BOUNDARY_LOG_INTERVAL_S = 0.10


# Assign a consistent terminal color to each navigation state.
STATE_COLORS = {
    'FIND_TAPE': '36',          # Cyan
    'FOLLOW_TAPE': '32',        # Green
    'BUMPED': '91',             # Bright red
    'SHOOT_AT_TOWER': '35',     # Magenta
    'TOWER_SHOT': '96',
    'OPP_SHOT': '95',  # Bright magenta: opponent shot state
    'OPP_BACK_UP': '93',     # Bright yellow: bumper retreat
    'OPP_BYPASS_1': '34',   # Blue: first bypass
    'OPP_BYPASS_2': '94',   # Bright blue: second bypass
    'OPP_BYPASS_3': '36',   # Cyan: retry turn
    'DONE': '92',
    'FIND_OPPONENT': '34',      # Blue
    'OPP_SEARCH': '94',         # Bright blue
    'OPP_APPROACH': '92',       # Bright green
    'OPP_BACKOFF': '93',        # Bright yellow
    'OPP_SPINUP': '95',         # Bright magenta
    'OPP_SHOOT': '96',          # Bright cyan
    'OPP_DONE': '37',           # White
    'OPP_FAILED': '91',         # Bright red
    'APPROACH_OPPONENT': '92',  # Bright green
    'COLLISION_BACKOFF': '93',  # Bright yellow
    'SHOOT_AT_OPPONENT': '96',  # Bright cyan
    'DONE': '37',               # White
    'BOUNDARY_BACK_UP': '91',   # Bright red: emergency escape
    'BOUNDARY_TURN': '93',      # Bright yellow: turn away from the boundary
    'BACK_UP': '93',            # Bright yellow
    'GO_RIGHT': '94',           # Bright blue
    'GO_FORWARD': '92',         # Bright green
    'GO_LEFT': '95',            # Bright magenta
    'PROBE_FORWARD': '96',      # Bright cyan
    'DETOUR_ALIGN': '94',       # Bright magenta
    'DETOUR_STRAIGHT': '92',    # Bright green
    'DETOUR_EXIT_RIGHT': '94',
    'CHECK_CONTACT': '96',
    'SCAN_RIGHT': '96',
    'RETURN_HEADING': '96',
    'BARRIER_BACKTRACK': '93',
    'BARRIER_REVERSE': '93',  # Bright blue
}


def enable_state_colors():
    """Enable ANSI colors in Windows consoles when supported."""
    if not sys.stdout.isatty():
        return False
    if sys.platform != 'win32':
        return True
    try:
        kernel32 = ctypes.windll.kernel32
        handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
        mode = ctypes.c_ulong()
        if not kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
            return False
        return bool(kernel32.SetConsoleMode(handle, mode.value | 0x0004))
    except (AttributeError, OSError):
        return False


def colored_state(state):
    """Color only the state name; leave the rest of the log unchanged."""
    color = STATE_COLORS.get(state)
    if not STATE_COLOR_ENABLED or color is None:
        return state
    return f'\x1b[{color}m{state}\x1b[0m'


STATE_COLOR_ENABLED = False


def colored_pwm(left_pwm, right_pwm):
    """Highlight PWM commands in bright magenta without modifying motor output."""
    value = f'PWM L/R={left_pwm:+d}/{right_pwm:+d}'
    if not STATE_COLOR_ENABLED:
        return value
    return f'\x1b[95m{value}\x1b[0m'


def get_remote_client():
    """Load the CoppeliaSim ZeroMQ API client."""
    try:
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    except ImportError:
        from zmqRemoteApi import RemoteAPIClient
    return RemoteAPIClient()


def classify_tape_image(image, threshold, min_dark_fraction):
    """Classify a tape camera frame by dark-pixel coverage, not mean RGB.

    A partially visible black line must count as tape even while most of the
    sensor image is white. The RGB threshold selects dark pixels; the coverage
    threshold decides whether the digital sensor reports tape. This is a
    simulator camera approximation, not an exact IR reflectance measurement.
    """
    if not image or len(image) % 3:
        raise ValueError('Invalid RGB888 image length')
    # Loop once over RGB triples for both the diagnostic mean and coverage.
    total = 0
    dark_count = 0
    cutoff = threshold * 3.0
    for index in range(0, len(image), 3):
        rgb_sum = image[index] + image[index + 1] + image[index + 2]
        total += rgb_sum
        if rgb_sum < cutoff:
            dark_count += 1
    pixel_count = len(image) // 3
    mean_brightness = total / len(image)
    dark_fraction = dark_count / pixel_count
    return int(dark_fraction >= min_dark_fraction), mean_brightness, dark_fraction


def get_binary_sensor(sim, sensor, threshold, min_dark_fraction):
    """Read one tape camera and classify any sufficiently visible black line."""
    image, resolution = sim.getVisionSensorImg(sensor)
    if not image:
        raise RuntimeError('Vision sensor returned no image; check scene/sensor settings')
    if len(image) != int(resolution[0]) * int(resolution[1]) * 3:
        raise RuntimeError('Unexpected vision sensor image length or resolution')
    return classify_tape_image(image, threshold, min_dark_fraction)


def get_white_banner_sensor(sim, sensor, rgb_min, min_fraction):
    """Detect a white banner by RGB color instead of average brightness.

    A pixel counts as white only when its red, green, AND blue channels are
    above rgb_min. This avoids detecting bright red/green/blue tower faces
    as white. Detection requires a minimum fraction of white image pixels.

    The camera must be aimed at the banner: a white wall or other white
    object in its view could also trigger detection.
    """
    image, resolution = sim.getVisionSensorImg(sensor)
    if not image:
        raise RuntimeError('Banner vision sensor returned no image')

    pixel_count = int(resolution[0]) * int(resolution[1])
    if len(image) != pixel_count * 3:
        raise RuntimeError('Unexpected banner image length or resolution')

    white_count = 0
    for index in range(0, len(image), 3):
        r, g, b = image[index], image[index + 1], image[index + 2]
        if r >= rgb_min and g >= rgb_min and b >= rgb_min:
            white_count += 1

    white_fraction = white_count / pixel_count
    mean_brightness = sum(image) / len(image)
    detected = int(white_fraction >= min_fraction)
    return detected, mean_brightness, white_fraction


def optional_proximity_sensor(sim, path):
    """Look up an optional opponent or bumper proximity sensor."""
    try:
        return sim.getObject(path)
    except Exception:
        return None


def bumper_pressed(sim, handle, threshold):
    """Convert physical bumper force into the digital contact input for C."""
    result, force, _torque = sim.readForceSensor(handle)
    if result <= 0 or not force:
        return 0
    return int(math.sqrt(sum(component * component for component in force)) >= threshold)


class BumperDebouncer:
    """Confirm force contact across simulation time, rejecting one-step impulses.

    Delays only the rising edge; releases immediately so an escape is not
    held by an old contact. Each bumper has its own independent filter.
    """
    def __init__(self, confirm_seconds):
        self.confirm_seconds = confirm_seconds
        self.since = None
        self.pressed = 0

    def update(self, raw_pressed, now):
        if not raw_pressed:
            self.since = None
            self.pressed = 0
        elif not self.pressed:
            if self.since is None or now < self.since:
                self.since = now
            if now - self.since + 1e-9 >= self.confirm_seconds:
                self.pressed = 1
        return self.pressed


def proximity_detected(sim, handle):
    """Forward ray counts ONLY an actual Beacon scene object, not a wall.

    This is sensor identification/transport, not navigation logic. C decides
    between two shots and obstacle avoidance from its digital input.
    """
    result = sim.readProximitySensor(handle)
    if not isinstance(result, (tuple, list)) or not result or not result[0]:
        return 0
    # CoppeliaSim returns the detected object handle in slot 3.
    if len(result) < 4:
        return 0
    obj = result[3]
    if obj is None or obj < 0:
        return 0
    while obj >= 0:
        alias = sim.getObjectAlias(obj, -1)  # Naked alias; option 1 returns an object path
        if alias == 'Beacon':
            return 1
        obj = sim.getObjectParent(obj)
    return 0


def space_pressed():
    """Read Space without blocking the CoppeliaSim bridge (Windows console).

    Windows msvcrt reads console keystrokes immediately; no Enter is needed.
    Other platforms do not support this console shortcut in this version.
    """
    if sys.platform != 'win32':
        return False
    import msvcrt
    pressed = False
    while msvcrt.kbhit():
        key = msvcrt.getwch()
        if key in ('\x00', '\xe0'):
            # Ignore the second code of a function/arrow key.
            if msvcrt.kbhit():
                msvcrt.getwch()
        elif key == ' ':
            pressed = not pressed
    return pressed


def robot_and_wheel_angles(sim, robot, left_motor, right_motor):
    """Read actual orientation and wheel-joint positions (degrees).

    YAW is the robot heading in world coordinates; wheel angles are shaft
    positions, NOT steering angles or PWM. Joint angles may wrap at +/-180 deg.
    This readout is diagnostic and never changes motor commands.
    """
    yaw_deg = math.degrees(sim.getObjectOrientation(robot, -1)[2])
    left_deg = math.degrees(sim.getJointPosition(left_motor))
    right_deg = math.degrees(sim.getJointPosition(right_motor))
    return yaw_deg, left_deg, right_deg


def angle_log(sim, robot, left_motor, right_motor, now, bits, state, prefix, pwm_left, pwm_right):
    """Include robot yaw, both wheel angles and tape bits in one timestamped log."""
    yaw, left, right = robot_and_wheel_angles(sim, robot, left_motor, right_motor)
    tape = ''.join(str(bit) for bit in bits[:6])
    print(f't={now:6.2f}s  {prefix} YAW={yaw:+7.1f}deg'
          f'  WHEEL_DEG L/R={left:+7.1f}/{right:+7.1f}'
          f'  TAPE[FL FM FR | RL RM RR]={tape[:3]}|{tape[3:]}'
          f'  STATE={colored_state(state)}'
          f'  {colored_pwm(pwm_left, pwm_right)}', flush=True)


def main(start_pose=None, verbose=True):
    global STATE_COLOR_ENABLED
    STATE_COLOR_ENABLED = enable_state_colors()
    # Link the Python transport to the compiled, original C navigation.
    lib = Path(__file__).resolve().parent / (
        'sim_robot.dll' if sys.platform == 'win32' else 'libsim_robot.so'
    )
    if not lib.exists():
        raise SystemExit(f'Missing {lib.name}; run the build script first')
    dll = ctypes.CDLL(str(lib))
    dll.SimHost_Init.argtypes = []
    dll.SimHost_Init.restype = None
    dll.SimHost_SetSensors.argtypes = [ctypes.c_ubyte] * 7
    dll.SimHost_SetSensors.restype = None
    dll.SimHost_SetHeadingTenths.argtypes = [ctypes.c_int]
    dll.SimHost_SetHeadingTenths.restype = None
    dll.SimHost_SetBeaconDetected.argtypes = [ctypes.c_ubyte]
    dll.SimHost_SetBeaconDetected.restype = None
    dll.SimHost_SetForwardRayBeaconHit.argtypes = [ctypes.c_ubyte]
    dll.SimHost_SetForwardRayBeaconHit.restype = None
    dll.SimHost_GetShotsCompleted.argtypes = []
    dll.SimHost_GetShotsCompleted.restype = ctypes.c_ubyte
    dll.SimHost_GetTowerShotsCompleted.argtypes = []
    dll.SimHost_GetTowerShotsCompleted.restype = ctypes.c_int
    dll.SimHost_SetBumperPressed.argtypes = [ctypes.c_ubyte]
    dll.SimHost_SetBumperPressed.restype = None
    dll.SimHost_PopStep.argtypes = []
    dll.SimHost_PopStep.restype = ctypes.c_int
    dll.SimHost_Step.argtypes = [ctypes.c_double]
    dll.SimHost_Step.restype = None
    dll.SimHost_GetMotors.argtypes = [ctypes.POINTER(ctypes.c_int)] * 2
    dll.SimHost_GetMotors.restype = None
    # The returned string is owned by the C library; ctypes decodes a copy.
    dll.SimHost_GetStateName.argtypes = []
    dll.SimHost_GetStateName.restype = ctypes.c_char_p
    # Read-only C state diagnostics. Python never decides robot movement.
    dll.SimHost_IsDrivingInReverse.argtypes = []
    dll.SimHost_IsDrivingInReverse.restype = ctypes.c_ubyte
    dll.SimHost_BoundaryKnown.argtypes = []
    dll.SimHost_BoundaryKnown.restype = ctypes.c_ubyte
    dll.SimHost_OpponentStatus.argtypes = []
    dll.SimHost_OpponentStatus.restype = ctypes.c_int

    client = get_remote_client()
    sim = client.require('sim')

    # Each scene path is declared explicitly for easy maintenance.
    # Motors
    LEFT_MOTOR = sim.getObject('/Robot/LeftMotor')
    RIGHT_MOTOR = sim.getObject('/Robot/RightMotor')

    # Six tape sensors: their ordering must match SimHost_SetSensors().
    FRONT_LEFT = sim.getObject('/Robot/TapeSensors/FrontLeft')
    FRONT_MIDDLE = sim.getObject('/Robot/TapeSensors/FrontMiddle')
    FRONT_RIGHT = sim.getObject('/Robot/TapeSensors/FrontRight')
    REAR_LEFT = sim.getObject('/Robot/TapeSensors/RearLeft')
    REAR_MIDDLE = sim.getObject('/Robot/TapeSensors/RearMiddle')
    REAR_RIGHT = sim.getObject('/Robot/TapeSensors/RearRight')

    # 'Top' is the actual banner vision sensor name in Robot.simscene.xml.
    BANNER = sim.getObject('/Robot/TapeSensors/Top')
    # Analog V4 envelope simulation; tune to the physical IR receiver's reach and field of view
    BEACON_RANGE_M = 2.0
    BEACON_HALF_ANGLE_DEG = 25.0
    BEACON_OBJECT = optional_proximity_sensor(sim, '/Beacon')
    if BEACON_OBJECT is None:
        print('WARNING: /Beacon object not found; analog V4 cannot detect a target', flush=True)

    # Only the physical front bumper is used by this minimal navigator.
    FRONT_RAY = optional_proximity_sensor(sim, '/Robot/TapeSensors/Forward')
    if FRONT_RAY is None:
        raise SystemExit('Missing forward opponent sensor /Robot/TapeSensors/Forward')
    FRONT_BUMPER = optional_proximity_sensor(sim, '/Robot/FrontBumperForce')
    if FRONT_BUMPER is not None and sim.getObjectType(FRONT_BUMPER) != sim.object_forcesensor_type:
        raise SystemExit('Robot/FrontBumperForce exists but is not a Force Sensor.')

    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit('Stop the scene simulation before starting bridge.py')

    client.setStepping(True)
    left_pwm, right_pwm = ctypes.c_int(), ctypes.c_int()
    previous_log_bucket = -1
    previous_boundary_log_bucket = -1
    previous_state = None
    last_opponent_top_log_bucket = -1
    last_ray_log_bucket = -1
    last_ray_hit = None
    top_detection_error_reported = False
    previous_shots = 0
    previous_tower_shots = 0
    previous_bumper = None
    front_bumper_filter = BumperDebouncer(BUMPER_CONFIRMATION_MS / 1000.0)
    paused = False
    dll.SimHost_Init()
    robot = sim.getObject('/Robot')
    if start_pose is not None:
        x, y, angle = start_pose
        position = sim.getObjectPosition(robot, -1)
        sim.setObjectPosition(robot, -1, [float(x), float(y), position[2]])
        orientation = sim.getObjectOrientation(robot, -1)
        sim.setObjectOrientation(robot, -1, [orientation[0], orientation[1], math.radians(angle)])
        print(f'START: x={x:+.2f} y={y:+.2f} yaw={angle} degrees')
    result = {'done': False, 'state': 'UNKNOWN', 'time': 0.0}
    sim.startSimulation()
    try:
        while float(sim.getSimulationTime()) < SIMULATION_DURATION_S:
            # In stepping mode, CoppeliaSim advances ONLY when client.step()
            # is called. Skipping that call freezes physics, simulation time,
            # motor movement, and the C navigation clock without resetting PWM.
            if space_pressed():
                paused = not paused
                print('PAUSED - press SPACE to resume.' if paused else 'RESUMED.')
            if paused:
                time.sleep(0.04)  # Avoid busy-waiting while paused.
                continue

            now = float(sim.getSimulationTime())

            # Read all seven sensors BEFORE running the C navigation tick.
            # The order matches the FL/FM/FR and RL/RM/RR pin groups.
            readings = [
                get_binary_sensor(sim, FRONT_LEFT, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
                get_binary_sensor(sim, FRONT_MIDDLE, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
                get_binary_sensor(sim, FRONT_RIGHT, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
                get_binary_sensor(sim, REAR_LEFT, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
                get_binary_sensor(sim, REAR_MIDDLE, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
                get_binary_sensor(sim, REAR_RIGHT, TAPE_DARK_PIXEL_THRESHOLD, TAPE_MIN_DARK_FRACTION),
            ]
            banner_detected, banner_brightness, banner_white_fraction = get_white_banner_sensor(
                sim, BANNER, BANNER_WHITE_MIN, BANNER_MIN_WHITE_FRACTION)
            # The same TOP camera can detect a banner or the Opponent object.
            # Restrict Beacon-specific detection to a confirmed second side,
            # so ordinary tower detection is unchanged before that point.
            side_two_known = bool(dll.SimHost_OpponentStatus() & 2)
            beacon_top_seen = False
            if side_two_known and BEACON_OBJECT is not None:
                # Test the actual TOP camera against the Beacon object.
                # No detection is injected based on elapsed time or step number.
                try:
                    beacon_top_seen = bool(sim.checkVisionSensor(BANNER, BEACON_OBJECT)[0])
                except Exception as exc:
                    if not top_detection_error_reported:
                        print(f'TOP opponent visibility check failed: {exc}', flush=True)
                        top_detection_error_reported = True
            if side_two_known and int(now * 4) != last_opponent_top_log_bucket:
                print(f't={now:6.2f}s  BEACON TOP SOURCE: BANNER={banner_detected} CAMERA_BEACON={int(beacon_top_seen)} TOP={0 if banner_detected or beacon_top_seen else 1} STATUS={dll.SimHost_OpponentStatus()}', flush=True)
                last_opponent_top_log_bucket = int(now * 4)
            # Active LOW on both the simulator and the real robot
            banner_bit = 0 if (banner_detected or beacon_top_seen) else 1
            bits = [item[0] for item in readings] + [banner_bit]
            dll.SimHost_SetSensors(*bits)
            # One front-bumper input only. Debounced before passing to PIC32 C logic.
            raw_bumper = bumper_pressed(sim, FRONT_BUMPER, BUMPER_FORCE_THRESHOLD_N) if FRONT_BUMPER is not None else 0
            bumper = front_bumper_filter.update(raw_bumper, now)
            previous_bumper_before_update = previous_bumper
            if previous_bumper is not None and bumper != previous_bumper:
                print(f't={now:6.2f}s  FRONT_BUMPER {previous_bumper} -> {bumper}', flush=True)
            previous_bumper = bumper
            dll.SimHost_SetBumperPressed(bumper)
            # The real receiver sees a 2-kHz beacon over a field of view, not a thin ray
            # Use the Forward sensor orientation for heading, but a cone for analog V4
            beacon_bit = 0
            beacon_distance = -1.0
            beacon_angle = 180.0
            if BEACON_OBJECT is not None:
                emitter = sim.getObjectPosition(FRONT_RAY, -1)
                target = sim.getObjectPosition(BEACON_OBJECT, -1)
                dx, dy = target[0] - emitter[0], target[1] - emitter[1]
                beacon_distance = math.hypot(dx, dy)
                forward_matrix = sim.getObjectMatrix(FRONT_RAY, -1)
                forward_x, forward_y = forward_matrix[2], forward_matrix[6]
                forward_len = math.hypot(forward_x, forward_y)
                if beacon_distance > 1e-6 and forward_len > 1e-6:
                    cosine = (dx * forward_x + dy * forward_y) / (beacon_distance * forward_len)
                    beacon_angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
                beacon_bit = int(beacon_distance <= BEACON_RANGE_M and beacon_angle <= BEACON_HALF_ANGLE_DEG)
            dll.SimHost_SetBeaconDetected(beacon_bit)
            # Actual proximity-ray hit, not a geometric guess from the beacon cone.
            # Identify any child shape under /Beacon by following parent handles.
            try:
                forward_ray_beacon = proximity_detected(sim, FRONT_RAY)
            except Exception as exc:
                forward_ray_beacon = 0
                if last_ray_hit is None:
                    print(f'FORWARD beacon ray read failed: {exc}', flush=True)
            dll.SimHost_SetForwardRayBeaconHit(forward_ray_beacon)
            # Diagnostics let us distinguish V4 PRESENT from a true ray hit.
            ray_bucket = int(now * 2)
            if (forward_ray_beacon != last_ray_hit or
                    (dll.SimHost_GetStateName().decode('ascii') == 'OPP_SEARCH' and
                     ray_bucket != last_ray_log_bucket)):
                if dll.SimHost_GetStateName().decode('ascii') == 'OPP_SEARCH':
                    print(f't={now:6.2f}s  TARGET GATE: V4_CONE={beacon_bit} '
                          f'RAY_BEACON={forward_ray_beacon} '
                          f'range={beacon_distance:.2f}m angle={beacon_angle:.1f}deg', flush=True)
                    last_ray_log_bucket = ray_bucket
            last_ray_hit = forward_ray_beacon
            if previous_bumper is not None and bumper == 0 and previous_bumper_before_update == 1:
                print(f't={now:6.2f}s  BEACON SIM V4 SOURCE: range={beacon_distance:.2f}m angle={beacon_angle:.1f}deg V4={1968 if beacon_bit else 1774}mV', flush=True)
            # Pass actual CoppeliaSim yaw to stop a full 360-degree scan.
            yaw_deg = math.degrees(sim.getObjectOrientation(robot, -1)[2])
            dll.SimHost_SetHeadingTenths(round(yaw_deg * 10))
            dll.SimHost_Step(now)  # Navigation.c controls all motor decisions.
            # STEP events come from the C controller, not from Python motion logic
            step_events = []
            while True:
                step_number = dll.SimHost_PopStep()
                if not step_number:
                    break
                step_events.append(step_number)
            if AUTO_PAUSE and any(step not in (2, 10) for step in step_events):
                paused = True
                print('PAUSED - press SPACE to continue.', flush=True)
            dll.SimHost_GetMotors(ctypes.byref(left_pwm), ctypes.byref(right_pwm))
            # Observe C state after the navigation tick; no control decisions in Python.
            state = dll.SimHost_GetStateName().decode('ascii')
            if state == 'OPP_SEARCH' and previous_state != state:
                print(f't={now:6.2f}s  BEACON V4 SCAN ACTIVE; DETECTED={beacon_bit} range={beacon_distance:.2f}m angle={beacon_angle:.1f}deg', flush=True)
            if state == 'OPP_APPROACH' and previous_state != state:
                print(f't={now:6.2f}s  OPPONENT DETECTED - APPROACH UNTIL FB', flush=True)
            if state == 'OPP_SHOT' and previous_state != state:
                print(f't={now:6.2f}s  OPPONENT SHOT FEEDER STARTED', flush=True)
            tower_shots = int(dll.SimHost_GetTowerShotsCompleted())
            if tower_shots != previous_tower_shots:
                print(f't={now:6.2f}s  TOWER SHOT {tower_shots}/2 FEED CYCLE COMPLETE', flush=True)
                previous_tower_shots = tower_shots
            shots = int(dll.SimHost_GetShotsCompleted())
            if shots != previous_shots:
                print(f't={now:6.2f}s  OPPONENT SHOT {shots}/2 FEED CYCLE COMPLETE', flush=True)
                previous_shots = shots
            result.update(state=state, time=now)
            if state != previous_state:
                print(f't={now:6.2f}s  STATE {colored_state(previous_state or "START")} -> {colored_state(state)}', flush=True)
                angle_log(sim, robot, LEFT_MOTOR, RIGHT_MOTOR, now, bits, state, 'TRANSITION', left_pwm.value, right_pwm.value)
                # Capture the exact 10 ms sensor snapshot at an emergency
                # transition, not only the periodic 500 ms status report.
                if state in ('BOUNDARY_BACK_UP', 'BOUNDARY_TURN'):
                    reverse = bool(dll.SimHost_IsDrivingInReverse())
                    leading = bits[3:6] if reverse else bits[0:3]
                    print(f't={now:6.2f}s  BOUNDARY DETAIL'
                          f'  DIR={"REVERSE" if reverse else "FORWARD"}'
                          f'  FL/FM/FR={bits[0:3]}  RL/RM/RR={bits[3:6]}'
                          f'  LEADING={leading}'
                          f'  FB={bumper}', flush=True)
                previous_state = state

            # PWM -> joint angular speed. This is transport mapping, NOT navigation.
            radians_per_sec_full = MOTOR_RPM_AT_FULL_PWM * 2.0 * math.pi / 60.0
            left_speed = LEFT_MOTOR_SIGN * (left_pwm.value / 1000.0) * radians_per_sec_full
            right_speed = RIGHT_MOTOR_SIGN * (right_pwm.value / 1000.0) * radians_per_sec_full
            sim.setJointTargetVelocity(LEFT_MOTOR, left_speed)
            sim.setJointTargetVelocity(RIGHT_MOTOR, right_speed)

            # Stop the game as soon as the C navigation reaches DONE.
            if state == 'DONE':
                result['done'] = True
                print(f't={now:6.2f}s  GAME OVER - DONE. Motors stopped; ending simulation.', flush=True)
                break

            # Print detailed boundary motion every 100 ms of simulation time.
            # A faster diagnostic log helps distinguish a real turn from an
            # unnecessary backup, without changing C state transitions.
            if state in ('BOUNDARY_TURN', 'BOUNDARY_BACK_UP'):
                boundary_bucket = int((now + 1e-6) / BOUNDARY_LOG_INTERVAL_S)
                if boundary_bucket != previous_boundary_log_bucket:
                    angle_log(sim, robot, LEFT_MOTOR, RIGHT_MOTOR, now, bits, state, 'BOUNDARY ANGLES', left_pwm.value, right_pwm.value)
                    previous_boundary_log_bucket = boundary_bucket
            else:
                previous_boundary_log_bucket = -1

            # Print a compact periodic status using digital sensor readings.
            bucket = int(now * 2.0)
            if bucket != previous_log_bucket:
                print(f't={now:6.2f}s  SENSORS FL/FM/FR/RL/RM/RR/TOP={bits}'
                      f'  FB={bumper if FRONT_BUMPER is not None else "N/A"}'
                      f'  STATE={colored_state(state)}'
                      f'  {colored_pwm(left_pwm.value, right_pwm.value)}'
                      f'  {"BOUNDARY" if dll.SimHost_BoundaryKnown() else "UNKNOWN"}'
                      f'  OPPONENT_STATUS={dll.SimHost_OpponentStatus()}')
                angle_log(sim, robot, LEFT_MOTOR, RIGHT_MOTOR, now, bits, state, 'POSE', left_pwm.value, right_pwm.value)
                previous_log_bucket = bucket

            client.step()
    finally:
        # Always stop the motors, even if an API call or C step fails.
        try:
            sim.setJointTargetVelocity(LEFT_MOTOR, 0.0)
            sim.setJointTargetVelocity(RIGHT_MOTOR, 0.0)
            sim.stopSimulation()
        except Exception as error:
            print('Cleanup warning:', error)
    print('Bridge stopped.')
    return result


if __name__ == '__main__':
    main()
