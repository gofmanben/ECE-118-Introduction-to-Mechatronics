"""Two independent ECE118 robots: one collision shot, then touch Beacon to win.

Run competition.bat on Windows. The usual bridge.py is untouched.
Both controllers use the SAME C sources but run in DIFFERENT DLL modules.
C owns navigation; Python only transports sensors, actuators and results.
"""
from __future__ import annotations

import ctypes
import math
import time
import sys
from pathlib import Path

import demo as bridge  # Share the exact status colors and sensor helpers from demo.py.

RUN_SECONDS = 120.0
ROBOT_GAP_M = 1.30  # Initial separation between robots; adjust to suit the field
AUTO_CREATE_ROBOT2 = True
TAPE_LOG_INTERVAL_S = 0.50  # Periodic tape diagnostics for each robot


class RobotController:
    """Each instance owns separate C statics, sensors and motor handles."""
    def __init__(self, sim, root: str, library: Path, target):
        self.sim = sim
        self.root = root
        self.name = root.rsplit('/', 1)[-1]
        self.robot = sim.getObject(root)
        self.left = sim.getObject(root + '/LeftMotor')
        self.right = sim.getObject(root + '/RightMotor')
        self.tape = [sim.getObject(root + '/TapeSensors/' + suffix) for suffix in (
            'FrontLeft', 'FrontMiddle', 'FrontRight', 'RearLeft',
            'RearMiddle', 'RearRight')]
        # The opened CoppeliaSim scene may predate the XML changes. Configure
        # each of this robot's cameras at runtime before simulation starts.
        # Only tape cameras are explicit: TOP and Forward retain normal handling.
        for sensor in self.tape:
            if not (sim.getExplicitHandling(sensor) & 1):
                sim.setExplicitHandling(sensor, 1)
        print(f'[{self.name}] 6 independent tape cameras configured for explicit handling.',
              flush=True)
        self.top = sim.getObject(root + '/TapeSensors/Top')
        self.forward = sim.getObject(root + '/TapeSensors/Forward')
        self.bumper_sensor = bridge.optional_proximity_sensor(sim, root + '/FrontBumperForce')
        if self.bumper_sensor is None:
            raise RuntimeError(f'{root}: missing /FrontBumperForce')
        self.target = target
        self.bump_filter = bridge.BumperDebouncer(bridge.BUMPER_CONFIRMATION_MS / 1000.0)
        self.left_pwm = ctypes.c_int()
        self.right_pwm = ctypes.c_int()
        self.state = 'START'
        self.prev_state = 'START'
        self.done_at = None
        self.rival_shot = False
        self.prev_bumper = None
        self.prev_fr = None
        self.prev_front_tape = None
        self.next_tape_log = 0.0
        self.boundary = get_tape_boundary(sim)  # Optional geometric diagnostics; never alters sensor inputs
        self.prev_outside = False
        self.v4 = 0
        self.ray = 0
        self.library = ctypes.CDLL(str(library))
        self._configure_dll()
        self.library.SimHost_Init()

    def _configure_dll(self):
        dll = self.library
        dll.SimHost_Init.argtypes = []
        dll.SimHost_Init.restype = None
        dll.SimHost_SetSensors.argtypes = [ctypes.c_ubyte] * 7
        dll.SimHost_SetHeadingTenths.argtypes = [ctypes.c_int]
        dll.SimHost_SetBeaconDetected.argtypes = [ctypes.c_ubyte]
        dll.SimHost_SetForwardRayBeaconHit.argtypes = [ctypes.c_ubyte]
        dll.SimHost_SetBumperPressed.argtypes = [ctypes.c_ubyte]
        dll.SimHost_Step.argtypes = [ctypes.c_double]
        dll.SimHost_GetMotors.argtypes = [ctypes.POINTER(ctypes.c_int)] * 2
        dll.SimHost_GetStateName.argtypes = []
        dll.SimHost_GetStateName.restype = ctypes.c_char_p
        dll.SimHost_OpponentStatus.argtypes = []
        dll.SimHost_OpponentStatus.restype = ctypes.c_int
        dll.SimHost_PopStep.argtypes = []
        dll.SimHost_PopStep.restype = ctypes.c_int
        dll.SimHost_GetShotsCompleted.argtypes = []
        dll.SimHost_GetShotsCompleted.restype = ctypes.c_ubyte
        dll.SimHost_GetTowerShotsCompleted.argtypes = []
        dll.SimHost_GetTowerShotsCompleted.restype = ctypes.c_int

    def _v4_cone(self):
        if self.target is None:
            return 0
        origin = self.sim.getObjectPosition(self.forward, -1)
        target = self.sim.getObjectPosition(self.target, -1)
        dx, dy = target[0] - origin[0], target[1] - origin[1]
        distance = math.hypot(dx, dy)
        matrix = self.sim.getObjectMatrix(self.forward, -1)
        fx, fy = matrix[2], matrix[6]
        norm = math.hypot(fx, fy)
        if distance <= 1e-6 or norm <= 1e-6:
            return 0
        dot = (dx * fx + dy * fy) / (distance * norm)
        angle = math.degrees(math.acos(max(-1.0, min(1.0, dot))))
        return int(distance <= 2.0 and angle <= 25.0)

    def tick(self, now):
        sim = self.sim
        dll = self.library
        # Read only this robot's tape cameras. The main loop refreshes all vision
        # sensors once per simulation step, before either controller reads them.
        tape_readings = []
        for sensor in self.tape:
            # A sensor marked for explicit handling is NOT updated by the
            # simulation's automatic vision-sensor pass. Render it here for the
            # current robot pose, then read the newly rendered RGB buffer.
            sim.handleVisionSensor(sensor)
            tape_readings.append(bridge.get_binary_sensor(
                sim, sensor, bridge.TAPE_DARK_PIXEL_THRESHOLD,
                bridge.TAPE_MIN_DARK_FRACTION))
        bits = [reading[0] for reading in tape_readings]
        banner_seen, _, _ = bridge.get_white_banner_sensor(
            sim, self.top, bridge.BANNER_WHITE_MIN, bridge.BANNER_MIN_WHITE_FRACTION)
        beacon_top = False
        if dll.SimHost_OpponentStatus() & 2:
            try:
                beacon_top = bool(sim.checkVisionSensor(self.top, self.target)[0])
            except Exception:
                pass
        bits.append(0 if banner_seen or beacon_top else 1)
        dll.SimHost_SetSensors(*bits)

        raw_bumper = bridge.bumper_pressed(sim, self.bumper_sensor,
                                          bridge.BUMPER_FORCE_THRESHOLD_N)
        bumper = self.bump_filter.update(raw_bumper, now)
        self.v4 = self._v4_cone()
        self.ray = ray_hits_target(sim, self.forward, self.target)
        # V4 and Forward ray always identify Beacon, never the rival robot.
        dll.SimHost_SetBumperPressed(bumper)
        dll.SimHost_SetBeaconDetected(self.v4)
        dll.SimHost_SetForwardRayBeaconHit(self.ray)
        yaw = math.degrees(sim.getObjectOrientation(self.robot, -1)[2])
        dll.SimHost_SetHeadingTenths(round(yaw * 10))
        self.prev_state = self.state
        dll.SimHost_Step(now)
        self.state = dll.SimHost_GetStateName().decode('ascii')
        dll.SimHost_GetMotors(ctypes.byref(self.left_pwm), ctypes.byref(self.right_pwm))
        fr = bits[2]  # Front-right tape sensor, sampled before the controller step
        front = tuple(bits[:3])
        # Log every front tape edge; FR alone cannot identify which sensor saw a boundary.
        if self.prev_front_tape is not None:
            for sensor_name, old, new in zip(('FL', 'FM', 'FR'), self.prev_front_tape, front):
                if old != new and sensor_name != 'FR':
                    print(f't={now:6.2f}s [{self.name}] {sensor_name} {old} -> {new} '
                          f'STATE={bridge.colored_state(self.state)}', flush=True)
        self.prev_front_tape = front
        # Log sensor edges for each robot without periodic console flooding.
        if self.prev_bumper is not None and bumper != self.prev_bumper:
            print(f't={now:6.2f}s [{self.name}] FB {self.prev_bumper} -> {bumper} '
                  f'STATE={bridge.colored_state(self.state)}', flush=True)
        if self.prev_fr is not None and fr != self.prev_fr:
            print(f't={now:6.2f}s [{self.name}] FR {self.prev_fr} -> {fr} '
                  f'STATE={bridge.colored_state(self.state)}', flush=True)
        self.prev_fr = fr
        if now + 1e-9 >= self.next_tape_log:
            front_coverage = ','.join(f'{reading[2]:.2f}' for reading in tape_readings[:3])
            print(f't={now:6.2f}s [{self.name}] TAPE '
                  f'FL/FM/FR={bits[0]}{bits[1]}{bits[2]} '
                  f'RL/RM/RR={bits[3]}{bits[4]}{bits[5]} '
                  f'FRONT_DARK_FRACTION={front_coverage} '
                  f'FB={bumper} STATE={bridge.colored_state(self.state)} '
                  f'{bridge.colored_pwm(self.left_pwm.value, self.right_pwm.value)}',
                  flush=True)
            self.next_tape_log = now + TAPE_LOG_INTERVAL_S
            # Compare physical camera positions against the field edges. This
            # is diagnostics ONLY; Navigation.c still receives the camera bits.
            if self.boundary is not None:
                x_lo, x_hi, y_lo, y_hi = self.boundary
                rx, ry = sim.getObjectPosition(self.robot, -1)[:2]
                front_xyz = [sim.getObjectPosition(handle, -1) for handle in self.tape[:3]]
                def edge_distance(x, y):
                    return min(abs(x-x_lo), abs(x-x_hi), abs(y-y_lo), abs(y-y_hi))
                nearest = min(edge_distance(pos[0], pos[1]) for pos in front_xyz)
                outside = not (x_lo <= rx <= x_hi and y_lo <= ry <= y_hi)
                print(f't={now:6.2f}s [{self.name}] POSITION X/Y={rx:+.3f}/{ry:+.3f} '
                      f'FRONT_EDGE_DISTANCE={nearest:.3f}m '
                      f'CENTER_OUTSIDE={int(outside)}', flush=True)
                if (outside or nearest < 0.055) and not any(bits[:3]):
                    details = ' '.join(
                        f'{name}=({pos[0]:+.3f},{pos[1]:+.3f},dark={reading[2]:.3f},avg={reading[1]:.0f})'
                        for name, pos, reading in zip(('FL', 'FM', 'FR'),
                                                      front_xyz, tape_readings[:3]))
                    print(f't={now:6.2f}s [{self.name}] WARNING: BOUNDARY NEAR '
                          f'BUT FRONT TAPE=000; camera XY/dark fraction/avg RGB: {details}',
                          flush=True)
                self.prev_outside = outside
        if self.state != self.prev_state:
            print(f't={now:6.2f}s [{self.name}] '
                  f'{bridge.colored_state(self.prev_state)} -> {bridge.colored_state(self.state)} '
                  f'FB={bumper} V4={self.v4} RAY_BEACON={self.ray} '
                  f'{bridge.colored_pwm(self.left_pwm.value, self.right_pwm.value)}',
                  flush=True)
        while True:
            step = dll.SimHost_PopStep()
            if not step:
                break
            print(f't={now:6.2f}s [{self.name}] STEP {step} '
                  f'STATE={bridge.colored_state(self.state)}', flush=True)
        completed = int(dll.SimHost_GetShotsCompleted())
        if completed == 1 and not self.rival_shot:
            self.rival_shot = True
            print(f't={now:6.2f}s [{self.name}] FIRST NON-BEACON SHOT COMPLETE', flush=True)
        if self.state == 'DONE' and self.done_at is None:
            self.done_at = now
            print(f't={now:6.2f}s [{self.name}] BEACON REACHED, DONE  '
                  f'NON_BEACON_SHOTS={completed}', flush=True)
        self.prev_bumper = bumper

    def drive(self):
        radians_per_second = bridge.MOTOR_RPM_AT_FULL_PWM * 2.0 * math.pi / 60.0
        self.sim.setJointTargetVelocity(self.left,
            bridge.LEFT_MOTOR_SIGN * self.left_pwm.value / 1000.0 * radians_per_second)
        self.sim.setJointTargetVelocity(self.right,
            bridge.RIGHT_MOTOR_SIGN * self.right_pwm.value / 1000.0 * radians_per_second)

    def stop(self):
        self.sim.setJointTargetVelocity(self.left, 0.0)
        self.sim.setJointTargetVelocity(self.right, 0.0)



def get_tape_boundary(sim):
    """Get scene boundary centerlines for logging; do not influence navigation.

    Returns None if the tape objects are unavailable. Paths match the
    RobotsCompetition.simscene.xml layout.
    """
    try:
        left = sim.getObject('/Floor/Tape/Left')
        right = sim.getObject('/Floor/Tape/Right')
        upper = sim.getObject('/Floor/Tape/Upper')
        lower = sim.getObject('/Floor/Tape/Lower')
        xs = (sim.getObjectPosition(left, -1)[0],
              sim.getObjectPosition(right, -1)[0])
        ys = (sim.getObjectPosition(upper, -1)[1],
              sim.getObjectPosition(lower, -1)[1])
        return min(xs), max(xs), min(ys), max(ys)
    except Exception:
        return None


def ray_hits_target(sim, sensor, target):
    """Return 1 only if the proximity ray hits Beacon or its descendants."""
    result = sim.readProximitySensor(sensor)
    if not isinstance(result, (tuple, list)) or len(result) < 4 or not result[0]:
        return 0
    obj = result[3]
    if not isinstance(obj, int) or obj < 0:
        return 0
    while obj >= 0:
        if obj == target:
            return 1
        obj = sim.getObjectParent(obj)
    return 0


def find_object(sim, path):
    """Return a scene object by its absolute alias, or None when absent."""
    try:
        return sim.getObject(path)
    except Exception:
        return None


def prepare_competition_robots(sim):
    """Use an existing two-robot scene, or duplicate the single-robot model."""
    first = find_object(sim, '/Robot1')
    second = find_object(sim, '/Robot2')
    if first is not None and second is not None:
        print('Competition: using existing /Robot1 and /Robot2.', flush=True)
        return
    if first is not None or second is not None:
        raise RuntimeError('Scene has only one of /Robot1 and /Robot2; open '
                           'RobotsCompetition.simscene.xml with both robots.')

    original = find_object(sim, '/Robot')
    if original is None:
        raise RuntimeError('No robots found. Open RobotsCompetition.simscene.xml '
                           '(Robot1 and Robot2), or Robot.simscene.xml (Robot).')
    if not AUTO_CREATE_ROBOT2:
        raise RuntimeError('Only /Robot found; enable AUTO_CREATE_ROBOT2')

    original_position = sim.getObjectPosition(original, -1)
    original_orientation = sim.getObjectOrientation(original, -1)
    copies = sim.copyPasteObjects([original], 0)
    if not copies:
        raise RuntimeError('Could not duplicate the Robot model')
    second = copies[0]
    sim.setObjectAlias(original, 'Robot1')
    sim.setObjectAlias(second, 'Robot2')
    sim.setObjectPosition(original, -1, [original_position[0] - ROBOT_GAP_M / 2,
                                         original_position[1], original_position[2]])
    sim.setObjectPosition(second, -1, [original_position[0] + ROBOT_GAP_M / 2,
                                       original_position[1], original_position[2]])
    sim.setObjectOrientation(original, -1, original_orientation)
    sim.setObjectOrientation(second, -1, [original_orientation[0], original_orientation[1],
                          (original_orientation[2] + math.pi) % (2 * math.pi)])
    print('Competition: duplicated /Robot as /Robot1 and /Robot2.', flush=True)


def main():
    # Use exactly the same ANSI colors and Windows console setup as demo.py.
    bridge.STATE_COLOR_ENABLED = bridge.enable_state_colors()
    root = Path(__file__).resolve().parent
    suffix = '.dll' if sys.platform == 'win32' else '.so'
    libs = [root / f'sim_robot1{suffix}', root / f'sim_robot2{suffix}']
    for library in libs:
        if not library.is_file():
            raise SystemExit(f'Missing {library.name}; run competition.bat first')
    client = bridge.get_remote_client()
    sim = client.require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit('Stop CoppeliaSim simulation before starting competition.py')
    prepare_competition_robots(sim)
    # Both robots seek the same Beacon after their two tower shots.
    # A first non-Beacon FB contact causes one opponent feeder cycle in C.
    beacon = sim.getObject('/Beacon')
    robot1 = RobotController(sim, '/Robot1', libs[0], beacon)
    robot2 = RobotController(sim, '/Robot2', libs[1], beacon)
    client.setStepping(True)
    sim.startSimulation()
    winner = None
    paused = False
    print('SPACE: pause/resume both robots.', flush=True)
    try:
        while float(sim.getSimulationTime()) < RUN_SECONDS:
            # CoppeliaSim stepping freezes BOTH robots when client.step() is skipped.
            if bridge.space_pressed():
                paused = not paused
                print('PAUSED - press SPACE to resume.' if paused else 'RESUMED.', flush=True)
            if paused:
                time.sleep(0.04)
                continue

            now = float(sim.getSimulationTime())
            # Both controllers use identical simulation timestamps and separate C state.
            # Each tick renders ONLY that robot's own six tape cameras.
            robot1.tick(now)
            robot2.tick(now)
            robot1.drive()
            robot2.drive()
            winners = [r for r in (robot1, robot2) if r.done_at is not None]
            if winners:
                winner = winners[0].name if len(winners) == 1 else 'DRAW'
                print(f't={now:6.2f}s COMPETITION WINNER: {winner}', flush=True)
                break
            client.step()
    finally:
        robot1.stop()
        robot2.stop()
        sim.stopSimulation()
    if winner is None:
        print('COMPETITION ENDED: neither robot reached Beacon within time limit.', flush=True)
    return winner


if __name__ == '__main__':
    main()
