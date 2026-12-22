#!/usr/bin/env python3
"""Drive the real PiPER arm DIRECTLY through its driver - no MoveIt.

The driver (piper_real) listens on /control/joint_states: every message is a target for the
6 joints and the gripper width. This module computes the motion itself and sends the targets
100 times a second, so the arm moves smoothly (this is also what MoveIt did: it only streamed
joint targets to the same topic).

  * kinematics  : forward kinematics from the arm maker's table (pyAgxArm MDH, checked against
                  the arm's TF), inverse kinematics by a numeric solver within the joint limits
  * joint moves : all joints start and stop together, smooth speed-up / slow-down (human-like)
  * straight lines of the gripper : sampled every few mm, each point solved for the joints
  * safety      : before every move the whole path is checked - fingers, gripper body, wrist and a
                  held object must stay above the board / table (instead of MoveIt's collision check)
  * waiting     : a move is done when the joint sensors (/feedback/joint_states) say the arm is there

Needs only:  piper_real   (NOT piper_real_moveit - MoveIt would send its own targets too)
"""
import math
import threading
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from sensor_msgs.msg import JointState
from pyAgxArm.utiles.mdh_kinematics import get_mdh

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
LIMITS = [(-2.62, 2.62), (0.0, 3.14), (-2.97, 0.0),       # same as pick_place/play.py
          (-1.75, 1.75), (-1.22, 1.22), (-2.97, 2.97)]
MDH = get_mdh('piper')

# Gripper geometry (agx_gripper model, in the gripper_base frame: z = along the fingers,
# y = closing direction, x = along a held object)
GRIPPER_BASE = 0.0045            # gripper_base is this far past the flange, same rotation
FINGERTIP = 0.138                # gripper_base -> fingertips
FINGER_TOP = 0.0615              # fingers start here (z in gripper_base)
FINGER_THICK, FINGER_WIDTH = 0.026, 0.056
BODY_BOTTOM = 0.065              # underside of the gripper body
BODY_HALF_Y, BODY_HALF_X = 0.082, 0.03

# Speed (22.12.2026: 0.5 rad/s, 4 cm/s -> 64 s per object; doubled -> 32 s; doubled again)
VMAX = 2.0                       # rad/s, fastest joint (peak, in the middle of a move)
AMAX = 4.8                       # rad/s^2
LINE_SPEED = 0.16                # m/s along a straight line (peak)
RATE = 100.0                     # targets per second
ARRIVE_TOL = 0.035               # rad (2 deg): a move counts as done when every joint is this close ...
ARRIVE_STILL = 0.002             # ... and has moved less than this in the last ARRIVE_WINDOW
ARRIVE_WINDOW = 0.15             # s
ARRIVE_TIMEOUT = 6.0             # s after the last target - then the move failed
LINE_STEP = 0.004                # m between solved points on a straight line
MAX_JUMP = 0.08                  # rad: a bigger joint change between two such points = arm flips
GRIPPER_TIMEOUT = 4.0            # s


# -- kinematics -----------------------------------------------------------------------
def _link(d, a, alpha, theta):
    """One modified-DH link: Rx(alpha) * Tx(a) * Rz(theta) * Tz(d) (same as the SDK)."""
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [ca * st, ca * ct, -sa, -sa * d],
                     [sa * st, sa * ct, ca, ca * d],
                     [0.0, 0.0, 0.0, 1.0]])


def frames(q):
    """Poses (4x4, in base_link) of link1 ... link6; link6 = the flange."""
    T = np.eye(4)
    out = []
    for (d, a, alpha, off), qi in zip(MDH, q):
        T = T @ _link(d, a, alpha, qi + off)
        out.append(T)
    return out


def fk(q):
    """Flange pose (4x4) for the joint values q."""
    return frames(q)[-1]


def gripper_frame(q):
    """gripper_base pose (4x4)."""
    T = fk(q).copy()
    T[:3, 3] += T[:3, 2] * GRIPPER_BASE
    return T


def fingertip(q):
    """Point between the two fingertips (x, y, z)."""
    T = gripper_frame(q)
    return T[:3, 3] + T[:3, 2] * FINGERTIP


def _residual(q, T_goal):
    T = fk(q)
    dp = T[:3, 3] - T_goal[:3, 3]
    dr = Rotation.from_matrix(T_goal[:3, :3].T @ T[:3, :3]).as_rotvec()
    return np.concatenate([dp, 0.1 * dr])            # 1 rad of rotation counts like 10 cm


def ik(T_goal, seed):
    """Joint values that put the flange at T_goal (4x4), close to seed. None if not reachable
    (within 0.5 mm and 0.3 deg, inside the joint limits)."""
    lo = np.array([l for l, _ in LIMITS])
    hi = np.array([h for _, h in LIMITS])
    seeds = [np.clip(np.asarray(seed, float), lo + 1e-6, hi - 1e-6)]
    for s in seeds:
        r = least_squares(_residual, s, args=(T_goal,), bounds=(lo, hi), xtol=1e-10, ftol=1e-10,
                          gtol=1e-10, max_nfev=200)
        e = _residual(r.x, T_goal)
        if np.linalg.norm(e[:3]) < 5e-4 and np.linalg.norm(e[3:]) * 10 < math.radians(0.3):
            return list(r.x)
    return None


# -- the arm and the world as points ------------------------------------------------------
def gripper_points(q, open_w, held=None):
    """Points to keep above the surfaces: finger corners (both fingers at opening open_w), the
    gripper body's underside, the wrist, and a held object's corners.
    held = (length, width, height, grip_h): object box in the gripper, its bottom grip_h below
    the fingertips. Returns {name: [(x, y, z), ...]}."""
    G = gripper_frame(q)
    to_world = lambda p: G[:3, :3] @ np.asarray(p) + G[:3, 3]
    pts = {'fingers': [], 'gripper body': [], 'wrist': [], 'held object': []}
    c = open_w / 2 + FINGER_THICK / 2
    for side in (-1, 1):
        for dy in (-FINGER_THICK / 2, FINGER_THICK / 2):
            for dx in (-FINGER_WIDTH / 2, FINGER_WIDTH / 2):
                for z in (FINGER_TOP, FINGERTIP):
                    pts['fingers'].append(to_world((dx, side * c + dy, z)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            pts['gripper body'].append(to_world((sx * BODY_HALF_X, sy * BODY_HALF_Y, BODY_BOTTOM)))
    F = frames(q)
    pts['wrist'] = [F[3][:3, 3], F[5][:3, 3]]
    if held is not None:
        l, w, h, grip_h = held
        zc = FINGERTIP - (h / 2 - grip_h)
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    pts['held object'].append(to_world((sx * l / 2, sy * w / 2, zc + sz * h / 2)))
    return pts


class World:
    """The arm's board (a raised rectangle) on a lower table/floor (tags_layout.yaml 'surfaces')."""

    def __init__(self, surfaces):
        self.b = surfaces['board']
        self.bz = self.b.get('z', 0.0)
        self.az = surfaces['around_z']

    def surface_under(self, x, y):
        b = self.b
        if b['x_min'] <= x <= b['x_max'] and b['y_min'] <= y <= b['y_max']:
            return self.bz
        return self.az

    def problem(self, q, open_w, held=None, margin=0.008, skip=()):
        """None if every gripper point is at least margin above the surface under it, else a text
        saying which part would hit what (and by how much)."""
        worst = None
        for part, ps in gripper_points(q, open_w, held).items():
            if part in skip:
                continue
            m = 0.03 if part == 'wrist' else margin
            for x, y, z in ps:
                s = self.surface_under(x, y)
                gap = z - s - m
                if gap < 0 and (worst is None or gap < worst[0]):
                    where = 'the arm\'s board' if s == self.bz and self.bz > self.az else 'the table'
                    worst = (gap, f'the {part} would come within {max(z - s, 0) * 100:.1f} cm of {where} '
                                  f'(at x {x * 100:.0f} cm, y {y * 100:.0f} cm; keep {m * 100:.1f} cm)')
        return None if worst is None else worst[1]


# -- motion ------------------------------------------------------------------------------
def smooth(t):
    """0 -> 1 with zero speed and acceleration at both ends (minimum-jerk: like a human arm)."""
    t = min(max(t, 0.0), 1.0)
    return t * t * t * (10 - 15 * t + 6 * t * t)


def duration_for(dist, vmax, amax):
    """Time for a minimum-jerk move of length dist (peak speed 1.875 d/T, peak accel 5.77 d/T^2)."""
    if dist <= 1e-9:
        return 0.0
    return max(1.875 * dist / vmax, math.sqrt(5.774 * dist / amax), 0.3)


class DirectArm:
    """Mix into an rclpy Node: call init_arm(surfaces) in __init__."""

    def init_arm(self, surfaces):
        self.world = World(surfaces)
        self.cmd_pub = self.create_publisher(JointState, '/control/joint_states', 10)
        self.fb = None                     # (time, [6 joints], gripper width) from the real arm
        self.fb_hist = []                  # recent (time, joints, width) for "has it stopped?"
        self.cmd_q = None                  # last joint target we sent
        self.cmd_grip = None               # last gripper target we sent
        self.held = None                   # (length, width, height, grip_h) while holding an object
        self.open_now = 0.10               # opening used for the finger check
        self.fb_lock = threading.Lock()
        self.create_subscription(JointState, '/feedback/joint_states', self._on_fb, 10)

    def _on_fb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        try:
            q = [pos[n] for n in ARM_JOINTS]
        except KeyError:
            return
        g = pos.get('gripper')
        now = time.time()
        with self.fb_lock:
            self.fb = (now, q, g)
            self.fb_hist.append((now, q, g))
            while self.fb_hist and now - self.fb_hist[0][0] > 1.0:
                self.fb_hist.pop(0)

    # -- state -----------------------------------------------------------------------
    def joints_now(self):
        """The real arm's joints now (sensors), or None."""
        f = self.fb
        if f is None or time.time() - f[0] > 1.0:
            return None
        return list(f[1])

    def gripper_now(self):
        f = self.fb
        return None if f is None or time.time() - f[0] > 1.0 else f[2]

    def ready(self, timeout=10.0):
        """Wait for the arm's sensors; refuse if something else (MoveIt) also commands the arm."""
        t0 = time.time()
        while time.time() - t0 < timeout and self.joints_now() is None:
            time.sleep(0.1)
        if self.joints_now() is None:
            self.get_logger().error('No /feedback/joint_states from the arm - is the driver running '
                                    '(piper_real) and the CAN adapter plugged in (piper_can)?')
            return False
        time.sleep(0.5)                    # let the ROS graph settle before counting publishers
        others = self.count_publishers('/control/joint_states') - 1
        if others > 0:
            self.get_logger().error(
                f'{others} other program(s) also send arm targets on /control/joint_states - probably '
                'piper_real_moveit. Stop it (Ctrl+C) and start the driver with: piper_real')
            return False
        return True

    def _start(self):
        """Where our next motion starts: our last target, unless the arm is somewhere else."""
        q = self.joints_now()
        if q is None:
            raise RuntimeError('No joint sensor data from the arm (driver stopped? CAN adapter loose?)')
        if self.cmd_q is None or max(abs(a - b) for a, b in zip(q, self.cmd_q)) > 0.05:
            self.cmd_q = q
        if self.cmd_grip is None:
            g = self.gripper_now()
            self.cmd_grip = g if g is not None else 0.10
        return list(self.cmd_q)

    def _send(self, q, grip=None):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ARM_JOINTS + ['gripper']
        g = self.cmd_grip if grip is None else grip
        msg.position = [float(v) for v in q] + [float(g)]
        self.cmd_pub.publish(msg)
        self.cmd_q = list(q)
        self.cmd_grip = g

    def _play(self, qs, T):
        """Send the joint path qs (list of joint lists, evenly spaced along the path) over T seconds
        with smooth start/stop, then wait until the arm is there."""
        n = len(qs) - 1
        t0 = time.time()
        while True:
            t = time.time() - t0
            s = smooth(t / T) * n if T > 0 else n
            i = min(int(s), n - 1) if n > 0 else 0
            f = s - i
            q = qs[i] if n == 0 else [a + (b - a) * f for a, b in zip(qs[i], qs[i + 1])]
            self._send(q)
            if t >= T:
                break
            time.sleep(1.0 / RATE)
        return self._wait_arrived(qs[-1])

    def _wait_arrived(self, goal):
        t0 = time.time()
        while time.time() - t0 < ARRIVE_TIMEOUT:
            self._send(goal)                       # keep the target alive
            with self.fb_lock:
                hist = list(self.fb_hist)
            if hist and time.time() - hist[-1][0] < 0.2:
                q = hist[-1][1]
                err = max(abs(a - b) for a, b in zip(q, goal))
                old = [h for h in hist if hist[-1][0] - h[0] >= ARRIVE_WINDOW]
                still = old and max(abs(a - b) for a, b in zip(q, old[-1][1])) < ARRIVE_STILL
                if err < ARRIVE_TOL and still:
                    return True
            time.sleep(0.02)
        q = self.joints_now()
        if q is None:
            self.get_logger().error('Lost the joint sensor data during the move (driver / CAN adapter?)')
        else:
            k = max(range(6), key=lambda j: abs(q[j] - goal[j]))
            self.get_logger().error(f'The arm did not get there: joint {k + 1} is {math.degrees(q[k] - goal[k]):+.1f}° '
                                    'off. Is it enabled (not in teaching mode)? Did it hit something?')
        return False

    # -- checks --------------------------------------------------------------------------
    def path_problem(self, qs, held=None, margin=0.008, skip=()):
        for q in qs:
            for j, (lo, hi) in enumerate(LIMITS):
                if not lo - 1e-6 <= q[j] <= hi + 1e-6:
                    return f'joint {j + 1} would need {q[j]:.2f} rad (limit {lo}..{hi})'
            p = self.world.problem(q, self.open_now, held, margin, skip)
            if p:
                return p
        return None

    def joint_path(self, goal, steps_per_rad=40):
        start = self._start()
        d = max(abs(a - b) for a, b in zip(goal, start))
        n = max(int(d * steps_per_rad), 1)
        return [[a + (b - a) * k / n for a, b in zip(start, goal)] for k in range(n + 1)], d

    # -- moves ---------------------------------------------------------------------------
    def arm_to(self, goal, check=True):
        """All joints to goal together (smooth). The path is checked first."""
        qs, d = self.joint_path(list(goal))
        if check:
            why = self.path_problem(qs, self.held)
            if why:
                self.get_logger().error(f'Not moving: {why}.')
                return False
        return self._play(qs, duration_for(d, VMAX, AMAX))

    def line_path(self, points, start_q=None):
        """Joint values along straight flange lines through points [(x, y, z), ...], rotation kept.
        Returns (joint list, length m) or (None, reason)."""
        q = list(start_q) if start_q is not None else self._start()
        T = fk(q)
        qs, length, here = [q], 0.0, T[:3, 3].copy()
        for p in points:
            p = np.asarray(p, float)
            seg = np.linalg.norm(p - here)
            n = max(int(math.ceil(seg / LINE_STEP)), 1)
            for k in range(1, n + 1):
                G = T.copy()
                G[:3, 3] = here + (p - here) * k / n
                q2 = ik(G, qs[-1])
                if q2 is None:
                    return None, (f'the arm cannot reach x {G[0, 3] * 100:.1f} y {G[1, 3] * 100:.1f} '
                                  f'z {G[2, 3] * 100:.1f} cm with the gripper turned like this')
                if max(abs(a - b) for a, b in zip(q2, qs[-1])) > MAX_JUMP:
                    return None, 'the arm would have to flip its joints on the way'
                qs.append(q2)
            length += seg
            here = p
        return qs, length

    def play_line(self, qs, length, speed=LINE_SPEED):
        """Move along a joint path from line_path: smooth, at most `speed` m/s, joints within VMAX."""
        # the joint that changes fastest along the path limits the time too
        n = len(qs) - 1
        jmax = max((max(abs(a - b) for a, b in zip(qs[k + 1], qs[k])) * n for k in range(n)), default=0.0)
        T = max(duration_for(length, speed, 4 * speed), duration_for(jmax, VMAX, AMAX))
        return self._play(qs, T)

    def move_line(self, points, held=None, margin=0.008, skip=(), speed=LINE_SPEED):
        qs, info = self.line_path(points)
        if qs is None:
            self.get_logger().error(f'Not moving: {info}.')
            return False
        why = self.path_problem(qs, held if held is not None else self.held, margin, skip)
        if why:
            self.get_logger().error(f'Not moving: {why}.')
            return False
        return self.play_line(qs, info, speed)

    def move_straight(self, dx=0.0, dy=0.0, dz=0.0, **kw):
        """Straight line of the gripper by (dx, dy, dz) m, rotation kept."""
        p = fk(self._start())[:3, 3]
        return self.move_line([(p[0] + dx, p[1] + dy, p[2] + dz)], **kw)

    def gripper_to(self, width):
        """Open/close the gripper to width (m) and wait until the fingers stop."""
        q = self._start()
        self.open_now = max(width, self.open_now)       # while moving: the wider of the two
        t0 = time.time()
        while time.time() - t0 < GRIPPER_TIMEOUT:
            self._send(q, width)
            time.sleep(0.02)
            if time.time() - t0 < 0.4:
                continue
            with self.fb_lock:
                hist = [h for h in self.fb_hist if h[2] is not None]
            if not hist:
                return True                         # no gripper feedback (no gripper configured)
            old = [h for h in hist if hist[-1][0] - h[0] >= 0.2]
            if old and abs(hist[-1][2] - old[-1][2]) < 0.0005:
                self.open_now = hist[-1][2]              # where the fingers really are (object!)
                self.get_logger().info(f'  gripper at {hist[-1][2] * 100:.1f} cm')
                return True
        self.get_logger().warn('Gripper still moving after 4 s - continuing')
        self.open_now = width
        return True
