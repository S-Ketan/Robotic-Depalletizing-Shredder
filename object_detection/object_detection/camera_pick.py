#!/usr/bin/env python3
"""Pick the object where the CAMERA sees it - the arm is driven directly (no MoveIt).

The object's position, rotation, size and the surface it stands on come from the camera
(tag_detector: /object_pose, /object_height, /object_size). Objects may stand on the arm's
board or on the lower table/floor around it (config/tags_layout.yaml, "surfaces").

  1. wait for a stable /object_pose and check the object can be picked (every reason if not)
  2. home, open the gripper fully, turn toward the object (joint 1) and across it (joint 6)
  3. one straight line to a SAFE height directly above the object (fingertips HOVER_MAX..HOVER_MIN
     above its measured top - as high as the arm can reach there), check position and height
  4. --mode point : point at the object from there, go back, home   (default, safe)
     --mode pick  : lower straight down, grasp, lift, put it back down, release, home
     --mode home  : only bring the arm home (straight up first if the gripper is low)

Every motion is computed here (arm_direct.py) and checked before it starts: fingers, gripper,
wrist and a held object stay above the board and the table.

Needs (each in its own terminal):
  piper_can, then  piper_real          (the driver; NOT piper_real_moveit)
  ros2 launch object_detection camera.launch.py
Then:
  ros2 run object_detection camera_pick              # point mode
  ros2 run object_detection camera_pick --mode pick
  ros2 run object_detection camera_pick --mode home
For the full task (pick + drop into the shredder) use camera_insert.
"""
import argparse
import math
import statistics
import threading
import time

import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Vector3
from std_msgs.msg import Float32
from diagnostic_msgs.msg import DiagnosticArray

from object_detection.tag_detector import default_config
from object_detection.arm_direct import DirectArm, fk, fingertip

# Arm poses (joint values, rad) - the same as the team's pick_place/rod_pick.py
J6 = 1.57                                    # gripper turned 90° -> fingers close across the object
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
ABOVE_PICK = [0.0, 1.60, -1.20, 0.0, 1.20, J6]   # gripper pointing down, fingertips ~11.5 cm above the board
GRIP_FRACTION = 0.3                          # fingertips end at this part of the object's height
SETTLE = 0.05                                # s pause after each step (every move already waits for the arm)

REACH_MIN, REACH_MAX = 0.20, 0.42   # object distance from the arm base we accept (m)
J6_MIN, J6_MAX = 0.60, 2.52         # joint 6 range we allow: hard stop at ~0.52; 21.12.2026 it stalled
                                    # (collision error) at 1.81 when sent to 2.96 - keep within ~0.95 of straight
J6_SIGN = -1                        # direction of joint 6 when the gripper points down
MAX_ANGLE_ERR = 5.0                 # deg - stop before grasping if the fingers are not across the object
# Getting over the object: fingertips this far above the object's (measured) top. The highest
# height the arm can reach there in one straight line is used; never lower than HOVER_MIN.
# (10.12.2026: with 1.5 cm the real arm pushed the level at 39 cm - it hangs lower than planned.)
HOVER_MAX, HOVER_MIN, HOVER_STEP = 0.06, 0.03, 0.005
MIN_TIP = 0.01                      # fingertips never closer than this to the surface (m)
# Fingertips at most this high above the surface when grasping: a tall, narrow object (box standing
# on end) tips over if the first finger to touch pushes it high up; low, it slides and gets centred.
GRIP_TIP_MAX = 0.015
# The real gripper ended up ~2 mm short of the measured middle (toward the arm) in the lab, 21.12.2026,
# box at 27 cm: aim this much further out along the line from the arm base to the object.
REACH_CORR = 0.002
FINGER_LEN = 0.0765                 # finger length below the gripper body (agx_gripper model)
SAG_MAX = 0.02                      # stop if the joint sensors say the gripper is this much lower than planned
SAG_IGNORE = 0.002                  # smaller differences are not corrected
PUT_BACK_GAP = 0.008                # putting the object back: release it this far above the surface
# Fingers (agx_gripper model): each finger is 2.6 cm thick (closing direction) and 5.6 cm wide
FINGER_THICK, FINGER_WIDTH = 0.026, 0.056
# Gripper opening for a MEASURED object: before every pick it opens fully (MAX_OPEN); the object must
# leave at least MIN_SIDE each side. It closes SQUEEZE below the measured width (firm grip).
MAX_OPEN = 0.10                     # our gripper is the 10 cm version
MIN_SIDE = 0.006
SQUEEZE = 0.006                     # the measured width can be ~3-5 mm too wide (depth edges): squeeze a bit more
# For an object on the LOWER surface the fingertips go below the board's top, so both fingers
# must stay this far away from the board's edge (they must never touch it).
FINGER_EDGE_CLEARANCE = 0.015
DOWN_MARGIN = 0.005                 # fingers may come this close to the surface when grasping / putting back
DOWN_SPEED = 0.12                    # m/s (peak) lowering to / lifting from the object
HOME_TIP = 0.08                     # --mode home: first straight up until the fingertips are this high


def wrap90(a):
    """Angle in radians into (-90°, 90°]: a long object looks the same turned by 180°."""
    while a > math.pi / 2:
        a -= math.pi
    while a <= -math.pi / 2:
        a += math.pi
    return a


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_surfaces():
    """The arm's board and the lower surface around it, from config/tags_layout.yaml."""
    with open(default_config()) as f:
        s = yaml.safe_load(f).get('surfaces')
    if not s:   # old settings file: one flat table at the arm's height
        s = {'board': {'x_min': -0.30, 'x_max': 0.30, 'y_min': -0.175, 'y_max': 0.175, 'z': 0.0},
             'around_z': 0.0}
    return s


class CameraPick(Node, DirectArm):
    def __init__(self):
        Node.__init__(self, 'camera_pick')
        self.surfaces = load_surfaces()
        self.init_arm(self.surfaces)
        self.seen = []                      # (time, x, y, surface z, yaw, h, w, l)
        self.obj = None                     # (x, y, yaw) of the grip point
        self.aim = None
        self.surface = 0.0                  # top of the surface the object stands on
        self.height = None                  # (time, measured object height) from the depth camera
        self.size = None                    # (time, measured width, length) from the depth camera
        self.obj_w, self.obj_l, self.obj_h = 0.02, 0.40, 0.047   # replaced by the measured size
        self.open_w, self.closed = MAX_OPEN, 0.016
        self.grip_h = MIN_TIP               # fingertip height above the surface when grasping
        self.sag = 0.0
        self.create_subscription(PoseStamped, '/object_pose', self.on_pose, 10)
        self.create_subscription(Float32, '/object_height', self.on_height, 10)
        self.create_subscription(Vector3, '/object_size', self.on_size, 10)
        self.gripper_state = None           # (time, 'enabled'/'disabled', [problems]) from the real gripper
        self.create_subscription(DiagnosticArray, '/feedback/gripper_status', self.on_gripper_status, 10)

    # -- the camera -------------------------------------------------------------
    def on_pose(self, msg):
        p = msg.pose
        h = self.height[1] if self.height and time.time() - self.height[0] < 0.5 else None
        w, l = self.size[1:] if self.size and time.time() - self.size[0] < 0.5 else (None, None)
        self.seen.append((time.time(), p.position.x, p.position.y, p.position.z, quat_yaw(p.orientation), h, w, l))
        self.seen = self.seen[-50:]

    def on_height(self, msg):
        self.height = (time.time(), float(msg.data))

    def on_size(self, msg):
        self.size = (time.time(), float(msg.x), float(msg.y))     # width (across), length

    def on_gripper_status(self, msg):
        for st in msg.status:
            if st.name == 'gripper':
                bad = [kv.key for kv in st.values if kv.value.lower() == 'true'
                       and kv.key not in ('driver_enable_status', 'homing_status')]
                self.gripper_state = (time.time(), st.message, bad)

    def gripper_ok(self):
        """The real gripper must be switched on and without errors, or it ignores open/close
        commands and the arm would run the whole pick empty (22.12.2026)."""
        g = self.gripper_state
        if g is None or time.time() - g[0] > 3.0:
            self.get_logger().warn('No gripper status from the driver - cannot check the gripper is on')
            return True
        if g[1] != 'enabled' or g[2]:
            self.get_logger().error(
                f'Gripper is {g[1]}' + (f' with errors {g[2]}' if g[2] else '') + ' - it would not open or '
                'close. Stop, run: python3 tools/gripper_reset.py  (then open it fully), and start again.')
            return False
        return True

    def recent_object(self, window=1.0):
        """Median of the /object_pose messages of the last second:
        (x, y, surface z, yaw, height, width, length) - the last three measured (or None), or None."""
        recent = [s for s in self.seen if time.time() - s[0] < window]
        if len(recent) < 3:
            return None
        x = statistics.median(s[1] for s in recent)
        y = statistics.median(s[2] for s in recent)
        z = statistics.median(s[3] for s in recent)
        ref = recent[-1][4]
        yaw = ref + statistics.median(wrap90(s[4] - ref) for s in recent)
        def med(i):
            v = [s[i] for s in recent if s[i] is not None]
            return statistics.median(v) if len(v) * 2 >= len(recent) else None
        return x, y, z, yaw, med(5), med(6), med(7)

    def wait_for_object(self, timeout=30.0):
        """Wait up to timeout seconds for the object; returns recent_object() or None."""
        self.get_logger().info('Waiting for /object_pose from the camera ...')
        t0 = time.time()
        while time.time() - t0 < timeout:
            found = self.recent_object()
            if found is not None:
                return found
            time.sleep(0.1)
        return None

    def finger_corners(self, x, y, yaw, open_w=MAX_OPEN):
        """Footprints of the two (opened) fingers around the grip point: list of corner (x, y)."""
        across = (math.cos(yaw), math.sin(yaw))        # closing direction = tag x axis (across the object)
        along = (-math.sin(yaw), math.cos(yaw))        # along the object
        corners = []
        for side in (-1, 1):
            c = open_w / 2 + FINGER_THICK / 2         # finger centre, from the grip point
            for da in (-FINGER_THICK / 2, FINGER_THICK / 2):
                for dl in (-FINGER_WIDTH / 2, FINGER_WIDTH / 2):
                    d = side * c + da
                    corners.append((x + d * across[0] + dl * along[0], y + d * across[1] + dl * along[1]))
        return corners

    def board_edge_problem(self, x, y, z, yaw, open_w=MAX_OPEN):
        """None if both fingers stay clear of the board's edge, else how far they would get."""
        b = self.surfaces['board']
        if z >= b.get('z', 0.0) - 0.005:
            return None                                 # object on the board itself: no step to hit
        m = FINGER_EDGE_CLEARANCE
        worst = None
        for cx, cy in self.finger_corners(x, y, yaw, open_w):
            # how deep this corner is inside the board grown by the clearance (0 = outside)
            depth = min(cx - (b['x_min'] - m), (b['x_max'] + m) - cx, cy - (b['y_min'] - m), (b['y_max'] + m) - cy)
            if depth > 0 and (worst is None or depth > worst):
                worst = depth
        return worst

    @staticmethod
    def opening_for(w):
        """Gripper opening before going down: ALWAYS fully open (MAX_OPEN), for the most room around the
        object. None = the object is too wide to fit between the fully open fingers."""
        if w + 2 * MIN_SIDE > MAX_OPEN:
            return None
        return MAX_OPEN

    def choose_grasp(self, found):
        """How to grasp it. Returns (joint pose facing it, grasp, None) or (None, None, reason).
        grasp = (yaw of the closing direction, width between the fingers, length, opening, closing)."""
        x, y, z, yaw, h, w, l = found
        if h is None:
            return None, None, ('object height not measured - is the depth camera on (USB 3) and does the camera '
                                'window show "height ... (measured)"?')
        if w is None or l is None:
            return None, None, ('object width/length not measured - hold the camera still; the camera window must '
                                'show "width ... length ..." and the blue outline around the object')
        dist = math.hypot(x, y)
        if not REACH_MIN <= dist <= REACH_MAX:
            return None, None, (f'object is {dist * 100:.0f} cm from the arm base '
                                f'(allowed {REACH_MIN * 100:.0f}-{REACH_MAX * 100:.0f} cm)')
        # across its width; a short object also across its length (turned 90 deg) if that fits better
        options = [(yaw, w, l)] + ([(yaw + math.pi / 2, l, w)] if self.opening_for(l) else [])
        phi = math.atan2(y, x)                                  # joint 1: face the object
        whys = []
        ok = []
        for gy, gw, gl in options:
            side = f'across its {gw * 100:.1f} cm side: ' if len(options) > 1 else ''
            open_w = self.opening_for(gw)
            if open_w is None:
                whys.append(side + f'object is {gw * 100:.1f} cm wide where the fingers close - the gripper opens '
                               f'{MAX_OPEN * 100:.0f} cm, so at most {(MAX_OPEN - 2 * MIN_SIDE) * 100:.1f} cm fits: '
                               'turn it so a narrower side is between the fingers')
                continue
            edge = self.board_edge_problem(x, y, z, gy, open_w)
            if edge is not None:
                whys.append(side + f'a gripper finger would come within {FINGER_EDGE_CLEARANCE * 100:.1f} cm of the '
                               f'board edge: move the object about {math.ceil(edge * 100)} cm further away from the board')
                continue
            j6 = J6 + J6_SIGN * wrap90(gy - phi)                # joint 6: fingers across it
            if not J6_MIN <= j6 <= J6_MAX:
                whys.append(side + f'joint 6 would need {j6:.2f} rad (allowed {J6_MIN}-{J6_MAX}): turn the object '
                               'so it lies across the line from the arm base to it')
                continue
            above = list(ABOVE_PICK)
            above[0], above[5] = phi, j6
            ok.append((abs(j6 - J6), gw, above, (gy, gw, gl, open_w, max(gw - SQUEEZE, 0.003))))
        if ok:
            # the grasp that turns joint 6 the least (then the narrower side between the fingers)
            _, _, above, grasp = min(ok, key=lambda o: (round(o[0], 2), o[1]))
            return above, grasp, None
        return None, None, ' | '.join(whys)

    def check_object(self, found):
        """Can the arm pick it? Returns (joint pose that faces it, None) or (None, reason).
        Includes the check that the arm can get over it with HOVER_MIN to spare (tall / far objects)."""
        above, _, why = self.choose_grasp(found)
        if above is None:
            return None, why
        x, y, z, _, h, _, _ = found
        key = tuple(round(v, 3) for v in (x, y, z, h, above[5]))
        if getattr(self, '_hover_cache', (None,))[0] != key:
            plan = self.hover_plan(above, self.aim_for(x, y), z + h)
            self._hover_cache = (key, plan[0] is not None, plan[-1])
        if not self._hover_cache[1]:
            return None, (f'the arm cannot get over it with {HOVER_MIN * 100:.0f} cm to spare '
                          f'({self._hover_cache[2]}): it is too tall or too far out here - move it closer to the arm')
        return above, None

    @staticmethod
    def aim_for(x, y):
        """Where the gripper aims: REACH_CORR further out along the line from the arm base."""
        r = math.hypot(x, y)
        return (x + REACH_CORR * x / r, y + REACH_CORR * y / r) if r > 0 else (x, y)

    def use_object(self, found):
        """Remember the object to pick (position, rotation, surface, size) and log it."""
        x, y, z, yaw, h, w, l = found
        where = 'arm board' if z > self.surfaces['around_z'] + 0.005 else 'table around the board'
        _, grasp, _ = self.choose_grasp(found)
        if grasp is not None:
            yaw, self.obj_w, self.obj_l, self.open_w, self.closed = grasp
        elif w is not None and l is not None:       # not pickable: still log what was measured
            self.obj_w, self.obj_l = w, l
        self.obj, self.surface = (x, y, yaw), z
        self.aim = self.aim_for(x, y)
        if h is not None:
            self.obj_h = h
            self.grip_h = min(max(h * GRIP_FRACTION, MIN_TIP), GRIP_TIP_MAX)
        if self.grip_h + FINGER_LEN < self.obj_h + 0.005:     # very tall: grip higher so the body stays clear
            self.grip_h = self.obj_h + 0.005 - FINGER_LEN
        self.get_logger().info(
            f'Object (grip point) at x {x * 100:.1f} cm, y {y * 100:.1f} cm on the {where} '
            f'(distance {math.hypot(x, y) * 100:.1f} cm), fingers closing at {math.degrees(yaw):.0f}°; measured: '
            f'width {self.obj_w * 100:.1f} cm, length {self.obj_l * 100:.1f} cm, height {self.obj_h * 100:.1f} cm '
            f'-> gripper opens {self.open_w * 100:.1f} cm, closes to {self.closed * 100:.1f} cm')

    def locate(self):
        """Wait for the object and check it can be picked. Returns the joint pose that faces it, or None."""
        found = self.wait_for_object()
        if found is None:
            self.get_logger().error('No /object_pose for 30 s - is tag_detector running, does the camera '
                                    'see board B and tag A, and does the window say STABLE?')
            return None
        self.use_object(found)
        above, why = self.check_object(found)
        if above is None:
            self.get_logger().error(f'Not moving: {why}.')
        return above

    # -- checks -----------------------------------------------------------------
    def finger_line_angle(self, q=None):
        """Direction (rad) of the gripper's x axis = the line the held object lies along."""
        T = fk(q if q is not None else self._start())
        return math.atan2(T[1, 0], T[0, 0])

    def check_above(self):
        _, _, yaw = self.obj
        x, y = self.aim
        T = fk(self._start())
        err_mm = math.hypot(T[0, 3] - x, T[1, 3] - y) * 1000
        object_line = yaw + math.pi / 2          # long side along the tag's arrow (y axis)
        err_deg = abs(math.degrees(wrap90(self.finger_line_angle() - object_line)))
        self.get_logger().info(f'Gripper above object: {err_mm:.1f} mm off, '
                               f'fingers {err_deg:.1f}° off from "across the object"')
        if err_deg > MAX_ANGLE_ERR:
            self.get_logger().error('Fingers are not across the object - stopping before going down. '
                                    '(If this happens every time, flip J6_SIGN in camera_pick.py.)')
            return False
        return self.check_height()

    def check_height(self):
        """Compare the planned gripper height with the real arm's (joint sensors). If the real arm is
        lower, lower it that much less when grasping; stop if it is far lower than planned."""
        self.sag = 0.0
        time.sleep(0.3)                                     # let the real arm settle
        real_q = self.joints_now()
        if real_q is None:
            self.get_logger().warn('No joint sensor data - cannot check the real gripper height')
            return True
        planned = fk(self.cmd_q)[2, 3]
        real = fk(real_q)[2, 3]
        diff = real - planned
        self.get_logger().info(f'Gripper height: planned {planned * 100:.1f} cm, joint sensors {real * 100:.1f} cm '
                               f'({diff * 1000:+.1f} mm)')
        if diff < -SAG_MAX:
            self.get_logger().error(f'The real arm is {-diff * 100:.1f} cm lower than planned here - not safe. '
                                    'Move the object closer to the arm.')
            return False
        if diff < -SAG_IGNORE:
            self.sag = -diff
        return True

    # -- moves ------------------------------------------------------------------
    def hover_plan(self, q0, aim, top):
        """From the joint pose q0 (facing the object), one straight line to a safe height DIRECTLY ABOVE
        it: fingertips as high as possible (HOVER_MAX) but at least HOVER_MIN above its top (z = top).
        Returns (c, joint path, length, way back) or (None, reason). Nothing moves."""
        cur = fk(q0)[:3, 3]
        tip_below = cur[2] - fingertip(q0)[2]               # flange -> fingertips, vertically
        x, y = aim
        last = None
        c = HOVER_MAX
        while c >= HOVER_MIN - 1e-9:
            z = top + c + tip_below
            # diagonal line (going down), else first down/up at this spot, then straight over.
            # A taller object (target above us) always goes up first, so it is never approached from the side.
            paths = ([(x, y, z)], [(cur[0], cur[1], z), (x, y, z)]) if z <= cur[2] else ([(cur[0], cur[1], z), (x, y, z)],)
            for path in paths:
                qs, info = self.line_path(path, q0)
                if qs is None:
                    last = info
                    continue
                why = self.path_problem(qs)
                if why:
                    last = why
                    continue
                return c, qs, info, [p for p in reversed(path[:-1])] + [tuple(cur)]
            c -= HOVER_STEP
        return None, last

    def over_object(self):
        top = self.surface + self.obj_h
        plan = self.hover_plan(self._start(), self.aim, top)
        if plan[0] is None:
            self.get_logger().error(f'Cannot get over the object with at least {HOVER_MIN * 100:.0f} cm to spare '
                                    f'({plan[1]}) - move it closer to the arm.')
            return False
        self.hover_c, qs, length, self.back_path = plan
        self.get_logger().info(f'  fingertips {self.hover_c * 100:.1f} cm above the object\'s top '
                               f'(top {(top - self.surfaces["around_z"]) * 100:.1f} cm above the table)')
        return self.play_line(qs, length)

    def descent(self):
        """How far to lower from above the object to the grasp height (less if the real arm sags)."""
        return self.hover_c + self.obj_h - self.grip_h - self.sag

    def lower_to_grasp(self):
        self.down = self.descent()
        self.get_logger().info(f'  lowering {self.down * 100:.1f} cm: fingertips end '
                               f'{self.grip_h * 100:.1f} cm above the surface')
        return self.move_straight(dz=-self.down, margin=DOWN_MARGIN, speed=DOWN_SPEED)

    def grasp(self):
        ok = self.gripper_to(self.closed)
        w = self.gripper_now()
        if w is not None and w < self.closed + 0.002 and self.closed < self.obj_w - 0.003:
            self.get_logger().warn(f'The fingers closed to {w * 100:.1f} cm - nothing between them? '
                                   f'(object measured {self.obj_w * 100:.1f} cm wide)')
        self.held = (self.obj_l, self.obj_w, self.obj_h, self.grip_h)   # checked with the arm from now on
        return ok

    def lift(self):
        # the held object still touches the surface at the start: check only the arm on the way up
        return self.move_straight(dz=+self.down, margin=DOWN_MARGIN, skip=('held object',), speed=DOWN_SPEED)

    def release(self, width=None):
        ok = self.gripper_to(self.open_w if width is None else width)
        self.held = None
        return ok

    def back_from_object(self):
        """Back along the same line(s) to the pose facing the object."""
        return self.move_line(self.back_path)

    def home_safely(self):
        """Home from anywhere: if the fingertips are low, first straight up, then home."""
        q = self._start()
        tip = fingertip(q)
        above = tip[2] - self.world.surface_under(tip[0], tip[1])
        if above < HOME_TIP:
            self.get_logger().info(f'  fingertips only {above * 100:.1f} cm above the surface: straight up first')
            if not self.move_straight(dz=HOME_TIP - above, margin=0.0, skip=('held object',)):
                return False
        return self.arm_to(HOME)

    # -- step lists -------------------------------------------------------------
    def approach_steps(self, above):
        return [
            ('Checking the gripper is switched on', self.gripper_ok),
            ('Going home',                    self.home_safely),
            (f'Opening the gripper fully ({self.open_w * 100:.0f} cm)',
                                              lambda: self.gripper_to(self.open_w)),
            ('Turning toward the object',     lambda: self.arm_to(above)),
            ('Moving straight to above the object (safe height)', self.over_object),
            ('Checking position and height',  self.check_above),
        ]

    def grasp_steps(self):
        return [
            ('Lowering straight down to the object', self.lower_to_grasp),
            (f'Grasping (closing to {self.closed * 100:.1f} cm)', self.grasp),
            ('Lifting straight up',           self.lift),
        ]

    def leave_steps(self):
        """From above the object back along the same line to the pose facing it."""
        return [
            ('Back along the same line',      self.back_from_object),
        ]

    def run_steps(self, steps):
        for name, action in steps:
            self.get_logger().info(name)
            if not action():
                self.get_logger().error(f'Step "{name}" failed - stopping.')
                return False
            time.sleep(SETTLE)
        self.get_logger().info('Done!')
        return True

    # -- the task -----------------------------------------------------------
    def run_camera(self, mode):
        self.get_logger().info(f'Connecting to the arm ... (mode: {mode})')
        if not self.ready():
            return
        if mode == 'home':
            self.run_steps([('Back home', self.home_safely)])
            return
        above = self.locate()
        if above is None:
            return

        steps = self.approach_steps(above)
        if mode == 'point':
            steps += [('Pointing at the object (2 s)', lambda: time.sleep(2.0) or True)]
        else:
            steps += self.grasp_steps() + [
                ('Holding (2 s)',                 lambda: time.sleep(2.0) or True),
                ('Putting it back down',          lambda: self.move_straight(
                    dz=-(self.down - PUT_BACK_GAP), margin=DOWN_MARGIN, skip=('held object',), speed=DOWN_SPEED)),
                ('Releasing',                     self.release),
                ('Straight up',                   lambda: self.move_straight(
                    dz=+(self.down - PUT_BACK_GAP), margin=DOWN_MARGIN, speed=DOWN_SPEED)),
            ]
        steps += self.leave_steps() + [('Back home', lambda: self.arm_to(HOME))]
        self.run_steps(steps)


def run_node(node_class, method, *args):
    """Start the node with a background executor, run node.<method>(*args), exit cleanly."""
    rclpy.init()
    node = node_class()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        getattr(node, method)(*args)
    except KeyboardInterrupt:
        pass
    except Exception:                       # show WHY it stopped (it used to quit silently)
        import traceback
        traceback.print_exc()
        node.get_logger().error('Stopped because of the error above.')
    finally:
        # Leave without tearing down ROS threads one by one (that can print
        # "terminate called without an active exception" on exit).
        import os
        import sys
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['point', 'pick', 'home'], default='point')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args(remove_ros_args(_sys.argv)[1:])
    run_node(CameraPick, 'run_camera', args.mode)


if __name__ == '__main__':
    main()
