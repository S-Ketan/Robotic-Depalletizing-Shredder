#!/usr/bin/env python3
"""Pick the object where the CAMERA sees it (instead of the fixed ROD_X, ROD_Y).

Uses the team's rod_pick.py / sequence_moveit.py unchanged; only the object's
position, rotation and the surface it stands on come from /object_pose
(published by tag_detector). Objects may stand on the arm's board or on the
lower table/floor around it (settings: config/tags_layout.yaml, "surfaces").

  1. wait for a stable /object_pose
  2. turn the arm (joint 1) toward the object, turn the gripper (joint 6) across it
  3. object height: MEASURED by the depth camera (/object_height from tag_detector)
  4. move in one straight line to a SAFE height directly above the object (fingertips
     HOVER_MAX..HOVER_MIN above its top - as high as the arm can reach there), check the
     position and, with the arm's own joint sensors, how high the gripper really is
  5. --mode point : point at the object from there, go back, home   (default, safe)
     --mode pick  : lower straight down, grasp, lift, put it back down, release, home

Needs (each in its own terminal):
  piper_moveit  (simulation)  or  piper_real_moveit  (real arm)
  ros2 launch object_detection camera.launch.py
Then:
  ros2 run object_detection camera_pick              # point mode
  ros2 run object_detection camera_pick --mode pick
For the full task (pick + insert into the shredder) use camera_insert.
"""
import argparse
import math
import statistics
import threading
import time

import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from geometry_msgs.msg import Pose, PoseStamped, Vector3
from moveit_msgs.msg import CollisionObject
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath, GetPositionFK
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from diagnostic_msgs.msg import DiagnosticArray
from shape_msgs.msg import SolidPrimitive

import pick_place.rod_pick as rp
from pick_place.sequence_moveit import SETTLE, SPEED
from object_detection.tag_detector import default_config

REACH_MIN, REACH_MAX = 0.20, 0.42   # object distance from the arm base we accept (m); 42: >= 4 cm hover room (plan check)
J6_MIN, J6_MAX = 0.60, 2.52         # joint 6 range we allow: hard stop at ~0.52; 21.12.2026 it stalled
                                    # (collision error) at 1.81 when sent to 2.96 - keep within ~0.95 of straight
J6_SIGN = -1                        # direction of joint 6 when the gripper points down (checked in sim)
MAX_ANGLE_ERR = 5.0                 # deg - stop before grasping if the fingers are not across the object
MOVEIT_TIMEOUT = 90.0               # s - give up (instead of hanging) if MoveIt does not answer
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
# Putting the object back: release it this far above the surface (touching = collision in MoveIt,
# rod_pick.py does the same with 1 cm)
PUT_BACK_GAP = 0.008
# Fingers (agx_gripper model): each finger is 2.6 cm thick (closing direction) and 5.6 cm wide
# (along the object). Open them only this wide before going down, so they need less room
# next to the object: object thickness + 1.25 cm each side for camera/placement error.
FINGER_THICK, FINGER_WIDTH = 0.026, 0.056
APPROACH_OPEN = min(rp.OPEN, rp.ROD_THICK + 0.025)   # only used when no size is measured
# Gripper opening for a MEASURED object: its width + SIDE_ROOM each side (less if the gripper can't
# open that far, but never less than MIN_SIDE). It closes SQUEEZE below the width (firm grip).
MAX_OPEN = 0.10                     # our gripper is the 10 cm version: before every pick it opens fully to this
SIDE_ROOM, MIN_SIDE = 0.0125, 0.006
SQUEEZE = 0.006                      # the measured width can be ~3-5 mm too wide (depth edges): squeeze a bit more
# For an object on the LOWER surface the fingertips go below the board's top, so both fingers
# must stay this far away from the board's edge (they must never touch it).
FINGER_EDGE_CLEARANCE = 0.015
# The held object in MoveIt sits this much above the surface (touching = collision in MoveIt)
HELD_LIFT = 0.002


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matrix_to_quat(m):
    """Rotation matrix -> quaternion (x, y, z, w)."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, s / 4)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + m[i][i] - m[j][j] - m[k][k])
    q = [0.0, 0.0, 0.0]
    q[i] = s / 4
    q[j] = (m[j][i] + m[i][j]) / s
    q[k] = (m[k][i] + m[i][k]) / s
    return q[0], q[1], q[2], (m[k][j] - m[j][k]) / s


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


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


class CameraPick(rp.RodPick):
    def __init__(self):
        super().__init__()
        self.seen = []                      # (time, x, y, surface z, yaw)
        self.obj = None                     # (x, y, yaw) of the grip point
        self.surface = 0.0                  # top of the surface the object stands on
        self.surfaces = load_surfaces()
        self.height = None                  # (time, measured object height) from the depth camera
        self.size = None                    # (time, measured width, length) from the depth camera
        self.obj_w, self.obj_l = rp.ROD_THICK, rp.ROD_LENGTH
        self.open_w, self.closed = APPROACH_OPEN, rp.CLOSED
        self.joints_fb = None               # latest /feedback/joint_states (the real arm's sensors)
        self.obj_h = rp.ROD_HEIGHT          # object height of the object being picked (measured)
        self.grip_h = rp.GRIP_HEIGHT        # fingertip height above the surface when grasping
        self.create_subscription(PoseStamped, '/object_pose', self.on_pose, 10)
        self.create_subscription(Float32, '/object_height', self.on_height, 10)
        self.create_subscription(Vector3, '/object_size', self.on_size, 10)
        self.create_subscription(JointState, '/feedback/joint_states', self.on_joints, 10)
        self.gripper_state = None           # (time, 'enabled'/'disabled', [problems]) from the real gripper
        self.create_subscription(DiagnosticArray, '/feedback/gripper_status', self.on_gripper_status, 10)
        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')

    # MoveIt sometimes loses an answer right after connecting; never wait forever for it.
    def wait_for(self, future):
        t0 = time.time()
        while rclpy.ok() and not future.done():
            if time.time() - t0 > MOVEIT_TIMEOUT:
                raise TimeoutError(f'MoveIt did not answer within {MOVEIT_TIMEOUT:.0f} s - '
                                   'stop this script (Ctrl+C) and start it again.')
            time.sleep(0.01)
        return future.result()

    # -- the world in MoveIt --------------------------------------------------
    def add_world(self, edge_y=None):
        """Arm's board (top at its z) on a lower table (top at around_z).
        edge_y: the table ends this far to the arm's RIGHT (rod_insert set-up); None = big table."""
        b, az = self.surfaces['board'], self.surfaces['around_z']
        bz = b.get('z', 0.0)
        if bz - az > 0.001:
            self.add_box('board', size=(b['x_max'] - b['x_min'], b['y_max'] - b['y_min'], bz - az),
                         position=((b['x_max'] + b['x_min']) / 2, (b['y_max'] + b['y_min']) / 2, (bz + az) / 2))
        if edge_y is None:
            self.add_box('table', size=(1.4, 1.4, 0.04), position=(0.2, 0.0, az - 0.02))
        else:
            left = 0.7
            self.add_box('table', size=(1.4, left + edge_y, 0.04),
                         position=(0.2, (left - edge_y) / 2, az - 0.02))

    def make_rod(self):
        """The object as MoveIt sees it: at the measured spot and rotation, on its surface."""
        x, y, yaw = self.obj
        rod = CollisionObject()
        rod.header.frame_id = 'base_link'
        rod.id = 'rod'
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, self.surface + self.obj_h / 2
        cz, sz = math.cos(yaw / 2), math.sin(yaw / 2)
        if rp.SHAPE == 'rod':
            rod.primitives.append(SolidPrimitive(
                type=SolidPrimitive.CYLINDER, dimensions=[rp.ROD_LENGTH, rp.ROD_DIAMETER / 2]))
            c = math.sqrt(0.5)              # yaw, then lie down along the tag's y (90° about x)
            pose.orientation.w, pose.orientation.x = cz * c, cz * c
            pose.orientation.y, pose.orientation.z = sz * c, sz * c
        else:
            # box x = thickness (along tag x), y = length (along tag y = the tag's arrow)
            rod.primitives.append(SolidPrimitive(
                type=SolidPrimitive.BOX, dimensions=[self.obj_w, self.obj_l, self.obj_h]))
            pose.orientation.w, pose.orientation.z = cz, sz
        rod.primitive_poses.append(pose)
        rod.operation = CollisionObject.ADD
        return rod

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

    def on_joints(self, msg):
        self.joints_fb = msg

    def on_gripper_status(self, msg):
        for st in msg.status:
            if st.name == 'gripper':
                bad = [kv.key for kv in st.values if kv.value.lower() == 'true'
                       and kv.key not in ('driver_enable_status', 'homing_status')]
                self.gripper_state = (time.time(), st.message, bad)

    def gripper_ok(self):
        """The real gripper must be switched on and without errors, or it ignores open/close
        commands and the arm would run the whole pick empty (22.12.2026). True if it is ok or no
        status is published (simulation)."""
        g = self.gripper_state
        if g is None or time.time() - g[0] > 3.0:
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
        """Wait up to timeout seconds for the object; returns (x, y, surface z, yaw, height) or None."""
        self.get_logger().info('Waiting for /object_pose from the camera ...')
        t0 = time.time()
        while time.time() - t0 < timeout:
            found = self.recent_object()
            if found is not None:
                return found
            time.sleep(0.1)
        return None

    def finger_corners(self, x, y, yaw, open_w=APPROACH_OPEN):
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

    def board_edge_problem(self, x, y, z, yaw, open_w=APPROACH_OPEN):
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
            j6 = rp.J6 + J6_SIGN * wrap90(gy - phi)             # joint 6: fingers across it
            if not J6_MIN <= j6 <= J6_MAX:
                whys.append(side + f'joint 6 would need {j6:.2f} rad (allowed {J6_MIN}-{J6_MAX}): turn the object '
                               'so it lies across the line from the arm base to it')
                continue
            above = list(rp.ABOVE_PICK)
            above[0], above[5] = phi, j6
            ok.append((abs(j6 - rp.J6), gw, above, (gy, gw, gl, open_w, max(gw - SQUEEZE, 0.003))))
        if ok:
            # the grasp that turns joint 6 the least (then the narrower side between the fingers)
            _, _, above, grasp = min(ok, key=lambda o: (round(o[0], 2), o[1]))
            return above, grasp, None
        return None, None, ' | '.join(whys)

    def check_object(self, found):
        """Can the arm pick it? Returns (joint pose that faces it, None) or (None, reason)."""
        above, _, why = self.choose_grasp(found)
        return above, why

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
        r = math.hypot(x, y)                    # where the gripper aims: REACH_CORR further out
        self.aim = (x + REACH_CORR * x / r, y + REACH_CORR * y / r) if r > 0 else (x, y)
        if h is not None:
            self.obj_h = h
            self.grip_h = min(max(h * rp.GRIP_FRACTION, MIN_TIP), GRIP_TIP_MAX)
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

    # -- the object in the gripper (MoveIt) ---------------------------------------
    def make_held_rod(self):
        """rod_pick's held object, but kept LEVEL (and HELD_LIFT higher) in MoveIt.

        Far from the base the gripper hangs a few degrees off vertical (3° at 37 cm on the
        table). rod_pick attaches the object along the gripper's axes, so a 40 cm object then
        tilts with it and one end dips into the table in MoveIt. When the object does not lie
        straight across the arm's direction, that end is 'in collision' and the lift fails at 0 %
        (lab 10.12.2026: 5.8 mm deep at 25.8/26.9 cm, turned 30° from across). The real object
        lies flat on its surface when the fingers close, so attach it flat.
        """
        rod = rp.RodPick.make_held_rod(self)
        if rp.SHAPE != 'box':          # a round rod is not affected by this; keep rod_pick's pose
            return rod
        # the measured height instead of rod_pick's fixed ROD_HEIGHT / GRIP_HEIGHT
        rod.primitives[0].dimensions = [self.obj_l, self.obj_w, self.obj_h]
        rod.primitive_poses[0].position.z = rp.FINGERTIP - (self.obj_h / 2 - self.grip_h)
        t = self.tf_buffer.lookup_transform('base_link', 'gripper_base', Time(),
                                            timeout=Duration(seconds=2.0))
        q = t.transform.rotation
        R = quat_to_matrix(q.x, q.y, q.z, q.w)           # columns = gripper axes in base_link
        gx = [R[0][0], R[1][0], 0.0]                      # gripper x (object's length) made level
        n = math.hypot(gx[0], gx[1])
        ax_x = [gx[0] / n, gx[1] / n, 0.0]
        ax_z = [0.0, 0.0, math.copysign(1.0, R[2][2])]   # vertical, same sense as the gripper's z
        ax_y = cross(ax_z, ax_x)
        to_g = lambda v: [sum(R[r][c] * v[r] for r in range(3)) for c in range(3)]   # R^T v
        M = [to_g(ax_x), to_g(ax_y), to_g(ax_z)]          # object axes in the gripper frame (as rows)
        M = [[M[c][r] for c in range(3)] for r in range(3)]   # -> columns
        qx, qy, qz, qw = matrix_to_quat(M)
        qn = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        qx, qy, qz, qw = qx / qn, qy / qn, qz / qn, qw / qn
        pose = rod.primitive_poses[0]
        lift = to_g([0.0, 0.0, HELD_LIFT])
        pose.position.x += lift[0]
        pose.position.y += lift[1]
        pose.position.z += lift[2]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw
        return rod

    # -- checks -----------------------------------------------------------------
    def finger_line_angle(self):
        """Direction (rad) of the gripper's x axis = the line the held object lies along."""
        t = self.tf_buffer.lookup_transform('base_link', 'gripper_base', Time(),
                                            timeout=Duration(seconds=2.0))
        q = t.transform.rotation
        xx = 1 - 2 * (q.y * q.y + q.z * q.z)
        xy = 2 * (q.x * q.y + q.w * q.z)
        return math.atan2(xy, xx)

    def check_above(self):
        _, _, yaw = self.obj
        x, y = self.aim
        cur = self.gripper_pose()
        err_mm = math.hypot(cur.position.x - x, cur.position.y - y) * 1000
        object_line = yaw + math.pi / 2          # long side along the tag's arrow (y axis)
        err_deg = abs(math.degrees(wrap90(self.finger_line_angle() - object_line)))
        self.get_logger().info(f'Gripper above object: {err_mm:.1f} mm off, '
                               f'fingers {err_deg:.1f}° off from "across the object"')
        if err_deg > MAX_ANGLE_ERR:
            self.get_logger().error('Fingers are not across the object - stopping before going down. '
                                    '(If this happens every time, flip J6_SIGN in camera_pick.py.)')
            return False
        return self.check_height()

    def real_tcp_z(self):
        """Gripper (tcp_link) height from the real arm's joint sensors, or None."""
        fb = self.joints_fb
        if fb is None or not self.fk_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['tcp_link']
        req.robot_state.joint_state = fb
        res = self.wait_for(self.fk_client.call_async(req))
        if not res.pose_stamped:
            return None
        return res.pose_stamped[0].pose.position.z

    def check_height(self):
        """Compare the planned gripper height with the real arm's (joint sensors). If the real arm is
        lower, lower it that much less when grasping; stop if it is far lower than planned."""
        self.sag = 0.0
        time.sleep(0.5)                                     # let the real arm settle
        real = self.real_tcp_z()
        if real is None:
            self.get_logger().warn('No joint sensor data - cannot check the real gripper height')
            return True
        planned = self.gripper_pose().position.z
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

    def plan_line(self, points):
        """Plan a straight-line path of the gripper through these (x, y, z) points (orientation kept).
        Returns the result (fraction 1.0 = the whole way is possible) without moving."""
        start = self.gripper_pose()
        wps = []
        for x, y, z in points:
            p = Pose()
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation = start.orientation
            wps.append(p)
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.group_name = 'arm'
        req.link_name = 'tcp_link'
        req.start_state.is_diff = True
        req.waypoints = wps
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = SPEED
        req.max_acceleration_scaling_factor = req.max_velocity_scaling_factor
        self.cartesian_client.wait_for_service()
        return self.wait_for(self.cartesian_client.call_async(req))

    def run_path(self, res):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = res.solution
        return self.run_action(self.exec_client, goal)

    def over_object(self):
        """From the pose facing the object, one straight line to a safe height DIRECTLY ABOVE it:
        fingertips as high as possible (HOVER_MAX) but at least HOVER_MIN above the object's top."""
        cur = self.gripper_pose().position
        self.start = (cur.x, cur.y, cur.z)
        tip_below_tcp = cur.z - rp.ABOVE_TIP_HEIGHT        # fingertip height at this pose is ABOVE_TIP_HEIGHT
        x, y = self.aim
        top = self.surface + self.obj_h
        c = HOVER_MAX
        while c >= HOVER_MIN - 1e-9:
            z = top + c + tip_below_tcp
            # diagonal line (going down), else first down/up at this spot, then straight over.
            # A taller object (target above us) always goes up first, so it is never approached from the side.
            paths = ([(x, y, z)], [(cur.x, cur.y, z), (x, y, z)]) if z <= cur.z else ([(cur.x, cur.y, z), (x, y, z)],)
            for path in paths:
                res = self.plan_line(path)
                if res.fraction >= 0.99:
                    self.hover_c = c
                    self.back_path = [p for p in reversed(path[:-1])] + [self.start]
                    self.get_logger().info(f'  fingertips {c * 100:.1f} cm above the object\'s top '
                                           f'(top {top * 100 - self.surfaces["around_z"] * 100:.1f} cm above the table)')
                    return self.run_path(res)
            c -= HOVER_STEP
        self.get_logger().error(f'Cannot get over the object with at least {HOVER_MIN * 100:.0f} cm to spare '
                                '(too far or too tall here) - move it closer to the arm.')
        return False

    def descent(self):
        """How far to lower from above the object to the grasp height (less if the real arm sags)."""
        return self.hover_c + self.obj_h - self.grip_h - self.sag

    def lower_to_grasp(self):
        self.down = self.descent()
        tip = self.surface + self.grip_h
        self.get_logger().info(f'  lowering {self.down * 100:.1f} cm: fingertips end '
                               f'{(tip - self.surface) * 100:.1f} cm above the surface')
        return self.move_straight(dz=-self.down)

    def back_from_object(self):
        res = self.plan_line(self.back_path)
        if res.fraction < 0.99:
            self.get_logger().error(f'Way back only possible for {res.fraction * 100:.0f} %')
            return False
        return self.run_path(res)

    # -- step lists -------------------------------------------------------------
    def approach_steps(self, above):
        return [
            ('Checking the gripper is switched on', self.gripper_ok),
            ('Going home',                    lambda: self.arm_to(rp.HOME)),
            (f'Opening gripper to {self.open_w * 100:.1f} cm',
                                              lambda: self.gripper_to(self.open_w)),
            ('Turning toward the object',     lambda: self.arm_to(above)),
            ('Moving straight to above the object (safe height)', self.over_object),
            ('Checking position and height',  self.check_above),
        ]

    def grasp_steps(self):
        return [
            # attach first: from here on MoveIt lets the fingers touch the object they are about to grasp
            # (a wide object leaves the fingers < 1 cm room each side, which MoveIt otherwise calls a crash);
            # the table, the board and everything else are still checked
            ('Attach object in MoveIt',       self.attach_rod),
            ('Lowering straight down to the object', self.lower_to_grasp),
            (f'Grasping (closing to {self.closed * 100:.1f} cm)', lambda: self.gripper_to(self.closed)),
            ('Lifting straight up',           lambda: self.move_straight(dz=+self.down)),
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
        self.get_logger().info(f'Waiting for MoveIt ... (mode: {mode})')
        self.move_client.wait_for_server()
        self.gripper_pose()
        self.add_world()
        self.detach_rod()
        above = self.locate()
        if above is None:
            return
        self.add_rod()

        steps = self.approach_steps(above)
        if mode == 'point':
            steps += [('Pointing at the object (2 s)', lambda: time.sleep(2.0) or True)]
        else:
            steps += self.grasp_steps() + [
                ('Holding (2 s)',                 lambda: time.sleep(2.0) or True),
                ('Putting it back down',          lambda: self.move_straight(dz=-(self.down - PUT_BACK_GAP))),
                ('Releasing',                     lambda: self.gripper_to(self.open_w)),
                ('Detach object in MoveIt',       self.detach_rod),
                ('Straight up',                   lambda: self.move_straight(dz=+(self.down - PUT_BACK_GAP))),
            ]
        steps += self.leave_steps() + [('Back home', lambda: self.arm_to(rp.HOME))]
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
    except TimeoutError as e:
        node.get_logger().error(str(e))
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
    ap.add_argument('--mode', choices=['point', 'pick'], default='point')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args(remove_ros_args(_sys.argv)[1:])
    run_node(CameraPick, 'run_camera', args.mode)


if __name__ == '__main__':
    main()
