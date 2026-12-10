#!/usr/bin/env python3
"""Pick the object where the CAMERA sees it (instead of the fixed ROD_X, ROD_Y).

Uses the team's rod_pick.py / sequence_moveit.py unchanged; only the object's
position, rotation and the surface it stands on come from /object_pose
(published by tag_detector). Objects may stand on the arm's board or on the
lower table/floor around it (settings: config/tags_layout.yaml, "surfaces").

  1. wait for a stable /object_pose
  2. turn the arm (joint 1) toward the object, turn the gripper (joint 6) across it
  3. go down to just above the object's height, then move in a straight line until
     the gripper is exactly above the object (joint 5 limits the reach higher up)
  4. --mode point : point at the object 1.5 cm above it, go back, home   (default, safe)
     --mode pick  : go down, grasp, lift, put it back down, release, home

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
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

import pick_place.rod_pick as rp
from pick_place.sequence_moveit import SETTLE
from object_detection.tag_detector import default_config

REACH_MIN, REACH_MAX = 0.20, 0.40   # object distance from the arm base we accept (m)
J6_MIN, J6_MAX = 0.60, 2.97         # joint 6 range we allow (our arm has a hard stop at ~0.52)
J6_SIGN = -1                        # direction of joint 6 when the gripper points down (checked in sim)
MAX_ANGLE_ERR = 5.0                 # deg - stop before grasping if the fingers are not across the object
CLEARANCE = 0.015                   # fingertips this far above the object's top while moving sideways (m)
MOVEIT_TIMEOUT = 90.0               # s - give up (instead of hanging) if MoveIt does not answer
# Going down from the hover height to the grasp height (independent of the surface):
GRASP_DOWN = rp.ROD_HEIGHT + CLEARANCE - rp.GRIP_HEIGHT
# Putting the object back: release it this far above the surface (touching = collision in MoveIt,
# rod_pick.py does the same with 1 cm)
PUT_DOWN = GRASP_DOWN - 0.008
# Fingers (agx_gripper model): each finger is 2.6 cm thick (closing direction) and 5.6 cm wide
# (along the object). Open them only this wide before going down, so they need less room
# next to the object: object thickness + 1.25 cm each side for camera/placement error.
FINGER_THICK, FINGER_WIDTH = 0.026, 0.056
APPROACH_OPEN = min(rp.OPEN, rp.ROD_THICK + 0.025)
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
        self.create_subscription(PoseStamped, '/object_pose', self.on_pose, 10)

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
        pose.position.x, pose.position.y, pose.position.z = x, y, self.surface + rp.ROD_HEIGHT / 2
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
                type=SolidPrimitive.BOX, dimensions=[rp.ROD_THICK, rp.ROD_LENGTH, rp.ROD_HEIGHT]))
            pose.orientation.w, pose.orientation.z = cz, sz
        rod.primitive_poses.append(pose)
        rod.operation = CollisionObject.ADD
        return rod

    # -- the camera -------------------------------------------------------------
    def on_pose(self, msg):
        p = msg.pose
        self.seen.append((time.time(), p.position.x, p.position.y, p.position.z, quat_yaw(p.orientation)))
        self.seen = self.seen[-50:]

    def recent_object(self, window=1.0):
        """Median of the /object_pose messages of the last second: (x, y, surface z, yaw), or None."""
        recent = [s for s in self.seen if time.time() - s[0] < window]
        if len(recent) < 5:
            return None
        x = statistics.median(s[1] for s in recent)
        y = statistics.median(s[2] for s in recent)
        z = statistics.median(s[3] for s in recent)
        ref = recent[-1][4]
        yaw = ref + statistics.median(wrap90(s[4] - ref) for s in recent)
        return x, y, z, yaw

    def wait_for_object(self, timeout=30.0):
        """Wait up to timeout seconds for the object; returns (x, y, surface z, yaw) or None."""
        self.get_logger().info('Waiting for /object_pose from the camera ...')
        t0 = time.time()
        while time.time() - t0 < timeout:
            found = self.recent_object()
            if found is not None:
                return found
            time.sleep(0.1)
        return None

    def finger_corners(self, x, y, yaw):
        """Footprints of the two (opened) fingers around the grip point: list of corner (x, y)."""
        across = (math.cos(yaw), math.sin(yaw))        # closing direction = tag x axis (across the object)
        along = (-math.sin(yaw), math.cos(yaw))        # along the object
        corners = []
        for side in (-1, 1):
            c = APPROACH_OPEN / 2 + FINGER_THICK / 2  # finger centre, from the grip point
            for da in (-FINGER_THICK / 2, FINGER_THICK / 2):
                for dl in (-FINGER_WIDTH / 2, FINGER_WIDTH / 2):
                    d = side * c + da
                    corners.append((x + d * across[0] + dl * along[0], y + d * across[1] + dl * along[1]))
        return corners

    def board_edge_problem(self, x, y, z, yaw):
        """None if both fingers stay clear of the board's edge, else how far they would get."""
        b = self.surfaces['board']
        if z >= b.get('z', 0.0) - 0.005:
            return None                                 # object on the board itself: no step to hit
        m = FINGER_EDGE_CLEARANCE
        worst = None
        for cx, cy in self.finger_corners(x, y, yaw):
            # how deep this corner is inside the board grown by the clearance (0 = outside)
            depth = min(cx - (b['x_min'] - m), (b['x_max'] + m) - cx, cy - (b['y_min'] - m), (b['y_max'] + m) - cy)
            if depth > 0 and (worst is None or depth > worst):
                worst = depth
        return worst

    def check_object(self, found):
        """Can the arm pick it? Returns (joint pose that faces it, None) or (None, reason)."""
        x, y, z, yaw = found
        dist = math.hypot(x, y)
        if not REACH_MIN <= dist <= REACH_MAX:
            return None, (f'object is {dist * 100:.0f} cm from the arm base '
                          f'(allowed {REACH_MIN * 100:.0f}-{REACH_MAX * 100:.0f} cm)')
        edge = self.board_edge_problem(x, y, z, yaw)
        if edge is not None:
            return None, (f'a gripper finger would come within {FINGER_EDGE_CLEARANCE * 100:.1f} cm of the '
                          f'board edge: move the object about {math.ceil(edge * 100)} cm further away from the board')
        phi = math.atan2(y, x)                                  # joint 1: face the object
        j6 = rp.J6 + J6_SIGN * wrap90(yaw - phi)                # joint 6: fingers across it
        if not J6_MIN <= j6 <= J6_MAX:
            return None, (f'joint 6 would need {j6:.2f} rad (allowed {J6_MIN}-{J6_MAX}): turn the object '
                          'so it lies across the line from the arm base to it')
        above = list(rp.ABOVE_PICK)
        above[0], above[5] = phi, j6
        return above, None

    def use_object(self, found):
        """Remember the object to pick (position, rotation, surface) and log it."""
        x, y, z, yaw = found
        where = 'arm board' if z > self.surfaces['around_z'] + 0.005 else 'table around the board'
        self.get_logger().info(f'Object (grip point) at x {x * 100:.1f} cm, y {y * 100:.1f} cm on the {where}, '
                               f'rotated {math.degrees(yaw):.0f}° (distance {math.hypot(x, y) * 100:.1f} cm)')
        self.obj, self.surface = (x, y, yaw), z
        self.hover_down = rp.ABOVE_TIP_HEIGHT - (z + rp.ROD_HEIGHT + CLEARANCE)   # ABOVE_PICK -> hover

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
        x, y, yaw = self.obj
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
        return True

    def over_object(self):
        cur = self.gripper_pose()
        self.start_xy = (cur.position.x, cur.position.y)
        x, y, _ = self.obj
        return self.move_straight(dx=x - cur.position.x, dy=y - cur.position.y)

    def back_from_object(self):
        cur = self.gripper_pose()
        return self.move_straight(dx=self.start_xy[0] - cur.position.x, dy=self.start_xy[1] - cur.position.y)

    # -- step lists -------------------------------------------------------------
    def approach_steps(self, above):
        return [
            ('Going home',                    lambda: self.arm_to(rp.HOME)),
            (f'Opening gripper to {APPROACH_OPEN * 100:.1f} cm',
                                              lambda: self.gripper_to(APPROACH_OPEN)),
            ('Turning toward the object',     lambda: self.arm_to(above)),
            (f'Down to {CLEARANCE * 100:.1f} cm above the object height',
                                              lambda: self.move_straight(dz=-self.hover_down)),
            ('Straight line until above it',  self.over_object),
            ('Checking position',             self.check_above),
        ]

    def grasp_steps(self):
        return [
            ('Straight down to object',       lambda: self.move_straight(dz=-GRASP_DOWN)),
            ('Attach object in MoveIt',       self.attach_rod),
            ('Grasping',                      lambda: self.gripper_to(rp.CLOSED)),
            ('Lifting',                       lambda: self.move_straight(dz=+GRASP_DOWN)),
        ]

    def leave_steps(self):
        """From the hover height above the object back to the ABOVE_PICK height."""
        return [
            ('Back along the same line',      self.back_from_object),
            ('Straight up',                   lambda: self.move_straight(dz=+self.hover_down)),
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
                ('Putting it back down',          lambda: self.move_straight(dz=-PUT_DOWN)),
                ('Releasing',                     lambda: self.gripper_to(APPROACH_OPEN)),
                ('Detach object in MoveIt',       self.detach_rod),
                ('Straight up',                   lambda: self.move_straight(dz=+PUT_DOWN)),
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
