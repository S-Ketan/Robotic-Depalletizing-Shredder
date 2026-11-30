#!/usr/bin/env python3
"""Pick the object where the CAMERA sees it (instead of the fixed ROD_X, ROD_Y).

Uses the team's rod_pick.py / sequence_moveit.py unchanged; only the object's
position and rotation come from /object_pose (published by tag_detector).

  1. wait for a stable /object_pose
  2. turn the arm (joint 1) toward the object, turn the gripper (joint 6) across it
  3. move in a straight line until the gripper is exactly above the object
  4. --mode point : lower to 3 cm above the object, wait, go back up, home   (default, safe)
     --mode pick  : go down, grasp, lift, put it back down, release, home

Needs (each in its own terminal):
  piper_moveit  (simulation)  or  piper_real_moveit  (real arm)
  ros2 launch object_detection camera.launch.py
Then:
  ros2 run object_detection camera_pick              # point mode
  ros2 run object_detection camera_pick --mode pick
"""
import argparse
import math
import statistics
import threading
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

import pick_place.rod_pick as rp
from pick_place.sequence_moveit import SETTLE

REACH_MIN, REACH_MAX = 0.20, 0.40   # object distance from the arm base we accept (m)
J6_MIN, J6_MAX = 0.60, 2.97         # joint 6 range we allow (our arm has a hard stop at ~0.52)
J6_SIGN = -1                        # direction of joint 6 when the gripper points down (checked in sim)
MAX_ANGLE_ERR = 5.0                 # deg - stop before grasping if the fingers are not across the object
CLEARANCE = 0.015                   # fingertips this far above the object's top while moving sideways (m)
# With the gripper pointing down, joint 5 is at its limit at the usual ABOVE_PICK height beyond ~32 cm.
# So the arm first goes down to just above the object's height, THEN moves sideways (reach ~40 cm).
HOVER_DOWN = rp.ABOVE_TIP_HEIGHT - (rp.ROD_HEIGHT + CLEARANCE)   # ABOVE_PICK -> hover height
GRASP_DOWN = rp.DOWN - HOVER_DOWN                                 # hover height -> grasp height


def wrap90(a):
    """Angle in radians into (-90°, 90°]: a long object looks the same turned by 180°."""
    while a > math.pi / 2:
        a -= math.pi
    while a <= -math.pi / 2:
        a += math.pi
    return a


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class CameraPick(rp.RodPick):
    def __init__(self):
        super().__init__()
        self.seen = []                      # (time, x, y, yaw)
        self.obj = None
        self.create_subscription(PoseStamped, '/object_pose', self.on_pose, 10)

    def on_pose(self, msg):
        p = msg.pose
        self.seen.append((time.time(), p.position.x, p.position.y, quat_yaw(p.orientation)))
        self.seen = self.seen[-50:]

    def wait_for_object(self, timeout=30.0):
        """Median of the /object_pose messages of the last second."""
        self.get_logger().info('Waiting for /object_pose from the camera ...')
        t0 = time.time()
        while time.time() - t0 < timeout:
            recent = [s for s in self.seen if time.time() - s[0] < 1.0]
            if len(recent) >= 5:
                x = statistics.median(s[1] for s in recent)
                y = statistics.median(s[2] for s in recent)
                ref = recent[-1][3]
                yaw = ref + statistics.median(wrap90(s[3] - ref) for s in recent)
                return x, y, yaw
            time.sleep(0.1)
        return None

    # -- the object in MoveIt, at the measured spot and rotation -------------
    def make_rod(self):
        x, y, yaw = self.obj
        rod = CollisionObject()
        rod.header.frame_id = 'base_link'
        rod.id = 'rod'
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, rp.ROD_HEIGHT / 2
        cz, sz = math.cos(yaw / 2), math.sin(yaw / 2)
        if rp.SHAPE == 'rod':
            rod.primitives.append(SolidPrimitive(
                type=SolidPrimitive.CYLINDER, dimensions=[rp.ROD_LENGTH, rp.ROD_DIAMETER / 2]))
            c = math.sqrt(0.5)              # yaw, then lie down along the tag's y (90° about x)
            pose.orientation.w, pose.orientation.x = cz * c, cz * c
            pose.orientation.y, pose.orientation.z = sz * c, sz * c
        else:
            # box x = thickness (along tag x), y = length (along tag y = the tag's "top" arrow)
            rod.primitives.append(SolidPrimitive(
                type=SolidPrimitive.BOX, dimensions=[rp.ROD_THICK, rp.ROD_LENGTH, rp.ROD_HEIGHT]))
            pose.orientation.w, pose.orientation.z = cz, sz
        rod.primitive_poses.append(pose)
        rod.operation = CollisionObject.ADD
        return rod

    # -- checks -----------------------------------------------------------------
    def finger_line_angle(self):
        """Direction (rad) of the gripper's x axis = the line the held object lies along."""
        t = self.tf_buffer.lookup_transform('base_link', 'gripper_base', Time(),
                                            timeout=Duration(seconds=2.0))
        q = t.transform.rotation
        # first column of the rotation matrix = gripper x axis in base_link
        xx = 1 - 2 * (q.y * q.y + q.z * q.z)
        xy = 2 * (q.x * q.y + q.w * q.z)
        return math.atan2(xy, xx)

    def check_above(self):
        x, y, yaw = self.obj
        cur = self.gripper_pose()
        err_mm = math.hypot(cur.position.x - x, cur.position.y - y) * 1000
        object_line = yaw + math.pi / 2          # long side along the tag's y axis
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

    # -- the task -----------------------------------------------------------
    def run_camera(self, mode):
        self.get_logger().info(f'Waiting for MoveIt ... (mode: {mode})')
        self.move_client.wait_for_server()
        self.gripper_pose()
        self.add_box('table', size=(1.2, 1.2, 0.04), position=(0.2, 0.0, -0.025))
        self.detach_rod()

        found = self.wait_for_object()
        if found is None:
            self.get_logger().error('No /object_pose for 30 s - is tag_detector.py running and '
                                    'does the camera see board B and tag A?')
            return
        x, y, yaw = found
        dist = math.hypot(x, y)
        self.get_logger().info(f'Object at x {x * 100:.1f} cm, y {y * 100:.1f} cm, '
                               f'rotated {math.degrees(yaw):.0f}° (distance {dist * 100:.1f} cm)')
        if not REACH_MIN <= dist <= REACH_MAX:
            self.get_logger().error(f'Object is {dist * 100:.0f} cm from the arm base; allowed '
                                    f'{REACH_MIN * 100:.0f}-{REACH_MAX * 100:.0f} cm. Not moving.')
            return
        self.obj = found
        self.add_rod()

        phi = math.atan2(y, x)                                  # joint 1: face the object
        j6 = rp.J6 + J6_SIGN * wrap90(yaw - phi)                # joint 6: fingers across it
        if not J6_MIN <= j6 <= J6_MAX:
            self.get_logger().error(f'Joint 6 would need {j6:.2f} rad (allowed {J6_MIN}-{J6_MAX}). '
                                    'Turn the object a bit and try again.')
            return
        above = list(rp.ABOVE_PICK)
        above[0], above[5] = phi, j6

        steps = [
            ('Going home',                    lambda: self.arm_to(rp.HOME)),
            ('Opening gripper',               lambda: self.gripper_to(rp.OPEN)),
            ('Turning toward the object',     lambda: self.arm_to(above)),
            (f'Down to {CLEARANCE * 100:.1f} cm above the object height',
                                              lambda: self.move_straight(dz=-HOVER_DOWN)),
            ('Straight line until above it',  self.over_object),
            ('Checking position',             self.check_above),
        ]
        if mode == 'point':
            steps += [
                ('Pointing at the object (2 s)',  lambda: time.sleep(2.0) or True),
            ]
        else:
            steps += [
                ('Straight down to object',       lambda: self.move_straight(dz=-GRASP_DOWN)),
                ('Attach object in MoveIt',       self.attach_rod),
                ('Grasping',                      lambda: self.gripper_to(rp.CLOSED)),
                ('Lifting',                       lambda: self.move_straight(dz=+GRASP_DOWN)),
                ('Holding (2 s)',                 lambda: time.sleep(2.0) or True),
                ('Putting it back down',          lambda: self.move_straight(dz=-GRASP_DOWN)),
                ('Releasing',                     lambda: self.gripper_to(rp.OPEN)),
                ('Detach object in MoveIt',       self.detach_rod),
                ('Straight up',                   lambda: self.move_straight(dz=+GRASP_DOWN)),
            ]
        steps += [
            ('Back along the same line',      self.back_from_object),
            ('Straight up',                   lambda: self.move_straight(dz=+HOVER_DOWN)),
            ('Back home',                     lambda: self.arm_to(rp.HOME)),
        ]

        for name, action in steps:
            self.get_logger().info(name)
            if not action():
                self.get_logger().error(f'Step "{name}" failed - stopping.')
                return
            time.sleep(SETTLE)
        self.get_logger().info('Done!')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['point', 'pick'], default='point')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args(remove_ros_args(_sys.argv)[1:])
    rclpy.init()
    node = CameraPick()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run_camera(args.mode)
    except KeyboardInterrupt:
        pass
    finally:
        # Leave without tearing down ROS threads one by one (that can print
        # "terminate called without an active exception" on exit).
        import os
        import sys
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


if __name__ == '__main__':
    main()
