#!/usr/bin/env python3
"""The full task with the camera: pick the object WHERE THE CAMERA SEES IT (any size the
camera measures), carry it to the shredder and drop it - the same motion for every object.
The arm is driven directly (arm_direct.py) - no MoveIt.

  1. camera_pick part: open fully, go straight over the object, lower straight down, grasp, lift
  2. carry: wrist straight, gripper forward so the object lies on the lower finger (gravity helps),
     turn to the shredder, gripper down again as when picking, over the opening, open fully: drop

AUTOMATIC mode (default): keeps watching the camera. While no object can be picked (none
seen, too far, wrong angle, across the board edge) the arm does NOT move and the terminal
says why. When an object lies in a pickable spot and stays still for STILL seconds, it
announces "starting in WARN s - keep hands away", picks and inserts it, then watches for
the next one. It stops completely if a step fails or the object is still there afterwards.

  --once : look once (wait up to 30 s), do one object, then exit

The object may lie on the arm's board or on the table/floor around it (tags_layout.yaml).

Needs (each in its own terminal):
  piper_can, then  piper_real          (the driver; NOT piper_real_moveit)
  ros2 launch object_detection camera.launch.py
Then:
  ros2 run object_detection camera_insert          # automatic: watch, pick, insert, repeat
  ros2 run object_detection camera_insert --once   # one object only
Test the pick alone first with: ros2 run object_detection camera_pick  (point / --mode pick)
"""
import argparse
import math
import time

import rclpy

from object_detection.camera_pick import (CameraPick, run_node, wrap90, MAX_OPEN, J6, HOME,
                                          ABOVE_PICK)
from object_detection.arm_direct import fk, fingertip

# The shredder opening (the same spot as before, from pick_place/rod_insert.py): centre in the
# arm's frame and its height above the table (m)
OPENING_X, OPENING_Y, OPENING_Z = 0.160, -0.2966, 0.09
# Carrying pose: gripper pointing forward (horizontal), from pick_place/rod_tilt.py
FORWARD = [0.000, 0.873, -0.228, 0.000, -0.558, J6]

STILL = 2.0        # s the object must lie still (hands away) before the arm starts
WARN = 3.0         # s between the "starting" announcement and the first move (time to step back)
SAME_POS = 0.01    # m - "still" / "same object" tolerance for the position
SAME_YAW = 5.0     # deg - and for the rotation


def same_place(a, b, pos=SAME_POS):
    return (abs(a[0] - b[0]) < pos and abs(a[1] - b[1]) < pos
            and abs(math.degrees(wrap90(a[3] - b[3]))) < SAME_YAW)


class CameraInsert(CameraPick):
    """camera_pick's picking + carrying it to the shredder."""

    def insert_steps(self, above):
        """ONE motion for every object, whatever its size (human-like carrying):
          pick with the gripper pointing down (as before), lift,
          turn the wrist so the fingers close along the line from the base (joint 6 straight),
          turn the gripper FORWARD: the fingers then close top/bottom and the object lies ON the
          lower finger - gravity helps the grip, heavy objects don't slip,
          carry it to the shredder (base turns),
          gripper pointing DOWN again as when picking, straight over the opening, open fully: clean drop."""
        phi_open = math.atan2(OPENING_Y, OPENING_X)
        carry = lambda phi: [phi] + list(FORWARD[1:5]) + [J6]
        down = lambda phi: [phi] + list(ABOVE_PICK[1:5]) + [J6]
        return self.approach_steps(above) + self.grasp_steps() + self.leave_steps() + [
            ('Turning the wrist straight (fingers along the line from the base)', self.wrist_straight),
            ('Gripper forward - the object rests on the lower finger',
                                                   lambda: self.arm_to(carry(self._start()[0]))),
            ('Carrying it to the shredder',        lambda: self.arm_to(carry(phi_open))),
            ('Gripper down again, as when picking', lambda: self.arm_to(down(phi_open))),
            ('Moving over the opening',            self.over_opening),
            (f'Releasing (opening fully, {MAX_OPEN * 100:.0f} cm)', lambda: self.release(MAX_OPEN)),
            ('Object dropped',                     lambda: time.sleep(1.0) or True),
            ('Back home',                          lambda: self.arm_to(HOME)),
        ]

    def wrist_straight(self):
        """Joint 6 back to straight (J6) while holding the object above its spot, so that pointing
        the gripper forward puts the fingers top and bottom."""
        j = self._start()
        if abs(j[5] - J6) < 0.02:
            return True
        j[5] = J6
        return self.arm_to(j)

    def over_opening(self):
        """Straight line (same height) toward the opening's centre, as far as the arm can (with the
        gripper pointing down it reaches about 30 cm from its base; the opening is 34 cm away)."""
        q0 = self._start()
        cur = fk(q0)[:3, 3]
        for f in (1.0, 0.8, 0.6, 0.4, 0.2):
            goal = (cur[0] + f * (OPENING_X - cur[0]), cur[1] + f * (OPENING_Y - cur[1]), cur[2])
            qs, info = self.line_path([goal], q0)
            if qs is not None and self.path_problem(qs, self.held) is None:
                tip = fingertip(qs[-1])
                self.get_logger().info(f'  dropping {math.hypot(OPENING_X - tip[0], OPENING_Y - tip[1]) * 100:.1f} cm '
                                       'from the opening\'s centre')
                return self.play_line(qs, info)
        tip = fingertip(q0)
        self.get_logger().info(f'  dropping from here, {math.hypot(OPENING_X - tip[0], OPENING_Y - tip[1]) * 100:.1f} cm '
                               'from the opening\'s centre')
        return True

    # -- one object ---------------------------------------------------------
    def run_insert(self):
        self.get_logger().info(f'Connecting to the arm ... (shredder opening x={OPENING_X:.3f} '
                               f'y={OPENING_Y:.3f} m, {OPENING_Z * 100:.0f} cm high)')
        if not self.ready():
            return
        above = self.locate()
        if above is None:
            return
        self.run_steps(self.insert_steps(above))

    # -- automatic mode -----------------------------------------------------
    def wait_for_ready_object(self):
        """Watch until an object lies still in a pickable spot. Returns (found, above)."""
        last_msg, cand, t_cand = None, None, 0.0
        while rclpy.ok():
            found = self.recent_object()
            msg = None
            if found is None:
                cand = None
                msg = 'No object seen - waiting (camera must see board B and tag A, window must say STABLE)'
            else:
                above, why = self.check_object(found)
                if above is None:
                    cand = None
                    msg = f'Object seen but not pickable - waiting: {why}'
                elif cand is None or not same_place(cand, found):
                    cand, t_cand = found, time.time()
                    msg = f'Object found - waiting until it lies still for {STILL:.0f} s ...'
                elif time.time() - t_cand >= STILL:
                    self.get_logger().warn(f'Object ready. Starting in {WARN:.0f} s - KEEP HANDS AWAY FROM THE ARM!')
                    time.sleep(WARN)
                    again = self.recent_object()
                    if again is not None and same_place(again, cand):
                        above, why = self.check_object(again)
                        if above is not None:
                            return again, above
                    cand = None
                    msg = 'Object moved or disappeared - waiting again'
            if msg and msg != last_msg:
                self.get_logger().info(msg)
                last_msg = msg
            time.sleep(0.2)
        return None, None

    def run_auto(self):
        self.get_logger().info('Connecting to the arm ...')
        if not self.ready():
            return
        done = 0
        self.get_logger().info('AUTOMATIC mode: put an object within reach; Ctrl+C to stop.')
        while rclpy.ok():
            found, above = self.wait_for_ready_object()
            if found is None:
                break
            self.use_object(found)
            if not self.run_steps(self.insert_steps(above)):
                self.get_logger().error('A step failed - AUTOMATIC mode stopped. Check the arm, then start again.')
                return
            done += 1
            # The object should be gone now. If the camera still sees it at the same spot,
            # the pick failed (the arm went through the motions empty) - stop, don't repeat.
            self.seen = []
            time.sleep(3.0)
            still_there = self.recent_object()
            if still_there is not None and same_place(still_there, found, pos=0.02):
                self.get_logger().error('The object is still where it was - the pick seems to have failed. '
                                        'AUTOMATIC mode stopped.')
                return
            self.get_logger().info(f'Objects inserted so far: {done}. Waiting for the next one ...')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--once', action='store_true', help='look once, do one object, then exit')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args(remove_ros_args(_sys.argv)[1:])
    run_node(CameraInsert, 'run_insert' if args.once else 'run_auto')


if __name__ == '__main__':
    main()
