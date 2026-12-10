#!/usr/bin/env python3
"""The full task with the camera: pick the object WHERE THE CAMERA SEES IT, then tilt it
and insert it into the shredder opening exactly like the team's rod_insert.py.

  1. camera_pick part: face the object, go down to just above it, move over it, check the
     fingers are across it, grasp, lift, come back to ABOVE_PICK height
  2. rod_insert part (unchanged settings from pick_place/rod_insert.py): gripper forward,
     turn to the shredder, tilt TILT_DEG, push PUSH along the object's axis, release, pull out, home

AUTOMATIC mode (default): keeps watching the camera. While no object can be picked (none
seen, too far, wrong angle, across the board edge) the arm does NOT move and the terminal
says why. When an object lies in a pickable spot and stays still for STILL seconds, it
announces "starting in WARN s - keep hands away", picks and inserts it, then watches for
the next one. It stops completely if a step fails or the object is still there afterwards.

  --once : look once (wait up to 30 s), do one object, then exit

The object may lie on the arm's board or on the table/floor around it (tags_layout.yaml).
The shredder set-up (EDGE_Y, OPENING_Z, PUSH, ...) is changed in rod_insert.py.

Needs (each in its own terminal):
  piper_moveit  (simulation)  or  piper_real_moveit  (real arm)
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

import pick_place.rod_pick as rp
from pick_place.rod_insert import (RodInsert, EDGE_Y, SHOW_SHREDDER, TURNED, TURNED_TILTED,
                                   PUSH, PUSH_VEC, TILT_DEG, OPENING_X, OPENING_Y, OPENING_Z)
from pick_place.rod_tilt import FORWARD

from object_detection.camera_pick import CameraPick, run_node, wrap90

STILL = 2.0        # s the object must lie still (hands away) before the arm starts
WARN = 3.0         # s between the "starting" announcement and the first move (time to step back)
SAME_POS = 0.01    # m - "still" / "same object" tolerance for the position
SAME_YAW = 5.0     # deg - and for the rotation


def same_place(a, b, pos=SAME_POS):
    return (abs(a[0] - b[0]) < pos and abs(a[1] - b[1]) < pos
            and abs(math.degrees(wrap90(a[3] - b[3]))) < SAME_YAW)


class CameraInsert(CameraPick, RodInsert):
    """camera_pick's picking + rod_insert's shredder (add_shredder, drop_rod)."""

    def setup_scene(self):
        self.get_logger().info(f'Waiting for MoveIt ... (object: {rp.SHAPE}, tilt {TILT_DEG:.0f}°, '
                               f'opening x={OPENING_X:.3f} y={OPENING_Y:.3f} z={OPENING_Z:.3f} m)')
        self.move_client.wait_for_server()
        self.gripper_pose()
        self.add_world(edge_y=EDGE_Y)
        if SHOW_SHREDDER:
            self.add_shredder()
        self.drop_rod()          # clean up leftovers from an earlier run

    def insert_steps(self, above):
        dx, dy, dz = PUSH_VEC
        return self.approach_steps(above) + self.grasp_steps() + self.leave_steps() + [
            # --- align with the opening (same as rod_insert) ---
            ('Turning gripper forward, lifting',   lambda: self.arm_to(FORWARD)),
            ('Turning to the shredder',            lambda: self.arm_to(TURNED)),
            (f'Tilting {TILT_DEG:.0f}°',           lambda: self.arm_to(TURNED_TILTED)),
            # --- insert (same as rod_insert) ---
            (f'Inserting {PUSH*100:.0f} cm',       lambda: self.move_straight(dx=dx, dy=dy, dz=dz)),
            ('Releasing',                          lambda: self.gripper_to(rp.OPEN)),
            ('Object dropped',                     self.drop_rod),
            ('Pulling gripper out',                lambda: self.move_straight(dx=-dx, dy=-dy, dz=-dz)),
            ('Back home',                          lambda: self.arm_to(rp.HOME)),
        ]

    # -- one object ---------------------------------------------------------
    def run_insert(self):
        self.setup_scene()
        above = self.locate()
        if above is None:
            return
        self.add_rod()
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
        self.setup_scene()
        done = 0
        self.get_logger().info('AUTOMATIC mode: put an object within reach; Ctrl+C to stop.')
        while rclpy.ok():
            found, above = self.wait_for_ready_object()
            if found is None:
                break
            self.use_object(found)
            self.add_rod()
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
