#!/usr/bin/env python3
"""The full task with the camera: pick the object WHERE THE CAMERA SEES IT, then tilt it
and insert it into the shredder opening exactly like the team's rod_insert.py.

  1. camera_pick part: wait for a stable /object_pose, face the object, go down to just above
     it, move over it, check the fingers are across it, grasp, lift, come back to ABOVE_PICK height
  2. rod_insert part (unchanged settings from pick_place/rod_insert.py): gripper forward,
     turn to the shredder, tilt TILT_DEG, push PUSH along the object's axis, release, pull out, home

The object may lie on the arm's board or on the table/floor around it (tags_layout.yaml).
The shredder set-up (EDGE_Y, OPENING_Z, PUSH, ...) is changed in rod_insert.py.

Needs (each in its own terminal):
  piper_moveit  (simulation)  or  piper_real_moveit  (real arm)
  ros2 launch object_detection camera.launch.py
Then:
  ros2 run object_detection camera_insert
Test the pick alone first with: ros2 run object_detection camera_pick  (point / --mode pick)
"""
import argparse

import pick_place.rod_pick as rp
from pick_place.rod_insert import (RodInsert, EDGE_Y, SHOW_SHREDDER, TURNED, TURNED_TILTED,
                                   PUSH, PUSH_VEC, TILT_DEG, OPENING_X, OPENING_Y, OPENING_Z)
from pick_place.rod_tilt import FORWARD

from object_detection.camera_pick import CameraPick, run_node


class CameraInsert(CameraPick, RodInsert):
    """camera_pick's picking + rod_insert's shredder (add_shredder, drop_rod)."""

    def run_insert(self):
        self.get_logger().info(f'Waiting for MoveIt ... (object: {rp.SHAPE}, tilt {TILT_DEG:.0f}°, '
                               f'opening x={OPENING_X:.3f} y={OPENING_Y:.3f} z={OPENING_Z:.3f} m)')
        self.move_client.wait_for_server()
        self.gripper_pose()
        self.add_world(edge_y=EDGE_Y)
        if SHOW_SHREDDER:
            self.add_shredder()
        self.drop_rod()          # clean up leftovers from an earlier run
        above = self.locate()
        if above is None:
            return
        self.add_rod()

        dx, dy, dz = PUSH_VEC
        steps = self.approach_steps(above) + self.grasp_steps() + self.leave_steps() + [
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
        self.run_steps(steps)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    ap.parse_args(remove_ros_args(_sys.argv)[1:])
    run_node(CameraInsert, 'run_insert')


if __name__ == '__main__':
    main()
