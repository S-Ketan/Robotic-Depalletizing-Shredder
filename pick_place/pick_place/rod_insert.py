"""Phase 4 + 5: pick the elongated object, tilt it 45° and insert it into the
(imaginary) shredder opening next to the table. It drops onto a cushion on the floor.

Set-up (seen from behind the arm):
    - The table edge runs along the arm's RIGHT side, EDGE_Y from the base centre.
    - The imaginary shredder stands just beyond that edge, its opening OPENING_Z
      above the table top. A cushion lies on the floor below it.

Sequence:
    1. pick the object exactly like rod_pick
    2. turn the gripper forward (as in rod_tilt), then turn the whole arm 90° right
       with joint 1 -> the object is now held beyond the table edge
    3. tilt it with joint 6 (TILT_DEG from rod_tilt.py) -> low end points forward-down
    4. push it PUSH metres along its own axis, low end first, through the opening
    5. open the gripper: the object falls onto the cushion
    6. pull the gripper back out along the same line, go home

Pushing along the object's own axis means it slides through the opening at one fixed
spot, like a letter into a letterbox. The arm can push up to ~8 cm this way
(joint 5 reaches its limit beyond that).

The opening is shown in MoveIt as a thin frame (SHOW_SHREDDER), so RViz checks that
the object really goes through the hole. Its position is calculated from the settings.

Simulation:  piper_moveit        +  ros2 run pick_place rod_insert
Real arm:    piper_real_moveit   +  ros2 run pick_place rod_insert
"""
import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene

from pick_place.sequence_moveit import SETTLE
from pick_place.rod_pick import (RodPick, SHAPE, DOWN, OPEN, CLOSED, HOME, ABOVE_PICK,
                                 ROD_HEIGHT, GRIP_HEIGHT, FINGERTIP)
from pick_place.rod_tilt import FORWARD, TILT_DEG

# ---- Set-up (measure and change these) ------------------------------------
EDGE_Y = 0.25          # table edge on the arm's RIGHT side: distance from the base centre (m)
TURN_DEG = -90.0       # joint 1 turn towards the edge (-90 = right). Keep -90 for this set-up.
PUSH = 0.07            # how far the object is pushed along its axis (m), max ~0.08
OPENING_Z = 0.09       # height of the imaginary shredder opening above the table top (m)
OPENING_SIZE = 0.10    # size of the square opening (m)
SHOW_SHREDDER = True   # draw the opening frame in MoveIt (False = no frame)
# ---------------------------------------------------------------------------

# ---- Calculated (no need to change) ---------------------------------------
TURN = math.radians(TURN_DEG)
TURNED = [TURN] + FORWARD[1:]                                  # forward pose, turned to the edge
TURNED_TILTED = TURNED[:5] + [FORWARD[5] + math.radians(TILT_DEG)]

# At FORWARD the gripper base is 0.168 m in front of the base centre at 0.25 m height,
# pointing straight forward (from the arm model). The object's middle sits further out:
GRIPPER_BASE_X, MID_Z = 0.168, 0.25
MID_REACH = GRIPPER_BASE_X + FINGERTIP - (ROD_HEIGHT / 2 - GRIP_HEIGHT)
MID = (MID_REACH * math.cos(TURN), MID_REACH * math.sin(TURN), MID_Z)

# Direction the object's low end points after the tilt (before the turn it lies along y,
# the roll tilts it in the y-z plane), then turned with joint 1.
_t = math.radians(TILT_DEG)
_ax = (0.0, math.cos(_t), math.sin(_t))
if _ax[2] > 0:
    _ax = tuple(-c for c in _ax)
LOW_DIR = (_ax[0] * math.cos(TURN) - _ax[1] * math.sin(TURN),
           _ax[0] * math.sin(TURN) + _ax[1] * math.cos(TURN),
           _ax[2])
PUSH_VEC = tuple(PUSH * c for c in LOW_DIR)

# Where the object's axis crosses the opening height = centre of the opening
_s = (OPENING_Z - MID_Z) / LOW_DIR[2]
OPENING_X = MID[0] + _s * LOW_DIR[0]
OPENING_Y = MID[1] + _s * LOW_DIR[1]
# ---------------------------------------------------------------------------


class RodInsert(RodPick):
    def add_table_with_edge(self):
        """The table ends at EDGE_Y on the right; beyond it there is only air (and the cushion)."""
        left = 0.6
        self.add_box('table', size=(1.2, left + EDGE_Y, 0.04),
                     position=(0.2, (left - EDGE_Y) / 2, -0.025))

    def add_shredder(self):
        """Thin frame around the opening, top at OPENING_Z."""
        s, w, t = OPENING_SIZE, 0.04, 0.01      # opening, frame width, frame thickness
        z = OPENING_Z - t / 2
        cx, cy = OPENING_X, OPENING_Y
        d = s / 2 + w / 2
        self.add_box('shredder_front', size=(w, s + 2 * w, t), position=(cx + d, cy, z))
        self.add_box('shredder_back',  size=(w, s + 2 * w, t), position=(cx - d, cy, z))
        self.add_box('shredder_left',  size=(s, w, t),         position=(cx, cy + d, z))
        self.add_box('shredder_right', size=(s, w, t),         position=(cx, cy - d, z))

    def drop_rod(self):
        """The object fell into the shredder: remove it from the gripper AND the world."""
        held = AttachedCollisionObject()
        held.link_name = 'gripper_base'
        held.object.id = 'rod'
        held.object.operation = CollisionObject.REMOVE
        gone = CollisionObject()
        gone.header.frame_id = 'base_link'
        gone.id = 'rod'
        gone.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(held)
        scene.world.collision_objects.append(gone)
        return self.apply_scene(scene)

    def run(self):
        self.get_logger().info(f'Waiting for MoveIt ... (object: {SHAPE}, tilt {TILT_DEG:.0f}°)')
        self.get_logger().info(
            f'Opening centre: x={OPENING_X:.3f} y={OPENING_Y:.3f} z={OPENING_Z:.3f} m, '
            f'push {PUSH*100:.0f} cm along ({LOW_DIR[0]:.2f}, {LOW_DIR[1]:.2f}, {LOW_DIR[2]:.2f})')
        self.move_client.wait_for_server()
        self.gripper_pose()
        self.add_table_with_edge()
        if SHOW_SHREDDER:
            self.add_shredder()
        self.drop_rod()      # clean up leftovers from an earlier run
        self.add_rod()

        dx, dy, dz = PUSH_VEC
        steps = [
            # --- pick (same as rod_pick) ---
            ('Going home',                         lambda: self.arm_to(HOME)),
            ('Opening gripper',                    lambda: self.gripper_to(OPEN)),
            ('Above object, gripper turned 90°',   lambda: self.arm_to(ABOVE_PICK)),
            ('Straight down to object',            lambda: self.move_straight(dz=-DOWN)),
            ('Attach object in MoveIt',            self.attach_rod),
            ('Grasping',                           lambda: self.gripper_to(CLOSED)),
            ('Straight up',                        lambda: self.move_straight(dz=+DOWN)),
            # --- align with the opening ---
            ('Turning gripper forward, lifting',   lambda: self.arm_to(FORWARD)),
            ('Turning to the shredder',            lambda: self.arm_to(TURNED)),
            (f'Tilting {TILT_DEG:.0f}°',           lambda: self.arm_to(TURNED_TILTED)),
            # --- insert ---
            (f'Inserting {PUSH*100:.0f} cm',       lambda: self.move_straight(dx=dx, dy=dy, dz=dz)),
            ('Releasing',                          lambda: self.gripper_to(OPEN)),
            ('Object dropped',                     self.drop_rod),
            ('Pulling gripper out',                lambda: self.move_straight(dx=-dx, dy=-dy, dz=-dz)),
            ('Back home',                          lambda: self.arm_to(HOME)),
        ]
        for name, action in steps:
            self.get_logger().info(name)
            if not action():
                self.get_logger().error(f'Step "{name}" failed - stopping.')
                return
            time.sleep(SETTLE)
        self.get_logger().info('Done!')


def main():
    rclpy.init()
    node = RodInsert()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
