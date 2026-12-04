# PiPER Shredder Project

Pick-and-place project using the AgileX PiPER robotic arm. The goal is to pick up objects (later a long rod) and guide them into a shredder opening.

## Requirements
- Ubuntu 22.04
- ROS 2 Humble
- MoveIt 2 (`sudo apt install ros-humble-moveit`)
- AgileX PiPER driver: [agx_arm_ros](https://github.com/agilexrobotics/agx_arm_ros) (`ros2` branch)
- AgileX Python SDK: [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm) (needed for the tools)

> ⚠️ If you use Anaconda: run `conda deactivate` before building or running anything. ROS 2 needs the system Python.

## Setup

```bash
cd ~/ros2_ws/src
git clone https://github.com/S-Ketan/Robotic-Depalletizing-Shredder.git
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## Shortcuts (aliases)

The commands below are long, so we use these shortcuts. Add them once to `~/.bashrc`:

```bash
cat >> ~/.bashrc << 'EOF'

# --- PiPER: simulation ---
alias piper='ros2 launch agx_arm_description display.launch.py arm_type:=piper effector_type:=agx_gripper'
alias piper_view='ros2 launch agx_arm_description display.launch.py arm_type:=piper effector_type:=agx_gripper control:=false'
alias piper_moveit='LC_NUMERIC=en_US.UTF-8 ros2 launch agx_arm_moveit demo.launch.py arm_type:=piper effector_type:=agx_gripper'

# --- PiPER: real arm ---
alias piper_can='bash ~/agx_arm_ws/src/agx_arm_ros/scripts/can_activate.sh can0 1000000'
alias piper_real='ros2 launch agx_arm_ctrl start_single_agx_arm_rviz.launch.py can_port:=can0 arm_type:=piper effector_type:=agx_gripper speed_percent:=20'
alias piper_real_moveit='LC_NUMERIC=en_US.UTF-8 ros2 launch agx_arm_ctrl start_single_agx_arm_moveit.launch.py can_port:=can0 arm_type:=piper effector_type:=agx_gripper speed_percent:=20'
alias piper_stop='ros2 service call /emergency_stop std_srvs/srv/Empty'
EOF
source ~/.bashrc
```

| Shortcut | What it starts | Use with |
|---|---|---|
| `piper` | arm model in RViz with joint sliders | looking at the model, finding poses by hand |
| `piper_view` | arm model in RViz **without** sliders | `play`, `sequence` (simulation) |
| `piper_moveit` | MoveIt with a simulated arm | `sequence_moveit`, `rod_pick`, `rod_tilt`, `rod_insert`, `camera_pick` (simulation) |
| `piper_can` | activates CAN (after every power-on or replug) | real arm |
| `piper_real` | real-arm driver + RViz, 20 % speed | `play`, `sequence` (real arm) |
| `piper_real_moveit` | real-arm driver + MoveIt, 20 % speed | `sequence_moveit`, `rod_pick`, `rod_tilt`, `rod_insert`, `camera_pick` (real arm) |
| `piper_stop` | emergency stop | anytime on the real arm |

Run only **one** launch shortcut and **one** program that moves the arm at a time.

## Repository structure

```
├── pick_place/          ROS 2 package (run with: ros2 run pick_place ...)
│   └── pick_place/
│       ├── play.py              interactive step-by-step control
│       ├── sequence.py          pick-and-place with fixed joint poses
│       ├── sequence_moveit.py   pick-and-place with MoveIt (straight-line moves)
│       ├── rod_pick.py          Phase 3: pick an elongated object lying sideways
│       ├── rod_tilt.py          Phase 4: pick it, tilt it 45° around its middle, put it back
│       └── rod_insert.py        Phase 4+5: pick, tilt, insert it into the shredder opening, drop it
├── object_detection/    ROS 2 package: camera + AprilTags (see "Camera" below)
│   ├── object_detection/
│   │   ├── tag_detector.py      finds board B + tag A, publishes /object_pose
│   │   ├── camera_pick.py       picks the object where the camera sees it (uses rod_pick.py)
│   │   ├── camera_insert.py     full task: camera pick + rod_insert's tilt and insertion
│   │   └── make_tags.py         makes the printable tags
│   ├── config/tags_layout.yaml  tag sizes + where board B lies (measure!)
│   ├── launch/camera.launch.py  camera + tag_detector together
│   └── tags/AprilTags_print.pdf print this (100 %, matte)
├── tools/               helper scripts for the real arm (run with: python3 tools/...)
│   ├── arm_check.py
│   ├── gripper_reset.py
│   ├── set_joint_zero.py
│   └── j6_range_test.py
└── docs/
    └── test_log.md      lab test log (results and failure cases)
```

## Programs

| Command | Description | Simulation | Real arm |
|---|---|---|---|
| `ros2 run pick_place play` | Move the arm step by step by typing commands (`2 0.1`, `g 0.05`, `set ...`, `home`, `q`). Shows joint values and gripper position. On the real arm it starts from the arm's current position. | `piper_view` | `piper_real` |
| `ros2 run pick_place sequence` | Full pick-and-place sequence using fixed joint poses. | `piper_view` | `piper_real` |
| `ros2 run pick_place sequence_moveit` | Pick-and-place planned by MoveIt: straight-line moves down/up at the object, table as collision object, `SETTLE` pause between steps. | `piper_moveit` | `piper_real_moveit` |
| `ros2 run pick_place rod_pick` | Picks an elongated object lying sideways: gripper turned 90° (joint 6 = 1.57), object attached in MoveIt while carried, put down at the drop spot. Tested on the real arm with a 40 cm spirit level. | `piper_moveit` | `piper_real_moveit` |
| `ros2 run pick_place rod_tilt` | Picks the object like `rod_pick`, turns the gripper forward (object middle 25 cm above the board), rolls joint 6 by `TILT_DEG` so the object tilts around its middle, holds, then puts it back. Tested on the real arm. Uses the object settings from `rod_pick.py`. | `piper_moveit` | `piper_real_moveit` |
| `ros2 run pick_place rod_insert` | Picks and turns the object like `rod_tilt`, turns the arm 90° right so it hangs beyond the table edge, tilts it by `TILT_DEG`, pushes it `PUSH` along its own axis through the (imaginary) shredder opening and releases it onto a cushion on the floor. The table edge and the opening are shown in MoveIt. Tested on the real arm (6/6 runs). | `piper_moveit` | `piper_real_moveit` |

### Main settings (top of each script)
| Setting | Meaning |
|---|---|
| `ABOVE_PICK`, `ABOVE_DROP`, `HOME` | joint poses in radians (joint 1 … joint 6) |
| `DOWN` | how far the gripper moves straight down to the object (m) |
| `OPEN`, `CLOSED` | gripper width (m); `CLOSED` = object width minus a few mm |
| `SPEED` | MoveIt speed factor (0.1 = 10 %) |
| `SETTLE` | pause after each step so the real arm finishes its move (1.5 s tested) |
| `SHAPE` (`rod_pick.py`) | `'box'` (flat bar, e.g. spirit level) or `'rod'` (round rod) |
| `ROD_LENGTH`, `ROD_HEIGHT`, `ROD_THICK` / `ROD_DIAMETER` | measured object size (m); `CLOSED` and `DOWN` are calculated from them |
| `ROD_X`, `ROD_Y` | object centre on the board (m from the arm base) – must match the pick mark |
| `GRIP_FRACTION` (`rod_pick.py`) | where the fingertips end on the object, as a part of its height (box: 0.3 = low grip); `DOWN` follows from it |
| `TILT_DEG` (`rod_tilt.py`) | tilt angle; the sign decides which end goes down. Use `-45` (tested); `+45` drives joint 6 close to the end of its range |
| `EDGE_Y` (`rod_insert.py`) | distance from the base centre to the table edge on the arm's right side (m); measure it, 0.23–0.25 works |
| `PUSH` (`rod_insert.py`) | how far the object is pushed along its axis into the opening (m); 0.07 default, max ~0.08 (joint 5 limit) |
| `OPENING_Z`, `OPENING_SIZE`, `SHOW_SHREDDER` (`rod_insert.py`) | height and size of the imaginary opening, and whether it is drawn in MoveIt; its position is calculated |

## Camera (object detection)

A fixed Intel RealSense D435 ("eye-to-hand", on a stand outside the arm's reach) finds the object, so it no longer has to lie on the pick mark. `camera_insert` then does the **full task** (pick → tilt → insert into the shredder, as `rod_insert`) from wherever the object lies.

**How it works:** two kinds of AprilTags (family `tag36h11`) are printed from `object_detection/tags/AprilTags_print.pdf`:
- **Board B** (IDs 0–3, 60 mm, one piece glued flat on cardboard – don't cut the tags apart) lies flat on the **arm's board, front-right corner** (planned centre x 20, y −9 cm), measured once from the arm base. Its orange x arrow points the same way as the arm's x (forward).
- **Tag A** (ID 10, **50 mm**, on a small card) sits flat on top of the object **10 cm from its middle** (`grip_offset`), its arrow pointing to one end, so the card is not where the fingers close.

The camera sees both. Object position = board B's measured position + (tag A relative to board B), so the camera's own position never has to be measured. Tag A's position comes from intersecting the camera's line of sight with the tag's known height. Objects may stand on the **arm's board** (z 0) or on the **table/floor around it** (2 cm lower): the detector tries both heights and keeps the one where the whole object (tag, middle and both ends) lies on that surface; objects lying across or within 3 cm of the board edge are refused.

`/object_pose` (`geometry_msgs/PoseStamped`, frame `base_link`): x, y = the object's **grip point** (middle), z = **top of the surface** it stands on, yaw = tag A's rotation (the object lies along tag A's arrow).

**Lab layout** (from the arm model, see [`docs/camera_layout.png`](docs/camera_layout.png)): arm's board 60 × 35 × 2 cm, base in the middle. Pick zone **front to left, 20–40 cm** from the base. A 40 cm rod can't lie fully on the 35 cm-wide board in that zone, so it goes on the table around the board (in front: x ≥ 31 cm so it doesn't cover board B). Camera ~**85 cm in front, 30 cm left, 65 cm above the arm's board**, aimed at the base (90 cm from the base = outside the arm + rod's swing). Shredder: unchanged (`rod_insert`, right side).

**Setup:**
1. Install once: `sudo apt install ros-humble-realsense2-camera ros-humble-realsense2-description` (OpenCV with ArUco/AprilTag support is already part of Ubuntu's `python3-opencv`).
2. Print the PDF at 100 %, check the 100 mm bar, measure the black squares.
3. Place board B and tag A, measure, and enter everything in `object_detection/config/tags_layout.yaml` (metres): `board_b.position_in_arm_frame` (x forward, y left), both `tag_size`s, `tag_a.height_above_surface` (object height + card), `tag_a.grip_offset`, `tag_a.object_length`, and `surfaces` (board size/position, `around_z` = −board thickness).
4. Camera as in the lab layout; it must see board B and the whole pick zone.
5. `colcon build --symlink-install` in `~/ros2_ws` (the `config/` file is then used straight from the repo).

**Run:**
```bash
ros2 launch object_detection camera.launch.py profile:=1280,720,15   # camera + detector window (USB 3)
ros2 run object_detection camera_pick                  # arm goes above the object and points (safe test)
ros2 run object_detection camera_pick --mode pick      # grasp, lift, put back
ros2 run object_detection camera_insert                # full task: pick where the camera sees it, insert into the shredder
```
They need `piper_moveit` (simulation) or `piper_real_moveit` (real arm). The detector window shows `board B: 4/4 tags   tag A: yes`, the object position, the surface (`on board` / `on table`) and a yellow circle at the grip point; `/object_pose` is only published when 5 frames agree within 5 mm (`STABLE`). If MoveIt does not answer within 90 s the scripts stop with a message instead of hanging (restart them).

**Limits found so far:**
- Objects must lie roughly **across** the line from the arm base to the object (within about ±55°); otherwise joint 6 would hit its hard stop and the scripts refuse.
- Reach is about **20–40 cm** from the arm base (IK check: 12–43 cm on the board, 12–45 cm 2 cm lower, 0–120°): with the gripper pointing down, joint 5 hits its ±70° limit at the `ABOVE_PICK` height beyond ~32 cm, so the scripts first go down to just above the object and then move sideways.
- One camera in front covers front to left (0–90°); objects behind-left are seen too flat.
- A 40 mm tag A is only ~27 px wide at the far corners at 1280×720 → use 50 mm. USB 2 (640×480) works but is less reliable.
- The object size in MoveIt and the grip height come from `rod_pick.py` (`SHAPE`, `ROD_*`, `GRIP_FRACTION`); the shredder set-up from `rod_insert.py`.
- One object (one tag A ID) at a time for now.

## Real arm: start-up order

1. Arm in its zero pose, nothing in its reach. **Don't press the teach button** (between J5 and J6).
2. Plug the power cable **firmly** into the arm, switch it on, plug in the USB-CAN adapter.
3. `piper_can`
4. `piper_real` (or `piper_real_moveit`). Wait until it prints `Agx_arm feedback is ready, control is now enabled`.
5. Check the arm:
   ```bash
   python3 tools/arm_check.py
   ```
   `ctrl_mode` must be `CAN_CTRL` (1) or `STANDBY` (0), and all joints `enabled=True`, `problems=none`.
6. Keep `piper_stop` typed in a spare terminal.
7. Run the program. For pick-and-place, place the object **centred on the marked pick spot**.

## Tools (real arm only)

These scripts talk to the arm directly over CAN using the pyAgxArm SDK. Run them with plain `python3` (no conda), with CAN active.

| Command | Description |
|---|---|
| `python3 tools/arm_check.py` | Shows arm status and, for each joint: enabled, motor temperature, current and active errors (overcurrent, stall, collision, low voltage, …). Does not move the arm. |
| `python3 tools/arm_check.py --reset` | Clears a protective stop and re-enables the joints. ⚠️ Support the arm, it may drop briefly. |
| `python3 tools/gripper_reset.py` | Clears a gripper error (e.g. overcurrent) and opens the gripper fully. |
| `python3 tools/j6_range_test.py` | Moves joint 6 to +0.3, −0.3 and 0 rad at 20 % speed and reports position and errors. Stop the ROS driver first. |
| `python3 tools/set_joint_zero.py <joint>` | Sets a joint's **current** position as its new zero point (**permanent**). Only with the supervisor's approval; stop the ROS driver first; support the arm. |

### Common status values (`/feedback/arm_status`)
| Field | Value | Meaning |
|---|---|---|
| `ctrl_mode` | 0 | Standby (normal after start/reset) |
| `ctrl_mode` | 1 | CAN control (OK) |
| `ctrl_mode` | 2 | Teaching mode: arm ignores commands (see below) |
| `arm_status` | 0 | Normal |
| `motion_status` | 1 | Last target not reached (a joint is blocked) |

## Troubleshooting

| Problem | Fix |
|---|---|
| `ctrl_mode: 2` (teaching mode), enabling fails | The teach button only starts/stops a recording, it doesn't switch back. Our firmware (1.6) also doesn't switch back by itself: restart the arm without touching the button, or `ros2 service call /exit_teach_mode std_srvs/srv/Empty` (arm moves home and may drop, hold it). |
| All joints `voltage_too_low` | Power cable not plugged in properly. Plug it in firmly, then `python3 tools/arm_check.py --reset`. |
| Driver dies with `Failed to get firmware version` | No CAN data: check power and CAN wires, `piper_can`, `candump can0` must show data. |
| `candump can0` → `No such device` | USB-CAN adapter not detected: replug it (other port), check `lsusb`; restart the laptop if needed. |
| Topics are listed but `ros2 topic echo`/`hz` get nothing (even `talker`/`listener` fail) | Close all ROS programs, `ros2 daemon stop`, `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`, use the same shell (bash) in all terminals. |
| MoveIt error `-4` / `start point deviates from current robot state` | The real arm was still moving. Increase `SETTLE` in the script. |
| Gripper stops responding after closing on an object | Overcurrent: `python3 tools/gripper_reset.py`; set `CLOSED` larger. |
| Joint 6 shows `stall` / `collision` / `overcurrent`, arm says `not enabled, cannot control` | Hold the gripper, `python3 tools/arm_check.py --reset`. Common causes: object not parallel/centred when gripping, joint 6 driven to the end of its range. Afterwards check that joint 6 is still aligned (gripper straight at 0 rad). |
| Gripper visibly turned although joint 6 reads 0 | Joint 6 zero point shifted (happens after stalls). Recalibrate with `tools/set_joint_zero.py 6` (with approval), then `tools/j6_range_test.py`. |
| `Straight line only possible for X %` at the object | Fingers or object would hit the board/object: check `DOWN` (measure the real fingertip height) and that the object is where `ROD_X, ROD_Y` say. |
| Object turns in the gripper when lifted | `CLOSED` too wide: measure the object's thickness precisely (calipers) and set `ROD_THICK`; `CLOSED` is calculated 4 mm below it. Raising `gripper_default_effort` did not noticeably change the force. |

## Recovering a stuck real arm (MoveIt launch running)

1. **Hold the object**, then in RViz → MotionPlanning → Planning: Planning Group `gripper`, Goal State `gripper_open`, **Plan**, **Execute**. Take the object out.
2. `python3 tools/arm_check.py` (and `--reset` if a joint shows errors).
3. Restart `piper_real_moveit` (clears leftover objects in MoveIt; the arm does not move).
4. RViz: Planning Group `arm`, Goal State `home`, **Plan**, check the preview, **Execute**.

## Known limitations of our arm

- **Wrist bend (joint 5, ±70°):** with the gripper pointing straight down, joint 5 is already at ~69°. A held object therefore cannot be tilted from that pose; `rod_tilt` turns the gripper forward first and tilts with joint 6. For the same reason the tilted object can only be pushed ~8 cm along its axis (`rod_insert`).
- **Joint 6:** the weakest joint. Stalls can shift its zero point; when it is out of calibration, its real range no longer matches the model (a +45° tilt ran into the end of the range). Keep a witness mark across joint 6, check it after failed runs, and use `TILT_DEG = -45` (keeps joint 6 far from the end of its range).
- **Long objects:** grip them at their balance point; rolling an off-centre object back up loads joint 6.

## Safety notes

- **Gripper:** never close to 0 m with an object inside (overcurrent shutdown). Set `CLOSED` to the object width minus a few mm.
- **Object placement:** all scripts except `camera_pick` go to fixed positions and don't detect the object. Mark the pick spot on the board and centre the object on it, otherwise the fingers can hit it.
- **Long objects:** clear the swing area before the arm turns to the drop spot or tilts; place them exactly parallel and centred on the mark.
- **`rod_insert`:** the object is dropped beyond the table edge: keep the cushion in place and nobody next to the table on the arm's right side.
- Always test new code in **simulation first**, then on the real arm at low speed with `piper_stop` ready.

More details, results and failure cases: [`docs/test_log.md`](docs/test_log.md).
