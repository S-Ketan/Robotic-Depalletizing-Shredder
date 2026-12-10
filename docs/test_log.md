# Test Log – PiPER Shredder Project

Applied Robotics, WS 2026/27 · AgileX PiPER with AgileX gripper

**Legend:** `[SIM]` simulation · `[REAL]` real arm
**Status:** ✅ worked · ⚠️ partly · ❌ failed · ⏳ not tested yet

---

## Environment

| Item | Version / setting |
|---|---|
| OS | Ubuntu 22.04.5 LTS |
| ROS | ROS 2 Humble (`ros-humble-desktop`) |
| Motion planning | MoveIt 2 (`ros-humble-moveit`) |
| Arm driver | `agx_arm_ros`, `ros2` branch |
| Arm SDK | `pyAgxArm` |
| Arm firmware | S-V1.6-5 (older than 1.8.5: teaching mode is not left automatically) |
| Own code | `pick_place` package: `play.py`, `sequence.py`, `sequence_moveit.py`, `rod_pick.py`, `rod_tilt.py`, `rod_insert.py`; `object_detection` package: `tag_detector.py`, `camera_pick.py`, `camera_insert.py`, `make_tags.py`; tools: `arm_check.py`, `gripper_reset.py`, `set_joint_zero.py`, `j6_range_test.py` |
| Camera | Intel RealSense D435, USB 3, colour 1280×720 @ 15 fps (`realsense2_camera`), tags via OpenCV aruco (tag36h11) |
| Real-arm connection | USB-CAN adapter (Geschwister Schneider / gs_usb), `can0`, 1 Mbit/s |
| Real-arm speed | `speed_percent = 20` (driver), `SPEED = 0.1` and `SETTLE` pause (MoveIt script) |

---

## Setup – known issues (for all team members)

Common problems when installing or starting the software. Not test sessions, just a checklist.

| Problem | Cause | Fix |
|---|---|---|
| `dpkg returned an error code (1)` when installing MoveIt | `sudo apt install ros-humble-moveit*` (wildcard) also pulls debug and conflicting packages | install only `ros-humble-moveit`; repair with `sudo dpkg --configure -a` |
| `ModuleNotFoundError: No module named 'catkin_pkg'` during `colcon build` | Anaconda's Python is used instead of the system Python | `conda config --set auto_activate_base false`, open a new terminal, clean rebuild |
| MoveIt crashes or reads numbers wrong | German number format (`0,5` instead of `0.5`) | `export LC_NUMERIC=en_US.UTF-8` (add to `~/.bashrc`) |
| `Package 'pick_place' not found` | workspace not sourced, or package not in `~/ros2_ws/src` | `source ~/ros2_ws/install/setup.bash`; check the package location |
| `PackageNotFoundError: No package metadata was found` | stale build files | `rm -rf build/pick_place install/pick_place`, rebuild, source |
| Script runs but the arm in RViz doesn't move | joint sliders (`control:=true`) or MoveIt send their own poses | use `display.launch.py ... control:=false` for `play`/`sequence`; MoveIt launch only for `sequence_moveit` |
| `ros2 node list` shows the driver, but `ros2 topic echo`/`hz` receive nothing (even talker/listener fail) | ROS programs can't exchange data: leftover shared-memory files after crashes, or terminals with different shells/settings | close all ROS programs, `ros2 daemon stop`, `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`, use the same shell (bash) in all terminals |

---

## Session 1 – 11.11.2026 – [SIM] Pick-and-place poses and MoveIt straight-line version

### Setup
- Simulation: `display.launch.py` (`play`, `sequence`), MoveIt `demo.launch.py` (`sequence_moveit`)

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | Find ABOVE_PICK with `play` | gripper pointing down, ~10 cm above table | ✅ | `[0, 1.60, -1.20, 0, 1.20, 0]` → gripper_base x = 29.8 cm, z = 25.3 cm, ~3° from vertical |
| 2 | Find AT_PICK (straight below) | same x, lower z, gripper vertical | ⚠️ → ✅ | first try `[0, 1.70, -1.00, 0, 0.82, 0]` was tilted ~8° (x = 30.5, z = 17.7); corrected joint 5 to 0.95 → x = 29.3, z = 17.6 |
| 3 | Find ABOVE_DROP (joint 1 turned 90°) | same height, rotated to the left | ✅ | `[1.57, 1.60, -1.20, 0, 1.20, 0]` → x = 0, y = 29.8, z = 25.3 |
| 4 | `sequence` with own poses | full pick-and-place in RViz | ✅ | |
| 5 | `sequence_moveit`: MoveIt planning + Cartesian straight-line down/up (`DOWN = 0.075 m`) | gripper moves vertically at the object | ✅ | confirmed working 16.11.2026 |
| 6 | Table added as collision object | table visible, no paths through it | ✅ | |
| 7 | Collision check: `DOWN = 0.20 m` (into the table) | MoveIt refuses ("Straight line only possible for X %") | ⏳ | not tested yet |

### Learnings
- Coordinates: x forward, y left, z up, measured from the bottom centre of the arm base (table height).
- The shown point is `gripper_base`. The fingertips are ~14 cm further out, so z must stay above ~15 cm when pointing down.
- Joint 5 limit is ±1.22 rad. ABOVE_PICK uses 1.20, very close to the limit.
- Joint-space moves give a curved gripper path. MoveIt Cartesian moves give straight lines (professor's recommendation).
- In the MoveIt simulation, joint states are on `/control/joint_states`.

---

## Session 2 – 16.11.2026 – [REAL] First real-arm session

### Setup
- Driver: `start_single_agx_arm_rviz.launch.py`, `speed_percent = 20`
- Test object: the (empty) camera box provided for the later camera integration

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | CAN activation + driver start | joint feedback on `/feedback/joint_states` | ✅ | |
| 2 | Move with `play` | joints move | ❌ | arm in teaching mode (P1) |
| 3 | Enable arm | `success=True` | ✅ | |
| 4 | Single joint move via `/control/move_j` (joint 1 = 0.2 rad) | base turns ~11° | ✅ | first real movement |
| 5 | Move back (joint 1 = 0, all joints 0) | base turns back | ❌ | joint 6 could not reach 0 (P3); `--once` message also unreliable (P2) |
| 6 | Gripper open/close | gripper moves | ✅ | |
| 7 | Close gripper to 0 m with object inside | object gripped | ❌ | gripper overcurrent (P4) |
| 8 | `sequence` without object (joint 6 = 0.63) | full sequence | ✅ | |
| 9 | `sequence` with object (empty camera box), 3 runs | object picked and dropped | ⚠️ | 2/3 successful; in 1 run the box was not placed in the middle and a finger hit it (P7) |
| 10 | `sequence_moveit` on real arm | full sequence | ❌ | not run this day because of the joint 6 fault (P3); done successfully in Session 3 |

### Problems
**P1 – Arm ignored all movement commands**
- Symptom: `play` and driver connected (checked with `ros2 topic info /control/joint_states -v`), arm enabled, no movement
- Diagnosis: `/feedback/arm_status` showed `ctrl_mode: 2` = teaching mode
- Fix: restart arm, teach-button light off → `ctrl_mode: 1` (CAN control)

**P2 – `ros2 topic pub --once` command sometimes lost**
- Cause: message sent before the driver had discovered the publisher
- Fix: `ros2 topic pub -t 5 -r 10 ...` (send several times)

**P3 – Joint 6 fault (gone on 23.11.2026, see Session 3)**
- Symptoms:
  - joint 6 could not reach 0 rad; target "all zeros" never reached (`motion_status: 1`), and further commands were then ignored
  - by hand: hard stop at ~0.52 rad, later ~0.44 rad; "gripper straight" reads ~0.63 rad
  - effort stuck at ~−8.8 even with the joint disabled; reported temperature stuck at 53–54 °C while the joint was physically cool (others 29–41 °C)
  - enabling the arm repeatedly failed (`Failed to enable Agx_arm`)
  - joint 6 drifted back toward its stop between runs (0.74 → 0.45 rad)
  - per-joint status (`tools/arm_check.py`): `driver_overcurrent`, `driver_error_status`, `stall_status`, later also `collision_status`
  - fault persists after controller reset and after a full power cycle (motor at 36–37 °C); joints 1–5 normal
- Workarounds in code: joint 6 kept ≥ 0.6 rad (`play.py`, `sequence.py`); MoveIt path constraint keeps joint 6 in [0.6, 2.97] rad (`sequence_moveit.py`)
- Action: reported to lab staff; no repair was done
- Outcome (Session 3): the joint 6 errors were gone by themselves at the next session; the zero offset was then fixed by recalibration, full range verified, workarounds removed

**P4 – Gripper stopped responding**
- Symptom: after closing to 0 m on an object, no reaction to commands
- Diagnosis: `/feedback/gripper_status`: `driver_overcurrent: true`, `driver_error_status: true`, `driver_enable_status: false`
- Fix: `tools/gripper_reset.py` (reset + open)
- Prevention: `CLOSED` = object width minus a few mm (now 0.025 m)

**P5 – CAN adapter not detected after replugging**
- Symptom: `candump can0` → `No such device`; `lsusb` showed only the root hubs
- Fix: laptop restart; adapter then detected again (`Geschwister Schneider CAN adapter`), `can_activate.sh`

**P6 – Driver crashed on start**
- Messages: `Timed out waiting for low-speed feedback`, `Failed to auto-enable the arm`, `Failed to get firmware version`, process died
- Cause: no CAN data from the arm (adapter not detected / CAN not activated after power cycle)
- Fix: see P5, then `can_activate.sh` → `candump can0` shows data → start driver

**P7 – Finger hit the object (one run)**
- Symptom: the gripper came down on the edge of the camera box and pushed a hole into the cardboard
- Cause: box not placed in the middle under the gripper. The script goes to a fixed position and does not detect where the object is.
- Prevention: mark the pick position on the board (tape) and centre the object on the mark before each run

### Code changes from this session
- `play.py`: starts from the real arm's current position, sends nothing until the first command, joint 6 limited to ≥ 0.6 rad, `home` sends joint 6 to 0.63
- `sequence.py`: joint 6 = 0.63 in all poses, `CLOSED = 0.025`, starts from the real arm's position, slower moves
- `sequence_moveit.py`: joint 6 = 0.63, joint 6 path constraint, `CLOSED = 0.025`, `SPEED = 0.1`, gripper step only warns if the exact width isn't reached
- New tools: `tools/arm_check.py` (per-joint status, `--reset`), `tools/gripper_reset.py`

### Learnings
- Check `/feedback/arm_status` first: `ctrl_mode` must be 1, `arm_status` 0, `motion_status` 0.
- Start-up order: power on → `can_activate.sh` → `candump can0` shows data → driver → `arm_check.py` → scripts.
- A joint that can't reach its target blocks all further moves (`motion_status: 1`).
- Scripts must start from the real arm's current position, never from assumed zeros.
- Never close the gripper to 0 m with an object inside.
- Without object detection, placement accuracy decides success: a few cm off and the fingers hit the object. A mark on the board helps; a camera would remove this limitation (later extension).

### Sim vs. real
| Aspect | Simulation | Real arm |
|---|---|---|
| Joint 6 range | reaches 0 rad | hard stop at ~0.44–0.52 rad |
| "Gripper straight" | joint 6 = 0 | joint 6 ≈ 0.63 rad |
| Gripper closing on object | no contact model, always reaches target | stalls → overcurrent at 0 m |
| Fingertip height at AT_PICK | ~4 cm above table | ~4 cm above table (measured 23.11.2026) |

### Next steps
- Check joint 6 at the next session
- Real arm: `sequence_moveit` (straight-line moves), 3 successful pick-and-place runs in a row
- Measure fingertip heights on the real table and adjust poses
- Phase 3: elongated objects / rod, grip points, 45° tilt (prepare in simulation)

---

## Session 3 – 23.11.2026 – [REAL] Joint 6 recalibration, first MoveIt runs on the real arm

### Setup
- Professor present for the joint 6 check
- Driver: `start_single_agx_arm_rviz.launch.py` (`play`), `start_single_agx_arm_moveit.launch.py` (`sequence_moveit`), `speed_percent = 20`
- Arm firmware: S-V1.6-5
- Test object for `sequence_moveit`: the (empty) camera box provided for the later camera integration

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | Enable arm after start | `success=True` | ❌ → ✅ | arm in teaching mode again (P1) |
| 2 | Joint status after leaving teaching mode | all joints `problems=none` | ❌ → ✅ | all joints `voltage_too_low` (P2) |
| 3 | First moves with `play` | joints respond | ⚠️ | worked at first; stopped again when joint 6 was moved (P3) |
| 4 | Joint 6 zero-point check | gripper straight = 0 rad | ❌ → ✅ | professor noticed joint 6 not aligned at 0 → recalibrated (P3) |
| 5 | Joint 6 range test (`j6_range_test.py`): +0.3 / −0.3 / 0 rad | all targets reached, no errors | ✅ | +0.300 / −0.300 / 0.000 rad, `problems: none` |
| 6 | Remove joint 6 workarounds from all scripts | "straight" = 0, full range | ✅ | see code changes |
| 7 | Feedback topics (`/feedback/joint_states`) | data at ~200 Hz | ❌ → ✅ | no data in any terminal (P4) |
| 8 | Small moves with `play`, incl. joint 6 and gripper | all respond | ✅ | |
| 9 | `sequence_moveit` on real arm, first run | full sequence | ❌ | MoveIt error −4 at "Straight down" (P5) |
| 10 | `sequence_moveit` with `SETTLE` pause, no object | full sequence | ✅ | first full MoveIt run on the real arm |
| 11 | `sequence_moveit` with object (empty camera box), 3 runs in a row | object picked and dropped each time | ✅ | 3/3 successful, video recorded (on a phone, not uploaded yet) |

**Milestone:** repeatable pick-and-place on the real arm with MoveIt straight-line moves (Phase 2 done).

### Problems
**P1 – Teaching mode again (`ctrl_mode: 2`)**
- Symptom: `Failed to enable Agx_arm`
- Cause: teach button had been pressed. On the PiPER the button only starts/stops a teaching recording; it does **not** switch back to laptop control. With firmware older than 1.8.5 (ours: 1.6) the arm also does not switch back automatically.
- Fix: restart the arm without touching the teach button / `exit_teach_mode` service → `ctrl_mode: CAN_CTRL`

**P2 – All joints `voltage_too_low` + `driver_error_status`**
- Cause: motor power supply problem (all joints at once)
- Fix: the power cable was not plugged in properly → plugged in firmly, then error reset → all joints `problems=none`

**P3 – Joint 6 not at zero (follow-up of Session 2, P3)**
- Note: no repair had been done since Session 2; at the start of this session joint 6 showed no errors anymore
- Symptom: arm worked at first, but stopped again when joint 6 was controlled
- Diagnosis: professor noticed that joint 6 was not aligned at 0 (gripper "straight" read ~0.63 rad instead of 0)
- Fix: joint 6 zero point recalibrated (`tools/set_joint_zero.py 6`, gripper held in its zero position, then `calibrate_joint`)
- Check: gripper straight now reads 0.0 rad; range test ±0.3 rad without errors (test 5)

**P4 – No data on any ROS topic**
- Symptom: `ros2 node list` showed the driver, but `ros2 topic echo` / `hz` received nothing; even `talker`/`listener` failed
- Cause: ROS communication between terminals broken (leftover shared-memory files after crashes and/or different shell settings)
- Fix: cleanup of the ROS communication (`ros2 daemon stop`, removing leftover `/dev/shm/fastrtps_*` files, same shell in all terminals; see setup table). Which of these steps solved it was not recorded.

**P5 – MoveIt error −4 (`CONTROL_FAILED`) at "Straight down"**
- Log: `Invalid Trajectory: start point deviates from current robot state more than 0.01 – joint2 expected 1.48878, current 1.50531`
- Cause: ROS reported "Above object" as finished while the real arm (limited to 20 % firmware speed) was still moving; the next straight-line move started from a position the arm had not reached yet
- Fix: `SETTLE` pause after every step in `sequence_moveit.py`: 3.0 s worked, reduced to 1.5 s (tested, works); 1.5 s felt too slow, so the repo now has 1.0 s (**not tested yet**)
- Possible improvement: higher `speed_percent` so the firmware keeps up with MoveIt, or wait until the joints have stopped instead of a fixed pause

### Code changes from this session
- Joint 6 workarounds removed: `play.py` (`J6_STRAIGHT = 0.0`, full joint 6 range), `sequence.py` and `sequence_moveit.py` (joint 6 = 0 in all poses), joint 6 path constraint switched off (`protect_j6=False`)
- `sequence_moveit.py`: `SETTLE` pause after each step (1.5 s tested; repo currently 1.0 s, untested)
- New tools: `tools/set_joint_zero.py` (joint zero calibration), `tools/j6_range_test.py`
- New script (not tested yet): `rod_pick.py` for Phase 3 – picks an elongated object lying sideways, gripper turned 90° (joint 6 = 1.57), object attached in MoveIt while carried

### Learnings
- After every start: check `ctrl_mode` (must be 1, not 2) and `python3 tools/arm_check.py` (all joints `problems=none`).
- All joints reporting the same error at once points to a common cause (power supply), not to the joints.
- A wrong joint zero point makes the real arm and the model disagree; compare RViz with the real arm to spot it.
- On the real arm, wait until a move has finished before planning the next one (`SETTLE`).
- If ROS topics show up but deliver no data, test with `talker`/`listener` first: that separates ROS problems from arm problems.

### Sim vs. real
| Aspect | Simulation | Real arm |
|---|---|---|
| Joint 6 | 0 = gripper straight | 0 = gripper straight (after recalibration) |
| Move timing | arm is always exactly on time | arm lags behind MoveIt's timing → `SETTLE` pause needed |
| Gripper position at bottom of "Straight down" | fingertips ~4 cm above table, ~30.6 cm in front of the base centre | fingertips ~4 cm above table, ~33 cm from the back of the base (measured) |

### Next steps
- Stand-in for the rod: aluminium spirit level; measure length, height, thickness, weight
- Then `rod_pick.py` on the real arm: grip in the middle, not on the bubble windows; clear the swing area
- Clarify real rod and shredder opening dimensions; build an opening mock-up (Phase 4)
- Start the paper outline (writing starts KW 50)

---

## Session 4 – 24.11.2026 – [SIM] Phase 3: elongated object (simulation only)

### Setup
- Simulation: MoveIt `demo.launch.py` (`piper_moveit`) + `ros2 run pick_place rod_pick`
- Only tested in simulation; not yet run on the real arm

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | Rod added to MoveIt, lying sideways in front of the arm | rod visible on the table | ✅ | |
| 2 | Gripper turned 90° (joint 6 = 1.57) above the rod | fingers on both sides of the rod | ✅ | fingers close across the rod |
| 3 | Straight down, attach rod in MoveIt, grasp | rod moves with the gripper | ✅ | |
| 4 | Carry to drop spot, lower, release, detach, home | rod stays at drop spot, "Done!" | ✅ | full `rod_pick` sequence works in simulation |

### Learnings
- With joint 6 = 0 the fingers close along y; with joint 6 = 1.57 they close along x (across a rod lying along y).
- Attaching the object in MoveIt makes MoveIt check the carried object for collisions too, important for long objects and later for the opening.

### Next steps
- Real arm: test `sequence_moveit` with `SETTLE = 1.0` s
- Stand-in for the rod on the real arm: aluminium spirit level; measure length, height, thickness, weight and set them in `rod_pick.py`
- `rod_pick.py` on the real arm: grip in the middle, not on the bubble windows; clear the swing area
- Clarify real rod and shredder opening dimensions; build an opening mock-up (Phase 4)
- Start the paper outline (writing starts KW 50)

---

## Session 5 – 26.11.2026 – [SIM][REAL] Phase 3 on the real arm, Phase 4: 45° tilt

### Setup
- Object: aluminium spirit level, 41 × 5 × 2.5 cm (length × height × thickness), standing on its narrow edge, lying left–right in front of the arm, centred on the pick mark
- Modelled in MoveIt as a box (`SHAPE = 'box'` in `rod_pick.py`)
- Simulation: `piper_moveit`; real arm: `piper_real_moveit` (`speed_percent = 20`)
- Scripts: `rod_pick.py`, new `rod_tilt.py`

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | `rod_pick` in simulation with the box model | full sequence | ❌ → ✅ | `NameError: ROD_DIAMETER` (P1) |
| 2 | `rod_pick` on the real arm with the spirit level | level picked, carried and put down | ✅ | Phase 3 on real hardware |
| 3 | Reachability of a 45° tilt (arm model, offline calculation) | find a reachable way to tilt the object | ✅ | tilting with the gripper pointing down is not reachable; gripper forward + joint 6 roll works (see Learnings) |
| 4 | `rod_tilt` in simulation | pick, tilt 45°, put back, "Done!" | ❌ → ✅ | stopped at "Putting it down" (78 %) (P2) |
| 5 | `rod_tilt` on the real arm, first runs | full sequence | ⚠️ | tilt worked, "Putting it down" stopped at 78 % (P3) |
| 6 | `rod_tilt` on the real arm | grasp the level | ❌ | joint 6 stall/collision while grasping (P4) |
| 7 | `rod_tilt` on the real arm | tilt back up | ❌ | joint 6 stall when tilting back up, also with an empty gripper; smaller angles worked (P5) |
| 8 | Picking and putting down | fingers stop above the board | ❌ | fingers touched the board (P6) |
| 9 | Joint 6 alignment after the failed runs | gripper straight at 0 rad | ❌ → ✅ | zero point had shifted again → recalibrated (P7) |
| 10 | `rod_tilt` on the real arm, after the fixes | pick, tilt 45°, hold, tilt back, put back | ✅ | full run successful with `TILT_DEG = −45`; video recorded (on a phone, not uploaded yet) |

**Milestone:** the elongated object (spirit level) is picked, tilted by 45° around its middle and put back on the real arm (Phase 4 tilt motion done).

### Problems
**P1 – `NameError: name 'ROD_DIAMETER' is not defined`**
- Cause: object variables switched to the box (spirit level) while `add_rod` still built a cylinder; `ROD_X, ROD_Y` were commented out as well
- Fix: one `SHAPE = 'box' / 'rod'` switch at the top of `rod_pick.py`; geometry and `CLOSED`/`DOWN` follow automatically

**P2 – "Putting it down" stopped at 78 % (simulation)**
- Cause: the object was attached by name only; MoveIt kept a copy on the table, and the closed fingers ran into it on the way back down
- Fix: attaching now removes the object from the world and attaches a full copy to the gripper

**P3 – "Putting it down" stopped at 78 % (real arm)**
- Cause: the object was attached at its assumed table position; MoveIt stores it relative to where it believes the gripper is, and the real arm was still moving (lagging behind MoveIt), so the object was attached ~2 cm too low
- Fix: the object is attached in the gripper's own frame (centred between the fingertips, `FINGERTIP = 0.138 m`), independent of timing; `SETTLE` back to 1.5 s

**P4 – Joint 6 stall/collision while grasping**
- Status: joint 6 `collision_status`, `stall_status`, `driver_overcurrent`, disabled; arm then refused commands ("Agx_arm is not enabled, cannot control")
- Cause: when the fingers close on a long object that is not exactly parallel/centred, they have to turn it on the board, which twists joint 6
- Fix: `python3 tools/arm_check.py --reset`; place the level exactly parallel and centred; squeeze less (`CLOSED = thickness − 2 mm`)

**P5 – Joint 6 stall when tilting back up (also with an empty gripper)**
- Observation: smaller tilt angles worked; 45° failed even without the level
- Cause: joint 6 was out of calibration again (P7). With the gripper turned 90° for the pick, +45° drives joint 6 to ~2.36 rad, and with the shifted zero point that ran into the end of its range
- Fix: tilt in the other direction: `TILT_DEG = −45` (joint 6 goes to ~0.79 rad, far from the end of its range); used in the successful run
- To do: measure joint 6's real upper limit in small steps now that it is recalibrated

**P6 – Fingers touched the board when picking / putting down**
- `DOWN` in `rod_pick.py` is calculated from a fingertip height of 11.5 cm at ABOVE_PICK (`0.115`). This value matches the measurement from Session 3 (fingertips ~4 cm above the board after moving 7.5 cm down: 4 + 7.5 = 11.5 cm)
- The touching happened during the runs in which joint 6 was out of calibration; the final run after recalibration worked
- To do: check the fingertip height again with the gripper turned 90° (joint 6 = 1.57) and adjust the `0.115` if needed

**P7 – Joint 6 zero point shifted again**
- Symptom: joint 6 read 0 rad, but the gripper was visibly turned to the left; gripper firmly mounted (no play on the flange)
- Cause (suspected): repeated joint 6 stalls (P4, P5) shift its zero point
- Fix: recalibrated with `tools/set_joint_zero.py 6`, checked with `tools/j6_range_test.py`
- Prevention: witness mark across joint 6; avoid stalls; tell the professor if it keeps drifting without stalls

### Code changes
- `rod_pick.py`: `SHAPE` switch (box / rod), shared `ROD_X, ROD_Y`; object attached in the gripper's frame (`make_held_rod`, `FINGERTIP`)
- New `rod_tilt.py` (reuses `rod_pick.py`): pick → turn gripper forward (`FORWARD` pose, object middle 25 cm above the board) → roll joint 6 by `TILT_DEG` → hold → back → put down

### Learnings
- With the gripper pointing down, joint 5 is already at ~69° of its 70° limit, so the PiPER cannot tilt a held object from that pose (only "near end down" is reachable). Turning the gripper forward first and rolling with joint 6 tilts the object exactly around its middle.
- A tilt in which joint 6 has to lift the object works against gravity; grip long objects at their balance point.
- Joint 6 is the weak point of our arm: stalls can shift its zero point. Check the alignment after every failed run.
- The attached object's position must not depend on where the arm is at that moment; define it in the gripper frame.
- Simulation first: the attach bug (P2) showed up in simulation; testing there before the real arm saves recovery work.
- Recovering a stuck real arm: open the gripper via RViz (`gripper` → `gripper_open`), `arm_check.py --reset`, restart the MoveIt launch, then `arm` → `home`.

### Sim vs. real
| Aspect | Simulation | Real arm |
|---|---|---|
| Joint 6 range | ±2.97 rad (model) | +45° tilt (→ ~2.36 rad) ran into the end of the range while joint 6 was out of calibration; −45° works |
| Attaching the object | arm is exactly on time | arm lags → attach in gripper frame |
| Fingertip height at ABOVE_PICK | 11.5 cm (model) | ~11.5 cm (Session 3 measurement); fingers touched the board while joint 6 was out of calibration |
| Tilt back up | always works | joint 6 stalled at 45° |

### Next steps
- Measure joint 6's real upper limit; put a witness mark on joint 6
- Upload the videos (shared folder or repo link) for the final video and the paper
- Real rod and shredder opening: ask the professor for dimensions and the rod's weight; build an opening mock-up
- Phase 5: move the tilted object along its axis into the opening (simulation first)
- Camera (Intel RealSense): ask the professor whether it is expected or a bonus; if a teammate takes it on: time-boxed, checkpoint KW 51 (ArUco marker detection publishing `/object_pose`)
- Paper outline (writing starts KW 50); video of the tilt

---

## Session 6 – 30.11.2026 – [SIM][CAMERA] Camera + AprilTags, camera-guided pick (home setup, no real arm)

### Setup
- Camera: Intel RealSense D435 (FW 5.17.3.10), `ros-humble-realsense2-camera`; only USB 2 available (cable) → 640×480 @ 15 fps
- Tags: `tag36h11`, board B = 2×2 tags (IDs 0–3, 60 mm, 20 mm gap) printed as one piece; tag A = ID 10, 40 mm
- Home mock-up of the arm: chips can = arm base, pen on top = arm x direction; board B at x 22.0 cm, y −11.5 cm from the can's centre
- Camera held by hand (tests 3–6); simulated arm: `piper_moveit`
- New package `object_detection` (`tag_detector`, `camera_pick`, `make_tags`)

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | Detector on computer-generated images (60 random object poses) | object found, error < 1 cm | ⚠️ → ✅ | first version up to 1.9 cm off; with tag A intersected at its known height: max 4.8 mm / 1.5° (640×480), max 1.5 mm / 1.1° (1280×720) |
| 2 | Detection rate of a 40 mm tag A at ~1 m (generated images) | > 95 % of frames | ⚠️ | 92 % at 640×480; 50 mm tag or 1280×720 ≈ 100 % |
| 3 | Real camera, object measured with a ruler | camera ≈ ruler | ✅ | camera x 37.4 / y 8.7 cm, ruler 37 / 9 cm; 34 stable readings within ~1 mm although the camera was hand-held |
| 4 | `camera_pick` (sim arm + generated camera images): (34, 6) cm 20°, (39, −9) cm −35°, (24, 12) cm 60° | arm above object, fingers across it | ✅ | 0 mm / ≤ 0.1° (sim); pick + point modes both "Done" |
| 5 | `camera_pick` with the real camera, object turned 80° (along the pen) | refuse | ✅ | joint 6 would need 0.40 rad (< 0.6) → refused before moving |
| 6 | `camera_pick --mode point` with the real camera, object at (37.6, 8.5) cm, 50° | sim arm points at the object | ✅ | "Done" |

### Problems
**P1 – Straight-line move to the object stopped at 50 %**
- Cause: with the gripper pointing down at the `ABOVE_PICK` height, joint 5 reaches its ±70° limit beyond ~32 cm from the base (IK check: reachable up to 32 cm at tcp z 25.7 cm, up to 44 cm at grasp height)
- Fix: `camera_pick` first goes down to 1.5 cm above the object's top, then moves sideways → reach ~40 cm

**P2 – Tag A sometimes not detected**
- Cause: at 640×480 (USB 2) a 40 mm tag ~1 m away is only ~25 px wide
- Fix/workaround: `/object_pose` uses the median of 5 frames and tolerates short gaps; better: USB 3 cable or a 50 mm tag A

### Learnings
- Measuring one reference board once is enough; the camera position never has to be measured, and a moved camera does not matter.
- A small tag's distance is the weakest part of its pose; intersecting its corners with the known height plane is much more accurate.
- Objects must lie roughly across the arm's x direction (±55°) because of joint 6's hard stop.

### Next steps
- USB 3 cable for the D435; then `profile:=1280,720,15`
- Lab: place board B, measure its centre from the arm base, update `config/tags_layout.yaml`
- Decide where tag A sits on the spirit level so the card is not where the fingers close (probably off-centre + offset in the code)
- First real-arm test: `camera_pick` in point mode, 20 % speed, `piper_stop` ready; check by eye that the fingers are across the object

---

## Session 7 – 30.11.2026 – [SIM][REAL] Firm grip, Phase 4+5: insertion into the shredder opening

### Setup
- Object: aluminium spirit level, re-measured: **40 × 4.7 × 2.0 cm** (length × height × thickness) → `CLOSED = 1.6 cm`
- Shredder set-up (our choice, the professor left it open): the arm stands on the table with the **table edge on its right side, 25 cm from the base centre**. The shredder is imaginary: its opening is just beyond the edge, 9 cm above the table top. The level is released there and falls onto a **cushion on the floor**.
- Simulation: `piper_moveit`; real arm: `piper_real_moveit` (`speed_percent = 20`)
- Scripts: `rod_pick.py`, `rod_tilt.py`, new `rod_insert.py` with default values (`EDGE_Y = 0.25`, `PUSH = 0.07`, `OPENING_Z = 0.09`, `OPENING_SIZE = 0.10`), `TILT_DEG = −45`

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | `rod_pick` on the real arm: level held firmly when lifted | level stays upright in the gripper | ❌ → ✅ | level turned in the gripper when lifted (P1) |
| 2 | Grip lower on the level (`GRIP_FRACTION`) | straight up after grasping | ❌ → ✅ | "Straight up" stopped at 0 % (P2) |
| 3 | Stronger gripper (`gripper_default_effort:=3.0`) | higher gripping force | ⚠️ | parameter confirmed with `ros2 param get` (3.0), but measured force stayed ~0.7 (P1) |
| 4 | Reachability of the insertion (arm model, offline calculation) | push the tilted level along its axis | ✅ | up to ~8 cm reachable, then joint 5 reaches its limit; lowering the forward pose instead is not reachable (see Learnings) |
| 5 | `rod_insert` in simulation | pick, turn to the edge, tilt, insert, release, "Done!" | ✅ | level passes through the opening frame shown in RViz |
| 6 | `rod_insert` on the real arm, 6 runs in a row | level inserted and dropped onto the cushion each time | ✅ | 6/6 successful; video recorded (on a phone, not uploaded yet) |

**Milestone:** the full task works on the real arm: pick the elongated object, tilt it 45°, guide it into the (imaginary) shredder opening and release it (Phases 4 and 5 done, ~5 weeks ahead of plan).

### Problems
**P1 – Level turned in the gripper when lifted**
- Observation: the level was picked up but rotated between the fingers; `/feedback/gripper_status` showed width 2.51 cm and force ~0.7–0.8 when closed
- Tried: gripping lower on the level (P2), `gripper_default_effort:=3.0` on the driver launch (accepted, but the measured force did not change noticeably)
- Cause: the object dimensions in `rod_pick.py` were slightly too large (41 × 5 × 2.5 cm), so `CLOSED` was too wide and the fingers barely squeezed
- Fix: re-measured the level precisely (40 × 4.7 × 2.0 cm) → `CLOSED = 1.6 cm`; the grip is firm now

**P2 – "Straight up" stopped at 0 % after gripping lower**
- Cause: the object held in MoveIt was always placed as if it was gripped at its middle; with a lower grip the model object reached into the board
- Fix: new settings `GRIP_FRACTION` / `GRIP_HEIGHT` in `rod_pick.py`; `DOWN` and the held object's position are calculated from them (`box`: fingertips end at 30 % of the height)

### Code changes
- `rod_pick.py`: `GRIP_FRACTION`, `GRIP_HEIGHT`; `DOWN` and the held object's offset depend on the grip height; new object dimensions
- New `rod_insert.py` (reuses `rod_pick.py` and `rod_tilt.py`): pick → gripper forward → joint 1 turns −90° (level beyond the table edge) → tilt −45° → push `PUSH` along the level's axis, low end first → open the gripper → remove the object from MoveIt → pull out along the same line → home. The table edge and a thin frame around the opening are added to MoveIt; the opening position is calculated from the settings.

### Learnings
- Gripping force comes mostly from how far `CLOSED` is below the real thickness; measure the object precisely (calipers) rather than raising the effort parameter.
- Pushing the tilted object along its own axis makes it pass the opening at one fixed point, like a letter into a letterbox, so the opening can be narrow.
- With the gripper pointing forward, joint 5 limits the push to ~8 cm (we use 7 cm). Lowering the whole forward pose to go deeper is not reachable; the opening height is chosen to fit the arm instead.
- Turning with joint 1 does not change reachability, so the insertion can be placed anywhere around the arm (here: beyond the table edge on the right).

### Sim vs. real
| Aspect | Simulation | Real arm |
|---|---|---|
| Gripping | no friction model, object never slips | object turns in the gripper unless `CLOSED` is clearly below the real thickness |
| Release | object removed from MoveIt | level drops cleanly onto the cushion (6/6) |

### Next steps
- Repeat `rod_insert` to ~10 runs for a success rate; check joint 6 alignment every few runs
- Placement tolerance test: shift/turn the level off the mark in small steps and note when the pick fails (argument for the camera)
- Make the object position a run-time input (`x`, `y`, rotation) so a camera can supply it later
- Camera: agree the interface with the teammate (`/object_pose`, `geometry_msgs/PoseStamped`, frame `base_link`)
- Still open: measure joint 6's real upper limit, witness mark on joint 6, upload the videos
- Paper: add the insertion method and results

---

## Session 8 – 30.11.2026 – [SIM] Lab layout for the camera, camera-guided full task (`camera_insert`)

### Setup
- Real arm (earlier today): first camera test on the real arm – `camera_pick` point mode, USB 3, 1280×720, hand-held camera → arm pointed at the object ("Done!")
- Lab measurements: arm's board 60 × 35 × 2 cm (long side along x), base in its middle, table 72 cm high (the board may later stand on the floor)
- Goal: pick objects in front and to the left of the arm, on the board **or** on the table/floor around it, then insert them as `rod_insert`
- Simulation: `piper_moveit` + a fake camera stream (generated images of the planned layout) + `tag_detector`

### Tests
| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | Reach map (IK, gripper pointing down, self-collision on) at board height and 2 cm lower | reachable zone in front/left | ✅ | 12–43 cm on the board, 12–45 cm 2 cm lower (0–120°); right side limited by joint 1 (±150°) |
| 2 | Camera position search (D435 colour 69°×42°, 1280×720) | sees board B + pick zone, outside arm + rod swing | ✅ | front to left (0–90°) covered from x 85, y +30 cm, 65 cm high; 0–120° not (too flat) |
| 3 | Detector with two surfaces + grip offset (generated images, 10 frames each) | right surface, grip point < 5 mm | ✅ | rod on table front/left/front-left: max 1.4 mm / 0.4°; short object on the board: 0.4 mm |
| 4 | Rod across the board edge / pointing into the board corner | refused | ✅ | "lies across the board edge" / "too close to the board edge" |
| 5 | `camera_insert` – rod on the table in front (36, 8 cm), 10° | pick + tilt + insert + "Done!" | ✅ | |
| 6 | `camera_insert` – rod on the table left (10, 32 cm), lying front–back | same | ✅ | |
| 7 | `camera_pick --mode pick` – rod front-left (24, 27 cm), 48° | pick, put back | ❌ → ✅ | P1 |
| 8 | Object 42 cm away | refused (reach 20–40 cm) | ✅ | |

### Problems
**P1 – "Putting it back down" stopped at 90 %**
- Cause: with the real board/table in MoveIt, the held object's bottom touched the table model exactly (touching = collision)
- Fix: release 8 mm above the surface (`PUT_DOWN`, like `rod_pick`'s 1 cm)

**P2 – (real arm, Session 7) script hung at "Waiting for MoveIt"**
- Cause: move_group "failed to send response to /apply_planning_scene (timeout)"; the helper waits forever
- Fix: `camera_pick`/`camera_insert` give up after 90 s with a message (restart the script)

### Code changes
- `tag_detector`: tries both surface heights (board / table around it), checks tag, grip point and both ends lie on one surface ≥ 3 cm from the board edge; `/object_pose` = grip point (x, y), surface top (z), yaw; grip point shown in the window
- `tags_layout.yaml`: `height_above_surface`, `grip_offset` (tag 10 cm from the middle), `object_length`, `surfaces`; tag A 50 mm; board B planned at (20, −9) cm
- `camera_pick`: real board + lower table in MoveIt, heights from the surface, step lists reusable, MoveIt timeout
- New `camera_insert`: camera pick + `rod_insert`'s alignment, tilt and insertion (team code unchanged)
- `make_tags`: tag A 50 mm (+40 mm), placement instructions on page 2; layout drawing `docs/camera_layout.png`

### Next steps
- Lab: place board B at the front-right of the arm's board, measure it, enter it; print 50 mm tag A, stick it 10 cm from the level's middle
- Camera on a stand at the planned spot; check all tags are seen from there
- Real arm: `camera_pick` point → pick (spirit level on the table) → `camera_insert`
- Later: several objects (one tag A ID each), picked one after another

---

## Session 9 – 10.12.2026 – [REAL] Camera-guided full task in the lab: board-edge clearance, automatic mode

### Setup
- Real arm: `piper_real_moveit`; camera: RealSense D435, USB 3, colour 1280×720 @ 15 fps, `camera.launch.py` + `tag_detector`
- Board B on the arm's board at (20, −9) cm, yaw 0° (x arrow = arm forward); tag A (ID 10, 50 mm) on the spirit level, 10 cm from its middle
- Object: spirit level 40 × 4.7 × 2.0 cm, lying on the table around the arm's board (2 cm below the board top)
- Scripts: `camera_insert --once` (one object) and `camera_insert` (automatic mode: waits until a pickable object lies still for 2 s, warns 3 s, picks and inserts, repeats)
- Shredder set-up unchanged from Session 7 (`EDGE_Y = 0.25`, `PUSH = 0.07`, `OPENING_Z = 0.09`, `TILT_DEG = −45`)

### Tests
Positions are the grip point (middle of the level) from the camera, in cm from the base centre (x forward, y left). Rotation = tag A's x axis.

| # | Test | Expected | Result | Notes |
|---|------|----------|--------|-------|
| 1 | `camera_insert --once`, table in front (34.6, 9.8), 5° | full task, no contact with the board | ⚠️ | all steps completed ("Done!"), level inserted, but one gripper finger touched the arm's board edge while going down (P1) |
| 2 | Measure the arm's board edges from the base centre | real values for the config | ✅ | front edge 31 cm, left edge 18 cm (config had estimated ±30 / ±17.5 cm) |
| 3 | New finger clearance rule, offline check (6 cases, no arm motion) | positions where a finger comes within 1.5 cm of the board edge are refused | ✅ | position of #1: refused ("move about 3 cm further away"); front 37 cm: refused; front 38 cm: OK; left, lying front–back, 33 cm: OK; left 24 cm: refused; object on the board: OK |
| 4 | `camera_insert --once`, table left (5.0, 32.7), −88° (lying front–back) | full task, fingers clear of the board | ✅ | fingers clear of the board edge (calculated ~10 cm gap), level landed |
| 5 | `camera_insert --once`, table in front (38.3, 5.0), −1° | full task, fingers clear of the board | ✅ | rear finger clear of the board's front edge (calculated ~2.4 cm gap), level landed |
| 6 | `camera_insert` (automatic), table front-left (25.8, 26.9), 76° (~30° from "across the arm") | full task | ❌ | grasp OK, "Lifting" stopped at 0 % (P2); arm released the level and returned home with a recovery script |
| 7 | Same spot after the fix of P2 (25.8, 27.3), 75° | full task | ✅ | lift, tilt, insertion, release, home completed |
| 8 | Automatic mode, operator places the level at different spots one after another | each pickable object picked and inserted; not pickable spots: arm stays still | ✅ | counter reached **11 objects inserted** (including #7); the program did not stop on a failed step. Spots and landing were not recorded per object |

Gripper position before grasping (check step): 0.0–0.3 mm from the grip point, fingers 0.0–0.1° from "across the object" in all runs.

### Problems
**P1 – Gripper finger touched the arm's board edge (object on the table in front)**
- Observation: test 1, the finger on the board side touched the board edge while the gripper went down to the level on the table
- Cause: the gripper opened to 7 cm (`OPEN`) before going down, so the outer face of each finger was 6.1 cm from the grip point (3.5 cm half opening + 2.6 cm finger). With the grip point at 34.6 cm the finger reached back to ~28.5 cm, over the board (front edge at 31 cm). For an object on the lower surface the fingertips go below the board top. The existing edge rule only checked the object itself (3 cm margin), not the fingers
- Fix: open only 4.5 cm before going down (object thickness 2.0 cm + 1.25 cm each side) → outer finger face 4.85 cm from the grip point; new check: for an object on the lower surface, both finger outlines (2.6 × 5.6 cm each, from the gripper model) must stay ≥ 1.5 cm from the board edge, otherwise the arm does not move and the terminal says how far to move the object; board edges in `tags_layout.yaml` set to the measured values
- Result: tests 3–5

**P2 – "Lifting" stopped at 0 % after grasping (object turned ~30° from "across the arm")**
- Observation: test 6; MoveIt's `/check_state_validity` reported a contact *table ↔ held object, 5.8 mm deep*. The gripper's z axis was 3.2° from vertical at this position (TF)
- Cause: the held object is attached to the gripper along the gripper's axes (`rod_pick.make_held_rod`), so in MoveIt the 40 cm level tilted with the gripper. When the level lies across the arm's direction (tests 1–5) this tilt does not lower its ends; turned ~30°, one end was ~5.6 mm lower and inside the table model. The real level lay flat on the table
- Recovery: remove the object from MoveIt (no motion), open the gripper to 4.5 cm (level stays on the table), straight up 8 cm, home
- Fix: `camera_pick` attaches the held object level (long side horizontal, same direction as the gripper's x axis) and 2 mm above the surface (`HELD_LIFT`); offline check with the measured tilt (3.2°) and with a larger tilt (end ~19 mm low before the fix) → long side horizontal, direction unchanged
- Result: test 7 at the same spot

### Code changes
- `camera_pick.py`: `APPROACH_OPEN` (4.5 cm), finger size (`FINGER_THICK`, `FINGER_WIDTH`), `FINGER_EDGE_CLEARANCE` (1.5 cm), finger outline check in `check_object`; `make_held_rod` keeps the held object level, `HELD_LIFT` (2 mm)
- `tags_layout.yaml`: `surfaces.board` = measured edges (x −29…31 cm, y −17…18 cm)
- Commit `f559d95` on branch `camera-setup`

### Placement limits (level on the table, 2 cm below the board)
| Where | Middle of the level | Result |
|---|---|---|
| In front of the board, lying left–right | 37.5–40 cm in front of the base | picked |
| In front of the board, lying left–right | < 37.4 cm | refused (finger too close to the board edge) |
| Left of the board, lying front–back | ≥ ~25 cm left of the base (fingers ≥ 1.5 cm from the left edge at 18 cm) | picked |
| Any | > 40 cm from the base | refused (reach) |
| Any | turned more than ~55° from "across the arm" | refused (joint 6 range) |
| Any | across the board edge or < 3 cm from it | refused |

### Learnings
- The gripper fingers need their own clearance check: on the lower surface the fingertips are below the board top, and an object that keeps its distance from the edge does not guarantee the fingers do.
- Opening the gripper only as wide as needed (object + placement tolerance) makes the area around the board usable.
- Far from the base the gripper is a few degrees off vertical (3.2° at 37 cm on the table). For a long held object this matters in MoveIt only when the object is not across the arm's direction, so it did not show in earlier tests.
- MoveIt's `/check_state_validity` names the colliding bodies; useful to explain a straight line that stops at 0 %.

### Next steps
- Camera on a fixed stand (planned position, Session 8); check all tags are seen from there
- Automatic mode: record position, rotation and landing for each object to get a success rate and a map of pickable / refused spots
- Placement tolerance of tag A on the object (position and arrow direction)
- Several objects with their own tag A IDs and sizes
- Pull request `camera-setup` → `main`
- Paper: camera-guided pick, clearance rule, results
