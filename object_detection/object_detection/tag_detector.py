#!/usr/bin/env python3
"""Find board B and tag A in the RealSense image and publish where the object is.

Output:  /object_pose  (geometry_msgs/PoseStamped, frame 'base_link' = the arm's base)
         x, y = the object's GRIP POINT (its middle) in metres from the arm base,
         z    = top of the surface the object stands on (0 = arm's board, -0.02 = table around it),
         rotation (yaw) of tag A around the vertical axis (the object lies along tag A's arrow).

How it works:
  1. The camera sees board B (tags 0-3). We know where board B lies relative to the arm
     (measured with a ruler, written in tags_layout.yaml).
  2. The camera sees tag A on the object.
  3. Object in arm coordinates = (board B in arm coordinates) x (tag A relative to board B).
  The camera's own position never has to be measured.

Run:
  ros2 launch object_detection camera.launch.py     camera + this detector together
or, with the camera driver already running:
  ros2 run object_detection tag_detector              shows a window with the detected tags
  ros2 run object_detection tag_detector --no-window
Settings (tag sizes, where board B lies): object_detection/config/tags_layout.yaml
Press q in the window (or Ctrl+C in the terminal) to stop.
"""
import argparse
import math
import os
from collections import deque

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def default_config():
    """config/tags_layout.yaml of this package (with --symlink-install: the file in the repo)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('object_detection'), 'config', 'tags_layout.yaml')
        if os.path.exists(path):
            return path
    except Exception:
        pass
    return os.path.join(HERE, '..', 'config', 'tags_layout.yaml')


def make_T(rvec, tvec):
    """4x4 transform from an OpenCV rotation vector and translation."""
    T = np.eye(4)
    T[:3, :3], _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).ravel()
    return T


class Locator:
    """Pure image -> object position logic (no ROS), so it can be tested on its own."""

    def __init__(self, cfg):
        self.dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        b = cfg['board_b']
        h = b['tag_size'] / 2.0
        obj, ids = [], []
        for t in b['tags']:
            x, y = t['x'], t['y']
            # corners in OpenCV order: top-left, top-right, bottom-right, bottom-left (z = 0, face up)
            obj.append(np.array([[x - h, y + h, 0], [x + h, y + h, 0],
                                 [x + h, y - h, 0], [x - h, y - h, 0]], dtype=np.float32))
            ids.append(int(t['id']))
        self.board = cv2.aruco.Board_create(obj, self.dict, np.array(ids, dtype=np.int32))
        self.board_ids = set(ids)

        p = b['position_in_arm_frame']
        yaw = math.radians(p.get('yaw_deg', 0.0))
        self.T_arm_board = np.eye(4)
        self.T_arm_board[:3, :3] = [[math.cos(yaw), -math.sin(yaw), 0],
                                    [math.sin(yaw), math.cos(yaw), 0],
                                    [0, 0, 1]]
        self.T_arm_board[:3, 3] = [p['x'], p['y'], p.get('z', 0.0)]

        a = cfg['tag_a']
        self.a_id = int(a['id'])
        self.a_size = float(a['tag_size'])
        # Tag A sits grip_offset behind its arrow from the grip point (the object's middle).
        self.grip_offset = float(a.get('grip_offset', 0.0))
        self.obj_len = float(a.get('object_length', 0.0))
        # The tag's position is found by intersecting the camera's line of sight with the known
        # height of the tag - much more accurate than guessing the distance from the tag's size.
        # Objects can stand on the arm's board or on the lower surface around it, so both
        # heights are tried and the one where the whole object lies on that surface wins.
        s = cfg.get('surfaces')
        self.board_rect = None
        self.margin = 0.0
        if s and a.get('height_above_surface') is not None:
            self.h_above = float(a['height_above_surface'])
            self.board_rect = s['board']
            self.margin = float(s.get('edge_margin', 0.03))
            self.surfaces = [('board', float(s['board'].get('z', 0.0))), ('table', float(s['around_z']))]
        elif a.get('height') is not None:          # old settings: one surface, tag at a fixed height
            self.h_above = float(a['height'])
            self.surfaces = [('table', 0.0)]
        else:                                      # no height known: use the tag's own 3D estimate
            self.h_above = None
            self.surfaces = None

    def classify(self, x, y):
        """'board', 'table' or 'edge' (too close to the board's edge) for a point on the table."""
        r = self.board_rect
        if r is None:
            return 'table'
        m = self.margin
        if r['x_min'] + m <= x <= r['x_max'] - m and r['y_min'] + m <= y <= r['y_max'] - m:
            return 'board'
        if x < r['x_min'] - m or x > r['x_max'] + m or y < r['y_min'] - m or y > r['y_max'] + m:
            return 'table'
        return 'edge'

    def object_points(self, T_tag):
        """Tag centre, grip point and both ends of the object (x, y) from tag A's pose."""
        c, u = T_tag[:2, 3], T_tag[:2, 1]          # tag centre, direction of the tag's arrow
        grip = c - self.grip_offset * u
        half = self.obj_len / 2 * u
        return c, grip, grip + half, grip - half

    def locate(self, bgr, K, D):
        """Returns a dict: what was seen, and (if both seen) the object pose in arm coordinates."""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        res = {'corners': corners, 'ids': ids, 'board_tags': 0, 'tag_a': False,
               'T_cam_board': None, 'T_cam_a': None, 'pose': None, 'problem': None}
        if ids is None:
            return res
        flat = ids.flatten().tolist()

        res['board_tags'] = sum(1 for i in flat if i in self.board_ids)
        if res['board_tags']:
            n, rvec, tvec = cv2.aruco.estimatePoseBoard(
                corners, ids, self.board, K, D, np.zeros((3, 1)), np.zeros((3, 1)))
            if n > 0:
                res['T_cam_board'] = make_T(rvec, tvec)

        if self.a_id in flat:
            k = flat.index(self.a_id)
            rv, tv, _ = cv2.aruco.estimatePoseSingleMarkers([corners[k]], self.a_size, K, D)
            res['tag_a'] = True
            res['T_cam_a'] = make_T(rv[0], tv[0])

        if res['T_cam_board'] is not None and res['T_cam_a'] is not None:
            T_3d = self.T_arm_board @ np.linalg.inv(res['T_cam_board']) @ res['T_cam_a']
            # how far the tag is from lying flat (should be small; large = tag bent or wrong pose)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, T_3d[2, 2]))))
            if self.surfaces is None:
                found = ('?', 0.0, T_3d)
            else:
                found, across = None, False
                for name, z in self.surfaces:
                    T = self._on_plane(corners[flat.index(self.a_id)], res['T_cam_board'], K, D,
                                       z + self.h_above)
                    kinds = {self.classify(px, py) for px, py in self.object_points(T)}
                    across |= {'board', 'table'} <= kinds
                    if kinds == {name}:
                        found = (name, z, T)
                        break
                if found is None:
                    res['problem'] = ('object lies across the board edge - put it fully on one surface' if across
                                      else 'object too close to the board edge (keep 3 cm away)')
            if found is not None:
                name, z, T = found
                _, grip, _, _ = self.object_points(T)
                x_axis = T[:3, 0]
                res['pose'] = {
                    # x, y = grip point (object's middle), z = top of the surface it stands on
                    'x': float(grip[0]), 'y': float(grip[1]), 'z': float(z),
                    'yaw_deg': math.degrees(math.atan2(x_axis[1], x_axis[0])),
                    'tilt_deg': tilt, 'surface': name, 'T': T,
                }
        return res

    def _on_plane(self, tag_corners, T_cam_board, K, D, height):
        """Tag A pose from its 4 corners, each intersected with the plane z = height (arm frame)."""
        T_arm_cam = self.T_arm_board @ np.linalg.inv(T_cam_board)
        rays = cv2.undistortPoints(tag_corners.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)
        origin = T_arm_cam[:3, 3]
        pts = []
        for u, v in rays:
            d = T_arm_cam[:3, :3] @ np.array([u, v, 1.0])
            s = (height - origin[2]) / d[2]
            pts.append(origin + s * d)
        tl, tr, br, bl = pts                          # OpenCV corner order
        x_axis = (tr - tl) + (br - bl)
        x_axis[2] = 0
        x_axis /= np.linalg.norm(x_axis)
        T = np.eye(4)
        T[:3, 0] = x_axis
        T[:3, 1] = np.cross([0, 0, 1], x_axis)
        T[:3, 2] = [0, 0, 1]
        T[:3, 3] = np.mean(pts, axis=0)
        return T

    def draw(self, bgr, res, K, D, text_lines):
        out = bgr.copy()
        if res['ids'] is not None:
            cv2.aruco.drawDetectedMarkers(out, res['corners'], res['ids'])
        for key, length in (('T_cam_board', 0.06), ('T_cam_a', 0.04)):
            T = res[key]
            if T is not None:
                rvec, _ = cv2.Rodrigues(T[:3, :3])
                cv2.drawFrameAxes(out, K, D, rvec, T[:3, 3], length)
        if res['pose'] is not None and res['T_cam_board'] is not None and self.h_above is not None:
            # mark the grip point (object's middle) with a circle
            T_cam_arm = res['T_cam_board'] @ np.linalg.inv(self.T_arm_board)
            p = res['pose']
            P = T_cam_arm @ np.array([p['x'], p['y'], p['z'] + self.h_above, 1.0])
            uv, _ = cv2.projectPoints(P[:3].reshape(1, 3), np.zeros(3), np.zeros(3), K, D)
            u, v = (int(round(c)) for c in uv.ravel())
            cv2.circle(out, (u, v), 9, (0, 255, 255), 2)
            cv2.putText(out, 'grip', (u + 11, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        for i, (line, colour) in enumerate(text_lines):
            cv2.putText(out, line, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(out, line, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 1)
        return out


class Smoother:
    """Median of the last few measurements; 'stable' when they agree within a few mm."""

    def __init__(self, n=5, max_spread=0.005, max_missed=8):
        self.buf = deque(maxlen=n)
        self.max_spread = max_spread
        self.max_missed = max_missed      # frames without a detection before we forget (about 0.5 s)
        self.missed = 0

    def add(self, pose):
        if pose is None:
            self.missed += 1
            if self.missed > self.max_missed:
                self.buf.clear()
            return None, False
        self.missed = 0
        self.buf.append((pose['x'], pose['y'], pose['z'], pose['yaw_deg']))
        a = np.array(self.buf)
        med = np.median(a, axis=0)
        stable = len(self.buf) == self.buf.maxlen and np.ptp(a[:, 0]) < self.max_spread \
            and np.ptp(a[:, 1]) < self.max_spread
        return {'x': med[0], 'y': med[1], 'z': med[2], 'yaw_deg': med[3]}, stable


def ros_main(args, cfg):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import PoseStamped

    loc = Locator(cfg)
    smooth = Smoother()
    frame = cfg.get('arm_frame', 'base_link')

    class TagDetector(Node):
        def __init__(self):
            super().__init__('tag_detector')
            self.K = self.D = None
            self.last_print = 0.0
            self.create_subscription(CameraInfo, args.info_topic, self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, args.image_topic, self.on_image, qos_profile_sensor_data)
            self.pub = self.create_publisher(PoseStamped, '/object_pose', 10)
            self.get_logger().info(f'Waiting for {args.image_topic} ... (is the camera running?)')

        def on_info(self, msg):
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

        def on_image(self, msg):
            if self.K is None:
                return
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
            res = loc.locate(bgr, self.K, self.D)
            pose, stable = smooth.add(res['pose'])

            if pose is not None and stable:
                out = PoseStamped()
                out.header.stamp = msg.header.stamp
                out.header.frame_id = frame
                out.pose.position.x, out.pose.position.y, out.pose.position.z = pose['x'], pose['y'], pose['z']
                half = math.radians(pose['yaw_deg']) / 2
                out.pose.orientation.z, out.pose.orientation.w = math.sin(half), math.cos(half)
                self.pub.publish(out)

            status = [(f"board B: {res['board_tags']}/4 tags   tag A: {'yes' if res['tag_a'] else 'no'}",
                       (255, 255, 255))]
            if res['problem']:
                status.append((res['problem'], (0, 0, 255)))
            if pose is not None:
                where = res['pose']['surface'] if res['pose'] else '?'
                status.append((f"object: x {pose['x'] * 100:.1f} cm  y {pose['y'] * 100:.1f} cm  "
                               f"rot {pose['yaw_deg']:.0f} deg  on {where}",
                               (80, 220, 80) if stable else (0, 200, 255)))
                status.append(('STABLE - publishing /object_pose' if stable else 'settling ...',
                               (80, 220, 80) if stable else (0, 200, 255)))
                if res['pose'] and res['pose']['tilt_deg'] > 15:
                    status.append((f"tag A tilted {res['pose']['tilt_deg']:.0f} deg - is it flat?", (0, 0, 255)))
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.last_print > 0.5:
                print('  |  '.join(s for s, _ in status), flush=True)
                self.last_print = now
            if not args.no_window:
                cv2.imshow('tag_detector (q = quit)', loc.draw(bgr, res, self.K, self.D, status))
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    raise SystemExit

    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = TagDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=None, help='settings file (default: config/tags_layout.yaml)')
    ap.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    ap.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    ap.add_argument('--no-window', action='store_true')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args(remove_ros_args(_sys.argv)[1:])
    args.config = args.config or default_config()
    print('Settings:', os.path.realpath(args.config), flush=True)
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    ros_main(args, cfg)


if __name__ == '__main__':
    main()
