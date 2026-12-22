#!/usr/bin/env python3
"""Find board B and tag A in the RealSense image and publish where the object is.

Output:  /object_pose  (geometry_msgs/PoseStamped, frame 'base_link' = the arm's base)
         x, y = the object's GRIP POINT (its middle) in metres from the arm base,
         z    = top of the surface the object stands on (0 = arm's board, -0.02 = table around it),
         rotation (yaw) of tag A around the vertical axis (the object lies along tag A's arrow).
         /object_height  (std_msgs/Float32): height of tag A's top above that surface, MEASURED
         with the depth camera (aligned depth image; board B's depth reading corrects the offset).
         Without depth images nothing is published there and the height comes from the settings.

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
H_MIN, H_MAX = 0.01, 0.20   # plausible measured object height (tag top above its surface), m
SHAPE_WIN = 12.0             # search window for the object's outline (x tag size, ~60 cm for a 5 cm tag)
FINGER_SLICE = 0.056         # the width is measured where the fingers close: a slice this long (m)
LONG_RATIO = 1.3             # longer than this x its width: the object's direction comes from its outline
SURF_RING = (0.08, 0.15)     # m - the surface is measured in this ring around tag A (beside the object)
TOP_BAND = 0.015            # m - only points at most this far below the object's top count for its outline
FLAT_NZ = 0.9               # a surface counts as horizontal (top / table) if its normal is within ~25 deg of up
VIEW_MAX = 60.0             # deg - camera view steeper than this from vertical: depth too unreliable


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

    def locate(self, bgr, K, D, depth=None, depth_expected=False):
        """Returns a dict: what was seen, and (if both seen) the object pose in arm coordinates.
        depth: depth image aligned to the colour image (uint16, mm) - then the object height is measured."""
        if depth is not None and depth.shape[:2] != bgr.shape[:2]:
            depth = None
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        res = {'corners': corners, 'ids': ids, 'board_tags': 0, 'tag_a': False,
               'T_cam_board': None, 'T_cam_a': None, 'pose': None, 'problem': None, 'depth_ok': None,
               'shape': None}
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
            a_corners = corners[flat.index(self.a_id)]
            # Height and shape of the object, MEASURED with the depth camera
            h_meas, z_surf, shape = None, None, None
            window = None
            if depth is not None and self.surfaces is not None:
                window = self._window(depth, K, a_corners, res['T_cam_board'])
                # rough tag position (a guessed height is good enough to place the surface ring)
                rough = self._on_plane(a_corners, res['T_cam_board'], K, D, 0.05)[:2, 3]
                h_meas, z_surf = self.measure_height(depth, K, a_corners, res['T_cam_board'], rough, window)
                res['depth_ok'] = h_meas is not None
            if self.surfaces is None:
                found = ('?', 0.0, T_3d)
            elif (depth is not None or depth_expected) and h_meas is None:
                found = None
                res['problem'] = 'no depth reading at tag A - hold the camera still, keep tag A in view'
            elif h_meas is not None and not H_MIN <= h_meas <= H_MAX:
                found = None
                res['problem'] = (f'measured object height {h_meas * 100:.1f} cm is not plausible '
                                  f'({H_MIN * 100:.0f}-{H_MAX * 100:.0f} cm): tag A flat on top?')
            elif h_meas is not None:
                # which surface: where tag A lies (tried at both heights)
                found = None
                tries = [(name, z, self._on_plane(a_corners, res['T_cam_board'], K, D, z + h_meas))
                         for name, z in self.surfaces]
                kinds = {self.classify(*T[:2, 3]) for _, _, T in tries}
                for name, z, T in tries:
                    if kinds == {name}:
                        found = (name, z, T)
                if found is None:
                    res['problem'] = 'tag A lies at the board edge - put the object fully on one surface'
                else:
                    shape = self.measure_shape(depth, K, a_corners, res['T_cam_board'], found[2],
                                               h_meas, z_surf, found[0], window)
                    if shape is None:
                        res['problem'] = 'could not measure the object\'s outline - hold the camera still'
                        found = None
                    else:
                        res['shape'] = shape
                        # how flat the camera looks at the object (0 = straight from above)
                        cam = (self.T_arm_board @ np.linalg.inv(res['T_cam_board']))[:3, 3]
                        c = shape['centre']
                        view = math.degrees(math.atan2(math.hypot(cam[0] - c[0], cam[1] - c[1]),
                                                       cam[2] - (found[1] + h_meas)))
                        res['view_deg'] = view
                        kinds = {self.classify(*p) for p in shape['corners']}
                        if view > VIEW_MAX:
                            res['problem'] = (f'camera view too flat ({view:.0f} deg from straight above, '
                                              f'max {VIEW_MAX:.0f}): hold the camera more above the object')
                            found = None
                            kinds = {found}
                        if found is not None and kinds != {found[0]}:
                            res['problem'] = ('object lies across the board edge - put it fully on one surface'
                                              if {'board', 'table'} <= kinds
                                              else 'object too close to the board edge (keep 3 cm away)')
                            found = None
            else:
                # no depth: object height from the settings (height_above_surface)
                found, across = None, False
                for name, z in self.surfaces:
                    T = self._on_plane(a_corners, res['T_cam_board'], K, D, z + self.h_above)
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
                width = length = None
                if shape is not None:                  # measured outline: its middle and direction win
                    grip, x_axis = shape['centre'], shape['ex']
                    width, length = shape['width'], shape['length']
                res['pose'] = {
                    # x, y = grip point (object's middle), z = top of the surface it stands on
                    'x': float(grip[0]), 'y': float(grip[1]), 'z': float(z),
                    'yaw_deg': math.degrees(math.atan2(x_axis[1], x_axis[0])),
                    'tilt_deg': tilt, 'surface': name, 'T': T,
                    # height of tag A's top above that surface: measured (depth) or from the settings
                    'height': float(h_meas) if h_meas is not None else self.h_above,
                    'height_measured': h_meas is not None,
                    # measured outline: width where the fingers close, length (None without depth)
                    'width': width, 'length': length,
                }
        return res

    @staticmethod
    def _quad_mask(shape, quad, scale):
        """Image mask of a tag's quad, scaled around its centre (0.7 = smaller, 2 = twice as big)."""
        q = quad.reshape(-1, 2).astype(np.float64)
        c = q.mean(axis=0)
        mask = np.zeros(shape[:2], dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(c + scale * (q - c)).astype(np.int32), 1)
        return mask.astype(bool)

    @staticmethod
    def _depth_points(depth, K, mask, T_arm_cam):
        """3D points (arm frame) of the valid depth pixels in a mask."""
        v, u = np.nonzero(mask & (depth > 0))
        if len(u) < 15:
            return None
        z = depth[v, u].astype(np.float64) / 1000.0          # mm -> m
        x = (u - K[0, 2]) / K[0, 0] * z
        y = (v - K[1, 2]) / K[1, 1] * z
        return (T_arm_cam @ np.stack([x, y, z, np.ones_like(z)]))[:3].T

    def _window(self, depth, K, a_quad, T_cam_board):
        """Valid depth pixels around tag A: image coordinates and 3D points (arm frame)."""
        T_arm_cam = self.T_arm_board @ np.linalg.inv(T_cam_board)
        win = self._quad_mask(depth.shape, a_quad, SHAPE_WIN * 0.05 / self.a_size)
        v, u = np.nonzero(win & (depth > 0))
        if len(u) < 50:
            return None
        zc = depth[v, u].astype(np.float64) / 1000.0
        P = (T_arm_cam @ np.stack([(u - K[0, 2]) / K[0, 0] * zc, (v - K[1, 2]) / K[1, 1] * zc,
                                   zc, np.ones_like(zc)]))[:3].T
        flat = self._horizontal(depth, K, T_arm_cam, v, u)
        return v, u, P, flat

    @staticmethod
    def _horizontal(depth, K, T_arm_cam, v, u, step=6, min_nz=FLAT_NZ):
        """For each pixel (v, u): does the surface there face UP (top of an object, table)? Side faces
        (seen at an angle they give smeared depth) are left out. Uses the local surface normal from
        neighbouring depth pixels."""
        v0, v1, u0, u1 = v.min(), v.max() + 1, u.min(), u.max() + 1
        d = depth[v0:v1, u0:u1].astype(np.float64) / 1000.0
        d[d <= 0] = np.nan
        vv, uu = np.mgrid[v0:v1, u0:u1]
        X = np.stack([(uu - K[0, 2]) / K[0, 0] * d, (vv - K[1, 2]) / K[1, 1] * d, d], axis=-1)
        X = X @ T_arm_cam[:3, :3].T                       # directions in the arm frame (z = up)
        flat = np.zeros(d.shape, dtype=bool)
        if d.shape[0] > 2 * step and d.shape[1] > 2 * step:
            dx = X[step:-step, 2 * step:] - X[step:-step, :-2 * step]
            dy = X[2 * step:, step:-step] - X[:-2 * step, step:-step]
            n = np.cross(dx, dy)
            nz = np.abs(n[..., 2]) / (np.linalg.norm(n, axis=-1) + 1e-12)
            flat[step:-step, step:-step] = np.nan_to_num(nz) > min_nz
        return flat[v - v0, u - u0]

    def measure_height(self, depth, K, a_quad, T_cam_board, tag_xy, window):
        """Object height = tag A's top above the surface BESIDE the object (a ring 8-15 cm around the tag,
        only points on the same surface - board or table - as the tag), both from the same depth picture,
        so the depth camera's own offset cancels out. Returns (height, surface z) or (None, None)."""
        T_arm_cam = self.T_arm_board @ np.linalg.inv(T_cam_board)
        tag = self._depth_points(depth, K, self._quad_mask(depth.shape, a_quad, 0.7), T_arm_cam)
        if tag is None or window is None:
            return None, None
        _, _, P, flat = window
        dist = np.hypot(P[:, 0] - tag_xy[0], P[:, 1] - tag_xy[1])
        ring = (dist > SURF_RING[0]) & (dist < SURF_RING[1]) & flat
        kind = self.classify(*tag_xy)
        if self.board_rect is not None and kind in ('board', 'table'):
            r, g = self.board_rect, 0.01
            inside = ((P[:, 0] > r['x_min'] + g) & (P[:, 0] < r['x_max'] - g) &
                      (P[:, 1] > r['y_min'] + g) & (P[:, 1] < r['y_max'] - g))
            outside = ((P[:, 0] < r['x_min'] - g) | (P[:, 0] > r['x_max'] + g) |
                       (P[:, 1] < r['y_min'] - g) | (P[:, 1] > r['y_max'] + g))
            ring &= inside if kind == 'board' else outside
        if ring.sum() < 50:
            return None, None
        # fit the surface as a (slightly tilted) plane z = a*x + b*y + c: a small error in the camera's
        # angle then cancels out; points clearly above the plane (other objects) are dropped and refitted
        Q = P[ring]
        keep = Q[:, 2] <= np.percentile(Q[:, 2], 60)
        for _ in range(3):
            A = np.c_[Q[keep, 0], Q[keep, 1], np.ones(keep.sum())]
            coef, *_ = np.linalg.lstsq(A, Q[keep, 2], rcond=None)
            res_z = Q[:, 2] - (Q[:, 0] * coef[0] + Q[:, 1] * coef[1] + coef[2])
            keep = np.abs(res_z) < 0.004
            if keep.sum() < 50:
                return None, None
        self.surf_plane = coef
        z_surf = float(tag_xy[0] * coef[0] + tag_xy[1] * coef[1] + coef[2])   # surface under the tag
        return float(np.median(tag[:, 2]) - z_surf), z_surf

    def measure_shape(self, depth, K, a_quad, T_cam_board, T_tag, h, z_surf, surface, window):
        """The object's outline seen from above, from the depth image: everything around tag A that
        sticks up from the surface and is connected to the tag. Returns width (where the fingers close),
        length, middle (grip point) and direction, or None."""
        if window is None:
            return None
        v, u, P, flat = window
        a_, b_, c_ = self.surf_plane                     # height above the fitted surface plane
        hz = P[:, 2] - (P[:, 0] * a_ + P[:, 1] * b_ + c_)
        # only the TOP of the object: its side faces (seen at an angle) would make it look wider
        # only the TOP face: points within TOP_BAND of the measured top (side faces lie lower)
        sel = (hz > h - TOP_BAND) & (hz < h + 0.01) & (hz > 0.5 * h)
        r = self.board_rect
        if surface == 'table' and r is not None:     # the board is higher than the table: not the object
            g = 0.01
            on_board = ((P[:, 0] > r['x_min'] - g) & (P[:, 0] < r['x_max'] + g) &
                        (P[:, 1] > r['y_min'] - g) & (P[:, 1] < r['y_max'] + g))
            sel &= ~on_board
        mask = np.zeros(depth.shape[:2], dtype=np.uint8)
        mask[v[sel], u[sel]] = 1
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab = cv2.connectedComponents(mask, connectivity=8)
        # the piece under tag A
        under = lab[self._quad_mask(depth.shape, a_quad, 0.7)]
        under = under[under > 0]
        if len(under) < 10:
            return None
        comp = lab == np.bincount(under).argmax()
        idx = np.full(depth.shape[:2], -1, dtype=np.int64)
        idx[v, u] = np.arange(len(u))
        k = idx[comp]
        k = k[k >= 0]
        if len(k) < 50:
            return None
        d = P[k, :2] - T_tag[:2, 3]
        ex, ey = T_tag[:2, 0].copy(), T_tag[:2, 1].copy()      # tag axes: across / along (arrow)
        ev, evec = np.linalg.eigh(np.cov(d.T))
        if ev[0] > 0 and math.sqrt(ev[1] / ev[0]) > LONG_RATIO:
            main = evec[:, 1] * np.sign(evec[:, 1] @ ey or 1.0)  # long side, pointing like the arrow
            ey = main
            ex = np.array([ey[1], -ey[0]])                        # across, right-handed with z up
        a, b = d @ ey, d @ ex
        a_lo, a_hi = np.percentile(a, [2, 98])
        ac = (a_lo + a_hi) / 2
        mid = np.abs(a - ac) < FINGER_SLICE / 2
        if mid.sum() < 20:
            mid = np.ones_like(a, dtype=bool)
        b_lo, b_hi = np.percentile(b[mid], [1, 99])
        bc = (b_lo + b_hi) / 2
        L, W = float(a_hi - a_lo), float(b_hi - b_lo)
        centre = T_tag[:2, 3] + ac * ey + bc * ex
        corners = [centre + sa * L / 2 * ey + sb * W / 2 * ex for sa in (-1, 1) for sb in (-1, 1)]
        return {'width': W, 'length': L, 'centre': centre, 'ex': ex, 'ey': ey,
                'corners': corners, 'points': len(k)}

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
        if res['pose'] is not None and res['T_cam_board'] is not None and res['pose']['height'] is not None:
            # mark the grip point (object's middle) with a circle
            T_cam_arm = res['T_cam_board'] @ np.linalg.inv(self.T_arm_board)
            p = res['pose']
            P = T_cam_arm @ np.array([p['x'], p['y'], p['z'] + p['height'], 1.0])
            uv, _ = cv2.projectPoints(P[:3].reshape(1, 3), np.zeros(3), np.zeros(3), K, D)
            u, v = (int(round(c)) for c in uv.ravel())
            cv2.circle(out, (u, v), 9, (0, 255, 255), 2)
            cv2.putText(out, 'grip', (u + 11, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            if res.get('shape') is not None:          # measured outline of the object (top view)
                c = res['shape']['corners']
                ring = [c[0], c[1], c[3], c[2]]
                P3 = np.array([[q[0], q[1], p['z'] + p['height']] for q in ring])
                Pc = (T_cam_arm @ np.c_[P3, np.ones(4)].T)[:3].T
                uv, _ = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), K, D)
                cv2.polylines(out, [np.round(uv.reshape(-1, 2)).astype(np.int32)], True, (255, 200, 0), 2)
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
        nan = lambda v: np.nan if v is None else v
        self.buf.append((pose['x'], pose['y'], pose['z'], pose['yaw_deg'], nan(pose.get('height')),
                         nan(pose.get('width')), nan(pose.get('length'))))
        a = np.array(self.buf)
        med = np.median(a, axis=0)
        ok = lambda col, spread: np.isnan(a[:, col]).any() or np.ptp(a[:, col]) < spread
        stable = len(self.buf) == self.buf.maxlen and np.ptp(a[:, 0]) < self.max_spread \
            and np.ptp(a[:, 1]) < self.max_spread and ok(4, 2 * self.max_spread) and ok(5, 2 * self.max_spread)
        val = lambda col: None if np.isnan(med[col]) else float(med[col])
        return {'x': med[0], 'y': med[1], 'z': med[2], 'yaw_deg': med[3],
                'height': val(4), 'width': val(5), 'length': val(6)}, stable


def ros_main(args, cfg):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Float32
    from geometry_msgs.msg import Vector3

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
            self.depth = None                  # latest aligned depth image (uint16, mm) and its time
            self.depth_t = 0.0
            if not args.no_depth:
                self.create_subscription(Image, args.depth_topic, self.on_depth, qos_profile_sensor_data)
            self.pub = self.create_publisher(PoseStamped, '/object_pose', 10)
            self.pub_h = self.create_publisher(Float32, '/object_height', 10)
            self.pub_size = self.create_publisher(Vector3, '/object_size', 10)
            self.get_logger().info(f'Waiting for {args.image_topic} ... (is the camera running?)')

        def on_info(self, msg):
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

        def on_depth(self, msg):
            if msg.encoding not in ('16UC1', 'mono16'):
                return
            self.depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            self.depth_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        def on_image(self, msg):
            if self.K is None:
                return
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            # depth picture taken at (almost) the same time; once depth is streaming, a colour picture
            # without one is skipped instead of falling back to the height from the settings
            fresh = self.depth is not None and abs(t - self.depth_t) < 2.0
            depth = self.depth if fresh else None
            res = loc.locate(bgr, self.K, self.D, depth, depth_expected=self.depth is not None)
            pose, stable = smooth.add(res['pose'])

            if pose is not None and stable:
                out = PoseStamped()
                out.header.stamp = msg.header.stamp
                out.header.frame_id = frame
                out.pose.position.x, out.pose.position.y, out.pose.position.z = pose['x'], pose['y'], pose['z']
                half = math.radians(pose['yaw_deg']) / 2
                out.pose.orientation.z, out.pose.orientation.w = math.sin(half), math.cos(half)
                self.pub.publish(out)
                if pose['height'] is not None and res['pose'] and res['pose']['height_measured']:
                    self.pub_h.publish(Float32(data=float(pose['height'])))
                if pose['width'] is not None and pose['length'] is not None:
                    # x = width (where the fingers close), y = length, z = height
                    self.pub_size.publish(Vector3(x=pose['width'], y=pose['length'], z=float(pose['height'])))

            dtxt = '' if args.no_depth else ('   depth: no image' if self.depth is None else
                                             ('   depth: none at tag A' if res['depth_ok'] is False else ''))
            status = [(f"board B: {res['board_tags']}/4 tags   tag A: {'yes' if res['tag_a'] else 'no'}{dtxt}",
                       (255, 255, 255))]
            if res['problem']:
                status.append((res['problem'], (0, 0, 255)))
            if pose is not None:
                where = res['pose']['surface'] if res['pose'] else '?'
                measured = bool(res['pose'] and res['pose']['height_measured'])
                htxt = (f"  height {pose['height'] * 100:.1f} cm ({'measured' if measured else 'from settings'})"
                        if pose['height'] is not None else '')
                if pose['width'] is not None and pose['length'] is not None:
                    htxt += f"  width {pose['width'] * 100:.1f} cm  length {pose['length'] * 100:.1f} cm"
                status.append((f"object: x {pose['x'] * 100:.1f} cm  y {pose['y'] * 100:.1f} cm  "
                               f"rot {pose['yaw_deg']:.0f} deg  on {where}{htxt}",
                               (80, 220, 80) if stable else (0, 200, 255)))
                status.append(('STABLE - publishing /object_pose' if stable else 'settling ...',
                               (80, 220, 80) if stable else (0, 200, 255)))
                # (the tag's own angle is unreliable for small tags; with depth the top is measured anyway)
                if res['pose'] and res['pose']['tilt_deg'] > 15 and not res['pose']['height_measured']:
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
    ap.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    ap.add_argument('--no-depth', action='store_true', help='do not measure the object height')
    from rclpy.utilities import remove_ros_args   # ros2 launch adds --ros-args ...
    import sys as _sys
    args = ap.parse_args([a for a in remove_ros_args(_sys.argv)[1:] if a])   # launch may pass ''
    args.config = args.config or default_config()
    print('Settings:', os.path.realpath(args.config), flush=True)
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    ros_main(args, cfg)


if __name__ == '__main__':
    main()
