"""
Lane detection core (no ROS here, so it can be tested on plain images).

Pipeline:
  1. Bird's-eye view (BEV): warp the camera image onto the floor plane
     using a homography built from the camera height, tilt and FOV.
  2. Threshold: keep dark pixels (black tape) with adaptive thresholding.
  3. Clean: morphological opening removes small specks.
  4. Find lines: column histogram -> peaks -> least-squares line fit per peak.
  5. Lane: pick the two lines around the robot (or one line + known lane width).
  6. Outputs (robot frame, metres / radians):
       offset        > 0 means the robot is LEFT of the lane centre
       heading_error > 0 means the robot is rotated LEFT (CCW) relative to the lane
       lane_index    0 = right lane, 1 = left lane (tracked over time)

Frames: X forward, Y left, origin on the floor under base_link (rear axle centre).
"""
import math
import numpy as np
import cv2


class LaneDetector:

    def __init__(self,
                 img_w=640, img_h=480, hfov=1.2,
                 cam_x=0.18, cam_height=0.20, cam_pitch=0.6,
                 bev_x_min=0.30, bev_x_max=1.00, bev_y_half=0.50, bev_res=0.005,
                 lane_width=0.40, dark_thresh=90, adaptive_c=25,
                 min_line_pixels=60, initial_lane=0, num_lanes=2):
        self.lane_width = lane_width
        self.lane_index = initial_lane      # tracked over time (0 = right lane)
        self.num_lanes = num_lanes
        self._prev_offset = None
        self.dark_thresh = dark_thresh
        self.adaptive_c = adaptive_c
        self.min_line_pixels = min_line_pixels

        self.x_min, self.x_max = bev_x_min, bev_x_max
        self.y_half, self.res = bev_y_half, bev_res
        self.bev_w = int(round(2 * bev_y_half / bev_res))          # columns  <-> Y
        self.bev_h = int(round((bev_x_max - bev_x_min) / bev_res))  # rows     <-> X

        self.set_camera(img_w, img_h, hfov, None, cam_x, cam_height, cam_pitch)

    # ------------------------------------------------------------------ camera / BEV
    def set_camera(self, img_w, img_h, hfov, K, cam_x, cam_height, cam_pitch):
        """Build the image -> bird's-eye homography. K (3x3) overrides hfov if given."""
        if K is not None:
            fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
        else:
            fx = fy = (img_w / 2.0) / math.tan(hfov / 2.0)
            cx, cy = img_w / 2.0, img_h / 2.0
        self.img_size = (img_w, img_h)

        # 4 floor points (corners of the BEV area) -> where they appear in the image
        ground = [(self.x_max, self.y_half), (self.x_max, -self.y_half),
                  (self.x_min, -self.y_half), (self.x_min, self.y_half)]
        src = [self._project(X, Y, fx, fy, cx, cy, cam_x, cam_height, cam_pitch)
               for X, Y in ground]
        dst = [self._ground_to_bev(X, Y) for X, Y in ground]
        self.M = cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))

    @staticmethod
    def _project(X, Y, fx, fy, cx, cy, cam_x, h, pitch):
        """Pinhole projection of a floor point (Z=0) into pixel (u, v)."""
        dx, dz = X - cam_x, -h
        xc = -Y                                                   # optical x = right
        yc = -(dx * math.sin(pitch) + dz * math.cos(pitch))       # optical y = down
        zc = dx * math.cos(pitch) - dz * math.sin(pitch)          # optical z = forward
        return (fx * xc / zc + cx, fy * yc / zc + cy)

    def _ground_to_bev(self, X, Y):
        return ((self.y_half - Y) / self.res, (self.x_max - X) / self.res)

    def _bev_to_ground(self, col, row):
        return (self.x_max - row * self.res, self.y_half - col * self.res)

    # ------------------------------------------------------------------ main entry
    def process(self, bgr):
        """Returns dict with offset, heading_error, lane_index, detected, lines, debug images."""
        bev = cv2.warpPerspective(bgr, self.M, (self.bev_w, self.bev_h),
                                  flags=cv2.INTER_LINEAR, borderValue=(255, 255, 255))
        mask = self._threshold(bev)
        lines = self._find_lines(mask)
        result = self._lane_from_lines(lines)
        result['bev'] = bev
        result['mask'] = mask
        result['lines'] = lines
        return result

    # ------------------------------------------------------------------ steps
    def _threshold(self, bev):
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        # dark relative to the neighbourhood (handles shadows / uneven light)
        local = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                      cv2.THRESH_BINARY_INV, 31, self.adaptive_c)
        # AND absolutely dark (rejects grey floor texture)
        _, absolute = cv2.threshold(gray, self.dark_thresh, 255, cv2.THRESH_BINARY_INV)
        mask = cv2.bitwise_and(local, absolute)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return mask

    def _find_lines(self, mask):
        """Column histogram -> peaks -> fit Y = m*X + c (metres) for each line."""
        hist = np.sum(mask > 0, axis=0).astype(np.float32)
        hist = np.convolve(hist, np.ones(5) / 5.0, mode='same')
        min_sep = int(0.25 / self.res)          # lines are >= 25 cm apart
        half_win = int(0.04 / self.res)         # +-4 cm search band around a peak

        peaks = []
        h = hist.copy()
        while True:
            col = int(np.argmax(h))
            if h[col] < 3:
                break
            peaks.append(col)
            h[max(0, col - min_sep):col + min_sep] = 0

        rows, cols = np.nonzero(mask)
        lines = []
        for col in peaks:
            sel = np.abs(cols - col) <= half_win
            if np.count_nonzero(sel) < self.min_line_pixels:
                continue
            X, Y = self._bev_to_ground(cols[sel], rows[sel])
            if np.ptp(X) < 0.10:                # must extend along the road
                continue
            m, c = np.polyfit(X, Y, 1)          # Y = m*X + c
            lines.append({'m': float(m), 'c': float(c), 'n': int(np.count_nonzero(sel))})
        lines.sort(key=lambda l: l['c'])        # right (negative Y) -> left
        return lines

    def _lane_from_lines(self, lines):
        out = {'detected': False, 'offset': 0.0, 'heading_error': 0.0,
               'lane_index': self.lane_index, 'num_lines': len(lines), 'center_c': None}
        if not lines:
            return out
        W = self.lane_width
        right = [l for l in lines if l['c'] < 0]   # lines to the robot's right
        left = [l for l in lines if l['c'] >= 0]   # lines to the robot's left
        r = right[-1] if right else None           # nearest on the right
        l = left[0] if left else None              # nearest on the left

        if r and l and abs((l['c'] - r['c']) - W) < 0.12:
            center_c = 0.5 * (l['c'] + r['c'])
            m = 0.5 * (l['m'] + r['m'])
        elif r and (not l or abs(r['c']) <= abs(l['c'])):
            center_c, m = r['c'] + W / 2, r['m']   # only right line trusted
            l = None
        else:
            center_c, m = l['c'] - W / 2, l['m']   # only left line trusted
            r = None

        heading = -math.atan(m)
        out.update(detected=True, center_c=center_c, center_m=m,
                   heading_error=heading,
                   offset=-center_c * math.cos(heading))

        # Which lane? The camera usually can't see the other lane's outer tape,
        # so track it over time: when the robot crosses a tape, the measured
        # offset jumps by about one lane width (+0.2 -> -0.2 when moving left).
        off = out['offset']
        if self._prev_offset is not None:
            jump = off - self._prev_offset
            if jump < -0.6 * W:
                self.lane_index = min(self.num_lanes - 1, self.lane_index + 1)
            elif jump > 0.6 * W:
                self.lane_index = max(0, self.lane_index - 1)
        self._prev_offset = off

        # If another lane's tape IS visible, use it to correct the tracked value.
        right_edge, left_edge = center_c - W / 2, center_c + W / 2
        has_lane_left = any(abs(x['c'] - (left_edge + W)) < 0.10 for x in lines)
        has_lane_right = any(abs(x['c'] - (right_edge - W)) < 0.10 for x in lines)
        if self.num_lanes == 2 and has_lane_left != has_lane_right:
            self.lane_index = 0 if has_lane_left else 1
        out['lane_index'] = self.lane_index
        return out

    def reset_lane(self, index):
        self.lane_index = index
        self._prev_offset = None

    # ------------------------------------------------------------------ debug view
    def debug_image(self, result):
        """Bird's-eye view with mask in red, fitted lines in green, lane centre in blue."""
        vis = result['bev'].copy()
        vis[result['mask'] > 0] = (0, 0, 255)
        rows = np.array([0, self.bev_h - 1])
        X = self.x_max - rows * self.res
        for ln in result['lines']:
            Y = ln['m'] * X + ln['c']
            p = [tuple(int(v) for v in self._ground_to_bev(x, y)) for x, y in zip(X, Y)]
            cv2.line(vis, p[0], p[1], (0, 200, 0), 2)
        if result['detected']:
            Y = result['center_m'] * X + result['center_c']
            p = [tuple(int(v) for v in self._ground_to_bev(x, y)) for x, y in zip(X, Y)]
            cv2.line(vis, p[0], p[1], (255, 0, 0), 2)
        # robot heading reference (straight ahead)
        cv2.line(vis, (self.bev_w // 2, 0), (self.bev_w // 2, self.bev_h), (128, 128, 128), 1)
        vis = cv2.resize(vis, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        txt = (f"off={result['offset']:+.3f}m  hdg={math.degrees(result['heading_error']):+.1f}deg"
               f"  lane={result['lane_index']}  lines={result['num_lines']}")
        cv2.putText(vis, txt, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
        cv2.putText(vis, txt, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return vis
