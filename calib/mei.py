# -*- coding: utf-8 -*-
"""Mei 模型（omnidir）：cv2.omnidir.stereoCalibrate + RECTIFY_PERSPECTIVE。"""
import cv2
import numpy as np

from .base import CalibratorBase, CalibResult
from .config import register_model


@register_model("mei")
class MeiCalibrator(CalibratorBase):
    model_name = "mei"

    # ------------------------------------------------------------------
    # 投影
    # ------------------------------------------------------------------
    def project_points(self, obj_pts, rvec, tvec, intr, distort, xi):
        obj = np.asarray(obj_pts, dtype=np.float64).reshape(1, -1, 3)
        xi = float(np.asarray(xi).reshape(-1)[0])
        reproj, _ = cv2.omnidir.projectPoints(obj, rvec, tvec, intr, xi, distort)
        return np.asarray(reproj, dtype=np.float64).reshape(-1, 2)

    # ------------------------------------------------------------------
    # 标定
    # ------------------------------------------------------------------
    def calibrate(self, pts_world, pts_img_l, pts_img_r, size, tags_per_frame):
        if self.board.name == "aprilgrid":
            pts_world_stereo, pts_img_l_stereo, pts_img_r_stereo = \
                self.board.rebuild_by_duplicate_padding(
                    pts_world=pts_world,
                    pts_img_l=pts_img_l,
                    pts_img_r=pts_img_r,
                    min_points=24
                )
        else:
            pts_world_stereo = pts_world
            pts_img_l_stereo = pts_img_l
            pts_img_r_stereo = pts_img_r

        pts_world_mei = [
            np.ascontiguousarray(np.asarray(p, dtype=np.float64).reshape(1, -1, 3))
            for p in pts_world_stereo
        ]
        pts_img_l_mei = [
            np.ascontiguousarray(np.asarray(p, dtype=np.float64).reshape(1, -1, 2))
            for p in pts_img_l_stereo
        ]
        pts_img_r_mei = [
            np.ascontiguousarray(np.asarray(p, dtype=np.float64).reshape(1, -1, 2))
            for p in pts_img_r_stereo
        ]

        stereo_calib_flags = 0
        stereo_calib_criteria = (
            cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6
        )
        retval, _, _, _, \
            self.intr_l, self.xi_l, self.distort_l, \
            self.intr_r, self.xi_r, self.distort_r, \
            stereo_rvec, stereo_tvec, \
            self.rvecsL, self.tvecsL, self.idx = \
            cv2.omnidir.stereoCalibrate(
                pts_world_mei, pts_img_l_mei, pts_img_r_mei,
                size, size,
                None, None, None,
                None, None, None,
                flags=stereo_calib_flags,
                criteria=stereo_calib_criteria
            )

        self.reproj_err_stereo = retval

        self.R, _ = cv2.Rodrigues(
            np.asarray(stereo_rvec, dtype=np.float64).reshape(3, 1)
        )
        self.t = np.asarray(stereo_tvec, dtype=np.float64).reshape(3, 1)

        # Board poses in left camera, used by following visualization code.
        self.rvecs = self.rvecsL
        self.tvecs = self.tvecsL

        R_l = self.rvecsL
        t_l = self.tvecsL

        # omnidir 会剔除部分帧，idx 指示最终保留的帧索引。
        valid_idx = np.asarray(self.idx).reshape(-1).astype(int).tolist()

        reproj_world = [pts_world[k] for k in valid_idx]
        reproj_img_l = [pts_img_l[k] for k in valid_idx]
        reproj_img_r = [pts_img_r[k] for k in valid_idx]

        # Right camera board poses for pose distribution.
        R_r = []
        t_r = []
        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        for rvec_l, tvec_l in zip(self.rvecsL, self.tvecsL):
            rvec_r, tvec_r = cv2.composeRT(rvec_l, tvec_l, rvec_lr, t_lr)[:2]
            R_r.append(rvec_r)
            t_r.append(tvec_r)

        return CalibResult(
            R_l=R_l, t_l=t_l, R_r=R_r, t_r=t_r,
            reproj_world=reproj_world,
            reproj_img_l=reproj_img_l,
            reproj_img_r=reproj_img_r,
            valid_indices=valid_idx,
        )

    # ------------------------------------------------------------------
    # 校正映射
    # ------------------------------------------------------------------
    def calc_map(self):
        if self.intr_l is None:
            raise ValueError('Internal and external parameters are not calculated!')

        size = (self.width_l, self.height_l)
        if self.cfg.rect_w != -1 and self.cfg.rect_h != -1:
            new_size = (self.cfg.rect_w, self.cfg.rect_h)
        else:
            new_size = size

        self.R1, self.R2 = cv2.omnidir.stereoRectify(self.R, self.t)

        self.mei_focal_scale, self.Knew_l = self.find_min_valid_mei_focal_scale(
            size=size, new_size=new_size, R1=self.R1, R2=self.R2,
            min_scale=0.1, max_scale=3.0, max_iter=30,
            tolerance=1e-4, border=1.0
        )

        self.Knew_r = self.Knew_l.copy()

        self.map1_l, self.map2_l = cv2.omnidir.initUndistortRectifyMap(
            self.intr_l, self.distort_l, self.xi_l, self.R1, self.Knew_l,
            new_size, cv2.CV_32FC1, cv2.omnidir.RECTIFY_PERSPECTIVE
        )
        self.map1_r, self.map2_r = cv2.omnidir.initUndistortRectifyMap(
            self.intr_r, self.distort_r, self.xi_r, self.R2, self.Knew_r,
            new_size, cv2.CV_32FC1, cv2.omnidir.RECTIFY_PERSPECTIVE
        )

        fx = self.Knew_l[0, 0]
        fy = self.Knew_l[1, 1]
        cx = self.Knew_l[0, 2]
        cy = self.Knew_l[1, 2]

        self.Focal = float(fx)
        self.B = float(np.linalg.norm(self.t))
        self.cx = float(cx)
        self.cy = float(cy)
        self.doffs = 0.0

        if self.is_vertical():
            self.apply_vertical_rotation(new_size)

        rect_size = self.rectified_size if self.rectified_size is not None else new_size
        # For a vertical rig the map has been rotated 90 deg: the two image axes
        # (and their focal lengths) swap, so HFOV/VFOV must use the swapped axes.
        if self.is_vertical():
            f_h, f_v = fy, fx
        else:
            f_h, f_v = fx, fy
        self.HFOV = np.degrees(2.0 * np.arctan(rect_size[0] / (2.0 * f_h)))
        self.VFOV = np.degrees(2.0 * np.arctan(rect_size[1] / (2.0 * f_v)))

        print('-- Mei RECTIFY_PERSPECTIVE')
        print('-- Rectified size:', rect_size)
        print('-- Rectified K:\n', self.Knew_l)
        print(
            f'-- Rectified [fx, fy, cx, cy, baseline, doffs]: '
            f'[{fx:.6f}, {fy:.6f}, {cx:.6f}, {cy:.6f}, '
            f'{self.B:.6f}, {self.doffs:.6f}]'
        )
        print(
            f'-- Rectified FOV: HFOV={self.HFOV:.2f}, VFOV={self.VFOV:.2f}'
        )

    def find_min_valid_mei_focal_scale(
            self, size, new_size, R1, R2,
            min_scale=0.1, max_scale=3.0, max_iter=30,
            tolerance=1e-4, border=1.0):
        """Binary search the minimum focal scale for Mei RECTIFY_PERSPECTIVE.

        Smaller focal scale -> larger FOV. The returned scale guarantees that
        all rectified pixels of both left and right images are mapped inside
        the original image.
        """
        width, height = size
        new_width, new_height = new_size

        base_fx = min(float(self.intr_l[0, 0]), float(self.intr_r[0, 0]))
        base_fy = min(float(self.intr_l[1, 1]), float(self.intr_r[1, 1]))

        base_fx *= new_width / width
        base_fy *= new_height / height

        cx = (new_width - 1) * 0.5
        cy = (new_height - 1) * 0.5

        def build_K(scale):
            return np.array([
                [base_fx * scale, 0.0, cx],
                [0.0, base_fy * scale, cy],
                [0.0, 0.0, 1.0]
            ], dtype=np.float64)

        def check_camera_valid(Knew, K, D, xi, R):
            map_x, map_y = cv2.omnidir.initUndistortRectifyMap(
                K, D, xi, R, Knew, new_size,
                cv2.CV_32FC1, cv2.omnidir.RECTIFY_PERSPECTIVE
            )

            valid = (
                np.isfinite(map_x) &
                np.isfinite(map_y) &
                (map_x >= border) &
                (map_x <= width - 1 - border) &
                (map_y >= border) &
                (map_y <= height - 1 - border)
            )

            return bool(np.all(valid))

        def check_valid(scale):
            Knew = build_K(scale)

            valid_l = check_camera_valid(Knew, self.intr_l, self.distort_l, self.xi_l, R1)
            if not valid_l:
                return False

            valid_r = check_camera_valid(Knew, self.intr_r, self.distort_r, self.xi_r, R2)
            return valid_r

        high = max_scale

        while not check_valid(high):
            high *= 1.5
            if high > 20.0:
                raise RuntimeError('Cannot find a valid focal scale for Mei RECTIFY_PERSPECTIVE')

        low = min_scale

        while check_valid(low) and low > 0.01:
            high = low
            low *= 0.5

        for _ in range(max_iter):
            mid = (low + high) * 0.5

            if check_valid(mid):
                high = mid
            else:
                low = mid

            if high - low < tolerance:
                break

        best_scale = high
        best_K = build_K(best_scale)

        fx = float(best_K[0, 0])
        fy = float(best_K[1, 1])

        hfov = np.degrees(2.0 * np.arctan(new_width / (2.0 * fx)))
        vfov = np.degrees(2.0 * np.arctan(new_height / (2.0 * fy)))

        print(f'-- Mei max valid FOV search: focal_scale={best_scale:.6f}')
        print(f'-- Mei rectified focal: fx={fx:.6f}, fy={fy:.6f}')
        print(f'-- Mei rectified FOV: HFOV={hfov:.2f} deg, VFOV={vfov:.2f} deg')

        return best_scale, best_K
