# -*- coding: utf-8 -*-
"""鱼眼模型（fish）：fisheye.calibrate + fisheye.stereoCalibrate。"""
import copy

import cv2
import numpy as np

from .base import CalibratorBase, CalibResult
from .config import register_model


@register_model("fish")
class FisheyeCalibrator(CalibratorBase):
    model_name = "fish"

    # ------------------------------------------------------------------
    # 投影
    # ------------------------------------------------------------------
    def project_points(self, obj_pts, rvec, tvec, intr, distort, xi):
        obj = np.asarray(obj_pts, dtype=np.float64).reshape(1, -1, 3)
        reproj, _ = cv2.fisheye.projectPoints(obj, rvec, tvec, intr, distort)
        return np.asarray(reproj, dtype=np.float64).reshape(-1, 2)

    # ------------------------------------------------------------------
    # 标定
    # ------------------------------------------------------------------
    def calibrate(self, pts_world, pts_img_l, pts_img_r, size, tags_per_frame):
        pts_world = [pts[None, ...] for pts in pts_world]

        calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
        calib_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_CHECK_COND + cv2.fisheye.CALIB_FIX_SKEW
        reproj_err_l, self.intr_l, self.distort_l, R_l, t_l = cv2.fisheye.calibrate(
            pts_world, pts_img_l, size, None, None, flags=calib_flags, criteria=calib_criteria
        )
        reproj_err_r, self.intr_r, self.distort_r, R_r, t_r = cv2.fisheye.calibrate(
            pts_world, pts_img_r, size,
            copy.deepcopy(self.intr_l), copy.deepcopy(self.distort_l),
            flags=calib_flags, criteria=calib_criteria
        )
        print(f'-- Left image reprojection error: {reproj_err_l}, Right image reprojection error: {reproj_err_r}')

        stereo_calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
        stereo_calib_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_CHECK_COND + cv2.fisheye.CALIB_FIX_SKEW

        if self.board.name == "aprilgrid":
            if self.cfg.fish_fill_duplicate_points:
                pts_world_stereo, pts_img_l_stereo, pts_img_r_stereo = \
                    self.board.rebuild_by_duplicate_padding(
                        pts_world=pts_world,
                        pts_img_l=pts_img_l,
                        pts_img_r=pts_img_r,
                        min_points=24
                    )
            else:
                pts_world_stereo, pts_img_l_stereo, pts_img_r_stereo = \
                    self.board.rebuild_by_global_common_tags(
                        pts_world=pts_world,
                        pts_img_l=pts_img_l,
                        pts_img_r=pts_img_r,
                        tags_per_frame=tags_per_frame,
                        min_common_tags=6
                    )
        else:
            pts_world_stereo = pts_world
            pts_img_l_stereo = pts_img_l
            pts_img_r_stereo = pts_img_r

        pts_world_stereo = [
            np.ascontiguousarray(np.asarray(pts, dtype=np.float64).reshape(1, -1, 3))
            for pts in pts_world_stereo
        ]
        pts_img_l_stereo = [
            np.ascontiguousarray(np.asarray(pts, dtype=np.float64).reshape(1, -1, 2))
            for pts in pts_img_l_stereo
        ]
        pts_img_r_stereo = [
            np.ascontiguousarray(np.asarray(pts, dtype=np.float64).reshape(1, -1, 2))
            for pts in pts_img_r_stereo
        ]

        self.reproj_err_stereo, self.intr_l, self.distort_l, self.intr_r, self.distort_r, \
            self.R, self.t, self.rvecs, self.tvecs = cv2.fisheye.stereoCalibrate(
                pts_world_stereo, pts_img_l_stereo, pts_img_r_stereo,
                self.intr_l, self.distort_l, self.intr_r, self.distort_r,
                size, criteria=stereo_calib_criteria, flags=stereo_calib_flags
            )

        if self.board.name == "aprilgrid":
            verify_world = pts_world_stereo
            verify_img_l = pts_img_l_stereo
            verify_img_r = pts_img_r_stereo
        else:
            verify_world = None
            verify_img_l = None
            verify_img_r = None

        return CalibResult(
            R_l=R_l, t_l=t_l, R_r=R_r, t_r=t_r,
            reproj_world=pts_world,
            reproj_img_l=pts_img_l,
            reproj_img_r=pts_img_r,
            verify_world_stereo=verify_world,
            verify_img_l_stereo=verify_img_l,
            verify_img_r_stereo=verify_img_r,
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

        flags = cv2.fisheye.CALIB_ZERO_DISPARITY
        balance = 0
        fov_scale = self.find_max_valid_fov_scale(
            size=size, new_size=new_size, flags=flags, balance=balance
        )
        self.fov_scale = fov_scale
        print(f'--fov_scale: {fov_scale}')

        R1, R2, P1, P2, Q = cv2.fisheye.stereoRectify(
            self.intr_l, self.distort_l, self.intr_r, self.distort_r,
            size, self.R, self.t, flags=flags, newImageSize=new_size,
            balance=balance, fov_scale=fov_scale
        )
        self.Focal, self.B, self.cx, self.cy, self.doffs = \
            Q[2, 3], 1 / Q[3, 2], -Q[0, 3], -Q[1, 3], Q[3, 3] / Q[3, 2]
        print(
            f'-- F B cx cy doffs fov_scale: {self.Focal}, {self.B * 1}, {self.cx}, {self.cy}, {self.doffs} {fov_scale}')

        self.map1_l, self.map2_l = cv2.fisheye.initUndistortRectifyMap(
            self.intr_l, self.distort_l, R1, P1, new_size, cv2.CV_32F
        )
        self.map1_r, self.map2_r = cv2.fisheye.initUndistortRectifyMap(
            self.intr_r, self.distort_r, R2, P2, new_size, cv2.CV_32F
        )

        if self.is_vertical():
            self.apply_vertical_rotation(new_size)

    def find_max_valid_fov_scale(self, size, new_size, flags, balance=0.0):
        """Find the largest fov_scale without black border for fisheye stereoRectify."""
        best_fov_scale = 1.0

        for fov_scale in np.arange(1.0, 0.1, -0.01):
            R1, R2, P1, P2, Q = cv2.fisheye.stereoRectify(
                self.intr_l, self.distort_l, self.intr_r, self.distort_r,
                size, self.R, self.t,
                flags=flags, newImageSize=new_size, balance=balance,
                fov_scale=float(fov_scale)
            )

            map1_l, map2_l = cv2.fisheye.initUndistortRectifyMap(
                self.intr_l, self.distort_l, R1, P1, new_size, cv2.CV_32F
            )
            map1_r, map2_r = cv2.fisheye.initUndistortRectifyMap(
                self.intr_r, self.distort_r, R2, P2, new_size, cv2.CV_32F
            )

            left_has_black = self.has_black_border_after_rectify(map1_l, map2_l, size)
            right_has_black = self.has_black_border_after_rectify(map1_r, map2_r, size)

            if not left_has_black and not right_has_black:
                best_fov_scale = float(fov_scale)
                break

        print(f"-- Auto selected fisheye fov_scale: {best_fov_scale:.3f}")
        return best_fov_scale
