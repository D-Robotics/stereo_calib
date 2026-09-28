# -*- coding: utf-8 -*-
"""针孔模型（pinhole）：calibrateCamera + stereoCalibrateExtended。"""
import copy

import cv2
import numpy as np

from .base import CalibratorBase, CalibResult
from .config import register_model


@register_model("pinhole")
class PinholeCalibrator(CalibratorBase):
    model_name = "pinhole"

    # ------------------------------------------------------------------
    # 投影
    # ------------------------------------------------------------------
    def project_points(self, obj_pts, rvec, tvec, intr, distort, xi):
        obj = np.asarray(obj_pts, dtype=np.float32).reshape(-1, 3)
        reproj, _ = cv2.projectPoints(obj, rvec, tvec, intr, distort)
        return np.asarray(reproj, dtype=np.float64).reshape(-1, 2)

    # ------------------------------------------------------------------
    # 标定
    # ------------------------------------------------------------------
    def calibrate(self, pts_world, pts_img_l, pts_img_r, size, tags_per_frame):
        calib_criteria = None
        calib_flags = cv2.CALIB_FIX_K3
        reproj_err_l, self.intr_l, self.distort_l, R_l, t_l = cv2.calibrateCamera(
            pts_world, pts_img_l, size, None, None,
            flags=calib_flags, criteria=calib_criteria
        )

        calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3
        reproj_err_r, self.intr_r, self.distort_r, R_r, t_r = cv2.calibrateCamera(
            pts_world, pts_img_r, size,
            copy.deepcopy(self.intr_l), copy.deepcopy(self.distort_l),
            flags=calib_flags, criteria=calib_criteria
        )
        print(f'-- Left image reprojection error: {reproj_err_l}, Right image reprojection error: {reproj_err_r}')

        stereo_calib_criteria = None
        stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL
        self.reproj_err_stereo, self.intr_l, self.distort_l, self.intr_r, self.distort_r, \
            self.R, self.t, self.E, self.F, self.rvecs, self.tvecs, self.perViewErrors = \
            cv2.stereoCalibrateExtended(
                pts_world, pts_img_l, pts_img_r,
                self.intr_l, self.distort_l, self.intr_r, self.distort_r,
                size, None, None,
                criteria=stereo_calib_criteria, flags=stereo_calib_flags
            )

        return CalibResult(
            R_l=R_l, t_l=t_l, R_r=R_r, t_r=t_r,
            reproj_world=pts_world,
            reproj_img_l=pts_img_l,
            reproj_img_r=pts_img_r,
        )

    # ------------------------------------------------------------------
    # 每帧误差：直接使用 stereoCalibrateExtended 的 perViewErrors
    # ------------------------------------------------------------------
    def compute_per_view_errors(self, object_points, image_points_l, image_points_r):
        per_view_errors = np.asarray(self.perViewErrors)
        return per_view_errors[:, 0], per_view_errors[:, 1]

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

        flags = cv2.CALIB_ZERO_DISPARITY
        alpha = 0
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            self.intr_l, self.distort_l, self.intr_r, self.distort_r,
            size, self.R, self.t, flags=flags, alpha=alpha, newImageSize=new_size
        )
        self.Focal, self.B, self.cx, self.cy, self.doffs = \
            Q[2, 3], 1 / Q[3, 2], -Q[0, 3], -Q[1, 3], Q[3, 3] / Q[3, 2]

        self.map1_l, self.map2_l = cv2.initUndistortRectifyMap(
            self.intr_l, self.distort_l, R1, P1, new_size, cv2.CV_32FC2
        )
        self.map1_r, self.map2_r = cv2.initUndistortRectifyMap(
            self.intr_r, self.distort_r, R2, P2, new_size, cv2.CV_32FC2
        )

        # For a vertical (top_bottom) rig, cv2.stereoRectify already places the
        # baseline in the y-component of P2 (P2[1,3] != 0), so the epipolar lines
        # are vertical natively. Unlike fisheye/mei (whose stereoRectify always
        # horizontalizes and therefore needs the extra 90 deg rotation), pinhole
        # requires no rotation here.

