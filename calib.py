# Copyright (c) 2024，D-Robotics.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# -*- coding: utf-8 -*-
"""
author:     zhikang.zeng
time  :     2024-07-24 15:02
"""
import argparse
import ast
import copy
import glob
import math
import os
import json
import re
import shutil

import cv2
import numpy as np
import yaml

import matplotlib.pyplot as plt

from utils.str_utils import colormsg

parser = argparse.ArgumentParser(description="Stereo Calib")
parser.add_argument("--raw_dir", type=str, default=r'./data/calib_imgs/raw', help='raw image dir')
parser.add_argument("--row", type=int, default=12, help='the number of squares in a row of the chessboard')
parser.add_argument("--col", type=int, default=9, help='the number of squares in a col chessboard')
parser.add_argument("--block_size", type=int, default=100, help='chessboard block size')
parser.add_argument("--left_down", action="store_true",
                    help='left up right down left_down=False; left down right up left_down=True')
parser.add_argument("--rect_w", type=int, default=-1, help='rectify image width')
parser.add_argument("--rect_h", type=int, default=-1, help='rectify image height')
parser.add_argument("--model", type=str, default='pinhole', help='opt [pinhole, fish]')
parser.add_argument("--fov_scale", type=float, default=0.8, help='fisheye rectify fov scale')
parser.add_argument("--pose_view", type=str, default="camera", choices=["camera", "board"],
                    help="camera: draw camera poses in board frame; board: draw board poses in camera frame"
                    )
args = parser.parse_args()


class StereoCalib:
    def __init__(self):
        self.width_l = self.height_l = None
        self.width_r = self.height_r = None
        self.intr_l = self.distort_l = None
        self.intr_r = self.distort_r = None
        self.R = self.t = None
        self.E = self.F = None
        self.rvecs = self.tvecs = None
        self.perViewErrors = None
        self.reproj_err_stereo = None

        # 校正后的参数，可用于视差转深度
        self.Focal = self.B = self.cx = self.cy = self.doffs = None

        # 做remap的映射矩阵
        self.map1_l = self.map2_l = None
        self.map1_r = self.map2_r = None

        self.res_calib = None
        self.path_save = None

    def save_json(self, path_save=None):
        if path_save is None:
            path_save = self.path_save

        if path_save is None:
            raise ValueError('The save path is not set!')

        if args.model == 'pinhole':
            self.res_calib = {
                'Stereo': {
                    'F': self.Focal,
                    'B': self.B,
                    'Cx': self.cx,
                    'Cy': self.cy,
                    'Doffs': self.doffs,
                    'Reprojection Error': self.reproj_err_stereo,
                    'Depth': 'Depth = F * B / (Disparity + Doffs)',
                    'Origin Size': f'[{self.width_l}, {self.height_l}]',
                    'Calib Size': f'[{args.rect_w}, {args.rect_h}]',
                    'Model': args.model,
                },
                'Left': {
                    'Width': self.width_l,
                    'Height': self.height_l,
                    'Fx': self.intr_l[0, 0],
                    'Fy': self.intr_l[1, 1],
                    'Cx': self.intr_l[0, 2],
                    'Cy': self.intr_l[1, 2],
                    'K1': self.distort_l[0, 0],
                    'K2': self.distort_l[0, 1],
                    'K3': self.distort_l[0, 4],
                    'P1': self.distort_l[0, 2],
                    'P2': self.distort_l[0, 3],
                    'K4': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 5],
                    'K5': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 6],
                    'K6': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 7],
                    'K': [self.intr_l[0, 0], self.intr_l[1, 1], self.intr_l[0, 2], self.intr_l[1, 2]],
                    'D': self.distort_l.flatten().tolist()
                },
                'Right': {
                    'Width': self.width_r,
                    'Height': self.height_r,
                    'Fx': self.intr_r[0, 0],
                    'Fy': self.intr_r[1, 1],
                    'Cx': self.intr_r[0, 2],
                    'Cy': self.intr_r[1, 2],
                    'K1': self.distort_r[0, 0],
                    'K2': self.distort_r[0, 1],
                    'K3': self.distort_r[0, 4],
                    'P1': self.distort_r[0, 2],
                    'P2': self.distort_r[0, 3],
                    'K4': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 5],
                    'K5': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 6],
                    'K6': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 7],
                    'K': [self.intr_r[0, 0], self.intr_r[1, 1], self.intr_r[0, 2], self.intr_r[1, 2]],
                    'D': self.distort_r.flatten().tolist()
                },
                'Rotate': self.R.squeeze().tolist(),
                'Trans': self.t.squeeze().tolist(),
            }
        elif args.model == 'fish':
            self.res_calib = {
                'Stereo': {
                    'F': self.Focal,
                    'B': self.B,
                    'Cx': self.cx,
                    'Cy': self.cy,
                    'Doffs': self.doffs,
                    'Reprojection Error': self.reproj_err_stereo,
                    'Depth': 'Depth = F * B / (Disparity + Doffs)',
                    'Origin Size': f'[{self.width_l}, {self.height_l}]',
                    'Calib Size': f'[{args.rect_w}, {args.rect_h}]',
                    'Model': args.model,
                    'Fov Scale': args.fov_scale
                },
                'Left': {
                    'Width': self.width_l,
                    'Height': self.height_l,
                    'Fx': self.intr_l[0, 0],
                    'Fy': self.intr_l[1, 1],
                    'Cx': self.intr_l[0, 2],
                    'Cy': self.intr_l[1, 2],
                    'θ1': self.distort_l[0, 0],
                    'θ2': self.distort_l[1, 0],
                    'θ3': self.distort_l[2, 0],
                    'θ4': self.distort_l[3, 0],
                    'K': [self.intr_l[0, 0], self.intr_l[1, 1], self.intr_l[0, 2], self.intr_l[1, 2]],
                    'D': self.distort_l.flatten().tolist()
                },
                'Right': {
                    'Width': self.width_r,
                    'Height': self.height_r,
                    'Fx': self.intr_r[0, 0],
                    'Fy': self.intr_r[1, 1],
                    'Cx': self.intr_r[0, 2],
                    'Cy': self.intr_r[1, 2],
                    'θ1': self.distort_r[0, 0],
                    'θ2': self.distort_r[1, 0],
                    'θ3': self.distort_r[2, 0],
                    'θ4': self.distort_r[3, 0],
                    'K': [self.intr_r[0, 0], self.intr_r[1, 1], self.intr_r[0, 2], self.intr_r[1, 2]],
                    'D': self.distort_r.flatten().tolist()
                },
                'Rotate': self.R.squeeze().tolist(),
                'Trans': self.t.squeeze().tolist(),
            }
        else:
            raise NotImplementedError

        if path_save is not None:
            with open(path_save, 'w', encoding='utf-8') as f:
                json.dump(self.res_calib, f, indent=4, ensure_ascii=False)
            print(f'Save Json: {os.path.abspath(path_save)}')

    def save_yaml(self, path_save=None):
        if path_save is None:
            path_save = self.path_save

        if path_save is None:
            raise ValueError('The save path is not set!')

        if args.model == 'pinhole':
            distort_l_values = [f"{self.distort_l[0, i]}" for i in range(self.distort_l.size) if
                                self.distort_l[0, i] != 0]
            distort_l_string = f"[{', '.join(distort_l_values)}]"
            distort_r_values = [f"{self.distort_r[0, i]}" for i in range(self.distort_r.size) if
                                self.distort_r[0, i] != 0]
            distort_r_string = f"[{', '.join(distort_r_values)}]"
            if self.distort_l.size <= 5:
                distortion_model = 'radtan'
            else:
                distortion_model = 'rational_polynomial'
        elif args.model == 'fish':
            distort_l_values = [f"{self.distort_l[i, 0]}" for i in range(self.distort_l.size)]
            distort_l_string = f"[{', '.join(distort_l_values)}]"
            distort_r_values = [f"{self.distort_r[i, 0]}" for i in range(self.distort_r.size)]
            distort_r_string = f"[{', '.join(distort_r_values)}]"
            distortion_model = 'equidistant'
        else:
            raise NotImplementedError
        txt_data = f"""%YAML:1.0
stereo0:
  cam0:
    cam_overlaps: [1]
    camera_model: pinhole
    distortion_coeffs: {distort_l_string}
    distortion_model: {distortion_model}
    intrinsics: [{self.intr_l[0, 0]}, {self.intr_l[1, 1]}, {self.intr_l[0, 2]}, {self.intr_l[1, 2]}]
    resolution: [{self.width_l}, {self.height_l}]
    rostopic: /cam0/image_raw
  cam1:
    T_cn_cnm1:
      - [{self.R[0, 0]}, {self.R[0, 1]}, {self.R[0, 2]}, {self.t[0, 0] / 1000}]
      - [{self.R[1, 0]}, {self.R[1, 1]}, {self.R[1, 2]}, {self.t[1, 0] / 1000}]
      - [{self.R[2, 0]}, {self.R[2, 1]}, {self.R[2, 2]}, {self.t[2, 0] / 1000}]
      - [0.0, 0.0, 0.0, 1.0]
    cam_overlaps: [0]
    camera_model: pinhole
    distortion_coeffs: {distort_r_string}
    distortion_model: {distortion_model}
    intrinsics: [{self.intr_r[0, 0]}, {self.intr_r[1, 1]}, {self.intr_r[0, 2]}, {self.intr_r[1, 2]}]
    resolution: [{self.width_r}, {self.height_r}]
    rostopic: /cam1/image_raw
"""
        if args.model == 'fish':
            txt_data += f'    fov_scale: {args.fov_scale}'

        if path_save is not None:
            with open(path_save, 'w', encoding='utf-8') as f:
                f.write(txt_data)
            print(f'Save yaml: {os.path.abspath(path_save)}')

    def save_opencv_yaml(self, path_save=None):
        if path_save is None:
            path_save = self.path_save

        if path_save is None:
            raise ValueError('The save path is not set!')

        fs = cv2.FileStorage(path_save, cv2.FILE_STORAGE_WRITE)

        fs.write("image_width", self.width_l)
        fs.write("image_height", self.height_l)

        fs.write("left_camera_matrix", self.intr_l)
        fs.write("left_distortion_coefficients", self.distort_l)

        fs.write("right_camera_matrix", self.intr_r)
        fs.write("right_distortion_coefficients", self.distort_r)

        fs.write("R", self.R)
        fs.write("T", self.t)

        fs.release()

    def prt_stereo_param(self):
        print(f'-- F B cx cy doffs: {self.Focal}, {self.B * 1}, {self.cx}, {self.cy}, {self.doffs}')
        print(
            f'-- camera_fx:={self.Focal} camera_fy:={self.Focal} camera_cx:={self.cx} camera_cy:={self.cy} base_line:={self.B / 1000}')
        size = (self.width_l, self.height_l)
        if args.rect_w != -1 and args.rect_h != -1:
            new_size = (args.rect_w, args.rect_h)
        else:
            new_size = size
        # 计算水平和垂直视场角
        HFOV = 2 * math.degrees(math.atan(new_size[0] / (2 * self.Focal)))
        VFOV = 2 * math.degrees(math.atan(new_size[1] / (2 * self.Focal)))
        # 对角线视场角
        diag = math.sqrt(new_size[0] ** 2 + new_size[1] ** 2)
        DFOV = 2 * math.degrees(math.atan(diag / (2 * ((self.Focal + self.Focal) / 2))))
        print(f'-- size (w, h): ({new_size[0]}, {new_size[1]})')
        print(f'-- Horizontal FOV: {HFOV:.2f}°')
        print(f'-- Vertical FOV:   {VFOV:.2f}°')
        print(f'-- Diagonal FOV:   {DFOV:.2f}°')

    def calc_map(self):
        if self.intr_l is None:
            raise ValueError('Internal and external parameters are not calculated!')

        # 计算相机的修正变换
        size = (self.width_l, self.height_l)
        if args.rect_w != -1 and args.rect_h != -1:
            new_size = (args.rect_w, args.rect_h)
        else:
            new_size = size
        if args.model == 'pinhole':
            flags = cv2.CALIB_ZERO_DISPARITY  # 主点一致
            # flags = 0  # 主点不一致
            # alpha = -1
            alpha = 0
            # alpha = 0.5
            # alpha = 1
            R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(self.intr_l, self.distort_l,
                                                        self.intr_r, self.distort_r,
                                                        size, self.R, self.t, flags=flags, alpha=alpha,
                                                        newImageSize=new_size)
            self.Focal, self.B, self.cx, self.cy, self.doffs = Q[2, 3], 1 / Q[3, 2], -Q[0, 3], -Q[1, 3], Q[3, 3] / Q[
                3, 2]

            # 计算映射矩阵LUT，CV_32FC2时map2为空，CV_16SC2时map2为提升定点精度的查找表
            self.map1_l, self.map2_l = cv2.initUndistortRectifyMap(self.intr_l, self.distort_l, R1, P1, new_size,
                                                                   cv2.CV_32FC2)
            self.map1_r, self.map2_r = cv2.initUndistortRectifyMap(self.intr_r, self.distort_r, R2, P2, new_size,
                                                                   cv2.CV_32FC2)
        elif args.model == 'fish':
            flags = cv2.fisheye.CALIB_ZERO_DISPARITY  # 主点一致
            balance = 0
            fov_scale = args.fov_scale
            print(f'--fov_scale: {fov_scale}')
            R1, R2, P1, P2, Q = cv2.fisheye.stereoRectify(self.intr_l, self.distort_l, self.intr_r, self.distort_r,
                                                          size, self.R, self.t, flags=flags, newImageSize=new_size,
                                                          balance=balance, fov_scale=fov_scale)
            self.Focal, self.B, self.cx, self.cy, self.doffs = Q[2, 3], 1 / Q[3, 2], -Q[0, 3], -Q[1, 3], Q[3, 3] / Q[
                3, 2]
            print(
                f'-- F B cx cy doffs fov_scale: {self.Focal}, {self.B * 1}, {self.cx}, {self.cy}, {self.doffs} {fov_scale}')

            # 计算映射矩阵LUT，CV_32FC2时map2为空，CV_16SC2时map2为提升定点精度的查找表
            self.map1_l, self.map2_l = cv2.fisheye.initUndistortRectifyMap(self.intr_l, self.distort_l, R1, P1,
                                                                           new_size, cv2.CV_32F)
            self.map1_r, self.map2_r = cv2.fisheye.initUndistortRectifyMap(self.intr_r, self.distort_r, R2, P2,
                                                                           new_size, cv2.CV_32F)
        else:
            raise NotImplementedError

    def rectify_img(self, img_l, img_r):
        if self.map1_l is None:
            self.calc_map()

        if isinstance(img_l, str) and isinstance(img_r, str):
            # img_l = cv2.imread(img_l, cv2.IMREAD_GRAYSCALE)
            # img_r = cv2.imread(img_r, cv2.IMREAD_GRAYSCALE)
            img_l = cv2.imread(img_l, cv2.IMREAD_COLOR)
            img_r = cv2.imread(img_r, cv2.IMREAD_COLOR)
            # img_l = cv2.imdecode(np.fromfile(img_l, dtype=np.uint8), -1)
            # img_r = cv2.imdecode(np.fromfile(img_r, dtype=np.uint8), -1)

        img_l_rectified = cv2.remap(img_l, self.map1_l, self.map2_l, cv2.INTER_AREA)
        img_r_rectified = cv2.remap(img_r, self.map1_r, self.map2_r, cv2.INTER_AREA)

        return img_l_rectified, img_r_rectified

    def compute_fisheye_per_view_errors(
            self,
            object_points,
            image_points_l,
            image_points_r,
            rvecs,
            tvecs):
        """Compute left/right per-view RMS errors for fisheye stereo calibration."""

        per_view_left = []
        per_view_right = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        for obj_pts, img_l, img_r, rvec_l, tvec_l in zip(
                object_points, image_points_l, image_points_r, rvecs, tvecs):

            obj = obj_pts
            if obj.ndim == 2:
                obj = obj[None, ...]

            img_l_2d = np.asarray(img_l).reshape(-1, 2)
            img_r_2d = np.asarray(img_r).reshape(-1, 2)

            reproj_l, _ = cv2.fisheye.projectPoints(
                obj,
                rvec_l,
                tvec_l,
                self.intr_l,
                self.distort_l
            )

            rvec_r, tvec_r = cv2.composeRT(
                rvec_l,
                tvec_l,
                rvec_lr,
                t_lr
            )[:2]

            reproj_r, _ = cv2.fisheye.projectPoints(
                obj,
                rvec_r,
                tvec_r,
                self.intr_r,
                self.distort_r
            )

            diff_l = img_l_2d - reproj_l.reshape(-1, 2)
            diff_r = img_r_2d - reproj_r.reshape(-1, 2)

            rms_l = np.sqrt(np.sum(diff_l ** 2) / diff_l.shape[0])
            rms_r = np.sqrt(np.sum(diff_r ** 2) / diff_r.shape[0])

            per_view_left.append(rms_l)
            per_view_right.append(rms_r)

        return np.array(per_view_left), np.array(per_view_right)

    def draw_reproject_overlay(self, img_gray, corners_detected, corners_reproj, save_path):
        """Draw detected corners and reprojected corners on distorted raw image."""
        img_vis = cv2.cvtColor(img_gray, cv2.COLOR_GRAY2BGR)

        detected = corners_detected.reshape(-1, 2)
        reproj = corners_reproj.reshape(-1, 2)

        for p_det, p_rep in zip(detected, reproj):
            x1, y1 = int(round(p_det[0])), int(round(p_det[1]))
            x2, y2 = int(round(p_rep[0])), int(round(p_rep[1]))

            # Green: detected corner
            cv2.circle(img_vis, (x1, y1), 4, (0, 255, 0), -1)

            # Red: reprojected corner
            cv2.circle(img_vis, (x2, y2), 3, (0, 0, 255), -1)

            # Blue: reprojection error line
            cv2.line(img_vis, (x1, y1), (x2, y2), (255, 0, 0), 1)

        cv2.putText(
            img_vis,
            "green: detected, red: reprojected",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        cv2.imwrite(save_path, img_vis)

    def draw_all_corners_distribution(
            self,
            image_size,
            all_detected_corners,
            all_reprojected_corners,
            save_path,
            title="corner distribution",
            grid_rows=6,
            grid_cols=8):
        """Draw Kalibr-style corner coverage with reprojection error colorbar."""
        width, height = image_size

        det_all = []
        rep_all = []
        err_all = []

        for corners_detected, corners_reproj in zip(all_detected_corners, all_reprojected_corners):
            detected = corners_detected.reshape(-1, 2)
            reproj = corners_reproj.reshape(-1, 2)

            errors = np.linalg.norm(detected - reproj, axis=1)

            det_all.append(detected)
            rep_all.append(reproj)
            err_all.append(errors)

        if len(det_all) == 0:
            return

        det_all = np.vstack(det_all)
        rep_all = np.vstack(rep_all)
        err_all = np.hstack(err_all)

        valid = (
                (det_all[:, 0] >= 0) & (det_all[:, 0] < width) &
                (det_all[:, 1] >= 0) & (det_all[:, 1] < height)
        )

        det_all = det_all[valid]
        rep_all = rep_all[valid]
        err_all = err_all[valid]

        mean_err = float(np.mean(err_all))
        median_err = float(np.median(err_all))
        max_err = float(np.max(err_all))

        # -------- Kalibr-style grid coverage --------
        count_grid = np.zeros((grid_rows, grid_cols), dtype=np.int32)
        err_grid = np.zeros((grid_rows, grid_cols), dtype=np.float32)

        cell_w = width / grid_cols
        cell_h = height / grid_rows

        for p, e in zip(det_all, err_all):
            cx = min(int(p[0] / cell_w), grid_cols - 1)
            cy = min(int(p[1] / cell_h), grid_rows - 1)

            count_grid[cy, cx] += 1
            err_grid[cy, cx] += e

        valid_cell = count_grid > 0
        err_grid[valid_cell] /= count_grid[valid_cell]

        fig, ax = plt.subplots(figsize=(12, 8))

        ax.set_xlim(0, width)
        ax.set_ylim(height, 0)
        ax.set_aspect("equal")
        ax.set_title(
            f"{title}\n"
            f"mean={mean_err:.3f}px, median={median_err:.3f}px, max={max_err:.3f}px"
        )

        # Draw background grid, color means mean reprojection error in each cell
        vmax = max(1.0, np.percentile(err_all, 95))
        cmap = plt.get_cmap("jet")

        for r in range(grid_rows):
            for c in range(grid_cols):
                x0 = c * cell_w
                y0 = r * cell_h

                if count_grid[r, c] > 0:
                    color = cmap(np.clip(err_grid[r, c] / vmax, 0.0, 1.0))
                    alpha = 0.35
                else:
                    color = (0.2, 0.2, 0.2, 1.0)
                    alpha = 0.20

                rect = plt.Rectangle(
                    (x0, y0),
                    cell_w,
                    cell_h,
                    facecolor=color,
                    edgecolor="white",
                    linewidth=0.8,
                    alpha=alpha
                )
                ax.add_patch(rect)

                ax.text(
                    x0 + cell_w * 0.5,
                    y0 + cell_h * 0.5,
                    str(count_grid[r, c]),
                    color="white",
                    fontsize=8,
                    ha="center",
                    va="center"
                )

        # Detected corners: small white rings
        ax.scatter(
            det_all[:, 0],
            det_all[:, 1],
            s=14,
            facecolors="none",
            edgecolors="red",
            linewidths=0.6,
            label="detected corners"
        )

        # Reprojected corners: colored by reprojection error
        sc = ax.scatter(
            rep_all[:, 0],
            rep_all[:, 1],
            c=err_all,
            s=10,
            cmap="jet",
            vmin=0.0,
            vmax=vmax,
            label="reprojected corners"
        )

        # Draw short error vectors
        step = max(1, len(det_all) // 1500)
        for p_det, p_rep in zip(det_all[::step], rep_all[::step]):
            ax.plot(
                [p_det[0], p_rep[0]],
                [p_det[1], p_rep[1]],
                color="white",
                linewidth=0.3,
                alpha=0.35
            )

        cbar = plt.colorbar(sc, ax=ax, fraction=0.035, pad=0.02)
        cbar.set_label("Reprojection error / px")

        ax.legend(loc="lower right")
        ax.set_xlabel("u / px")
        ax.set_ylabel("v / px")

        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    def draw_reprojection_error_bar(
            self,
            per_image_errors,
            save_path,
            title="Reprojection error per image"):
        """Draw MATLAB-style reprojection error bar chart."""

        per_image_errors = np.asarray(per_image_errors, dtype=np.float64).reshape(-1)
        img_ids = np.arange(1, len(per_image_errors) + 1)

        fig, ax = plt.subplots(figsize=(14, 5))

        bars = ax.bar(
            img_ids,
            per_image_errors,
            width=0.7,
            color="#4C72B0",
            edgecolor="black",
            linewidth=0.8,
            label="RMS reprojection error"
        )

        for bar, val in zip(bars, per_image_errors):
            ax.text(
                bar.get_x() + bar.get_width() * 0.5,
                val + 0.01,
                f"{val:.2f}",
                ha="center",
                va="bottom",
                fontsize=8,
                color="black"
            )

        ax.set_title(title)
        ax.set_xlabel("Image index")
        ax.set_ylabel("RMS reprojection error / px")
        ax.set_xticks(img_ids)
        ax.set_xticklabels([str(i) for i in img_ids])

        ax.grid(True, axis="y", linestyle="--", alpha=0.4)
        ax.legend()

        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    def draw_pose_distribution_matlab_style(
            self,
            rvecs,
            tvecs,
            board_rows,
            board_cols,
            block_size,
            save_path,
            pose_view="camera"):
        """Draw calibration poses in a MATLAB-like style.

        OpenCV camera coordinate:
            X: right
            Y: down
            Z: forward

        Visualization coordinate:
            X: right
            Y: forward
            Z: up
        """
        fig = plt.figure(figsize=(12, 9))
        ax = fig.add_subplot(111, projection='3d')

        board_w = (board_rows - 1) * block_size
        board_h = (board_cols - 1) * block_size

        def cv_to_vis_points(points_cv):
            """Convert OpenCV coordinates to visualization coordinates."""
            points_cv = np.asarray(points_cv)
            points_vis = np.zeros_like(points_cv)
            points_vis[..., 0] = points_cv[..., 0]  # X right
            points_vis[..., 1] = points_cv[..., 2]  # Z forward -> Y display
            points_vis[..., 2] = -points_cv[..., 1]  # Y down -> Z up
            return points_vis

        def cv_to_vis_point(point_cv):
            """Convert one OpenCV point to visualization coordinates."""
            point_cv = np.asarray(point_cv).reshape(3)
            return np.array([
                point_cv[0],
                point_cv[2],
                -point_cv[1]
            ], dtype=np.float64)

        def draw_board_fixed():
            """Draw fixed chessboard in board coordinate frame."""
            xs = np.linspace(0, board_w, board_rows)
            ys = np.linspace(0, board_h, board_cols)

            # Grid lines in board coordinate, Z=0
            for x in xs:
                pts = np.array([
                    [x, 0, 0],
                    [x, board_h, 0]
                ], dtype=np.float64)
                pts = cv_to_vis_points(pts)
                ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], linewidth=1)

            for y in ys:
                pts = np.array([
                    [0, y, 0],
                    [board_w, y, 0]
                ], dtype=np.float64)
                pts = cv_to_vis_points(pts)
                ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], linewidth=1)

            # Board boundary
            boundary = np.array([
                [0, 0, 0],
                [board_w, 0, 0],
                [board_w, board_h, 0],
                [0, board_h, 0],
                [0, 0, 0]
            ], dtype=np.float64)
            boundary = cv_to_vis_points(boundary)

            ax.plot(
                boundary[:, 0],
                boundary[:, 1],
                boundary[:, 2],
                linewidth=3
            )

            center = cv_to_vis_point([board_w * 0.5, board_h * 0.5, 0])
            ax.text(center[0], center[1], center[2], "Chessboard", fontsize=12)

        def draw_camera_model(R, t, scale=80.0, text=""):
            """Draw camera frustum.

            R, t should transform camera local coordinate to current world coordinate.
            """
            t = np.asarray(t).reshape(3)

            # Camera local model in OpenCV camera coordinate:
            # origin + image plane at positive Z.
            cam_pts = np.array([
                [0.0, 0.0, 0.0],
                [-0.6, -0.4, 1.0],
                [0.6, -0.4, 1.0],
                [0.6, 0.4, 1.0],
                [-0.6, 0.4, 1.0],
            ], dtype=np.float64) * scale

            cam_pts_world = (R @ cam_pts.T).T + t
            cam_pts_vis = cv_to_vis_points(cam_pts_world)

            o = cam_pts_vis[0]
            p1, p2, p3, p4 = cam_pts_vis[1:]

            # Frustum edges
            for p in [p1, p2, p3, p4]:
                ax.plot(
                    [o[0], p[0]],
                    [o[1], p[1]],
                    [o[2], p[2]],
                    linewidth=1.5
                )

            # Image plane rectangle
            rect = np.array([p1, p2, p3, p4, p1])
            ax.plot(rect[:, 0], rect[:, 1], rect[:, 2], linewidth=2)

            # Optical axis
            z_axis_world = t + R[:, 2] * scale * 1.8
            t_vis = cv_to_vis_point(t)
            z_axis_vis = cv_to_vis_point(z_axis_world)

            ax.plot(
                [t_vis[0], z_axis_vis[0]],
                [t_vis[1], z_axis_vis[1]],
                [t_vis[2], z_axis_vis[2]],
                linewidth=2
            )

            ax.scatter(t_vis[0], t_vis[1], t_vis[2], s=25)

            if text:
                ax.text(t_vis[0], t_vis[1], t_vis[2], text, fontsize=8)

        def draw_board_model(R, t, text=""):
            """Draw moving board pose in camera coordinate frame."""
            t = np.asarray(t).reshape(3)

            corners = np.array([
                [0, 0, 0],
                [board_w, 0, 0],
                [board_w, board_h, 0],
                [0, board_h, 0],
                [0, 0, 0],
            ], dtype=np.float64)

            corners_cam = (R @ corners.T).T + t
            corners_vis = cv_to_vis_points(corners_cam)

            ax.plot(
                corners_vis[:, 0],
                corners_vis[:, 1],
                corners_vis[:, 2],
                linewidth=2
            )

            # Draw board center normal
            center_board = np.array([board_w * 0.5, board_h * 0.5, 0.0])
            center_cam = R @ center_board + t
            normal_cam = center_cam + R[:, 2] * block_size * 2.0

            center_vis = cv_to_vis_point(center_cam)
            normal_vis = cv_to_vis_point(normal_cam)

            ax.plot(
                [center_vis[0], normal_vis[0]],
                [center_vis[1], normal_vis[1]],
                [center_vis[2], normal_vis[2]],
                linewidth=2
            )

            if text:
                ax.text(center_vis[0], center_vis[1], center_vis[2], text, fontsize=8)

        all_points_vis = []

        if pose_view == "camera":
            # Fixed board, moving cameras.
            draw_board_fixed()

            board_corners = np.array([
                [0, 0, 0],
                [board_w, 0, 0],
                [board_w, board_h, 0],
                [0, board_h, 0],
            ], dtype=np.float64)
            all_points_vis.append(cv_to_vis_points(board_corners))

            for i, (rvec, tvec) in enumerate(zip(rvecs, tvecs)):
                R_cb, _ = cv2.Rodrigues(rvec)
                t_cb = np.asarray(tvec).reshape(3, 1)

                # calibrateCamera gives:
                # T_cam_board: board -> camera
                #
                # For camera pose in board frame:
                # T_board_cam = inverse(T_cam_board)
                R_bc = R_cb.T
                t_bc = -R_cb.T @ t_cb

                draw_camera_model(
                    R_bc,
                    t_bc,
                    scale=block_size * 2.0,
                    text=str(i + 1)
                )

                all_points_vis.append(cv_to_vis_point(t_bc).reshape(1, 3))

            title = "Camera poses with fixed chessboard"

        else:
            # Fixed camera, moving boards.
            draw_camera_model(
                np.eye(3),
                np.zeros((3, 1)),
                scale=block_size * 2.0,
                text="Camera"
            )
            all_points_vis.append(np.zeros((1, 3), dtype=np.float64))

            for i, (rvec, tvec) in enumerate(zip(rvecs, tvecs)):
                R_cb, _ = cv2.Rodrigues(rvec)
                t_cb = np.asarray(tvec).reshape(3)

                draw_board_model(
                    R_cb,
                    t_cb,
                    text=str(i + 1)
                )

                board_corners = np.array([
                    [0, 0, 0],
                    [board_w, 0, 0],
                    [board_w, board_h, 0],
                    [0, board_h, 0],
                ], dtype=np.float64)
                corners_cam = (R_cb @ board_corners.T).T + t_cb
                all_points_vis.append(cv_to_vis_points(corners_cam))

            title = "Chessboard poses with fixed camera"

        # Equal axis scale
        all_points_vis = np.vstack(all_points_vis)

        xyz_min = all_points_vis.min(axis=0)
        xyz_max = all_points_vis.max(axis=0)
        center = (xyz_min + xyz_max) / 2.0
        radius = np.max(xyz_max - xyz_min) * 0.6
        radius = max(radius, block_size * 6)

        ax.set_xlim(center[0] - radius, center[0] + radius)
        ax.set_ylim(center[1] - radius, center[1] + radius)
        ax.set_zlim(center[2] - radius, center[2] + radius)

        ax.set_title(title)
        ax.set_xlabel("X right / mm")
        ax.set_ylabel("Z forward / mm")
        ax.set_zlabel("Y up / mm")

        # MATLAB-like view
        ax.view_init(elev=35, azim=-95)

        ax.grid(True)
        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    def compute_all_reprojected_corners_from_stereo(
            self,
            object_points):
        """Compute reprojected corners using final stereo calibration poses."""

        all_reproj_l = []
        all_reproj_r = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        for obj_pts, rvec_l, tvec_l in zip(object_points, self.rvecs, self.tvecs):
            rvec_l = np.asarray(rvec_l, dtype=np.float64).reshape(3, 1)
            tvec_l = np.asarray(tvec_l, dtype=np.float64).reshape(3, 1)

            rvec_r, tvec_r = cv2.composeRT(
                rvec_l,
                tvec_l,
                rvec_lr,
                t_lr
            )[:2]

            if args.model == "pinhole":
                obj = np.asarray(obj_pts, dtype=np.float32).reshape(-1, 3)

                corners_reproj_l, _ = cv2.projectPoints(
                    obj,
                    rvec_l,
                    tvec_l,
                    self.intr_l,
                    self.distort_l
                )

                corners_reproj_r, _ = cv2.projectPoints(
                    obj,
                    rvec_r,
                    tvec_r,
                    self.intr_r,
                    self.distort_r
                )

            elif args.model == "fish":
                obj = np.asarray(obj_pts, dtype=np.float64).reshape(1, -1, 3)

                corners_reproj_l, _ = cv2.fisheye.projectPoints(
                    obj,
                    rvec_l,
                    tvec_l,
                    self.intr_l,
                    self.distort_l
                )

                corners_reproj_r, _ = cv2.fisheye.projectPoints(
                    obj,
                    rvec_r,
                    tvec_r,
                    self.intr_r,
                    self.distort_r
                )

            else:
                raise NotImplementedError

            all_reproj_l.append(corners_reproj_l)
            all_reproj_r.append(corners_reproj_r)

        return all_reproj_l, all_reproj_r

    def verify_stereo_reprojection_error(
            self,
            object_points,
            image_points_l,
            image_points_r):
        """Verify stereo reprojection RMS error using self.rvecs/self.tvecs."""

        total_sq_err = 0.0
        total_points = 0

        per_view_left = []
        per_view_right = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        for obj_pts, img_l, img_r, rvec_l, tvec_l in zip(
                object_points,
                image_points_l,
                image_points_r,
                self.rvecs,
                self.tvecs):

            rvec_l = np.asarray(rvec_l, dtype=np.float64).reshape(3, 1)
            tvec_l = np.asarray(tvec_l, dtype=np.float64).reshape(3, 1)

            # T_right_board = T_right_left * T_left_board
            rvec_r, tvec_r = cv2.composeRT(
                rvec_l,
                tvec_l,
                rvec_lr,
                t_lr
            )[:2]

            if args.model == "pinhole":
                obj = np.asarray(obj_pts, dtype=np.float32).reshape(-1, 3)

                reproj_l, _ = cv2.projectPoints(
                    obj,
                    rvec_l,
                    tvec_l,
                    self.intr_l,
                    self.distort_l
                )

                reproj_r, _ = cv2.projectPoints(
                    obj,
                    rvec_r,
                    tvec_r,
                    self.intr_r,
                    self.distort_r
                )

            elif args.model == "fish":
                obj = np.asarray(obj_pts, dtype=np.float64).reshape(1, -1, 3)

                reproj_l, _ = cv2.fisheye.projectPoints(
                    obj,
                    rvec_l,
                    tvec_l,
                    self.intr_l,
                    self.distort_l
                )

                reproj_r, _ = cv2.fisheye.projectPoints(
                    obj,
                    rvec_r,
                    tvec_r,
                    self.intr_r,
                    self.distort_r
                )

            else:
                raise NotImplementedError

            img_l_2d = np.asarray(img_l, dtype=np.float64).reshape(-1, 2)
            img_r_2d = np.asarray(img_r, dtype=np.float64).reshape(-1, 2)

            reproj_l_2d = reproj_l.reshape(-1, 2)
            reproj_r_2d = reproj_r.reshape(-1, 2)

            diff_l = img_l_2d - reproj_l_2d
            diff_r = img_r_2d - reproj_r_2d

            sq_err_l = np.sum(diff_l ** 2)
            sq_err_r = np.sum(diff_r ** 2)

            n = obj.reshape(-1, 3).shape[0]

            rms_l = np.sqrt(sq_err_l / n)
            rms_r = np.sqrt(sq_err_r / n)

            per_view_left.append(rms_l)
            per_view_right.append(rms_r)

            total_sq_err += sq_err_l + sq_err_r
            total_points += 2 * n

        manual_stereo_rms = np.sqrt(total_sq_err / total_points)

        return manual_stereo_rms, np.array(per_view_left), np.array(per_view_right)

    def calib(self, dir_l, dir_r, row=12, col=9, block_size=20):
        """计算内外参及畸变"""
        print('-- ====================== Stereo Calib Start ======================')
        if self.path_save is None:
            self.path_save = dir_l.replace('left', 'stereo-calib-res.json')

        images_l = sorted(glob.glob(f'{dir_l}/*'))
        images_r = sorted(glob.glob(f'{dir_r}/*'))

        points_per_row, points_per_col = row - 1, col - 1

        # 此处假设棋盘格所在的平面为世界坐标系中Z=0的平面
        objpoints = np.zeros((points_per_row * points_per_col, 3), np.float32)  # 棋盘格角点的世界坐标，单位米
        objpoints[:, :2] = np.mgrid[0:points_per_row, 0:points_per_col].T.reshape(-1, 2) * block_size

        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)  # 终止条件

        pts_world = []  # 角点在世界坐标系下的坐标
        pts_img_l = []  # 左图角点在图像坐标系下的坐标
        pts_img_r = []  # 右图角点在图像坐标系下的坐标

        for i in range(len(images_l)):
            print(f'-- {images_l[i]} {images_r[i]}')
            img_l = cv2.imread(images_l[i], cv2.IMREAD_GRAYSCALE)  # show(img_l)
            img_r = cv2.imread(images_r[i], cv2.IMREAD_GRAYSCALE)  # show(img_r)

            # 提取棋盘格角点
            ret_l, corners_l = cv2.findChessboardCorners(img_l, (points_per_row, points_per_col), None)
            ret_r, corners_r = cv2.findChessboardCorners(img_r, (points_per_row, points_per_col), None)

            # 亚像素精确化，对粗提取的角点进行精确化，并添加每幅图的对应3D-2D坐标
            if ret_l and ret_r:
                pts_world.append(objpoints)
                cv2.cornerSubPix(img_l, corners_l, (11, 11), (-1, -1), criteria)
                cv2.cornerSubPix(img_r, corners_r, (11, 11), (-1, -1), criteria)
                pts_img_l.append(corners_l)
                pts_img_r.append(corners_r)

                # 可视化角点
                img_l_c = cv2.cvtColor(img_l, cv2.COLOR_GRAY2BGR)
                img_r_c = cv2.cvtColor(img_r, cv2.COLOR_GRAY2BGR)
                cv2.drawChessboardCorners(img_l_c, (points_per_row, points_per_col), corners_l, ret_l)
                cv2.drawChessboardCorners(img_r_c, (points_per_row, points_per_col), corners_r, ret_r)
                img_corners_show = np.concatenate((img_l_c, img_r_c), axis=1)
                cv2.imwrite(f'{dir_l}/../chessboard/chessboard_{i + 1}.png', img_corners_show)
                cv2.namedWindow('show corners', 0)
                cv2.resizeWindow('show corners', 640 * 2, 400)
                cv2.imshow('show corners', img_corners_show)
                cv2.waitKey(100)  # 显示100ms
        cv2.destroyAllWindows()

        self.height_l, self.width_l = img_l.shape
        self.height_r, self.width_r = img_r.shape
        size = (self.width_l, self.height_l)

        if args.model == 'pinhole':
            # 单目标定，得到重投影误差、内参、畸变参、外参Rt
            calib_criteria = None
            # calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.0001)
            # calib_flags = None
            # calib_flags = cv2.CALIB_FIX_K1
            # calib_flags = cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
            calib_flags = cv2.CALIB_FIX_K3
            # calib_flags = cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_ASPECT_RATIO
            # calib_flags = cv2.CALIB_ZERO_TANGENT_DIST
            # calib_flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            # calib_flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
            # calib_flags = cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            # calib_flags = cv2.CALIB_RATIONAL_MODEL
            reproj_err_l, self.intr_l, self.distort_l, R_l, t_l = cv2.calibrateCamera(pts_world, pts_img_l, size, None,
                                                                                      None, flags=calib_flags,
                                                                                      criteria=calib_criteria)
            # reproj_err_r, self.intr_r, self.distort_r, R_r, t_r = cv2.calibrateCamera(pts_world, pts_img_r, size, None,
            #                                                                           None, flags=calib_flags,
            #                                                                           criteria=calib_criteria)
            # calib_flags = None
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K1
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
            # calib_flags = cv2.CALIB_FIX_K3
            calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_ASPECT_RATIO
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL
            # calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            reproj_err_r, self.intr_r, self.distort_r, R_r, t_r = cv2.calibrateCamera(pts_world, pts_img_r, size,
                                                                                      copy.deepcopy(self.intr_l),
                                                                                      copy.deepcopy(self.distort_l),
                                                                                      flags=calib_flags,
                                                                                      criteria=calib_criteria)
            print(f'-- Left image reprojection error: {reproj_err_l}, Right image reprojection error: {reproj_err_r}')

            # 立体标定
            # flags = 0
            # flags |= cv2.CALIB_FIX_INTRINSIC  # 不改变内参，只求解R、T、E、F
            # flags |= cv2.CALIB_USE_INTRINSIC_GUESS  # 优化内参
            # flags |= cv2.CALIB_SAME_FOCAL_LENGTH  # 保持两相机的焦距一致，若有CALIB_FIX_PRINCIPAL_POINT，则主点也一致
            # flags |= cv2.CALIB_FIX_PRINCIPAL_POINT  # 不改变cx、cy，可能导致内参不准，一般不启用
            # flags |= cv2.CALIB_RATIONAL_MODEL  # 启用k4、k5、k6
            # stereo_calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.0001)
            stereo_calib_criteria = None
            # stereo_calib_flags = None
            # stereo_calib_flags = cv2.CALIB_FIX_PRINCIPAL_POINT
            # stereo_calib_flags = cv2.CALIB_FIX_INTRINSIC
            # stereo_calib_flags = cv2.CALIB_SAME_FOCAL_LENGTH
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS
            # stereo_calib_flags = cv2.CALIB_RATIONAL_MODEL
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K1
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_ASPECT_RATIO
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
            stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL
            # stereo_calib_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6
            self.reproj_err_stereo, self.intr_l, self.distort_l, self.intr_r, self.distort_r, \
                self.R, self.t, self.E, self.F, self.rvecs, self.tvecs, self.perViewErrors \
                = cv2.stereoCalibrateExtended(pts_world, pts_img_l,
                                              pts_img_r,
                                              self.intr_l, self.distort_l,
                                              self.intr_r,
                                              self.distort_r,
                                              size,
                                              None,
                                              None,
                                              criteria=stereo_calib_criteria,
                                              flags=stereo_calib_flags)
        elif args.model == 'fish':
            pts_world = [pts[None, ...] for pts in pts_world]
            calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
            calib_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_CHECK_COND + cv2.fisheye.CALIB_FIX_SKEW
            reproj_err_l, self.intr_l, self.distort_l, R_l, t_l = cv2.fisheye.calibrate(pts_world, pts_img_l, size,
                                                                                        None, None, flags=calib_flags,
                                                                                        criteria=calib_criteria)
            calib_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_CHECK_COND + cv2.fisheye.CALIB_FIX_SKEW
            reproj_err_r, self.intr_r, self.distort_r, R_r, t_r = cv2.fisheye.calibrate(pts_world, pts_img_r, size,
                                                                                        copy.deepcopy(self.intr_l),
                                                                                        copy.deepcopy(self.distort_l),
                                                                                        flags=calib_flags,
                                                                                        criteria=calib_criteria)
            print(f'-- Left image reprojection error: {reproj_err_l}, Right image reprojection error: {reproj_err_r}')
            stereo_calib_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
            stereo_calib_flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_CHECK_COND + cv2.fisheye.CALIB_FIX_SKEW
            pts_img_l = [np.squeeze(pts)[None, ...] for pts in pts_img_l]
            pts_img_r = [np.squeeze(pts)[None, ...] for pts in pts_img_r]
            self.reproj_err_stereo, self.intr_l, self.distort_l, self.intr_r, self.distort_r, \
                self.R, self.t, self.rvecs, self.tvecs = cv2.fisheye.stereoCalibrate(pts_world, pts_img_l, pts_img_r,
                                                                                     self.intr_l, self.distort_l,
                                                                                     self.intr_r, self.distort_r,
                                                                                     size,
                                                                                     criteria=stereo_calib_criteria,
                                                                                     flags=stereo_calib_flags)
            pass
        else:
            raise NotImplementedError
        print('-- left camera matrix:\n', self.intr_l)
        print('-- left distortion coeffs:', self.distort_l)
        print('-- right camera matrix:\n', self.intr_r)
        print('-- right distortion coeffs:', self.distort_r)
        print('-- R:\n', self.R)
        print('-- T:\n', self.t)
        manual_rms, manual_left, manual_right = self.verify_stereo_reprojection_error(
            pts_world,
            pts_img_l,
            pts_img_r
        )
        print(f'-- OpenCV stereo reprojection error: {self.reproj_err_stereo}')
        print(f'-- Manual stereo reprojection error: {manual_rms}')
        # ====================== Draw reprojection overlay ======================
        reproj_dir = os.path.join(dir_l, '..', f'reproject_overlay_{args.model}')
        os.makedirs(reproj_dir, exist_ok=True)

        all_reproj_l, all_reproj_r = self.compute_all_reprojected_corners_from_stereo(
            pts_world
        )
        for i in range(len(pts_world)):
            img_l = cv2.imread(images_l[i], cv2.IMREAD_GRAYSCALE)
            img_r = cv2.imread(images_r[i], cv2.IMREAD_GRAYSCALE)

            self.draw_reproject_overlay(
                img_l,
                pts_img_l[i],
                all_reproj_l[i],
                os.path.join(reproj_dir, f'{i + 1:03}-left-overlay.png')
            )

            self.draw_reproject_overlay(
                img_r,
                pts_img_r[i],
                all_reproj_r[i],
                os.path.join(reproj_dir, f'{i + 1:03}-right-overlay.png')
            )

        # ====================== Draw all corners distribution ======================
        reproj_dir = os.path.join(dir_l, '..', f'reproject_distribution_{args.model}')
        os.makedirs(reproj_dir, exist_ok=True)

        image_size_l = (self.width_l, self.height_l)
        image_size_r = (self.width_r, self.height_r)

        self.draw_all_corners_distribution(
            image_size_l,
            pts_img_l,
            all_reproj_l,
            os.path.join(reproj_dir, 'corner_distribution_left.png'),
            title='left camera corner distribution'
        )

        self.draw_all_corners_distribution(
            image_size_r,
            pts_img_r,
            all_reproj_r,
            os.path.join(reproj_dir, 'corner_distribution_right.png'),
            title='right camera corner distribution'
        )

        if args.model == 'pinhole':
            per_view_errors = np.asarray(self.perViewErrors)

            per_view_left = per_view_errors[:, 0]
            per_view_right = per_view_errors[:, 1]

        elif args.model == 'fish':
            per_view_left, per_view_right = self.compute_fisheye_per_view_errors(
                pts_world,
                pts_img_l,
                pts_img_r,
                self.rvecs,
                self.tvecs
            )

        else:
            raise NotImplementedError

        self.draw_reprojection_error_bar(
            per_view_left,
            os.path.join(reproj_dir, 'reprojection_error_bar_left.png'),
            title='Left camera RMS reprojection error per image'
        )

        self.draw_reprojection_error_bar(
            per_view_right,
            os.path.join(reproj_dir, 'reprojection_error_bar_right.png'),
            title='Right camera RMS reprojection error per image'
        )

        print(f'-- Save corner distribution images: {os.path.abspath(reproj_dir)}')
        # ====================== Draw calibration pose distribution ======================
        pose_dir = os.path.join(dir_l, '..', f'pose_distribution_{args.model}')
        os.makedirs(pose_dir, exist_ok=True)

        self.draw_pose_distribution_matlab_style(
            R_l,
            t_l,
            row,
            col,
            block_size,
            os.path.join(pose_dir, f'left_{args.pose_view}_pose_distribution.png'),
            pose_view=args.pose_view
        )

        self.draw_pose_distribution_matlab_style(
            R_r,
            t_r,
            row,
            col,
            block_size,
            os.path.join(pose_dir, f'right_{args.pose_view}_pose_distribution.png'),
            pose_view=args.pose_view
        )

        print(f'-- Save pose distribution images: {os.path.abspath(pose_dir)}')
        # ==============================================================================

        print(f'-- Save reprojection overlay images: {os.path.abspath(reproj_dir)}')
        # =====================================================================

        self.calc_map()
        print('-- ======================= Stereo Calib End =======================')

    def load_json_lh(self, path_json):
        with open(path_json, 'r', encoding='utf-8') as f:
            calib = json.load(f)

        self.width_l, self.height_l = int(calib['width']), int(calib['height'])
        self.width_r, self.height_r = int(calib['width']), int(calib['height'])

        self.intr_l = np.array([
            [float(calib['camera_matrix_left']['data'][0]), float(calib['camera_matrix_left']['data'][1]),
             float(calib['camera_matrix_left']['data'][2])],
            [float(calib['camera_matrix_left']['data'][3]), float(calib['camera_matrix_left']['data'][4]),
             float(calib['camera_matrix_left']['data'][5])],
            [float(calib['camera_matrix_left']['data'][6]), float(calib['camera_matrix_left']['data'][7]),
             float(calib['camera_matrix_left']['data'][8])]
        ])
        self.distort_l = np.array([[
            float(calib['distortion_l']['data'][0]),
            float(calib['distortion_l']['data'][1]),
            float(calib['distortion_l']['data'][6]),
            float(calib['distortion_l']['data'][7]),
            float(calib['distortion_l']['data'][2]),
            float(calib['distortion_l']['data'][3]),
            float(calib['distortion_l']['data'][4]),
            float(calib['distortion_l']['data'][5]),
        ]])

        self.intr_r = np.array([
            [float(calib['camera_matrix_right']['data'][0]), float(calib['camera_matrix_right']['data'][1]),
             float(calib['camera_matrix_right']['data'][2])],
            [float(calib['camera_matrix_right']['data'][3]), float(calib['camera_matrix_right']['data'][4]),
             float(calib['camera_matrix_right']['data'][5])],
            [float(calib['camera_matrix_right']['data'][6]), float(calib['camera_matrix_right']['data'][7]),
             float(calib['camera_matrix_right']['data'][8])]
        ])
        self.distort_r = np.array([[
            float(calib['distortion_r']['data'][0]),
            float(calib['distortion_r']['data'][1]),
            float(calib['distortion_r']['data'][6]),
            float(calib['distortion_r']['data'][7]),
            float(calib['distortion_r']['data'][2]),
            float(calib['distortion_r']['data'][3]),
            float(calib['distortion_r']['data'][4]),
            float(calib['distortion_r']['data'][5]),
        ]])
        # 旋转矩阵和平移向量
        self.R = np.array([
            [float(calib['R']['data'][0]), float(calib['R']['data'][1]), float(calib['R']['data'][2])],
            [float(calib['R']['data'][3]), float(calib['R']['data'][4]), float(calib['R']['data'][5])],
            [float(calib['R']['data'][6]), float(calib['R']['data'][7]), float(calib['R']['data'][8])]
        ])
        self.t = np.array([[float(calib['T']['data'][0]) * 1000], [float(calib['T']['data'][1]) * 1000],
                           [float(calib['T']['data'][2]) * 1000]])
        self.calc_map()
        print(f'-- Load [{path_json}] Success!')

    def load_json(self, path_json):
        with open(path_json, 'r', encoding='utf-8') as f:
            calib = json.load(f)

        self.width_l, self.height_l = calib['Left']['Width'], calib['Left']['Height']
        self.width_r, self.height_r = calib['Right']['Width'], calib['Right']['Height']

        self.intr_l = np.array([
            [calib['Left']['Fx'], 0, calib['Left']['Cx']],
            [0, calib['Left']['Fy'], calib['Left']['Cy']],
            [0, 0, 1]
        ])
        self.distort_l = np.array([[calib['Left']['K1'], calib['Left']['K2'],
                                    calib['Left']['P1'], calib['Left']['P2'], calib['Left']['K3'],
                                    calib['Left']['K4'], calib['Left']['K5'], calib['Left']['K6']
                                    ]])

        self.intr_r = np.array([
            [calib['Right']['Fx'], 0, calib['Right']['Cx']],
            [0, calib['Right']['Fy'], calib['Right']['Cy']],
            [0, 0, 1]
        ])
        self.distort_r = np.array([[calib['Right']['K1'], calib['Right']['K2'],
                                    calib['Right']['P1'], calib['Right']['P2'], calib['Right']['K3'],
                                    calib['Right']['K4'], calib['Right']['K5'], calib['Right']['K6']
                                    ]])
        # 旋转矩阵和平移向量
        self.R = np.array(calib['Rotate'])
        self.t = np.array(calib['Trans'])
        self.calc_map()
        print(f'-- Load [{path_json}] Success!')

    def extract_list_from_line(self, line):
        list_str = re.search(r'\[.*\]', line).group(0)
        return ast.literal_eval(list_str)

    def get_intrinsic_matrix(self, params):
        fx, fy, cx, cy = params
        return np.array([
            [fx, 0, cx],
            [0, fy, cy],
            [0, 0, 1]
        ])

    def load_yaml(self, path_yaml):
        # 读取YAML文件
        intrinsics_cam0 = None
        distortion_cam0 = None
        intrinsics_cam1 = None
        distortion_cam1 = None
        T_cn_cnm1 = []
        reading_T = False
        with open(path_yaml, 'r') as f:
            lines = f.readlines()

            for line in lines:
                line = line.strip()
                if line.startswith('intrinsics:'):
                    values = self.extract_list_from_line(line)
                    if intrinsics_cam0 is None:
                        intrinsics_cam0 = values
                    else:
                        intrinsics_cam1 = values
                elif line.startswith('distortion_coeffs:'):
                    values = self.extract_list_from_line(line)
                    if distortion_cam0 is None:
                        distortion_cam0 = values
                    else:
                        distortion_cam1 = values
                elif line.startswith('resolution:'):
                    values = self.extract_list_from_line(line)
                    self.width_l, self.height_l = values[0], values[1]
                    self.width_r, self.height_r = values[0], values[1]
                elif line.startswith('T_cn_cnm1:'):
                    reading_T = True  # 启动读取矩阵的标志
                    T_cn_cnm1 = []  # 清空之前的内容
                elif reading_T:
                    if line.startswith('- ['):
                        row = self.extract_list_from_line(line)
                        T_cn_cnm1.append(row)
                        if len(T_cn_cnm1) == 4:
                            reading_T = False  # 读取完毕
        self.intr_l = self.get_intrinsic_matrix(intrinsics_cam0)
        self.intr_r = self.get_intrinsic_matrix(intrinsics_cam1)
        self.distort_l = np.array(distortion_cam0)
        self.distort_r = np.array(distortion_cam1)
        T = np.array(T_cn_cnm1)
        # 旋转矩阵和平移向量
        self.R = np.array(T[:3, :3])
        self.t = np.array(T[:3, -1] * 1000)
        self.calc_map()
        print(f'-- Load [{path_yaml}] Success!')

    def load_yaml_aceii(self, file_path):
        with open(file_path, "r", encoding="utf-8") as f:
            # 直接使用 YAML 加载
            data = yaml.safe_load(f)

        # 把 YAML 加载出来的列表/嵌套列表转换为 numpy 数组
        K_left = np.array(data["左立体内参矩阵"])
        D_left = np.array(data["左立体畸变系数"][0])  # 注意：它是一个包含一个列表的列表
        K_right = np.array(data["右立体内参矩阵"])
        D_right = np.array(data["右立体畸变系数"][0])
        R = np.array(data["外参旋转矩阵"])
        T = np.array([row[0] for row in data["外参平移矩阵"]])

        self.width_l, self.height_l = 2592, 1944
        self.width_r, self.height_r = 2592, 1944
        self.intr_l = K_left
        self.intr_r = K_right
        self.distort_l = D_left
        self.distort_r = D_right
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_yaml_cv(self, file_path):
        fs = cv2.FileStorage(file_path, cv2.FILE_STORAGE_READ)

        if not fs.isOpened():
            raise IOError(f"Cannot open file: {file_path}")

        # 读取数值（标量）
        # stereo_rms = fs.getNode("Stereo RMS").real()
        # epl_rms = fs.getNode("Epl RMS").real()
        # intrinsic1_rms = fs.getNode("Intrinsic1 RMS").real()
        # intrinsic2_rms = fs.getNode("Intrinsic2 RMS").real()

        # 读取矩阵
        image_width = int(fs.getNode("image_width").real())
        image_height = int(fs.getNode("image_height").real())
        M1 = fs.getNode("M1").mat()
        D1 = fs.getNode("D1").mat()
        # D1 = D1[:8, :]
        M2 = fs.getNode("M2").mat()
        D2 = fs.getNode("D2").mat()
        # D2 = D2[:8, :]
        R = fs.getNode("R").mat()
        T = fs.getNode("T").mat()
        # R1 = fs.getNode("R1").mat()
        # R2 = fs.getNode("R2").mat()
        # P1 = fs.getNode("P1").mat()
        # P2 = fs.getNode("P2").mat()

        fs.release()

        self.width_l, self.height_l = image_width, image_height
        self.width_r, self.height_r = image_width, image_height
        print(f'!!!! {self.width_l} {self.height_l} !!!!')
        print(f'!!!! {self.width_r} {self.height_r} !!!!')
        # self.width_l, self.height_l = 1920, 1536
        # self.width_r, self.height_r = 1920, 1536
        self.intr_l = M1
        self.intr_r = M2
        self.distort_l = D1
        self.distort_r = D2
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_yaml_yg(self, file_path):
        """
        读取双目标定结果文件，返回所有主要矩阵（内参、畸变、外参、校正矩阵）。
        """
        with open(file_path, 'r') as f:
            data = yaml.safe_load(f)

        stereo = data["stereo_calibration"]

        # 左右相机
        left = stereo["left_camera"]
        right = stereo["right_camera"]

        # 读取矩阵
        K_left = np.array(left["intrinsic_matrix"])
        D_left = np.array(left["distortion_coefficients"]).flatten()

        K_right = np.array(right["intrinsic_matrix"])
        D_right = np.array(right["distortion_coefficients"]).flatten()

        # 外参
        stereo_data = stereo["stereo"]
        R = np.array(stereo_data["rotation_matrix"])
        T = np.array(stereo_data["translation_vector"]).flatten()

        # 校正矩阵
        rectification = stereo["rectification"]
        # R_l = np.array(rectification["R_l"])
        # R_r = np.array(rectification["R_r"])

        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
        print(f'!!!! {self.width_l} {self.height_l} !!!!')
        print(f'!!!! {self.width_r} {self.height_r} !!!!')
        # self.width_l, self.height_l = 1920, 1536
        # self.width_r, self.height_r = 1920, 1536
        self.intr_l = K_left
        self.intr_r = K_right
        self.distort_l = D_left
        self.distort_r = D_right
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_eeprom_txt(self, file_path):
        with open(file_path, 'r') as f:
            text = f.read()

        # 匹配形如 “Kl : [ ... ]” 的块
        pattern = r'(\w+)\s*:\s*\[([^\]]+)\]'
        matches = re.findall(pattern, text)

        matrices = {}
        # 改进正则：支持科学计数法，如 1.23e-05
        num_pattern = re.compile(r'-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?')

        for name, content in matches:
            rows = [r.strip() for r in content.split(';') if r.strip()]
            mat = [list(map(float, num_pattern.findall(row))) for row in rows]
            arr = np.array(mat)
            matrices[name] = arr
        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
        print(f'!!!! {self.width_l} {self.height_l} !!!!')
        print(f'!!!! {self.width_r} {self.height_r} !!!!')
        self.intr_l = matrices['Kl']
        self.intr_r = matrices['Kr']
        self.distort_l = matrices['Dl']
        self.distort_r = matrices['Dr']
        self.R = matrices['R_rl']
        self.t = matrices['t_rl']
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_txt_senyun(self, file_path):
        """
        稳健解析标定文本文件，返回：
          K0 (3x3), D0 (4x1), K1 (3x3), D1 (4x1), R (3x3), T (3x1)
        解析策略：
          1) 先尝试精确匹配 "KEY = number"
          2) 若未匹配，则取该行最后一个浮点数（处理注释/括号里的像素值）
        """
        # 需要读取的键
        keys = [
            "CAM0_fx", "CAM0_fy", "CAM0_cx", "CAM0_cy",
            "CAM1_fx", "CAM1_fy", "CAM1_cx", "CAM1_cy",
            "CAM0_k1", "CAM0_k2", "CAM0_k3", "CAM0_k4",
            "CAM1_k1", "CAM1_k2", "CAM1_k3", "CAM1_k4",
        ]
        data = {k: None for k in keys}

        R = np.zeros((3, 3), dtype=float)
        T = np.zeros((3, 1), dtype=float)

        # 正则：严格的 key = value（支持科学计数法）
        strict_re = lambda key: re.compile(rf"^\s*{re.escape(key)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)")
        # 正则：行中所有浮点数（包括整数）
        float_re = re.compile(r"([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)")

        # 预编译 strict regex
        strict_patterns = {k: strict_re(k) for k in keys}

        with open(file_path, "r", encoding="utf-8") as f:
            for raw in f:
                line = raw.strip()

                # 跳过空行
                if not line:
                    continue

                # 精确匹配每个 key
                for k, pat in strict_patterns.items():
                    m = pat.search(line)
                    if m:
                        try:
                            data[k] = float(m.group(1))
                        except ValueError:
                            data[k] = None
                        # 一旦用 strict 匹配到，就不在该行继续对同一 key 使用后备策略（但其它 key 仍可匹配）
                        # 注意不要 break，因为其它 key 可能也在同一行（极少见）

                # 如果行以 R[ 开头，解析 R[i,j] = value（或没有 = 时取最后一个数）
                if line.startswith("R["):
                    m = re.search(r"R\[(\d),(\d)\]\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", line)
                    if m:
                        i = int(m.group(1));
                        j = int(m.group(2))
                        R[i, j] = float(m.group(3))
                    else:
                        # fallback: 取行中所有数的最后一个
                        nums = float_re.findall(line)
                        if nums:
                            i_j = re.search(r"R\[(\d),(\d)\]", line)
                            if i_j:
                                i = int(i_j.group(1));
                                j = int(i_j.group(2))
                                R[i, j] = float(nums[-1])

                # 解析 T[i,0]
                elif line.startswith("T["):
                    m = re.search(r"T\[(\d),0\]\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", line)
                    if m:
                        i = int(m.group(1))
                        T[i, 0] = float(m.group(2))
                    else:
                        nums = float_re.findall(line)
                        i_m = re.search(r"T\[(\d),0\]", line)
                        if nums and i_m:
                            i = int(i_m.group(1))
                            T[i, 0] = float(nums[-1])

                # 对于其它可能包含数值但未被 strict 匹配的 key，使用后备：如果行以 key 开头但未严格匹配，
                # 则取行内最后一个浮点数（处理带注释或括号的情况）
                else:
                    for k in keys:
                        if line.startswith(k) and data[k] is None:
                            nums = float_re.findall(line)
                            if nums:
                                # 取最后一个出现的数（通常是我们想要的像素/值）
                                try:
                                    data[k] = float(nums[-1])
                                except ValueError:
                                    data[k] = None

        # 校验必需项是否读取到，若没有则抛出有意义的错误
        missing = [k for k, v in data.items() if v is None]
        if missing:
            # 只列出前几个避免过长
            raise ValueError(f"以下参数未能解析，请检查文件格式或行内容：{missing[:10]} (共 {len(missing)})")

        # 构造 K 和 D
        K0 = np.array([[data["CAM0_fx"], 0.0, data["CAM0_cx"]],
                       [0.0, data["CAM0_fy"], data["CAM0_cy"]],
                       [0.0, 0.0, 1.0]], dtype=float)

        K1 = np.array([[data["CAM1_fx"], 0.0, data["CAM1_cx"]],
                       [0.0, data["CAM1_fy"], data["CAM1_cy"]],
                       [0.0, 0.0, 1.0]], dtype=float)

        D0 = np.array([[data["CAM0_k1"]], [data["CAM0_k2"]], [data["CAM0_k3"]], [data["CAM0_k4"]]], dtype=float)
        D1 = np.array([[data["CAM1_k1"]], [data["CAM1_k2"]], [data["CAM1_k3"]], [data["CAM1_k4"]]], dtype=float)

        self.width_l, self.height_l = 2064, 1552
        self.width_r, self.height_r = 2064, 1552
        print(f'!!!! {self.width_l} {self.height_l} !!!!')
        print(f'!!!! {self.width_r} {self.height_r} !!!!')
        self.intr_l = K0
        self.intr_r = K1
        self.distort_l = D0
        self.distort_r = D1
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_ini_lh(self, file_path):
        """
            读取标定 txt 文件，返回：
            K_left, D_left, K_right, D_right, R, T
            """

        # ---------- 读取 key=value ----------
        params = {}
        with open(file_path, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or '=' not in line:
                    continue
                k, v = line.split('=')
                params[k] = float(v)

        # ---------- 内参 ----------
        K_left = np.array([
            [params['Lfx'], 0.0, params['Lcx']],
            [0.0, params['Lfy'], params['Lcy']],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        K_right = np.array([
            [params['Rfx'], 0.0, params['Rcx']],
            [0.0, params['Rfy'], params['Rcy']],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        # ---------- 畸变参数（OpenCV Rational Model） ----------
        D_left = np.array([
            params['Lk1'],
            params['Lk2'],
            params['Lp1'],
            params['Lp2'],
            params['Lk3'],
            params['Lk4'],
            params['Lk5'],
            params['Lk6']
        ], dtype=np.float64)

        D_right = np.array([
            params['Rk1'],
            params['Rk2'],
            params['Rp1'],
            params['Rp2'],
            params['Rk3'],
            params['Rk4'],
            params['Rk5'],
            params['Rk6']
        ], dtype=np.float64)

        # ---------- 外参 ----------
        R = np.array([
            [params['LRr11'], params['LRr12'], params['LRr13']],
            [params['LRr21'], params['LRr22'], params['LRr23']],
            [params['LRr31'], params['LRr32'], params['LRr33']]
        ], dtype=np.float64)

        T = np.array([
            [params['LRtx']],
            [params['LRty']],
            [params['LRtz']]
        ], dtype=np.float64)

        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
        print(f'!!!! {self.width_l} {self.height_l} !!!!')
        print(f'!!!! {self.width_r} {self.height_r} !!!!')
        self.intr_l = K_left
        self.intr_r = K_right
        self.distort_l = D_left
        self.distort_r = D_right
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')


if __name__ == '__main1__':
    print('=> =================== 1 ====================')
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\0925-zed-mini\calib.json'
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\calib_lh_20240926\json\m.json'
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\calib_lh_20240926\Rectification\calib.json'
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\1018-lh-1\stereo_4_1_lh_1018.json'  # rectified fx: 468.224548, fy: 468.224548, cx: 648.605103, cy: 298.273071, base_line: :0.069716
    # calib_file_path = r'D:\VirtualBoxShare\0_ros2bag\data0\stereo_livox_imu_bag_20250529_1_ros1-camchain-imucam.yaml'
    # calib_file_path = r'C:\Users\zhikang.zeng\Pictures\Saved Pictures\test\UCO00085_1T02D256B00010.yml'
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\19_132gs_lidar\2025-10-13\outdoor_data\02D010255C0020_rational.yaml'
    # calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\19_132gs_lidar\2025-10-13\new.yaml'
    # calib_file_path = r'eeprom.txt'
    # calib_file_path = r'E:\8_LH_JSJH\calib_opencv_20260106_1088\raw\StereoCalib.ini'
    calib_file_path = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\15_senyun\20260115\senyun_data_20260115\stereo_fish_senyun.yaml'
    # raw_dir = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\15_senyun\20250711'
    # calib_file_path = r'D:\VirtualBoxShare\stereo_imu_lidar_calib_20250724\2_stereo_calib\stereo_fish_gz_20250724.yaml'
    print(f'=>=== Load calib json: {calib_file_path}')
    sc = StereoCalib()
    # sc.load_yaml(calib_file_path)
    sc.load_yaml_cv(calib_file_path)
    # sc.load_txt_senyun(calib_file_path)
    # sc.load_yaml_yg(calib_file_path)
    # sc.load_json(calib_file_path)
    # sc.load_eeprom_txt(calib_file_path)
    print('-- left camera matrix:\n', sc.intr_l)
    print('-- left distortion coeffs:', sc.distort_l)
    print('-- right camera matrix:\n', sc.intr_r)
    print('-- right distortion coeffs:', sc.distort_r)
    print('-- R:\n', sc.R)
    print('-- T:\n', sc.t)
    sc.prt_stereo_param()
    # sc.save_yaml(r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\calib_lh_20240926\Rectification\stereo_8_lh.yaml')
    # sc.save_json(r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\depth-analyse\230ai-stereo-imgs\stereo_8_custom.json')

    raw_dir = r'D:\3_HoBot\3_RDK_X3_X5\14_Stereo\15_senyun\20260115\senyun_data_20260115\ispout_2064x1552'
    print('=> =================== 2 ====================')
    # for raw_filename in os.listdir(raw_dir):
    #     print('=> =================================')
    #     if 'depth' in raw_filename: continue
    #     if not raw_filename.endswith(('.png', '.jpg')): continue
    #     print(f'=> {raw_filename}')
    #     raw_filepath = os.path.join(raw_dir, raw_filename)
    #     raw_img = cv2.imread(raw_filepath, cv2.IMREAD_COLOR)
    #     height, width, _ = raw_img.shape
    #     print(f'=> height: {height}, width: {width}')
    #     # left_img = raw_img[height // 2:, :width // 2]
    #     # right_img = raw_img[height // 2:, width // 2:]
    #     left_img = raw_img[:height // 2, :]
    #     right_img = raw_img[height // 2:, :]
    #     os.makedirs(rf'{raw_dir}/../left', exist_ok=True)
    #     os.makedirs(rf'{raw_dir}/../right', exist_ok=True)
    #     cv2.imwrite(rf'{raw_dir}/../left/left{raw_filename[-8:]}', left_img)
    #     cv2.imwrite(rf'{raw_dir}/../right/right{raw_filename[-8:]}', right_img)
    #     print('=> =================================')

    # 极线矫正，注意读入的图像目录
    print('=> =================== 3 ====================')
    left_img_filepaths = []
    right_img_filepaths = []
    for filepath, dirnames, filenames in os.walk(rf'{raw_dir}'):
        for filename in filenames:
            tmp_path = (os.path.join(filepath, filename))
            if ('left' in tmp_path or 'origin_L' in tmp_path) and 'rectify' not in tmp_path and tmp_path.endswith(
                    ('.png', '.jpg')):
                left_img_filepaths.append(tmp_path)
            if ('right' in tmp_path or 'origin_R' in tmp_path) and 'rectify' not in tmp_path and tmp_path.endswith(
                    ('.png', '.jpg')):
                right_img_filepaths.append(tmp_path)

    if 'ud6' in raw_dir:
        left_img_filepaths = left_img_filepaths[10:]
        right_img_filepaths = right_img_filepaths[10:]
    elif 'ud' in raw_dir:
        left_img_filepaths = left_img_filepaths[4:]
        right_img_filepaths = right_img_filepaths[4:]
    assert len(left_img_filepaths) == len(right_img_filepaths)
    for i in range(len(left_img_filepaths)):
        filedir, left_filename = os.path.split(left_img_filepaths[i])
        _, right_filename = os.path.split(right_img_filepaths[i])

        print(f'=> Rectify img: {left_img_filepaths[i]} {right_img_filepaths[i]}')
        img_l = cv2.imread(left_img_filepaths[i], cv2.IMREAD_COLOR)
        img_r = cv2.imread(right_img_filepaths[i], cv2.IMREAD_COLOR)
        # img_l = cv2.rotate(img_l, cv2.ROTATE_90_CLOCKWISE)
        # img_r = cv2.rotate(img_r, cv2.ROTATE_90_CLOCKWISE)
        # img_l = cv2.rotate(img_l, cv2.ROTATE_90_COUNTERCLOCKWISE)
        # img_r = cv2.rotate(img_r, cv2.ROTATE_90_COUNTERCLOCKWISE)
        img_l_rectified, img_r_rectified = sc.rectify_img(img_l, img_r)

        result_dir = os.path.join(filedir, '..', f'rectify_{args.model}')
        os.makedirs(result_dir, exist_ok=True)

        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>06}-left.png'), img_l_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>06}-right.png'), img_r_rectified)
        # cv2.imwrite(os.path.join(result_dir, f'rotate_left{i + 1:>06}.png'), img_l)
        # cv2.imwrite(os.path.join(result_dir, f'rotate_right{i + 1:>06}.png'), img_r)
        # cv2.imwrite(os.path.join(result_dir, f'left{i + 1:>06}.png'), img_l_rectified)
        # cv2.imwrite(os.path.join(result_dir, f'right{i + 1:>06}.png'), img_r_rectified)
        # break

if __name__ == '__main__':
    # python calib.py --raw_dir=D:\3_HoBot\3_RDK_X3_X5\14_Stereo\0925-zed\raw --row=12 --col=9 --block_size=20
    # python calib.py --raw_dir=D:\3_HoBot\3_RDK_X3_X5\14_Stereo\1009-6\raw
    # python calib.py --raw_dir=D:\VirtualBoxShare\stereo_imu_lidar_calib_20250724\2_stereo_calib\calib_yg_gz_20250724\raw --row=21 --col=12 --block_size=60 --model=fish --rect_w=640 --rect_h=352 --fov_scale=0.73
    # python calib.py --raw_dir=D:\3_HoBot\3_RDK_X3_X5\14_Stereo\data\sc1336_raw_720p\raw --row=10 --col=6 --block_size=40 --model=fish
    # 将combine的图像拆分成左右图像
    print('=> =================== 1 ====================')
    assert args.model in ['pinhole', 'fish']
    # =========== 需要设置的参数 ===========
    print(colormsg(f'=> param:'
                   f'=> raw_dir={args.raw_dir}\n'
                   f'=> row={args.row}\n'
                   f'=> col={args.col}\n'
                   f'=> block_size={args.block_size}\n'
                   f'=> left_down={args.left_down}\n'
                   f'=> rect_w={args.rect_w}\n'
                   f'=> rect_h={args.rect_h}\n'
                   f'=> model={args.model}\n'
                   f'=> fov_scale={args.fov_scale}\n'
                   ))
    # =========== 需要设置的参数 ===========
    if os.path.isdir(rf'{args.raw_dir}/../chessboard'):
        shutil.rmtree(rf'{args.raw_dir}/../chessboard')
    if os.path.isdir(rf'{args.raw_dir}/../left'):
        shutil.rmtree(rf'{args.raw_dir}/../left')
    if os.path.isdir(rf'{args.raw_dir}/../right'):
        shutil.rmtree(rf'{args.raw_dir}/../right')
    if os.path.isdir(rf'{args.raw_dir}/../rectify_{args.model}'):
        shutil.rmtree(rf'{args.raw_dir}/../rectify_{args.model}')
    os.makedirs(rf'{args.raw_dir}/../chessboard', exist_ok=True)
    for raw_filename in os.listdir(args.raw_dir):
        print('=> -------------------------------')
        print(f'=> {raw_filename}')
        raw_filepath = os.path.join(args.raw_dir, raw_filename)
        raw_img = cv2.imread(raw_filepath, cv2.IMREAD_GRAYSCALE)
        height, width = raw_img.shape
        print(f'=> height: {height}, width: {width}')
        if args.left_down:
            right_img = raw_img[:height // 2, :]
            left_img = raw_img[height // 2:, :]
            # raise NotImplementedError
        else:
            left_img = raw_img[:height // 2, :]
            right_img = raw_img[height // 2:, :]
            # left_img = raw_img[544*6:544*7, :]
            # right_img = raw_img[544*7:544*8, :]
        os.makedirs(rf'{args.raw_dir}/../left', exist_ok=True)
        os.makedirs(rf'{args.raw_dir}/../right', exist_ok=True)
        cv2.imwrite(rf'{args.raw_dir}/../left/left{raw_filename[-8:]}', left_img)
        cv2.imwrite(rf'{args.raw_dir}/../right/right{raw_filename[-8:]}', right_img)

    # 将标定，注意设置左右图像文件夹和标定板行列以及方块大小，这里是12行9列，每个方块100mm
    print('=> =================== 2 ====================')
    sc = StereoCalib()
    sc.calib(dir_l=rf'{args.raw_dir}/../left', dir_r=rf'{args.raw_dir}/../right', row=args.row, col=args.col,
             block_size=args.block_size)
    sc.prt_stereo_param()
    sc.save_json(rf'{args.raw_dir}/../calib_{args.model}.json')
    sc.save_yaml(rf'{args.raw_dir}/../stereo_{args.model}.yaml')
    sc.save_opencv_yaml(rf'{args.raw_dir}/../stereo_opencv_{args.model}.yaml')

    # 极线矫正，注意读入的图像目录
    print('=> =================== 3 ====================')
    # raw_dir = r'./data/calc_disp-0819/raw'
    # for raw_filename in os.listdir(raw_dir):
    #     print('=> =================================')
    #     print(f'=> {raw_filename[-8:]}')
    #     if 'depth' in raw_filename: continue
    #     raw_filepath = os.path.join(raw_dir, raw_filename)
    #     raw_img = cv2.imread(raw_filepath, cv2.IMREAD_COLOR)
    #     height, width = raw_img.shape
    #     print(f'=> height: {height}, width: {width}')
    #     left_img = raw_img[:height//2, :]
    #     right_img = raw_img[height//2:, :]
    #     os.makedirs(rf'{raw_dir}/../left', exist_ok=True)
    #     os.makedirs(rf'{raw_dir}/../right', exist_ok=True)
    #     cv2.imwrite(rf'{raw_dir}/../left/left{raw_filename[-8:]}', left_img)
    #     cv2.imwrite(rf'{raw_dir}/../right/right{raw_filename[-8:]}', right_img)
    #     print('=> =================================')

    print('=> =================== 4 ====================')
    left_img_filepaths = []
    right_img_filepaths = []
    for filepath, dirnames, filenames in os.walk(rf'{args.raw_dir}/..'):
        # for filepath, dirnames, filenames in os.walk(rf'D:\3_HoBot\3_RDK_X3_X5\19_GZ\19700101_003613'):
        for filename in filenames:
            tmp_path = (os.path.join(filepath, filename))
            if 'left' in tmp_path and 'rectify' not in tmp_path and 'distribution' not in tmp_path:
                left_img_filepaths.append(tmp_path)
            if 'right' in tmp_path and 'rectify' not in tmp_path and 'distribution' not in tmp_path:
                right_img_filepaths.append(tmp_path)

    assert len(left_img_filepaths) == len(right_img_filepaths)
    for i in range(len(left_img_filepaths)):
        filedir, left_filename = os.path.split(left_img_filepaths[i])
        _, right_filename = os.path.split(right_img_filepaths[i])

        print(f'=> Rectify img: {left_img_filepaths[i]} {right_img_filepaths[i]}')
        img_l_rectified, img_r_rectified = sc.rectify_img(left_img_filepaths[i], right_img_filepaths[i])

        result_dir = os.path.join(filedir, '..', f'rectify_{args.model}')
        os.makedirs(result_dir, exist_ok=True)

        # cv2.imwrite(os.path.join(result_dir, f'left{i + 1:>06}.png'), img_l_rectified)
        # cv2.imwrite(os.path.join(result_dir, f'right{i + 1:>06}.png'), img_r_rectified)

        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-left.png'), img_l_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-right.png'), img_r_rectified)
        img_l_rectified = np.where(img_l_rectified == (0, 0, 0), (0, 0, 255), img_l_rectified)
        img_r_rectified = np.where(img_r_rectified == (0, 0, 0), (0, 0, 255), img_r_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-visual-left.png'), img_l_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-visual-right.png'), img_r_rectified)
        # break

    print('=================================================================================')
    if sc.reproj_err_stereo < 0.5:
        print(colormsg(
            '=> The reprojection error is less than 0.5, and the calibration is successful. Please confirm whether the image in the `rectify` directory has been corrected successfully.',
            color='green'))
    else:
        print(colormsg(
            '=> The reprojection error is greater than 0.5, and the calibration failed. Please collect the checkerboard image again..'))
    print('=================================================================================')
