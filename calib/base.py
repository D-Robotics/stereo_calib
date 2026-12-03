# -*- coding: utf-8 -*-
"""标定器基类：共享的标定流程、可视化、指标输出与结果保存。

模型相关的差异点收敛为少量抽象方法：
  - project_points   不同模型的重投影（pinhole / fisheye / omnidir）
  - calibrate        单目 + 双目标定，产出内外参与每帧板位姿
  - calc_map         计算校正映射与 F/B/cx/cy/doffs

其余（角点检测由标定板策略负责、重投影可视化、极线对齐、尺寸校验、
json/yaml/yml 保存）全部在基类中复用。
"""
import ast
import copy
import glob
import json
import math
import os
import re
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import cv2
import numpy as np
import yaml

import matplotlib.pyplot as plt

from .geometry import compute_rectified_3d_points, distance_stats


def detect_model_from_calib_file(path):
    """从标定参数文件推断畸变模型，返回 'pinhole' / 'fish' / 'mei'。

    支持本工具 save_json / save_yaml / save_opencv_yaml 产出的三种文件。
    """
    ext = os.path.splitext(path)[1].lower()
    if ext == '.json':
        with open(path, 'r', encoding='utf-8') as f:
            data = json.load(f)
        model = str(data.get('Stereo', {}).get('Model', 'pinhole')).lower()
        return model if model in ('pinhole', 'fish', 'mei') else 'pinhole'
    if ext in ('.yaml', '.yml'):
        with open(path, 'r', encoding='utf-8') as f:
            content = f.read()
        if 'left_camera_matrix' in content or 'image_width' in content:
            fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
            if not fs.isOpened():
                raise IOError(f'Cannot open file: {path}')
            dm = (fs.getNode('distortion_model').string() or 'pinhole').lower()
            fs.release()
        else:
            lines = [ln for ln in content.splitlines() if not ln.lstrip().startswith('%YAML')]
            data = yaml.safe_load('\n'.join(lines))
            dm = str(data['stereo0']['cam0'].get('distortion_model', 'radtan')).lower()
        if dm in ('equidistant', 'fisheye'):
            return 'fish'
        if dm == 'mei':
            return 'mei'
        return 'pinhole'
    raise ValueError(f'Unsupported calib file: {path}')


def sibling_dir(dir_l, name):
    """图片目录同级的输出目录。

    按字面路径取上一级（os.path.abspath 只做路径归一化，不解析软链接）：图片目录本身是软链接时，
    "<软链接>/.." 会被内核解析到链接目标所在的目录，结果就写到了别处；这里保证与 run_calib.sh
    的结果目录（同样按字面路径取上一级）一致。
    """
    return os.path.join(os.path.dirname(os.path.abspath(dir_l)), name)


@dataclass
class CalibResult:
    """模型标定阶段产出的结果，供后续重投影/位姿可视化使用。"""
    R_l: list
    t_l: list
    R_r: list
    t_r: list
    # 用于重投影校验与可视化的物点/像点（fish 为包装后的 (1,N,3)）
    reproj_world: list
    reproj_img_l: list
    reproj_img_r: list
    # 双目重建后的点（fish/mei 的 aprilgrid 重建），仅 fish+aprilgrid 首次校验用到
    verify_world_stereo: list = field(default=None)
    verify_img_l_stereo: list = field(default=None)
    verify_img_r_stereo: list = field(default=None)
    # 模型标定最终保留的帧索引（mei 会按 omnidir 返回的 idx 过滤部分帧）
    valid_indices: list = field(default=None)


class CalibratorBase(ABC):
    model_name = None  # 'pinhole' | 'fish' | 'mei'，子类覆盖

    def __init__(self, cfg):
        self.cfg = cfg
        self.board = cfg.build_board()

        self.width_l = self.height_l = None
        self.width_r = self.height_r = None
        self.intr_l = self.distort_l = None
        self.intr_r = self.distort_r = None
        self.R = self.t = None
        self.E = self.F = None
        self.rvecs = self.tvecs = None
        self.perViewErrors = None
        self.reproj_err_stereo = None
        self.debug_aprilgrid_object_points = None
        self.fov_scale = None
        self.HFOV = None
        self.VFOV = None
        self.DFOV = None

        # 校正后的参数，可用于视差转深度
        self.Focal = self.B = self.cx = self.cy = self.doffs = None
        # 校正输出尺寸（垂直模式旋转后会与 cfg.rect_w/rect_h 不同）
        self.rectified_size = None

        # 做remap的映射矩阵
        self.map1_l = self.map2_l = None
        self.map1_r = self.map2_r = None

        self.res_calib = None
        self.path_save = None

        # Mei parameters
        self.xi_l = None
        self.xi_r = None
        self.Knew_l = None
        self.Knew_r = None
        self.R1 = None
        self.R2 = None
        self.mei_focal_scale = None

    # ------------------------------------------------------------------
    # 抽象接口
    # ------------------------------------------------------------------
    @abstractmethod
    def project_points(self, obj_pts, rvec, tvec, intr, distort, xi):
        """将 3D 物点投影到图像，返回 (N, 2) 像点。"""

    @abstractmethod
    def calibrate(self, pts_world, pts_img_l, pts_img_r, size, tags_per_frame):
        """单目 + 双目标定，设置内参/畸变/外参，返回 CalibResult。"""

    @abstractmethod
    def calc_map(self):
        """计算校正映射与 F/B/cx/cy/doffs。"""

    # ------------------------------------------------------------------
    # 标定主流程
    # ------------------------------------------------------------------
    def calib(self, dir_l, dir_r):
        print('-- ====================== Stereo Calib Start ======================')
        if self.path_save is None:
            self.path_save = dir_l.replace('left', 'stereo-calib-res.json')

        images_l = sorted(glob.glob(f'{dir_l}/*'))
        images_r = sorted(glob.glob(f'{dir_r}/*'))

        pts_world = []
        pts_img_l = []
        pts_img_r = []
        valid_images_l = []
        valid_images_r = []
        aprilgrid_common_tags_per_frame = []
        skipped_frames = []

        assert len(images_l) > 0
        for i in range(len(images_l)):
            if i == 0 or (i + 1) % 10 == 0:
                print(f'-- 角点检测进度 {i + 1:03}/{len(images_l)}')
            img_l = cv2.imread(images_l[i], cv2.IMREAD_GRAYSCALE)
            img_r = cv2.imread(images_r[i], cv2.IMREAD_GRAYSCALE)
            if img_l is None or img_r is None:
                # 坏文件/断掉的软链接：跳过并记录（否则下一行取 shape 就崩）
                skipped_frames.append(os.path.basename(images_l[i]))
                print(f'-- 角点检测 {i + 1:03}: 跳过 {os.path.basename(images_l[i])}（图像无法读取: '
                      f'{images_l[i] if img_l is None else images_r[i]}）')
                continue

            self.height_l, self.width_l = img_l.shape
            self.height_r, self.width_r = img_r.shape

            show_dir = sibling_dir(dir_l, self.board.name)
            detection = self.board.detect_pair(img_l, img_r, show_dir, i)

            if detection is None:
                # 左右目没有同时看到足够的标定板（AprilGrid 要求共有 tag >= 2），本帧不参与标定
                skipped_frames.append(os.path.basename(images_l[i]))
                print(f'-- 角点检测 {i + 1:03}: 跳过 {os.path.basename(images_l[i])}'
                      f'（左右目未同时检出足够的标定板角点）')
                continue

            pts_world.append(detection.obj_pts)
            pts_img_l.append(detection.img_pts_l)
            pts_img_r.append(detection.img_pts_r)
            valid_images_l.append(images_l[i])
            valid_images_r.append(images_r[i])

            if self.board.name == "aprilgrid":
                aprilgrid_common_tags_per_frame.append(detection.common_tag_ids)

        try:
            cv2.destroyAllWindows()
        except cv2.error:
            # 无 GUI 后端（headless）时 destroyAllWindows 不可用，忽略。
            pass

        print(f'-- 角点检测完成: {len(pts_world)}/{len(images_l)} 帧检出标定板，'
              f'{len(skipped_frames)} 帧跳过' + (f'（{", ".join(skipped_frames)}）' if skipped_frames else ''))

        if len(pts_world) < 5:
            raise RuntimeError(f"Not enough valid stereo calibration frames: {len(pts_world)}")

        size = (self.width_l, self.height_l)

        result = self.calibrate(
            pts_world, pts_img_l, pts_img_r, size, aprilgrid_common_tags_per_frame
        )

        print('-- left camera matrix:\n', self.intr_l)
        print('-- left distortion coeffs:', self.distort_l)
        print('-- right camera matrix:\n', self.intr_r)
        print('-- right distortion coeffs:', self.distort_r)
        print('-- R:\n', self.R)
        print('-- T:\n', self.t)

        self._visualize_reprojection_and_pose(
            result, valid_images_l, valid_images_r, dir_l
        )

        self.calc_map()
        print('-- ======================= Stereo Calib End =======================')

    def _visualize_reprojection_and_pose(
            self, result, valid_images_l, valid_images_r, dir_l):
        if self.board.name == "aprilgrid" and self.model_name == "fish" \
                and result.verify_world_stereo is not None:
            manual_rms, manual_left, manual_right, _, _ = self.verify_stereo_reprojection_error(
                result.verify_world_stereo,
                result.verify_img_l_stereo,
                result.verify_img_r_stereo
            )
        else:
            manual_rms, manual_left, manual_right, _, _ = self.verify_stereo_reprojection_error(
                result.reproj_world,
                result.reproj_img_l,
                result.reproj_img_r
            )

        manual_rms_all, manual_left_all, manual_right_all, mean_left_l2, mean_right_l2 = \
            self.verify_stereo_reprojection_error(
                result.reproj_world,
                result.reproj_img_l,
                result.reproj_img_r
            )

        print(f'-- OpenCV stereo reprojection error: {self.reproj_err_stereo}')
        print(f'-- Manual left reprojection error : {mean_left_l2:.6f}')
        print(f'-- Manual right reprojection error: {mean_right_l2:.6f}')
        print(f'-- Manual stereo reprojection error: {manual_rms}')
        print(f'-- Manual all stereo reprojection error: {manual_rms_all}')

        # ====================== Draw reprojection overlay ======================
        reproj_dir = sibling_dir(dir_l, f'reproject_overlay_{self.model_name}')
        os.makedirs(reproj_dir, exist_ok=True)

        all_reproj_l, all_reproj_r = self.compute_all_reprojected_corners_from_stereo(
            result.reproj_world
        )

        if result.valid_indices is not None:
            valid_l = [valid_images_l[k] for k in result.valid_indices]
            valid_r = [valid_images_r[k] for k in result.valid_indices]
        else:
            valid_l = valid_images_l
            valid_r = valid_images_r

        for i in range(len(result.reproj_world)):
            img_l = cv2.imread(valid_l[i], cv2.IMREAD_GRAYSCALE)
            img_r = cv2.imread(valid_r[i], cv2.IMREAD_GRAYSCALE)

            base_l = os.path.splitext(os.path.basename(valid_l[i]))[0]
            base_r = os.path.splitext(os.path.basename(valid_r[i]))[0]

            self.draw_reproject_overlay(
                img_l,
                result.reproj_img_l[i],
                all_reproj_l[i],
                os.path.join(reproj_dir, f'{i + 1:03}-{base_l}-left-overlay.png'),
                error_threshold=self.cfg.reproj_spec
            )

            self.draw_reproject_overlay(
                img_r,
                result.reproj_img_r[i],
                all_reproj_r[i],
                os.path.join(reproj_dir, f'{i + 1:03}-{base_r}-right-overlay.png'),
                error_threshold=self.cfg.reproj_spec
            )

        # ====================== Draw all corners distribution ======================
        reproj_dir = sibling_dir(dir_l, f'reproject_distribution_{self.model_name}')
        os.makedirs(reproj_dir, exist_ok=True)

        image_size_l = (self.width_l, self.height_l)
        image_size_r = (self.width_r, self.height_r)

        self.draw_all_corners_distribution(
            image_size_l,
            result.reproj_img_l,
            all_reproj_l,
            os.path.join(reproj_dir, 'corner_distribution_left.png'),
            title='left camera corner distribution',
            stereo_rms=manual_rms_all
        )

        self.draw_all_corners_distribution(
            image_size_r,
            result.reproj_img_r,
            all_reproj_r,
            os.path.join(reproj_dir, 'corner_distribution_right.png'),
            title='right camera corner distribution',
            stereo_rms=manual_rms_all
        )

        per_view_left, per_view_right = self.compute_per_view_errors(
            result.reproj_world,
            result.reproj_img_l,
            result.reproj_img_r
        )

        bar_ymax = max(
            float(np.max(per_view_left)),
            float(np.max(per_view_right)),
            1.0
        )
        bar_ymax = math.ceil(bar_ymax * 10) / 10.0

        self.draw_reprojection_error_bar(
            per_view_left,
            os.path.join(reproj_dir, 'reprojection_error_bar_left.png'),
            title='Left camera RMS reprojection error per image',
            ymax=bar_ymax
        )

        self.draw_reprojection_error_bar(
            per_view_right,
            os.path.join(reproj_dir, 'reprojection_error_bar_right.png'),
            title='Right camera RMS reprojection error per image',
            ymax=bar_ymax
        )

        self.draw_reprojection_error_lr_compare(
            per_view_left,
            per_view_right,
            os.path.join(reproj_dir, 'reprojection_error_lr_compare.png'),
            title='Left vs Right RMS reprojection error per image',
            ymax=bar_ymax
        )

        # 逐帧误差表：左右目不同步、拍摄时板子在动、遮挡等问题的帧会明显偏大，便于挑出来剔除
        self.report_per_frame_errors(per_view_left, per_view_right, valid_images_l, result.valid_indices, reproj_dir)

        print(f'-- Save corner distribution images: {os.path.abspath(reproj_dir)}')

        # ====================== Draw calibration pose distribution ======================
        pose_dir = sibling_dir(dir_l, f'pose_distribution_{self.model_name}')
        os.makedirs(pose_dir, exist_ok=True)

        pose_rows, pose_cols, pose_block_size = self.board.pose_params()

        self.draw_pose_distribution_matlab_style(
            result.R_l,
            result.t_l,
            pose_rows,
            pose_cols,
            pose_block_size,
            os.path.join(pose_dir, f'left_{self.cfg.pose_view}_pose_distribution.png'),
            pose_view=self.cfg.pose_view
        )

        self.draw_pose_distribution_matlab_style(
            result.R_r,
            result.t_r,
            pose_rows,
            pose_cols,
            pose_block_size,
            os.path.join(pose_dir, f'right_{self.cfg.pose_view}_pose_distribution.png'),
            pose_view=self.cfg.pose_view
        )

        print(f'-- Save pose distribution images: {os.path.abspath(pose_dir)}')
        print(f'-- Save reprojection overlay images: {os.path.abspath(reproj_dir)}')

    def compute_per_view_errors(self, object_points, image_points_l, image_points_r):
        """计算左右相机每帧 RMS 重投影误差（fish/mei 通用，pinhole 覆盖）。"""
        per_view_left = []
        per_view_right = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        xi_l = getattr(self, "xi_l", None)
        xi_r = getattr(self, "xi_r", None)

        for obj_pts, img_l, img_r, rvec_l, tvec_l in zip(
                object_points, image_points_l, image_points_r, self.rvecs, self.tvecs):

            img_l_2d = np.asarray(img_l).reshape(-1, 2)
            img_r_2d = np.asarray(img_r).reshape(-1, 2)

            rvec_l = np.asarray(rvec_l, dtype=np.float64).reshape(3, 1)
            tvec_l = np.asarray(tvec_l, dtype=np.float64).reshape(3, 1)

            reproj_l = self.project_points(
                obj_pts, rvec_l, tvec_l, self.intr_l, self.distort_l, xi_l
            )

            rvec_r, tvec_r = cv2.composeRT(rvec_l, tvec_l, rvec_lr, t_lr)[:2]

            reproj_r = self.project_points(
                obj_pts, rvec_r, tvec_r, self.intr_r, self.distort_r, xi_r
            )

            diff_l = img_l_2d - np.asarray(reproj_l).reshape(-1, 2)
            diff_r = img_r_2d - np.asarray(reproj_r).reshape(-1, 2)

            rms_l = np.sqrt(np.sum(diff_l ** 2) / diff_l.shape[0])
            rms_r = np.sqrt(np.sum(diff_r ** 2) / diff_r.shape[0])

            per_view_left.append(rms_l)
            per_view_right.append(rms_r)

        return np.array(per_view_left), np.array(per_view_right)

    def report_per_frame_errors(self, per_view_left, per_view_right, valid_images_l, valid_indices, save_dir):
        """打印并保存逐帧 RMS 重投影误差，标出明显偏大的帧，并列出没进入优化的帧。

        逐帧误差用的是双目联合估计的板位姿，所以某一帧左右目观测不一致（左右目不同步、拍的时候
        板子在动、遮挡/模糊）时，这一帧的残差会明显大于其他帧。判据：该帧左/右 RMS 的较大值
        > max(3 x 各帧中位数, 2 x 合格线)。只做提示、不自动剔除——剔不剔由人看着数据决定。
        valid_indices：进入优化的帧在 valid_images_l 里的下标（cv2.omnidir 会剔除初始位姿估计失败的帧）；
        None 表示全部参与。
        """
        left = np.asarray(per_view_left, dtype=np.float64).ravel()
        right = np.asarray(per_view_right, dtype=np.float64).ravel()
        worst = np.maximum(left, right)
        median = float(np.median(worst)) if worst.size else 0.0
        thr = max(3.0 * median, 2.0 * self.cfg.reproj_spec)

        if valid_indices is not None:
            used_of = {int(k): j for j, k in enumerate(valid_indices)}
        else:
            used_of = {i: i for i in range(len(left))}

        lines = ['-- 逐帧重投影 RMS 误差（px）: 序号 文件 | 左 | 右 | 判读']
        n_flag = 0
        dropped = []
        self.per_frame_flagged = []
        for i, path in enumerate(valid_images_l):
            name = os.path.basename(path)
            if i not in used_of:
                dropped.append(name)
                lines.append(f'--   {i + 1:03} {name} |   -   |   -   | 未进入优化：初始位姿估计失败，被 OpenCV 剔除')
                continue
            j = used_of[i]
            flag = bool(worst[j] > thr)
            n_flag += int(flag)
            if flag:
                self.per_frame_flagged.append(name)
            lines.append(
                f'--   {i + 1:03} {name} | {left[j]:.3f} | {right[j]:.3f} | '
                + ('明显偏大：左右目不一致，建议核对后剔除' if flag else '')
            )
        for line in lines:
            print(line)
        print(f'-- 进入优化的帧: {len(used_of)}/{len(valid_images_l)}'
              + (f'（被剔除: {", ".join(dropped)}）' if dropped else ''))
        print(f'-- 逐帧判读阈值 {thr:.3f} px（3 x 各帧中位数 {median:.3f} 与 2 x 合格线 '
              f'{2 * self.cfg.reproj_spec:g} 取大）；{n_flag}/{len(used_of)} 帧明显偏大')
        with open(os.path.join(save_dir, 'per_frame_reprojection.txt'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + '\n')
            f.write(f'-- used {len(used_of)}/{len(valid_images_l)}\n-- threshold {thr:.6f}\n')

    # ------------------------------------------------------------------
    # 重投影与位姿可视化
    # ------------------------------------------------------------------
    def compute_all_reprojected_corners_from_stereo(self, object_points):
        """Compute reprojected corners using final stereo calibration poses."""
        all_reproj_l = []
        all_reproj_r = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        xi_l = getattr(self, "xi_l", None)
        xi_r = getattr(self, "xi_r", None)

        for obj_pts, rvec_l, tvec_l in zip(object_points, self.rvecs, self.tvecs):
            rvec_l = np.asarray(rvec_l, dtype=np.float64).reshape(3, 1)
            tvec_l = np.asarray(tvec_l, dtype=np.float64).reshape(3, 1)

            rvec_r, tvec_r = cv2.composeRT(rvec_l, tvec_l, rvec_lr, t_lr)[:2]

            corners_reproj_l = self.project_points(
                obj_pts, rvec_l, tvec_l, self.intr_l, self.distort_l, xi_l
            )
            corners_reproj_r = self.project_points(
                obj_pts, rvec_r, tvec_r, self.intr_r, self.distort_r, xi_r
            )

            all_reproj_l.append(corners_reproj_l)
            all_reproj_r.append(corners_reproj_r)

        return all_reproj_l, all_reproj_r

    def verify_stereo_reprojection_error(
            self, object_points, image_points_l, image_points_r):
        """Verify stereo reprojection RMS error using self.rvecs/self.tvecs."""
        total_sq_err = 0.0
        total_points = 0

        per_view_left = []
        per_view_right = []
        all_err_left = []
        all_err_right = []

        R_lr = self.R
        t_lr = self.t.reshape(3, 1)
        rvec_lr, _ = cv2.Rodrigues(R_lr)

        xi_l = getattr(self, "xi_l", None)
        xi_r = getattr(self, "xi_r", None)

        for obj_pts, img_l, img_r, rvec_l, tvec_l in zip(
                object_points, image_points_l, image_points_r, self.rvecs, self.tvecs):

            rvec_l = np.asarray(rvec_l, dtype=np.float64).reshape(3, 1)
            tvec_l = np.asarray(tvec_l, dtype=np.float64).reshape(3, 1)

            rvec_r, tvec_r = cv2.composeRT(rvec_l, tvec_l, rvec_lr, t_lr)[:2]

            reproj_l = self.project_points(
                obj_pts, rvec_l, tvec_l, self.intr_l, self.distort_l, xi_l
            )
            reproj_r = self.project_points(
                obj_pts, rvec_r, tvec_r, self.intr_r, self.distort_r, xi_r
            )

            img_l_2d = np.asarray(img_l, dtype=np.float64).reshape(-1, 2)
            img_r_2d = np.asarray(img_r, dtype=np.float64).reshape(-1, 2)

            reproj_l_2d = np.asarray(reproj_l, dtype=np.float64).reshape(-1, 2)
            reproj_r_2d = np.asarray(reproj_r, dtype=np.float64).reshape(-1, 2)

            diff_l = img_l_2d - reproj_l_2d
            diff_r = img_r_2d - reproj_r_2d

            all_err_left.extend(np.linalg.norm(diff_l, axis=1).tolist())
            all_err_right.extend(np.linalg.norm(diff_r, axis=1).tolist())

            sq_err_l = np.sum(diff_l ** 2)
            sq_err_r = np.sum(diff_r ** 2)

            n = np.asarray(obj_pts).reshape(-1, 3).shape[0]

            rms_l = np.sqrt(sq_err_l / n)
            rms_r = np.sqrt(sq_err_r / n)

            per_view_left.append(rms_l)
            per_view_right.append(rms_r)

            total_sq_err += sq_err_l + sq_err_r
            total_points += 2 * n

        manual_stereo_rms = np.sqrt(total_sq_err / total_points)

        mean_left_l2 = float(np.mean(all_err_left))
        mean_right_l2 = float(np.mean(all_err_right))

        return manual_stereo_rms, np.array(per_view_left), np.array(per_view_right), \
            mean_left_l2, mean_right_l2

    def draw_reproject_overlay(
            self, img_gray, corners_detected, corners_reproj, save_path, error_threshold=0.5):
        """Draw detected/reprojected corners and highlight large reprojection errors."""
        img_vis = cv2.cvtColor(img_gray, cv2.COLOR_GRAY2BGR)

        detected = np.asarray(corners_detected, dtype=np.float64).reshape(-1, 2)
        reproj = np.asarray(corners_reproj, dtype=np.float64).reshape(-1, 2)

        errors = np.linalg.norm(detected - reproj, axis=1)
        bad_count = int(np.sum(errors > error_threshold))

        for idx, (p_det, p_rep, err) in enumerate(zip(detected, reproj, errors)):
            x1, y1 = int(round(p_det[0])), int(round(p_det[1]))
            x2, y2 = int(round(p_rep[0])), int(round(p_rep[1]))

            if err > 5.0:
                cv2.circle(img_vis, (x1, y1), 10, (0, 0, 255), 2)
                cv2.circle(img_vis, (x2, y2), 7, (0, 0, 255), -1)
                cv2.line(img_vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
            elif err > error_threshold:
                cv2.circle(img_vis, (x1, y1), 8, (0, 255, 255), 2)
                cv2.circle(img_vis, (x2, y2), 5, (0, 0, 255), -1)
                cv2.line(img_vis, (x1, y1), (x2, y2), (0, 0, 255), 2)

                cv2.putText(
                    img_vis, f"{err:.2f}", (x1 + 6, y1 - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2
                )
            else:
                cv2.circle(img_vis, (x1, y1), 3, (0, 255, 0), -1)
                cv2.circle(img_vis, (x2, y2), 2, (0, 0, 255), -1)
                cv2.line(img_vis, (x1, y1), (x2, y2), (255, 0, 0), 1)

                cv2.putText(
                    img_vis, f"{err:.2f}", (x1 + 6, y1 - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
                )

        mean_err = float(np.mean(errors))
        max_err = float(np.max(errors))

        cv2.putText(
            img_vis,
            f"green=detected red=reprojected | mean={mean_err:.3f}px max={max_err:.3f}px bad>{error_threshold:.1f}px: {bad_count}",
            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2
        )

        cv2.imwrite(save_path, img_vis)

    def draw_all_corners_distribution(
            self, image_size, all_detected_corners, all_reprojected_corners,
            save_path, title="corner distribution", grid_rows=6, grid_cols=8,
            stereo_rms=None):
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
        title_text = (
            f"{title}\n"
            f"mean={mean_err:.3f}px, median={median_err:.3f}px, max={max_err:.3f}px"
        )
        if stereo_rms is not None:
            title_text += f"\nstereo RMS={stereo_rms:.3f}px"
        ax.set_title(title_text)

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
                    (x0, y0), cell_w, cell_h,
                    facecolor=color, edgecolor="white", linewidth=0.8, alpha=alpha
                )
                ax.add_patch(rect)

                ax.text(
                    x0 + cell_w * 0.5, y0 + cell_h * 0.5, str(count_grid[r, c]),
                    color="white", fontsize=8, ha="center", va="center"
                )

        ax.scatter(
            det_all[:, 0], det_all[:, 1], s=14, facecolors="none",
            edgecolors="red", linewidths=0.6, label="detected corners"
        )

        sc = ax.scatter(
            rep_all[:, 0], rep_all[:, 1], c=err_all, s=10, cmap="jet",
            vmin=0.0, vmax=vmax, label="reprojected corners"
        )

        step = max(1, len(det_all) // 1500)
        for p_det, p_rep in zip(det_all[::step], rep_all[::step]):
            ax.plot(
                [p_det[0], p_rep[0]], [p_det[1], p_rep[1]],
                color="white", linewidth=0.3, alpha=0.35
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
            self, per_image_errors, save_path,
            title="Reprojection error per image", ymax=None):
        """Draw MATLAB-style reprojection error bar chart."""
        per_image_errors = np.asarray(per_image_errors, dtype=np.float64).reshape(-1)
        img_ids = np.arange(1, len(per_image_errors) + 1)

        fig, ax = plt.subplots(figsize=(14, 5))

        bars = ax.bar(
            img_ids, per_image_errors, width=0.7, color="#4C72B0",
            edgecolor="black", linewidth=0.8, label="RMS reprojection error"
        )

        for bar, val in zip(bars, per_image_errors):
            ax.text(
                bar.get_x() + bar.get_width() * 0.5, val + 0.01, f"{val:.2f}",
                ha="center", va="bottom", fontsize=8, color="black"
            )

        ax.set_title(title)
        ax.set_xlabel("Image index")
        ax.set_ylabel("RMS reprojection error / px")
        if ymax is not None:
            ax.set_ylim(0, ymax)
        ax.set_xticks(img_ids)
        ax.set_xticklabels([str(i) for i in img_ids])

        ax.grid(True, axis="y", linestyle="--", alpha=0.4)
        ax.legend()

        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    def draw_reprojection_error_lr_compare(
            self, per_image_errors_left, per_image_errors_right, save_path,
            title="Left/Right RMS reprojection error comparison", ymax=None):
        """Draw left/right per-image RMS reprojection error line chart."""
        left_errors = np.asarray(per_image_errors_left, dtype=np.float64).reshape(-1)
        right_errors = np.asarray(per_image_errors_right, dtype=np.float64).reshape(-1)

        if len(left_errors) != len(right_errors):
            raise ValueError(
                f"Left/right error size mismatch: {len(left_errors)} vs {len(right_errors)}"
            )

        img_ids = np.arange(1, len(left_errors) + 1)

        fig, ax = plt.subplots(figsize=(14, 5))

        ax.plot(
            img_ids, left_errors, marker="o", linewidth=2,
            label=f"Left RMS, mean={np.mean(left_errors):.3f}px"
        )

        ax.plot(
            img_ids, right_errors, marker="s", linewidth=2,
            label=f"Right RMS, mean={np.mean(right_errors):.3f}px"
        )

        diff_mean = float(np.mean(right_errors - left_errors))

        ax.axhline(np.mean(left_errors), linestyle="--", linewidth=1, alpha=0.6)
        ax.axhline(np.mean(right_errors), linestyle="--", linewidth=1, alpha=0.6)

        ax.set_title(f"{title}\nmean(right-left)={diff_mean:.3f}px")
        ax.set_xlabel("Image index")
        ax.set_ylabel("RMS reprojection error / px")

        if ymax is not None:
            ax.set_ylim(0, ymax)

        ax.set_xticks(img_ids)
        ax.set_xticklabels([str(i) for i in img_ids])

        ax.grid(True, axis="y", linestyle="--", alpha=0.4)
        ax.legend()

        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    def draw_pose_distribution_matlab_style(
            self, rvecs, tvecs, board_rows, board_cols, block_size, save_path,
            pose_view="camera"):
        """Draw calibration poses in a MATLAB-like style.

        OpenCV camera coordinate: X right, Y down, Z forward.
        Visualization coordinate: X right, Y forward, Z up.
        """
        fig = plt.figure(figsize=(12, 9))
        ax = fig.add_subplot(111, projection='3d')

        board_w = board_rows * block_size
        board_h = board_cols * block_size

        def cv_to_vis_points(points_cv):
            points_cv = np.asarray(points_cv)
            points_vis = np.zeros_like(points_cv)
            points_vis[..., 0] = points_cv[..., 0]
            points_vis[..., 1] = points_cv[..., 2]
            points_vis[..., 2] = -points_cv[..., 1]
            return points_vis

        def cv_to_vis_point(point_cv):
            point_cv = np.asarray(point_cv).reshape(3)
            return np.array([point_cv[0], point_cv[2], -point_cv[1]], dtype=np.float64)

        def draw_board_fixed():
            xs = np.linspace(0, board_w, board_rows)
            ys = np.linspace(0, board_h, board_cols)

            for x in xs:
                pts = np.array([[x, 0, 0], [x, board_h, 0]], dtype=np.float64)
                pts = cv_to_vis_points(pts)
                ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], linewidth=1)

            for y in ys:
                pts = np.array([[0, y, 0], [board_w, y, 0]], dtype=np.float64)
                pts = cv_to_vis_points(pts)
                ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], linewidth=1)

            boundary = np.array([
                [0, 0, 0], [board_w, 0, 0], [board_w, board_h, 0],
                [0, board_h, 0], [0, 0, 0]
            ], dtype=np.float64)
            boundary = cv_to_vis_points(boundary)

            ax.plot(boundary[:, 0], boundary[:, 1], boundary[:, 2], linewidth=3)

            center = cv_to_vis_point([board_w * 0.5, board_h * 0.5, 0])
            ax.text(center[0], center[1], center[2], "Chessboard", fontsize=12)

        def draw_camera_model(R, t, scale=80.0, text=""):
            t = np.asarray(t).reshape(3)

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

            for p in [p1, p2, p3, p4]:
                ax.plot([o[0], p[0]], [o[1], p[1]], [o[2], p[2]], linewidth=1.5)

            rect = np.array([p1, p2, p3, p4, p1])
            ax.plot(rect[:, 0], rect[:, 1], rect[:, 2], linewidth=2)

            z_axis_world = t + R[:, 2] * scale * 1.8
            t_vis = cv_to_vis_point(t)
            z_axis_vis = cv_to_vis_point(z_axis_world)

            ax.plot(
                [t_vis[0], z_axis_vis[0]], [t_vis[1], z_axis_vis[1]],
                [t_vis[2], z_axis_vis[2]], linewidth=2
            )

            ax.scatter(t_vis[0], t_vis[1], t_vis[2], s=25)

            if text:
                ax.text(t_vis[0], t_vis[1], t_vis[2], text, fontsize=8)

        def draw_board_model(R, t, text=""):
            t = np.asarray(t).reshape(3)

            corners = np.array([
                [0, 0, 0], [board_w, 0, 0], [board_w, board_h, 0],
                [0, board_h, 0], [0, 0, 0],
            ], dtype=np.float64)

            corners_cam = (R @ corners.T).T + t
            corners_vis = cv_to_vis_points(corners_cam)

            ax.plot(corners_vis[:, 0], corners_vis[:, 1], corners_vis[:, 2], linewidth=2)

            center_board = np.array([board_w * 0.5, board_h * 0.5, 0.0])
            center_cam = R @ center_board + t
            normal_cam = center_cam + R[:, 2] * block_size * 2.0

            center_vis = cv_to_vis_point(center_cam)
            normal_vis = cv_to_vis_point(normal_cam)

            ax.plot(
                [center_vis[0], normal_vis[0]], [center_vis[1], normal_vis[1]],
                [center_vis[2], normal_vis[2]], linewidth=2
            )

            if text:
                ax.text(center_vis[0], center_vis[1], center_vis[2], text, fontsize=8)

        all_points_vis = []

        if pose_view == "camera":
            draw_board_fixed()

            board_corners = np.array([
                [0, 0, 0], [board_w, 0, 0], [board_w, board_h, 0], [0, board_h, 0],
            ], dtype=np.float64)
            all_points_vis.append(cv_to_vis_points(board_corners))

            for i, (rvec, tvec) in enumerate(zip(rvecs, tvecs)):
                R_cb, _ = cv2.Rodrigues(rvec)
                t_cb = np.asarray(tvec).reshape(3, 1)

                R_bc = R_cb.T
                t_bc = -R_cb.T @ t_cb

                draw_camera_model(R_bc, t_bc, scale=block_size * 2.0, text=str(i + 1))

                all_points_vis.append(cv_to_vis_point(t_bc).reshape(1, 3))

            title = "Camera poses with fixed chessboard"

        else:
            draw_camera_model(np.eye(3), np.zeros((3, 1)), scale=block_size * 2.0, text="Camera")
            all_points_vis.append(np.zeros((1, 3), dtype=np.float64))

            for i, (rvec, tvec) in enumerate(zip(rvecs, tvecs)):
                R_cb, _ = cv2.Rodrigues(rvec)
                t_cb = np.asarray(tvec).reshape(3)

                draw_board_model(R_cb, t_cb, text=str(i + 1))

                board_corners = np.array([
                    [0, 0, 0], [board_w, 0, 0], [board_w, board_h, 0], [0, board_h, 0],
                ], dtype=np.float64)
                corners_cam = (R_cb @ board_corners.T).T + t_cb
                all_points_vis.append(cv_to_vis_points(corners_cam))

            title = "Chessboard poses with fixed camera"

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

        ax.view_init(elev=35, azim=-95)

        ax.grid(True)
        plt.tight_layout()
        plt.savefig(save_path, dpi=200)
        plt.close()

    # ------------------------------------------------------------------
    # 极线对齐 / 尺寸校验 / 校正图
    # ------------------------------------------------------------------
    def rectify_img(self, img_l, img_r):
        if self.map1_l is None:
            self.calc_map()

        if isinstance(img_l, str) and isinstance(img_r, str):
            img_l = cv2.imread(img_l, cv2.IMREAD_COLOR)
            img_r = cv2.imread(img_r, cv2.IMREAD_COLOR)

        img_l_rectified = cv2.remap(img_l, self.map1_l, self.map2_l, cv2.INTER_AREA)
        img_r_rectified = cv2.remap(img_r, self.map1_r, self.map2_r, cv2.INTER_AREA)

        return img_l_rectified, img_r_rectified

    def verify_rectified_board_size(
            self, img_l_rectified, img_r_rectified, save_path, frame_idx,
            error_ratio_threshold=3.0):
        """Verify board physical size after rectification (delegates to board)."""
        return self.board.verify_rectified_size(
            img_l_rectified,
            img_r_rectified,
            save_path,
            frame_idx,
            self.rectified_params(),
            error_ratio_threshold
        )

    def detect_rectified_board_points(self, img_l_gray, img_r_gray):
        """Detect board points on rectified images (delegates to board)."""
        return self.board.detect_rectified_points(img_l_gray, img_r_gray)

    def rectified_params(self):
        """返回校正后立体参数，供尺寸校验做视差转深度。"""
        from .geometry import RectifiedParams
        return RectifiedParams(
            Focal=self.Focal, B=self.B, cx=self.cx, cy=self.cy, doffs=self.doffs
        )

    def is_vertical(self):
        """是否为上下目（top_bottom）垂直极线对齐模式。"""
        return getattr(self.cfg, 'rig', 'left_right') == 'top_bottom'

    def epipolar_error(self, points_l, points_r):
        """计算对应点的极线对齐误差。

        水平模式返回 dy（行差），垂直模式返回 dx（列差）。
        """
        points_l = np.asarray(points_l, dtype=np.float32).reshape(-1, 2)
        points_r = np.asarray(points_r, dtype=np.float32).reshape(-1, 2)
        if self.is_vertical():
            return points_l[:, 0] - points_r[:, 0]
        return points_l[:, 1] - points_r[:, 1]

    def apply_vertical_rotation(self, new_size):
        """将水平极线校正映射旋转 90°，得到垂直（y 方向）极线对齐。

        new_size 为旋转前的 (W, H)；旋转后输出尺寸为 (H, W)，主点做相应交换。
        视差方向由 x 变为 y，且正负号保持不变（旋转为保向的刚体变换）。
        """
        W, H = new_size
        self.map1_l = cv2.rotate(self.map1_l, cv2.ROTATE_90_CLOCKWISE)
        self.map1_r = cv2.rotate(self.map1_r, cv2.ROTATE_90_CLOCKWISE)
        # CV_32FC2 双通道映射时 map2 为 None，仅单通道(CV_32F)映射需要旋转 map2
        if self.map2_l is not None:
            self.map2_l = cv2.rotate(self.map2_l, cv2.ROTATE_90_CLOCKWISE)
        if self.map2_r is not None:
            self.map2_r = cv2.rotate(self.map2_r, cv2.ROTATE_90_CLOCKWISE)

        old_cx, old_cy = self.cx, self.cy
        self.cx = (H - 1) - old_cy
        self.cy = old_cx
        self.rectified_size = (H, W)
        print(f'-- vertical epipolar alignment: rotate 90deg, size (w, h) = ({H}, {W}), cx={self.cx}, cy={self.cy}')

    def draw_epipolar_alignment_error(
            self, img_l_rectified, img_r_rectified, points_l, points_r, save_path,
            spec_px=0.5):
        """Draw rectified corner correspondences and epipolar alignment error.

        水平模式：左右并排拼接，对应点连线为水平线（极线沿 x 方向）。
        垂直模式：上下拼接，对应点连线为竖直线（极线沿 y 方向），便于检查竖直极线对齐。
        """
        if len(img_l_rectified.shape) == 2:
            img_l_vis = cv2.cvtColor(img_l_rectified, cv2.COLOR_GRAY2BGR)
        else:
            img_l_vis = img_l_rectified.copy()

        if len(img_r_rectified.shape) == 2:
            img_r_vis = cv2.cvtColor(img_r_rectified, cv2.COLOR_GRAY2BGR)
        else:
            img_r_vis = img_r_rectified.copy()

        h_l, w_l = img_l_vis.shape[:2]
        h_r, w_r = img_r_vis.shape[:2]

        points_l = np.asarray(points_l, dtype=np.float32).reshape(-1, 2)
        points_r = np.asarray(points_r, dtype=np.float32).reshape(-1, 2)

        err_axis = 'dx' if self.is_vertical() else 'dy'
        err = self.epipolar_error(points_l, points_r)
        abs_err = np.abs(err)

        mean_err = float(np.mean(abs_err))
        min_err = float(np.min(abs_err))
        max_err = float(np.max(abs_err))

        if self.is_vertical():
            # 上下拼接：左（上）图在上，右（下）图在下，右图坐标整体下移 h_l。
            canvas = np.zeros((h_l + h_r, max(w_l, w_r), 3), dtype=np.uint8)
            canvas[:h_l, :w_l] = img_l_vis
            canvas[h_l:h_l + h_r, :w_r] = img_r_vis
            offset_r = (0, h_l)
        else:
            # 左右并排拼接：左图在左，右图在右，右图坐标整体右移 w_l。
            canvas = np.zeros((max(h_l, h_r), w_l + w_r, 3), dtype=np.uint8)
            canvas[:h_l, :w_l] = img_l_vis
            canvas[:h_r, w_l:w_l + w_r] = img_r_vis
            offset_r = (w_l, 0)

        for p_l, p_r, e in zip(points_l, points_r, abs_err):
            x_l = int(round(p_l[0]))
            y_l = int(round(p_l[1]))

            x_r = int(round(p_r[0])) + offset_r[0]
            y_r = int(round(p_r[1])) + offset_r[1]

            color = (0, 255, 0)
            if e > 2.0 * spec_px:
                color = (0, 0, 255)
            elif e > spec_px:
                color = (0, 255, 255)

            cv2.circle(canvas, (x_l, y_l), 4, color, -1)
            cv2.circle(canvas, (x_r, y_r), 4, color, -1)
            cv2.line(canvas, (x_l, y_l), (x_r, y_r), color, 1)

        text = (
            f"Epipolar alignment | mean|{err_axis}|={mean_err:.3f}px, "
            f"min|{err_axis}|={min_err:.3f}px, max|{err_axis}|={max_err:.3f}px, points={len(abs_err)}"
        )

        cv2.putText(canvas, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

        cv2.imwrite(save_path, canvas)

        return mean_err, min_err, max_err, len(abs_err)

    # ------------------------------------------------------------------
    # 通用工具
    # ------------------------------------------------------------------
    def has_black_border_after_rectify(self, map1, map2, image_size):
        """Check whether rectified image has invalid black border."""
        width, height = image_size

        valid = (
            (map1 >= 0) & (map1 < width) &
            (map2 >= 0) & (map2 < height)
        )

        top_valid = np.all(valid[0, :])
        bottom_valid = np.all(valid[-1, :])
        left_valid = np.all(valid[:, 0])
        right_valid = np.all(valid[:, -1])

        return not (top_valid and bottom_valid and left_valid and right_valid)

    def prt_stereo_param(self):
        print(f'-- F B cx cy doffs: {self.Focal}, {self.B * 1}, {self.cx}, {self.cy}, {self.doffs}')
        print(
            f'-- camera_fx:={self.Focal} camera_fy:={self.Focal} camera_cx:={self.cx} camera_cy:={self.cy} base_line:={self.B / 1000}')
        size = (self.width_l, self.height_l)
        if self.rectified_size is not None:
            new_size = self.rectified_size
        elif self.cfg.rect_w != -1 and self.cfg.rect_h != -1:
            new_size = (self.cfg.rect_w, self.cfg.rect_h)
        else:
            new_size = size
        self.HFOV = 2 * math.degrees(math.atan(new_size[0] / (2 * self.Focal)))
        self.VFOV = 2 * math.degrees(math.atan(new_size[1] / (2 * self.Focal)))
        diag = math.sqrt(new_size[0] ** 2 + new_size[1] ** 2)
        self.DFOV = 2 * math.degrees(math.atan(diag / (2 * ((self.Focal + self.Focal) / 2))))
        print(f'-- size (w, h): ({new_size[0]}, {new_size[1]})')
        print(f'-- Horizontal FOV: {self.HFOV:.2f}°')
        print(f'-- Vertical FOV:   {self.VFOV:.2f}°')
        print(f'-- Diagonal FOV:   {self.DFOV:.2f}°')

    # ------------------------------------------------------------------
    # 结果保存
    # ------------------------------------------------------------------
    def save_json(self, path_save=None):
        if path_save is None:
            path_save = self.path_save
        if path_save is None:
            raise ValueError('The save path is not set!')

        if self.model_name == 'pinhole':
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
                    'Calib Size': f'[{self.cfg.rect_w}, {self.cfg.rect_h}]',
                    'Model': self.model_name,
                    'Horizontal FOV': self.HFOV,
                    'Vertical FOV': self.VFOV,
                    'Diagonal FOV': self.DFOV
                },
                'Left': {
                    'Width': self.width_l, 'Height': self.height_l,
                    'Fx': self.intr_l[0, 0], 'Fy': self.intr_l[1, 1],
                    'Cx': self.intr_l[0, 2], 'Cy': self.intr_l[1, 2],
                    'K1': self.distort_l[0, 0], 'K2': self.distort_l[0, 1],
                    'K3': self.distort_l[0, 4], 'P1': self.distort_l[0, 2], 'P2': self.distort_l[0, 3],
                    'K4': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 5],
                    'K5': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 6],
                    'K6': 0.0 if self.distort_l.size == 5 else self.distort_l[0, 7],
                    'K': [self.intr_l[0, 0], self.intr_l[1, 1], self.intr_l[0, 2], self.intr_l[1, 2]],
                    'D': self.distort_l.flatten().tolist()
                },
                'Right': {
                    'Width': self.width_r, 'Height': self.height_r,
                    'Fx': self.intr_r[0, 0], 'Fy': self.intr_r[1, 1],
                    'Cx': self.intr_r[0, 2], 'Cy': self.intr_r[1, 2],
                    'K1': self.distort_r[0, 0], 'K2': self.distort_r[0, 1],
                    'K3': self.distort_r[0, 4], 'P1': self.distort_r[0, 2], 'P2': self.distort_r[0, 3],
                    'K4': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 5],
                    'K5': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 6],
                    'K6': 0.0 if self.distort_r.size == 5 else self.distort_r[0, 7],
                    'K': [self.intr_r[0, 0], self.intr_r[1, 1], self.intr_r[0, 2], self.intr_r[1, 2]],
                    'D': self.distort_r.flatten().tolist()
                },
                'Rotate': self.R.squeeze().tolist(),
                'Trans': self.t.squeeze().tolist(),
            }
        elif self.model_name == 'fish':
            self.res_calib = {
                'Stereo': {
                    'F': self.Focal, 'B': self.B, 'Cx': self.cx, 'Cy': self.cy, 'Doffs': self.doffs,
                    'Reprojection Error': self.reproj_err_stereo,
                    'Depth': 'Depth = F * B / (Disparity + Doffs)',
                    'Origin Size': f'[{self.width_l}, {self.height_l}]',
                    'Calib Size': f'[{self.cfg.rect_w}, {self.cfg.rect_h}]',
                    'Model': self.model_name,
                    'Fov Scale': self.fov_scale
                },
                'Left': {
                    'Width': self.width_l, 'Height': self.height_l,
                    'Fx': self.intr_l[0, 0], 'Fy': self.intr_l[1, 1],
                    'Cx': self.intr_l[0, 2], 'Cy': self.intr_l[1, 2],
                    'θ1': self.distort_l[0, 0], 'θ2': self.distort_l[1, 0],
                    'θ3': self.distort_l[2, 0], 'θ4': self.distort_l[3, 0],
                    'K': [self.intr_l[0, 0], self.intr_l[1, 1], self.intr_l[0, 2], self.intr_l[1, 2]],
                    'D': self.distort_l.flatten().tolist()
                },
                'Right': {
                    'Width': self.width_r, 'Height': self.height_r,
                    'Fx': self.intr_r[0, 0], 'Fy': self.intr_r[1, 1],
                    'Cx': self.intr_r[0, 2], 'Cy': self.intr_r[1, 2],
                    'θ1': self.distort_r[0, 0], 'θ2': self.distort_r[1, 0],
                    'θ3': self.distort_r[2, 0], 'θ4': self.distort_r[3, 0],
                    'K': [self.intr_r[0, 0], self.intr_r[1, 1], self.intr_r[0, 2], self.intr_r[1, 2]],
                    'D': self.distort_r.flatten().tolist()
                },
                'Rotate': self.R.squeeze().tolist(),
                'Trans': self.t.squeeze().tolist(),
            }
        elif self.model_name == 'mei':
            self.res_calib = {
                'Stereo': {
                    'F': self.Focal, 'B': self.B, 'Cx': self.cx, 'Cy': self.cy, 'Doffs': self.doffs,
                    'Reprojection Error': self.reproj_err_stereo,
                    'Depth': 'Depth = F * B / (Disparity + Doffs)',
                    'Origin Size': f'[{self.width_l}, {self.height_l}]',
                    'Calib Size': f'[{self.cfg.rect_w}, {self.cfg.rect_h}]',
                    'Model': self.model_name,
                    'Rectify Model': 'RECTIFY_PERSPECTIVE',
                    'Rectified K': self.Knew_l.tolist()
                },
                'Left': {
                    'Width': self.width_l, 'Height': self.height_l,
                    'Xi': float(np.asarray(self.xi_l).reshape(-1)[0]),
                    'K': [self.intr_l[0, 0], self.intr_l[1, 1], self.intr_l[0, 2], self.intr_l[1, 2]],
                    'D': self.distort_l.flatten().tolist()
                },
                'Right': {
                    'Width': self.width_r, 'Height': self.height_r,
                    'Xi': float(np.asarray(self.xi_r).reshape(-1)[0]),
                    'K': [self.intr_r[0, 0], self.intr_r[1, 1], self.intr_r[0, 2], self.intr_r[1, 2]],
                    'D': self.distort_r.flatten().tolist()
                },
                'Rotate': self.R.squeeze().tolist(),
                'Trans': self.t.squeeze().tolist(),
                'RectifyRotateLeft': self.R1.tolist(),
                'RectifyRotateRight': self.R2.tolist(),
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

        if self.model_name == 'pinhole':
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
        elif self.model_name == 'fish':
            distort_l_values = [f"{self.distort_l[i, 0]}" for i in range(self.distort_l.size)]
            distort_l_string = f"[{', '.join(distort_l_values)}]"
            distort_r_values = [f"{self.distort_r[i, 0]}" for i in range(self.distort_r.size)]
            distort_r_string = f"[{', '.join(distort_r_values)}]"
            distortion_model = 'equidistant'
        elif self.model_name == 'mei':
            distort_l_values = [f"{v}" for v in self.distort_l.flatten()]
            distort_l_string = f"[{', '.join(distort_l_values)}]"
            distort_r_values = [f"{v}" for v in self.distort_r.flatten()]
            distort_r_string = f"[{', '.join(distort_r_values)}]"
            distortion_model = 'mei'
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
        if self.model_name == 'fish':
            txt_data += f'    fov_scale: {self.fov_scale}'
        elif self.model_name == 'mei':
            xi_l = float(np.asarray(self.xi_l).reshape(-1)[0])
            xi_r = float(np.asarray(self.xi_r).reshape(-1)[0])
            txt_data += f"""    xi_left: {xi_l}
    xi_right: {xi_r}
"""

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

        if self.model_name == "fish":
            fs.write("distortion_model", "fisheye")
        elif self.model_name == "mei":
            fs.write("distortion_model", "mei")
        else:
            fs.write("distortion_model", "pinhole")

        fs.write("left_camera_matrix", self.intr_l)
        fs.write("left_distortion_coefficients", self.distort_l)
        fs.write("right_camera_matrix", self.intr_r)
        fs.write("right_distortion_coefficients", self.distort_r)
        fs.write("R", self.R)
        fs.write("T", self.t)

        if self.model_name == "mei":
            fs.write("xi_left", float(np.asarray(self.xi_l).reshape(-1)[0]))
            fs.write("xi_right", float(np.asarray(self.xi_r).reshape(-1)[0]))

        fs.release()

    # ------------------------------------------------------------------
    # 加载标定参数（仅矫正模式）
    # ------------------------------------------------------------------
    def load_calib_file(self, path):
        """加载已保存的标定参数（JSON 或 YAML）并计算校正映射，用于仅矫正不标定的模式。

        支持本工具 save_json / save_yaml / save_opencv_yaml 产出的三种文件：
          - calib_{model}.json            （JSON，含 K/D/Xi/Width/Height/Rotate/Trans）
          - stereo_{model}.yaml           （kalibr 风格）
          - stereo_opencv_{model}.yaml    （OpenCV FileStorage）
        """
        ext = os.path.splitext(path)[1].lower()
        if ext == '.json':
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            self._apply_loaded_json(data)
        elif ext in ('.yaml', '.yml'):
            self._load_yaml_file(path)
        else:
            raise ValueError(f'Unsupported calib file: {path} (use .json or .yaml)')
        self.calc_map()
        print(f'-- Load [{os.path.abspath(path)}] Success!')

    def _apply_loaded_json(self, data):
        for side, tag in (('Left', 'l'), ('Right', 'r')):
            c = data[side]
            setattr(self, f'width_{tag}', int(c['Width']))
            setattr(self, f'height_{tag}', int(c['Height']))
            setattr(self, f'intr_{tag}', self._intr_from_k(c['K']))
            setattr(self, f'distort_{tag}', self._distort_from_list(c['D']))
            if self.model_name == 'mei':
                setattr(self, f'xi_{tag}',
                        np.array([float(np.asarray(c['Xi']).reshape(-1)[0])], dtype=np.float64))
        self.R = np.asarray(data['Rotate'], dtype=np.float64).reshape(3, 3)
        self.t = np.asarray(data['Trans'], dtype=np.float64).reshape(3, 1)

    def _load_yaml_file(self, path):
        with open(path, 'r', encoding='utf-8') as f:
            content = f.read()
        if 'left_camera_matrix' in content or 'image_width' in content:
            self._load_opencv_yaml(path)
        else:
            # 去掉 %YAML 指令行（PyYAML 无法解析 OpenCV 风格的 %YAML:1.0）
            lines = [ln for ln in content.splitlines() if not ln.lstrip().startswith('%YAML')]
            data = yaml.safe_load('\n'.join(lines))
            stereo = data['stereo0']
            cam0 = stereo['cam0']
            cam1 = stereo['cam1']
            self.width_l, self.height_l = [int(v) for v in cam0['resolution']]
            self.width_r, self.height_r = [int(v) for v in cam1['resolution']]
            self.intr_l = self._intr_from_k(cam0['intrinsics'])
            self.intr_r = self._intr_from_k(cam1['intrinsics'])
            self.distort_l = self._distort_from_list(cam0['distortion_coeffs'])
            self.distort_r = self._distort_from_list(cam1['distortion_coeffs'])
            T = np.asarray(cam1['T_cn_cnm1'], dtype=np.float64)
            self.R = T[:3, :3]
            self.t = (T[:3, 3] * 1000.0).reshape(3, 1)
            if self.model_name == 'mei':
                self.xi_l = np.array([float(cam1['xi_left'])], dtype=np.float64)
                self.xi_r = np.array([float(cam1['xi_right'])], dtype=np.float64)

    def _load_opencv_yaml(self, path):
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        if not fs.isOpened():
            raise IOError(f'Cannot open file: {path}')
        self.width_l = int(fs.getNode('image_width').real())
        self.height_l = int(fs.getNode('image_height').real())
        self.width_r = self.width_l
        self.height_r = self.height_l
        self.intr_l = fs.getNode('left_camera_matrix').mat()
        self.intr_r = fs.getNode('right_camera_matrix').mat()
        self.distort_l = fs.getNode('left_distortion_coefficients').mat()
        self.distort_r = fs.getNode('right_distortion_coefficients').mat()
        self.R = fs.getNode('R').mat()
        self.t = fs.getNode('T').mat()
        if self.model_name == 'mei':
            self.xi_l = np.array([float(fs.getNode('xi_left').real())], dtype=np.float64)
            self.xi_r = np.array([float(fs.getNode('xi_right').real())], dtype=np.float64)
        fs.release()

    @staticmethod
    def _intr_from_k(k):
        fx, fy, cx, cy = [float(v) for v in k]
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)

    def _distort_from_list(self, d):
        arr = np.asarray(d, dtype=np.float64)
        return arr.reshape(-1, 1) if self.model_name == 'fish' else arr.reshape(1, -1)

    # ------------------------------------------------------------------
    # 兼容旧格式的 load_* 方法（保持可用）
    # ------------------------------------------------------------------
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

        self.R = np.array(calib['Rotate'])
        self.t = np.array(calib['Trans'])
        self.calc_map()
        print(f'-- Load [{path_json}] Success!')

    def load_yaml(self, path_yaml):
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
                    reading_T = True
                    T_cn_cnm1 = []
                elif reading_T:
                    if line.startswith('- ['):
                        row = self.extract_list_from_line(line)
                        T_cn_cnm1.append(row)
                        if len(T_cn_cnm1) == 4:
                            reading_T = False
        self.intr_l = self.get_intrinsic_matrix(intrinsics_cam0)
        self.intr_r = self.get_intrinsic_matrix(intrinsics_cam1)
        self.distort_l = np.array(distortion_cam0)
        self.distort_r = np.array(distortion_cam1)
        T = np.array(T_cn_cnm1)
        self.R = np.array(T[:3, :3])
        self.t = np.array(T[:3, -1] * 1000)
        self.calc_map()
        print(f'-- Load [{path_yaml}] Success!')

    def load_yaml_cv(self, file_path):
        fs = cv2.FileStorage(file_path, cv2.FILE_STORAGE_READ)

        if not fs.isOpened():
            raise IOError(f"Cannot open file: {file_path}")

        image_width = int(fs.getNode("image_width").real())
        image_height = int(fs.getNode("image_height").real())
        M1 = fs.getNode("M1").mat()
        D1 = fs.getNode("D1").mat()
        M2 = fs.getNode("M2").mat()
        D2 = fs.getNode("D2").mat()
        R = fs.getNode("R").mat()
        T = fs.getNode("T").mat()

        fs.release()

        self.width_l, self.height_l = image_width, image_height
        self.width_r, self.height_r = image_width, image_height
        self.intr_l = M1
        self.intr_r = M2
        self.distort_l = D1
        self.distort_r = D2
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_yaml_yg(self, file_path):
        with open(file_path, 'r') as f:
            data = yaml.safe_load(f)

        stereo = data["stereo_calibration"]
        left = stereo["left_camera"]
        right = stereo["right_camera"]

        K_left = np.array(left["intrinsic_matrix"])
        D_left = np.array(left["distortion_coefficients"]).flatten()
        K_right = np.array(right["intrinsic_matrix"])
        D_right = np.array(right["distortion_coefficients"]).flatten()

        stereo_data = stereo["stereo"]
        R = np.array(stereo_data["rotation_matrix"])
        T = np.array(stereo_data["translation_vector"]).flatten()

        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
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

        pattern = r'(\w+)\s*:\s*\[([^\]]+)\]'
        matches = re.findall(pattern, text)

        matrices = {}
        num_pattern = re.compile(r'-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?')

        for name, content in matches:
            rows = [r.strip() for r in content.split(';') if r.strip()]
            mat = [list(map(float, num_pattern.findall(row))) for row in rows]
            arr = np.array(mat)
            matrices[name] = arr

        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
        self.intr_l = matrices['Kl']
        self.intr_r = matrices['Kr']
        self.distort_l = matrices['Dl']
        self.distort_r = matrices['Dr']
        self.R = matrices['R_rl']
        self.t = matrices['t_rl']
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_txt_senyun(self, file_path):
        keys = [
            "CAM0_fx", "CAM0_fy", "CAM0_cx", "CAM0_cy",
            "CAM1_fx", "CAM1_fy", "CAM1_cx", "CAM1_cy",
            "CAM0_k1", "CAM0_k2", "CAM0_k3", "CAM0_k4",
            "CAM1_k1", "CAM1_k2", "CAM1_k3", "CAM1_k4",
        ]
        data = {k: None for k in keys}

        R = np.zeros((3, 3), dtype=float)
        T = np.zeros((3, 1), dtype=float)

        strict_re = lambda key: re.compile(rf"^\s*{re.escape(key)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)")
        float_re = re.compile(r"([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)")

        strict_patterns = {k: strict_re(k) for k in keys}

        with open(file_path, "r", encoding="utf-8") as f:
            for raw in f:
                line = raw.strip()
                if not line:
                    continue

                for k, pat in strict_patterns.items():
                    m = pat.search(line)
                    if m:
                        try:
                            data[k] = float(m.group(1))
                        except ValueError:
                            data[k] = None

                if line.startswith("R["):
                    m = re.search(r"R\[(\d),(\d)\]\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", line)
                    if m:
                        i = int(m.group(1)); j = int(m.group(2))
                        R[i, j] = float(m.group(3))
                    else:
                        nums = float_re.findall(line)
                        if nums:
                            i_j = re.search(r"R\[(\d),(\d)\]", line)
                            if i_j:
                                i = int(i_j.group(1)); j = int(i_j.group(2))
                                R[i, j] = float(nums[-1])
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
                else:
                    for k in keys:
                        if line.startswith(k) and data[k] is None:
                            nums = float_re.findall(line)
                            if nums:
                                try:
                                    data[k] = float(nums[-1])
                                except ValueError:
                                    data[k] = None

        missing = [k for k, v in data.items() if v is None]
        if missing:
            raise ValueError(f"以下参数未能解析，请检查文件格式或行内容：{missing[:10]} (共 {len(missing)})")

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
        self.intr_l = K0
        self.intr_r = K1
        self.distort_l = D0
        self.distort_r = D1
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')

    def load_ini_lh(self, file_path):
        params = {}
        with open(file_path, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or '=' not in line:
                    continue
                k, v = line.split('=')
                params[k] = float(v)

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

        D_left = np.array([
            params['Lk1'], params['Lk2'], params['Lp1'], params['Lp2'],
            params['Lk3'], params['Lk4'], params['Lk5'], params['Lk6']
        ], dtype=np.float64)

        D_right = np.array([
            params['Rk1'], params['Rk2'], params['Rp1'], params['Rp2'],
            params['Rk3'], params['Rk4'], params['Rk5'], params['Rk6']
        ], dtype=np.float64)

        R = np.array([
            [params['LRr11'], params['LRr12'], params['LRr13']],
            [params['LRr21'], params['LRr22'], params['LRr23']],
            [params['LRr31'], params['LRr32'], params['LRr33']]
        ], dtype=np.float64)

        T = np.array([
            [params['LRtx']], [params['LRty']], [params['LRtz']]
        ], dtype=np.float64)

        self.width_l, self.height_l = 1280, 1088
        self.width_r, self.height_r = 1280, 1088
        self.intr_l = K_left
        self.intr_r = K_right
        self.distort_l = D_left
        self.distort_r = D_right
        self.R = R
        self.t = T
        self.calc_map()
        print(f'-- Load [{file_path}] Success!')
