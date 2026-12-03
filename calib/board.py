# -*- coding: utf-8 -*-
"""标定板策略：BoardPattern 基类 + ChessboardPattern + AprilGridPattern。

标定板负责：
  1. 角点检测（detect_pair）；
  2. 物点构建（build_object_points）；
  3. 校正后尺寸校验（verify_rectified_size）；
  4. 校正图上的点检测（detect_rectified_points）；
  5. 位姿可视化所需的板尺寸（pose_params）。

模型相关的等点数重建（fish/mei 对 aprilgrid 的要求）也放在 AprilGridPattern 上，
由模型子类按需调用。
"""
import os
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import cv2
import numpy as np
from aprilgrid import Detector

from .config import register_board
from .geometry import compute_rectified_3d_points, distance_stats


@dataclass
class StereoDetection:
    """单帧双目检测结果。"""
    obj_pts: np.ndarray                    # (N, 3)
    img_pts_l: np.ndarray                  # (N, 1, 2)
    img_pts_r: np.ndarray                  # (N, 1, 2)
    common_tag_ids: list = field(default=None)  # aprilgrid: 左右共有的 tag id


class BoardPattern(ABC):
    def __init__(self, cfg):
        self.cfg = cfg
        self.row = cfg.row
        self.col = cfg.col

    @property
    @abstractmethod
    def name(self) -> str:
        """'chessboard' 或 'aprilgrid'。"""

    @abstractmethod
    def detect_pair(self, img_l, img_r, show_dir, frame_idx):
        """在双目灰度图上检测，返回 StereoDetection 或 None；同时保存角点可视化。"""

    @abstractmethod
    def detect_rectified_points(self, img_l_gray, img_r_gray):
        """在矫正图上检测点，返回 (pts_l, pts_r) 或 (None, None)。"""

    @abstractmethod
    def verify_rectified_size(
            self, img_l_rectified, img_r_rectified, save_path, frame_idx,
            rectified, error_ratio_threshold=3.0):
        """校验矫正后板物理尺寸，返回记录 dict 或 None。"""

    @abstractmethod
    def pose_params(self):
        """返回 (board_rows, board_cols, block_size) 用于位姿可视化。"""


@register_board("chessboard")
class ChessboardPattern(BoardPattern):
    name = "chessboard"

    def __init__(self, cfg):
        super().__init__(cfg)
        self.points_per_row = cfg.row
        self.points_per_col = cfg.col
        self.block_size = cfg.block_size

    def build_object_points(self):
        objpoints = np.zeros(
            (self.points_per_row * self.points_per_col, 3), np.float32
        )
        objpoints[:, :2] = (
            np.mgrid[0:self.points_per_row, 0:self.points_per_col]
            .T.reshape(-1, 2) * self.block_size
        )
        return objpoints

    def detect_pair(self, img_l, img_r, show_dir, frame_idx):
        pattern = (self.points_per_row, self.points_per_col)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

        ret_l, corners_l = cv2.findChessboardCorners(img_l, pattern, None)
        ret_r, corners_r = cv2.findChessboardCorners(img_r, pattern, None)

        if not (ret_l and ret_r):
            return None

        cv2.cornerSubPix(img_l, corners_l, (11, 11), (-1, -1), criteria)
        cv2.cornerSubPix(img_r, corners_r, (11, 11), (-1, -1), criteria)

        img_l_c = cv2.cvtColor(img_l, cv2.COLOR_GRAY2BGR)
        img_r_c = cv2.cvtColor(img_r, cv2.COLOR_GRAY2BGR)

        cv2.drawChessboardCorners(img_l_c, pattern, corners_l, ret_l)
        cv2.drawChessboardCorners(img_r_c, pattern, corners_r, ret_r)

        img_corners_show = np.concatenate((img_l_c, img_r_c), axis=1)

        os.makedirs(show_dir, exist_ok=True)
        cv2.imwrite(
            os.path.join(show_dir, f'chessboard_{frame_idx + 1}.png'),
            img_corners_show,
        )
        try:
            cv2.namedWindow('show corners', 0)
            cv2.resizeWindow('show corners', 640 * 2, 400)
            cv2.imshow('show corners', img_corners_show)
            cv2.waitKey(100)
        except cv2.error:
            # 无 GUI 后端（headless）时跳过交互显示，角点叠加图已通过 imwrite 保存。
            pass

        return StereoDetection(
            self.build_object_points(),
            corners_l,
            corners_r,
        )

    def detect_rectified_points(self, img_l_gray, img_r_gray):
        pattern_size = (self.points_per_row, self.points_per_col)

        ret_l, corners_l = cv2.findChessboardCorners(img_l_gray, pattern_size, None)
        ret_r, corners_r = cv2.findChessboardCorners(img_r_gray, pattern_size, None)

        if not (ret_l and ret_r):
            return None, None

        criteria = (
            cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
            30,
            0.001,
        )

        cv2.cornerSubPix(img_l_gray, corners_l, (11, 11), (-1, -1), criteria)
        cv2.cornerSubPix(img_r_gray, corners_r, (11, 11), (-1, -1), criteria)

        return corners_l.reshape(-1, 2), corners_r.reshape(-1, 2)

    def verify_rectified_size(
            self, img_l_rectified, img_r_rectified, save_path, frame_idx,
            rectified, error_ratio_threshold=3.0):
        img_l_gray = cv2.cvtColor(img_l_rectified, cv2.COLOR_BGR2GRAY) \
            if len(img_l_rectified.shape) == 3 else img_l_rectified
        img_r_gray = cv2.cvtColor(img_r_rectified, cv2.COLOR_BGR2GRAY) \
            if len(img_r_rectified.shape) == 3 else img_r_rectified

        pattern_size = (self.points_per_row, self.points_per_col)

        ret_l, corners_l = cv2.findChessboardCorners(
            img_l_gray,
            pattern_size,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        ret_r, corners_r = cv2.findChessboardCorners(
            img_r_gray,
            pattern_size,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )

        if not ret_l or not ret_r:
            return None

        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        cv2.cornerSubPix(img_l_gray, corners_l, (11, 11), (-1, -1), criteria)
        cv2.cornerSubPix(img_r_gray, corners_r, (11, 11), (-1, -1), criteria)

        pts_l = corners_l.reshape(-1, 2)
        pts_r = corners_r.reshape(-1, 2)
        pts3d = compute_rectified_3d_points(
            pts_l, pts_r, rectified, vertical=(self.cfg.rig == 'top_bottom')
        )

        horizontal_dist = []
        vertical_dist = []

        vis = img_l_rectified.copy()
        if len(vis.shape) == 2:
            vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)

        for r in range(self.points_per_col):
            for c in range(self.points_per_row):
                idx = r * self.points_per_row + c

                if c < self.points_per_row - 1:
                    idx2 = idx + 1
                    dist = np.linalg.norm(pts3d[idx] - pts3d[idx2])
                    horizontal_dist.append(dist)

                    p1 = pts_l[idx]
                    p2 = pts_l[idx2]
                    mid = ((p1 + p2) * 0.5).astype(int)
                    err_ratio = abs(dist - self.block_size) / self.block_size * 100.0
                    color = (0, 0, 255) if err_ratio > error_ratio_threshold else (0, 255, 0)
                    cv2.putText(vis, f"{dist:.1f}", tuple(mid), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

                if r < self.points_per_col - 1:
                    idx2 = idx + self.points_per_row
                    dist = np.linalg.norm(pts3d[idx] - pts3d[idx2])
                    vertical_dist.append(dist)

                    p1 = pts_l[idx]
                    p2 = pts_l[idx2]
                    mid = ((p1 + p2) * 0.5).astype(int)
                    err_ratio = abs(dist - self.block_size) / self.block_size * 100.0
                    color = (0, 0, 255) if err_ratio > error_ratio_threshold else (255, 0, 0)
                    cv2.putText(vis, f"{dist:.1f}", tuple(mid), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

        h_stats = distance_stats(horizontal_dist, self.block_size)
        v_stats = distance_stats(vertical_dist, self.block_size)

        cv2.putText(
            vis,
            f"Chessboard size check, target={self.block_size:.1f}, frame={frame_idx}",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        cv2.imwrite(save_path, vis)

        return {
            "frame": frame_idx,
            "type": "chessboard",
            "target_size": float(self.block_size),
            "horizontal": h_stats,
            "vertical": v_stats,
        }

    def pose_params(self):
        return self.points_per_row, self.points_per_col, self.block_size


@register_board("aprilgrid")
class AprilGridPattern(BoardPattern):
    name = "aprilgrid"

    def __init__(self, cfg):
        super().__init__(cfg)
        self.tags_per_row = cfg.row
        self.tags_per_col = cfg.col
        self.tag_size = cfg.tag_size
        self.tag_space = cfg.tag_space
        self.dictionary = cfg.dictionary
        self.detector = Detector(cfg.dictionary)
        self.tag_object_points = self.build_object_points()

    def build_object_points(self):
        tag_points = {}

        tag_pitch = self.tag_size + self.tag_space

        for tag_id in range(self.tags_per_row * self.tags_per_col):
            # tag layout:
            #   77 ... 87
            #   ...
            #   11 ... 21
            #    0 ... 10
            tag_col = tag_id % self.tags_per_row
            tag_row_from_bottom = tag_id // self.tags_per_row
            tag_row_from_top = (self.tags_per_col - 1) - tag_row_from_bottom

            x0 = tag_col * tag_pitch
            y0 = tag_row_from_top * tag_pitch

            # Must match detector corner order:
            #   0: left-bottom  1: right-bottom
            #   2: right-top    3: left-top
            corners_3d = np.array([
                [x0, y0 + self.tag_size, 0.0],
                [x0 + self.tag_size, y0 + self.tag_size, 0.0],
                [x0 + self.tag_size, y0, 0.0],
                [x0, y0, 0.0],
            ], dtype=np.float32)

            tag_points[tag_id] = corners_3d

        return tag_points

    # cv2.cornerSubPix 的细化窗口/终止条件，与 aprilgrid 库 Detector.detect() 内部一致
    SUBPIX_WIN = (5, 5)
    SUBPIX_ZONE = (-1, -1)
    SUBPIX_CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TermCriteria_COUNT, 40, 0.001)

    def detect_points(self, gray):
        """Detect AprilGrid and return dict: tag_id -> image corners."""
        try:
            detections = self._detect_tags(gray)
        except cv2.error as e:
            print(f"[WARN] AprilGrid detect failed: {e.func}: {e.err}")
            return {}

        image_points = {}

        for det in detections:
            tag_id = int(det.tag_id)

            if tag_id not in self.tag_object_points:
                continue

            corners = np.asarray(det.corners, dtype=np.float32).reshape(4, 2)
            image_points[tag_id] = corners

        return image_points

    def _detect_tags(self, gray):
        """AprilTag 检测，流程与 aprilgrid 库 Detector.detect() 一致，但逐个 quad 做亚像素细化。

        库实现把每个候选 quad 交给 cv2.cornerSubPix 细化，标定板贴到画面边缘时细化窗口越界，
        OpenCV 断言会让整帧抛异常，整帧被丢掉——而贴边的帧恰恰是约束镜头边缘畸变最需要的。
        这里单个 quad 细化失败只丢弃该 quad，其余 tag 照常返回；正常帧的结果与库实现逐位一致。
        角点落在图像外的 quad（被画面边界切掉的 tag）同样丢弃，其角点不可信。
        """
        det = self.detector
        if not hasattr(det, "apriltag_quad_thresh") or not hasattr(det, "tag_family"):
            # 库版本内部接口不同，退回库自带的 detect()
            return det.detect(gray)

        blurred = cv2.GaussianBlur(gray, (3, 3), 1)
        ratio = 1.0
        small = blurred
        if max(gray.shape) > det.large_image_threshold:
            ratio = det.large_image_threshold / max(gray.shape)
            small = cv2.resize(blurred, None, None, ratio, ratio)

        quads = det.apriltag_quad_thresh(small)
        h, w = gray.shape[:2]
        kept = []
        for quad in quads:
            if ratio < 1:
                quad = self._refine_quad(small, quad)
                if quad is None:
                    continue
                quad = quad / ratio
            quad = self._refine_quad(gray, quad)
            if quad is None:
                continue
            pts = quad.reshape(4, 2)
            if pts[:, 0].min() < 0 or pts[:, 1].min() < 0 \
                    or pts[:, 0].max() > w - 1 or pts[:, 1].max() > h - 1:
                continue
            kept.append(quad)

        if len(kept) < len(quads):
            print(f"-- AprilGrid: {len(quads) - len(kept)} 个候选 quad 贴到画面边缘被丢弃，"
                  f"本帧保留 {len(kept)} 个")

        detections = det.tag_family.decodeQuad(kept, gray) if kept else []
        return self._dedupe(detections)

    @classmethod
    def _refine_quad(cls, img, quad):
        try:
            return cv2.cornerSubPix(
                img, quad.astype(np.float32), cls.SUBPIX_WIN, cls.SUBPIX_ZONE, cls.SUBPIX_CRIT
            )
        except cv2.error:
            return None

    @staticmethod
    def _dedupe(detections):
        """同一 tag id 保留面积最大的检测结果（同 aprilgrid.filter_duplicate_detections）。"""
        best = {}
        for det in detections:
            area = cv2.contourArea(np.asarray(det.corners, dtype=np.float32))
            if det.tag_id not in best or area > best[det.tag_id][0]:
                best[det.tag_id] = (area, det)
        return [item[1] for item in best.values()]

    def collect_common_points(self, image_points_l, image_points_r, min_common_tags=2):
        common_tag_ids = sorted(
            set(image_points_l.keys()) & set(image_points_r.keys())
        )

        if len(common_tag_ids) < min_common_tags:
            return None, None, None

        obj_points = []
        img_points_l = []
        img_points_r = []

        for tag_id in common_tag_ids:
            obj_corners = self.tag_object_points[tag_id]
            img_corners_l = image_points_l[tag_id]
            img_corners_r = image_points_r[tag_id]

            for corner_id in range(4):
                obj_points.append(obj_corners[corner_id])
                img_points_l.append(img_corners_l[corner_id])
                img_points_r.append(img_corners_r[corner_id])

        obj_points = np.asarray(obj_points, dtype=np.float32).reshape(-1, 3)
        img_points_l = np.asarray(img_points_l, dtype=np.float32).reshape(-1, 1, 2)
        img_points_r = np.asarray(img_points_r, dtype=np.float32).reshape(-1, 1, 2)

        return obj_points, img_points_l, img_points_r

    def detect_pair(self, img_l, img_r, show_dir, frame_idx):
        image_points_l = self.detect_points(img_l)
        image_points_r = self.detect_points(img_r)

        obj_pts, corners_l, corners_r = self.collect_common_points(
            image_points_l,
            image_points_r,
            min_common_tags=2
        )

        if obj_pts is None:
            return None

        common_tag_ids = sorted(
            set(image_points_l.keys()) & set(image_points_r.keys())
        )

        os.makedirs(show_dir, exist_ok=True)
        vis_path = os.path.join(show_dir, f'aprilgrid_{frame_idx + 1:03}.png')

        self.draw_detection(
            img_l=img_l,
            img_r=img_r,
            image_points_l=image_points_l,
            image_points_r=image_points_r,
            common_tag_ids=common_tag_ids,
            save_path=vis_path
        )

        if frame_idx % 10 == 0:
            print(f"-- AprilGrid 检测进度 {frame_idx + 1} 帧（本帧共 {len(common_tag_ids)}/36 tag）")

        return StereoDetection(
            obj_pts, corners_l, corners_r, common_tag_ids=common_tag_ids
        )

    def draw_detection(
            self, img_l, img_r, image_points_l, image_points_r,
            common_tag_ids, save_path):
        """Draw AprilGrid detection result for stereo pair."""
        img_l_vis = cv2.cvtColor(img_l, cv2.COLOR_GRAY2BGR)
        img_r_vis = cv2.cvtColor(img_r, cv2.COLOR_GRAY2BGR)

        def draw_one_image(vis, image_points, common_tag_ids):
            for tag_id, corners in image_points.items():
                corners = np.asarray(corners, dtype=np.float32).reshape(4, 2)

                is_common = tag_id in common_tag_ids
                color = (0, 255, 0) if is_common else (0, 0, 255)

                pts = corners.astype(np.int32).reshape(-1, 1, 2)
                cv2.polylines(vis, [pts], True, color, 2)

                center = np.mean(corners, axis=0)
                center_pt = (int(round(center[0])), int(round(center[1])))

                cv2.putText(
                    vis,
                    str(tag_id),
                    center_pt,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    color,
                    2
                )

                for corner_id, p in enumerate(corners):
                    pt = (int(round(p[0])), int(round(p[1])))
                    cv2.circle(vis, pt, 4, color, -1)

        draw_one_image(img_l_vis, image_points_l, common_tag_ids)
        draw_one_image(img_r_vis, image_points_r, common_tag_ids)

        cv2.putText(
            img_l_vis,
            f"Left: tags={len(image_points_l)}, common={len(common_tag_ids)}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        cv2.putText(
            img_r_vis,
            f"Right: tags={len(image_points_r)}, common={len(common_tag_ids)}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        stereo_vis = np.concatenate((img_l_vis, img_r_vis), axis=1)

        cv2.imwrite(save_path, stereo_vis)

        try:
            cv2.namedWindow("show aprilgrid", 0)
            cv2.resizeWindow("show aprilgrid", 1280, 400)
            cv2.imshow("show aprilgrid", stereo_vis)
            cv2.waitKey(100)
        except cv2.error:
            # 无 GUI 后端（headless）时跳过交互显示，叠加图已通过 imwrite 保存。
            pass

    def rebuild_by_global_common_tags(
            self, pts_world, pts_img_l, pts_img_r, tags_per_frame, min_common_tags=6):
        """Rebuild AprilGrid points using global common tags for fisheye stereoCalibrate."""
        if len(tags_per_frame) == 0:
            raise RuntimeError("No AprilGrid valid frame found.")

        global_common_tag_ids = set(tags_per_frame[0])

        for tag_ids in tags_per_frame[1:]:
            global_common_tag_ids &= set(tag_ids)

        global_common_tag_ids = sorted(global_common_tag_ids)

        print(f"-- AprilGrid stereo global common tags: {len(global_common_tag_ids)}")
        print(f"-- AprilGrid stereo global common points: {len(global_common_tag_ids) * 4}")

        if len(global_common_tag_ids) < min_common_tags:
            raise RuntimeError(
                f"Too few AprilGrid global common tags for stereo calibration: "
                f"{len(global_common_tag_ids)}"
            )

        new_pts_world = []
        new_pts_img_l = []
        new_pts_img_r = []

        for obj_pts, img_l, img_r, tag_ids in zip(
                pts_world, pts_img_l, pts_img_r, tags_per_frame):

            obj_pts = np.asarray(obj_pts, dtype=np.float32).reshape(-1, 3)
            img_l = np.asarray(img_l, dtype=np.float32).reshape(-1, 2)
            img_r = np.asarray(img_r, dtype=np.float32).reshape(-1, 2)

            tag_to_start_idx = {
                tag_id: idx * 4
                for idx, tag_id in enumerate(tag_ids)
            }

            obj_keep = []
            img_l_keep = []
            img_r_keep = []

            for tag_id in global_common_tag_ids:
                start = tag_to_start_idx[tag_id]

                for k in range(4):
                    obj_keep.append(obj_pts[start + k])
                    img_l_keep.append(img_l[start + k])
                    img_r_keep.append(img_r[start + k])

            new_pts_world.append(
                np.asarray(obj_keep, dtype=np.float32).reshape(-1, 3)
            )
            new_pts_img_l.append(
                np.asarray(img_l_keep, dtype=np.float32).reshape(-1, 1, 2)
            )
            new_pts_img_r.append(
                np.asarray(img_r_keep, dtype=np.float32).reshape(-1, 1, 2)
            )

        return new_pts_world, new_pts_img_l, new_pts_img_r

    def rebuild_by_duplicate_padding(
            self, pts_world, pts_img_l, pts_img_r, min_points=24):
        """Pad each frame to the max point count by duplicating existing points."""
        point_counts = [
            np.asarray(obj_pts).reshape(-1, 3).shape[0]
            for obj_pts in pts_world
        ]

        target_points = max(point_counts)

        if target_points < min_points:
            raise RuntimeError(
                f"Too few AprilGrid stereo points: target_points={target_points}"
            )

        print(f"-- AprilGrid duplicate padding target points: {target_points}")

        new_pts_world = []
        new_pts_img_l = []
        new_pts_img_r = []

        for frame_idx, (obj_pts, img_l, img_r) in enumerate(
                zip(pts_world, pts_img_l, pts_img_r)):

            obj_pts = np.asarray(obj_pts, dtype=np.float32).reshape(-1, 3)
            img_l = np.asarray(img_l, dtype=np.float32).reshape(-1, 2)
            img_r = np.asarray(img_r, dtype=np.float32).reshape(-1, 2)

            n = obj_pts.shape[0]

            if n == 0:
                raise RuntimeError(f"Frame {frame_idx + 1} has zero stereo points.")

            if n < target_points:
                need = target_points - n

                np.random.seed(frame_idx)
                repeat_idx = np.random.choice(
                    n,
                    size=need,
                    replace=True
                )

                obj_pad = obj_pts[repeat_idx]
                img_l_pad = img_l[repeat_idx]
                img_r_pad = img_r[repeat_idx]

                obj_pts = np.vstack([obj_pts, obj_pad])
                img_l = np.vstack([img_l, img_l_pad])
                img_r = np.vstack([img_r, img_r_pad])

                print(
                    f"-- Frame {frame_idx + 1}: "
                    f"points {n} -> {obj_pts.shape[0]}, "
                    f"duplicated {need}"
                )
            else:
                print(f"-- Frame {frame_idx + 1}: points {n}, no padding")

            new_pts_world.append(obj_pts.reshape(-1, 3))
            new_pts_img_l.append(img_l.reshape(-1, 1, 2))
            new_pts_img_r.append(img_r.reshape(-1, 1, 2))

        return new_pts_world, new_pts_img_l, new_pts_img_r

    def detect_rectified_points(self, img_l_gray, img_r_gray):
        points_l = self.detect_points(img_l_gray)
        points_r = self.detect_points(img_r_gray)

        common_tag_ids = sorted(set(points_l.keys()) & set(points_r.keys()))

        if len(common_tag_ids) == 0:
            return None, None

        corners_l = []
        corners_r = []

        for tag_id in common_tag_ids:
            for corner_id in range(4):
                corners_l.append(points_l[tag_id][corner_id])
                corners_r.append(points_r[tag_id][corner_id])

        return (
            np.asarray(corners_l, dtype=np.float32).reshape(-1, 2),
            np.asarray(corners_r, dtype=np.float32).reshape(-1, 2)
        )

    def verify_rectified_size(
            self, img_l_rectified, img_r_rectified, save_path, frame_idx,
            rectified, error_ratio_threshold=3.0):
        """Verify AprilGrid tag size and tag spacing after rectification."""
        img_l_gray = cv2.cvtColor(img_l_rectified, cv2.COLOR_BGR2GRAY) \
            if len(img_l_rectified.shape) == 3 else img_l_rectified
        img_r_gray = cv2.cvtColor(img_r_rectified, cv2.COLOR_BGR2GRAY) \
            if len(img_r_rectified.shape) == 3 else img_r_rectified

        image_points_l = self.detect_points(img_l_gray)
        image_points_r = self.detect_points(img_r_gray)

        common_tag_ids = sorted(
            set(image_points_l.keys()) & set(image_points_r.keys())
        )

        if len(common_tag_ids) == 0:
            return None

        vis = img_l_rectified.copy()
        if len(vis.shape) == 2:
            vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)

        target_tag_size = float(self.tag_size)
        target_tag_space = float(self.tag_space)
        target_tag_pitch = target_tag_size + target_tag_space

        tag_records = []
        all_tag_edges = []
        all_tag_pitch = []

        tag_centers_3d = {}
        tag_centers_2d = {}

        # 1. Check each tag edge length.
        for tag_id in common_tag_ids:
            pts_l = np.asarray(image_points_l[tag_id], dtype=np.float64).reshape(4, 2)
            pts_r = np.asarray(image_points_r[tag_id], dtype=np.float64).reshape(4, 2)

            pts3d = compute_rectified_3d_points(
                pts_l, pts_r, rectified, vertical=(self.cfg.rig == 'top_bottom')
            )

            center_3d = np.nanmean(pts3d, axis=0)
            center_2d = np.mean(pts_l, axis=0)

            tag_centers_3d[tag_id] = center_3d
            tag_centers_2d[tag_id] = center_2d

            edge_pairs = [
                (0, 1),  # bottom edge
                (1, 2),  # right edge
                (2, 3),  # top edge
                (3, 0),  # left edge
            ]

            edge_names = [
                "bottom",
                "right",
                "top",
                "left",
            ]

            edge_lengths = []

            for edge_name, (a, b) in zip(edge_names, edge_pairs):
                if np.isnan(pts3d[a]).any() or np.isnan(pts3d[b]).any():
                    dist = np.nan
                else:
                    dist = float(np.linalg.norm(pts3d[a] - pts3d[b]))

                edge_lengths.append(dist)
                all_tag_edges.append(dist)

                p1 = pts_l[a]
                p2 = pts_l[b]
                mid = ((p1 + p2) * 0.5).astype(int)

                err_ratio = abs(dist - target_tag_size) / target_tag_size * 100.0 \
                    if not np.isnan(dist) else 999.0

                color = (0, 0, 255) if err_ratio > error_ratio_threshold else (0, 255, 0)

                cv2.line(vis, tuple(p1.astype(int)), tuple(p2.astype(int)), color, 2)
                cv2.putText(
                    vis, f"{dist:.1f}", tuple(mid),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1
                )

            tag_records.append({
                "tag_id": int(tag_id),
                "target_tag_size": target_tag_size,
                "mean_edge": float(np.nanmean(edge_lengths)),
                "min_edge": float(np.nanmin(edge_lengths)),
                "max_edge": float(np.nanmax(edge_lengths)),
                "bottom_edge": float(edge_lengths[0]),
                "right_edge": float(edge_lengths[1]),
                "top_edge": float(edge_lengths[2]),
                "left_edge": float(edge_lengths[3]),
            })

        # 2. Check adjacent tag pitch.
        pitch_records = []

        for tag_id in common_tag_ids:
            tag_row = tag_id // self.tags_per_row
            tag_col = tag_id % self.tags_per_row

            neighbor_items = [
                ("right", tag_row, tag_col + 1),
                ("down", tag_row + 1, tag_col),
            ]

            for direction, nr, nc in neighbor_items:
                if nr >= self.tags_per_col or nc >= self.tags_per_row:
                    continue

                neighbor_id = nr * self.tags_per_row + nc

                if neighbor_id not in tag_centers_3d:
                    continue

                p1_3d = tag_centers_3d[tag_id]
                p2_3d = tag_centers_3d[neighbor_id]

                if np.isnan(p1_3d).any() or np.isnan(p2_3d).any():
                    pitch_dist = np.nan
                else:
                    pitch_dist = float(np.linalg.norm(p1_3d - p2_3d))

                all_tag_pitch.append(pitch_dist)

                p1_2d = tag_centers_2d[tag_id]
                p2_2d = tag_centers_2d[neighbor_id]
                mid = ((p1_2d + p2_2d) * 0.5).astype(int)

                err_ratio = abs(pitch_dist - target_tag_pitch) / target_tag_pitch * 100.0 \
                    if not np.isnan(pitch_dist) else 999.0

                color = (0, 0, 255) if err_ratio > error_ratio_threshold else (255, 255, 0)

                cv2.line(vis, tuple(p1_2d.astype(int)), tuple(p2_2d.astype(int)), color, 1)
                cv2.putText(
                    vis, f"P:{pitch_dist:.1f}", tuple(mid),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1
                )

                pitch_records.append({
                    "tag_id": int(tag_id),
                    "neighbor_id": int(neighbor_id),
                    "direction": direction,
                    "target_tag_pitch": target_tag_pitch,
                    "measured_pitch": float(pitch_dist),
                    "pitch_error": float(pitch_dist - target_tag_pitch),
                    "pitch_error_ratio": float(err_ratio),
                })

        tag_size_stats = distance_stats(all_tag_edges, target_tag_size)
        tag_pitch_stats = distance_stats(all_tag_pitch, target_tag_pitch)

        cv2.putText(
            vis,
            f"AprilGrid size check | tag={target_tag_size:.1f}, space={target_tag_space:.1f}, pitch={target_tag_pitch:.1f}",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (255, 255, 255),
            2
        )

        cv2.putText(
            vis,
            f"frame={frame_idx}, common_tags={len(common_tag_ids)}, red=bad>{error_ratio_threshold:.1f}%",
            (20, 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2
        )

        cv2.imwrite(save_path, vis)

        return {
            "frame": int(frame_idx),
            "type": "aprilgrid",

            "target_tag_size": target_tag_size,
            "target_tag_space": target_tag_space,
            "target_tag_pitch": target_tag_pitch,

            "common_tag_count": int(len(common_tag_ids)),
            "tag_size_stats": tag_size_stats,
            "tag_pitch_stats": tag_pitch_stats,

            "tags": tag_records,
            "tag_pitch_records": pitch_records,
        }

    def pose_params(self):
        return self.tags_per_row, self.tags_per_col, self.tag_size + self.tag_space
