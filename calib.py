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

双目标定入口：解析命令行参数 -> 构建标定器（calib）-> 拆分 combine 图
-> 标定 -> 保存结果 -> 极线矫正与尺寸/对齐校验。
"""
import argparse
import os
import shutil

import cv2
import numpy as np

from calib import CalibConfig, create_calibrator, detect_model_from_calib_file
from utils.str_utils import colormsg


def build_parser():
    parser = argparse.ArgumentParser(description="Stereo Calib")
    parser.add_argument("--raw_dir", type=str, default=r'./data/chessboard_ori/raw', help='raw combined stereo image dir')
    parser.add_argument("--left_dir", type=str, default=None, help='pre-split left image dir (use with --right_dir)')
    parser.add_argument("--right_dir", type=str, default=None, help='pre-split right image dir (use with --left_dir)')
    parser.add_argument("--load_calib", type=str, default=None, help='load calibration params from JSON/YAML and only rectify (skip calibration)')
    parser.add_argument("--board_type", type=str, default="chessboard", choices=["chessboard", "aprilgrid"],
                        help="calibration board type")
    parser.add_argument("--row", type=int, default=20, help="chessboard: inner corners per row; aprilgrid: tags per row")
    parser.add_argument("--col", type=int, default=11, help="chessboard: inner corners per col; aprilgrid: tags per col")
    parser.add_argument("--block_size", type=int, default=60, help='chessboard block size')
    parser.add_argument("--left_down", action="store_true",
                        help='left up right down left_down=False; left down right up left_down=True')
    parser.add_argument("--rig", type=str, default="left_right", choices=["left_right", "top_bottom"],
                        help='left_right: horizontal epipolar alignment; top_bottom: vertical (y-direction) epipolar alignment')
    parser.add_argument("--tag_size", type=float, default=70, help="aprilgrid tag size")
    parser.add_argument("--tag_space", type=float, default=21, help="aprilgrid tag spacing, same unit as tag_size")
    parser.add_argument("--dictionary", type=str, default="t36h11", help="aprilgrid dictionary, e.g. t36h11 or t36h11b1")
    parser.add_argument("--rect_w", type=int, default=-1, help='rectify image width')
    parser.add_argument("--rect_h", type=int, default=-1, help='rectify image height')
    parser.add_argument("--model", type=str, default='pinhole', help='opt [pinhole, fish, mei]')
    parser.add_argument("--pose_view", type=str, default="camera", choices=["camera", "board"],
                        help="camera: draw camera poses in board frame; board: draw board poses in camera frame")
    parser.add_argument("--fish_fill_duplicate_points", action="store_true",
                        help="Only for experiment: duplicate AprilGrid stereo points to make every frame have the same point count.")
    return parser


def build_config(args):
    return CalibConfig(
        raw_dir=args.raw_dir,
        left_dir=args.left_dir,
        right_dir=args.right_dir,
        load_calib=args.load_calib,
        board_type=args.board_type,
        row=args.row,
        col=args.col,
        block_size=args.block_size,
        left_down=args.left_down,
        rig=args.rig,
        tag_size=args.tag_size,
        tag_space=args.tag_space,
        dictionary=args.dictionary,
        rect_w=args.rect_w,
        rect_h=args.rect_h,
        model=args.model,
        pose_view=args.pose_view,
        fish_fill_duplicate_points=args.fish_fill_duplicate_points,
    )


def main():
    args = build_parser().parse_args()
    cfg = build_config(args)

    assert cfg.model in ['pinhole', 'fish', 'mei']
    if cfg.load_calib:
        cfg.model = detect_model_from_calib_file(cfg.load_calib)
        print(f'=> auto-detected model from calib file: {cfg.model}')
    model = cfg.model

    # =================== 1. 确定输入 + 清理旧结果 + 拆分 combine 图 ===================
    print('=> =================== 1 ====================')

    # 两种输入方式：
    #  1) --left_dir + --right_dir：左右图已分开存放，直接使用；
    #  2) --raw_dir（默认）：combine 图（上下拼接），先拆分为 left/right。
    if cfg.left_dir and cfg.right_dir:
        dir_l = os.path.abspath(cfg.left_dir)
        dir_r = os.path.abspath(cfg.right_dir)
        base_dir = os.path.dirname(dir_l)
        print('=> Use pre-split left/right image dirs:')
        print(f'=>   left : {dir_l}')
        print(f'=>   right: {dir_r}')
    else:
        raw_dir = cfg.raw_dir
        dir_l = os.path.abspath(os.path.join(raw_dir, '..', 'left'))
        dir_r = os.path.abspath(os.path.join(raw_dir, '..', 'right'))
        base_dir = os.path.abspath(os.path.join(raw_dir, '..'))

        # 拆分 combine 图（上下拼接 -> 左右图）
        if os.path.exists(raw_dir):
            for raw_filename in sorted(os.listdir(raw_dir)):
                print('=> -------------------------------')
                print(f'=> {raw_filename}')
                raw_filepath = os.path.join(raw_dir, raw_filename)
                raw_img = cv2.imread(raw_filepath, cv2.IMREAD_GRAYSCALE)
                if raw_img is None:
                    print(f'=> skip non-image file: {raw_filename}')
                    continue
                height, width = raw_img.shape
                print(f'=> height: {height}, width: {width}')
                if cfg.left_down:
                    right_img = raw_img[:height // 2, :]
                    left_img = raw_img[height // 2:, :]
                else:
                    left_img = raw_img[:height // 2, :]
                    right_img = raw_img[height // 2:, :]
                os.makedirs(dir_l, exist_ok=True)
                os.makedirs(dir_r, exist_ok=True)
                cv2.imwrite(os.path.join(dir_l, f'left{raw_filename[-8:]}'), left_img)
                cv2.imwrite(os.path.join(dir_r, f'right{raw_filename[-8:]}'), right_img)

    # 清理旧结果（输入目录 raw/left/right 受保护，不会被误删）
    protected = {os.path.abspath(cfg.raw_dir), dir_l, dir_r}

    def _rm_out(name):
        target = os.path.abspath(os.path.join(base_dir, name))
        if any(target == p or target.startswith(p + os.sep) for p in protected):
            print(f'=> skip cleaning {target} (contains input images)')
            return
        if os.path.isdir(target):
            shutil.rmtree(target)

    for name in [
        'chessboard',
        'aprilgrid',
        f'pose_distribution_{model}',
        f'reproject_distribution_{model}',
        f'reproject_overlay_{model}',
        f'rectify_{model}',
        f'epipolar_alignment_{model}',
        f'rectified_size_check_{model}',
    ]:
        _rm_out(name)

    if cfg.board_type == 'chessboard':
        os.makedirs(os.path.join(base_dir, 'chessboard'), exist_ok=True)
    elif cfg.board_type == 'aprilgrid':
        os.makedirs(os.path.join(base_dir, 'aprilgrid'), exist_ok=True)

    epipolar_dir = os.path.join(base_dir, f'epipolar_alignment_{model}')
    os.makedirs(epipolar_dir, exist_ok=True)
    size_check_dir = os.path.join(base_dir, f'rectified_size_check_{model}')
    os.makedirs(size_check_dir, exist_ok=True)

    # =================== 2. 标定（或加载标定参数，仅矫正） ===================
    print('=> =================== 2 ====================')
    sc = create_calibrator(cfg)
    if cfg.load_calib:
        sc.load_calib_file(cfg.load_calib)
        sc.prt_stereo_param()
    else:
        sc.calib(dir_l=dir_l, dir_r=dir_r)
        sc.prt_stereo_param()
        sc.save_json(os.path.join(base_dir, f'calib_{model}.json'))
        sc.save_yaml(os.path.join(base_dir, f'stereo_{model}.yaml'))
        sc.save_opencv_yaml(os.path.join(base_dir, f'stereo_opencv_{model}.yaml'))

    # =================== 3. 极线矫正 + 尺寸/对齐校验 ===================
    print('=> =================== 3 ====================')
    parent_dir = base_dir
    rectify_left_dir = os.path.join(parent_dir, "rectify_left")
    rectify_right_dir = os.path.join(parent_dir, "rectify_right")
    raw_left_dir = dir_l
    raw_right_dir = dir_r

    if os.path.isdir(rectify_left_dir) and os.path.isdir(rectify_right_dir):
        left_dir = rectify_left_dir
        right_dir = rectify_right_dir
        print(f'-- Use rectified image pairs:')
        print(f'-- left : {left_dir}')
        print(f'-- right: {right_dir}')
    elif os.path.isdir(raw_left_dir) and os.path.isdir(raw_right_dir):
        left_dir = raw_left_dir
        right_dir = raw_right_dir
        print(f'-- Use raw image pairs:')
        print(f'-- left : {left_dir}')
        print(f'-- right: {right_dir}')
    else:
        raise RuntimeError(
            f'Cannot find image pair directories.\n'
            f'Tried:\n'
            f'  {rectify_left_dir}\n'
            f'  {rectify_right_dir}\n'
            f'  {raw_left_dir}\n'
            f'  {raw_right_dir}'
        )

    def get_image_list(img_dir):
        exts = ('.png', '.jpg', '.jpeg', '.bmp', '.tiff')
        paths = [
            os.path.join(img_dir, f)
            for f in os.listdir(img_dir)
            if f.lower().endswith(exts)
        ]
        return sorted(paths)

    left_img_filepaths = get_image_list(left_dir)
    right_img_filepaths = get_image_list(right_dir)

    print(f'-- left image count : {len(left_img_filepaths)}')
    print(f'-- right image count: {len(right_img_filepaths)}')

    assert len(left_img_filepaths) == len(right_img_filepaths), \
        f'Left/right image count mismatch: {len(left_img_filepaths)} vs {len(right_img_filepaths)}'

    err_axis = 'dx' if sc.is_vertical() else 'dy'
    all_epipolar_dy = []
    used_records = []
    skipped_records = []
    for i in range(len(left_img_filepaths)):
        filedir, left_filename = os.path.split(left_img_filepaths[i])
        _, right_filename = os.path.split(right_img_filepaths[i])

        print(f'=> Rectify img: {left_img_filepaths[i]} {right_img_filepaths[i]}')
        img_l_rectified, img_r_rectified = sc.rectify_img(left_img_filepaths[i], right_img_filepaths[i])

        result_dir = os.path.join(filedir, '..', f'rectify_{model}')
        os.makedirs(result_dir, exist_ok=True)

        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-left.png'), img_l_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-right.png'), img_r_rectified)

        # 仅矫正模式：只保存矫正图，跳过依赖标定板的校验
        if cfg.load_calib:
            continue

        size_check_record = sc.verify_rectified_board_size(
            img_l_rectified,
            img_r_rectified,
            os.path.join(size_check_dir, f"{i + 1:06}-size-check.png"),
            frame_idx=i + 1,
            error_ratio_threshold=3.0
        )
        if size_check_record is not None:
            print(f"-- Rectified size check {i + 1:06}: {size_check_record}")
        else:
            print(f"-- Rectified size check {i + 1:06}: board not detected, skip.")

        if len(img_l_rectified.shape) == 3:
            img_l_gray_rectified = cv2.cvtColor(img_l_rectified, cv2.COLOR_BGR2GRAY)
        else:
            img_l_gray_rectified = img_l_rectified

        if len(img_r_rectified.shape) == 3:
            img_r_gray_rectified = cv2.cvtColor(img_r_rectified, cv2.COLOR_BGR2GRAY)
        else:
            img_r_gray_rectified = img_r_rectified

        points_l_rect, points_r_rect = sc.detect_rectified_board_points(
            img_l_gray_rectified,
            img_r_gray_rectified
        )

        if points_l_rect is not None and points_r_rect is not None:
            mean_dy, min_dy, max_dy, num_points = sc.draw_epipolar_alignment_error(
                img_l_rectified,
                img_r_rectified,
                points_l_rect,
                points_r_rect,
                os.path.join(epipolar_dir, f'{i + 1:>06}-epipolar.png')
            )
            dy = np.abs(sc.epipolar_error(points_l_rect, points_r_rect))
            all_epipolar_dy.extend(dy.tolist())
            used_records.append({
                "idx": i + 1,
                "left": left_img_filepaths[i],
                "right": right_img_filepaths[i],
                "mean_dy": float(mean_dy),
                "min_dy": float(min_dy),
                "max_dy": float(max_dy),
                "num_points": int(num_points),
            })

            print(
                f"-- Rectified epipolar {i + 1:06}: "
                f"mean|{err_axis}|={mean_dy:.3f}px, "
                f"min|{err_axis}|={min_dy:.3f}px, "
                f"max|{err_axis}|={max_dy:.3f}px, "
                f"points={num_points}"
            )
        else:
            print(f"-- Rectified epipolar {i + 1:06}: board not detected, skip.")
            skipped_records.append({
                "idx": i + 1,
                "left": left_img_filepaths[i],
                "right": right_img_filepaths[i],
                "reason": "board_not_detected",
            })

        img_l_rectified = np.where(img_l_rectified == (0, 0, 0), (0, 0, 255), img_l_rectified)
        img_r_rectified = np.where(img_r_rectified == (0, 0, 0), (0, 0, 255), img_r_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-visual-left.png'), img_l_rectified)
        cv2.imwrite(os.path.join(result_dir, f'{i + 1:>03}-visual-right.png'), img_r_rectified)

    if not cfg.load_calib:
        summary_txt = os.path.join(epipolar_dir, "epipolar_alignment_summary.txt")
        with open(summary_txt, "w", encoding="utf-8") as f:
            if len(all_epipolar_dy) > 0:
                all_epipolar_dy = np.asarray(all_epipolar_dy, dtype=np.float64)

                global_mean_dy = float(np.mean(all_epipolar_dy))
                global_median_dy = float(np.median(all_epipolar_dy))
                global_max_dy = float(np.max(all_epipolar_dy))

                summary_lines = [
                    "-- ================= Epipolar Alignment Summary =================",
                    f"-- rectify img [width, height]: [{img_l_rectified.shape[1]}, {img_l_rectified.shape[0]}]",
                    f"-- Global mean |Δ{err_axis}|   : {global_mean_dy:.6f} px",
                    f"-- Global median |Δ{err_axis}| : {global_median_dy:.6f} px",
                    f"-- Global max |Δ{err_axis}|    : {global_max_dy:.6f} px",
                    f"-- Used image pairs   : {len(used_records)}",
                    f"-- Skipped image pairs: {len(skipped_records)}",
                    ""
                ]

                for line in summary_lines:
                    print(line)
                    f.write(line + "\n")

                f.write("-- ================= Used Image Pairs =================\n")

                for item in used_records:
                    line = (
                        f"[USED] idx={item['idx']:03d} "
                        f"mean|dy|={item['mean_dy']:.6f}px "
                        f"min|dy|={item['min_dy']:.6f}px "
                        f"max|dy|={item['max_dy']:.6f}px "
                        f"points={item['num_points']}\n"
                        f"       left : {item['left']}\n"
                        f"       right: {item['right']}"
                    )
                    f.write(line + "\n")

                f.write("\n")

                f.write("-- ================= Skipped Image Pairs =================\n")

                for item in skipped_records:
                    line = (
                        f"[SKIP] idx={item['idx']:03d} "
                        f"reason={item['reason']}\n"
                        f"       left : {item['left']}\n"
                        f"       right: {item['right']}"
                    )
                    f.write(line + "\n")
            else:
                msg = "-- No valid epipolar alignment image pairs."
                print(msg)
                f.write(msg + "\n")
        print("")
        print(f"-- Save epipolar summary: {os.path.abspath(summary_txt)}")

    print('=================================================================================')
    if cfg.load_calib:
        print(colormsg(
            '=> Rectification finished (loaded calibration params, no calibration performed).',
            color='green'))
    elif sc.reproj_err_stereo < 0.5:
        print(colormsg(
            '=> The reprojection error is less than 0.5, and the calibration is successful. Please confirm whether the image in the `rectify` directory has been corrected successfully.',
            color='green'))
    else:
        print(colormsg(
            '=> The reprojection error is greater than 0.5, and the calibration failed. Please collect the checkerboard image again..'))
    print('=================================================================================')


if __name__ == '__main__':
    main()
