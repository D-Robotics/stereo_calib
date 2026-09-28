# -*- coding: utf-8 -*-
"""标定配置与工厂注册表。"""
from dataclasses import dataclass


@dataclass
class CalibConfig:
    raw_dir: str = "./data/calib_imgs/raw"
    left_dir: str = None                 # 已分开的左目图目录（与 right_dir 一起提供时优先于 raw_dir）
    right_dir: str = None                # 已分开的右目图目录
    load_calib: str = None               # 加载标定参数文件(json/yaml)，仅矫正不标定
    board_type: str = "chessboard"       # chessboard | aprilgrid
    row: int = 20                        # chessboard: 每行内角点 / aprilgrid: 每行 tag 数
    col: int = 11                        # chessboard: 每列内角点 / aprilgrid: 每列 tag 数
    block_size: int = 60                 # chessboard 格边长
    left_down: bool = False              # combine 图中左图在下半部分
    rig: str = "left_right"              # left_right(水平极线) | top_bottom(垂直极线/y 方向对齐)
    tag_size: float = 70.0               # aprilgrid tag 边长
    tag_space: float = 21.0              # aprilgrid tag 间距
    dictionary: str = "t36h11"           # aprilgrid 字典
    rect_w: int = -1                     # 校正图宽，-1 表示原尺寸
    rect_h: int = -1                     # 校正图高，-1 表示原尺寸
    model: str = "pinhole"               # pinhole | fish | mei
    pose_view: str = "camera"            # camera | board
    fish_fill_duplicate_points: bool = False

    def build_board(self):
        return create_board(self)

    def build_calibrator(self):
        return create_calibrator(self)


_BOARDS = {}
_MODELS = {}


def register_board(name):
    def deco(cls):
        _BOARDS[name] = cls
        return cls
    return deco


def register_model(name):
    def deco(cls):
        _MODELS[name] = cls
        return cls
    return deco


def create_board(cfg: CalibConfig):
    try:
        cls = _BOARDS[cfg.board_type]
    except KeyError:
        raise ValueError(f"Unknown board_type: {cfg.board_type}")
    return cls(cfg)


def create_calibrator(cfg: CalibConfig):
    try:
        cls = _MODELS[cfg.model]
    except KeyError:
        raise ValueError(f"Unknown model: {cfg.model}")
    return cls(cfg)
