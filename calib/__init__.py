# -*- coding: utf-8 -*-
"""双目标定库：基类 + 3 个模型子类（pinhole/fish/mei）+ 2 种标定板策略（chessboard/aprilgrid）。"""
from .config import (
    CalibConfig,
    create_board,
    create_calibrator,
    register_board,
    register_model,
    load_target_spec,
    resolve_board_args,
)
from .geometry import (
    RectifiedParams,
    compute_rectified_3d_points,
    distance_stats,
)
from .board import BoardPattern, ChessboardPattern, AprilGridPattern
from .base import CalibratorBase, detect_model_from_calib_file, sibling_dir

# 导入触发模型注册
from . import pinhole  # noqa: F401
from . import fisheye  # noqa: F401
from . import mei  # noqa: F401

__all__ = [
    "CalibConfig",
    "create_board",
    "create_calibrator",
    "register_board",
    "register_model",
    "load_target_spec",
    "resolve_board_args",
    "RectifiedParams",
    "compute_rectified_3d_points",
    "distance_stats",
    "BoardPattern",
    "ChessboardPattern",
    "AprilGridPattern",
    "CalibratorBase",
    "detect_model_from_calib_file",
    "sibling_dir",
]
