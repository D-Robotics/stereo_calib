# -*- coding: utf-8 -*-
"""标定配置与工厂注册表。"""
import os
from dataclasses import dataclass

import yaml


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
    reproj_spec: float = 0.5             # 双目重投影误差合格线(px)，决定标定成功/失败的判定
    epi_spec: float = 0.5                # 极线误差着色阈值(px)：绿 <= 阈值 < 黄 <= 2x阈值 < 红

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


# 板参数的兜底默认值（--target 与 CLI 均未指定时使用，与原 argparse 默认一致）
BOARD_DEFAULTS = {
    "board_type": "chessboard",
    "row": 20,
    "col": 11,
    "block_size": 60,
    "tag_size": 70.0,
    "tag_space": 21.0,
    "dictionary": "t36h11",
}


def load_target_spec(path):
    """解析 kalibr 风格的标定板 yaml，返回本仓库的板参数字典（长度统一换算为 mm）。

    支持两种 target_type（kalibr 命名）：
      aprilgrid:    tagCols/tagRows(tag 数), tagSize(米, 边长), tagSpacing(与 tagSize 的比值)
      checkerboard: boardCols/boardRows(内角点数), spacingMeters(米, 格边长)
      chessboard 为 checkerboard 的别名。

    也兼容本仓库风格的关键字（board_type/row/col/block_size/tag_size/tag_space/dictionary，
    长度单位 mm），同时给出时仓库风格关键字优先。

    注意 row/col 语义：row = 每行角点(tag)数(横向)，col = 每列角点(tag)数(纵向)，
    因此 aprilgrid 的 tagCols -> row、tagRows -> col。
    """
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    target_type = str(
        data.get('target_type', data.get('board_type', ''))
    ).lower().strip()

    if target_type in ('checkerboard', 'chessboard'):
        board_type = 'chessboard'
    elif target_type == 'aprilgrid':
        board_type = 'aprilgrid'
    else:
        raise ValueError(
            f"Unsupported target_type '{target_type}' in {path}: "
            f"expected 'aprilgrid' or 'checkerboard'"
        )

    spec = {'board_type': board_type}

    def _require(keys, what):
        for key in keys:
            if key in data and data[key] is not None:
                return data[key]
        raise ValueError(f"Missing {what} ({' or '.join(keys)}) in target file: {path}")

    if board_type == 'aprilgrid':
        if data.get('tagSize') is not None:
            tag_size_m = float(data['tagSize'])
        elif data.get('tag_size') is not None:
            tag_size_m = float(data['tag_size']) / 1000.0
        else:
            raise ValueError(f"Missing tagSize in target file: {path}")

        if data.get('tagSpacing') is not None:
            # kalibr 约定：tagSpacing 是间距与 tagSize 的比值
            tag_space_m = tag_size_m * float(data['tagSpacing'])
        elif data.get('tag_space') is not None:
            tag_space_m = float(data['tag_space']) / 1000.0
        else:
            raise ValueError(f"Missing tagSpacing in target file: {path}")

        spec['row'] = int(_require(['tagCols', 'row'], 'tagCols'))
        spec['col'] = int(_require(['tagRows', 'col'], 'tagRows'))
        spec['tag_size'] = tag_size_m * 1000.0
        spec['tag_space'] = tag_space_m * 1000.0

        for key in ('tagFamily', 'dictionary'):
            if data.get(key):
                spec['dictionary'] = str(data[key])
                break
    else:
        if data.get('spacingMeters') is not None:
            spacing_m = float(data['spacingMeters'])
        elif data.get('block_size') is not None:
            spacing_m = float(data['block_size']) / 1000.0
        else:
            raise ValueError(f"Missing spacingMeters in target file: {path}")

        spec['row'] = int(_require(['boardCols', 'row'], 'boardCols'))
        spec['col'] = int(_require(['boardRows', 'col'], 'boardRows'))
        spec['block_size'] = spacing_m * 1000.0

    # 仓库风格关键字（mm）优先于换算值
    for key in ('row', 'col', 'block_size', 'tag_size', 'tag_space', 'dictionary'):
        if data.get(key) is not None:
            spec[key] = int(data[key]) if key in ('row', 'col', 'block_size') else data[key]

    return spec


def resolve_board_args(args, target_path=None):
    """按 CLI 显式参数 > --target 文件 > BOARD_DEFAULTS 的优先级补全板参数并写回 args。

    板参数在 argparse 中默认为 None，None 表示 CLI 未显式指定。
    """
    if target_path:
        spec = load_target_spec(target_path)
        print(f'=> Load target file: {os.path.abspath(target_path)}')
        for key in ('board_type', 'row', 'col', 'block_size', 'tag_size', 'tag_space', 'dictionary'):
            if key not in spec:
                continue
            cli_value = getattr(args, key, None)
            if cli_value is None:
                setattr(args, key, spec[key])
                print(f'=>   from target: {key} = {spec[key]}')
            elif cli_value != spec[key]:
                print(f'=>   from CLI (overrides target): {key} = {cli_value} (target: {spec[key]})')

    for key, default in BOARD_DEFAULTS.items():
        if getattr(args, key, None) is None:
            setattr(args, key, default)
