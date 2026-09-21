#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
无头(headless)环境下运行 calib.py 的入口脚本。

在无显示器 / 无 GUI 库(libGL/GTK) 的容器里：
  1) 强制 matplotlib 使用 Agg 后端（可直接 savefig 到文件）；
  2) 屏蔽 OpenCV 的 GUI 调用（imshow/namedWindow/waitKey ...）为空操作，
     只保留 cv2.imwrite 等非 GUI 功能；
  3) 原样转发命令行参数给 calib.py。

用法与 calib.py 完全一致，例如：
    .venv/bin/python headless_calib.py --raw_dir=./data/raw \
        --board_type=chessboard --row=20 --col=11 --block_size=60 --model=pinhole
"""
import sys
import runpy

import matplotlib
matplotlib.use("Agg")

import cv2

_NOOP = lambda *a, **k: None
for _name in ("imshow", "namedWindow", "resizeWindow", "moveWindow",
              "setWindowTitle", "setWindowProperty", "createTrackbar",
              "destroyWindow", "destroyAllWindows", "startWindowThread"):
    if hasattr(cv2, _name):
        setattr(cv2, _name, _NOOP)
for _name, _ret in (("waitKey", -1), ("pollKey", -1),
                    ("getTrackbarPos", 0), ("getWindowProperty", 0)):
    if hasattr(cv2, _name):
        setattr(cv2, _name, lambda *_a, _r=_ret, **_k: _r)

sys.argv = ["calib.py"] + sys.argv[1:]
runpy.run_path("calib.py", run_name="__main__")
