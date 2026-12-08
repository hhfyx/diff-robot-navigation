"""离线栅格地图：加载 pgm/yaml，按 ROS 三值语义转占据栅格，并做安全膨胀。

坐标系约定（与 map_server 一致）：
  - 世界坐标 x 向右、y 向上，分辨率 resolution 米/格；
  - 图像第 0 行在顶部，加载后上下翻转，使内部数组 row 0 对应地图底部；
  - 栅格格心世界坐标 = origin + (index + 0.5) * resolution。
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage


@dataclass
class GridMap:
    """占据栅格地图。data=True 表示不可通行（障碍、未知、越界）。"""

    name: str
    data: np.ndarray            # bool，True = 不可通行（已含膨胀）
    raw: np.ndarray             # uint8 灰度图（已上下翻转），仅用于绘图
    resolution: float
    origin: Tuple[float, float]
    inflate_radius: float
    occupied: np.ndarray = field(default=None, repr=False)  # 原始占据，便于统计

    # ------------------------------------------------------------ 基本属性
    @property
    def height(self) -> int:
        return int(self.data.shape[0])

    @property
    def width(self) -> int:
        return int(self.data.shape[1])

    @property
    def bounds(self) -> Tuple[float, float, float, float]:
        ox, oy = self.origin
        return (ox, oy, ox + self.width * self.resolution,
                oy + self.height * self.resolution)

    # ------------------------------------------------------------ 坐标转换
    def world_to_cell(self, xy) -> Tuple[int, int]:
        ox, oy = self.origin
        col = int(math.floor((xy[0] - ox) / self.resolution))
        row = int(math.floor((xy[1] - oy) / self.resolution))
        return row, col

    def cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        ox, oy = self.origin
        return (ox + (col + 0.5) * self.resolution,
                oy + (row + 0.5) * self.resolution)

    def in_bounds_cell(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free_cell(self, row: int, col: int) -> bool:
        return self.in_bounds_cell(row, col) and not bool(self.data[row, col])

    def is_free_world(self, xy) -> bool:
        row, col = self.world_to_cell(xy)
        return self.is_free_cell(row, col)

    # ------------------------------------------------------------ 碰撞检测
    def segment_free(self, p, q, step: Optional[float] = None) -> bool:
        """连续线段是否完全位于可通行区域（按 step 采样，默认半分辨率）。"""
        if step is None:
            step = self.resolution * 0.5
        p = np.asarray(p, dtype=float)
        q = np.asarray(q, dtype=float)
        length = float(np.hypot(*(q - p)))
        if length < 1e-9:
            return self.is_free_world(p)
        n = max(2, int(math.ceil(length / step)) + 1)
        t = np.linspace(0.0, 1.0, n)
        pts = p[None, :] + t[:, None] * (q - p)[None, :]
        ox, oy = self.origin
        cols = np.floor((pts[:, 0] - ox) / self.resolution).astype(int)
        rows = np.floor((pts[:, 1] - oy) / self.resolution).astype(int)
        valid = ((rows >= 0) & (rows < self.height) &
                 (cols >= 0) & (cols < self.width))
        if not bool(np.all(valid)):
            return False
        return not bool(np.any(self.data[rows, cols]))

    def nearest_free(self, xy, max_radius: float = 1.0) -> Optional[Tuple[float, float]]:
        """返回距给定世界点最近的可通行格心坐标；找不到返回 None。"""
        r0, c0 = self.world_to_cell(xy)
        best = None
        best_d = float("inf")
        max_cells = int(math.ceil(max_radius / self.resolution))
        for dr in range(-max_cells, max_cells + 1):
            for dc in range(-max_cells, max_cells + 1):
                r, c = r0 + dr, c0 + dc
                if not self.is_free_cell(r, c):
                    continue
                wx, wy = self.cell_to_world(r, c)
                d = math.hypot(wx - xy[0], wy - xy[1])
                if d < best_d:
                    best_d = d
                    best = (wx, wy)
        if best is not None and best_d <= max_radius:
            return best
        return None


def load_grid_map(yaml_path: str, inflate_radius: float = 0.15) -> GridMap:
    """从 ROS map_server 的 yaml+pgm 载入栅格，并按 inflate_radius 做安全膨胀。"""
    yaml_path = os.path.abspath(yaml_path)
    with open(yaml_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    image_path = os.path.join(os.path.dirname(yaml_path), cfg["image"])
    raw = np.array(Image.open(image_path).convert("L"), dtype=np.uint8)
    raw = np.flipud(raw)  # row 0 -> 地图底部

    resolution = float(cfg.get("resolution", 0.05))
    ox, oy = float(cfg["origin"][0]), float(cfg["origin"][1])
    negate = int(cfg.get("negate", 0))
    occ_thresh = float(cfg.get("occupied_thresh", 0.65))
    free_thresh = float(cfg.get("free_thresh", 0.25))

    prob = raw.astype(np.float32) / 255.0
    if not negate:
        prob = 1.0 - prob
    occupied = prob > occ_thresh
    free = prob < free_thresh
    unknown = ~(occupied | free)
    blocked = occupied | unknown

    if inflate_radius > 0.0:
        dist_cells = ndimage.distance_transform_edt(~blocked)
        blocked = blocked | (dist_cells * resolution <= inflate_radius + 1e-9)

    name = os.path.splitext(os.path.basename(yaml_path))[0]
    return GridMap(
        name=name,
        data=blocked,
        raw=raw,
        resolution=resolution,
        origin=(ox, oy),
        inflate_radius=inflate_radius,
        occupied=occupied,
    )
