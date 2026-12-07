#!/usr/bin/env python3
"""建图后处理：障碍清理（孤立点/针孔）+ 可选膨胀，输出可直接给 map_server 的地图。

设计约束（与任务书第 2、7 章一致）：
  1. 只读原始 PGM/YAML，绝不覆盖输入；
  2. 清理后的地图用于 AMCL / static_layer，膨胀默认**不烘进**这张图：
     Nav2 的 inflation_layer 在运行时按 cost 衰减膨胀，把膨胀烘死会让
     AMCL 似然场失真、未知区域语义丢失。脚本额外输出一张 ``*_inflated.pgm``
     仅用于“直接吃占据栅格的规划器”或离线对比。
  3. 所有参数都有物理口径，见各 add_argument 的 help。

处理顺序（插入点）：
  map_saver_cli 存图  ->  本脚本（清理，可选膨胀）  ->  map_server / static_layer
                                    |
                                    +--> Nav2 inflation_layer（运行时膨胀，主线）

用法:
    ros2 run diffbot_bringup map_postprocess.py \
        --map /path/raw --out /path/raw_clean \
        --min-cluster-cells 8 --inflation-radius 0.311 \
        --png /path/raw_clean.png --report /path/raw_clean.json
"""
import argparse
import json
import os

import numpy as np
from PIL import Image

UNKNOWN = 205
FREE = 254
OCC = 0


def read_map(prefix):
    with open(prefix + ".yaml", encoding="utf-8") as f:
        meta = {}
        for line in f:
            if ":" not in line:
                continue
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    img = np.array(Image.open(prefix + ".pgm").convert("L"))
    res = float(meta.get("resolution", 0.05))
    origin = meta.get("origin", "[0, 0, 0]").strip("[]").split(",")
    ox, oy = float(origin[0]), float(origin[1])
    meta["resolution"] = res
    meta["origin"] = [ox, oy]
    return img, meta


def disk(radius_cells):
    r = int(radius_cells)
    if r <= 0:
        return None
    y, x = np.ogrid[-r:r + 1, -r:r + 1]
    return (x * x + y * y) <= r * r


def write_map(prefix, img, meta):
    os.makedirs(os.path.dirname(os.path.abspath(prefix)) or ".", exist_ok=True)
    pgm = prefix + ".pgm"
    Image.fromarray(img.astype(np.uint8), mode="L").save(pgm)
    with open(prefix + ".yaml", "w", encoding="utf-8") as f:
        f.write(f"image: {os.path.basename(pgm)}\n")
        f.write("mode: trinary\n")
        f.write(f"resolution: {meta['resolution']}\n")
        f.write("origin: [{}, {}, 0]\n".format(meta["origin"][0], meta["origin"][1]))
        f.write("negate: 0\n")
        f.write("occupied_thresh: 0.65\n")
        f.write("free_thresh: 0.25\n")


def color_png(path, occ, unknown, inflated):
    h, w = occ.shape
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[:] = (255, 255, 255)            # free 白
    rgb[unknown] = (205, 205, 205)      # unknown 灰
    rgb[occ] = (0, 0, 0)                # 障碍 黑
    rgb[inflated & ~occ] = (230, 120, 120)  # 膨胀 红
    Image.fromarray(rgb, mode="RGB").save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True, help="原始地图前缀（不带 .pgm/.yaml）")
    ap.add_argument("--out", default="", help="清理后地图前缀，默认 <map>_clean")
    ap.add_argument(
        "--min-cluster-cells", type=int, default=8,
        help="占用连通块小于该格数则删除（0.05 m 栅格下 8 格=0.02 m²）。"
             "依据：单帧噪声斑点通常 1–3 格；0.12 m 墙的最小可见段约 6–8 格，"
             "取 8 可去噪而不啃短墙。")
    ap.add_argument(
        "--close-radius", type=int, default=0,
        help="形态学闭运算半径（格）。1 可补 1 格针孔、会轻微增厚；默认 0 不改墙厚。")
    ap.add_argument(
        "--fill-hole-cells", type=int, default=0,
        help="封闭在自由空间内、面积<=该格数的未知小洞填为 free；默认 0 关闭。")
    ap.add_argument(
        "--inflation-radius", type=float, default=0.311,
        help="输出 *_inflated.pgm 的膨胀半径（m）。默认 0.311 m = 0.44 m 方形"
             "车体的外接圆半径，保证膨胀图里任意自由格都能容纳整车；"
             "设 0 不输出膨胀图。运行时 Nav2 仍用 inflation_layer（0.35 m）。")
    ap.add_argument("--png", default="", help="可选：输出彩色预览图")
    ap.add_argument("--report", default="", help="可选：输出 JSON 统计")
    args = ap.parse_args()

    out = args.out or (args.map + "_clean")
    img, meta = read_map(args.map)
    res = meta["resolution"]

    occ = img <= 89          # 与 map_saver trinary 的 occupied_thresh=0.65 对应
    free = img >= 250
    unknown = ~occ & ~free

    from scipy import ndimage
    report = {
        "input": args.map,
        "output": out,
        "resolution_m": res,
        "cells_before": {
            "occupied": int(occ.sum()),
            "free": int(free.sum()),
            "unknown": int(unknown.sum()),
            "total": int(img.size),
        },
        "cleaning": {
            "min_cluster_cells": args.min_cluster_cells,
            "close_radius_cells": args.close_radius,
            "fill_hole_cells": args.fill_hole_cells,
        },
    }

    # 1) 删除孤立小占用块
    cleaned = occ.copy()
    removed_cells = 0
    removed_clusters = 0
    if args.min_cluster_cells > 1:
        struct = np.ones((3, 3), dtype=bool)
        labels, n = ndimage.label(occ, structure=struct)
        if n:
            sizes = ndimage.sum(occ, labels, index=np.arange(1, n + 1))
            small = np.where(sizes < args.min_cluster_cells)[0] + 1
            if small.size:
                mask = np.isin(labels, small)
                removed_cells = int(mask.sum())
                removed_clusters = int(small.size)
                cleaned[mask] = False
    report["cleaning"]["removed_clusters"] = removed_clusters
    report["cleaning"]["removed_cells"] = removed_cells

    # 2) 可选闭运算补针孔（不改变大结构）
    closed_cells = 0
    if args.close_radius > 0:
        st = disk(args.close_radius)
        closed = ndimage.binary_closing(cleaned, structure=st)
        closed_cells = int((closed & ~cleaned).sum())
        cleaned = closed
    report["cleaning"]["closed_cells"] = closed_cells

    # 3) 可选填小未知洞
    filled_cells = 0
    if args.fill_hole_cells > 0:
        struct = np.ones((3, 3), dtype=bool)
        labels, n = ndimage.label(unknown, structure=struct)
        border = set(np.unique(np.concatenate([
            labels[0, :], labels[-1, :], labels[:, 0], labels[:, -1]])))
        for i in range(1, n + 1):
            if i in border:
                continue
            m = labels == i
            if m.sum() <= args.fill_hole_cells:
                filled_cells += int(m.sum())
                unknown[m] = False
                free[m] = True
    report["cleaning"]["filled_hole_cells"] = filled_cells

    out_img = np.full_like(img, UNKNOWN)
    out_img[free] = FREE
    out_img[unknown] = UNKNOWN
    out_img[cleaned] = OCC
    write_map(out, out_img, meta)

    report["cells_after_clean"] = {
        "occupied": int(cleaned.sum()),
        "free": int(free.sum()),
        "unknown": int(unknown.sum()),
    }

    # 4) 可选膨胀图（仅给直接吃占据栅格的规划器/离线对比）
    inflated = np.zeros_like(cleaned)
    if args.inflation_radius > 0:
        dist = ndimage.distance_transform_edt(~cleaned) * res
        inflated = (~cleaned) & (dist <= args.inflation_radius)
        # 未知区不膨胀：保留未知语义，避免把未探索区域伪装成障碍
        inflated &= ~unknown
        inf_img = out_img.copy()
        inf_img[inflated] = OCC
        write_map(out + "_inflated", inf_img, meta)
        report["inflation"] = {
            "radius_m": args.inflation_radius,
            "added_cells": int(inflated.sum()),
            "added_area_m2": round(float(inflated.sum()) * res * res, 3),
            "note": "仅离线膨胀图；主线导航请用 Nav2 inflation_layer",
        }

    if args.png:
        os.makedirs(os.path.dirname(os.path.abspath(args.png)) or ".", exist_ok=True)
        color_png(args.png, cleaned, unknown, inflated)
    if args.report:
        os.makedirs(os.path.dirname(os.path.abspath(args.report)) or ".",
                    exist_ok=True)
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)

    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
