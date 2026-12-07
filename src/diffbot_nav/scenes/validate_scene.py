#!/usr/bin/env python3
"""三个场景的统一离线校验：起终点可达性 + footprint 0.44 x 0.44 m 净空。

判据（与既有 2026-11-30 live-map 口径一致）：
  - 致死净空 0.23 m：Nav2 内切圆（0.22）+ 1 cm，膨胀层不致命；
  - 整车净空 0.311 m：车体半对角线，整车任意朝向不出障碍；
  - 舒适净空 0.36 m：整车 + 5 cm 余量；
  - 瓶颈净空：start->goal 仍连通的最大阈值，约等于最窄通道半宽
    （走廊净宽 ≈ 2 x 瓶颈净空）。

用法:
    python3 validate_scene.py --scene all --out <目录>
"""
import argparse
import importlib
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scene_common as C  # noqa: E402

RES = 0.05
SCENES = ("restaurant", "hotel", "classroom")


def load(scene):
    mod = importlib.import_module("%s.gen_%s" % (scene, scene))
    return mod


def obstacles(geo, people_at_start=False):
    obs = [("rect", d["name"], d["cx"], d["cy"], d["sx"], d["sy"])
           for d in geo["static_rects"]]
    obs += [("circ", d["name"], d["cx"], d["cy"], d["r"], 0.0)
            for d in geo["static_circles"]]
    if people_at_start:
        for p in geo["people"]:
            x, y = p["route"][0]
            obs.append(("circ", p["name"], x, y, p["radius"], 0.0))
    return obs


def bounds(geo, margin=0.7):
    hx, hy = geo["room"]["hx"], geo["room"]["hy"]
    return (-hx - margin, hx + margin, -hy - margin, hy + margin)


def rasterize(obs, b):
    x0, x1, y0, y1 = b
    nx = int(round((x1 - x0) / RES))
    ny = int(round((y1 - y0) / RES))
    occ = np.zeros((ny, nx), dtype=bool)
    for (kind, _n, cx, cy, a, c) in obs:
        if kind == "rect":
            c0 = int(max(0, math.floor((cx - a / 2 - x0) / RES)))
            c1 = int(min(nx, math.ceil((cx + a / 2 - x0) / RES)))
            r0 = int(max(0, math.floor((cy - c / 2 - y0) / RES)))
            r1 = int(min(ny, math.ceil((cy + c / 2 - y0) / RES)))
            occ[r0:r1, c0:c1] = True
        else:
            d = max(1, int(math.ceil(a / RES)))
            ic, ir = int((cx - x0) / RES), int((cy - y0) / RES)
            for rr in range(max(0, ir - d), min(ny, ir + d + 1)):
                for cc in range(max(0, ic - d), min(nx, ic + d + 1)):
                    if math.hypot((cc + 0.5) * RES + x0 - cx,
                                  (rr + 0.5) * RES + y0 - cy) <= a:
                        occ[rr, cc] = True
    from scipy.ndimage import distance_transform_edt
    dist = distance_transform_edt(~occ) * RES
    return occ, dist


def to_cell(x, y, b):
    ny = int(round((b[3] - b[2]) / RES))
    nx = int(round((b[1] - b[0]) / RES))
    c = int((x - b[0]) / RES)
    r = int((y - b[2]) / RES)
    return max(0, min(ny - 1, r)), max(0, min(nx - 1, c))


def reach(dist, th, start, goal, b):
    ny, nx = dist.shape
    free = dist >= th
    sr, sc = to_cell(start[0], start[1], b)
    gr, gc = to_cell(goal[0], goal[1], b)
    if not free[sr, sc] or not free[gr, gc]:
        return False, 0
    seen = np.zeros_like(free, dtype=bool)
    seen[sr, sc] = True
    stack = [(sr, sc)]
    while stack:
        r, c = stack.pop()
        if (r, c) == (gr, gc):
            return True, int(seen.sum())
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = r + dr, c + dc
                if 0 <= rr < ny and 0 <= cc < nx and free[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    stack.append((rr, cc))
    return bool(free[gr, gc] and seen[gr, gc]), int(seen.sum())


def shortest_path(dist, th, start, goal, b):
    """阈值 th 下 start->goal 的最短 8 邻接路径（cells）。"""
    import heapq
    ny, nx = dist.shape
    free = dist >= th
    s = to_cell(start[0], start[1], b)
    g = to_cell(goal[0], goal[1], b)
    if not free[s[0], s[1]] or not free[g[0], g[1]]:
        return None
    best = {s: 0.0}
    prev = {s: None}
    pq = [(0.0, s)]
    while pq:
        f, cur = heapq.heappop(pq)
        if cur == g:
            break
        if f > best[cur] + 1e-12:
            continue
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = cur[0] + dr, cur[1] + dc
                if not (0 <= rr < ny and 0 <= cc < nx and free[rr, cc]):
                    continue
                nc = f + math.hypot(dr, dc) * RES
                if (rr, cc) not in best or nc < best[(rr, cc)]:
                    best[(rr, cc)] = nc
                    prev[(rr, cc)] = cur
                    heapq.heappush(pq, (nc, (rr, cc)))
    if g not in prev:
        return None
    cells = []
    cur = g
    while cur is not None:
        cells.append(cur)
        cur = prev[cur]
    return list(reversed(cells))


def cells_xy(cells, b):
    return [(b[0] + (c + 0.5) * RES, b[2] + (r + 0.5) * RES) for (r, c) in cells]


def rect_dist(px, py, cx, cy, sx, sy):
    dx = max(abs(px - cx) - sx / 2.0, 0.0)
    dy = max(abs(py - cy) - sy / 2.0, 0.0)
    return math.hypot(dx, dy)


def circ_dist(px, py, cx, cy, r):
    return max(math.hypot(px - cx, py - cy) - r, 0.0)


def footprint_points(x, y, yaw, half=0.22):
    c, s = math.cos(yaw), math.sin(yaw)
    loc = [(half, half), (half, -half), (-half, half), (-half, -half),
           (half, 0.0), (-half, 0.0), (0.0, half), (0.0, -half)]
    return [(x + c * lx - s * ly, y + s * lx + c * ly) for (lx, ly) in loc]


def footprint_clearance(x, y, yaw, obs):
    best = 9.9
    for (px, py) in footprint_points(x, y, yaw):
        for (kind, _n, cx, cy, a, c) in obs:
            if kind == "rect":
                d = rect_dist(px, py, cx, cy, a, c)
                if abs(px - cx) <= a / 2 and abs(py - cy) <= c / 2:
                    d = -0.01
            else:
                d = circ_dist(px, py, cx, cy, a)
                if math.hypot(px - cx, py - cy) < a:
                    d = -0.01
            if d < best:
                best = d
    return best


def box_clearance(x, y, sx, sy, skip, obs):
    """轴对齐矩形（动态家具）到其它障碍的最小距离，跳过自身。"""
    best = 9.9
    for (kind, n, cx, cy, a, c) in obs:
        if n == skip:
            continue
        if kind == "rect":
            dx = max(abs(x - cx) - (sx + a) / 2.0, 0.0)
            dy = max(abs(y - cy) - (sy + c) / 2.0, 0.0)
            d = math.hypot(dx, dy)
        else:
            dx = max(abs(x - cx) - sx / 2.0, 0.0)
            dy = max(abs(y - cy) - sy / 2.0, 0.0)
            d = max(math.hypot(dx, dy) - a, 0.0)
        if d < best:
            best = d
    return best


def validate(scene):
    mod = load(scene)
    geo = mod.geometry()
    b = bounds(geo)
    obs = obstacles(geo, people_at_start=False)
    occ, dist = rasterize(obs, b)

    start = (geo["start"]["x"], geo["start"]["y"])
    goal = (geo["goal"]["x"], geo["goal"]["y"])
    sr, sc = to_cell(start[0], start[1], b)
    gr, gc = to_cell(goal[0], goal[1], b)

    rep = {
        "scene": scene,
        "grid": {"res": RES, "x0": b[0], "y0": b[2],
                 "nx": occ.shape[1], "ny": occ.shape[0]},
        "obstacle_cells": int(occ.sum()),
        "start": {"xy": list(start), "clearance_m": round(float(dist[sr, sc]), 3)},
        "goal": {"xy": list(goal), "clearance_m": round(float(dist[gr, gc]), 3)},
        "spawn": {"xy": list(geo["spawn"][:2]),
                  "clearance_m": round(float(dist[to_cell(geo["spawn"][0], geo["spawn"][1], b)]), 3)},
        "reach": {},
        "bottleneck_clearance_m": None,
        "path": None,
    }

    for th in (0.23, 0.311, 0.36, 0.50):
        ok, nfree = reach(dist, th, start, goal, b)
        rep["reach"][str(th)] = {"start_goal": ok, "free_cells": nfree}

    # 瓶颈：能连通的最大阈值
    th = 0.10
    best = 0.0
    while th <= 1.20:
        ok, _ = reach(dist, th, start, goal, b)
        if not ok:
            break
        best = th
        th += 0.02
    rep["bottleneck_clearance_m"] = round(best, 2)

    # 规划路径按“舒适净空 0.36 m”走（若瓶颈低于 0.36 则按瓶颈走），
    # 这样得到的是可实际执行的路线，而不是贴着障碍角的最短折线。
    th_path = round(min(0.36, best), 3)
    rep["path_threshold_m"] = th_path
    cells = shortest_path(dist, th_path, start, goal, b)
    if cells:
        pts = cells_xy(cells, b)
        yaws = []
        for i, (x, y) in enumerate(pts):
            j = min(i + 1, len(pts) - 1)
            k = max(i - 1, 0)
            yaws.append(math.atan2(pts[j][1] - pts[k][1],
                                   pts[j][0] - pts[k][0]))
        fp_min = min(footprint_clearance(x, y, yaw, obs)
                     for (x, y), yaw in zip(pts, yaws))
        cl_min = min(float(dist[to_cell(x, y, b)]) for (x, y) in pts)
        length = sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1))
        rep["path"] = {
            "length_m": round(length, 2),
            "min_center_clearance_m": round(cl_min, 3),
            "min_footprint_clearance_m": round(fp_min, 3),
            "points": [[round(x, 2), round(y, 2)] for (x, y) in pts[::max(1, len(pts) // 60)]],
        }
    rep["contact"] = bool(rep["path"] and rep["path"]["min_footprint_clearance_m"] < 0.0)

    # 行人路线：到静态障碍的最小净空（人半径 0.22 必须放得下）
    routes = []
    for p in geo["people"]:
        (ax, ay), (bx, by) = p["route"]
        n = int(math.hypot(bx - ax, by - ay) / 0.05) + 2
        minc = 9.9
        for i in range(n):
            t = i / (n - 1)
            x, y = ax + t * (bx - ax), ay + t * (by - ay)
            r, c = to_cell(x, y, b)
            minc = min(minc, float(dist[r, c]))
        routes.append(dict(name=p["name"], desc=p["desc"],
                           route=p["route"], speed=p["speed"],
                           min_clearance_to_static_m=round(minc, 3),
                           fits_person=bool(minc >= p["radius"])))
    rep["people_routes"] = routes

    # 动态家具：初始与挪位后位置到其它障碍的净空（跳过自身）
    furn = []
    for d in geo["dynamic_furniture"]:
        sx, sy = d["size"]
        for label, xy in (("start", d["start"]), ("moved", d["moved"])):
            furn.append(dict(name=d["name"], phase=label, xy=list(xy),
                             clearance_m=round(box_clearance(
                                 xy[0], xy[1], sx, sy, d["name"], obs), 3)))
    rep["dynamic_furniture"] = furn

    # 最坏情况：行人冻结在初始位姿（供动态模式参考，不作为静态判据）
    obs_p = obstacles(geo, people_at_start=True)
    _, dist_p = rasterize(obs_p, b)
    rep["worst_case_people_frozen"] = {
        "start_clearance_m": round(float(dist_p[sr, sc]), 3),
        "goal_clearance_m": round(float(dist_p[gr, gc]), 3),
        "reach_0.23": reach(dist_p, 0.23, start, goal, b)[0],
        "reach_0.311": reach(dist_p, 0.311, start, goal, b)[0],
        "reach_0.36": reach(dist_p, 0.36, start, goal, b)[0],
    }
    return rep, geo, occ, dist


def plot(rep, geo, occ, dist, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle

    font = None
    import matplotlib.font_manager as fm
    for name in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Zen Hei",
                 "WenQuanYi Micro Hei", "Source Han Sans SC", "SimHei"):
        if any(f.name == name for f in fm.fontManager.ttflist):
            font = name
            break
    if font:
        plt.rcParams["font.sans-serif"] = [font]
    plt.rcParams["axes.unicode_minus"] = False

    b = (rep["grid"]["x0"], rep["grid"]["x0"] + rep["grid"]["nx"] * RES,
         rep["grid"]["y0"], rep["grid"]["y0"] + rep["grid"]["ny"] * RES)
    fig, ax = plt.subplots(figsize=(13.2, 8.4), dpi=140)
    im = ax.imshow(np.clip(dist, 0, 0.7), origin="lower",
                   extent=[b[0], b[1], b[2], b[3]], cmap="viridis",
                   alpha=0.55, interpolation="nearest")
    cb = fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02)
    cb.set_label("clearance / m")

    for d in geo["static_rects"]:
        ax.add_patch(Rectangle((d["cx"] - d["sx"] / 2, d["cy"] - d["sy"] / 2),
                               d["sx"], d["sy"], facecolor="#f2efe6",
                               edgecolor="#4a4a4a", lw=0.7, zorder=3))
    for d in geo["static_circles"]:
        ax.add_patch(Circle((d["cx"], d["cy"]), d["r"], facecolor="#c9c9c9",
                            edgecolor="#4a4a4a", lw=0.6, zorder=3))

    for d in geo["dynamic_furniture"]:
        sx, sy = d["size"]
        ax.add_patch(Rectangle((d["start"][0] - sx / 2, d["start"][1] - sy / 2),
                               sx, sy, fill=False, edgecolor="#d95f02",
                               lw=1.6, ls="--", zorder=4))
        ax.add_patch(Rectangle((d["moved"][0] - sx / 2, d["moved"][1] - sy / 2),
                               sx, sy, fill=False, edgecolor="#d95f02",
                               lw=1.2, ls=":", zorder=4))
        ax.annotate("%s t=%.0fs" % (d["name"], d["event_t"]), d["start"],
                    color="#d95f02", fontsize=7, ha="center", va="center",
                    zorder=6)

    for p in geo["people"]:
        (ax0, ay0), (bx0, by0) = p["route"]
        ax.annotate("", xy=(bx0, by0), xytext=(ax0, ay0),
                    arrowprops=dict(arrowstyle="<->", color="#1b9e77", lw=1.6,
                                    shrinkA=0, shrinkB=0), zorder=5)
        ax.text((ax0 + bx0) / 2, (ay0 + by0) / 2 + 0.18, p["name"],
                color="#1b9e77", fontsize=7, ha="center", zorder=6)

    if rep["path"]:
        pts = rep["path"]["points"]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color="#e7298a",
                lw=1.4, zorder=7,
                label="planned path @%.3f m" % rep["path_threshold_m"])
        ax.legend(fontsize=8, loc="upper right")

    for key, color in (("start", "#111111"), ("goal", "#e7298a")):
        d = geo[key]
        ax.plot(d["x"], d["y"], marker="o" if key == "start" else "*",
                ms=11 if key == "start" else 16, mfc="white" if key == "start" else color,
                mec=color, mew=2, zorder=9)
        ax.text(d["x"], d["y"] + 0.28, key, fontsize=9, ha="center", zorder=9)

    ax.set_xlim(b[0], b[1])
    ax.set_ylim(b[2], b[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_title("%s: clearance / start-goal / dynamic actors; bottleneck %.2f m"
                 % (geo["title"], rep["bottleneck_clearance_m"]), fontsize=10)
    ax.grid(alpha=0.15, ls="--")
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="all", choices=("all",) + SCENES)
    ap.add_argument("--out", default=os.path.join(HERE, "..", "..", "..",
                                                  "..", "2026-12-07",
                                                  "scene-assets", "outputs"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    names = SCENES if a.scene == "all" else (a.scene,)
    summary = {}
    for s in names:
        rep, geo, occ, dist = validate(s)
        plot(rep, geo, occ, dist, os.path.join(a.out, "%s_check.png" % s))
        with open(os.path.join(a.out, "%s_check.json" % s), "w",
                  encoding="utf-8") as f:
            json.dump(rep, f, ensure_ascii=False, indent=2)
        summary[s] = {
            "start_clearance": rep["start"]["clearance_m"],
            "goal_clearance": rep["goal"]["clearance_m"],
            "bottleneck": rep["bottleneck_clearance_m"],
            "path_threshold": rep["path_threshold_m"],
            "reach_0.311": rep["reach"]["0.311"]["start_goal"],
            "reach_0.36": rep["reach"]["0.36"]["start_goal"],            "path_len": rep["path"]["length_m"] if rep["path"] else None,
            "fp_min": rep["path"]["min_footprint_clearance_m"] if rep["path"] else None,
            "contact": rep["contact"],
            "worst_frozen_reach_0.311": rep["worst_case_people_frozen"]["reach_0.311"],
        }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    with open(os.path.join(a.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    main()
