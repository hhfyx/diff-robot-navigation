#!/usr/bin/env python3
"""场景一：餐厅（14 x 10 m）—— 正式实验资产生成器。

布局与 2026-11-30/live-map/work/gen_restaurant.py 完全一致（复用已验证场景）：
  两排餐桌 + 椅、东侧吧台 + 吧凳、南墙卡座、迎宾台、圆柱绿植；
  3 名速度驱动行人（主通道 / 纵向通道 / 吧台过道）；
  1 张餐桌 t=65 s、2 把椅子 t=30/100 s 挪位。
相对旧版的唯一改动：椅子增加“椅腿”collision（0.36 x 0.36，0.42 m 高），
使 0.272 m 高度的 A2 雷达能扫到椅子——否则“椅子挪位”动态事件在 2D 地图上
不可见（旧版椅面/椅背 collision 都高于扫描面）。餐桌仍只保留中柱可见，
与真实 2D 雷达只看到桌腿/中柱一致。

用法:
    python3 gen_restaurant.py                 # 写 world + geometry.json
    python3 gen_restaurant.py --no-people     # 建图用静态版（不含行人）
    python3 gen_restaurant.py --check         # 只打印几何统计
"""
import argparse
import math
import os
import sys

try:
    from . import scene_common as C
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import scene_common as C

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.abspath(os.path.join(HERE, "..", "..", "worlds"))

# ---------------------------------------------------------------- 基本尺寸
ROOM = dict(hx=7.0, hy=5.0, wall_t=0.12, wall_h=1.4)
# 西墙门洞（餐厅入口）净宽 1.6 m
DOOR = dict(y0=1.1, y1=2.7)

SPAWN = (0.0, 0.0, 0.0)          # 与 chassis gazebo.launch.py 的 -z 0.05 对齐，x/y 恒为 0

# ---------------------------------------------------------------- 静态构件
WALLS = [
    ("wall_south", 0.0, -5.0, 14.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_north", 0.0, 5.0, 14.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_east", 7.0, 0.0, 0.12, 10.12, 1.4, 0.0, C.COL_WALL),
    ("wall_west_s", -7.0, -1.98, 0.12, 6.16, 1.4, 0.0, C.COL_WALL),
    ("wall_west_n", -7.0, 3.88, 0.12, 2.36, 1.4, 0.0, C.COL_WALL),
    ("door_post_s", -7.0, 1.10, 0.20, 0.10, 1.5, 0.0, (0.55, 0.42, 0.30)),
    ("door_post_n", -7.0, 2.70, 0.20, 0.10, 1.5, 0.0, (0.55, 0.42, 0.30)),
]

BAR = dict(cx=6.375, cy=1.30, sx=0.75, sy=3.80, h=1.05, z0=0.0)
BAR_SHELF = dict(cx=6.88, cy=1.30, sx=0.12, sy=3.80, h=1.90, z0=0.0)
BAR_STOOLS = [(5.92, -0.20), (5.92, 0.80), (5.92, 1.80), (5.92, 2.80)]

STATIC_TABLES = [
    (-5.2, 2.9), (-2.2, 2.9), (1.0, 2.9),
    (-5.2, -1.2), (-2.2, -1.2), (1.0, -1.2),
]
TABLE_SIZE = 0.9

BOOTH = dict(cx=4.0, cy=-4.68, sx=4.0, sy=0.42, h=0.45)
BOOTH_BACK = dict(cx=4.0, cy=-4.90, sx=4.0, sy=0.10, h=0.95)
BOOTH_TABLES = [(3.0, -3.95), (5.0, -3.95)]

HOST_STAND = dict(cx=-6.55, cy=-3.90, sx=0.60, sy=0.60, h=1.10)
PLANTS = [(-6.60, 4.40), (6.60, -4.40)]

# ---------------------------------------------------------------- 动态元素
TABLE_SHIFT = dict(name="table_shift", start=(4.0, 2.9), moved=(3.4, 3.4))
CHAIR_X = dict(name="chair_x", start=(1.0, 1.95), moved=(0.0, 2.35))
CHAIR_Y = dict(name="chair_y", start=(2.2, -2.8), moved=(4.0, 2.05))

PEOPLE = [
    dict(name="person_a", color=(0.20, 0.35, 0.80), speed=0.35,
         route=[(-5.90, 1.00), (3.00, 1.00)], desc="顾客：主通道往返"),
    dict(name="person_b", color=(0.80, 0.25, 0.25), speed=0.30,
         route=[(2.50, -1.80), (2.50, 4.50)], desc="顾客：纵向通道往返"),
    dict(name="person_c", color=(0.95, 0.65, 0.15), speed=0.35,
         route=[(5.35, -2.60), (5.35, 3.00)], desc="服务员：吧台过道往返"),
]

EVENTS = [
    dict(t=30.0, what="move", name="chair_x", to=CHAIR_X["moved"]),
    dict(t=65.0, what="move", name="table_shift", to=TABLE_SHIFT["moved"]),
    dict(t=100.0, what="move", name="chair_y", to=CHAIR_Y["moved"]),
]

START = dict(x=-6.40, y=1.90, yaw=0.0)
GOAL = dict(x=5.30, y=3.90, yaw=round(math.pi / 2, 4))


# ---------------------------------------------------------------- 几何辅助
def chair_positions():
    """静态椅子位置（每张静态桌配南北两把；北侧桌的南椅由可动椅 chair_x 代替）。"""
    out = []
    for (x, y) in STATIC_TABLES:
        out.append((x, y - 0.72, 0.0))
        out.append((x, y + 0.72, math.pi))
    keep = []
    for (cx, cy, yaw) in out:
        if abs(cx - 1.0) < 1e-6 and abs(cy - 2.18) < 1e-6:
            continue
        keep.append((cx, cy, yaw))
    return keep


def static_rects():
    rects = [(n, cx, cy, sx, sy, h, z0) for
             (n, cx, cy, sx, sy, h, z0, _c) in WALLS]
    rects += [
        ("bar", BAR["cx"], BAR["cy"], BAR["sx"], BAR["sy"], BAR["h"], 0.0),
        ("bar_top", BAR["cx"], BAR["cy"], BAR["sx"] + 0.10,
         BAR["sy"] + 0.10, 0.06, BAR["h"]),
        ("bar_shelf", BAR_SHELF["cx"], BAR_SHELF["cy"], BAR_SHELF["sx"],
         BAR_SHELF["sy"], BAR_SHELF["h"], 0.0),
        ("booth_seat", BOOTH["cx"], BOOTH["cy"], BOOTH["sx"], BOOTH["sy"],
         BOOTH["h"], 0.0),
        ("booth_back", BOOTH_BACK["cx"], BOOTH_BACK["cy"], BOOTH_BACK["sx"],
         BOOTH_BACK["sy"], BOOTH_BACK["h"], 0.0),
        ("host_stand", HOST_STAND["cx"], HOST_STAND["cy"], HOST_STAND["sx"],
         HOST_STAND["sy"], HOST_STAND["h"], 0.0),
    ]
    for i, (x, y) in enumerate(STATIC_TABLES):
        rects.append(("table_%d" % i, x, y, TABLE_SIZE, TABLE_SIZE, 0.78, 0.0))
    for i, (x, y) in enumerate(BOOTH_TABLES):
        rects.append(("booth_table_%d" % i, x, y, 0.8, 0.8, 0.78, 0.0))
    for i, (x, y, _yaw) in enumerate(chair_positions()):
        rects.append(("chair_%d" % i, x, y, 0.42, 0.42, 0.48, 0.0))
    for d in (TABLE_SHIFT, CHAIR_X, CHAIR_Y):
        sz = TABLE_SIZE if d is TABLE_SHIFT else 0.42
        rects.append((d["name"], d["start"][0], d["start"][1], sz, sz,
                      0.78 if d is TABLE_SHIFT else 0.48, 0.0))
    return rects


def static_circles():
    c = [("stool_%d" % i, x, y, 0.16, 0.72, 0.0) for i, (x, y) in
         enumerate(BAR_STOOLS)]
    c += [("plant_%d" % i, x, y, 0.18, 0.90, 0.0) for i, (x, y) in
          enumerate(PLANTS)]
    c += [("plant_pot_%d" % i, x, y, 0.16, 0.30, 0.0) for i, (x, y) in
          enumerate(PLANTS)]
    return c


# ---------------------------------------------------------------- world 组装
def build_world(include_people=True):
    p = []
    p.append(C.rug("rug_main", 0.0, 1.0, 4.6, 1.5, (0.42, 0.26, 0.20)))
    p.append(C.rug("rug_bar", 5.5, 1.0, 1.2, 4.2, (0.30, 0.24, 0.22)))

    for (name, cx, cy, sx, sy, h, z0, color) in WALLS:
        p.append(C.box(name, cx, cy, sx, sy, h, z0, color))

    p.append(C.box("bar_counter", BAR["cx"], BAR["cy"], BAR["sx"], BAR["sy"],
                   BAR["h"], BAR["z0"], C.COL_WOOD))
    p.append(C.box("bar_top", BAR["cx"], BAR["cy"], BAR["sx"] + 0.10,
                   BAR["sy"] + 0.10, 0.06, BAR["h"], C.COL_WOOD_D))
    p.append(C.box("bar_shelf", BAR_SHELF["cx"], BAR_SHELF["cy"],
                   BAR_SHELF["sx"], BAR_SHELF["sy"], BAR_SHELF["h"],
                   BAR_SHELF["z0"], C.COL_WOOD_D))
    for i, (x, y) in enumerate(BAR_STOOLS):
        p.append(C.cylinder("bar_stool_%d" % i, x, y, 0.16, 0.72, 0.0,
                            C.COL_STEEL))

    p.append(C.box("booth_seat", BOOTH["cx"], BOOTH["cy"], BOOTH["sx"],
                   BOOTH["sy"], BOOTH["h"], 0.0, C.COL_CUSHION))
    p.append(C.box("booth_back", BOOTH_BACK["cx"], BOOTH_BACK["cy"],
                   BOOTH_BACK["sx"], BOOTH_BACK["sy"], BOOTH_BACK["h"],
                   0.0, C.COL_CHAIR))

    for i, (x, y) in enumerate(STATIC_TABLES):
        p.append(C.table("table_%d" % i, x, y))
    for i, (x, y) in enumerate(BOOTH_TABLES):
        p.append(C.table("booth_table_%d" % i, x, y))
    for i, (x, y, yaw) in enumerate(chair_positions()):
        p.append(C.chair("chair_%d" % i, x, y, yaw))

    p.append(C.box("host_stand", HOST_STAND["cx"], HOST_STAND["cy"],
                   HOST_STAND["sx"], HOST_STAND["sy"], HOST_STAND["h"],
                   0.0, C.COL_WOOD_D))
    for i, (x, y) in enumerate(PLANTS):
        p.append(C.cylinder("plant_%d" % i, x, y, 0.18, 0.90, 0.0, C.COL_LEAF))
        p.append(C.cylinder("plant_pot_%d" % i, x, y, 0.16, 0.30, 0.0,
                            C.COL_WOOD_D))

    p.append(C.table("table_shift", TABLE_SHIFT["start"][0],
                     TABLE_SHIFT["start"][1], dynamic=True))
    p.append(C.chair("chair_x", CHAIR_X["start"][0], CHAIR_X["start"][1],
                     0.0, dynamic=True))
    p.append(C.chair("chair_y", CHAIR_Y["start"][0], CHAIR_Y["start"][1],
                     math.pi, dynamic=True))

    if include_people:
        for pp in PEOPLE:
            p.append(C.person(pp["name"], pp["route"][0][0], pp["route"][0][1],
                              0.0, pp["color"]))

    return C.world_sdf(
        "restaurant",
        "餐厅场景（14 x 10 m，由 diffbot_nav/scenes/restaurant/gen_restaurant.py 生成）。",
        "".join(p))


# ---------------------------------------------------------------- 几何导出
def geometry():
    dynamic = []
    for d, sz, h in ((TABLE_SHIFT, TABLE_SIZE, 0.78),
                     (CHAIR_X, 0.42, 0.48), (CHAIR_Y, 0.42, 0.48)):
        ev = next(e for e in EVENTS if e["name"] == d["name"])
        dynamic.append(dict(name=d["name"], kind="table" if sz > 0.5 else "chair",
                            start=list(d["start"]), moved=list(d["moved"]),
                            size=[sz, sz], h=h, event_t=ev["t"]))
    people = [dict(name=p["name"], route=[list(p["route"][0]),
                                          list(p["route"][1])],
                   speed=p["speed"], radius=C.PERSON_R, desc=p["desc"])
              for p in PEOPLE]
    tasks = [
        dict(id="R-static", mode="static",
             desc="行人/家具全部冻结在初始位姿，仅验证静态障碍局部规划",
             start=START, goal=GOAL),
        dict(id="R-dynamic", mode="dynamic",
             desc="3 名行人往返 + 椅子 t=30/100 s、餐桌 t=65 s 挪位",
             start=START, goal=GOAL),
    ]
    return dict(name="restaurant", title="餐厅（14 x 10 m）",
                generator="scenes/restaurant/gen_restaurant.py",
                room=ROOM, spawn=SPAWN, start=START, goal=GOAL, tasks=tasks,
                static_rects=C.rect_geom(static_rects()),
                static_circles=C.circle_geom(static_circles()),
                dynamic_furniture=dynamic, people=people)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-people", action="store_true")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    out = a.out or os.path.join(
        WORLDS, "restaurant_mapping.world" if a.no_people else "restaurant.world")
    text = build_world(include_people=not a.no_people)
    if a.check:
        g = geometry()
        print("static rects=%d circles=%d dynamic=%d people=%d world=%d bytes"
              % (len(g["static_rects"]), len(g["static_circles"]),
                 len(g["dynamic_furniture"]), len(g["people"]), len(text)))
        return
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        f.write(text)
    print("world ->", out, len(text), "bytes")
    if not a.no_people:
        gp = os.path.join(HERE, "geometry.json")
        C.export_geometry(gp, geometry())
        print("geometry ->", gp)


if __name__ == "__main__":
    main()
