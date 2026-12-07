#!/usr/bin/env python3
"""场景二：酒店（大堂 + 窄客房走廊，16 x 9 m）—— 正式实验资产生成器。

布局：
  西侧大堂（x < 0.6）：前台 + 酒柜、休息区沙发/茶几/扶手椅、大堂立柱门（1.1 m）、
    行李车、四角绿植；
  东侧客房走廊（x > 0.6）：净宽 1.3 m，三道门套把局部净宽收到 1.20 m，尽头电梯。
  静态测试：立柱门 1.1 m + 走廊 1.30/1.20 m，直接体现通道约束；
  动态测试：1 名住客往返穿过走廊（与机器人对向），1 名住客在前台前横穿，
    1 辆行李车 t=60 s 从大堂西侧挪到走廊口南侧（地图痕迹清理用）。

用法:
    python3 gen_hotel.py                 # 写 world + geometry.json
    python3 gen_hotel.py --no-people     # 建图/静态测试用（不含行人）
    python3 gen_hotel.py --check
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

ROOM = dict(hx=8.0, hy=4.5, wall_t=0.12, wall_h=1.4)
SPAWN = (0.0, 0.0, 0.0)

# 走廊净宽 1.3 m：内侧面 y = ±0.65；门套再收到 ±0.60
CORR_HALF = 0.65
DOOR_X = [2.2, 4.2, 6.2]
DOOR_POST = 0.05          # 门套向走廊内突出量

COL_DARK = (0.40, 0.30, 0.22)
COL_TILE = (0.55, 0.52, 0.48)
COL_ELEV = (0.35, 0.38, 0.42)

# ---------------------------------------------------------------- 墙体
WALLS = [
    ("wall_south", 0.0, -4.5, 16.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_north", 0.0, 4.5, 16.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_east", 8.0, 0.0, 0.12, 9.12, 1.4, 0.0, C.COL_WALL),
    # 西墙：入口门洞 y ∈ [-1.0, 1.0]
    ("wall_west_s", -8.0, -2.805, 0.12, 3.51, 1.4, 0.0, C.COL_WALL),
    ("wall_west_n", -8.0, 2.805, 0.12, 3.51, 1.4, 0.0, C.COL_WALL),
    ("door_post_s", -8.0, -1.05, 0.20, 0.10, 1.5, 0.0, COL_DARK),
    ("door_post_n", -8.0, 1.05, 0.20, 0.10, 1.5, 0.0, COL_DARK),
    # 走廊南北墙（x 0.6..8.0）
    ("corr_wall_s", 4.30, -0.71, 7.40, 0.12, 1.4, 0.0, C.COL_WALL),
    ("corr_wall_n", 4.30, 0.71, 7.40, 0.12, 1.4, 0.0, C.COL_WALL),
    # 客房区西墙（把 x>0.6 的南北两块客房封闭，走廊口就是 1.3 m 门洞）
    ("room_wall_s", 0.60, -2.575, 0.12, 3.73, 1.4, 0.0, C.COL_WALL),
    ("room_wall_n", 0.60, 2.575, 0.12, 3.73, 1.4, 0.0, C.COL_WALL),
    # 走廊门套：每侧 3 处，向走廊内突出 5 cm
    # 由 build_world 追加

    # 前台 / 酒柜
    ("reception_desk", -4.40, 3.35, 2.80, 0.75, 1.05, 0.0, C.COL_WOOD),
    ("reception_shelf", -4.40, 4.33, 2.80, 0.18, 1.85, 0.0, C.COL_WOOD_D),
]

DESKS = [
    ("desk_guest_a", -4.40, 3.05, 2.80, 0.06, 0.55, 1.05, COL_TILE),  # 台面拼缝装饰
]


def door_posts():
    out = []
    for i, x in enumerate(DOOR_X):
        h = 1.4
        out.append(("door_%d_s" % i, x, -(CORR_HALF - DOOR_POST / 2.0),
                    0.12, DOOR_POST, h, 0.0, COL_DARK))
        out.append(("door_%d_n" % i, x, (CORR_HALF - DOOR_POST / 2.0),
                    0.12, DOOR_POST, h, 0.0, COL_DARK))
    return out


# ---------------------------------------------------------------- 静态家具
COLUMNS = [(-4.00, -0.85, 0.30, 1.40), (-4.00, 0.85, 0.30, 1.40)]
PLANTS = [(-7.45, 4.10), (-7.45, -4.10), (-0.25, 4.10), (-0.25, -4.10)]
STATIC_CART = dict(name="static_cart", cx=-6.60, cy=1.70, yaw=0.0,
                   sx=0.80, sy=0.50, h=0.95)

# 动态家具：行李车 t=60 s 从大堂西侧挪到走廊口南侧
CART_SHIFT = dict(name="cart_shift", start=(-6.50, -1.80), moved=(0.00, -1.80),
                  sx=0.80, sy=0.50, h=0.95, event_t=60.0)

PEOPLE = [
    dict(name="guest_main", color=(0.20, 0.35, 0.80), speed=0.30,
         route=[(6.40, -0.20), (-6.90, -0.20)],
         desc="住客：走廊往返（与机器人对向，狭窄走廊会让行）"),
    dict(name="guest_lobby", color=(0.80, 0.25, 0.25), speed=0.25,
         route=[(-6.80, 2.55), (-0.60, 2.55)],
         desc="住客：前台前横穿"),
]

START = dict(x=-7.40, y=0.00, yaw=0.0)
GOAL = dict(x=7.20, y=0.00, yaw=0.0)


# ---------------------------------------------------------------- 几何辅助
def static_rects():
    rects = [(n, cx, cy, sx, sy, h, z0) for
             (n, cx, cy, sx, sy, h, z0, _c) in WALLS]
    rects += [(n, cx, cy, sx, sy, h, z0) for
              (n, cx, cy, sx, sy, h, z0, _c) in door_posts()]
    for (n, cx, cy, sx, sy, h, z0, _c) in DESKS:
        rects.append((n, cx, cy, sx, sy, h, z0))
    # 沙发 / 茶几 / 扶手椅
    rects += [
        ("sofa_seat", -3.00, -3.15, 1.90, 0.85, 0.51, 0.0),
        ("sofa_back", -3.00, -3.575, 1.90, 0.18, 0.91, 0.0),
        ("sofa_arm_l", -3.85, -3.15, 0.20, 0.85, 0.64, 0.0),
        ("sofa_arm_r", -2.15, -3.15, 0.20, 0.85, 0.64, 0.0),
        ("coffee_table", -3.00, -2.10, 1.10, 0.60, 0.40, 0.0),
        ("armchair_a", -0.90, -3.25, 0.85, 0.85, 0.51, 0.0),
        ("armchair_a_back", -0.90, -3.675, 0.85, 0.18, 0.91, 0.0),
        ("armchair_b", 0.10, -3.25, 0.85, 0.85, 0.51, 0.0),
        ("armchair_b_back", 0.10, -3.675, 0.85, 0.18, 0.91, 0.0),
        # 电梯门（贴东墙，厚 0.06）
        ("elevator_s", 7.90, -0.45, 0.06, 0.80, 1.30, 0.05),
        ("elevator_n", 7.90, 0.45, 0.06, 0.80, 1.30, 0.05),
        # 静态行李车
        (STATIC_CART["name"], STATIC_CART["cx"], STATIC_CART["cy"],
         STATIC_CART["sx"], STATIC_CART["sy"], STATIC_CART["h"], 0.0),
        # 动态行李车初始位姿计入最坏情况
        (CART_SHIFT["name"], CART_SHIFT["start"][0], CART_SHIFT["start"][1],
         CART_SHIFT["sx"], CART_SHIFT["sy"], CART_SHIFT["h"], 0.0),
    ]
    return rects


def static_circles():
    c = [("column_%d" % i, x, y, r, h, 0.0) for i, (x, y, r, h) in
         enumerate(COLUMNS)]
    c += [("plant_%d" % i, x, y, 0.22, 0.90, 0.0) for i, (x, y) in
          enumerate(PLANTS)]
    c += [("plant_pot_%d" % i, x, y, 0.20, 0.30, 0.0) for i, (x, y) in
          enumerate(PLANTS)]
    return c


# ---------------------------------------------------------------- world 组装
def build_world(include_people=True):
    p = []
    p.append(C.rug("rug_lobby", -3.6, 0.0, 7.2, 7.2, (0.38, 0.30, 0.26)))
    p.append(C.rug("rug_corr", 4.3, 0.0, 7.4, 1.1, (0.30, 0.28, 0.30)))

    for (name, cx, cy, sx, sy, h, z0, color) in WALLS:
        p.append(C.box(name, cx, cy, sx, sy, h, z0, color))
    for (name, cx, cy, sx, sy, h, z0, color) in door_posts():
        p.append(C.box(name, cx, cy, sx, sy, h, z0, color))
    p.append(C.box("desk_guest_a", -4.40, 3.05, 2.80, 0.06, 0.55, 1.05,
                   COL_TILE))

    for i, (x, y, r, h) in enumerate(COLUMNS):
        p.append(C.cylinder("column_%d" % i, x, y, r, h, 0.0, C.COL_WALL))
    for i, (x, y) in enumerate(PLANTS):
        p.append(C.cylinder("plant_%d" % i, x, y, 0.22, 0.90, 0.0, C.COL_LEAF))
        p.append(C.cylinder("plant_pot_%d" % i, x, y, 0.20, 0.30, 0.0,
                            C.COL_WOOD_D))

    p.append(C.sofa("sofa", -3.00, -3.15, math.pi))
    p.append(C.box("coffee_table", -3.00, -2.10, 1.10, 0.60, 0.40, 0.0,
                   C.COL_WOOD))
    p.append(C.sofa("armchair_a", -0.90, -3.25, math.pi, sx=0.85, sy=0.85))
    p.append(C.sofa("armchair_b", 0.10, -3.25, math.pi, sx=0.85, sy=0.85))

    p.append(C.cart("static_cart", STATIC_CART["cx"], STATIC_CART["cy"],
                    STATIC_CART["yaw"], STATIC_CART["sx"], STATIC_CART["sy"],
                    STATIC_CART["h"], color=(0.70, 0.55, 0.30)))
    p.append(C.cart(CART_SHIFT["name"], CART_SHIFT["start"][0],
                    CART_SHIFT["start"][1], 0.0, CART_SHIFT["sx"],
                    CART_SHIFT["sy"], CART_SHIFT["h"], dynamic=True,
                    color=(0.55, 0.60, 0.65)))

    p.append(C.box("elevator_s", 7.90, -0.45, 0.06, 0.80, 1.30, 0.05, COL_ELEV))
    p.append(C.box("elevator_n", 7.90, 0.45, 0.06, 0.80, 1.30, 0.05, COL_ELEV))

    if include_people:
        for pp in PEOPLE:
            p.append(C.person(pp["name"], pp["route"][0][0], pp["route"][0][1],
                              0.0, pp["color"]))

    return C.world_sdf(
        "hotel",
        "酒店场景（16 x 9 m，由 diffbot_nav/scenes/hotel/gen_hotel.py 生成）。",
        "".join(p), gui_pose="0 -14 13 0 0.9 0")


# ---------------------------------------------------------------- 几何导出
def geometry():
    dynamic = [dict(name=CART_SHIFT["name"], kind="cart",
                    start=list(CART_SHIFT["start"]),
                    moved=list(CART_SHIFT["moved"]),
                    size=[CART_SHIFT["sx"], CART_SHIFT["sy"]],
                    h=CART_SHIFT["h"], event_t=CART_SHIFT["event_t"])]
    people = [dict(name=p["name"], route=[list(p["route"][0]),
                                          list(p["route"][1])],
                   speed=p["speed"], radius=C.PERSON_R, desc=p["desc"])
              for p in PEOPLE]
    tasks = [
        dict(id="H-static", mode="static",
             desc="无行人，静态家具 + 1.1 m 立柱门 + 1.30/1.20 m 走廊",
             start=START, goal=GOAL),
        dict(id="H-dynamic", mode="dynamic",
             desc="住客走廊对向行走 + 前台前横穿；行李车 t=60 s 挪到走廊口南侧",
             start=START, goal=GOAL),
    ]
    return dict(name="hotel", title="酒店（大堂 + 客房走廊，16 x 9 m）",
                generator="scenes/hotel/gen_hotel.py",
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
        WORLDS, "hotel_mapping.world" if a.no_people else "hotel.world")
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
