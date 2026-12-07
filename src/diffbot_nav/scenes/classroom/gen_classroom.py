#!/usr/bin/env python3
"""场景三：教室（14 x 9 m，课桌密集 + 窄中央走道）—— 正式实验资产生成器。

朝向说明：讲台在西、后墙在东，学生面向西坐；中央走道沿东西向贯通，
两端分别开口到讲台区（西）与后墙区（东），即“讲台与后墙形成两端开口”。

布局：
  中央走道 y ∈ [-0.55, 0.55]，净宽 1.10 m；
  两侧各 3 列课桌（y = ±0.90 / ±2.00 / ±3.10），沿 x 共 5 排
  （x = -3.2 / -1.4 / 0.4 / 2.2 / 4.0）；每桌东侧一把椅子，学生面向西。
  讲台区：讲桌、讲椅、绿植、白板；后墙区：两个后柜。
  静态测试：1.10 m 中央走道 + 课桌/椅密集区；
  动态测试：1 名学生沿中央走道迎面行走、1 名学生在后墙区横穿、
    2 把椅子 t=45/90 s 拖到南北两侧空带（地图痕迹清理用）。

用法:
    python3 gen_classroom.py                 # 写 world + geometry.json
    python3 gen_classroom.py --no-people     # 建图/静态测试用（不含行人）
    python3 gen_classroom.py --check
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

ROOM = dict(hx=7.0, hy=4.5, wall_t=0.12, wall_h=1.4)
SPAWN = (0.0, 0.0, 0.0)

# 课桌网格：行沿 x、列沿 y；中央走道 y ∈ [-0.55, 0.55]
XS = [-3.20, -1.40, 0.40, 2.20, 4.00]
YS = [-3.10, -2.00, -0.90, 0.90, 2.00, 3.10]
DESK_SX, DESK_SY = 0.50, 0.70       # 学生面向西：x 为进深、y 为桌宽
CHAIR_DX = 0.55                     # 椅子在课桌东侧
CHAIR_YAW = math.pi / 2.0           # 椅背朝东（学生面向西）

COL_DARK = (0.40, 0.30, 0.22)
COL_CAB = (0.50, 0.36, 0.24)
COL_BOARD = (0.92, 0.94, 0.92)

WALLS = [
    ("wall_south", 0.0, -4.5, 14.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_north", 0.0, 4.5, 14.12, 0.12, 1.4, 0.0, C.COL_WALL),
    ("wall_west", -7.0, 0.0, 0.12, 9.12, 1.4, 0.0, C.COL_WALL),
    ("wall_east", 7.0, 0.0, 0.12, 9.12, 1.4, 0.0, C.COL_WALL),
    # 讲台区（西）：讲桌 + 讲台 + 讲椅
    ("teacher_desk", -6.00, 2.60, 1.60, 0.70, 1.10, 0.0, C.COL_WOOD),
    ("lectern", -6.10, -2.80, 0.55, 0.55, 1.10, 0.0, C.COL_WOOD_D),
    ("teacher_chair", -5.10, 2.60, 0.42, 0.42, 0.48, 0.0, C.COL_CHAIR),
    # 后墙区（东）：两个后柜
    ("cabinet_n", 6.60, 2.60, 0.45, 1.40, 1.20, 0.0, COL_CAB),
    ("cabinet_s", 6.60, -2.60, 0.45, 1.40, 1.20, 0.0, COL_CAB),
]

# 动态椅子：初始在课桌东侧，t=45/90 s 拖到南北空带
CHAIR_SHIFT_A = dict(name="chair_m1", start=(XS[2] + CHAIR_DX, YS[1]),
                     moved=(1.50, -3.90), event_t=45.0)
CHAIR_SHIFT_B = dict(name="chair_m2", start=(XS[2] + CHAIR_DX, YS[4]),
                     moved=(1.50, 3.90), event_t=90.0)

PEOPLE = [
    dict(name="student_main", color=(0.20, 0.35, 0.80), speed=0.28,
         route=[(4.20, 0.25), (-4.20, 0.25)],
         desc="学生：中央走道迎面往返（1.10 m 走道会让行）"),
    dict(name="student_rear", color=(0.80, 0.25, 0.25), speed=0.30,
         route=[(5.60, 3.50), (5.60, -3.50)],
         desc="学生：后墙区纵向横穿（终点附近动态障碍）"),
]

START = dict(x=-5.40, y=0.00, yaw=0.0)
GOAL = dict(x=5.40, y=0.00, yaw=0.0)


# ---------------------------------------------------------------- 几何辅助
def desk_positions():
    return [(x, y) for x in XS for y in YS]


def chair_positions():
    """静态椅：每张课桌东侧一把；被动态椅替换的两把除外。"""
    skip = {(round(p[0], 3), round(p[1], 3))
            for p in (CHAIR_SHIFT_A["start"], CHAIR_SHIFT_B["start"])}
    out = []
    for (x, y) in desk_positions():
        pos = (round(x + CHAIR_DX, 3), round(y, 3))
        if pos in skip:
            continue
        out.append(pos)
    return out


def static_rects():
    rects = [(n, cx, cy, sx, sy, h, z0) for
             (n, cx, cy, sx, sy, h, z0, _c) in WALLS]
    for i, (x, y) in enumerate(desk_positions()):
        rects.append(("desk_%d" % i, x, y, DESK_SX, DESK_SY, 0.75, 0.0))
    for i, (x, y) in enumerate(chair_positions()):
        rects.append(("chair_%d" % i, x, y, 0.42, 0.42, 0.48, 0.0))
    for d in (CHAIR_SHIFT_A, CHAIR_SHIFT_B):
        rects.append((d["name"], d["start"][0], d["start"][1], 0.42, 0.42,
                      0.48, 0.0))
    return rects


def static_circles():
    return [("plant", -6.40, 4.00, 0.22, 0.90, 0.0),
            ("plant_pot", -6.40, 4.00, 0.20, 0.30, 0.0)]


# ---------------------------------------------------------------- world 组装
def build_world(include_people=True):
    p = []
    p.append(C.rug("rug_front", -5.2, 0.0, 2.6, 7.6, (0.32, 0.34, 0.38)))
    p.append(C.rug("rug_rear", 5.6, 0.0, 2.2, 7.6, (0.32, 0.34, 0.38)))

    for (name, cx, cy, sx, sy, h, z0, color) in WALLS:
        p.append(C.box(name, cx, cy, sx, sy, h, z0, color))

    # 白板：贴西墙，纯视觉，高于扫描面
    p.append(C.visual_box("whiteboard", -6.92, 1.20, 0.04, 2.60, 0.90, 1.05,
                          COL_BOARD))
    # 北墙书架：壁挂式，底面高于扫描面（纯视觉，不挡北侧通道）
    p.append(C.visual_box("bookshelf", -1.00, 4.36, 2.40, 0.14, 0.80, 1.05,
                          COL_CAB))

    for i, (x, y) in enumerate(desk_positions()):
        p.append(C.desk("desk_%d" % i, x, y, sx=DESK_SX, sy=DESK_SY))
    for i, (x, y) in enumerate(chair_positions()):
        p.append(C.chair("chair_%d" % i, x, y, CHAIR_YAW))

    p.append(C.chair(CHAIR_SHIFT_A["name"], CHAIR_SHIFT_A["start"][0],
                     CHAIR_SHIFT_A["start"][1], CHAIR_YAW, dynamic=True))
    p.append(C.chair(CHAIR_SHIFT_B["name"], CHAIR_SHIFT_B["start"][0],
                     CHAIR_SHIFT_B["start"][1], CHAIR_YAW, dynamic=True))

    p.append(C.cylinder("plant", -6.40, 4.00, 0.22, 0.90, 0.0, C.COL_LEAF))
    p.append(C.cylinder("plant_pot", -6.40, 4.00, 0.20, 0.30, 0.0,
                        C.COL_WOOD_D))

    if include_people:
        for pp in PEOPLE:
            p.append(C.person(pp["name"], pp["route"][0][0], pp["route"][0][1],
                              0.0, pp["color"]))

    return C.world_sdf(
        "classroom",
        "教室场景（14 x 9 m，由 diffbot_nav/scenes/classroom/gen_classroom.py 生成）。",
        "".join(p), gui_pose="0 -13 12 0 0.9 0")


# ---------------------------------------------------------------- 几何导出
def geometry():
    dynamic = []
    for d in (CHAIR_SHIFT_A, CHAIR_SHIFT_B):
        dynamic.append(dict(name=d["name"], kind="chair",
                            start=list(d["start"]), moved=list(d["moved"]),
                            size=[0.42, 0.42], h=0.48, event_t=d["event_t"]))
    people = [dict(name=p["name"], route=[list(p["route"][0]),
                                          list(p["route"][1])],
                   speed=p["speed"], radius=C.PERSON_R, desc=p["desc"])
              for p in PEOPLE]
    tasks = [
        dict(id="C-static", mode="static",
             desc="无行人，30 张课桌密集排列 + 1.10 m 中央走道",
             start=START, goal=GOAL),
        dict(id="C-dynamic", mode="dynamic",
             desc="学生中央走道迎面 + 后墙区横穿；椅子 t=45/90 s 拖到南北空带",
             start=START, goal=GOAL),
    ]
    return dict(name="classroom", title="教室（14 x 9 m）",
                generator="scenes/classroom/gen_classroom.py",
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
        WORLDS, "classroom_mapping.world" if a.no_people else "classroom.world")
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
