#!/usr/bin/env python3
"""三个正式实验场景（餐厅 / 酒店 / 教室）共用的 SDF 生成与几何导出工具。

口径沿用 2026-11-30/live-map 已验证的餐厅生成器：
  - 差速底盘 footprint 0.44 x 0.44 m（半宽 0.22、半对角线 0.311），Nav2 膨胀 0.35 m
  - 静态构件：<static> box / cylinder，参与激光与代价地图
  - 动态家具：<kinematic>，可由 /gazebo/set_entity_state 定时挪位，机器人推不动
  - 行人：kinematic 圆柱 + libgazebo_ros_planar_move.so，速度驱动、可被激光命中
  - world 内置 libgazebo_ros_state.so：发布 /model_states 真值并提供 set_entity_state

每个场景模块只需提供：
    SCENE = {...}           # 元数据、起终点、静态构件、动态家具、行人、任务定义
    build_world(include_people=True) -> str
    geometry() -> dict
本模块负责 SDF 拼接、world 封装和几何真值导出。
"""
import json
import math

# ---------------------------------------------------------------- 公共常量
FOOTPRINT = {
    "size": [0.44, 0.44],
    "half": 0.22,
    "half_diag": 0.311,
    "inflation": 0.35,
    "lethal_radius": 0.23,
    "comfort_radius": 0.36,
}

WALL_T = 0.12          # 墙厚
WALL_H = 1.4           # 墙高（与餐厅一致，保证激光可扫到）
PERSON_R = 0.22

COL_WALL = (0.86, 0.80, 0.72)
COL_WOOD = (0.45, 0.30, 0.18)
COL_WOOD_D = (0.30, 0.20, 0.12)
COL_CHAIR = (0.62, 0.20, 0.18)
COL_CUSHION = (0.35, 0.16, 0.14)
COL_STEEL = (0.55, 0.57, 0.60)
COL_LEAF = (0.15, 0.45, 0.20)
COL_DESK = (0.72, 0.62, 0.42)
COL_BOARD = (0.90, 0.92, 0.90)


def rgba(c):
    return "%.3f %.3f %.3f 1" % c


def _material(c):
    return ("<material><ambient>%s</ambient><diffuse>%s</diffuse>"
            "<specular>0.1 0.1 0.1 1</specular></material>" % (rgba(c), rgba(c)))


# ---------------------------------------------------------------- 基础几何
def box(name, cx, cy, sx, sy, h, z0=0.0, color=COL_WALL, yaw=0.0,
        static=True, kinematic=False):
    """单 link 矩形构件。h 为总高，z0 为底面高度。"""
    zc = z0 + h / 2.0
    static_tag = "<static>true</static>" if static else ""
    kin = "<kinematic>true</kinematic>" if kinematic else ""
    return f"""    <model name="{name}">
      {static_tag}
      <pose>{cx:.3f} {cy:.3f} 0 0 0 {yaw:.3f}</pose>
      <link name="link">
        {kin}
        <collision name="collision"><pose>0 0 {zc:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>
        </collision>
        <visual name="visual"><pose>0 0 {zc:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>
          {_material(color)}
        </visual>
      </link>
    </model>
"""


def cylinder(name, cx, cy, r, h, z0=0.0, color=COL_STEEL, static=True,
             kinematic=False):
    zc = z0 + h / 2.0
    static_tag = "<static>true</static>" if static else ""
    kin = "<kinematic>true</kinematic>" if kinematic else ""
    return f"""    <model name="{name}">
      {static_tag}
      <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
      <link name="link">
        {kin}
        <collision name="collision"><pose>0 0 {zc:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="visual"><pose>0 0 {zc:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
          {_material(color)}
        </visual>
      </link>
    </model>
"""


def multi_part(name, cx, cy, yaw, parts, static=True, kinematic=False):
    """多部件刚性模型。parts: [(pname, (dx, dy, dz), kind, dims, color)]
    kind='box' 时 dims=(sx,sy,sz)；kind='cylinder' 时 dims=(r,h)；
    kind='sphere' 时 dims=(r,)（只做 visual，如头部）。"""
    static_tag = "<static>true</static>" if static else ""
    kin = "<kinematic>true</kinematic>" if kinematic else ""
    coll, vis = [], []
    for (pname, (dx, dy, dz), kind, dims, color) in parts:
        if kind == "box":
            geo = ("<box><size>%.3f %.3f %.3f</size></box>"
                   % (dims[0], dims[1], dims[2]))
        elif kind == "cylinder":
            geo = ("<cylinder><radius>%.3f</radius><length>%.3f</length></cylinder>"
                   % (dims[0], dims[1]))
        else:
            geo = "<sphere><radius>%.3f</radius></sphere>" % dims[0]
        coll.append(f"""        <collision name="{pname}">
          <pose>{dx:.3f} {dy:.3f} {dz:.3f} 0 0 0</pose>
          <geometry>{geo}</geometry>
        </collision>
""")
        vis.append(f"""        <visual name="{pname}">
          <pose>{dx:.3f} {dy:.3f} {dz:.3f} 0 0 0</pose>
          <geometry>{geo}</geometry>
          {_material(color)}
        </visual>
""")
    return f"""    <model name="{name}">
      {static_tag}
      <pose>{cx:.3f} {cy:.3f} 0 0 0 {yaw:.3f}</pose>
      <link name="link">
        {kin}
{''.join(coll)}{''.join(vis)}      </link>
    </model>
"""


# ---------------------------------------------------------------- 家具模型
def desk(name, cx, cy, yaw=0.0, sx=0.70, sy=0.50, h=0.75, dynamic=False):
    """学生课桌：桌面 + 四条腿。"""
    leg = 0.05
    parts = [
        ("top", (0.0, 0.0, h - 0.035), "box", (sx, sy, 0.07), COL_DESK),
        ("leg1", (-sx / 2 + leg, -sy / 2 + leg, (h - 0.07) / 2), "box",
         (leg, leg, h - 0.07), COL_WOOD_D),
        ("leg2", (sx / 2 - leg, -sy / 2 + leg, (h - 0.07) / 2), "box",
         (leg, leg, h - 0.07), COL_WOOD_D),
        ("leg3", (-sx / 2 + leg, sy / 2 - leg, (h - 0.07) / 2), "box",
         (leg, leg, h - 0.07), COL_WOOD_D),
        ("leg4", (sx / 2 - leg, sy / 2 - leg, (h - 0.07) / 2), "box",
         (leg, leg, h - 0.07), COL_WOOD_D),
    ]
    return multi_part(name, cx, cy, yaw, parts, static=not dynamic,
                      kinematic=dynamic)


def chair(name, cx, cy, yaw=0.0, dynamic=False):
    """学生椅子：坐面 + 靠背（靠背在 -y 侧，与餐厅椅子同向约定）。"""
    parts = [
        ("seat", (0.0, 0.0, 0.45), "box", (0.42, 0.42, 0.06), COL_CUSHION),
        ("back", (0.0, -0.18, 0.69), "box", (0.42, 0.06, 0.48), COL_CHAIR),
        ("legs", (0.0, 0.0, 0.21), "box", (0.36, 0.36, 0.42), COL_WOOD_D),
    ]
    return multi_part(name, cx, cy, yaw, parts, static=not dynamic,
                      kinematic=dynamic)


def table(name, cx, cy, yaw=0.0, size=0.9, dynamic=False):
    """餐桌：桌面 + 中柱。"""
    parts = [
        ("top", (0.0, 0.0, 0.755), "box", (size, size, 0.05), COL_WOOD),
        ("pedestal", (0.0, 0.0, 0.36), "cylinder", (0.12, 0.72), COL_WOOD_D),
    ]
    return multi_part(name, cx, cy, yaw, parts, static=not dynamic,
                      kinematic=dynamic)


def cart(name, cx, cy, yaw=0.0, sx=0.70, sy=0.45, h=0.95, dynamic=False,
         color=COL_STEEL):
    """行李车 / 推车：底板 + 四立柱 + 顶框 + 两个轮子（外形）。"""
    parts = [
        ("bed", (0.0, 0.0, 0.28), "box", (sx, sy, 0.06), color),
        ("post1", (-sx / 2 + 0.03, -sy / 2 + 0.03, h / 2), "box",
         (0.04, 0.04, h), color),
        ("post2", (sx / 2 - 0.03, -sy / 2 + 0.03, h / 2), "box",
         (0.04, 0.04, h), color),
        ("post3", (-sx / 2 + 0.03, sy / 2 - 0.03, h / 2), "box",
         (0.04, 0.04, h), color),
        ("post4", (sx / 2 - 0.03, sy / 2 - 0.03, h / 2), "box",
         (0.04, 0.04, h), color),
        ("top", (0.0, 0.0, h), "box", (sx, sy, 0.04), color),
    ]
    return multi_part(name, cx, cy, yaw, parts, static=not dynamic,
                      kinematic=dynamic)


def sofa(name, cx, cy, yaw=0.0, sx=1.90, sy=0.85, dynamic=False):
    """沙发：坐垫 + 靠背 + 两侧扶手。靠背在 +y 侧。"""
    parts = [
        ("seat", (0.0, 0.0, 0.33), "box", (sx, sy, 0.36), COL_CUSHION),
        ("back", (0.0, sy / 2 - 0.09, 0.62), "box", (sx, 0.18, 0.58), COL_CHAIR),
        ("arm_l", (-sx / 2 + 0.10, 0.0, 0.47), "box", (0.20, sy, 0.34), COL_CHAIR),
        ("arm_r", (sx / 2 - 0.10, 0.0, 0.47), "box", (0.20, sy, 0.34), COL_CHAIR),
    ]
    return multi_part(name, cx, cy, yaw, parts, static=not dynamic,
                      kinematic=dynamic)


# ---------------------------------------------------------------- 行人
def person(name, cx, cy, yaw=0.0, color=(0.20, 0.35, 0.80)):
    """可被激光看到的“人”：kinematic 圆柱 + 球头 + planar_move 速度驱动。"""
    return f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} 0 0 0 {yaw:.3f}</pose>
      <kinematic>true</kinematic>
      <link name="link">
        <collision name="body"><pose>0 0 0.825 0 0 0</pose>
          <geometry><cylinder><radius>{PERSON_R:.3f}</radius><length>1.65</length></cylinder></geometry>
        </collision>
        <visual name="body"><pose>0 0 0.825 0 0 0</pose>
          <geometry><cylinder><radius>{PERSON_R:.3f}</radius><length>1.65</length></cylinder></geometry>
          {_material(color)}
        </visual>
        <visual name="head"><pose>0 0 1.74 0 0 0</pose>
          <geometry><sphere><radius>0.15</radius></sphere></geometry>
          {_material((0.85, 0.68, 0.55))}
        </visual>
      </link>
      <plugin name="{name}_drive" filename="libgazebo_ros_planar_move.so">
        <ros><namespace>/{name}</namespace></ros>
        <update_rate>50</update_rate>
        <publish_odom>false</publish_odom>
        <publish_odom_tf>false</publish_odom_tf>
        <publish_wheel_tf>false</publish_wheel_tf>
        <odometry_frame>odom</odometry_frame>
        <robot_base_frame>base_footprint</robot_base_frame>
      </plugin>
    </model>
"""


def visual_box(name, cx, cy, sx, sy, sz, z0, color):
    """纯视觉 box（无 collision）：用于挂在墙上、高于扫描面的白板/书架等。"""
    zc = z0 + sz / 2.0
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
      <link name="link">
        <visual name="visual"><pose>0 0 {zc:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          {_material(color)}
        </visual>
      </link>
    </model>
"""


def rug(name, cx, cy, sx, sy, color):
    """纯视觉地毯：无 collision，不影响激光与代价地图。"""
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} 0.003 0 0 0</pose>
      <link name="link">
        <visual name="visual"><pose>0 0 0 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} 0.004</size></box></geometry>
          {_material(color)}
        </visual>
      </link>
    </model>
"""


# ---------------------------------------------------------------- world 封装
def world_sdf(title, comment, body, gui_pose="-2 -13 12 0 0.85 0"):
    return f"""<?xml version="1.0" ?>
<!-- {comment}
     由 diffbot_nav/scenes 下的场景生成器生成，勿手改。 -->
<sdf version="1.6">
  <gui fullscreen="0">
    <camera name="user_camera"><pose>{gui_pose}</pose></camera>
  </gui>
  <world name="default">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.32 0.30 0.28 1</ambient><diffuse>0.38 0.35 0.32 1</diffuse></material>
        </visual>
      </link>
    </model>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation><range>1000</range><constant>0.9</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

{body}
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <update_rate>20.0</update_rate>
    </plugin>
  </world>
</sdf>
"""


# ---------------------------------------------------------------- 几何真值导出
def export_geometry(path, meta):
    """把生成器使用的唯一几何真值写成 JSON，供离线校验与评估脚本共用。"""
    doc = {
        "scene": meta["name"],
        "title": meta["title"],
        "generator": meta["generator"],
        "frame": "world",
        "units": "m",
        "yaw_unit": "rad",
        "room": meta["room"],
        "footprint": FOOTPRINT,
        "spawn": list(meta["spawn"]),
        "start": meta["start"],
        "goal": meta["goal"],
        "tasks": meta.get("tasks", []),
        "static_rects": meta["static_rects"],
        "static_circles": meta["static_circles"],
        "dynamic_furniture": meta.get("dynamic_furniture", []),
        "people": meta.get("people", []),
        "counts": {
            "static_rects": len(meta["static_rects"]),
            "static_circles": len(meta["static_circles"]),
            "dynamic_furniture": len(meta.get("dynamic_furniture", [])),
            "people": len(meta.get("people", [])),
        },
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(doc, f, ensure_ascii=False, indent=2)
    return doc


# ---------------------------------------------------------------- 小工具
def rect(name, cx, cy, sx, sy, h, z0=0.0, color=COL_WALL):
    """static_rects 的紧凑写法：(name, cx, cy, sx, sy, h, z0, color)。"""
    return (name, cx, cy, sx, sy, h, z0, color)


def circle(name, cx, cy, r, h, z0=0.0, color=COL_STEEL):
    return (name, cx, cy, r, h, z0, color)


def rect_geom(rs):
    out = []
    for r in rs:
        n, cx, cy, sx, sy, h, z0 = r[:7]
        out.append(dict(name=n, cx=cx, cy=cy, sx=sx, sy=sy, h=h, z0=z0))
    return out


def circle_geom(cs):
    out = []
    for c in cs:
        n, cx, cy, r, h, z0 = c[:6]
        out.append(dict(name=n, cx=cx, cy=cy, r=r, h=h, z0=z0))
    return out


def yaw_rad(deg):
    return deg * math.pi / 180.0
