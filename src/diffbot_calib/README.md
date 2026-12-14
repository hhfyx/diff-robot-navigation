# diffbot_calib：实车标定脚本

配合 `diffbot_base` 使用，覆盖直线、原地旋转、方形路径和 IMU 静态分析。
脚本是骨架：按 odom 闭环运动，由操作者输入卷尺/角度刻度读到的实测值，
输出逐次 CSV 与汇总，给出建议参数。

## 编译与运行

```bash
cd <仓库根目录>
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select diffbot_base diffbot_calib
source install/setup.bash
```

先启动底盘串口节点（见 `diffbot_base/README.md`），再运行标定。

## 脚本

| 命令 | 默认动作 | 主要输出字段 |
|---|---|---|
| `ros2 run diffbot_calib straight_line` | 10 m，前进/后退各 3 次 | 实测/odom 尺度、建议 `wheel_radius` |
| `ros2 run diffbot_calib rotate_in_place` | 10 圈、90°、360° | 建议 `wheel_separation` |
| `ros2 run diffbot_calib square_path` | 5×5 m 方形，4 段 + 4 个左转 | 边长尺度、闭环位置/朝向误差 |
| `ros2 run diffbot_calib imu_static` | 10 min 静态录制 | 陀螺零偏/噪声、yaw 漂移、Allan 方差 |

常用参数：

```bash
ros2 run diffbot_calib straight_line --distance 10 --runs 3
ros2 run diffbot_calib rotate_in_place --modes 90 360 --repeats 3
ros2 run diffbot_calib square_path --side 5 --runs 1
ros2 run diffbot_calib imu_static --duration 600
```

`--no-prompt` 会用 odom 当实测（尺度必为 1），只用于验证脚本流程，不能当标定。

## 前置条件

- `straight_line`：接电机电源、车轮落地、沿行驶方向 ≥11 m 直线，地面标起点与 10 m 终点。
- `rotate_in_place`：接电机电源、车轮落地、中央 ≥1 m 空地，地面画车头基准线与角度刻度。
- `square_path`：接电机电源、车轮落地、场地 ≥6×6 m，地面标 5 m 方形与起点十字线。
- `imu_static`：IMU 已由驱动发布 `/imu/data`（100–200 Hz）；车静止、水平；
  不需要电机电源；建议先预热 5 min，录制期间不要碰车或走动。

话题：`/cmd_vel`、`/wheel/odom`，IMU 用 `/imu/data`。

## 输出与回填

默认输出根目录：`/home/hhf/bishe/2026-12-14/calib_outputs`，
可用 `--out-dir` 或环境变量 `CALIB_OUT_DIR` 覆盖；该目录不入库。

- 直线：`建议 wheel_radius = 当前值 × mean(实测/odom)`；
  回填 `diffbot_base.yaml wheel_radius`、`board.h WHEEL_RADIUS_M`、
  `ros2_control.yaml left/right_wheel_radius_multiplier`。
- 旋转：`建议 wheel_separation = 当前值 × (odom 角度/实测角度)`；
  回填 `board.h WHEEL_SEPARATION_M`、`diffbot_base.yaml`、URDF、`ros2_control.yaml`。
  只改上位机不改固件，转向仍会偏。
- 方形：验收参考终点位置误差 ≤0.10 m、朝向误差 ≤10°。
- IMU：零偏 → IMU 驱动自带 bias 配置（字段名随厂家包）；噪声 → 驱动 covariance /
  EKF `imu0` 权重。`ekf.yaml` 本身没有 bias 字段，不能直接写零偏。

## 失败行为

没有话题或首帧时，等待 `--wait-timeout`（默认 10 s）后退出码 2，不会挂着空等。
运动过程有超时保护，超时后停车并写 `timed_out=True`。

## 验证状态

已在假固件 + socat 环境验证运动流程与 CSV 输出；真实标定值与 IMU 噪声
必须等硬件接上后执行。CPR、轮距、轮半径、里程计尺度、IMU 零偏与噪声
均尚未实测。
