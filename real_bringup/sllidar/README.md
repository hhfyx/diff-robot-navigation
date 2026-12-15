# 01 sllidar_ros2 源码编译方案（RPLIDAR A2）

## 1. 为什么源码编译而不是 apt

- 规格书第 2 节指定激光驱动为 `sllidar_ros2`，apt 源里没有这个包（Humble 官方源只有 `ros-humble-rplidar-ros`，是另一套 SDK）。
- 源码编译可以固定提交，保证 A2 的扫描结果可复现；也不会把第三方包混进仓库工作空间。
- 依赖只有 `rclcpp`、`sensor_msgs`、`std_srvs`，Humble 自带，**不需要安装任何系统包**。

## 2. 源码来源与固定版本

| 项 | 值 |
|---|---|
| 仓库 | <https://github.com/Slamtec/sllidar_ros2> |
| 默认分支 | `main`（仓库没有 release tag，`/tags` 返回空） |
| 固定提交 | `34300099fadfc772965962dec837bf436706188f`（2024-06-17，*bugfix:set the minimum distance to 5cm*） |
| 包名 / 可执行 | `sllidar_ros2` / `sllidar_node` |

固定提交在 `build_sllidar.sh` 的 `PIN_COMMIT` 里，脚本会打印实际 `HEAD` 并在不一致时告警。

## 3. 产物

| 文件 | 作用 |
|---|---|
| `build_sllidar.sh` | 建独立工作空间（默认 `~/.cache/diffbot/sllidar_ws`）、拉固定提交、Release 编译、自检包/可执行/launch 参数 |
| `sllidar_a2.launch.py` | A2 专用入口：`/dev/rplidar`、115200、`frame_id=lidar_link`、话题 `/scan`、`scan_mode=Sensitivity` |
| `~/.cache/diffbot/sllidar_ws/` | 编译产物（仓库外，可随时删掉重建） |

## 4. 复跑命令

```bash
cd real_bringup/sllidar
./build_sllidar.sh                 # 首次：克隆 + 编译
./build_sllidar.sh --clean         # 全量重建
WS=/tmp/sllidar_ws ./build_sllidar.sh
```

新终端使用：

```bash
source /opt/ros/humble/setup.bash
source ~/.cache/diffbot/sllidar_ws/install/setup.bash
ros2 launch sllidar_a2.launch.py serial_port:=/dev/rplidar
```

## 5. 与仓库约定的对齐

| 约定 | 位置 | 本方案 |
|---|---|---|
| 话题 `/scan`，10 Hz | 规格书 4.3 | 节点 remap `scan -> /scan`；A2 扫描频率 10 Hz |
| 坐标系 `lidar_link` | `diff_chassis.urdf.xacro` 的 `lidar_joint` | launch 默认 `frame_id:=lidar_link` |
| 串口固定名 | 规格书 4.1（底盘）/ 本文档（雷达） | `/dev/rplidar`，udev 草稿见 `imu/udev/99-rplidar.rules` |
| 不引入 ROS 1 | 规格书第 2 节 | 上游是 ROS 2 包，无 ROS 1 依赖 |

## 6. 上实车前还要确认

1. **USB 序列号**：`udevadm info -a -n /dev/ttyUSB0` 取 `idVendor/idProduct/serial` 填 udev 规则；A2 常见 USB 转接芯片是 CP210x（`10c4:ea60`），但必须实测，不能照抄。
2. **扫描模式**：A2M8 的 `Sensitivity` 是上游默认值；如果启动报 `scan mode not supported`，用 `ros2 service call /sllidar_node/get_scan_mode`（上游提供）或看节点日志改为 `Express`。
3. **安装位姿**：URDF 里雷达在 `(0.18861, 0.010699, 0.27193)`，离地 335 mm；实车若加垫片必须同步改 URDF，否则 `/scan` 与代价地图有系统性偏移。
4. **供电与干扰**：A2 启动瞬间电流较大，USB 供电不足会出现转数不稳；用带供电的 HUB 时需复核 `ros2 topic hz /scan` 是否仍在 10 Hz。
