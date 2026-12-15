# 实车 bringup 配置、补丁与无硬件验证

位置：`real_bringup/`（仓库根目录）
性质：实车接入资料与补丁；**补丁保持 patch 形式**，不直接改现有源文件。
约束：不接硬件、不启动 Gazebo、不安装系统包；唯一联网动作是按固定提交克隆
`Slamtec/sllidar_ros2`（来源与提交见 `sllidar/README.md`）。

## 0. 一页结论

| # | 缺件 | 产物 | 无硬件验证 |
|---|---|---|---|
| 1 | sllidar_ros2 源码编译 | `sllidar/build_sllidar.sh`、`sllidar_a2.launch.py`、独立工作空间 | **PASS**：Release 编译、固定提交一致、无设备时 255 退出、launch 参数正确 |
| 2 | H30 mini IMU 接入 + udev | `imu/imu_driver.py`、`imu.launch.py`、`udev/99-*.rules` | **PASS**：合成模式 100.1 Hz；pty 串口喂帧 91.3 Hz、数值/坐标系正确；udev 语法通过（7 处待实测） |
| 3 | 实车 ros2_control | `ros2_control/` 两个补丁 + `real_control.launch.py` + `real_ros2_control.yaml` | **PASS**：补丁 dry-run、仿真输出不变、实车块 0→1；临时工作空间编译后 `controller_manager` 能加载硬件 |
| 4 | 实车参数切换 | `params/` 配置与 launch 副本 + `切换清单.md` | **PASS**：EKF 50 Hz、slam 0.02、13 处 `use_sim_time` 全 False，差异仅限约定项 |
| 5 | 无硬件验证 | `validation/run_all.sh` | **OVERALL PASS**（7 项全过，结果见 `results/20261215_133719/`） |

## 1. 目录与产物

```
real_bringup/
├── sllidar/
│   ├── build_sllidar.sh         独立工作空间：克隆固定提交 + Release 编译 + 自检
│   ├── sllidar_a2.launch.py     A2 入口：/dev/rplidar、115200、lidar_link、/scan
│   └── README.md                源码来源、A2 参数、复跑与实车确认项
├── imu/
│   ├── imu_driver.py            串口帧解析 -> /imu/data（候选协议 A + synthetic 模式）
│   ├── imu.launch.py
│   ├── udev/99-diffbot.rules    按 USB 序列号固定 /dev/diffbot
│   ├── udev/99-rplidar.rules    按 USB 序列号固定 /dev/rplidar
│   ├── udev/99-imu.rules        按 USB 序列号固定 /dev/imu
│   └── README.md                波特率/帧格式待厂家确认的具体核对步骤
├── ros2_control/
│   ├── patches/urdf_real_ros2_control.patch        use_gazebo:=false 的 <ros2_control> 硬件块
│   ├── patches/urdf_real_ros2_control.block.xml    块内容（人读）
│   ├── patches/diffbot_control_plugin_export.patch 硬件插件导出到 hardware_interface（实测缺件）
│   ├── patches/diffbot_control_serial_plugins.xml  串口类插件描述
│   ├── make_patch.sh / make_plugin_patch.sh
│   ├── real_control.launch.py              controller_manager + 两个 spawner
│   ├── real_ros2_control.yaml              实车控制器参数（enable_odom_tf: false）
│   └── README.md
├── params/
│   ├── config/ekf.yaml                     frequency 10 -> 50，use_sim_time false
│   ├── config/slam_toolbox.yaml            transform_publish_period 0.1 -> 0.02
│   ├── config/nav2_params.yaml             13 处 use_sim_time -> False
│   ├── launch/{bringup,mapping,localization,nav}.launch.py
│   └── README.md                           仓库文件:行号 -> 新值，逐项对应
└── validation/
    ├── run_all.sh               一键跑 7 项验证
    ├── check_patch.sh           git apply --check + xacro 对比 + XML 校验
    ├── validate_configs.py      YAML 类型 + 与原文件的结构化差异
    ├── check_udev.py            udev 规则语法静态检查
    ├── check_sllidar.sh         包/提交/无设备快速失败
    ├── check_plugin_export.sh   临时编译 + controller_manager 冒烟
    ├── check_launch_args.sh     全部 launch 的 --show-args 与默认值
    ├── check_imu.py             合成模式 + pty 串口两种空跑
    ├── pty_bridge.py            纯 Python 的 socat 替身（本机无 socat）
    ├── fake_imu_serial.py       协议 A 假帧发生器
    └── results/<时间戳>/        本地验证输出（已 .gitignore，不入库）
```

## 2. 关键结果

### 2.1 sllidar_ros2

- 来源：<https://github.com/Slamtec/sllidar_ros2>，无 release tag，固定提交
  `34300099fadfc772965962dec837bf436706188f`（2024-06-17）。
- `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` 通过，得到 `sllidar_node`、`sllidar_client`。
- 无雷达时 `sllidar_node` 对不存在的串口以退出码 **255** 快速失败（日志 `unexpected error, code: 80008004`），不死循环。
- `sllidar_a2.launch.py --show-args`：`/dev/rplidar`、`115200`、`lidar_link`、`Sensitivity`、`use_sim_time=false`。

### 2.2 H30 mini IMU

- 协议状态如实标注为**待核对**：候选 A（`0x55` 帧头、11 字节、0x51/0x52/0x53、和校验）已实现；
  串口无完整帧时**不发布** `/imu/data`，不会伪造数据喂 EKF。
- 合成模式：100.1 Hz、`frame_id=imu_link`、发布者 1、`acc.z=9.80665`、`gyro.z=0`、`w=1`。
- pty 虚拟串口喂入已知帧：91.3 Hz（受假帧发生器节拍与 pty 缓冲影响，判据 80–120 Hz）、
  `gyro.z=0.49961`、`acc.z=9.80665`、`w=1.0`。
- 三条 udev 规则语法通过；共 **7 处** `idVendor/idProduct/serial` 占位 `<待实测>`，
  填法与"无序列号芯片改用 KERNELS 物理端口"的替代方案写在规则注释与 `imu/README.md`。

### 2.3 实车 ros2_control：实测发现并补上第二个缺件

除任务要求的 URDF 硬件块外，按补丁启动 `controller_manager` 时实测崩溃：

```
[resource_manager]: Loading hardware 'DiffBotSerialSystem'
... class diffbot_control/DiffBotSerialSystem with base class type
hardware_interface::SystemInterface does not exist
```

原因是仓库只把插件导出到 `gazebo_ros2_control` 的 pluginlib 索引，
而 `controller_manager` 只扫 `hardware_interface__pluginlib__plugin`。
补丁 `diffbot_control_plugin_export.patch` 新增独立 XML 并增加一行
`pluginlib_export_plugin_description_file(hardware_interface ...)`。

验证方式：在 `/tmp` 临时工作空间重编译 `diffbot_control`，叠加到仓库安装之上后启动实车 launch，
日志出现 `Loading hardware 'DiffBotSerialSystem'`、硬件接口 `on_init` 执行、不再报 `does not exist`。
随后因 `read()/write()` 仍是骨架返回 ERROR 而无法 `active`——这是当前预期，需串口协议实现。

### 2.4 参数副本

| 项 | 仓库位置 | 副本结果 |
|---|---|---|
| EKF 频率 | `src/diffbot_bringup/config/ekf.yaml:20` | `frequency: 50.0`（float），新增 `use_sim_time: false` |
| SLAM 定时器 | `src/diffbot_bringup/config/slam_toolbox.yaml:26` | `transform_publish_period: 0.02`（float） |
| Nav2 时钟 | `src/diffbot_nav/config/nav2_params.yaml:13,72,136,140,144,203,242,273,282,293,303,329,333` | 13 处全 `False` |
| launch 默认值 | `bringup:93/96/99`、`mapping:55/58/61`、`localization:86/89/92`、`nav:159/160` | 全部实车取值 |

结构化 diff 校验：除 `frequency`/`transform_publish_period`/`use_sim_time` 外无任何键值变化。

## 3. 复跑

```bash
cd real_bringup/validation
./run_all.sh
# 单项：
./check_patch.sh /tmp/patch
python3 validate_configs.py --json-out /tmp/configs.json
./check_plugin_export.sh /tmp/plugin_export
./check_launch_args.sh /tmp/launch
python3 check_imu.py --json-out /tmp/imu.json
```

最近一次结果：`validation/results/20261215_141232/summary.txt`（本地产物，已 .gitignore）

```
patch         PASS
configs       PASS
udev          PASS
sllidar       PASS
plugin_export PASS
launch_args   PASS
imu           PASS
仓库状态：（空）
```

## 4. 仍需硬件/厂家资料才能确认

1. **H30 mini**：波特率（115200/460800/921600 候选）、帧格式（0x55 / ASCII / 0xAA+CRC16）、
   安装方向与零偏；确认后只改 `imu_driver.py` 的解析分支与 launch 的 `baudrate`。
2. **三个 USB 设备**：`idVendor/idProduct/serial`（`udevadm info -a -n /dev/ttyUSB*`），
   以及无序列号时改用 `KERNELS=="1-2.x"` 的物理端口匹配。
3. **RPLIDAR A2**：实际 `scan_mode`（Sensitivity/Express）、安装位姿是否与 URDF 的
   `(0.18861, 0.010699, 0.27193)` 一致。
4. **串口协议实现**：`DiffBotSerialSystem::read()/write()` 需按 `firmware/Inc/protocol.h`
   完成 50 Hz 遥测解析与 20 Hz 指令下发；实现前实车首跑用 2026-12-14 的 `diffbot_base` 节点。
5. **实车标定**：轮径、轮距、CPR、里程计符号；EKF/AMCL/Nav2 的噪声参数需用实车数据重标。
6. **实车链路联调**：`/scan` 10 Hz、`/imu/data` 100 Hz、`/wheel/odom` 50 Hz、
   `odom->base_footprint` 仅 EKF 发布（本目录只做到配置与静态验证）。

## 5. 入库方式与未做的事

- 入库只新增 `real_bringup/`；URDF 与 CMake 的改动只以 patch 形式提供，现有源文件未改；
- 没有实现 `DiffBotSerialSystem` 的串口收发（需硬件与协议确认，且无法离线验证）；
- 没有生成 `nav_slam` / `nav_gui` / `mapping_cartographer` 的实车副本，
  原因与启用时需改的行号写在 `params/README.md` 第 3 节。
