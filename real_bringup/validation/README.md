# 无硬件验证

所有脚本都不启动 Gazebo、不接真实硬件、不安装系统包、不修改仓库源文件。
ROS 域固定 `47`，只走本机回环，避免与 42/43/44/45 上的实验互相干扰。

## 一键运行

```bash
cd real_bringup/validation
./run_all.sh
# 结果：results/<时间戳>/summary.txt 与各步骤日志、JSON
```

前置条件：

1. 仓库已 `source /opt/ros/humble/setup.bash` 并 `source install/setup.bash`（`run_all.sh` 会自己 source）；
2. 已运行 `real_bringup/sllidar/build_sllidar.sh`（`check_sllidar.sh` 需要 sllidar 工作空间）。

## 脚本

| 脚本 | 验证内容 | 判据 |
|---|---|---|
| `check_patch.sh` | 两个 patch 的 `git apply --check`；临时目录应用后 xacro 对比 | 仿真分支输出不变；实车分支 `<ros2_control>` 0→1；XML 合法；无已跟踪文件被改 |
| `validate_configs.py` | `params/` 副本的 YAML 类型与结构化差异 | EKF 50 Hz、slam 0.02、13 处 `use_sim_time=False`，其余键值与原文件一致 |
| `check_udev.py` | 三条 udev 规则语法 | `SUBSYSTEM/KERNEL/SYMLINK` 齐全、SYMLINK 不重复；占位符单独统计（预期非零） |
| `check_sllidar.sh` | sllidar 工作空间、固定提交、无设备启动 | 包可找到、HEAD 与固定提交一致、无设备时非零快速退出 |
| `check_plugin_export.sh` | 插件导出补丁 + 实车 `controller_manager` 冒烟 | 临时编译通过、出现 `hardware_interface` 索引、日志有 `Loading hardware` 且无 `does not exist` |
| `check_launch_args.sh` | 7 个 launch 的 `--show-args` | 串口/frame_id/协议/`use_sim_time` 默认值为实车取值 |
| `check_imu.py` | IMU 合成模式 + pty 虚拟串口 | 80–120 Hz、`frame_id=imu_link`、发布者 1、gyro/acc/四元数误差在阈值内 |

辅助文件：`pty_bridge.py` 是本机无 socat 时的 pty 桥；`fake_imu_serial.py` 生成协议 A 假帧。

## 已知边界

- 协议 A（`0x55` 帧）尚未与 H30 mini 厂家资料核对，pty 测试只证明解析器与 ROS 链路自洽；
- 串口硬件接口 `DiffBotSerialSystem::read()/write()` 仍是骨架，冒烟测试只到"硬件被加载"，
  控制器无法 `active` 属预期；
- udev 规则的 `idVendor/idProduct/serial` 必须实机测量后填写。
