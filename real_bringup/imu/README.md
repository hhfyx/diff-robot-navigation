# 02 H30 mini IMU 接入方案

## 1. 目标链路

```
H30 mini --(USB-TTL)--> /dev/imu --(imu_driver.py)--> /imu/data --(robot_localization EKF)--> /odometry/filtered
                                                          frame_id: imu_link
                                                          100 Hz（规格书 4.3）
```

EKF 当前只融合 IMU 的 `vyaw`（`ekf.yaml` 的 `imu0_config` 第 12 位），
所以**姿态四元数和加速度可以先不准**，但 `angular_velocity.z` 的量纲和符号必须正确，
否则航向会系统性跑偏。融合配置本身不需要改，前提是话题名/坐标系/频率对得上。

## 2. 明确不确定的两项（必须查厂家资料）

| 项 | 现状 | 候选 | 确认方式 |
|---|---|---|---|
| 波特率 | **未知**，默认 115200 | 115200 / 460800 / 921600 | 厂家手册；或逐档试 `imu_driver.py -p baudrate:=...` 看 5 s 统计里"解析帧"是否增长 |
| 帧格式 | **未知**，按 WIT 标准 0x55 帧实现候选协议 A | ①`0x55` 帧头 11 字节（0x51 加速度 / 0x52 角速度 / 0x53 角度，和校验）②ASCII 行协议 ③0xAA 帧头 + CRC16 | 厂家手册；或 `stty -F /dev/imu 115200 raw` 后 `xxd` 抓原始字节看帧头和周期 |

**没有把猜测写成结论**：`imu_driver.py` 默认 `protocol:=wit`，但启动时会打印
"协议 A 尚未与厂家资料核对"；串口无完整帧时**不发布** `/imu/data`（不会伪造数据喂 EKF）。

抓原始帧的命令（不依赖本目录代码）：

```bash
sudo stty -F /dev/imu 115200 raw -echo
sudo timeout 3 cat /dev/imu | xxd | head -40
# 或
python3 - <<'PY'
import serial
s = serial.Serial('/dev/imu', 115200, timeout=0.5)
print(s.read(64).hex(' '))
PY
```

判读：`55 51 ...` / `55 52 ...` / `55 53 ...` 交替出现 → 协议 A 基本成立；
若每帧以大写 ASCII 字母或 `AA` 开头，需要按手册另写解析分支。

## 3. 产物

| 文件 | 作用 |
|---|---|
| `imu_driver.py` | 串口帧解析 + `/imu/data` 发布；`--protocol synthetic` 可在无硬件时空跑 |
| `imu.launch.py` | 启动入口，默认 `/dev/imu`、115200、`frame_id=imu_link` |
| `udev/99-diffbot.rules` | 底盘固定名 `/dev/diffbot`（与规格书 4.1 一致） |
| `udev/99-rplidar.rules` | 雷达固定名 `/dev/rplidar` |
| `udev/99-imu.rules` | IMU 固定名 `/dev/imu` |

三条规则都按 **USB 序列号**（`ATTRS{serial}`）匹配，`idVendor/idProduct` 与序列号
全部写成 `<待实测>` 占位；雷达规则额外保留了上游使用的 `10c4:ea60`（CP210x）作为候选，
但仍需本机复核。无序列号的廉价转接芯片必须改用 `KERNELS=="1-2.x"` 物理端口匹配，
规则文件注释里写了具体做法。

## 4. 无硬件验证（已执行，见 validation）

1. `protocol:=synthetic` 空跑：验证 `/imu/data` 话题、`frame_id`、100 Hz 定时器；
2. 用纯 Python pty 桥（本机没有 socat）模拟串口，喂入协议 A 的已知数值帧，
   验证解析、量纲换算、四元数、频率——**验证的是解析器本身，不是 H30 的真实协议**。

## 5. 上实车后要补的

1. 波特率与帧格式按手册改 `imu_driver.py`（只动 `WitFrameParser` 或新增分支）；
2. 用 `diffbot_calib` 的 `imu_static` 跑 10 min，得到陀螺零偏/噪声/Allan；
   零偏写进**驱动**（若厂家包支持）或标定记录，**不要写进 `ekf.yaml`**（没有该字段）；
3. 用实测噪声回填 `orientation_stddev / gyro_stddev / accel_stddev`；
4. 确认 `/imu/data` 的 `header.stamp` 与 `/clock` 一致（实车 `use_sim_time=false`）；
5. 起 EKF 后检查 `/odometry/filtered` 的 `twist.twist.angular.z` 符号：
   车体逆时针（左转）应为正，若反了先查 IMU 安装方向/驱动符号，不要改 URDF。
