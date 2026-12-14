# diffbot_base：实车差速底盘串口节点

独立串口节点，不依赖 ros2_control，用于实车接入的第一阶段：

```
/cmd_vel --(20 Hz)--> "V <v> <w>" --> STM32
STM32 --(50 Hz "T,...")--> diffbot_base --> /wheel/odom + /joint_states
```

当前只做独立节点；`diffbot_control/DiffBotSerialSystem` 的 ros2_control 硬件接口
留待这一步稳定后再迁移，两种接法不要同时运行。

## 编译与启动

在仓库根目录：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select diffbot_base diffbot_calib
source install/setup.bash
```

启动：

```bash
ros2 launch diffbot_base diffbot_base.launch.py
# 或
ros2 run diffbot_base serial_node --ros-args \
  --params-file src/diffbot_base/config/diffbot_base.yaml \
  -p port:=/dev/ttyUSB0
```

所有机械参数必须来自 YAML，代码里没有默认尺寸；缺参数会直接退出码 2。

## 行为约定

| 项目 | 实现 |
|---|---|
| 指令 | `/cmd_vel` → `V <v> <w>`，20 Hz |
| 断链 | 500 ms 无指令继续发 `V 0 0`，保持链路、车不动 |
| 退出 | Ctrl-C / 异常发送 `S` 停车 |
| 遥测 | `T,ms,vL,vR,tgtL,tgtR,tickL,tickR,dutyL,dutyR,lost` |
| 里程计 | tick 差分 + 标定参数，不使用固件上报的 vL/vR |
| 输出 | `/wheel/odom`、`/joint_states`，约 50 Hz |
| TF | 默认不发布；实车由 EKF 独占 `odom -> base_footprint` |

方向与右轮取反：

1. 固件/电机层：电机方向由 TB6612 接线与 `motor.c` 决定，节点只发车体 `v,w`。
2. 读数层：`left_tick_sign` / `right_tick_sign` 只作用于编码器 tick。
   前进时右轮 tick 减小，就把 `right_tick_sign` 设为 `-1`。
3. 关节状态层：发布归一化后的“前进为正”量；接 ros2_control 时取反放在硬件接口层。
4. 不要通过改 URDF 的轮轴方向来抵消编码器符号。

## 参数

见 `config/diffbot_base.yaml`。标定后主要改：

- `wheel_separation`
- `wheel_radius`
- `counts_per_rev`
- `left_tick_sign` / `right_tick_sign`

其余为串口、超时、限幅与协方差参数。

## 无硬件验证（socat）

需要 `socat` 和 PyYAML：

```bash
sudo apt install socat
cd <仓库根目录>
colcon build --symlink-install --packages-select diffbot_base diffbot_calib
source install/setup.bash
./src/diffbot_base/tools/verify_socat.sh
# 自定义 socat 路径 / 工作空间 / 输出目录：
SOCAT=/path/to/socat WS_SETUP=/path/to/install/setup.bash \
  VERIFY_OUT_DIR=/tmp/verify ./src/diffbot_base/tools/verify_socat.sh
```

脚本用 socat 建虚拟串口对，`fake_firmware.py` 按 50 Hz 回 `T` 帧，
`verify_odom.py` 发 5 s 直行 + 5 s 旋转并比对 odom。输出默认写到
`~/.cache/diffbot_verify/`，不落在仓库里。

验证边界：只证明协议解析、tick→米/弧度换算、差速积分、符号、发布频率与停车逻辑；
真实电机响应、打滑、编码器相序、CPR/轮距真值必须上车确认。

## 待真硬件确认

- 串口芯片的 idVendor/idProduct/serial 与 udev 固定名；
- 编码器相序、左右 tick 符号；
- CPR、轮距、轮半径与里程计尺度；
- `board.h` 标定值回填与重烧；
- EKF 50 Hz、`use_sim_time=false` 以及后续 SLAM/AMCL/Nav2 实车链路。
