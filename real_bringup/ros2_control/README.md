# 03 实车 ros2_control 分支补丁

## 1. 缺的是什么

仓库现状：

- `diff_chassis.urdf.xacro` 里的 `<ros2_control>` 块整段包在 `<xacro:if value="$(arg use_gazebo)">` 内，
  **`use_gazebo:=false`（实车）时 URDF 里没有任何硬件块**；
- `bringup.launch.py` 的实车分支只起 `robot_state_publisher`，注释写着"关节状态将由后续的
  diffbot_control 硬件接口提供"，但 `controller_manager` 的 launch 不存在；
- 实车控制器参数只有仿真版 `diff_chassis/config/ros2_control.yaml`（`use_sim_time: true`、100 Hz）。

## 2. 产物

| 文件 | 作用 |
|---|---|
| `urdf_real_ros2_control.block.xml` | 被插入的 `<ros2_control>` 硬件块（人读） |
| `urdf_real_ros2_control.patch` | 对 `src/diff_chassis/urdf/diff_chassis.urdf.xacro` 的统一 diff（纯新增） |
| `make_patch.sh` | 由仓库当前文件 + 块片段重新生成补丁，并做 `git apply --check` |
| `diffbot_control_serial_plugins.xml` | 实车硬件插件描述（只声明 `DiffBotSerialSystem`） |
| `diffbot_control_plugin_export.patch` | 对 `src/diffbot_control/{CMakeLists.txt}` 的补丁 + 新增上述 XML |
| `make_plugin_patch.sh` | 重新生成插件导出补丁并 dry-run |
| `real_control.launch.py` | 实车 `robot_state_publisher + controller_manager + 两个 spawner` |
| `real_ros2_control.yaml` | 实车控制器参数（`use_sim_time: false`、50 Hz、`enable_odom_tf: false`） |

## 2.1 实测发现的第二个缺件：硬件插件导出错基类

按第一个补丁启动 `controller_manager` 时实测崩溃：

```
[resource_manager]: Loading hardware 'DiffBotSerialSystem'
terminate called ...: According to the loaded plugin descriptions the class
diffbot_control/DiffBotSerialSystem with base class type
hardware_interface::SystemInterface does not exist.
```

原因：仓库 `diffbot_control/CMakeLists.txt:40` 只有

```cmake
pluginlib_export_plugin_description_file(gazebo_ros2_control diffbot_control_plugins.xml)
```

pluginlib 的索引键是 `<基类所在包>__pluginlib__plugin`。导出到 `gazebo_ros2_control`
后，插件只对 `gazebo_ros2_control::GazeboSystemInterface` 可见；
`controller_manager` 按 `hardware_interface::SystemInterface` 查找，
只扫 `hardware_interface__pluginlib__plugin`，因此找不到。

修复（`diffbot_control_plugin_export.patch`）：新增只含串口类的
`diffbot_control_serial_plugins.xml`，并在 CMakeLists 增加
`pluginlib_export_plugin_description_file(hardware_interface ...)` 与对应 `install(FILES ...)`。
两个补丁都应用后，实车分支才能被 `controller_manager` 加载硬件接口。

## 3. 补丁做了什么

在 `</robot>` 前新增：

```xml
<xacro:unless value="$(arg use_gazebo)">
  <ros2_control name="DiffBotSerialSystem" type="system">
    <hardware>
      <plugin>diffbot_control/DiffBotSerialSystem</plugin>
      <param name="serial_port">/dev/diffbot</param>
      <param name="baudrate">115200</param>
    </hardware>
    ... left_wheel_joint / right_wheel_joint ...
    <param name="invert">true</param>   <!-- 右轮，前进为正 -->
  </ros2_control>
</xacro:unless>
```

要点：

- **只新增，不改任何现有行**（`diff` 里没有 `-` 行）。仿真分支 `use_gazebo:=true` 的输出逐字节不变。
- 右轮物理轴仍是 `(0,-1,0)`，"前进为正"的取反放在**硬件接口层**：
  `DiffBotSerialSystem::on_init` 读 `<param name="invert">` 存成 `sign=-1`，
  位置/速度/指令统一乘 `sign`（`diffbot_serial_system.cpp:34-37`）。URDF 不为了实车改轴。
- 硬件块只在 `use_gazebo:=false` 时出现；`display.launch.py` 也走这个分支，
  但 `robot_state_publisher` 会忽略 `<ros2_control>` 标签，不影响 RViz 显示。

## 4. 应用与回滚（都不改仓库工作区时）

```bash
cd /home/hhf/bishe/diff-robot-navigation
# 1) URDF 硬件块
git apply --check real_bringup/ros2_control/urdf_real_ros2_control.patch
git apply        real_bringup/ros2_control/urdf_real_ros2_control.patch
# 2) 硬件插件导出（缺了它 controller_manager 找不到 DiffBotSerialSystem）
git apply --check real_bringup/ros2_control/diffbot_control_plugin_export.patch
git apply        real_bringup/ros2_control/diffbot_control_plugin_export.patch
colcon build --symlink-install --packages-select diff_chassis_description diffbot_control
# 回滚（顺序相反）
git apply -R real_bringup/ros2_control/diffbot_control_plugin_export.patch
git apply -R real_bringup/ros2_control/urdf_real_ros2_control.patch
```

## 5. 启动与 TF 归属

```bash
ros2 launch real_bringup/ros2_control/real_control.launch.py
```

- `/cmd_vel` → `diff_drive_controller`（remap 自 `~/cmd_vel_unstamped`）
- `diff_drive_controller` → `/wheel/odom`（remap 自 `/diff_drive_controller/odom`）
- `joint_state_broadcaster` → `/joint_states`
- **`odom -> base_footprint` 不由本 launch 发布**：`enable_odom_tf: false`，
  该 TF 归 robot_localization EKF（`bringup.launch.py` 或 04 的实车副本）。

## 6. 已知缺口（必须等硬件/后续实现）

1. `DiffBotSerialSystem::read()/write()` 目前直接返回 `ERROR`
   （`src/diffbot_control/src/diffbot_serial_system.cpp:80-95`），
   控制器能加载硬件与控制器，但无法 `active`。串口协议（`firmware/Inc/protocol.h`）实现后此分支才可用。
   无硬件冒烟已确认：`resource_manager` 会打印 `Loading hardware 'DiffBotSerialSystem'`，
   硬件接口 `on_init` 被执行（打印骨架告警），随后因 `read()` 返回 ERROR 失败——这是当前预期行为。
2. 在协议实现前，实车首跑仍建议用 2026-12-14 的 Python 串口节点 `diffbot_base`
   （已验证 50 Hz odom/20 Hz 指令），两条链路**不要同时启动**（会抢 `/wheel/odom` 和串口）。
3. 硬件接口需要自己处理 20 Hz 指令节流与 50 Hz 遥测解析；`update_rate: 50` 已在
   `real_ros2_control.yaml` 里对齐，避免 100 Hz 空转重复读同一帧。
