# 论文插图

> 本目录存放论文正式插图（成图 + 生成脚本），与 `docs/论文缺图清单.md` 的图号一一对应。
> 入库日期：2026-12-15（示意图与数据图首批）、2026-12-16（四张截图补齐）

## 一、成图清单（10 张图号 / 23 个图片文件）

| 图号 | 图题 | 放置章节 | 类型 | 成图文件 | 矢量 |
|---|---|---|---|---|---|
| 图1-1 | 论文技术路线图 | 1.3 主要研究内容 | 示意图 | `fig1-1_technical_route.png`（3468×4740，600 dpi） | PDF + SVG |
| 图2-1 | 两轮差速机器人运动学模型 | 2.1 运动学与坐标变换 | 示意图 | `fig2-1_diff_drive_kinematics.png`（3810×3372，600 dpi） | PDF + SVG |
| 图2-2 | 坐标变换与 TF 树（实测） | 2.1 / 3.2 坐标变换 | 截图 | `fig2-2_tf_tree.png`（2443×1360，AMCL 运行时 view_frames 导出） | — |
| 图2-3 | ROS 2 导航系统架构与节点关系 | 2.7 / 3.1.2 | 示意图 | `fig2-3_nav2_architecture.png`（3780×4440，600 dpi） | PDF + SVG |
| 图3-3 | Cartographer 建图过程（RViz） | 3.3 环境感知与栅格建图 | 截图 | `fig3-3_cartographer_rviz.png`（1400×1291，去面板特写）<br>`fig3-3_cartographer_rviz_full.png`（1868×1510，含 Displays 面板整窗） | — |
| 图3-4 | 四个场景的栅格地图 | 3.3 环境感知与栅格建图 | 数据图 | `fig3-4_scene_maps.png`（2007×1439，300 dpi） | PDF |
| 图3-5 | Gazebo 验收场景（15×12 m） | 3.3 / 6.1 仿真平台 | 截图 | `fig3-5_gazebo_acceptance.png`（1600×911，总览 + 机器人特写插图） | — |
| 图3-6 | EKF 融合前后位姿误差对比 | 3.4 多源里程计融合 | 数据图 | `fig3-6_ekf_error.png`（2091×1569，300 dpi） | PDF |
| 图6-2 | 餐厅 / 酒店 / 教室三场景仿真 | 6.1 仿真平台 / 6.2 三场景结果 | 截图 | `fig6-2_scene_comparison.png`（1200×1862，三联）<br>`fig6-2a_gazebo_restaurant.png`（1200×588）<br>`fig6-2b_gazebo_hotel.png`（1200×552）<br>`fig6-2c_gazebo_classroom.png`（1200×552） | — |
| 图6-3 | 真值轨迹与 AMCL 估计轨迹对比 | 6.3 定位误差 | 数据图 | `fig6-3_false_success_traj.png`（2068×1797，300 dpi） | PDF |

约定：PNG 用于 Word 排版预览，PDF 为投稿 / 打印用矢量版；三张示意图额外提供 SVG，便于二次改字。
图3-3 与图6-2 同时保留拼版 / 三联图与单幅图：正文用拼版，需要放大单场景时用单幅。

### 截图说明（图3-3、图3-5）

- **图3-3**：机器人在验收场景内按环路航点行驶，Cartographer 在线建图，RViz 抓帧。
  当前实验机无独立显卡，RViz 走 llvmpipe 软件渲染，激光点云（LaserScan 显示层）被 Map 显示层遮挡，
  图中看到的**白色扇形即雷达扫出的自由空间**，灰色轮廓为已建栅格边界。
  `..._full.png` 保留 Displays 面板可看清各显示层开关，`..._rviz.png` 为裁掉面板后的正文用图。
- **图3-5**：由 15×12 m 验收场景的俯视总览图 + 右下角机器人本体特写插图构成，
  总览交代场地与障碍物布置，特写补充车体、雷达与轮系细节，单张即成图，无需再拼。

## 二、生成脚本（src/）

| 脚本 | 产出 | 数据来源 |
|---|---|---|
| `src/fig1-1_technical_route.py` | 图1-1 | 无（纯绘制，样式取自 `_style.py`） |
| `src/fig2-1_diff_drive_kinematics.py` | 图2-1 | 无（几何参数取自 `src/diff_chassis/urdf/diff_chassis.urdf.xacro`：轮距 0.4223 m、轮径 0.063 m） |
| `src/fig2-3_nav2_architecture.py` | 图2-3 | 无（节点 / 话题取自 `src/diffbot_nav/launch/nav.launch.py`、`config/nav2_params.yaml`） |
| `src/fig3-4_scene_maps.py` | 图3-4 | 仓库内 PGM：`src/diffbot_nav/maps/acceptance_15x12.pgm`、`src/diffbot_nav/scenes/*/map/*.pgm` |
| `src/fig3-6_ekf_error.py` | 图3-6 | 实验数据 `2026-12-14/ekf_amcl/data/ekf/T{1..4}_r{1..3}.csv` 与 `scripts/analyze_ekf.py` |
| `src/fig6-3_false_success_traj.py` | 图6-3 | 实验数据 `2026-12-14/batch_scene/outputs/false_success_*_trajectory.csv` + `src/diffbot_nav/scenes/*/geometry.json` |

截图类图的抓取脚本（仿真侧，产出为 PNG，无矢量）：

| 脚本 | 产出 | 做法 |
|---|---|---|
| `src/tf_tree.sh` | 图2-2 | 启动 `localization.launch.py`（AMCL + `acceptance_15x12` 地图），等 AMCL 稳定后 `ros2 run tf2_tools view_frames`，再转 PNG |
| `src/carto_shot.sh` | 图3-3 | 启动 `mapping_cartographer.launch.py`，配合 `drive_route.py` 沿环路行驶，行驶中抓 RViz 两帧（去面板 / 整窗） |
| `src/drive_route.py` | 图3-3（行驶） | 按航点发 `/cmd_vel`，订阅 `/odometry/filtered` 判到位，`/scan` 前方 0.45 m 保护 |
| `src/shot_cam.sh` | 图3-5、图6-2 | 用 Gazebo 相机传感器按指定机位出图（验收场景 / 餐厅 / 酒店 / 教室），再拼三联 |

这三个 shell 脚本按原始实验机写法原样保留，内部 `source env.sh`、`prep_world.py`、`prep_cam.py`、
`save_frame.py`、`stop_all.sh`、`launch_gazebo.sh` 等辅助件留在实验目录 `2026-12-15/figs/work/`，
未入库；复现截图时需连同该目录一起使用，并改写脚本内的绝对路径。

两个样式模块按原始写法原样保留，互不合并：

- `src/_style.py`：示意图（图1-1 / 2-1 / 2-3）使用，字体读 `~/.cache/thesis_fonts` 下的思源黑体 SC；
- `src/figstyle.py`：数据图（图3-4 / 3-6 / 6-3）使用，首次运行时从系统 `/usr/share/fonts/opentype/noto/NotoSansCJK-*.ttc` 抽取 SC 字面到 `src/fonts/`。

字体文件（约 32 MB，由 `figstyle.py` 自动生成）与 `__pycache__/` 不入库。缺字体时先执行：

```bash
sudo apt install fonts-noto-cjk python3-fonttools
```

## 三、复现方式

```bash
cd docs/论文插图/src
python3 fig1-1_technical_route.py          # 示意图，输出到脚本同目录
python3 fig3-4_scene_maps.py               # 数据图
```

注意：三张数据图脚本中 `OUT`、`DATA` 等路径按原始实验机填写（`/home/hhf/bishe/...`），
复现时需按本机路径改写；它们只读仓库内 PGM 与 2026-12-14 的实验 CSV，不会修改仓库文件。

截图四张不在此目录内直接复现（依赖实验目录的仿真辅助件），入口为：

```bash
bash 2026-12-15/figs/work/tf_tree.sh      # 图2-2
bash 2026-12-15/figs/work/carto_shot.sh   # 图3-3（内部调 drive_route.py 行驶）
bash 2026-12-15/figs/work/shot_cam.sh acceptance "<机位>" 2026-12-15/figs/fig3-5_gazebo_acceptance
```

## 四、仍未入库的图

只剩实物照片：图3-1 整机、图3-2 雷达 / IMU 安装位置、图6-4 串口节点与接线，均待实车硬件到位后补入本目录。

图2-2 的 Graphviz 源文件 `fig2-2_tf_tree.gv`（`view_frames` 原始输出，898 B）留在实验目录
`2026-12-15/figs/` 下未入库；需要重排 TF 树样式时从那里取用。
