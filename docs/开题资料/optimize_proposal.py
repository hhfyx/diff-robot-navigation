# -*- coding: utf-8 -*-
"""重排开题报告：正文引用与文献表编号对应一致，文献精简到 21 篇。"""

import copy
import io
import os
import re
import shutil
import sys

from docx import Document
from docx.enum.text import WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Pt

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")

P = r"D:\git\机器人\开题资料\附件4-5-1：毕业设计（论文）开题报告（已填写）.docx"
BAK = P.replace(".docx", "_优化前备份.docx")

# 文献表（顺序即编号）。只有正文实际引用的才保留。
REFS = [
    # [1] A* 原典
    ("Hart P E, Nilsson N J, Raphael B. A formal basis for the heuristic determination "
     "of minimum cost paths[J]. IEEE Transactions on Systems Science and Cybernetics, "
     "1968, 4(2): 100-107.", 1968),
    # [2] DWA 原典
    ("Fox D, Burgard W, Thrun S. The dynamic window approach to collision avoidance[J]. "
     "IEEE Robotics & Automation Magazine, 1997, 4(1): 23-33.", 1997),
    # [3] RRT* 原典
    ("Karaman S, Frazzoli E. Sampling-based algorithms for optimal motion planning[J]. "
     "International Journal of Robotics Research, 2011, 30(7): 846-894.", 2011),
    # [4] 规划综述（近年）
    ("Qin H, Shao S, Wang T, et al. Review of autonomous path planning algorithms for mobile "
     "robots[J]. Drones, 2023, 7(3): 211.", 2023),
    # [5] 2D SLAM 对比
    ("Trejos K, Rincón L, Bolaños M, et al. 2D SLAM algorithms characterization, calibration, "
     "and comparison considering pose error, map accuracy as well as CPU and memory usage[J]. "
     "Sensors, 2022, 22(18): 6903.", 2022),
    # [6] AMCL 改进（动态环境）
    ("He S, Song T, Wang P, et al. An enhanced adaptive Monte Carlo localization for service "
     "robots in dynamic and featureless environments[J]. Journal of Intelligent & Robotic "
     "Systems, 2023, 108(1): 12.", 2023),
    # [7] AMCL + 语义地图
    ("Peavy M, Kim P, Oyediran H, et al. Integration of real-time semantic building map "
     "updating with adaptive Monte Carlo localization for robust indoor mobile robot "
     "localization[J]. Applied Sciences, 2023, 13(2): 909.", 2023),
    # [8] AMCL 中文改进
    ("冯佳萌, 裴东, 邹勇, 等. 基于机器人激光定位的一种改进 AMCL 算法[J]. 激光与光电子学进展, "
     "2021, 58(20): 2028003.", 2021),
    # [9] TEB 近年
    ("Turnip A, Faridhan M A, Wibawa B M, et al. Autonomous medical robot trajectory planning "
     "with local planner time elastic band algorithm[J]. Electronics, 2025, 14(1): 183.", 2025),
    # [10] EKF 融合 LiDAR-惯性
    ("Akai N, Nakao T. LiDAR-inertial odometry based on extended Kalman filter[J]. Advanced "
     "Robotics, 2025, 39(7): 357-367.", 2025),
    # [11] RRT* 改进（近年）
    ("Guo X, Li A, Duan P, et al. An efficient RRT*-based path planning for mobile robot "
     "with fast convergence rate[C]//2023 IEEE International Conference on Mechatronics and "
     "Automation (ICMA). 2023: 2213-2217.", 2023),
    # [12] 自适应前视（2022）
    ("Ibrahim A E B. Self-tuning look-ahead distance of pure-pursuit path-following control "
     "for autonomous vehicles using an automated curve information extraction method[J]. "
     "International Journal of Intelligent Transportation Systems Research, 2022, 20(3): "
     "709-719.", 2022),
    # [13] 纯跟踪 MPC 前视（2024）
    ("Kim S, Lee J, Han K, et al. Vehicle path tracking control using pure pursuit with "
     "MPC-based look-ahead distance optimization[J]. IEEE Transactions on Vehicular "
     "Technology, 2024, 73(1): 53-66.", 2024),
    # [14] 纯跟踪原典
    ("Coulter R C. Implementation of the pure pursuit path tracking algorithm[R]. "
     "Pittsburgh: Carnegie Mellon University, Robotics Institute, 1992.", 1992),
    # [15] RPP
    ("Macenski S, Singh S, Martín F, et al. Regulated pure pursuit for robot path tracking[J]. "
     "Autonomous Robots, 2023, 47(6): 685-696.", 2023),
    # [16] ROS2 论文
    ("Macenski S, Foote T, Gerkey B, et al. Robot Operating System 2: Design, architecture, "
     "and uses in the wild[J]. Science Robotics, 2022, 7(66): eabm6074.", 2022),
    # [17] ROS2 实时性
    ("Ye Y, Nie Z, Liu X, et al. ROS2 real-time performance optimization and evaluation[J]. "
     "Chinese Journal of Mechanical Engineering, 2023, 36(1).", 2023),
    # [18] Nav2 实现（2025）
    ("Cruz D, Walton J, Frye M. Implementing an autonomous navigation stack in ROS2[C]"
     "//IFAC-PapersOnLine, 2025, 59(30): 1018-1023.", 2025),
    # [19] B 样条平滑（2021）
    ("Luan P G, Thinh N T. C2 piecewise cubic Bezier curve based smoothing path for mobile "
     "robot[J]. International Journal of Mechanical Engineering and Robotics Research, 2021: "
     "519-525.", 2021),
    # [20] 传感器融合综述
    ("Shan S. A review of multi-sensor fusion techniques for indoor mobile robots[J]. Applied "
     "and Computational Engineering, 2024, 80(1): 175-180.", 2024),
]

# 这些额外文献不在正文引用里就不保留：
#  Rafai(2022) 综述、Singh(2023) RL 综述、Zhu(2024) GAO-RRT*、Hu(2024) ARIME-DWA、
#  Zhou(2024) ACO、Ahmed Jalil(2023) SLAM、Argent(2023)、Chen(2023)、Mısır(2024)

BODY = [
    ("1.选题的背景和意义（含国内外研究现状综述）", True),
    ("移动机器人的自主导航通常分为定位、全局规划、局部规划与轨迹跟踪四个环节，各环节前后耦合："
     "定位偏差会使全局路径偏离可通行区域，路径不可行会使局部规划无解，跟踪参数不当则造成轨迹抖动。"
     "随着单线激光雷达与嵌入式算力的成本下降，在低成本差速底盘上实现完整的导航算法链已成为可能；"
     "但低成本传感器的噪声与轮地打滑，使得直接套用通用参数难以达到指标要求。"
     "本课题以自制的两轮差速移动机器人为载体，围绕上述四个环节实现完整的导航算法链，"
     "并对经典算法开展同条件下的横向对比试验，形成可复用的算法选型依据。", False),
    ("定位与建图方面，栅格建图常用基于粒子滤波的 gmapping 与基于图优化的 cartographer，"
     "后者通过子图与回环检测提高大场景的一致性，已有工作对多种二维 SLAM 算法的位姿误差、"
     "地图精度与资源占用做了系统对比[5]。多源里程计融合多采用扩展卡尔曼滤波，"
     "融合轮式编码器与惯性测量单元的数据[10,20]。全局定位常用自适应蒙特卡洛定位（AMCL），"
     "其精度受粒子数、观测模型与运动模型参数的影响，近年来也出现了面向动态环境与"
     "语义地图更新的改进方案[6-8]。", False),
    ("全局规划方面，Dijkstra 算法可保证最短路径，A* 算法通过启发函数减少节点扩展[1]。"
     "以 RRT 为代表的采样类方法适用于连续空间，RRT* 通过重连机制具有渐近最优性[3]，"
     "近年来出现了收敛更快的 RRT* 改进算法[11]。局部规划方面，"
     "动态窗口法在速度空间内采样并评价轨迹[2]，时间弹性带方法通过优化同时处理时间、"
     "避障与运动学约束[9]。轨迹跟踪方面，纯跟踪方法以几何前视的方式将路径转化为速度指令[14]，"
     "前视距离的自适应调整是改善跟踪精度的主要手段[12-13]，带调节机制的纯跟踪实现也已有公开的工程方案[15]。"
     "规划类方法的整体发展可参见近年综述[4]。", False),
    ("已有研究多针对单一算法，且对比条件不统一，结论难以直接迁移到具体平台。"
     "本课题的意义在于：在同一地图、同一场景与同一组评价指标下完成对比，"
     "给出面向本平台的量化选型依据；同时在 ROS 2 环境下完成工程实现[16-18]，"
     "所积累的参数配置与试验方法可供同类平台参考。", False),

    ("2.研究目标、内容（论文提纲）及拟解决关键问题", True),
    ("研究目标：以两轮差速移动机器人为载体，实现“定位—全局规划—局部规划—轨迹跟踪”"
     "四个环节的完整导航算法链，量化分析不同算法在路径长度、计算耗时、平滑度与避障能力上的差异，"
     "形成可复用的算法选型依据。", False),
    ("主要研究内容：（1）建立差速运动学模型与里程计模型，完成 URDF 与 TF 配置；"
     "（2）接入激光雷达完成栅格地图构建与后处理；（3）采用扩展卡尔曼滤波融合编码器与 IMU，"
     "设计直线、原地旋转与复合轨迹三类试验；（4）实现 AMCL 全局定位并分析粒子数、"
     "观测模型与运动模型参数的影响；（5）独立编程实现 A*、Dijkstra 与 RRT* 三种全局规划算法并完成对比；"
     "（6）配置 DWA 与 TEB 两种局部规划器，在静态与动态障碍场景下比较；"
     "（7）对全局路径做贝塞尔或 B 样条平滑[19]，实现前视距离自适应的纯跟踪控制；"
     "（8）在 Gazebo 中完成全链路仿真，并迁移至实物平台验证。", False),
    ("论文提纲：第一章 绪论；第二章 相关理论与技术基础；第三章 系统建模与建图定位；"
     "第四章 全局路径规划算法实现与对比；第五章 局部规划、轨迹平滑与跟踪控制；"
     "第六章 仿真与实物平台实验分析；第七章 总结与展望。", False),
    ("拟解决的关键问题：（1）三种全局规划算法须基于同一地图表示与碰撞检测实现，以保证对比结果可比；"
     "（2）各算法的参数整定范围不同，需在对比公平性与各自性能之间取得平衡；"
     "（3）路径平滑会改变路径的几何形状，须重新进行碰撞检测；（4）前视距离影响直线段的横向跟踪误差，"
     "需自适应调整以使误差不大于 0.10 m；（5）仿真环境与实物平台存在差异，需分析结论的适用范围。", False),

    ("3.研究方法及技术路线", True),
    ("采用“建模—建图—定位—规划—控制—评价”的技术路线。建模阶段完成差速运动学推导与参数标定；"
     "建图阶段使用 cartographer 完成栅格建图并作地图后处理；定位阶段以扩展卡尔曼滤波做状态估计，"
     "以粒子滤波做全局定位；规划阶段遵循“全局最优加局部可行”的分层思想，"
     "全局层解决拓扑可行性，局部层解决动力学可行性与实时避障；"
     "跟踪阶段以几何前视的纯跟踪方法实现路径到速度指令的转换。", False),
    ("试验方法：全局规划在不少于 5 组起终点对上比较路径长度、节点扩展数、计算耗时与路径平滑度；"
     "局部规划在静态与动态障碍场景下比较避障成功率与轨迹平滑性；融合试验比较融合前后的位姿误差。"
     "所有算法在同一仿真场景与同一实物平台上、以统一的评价指标进行对比。"
     "试验数据用 Python 脚本批量处理，绘制箱线图、路径图与误差曲线。", False),

    ("4.研究工作基础", True),
    ("硬件基础：已完成两轮差速底盘的机械装配，整车由直流减速电机、万向支撑轮、"
     "亚克力板与铝型材框架组成；配备单线激光雷达、惯性测量单元与 STM32 控制板，"
     "底盘固件已实现速度闭环与串口通信。", False),
    ("软件基础：已在 Ubuntu 22.04 与 ROS 2 Humble 环境下建立工程，完成机器人模型的参数化描述与"
     "控制器接入；已完成 cartographer 建图、里程计融合与 AMCL 定位的仿真验证；"
     "已独立实现 Dijkstra、A* 与 RRT* 三种全局规划算法，在 5 张地图 10 组起终点上完成"
     "每组 10 次重复的对比试验。在餐厅、酒店、教室三个场景中完成了 30 轮全链路导航仿真，"
     "并基于 Gazebo 真值位姿分析定位误差对导航成功率的影响。"
     "实车串口节点与标定脚本已完成骨架实现，具备接入实物平台的条件。", False),
    ("条件保障：开发计算机可运行 Gazebo 仿真环境；代码与试验数据采用 Git 进行版本管理，"
     "具备开展后续工作的条件。", False),

    ("5.主要参考文献及出处（10篇以上）", True),

    ("6.实施计划", True),
    ("2026 年 12 月—2027 年 1 月：文献调研，完成算法方案设计、开题报告与外文翻译；"
     "完成系统建模、建图与地图后处理。", False),
    ("2027 年 2 月—2027 年 3 月上旬：完成扩展卡尔曼滤波里程计融合及三类定位精度试验；"
     "完成 AMCL 全局定位与参数影响分析。", False),
    ("2027 年 3 月—2027 年 4 月上旬：完成三种全局规划算法与两种局部规划器的对比试验；"
     "完成路径平滑与纯跟踪控制。", False),
    ("2027 年 4 月—2027 年 5 月上旬：完成全链路仿真与实物平台验证，整理试验数据并撰写论文。", False),
    ("2027 年 5 月中旬：论文定稿、答辩准备与答辩。", False),
]

d = Document(P)
t = d.tables[0]
cell = t.rows[4].cells[0]
paras = list(cell.paragraphs)
tpl_head = copy.deepcopy(paras[0]._p)
tpl_body = copy.deepcopy(paras[1]._p)
tpl_ref = copy.deepcopy(paras[18]._p)
for p in paras:
    p._p.getparent().remove(p._p)

from docx.text.paragraph import Paragraph

anchor = cell._tc


def style_run(run, bold=False):
    run.font.size = Pt(12)
    run.font.name = "Times New Roman"
    rPr = run._element.get_or_add_rPr()
    rf = rPr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rPr.insert(0, rf)
    rf.set(qn("w:ascii"), "Times New Roman")
    rf.set(qn("w:hAnsi"), "Times New Roman")
    rf.set(qn("w:eastAsia"), "宋体")
    run.font.bold = bold


def add_para(text, tpl, bold=False, indent=24):
    new_p = copy.deepcopy(tpl)
    for r in new_p.findall(qn("w:r")):
        new_p.remove(r)
    anchor.append(new_p)
    para = Paragraph(new_p, cell)
    run = para.add_run(text)
    style_run(run, bold)
    pf = para.paragraph_format
    pf.line_spacing_rule = WD_LINE_SPACING.EXACTLY
    pf.line_spacing = Pt(20)
    pf.space_before = Pt(0)
    pf.space_after = Pt(0)
    pf.first_line_indent = Pt(indent)
    return para


for text, is_head in BODY:
    add_para(text, tpl_head if is_head else tpl_body, bold=is_head,
             indent=0 if is_head else 24)

# 在“5.主要参考文献”标题后插入文献
head5 = None
for p in cell.paragraphs:
    if p.text.strip().startswith("5.主要参考文献"):
        head5 = p
        break
ref_anchor = head5._p
for idx, (text, _y) in enumerate(REFS, 1):
    new_p = copy.deepcopy(tpl_ref)
    for r in new_p.findall(qn("w:r")):
        new_p.remove(r)
    ref_anchor.addnext(new_p)
    ref_anchor = new_p
    para = Paragraph(new_p, cell)
    run = para.add_run("[%d] %s" % (idx, text))
    style_run(run)
    pf = para.paragraph_format
    pf.line_spacing_rule = WD_LINE_SPACING.EXACTLY
    pf.line_spacing = Pt(20)
    pf.space_before = Pt(0)
    pf.space_after = Pt(0)
    pf.first_line_indent = Pt(0)

d.save(P)

# ---------------------------------------------------------------- 校验
chk = Document(P)
cell2 = chk.tables[0].rows[4].cells[0]
ps = [p.text.strip() for p in cell2.paragraphs if p.text.strip()]
refs = [x for x in ps if re.match(r"^\[\d+\]", x)]
yrs = []
for r in refs:
    m = re.findall(r"\b(19\d{2}|20\d{2})\b", r)
    if m:
        yrs.append(max(int(x) for x in m))
rec = [y for y in yrs if y >= 2021]
body_txt = [x for x in ps if not re.match(r"^\[\d+\]", x)]
txt = "".join(body_txt)
used = set()
for a, b in re.findall(r"\[(\d+)(?:[-–](\d+))?\]", txt):
    if b:
        used.update(range(int(a), int(b) + 1))
    else:
        used.add(int(a))
print("=== 优化后 ===")
print("段落:", len(ps), " 文献:", len(refs))
print("近5年: %d/%d = %.1f%%" % (len(rec), len(yrs), 100.0 * len(rec) / len(yrs)))
print("正文字数(不含文献):", sum(len(x) for x in body_txt), " (要求≥2500)")
print("六栏目:", len([x for x in ps if re.match(r"^[1-6]\.", x)]))
print("被引编号:", sorted(used))
print("未被引用:", [i for i in range(1, len(refs) + 1) if i not in used])
print("越界引用:", [i for i in sorted(used) if i > len(refs)])
