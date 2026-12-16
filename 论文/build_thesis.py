# -*- coding: utf-8 -*-
"""按学校《2027届本科毕业设计（论文）工作指南》格式规范生成论文初稿。

结构：封面 → 原创性声明与授权书 → 中文摘要（罗马页码）→ Abstract → 目录
     → 第一章…第六章 → 结论（不加章号）→ 参考文献 → 致谢
格式：一级标题三号宋体加粗居中；二级小三号；三级四号；正文小四宋体固定行距20磅首行缩进2字符；
      图题图下、表题表上，五号宋体；页眉奇偶不同；正文页码阿拉伯数字连续编码。
"""

import copy
import importlib.util
import io
import os
import sys

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

BASE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(BASE, "毕业论文_初稿_基于两轮差速移动机器人的定位导航与路径规划系统设计与实现.docx")
FIG_DIR = os.path.join(BASE, "figs")
FIG_USER_DIR = os.path.join(BASE, "figs_user")  # 仓库内图统一放在 figs/

TITLE = "基于两轮差速移动机器人的定位导航与路径规划系统设计与实现"
TITLE_EN = ("Design and Implementation of a Localization, Navigation and Path Planning "
            "System for a Two-Wheeled Differential Drive Mobile Robot")

# ------------------------------------------------------------ 读取内容块
def load_blocks(name):
    path = os.path.join(BASE, name)
    spec = importlib.util.spec_from_file_location(name[:-3], path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.BLOCKS


CH1_2 = load_blocks("thesis_ch1_2.py")
CH3_4 = load_blocks("thesis_ch3_4.py")
CH5_6 = load_blocks("thesis_ch5_6.py")

BODY = CH1_2 + CH3_4 + CH5_6

CONCLUSION = [
    ("h1", "结  论"),
    ("p", "本文以自制两轮差速移动机器人为载体，围绕“定位—全局规划—局部规划—轨迹跟踪”四个环节，"
          "在 Ubuntu 22.04 与 ROS 2 Humble 环境下实现了完整的自主导航算法链，并开展了同条件下的横向对比试验。"
          "主要工作与结论如下："),
    ("p", "（1）完成了系统建模、建图与定位。建立了差速运动学模型与坐标变换关系，完成 URDF 与 TF 树配置；"
          "在四个场景中构建了栅格地图，可达区域覆盖率在 0.97 以上、假障碍为 0；配置了基于扩展卡尔曼滤波的"
          "多源里程计融合；并通过 40 轮对照实验分析了 AMCL 参数影响，发现将 EKF 打滑标定的噪声参数直接用于"
          "AMCL 会显著恶化动态场景中的定位性能（真值成功率 9/10、8/10 降至 6/10、6/10），"
          "说明 AMCL 的运动噪声参数必须结合场景单独整定。"),
    ("p", "（2）独立实现了 Dijkstra、A* 与 RRT* 三种全局路径规划算法，在 5 张地图 10 组起终点上各重复 10 次"
          "共完成 300 次规划。A* 与 Dijkstra 路径长度逐次一致、成功率为 100%，A* 的节点扩展数减少约 85.5%、"
          "耗时约为 Dijkstra 的 1/5.3；RRT* 成功率为 99.0%，路径长度与形态稳定性相对较弱。"),
    ("p", "（3）完成了局部规划、路径平滑与跟踪控制。DWA 经终点闩锁与反向恢复改进后静态场景 10 轮全部成功；"
          "TEB 具备原生终点朝向能力，加速度与加加速度指标优于 DWA。三次贝塞尔与三次 B 样的可行率分别为"
          " 17/30 与 22/30，后者满足 C2 连续。纯跟踪控制器在自适应前视下跟踪 B 样条路径时，"
          "直线段横向误差不大于 0.10 m 的达标率为 100.0%。"),
    ("p", "（4）完成了三场景全链路仿真与实车接入准备。三个场景共 30 轮导航的真值成功率为 25/30，"
          "而导航器自报成功率为 28/30，其中 3 次为假成功且全部对应 AMCL 中途漂移；"
          "5 次失败全部伴随 AMCL 偏差超过 0.5 m，无漂移轮次全部成功，表明定位健康度是当前导航成败的关键。"
          "实车接入方面完成了七项无硬件验证并全部通过。"),
    ("p", "本文工作仍存在以下不足：受实车硬件与时间限制，EKF 三类对比试验、AMCL 粒子数与观测模型的"
          "系统参数分析、gmapping 与 cartographer 的建图对比以及实车三场景验证尚未完成；"
          "AMCL 长距离对照实验的样本量为每组 10 轮，统计检验未达显著，相关结论的适用性有待更大样本验证；"
          "仿真与实物平台之间在传感器噪声、轮地打滑等方面存在差异，结论向实物平台的迁移仍需进一步检验。"
          "后续将围绕上述不足继续开展实验与改进。"),
]

REFS = [
    "Qin H, Shao S, Wang T, et al. Review of autonomous path planning algorithms for mobile robots[J]. Drones, 2023, 7(3): 211.",
    "Rafai A N A, Adzhar N, Jaini N I. A review on path planning and obstacle avoidance algorithms for autonomous mobile robots[J]. Journal of Robotics, 2022, 2022: 2538220.",
    "Thrun S, Burgard W, Fox D. Probabilistic Robotics[M]. Cambridge, MA: MIT Press, 2005.",
    "Grisetti G, Stachniss C, Burgard W. Improved techniques for grid mapping with Rao-Blackwellized particle filters[J]. IEEE Transactions on Robotics, 2007, 23(1): 34-46.",
    "Hess W, Kohler D, Rapp H, et al. Real-time loop closure in 2D LIDAR SLAM[C]//2016 IEEE International Conference on Robotics and Automation (ICRA). 2016: 1271-1278.",
    "Trejos K, Rincón L, Bolaños M, et al. 2D SLAM algorithms characterization, calibration, and comparison considering pose error, map accuracy as well as CPU and memory usage[J]. Sensors, 2022, 22(18): 6903.",
    "冯佳萌, 裴东, 邹勇, 等. 基于机器人激光定位的一种改进 AMCL 算法[J]. 激光与光电子学进展, 2021, 58(20): 2028003.",
    "He S, Song T, Wang P, et al. An enhanced adaptive Monte Carlo localization for service robots in dynamic and featureless environments[J]. Journal of Intelligent & Robotic Systems, 2023, 108(1): 12.",
    "Peavy M, Kim P, Oyediran H, et al. Integration of real-time semantic building map updating with adaptive Monte Carlo localization for robust indoor mobile robot localization[J]. Applied Sciences, 2023, 13(2): 909.",
    "Akai N, Nakao T. LiDAR-inertial odometry based on extended Kalman filter[J]. Advanced Robotics, 2025, 39(7): 357-367.",
    "Shan S. A review of multi-sensor fusion techniques for indoor mobile robots[J]. Applied and Computational Engineering, 2024, 80(1): 175-180.",
    "LaValle S M. Planning Algorithms[M]. Cambridge: Cambridge University Press, 2006.",
    "Hart P E, Nilsson N J, Raphael B. A formal basis for the heuristic determination of minimum cost paths[J]. IEEE Transactions on Systems Science and Cybernetics, 1968, 4(2): 100-107.",
    "Karaman S, Frazzoli E. Sampling-based algorithms for optimal motion planning[J]. International Journal of Robotics Research, 2011, 30(7): 846-894.",
    "Guo X, Li A, Duan P, et al. An efficient RRT*-based path planning for mobile robot with fast convergence rate[C]//2023 IEEE International Conference on Mechatronics and Automation (ICMA). 2023: 2213-2217.",
    "Fox D, Burgard W, Thrun S. The dynamic window approach to collision avoidance[J]. IEEE Robotics & Automation Magazine, 1997, 4(1): 23-33.",
    "Rösmann C, Feiten W, Wösch T, et al. Efficient trajectory optimization using a sparse model[C]//European Conference on Mobile Robots (ECMR). 2013: 138-143.",
    "Turnip A, Faridhan M A, Wibawa B M, et al. Autonomous medical robot trajectory planning with local planner time elastic band algorithm[J]. Electronics, 2025, 14(1): 183.",
    "Coulter R C. Implementation of the pure pursuit path tracking algorithm[R]. Pittsburgh: Carnegie Mellon University, Robotics Institute, 1992.",
    "Ibrahim A E B. Self-tuning look-ahead distance of pure-pursuit path-following control for autonomous vehicles using an automated curve information extraction method[J]. International Journal of Intelligent Transportation Systems Research, 2022, 20(3): 709-719.",
    "Kim S, Lee J, Han K, et al. Vehicle path tracking control using pure pursuit with MPC-based look-ahead distance optimization[J]. IEEE Transactions on Vehicular Technology, 2024, 73(1): 53-66.",
    "Macenski S, Singh S, Martín F, et al. Regulated pure pursuit for robot path tracking[J]. Autonomous Robots, 2023, 47(6): 685-696.",
    "Luan P G, Thinh N T. C2 piecewise cubic Bezier curve based smoothing path for mobile robot[J]. International Journal of Mechanical Engineering and Robotics Research, 2021: 519-525.",
    "Macenski S, Martín F, White R, et al. The Marathon 2: A navigation system[C]//2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS). 2020: 2718-2725.",
    "Macenski S, Foote T, Gerkey B, et al. Robot Operating System 2: Design, architecture, and uses in the wild[J]. Science Robotics, 2022, 7(66): eabm6074.",
    "Ye Y, Nie Z, Liu X, et al. ROS2 real-time performance optimization and evaluation[J]. Chinese Journal of Mechanical Engineering, 2023, 36(1).",
    "Cruz D, Walton J, Frye M. Implementing an autonomous navigation stack in ROS2[C]//IFAC-PapersOnLine, 2025, 59(30): 1018-1023.",
]

ABSTRACT_CN = (
    "针对低成本两轮差速移动机器人的自主导航问题，本文在 Ubuntu 22.04 与 ROS 2 Humble 环境下，"
    "围绕定位、全局规划、局部规划与轨迹跟踪四个环节，实现了一套完整的自主导航算法链，"
    "并开展了同条件下的横向对比试验。首先建立差速运动学与坐标变换模型，完成 URDF 与 TF 配置，"
    "在四个场景中构建栅格地图，配置基于扩展卡尔曼滤波的多源里程计融合，"
    "并通过 40 轮对照实验分析 AMCL 激光模型与运动噪声参数的影响。其次，自主实现 Dijkstra、A* 与 RRT* "
    "三种全局规划算法，在 5 张地图 10 组起终点上共完成 300 次规划，从路径长度、节点扩展数、"
    "计算耗时与平滑度四方面进行对比；AV 节点扩展数比 Dijkstra 减少约 85.5%，耗时约为其 1/5.3。"
    "再次，配置 DWA 与 TEB 两种局部规划器并进行静态与动态障碍对比，采用终点闩锁与反向恢复机制"
    "改进 DWA；实现三次贝塞尔与三次 B 条样平滑以及前视距离自适应的纯跟踪控制器，"
    "离线评估中跟踪 B 样条路径时直线段横向误差不大于 0.10 m 的达标率为 100.0%。"
    "最后，在 Gazebo 中完成三个场景共 30 轮全链路导航实验，真值成功率为 25/30，"
    "导航器自报成功率为 28/30，5 次失败全部伴随 AMCL 中途漂移；"
    "并通过七项无硬件验证完成了实车接入准备。"
)
ABSTRACT_CN = ABSTRACT_CN.replace("AV 节点", "A* 的节点").replace("B 条样", "B 样条")

KEYWORDS_CN = "两轮差速移动机器人；路径规划；A* 算法；纯跟踪；ROS 2"

ABSTRACT_EN = (
    "Aiming at the autonomous navigation problem of low-cost two-wheeled differential drive mobile robots, "
    "this thesis implements a complete navigation algorithm chain covering localization, global planning, "
    "local planning and trajectory tracking under Ubuntu 22.04 and ROS 2 Humble, and carries out comparative "
    "experiments under identical conditions. First, the differential kinematic model and coordinate "
    "transformations are established, the URDF and TF tree are configured, occupancy grid maps are built "
    "for four scenarios, multi-source odometry fusion based on the extended Kalman filter is configured, "
    "and the influence of AMCL laser models and motion noise parameters is analysed through 40 trials. "
    "Second, three global planners, namely Dijkstra, A* and RRT*, are implemented independently and evaluated "
    "on 10 start-goal pairs over 5 maps with 300 runs in total; the node expansions of A* are reduced by "
    "about 85.5% compared with Dijkstra, while the computation time is about 1/5.3 of that of Dijkstra. "
    "Third, the DWA and TEB local planners are configured and compared under static and dynamic obstacles, "
    "and the DWA is improved with a goal-latching and reverse-recovery mechanism. Cubic Bezier and cubic "
    "B-spline smoothing along with an adaptive look-ahead pure pursuit controller are implemented; in the "
    "offline evaluation the rate of straight-segment lateral errors not exceeding 0.10 m reaches 100.0% "
    "when tracking the B-spline path. Finally, 30 full-chain navigation trials over three scenarios are "
    "conducted in Gazebo, giving a ground-truth success rate of 25/30 and a navigator-reported success rate "
    "of 28/30; all five failures are accompanied by AMCL drift. Preparations for the real robot are "
    "completed through seven hardware-free verifications."
)
KEYWORDS_EN = "Two-wheeled differential drive mobile robot; Path planning; A* algorithm; Pure pursuit; ROS 2"


# ------------------------------------------------------------ 样式与工具
def set_run_font(run, size=None, bold=None, cn_font="宋体", en_font="Times New Roman",
                 color=None):
    run.font.name = en_font
    rPr = run._element.get_or_add_rPr()
    rf = rPr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rPr.insert(0, rf)
    rf.set(qn("w:ascii"), en_font)
    rf.set(qn("w:hAnsi"), en_font)
    rf.set(qn("w:eastAsia"), cn_font)
    rf.set(qn("w:cs"), en_font)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.font.bold = bold
    if color is not None:
        run.font.color.rgb = color


def fmt_para(p, line_pt=20.0, before=0.0, after=0.0, first_indent=0.0,
             align=None):
    pf = p.paragraph_format
    pf.line_spacing_rule = WD_LINE_SPACING.EXACTLY
    pf.line_spacing = Pt(line_pt)
    pf.space_before = Pt(before)
    pf.space_after = Pt(after)
    pf.first_line_indent = Pt(first_indent)
    if align is not None:
        p.alignment = align


doc = Document()

# 页面设置：A4，上下 2.54cm，左右 2.2cm
sec0 = doc.sections[0]
sec0.page_width = Cm(21.0)
sec0.page_height = Cm(29.7)
sec0.top_margin = Cm(2.54)
sec0.bottom_margin = Cm(2.54)
sec0.left_margin = Cm(2.2)
sec0.right_margin = Cm(2.2)
sec0.header_distance = Cm(1.5)
sec0.footer_distance = Cm(1.5)

# 默认样式
normal = doc.styles["Normal"]
normal.font.name = "Times New Roman"
normal.font.size = Pt(12)
normal._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")


# ------------------------------------------------------------ 页码 / 页眉工具
def add_page_field(par):
    """在段落中插入 PAGE 域。"""
    r = par.add_run()
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = " PAGE "
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    t = OxmlElement("w:t")
    t.text = "1"
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    r._r.append(fld_begin)
    r._r.append(instr)
    r._r.append(fld_sep)
    r._r.append(t)
    r._r.append(fld_end)
    return r


def set_page_number_format(section, fmt=None, start=None):
    sectPr = section._sectPr
    pg = sectPr.find(qn("w:pgNumType"))
    if pg is None:
        pg = OxmlElement("w:pgNumType")
        sectPr.append(pg)
    if fmt:
        pg.set(qn("w:fmt"), fmt)
    if start is not None:
        pg.set(qn("w:start"), str(start))


def clear_hf(section):
    section.header.is_linked_to_previous = False
    section.even_page_header.is_linked_to_previous = False
    section.footer.is_linked_to_previous = False
    section.even_page_footer.is_linked_to_previous = False


def header_bottom_border(par):
    pPr = par._p.get_or_add_pPr()
    pbdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    bottom.set(qn("w:val"), "single")
    bottom.set(qn("w:sz"), "12")   # 1.5 磅 = 12/8
    bottom.set(qn("w:space"), "1")
    bottom.set(qn("w:color"), "000000")
    pbdr.append(bottom)
    pPr.append(pbdr)


def setup_section_headers(section, odd_text=None, even_text=None,
                          page_fmt=None, page_start=None, page_number=True,
                          header=True, footer=True):
    """配置节的页眉页脚。odd_text 为奇数页页眉，even_text 为偶数页页眉。"""
    clear_hf(section)
    if page_fmt or page_start is not None:
        set_page_number_format(section, page_fmt, page_start)

    if header and odd_text is not None:
        h = section.header
        p = h.paragraphs[0]
        p.text = ""
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = p.add_run(odd_text)
        set_run_font(r, size=9, cn_font="宋体")
        fmt_para(p, line_pt=12, before=0, after=0)
        header_bottom_border(p)

        eh = section.even_page_header
        ep = eh.paragraphs[0]
        ep.text = ""
        ep.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r2 = ep.add_run(even_text if even_text else "")
        set_run_font(r2, size=9, cn_font="宋体")
        fmt_para(ep, line_pt=12, before=0, after=0)
        if even_text:
            header_bottom_border(ep)

    if footer:
        f = section.footer
        fp = f.paragraphs[0]
        fp.text = ""
        fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        if page_number:
            r = add_page_field(fp)
            set_run_font(r, size=9, cn_font="宋体")
        fmt_para(fp, line_pt=12, before=0, after=0)
        ef = section.even_page_footer
        efp = ef.paragraphs[0]
        efp.text = ""
        efp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        if page_number:
            r = add_page_field(efp)
            set_run_font(r, size=9, cn_font="宋体")
        fmt_para(efp, line_pt=12, before=0, after=0)


# 开启奇偶页不同页眉
settings = doc.settings.element
even_odd = settings.find(qn("w:evenAndOddHeaders"))
if even_odd is None:
    even_odd = OxmlElement("w:evenAndOddHeaders")
    settings.append(even_odd)


# ------------------------------------------------------------ 封面（第 1 节，无页码）
def blank_line(sec_doc, n=1, size=12):
    for _ in range(n):
        p = sec_doc.add_paragraph()
        fmt_para(p, line_pt=size * 1.5)
        r = p.add_run("")
        set_run_font(r, size=size)


p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("广州城市理工学院")
set_run_font(r, size=22, bold=True, cn_font="黑体")
fmt_para(p, line_pt=30, before=24, after=6)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("本科毕业设计（论文）")
set_run_font(r, size=22, bold=True, cn_font="黑体")
fmt_para(p, line_pt=30, before=6, after=24)

blank_line(doc, 2)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("题    目")
set_run_font(r, size=15, bold=True)
fmt_para(p, line_pt=24, before=6, after=6)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run(TITLE)
set_run_font(r, size=22, bold=True, cn_font="黑体")
fmt_para(p, line_pt=32, before=6, after=24)

blank_line(doc, 2)

cover_items = [
    ("学    院", "机器人工程学院"),
    ("专业班级", "人工智能（无人系统机器人）2 班"),
    ("学生姓名", "黄浩锋"),
    ("学生学号", "202310179022"),
    ("指导教师", "邓达强"),
    ("提交日期", "2027 年 5 月"),
]
for k, v in cover_items:
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run("%s    %s" % (k, v))
    set_run_font(r, size=15, bold=True)
    fmt_para(p, line_pt=28, before=2, after=2)

blank_line(doc, 2)
p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("2027 年 5 月")
set_run_font(r, size=15, bold=True)
fmt_para(p, line_pt=24, before=12)

setup_section_headers(sec0, page_number=False, header=False, footer=False)

# ------------------------------------------------------------ 第 2 节：原创性声明（无页码）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("广州城市理工学院")
set_run_font(r, size=14, bold=True)
fmt_para(p, line_pt=24, before=12, after=4)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("学位论文原创性声明")
set_run_font(r, size=16, bold=True)
fmt_para(p, line_pt=28, before=6, after=12)

stmt1 = ("本人郑重声明：所呈交的学位论文，是本人在导师的指导下，独立进行研究工作所取得的成果。"
         "除文中已经注明引用的内容外，本论文不含任何其他个人或集体已经发表或撰写过的作品成果。"
         "对本文的研究做出重要贡献的个人和集体，均已在文中以明确方式标明。"
         "本人完全意识到本声明的法律结果由本人承担。")
p = doc.add_paragraph()
r = p.add_run(stmt1)
set_run_font(r, size=12)
fmt_para(p, line_pt=20, before=6, after=6, first_indent=24)

p = doc.add_paragraph()
r = p.add_run("学位论文作者签名：                    日期：        年    月    日")
set_run_font(r, size=12)
fmt_para(p, line_pt=20, before=24, after=12)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("学位论文版权使用授权书")
set_run_font(r, size=16, bold=True)
fmt_para(p, line_pt=28, before=18, after=12)

stmt2 = ("本人完全了解广州城市理工学院关于收集、保存、使用学位论文的规定，即：按照有关要求提交"
         "学位论文的印刷本和电子版本；广州城市理工学院图书馆有权保存学位论文的印刷本和电子版，"
         "并提供目录检索与阅览服务；可以采用复印、数字化或其它复制手段保存论文；"
         "在不以赢利为目的的前提下，可以公布论文的部分或全部内容。")
p = doc.add_paragraph()
r = p.add_run(stmt2)
set_run_font(r, size=12)
fmt_para(p, line_pt=20, before=6, after=6, first_indent=24)

for line in ("学位论文作者签名：                    日期：        年    月    日",
             "指导教师签名：                        日期：        年    月    日",
             "作者联系电话：                        电子邮箱："):
    p = doc.add_paragraph()
    r = p.add_run(line)
    set_run_font(r, size=12)
    fmt_para(p, line_pt=20, before=10, after=4)

setup_section_headers(sec, page_number=False, header=False, footer=False)

# ------------------------------------------------------------ 第 3 节：中文摘要（罗马页码 I）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("摘  要")
set_run_font(r, size=16, bold=True, cn_font="黑体")
fmt_para(p, line_pt=28, before=0, after=12)

p = doc.add_paragraph()
r = p.add_run(ABSTRACT_CN)
set_run_font(r, size=12)
fmt_para(p, line_pt=20, before=0, after=0, first_indent=24)

p = doc.add_paragraph()
r = p.add_run("关键词：")
set_run_font(r, size=12, bold=True, cn_font="黑体")
fmt_para(p, line_pt=20, before=20, after=0, first_indent=0)
r2 = p.add_run(KEYWORDS_CN)
set_run_font(r2, size=12)

setup_section_headers(sec, page_fmt="upperRoman", page_start=1, page_number=True,
                      header=False, footer=True)
# 摘要节不设页眉（页眉从正文开始）
sec.header.is_linked_to_previous = False
sec.even_page_header.is_linked_to_previous = False

# ------------------------------------------------------------ 第 4 节：英文摘要（罗马页码 II）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("Abstract")
set_run_font(r, size=16, bold=True)
fmt_para(p, line_pt=28, before=0, after=12)

p = doc.add_paragraph()
r = p.add_run(ABSTRACT_EN)
set_run_font(r, size=12)
fmt_para(p, line_pt=20, before=0, after=0, first_indent=24)

p = doc.add_paragraph()
r = p.add_run("Key words: ")
set_run_font(r, size=12, bold=True)
fmt_para(p, line_pt=20, before=20, after=0, first_indent=0)
r2 = p.add_run(KEYWORDS_EN)
set_run_font(r2, size=12)

setup_section_headers(sec, page_fmt="upperRoman", page_start=None, page_number=True,
                      header=False, footer=True)

# ------------------------------------------------------------ 第 5 节：目录（继续罗马页码）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("目  录")
set_run_font(r, size=15, bold=True)
fmt_para(p, line_pt=28, before=0, after=12)

# TOC 域
p = doc.add_paragraph()
fmt_para(p, line_pt=20, before=0, after=0, first_indent=0)
r = p.add_run()
fld_begin = OxmlElement("w:fldChar"); fld_begin.set(qn("w:fldCharType"), "begin")
instr = OxmlElement("w:instrText"); instr.set(qn("xml:space"), "preserve")
instr.text = ' TOC \\o "1-2" \\h \\z \\u '
fld_sep = OxmlElement("w:fldChar"); fld_sep.set(qn("w:fldCharType"), "separate")
t = OxmlElement("w:t"); t.text = "（打开文档后在目录上右键“更新域”生成目录）"
fld_end = OxmlElement("w:fldChar"); fld_end.set(qn("w:fldCharType"), "end")
r._r.append(fld_begin); r._r.append(instr); r._r.append(fld_sep)
r._r.append(t); r._r.append(fld_end)
set_run_font(r, size=12)

setup_section_headers(sec, page_fmt="upperRoman", page_number=True,
                      header=False, footer=True)

# ------------------------------------------------------------ 正文辅助函数
def add_heading1(text):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(text)
    set_run_font(r, size=16, bold=True, cn_font="宋体")
    fmt_para(p, line_pt=28, before=14, after=14)
    # 设置大纲级别，便于 TOC 收录
    pPr = p._p.get_or_add_pPr()
    ol = OxmlElement("w:outlineLvl"); ol.set(qn("w:val"), "0"); pPr.append(ol)
    # 书签/标题结构：使用 Heading 1 的段落以便 TOC（上面 outlineLvl 已足够）
    return p


def add_heading2(text):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    r = p.add_run(text)
    set_run_font(r, size=15, bold=True, cn_font="宋体")
    fmt_para(p, line_pt=26, before=12, after=12)
    pPr = p._p.get_or_add_pPr()
    ol = OxmlElement("w:outlineLvl"); ol.set(qn("w:val"), "1"); pPr.append(ol)
    return p


def add_heading3(text):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    r = p.add_run(text)
    set_run_font(r, size=14, bold=True, cn_font="宋体")
    fmt_para(p, line_pt=22, before=6, after=0)
    pPr = p._p.get_or_add_pPr()
    ol = OxmlElement("w:outlineLvl"); ol.set(qn("w:val"), "2"); pPr.append(ol)
    return p


def add_body(text):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    r = p.add_run(text)
    set_run_font(r, size=12)
    fmt_para(p, line_pt=20, before=0, after=0, first_indent=24)
    return p


def add_formula(text, number):
    """公式居中，编号右对齐（用制表位近似）。"""
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(text)
    set_run_font(r, size=12)
    fmt_para(p, line_pt=20, before=3, after=3, first_indent=0)
    r2 = p.add_run("        " + number)
    set_run_font(r2, size=12)
    return p


def add_figure(filename, caption, width_cm=13.5):
    path = os.path.join(FIG_USER_DIR, filename)
    if not os.path.exists(path):
        path = os.path.join(FIG_DIR, filename)
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fmt_para(p, line_pt=14, before=6, after=2, first_indent=0)
    if os.path.exists(path):
        run = p.add_run()
        run.add_picture(path, width=Cm(width_cm))
    else:
        run = p.add_run("（图片缺失：%s）" % filename)
        set_run_font(run, size=10)
    pc = doc.add_paragraph()
    pc.alignment = WD_ALIGN_PARAGRAPH.CENTER
    rc = pc.add_run(caption)
    set_run_font(rc, size=10.5)
    fmt_para(pc, line_pt=16, before=0, after=8, first_indent=0)
    return p


def set_cell_border(cell, **kwargs):
    tcPr = cell._tc.get_or_add_tcPr()
    tcBorders = tcPr.find(qn("w:tcBorders"))
    if tcBorders is None:
        tcBorders = OxmlElement("w:tcBorders")
        tcPr.append(tcBorders)
    for edge in ("top", "bottom", "left", "right", "insideH", "insideV"):
        if edge in kwargs:
            spec = kwargs[edge]
            el = OxmlElement("w:" + edge)
            for k, v in spec.items():
                el.set(qn("w:" + k), str(v))
            tcBorders.append(el)


def add_table(caption, header, rows, widths=None):
    pc = doc.add_paragraph()
    pc.alignment = WD_ALIGN_PARAGRAPH.CENTER
    rc = pc.add_run(caption)
    set_run_font(rc, size=10.5, bold=False)
    fmt_para(pc, line_pt=16, before=6, after=2, first_indent=0)

    all_rows = [header] + rows
    ncol = len(header)
    tbl = doc.add_table(rows=len(all_rows), cols=ncol)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl.autofit = True

    for ri, row in enumerate(all_rows):
        for ci, val in enumerate(row):
            cell = tbl.cell(ri, ci)
            cell.text = ""
            para = cell.paragraphs[0]
            para.alignment = WD_ALIGN_PARAGRAPH.CENTER
            r = para.add_run(str(val))
            set_run_font(r, size=10.5, bold=(ri == 0))
            fmt_para(para, line_pt=14, before=1, after=1, first_indent=0)
            # 三线表：上下为粗线，表头下为细线，无竖线
            borders = {}
            if ri == 0:
                borders["top"] = {"val": "single", "sz": 12, "space": 0, "color": "000000"}
                borders["bottom"] = {"val": "single", "sz": 6, "space": 0, "color": "000000"}
            if ri == len(all_rows) - 1:
                borders["bottom"] = {"val": "single", "sz": 12, "space": 0, "color": "000000"}
            set_cell_border(cell, **borders)
    return tbl


# ------------------------------------------------------------ 写入正文：每个一级标题开启一个节
chapter_titles = []
for blk in BODY:
    if blk[0] == "h1":
        chapter_titles.append(blk[1])

# 记录每个一级标题对应的起始块索引
body_blocks = [(i, b) for i, b in enumerate(BODY)]

current_section = None
first_chapter_started = False

for i, blk in body_blocks:
    kind = blk[0]
    if kind == "h1":
        # 新的一章：开新节（下一页起）
        if not first_chapter_started:
            # 第 6 节：第一章
            sec = doc.add_section(WD_SECTION.NEW_PAGE)
            sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
            sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)
            setup_section_headers(sec, odd_text=blk[1].replace("  ", "  "),
                                  even_text="本科毕业设计（论文）",
                                  page_fmt="decimal", page_start=1,
                                  page_number=True, header=True, footer=True)
            first_chapter_started = True
        else:
            sec = doc.add_section(WD_SECTION.NEW_PAGE)
            sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
            sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)
            setup_section_headers(sec, odd_text=blk[1],
                                  even_text="本科毕业设计（论文）",
                                  page_fmt="decimal", page_start=None,
                                  page_number=True, header=True, footer=True)
        current_section = sec
        add_heading1(blk[1])
    elif kind == "h2":
        add_heading2(blk[1])
    elif kind == "h3":
        add_heading3(blk[1])
    elif kind == "p":
        add_body(blk[1])
    elif kind == "f":
        add_formula(blk[1], blk[2])
    elif kind == "fig":
        add_figure(blk[1], blk[2])
    elif kind == "table":
        add_table(blk[1], blk[2], blk[3], blk[4] if len(blk) > 4 else None)

# ------------------------------------------------------------ 结论（新节，不加章号）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)
setup_section_headers(sec, odd_text="结  论", even_text="本科毕业设计（论文）",
                      page_fmt="decimal", page_number=True, header=True, footer=True)
for blk in CONCLUSION:
    if blk[0] == "h1":
        add_heading1(blk[1])
    elif blk[0] == "p":
        add_body(blk[1])

# ------------------------------------------------------------ 参考文献（新节）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)
setup_section_headers(sec, odd_text="参考文献", even_text="本科毕业设计（论文）",
                      page_fmt="decimal", page_number=True, header=True, footer=True)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("参考文献")
set_run_font(r, size=16, bold=True)
fmt_para(p, line_pt=28, before=14, after=14)
pPr = p._p.get_or_add_pPr()
ol = OxmlElement("w:outlineLvl"); ol.set(qn("w:val"), "0"); pPr.append(ol)

for idx, ref in enumerate(REFS, 1):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    r = p.add_run("[%d] %s" % (idx, ref))
    set_run_font(r, size=10.5)
    fmt_para(p, line_pt=20, before=0, after=0, first_indent=0)

# ------------------------------------------------------------ 致谢（新节）
sec = doc.add_section(WD_SECTION.NEW_PAGE)
sec.top_margin = Cm(2.54); sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.2); sec.right_margin = Cm(2.2)
setup_section_headers(sec, odd_text="致  谢", even_text="本科毕业设计（论文）",
                      page_fmt="decimal", page_number=True, header=True, footer=True)

p = doc.add_paragraph()
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("致  谢")
set_run_font(r, size=16, bold=True)
fmt_para(p, line_pt=28, before=14, after=14)
pPr = p._p.get_or_add_pPr()
ol = OxmlElement("w:outlineLvl"); ol.set(qn("w:val"), "0"); pPr.append(ol)

thanks = ("本论文的完成离不开指导教师邓达强老师的悉心指导。从选题、方案设计到实验分析与论文撰写，"
          "邓老师都给予了耐心细致的指导与严格的要求，使我在理论与实践两方面都得到了很大的提升。"
          "感谢实验室老师与同学在硬件平台搭建与实验过程中给予的帮助与支持。"
          "同时感谢参与本课题相关开源项目的开发者，正是这些开放的工作为本课题提供了坚实的基础。"
          "最后，感谢家人一直以来的理解与支持。")
p = doc.add_paragraph()
r = p.add_run(thanks)
set_run_font(r, size=10.5)
fmt_para(p, line_pt=20, before=0, after=0, first_indent=24)

# ------------------------------------------------------------ 后处理：避免空白页与页码重置
# 1) 把每节末尾的空段落（承载 sectPr）合并到前一段，避免节尾空段落把内容挤到下一页
for el in list(doc.element.body.iterchildren()):
    if not el.tag.endswith("}p"):
        continue
    pPr = el.find(qn("w:pPr"))
    if pPr is None:
        continue
    sp = pPr.find(qn("w:sectPr"))
    if sp is None:
        continue
    txt = "".join(t.text or "" for t in el.iter(qn("w:t"))).strip()
    if txt:
        continue
    prev = el.getprevious()
    if prev is None or not prev.tag.endswith("}p"):
        continue
    prev_pPr = prev.find(qn("w:pPr"))
    if prev_pPr is None:
        prev_pPr = OxmlElement("w:pPr")
        prev.insert(0, prev_pPr)
    pPr.remove(sp)
    prev_pPr.append(sp)
    doc.element.body.remove(el)

# 2) 页码只在本节（正文第一章）重置一次，后续各章不重置
for i, sec in enumerate(doc.sections):
    pg = sec._sectPr.find(qn("w:pgNumType"))
    if pg is None:
        continue
    if pg.get(qn("w:fmt")) == "decimal" and i > 5 and pg.get(qn("w:start")) is not None:
        del pg.attrib[qn("w:start")]

# ------------------------------------------------------------ 保存
doc.save(OUT)
print("SAVED:", OUT)

# ------------------------------------------------------------ 统计
chk = Document(OUT)
body_chars = 0
in_body = False
for p in chk.paragraphs:
    t = p.text.strip()
    if t.startswith("第一章"):
        in_body = True
    if t == "结  论":
        in_body = False
    if in_body:
        body_chars += len(t)
print("正文字数（第一章至第六章，含标题）:", body_chars)
print("节数:", len(chk.sections))
print("段落数:", len(chk.paragraphs))
print("表格数:", len(chk.tables))
