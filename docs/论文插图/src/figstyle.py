#!/usr/bin/env python3
"""论文插图统一样式：白底、中文黑体、字号适配 A4 缩印。

系统只注册了 Noto Sans CJK 的 JP 字面，这里从 TTC 中抽出 SC（简体）字面
注册给 matplotlib，避免日文字形混入。
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm

HERE = os.path.dirname(os.path.abspath(__file__))
FONT_DIR = os.path.join(HERE, "fonts")
SRC_TTC = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
SRC_TTC_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
SC_INDEX = 2  # TTC 内顺序：JP / KR / SC / TC / HK

# 配色：融合（AMCL）前后、真值、估计
C_RAW = "#7fa8d4"      # 融合前 / 轮式里程计
C_FUSED = "#d1495b"    # 融合后 / AMCL
C_TRUTH = "#1a1a1a"    # 真值
C_ACCENT = "#2a9d8f"   # 起点 / 正向标注
C_WARN = "#e76f51"     # 终点 / 告警


def _ensure_font(ttc, index, out_name):
    path = os.path.join(FONT_DIR, out_name)
    if os.path.exists(path):
        return path
    from fontTools.ttLib import TTCollection
    os.makedirs(FONT_DIR, exist_ok=True)
    coll = TTCollection(ttc)
    coll.fonts[index].save(path)
    return path


def setup():
    regular = _ensure_font(SRC_TTC, SC_INDEX, "NotoSansCJKsc-Regular.otf")
    bold = _ensure_font(SRC_TTC_BOLD, SC_INDEX, "NotoSansCJKsc-Bold.otf")
    for p in (regular, bold):
        fm.fontManager.addfont(p)
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Noto Sans CJK SC", "DejaVu Sans"],
        "axes.unicode_minus": False,
        "figure.facecolor": "white",
        "savefig.facecolor": "white",
        "axes.facecolor": "white",
        "font.size": 9,
        "axes.titlesize": 9.5,
        "axes.labelsize": 9,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
        "legend.fontsize": 7.5,
        "axes.linewidth": 0.7,
        "grid.linewidth": 0.5,
        "lines.linewidth": 1.4,
        "xtick.major.width": 0.7,
        "ytick.major.width": 0.7,
        "xtick.direction": "out",
        "ytick.direction": "out",
        "savefig.dpi": 300,
        "savefig.bbox": "tight",
        "savefig.pad_inches": 0.02,
    })


def save(fig, outdir, stem):
    """同时输出 300 dpi PNG 与矢量 PDF。"""
    os.makedirs(outdir, exist_ok=True)
    png = os.path.join(outdir, stem + ".png")
    pdf = os.path.join(outdir, stem + ".pdf")
    fig.savefig(png, dpi=300)
    fig.savefig(pdf)
    print(png)
    print(pdf)
    return png, pdf
