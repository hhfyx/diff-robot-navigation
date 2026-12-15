"""论文插图统一样式：注册思源黑体 SC（从系统 TTC 提取单个字面）并设置 rcParams。"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt

_FONT_DIR = "/home/hhf/.cache/thesis_fonts"
_FONTS = {
    "regular": os.path.join(_FONT_DIR, "NotoSansCJKsc-Regular.ttf"),
    "bold": os.path.join(_FONT_DIR, "NotoSansCJKsc-Bold.ttf"),
}
for _p in _FONTS.values():
    if os.path.exists(_p):
        fm.fontManager.addfont(_p)

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Noto Sans CJK SC", "DejaVu Sans"],
    "font.size": 9,
    "axes.unicode_minus": False,
    "pdf.fonttype": 42,
    "pdf.compression": 6,
    "svg.fonttype": "path",
    "savefig.facecolor": "white",
})

# 统一配色（打印友好）
EDGE = "#1F4E79"
TITLE = "#12385F"
DETAIL = "#44546A"
CHAP = "#7F8FA6"
GRAY = "#8C99A8"
FILL = "#F4F7FC"
ACCENT = "#B45309"


def savefig(fig, stem, dpi=600):
    fig.savefig(f"{stem}.png", dpi=dpi)
    fig.savefig(f"{stem}.pdf")
    fig.savefig(f"{stem}.svg")
