"""論文用の図スタイル。印刷幅 = figsize 幅 になるよう、印刷時 8-9 pt となる文字サイズを設定する。"""
import matplotlib
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pdfsave  # noqa: F401  PDF 同時保存 + fonttype 42

TEXTW = 5.9  # \textwidth [inch]


def width(frac=1.0):
    return TEXTW * frac


def apply():
    matplotlib.rcParams.update({
        'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.labelsize': 9, 'axes.titlesize': 9,
        'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8, 'figure.titlesize': 9,
        'mathtext.fontset': 'dejavusans', 'savefig.dpi': 200, 'axes.linewidth': 0.7,
        'xtick.major.width': 0.7, 'ytick.major.width': 0.7, 'lines.markersize': 4,
    })
