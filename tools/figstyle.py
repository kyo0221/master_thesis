"""論文用の図スタイル。figsize 幅は TEXTW=5.9 in 基準。実際の \textwidth は \fullwidth ≈ 466 pt (≈6.45 in) のため約 1.09 倍で挿入され，
軸ラベルは約 10.9 pt，目盛りは約 9.8 pt に一様に拡大される（figsize は変更しない）。
先輩の修論に多い Excel 風の体裁（灰色の軸線・縦横の薄いグリッド・目盛りの突起なし・Excel 既定の配色・凡例は枠なし）に、
draw.io の図と同じ Helvetica 互換の Liberation Sans、文字 9-10 pt を組み合わせる。"""
import matplotlib
from cycler import cycler
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pdfsave  # noqa: F401  PDF 同時保存 + fonttype 42

TEXTW = 5.9  # \textwidth [inch]
EXCEL = ['#4472C4', '#ED7D31', '#A5A5A5', '#FFC000', '#5B9BD5', '#70AD47']
TXT, AX, GRID = '#404040', '#BFBFBF', '#D9D9D9'


def width(frac=1.0):
    return TEXTW * frac


def apply():
    matplotlib.rcParams.update({
        'font.family': 'Liberation Sans', 'font.size': 10, 'axes.labelsize': 10, 'axes.titlesize': 10,
        'legend.fontsize': 9, 'xtick.labelsize': 9, 'ytick.labelsize': 9, 'figure.titlesize': 10,
        'mathtext.fontset': 'custom', 'mathtext.rm': 'Liberation Sans', 'mathtext.it': 'Liberation Sans:italic',
        'mathtext.bf': 'Liberation Sans:bold', 'mathtext.default': 'it', 'savefig.dpi': 200,
        'text.color': TXT, 'axes.labelcolor': TXT, 'xtick.color': TXT, 'ytick.color': TXT,
        'axes.edgecolor': AX, 'axes.linewidth': 0.75,
        'axes.spines.top': True, 'axes.spines.right': True,
        'axes.grid': True, 'axes.grid.axis': 'both', 'axes.axisbelow': True,
        'grid.color': GRID, 'grid.linewidth': 0.75, 'grid.linestyle': '-',
        'xtick.major.size': 0, 'ytick.major.size': 0, 'xtick.minor.size': 0, 'ytick.minor.size': 0,
        'xtick.major.pad': 4, 'ytick.major.pad': 4,
        'axes.prop_cycle': cycler(color=EXCEL),
        'lines.linewidth': 1.5, 'lines.markersize': 5,
        'errorbar.capsize': 2,
        'legend.frameon': False, 'legend.handlelength': 1.5, 'legend.columnspacing': 1.2,
        'axes.facecolor': 'white', 'figure.facecolor': 'white',
    })


def fill_bottom(fig, pad=0.015):
    """単一の軸の図で，凡例（軸の下に置いたもの）の下の余白を詰める。figsize は変えず，軸を下へ広げる。"""
    fig.canvas.draw()
    ax = fig.axes[0]
    y0 = ax.get_tightbbox(fig.canvas.get_renderer()).transformed(fig.transFigure.inverted()).y0
    gap = y0 - pad
    if gap > 0:
        p = ax.get_position()
        ax.set_position([p.x0, p.y0 - gap, p.width, p.height + gap])
