"""教師データの例 (ml_teacher_example.png)。ラベルは vision_planner の row-anchor 形式 (48 行, 入力 384x640, 上下 12 px 余白)。"""
import json, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import sys; sys.path.insert(0, '/home/kyo/master_thesis/tools'); import figstyle

ROOT = os.path.expanduser('~/aiformula_dataset/real/アノテーション済み_1021/base_261027_annotation')
OUT = os.path.expanduser('~/master_thesis/images/ml_teacher_example.png')
INK, INK2 = '#0b0b0b', '#52514e'
plt.rcParams.update({'text.color': INK})
figstyle.apply()
SAMPLES = [('val', 'run_20261027_152143_000074'), ('val', 'run_20261027_152143_000358')]
STY = {'straight': dict(c='#2a78d6', m='o', ms=3.6, ls='-'),
       'left': dict(c='#ffb000', m='s', ms=4.0, ls='--'),
       'right': dict(c='#e0222d', m='^', ms=4.5, ls=':')}
NR, H_IN, PAD = 48, 384, 12


def labels(split, stem):
    L = {e['class']: e for e in json.load(open(f'{ROOT}/labels/{split}/{stem}.txt'))}
    out = {}
    for c in ('straight', 'left', 'right'):
        e = L.get(c, L['straight'])   # 欠けたスロットは学習時と同じく直進で補う
        out[c] = (np.array(e['xp']), np.array(e['h_vector']) > .5)
    return out


def main():
    rows_y = np.arange(NR) * (H_IN // NR) + (H_IN // NR - 1) / 2
    for (split, stem), tag in zip(SAMPLES, 'ab'):
        fig, ax = plt.subplots(figsize=(figstyle.width(0.48), 2.0))
        ax.imshow(mpimg.imread(f'{ROOT}/images/{split}/{stem}.png'))
        lab = labels(split, stem)
        for c in ('right', 'left', 'straight'):
            xp, h = lab[c]
            m = h & (rows_y < H_IN - PAD)
            s = STY[c]
            ax.plot(xp[m] * 639, rows_y[m], s['ls'], color=s['c'], lw=1.2, zorder=2)
            ax.plot(xp[m] * 639, rows_y[m], s['m'], color=s['c'], ms=s['ms'], mec='white', mew=0.5, ls='none', zorder=3, label=c)
        ax.set_xlim(0, 640); ax.set_ylim(H_IN - PAD, PAD); ax.axis('off')
        hl = dict(zip(*ax.get_legend_handles_labels()[::-1]))
        fig.legend([hl[c] for c in ('straight', 'left', 'right')], ['straight', 'left', 'right'], loc='lower center', ncol=3, frameon=False, columnspacing=1.2, handletextpad=0.4)
        fig.subplots_adjust(left=0.0, right=1.0, top=1.0, bottom=0.15)
        fig.savefig(OUT.replace('example', f'example_{tag}'), dpi=200, facecolor='white')
        plt.close(fig)


main()
