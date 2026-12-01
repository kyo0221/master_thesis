"""4 章の図 (英語ラベル, dpi 200)。images/ に書く。
  field_speed_vs_s.png : 周回走行 (2 周目) の速度を距離に対して上限速度 3 段階で重ねる
  field_decomp_bars.png: R1, B1 と 9 本の 2 周目の内訳 (積み上げ棒)
  field_ay_vs_s.png    : 周回走行 (2 周目) の横加速度 v*omega (0.5 s 平均) と速度計画の上限 2.0 m/s^2
  ident_lateral_ab.png : 定常旋回の横加速度 (走行試験 A と B) と舵角制限
"""
import csv
import math
import os
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, '/home/kyo/master_thesis/tools')
import figstyle
from matplotlib.patches import Patch
import core1119 as C
import lib1119 as F
import route1119 as RT
from scipy.spatial import cKDTree

HERE = F.HERE
IMG = os.environ.get('IMG_DIR', '/home/kyo/master_thesis/images')
INK, INK2, GRID = figstyle.TXT, '#7F7F7F', figstyle.GRID
BLUE, ORANGE, GRAY, GOLD, LBLUE, GREEN = figstyle.EXCEL
PAL = {'phys': GRAY, 'cap': BLUE, 'path': ORANGE, 'plan': GREEN, 'track': GOLD, 'stop': LBLUE}
LAB = {'phys': r'$T_{\mathrm{phys}}$', 'cap': r'$\Delta T_{\mathrm{cap}}$', 'path': r'$\Delta T_{\mathrm{path}}$', 'plan': r'$\Delta T_{\mathrm{plan}}$',
       'track': r'$\Delta T_{\mathrm{track}}$', 'stop': r'$\Delta T_{\mathrm{stop}}$'}
ORDER = ['phys', 'cap', 'plan', 'path', 'track', 'stop']
COL = {4: '#A5A5A5', 5: '#FFC000', 6: '#C00000'}
figstyle.apply()
NAME = {'red_4': 'R40', 'red_5': 'R50', 'red_6': 'R60', 'blue_4a': 'B40a', 'blue_4b': 'B40b', 'blue_5a': 'B50a', 'blue_5b': 'B50b',
        'blue_6a': 'B60a', 'blue_6b': 'B60b'}


def segs(x, y, brk=50):
    i = np.where(np.diff(x) < -brk)[0] + 1
    return np.split(x, i), np.split(y, i)


def gridax(a, axis='both'):
    a.set_axisbelow(True)


CURVES = {'red': [(12.4, 30.4, 'C1'), (81.5, 111.9, 'C2'), (154.7, 177.3, 'C3'), (226.4, 250.3, 'C4')],
          'blue': [(136.8, 142.9, 'Branch'), (166.5, 169.7, 'Right'), (189.0, 194.3, 'Intersection')]}
BAND_Y = {'red': [8.9, 8.9, 8.9, 8.9], 'blue': [8.1, 7.0, 8.9]}


def lap_trace(r, o, tree, sref):
    """2 周目の (s, t, v)。t は 2 周目の開始からの経過時間、s は開始位置を 0 とし周長を基準周の周長に揃えた弧長（巻き戻しは除く）。"""
    t0, t1 = o['laps_t'][1], o['laps_t'][2]
    m = (r.tv >= t0) & (r.tv <= t1)
    tt = r.tv[m][::5]
    _, i = tree.query(np.c_[np.interp(tt, r.tg, r.gx), np.interp(tt, r.tg, r.gy)])
    L = sref[-1]
    d = np.diff(sref[i])
    d[d < -L / 2] += L
    d[d > L / 2] -= L
    su = np.r_[0.0, np.cumsum(d)]
    return su * L / su[-1], tt - t0, r.vs[m][::5]


def time_at(s, t, grid):
    s = np.maximum.accumulate(s)
    u = np.r_[True, np.diff(s) > 1e-6]
    return np.interp(grid, s[u], t[u])


def speed_fig(runs):
    for k, course in enumerate(('red', 'blue')):
        fig, (a, b) = plt.subplots(2, 1, sharex=True, figsize=(figstyle.width(0.48), 4.3), gridspec_kw=dict(height_ratios=[1, 1]))
        P, sref = RT.ref_route(course)
        tree = cKDTree(P)
        grid = np.r_[np.arange(0, sref[-1], 0.5), sref[-1]]
        T = {}
        for n, (r, o) in runs.items():
            if r.course != course or n.endswith('b'):
                continue
            sp = int(r.vcap)
            s, t, v = lap_trace(r, o, tree, sref)
            T[sp] = time_at(s, t, grid)
            a.plot(s, v, color=COL[sp], lw=2.0 if sp == 6 else 1.2, zorder=3 + (sp == 6))
        for sp in (5, 6):
            d = T[4] - T[sp]
            b.plot(grid, d, color=COL[sp], lw=2.0 if sp == 6 else 1.4, zorder=3 + (sp == 6))
            print(course, sp, 'end dt', round(d[-1], 2), 'T4 end', round(T[4][-1], 2), 'Tv end', round(T[sp][-1], 2))
        b.axhline(0, color='#7F7F7F', lw=0.9, zorder=2)
        for (lo, hi, lab), yt in zip(CURVES[course], BAND_Y[course]):
            for ax_ in (a, b):
                ax_.axvspan(lo, hi, color='#BFBFBF', alpha=0.45, lw=0, zorder=0)
            a.text(0.5 * (lo + hi), yt, lab, ha='center', va='bottom', fontsize=9, color=INK2)
        a.set_ylabel('Wheel speed [m/s]')
        a.set_ylim(0, 10.6); a.set_yticks(range(0, 9, 2))
        b.set_ylabel(r'$t_{4.0}(s)-t_{v}(s)$ [s]')
        b.set_xlabel('Distance along the lap [m]')
        b.set_xlim(0, grid[-1])
        if course == 'red':
            a.annotate('signal stop', xy=(140.8, 0.2), xytext=(158, 1.3), fontsize=9, color=INK2, arrowprops=dict(arrowstyle='->', color=INK2, lw=0.9))
        fig.tight_layout(h_pad=0.6)
        fig.savefig(f'{IMG}/field_speed_vs_s_{"ab"[k]}.png', dpi=200, facecolor='white')
        plt.close(fig)
    fig = plt.figure(figsize=(figstyle.width(1.0), 0.4))
    h = [plt.Line2D([], [], color=COL[s_], lw=2.2 if s_ == 6 else 1.6, label=f'{s_}.0 m/s') for s_ in (4, 5, 6)]
    fig.legend(handles=h, loc='center', ncol=3, columnspacing=1.8)
    fig.savefig(f'{IMG}/field_speed_vs_s_legend.png', dpi=200, facecolor='white')
    plt.close(fig)


def lap2_rows():
    rows = {}
    for x in csv.DictReader(open(os.path.join(F.TOOLS, 'decomp', 'ay48', 'decomp_laps.csv'))):
        if x['lap'] == '2':
            rows[x['run']] = {k: float(x[k]) for k in ('T_lap', 'phys', 'cap', 'plan', 'path', 'track', 'stop')}
    for x in csv.DictReader(open(os.path.join(HERE, 'decomp_laps_ay48.csv'))):
        if x['lap'] == '2':
            rows[NAME[x['run']]] = {k: float(x[k]) for k in ('T_lap', 'phys', 'cap', 'plan', 'path', 'track', 'stop')}
    return rows





def ts_fig(runs):
    from scipy.ndimage import uniform_filter1d
    r, o = runs['blue_6a']
    s0, s1 = o['s_edges'][1], o['s_edges'][2]
    S = r.s_t + 1e-9 * r.tv
    m = (S >= s0) & (S <= s1)
    vsm = uniform_filter1d(r.vs, 10, mode='nearest')
    mk = (r.s20 >= s0) & (r.s20 <= s1)
    g = o['grid']; gm = (g >= s0) & (g <= s1)
    fig, a = plt.subplots(figsize=(figstyle.width(0.68), 2.8))
    a.plot(g[gm] - s0, o['v_phys'][gm], color='#595959', lw=1.2, label=r'$v_{\mathrm{phys}}$', zorder=1)
    a.plot(r.s20[mk] - s0, r.vprev[mk], color=GRAY, lw=1.2, ls='--', label=r'$v_{\mathrm{rec}}$', zorder=2)
    a.plot(g[gm] - s0, o['v_pd'][gm], color=GREEN, lw=1.8, label=r'$v_{\mathrm{plan}}$', zorder=4)
    a.plot(S[m] - s0, vsm[m], color=BLUE, lw=1.8, label=r'$v_{\mathrm{meas}}$', zorder=5)
    x = r.s20[mk] - s0
    d = np.interp(r.s20[mk], S[m], vsm[m]) - r.vprev[mk]
    i = np.where((x > 50) & (x < 60) & (d > 0.3))[0]
    a.axvspan(x[i[0]], x[i[-1]], color='#BFBFBF', alpha=0.4, lw=0, zorder=0)
    a.annotate(r'$v_{\mathrm{meas}} > v_{\mathrm{rec}}$' + f'\n(up to {d[i].max():.1f} m/s)', xy=(0.5 * (x[i[0]] + x[i[-1]]), 4.2), xytext=(64, 2.15), va='bottom', fontsize=9, color=BLUE,
               arrowprops=dict(arrowstyle='->', color=BLUE, lw=1.0))
    a.set_xlim(0, s1 - s0); a.set_ylim(2, 6.3)
    a.set_xlabel('Position along the lap [m]'); a.set_ylabel('Speed [m/s]')
    gridax(a)
    h, l = a.get_legend_handles_labels()
    o_ = [3, 2, 0, 1]
    a.legend([h[k] for k in o_], [l[k] for k in o_], ncol=4, loc='upper center', bbox_to_anchor=(0.5, -0.22))
    fig.tight_layout()
    figstyle.fill_bottom(fig)
    fig.savefig(f'{IMG}/field_ts_B60a.png', dpi=200, facecolor='white')
    plt.close(fig)


def ay_fig(runs):
    n = 'blue_6a'
    fig, a = plt.subplots(figsize=(figstyle.width(0.68), 2.7))
    r, o = runs[n]
    d = np.load(f'{HERE}/ts_{n}.npz')
    t0, t1 = o['laps_t'][1] - r.ta, o['laps_t'][2] - r.ta
    m = (d['ti'] >= t0) & (d['ti'] <= t1)
    sx, ay = d['s_ref'][m], d['ay_g'][m]
    for xs, ys in zip(*segs(sx, ay)):
        a.plot(xs, ys, color=BLUE, lw=1.3)
    for yv in (2.0, -2.0):
        a.axhline(yv, color=GRAY, ls='--', lw=1.0, zorder=2, label=r'$\pm$2.0 m/s$^2$ (planning limit)' if yv > 0 else None)
    j = int(np.nanargmax(np.abs(ay)))
    print('max |ay|', ay[j], 'at s_ref', sx[j])
    a.annotate(f'max $|vr|$ {abs(ay[j]):.2f} m/s$^2$ ({"right" if ay[j] < 0 else "left"} turn)', xy=(sx[j], ay[j]), xytext=(sx[j] + 14, ay[j] + 0.25), fontsize=9, color=BLUE, arrowprops=dict(arrowstyle='->', color=BLUE, lw=1.0))
    a.set_xlim(0, 260)
    a.set_ylim(-4, 4)
    a.set_ylabel(r'$vr$ [m/s$^2$]')
    a.set_xlabel('Position along the lap [m]')
    gridax(a)
    a.plot([], [], color=BLUE, lw=1.3, label=r'$vr$ (0.5 s mean)')
    h, l = a.get_legend_handles_labels()
    a.legend([h[1], h[0]], [l[1], l[0]], loc='upper center', bbox_to_anchor=(0.5, -0.22), ncol=2)
    fig.tight_layout()
    figstyle.fill_bottom(fig)
    fig.savefig(f'{IMG}/field_ay_vs_s.png', dpi=200, facecolor='white')
    plt.close(fig)


def lateral_fig():
    A = list(csv.DictReader(open(os.path.join(F.TOOLS, 'ident1031', 'out', 's4_sections.csv'))))
    B = list(csv.DictReader(open(os.path.join(F.TOOLS, 'ident1119', 'out', 's4_sections.csv'))))
    fig, ax = plt.subplots(figsize=(figstyle.width(0.75), 5.6))
    G = '#9a9993'
    def okA(x):
        return abs(float(x['slip_deg'])) <= 3.0 and float(x['roll_veh_max_deg']) <= 2.0
    for side, mk in (('left', 'o'), ('right', 's')):
        SA = [x for x in A if x['side'] == side and okA(x)]
        ax.scatter([float(x['v']) for x in SA], [float(x['a_geo']) for x in SA], marker=mk, s=22, color=G, label=f'Test A, caster angle ({side})')
        ax.scatter([float(x['v']) for x in SA], [float(x['a_kin']) for x in SA], marker=mk, s=22, facecolors='none', edgecolors=G, label=f'Test A, yaw rate ({side})')
    SX = [x for x in A if not okA(x)]
    ax.scatter([float(x['v']) for x in SX], [float(x['a_geo']) for x in SX], marker='x', s=22, color=G, label='Test A, section outside the slip/roll condition (caster angle)')
    ax.scatter([float(x['v']) for x in SX], [float(x['a_kin']) for x in SX], marker='+', s=26, color=G, label='Test A, section outside the slip/roll condition (yaw rate)')
    for side, mk in (('left', 'o'), ('right', 's')):
        SB = [x for x in B if x['side'] == side]
        ax.scatter([float(x['v']) for x in SB], [float(x['a_geo']) for x in SB], marker=mk, s=26, color='#2a78d6', label=f'Test B, caster angle ({side})')
        ax.scatter([float(x['v']) for x in SB], [float(x['a_kin_wheel']) for x in SB], marker=mk, s=26, facecolors='none', edgecolors='#d95f02', label=f'Test B, wheel-speed difference ({side})')
    vv = np.linspace(2.0, 6.2, 300)
    Lwb, dlim = 0.733, math.radians(15.0)
    for a_lim, ls, lab in ((3.5, '--', r'Steering limit, test A ($a_{\mathrm{lim}}$ = 3.5 m/s$^2$)'), (3.0, ':', r'Steering limit, test B ($a_{\mathrm{lim}}$ = 3.0 m/s$^2$)')):
        ax.plot(vv, np.minimum(a_lim, vv ** 2 * math.tan(dlim) / Lwb), color='k', lw=1.1, ls=ls, label=lab)
    ax.set_xlabel('Speed [m/s]')
    ax.set_ylabel('Lateral acceleration [m/s$^2$]')
    ax.set_xlim(1.8, 6.2)
    ax.set_ylim(0.5, 6.0)
    ax.yaxis.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    fig.legend(*ax.get_legend_handles_labels(), loc='lower left', ncol=1, frameon=False, bbox_to_anchor=(0.0, 0.0))
    fig.tight_layout(rect=(0, 0.36, 1, 1))
    fig.savefig(f'{IMG}/ident_lateral_ab.png', dpi=200, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    which = sys.argv[1:] or ['speed', 'ts', 'ay']
    runs = {n: C.build(n, ay_ref=4.8) for n in F.NAMES} if ({'speed', 'ay', 'ts'} & set(which)) else None
    if 'speed' in which:
        speed_fig(runs)
    if 'ts' in which:
        ts_fig(runs)
    if 'ay' in which:
        ay_fig(runs)
    if 'lat' in which:
        lateral_fig()
