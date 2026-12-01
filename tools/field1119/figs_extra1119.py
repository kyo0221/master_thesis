"""4 章の追加図 (英語ラベル, dpi 200)。images/ に field_*.png を書く。図ごとに関数。
  python3 figs_extra1119.py [course laptimes change latdev stop branch traj jitter ident]   (引数なしで全部)
位置は GNSS 軌跡を局所メートル座標 (各コースの基準周の始点を原点) にしたもの。緯度経度は図に出さない。
  field_course_s.png      : コース上の位置 s の目盛り、計時線、信号停止位置、青の分岐・カーブ区間、横加速度の超過区間
  field_laptimes.png      : 完全な周ごとのラップタイム
  field_change.png        : 上限速度 4.0 -> 6.0 m/s での 2 周目ラップタイムの変化の内訳
  field_latdev.png        : 参照経路に対する横偏差
  field_stop.png          : 赤コースの信号停止 (車輪速の波形と 4 局面の時間)
  field_branch.png        : 青コースの分岐 (軌跡の拡大と指示から切替までの時間)
  field_traj_speed.png    : 2 周目の軌跡を車輪速で色分けした上面図
  field_jitter.png        : 経路生成の揺らぎ
  field_ident_layout.png  : 走行試験 A, B の走行の配置
"""
import csv
import math
import os
import pickle
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from scipy.spatial import cKDTree
import core1119 as C
import lib1119 as F
import route1119 as RT
sys.path.insert(0, '/home/kyo/master_thesis/tools')
import figstyle

HERE = F.HERE
IMG = os.environ.get('IMG_DIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../images'))
INK, INK2, GRID = figstyle.TXT, '#7F7F7F', figstyle.GRID
BLUE, ORANGE, GRAY, GOLD, LBLUE, GREEN = figstyle.EXCEL
COL = {4: '#A5A5A5', 5: '#FFC000', 6: '#C00000'}
CCOL = {'red': ORANGE, 'blue': BLUE}
PAL = {'phys': GRAY, 'cap': BLUE, 'path': ORANGE, 'plan': GREEN, 'track': GOLD, 'stop': LBLUE, 'branch': '#7B5EA7'}
NAME = {'red_4': 'R40', 'red_5': 'R50', 'red_6': 'R60', 'blue_4a': 'B40a', 'blue_4b': 'B40b', 'blue_5a': 'B50a', 'blue_5b': 'B50b',
        'blue_6a': 'B60a', 'blue_6b': 'B60b'}
INV = {v: k for k, v in NAME.items()}
NAMES6 = [n for n in F.NAMES if not n.endswith('b')]
BANDS = [('Branch (left curve)', 136.8, 142.9, '#7B5EA7'), ('Right curve', 166.5, 169.7, GREEN), ('Left curve at the intersection', 189.0, 194.3, '#8C564B')]
figstyle.apply()

_RUNS = {}


def run(n):
    if n not in _RUNS:
        _RUNS[n] = C.build(n)
    return _RUNS[n]


def rd(name):
    return list(csv.DictReader(open(os.path.join(HERE, name))))


def save(fig, name, tight=True):
    fig.savefig(f'{IMG}/{name}', dpi=200, facecolor='white', **({'bbox_inches': 'tight'} if tight else {}))
    plt.close(fig)
    print('wrote', name)


def route_local(course):
    """基準周 (赤: red_4, 青: blue_5b の 2 周目) の GNSS 軌跡 (平滑化済み) を、始点を原点とする局所メートル座標で返す。s は route1119 と同じ定義。"""
    P, s = RT.ref_route(course)
    return P - P[0], s


def at_s(P, s, v):
    i = np.clip(np.searchsorted(s, v), 1, len(s) - 1)
    f = (v - s[i - 1]) / (s[i] - s[i - 1])
    return P[i - 1] + f * (P[i] - P[i - 1])


def tangent(P, s, v, w=2.0):
    d = at_s(P, s, v + w) - at_s(P, s, v - w)
    return d / np.hypot(*d)


def stop_s():
    """信号停止中の車両位置 (停止の窓の静止区間の中央) の s。9 回の平均と範囲を返す。"""
    P, s = RT.ref_route('red')
    tree = cKDTree(P)
    out = []
    for x in rd('stops.csv'):
        r, _ = run(x['run'])
        ts = float(x['t0']) + float(x['t_decel_s']) + float(x['t_creep_s']) + 0.5 * float(x['t_hold_s'])
        _, i = tree.query([np.interp(ts, r.tg, r.gx), np.interp(ts, r.tg, r.gy)])
        out.append(s[i])
    return float(np.mean(out)), min(out), max(out)


def ay_exceed_s(name, lap=2):
    return [(float(x['s_ref0']), float(x['s_ref1'])) for x in rd('ay_exceed.csv') if x['run'] == name and int(x['lap']) == lap]




IDENT = os.path.join(F.TOOLS)
def gridax(a, axis='both'):
    a.set_axisbelow(True)


def course_panel(ax, course):
    P, s = route_local(course)
    L = s[-1]
    ax.plot(P[:, 0], P[:, 1], color='#7F7F7F', lw=1.3, zorder=3)
    cen = P.mean(0)
    ex_name = 'red_6' if course == 'red' else 'blue_6a'
    for a, b in ay_exceed_s(ex_name):
        m = (s >= a - 0.5) & (s <= b + 0.5)
        ax.plot(P[m, 0], P[m, 1], color='#C00000', lw=3, solid_capstyle='butt', zorder=4)
    if course == 'blue':
        for lab, a, b, c in BANDS:
            m = (s >= a) & (s <= b)
            ax.plot(P[m, 0], P[m, 1], color=c, lw=8, alpha=0.38, solid_capstyle='butt', zorder=2)
    for v in np.arange(0, L, 25):
        p = at_s(P, s, v)
        ax.plot(*p, 'o', ms=3.2 if v % 50 else 4.2, color=INK, zorder=6)
        n = np.array([-tangent(P, s, v)[1], tangent(P, s, v)[0]])
        if np.dot(n, p - cen) < 0:
            n = -n
        q = p + n * 6.0
        ax.text(q[0], q[1], f'{int(v)}', ha='center', va='center', fontsize=9, color=INK if v % 50 == 0 else INK2, zorder=7)
    t0 = tangent(P, s, 0.0)
    n0 = np.array([-t0[1], t0[0]])
    ax.plot([-n0[0] * 4, n0[0] * 4], [-n0[1] * 4, n0[1] * 4], color=GREEN, lw=3, zorder=6, solid_capstyle='butt')
    for v in (12, 62, 112, 162, 212):
        p, t = at_s(P, s, v), tangent(P, s, v)
        ax.annotate('', xy=p + t * 2.0, xytext=p - t * 2.0, arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.2, mutation_scale=11), zorder=6)
    if course == 'red':
        sm, lo, hi = stop_s()
        p, t = at_s(P, s, sm), tangent(P, s, sm)
        n = np.array([-t[1], t[0]])
        ax.plot([p[0] - n[0] * 4, p[0] + n[0] * 4], [p[1] - n[1] * 4, p[1] + n[1] * 4], color='k', lw=3.5, zorder=6, solid_capstyle='butt')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.margins(0.12)


def course_fig():
    exc = Line2D([], [], color='#C00000', lw=4, label='$a_y > 2.0$ m/s$^2$ at 6.0 m/s')
    start = Line2D([], [], color=GREEN, lw=3, label='Start line ($s$ = 0)')
    ha = [Line2D([], [], color='#7F7F7F', lw=1.3, label='GNSS trajectory (lap 2)'),
          Line2D([], [], color=INK, marker='o', ls='', ms=4, label='$s$ [m] every 25 m'), start, exc,
          Line2D([], [], color='k', lw=3.5, label='Signal stop position')]
    hb = [start, exc] + [Patch(facecolor=c, alpha=0.5, label=lab) for lab, a, b, c in BANDS]
    for course, h, name in (('red', ha, 'a'), ('blue', hb, 'b')):
        fig, ax = plt.subplots(figsize=(figstyle.width(0.48), 2.8))
        course_panel(ax, course)
        ax.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.24), ncol=1, borderaxespad=0, labelspacing=0.3, handlelength=1.6)
        fig.subplots_adjust(left=0.2, right=0.97, top=0.97, bottom=0.22)
        save(fig, f'field_course_s_{name}.png')





def change_fig():
    L_ = {(x['run'], x['lap']): x for x in rd('decomp_laps_ay48.csv')}
    B_ = {(x['run'], x['lap']): float(x['dT_branch']) for x in rd('branch_lap1119.csv')}

    def term(run, k):
        x = L_[(run, '2')]
        if k == 'branch':
            return B_[(run, '2')]
        if k == 'rest':
            return float(x['path']) - B_[(run, '2')] + float(x['track'])
        return float(x[k])
    keys = ['cap', 'plan', 'branch', 'phys', 'rest', 'stop']
    labs = [r'$T_{\mathrm{lap}}$' + '\n(4.0)', r'$\Delta T_{\mathrm{cap}}$', r'$\Delta T_{\mathrm{plan}}$', r'$\Delta T_{\mathrm{branch}}$', r'$T_{\mathrm{phys}}$',
            r'$\Delta T_{\mathrm{rest}}$', r'$\Delta T_{\mathrm{stop}}$', r'$T_{\mathrm{lap}}$' + '\n(6.0)']
    fmt = lambda v: (f'{v:+.1f}'.replace('-', '\u2212') if abs(v) >= 0.05 else '0.0') + ' s'
    for kk, (course, r4, r6) in enumerate((('red', 'red_4', 'red_6'), ('blue', 'blue_4a', 'blue_6a'))):
        fig, a = plt.subplots(figsize=(figstyle.width(0.75), 2.65))
        col = CCOL[course]
        d = [term(r6, k) - term(r4, k) for k in keys]
        t4, t6 = term(r4, 'T_lap'), term(r6, 'T_lap')
        print(course, dict(zip(keys, [round(v, 2) for v in d])), round(t4, 2), round(t6, 2), 'sum', round(sum(d), 2))
        a.bar(0, t4, 0.6, color='#A5A5A5', zorder=3)
        a.text(0, t4 + 0.8, f'{t4:.1f} s', ha='center', va='bottom', fontsize=9)
        lev = t4
        for i, v in enumerate(d, 1):
            lo, hi = min(lev, lev + v), max(lev, lev + v)
            a.bar(i, max(hi - lo, 0.12), 0.6, bottom=lo if hi - lo >= 0.12 else lo - 0.06, color=col if v < 0 else 'white', edgecolor=col, hatch=None if v < 0 else '////', lw=1.0, zorder=3)
            a.plot([i - 1 + 0.3, i - 0.3], [lev, lev], color='#7F7F7F', lw=0.7, zorder=2)
            a.text(i, hi + 0.8, fmt(v), ha='center', va='bottom', fontsize=9)
            lev += v
        a.plot([len(d) + 0.3 - 0.0, len(d) + 1 - 0.3], [lev, lev], color='#7F7F7F', lw=0.7, zorder=2)
        a.bar(len(d) + 1, t6, 0.6, color='#C00000', zorder=3)
        a.text(len(d) + 1, t6 + 0.8, f'{t6:.1f} s', ha='center', va='bottom', fontsize=9)
        a.set_xticks(range(len(labs)))
        a.set_xticklabels(labs)
        a.set_ylim(40, 85)
        a.set_ylabel('Lap time [s]')
        a.grid(axis='x', visible=False)
        fig.tight_layout()
        save(fig, f'field_change_{"ab"[kk]}.png', tight=False)


def latdev_fig():
    fig, axb = plt.subplots(figsize=(figstyle.width(0.68), 3.05))
    xs = [0, 1, 2, 3.4, 4.4, 5.4]
    labs = []
    for x, n in zip(xs, NAMES6):
        r, o = run(n)
        d = np.load(os.path.join(HERE, f'ts_{n}.npz'))
        tl, y = d['tl'], d['y0']
        inw = np.zeros(len(tl), bool)
        for w in o['wins']:
            inw |= (tl >= w['t0']) & (tl <= w['t1'])
        ya = np.abs(y[np.isfinite(y) & ~inw])
        col = CCOL[r.course]
        q1, med, q3, p95 = np.percentile(ya, [25, 50, 75, 95])
        st = dict(q1=q1, med=med, q3=q3, whislo=ya.min(), whishi=p95, fliers=[])
        axb.bxp([st], positions=[x], widths=0.55, showfliers=False, patch_artist=True, manage_ticks=False,
                boxprops=dict(facecolor='white', edgecolor=col, lw=1.2), medianprops=dict(color=col, lw=1.6),
                whiskerprops=dict(color=col, lw=1.0), capprops=dict(color=col, lw=1.0), zorder=3)
        axb.plot(x, ya.mean(), marker='D', ms=4.5, mfc=col, mec='white', mew=0.6, ls='', zorder=5)
        axb.plot(x, ya.max(), marker='x', ms=5, color=col, mew=1.2, ls='', zorder=5)
        labs.append(f'{NAME[n]}\n$\\mu$ {ya.mean():.2f}\n$\\sigma$ {ya.std():.2f}')
        print(n, 'mean', round(ya.mean(), 3), 'std', round(ya.std(), 3), 'p95', round(p95, 3), 'max', round(ya.max(), 3))
    axb.set_xticks(xs)
    axb.set_xticklabels(labs)
    axb.set_ylabel('Lateral deviation [m]')
    axb.set_ylim(0, 1.7)
    axb.set_xlim(-0.6, 6.0)
    axb.grid(axis='x', visible=False)
    gridax(axb)
    h = [Patch(facecolor='white', edgecolor='#7F7F7F', label='Quartiles and median'),
         Line2D([], [], marker='D', color='w', mfc='#7F7F7F', mec='white', ms=5, label='Mean'),
         Line2D([], [], marker='x', color='#7F7F7F', ls='', ms=5, label='Maximum')]
    axb.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.255), ncol=3)
    fig.tight_layout()
    figstyle.fill_bottom(fig)
    save(fig, 'field_latdev.png', tight=False)


def stop_fig():
    S = rd('stops.csv')
    W = np.load(os.path.join(HERE, 'stops_wave.npz'))
    fig, a = plt.subplots(figsize=(figstyle.width(0.68), 2.7))
    for sp, c in ((4, COL[4]), (6, COL[6])):
        x = [q for q in S if q['run'] == f'red_{sp}' and q['lap'] == '2'][0]
        w = W[[kk for kk in W.files if kk.startswith(f'red_{sp}_2_')][0]]
        a.plot(w[:, 0], w[:, 1], color=c, lw=2.4 if sp == 6 else 1.8, label=f'R{sp}0 wheel speed')
        e0 = float(x['t_decel_s']) + float(x['t_creep_s'])
        e1 = e0 + float(x['t_hold_s'])
        y = 0.6 if sp == 4 else 2.2
        a.annotate('', xy=(e1, y), xytext=(e0, y), arrowprops=dict(arrowstyle='<->', color=c, lw=1.2, shrinkA=0, shrinkB=0))
        a.text(0.5 * (e0 + e1) if sp != 4 else 11.6, y + 0.25 if sp != 4 else 0.9, f"standstill {float(x['t_hold_s']):.1f} s", color='#7F7F7F' if sp == 4 else c, ha='center' if sp != 4 else 'right', va='bottom', fontsize=9)
    x = [q for q in S if q['run'] == 'red_6' and q['lap'] == '2'][0]
    w = W[[kk for kk in W.files if kk.startswith('red_6_2_')][0]]
    a.plot(w[:, 0], w[:, 2], color=COL[6], lw=1.0, ls='--', label='R60 planned speed')
    a.axvline(0, color='#7F7F7F', lw=0.9)
    a.text(0.25, 7.6, 'first stop point', color='#7F7F7F', fontsize=9, va='top')
    a.set_xlim(-2, 20)
    a.set_ylim(0, 10)
    a.set_ylabel('Speed [m/s]')
    a.set_xlabel('Time from the first issue of the stop point [s]')
    gridax(a)
    a.legend(loc='upper right', ncol=2, columnspacing=1.0, handlelength=1.4)
    fig.tight_layout()
    save(fig, 'field_stop.png', tight=False)


def branch_events():
    """branch_events.csv に、指示を出した位置と局所経路が切り替わった位置 (GNSS を基準周の s に射影) を付けて返す。"""
    P, s = RT.ref_route('blue')
    tree = cKDTree(P)
    P0 = P[0]
    out = []
    for x in rd('branch_events.csv'):
        r, _ = run(x['run'])
        d = dict(x)
        d['kind'] = {1: 'branch', 2: 'right', 0: 'intersection'}[int(x['idx']) % 3]
        for key, tt in (('nav', float(x['t_nav'])), ('sw', float(x['t_nav']) + float(x['local_switch_s']) if x['local_switch_s'] not in ('', 'nan') else np.nan)):
            if np.isfinite(tt):
                q = np.array([np.interp(tt, r.tg, r.gx), np.interp(tt, r.tg, r.gy)])
                _, i = tree.query(q)
                d[key + '_xy'], d[key + '_s'] = q - P0, s[i]
            else:
                d[key + '_xy'], d[key + '_s'] = None, np.nan
        out.append(d)
    return out


def branch_fig():
    E = branch_events()
    P, s = route_local('blue')
    RECT = [0.17, 0.17, 0.8, 0.8]
    fig = plt.figure(figsize=(figstyle.width(0.68), 3.4))
    a = fig.add_axes(RECT)
    lo, hi = 118, 162
    for n in ('blue_4a', 'blue_5a', 'blue_6a'):
        r, o = run(n)
        sp = int(n.split('_')[1][0])
        t0, t1 = o['laps_t'][1], o['laps_t'][2]
        g = (r.tg >= t0) & (r.tg <= t1)
        xy = np.c_[r.gx[g], r.gy[g]] - RT.ref_route('blue')[0][0]
        tree = cKDTree(P)
        _, ii = tree.query(xy)
        k = (s[ii] >= lo - 5) & (s[ii] <= hi + 5)
        a.plot(xy[k, 0], xy[k, 1], color=COL[sp], lw=2.2 if sp == 6 else 1.4, zorder=3 + (sp == 4))
        mz = {4: (6, 8), 5: (9.5, 7), 6: (13, 6)}[sp]
        for d in E:
            if d['run'] == n and d['lap'] == '2' and d['kind'] == 'branch':
                a.plot(*d['nav_xy'], marker='v', color=COL[sp], mec='white', ms=mz[0], ls='', zorder=mz[1])
                a.plot(*d['sw_xy'], marker='D', color=COL[sp], mec='white', ms=mz[0] - 2, ls='', zorder=mz[1])
    for v in range(120, 161, 10):
        p = at_s(P, s, v)
        a.plot(*p, '.', color='#7F7F7F', ms=4, zorder=6)
        t = tangent(P, s, v)
        nn = np.array([-t[1], t[0]])
        a.text(*(p + nn * 2.2), f'{v}', fontsize=9, ha='center', va='center', color=INK2)
    for lab, lo_, hi_, c in BANDS[:1]:
        mm = (s >= lo_) & (s <= hi_)
        a.plot(P[mm, 0], P[mm, 1], color='#BFBFBF', lw=12, alpha=0.5, solid_capstyle='butt', zorder=1)
    a.set_aspect('equal', adjustable='datalim')
    a.set_xlabel('x [m]')
    a.set_ylabel('y [m]')
    gridax(a, 'both')
    h = [Line2D([], [], color=COL[c], lw=2.2 if c == 6 else 1.5, label=f'{c}.0 m/s') for c in (4, 5, 6)] + \
        [Line2D([], [], marker='v', color='w', mfc='#7F7F7F', mec='white', ms=8, label='Command issued'),
         Line2D([], [], marker='D', color='w', mfc='#7F7F7F', mec='white', ms=6, label='Path switched')]
    fig.legend(handles=h, loc='lower center', ncol=5, columnspacing=0.7, handlelength=1.1, handletextpad=0.3, borderaxespad=0.1, fontsize=8)
    save(fig, 'field_branch.png', tight=False)





def jitter_fig():
    import jitter1119 as J
    J_ = {x['run']: x for x in rd('jitter.csv') if x['group'] == 'run'}
    body = {4: [], 5: [], 6: []}
    for n in NAMES6:
        r, o = run(n)
        st, X, E, nv = J.errors(J.frames(r))
        B = E.copy()
        B[np.arange(len(st)), np.clip(nv - 1, 0, J.NROW - 1)] = np.nan
        v = B[np.isfinite(B)]
        body[int(n.split('_')[1][0])].append(v)
        print(n, len(v), 'b(recomputed)=%.4f  b(csv)=%s' % (np.mean(np.abs(v - np.median(v))), J_[n]['body_laplace_b']))
    bins = np.linspace(-0.6, 0.6, 121)
    cen = 0.5 * (bins[1:] + bins[:-1])
    fig, a = plt.subplots(figsize=(figstyle.width(0.68), 2.7))
    for sp in (4, 5, 6):
        v = np.concatenate(body[sp])
        h, _ = np.histogram(v, bins=bins, density=True)
        med = np.median(v)
        b = np.mean(np.abs(v - med))
        a.step(cen, h, where='mid', color=COL[sp], lw=2.2 if sp == 6 else 1.5, label=f'{sp}.0 m/s')
        a.plot(cen, np.exp(-np.abs(cen - med) / b) / (2 * b), color=COL[sp], lw=1.0, ls='--')
    a.plot([], [], color='#7F7F7F', lw=1.0, ls='--', label='Laplace fit')
    a.set_yscale('log')
    a.set_ylim(1e-2, 1e3)
    a.set_xlim(-0.6, 0.6)
    a.set_xlabel('Lateral fluctuation [m]')
    a.set_ylabel('Density [1/m]')
    gridax(a)
    a.legend(loc='upper center', bbox_to_anchor=(0.5, -0.22), ncol=4)
    fig.tight_layout()
    figstyle.fill_bottom(fig)
    save(fig, 'field_jitter.png', tight=False)


CAT = [('accel0', 'Acceleration from rest', '#000000'), ('accel', 'Acceleration (other)', '#595959'), ('brake', 'Braking', GREEN),
       ('left', 'Steady left turn', '#7030A0'), ('right', 'Steady right turn', '#9A9A9A')]


def _ident_runs():
    """走行試験 A (6 本) と B (GNSS のある手動走行 3 本)。(名前, 時刻, 局所 x, 局所 y, 区分の区間[(カテゴリ, t0, t1)])"""
    out = []
    ev = list(csv.DictReader(open(f'{IDENT}/ident1031/out/s2_events.csv')))
    se = list(csv.DictReader(open(f'{IDENT}/ident1031/out/s4_sections.csv')))
    for n, vs in (('3m_s', '3.0'), ('4m_s', '4.0'), ('4_5_m_s', '4.5'), ('5m_s', '5.0'), ('5_5m_s', '5.5'), ('6m_s', '6.0')):
        D = pickle.load(open(f'{IDENT}/data_1031/{n}.pkl', 'rb'))
        T0 = min(v[0][0] for v in D.values() if len(v))
        G = np.array([(x[0] - T0, x[2], x[3]) for x in D['/vectornav/gnss']], float)
        W = np.array([(x[0] - T0, x[1]) for x in D['/chassis/velocity_body']], float)
        out.append(('A', vs, G, W, [x for x in ev if x['run'] == n], [x for x in se if x['run'] == n]))
    evb = list(csv.DictReader(open(f'{IDENT}/ident1119/out/s2_events.csv')))
    seb = list(csv.DictReader(open(f'{IDENT}/ident1119/out/s4_sections.csv')))
    for n, vs in (('20261119_102621', '5.5'), ('20261119_102800', '5.5'), ('20261119_102957', '5.5')):
        D = pickle.load(open(f'{IDENT}/data_1119_ident/{n}.pkl', 'rb'))
        T0 = min(v[0, 0] for v in D.values() if len(v))
        g = D['/vectornav/gnss']
        G = np.c_[g[:, 0] - T0, g[:, 1], g[:, 2]]
        w = D['/chassis/velocity_body']
        W = np.c_[w[:, 0] - T0, w[:, 1]]
        out.append(('B', vs, G, W, [x for x in evb if x['run'] == n], [x for x in seb if x['run'] == n]))
    return out


def _ident_layout(rec):
    tst, vs, G, W, ev, se = rec
    G = G[np.abs(G[:, 1]) > 1]
    mv = np.abs(W[:, 1]) > 0.05
    t_lo, t_hi = W[mv, 0].min(), W[mv, 0].max()
    G = G[(G[:, 0] >= t_lo - 1) & (G[:, 0] <= t_hi + 1)]
    lat0, lon0 = G[0, 1], G[0, 2]
    R = 6378137.0
    x = np.radians(G[:, 2] - lon0) * R * math.cos(math.radians(lat0))
    y = np.radians(G[:, 1] - lat0) * R
    t = G[:, 0]
    cat = np.full(len(t), '', dtype=object)

    def mark(c, a, b):
        cat[(t >= a) & (t <= b)] = c
    for e in ev:
        t0 = float(e['t0'])
        dur = max(float(e['t90']), 1.0) if e['t90'] else 1.5
        mark(('accel0' if e['from_rest'] == '1' else 'accel') if e['kind'] == 'acc' else 'brake', t0, t0 + dur)
    for s_ in se:
        t0 = float(s_['t0'])
        mark(s_['side'], t0, t0 + float(s_['dur_s']))
    return x, y, cat


def ident_fig():
    runs = _ident_runs()
    lay = {name: _ident_layout(runs[ri]) for name, ri in (('a', 5), ('b', 6))}
    present = set()
    for name, (x, y, cat) in lay.items():
        print(name, {k: int((cat == k).sum()) for k, _, _ in CAT})
        present |= set(cat)
    allc = set()
    for rec in runs:
        allc |= set(_ident_layout(rec)[2])
    print('categories in any run:', sorted(c for c in allc if c))
    W_, H_ = figstyle.width(0.48), 2.5
    RECT = [0.2, 0.16, 0.77, 0.8]
    ax_w, ax_h = W_ * RECT[2], H_ * RECT[3]
    span = 0.0
    for x, y, cat in lay.values():
        span = max(span, (x.max() - x.min()) * 1.08, (y.max() - y.min()) * 1.08 * ax_w / ax_h)
    for name, (x, y, cat) in lay.items():
        fig = plt.figure(figsize=(W_, H_))
        ax_ = fig.add_axes(RECT)
        ax_.plot(x, y, color='#D9D9D9', lw=1.0, zorder=1)
        for key, lab, c in CAT:
            m = cat == key
            if m.any():
                seg = np.stack([np.c_[x, y][:-1], np.c_[x, y][1:]], axis=1)
                mm = m[:-1] & m[1:]
                ax_.add_collection(LineCollection(seg[mm], colors=c, linewidths=2.2, zorder=3, capstyle='round'))
        ax_.plot(x[0], y[0], 'o', color='black', ms=4, zorder=5)
        cx, cy = 0.5 * (x.min() + x.max()), 0.5 * (y.min() + y.max())
        ax_.set_xlim(cx - span / 2, cx + span / 2)
        ax_.set_ylim(cy - span / 2 * ax_h / ax_w, cy + span / 2 * ax_h / ax_w)
        ax_.set_aspect('equal', adjustable='box')
        gridax(ax_, 'both')
        ax_.set_xlabel('x [m]')
        ax_.set_ylabel('y [m]')
        ax_.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(4, integer=True, steps=[1, 2, 5, 10]))
        ax_.yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(4, integer=True, steps=[1, 2, 5, 10]))
        save(fig, f'field_ident_layout_{name}.png', tight=False)
    fig = plt.figure(figsize=(figstyle.width(1.0), 0.4))
    h = [Line2D([], [], color=c, lw=3.2, label=lab) for k, lab, c in CAT if k in present]
    fig.legend(handles=h, loc='center', ncol=len(h), columnspacing=1.2, handlelength=1.6, handletextpad=0.5)
    save(fig, 'field_ident_layout_legend.png', tight=False)


FIGS = {'course': course_fig, 'change': change_fig, 'latdev': latdev_fig, 'stop': stop_fig, 'branch': branch_fig, 'jitter': jitter_fig, 'ident': ident_fig}

if __name__ == '__main__':
    which = sys.argv[1:] or list(FIGS)
    for w in which:
        FIGS[w]()
