"""第6章の図（sim_course / sim_speed_time_saved / sim_elements）。
usage: python3 figs_ch5_extra.py [course speed elements]   （引数なしで全部）
入力: runs_sim1119.csv, csv_sim1119/ext_E_summary.csv（このディレクトリ）, tools/field1119 の CSV と ts_*.npz・../../../data_1119（実車），
      ~/sil_ws_1119/silmatrix/mc/course_*.npz と out_1119/res/*.pkl（シミュレーションの生の結果。読み取りのみ）
出力: images/sim_*.png（体裁は figs_ch5.py に合わせる）。位置はすべてメートルの局所座標。
"""
import os, sys, csv, math, pickle
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
sys.path.insert(0, '/home/kyo/master_thesis/tools'); import figstyle

HERE = os.path.dirname(os.path.abspath(__file__))
F1119 = os.path.join(HERE, '../../../field1119')
IMG = os.path.join(HERE, '../../../../images')
SILM = os.path.expanduser('~/sil_ws_1119/silmatrix')
NAMES = ['red_4', 'red_5', 'red_6', 'blue_4a', 'blue_4b', 'blue_5a', 'blue_5b', 'blue_6a', 'blue_6b']
SPD = (4.0, 5.0, 6.0)
INK, INK2, GRID = '#0b0b0b', '#52514e', figstyle.GRID
RED, BLUE, GREEN, GRAY = '#ED7D31', '#4472C4', '#70AD47', '#7F7F7F'
PURPLE = '#7030A0'
figstyle.apply()


def runs():
    R = pd.read_csv(os.path.join(HERE, 'runs_sim1119.csv'))
    R['ay'] = R['ay'].fillna(0.0)
    return R


def sel(R, grp, course, v, ay=None, done=True):
    m = (R.grp == grp) & (R.course == course) & (R.v == v)
    if ay is not None:
        m &= (R.ay == ay)
    d = R[m]
    return d[d.done] if done else d


# ------------------------------------------------------------------ 項（figs_ch5.py の sim_lap / real_tables と同じ定義）
TERMS = ['T_lap', 'cap', 'plan', 'branch', 'pmb', 'track', 'stop', 'rest']
TLAB = {'T_lap': r'$T_{\mathrm{lap}}$', 'cap': r'$\Delta T_{\mathrm{cap}}$', 'plan': r'$\Delta T_{\mathrm{plan}}$', 'branch': r'$\Delta T_{\mathrm{branch}}$',
        'pmb': '$\\Delta T_{\\mathrm{path}}$\n$-\\Delta T_{\\mathrm{branch}}$', 'track': r'$\Delta T_{\mathrm{track}}$', 'stop': r'$\Delta T_{\mathrm{stop}}$',
        'rest': '$\\Delta T_{\\mathrm{path}}$\n$-\\Delta T_{\\mathrm{branch}}$\n$+\\Delta T_{\\mathrm{track}}$'}


def sim_terms(d, lap=2):
    br = d[f'dT_branch_{lap}']
    o = dict(T_lap=d[f'T_lap_{lap}'], phys=d[f'T_phys_{lap}'], cap=d[f'dT_cap_{lap}'], plan=d[f'dT_plan_{lap}'], branch=br,
             pmb=d[f'dT_path_{lap}'] - br, track=d[f'dT_track_{lap}'], stop=d[f'dT_stop_{lap}'])
    o['rest'] = o['pmb'] + o['track']
    return {k: np.asarray(v, float) for k, v in o.items()}


def real_laps():
    rd = lambda fn: list(csv.DictReader(open(os.path.join(F1119, fn))))
    B = {(x['run'], x['lap']): float(x['dT_branch']) for x in rd('branch_lap1119.csv')}
    RL = {n: [] for n in NAMES}
    for x in rd('decomp_laps_ay48.csv'):
        if x['partial'] != '0':
            continue
        p = float(x['path']); b = B[(x['run'], x['lap'])]
        d = dict(lap=int(x['lap']), T_lap=float(x['T_lap']), phys=float(x['phys']), cap=float(x['cap']), plan=float(x['plan']), branch=b, pmb=p - b,
                 track=float(x['track']), stop=float(x['stop']))
        d['rest'] = d['pmb'] + d['track']
        RL[x['run']].append(d)
    return RL


def real_stat(RL, course, v, key):
    """2周目の値（各走行），平均，許容幅 tol = max(同条件2本の差，2周目以降の周ごとの幅の平均（赤はR60の幅）)"""
    runs_ = [n for n in NAMES if n.startswith(f'{course}_{int(v)}')]
    v2 = [[d[key] for d in RL[n] if d['lap'] == 2][0] for n in runs_]
    wr = ['red_6'] if course == 'red' else ['blue_6a']
    ws = [np.ptp([d[key] for d in RL[n] if d['lap'] >= 2]) for n in wr if sum(d['lap'] >= 2 for d in RL[n]) >= 2]
    width = float(np.mean(ws)) if ws else 0.0
    pair = abs(v2[0] - v2[1]) if len(v2) == 2 else 0.0
    return dict(vals=v2[:1], mean=float(v2[0]), tol=max(pair, width))


def load_course(c):
    d = np.load(os.path.join(SILM, 'mc', f'course_{c}.npz'))
    return d['xy'], d['s']


def rigid_fit(src, dst):
    """src を dst に重ねる剛体変換（回転 th，平行移動 t）。最近点との距離の最小化（ICP 相当，soft-L1）。"""
    from scipy.spatial import cKDTree
    from scipy.optimize import least_squares
    tr = cKDTree(dst)

    def apply(p, X):
        R = np.array([[np.cos(p[0]), -np.sin(p[0])], [np.sin(p[0]), np.cos(p[0])]])
        return X @ R.T + p[1:3]

    def res(p):
        d, i = tr.query(apply(p, src))
        return (apply(p, src) - dst[i]).ravel()
    best = None
    for th0 in np.linspace(-0.3, 0.3, 7):
        o = least_squares(res, [th0, *(dst.mean(0) - src.mean(0))], loss='soft_l1', f_scale=0.5)
        if best is None or o.cost < best.cost:
            best = o
    return best.x, apply(best.x, src)


def real_lap2(name):
    sys.path.insert(0, F1119)
    import lib1119 as F
    LT = {(x['run'], int(x['lap'])): (float(x['t0']), float(x['t1'])) for x in csv.DictReader(open(os.path.join(F1119, 'laps.csv')))}
    r = F.load(name)
    t0, t1 = LT[(name, 2)]
    m = (r.tg >= t0) & (r.tg < t1)
    return np.c_[r.gx[m], r.gy[m]]


def fig_course():
    NODES = [(50.0, -10.0, 'L'), (24.6, -8.2, 'R'), (19.0, 14.5, 'L')]
    SPANS = {'blue': [(116, 134, 'Branch\ncurve', (34.0, -26.0)), (167, 186, 'Intersection\ncurve', (2.0, -4.0))]}
    for c, real in zip(('red', 'blue'), ('red_4', 'blue_5b')):
        fig, ax = plt.subplots(figsize=(figstyle.width(0.48), 3.4))
        xy, s = load_course(c)
        L = s[-1] + np.hypot(*(xy[0] - xy[-1]))
        P = real_lap2(real)
        _, Pa = rigid_fit(P, xy)          # 実車の軌跡をシミュレーションの座標へ（回転と平行移動のみ，拡大なし）
        ax.plot(Pa[:, 0], Pa[:, 1], color='#A5A5A5', lw=1.2, alpha=0.8, zorder=1, label='Real run, lap 2 (rigidly aligned)')
        col = RED if c == 'red' else BLUE
        ax.plot(np.r_[xy[:, 0], xy[0, 0]], np.r_[xy[:, 1], xy[0, 1]], color=col, lw=1.6, zorder=2, label='Simulation course')
        for a, b, lab, pos in SPANS.get(c, []):
            m = (s >= a) & (s <= b)
            ax.plot(xy[m, 0], xy[m, 1], color='#D9D9D9', lw=8.0, zorder=1.5, solid_capstyle='butt', label='Curve section used for the curve comparison')
            i = np.argmin(abs(s - (a + b) / 2))
            t = np.gradient(xy, axis=0)[i]; t /= np.linalg.norm(t); n = np.array([-t[1], t[0]])
            q = xy[i] - n * 7.0 if pos is None else pos
            ax.text(q[0], q[1], lab, ha='center', va='center', fontsize=9, color='#595959')
        # s の目盛り（50 m ごと）。進行方向の左（内側）に数字
        for sv in range(50, int(L), 50):
            i = np.argmin(abs(s - sv))
            t = np.gradient(xy, axis=0)[i]; t /= np.linalg.norm(t); n = np.array([-t[1], t[0]])
            ax.plot(*np.c_[xy[i] - n * 1.5, xy[i] + n * 1.5], color=INK, lw=1.2, zorder=4)
            q = xy[i] + n * 5.0
            ax.text(q[0], q[1], f'{sv}', ha='center', va='center', fontsize=9, color=INK)
        # 開始点と進行方向
        t0 = xy[10] - xy[0]; t0 /= np.linalg.norm(t0)
        ax.plot(*xy[0], 'o', color=INK, ms=5, zorder=5)
        ax.annotate('', xy=xy[0] + t0 * 9, xytext=xy[0], arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.4), zorder=5)
        ax.text(xy[0, 0] + 3.5, xy[0, 1] - 6.0, 'Start (s = 0)', fontsize=9, ha='left')
        if c == 'red':
            i = np.argmin(abs(s - 132.7))
            t = np.gradient(xy, axis=0)[i]; t /= np.linalg.norm(t); n = np.array([-t[1], t[0]])
            ax.plot(*np.c_[xy[i] - n * 2.6, xy[i] + n * 2.6], color='#0b0b0b', lw=3.0, zorder=5)
            ax.annotate('Signal stop line\n(s = 132.7 m)', xy=xy[i], xytext=xy[i] + np.array([-27.0, 4.0]), fontsize=9, ha='center', va='center',
                        arrowprops=dict(arrowstyle='-', color=INK2, lw=0.8), zorder=5)
        else:
            for x, y, lab in NODES:
                ax.plot(x, y, 'D', color='#fff', mec=INK, mew=1.3, ms=6.5, zorder=5)
            ax.plot([], [], 'D', color='#fff', mec=INK, mew=1.3, ms=6.5, label='Route command point')
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
        ax.grid(True, color=GRID, lw=0.6, zorder=0)
        ax.set_xlim(xy[:, 0].min() - 8, xy[:, 0].max() + 8)
        ax.set_ylim(xy[:, 1].min() - 8, xy[:, 1].max() + 8)
        h, l = [], []
        for hh, ll in zip(*ax.get_legend_handles_labels()):
            ll = {'Curve section used for the curve comparison': 'Curve section', 'Real run, lap 2 (rigidly aligned)': 'Real run, lap 2'}.get(ll, ll)
            if ll not in l:
                h.append(hh); l.append(ll)
        fig.legend(h, l, frameon=False, loc='upper left', bbox_to_anchor=(0.0, 0.275), fontsize=9, handlelength=1.5, ncol=1)
        fig.subplots_adjust(left=0.17, right=0.98, bottom=0.40, top=0.98)
        fig.savefig(os.path.join(IMG, f'sim_course_{"a" if c == "red" else "b"}.png')); plt.close(fig)


# ------------------------------------------------------------------ 速度波形
def lap2_profiles(tags, Lg, ds=0.5):
    """各試行の2周目の v(s) と，2周目の開始からの経過時間 t(s)（s は2周目の開始線から）"""
    res = os.path.join(SILM, 'out_1119', 'res')
    sg = np.arange(0, Lg, ds)
    V, T = [], []
    for tag in tags:
        L = pickle.load(open(f'{res}/{tag}.pkl', 'rb'))
        Lc = pickle.load(open(f'{res}/{tag}_aux.pkl', 'rb'))['L']
        st, t, v = L[:, 9], L[:, 0], L[:, 3]
        t1 = np.interp(Lc, st, t)
        V.append(np.interp(Lc + sg, st, v))
        T.append(np.interp(Lc + sg, st, t) - t1)
    return sg, np.array(V), np.array(T)


def fig_speed():
    R = runs()
    xy, s = load_course('blue')
    Lg = float(s[-1])
    CND = [('$a_{y,\\max}=3.0$ m/s$^2$', sel(R, 'X', 'blue', 6.0, 3.0), GREEN), ('No route-command speed limit', sel(R, 'Y', 'blue', 6.0), PURPLE)]
    sg, V0, T0 = lap2_profiles(sel(R, 'X', 'blue', 6.0, 2.0).tag, Lg)
    fig, (ax, bx) = plt.subplots(2, 1, sharex=True, figsize=(figstyle.width(0.75), 4.7))
    for a, b, lab in ((116, 134, 'Branch'), (167, 186, 'Intersection')):
        for x_ in (ax, bx):
            x_.axvspan(a, b, color='#BFBFBF', alpha=0.45, lw=0, zorder=0)
        ax.text((a + b) / 2, 6.55, lab, ha='center', va='bottom', fontsize=9, color=GRAY)
    ax.plot(sg, V0.mean(axis=0), color='#A5A5A5', lw=1.5, label='Standard', zorder=2)
    G = []
    for lab, d, col in CND:
        sg_, V, T = lap2_profiles(d.tag, Lg)
        g = T0.mean(axis=0) - T.mean(axis=0)
        G.append(g)
        ax.plot(sg_, V.mean(axis=0), color=col, lw=1.4, label=lab, zorder=3)
        bx.plot(sg_, g, color=col, lw=1.8, label=lab)
    at = lambda g, x: float(np.interp(x, sg, g))
    gb, gy = G[1], G[0]
    tl = lambda grp, ay=None: sel(R, grp, 'blue', 6.0, ay).T_lap_2.mean()
    bx.annotate(f'{tl("X", 2.0) - tl("Y"):.2f} s', xy=(sg[-1], gb[-1]), xytext=(222, 3.9), color=PURPLE, fontsize=9, ha='center', va='center', arrowprops=dict(arrowstyle='->', color=PURPLE, lw=0.9))
    bx.annotate(f'{at(gb, 167) - at(gb, 134):.2f} s between\nthe curves', xy=(150.5, (at(gb, 134) + at(gb, 167)) / 2), xytext=(68, 1.7), color=PURPLE, fontsize=9, ha='center', va='center', arrowprops=dict(arrowstyle='->', color=PURPLE, lw=0.9))
    bx.annotate(f'{tl("X", 2.0) - tl("X", 3.0):.2f} s', xy=(sg[-1], gy[-1]), xytext=(222, 1.0), color=GREEN, fontsize=9, ha='center', va='center', arrowprops=dict(arrowstyle='->', color=GREEN, lw=0.9))
    bx.axhline(0, color=GRAY, lw=0.8)
    ax.set_ylim(2.0, 7.2); ax.set_ylabel('Speed [m/s]')
    bx.set_xlim(0, Lg); bx.set_ylim(-0.2, 4.4)
    bx.set_ylabel(r'$t_{\mathrm{std}}(s)-t_{\mathrm{new}}(s)$ [s]'); bx.set_xlabel('Distance along the lane center [m]')
    h, l = ax.get_legend_handles_labels()
    bx.legend(h, l, loc='upper center', bbox_to_anchor=(0.5, -0.27), ncol=2, handlelength=1.4)
    fig.tight_layout(h_pad=0.6); fig.savefig(os.path.join(IMG, 'sim_speed_time_saved.png')); plt.close(fig)


def fig_elements():
    E = pd.read_csv(os.path.join(HERE, 'csv_sim1119/ext_E_summary.csv'))
    G = [('EPP', 'Pure Pursuit'), ('EQUAD', 'Quadratic\nsmoothing'), ('EM', 'Fixed 15 m\nmerge\nlength'), ('EQM', 'Quadratic\nsmoothing,\nfixed merge'), ('EN', 'No path\ngeneration\nfluctuation'), ('EIDEAL', 'True lane\ncenter (no\nsmoothing)')]
    fig, ax = plt.subplots(figsize=(figstyle.width(1.0), 3.0))
    ax.axhspan(-1.7, 1.7, color='#BFBFBF', alpha=0.45, lw=0, zorder=0)
    w = 0.38
    for j, (c, col) in enumerate((('red', RED), ('blue', BLUE))):
        for i, (g, lab) in enumerate(G):
            r = E[(E.grp == g) & (E.course == c) & (E.v == 6.0)].iloc[0]
            few = r.n_done < 0.6 * r.n
            x = i + (j - 0.5) * w
            out = abs(r['diff']) > 1.7
            tint = tuple(0.35 * np.array(matplotlib.colors.to_rgb(col)) + 0.65)
            ax.bar(x, r['diff'], w, color='white' if few else (col if out else tint), edgecolor=col if (few or out) else tint, hatch='////' if few else None, lw=1.4 if (few and out) else 0.9, zorder=3)
            ax.text(x, r['diff'] + (0.12 if r['diff'] >= 0 else -0.12), f"{r['diff']:+.2f}".replace('-', '$-$'), ha='center', va='bottom' if r['diff'] >= 0 else 'top', fontsize=8, color=col, zorder=4)
    ax.axhline(0, color=GRAY, lw=0.8, zorder=2)
    ax.set_xticks(range(len(G))); ax.set_xticklabels([l for _, l in G], fontsize=9)
    ax.set_xlim(-0.6, len(G) - 0.4); ax.set_ylim(-3.6, 2.6)
    ax.grid(axis='x', visible=False)
    ax.set_ylabel('Lap time difference from the\nstandard setting [s]')
    ax.legend(handles=[Patch(facecolor=RED, label='Red course'), Patch(facecolor=BLUE, label='Blue course')], loc='upper left', ncol=2, bbox_to_anchor=(0.0, 1.0))
    fig.tight_layout(); fig.savefig(os.path.join(IMG, 'sim_elements.png')); plt.close(fig)


def stats():
    """本文に書く値の根拠。標準条件との差の累積（30試行平均）の区間ごとの内訳と，実車2周目のGNSS軌跡とコースの剛体合わせの最近点距離のRMS。"""
    from scipy.spatial import cKDTree
    R = runs()
    xy, s = load_course('blue')
    Lg = float(s[-1])
    std = sel(R, 'X', 'blue', 6.0, 2.0)
    sg, V0, T0 = lap2_profiles(std.tag, Lg)
    at = lambda g, x: float(np.interp(x, sg, g))
    for lab, d in (('No route-command speed limit', sel(R, 'Y', 'blue', 6.0)), ('a_y,max=3.0', sel(R, 'X', 'blue', 6.0, 3.0))):
        sg, V, T = lap2_profiles(d.tag, Lg)
        g = T0.mean(axis=0) - T.mean(axis=0)
        print(f'{lab}: n={len(d)} total={g[-1]:.3f} s')
        for a, b, nm in ((0, 116, 's=0-116'), (116, 134, 'branch curve 116-134'), (134, 167, 's=134-167'), (135, 170, 's=135-170'),
                         (167, 186, 'intersection curve 167-186'), (186, Lg, 's=186-end')):
            print(f'  {nm}: {at(g, b) - at(g, a):.3f} s')
        print(f'  branch+intersection curves: {at(g, 134) - at(g, 116) + at(g, 186) - at(g, 167):.3f} s')
    for c, real in (('red', 'red_4'), ('blue', 'blue_5b')):
        xy, s = load_course(c)
        P = real_lap2(real)
        _, Pa = rigid_fit(P, xy)
        cl = np.r_[xy, xy[:1]]
        dense = np.vstack([a + (b - a) * np.linspace(0, 1, 50, endpoint=False)[:, None] for a, b in zip(cl[:-1], cl[1:])])
        d = cKDTree(dense).query(Pa)[0]
        print(f'{c} vs {real}: rigid-aligned nearest-point RMS={np.sqrt(np.mean(d ** 2)):.3f} m, max={d.max():.2f} m, n={len(d)}')


if __name__ == '__main__':
    todo = sys.argv[1:] or ['course', 'speed', 'elements']
    for t in todo:
        globals()['fig_' + t]() if t != 'stats' else stats()
