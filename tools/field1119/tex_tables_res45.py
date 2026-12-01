"""4・5 章の追加表 (ジッタ・処理時間・信号停止の局面・分岐の切替時間) の LaTeX 断片を標準出力へ。薄い橙の網掛けは値の大きさに比例。"""
import csv
import os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
rd = lambda n: list(csv.DictReader(open(os.path.join(HERE, n))))
NAME = {'red_4': 'R40', 'red_5': 'R50', 'red_6': 'R60', 'blue_4a': 'B40a', 'blue_5a': 'B50a', 'blue_6a': 'B60a'}


def sh(v, vmax, vmin=0.0, top=45):
    return '\\cellcolor{orange!%d}' % int(round(top * (v - vmin) / (vmax - vmin)))


def jitter():
    J = {x['run']: x for x in rd('jitter.csv') if x['group'] == 'run'}
    keys = [('body_laplace_b', 1, '%.3f'), ('body_p95', 1, '%.3f'), ('frac_lt6', 100, '%.1f')]
    rng = {k: (min(float(J[n][k]) * m for n in NAME), max(float(J[n][k]) * m for n in NAME)) for k, m, f in keys}
    out = []
    for n, nm in NAME.items():
        c = []
        for k, m, f in keys:
            v = float(J[n][k]) * m
            lo, hi = rng[k]
            c.append(sh(v, hi, lo) + (f % v))
        out.append(f"    {nm} & {n.split('_')[1][0]}.0 & " + ' & '.join(c) + ' \\\\\n    \\hline')
    print('\n'.join(out))


def stops():
    S = rd('stops.csv')
    ks = ['t_decel_s', 't_creep_s', 't_hold_s', 't_restart_s']
    mx = [max(float(x[k]) for x in S) for k in ks]
    out = []
    for x in S:
        v = [float(x[k]) for k in ks]
        tot = sum(v)
        out.append(f"    {NAME[x['run']]} & {x['lap']} & " + ' & '.join(sh(a, m) + f'{a:.1f}' for a, m in zip(v, mx)) + f' & {tot:.1f} \\\\\n    \\hline')
    print('\n'.join(out))


def branch():
    E = rd('branch_events.csv')
    kinds = {1: 'Branch', 2: 'Right curve', 0: 'Intersection'}
    out = []
    for kd in (1, 2, 0):
        for n in ('blue_4a', 'blue_5a', 'blue_6a'):
            v = {x['lap']: float(x['local_switch_s']) for x in E if x['run'] == n and int(x['idx']) % 3 == kd and x['local_switch_s'] not in ('', 'nan')}
            med = np.median(list(v.values()))
            out.append(f"    {kinds[kd]} & {n.split('_')[1][0]}.0 & " + ' & '.join(f"{v[l]:.1f}" if l in v else '---' for l in '123') + f' & {sh(med, 2.7)}{med:.1f} \\\\\n    \\hline')
    print('\n'.join(out))


if __name__ == '__main__':
    for f in (jitter, stops, branch):
        print('%%', f.__name__)
        f()
