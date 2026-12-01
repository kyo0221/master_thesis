"""第6章の表（LaTeX 断片）を標準出力へ出す。入力は ch5_numbers.json, runs_sim1119.csv, csv_sim1119/ext_E_summary.csv（読み取りのみ）。
usage: python3 tables_ch6.py > /tmp/ch6_tables.tex"""
import os, json
import numpy as np, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
D = json.load(open(os.path.join(HERE, 'ch5_numbers.json')))['res']
R = pd.read_csv(os.path.join(HERE, 'runs_sim1119.csv')); R['ay'] = R.ay.fillna(0.0)
E = pd.read_csv(os.path.join(HERE, 'csv_sim1119/ext_E_summary.csv'))
SPD = (4.0, 5.0, 6.0)
JW = 1.7
def S(x, p=2, sign=False):
    x = round(float(x), p) + 0.0
    t = '0.' + '0' * p if x == 0 else (f'{x:+.{p}f}' if sign else f'{x:.{p}f}')
    return t.replace('-', '$-$')
SH = lambda t: r'\cellcolor{shadeA}' + t
SHB = lambda t: r'\cellcolor{shadeB}' + t


def tab_lap():
    rows = []
    for lab, key, cs in (('Red', 'T_lap', 'red'), ('Red$^{*}$', 'lap_ns', 'red'), ('Blue', 'T_lap', 'blue')):
        for v in SPD:
            r = D[f'{cs}_{v}_{key}']
            dif = S(r['diff'], 2, True)
            if abs(r['diff']) > r['width']:
                dif = SH(dif)
            pc = S(100 * r['diff'] / r['real'], 2, True)
            if abs(r['diff']) > r['width']:
                pc = SH(pc)
            rows.append(f'    {lab} & {v:.1f} & {r["sim"]:.2f}$\\pm${r["sd"]:.2f} ({r["n"]}) & {r["real"]:.2f} & {dif} & {pc} & {r["tol"]:.2f} \\\\\n    \\hline')
    return '\n'.join(rows)


def tab_terms():
    items = [('T_lap', r'$T_{\mathrm{lap}}$'), ('phys', r'$T_{\mathrm{phys}}$'), ('cap', r'$\Delta T_{\mathrm{cap}}$'), ('plan', r'$\Delta T_{\mathrm{plan}}$'), ('branch', r'$\Delta T_{\mathrm{branch}}$'),
             ('pmb', r'$\Delta T_{\mathrm{path}}-\Delta T_{\mathrm{branch}}$'), ('track', r'$\Delta T_{\mathrm{track}}$'), ('rest', r'$\Delta T_{\mathrm{path}}-\Delta T_{\mathrm{branch}}+\Delta T_{\mathrm{track}}$')]
    conds = [(c, v) for c in ('red', 'blue') for v in SPD]
    out = []
    for k, lab in items:
        cells = []
        for c, v in conds:
            r = D.get(f'{c}_{v}_{k}')
            if r is None:
                cells.append('---'); continue
            t = S(r['diff'], 2, True)
            cells.append(t if abs(r['diff']) <= r['tol'] else SH(t))
        out.append(f'    {lab} & ' + ' & '.join(cells) + r' \\' + '\n    \\hline')
    tol = []
    for k, lab in items:
        pass
    return '\n'.join(out)


def mean_lap(g, c, v, ay=None):
    d = R[(R.grp == g) & (R.course == c) & (R.v == v) & R.done]
    if ay is not None:
        d = d[d.ay == ay]
    return d.T_lap_2.mean() if len(d) else np.nan


def tab_settings():
    out = []
    std = {(c, v): mean_lap('X', c, v, 2.0) for c in ('red', 'blue') for v in SPD}

    def row(lab, fn, cs, only=None):
        cells = []
        for v in SPD:
            if only and v not in only:
                cells.append('---'); continue
            x = fn(cs, v)
            ch = x - std[(cs, v)]
            top = f'{x:.2f}'
            bot = S(ch, 2, True) if lab != 'Standard setting' else '---'
            cell = top if lab == 'Standard setting' else f'\\sscell{{{top}}}{{{bot}}}'
            if abs(ch) > JW:
                cell = SH(cell)
            cells.append(cell)
        return f'    {cs.capitalize()} & {lab} & ' + ' & '.join(cells) + r' \\' + '\n    \\hline'
    for cs in ('red', 'blue'):
        out.append(row('Standard setting', lambda c, v: mean_lap('X', c, v, 2.0), cs))
        out.append(row('$a_{y,\\max}=3.0$\\,m/s$^2$', lambda c, v: mean_lap('X', c, v, 3.0), cs))
        if cs == 'blue':
            out.append(row('No route-command speed limit', lambda c, v: mean_lap('Y', c, v), cs, only=(5.0, 6.0)))
        cells = []
        for v in SPD:
            r = D[f'{cs}_{v}_lap_ns'] if cs == 'red' else D[f'{cs}_{v}_T_lap']
            cells.append(f'{r["real"]:.2f}')
        out.append(f'    {cs.capitalize()} & Real runs{"$^{*}$" if cs == "red" else ""} & ' + ' & '.join(cells) + r' \\' + '\n    \\hline')
    return '\n'.join(out)


CONDS = [('X', 'Standard setting'), ('EPP', 'Pure Pursuit'), ('EQUAD', 'Quadratic smoothing'), ('EM', 'Fixed 15\\,m merge length'), ('EQM', 'Quadratic smoothing, fixed 15\\,m merge length'),
         ('EN', 'No path generation fluctuation'), ('EIDEAL', 'True lane center (no smoothing)')]


def get(g, c, v):
    if g == 'X':
        d = R[(R.grp == 'X') & (R.course == c) & (R.v == v) & (R.ay == 2.0)]
        return len(d), int(d.done.sum()), d.maxe.mean(), 0.0
    r = E[(E.grp == g) & (E.course == c) & (E.v == v)].iloc[0]
    return int(r.n), int(r.n_done), r.emax_mean, r['diff']


def tab_comp():
    out = []
    for g, lab in CONDS:
        cells = []
        for c in ('red', 'blue'):
            for v in SPD:
                n, k, em, _ = get(g, c, v)
                cell = f'\\sscell{{{k}/{n}}}{{{em:.2f}}}'
                cells.append(SH(cell) if k < n else cell)
        out.append(f'    {lab} & ' + ' & '.join(cells) + r' \\' + '\n    \\hline')
    return '\n'.join(out)


def tab_diff():
    out = []
    for g, lab in CONDS[1:]:
        cells = []
        for c in ('red', 'blue'):
            for v in (4.0, 5.0):
                n, k, em, df = get(g, c, v)
                t = S(df, 2, True)
                few = k < 0.6 * n
                if few:
                    t += '$^{\\dagger}$'
                elif abs(df) > JW:
                    t = SH(t)
                cells.append(t)
        out.append(f'    {lab} & ' + ' & '.join(cells) + r' \\' + '\n    \\hline')
    return '\n'.join(out)


if __name__ == '__main__':
    for n in ('lap', 'terms', 'settings', 'comp', 'diff'):
        print(f'%%% {n}'); print(globals()['tab_' + n]())
