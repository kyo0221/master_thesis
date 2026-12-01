"""a_y,max(phys)=3.0 の T_phys (R60, B60a, 解析範囲の合計)。出力: sens9_ay30.csv"""
import csv, os
import numpy as np
import lib1119 as F, core1119 as C
K = ['T_lap', 'phys', 'cap', 'plan', 'path', 'track', 'stop']
rows = []
for n in ('red_6', 'blue_6a'):
    for a in (4.8, 3.0):
        r, o = C.build(n, ay_ref=a)
        t = o['agg']['total']
        full = np.mean([o['s_edges'][i + 1] - o['s_edges'][i] for i in range(len(r.edges_gnss))])
        rows.append(dict(run=n, setting=f'ay={a}', nlap=round(t['ds'] / full, 4), **{k: round(t[k], 4) for k in K}))
with open(os.path.join(F.HERE, 'sens9_ay30.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
