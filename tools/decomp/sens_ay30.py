"""a_y,max(phys)=3.0 の T_phys (R1, B1, 解析範囲の合計)。出力 ay48/sens_ay30.csv
PYTHONPATH=../ident1027 python3 sens_ay30.py
"""
import os, csv
import decomp as D
HERE_ = os.path.dirname(os.path.abspath(__file__))
rows = []
for cfg in D.RUNS:
    lab = cfg['label']
    for a in (4.8, 3.0):
        r, o = D.build(cfg, ay_ref=a)
        rows.append(dict(run=lab, setting=f'ay_phys={a}', **{k: round(o['agg']['total'][k], 4) for k in D.KEYS}))
with open(os.path.join(HERE_, 'ay48', 'sens_ay30.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
