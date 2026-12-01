import csv,re,os,json
D=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/csv_sim1119/')
def rd(n): return list(csv.reader(open(D+n)))
def num(s): return float(re.match(r'[+\-−]?[\d.]+',s.replace('−','-')).group(0))
def sdv(s):
    m=re.search(r'±([\d.]+)',s); return float(m.group(1)) if m else None
def ff(x,sign):
    if abs(x)<0.005: return '0.00'
    t=f'{x:+.2f}' if sign else f'{x:.2f}'
    return t.replace('-','$-$')
rows=rd('tab2a_lap_decomp.csv')[1:]
out=[]; cond=None
for r in rows:
    if r[0]: cond=r[0]
    sim=r[1].startswith('SIL')
    T=num(r[3])
    first=f'{T:.2f}'+(f'$\\pm$ {sdv(r[3]):.2f}' if sim else '')
    cells=[first,ff(num(r[6]),False)]+[ff(num(r[i]),True) for i in range(7,13)]
    # r: 6 phys,7 cap,8 plan,9 branch,10 pmb,11 track,12 stop
    cells[7]=ff(num(r[12]),False)  # stop: 符号なし
    name=f'シミュレーション（{r[2]}）' if sim else r[1].replace('実車 ','実車')
    out.append((cond if r[0] else '',name,cells))
json.dump(out,open('decomp_rows.json','w'),ensure_ascii=False)
for o in out: print(o)
