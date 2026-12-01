import csv,re,os,json,numpy as np
D=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/csv_sim1119/')
def rd(n): return list(csv.reader(open(D+n)))
M=lambda s:s.replace('-','$-$')
T={}
# ---------- T1 decomposition
rows=json.load(open('decomp_rows.json'))
b=[]
prev=None
for cond,name,cells in rows:
    if cond:
        b.append('    \\addlinespace[3pt]' if prev else '')
        prev=1
    c=cond.replace(' ','\\,')
    b.append(f"    {c} & {name} & "+' & '.join(cells)+' \\\\')
T['decomp']='\n'.join(x for x in b if x)
# ---------- verdict ranges
V=rd('tab2d_verdict.csv')[1:]
def items(it,conds=None):
    r=[x for x in V if x[1]==it and (conds is None or x[0] in conds)]
    n=len(r); k=sum(1 for x in r if x[9]=='一致')
    d=[float(x[8]) for x in r]
    return n,k,min(d),max(d)
def rng(it,conds=None,p=2):
    n,k,lo,hi=items(it,conds)
    s=lambda x:(f'{x:+.{p}f}'.replace('-','$-$') if abs(x)>=0.5*10**-p else f'{0:.{p}f}')
    return f'{k}/{n}',f'{s(lo)}〜{s(hi)}'
BL=['青 4.0','青 5.0','青 6.0']
out={}
for it in ['T_lap','T_lap−ΔT_stop','T_phys','ΔT_cap','ΔT_plan','ΔT_branch','ΔT_path−ΔT_branch','ΔT_track','ΔT_stop','小計: ΔT_cap+ΔT_plan+ΔT_branch','周長 [m]','最大 a_y（0.5 s 平均）','a_y>2.0 の時間 [s/周]','a_y>2.0 の回数 [回/周]','分岐カーブ最大 a_y','分岐カーブ最低速度','交差点カーブ最大 a_y','交差点カーブ最低速度']:
    out[it]=rng(it)
    print(it,out[it])
# widths
for it in ['小計: ΔT_cap+ΔT_plan+ΔT_branch','ΔT_plan','T_lap']:
    print(it,[(x[0],x[5],x[6],x[7],x[9]) for x in V if x[1]==it])
json.dump(out,open('verdict.json','w'),ensure_ascii=False)
