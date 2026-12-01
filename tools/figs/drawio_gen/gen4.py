import csv,re,os,json,pickle,numpy as np
HV=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/'); D=HV+'csv_sim1119/'
def rd(n): return list(csv.reader(open(D+n)))
T=pickle.load(open('tables.pkl','rb'))
verd=json.load(open('verdict.json'))
dec=[]  # DECOMP
rows=json.load(open('decomp_rows.json'))
b=[];prev=None
for cond,name,cells in rows:
    if cond:
        if prev: b.append('    \\addlinespace[3pt]')
        prev=1
    cc=cond.replace(' ','\\,') if cond else ''
    b.append('    '+cc+' & '+name+' & '+' & '.join(cells)+' \\\\')
DEC='\n'.join(b)
def sg(x,p=2):
    if abs(x)<0.5*10**-p: return f'{0:.{p}f}'
    return (f'{x:+.{p}f}').replace('-','$-$')
# MAIN
R=rd('tab5a_main_X.csv')[1:]
def val(c,item,col):
    r=[x for x in R if x[0]==c and x[1].startswith(item)][0]; return float(r[col])
labs=[('T_lap','$T_{\\mathrm{lap}}$'),('ΔT_cap','$\\Delta T_{\\mathrm{cap}}$'),('ΔT_plan','$\\Delta T_{\\mathrm{plan}}$'),('ΔT_branch','$\\Delta T_{\\mathrm{branch}}$'),('T_phys','$T_{\\mathrm{phys}}$'),('(ΔT_path','$\\Delta T_{\\mathrm{path}}-\\Delta T_{\\mathrm{branch}}+\\Delta T_{\\mathrm{track}}$（実測に依存する分）'),('ΔT_stop','$\\Delta T_{\\mathrm{stop}}$'),('設定値で決まる分','$\\Delta T_{\\mathrm{plan}}+\\Delta T_{\\mathrm{branch}}$（設定値で決まる分）'),('短縮が','短縮が$\\Delta T_{\\mathrm{cap}}$の減少より小さい量')]
b=[]
for k,l in labs:
    cells=[]
    for c in ('赤','青'):
        cells+=[sg(val(c,k,4)),sg(val(c,k,8))]
    if k.startswith('設定値'): b.append('    \\addlinespace[3pt]')
    b.append(f'    {l} & '+' & '.join(cells)+' \\\\')
MAIN='\n'.join(b)
# Y rows
Y=T['Y']
def fm(x,p=2): return f'{x:.{p}f}'
r1=rd('tab4c_branch_effect.csv')[1:]
def cols(row,i): return [s.strip() for s in row[i].split('/')]
rows=[]
def two(k): pass
line=lambda lab,c: f'    {lab} & '+' & '.join(c)+' \\\\'
L=[]
L.append(line('$T_{\\mathrm{lap}}$ [s]',[f'{y["a"].mean():.2f}$\\pm$ {y["a"].std(ddof=1):.2f}' if False else None for y in []]))
L=[]
cells=[]
for y in Y: cells+=[f'{y["a"].mean():.2f}$\\pm$ {y["a"].std(ddof=1):.2f}',f'{y["y"].mean():.2f}$\\pm$ {y["y"].std(ddof=1):.2f}']
L.append(line('2周目のラップタイム [s]',cells))
cells=[]
for y in Y: cells+=['',f'{y["d"]:.2f}']
L.append(line('抑制による短縮 [s]',cells))
cells=[]
for y in Y: cells+=['',f'{y["pr"]:.2f}']
L.append(line('見積もり（実車の$\\Delta T_{\\mathrm{branch}}$）[s]',cells))
cells=[]
for row in r1: cells+=[fm(float(row[6])),fm(float(row[7]))]
L.append(line('シミュレーションの$\\Delta T_{\\mathrm{branch}}$ [s]',cells))
cells=[]
for y,row in zip(Y,r1):
    a,yy=cols(row,9); ma,my=cols(row,10); cells+=[f'{a} ({ma})',f'{yy} ({my})']
L.append(line('分岐カーブの最大$a_y$ [m/s$^2$]',cells))
cells=[]
for row in r1:
    a,yy=cols(row,11); cells+=[a,yy]
L.append(line('分岐カーブの最低速度 [m/s]',cells))
cells=[]
for row in r1:
    a,yy=cols(row,12); ma,my=cols(row,13); cells+=[f'{a} ({ma})',f'{yy} ({my})']
L.append(line('分岐カーブの最大横偏差 [m]',cells))
cells=[]
for y in Y: cells+=['30/30',f'{y["n"]}/{y["n"] if y["v"]==6.0 else y["nall"]}']
L.append(line('完走',cells))
YROWS='\n'.join(L)
# ABL standard row
import csv as _c
Rr=list(_c.DictReader(open(HV+'runs_sim1119.csv')))
def ok(x): return x['reached']=='True' and x['maxe']!='' and float(x['maxe'])<=1.5
def sel(c,v):
    return [x for x in Rr if x['grp']=='X' and x['course']==c and abs(float(x['v'])-v)<1e-6 and abs(float(x['ay'])-2.0)<1e-6]
std=[]
for c in ('red','blue'):
    for v in (4.0,5.0,6.0):
        d=sel(c,v); o=[x for x in d if ok(x)]
        la=np.array([float(x['T_lap_2']) for x in o]); me=np.array([float(x['maxe']) for x in o])
        std.append(f'\\sscell{{{la.mean():.2f}$\\pm$ {la.std(ddof=1):.2f}}}{{{len(o)}/{len(d)}・{me.mean():.2f} ({me.max():.2f})}}')
ab=[]
names=['Pure Pursuit法','2次の平滑化','合流距離を15\\,mに固定','2次の平滑化かつ合流距離15\\,m固定（併用）','理想的な経路生成']
for ci,hd in ((0,'赤コース'),(1,'青コース')):
    ab.append('    \\multicolumn{4}{l}{\\textbf{'+hd+'}} \\\\')
    ab.append('    標準構成 & '+' & '.join(std[3*ci:3*ci+3])+' \\\\')
    for n in names:
        ab.append('    '+n+' & '+' & '.join(['---']*3)+' \\\\')
    if ci==0: ab.append('    \\midrule')
ABL='\n'.join(ab)
# SENS: standard row from X20 seeds 1-10
sn=[]
for c in ('red','blue'):
    d=[x for x in sel(c,6.0) if int(x['seed'])<=10]; o=[x for x in d if ok(x)]
    la=np.array([float(x['T_lap_2']) for x in o]); me=np.array([float(x['maxe']) for x in o])
    sn+=[f'{la.mean():.2f}$\\pm$ {la.std(ddof=1):.2f}',f'{len(o)}/{len(d)}',f'{me.mean():.2f}']
sens=['    標準構成（乱数の系列1〜10） & '+' & '.join(sn)+' \\\\']
for n in ['並進速度のモデル（走行試験Bの値）','並進速度のむだ時間 0\\,s','並進速度のむだ時間 0.10\\,s','操舵のむだ時間 0\\,s','操舵のむだ時間 0.10\\,s','撮影から経路生成の出力までの遅延 0.14\\,s','フレーム間の相関 0.3／0.3','フレーム間の相関 0.9／0.9','揺らぎの大きさ 1.5倍','先端の欠落の割合 5\\,\\%','摩擦限界 4.8\\,m/s$^2$']:
    sens.append(f'    {n} & '+' & '.join(['---']*6)+' \\\\')
SENS='\n'.join(sens)
print(std); print(sn)
parts=''.join(open(f'part{i}.tex').read() for i in (1,2,3,4))
parts=parts.replace('\\label{chap:contribution}\n','\\label{chap:contribution}\n\\newcommand{\\sscell}[2]{{\\renewcommand{\\arraystretch}{1}\\begin{tabular}[c]{@{}c@{}}#1\\\\[1pt]#2\\end{tabular}}}\n',1)
rep={'@@DECOMP@@':DEC,'@@CURVE@@':T['curve'],'@@STOP@@':T['stop'],'@@AYPRED@@':T['ay_pred'],'@@AYSIDE@@':T['ay_side'],'@@YROWS@@':YROWS,'@@MAIN@@':MAIN,'@@ABL@@':ABL,'@@SENS@@':SENS}
for k,v in rep.items(): 
    assert k in parts,k
    parts=parts.replace(k,v)
for m in re.findall(r'@@(c|r)_(.+?)@@',parts):
    pass
def vr(mm):
    kind,item=mm.group(1),mm.group(2)
    c,r=verd[item]
    return c if kind=='c' else r
parts=re.sub(r'@@(c|r)_(.+?)@@',vr,parts)
assert '@@' not in parts
open('contribution_new.tex','w').write(parts)
print(len(parts.splitlines()))
