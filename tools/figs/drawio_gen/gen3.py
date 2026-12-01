import csv,re,os,json,numpy as np
HV=os.path.expanduser('~/master_thesis/tools/sil/reid/v1119/')
D=HV+'csv_sim1119/'
def rd(n): return list(csv.reader(open(D+n)))
def M(s): return s.replace('-','$-$')
T={}
def sgn(x,p=2):
    if abs(x)<0.5*10**-p: return f'{0:.{p}f}'
    return (f'{x:+.{p}f}').replace('-','$-$')
def pl(x,p=2): return (f'{x:.{p}f}').replace('-','$-$')
# ---- curve table (tab2d 青)
V=rd('tab2d_verdict.csv')[1:]
def g(c,it): return [x for x in V if x[0]==c and x[1]==it][0]
lines=[]
for it,lab,unit in [('分岐カーブ最大 a_y','分岐カーブ：最大$a_y$ [m/s$^2$]',''),('分岐カーブ最低速度','分岐カーブ：最低速度 [m/s]',''),('交差点カーブ最大 a_y','交差点カーブ：最大$a_y$ [m/s$^2$]',''),('交差点カーブ最低速度','交差点カーブ：最低速度 [m/s]','')]:
    cells=[]
    for c in ['青 4.0','青 5.0','青 6.0']:
        x=g(c,it); cells+= [f'{float(x[2]):.2f}$\\pm$ {float(x[3]):.2f}', f'{float(x[4]):.2f}']
    lines.append(f'    {lab} & '+' & '.join(cells)+' \\\\')
T['curve']='\n'.join(lines)
# ---- stop table
S=rd('tab3b_stop_phases.csv')[1:]; P0=rd('tab3c_stop_pos.csv')[1:]
def ms(s):
    m=re.match(r'([\d.\-]+)±([\d.]+)',s); return f'{float(m.group(1)):.1f}$\\pm$ {float(m.group(2)):.1f}'
pos={ (x[0],x[1]):x for x in P0}
rows=[]
order=[('実車','4.0','実車R40'),('V','4.0','シミュレーション'),('W','4.0','車輪速の0読みなし（シミュレーション）'),('実車','5.0','実車R50'),('V','5.0','シミュレーション'),('実車','6.0','実車R60'),('V','6.0','シミュレーション')]
for grp,v,lab in order:
    x=[y for y in S if y[0]==grp and y[1]==v][0]; p=pos[(grp,v)]
    d0=re.match(r'([\d.]+)±([\d.]+)',p[2]); d0s=f'{float(d0.group(1)):.1f}$\\pm$ {float(d0.group(2)):.1f}'
    rows.append((v,lab,[ms(x[3]),ms(x[4]),ms(x[5]),ms(x[6]),ms(x[7]),d0s,x[2]]))
b=[];last=None
for v,lab,c in rows:
    if v!=last:
        if last: b.append('    \\addlinespace[3pt]')
        last=v
    b.append(f'    {v} & {lab} & '+' & '.join(c)+' \\\\')
T['stop']='\n'.join(b)
# ---- 5.4 tables from runs csv
R=list(csv.DictReader(open(HV+'runs_sim1119.csv')))
def ok(x): return x['reached']=='True' and x['maxe']!='' and float(x['maxe'])<=1.5
def sel(grp,c,v,ay=None):
    return [x for x in R if x['grp']==grp and x['course']==c and abs(float(x['v'])-v)<1e-6 and (ay is None or abs(float(x['ay'])-ay)<1e-6)]
def arr(d,k): return np.array([float(x[k]) for x in d if x[k]!=''])
CJ={'red':'赤','blue':'青'}
pred=[x for x in csv.reader(open(HV+'csv_sim1119/tab4b_plan_real_vs_sim.csv'))][1:]
# real prediction (ΔT_plan reduction): column 3 string '+0.52'
rp={x[0]:float(x[3]) for x in pred}
b=[];st={}
for c in ('red','blue'):
    for v in (4.0,5.0,6.0):
        a=[x for x in sel('X',c,v,2.0) if ok(x)]; q=[x for x in sel('X',c,v,3.0) if ok(x)]
        la,lq=arr(a,'T_lap_2'),arr(q,'T_lap_2')
        sh=la.mean()-lq.mean()
        plan=arr(a,'dT_plan_2').mean()-arr(q,'dT_plan_2').mean()
        pmb=(arr(a,'dT_path_2')-arr(a,'dT_branch_2')).mean()-(arr(q,'dT_path_2')-arr(q,'dT_branch_2')).mean()
        pr=rp[f'{CJ[c]} {v:.1f}']
        st[(c,v)]=dict(sh=sh,pr=pr,plan=plan,pmb=pmb,la=la,lq=lq)
        b.append(f'    {CJ[c]}\\,{v:.1f} & {la.mean():.2f}$\\pm$ {la.std(ddof=1):.2f} & {lq.mean():.2f}$\\pm$ {lq.std(ddof=1):.2f} & {sh:.2f} & {pr:.2f} & {abs(sh-pr):.2f} & {plan:.2f} & {pmb:.2f} \\\\')
    if c=='red': b.append('    \\addlinespace[3pt]')
T['ay_pred']='\n'.join(b)
# side effects
b=[]
for c in ('red','blue'):
    for v in (4.0,5.0,6.0):
        a=[x for x in sel('X',c,v,2.0) if ok(x)]; q=[x for x in sel('X',c,v,3.0) if ok(x)]
        f=lambda d,k:arr(d,k)
        b.append(f'    {CJ[c]}\\,{v:.1f} & {f(a,"ay5_max").mean():.2f} ({f(a,"ay5_max").max():.2f}) & {f(q,"ay5_max").mean():.2f} ({f(q,"ay5_max").max():.2f}) & {f(a,"ay_exc2_t").mean():.1f} & {f(q,"ay_exc2_t").mean():.1f} & {f(a,"maxe").mean():.2f} ({f(a,"maxe").max():.2f}) & {f(q,"maxe").mean():.2f} ({f(q,"maxe").max():.2f}) & {len(a)}/{len(sel("X",c,v,2.0))}，{len(q)}/{len(sel("X",c,v,3.0))} \\\\')
    if c=='red': b.append('    \\addlinespace[3pt]')
T['ay_side']='\n'.join(b)
# Y table
b=[]
rb=rd('tab4c_branch_effect.csv')[1:]
for v,row in zip((5.0,6.0),rb):
    a=[x for x in sel('X','blue',v,2.0) if ok(x)]; y=[x for x in sel('Y','blue',v) if ok(x)]
    la,ly=arr(a,'T_lap_2'),arr(y,'T_lap_2')
    f=arr
    real=row[8]  # '1.99 / 1.90'
    r1,r2=[float(t) for t in real.split('/')]
    pr=(r1+r2)/2
    d=la.mean()-ly.mean()
    n_all=len(sel('Y','blue',v))
    b.append(dict(v=v,a=la,y=ly,d=d,pr=pr,r=(r1,r2),n=len(y),nall=n_all,
        ay=(f(a,'ay5_max').mean(),f(y,'ay5_max').mean(),f(a,'ay5_max').max(),f(y,'ay5_max').max()),
        exc=(f(a,'ay_exc2_t').mean(),f(y,'ay_exc2_t').mean()),
        me=(f(a,'maxe').mean(),f(y,'maxe').mean(),f(a,'maxe').max(),f(y,'maxe').max()),
        br=row))
T['Y']=b
for k,v in T.items():
    if k!='Y': print('----',k); print(v)
for x in b: print(x['v'],x['d'],x['pr'],x['r'],x['n'],x['nall'],x['ay'],x['exc'],x['me'],x['br'])
import pickle; pickle.dump(T,open('tables.pkl','wb'))
